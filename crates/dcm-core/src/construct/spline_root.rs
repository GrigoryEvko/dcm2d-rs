//! The root of a point on a spline: `DCM2_r_pa_p` (0x789d00) and `DCM2_r_p_pa` (0x7892f0) with a spline (type 5),
//! task B.3 (notes section 123).
//!
//! `gdb` measured the path in `b3_comsol_spline` (the two clamped ends of the spline) and in `b3_spline_point` (a
//! point on a fixed spline). The side of the end of the spline is 2. Thus `DCM2_dm_relax_parameter` (0x391ac0) runs,
//! and the type bit 0x20 of a spline is in the mask 0xD0070. Thus the parametric branch calls
//! `DCM2_parametric_turning_point` (0x781de0). Its case of a point calls `DCM2_parametric_projected_point`
//! (0x77dc90), which is a 1-D Newton solve of a `DCM2_para_point_data` (vtable 0xd97900). Then
//! `DCM2_newtraph_1D::improve_solution` (0x747980) runs, and the evaluator of the spline (slot 61, 0x5dc540) gives the
//! point and the tangent at the parameter.
//!
//! A bond keeps each geometry as a value ([`BondGeometry`], a `Copy` type). A spline curve has no fixed size. Thus
//! the geometry of a spline borrows the curve and keeps a copy of the limits ([`SplineRef`]). The system owns the
//! curve in its spline data (`System::bond_geometry`). The borrow checker makes sure that the curve does not change
//! while a bond reads it, as the pointer of the original does.

use d3u::geom::Vec2;

use super::bond::BondGlobals;
use super::ellipse::help_point_available_at;
use super::geometry::{BondGeometry, ViewContext};
use super::parametric_bounds::GenBounds;
use crate::branch::jbe;
use crate::measure::dimension_points::HelpVector;
use crate::measure::parametric::CurveData;
use crate::model::dimension::DimensionData;
use crate::model::help_parameter::{HelpParameter, ParametricLimits};
use crate::model::kinds::GeometryKind;
use crate::model::spline::{BsCurve, Side};
use crate::system::newton_1d::{Newton1d, Nr1Geometry, Nr1Interface, Nr1Limits};

/// The value of `DCM_pn_discon_side` that calls the smooth evaluator of a spline: `DCM_PN_DEFAULT`.
pub const PN_DEFAULT: i32 = 2;

/// The spline that a bond reads: the curve of the "app-spl" (+520), borrowed from the spline data of the system, and
/// a copy of the parametric limits (+408, +416, and the byte +424).
///
/// The original reads the two through the pointer of the geometry. Thus two references are equal if they borrow the
/// same curve and have the same limits (refer to the [`PartialEq`] implementation).
#[derive(Clone, Copy, Debug)]
pub struct SplineRef<'a> {
    /// The B-spline curve
    pub curve: &'a BsCurve,
    /// The parametric limits (slot 66)
    pub limits: ParametricLimits,
    /// The periodic flag of the "app-spl" (byte +216 of the `DCM2_spl_2d` at +520)
    pub periodic: bool,
    /// The scalability (+1224, `DCM2_spline::set_scalability`, 0x5dd440): 2 and 3 are `UNI_SCALABLE` and
    /// `BI_SCALABLE`
    pub scalability: i32,
    /// The byte "use best code" of the manager globals (+19), which the spline reads through its pointer +16
    pub best_code: bool,
    /// L, the linear resolution of the manager globals (+88), which the "app-spl" reads through its pointer +208
    pub linear: f64,
    /// Lg, the linear accuracy of the g2 globals (+88), which the spline reads through its pointer +8
    pub accuracy: f64,
}

impl<'a> SplineRef<'a> {
    /// A reference to a spline that is not periodic, not scalable, with the byte "use best code" clear, and the
    /// default linear resolution and linear accuracy 1e-8. O(1).
    #[must_use]
    pub const fn new(curve: &'a BsCurve, limits: ParametricLimits) -> Self {
        Self {
            curve,
            limits,
            periodic: false,
            scalability: 0,
            best_code: false,
            linear: 1.0e-8,
            accuracy: 1.0e-8,
        }
    }
}

impl PartialEq for SplineRef<'_> {
    /// Compare the addresses of the two curves, not their contents, and the limits. O(1).
    fn eq(&self, other: &Self) -> bool {
        std::ptr::eq(self.curve, other.curve) && self.limits == other.limits
    }
}

/// Return `true` for an offset of a parametric curve, of a conic, or of a spline (the types 18, 20, and 21). The type
/// bits of the three types are in the mask 0xD0070 of `DCM2_dm_relax_parameter` (0x391ac0), thus the parametric paths
/// of a spline take them, with the evaluator of the offset curve. O(1).
#[must_use]
pub const fn is_offset_curve(kind: GeometryKind) -> bool {
    matches!(
        kind,
        GeometryKind::OFFSET_PARAMETRIC | GeometryKind::OFFSET_CONIC | GeometryKind::OFFSET_SPLINE
    )
}

/// Return `true` for the types whose type bit is in the mask 0xD0070 (`DCM2_dm_relax_parameter`, 0x391ac0, and
/// `DCM2_dm_like_minimum_distance`, 0x391440): a parametric curve, a spline, a conic, and the offsets of the three
/// (the types 4 thru 6, 18, 20, and 21). These curves take `DCM2_parametric_turning_point`. O(1).
#[must_use]
pub const fn in_relax_mask(kind: GeometryKind) -> bool {
    matches!(
        kind,
        GeometryKind::PARAMETRIC | GeometryKind::SPLINE | GeometryKind::CONIC
    ) || is_offset_curve(kind)
}

/// Divide each component by `s`: `D3U_vec2::operator/(double)` (`divpd`).
fn div(v: Vec2, s: f64) -> Vec2 {
    Vec2::new(v.x / s, v.y / s)
}

/// The point and its first two derivatives at a parameter of a curve: the outputs of slot 61.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct CurveDerivatives {
    /// P(t)
    pub point: Vec2,
    /// P′(t)
    pub first: Vec2,
    /// P″(t)
    pub second: Vec2,
}

impl<'a> BondGeometry<'a> {
    /// The spline that the geometry borrows. O(1).
    ///
    /// # Panics
    ///
    /// If the geometry has no spline.
    #[must_use]
    pub fn spline_curve(&self) -> SplineRef<'a> {
        self.spline.unwrap_or_else(|| {
            panic!(
                "a read of a spline curve of the geometry type {} with no curve",
                self.kind.0
            )
        })
    }

    /// The parametric limits of a spline, a conic, or a parametric curve of the application: slot 66
    /// (`parametric_limits`). O(1).
    ///
    /// A conic with no extension has the limits 1 and 0 (`DCM2_conic::parametric_limits`, 0x305a80). A parametric curve
    /// of the application gives the limits of `DCM2_parametric::parametric_limits` (0x770920). An ellipse gives 2π,
    /// 0.0, and `false` ([`ParametricLimits::ELLIPSE`]).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::spline_curve`] for a geometry that is not an ellipse, a conic, or a parametric
    /// curve.
    #[must_use]
    pub fn spline_limits(&self) -> ParametricLimits {
        if is_offset_curve(self.kind) {
            // `DCM2_offset_curve::parametric_limits` (0x5d7e90): slot 66 of the base with its extensions off. The port
            // has no extension of an offset curve or of its base.
            return self.offset_base().spline_limits();
        }
        if self.copy_parametric.is_some() {
            // `DCM2_copy_parametric::parametric_limits` (0x5d2150): slot 66 of the original.
            return self.copy_original().spline_limits();
        }
        if let Some(curve) = self.parametric {
            return curve.curve.limits();
        }
        if self.conic.is_some() {
            return ParametricLimits {
                limited: true,
                hi: 1.0,
                lo: 0.0,
            };
        }
        if self.kind == GeometryKind::ELLIPSE {
            // `DCM2_ellipse::parametric_limits` (0x43c250): 2π, 0.0, and `false`.
            return ParametricLimits::ELLIPSE;
        }
        self.spline_curve().limits
    }

    /// The bounds of a 1-D solve on the curve: `DCM2_parasolve_NR1D::NR1_bounds` (0x76d3b0) gives slot 199
    /// (`bounds_handler`) of the curve, here the limit handler of the limits of slot 66 ([`Self::spline_limits`]), or
    /// the `DCM2_gen_bound_handler` of a parametric curve with discontinuities ([`Nr1Limits::General`]). O(1).
    ///
    /// `DCM2_parametric::new_bound_handler` (0x772110) and `DCM2_orig_offset_curve::new_bound_handler` (0x5d7250) make
    /// the handler from slot 66: a `DCM2_para_limits` (0x2ba4a0, [`Nr1Limits::Curve`]) for a curve with limits, else
    /// a `DCM2_period_limits` (0x2ba520, [`Nr1Limits::Period`]) with the two outputs of slot 66 and the period of
    /// slot 71 ([`Self::parametric_period`]): a periodic spline, a periodic parametric curve with no discontinuity,
    /// and an offset of an ellipse or of a periodic curve. A 2-D solve gets the same handler from this function.
    ///
    /// # Panics
    ///
    /// For an offset of a parametric curve with discontinuities (task C.1ew), and for the panics of
    /// [`Self::spline_limits`] and [`Self::parametric_period`].
    #[must_use]
    pub fn nr1_curve_limits(&self) -> crate::system::newton_1d::Nr1Limits {
        if self.kind == GeometryKind::OFFSET_ELLIPSE {
            // `DCM2_orig_offset_curve::new_bound_handler` (0x5d7250): slot 584 gives no discontinuity, and slot 66 of
            // the offset (`DCM2_offset_curve::parametric_limits`, 0x5d7e90) gives the limits of the base ellipse with
            // no extension: `false` with 2π and 0.0. The period is 2π (slot 71 of the base).
            let limits = ParametricLimits::ELLIPSE;
            return Nr1Limits::Period(crate::system::period_limits::PeriodLimits::new(
                limits.hi,
                limits.lo,
                core::f64::consts::TAU,
            ));
        }
        if is_offset_curve(self.kind) {
            let base = self.offset_base();
            assert!(
                base.nr1_curve_limits() != Nr1Limits::General,
                "slot 199 (bounds_handler) of an offset of a parametric curve with discontinuities comes with task C.1ew"
            );
        }
        if let Some(curve) = self.parametric
            && matches!(
                curve.curve.handler,
                Some(crate::model::parametric::BoundHandler::General(_))
            )
        {
            return Nr1Limits::General;
        }
        let limits = self.spline_limits();
        if !limits.limited {
            return Nr1Limits::Period(crate::system::period_limits::PeriodLimits::new(
                limits.hi,
                limits.lo,
                self.parametric_period(),
            ));
        }
        Nr1Limits::Curve {
            lo: limits.lo.to_bits(),
            hi: limits.hi.to_bits(),
        }
    }

    /// Slot 71 (`parametric_period`) of the curve. O(1).
    ///
    /// - An offset curve (`DCM2_offset_curve::parametric_period`, 0x5d6c70) and a copy of a parametric curve
    ///   (`DCM2_copy_parametric::parametric_period`, 0x5d2100) give slot 71 of the base or of the original.
    /// - A parametric curve of the application gives the period +432 (`DCM2_parametric::parametric_period`, 0x770400,
    ///   with the byte +146 of the manager globals clear).
    /// - An ellipse gives 2π (`DCM2_ellipse::parametric_period`, 0x43c310).
    /// - A spline gives +432 (`DCM2_spline::parametric_period`, 0x32ebd0), which `update_dcm_spline_geometry`
    ///   (0x5db6f0) writes as the knot n − p − 1 minus the knot p: hi − lo of slot 66.
    ///
    /// # Panics
    ///
    /// For a conic (its period, 0x3056c0, is not ported: a conic has limits), and for the panics of
    /// [`Self::spline_curve`].
    #[must_use]
    pub fn parametric_period(&self) -> f64 {
        if is_offset_curve(self.kind) {
            return self.offset_base().parametric_period();
        }
        if self.copy_parametric.is_some() {
            return self.copy_original().parametric_period();
        }
        if let Some(curve) = self.parametric {
            return curve.curve.period;
        }
        if matches!(self.kind, GeometryKind::ELLIPSE | GeometryKind::OFFSET_ELLIPSE) {
            return core::f64::consts::TAU;
        }
        assert!(
            self.conic.is_none(),
            "DCM2_conic::parametric_period (0x3056c0) comes with task B.3"
        );
        let limits = self.spline_curve().limits;
        limits.hi - limits.lo
    }

    /// The evaluator of a conic: slot 61, `DCM2_conic::parametric_evaluator(t, P, P′, P″, null, transformed, side,
    /// false)` (0x306290) of a conic with no extension. O(1).
    ///
    /// The extensions (+472, +480) are null for an application conic, thus slot 62 (`DCM2_conic::smooth_evaluator`)
    /// gives `DCM2_cc_curve::evaluate` of the active cache, with no clamp of t and no read of the side. The transform
    /// is the transform of [`Self::spline_evaluator`]: with `transformed` in an apply state that is not 0, a transform
    /// T that is not the identity to E and Lg moves the point, and the derivatives get only the rotation of T.
    ///
    /// # Panics
    ///
    /// If the geometry borrows no conic.
    #[must_use]
    pub fn conic_evaluator(&self, ctx: &ViewContext, t: f64, transformed: bool) -> CurveDerivatives {
        let conic = self
            .conic
            .expect("the geometry of a conic borrows its curve (BondGeometry::conic)");
        let (_, point, first, second, _) = conic.curve.evaluate(t);
        let mut out = CurveDerivatives { point, first, second };
        if transformed && ctx.state.0 != 0 {
            let tr = self.transform(ctx);
            if !tr.am_i_identity(ctx.epsilon, conic.accuracy) {
                // `DCM2_transform_2d::apply(&P, E)` (0xb18cd0) for the point, and the rotation alone for the
                // derivatives with packed instructions: (y·s) + (x·c) and (y·c) + (x·(−s)).
                out.point = tr.apply_with_tolerance(out.point, ctx.epsilon);
                let rotate = |d: Vec2| Vec2::new((d.y * tr.s) + (d.x * tr.c), (d.y * tr.c) + (d.x * -tr.s));
                out.first = rotate(out.first);
                out.second = rotate(out.second);
            }
        }
        out
    }

    /// The evaluator of a spline: slot 61, `DCM2_spline::parametric_evaluator(t, P, P′, P″, null, transformed, side,
    /// false)` (0x5dc540) of a spline with no extension. O(p²) in the degree.
    ///
    /// The limits clamp t, or a periodic spline maps t into its period: refer to
    /// [`crate::system::spline::clamp_or_map_to_period`]. The side `DCM_PN_DEFAULT` (2)
    /// calls the smooth evaluator (slot 62, 0x5dc1f0), thus the span comes from `span_index` with [`Side::Lower`]. The
    /// derivatives after the degree are zero.
    ///
    /// With `transformed` in an apply state that is not 0, a transform T of the geometry that is not the identity to
    /// E and Lg (`am_i_identity`) moves the point (`apply` with the tolerance E). The derivatives get only the
    /// rotation of T: the scale and the translation do not apply to them.
    ///
    /// # Panics
    ///
    /// For a side other than 2 (`DCM2_parametric::discon_evaluator`), and for
    /// the stops of [`BsCurve::evaluate`].
    #[must_use]
    pub fn spline_evaluator(&self, ctx: &ViewContext, t: f64, transformed: bool, side: i32) -> CurveDerivatives {
        let spline = self.spline_curve();
        assert!(
            side == PN_DEFAULT,
            "DCM2_parametric::discon_evaluator of a spline with the side {side} comes with task B.3"
        );
        let t = crate::system::spline::clamp_or_map_to_period(spline.limits, t, ctx.epsilon);
        let curve = spline.curve;
        let s = curve.span_index(t, Side::Lower);
        let mut pairs = curve.evaluate(s, t, curve.degree.min(2));
        pairs.resize(3, [0.0, 0.0]);
        let v = |i: usize| Vec2::new(pairs[i][0], pairs[i][1]);
        let mut out = CurveDerivatives {
            point: v(0),
            first: v(1),
            second: v(2),
        };
        if transformed && ctx.state.0 != 0 {
            let tr = self.transform(ctx);
            if !tr.am_i_identity(ctx.epsilon, spline.accuracy) {
                // `DCM2_transform_2d::apply(&P, E)` (0xb18cd0) for the point, and the rotation alone for the
                // derivatives: (y·s) + (x·c) and (y·c) + (x·(−s)), with packed instructions (0x5dc446 thru 0x5dc486).
                out.point = tr.apply_with_tolerance(out.point, ctx.epsilon);
                let rotate = |d: Vec2| Vec2::new((d.y * tr.s) + (d.x * tr.c), (d.y * tr.c) + (d.x * -tr.s));
                out.first = rotate(out.first);
                out.second = rotate(out.second);
            }
        }
        out
    }

    /// The third derivative P‴(t) of slot 61 (`DCM2_spline::parametric_evaluator(t, null, null, null, &P‴,
    /// transformed, side, false)`) of a spline with no extension, as [`Self::spline_evaluator`] gives the lower
    /// derivatives. O(p²) in the degree.
    ///
    /// The smooth evaluator (0x5dc1f0) asks `DCM2_bs2_curve::evaluate` for 3 derivatives when P‴ is not null. The
    /// derivatives after the degree are zero, and the transform of a state rotates P‴ as the other derivatives.
    ///
    /// # Panics
    ///
    /// As [`Self::spline_evaluator`].
    #[must_use]
    pub fn spline_third_derivative(&self, ctx: &ViewContext, t: f64, transformed: bool, side: i32) -> Vec2 {
        let spline = self.spline_curve();
        assert!(
            side == PN_DEFAULT,
            "DCM2_parametric::discon_evaluator of a spline with the side {side} comes with task B.3"
        );
        let t = crate::system::spline::clamp_or_map_to_period(spline.limits, t, ctx.epsilon);
        let curve = spline.curve;
        let s = curve.span_index(t, Side::Lower);
        let mut pairs = curve.evaluate(s, t, curve.degree.min(3));
        pairs.resize(4, [0.0, 0.0]);
        let third = Vec2::new(pairs[3][0], pairs[3][1]);
        if transformed && ctx.state.0 != 0 {
            let tr = self.transform(ctx);
            if !tr.am_i_identity(ctx.epsilon, spline.accuracy) {
                return Vec2::new(
                    (third.y * tr.s) + (third.x * tr.c),
                    (third.y * tr.c) + (third.x * -tr.s),
                );
            }
        }
        third
    }

    /// The direction of the frame of a spline: slot 65, `DCM2_spline::parametric_direction(transformed, normalise)`
    /// (0x5dddb0). Slot 172 (`direction(true, true)`) of a spline calls it. O(p²) in the degree.
    ///
    /// The curve is the "app-spl" (+520), because the pointer +1384 is null (refer to `System::spline_point`). The
    /// steps:
    ///
    /// 1. With the byte "use best code" (manager globals +19): `DCM2_spl_2d::parametric_direction(null)` (refer to
    ///    [`spline_2d_direction`]), the rotation of the present state with `transformed` and a state other than 0,
    ///    and `D3U_vec2::normalise` with `normalise`.
    /// 2. Else, the scalabilities 2 and 3 give the scale direction with the rotation.
    /// 3. Else, the direction of an open curve (end − start) gets `D3U_vec2::normalise` also without `normalise`. Then,
    ///    with `transformed` and a state other than 0, the rotation applies.
    /// 4. Else (a closed curve), with `transformed` the direction comes from a copy of the spline with the transformed
    ///    control points (`DCM2_spl_2d(spline, "for parametric_dir")`, 0x9868a0). Then `normalise` applies.
    ///
    /// A copy of a spline (a `DCM2_copy_geometry`, vtable 0xdaa5e8) has its own function. Slot 65
    /// (`DCM2_copy_geometry::parametric_direction`, 0x7765d0) and slot 172 (`DCM2_copy_geometry::direction`,
    /// 0x5bcff0, through slot 172 of the spline, `DCM2_parametric::direction`, 0x76d2e0) give the same steps: slot 65
    /// of the spline with `(false, true)`, then with `transformed` and a state other than 0 the rotation of the copy
    /// (`apply_tr_rotation_to`), then `D3U_vec2::normalise` with `normalise`. The pointer +400 of the copy is null,
    /// thus the rotation is the rotation of the copy. `gdb` measured `cad_1410_30` (step 31): the restores of the state
    /// cache call `DCM2_copy_geometry::direction` and `DCM2_copy_geometry::value`, and no function of
    /// `DCM2_copy_parametric`.
    ///
    /// # Panics
    ///
    /// For the scalabilities 2 and 3 (the port does not keep the scale direction +688), and for the panics of
    /// [`spline_2d_direction`]. All are task B.3.
    #[must_use]
    pub fn spline_direction(&self, ctx: &ViewContext, transformed: bool, normalise: bool) -> Vec2 {
        if self.copy {
            let original = BondGeometry { copy: false, ..*self };
            let d = original.spline_direction(ctx, false, true);
            let d = if transformed && ctx.state.0 != 0 {
                self.apply_rotation_to(d, ctx)
            } else {
                d
            };
            return if normalise { d.normalised() } else { d };
        }
        let spline = self.spline_curve();
        let rotates = transformed && ctx.state.0 != 0;
        if spline.best_code {
            let (mut d, _) = spline_2d_direction(spline);
            if rotates {
                d = self.apply_rotation_to(d, ctx);
            }
            return if normalise { d.normalised() } else { d };
        }
        assert!(
            !matches!(spline.scalability, 2 | 3),
            "the scale direction (+688) of the scalability {} in DCM2_spline::parametric_direction (0x5dddb0) comes \
             with task B.3",
            spline.scalability
        );
        let (d, open) = spline_2d_direction(spline);
        if open {
            let d = d.normalised();
            return if rotates { self.apply_rotation_to(d, ctx) } else { d };
        }
        let d = if transformed {
            // The copy `DCM2_spl_2d(spline, "for parametric_dir")` (0x9868a0, `DCM2_spl_2d::init(spline, true)`,
            // 0x9856d0): the control points of slot 142 (transformed), the weights (slot 143), the knots (slot 144),
            // the periodic flag (slot 70), and the scalability of the spline. Its direction replaces the direction.
            let copy = transformed_spline_copy(self, spline.curve, ctx);
            spline_2d_direction(SplineRef { curve: &copy, ..spline }).0
        } else {
            d
        };
        if normalise { d.normalised() } else { d }
    }
}

/// The curve of the copy `DCM2_spl_2d(spline, "for parametric_dir")` (0x9868a0) of the spline `g` with the curve
/// `curve`: each control point is slot 142 of the spline (`spline_control_point(i, false, true)`, 0x5db040), (w x, w
/// y) / w for w > 0 (`divpd`) else (0, 0), with `apply_transform_to` (0x5b6f50) in an apply state that is not 0. The
/// copy has the knots and the weights of the curve, thus its control points are (w x′, w y′, w). O(n) in the control
/// points.
fn transformed_spline_copy(g: &BondGeometry, curve: &BsCurve, ctx: &ViewContext) -> BsCurve {
    let points = curve
        .points
        .iter()
        .map(|&[wx, wy, w]| {
            let plain = if w > 0.0 { Vec2::new(wx / w, wy / w) } else { Vec2::ZERO };
            let p = if ctx.state.0 == 0 {
                plain
            } else {
                g.apply_transform_to(plain, ctx)
            };
            [w * p.x, w * p.y, w]
        })
        .collect();
    BsCurve::new(curve.degree, curve.knots.clone(), points)
}

/// `DCM2_spl_2d::parametric_direction(bool *open)` (0x9863c0) of the "app-spl": the direction and the flag `open`.
/// O(p²) in the degree.
///
/// For a curve that is not periodic, the code evaluates the start (`DCM2_bs2_curve::start`, 0x2c7d90, the knot p) and
/// the end (0x2c7de0, the knot n − p − 1). A parameter with the side −1 gives the span of `span_index` with
/// [`Side::Lower`], and the sums of the evaluator (0x2c7510) add the products from the left to the right, as
/// [`BsCurve::evaluate`] does. If |end − start| is more than L (`comisd` with `jbe`, thus a NaN gives a closed
/// curve), the result is end − start and `open` is true. Else the result is P1 − start, with P1 the second control
/// point (the array +384 of the application points), and `open` is false.
///
/// A periodic spline (the byte +216) gives P1 − P0 of the application points, and `open` is false.
///
/// # Panics
///
/// For the scalabilities 2 and 3 of the "app-spl" (+704, the scale direction +688), for a rational curve (the points
/// +384 are the points of the application, not w x and w y), and for the panics of [`BsCurve::evaluate`]. All are
/// task B.3.
#[must_use]
pub fn spline_2d_direction(spline: SplineRef<'_>) -> (Vec2, bool) {
    assert!(
        !matches!(spline.scalability, 2 | 3),
        "the scale direction (+688) of the scalability {} in DCM2_spl_2d::parametric_direction (0x9863c0) comes with \
         task B.3",
        spline.scalability
    );
    let curve = spline.curve;
    if spline.periodic {
        // The byte +216: P1 − P0 of the application points (+384), and `open` stays false.
        let plain = |i: usize| {
            let [x, y, w] = curve.points[i];
            assert!(
                w == 1.0,
                "the control point +384 of a rational spline in DCM2_spl_2d::parametric_direction (0x9863c0) comes \
                 with task B.3"
            );
            Vec2::new(x, y)
        };
        return (plain(1) - plain(0), false);
    }
    let p = curve.degree;
    let at = |t: f64| {
        let s = curve.span_index(t, Side::Lower);
        let [x, y] = curve.evaluate(s, t, 0)[0];
        Vec2::new(x, y)
    };
    let start = at(curve.knots[p]);
    let end = at(curve.knots[curve.knots.len() - p - 1]);
    let d = end - start;
    if !jbe(d.length(), spline.linear) {
        return (d, true);
    }
    let [x, y, w] = curve.points[1];
    assert!(
        w == 1.0,
        "the control point +384 of a rational spline in DCM2_spl_2d::parametric_direction (0x9863c0) comes with task \
         B.3"
    );
    (Vec2::new(x, y) - start, false)
}

/// `DCM2_spline::smooth_evaluator(t, P, D1, D2, …, true)` (0x5dc1f0) of the spline `curve` with the transform of
/// the apply state, through the evaluator of slot 61 with the side 2. `accuracy` is the linear accuracy Lg of the g2
/// globals (+88). O(p²) in the degree.
///
/// In an apply state that is not 0, the transform T of the geometry (`DCM2_geometry::transform`) applies if
/// `am_i_identity(E, Lg)` (0xb1a0c0) is false. Then P gets `apply(T, P, E)` (0xb18cd0), and each derivative D gets
/// the rotation of the packed instructions: (Dy·s + Dx·c, Dy·c + Dx·(−s)). The scale and the translation of T do not
/// change a derivative.
///
/// # Panics
///
/// For the panics of [`BondGeometry::spline_evaluator`].
#[must_use]
pub fn transformed_spline_evaluator(
    curve: &BondGeometry,
    ctx: &ViewContext,
    accuracy: f64,
    t: f64,
) -> CurveDerivatives {
    let mut e = curve.spline_evaluator(ctx, t, false, PN_DEFAULT);
    if ctx.state.0 == 0 {
        return e;
    }
    let tr = curve.transform(ctx);
    if tr.am_i_identity(ctx.epsilon, accuracy) {
        return e;
    }
    e.point = tr.apply_with_tolerance(e.point, ctx.epsilon);
    let rotate = |d: Vec2| Vec2::new((d.y * tr.s) + (d.x * tr.c), (d.y * tr.c) + (d.x * -tr.s));
    e.first = rotate(e.first);
    e.second = rotate(e.second);
    e
}

/// The point and the tangent at the parameter `t` of a parametric curve: slot 61 with `transformed` and the side
/// `side`. An ellipse ([`BondGeometry::ellipse_evaluator`]) has no discontinuity, thus the side has no effect. A spline
/// uses [`BondGeometry::spline_evaluator`], and an offset curve [`BondGeometry::offset_curve_evaluator`] (which asks its
/// base for P, P′, and P″). O(p²) in the degree of a spline.
///
/// # Panics
///
/// For a curve that is not an ellipse or a spline (task G.7), and for the panics of the two evaluators.
#[must_use]
pub fn parametric_point(curve: &BondGeometry, ctx: &ViewContext, t: f64, side: i32) -> (Vec2, Vec2) {
    match curve.kind {
        GeometryKind::ELLIPSE => {
            let e = curve.ellipse_evaluator(ctx, t, true);
            (e.point, e.first)
        }
        GeometryKind::SPLINE => {
            let e = curve.spline_evaluator(ctx, t, true, side);
            (e.point, e.first)
        }
        GeometryKind::CONIC => {
            let e = curve.conic_evaluator(ctx, t, true);
            (e.point, e.first)
        }
        GeometryKind::OFFSET_ELLIPSE => {
            let e = curve.offset_evaluator(ctx, t, true, false);
            (e.point, e.first)
        }
        kind if is_offset_curve(kind) => {
            let e = curve.offset_curve_evaluator(ctx, t, true, side, false);
            (e.point, e.first)
        }
        GeometryKind::PARAMETRIC => {
            let e = curve.parametric_app_evaluator(ctx, t, true, side, super::parametric::POINT_AND_TANGENT);
            (e.point, e.first)
        }
        other => panic!(
            "the evaluator (slot 61) of the parametric type {} comes with task G.7",
            other.0
        ),
    }
}

/// The point at the parameter `t` of a parametric curve: slot 61 with only P, `transformed`, and the side `side`. A
/// parametric curve of the application asks the application for P only. Each other curve gives P of
/// [`parametric_point`]. O(p²) in the degree of a spline.
///
/// # Panics
///
/// For the panics of [`parametric_point`] and of the evaluator of a parametric curve.
#[must_use]
pub fn parametric_point_only(curve: &BondGeometry, ctx: &ViewContext, t: f64, side: i32) -> Vec2 {
    if curve.kind == GeometryKind::PARAMETRIC {
        return curve
            .parametric_app_evaluator(ctx, t, true, side, super::parametric::POINT_ONLY)
            .point;
    }
    parametric_point(curve, ctx, t, side).0
}

/// The derivatives of `DCM2_parametric_derivatives(g, curve_data, &P, &P′, &P″, &T, &T′, null)` (0x77c850): T is the
/// unit tangent, and T′ is its derivative.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct ParametricDerivatives {
    /// P(t)
    pub point: Vec2,
    /// P′(t)
    pub first: Vec2,
    /// P″(t)
    pub second: Vec2,
    /// T = P′/w
    pub tangent: Vec2,
    /// T′ = (P″ − (T·P″)·T)/w
    pub tangent_derivative: Vec2,
}

/// `DCM2_parametric_derivatives` (0x77c850, and its clone 0x76f260) of the curve data `DCM2_curve_data(g, t, true,
/// side)` (0x2c0370) of a spline or an ellipse: P, P′, and P″ of the evaluator (slot 61 with `true`,
/// [`BondGeometry::spline_evaluator`] or [`BondGeometry::ellipse_evaluator`], which does not read the side). O(p²) in
/// the degree.
///
/// w = √(P′·P′) (`sqrtsd`, not `D3U_vec2::length`). If w < ε₁₀ (`cmpltsd` and `blendvpd`, thus a NaN stays), w is 1.0.
/// Then T = P′/w and T′ = (P″ − (T·P″)·T)/w.
///
/// # Panics
///
/// For the panics of [`BondGeometry::spline_evaluator`].
#[must_use]
pub fn parametric_derivatives(curve: &BondGeometry, t: f64, side: i32, globals: &BondGlobals) -> ParametricDerivatives {
    let e = if curve.kind == GeometryKind::ELLIPSE {
        let d = if curve.copy {
            curve.copy_ellipse_evaluator(&globals.view, t, true, globals.accuracy)
        } else {
            curve.ellipse_evaluator(&globals.view, t, true)
        };
        CurveDerivatives {
            point: d.point,
            first: d.first,
            second: d.second,
        }
    } else if curve.kind == GeometryKind::CONIC {
        curve.conic_evaluator(&globals.view, t, true)
    } else if curve.kind == GeometryKind::OFFSET_ELLIPSE {
        curve.offset_evaluator(&globals.view, t, true, true)
    } else if is_offset_curve(curve.kind) {
        curve.offset_curve_evaluator(&globals.view, t, true, side, true)
    } else if curve.kind == GeometryKind::PARAMETRIC {
        // `DCM2_curve_data(g, t, true, side)` (0x2c0370) asks slot 61 for P, P′, and P″.
        curve.parametric_app_evaluator(&globals.view, t, true, side, super::parametric::ALL_THREE)
    } else {
        curve.spline_evaluator(&globals.view, t, true, side)
    };
    let len = d3u::maths::sqrt(e.first.dot(e.first));
    let w = if len < globals.epsilon { 1.0 } else { len };
    let tangent = div(e.first, w);
    let k = tangent.dot(e.second);
    let tangent_derivative = div(e.second - tangent * k, w);
    ParametricDerivatives {
        point: e.point,
        first: e.first,
        second: e.second,
        tangent,
        tangent_derivative,
    }
}

/// The data of the projection of a point onto a spline: `DCM2_para_point_data` (vtable 0xd97900, a
/// `DCM2_parasolve_NR1D`), the interface of the 1-D Newton solve of [`parametric_projected_point`].
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct ParaPointData<'a> {
    /// The curve (+8)
    pub curve: BondGeometry<'a>,
    /// The point p (+24)
    pub point: Vec2,
    /// The globals of the curve: L (manager +88), Lg (g2 +88), and ε₁₀ (manager +104)
    pub globals: BondGlobals,
}

impl Nr1Interface for ParaPointData<'_> {
    /// `DCM2_parasolve_NR1D::NR1_data(r, d, x)` (0x76e870) and `DCM2_para_point_data::get_data` (0x76f640) with the
    /// curve data at x and the side `DCM_PN_DEFAULT`: r = (p − P)·T and d = (p − P)·T′ − P′·T, with the derivatives
    /// of [`parametric_derivatives`]. The result is `true`. O(p²) in the degree.
    fn data(&mut self, r: &mut f64, d: &mut f64, x: f64) -> bool {
        let e = parametric_derivatives(&self.curve, x, PN_DEFAULT, &self.globals);
        *r = (self.point - e.point).dot(e.tangent);
        let v = (self.point - e.point).dot(e.tangent_derivative);
        *d = v - e.first.dot(e.tangent);
        true
    }

    /// `DCM2_para_point_data::NR1_solved(r)` (0x74cac0): Lg > |r|.
    fn solved(&self, r: f64) -> bool {
        self.globals.accuracy > r.abs()
    }

    /// `DCM2_para_point_data::NR1_solved_low(r)` (0x74cae0): L > |r|.
    fn solved_low(&self, r: f64) -> bool {
        self.globals.linear > r.abs()
    }

    /// `DCM2_parasolve_NR1D::NR1_max_step` (0x76d3d0): π/2 (the double at 0xb879b0) only for the type 3 (an
    /// ellipse), thus no maximum for a spline.
    fn max_step(&self) -> Option<f64> {
        (self.curve.kind == GeometryKind::ELLIPSE).then_some(crate::system::newton_1d::ANGLE_MAX_STEP)
    }

    /// `DCM2_parasolve_NR1D::NR1_bounds` (0x76d3b0): slot 199 of the curve, the bounds of its parametric limits. An
    /// ellipse with no extension has no bound handler (the handler +456 is null), thus the solver makes the default
    /// handler.
    fn limits(&self) -> Nr1Limits {
        if self.curve.kind == GeometryKind::ELLIPSE {
            return Nr1Limits::Default;
        }
        self.curve.nr1_curve_limits()
    }

    /// `DCM2_parasolve_NR1D::geom` (0x2e1430): the curve, with the parametric accuracy of its limits (slot 187, the
    /// field +440). An ellipse has the limits 0 and 2π.
    fn geometry(&self) -> Option<Nr1Geometry> {
        let limits = if self.curve.kind == GeometryKind::ELLIPSE {
            crate::model::help_parameter::ParametricLimits::ELLIPSE
        } else {
            self.curve.spline_limits()
        };
        Some(Nr1Geometry {
            kind: self.curve.kind,
            accuracy: limits.accuracy(self.globals.epsilon),
        })
    }

    /// `DCM2_newtraph_1D::improve_solution()` (0x747980): [`improve_curve_solution`]. O(p²) in the degree.
    ///
    /// Measured in `b3_comsol_spline` (the step 1 at the two limits) and in `b3_spline_point` (the step 5).
    fn improve_solution(&mut self, solver: &mut Newton1d) {
        let (curve, globals) = (self.curve, self.globals);
        improve_curve_solution(self, &curve, &globals, solver);
    }

    /// The `DCM2_gen_bound_handler` of a parametric curve with discontinuities (slot 199 of the curve). O(1).
    fn gen_bounds(&self) -> Option<GenBounds<'_>> {
        GenBounds::of(&self.curve, &self.globals)
    }

    /// `DCM2_para_point_data::get_data(&r, &d, c)` (0x76f640): r = (p − P)·T and d = (p − P)·T′ − P′·T with the
    /// tangents of the curve data (`DCM2_parametric_derivatives`, 0x77c850, with the zero ε₁₀). O(1).
    fn curve_data_residual(&mut self, c: &CurveData) -> Option<(bool, f64, f64)> {
        let (tangent, tangent_derivative) = c.tangents(self.globals.epsilon);
        let r = (self.point - c.point).dot(tangent);
        let v = (self.point - c.point).dot(tangent_derivative);
        Some((true, r, v - c.first.dot(tangent)))
    }

    /// `DCM2_para_point_data::NR1_solved_at_g1_dcon` (0x76ece0): `DCM2_discontinuity_checker::point_solved`
    /// (0x2c18d0).
    ///
    /// # Panics
    ///
    /// Always: the discontinuity checker comes with task CB.P.
    fn solved_at_g1_dcon(&mut self) -> Option<bool> {
        panic!(
            "DCM2_para_point_data::NR1_solved_at_g1_dcon (0x76ece0, DCM2_discontinuity_checker::point_solved) comes \
             with task CB.P"
        )
    }
}

/// `DCM2_newtraph_1D::improve_solution()` (0x747980) of a solve with the spline `curve` as the geometry of the
/// interface `si` (`DCM2_parasolve_NR1D::geom`). O(p²) in the degree for each evaluation, and a maximum of 50 steps
/// of the bracket search and 40 steps of the bisection.
///
/// 1. An x nearer to a bound than the parametric accuracy (`comisd` with `ja`, thus a NaN continues) gives no change.
/// 2. `DCM2_parametric_derivatives(g, x, null, &P′, null, &T, &T′, null, DCM_PN_DEFAULT)` (0x77cdb0).
/// 3. m = `minsd(A, 1000·ε₁₀)`, with A the angular resolution (manager +96).
/// 4. c = |T × ((Lg/|P′|)·T′)| if |P′| > Lg (`D3U_vec2::length`, `comisd` with `ja`), else 0.
/// 5. If c ≤ m (`comisd` with `jbe`, thus a NaN gives no change), the function gives no change.
/// 6. Else the bracket search (`bracket_search`) looks for a smaller residual near x.
pub fn improve_curve_solution(
    si: &mut impl Nr1Interface,
    curve: &BondGeometry,
    globals: &BondGlobals,
    solver: &mut Newton1d,
) {
    let x = solver.x;
    let accuracy = curve.spline_limits().accuracy(globals.epsilon);
    if accuracy > (x - solver.lower).abs() || accuracy > (x - solver.upper).abs() {
        return;
    }
    let e = parametric_derivatives(curve, x, PN_DEFAULT, globals);
    let scaled = 1000.0 * globals.epsilon;
    let m = if globals.angular < scaled {
        globals.angular
    } else {
        scaled
    };
    let lg = globals.accuracy;
    let len = e.first.length();
    let c = if len > lg {
        e.tangent.cross(e.tangent_derivative * (lg / len)).abs()
    } else {
        0.0
    };
    if jbe(c, m) {
        return;
    }
    bracket_search(si, solver, accuracy);
}

/// The growth of the bracket of [`bracket_search`]: the double `0x3FF999999999999A` (1.6) at 0xb8a4d8.
const BRACKET_GROWTH: f64 = 1.6;
/// The number of the steps of the bracket search (`cmp r14d, 32h` at 0x747cda and 0x747d75).
const BRACKET_STEPS: i32 = 50;
/// The number of the steps of the bisection (`mov ebx, 28h` at 0x747ecc).
const BISECTION_STEPS: i32 = 40;

/// The bracket search of `DCM2_newtraph_1D::improve_solution()` (0x747980, from 0x747afa): a search for a point near
/// the solution x of `solver` with a smaller |r|. `acc` is the parametric accuracy, and `lo` and `hi` are the two
/// bounds of the solver. O(k) evaluations of `si`, a maximum of 50 + 40 + 4.
///
/// Each evaluation is slot 0 of the interface (`NR1_data`). The evaluations at x and at the midpoints write the
/// residual (+160) of the solver, the others write local values. "Best" is the pair (x, r) with the smallest |r|,
/// first the x (+152) and the residual (+160) before the first evaluation.
///
/// 1. Evaluate at x (r₀ becomes +160), at a = `maxsd(lo, x − acc)`, and at b = `minsd(hi, x + acc)`.
/// 2. Loop (a maximum of 50 steps, the counter increases after each step that does not find a sign change):
///    - If |r(b)| > |r(a)| (`comisd` with `jbe` to the other branch): a step down, a := a + (a − b)·1.6. If lo ≥ a
///      (`comisd lo, a` with `jb`), a := lo and the down flag becomes clear. Else the down flag is set. Then the
///      down flag becomes clear if `NR1_solved_low(r(a))` is `false`. Then, if r(a)·r₀ < 0, the bisection of [a, x].
///      After the step, if the down flag is clear, an up step follows if the up flag is set, else the loop stops.
///    - Else, if the up flag is set: an up step, b := b + (b − a)·1.6, with hi ≥ b (`comisd b, hi` with `jb`
///      to the other branch) for b := hi, and the flag of `NR1_solved_low(r(b))`. If r(b)·r₀ < 0, the bisection of
///      [x, b]. After this step the down flag is set (`mov ebx, ebp` at 0x748188 before the step).
///    - Else the loop continues with no change until the counter is 50.
///
///    Each step keeps the best pair. At the end of the loop, if |r₀′| > |r(a)| (r₀′ the present +160), the solver
///    gets (a, r(a)). Else if |r₀′| > |r(b)|, the solver gets (b, r(b)).
/// 3. The bisection of [L, R] evaluates at L and at R again (into r(a) and r(b)). Then, with p the last midpoint (x
///    at the start), a maximum of 40 times: the midpoint q = (L + R)·0.5 becomes x (+152). If acc > |q − p|, the
///    function evaluates at q and stops. Else it evaluates at q, keeps the best pair, and q becomes L if
///    r(a)·r(q) > 0 (`ja`), else R. At the end, if |r(q)| is more than the smallest |r|, the solver gets the best pair.
fn bracket_search(si: &mut impl Nr1Interface, solver: &mut Newton1d, acc: f64) {
    let (lo, hi) = (solver.lower, solver.upper);
    let x = solver.x;
    let mut best = (solver.x, solver.residual);
    let mut d = 0.0;
    let mut r0 = solver.residual;
    si.data(&mut r0, &mut d, x);
    solver.residual = r0;
    let mut a = if lo > x - acc { lo } else { x - acc };
    let mut b = if hi < x + acc { hi } else { x + acc };
    let (mut ra, mut rb) = (0.0, 0.0);
    si.data(&mut ra, &mut d, a);
    si.data(&mut rb, &mut d, b);
    // The flags ebx (down) and ebp (up) of the disassembly. The original sets ebx before its first read.
    let (mut down, mut up) = (false, true);
    let mut steps = 0;
    let mut next = Bracket::Compare;
    let (left, right) = loop {
        next = match next {
            // 0x747bd8: the compare of the two residuals.
            Bracket::Compare if rb.abs() > ra.abs() => {
                down = true;
                a += (a - b) * BRACKET_GROWTH;
                if !crate::branch::jb(lo, a) {
                    a = lo;
                    down = false;
                }
                si.data(&mut ra, &mut d, a);
                if best.1.abs() > ra.abs() {
                    best = (a, ra);
                }
                if !si.solved_low(ra) {
                    down = false;
                }
                if 0.0 > ra * solver.residual {
                    break (a, x);
                }
                Bracket::Count
            }
            // 0x748181: ebx := ebp, then the up step.
            Bracket::Compare if up => {
                down = true;
                Bracket::Up
            }
            // 0x747d68: with the up flag clear, the loop counts to 50 with no change.
            Bracket::Compare | Bracket::Final => Bracket::Final,
            // 0x747dd4: the up step.
            Bracket::Up => {
                up = true;
                b += (b - a) * BRACKET_GROWTH;
                if !crate::branch::jb(b, hi) {
                    b = hi;
                    up = false;
                }
                si.data(&mut rb, &mut d, b);
                if best.1.abs() > rb.abs() {
                    best = (b, rb);
                }
                if !si.solved_low(rb) {
                    up = false;
                }
                if 0.0 > rb * solver.residual {
                    break (x, b);
                }
                Bracket::Count
            }
            // 0x747cd6: the counter, then the down flag, then the up flag (0x747dc0).
            Bracket::Count => {
                steps += 1;
                if steps == BRACKET_STEPS {
                    Bracket::Final
                } else if down {
                    Bracket::Compare
                } else if up {
                    Bracket::Up
                } else {
                    Bracket::Final
                }
            }
        };
        if next == Bracket::Final {
            // 0x747d80: the end of the search with no sign change.
            let r = solver.residual.abs();
            if r > ra.abs() {
                (solver.x, solver.residual) = (a, ra);
            } else if r > rb.abs() {
                (solver.x, solver.residual) = (b, rb);
            }
            return;
        }
    };
    bisection(si, solver, best, left, right, acc);
}

/// The states of the loop of [`bracket_search`]: the labels of the disassembly.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Bracket {
    /// 0x747bd8, the compare of |r(b)| and |r(a)|, and a down step
    Compare,
    /// 0x747dd4, an up step
    Up,
    /// 0x747cd6, the counter after a step
    Count,
    /// 0x747d80, the end with no sign change
    Final,
}

/// The bisection of [`bracket_search`] (0x747eb6): [`left`, `right`] has a change of the sign of the residual.
/// O(k) evaluations of `si`, a maximum of 42.
fn bisection(
    si: &mut impl Nr1Interface,
    solver: &mut Newton1d,
    mut best: (f64, f64),
    mut left: f64,
    mut right: f64,
    acc: f64,
) {
    let mut d = 0.0;
    let (mut ra, mut rb) = (0.0, 0.0);
    si.data(&mut ra, &mut d, left);
    // The original writes r(R) into a local value that the bisection does not read again.
    si.data(&mut rb, &mut d, right);
    let mut previous = solver.x;
    // The smallest |r| of the last step (xmm5 at 0x748160).
    let mut smallest = best.1.abs();
    for _ in 0..BISECTION_STEPS {
        let mid = (left + right) * 0.5;
        solver.x = mid;
        smallest = best.1.abs();
        let stop = acc > (mid - previous).abs();
        let mut r = solver.residual;
        si.data(&mut r, &mut d, mid);
        solver.residual = r;
        if stop {
            // 0x747d10: the evaluation at the last midpoint, then the best pair if it is better.
            if r.abs() > smallest {
                (solver.x, solver.residual) = best;
            }
            return;
        }
        if smallest > r.abs() {
            best = (mid, r);
            smallest = r.abs();
        }
        if ra * r > 0.0 {
            ra = r;
            left = mid;
        } else {
            right = mid;
        }
        previous = mid;
    }
    // 0x748160: after 40 midpoints.
    if solver.residual.abs() > smallest {
        (solver.x, solver.residual) = best;
    }
}

/// The data of the tangent point of a spline in a direction: `DCM2_para_line_data` (vtable 0xd97980, a
/// `DCM2_parasolve_NR1D`), the interface of the 1-D Newton solve of [`parametric_projected_line`].
///
/// The slots 0, 1, 4, 6, 8 thru 12 are the same as in [`ParaPointData`]. The slots 2, 3, 7, and 13 are different, and
/// slot 5 (`NR1_solved_at_g1_dcon`, 0x76ed10) is for a discontinuity, which a spline does not have in the port.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct ParaLineData<'a> {
    /// The curve (+8)
    pub curve: BondGeometry<'a>,
    /// The direction D of the line (+40). The point of the line (+24) is not read on the path of the port.
    pub direction: Vec2,
    /// The globals of the curve: A (manager +96), ε₁₀ (manager +104), and Lg (g2 +88)
    pub globals: BondGlobals,
}

impl Nr1Interface for ParaLineData<'_> {
    /// `DCM2_parasolve_NR1D::NR1_data(r, d, x)` (0x76e870) and `DCM2_para_line_data::get_data` (0x76f730) with the
    /// curve data at x and the side `DCM_PN_DEFAULT`: r = D × T and d = D × T′ (`D3U_vec2::operator*`), with T and T′ of
    /// [`parametric_derivatives`]. The clone 0x76f260 writes T′ through its last pointer. The result is `true`.
    /// O(p²) in the degree.
    fn data(&mut self, r: &mut f64, d: &mut f64, x: f64) -> bool {
        let e = parametric_derivatives(&self.curve, x, PN_DEFAULT, &self.globals);
        *r = self.direction.cross(e.tangent);
        *d = self.direction.cross(e.tangent_derivative);
        true
    }

    /// `DCM2_para_line_data::NR1_solved(r)` (0x784a50): ε₁₀ > |r|.
    fn solved(&self, r: f64) -> bool {
        self.globals.epsilon > r.abs()
    }

    /// `DCM2_para_line_data::NR1_solved_low(r)` (0x784a70): A > |r|.
    fn solved_low(&self, r: f64) -> bool {
        self.globals.angular > r.abs()
    }

    /// `DCM2_parasolve_NR1D::NR1_max_step` (0x76d3d0): π/2 only for the type 3, thus no maximum for a spline.
    fn max_step(&self) -> Option<f64> {
        None
    }

    /// `DCM2_parasolve_NR1D::NR1_bounds` (0x76d3b0): slot 199 of the curve, the bounds of its parametric limits.
    fn limits(&self) -> Nr1Limits {
        self.curve.nr1_curve_limits()
    }

    /// `DCM2_parasolve_NR1D::geom` (0x2e1430): the curve, with the parametric accuracy of its limits.
    fn geometry(&self) -> Option<Nr1Geometry> {
        Some(Nr1Geometry {
            kind: self.curve.kind,
            accuracy: self.curve.spline_limits().accuracy(self.globals.epsilon),
        })
    }

    /// `DCM2_para_line_data::NR1_zero_deriv_tolerance(&tol)` (0x784a90): ε₁₀ (manager +104), and the result 1.
    fn zero_deriv_tolerance(&self) -> Option<f64> {
        Some(self.globals.epsilon)
    }

    /// `DCM2_newtraph_1D::improve_solution()` (0x747980): [`improve_curve_solution`]. O(p²) in the degree.
    ///
    /// Measured in step 357 of `x2_comsol_spline`: the step 1 at the lower limit, and no bracket search at x =
    /// 0.13118174322832354.
    fn improve_solution(&mut self, solver: &mut Newton1d) {
        let (curve, globals) = (self.curve, self.globals);
        improve_curve_solution(self, &curve, &globals, solver);
    }

    /// The `DCM2_gen_bound_handler` of a parametric curve with discontinuities (slot 199 of the curve). O(1).
    fn gen_bounds(&self) -> Option<GenBounds<'_>> {
        GenBounds::of(&self.curve, &self.globals)
    }

    /// `DCM2_para_line_data::get_data(&r, &d, c)` (0x76f730): r = D × T and d = D × T′ with the tangents of the curve
    /// data (the zero ε₁₀). O(1).
    fn curve_data_residual(&mut self, c: &CurveData) -> Option<(bool, f64, f64)> {
        let (tangent, tangent_derivative) = c.tangents(self.globals.epsilon);
        Some((
            true,
            self.direction.cross(tangent),
            self.direction.cross(tangent_derivative),
        ))
    }

    /// `DCM2_para_line_data::NR1_solved_at_g1_dcon` (0x76ed10).
    ///
    /// # Panics
    ///
    /// Always: the discontinuity checker comes with task CB.P.
    fn solved_at_g1_dcon(&mut self) -> Option<bool> {
        panic!("DCM2_para_line_data::NR1_solved_at_g1_dcon (0x76ed10) comes with task CB.P")
    }
}

/// `DCM2_parametric_projected_line(q, D, t, g, &P, &t′, nr_info)` (0x77da90) of a spline: the parameter of the point of
/// the curve where the tangent is parallel to the direction D, from the start parameter t. The result is the success,
/// the point, and the parameter. O(k) in the iterations of the solve, a maximum of 40.
///
/// The 1-D Newton solve (`run_solver` with the option 10120 and `mode`, the mode +64 of the `nr_info`, or 1 with no
/// `nr_info`) of [`ParaLineData`]. A success gives P at the result (slot 61 with `true` and the side 2), with no read
/// of a discontinuity. A failure gives the point q of the line and the snapped parameter (slot 227) of t, which is t.
///
/// `gdb` measured the mode 0 of the `nr_info` in step 357 of `x2_comsol_spline`, and the bits of each residual and
/// each derivative of the solve.
///
/// # Panics
///
/// For the panics of [`Newton1d::run_solver`] and of the evaluator.
#[must_use]
pub fn parametric_projected_line(
    q: Vec2,
    direction: Vec2,
    t: f64,
    curve: &BondGeometry,
    globals: &BondGlobals,
    mode: i32,
) -> (bool, Vec2, f64) {
    let (ok, point, t, _) = projected_line_with_info(q, direction, t, curve, globals, mode);
    (ok, point, t)
}

/// [`parametric_projected_line`] with the `nr_info` of the solve ([`NrSolveInfo`]) as the fourth value. O(k) in the
/// iterations of the solve.
fn projected_line_with_info(
    q: Vec2,
    direction: Vec2,
    t: f64,
    curve: &BondGeometry,
    globals: &BondGlobals,
    mode: i32,
) -> (bool, Vec2, f64, NrSolveInfo) {
    let mut data = ParaLineData {
        curve: *curve,
        direction,
        globals: *globals,
    };
    let mut solver = Newton1d::default();
    let (ok, value) = solver.run_solver(
        &mut data,
        t,
        globals.minimize_help_parameter_change,
        mode,
        globals.angular,
        globals.epsilon,
    );
    let info = NrSolveInfo {
        status: solver.status,
        result: solver.result,
    };
    if !ok {
        return (false, q, t, info);
    }
    let t = value.unwrap_or(t);
    (true, solution_point(curve, globals, t), t, info)
}

/// The point of the solution `t` of `DCM2_parametric_projected_point` (0x77dc90) and of
/// `DCM2_parametric_projected_line` (0x77da90): `DCM2_nr_info::discontinuity` (0x74c430) gives null with no
/// discontinuity of the status 5 of slot 5 of the interface, thus slot 61 with only P, `transformed`, and the side
/// `DCM_PN_DEFAULT`. A parametric curve of the application asks the application for P only. O(p²) in the degree of a
/// spline.
fn solution_point(curve: &BondGeometry, globals: &BondGlobals, t: f64) -> Vec2 {
    if curve.kind == GeometryKind::PARAMETRIC {
        return curve
            .parametric_app_evaluator(&globals.view, t, true, PN_DEFAULT, super::parametric::POINT_ONLY)
            .point;
    }
    parametric_point(curve, &globals.view, t, PN_DEFAULT).0
}

/// The case of a line (the type 1) of `DCM2_parametric_turning_point(g, hg, line, hl, hg′, hl′, nr_info)` (0x781de0)
/// for a spline g. The result is the new help parameter hg′ and the new help vector hl′, or `None` for a failed solve.
/// O(k) in the iterations of the solve.
///
/// 1. D = slot 52 of the line with `(true, true)`, then q = slot 51 with `true`.
/// 2. [`parametric_projected_line`] from `parameter(true)` of hg. A failure gives the result 0, and hg′ and hl′ get
///    no value.
/// 3. hg′ gets `new_parameter(t)`. Then hl′ gets `new_vector` of `DCM2_ln_projected_point` (0x5c2d40) of
///    `vector(true)` of hg′: the point of the line nearest to the tangent point. The projection reads the line again
///    (slots 51 and 52), which a line with no cache logs.
///
/// hg′ gets the `unmapped` byte of hg. In `DCM2_dm_like_minimum_distance` hg′ is hg, and hl′ is hl. `mode` is the
/// solving mode of the `nr_info` (+64): 0 for a null `nr_info` and for the measured calls.
///
/// # Panics
///
/// For the panics of [`parametric_projected_line`] and [`help_parameter_point`].
#[must_use]
pub fn parametric_line_turning_point(
    curve: &BondGeometry,
    hg: &HelpParameter,
    line: &BondGeometry,
    globals: &BondGlobals,
    mode: i32,
) -> Option<(HelpParameter, HelpVector)> {
    line_turning_point_with_info(curve, hg, line, globals, mode).0
}

/// [`parametric_line_turning_point`] with the `nr_info` of the solve ([`NrSolveInfo`]) as the second value. O(k) in
/// the iterations of the solve.
pub(crate) fn line_turning_point_with_info(
    curve: &BondGeometry,
    hg: &HelpParameter,
    line: &BondGeometry,
    globals: &BondGlobals,
    mode: i32,
) -> (Option<(HelpParameter, HelpVector)>, NrSolveInfo) {
    let ctx = &globals.view;
    let direction = line.line_direction(ctx, true, true);
    let q = line.line_base_point(ctx);
    let (ok, _, t, info) = projected_line_with_info(q, direction, hg.parameter(ctx.state, true), curve, globals, mode);
    if !ok {
        return (None, info);
    }
    let mut hg_out = HelpParameter::new(hg.unmapped);
    hg_out.new_parameter(t, curve.spline_limits(), globals.epsilon);
    let mut hl_out = HelpVector::default();
    hl_out.new_vector(crate::system::compute::ln_projected_point(
        help_parameter_point(curve, &hg_out, ctx),
        line,
        ctx,
    ));
    (Some((hg_out, hl_out)), info)
}

/// The line case of `DCM2_parametric_normal_tp(curve, hc, line, hl, hc′, hl′, nr)` (0x783620) for a spline, a conic,
/// a parametric curve, or an offset curve: the help parameter hc′ and the help vector hl′ of a NORMAL between the curve
/// and the line, or `None` for a failed solve (the original gives 0 and writes no help point). `limits` are the
/// parametric limits of the curve (slot 66). O(k) in the iterations of the solves.
///
/// With t₀ = `hc.parameter(true)` (slot 4):
///
/// 1. A locked hc (+28 or +32 is 1): hc′ gets `new_parameter(t₀)`, and hl′ gets `DCM2_ln_projected_point` (0x5c2d40)
///    of `hc′.vector(true)`.
/// 2. Else, with d the direction of the line (slot 52 with `(true, true)`), n = (d.y, −d.x), and q the base point of
///    the line (slot 51): [`parametric_projected_line`] of q and n from t₀, with the mode 0 of the local `nr_info`. A
///    failure gives `None`. A success at t: hc′ gets `new_parameter(t)`, and hl′ gets the projection of
///    `hc′.vector(true)` onto the line.
/// 3. The label 20: if L ≤ |hc′.vector(true) − hl′| (`comisd` with `jbe`), `has_linear_section(curve, hc′, hl′)`
///    (0x77df80): [`parametric_projected_point`] of hl′ from `hc′.parameter(true)` gives t₂. A success with L >
///    |hl′ − P(t₂)| and a straight curve from `hc′.parameter(true)` to t₂ (`zero_curvature_section`, 0x5d5b10) gives hc′
///    `set_value(t₂)` (slot 30). The line has no linear section. The result of the original is 1.
///
/// The argument `out` is the help parameter hc′ before the call, which keeps its other fields. In `get_help_points`
/// (0x73fa20), hc′ is hc and hl′ is hl. In `l_pa_normal_satisfied` (0x741030), hc′ is a new help parameter.
///
/// Measured with `gdb` at the return of 0x783620 in the wide sessions of the seeds 256 and 1075 (size 30, a line
/// and a spline, option 10290 at 0): the base of hc′ `0x3FE14E3E29F20970` and hl′ (`0x4007EA1E46EB6ADF`,
/// `0x3FE928F7290FC3BD`) in 256, and `0x3FD002F2CC3B20FB` with (`0x400FE2F043AC6C6E`, `0x3FEB2A0F10C4207D`) in
/// 1075, as the port.
///
/// # Panics
///
/// For the panics of the solves and of the evaluators.
#[must_use]
pub fn parametric_line_normal_tp(
    curve: &BondGeometry,
    hc: &HelpParameter,
    line: &BondGeometry,
    limits: ParametricLimits,
    globals: &BondGlobals,
    out: HelpParameter,
) -> Option<(HelpParameter, Vec2)> {
    use crate::system::compute::ln_projected_point;
    let ctx = &globals.view;
    let state = ctx.state;
    let t0 = hc.parameter(state, true);
    let mut out = out;
    if hc.locked() {
        out.new_parameter(t0, limits, globals.epsilon);
    } else {
        let d = line.line_direction(ctx, true, true);
        let n = Vec2::new(d.y, -d.x);
        let q = line.line_base_point(ctx);
        let (ok, _, t) = parametric_projected_line(q, n, t0, curve, globals, 0);
        if !ok {
            return None;
        }
        out.new_parameter(t, limits, globals.epsilon);
    }
    let hl = ln_projected_point(help_parameter_point(curve, &out, ctx), line, ctx);
    let on_curve = help_parameter_point(curve, &out, ctx);
    if jbe(globals.linear, (on_curve - hl).length().abs())
        && let Some(t2) = has_linear_section(curve, &out, hl, globals)
    {
        out.set_value(state, t2);
    }
    Some((out, hl))
}

/// `has_linear_section(curve, hc, q, mg, &t)` (0x77df80, the part of `DCM2_parametric_normal_tp` after the test of the
/// label 20): the parameter t₂ if the curve has a straight section from `hc.parameter(true)` to t₂, else `None`. O(k)
/// in the iterations of the projection.
///
/// [`parametric_projected_point`] of `q` from `hc.parameter(true)` gives P and t₂. A failure gives `None`. L ≤ |q − P|
/// (`comisd` with `jbe`, L of the manager globals +88) gives `None`. Else the result is t₂ if
/// `DCM2_g_misc::zero_curvature_section(curve, hc.parameter(true), t₂)` (0x5d5b10) is `true`. The caller writes t₂ with
/// slot 30 (`set_value`) of hc.
///
/// # Panics
///
/// For the panics of the projection and of `zero_curvature_section`.
#[must_use]
pub fn has_linear_section(curve: &BondGeometry, hc: &HelpParameter, q: Vec2, globals: &BondGlobals) -> Option<f64> {
    let state = globals.view.state;
    let (ok, p, t2) = parametric_projected_point(q, hc.parameter(state, true), curve, globals);
    let section = ok
        && !jbe(globals.linear, (q - p).length().abs())
        && super::points_lines::pp_lpa::zero_curvature_section(curve, hc.parameter(state, true), t2, globals);
    section.then_some(t2)
}

/// `BH_bracket_parameter` of the limits of a curve in `DCM2_newtraph_1D::initialise` (0x7468e0): the bounds of the
/// solver become lo and hi. The result is `false` if x moves to a bound. O(1).
///
/// `gdb` measured the bounds 0 and 1 in `check_parameters` for the spline of `b3_comsol_spline`. In the add of the
/// COINCIDENT 31 of `x2_comsol_spline`, `gdb` measured the handler: a `DCM2_para_limits`, whose slot 7 is the base
/// `DCM2_limit_handler::BH_bracket_parameter` (0x2b9b00), not `DCM2_gen_bound_handler::BH_bracket_parameter`
/// (0x2bb1e0). The base gets the accuracy a of `BH_parameter_accuracy` (slot 11, 0x2b9c60: slot 187 of the curve). An
/// x more than hi + a (the first bound, `comisd` with `jbe`, thus a NaN stays) becomes hi, and else an x less than lo
/// − a becomes lo. The two give `false`.
///
/// The test application of the oracle gives the limits of a parametric curve as (min, max), thus hi is the minimum
/// and a parameter in the curve can be more than hi + a (measured in `cb_parametric_open`: the help parameter 1.2 of
/// the limits −2 and 2).
pub fn bracket_parameter(solver: &mut Newton1d, lo: f64, hi: f64, accuracy: f64) -> bool {
    (solver.lower, solver.upper) = (lo, hi);
    if !crate::branch::jbe(solver.x, hi + accuracy) {
        solver.x = hi;
        return false;
    }
    if lo - accuracy > solver.x {
        solver.x = lo;
        return false;
    }
    true
}

/// `DCM2_parametric_projected_point(p, t, g, &P, &t′, nr_info)` (0x77dc90) of a spline: the parameter of the point of
/// the curve nearest to p, from the start parameter t. The result is the success, the point, and the parameter. O(k)
/// in the iterations of the solve, a maximum of 40.
///
/// The 1-D Newton solve (`run_solver` with the option 10120 and the mode 0 of the `nr_info`) of [`ParaPointData`]. A
/// success gives P at the result (slot 61 with `true` and the side 2), because a spline has no discontinuity in the
/// `nr_info`. A failure gives p and the snapped parameter (slot 227) of t, which is t.
///
/// # Panics
///
/// For the panics of [`Newton1d::run_solver`] and of the evaluator.
#[must_use]
pub fn parametric_projected_point(p: Vec2, t: f64, curve: &BondGeometry, globals: &BondGlobals) -> (bool, Vec2, f64) {
    let (ok, point, t, _) = projected_point_in_mode(p, t, curve, globals, 0);
    (ok, point, t)
}

/// [`parametric_projected_point`] of a spline or an ellipse with an `nr_info` of the caller with the solving mode 0:
/// the fourth value is the `nr_info` of the solve ([`NrSolveInfo`]). An ellipse has no discontinuity, and its solve
/// has the maximum step π/2 and the default bounds. O(k) in the iterations of the solve.
///
/// # Panics
///
/// As [`parametric_projected_point`].
#[must_use]
pub fn parametric_projected_point_with_info(
    p: Vec2,
    t: f64,
    curve: &BondGeometry,
    globals: &BondGlobals,
) -> (bool, Vec2, f64, NrSolveInfo) {
    projected_point_in_mode(p, t, curve, globals, 0)
}

/// The two fields of the `nr_info` of a 1-D solve that `DCM2_dm_relax_parameter` (0x391ac0) reads after a failed
/// projection. `DCM2_parametric_projected_point` (0x77dc90) copies the `nr_info` of its `DCM2_newtraph_1D` (the solver
/// +56) into the `nr_info` of the caller. Thus +8 of the `nr_info` is the status of the solver (+64), and +48 is the
/// result of the solver (+104). The constructor of the solver (0x7475a0) writes 1 into +60, thus +4 of the `nr_info`
/// is 1 after each projection.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct NrSolveInfo {
    /// The status of the solver (+64): 7 and 8 are a second step past the lower and the upper limit
    pub status: i32,
    /// The result of the solver (+104): the limit of the curve for the statuses 7 and 8
    pub result: f64,
}

/// [`parametric_projected_point`] with the solving mode `mode` of the `nr_info` (+64). A null `nr_info` gives 0. The
/// fourth value is the `nr_info` of the solve ([`NrSolveInfo`]). O(k) in the iterations of the solve.
fn projected_point_in_mode(
    p: Vec2,
    t: f64,
    curve: &BondGeometry,
    globals: &BondGlobals,
    mode: i32,
) -> (bool, Vec2, f64, NrSolveInfo) {
    let mut data = ParaPointData {
        curve: *curve,
        point: p,
        globals: *globals,
    };
    let mut solver = Newton1d::default();
    let (ok, value) = solver.run_solver(
        &mut data,
        t,
        globals.minimize_help_parameter_change,
        mode,
        globals.angular,
        globals.epsilon,
    );
    let info = NrSolveInfo {
        status: solver.status,
        result: solver.result,
    };
    if !ok {
        return (false, p, t, info);
    }
    let t = value.unwrap_or(t);
    (true, solution_point(curve, globals, t), t, info)
}

/// The test of the apply state in `DCM2_dm_relax_parameter` (0x391ac0, at 0x391fcf thru 0x392146) after a parametric
/// turning point: `true` for the states 2, 5, 6, 12, and 13 (the table `CSWTCH.600` at 0xb8dc60 for the states 2 thru
/// 13) and for the states 7, 8, and 9. In these states a failed solve gives the help parameter of the curve, and the
/// limit of the statuses 7 and 8 has no effect. O(1).
#[must_use]
pub const fn relax_keeps_help_parameter(state: i32) -> bool {
    matches!(state, 2 | 5..=9 | 12 | 13)
}

/// The result of `DCM2_dm_relax_parameter` (0x391ac0) after a failed parametric turning point with the `nr_info`
/// `info`: the limit of the curve (+48 of the `nr_info`, `[rbp-0x60]` at 0x392161) for the statuses 7 and 8 of the
/// solve in a state that [`relax_keeps_help_parameter`] does not accept. Else `help`, the help parameter of the curve
/// (the snapped parameter, slot 227, which has no effect for a spline). The result of the function stays `false`.
/// O(1).
#[must_use]
pub fn failed_relax_parameter(state: i32, info: NrSolveInfo, help: f64) -> f64 {
    if !relax_keeps_help_parameter(state) && matches!(info.status, 7 | 8) {
        info.result
    } else {
        help
    }
}

/// The index of the end `first` of the dimension data: +32 (end 0) for the first end, +40 (end 1) for the other.
const fn end_index(first: bool) -> usize {
    if first { 0 } else { 1 }
}

/// `DCM2_dim_end::dm_help_point(g, hp)` (0x38c340) for the end with a help parameter of a spline: `hp` gets
/// `new_parameter(parameter(true))` of the help object of the end, in the limits of the spline. The result is `true`
/// if the end is locked. O(1).
///
/// # Panics
///
/// If the end has no help parameter.
pub(crate) fn spline_end_help_point(
    data: &DimensionData,
    first: bool,
    hp: &mut HelpParameter,
    limits: ParametricLimits,
    globals: &BondGlobals,
) -> bool {
    let Some(end) = data.parameters[end_index(first)] else {
        panic!("dm_help_point (0x38c340) of a spline end with no help parameter comes with task G.7")
    };
    hp.new_parameter(end.help.parameter(globals.view.state, true), limits, globals.epsilon);
    end.help.locked()
}

/// `DCM2_dm_relax_parameter(&t, first, curve, data, other, nr)` (0x391ac0) for a spline curve with a help parameter
/// at the end `first` and a point, a line, or a circle at the other end. The result is the success and t.
/// O(k) in the iterations of the projection.
///
/// 1. The two ends write the help points (`dm_help_point`).
/// 2. The type bit 0x20 of a spline is in the mask 0xD0070, thus `DCM2_parametric_turning_point` (0x781de0) runs with
///    a new `nr_info`. Its case of a point: the help vector of the point gets the point (slot 50 with `true`), then
///    [`parametric_projected_point`] from `parameter(true)` of the help point of the curve writes the new help
///    parameter with `new_parameter`. Its case of a line: [`parametric_line_turning_point`]. Its case of a circle:
///    `parametric_circle_turning_point` with the help vector of the circle end.
/// 3. A success gives `parameter(true)` of the new help parameter. The `nr_info` of the solve has +4 = 1 and +8 = 2
///    (measured in the state 11 for a point, and in the 9 calls of `DCM2_r_l_pa` of `x2_comsol_spline` for a line),
///    and the decompiled exit `LABEL_44` follows for each state, because the solve has no status 5 (the bounds of a
///    spline do not accept an action). A failure gives `false` and t of [`failed_relax_parameter`]: the limit of
///    the curve for the statuses 7 and 8 of the `nr_info` in some states, else `parameter(true)` of the help point of
///    the curve (`LABEL_33` and `LABEL_66`).
///
/// # Panics
///
/// For an end of the curve with no help point (the near point paths, task G.7), for the type 18
/// (`DCM2_parametric_normal_tp`, task B.3), for an other end that is not a point, a line, or a circle, and for the
/// panics of the
/// solves.
#[must_use]
pub fn dm_relax_parameter(
    data: &DimensionData,
    first: bool,
    curve: &BondGeometry,
    other: &BondGeometry,
    globals: &BondGlobals,
) -> (bool, f64) {
    dm_relax_parameter_in_mode(data, first, curve, other, globals, 0)
}

/// [`dm_relax_parameter`] with the solving mode `mode` of the `nr_info` of the caller (+64, copied into the
/// `nr_info` of the turning point). A null `nr_info` gives 0. O(k) in the iterations of the solve.
///
/// A failed solve gives `false` and t of [`failed_relax_parameter`]: the limit of the curve for the statuses 7 and 8
/// of the solve outside the states of [`relax_keeps_help_parameter`], else `parameter(true)` of the help point of the
/// curve (the exits `LABEL_33` and `LABEL_66` with `snapped_parameter`, slot 227, which has no effect for a spline).
/// `gdb` measured the limit in the CAD seed 27098: the projection of the point (1.6104160258340334,
/// 2.2685174156086059) from t = 0.7 fails, and `DCM2_dim_end::set_help_parameter` of `t_p_pa` gets 1.0.
///
/// # Panics
///
/// For the panics of [`dm_relax_parameter`] other than the failed solve.
#[must_use]
pub fn dm_relax_parameter_in_mode(
    data: &DimensionData,
    first: bool,
    curve: &BondGeometry,
    other: &BondGeometry,
    globals: &BondGlobals,
    mode: i32,
) -> (bool, f64) {
    let (ok, t, _) = dm_relax_parameter_with_info(data, first, curve, other, globals, mode);
    (ok, t)
}

/// [`dm_relax_parameter_in_mode`] with the `nr_info` of the caller as the third value: the 1-D solve of the turning
/// point copies its `nr_info` into it (refer to [`NrSolveInfo`]). Measured with `gdb` at `set_parametric_end`
/// (0x409820) in the CAD model of the seed 570: +4 is 1, +8 is the status of the solve, +32 is the curve, and +48 is
/// the result of the solve. O(k) in the iterations of the solve.
///
/// # Panics
///
/// As [`dm_relax_parameter`].
#[must_use]
pub fn dm_relax_parameter_with_info(
    data: &DimensionData,
    first: bool,
    curve: &BondGeometry,
    other: &BondGeometry,
    globals: &BondGlobals,
    mode: i32,
) -> (bool, f64, NrSolveInfo) {
    let state = globals.view.state;
    let limits = curve.spline_limits();
    let unmapped = data.parameters[end_index(first)].is_some_and(|e| e.help.unmapped);
    let mut he = HelpParameter::new(unmapped);
    assert!(
        help_point_available_at(data, first, curve.kind),
        "DCM2_dm_relax_parameter (0x391ac0) of a spline end with no help point comes with task G.7"
    );
    spline_end_help_point(data, first, &mut he, limits, globals);
    // The help point of the other end (`dm_help_point`, 0x38c340) is not read in the case of a point. Its asserts give
    // the stops. The COINCIDENT of a spline end and a member point of a set (`make_para_point_coi`, 0x25f690) has a
    // help vector at the point end.
    let other_help = super::ellipse::dim_end_help_point(data, !first, other, globals);
    assert!(
        data.kind.0 != 18,
        "DCM2_parametric_normal_tp in DCM2_dm_relax_parameter (0x391ac0) of a spline comes with task B.3"
    );
    let failed = |info: NrSolveInfo| {
        let t = failed_relax_parameter(state.0, info, he.parameter(state, true));
        (false, t, info)
    };
    if other.kind == GeometryKind::LINE {
        return match line_turning_point_with_info(curve, &he, other, globals, mode) {
            (Some((he_out, _)), info) => (true, he_out.parameter(state, true), info),
            (None, info) => failed(info),
        };
    }
    if matches!(other.kind.0, 2 | 12) {
        let t0 = he.parameter(state, true);
        return match parametric_circle_turning_point(curve, t0, other, &other_help, globals, mode) {
            (Some((t, _)), info) => {
                let mut he_out = HelpParameter::new(he.unmapped);
                he_out.new_parameter(t, limits, globals.epsilon);
                (true, he_out.parameter(state, true), info)
            }
            (None, info) => failed(info),
        };
    }
    assert!(
        other.kind == GeometryKind::POINT,
        "DCM2_parametric_turning_point (0x781de0) of a spline and the geometry type {} comes with task B.3",
        other.kind.0
    );
    let mut he_out = HelpParameter::new(he.unmapped);
    let mut hp_out = HelpVector::default();
    hp_out.new_vector(other.value(&globals.view));
    let p = hp_out.vector(state, true);
    let (ok, _, t, info) = projected_point_in_mode(p, he.parameter(state, true), curve, globals, mode);
    if !ok {
        return failed(info);
    }
    he_out.new_parameter(t, limits, globals.epsilon);
    (true, he_out.parameter(state, true), info)
}

/// The four help points of `relaxed_hps` (0x6fbcb0) with a spline at one end: the help parameter and the help vector
/// of the ends, the help parameter and the help vector of the turning point, and the result of the turning point.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct SplineRelaxedHps {
    /// The help parameter of the end of the spline (h1 or h2)
    pub spline: HelpParameter,
    /// The help vector of the other end (h2 or h1)
    pub other: HelpVector,
    /// The help parameter of the turning point on the spline (h3 or h4)
    pub spline_out: HelpParameter,
    /// The help vector of the turning point on the other geometry (h4 or h3)
    pub other_out: HelpVector,
    /// The result of `DCM2_parametric_turning_point` (0x781de0)
    pub ok: bool,
}

/// `relaxed_hps(data, g1, g2, h1, h2, h3, h4)` (0x6fbcb0) of `DCM2_d_node::model_satisfied` with a spline at the end
/// `spline_first` (end 0 if `true`) and a point, a line, or a circle at the other end. O(k) in the iterations of the
/// projection.
///
/// A parametric curve of the application (the type 4) and a conic (5) take the same path: the help points of the
/// mask 0x3C0078 are help parameters, and `DCM2_gm_turning_point` sends the three types to
/// `DCM2_parametric_turning_point`. Only the evaluations of the curve differ ([`help_parameter_point`] and
/// [`curve_tangent`]).
///
/// 1. `DCM2_dim_end::dm_help_point` (0x38c340) of end 0, then of end 1. The end of the spline gets `new_parameter` of
///    the parameter of its help object, and the result 1. The other end gets its help vector, or `value(true)` with
///    the result 0.
/// 2. An other end with the result 0 gets `DCM2_gm_projected_point` of `vector(true)` of the help parameter.
/// 3. `DCM2_gm_turning_point` goes to `DCM2_parametric_turning_point(spline, hs, other, ho, hs′, ho′, null)` (0x781de0)
///    with the spline first (`point_turning_point`, the case 1 of a line, and `circle_turning_point` call it again in
///    this order), with a new `nr_info` of the mode 0:
///    - A point: ho′ gets the point (slot 50 with `true`), and [`parametric_projected_point`] of `vector(true)` of ho′
///      from `parameter(true)` of hs gives t. hs′ gets `new_parameter(t)`, also for a failed projection.
///    - A line: [`parametric_line_turning_point`]. A failure writes no help point.
///    - A circle with the centre c and the radius r (slots 53 and 54): [`parametric_projected_point`] of c gives P and
///      t, and hs′ gets `new_parameter(t)`. With v = c − P, if L > |v|, v becomes (P′.y, −P′.x) with P′ the first
///      derivative at t (slot 61 with `true`, the side 2, and P′ only, [`curve_tangent`]). With u = `D3U_normalise(v)`, q1 = c + r·u and q2 =
///      2·c − q1. ho′ gets q2 if |q1 − w| > |q2 − w|, else q1, with w = `vector(true)` of ho. A failure writes no help
///      point.
///
/// # Panics
///
/// For an end of the spline with no help parameter (`DCM2_help_parameter::new_vector`, task B.3), for a NORMAL
/// (`DCM2_parametric_normal_tp`, 0x783620), for an other end that is not a point, a line, or a circle (task B.3), and
/// for the panics of the help points and of the solves.
#[must_use]
pub fn spline_relaxed_hps(
    data: &DimensionData,
    spline_first: bool,
    spline: &BondGeometry,
    other: &BondGeometry,
    globals: &BondGlobals,
) -> SplineRelaxedHps {
    let ctx = &globals.view;
    let state = ctx.state;
    let limits = spline.spline_limits();
    let (is, io) = if spline_first { (0, 1) } else { (1, 0) };
    assert!(
        data.parameters[is].is_some(),
        "DCM2_help_parameter::new_vector in relaxed_hps (0x6fbcb0) of a spline end comes with task B.3"
    );
    // `DCM2_gm_normal_tp` (0x5d0780) of a point first is `point_turning_point`, which goes to the turning point of the
    // spline as `DCM2_gm_turning_point` does.
    let normal =
        data.kind == crate::model::kinds::ConstraintKind::NORMAL && (spline_first || other.kind != GeometryKind::POINT);
    assert!(
        !normal || matches!(other.kind.0, 0 | 1 | 2 | 12),
        "DCM2_parametric_normal_tp (0x783620) of relaxed_hps (0x6fbcb0) comes with task B.3"
    );
    assert!(
        !(normal && matches!(other.kind.0, 2 | 12)) || globals.accuracy > other.radius(ctx),
        "the circle case of DCM2_parametric_normal_tp (0x783620) of relaxed_hps (0x6fbcb0) with ellipse_normal_tp \
         (0x782540) and DCM2_pa_ell_ntp_data comes with task B.3"
    );
    assert!(
        matches!(other.kind.0, 0 | 1 | 2 | 12),
        "DCM2_parametric_turning_point (0x781de0) of relaxed_hps (0x6fbcb0) with the geometry type {} comes with task \
         B.3",
        other.kind.0
    );
    // `DCM2_help_point(g, false)` (0x61c740): the new help points of `model_satisfied` are not unmapped.
    let mut hs = HelpParameter::new(false);
    let mut ho = HelpVector::default();
    for i in 0..2 {
        if i == is {
            let _ = spline_end_help_point(data, spline_first, &mut hs, limits, globals);
        } else {
            ho = crate::construct::ellipse::dim_end_help_point(data, !spline_first, other, globals);
        }
    }
    if data.vectors[io].is_none() {
        let p = help_parameter_point(spline, &hs, ctx);
        ho.new_vector(crate::measure::dimension_points::gm_projected_point(p, other, globals).0);
    }
    let mut hs_out = HelpParameter::new(false);
    let mut ho_out = HelpVector::default();
    let t0 = hs.parameter(state, true);
    if normal {
        let ok = spline_normal_tp(spline, &hs, other, limits, &mut hs_out, &mut ho_out, globals);
        return SplineRelaxedHps {
            spline: hs,
            other: ho,
            spline_out: hs_out,
            other_out: ho_out,
            ok,
        };
    }
    let ok = match other.kind {
        GeometryKind::POINT => {
            ho_out.new_vector(other.value(ctx));
            let p = ho_out.vector(state, true);
            let (ok, _, t) = parametric_projected_point(p, t0, spline, globals);
            hs_out.new_parameter(t, limits, globals.epsilon);
            ok
        }
        GeometryKind::LINE => match parametric_line_turning_point(spline, &hs, other, globals, 0) {
            Some((s, o)) => {
                hs_out = HelpParameter { unmapped: false, ..s };
                ho_out = o;
                true
            }
            None => false,
        },
        _ => match parametric_circle_turning_point(spline, t0, other, &ho, globals, 0).0 {
            Some((t, q)) => {
                hs_out.new_parameter(t, limits, globals.epsilon);
                ho_out.new_vector(q);
                true
            }
            None => false,
        },
    };
    SplineRelaxedHps {
        spline: hs,
        other: ho,
        spline_out: hs_out,
        other_out: ho_out,
        ok,
    }
}

/// The case of a circle (the types 2 and 12) of `DCM2_parametric_turning_point(curve, hs, circle, hc, hs′, hc′, nr)`
/// (0x781de0), with t₀ = `hs.parameter(true)` and the solving mode `mode` of the `nr_info`. The result is the
/// parameter t for `new_parameter` of hs′ and the point for `new_vector` of hc′, or `None` for a failed projection
/// (the original then writes no help point), and the `nr_info` of the solve. O(k) in the iterations of the solve.
///
/// 1. [`parametric_projected_point`] of the centre c of the circle (slot 53 with `true`) from t₀ gives P and t.
/// 2. With v = c − P: if L (manager globals +88) is more than |v|, v becomes (P′.y, −P′.x), with P′ the first
///    derivative at t (slot 61 with `true` and the side 2, [`curve_tangent`]).
/// 3. With u = `D3U_normalise(v)` and r the radius (slot 54): q1 = c + r·u and q2 = 2·c − q1. The point is q2 if
///    |q1 − w| > |q2 − w| (`comisd` with `ja`, thus q1 for a NaN), else q1, with w = `hc.vector(true)`.
#[must_use]
pub(crate) fn parametric_circle_turning_point(
    curve: &BondGeometry,
    t0: f64,
    circle: &BondGeometry,
    hc: &HelpVector,
    globals: &BondGlobals,
    mode: i32,
) -> (Option<(f64, Vec2)>, NrSolveInfo) {
    let ctx = &globals.view;
    let c = circle.value(ctx);
    let (ok, p, t, info) = projected_point_in_mode(c, t0, curve, globals, mode);
    if !ok {
        return (None, info);
    }
    let mut v = c - p;
    if globals.linear > v.length() {
        let d = curve_tangent(curve, ctx, t);
        v = Vec2::new(d.y, -d.x);
    }
    let u = v.normalised();
    let q1 = c + u * circle.radius(ctx);
    let q2 = c * 2.0 - q1;
    let w = hc.vector(ctx.state, true);
    let near = (q2 - w).length();
    (Some((t, if (q1 - w).length() > near { q2 } else { q1 })), info)
}

/// `DCM2_parametric_normal_tp(spline, hs, other, ho, hs′, ho′, nr)` (0x783620) of `relaxed_hps` (0x6fbcb0) for a
/// spline and a point, a line, or a circle with a radius less than Lg (g2 globals +88). The result is the result of
/// the original (`false` for 0). O(k) in the iterations of the solves.
///
/// `DCM2_gm_normal_tp` (0x5d0780) comes here with the spline first in the two orders, except a point first: a line
/// first goes to its case 1, which calls the function again with the line second, and a circle first goes to
/// `circle_normal_tp` (0x5cf9d0), which calls it again with the spline first. With t₀ = `hs.parameter(true)`:
///
/// - A point (the case 0): ho′ gets the point (slot 50 with `true`).
/// - A circle with a radius r with Lg > r (the case 2 or 12): ho′ gets the centre (slot 53 with `true`).
/// - In these two cases (the label 16): [`parametric_projected_point`] of `ho′.vector(true)` from t₀ gives t, and hs′
///   gets `new_parameter(t)` (slot 8). A failed projection gives the result 0, after the writes.
/// - A line (the case 1): [`parametric_line_normal_tp`], which also does the test of the label 20.
///
/// The label 20 for a point and a circle: if L ≤ |hs′.vector(true) − ho′.vector(true)| (`comisd` with `jbe`), the
/// spline (the type 5) gets [`has_linear_section`] of `ho′.vector(true)`, and a section gives hs′ `set_value(t₂)`
/// (slot 30). The other end has no section. The result is 1.
///
/// # Panics
///
/// For the other types and for a circle with Lg ≤ r (the caller stops first), and for the panics of the solves.
fn spline_normal_tp(
    spline: &BondGeometry,
    hs: &HelpParameter,
    other: &BondGeometry,
    limits: ParametricLimits,
    hs_out: &mut HelpParameter,
    ho_out: &mut HelpVector,
    globals: &BondGlobals,
) -> bool {
    let ctx = &globals.view;
    let state = ctx.state;
    let t0 = hs.parameter(state, true);
    match other.kind {
        GeometryKind::LINE => match parametric_line_normal_tp(spline, hs, other, limits, globals, *hs_out) {
            Some((out, v)) => {
                *hs_out = out;
                ho_out.new_vector(v);
                true
            }
            None => false,
        },
        GeometryKind::POINT | GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE => {
            ho_out.new_vector(other.value(ctx));
            let q = ho_out.vector(state, true);
            let (ok, _, t) = parametric_projected_point(q, t0, spline, globals);
            hs_out.new_parameter(t, limits, globals.epsilon);
            if !ok {
                return false;
            }
            let p = help_parameter_point(spline, hs_out, ctx);
            if jbe(globals.linear, (p - q).length().abs())
                && let Some(t2) = has_linear_section(spline, hs_out, q, globals)
            {
                hs_out.set_value(state, t2);
            }
            true
        }
        kind => panic!(
            "DCM2_parametric_normal_tp (0x783620) of a spline and the geometry type {} is not in the port",
            kind.0
        ),
    }
}

/// `DCM2_help_parameter::vector(transformed)` (slot 3, 0x61c2d0) of a help parameter of a spline, a conic, or a
/// parametric curve: P at the parameter of `vector` ([`HelpParameter::vector_parameter`] with `true`: in the states 6
/// and 9 the parameter of slot 0 is not subtracted) with slot 61 (`true`, the side 2, and P only, [`curve_point`]).
/// O(p²) in the degree.
///
/// # Panics
///
/// For the panics of [`curve_point`].
#[must_use]
pub fn help_parameter_point(curve: &BondGeometry, help: &HelpParameter, ctx: &ViewContext) -> Vec2 {
    curve_point(curve, ctx, help.vector_parameter(ctx.state, true), PN_DEFAULT)
}

/// P at the parameter `t` of a parametric curve: slot 61 with `transformed`, the side `side`, and only the output P
/// (the two derivative pointers are null). A parametric curve of the application asks its evaluator only for P
/// (the log of the callback has no derivatives). The other types give P of [`parametric_point`]. O(p²) in the degree
/// of a spline.
///
/// # Panics
///
/// For the panics of [`parametric_point`].
#[must_use]
pub fn curve_point(curve: &BondGeometry, ctx: &ViewContext, t: f64, side: i32) -> Vec2 {
    if curve.kind == GeometryKind::PARAMETRIC {
        return curve
            .parametric_app_evaluator(ctx, t, true, side, super::parametric::POINT_ONLY)
            .point;
    }
    parametric_point(curve, ctx, t, side).0
}

/// P′ at the parameter `t` of a parametric curve: slot 61 with `transformed`, the side 2, and only the output P′ (the
/// pointers of P and P″ are null). `DCM2_parametric_turning_point` (0x781de0, the circle case) and `direction_at_hp`
/// (0x6f6ef0) make this call. A parametric curve of the application asks its evaluator only for P′. The other types
/// give P′ of [`parametric_point`]. O(p²) in the degree of a spline.
///
/// # Panics
///
/// For the panics of [`parametric_point`].
#[must_use]
pub fn curve_tangent(curve: &BondGeometry, ctx: &ViewContext, t: f64) -> Vec2 {
    if curve.kind == GeometryKind::PARAMETRIC {
        return curve
            .parametric_app_evaluator(ctx, t, true, PN_DEFAULT, [false, true, false])
            .first;
    }
    parametric_point(curve, ctx, t, PN_DEFAULT).1
}

/// `DCM2_get_dimension_points(g1, g2, data, root, h1, h2)` (0x38dea0) for a spline g1 with a help parameter at end 0
/// and a point g2 with no help object. The result is the result of the original (3, or 0 for a failed turning point
/// of [`spline_point_turning_points`]), the help parameter h1, and the help vector h2. O(p²) in the degree of the
/// spline.
///
/// 1. `DCM2_new_help_point` (0x61c610) gives a help parameter for the spline (with `unmapped` of end 0) and a help
///    vector for the point.
/// 2. The new help parameter is not locked, thus slot 15 of the data (`DCM2_dimension_data::help_parameter(true,
///    &t)`, 0x37fdf0) runs. With the manager globals byte +146 at 0, `frustum_dimension_parameter` (0x386340) gives t
///    = `parameter(true)` of the help object of end 0, and the bit 0 of the flag word +36 of the end as the result.
/// 3. With that bit, the new help parameter and h1 get `new_parameter(t)` in the limits of the spline.
/// 4. The two sides (slot 11 of the data) are 2, and only end 0 has a help point. The type bits of the point have the
///    mask 0x405. Thus h1 gets a copy of the new help parameter, and `DCM2_gm_projected_point` of P(t) onto the point
///    gives the point (slot 169), which does not fail. h2 gets it with `new_vector`, and the tangent test does not run.
///
/// Measured with `gdb` in `b3_comsol_spline` (the abort counts 246 and 692, the two clamped ends of the CP spline) and
/// in `x2_comsol_spline` (597): the two locked ends with the bit 0 of +36, with t = 0.0 and t = 1.0. The result −1 of
/// [`spline_point_correct_dimension_points`] is from reading only.
///
/// With the bit 0 of the flag word +36 of end 0 at 0, the new help parameter gets no parameter, and the function goes
/// to the decompiled label 42 ([`spline_point_turning_points`]).
///
/// A conic g1 takes the same path: its type bit 0x40 is also in the masks of the function, its sides are 2, and its
/// limits are 1 and 0. The implied COINCIDENT constraints of the ends of a conic (`add_implied_control_point_cois`)
/// reach this function in `DCM2_dm_update_help_points`.
///
/// # Panics
///
/// - For other types or other help points (task B.3), and if end 0 has no help parameter.
/// - For the panics of [`help_parameter_point`] and [`spline_point_turning_points`].
#[must_use]
pub fn spline_point_dimension_points(
    spline: &BondGeometry,
    point: &BondGeometry,
    data: &DimensionData,
    globals: &BondGlobals,
) -> (i32, HelpParameter, HelpVector) {
    assert!(
        matches!(
            spline.kind,
            GeometryKind::SPLINE | GeometryKind::CONIC | GeometryKind::PARAMETRIC
        ) && point.kind == GeometryKind::POINT
            && help_point_available_at(data, true, spline.kind)
            && !help_point_available_at(data, false, point.kind),
        "DCM2_get_dimension_points (0x38dea0) of the types {} and {} with these help points comes with task B.3",
        spline.kind.0,
        point.kind.0
    );
    let Some(end) = data.parameters[0] else {
        panic!("DCM2_get_dimension_points (0x38dea0) of a spline end with no help parameter comes with task G.7")
    };
    let ctx = &globals.view;
    if end.mask & 1 == 0 {
        return spline_point_turning_points(spline, point, data, globals);
    }
    let t = end.help.parameter(ctx.state, true);
    let mut h1 = HelpParameter::new(end.help.unmapped);
    h1.new_parameter(t, spline.spline_limits(), globals.epsilon);
    let w1 = help_parameter_point(spline, &h1, ctx);
    let (q, failed) = crate::measure::dimension_points::gm_projected_point(w1, point, globals);
    assert!(
        !failed,
        "a failed projection onto a point in DCM2_get_dimension_points (0x38dea0) comes with task B.3"
    );
    let mut h2 = HelpVector::default();
    h2.new_vector(q);
    (3, h1, h2)
}

/// The decompiled label 42 of `DCM2_get_dimension_points(g1, g2, data, root, h1, h2)` (0x38dea0) for a spline g1 with a
/// help parameter at end 0 that a solve did not write (the bit 0 of the flag word +36 is 0), and a point g2 with no
/// help object. The result is the result of the original (3, or 0 for a failed projection), the help parameter h1, and
/// the help vector h2. O(k) in the iterations of the projection.
///
/// 1. `DCM2_dm_help_point(g1, data, true, w1)` (0x38c5c0): the new help parameter w1 gets `new_parameter` of
///    `dimension_parameter(true)`, that is `parameter(true)` of the help object of end 0. For a help parameter the
///    result is always 1 (0x38c742 thru 0x38c75a). A locked end also writes 1 into +28 of w1, which no step reads.
/// 2. `DCM2_dm_help_point(g2, data, false, w2)`: end 1 has no help point, thus w2 gets `value(true)` of the point
///    (slot 169), and the result is 0.
/// 3. The results 1 and 0 give the projection of w1 onto the point: w2 gets `DCM2_gm_projected_point` of
///    `vector(true)` of w1 ([`help_parameter_point`]), with `new_vector`.
/// 4. `DCM2_gm_turning_point(g1, w1, g2, w2, h1, h2, null)` (0x5cf0e0): the type 5 goes to
///    `DCM2_parametric_turning_point` (0x781de0). Its case of a point: h2 gets the point (slot 50 with `true`), and
///    [`parametric_projected_point`] of `vector(true)` of h2 from `parameter(true)` of w1 gives t. h1 gets
///    `new_parameter(t)`, also for a failed projection. The point w2 of step 3 is not read.
/// 5. `find_help_points(g1, g2, root, h1, h2, 0)` (0x38a0b0): two ends with no radius give 3.
///
/// A failed projection makes `DCM2_gm_turning_point` give 0. Then h1 and h2 get `new_value` of w1 and w2 (slot 6,
/// 0x619be0 and 0x619ad0: the base gets `parameter(true)` or `vector(true)`), and the result is 0.
///
/// Measured with `gdb` in `x2_comsol_spline`: the 16 calls from `satisfied` of the COINCIDENT of a middle condition.
/// The two `DCM2_dm_help_point` calls give 1 and 0, `DCM2_gm_turning_point` gives 1, and `find_help_points` gives 3.
/// For the condition at 0.6447060189835317 (0x3FE4A16E8462322B), the point (1.6, 0.4) gives the same t and the same
/// point (0x3FF999999999999A, 0x3FD999999999999A). In the CAD model of the seed 25528, `gdb` measured a call from
/// `DCM2_correct_dimension_points` with the target 0: `DCM2_gm_turning_point` (0x38e309) gives 0, and thus
/// `DCM2_get_dimension_points` gives 0.
///
/// # Panics
///
/// For the panics of [`help_parameter_point`] and [`parametric_projected_point`].
#[must_use]
pub fn spline_point_turning_points(
    spline: &BondGeometry,
    point: &BondGeometry,
    data: &DimensionData,
    globals: &BondGlobals,
) -> (i32, HelpParameter, HelpVector) {
    let ctx = &globals.view;
    let state = ctx.state;
    let limits = spline.spline_limits();
    let unmapped = data.parameters[0].is_some_and(|e| e.help.unmapped);
    let mut w1 = HelpParameter::new(unmapped);
    let _ = spline_end_help_point(data, true, &mut w1, limits, globals);
    let mut w2 = HelpVector::default();
    w2.new_vector(point.value(ctx));
    let (q, _) =
        crate::measure::dimension_points::gm_projected_point(help_parameter_point(spline, &w1, ctx), point, globals);
    w2.new_vector(q);
    let mut h2 = HelpVector::default();
    h2.new_vector(point.value(ctx));
    let p = h2.vector(state, true);
    let (ok, _, t) = parametric_projected_point(p, w1.parameter(state, true), spline, globals);
    let mut h1 = HelpParameter::new(unmapped);
    if !ok {
        h1.new_value(&w1, state);
        let mut h2 = HelpVector::default();
        h2.new_vector(w2.vector(state, true));
        return (0, h1, h2);
    }
    h1.new_parameter(t, limits, globals.epsilon);
    (3, h1, h2)
}

/// `DCM2_correct_dimension_points(g1, g2, data, root, target, h1, h2)` (0x38f3c0) for a spline g1 with a help
/// parameter at end 0 and a point g2. The result is the result of the original and the help parameter of h1. O(p²) in
/// the degree of the spline.
///
/// The result 0 of [`spline_point_dimension_points`] (a failed turning point) goes to `check_ends` (`LABEL_18`). Else
/// the result is 3, thus s = 1.0 and e = |w1 − w2|·s, with `vector(true)` of the two help points. If L > |e − target|,
/// the result is 1. The two types have no radius (the mask 0x404), thus if L > |−e − target|, the result is −1. In the
/// two cases, h1 gets the help parameter of the dimension points. Each compare is `comisd` with `ja`: a NaN does not
/// agree.
///
/// Measured with `gdb` in `b3_comsol_spline` and `x2_comsol_spline`: e = 0.0, the target 0.0, and the result 1. In the
/// CAD model of the seed 25528: `DCM2_get_dimension_points` 0, and then `check_ends` 0.
///
/// Open: in `DCM2_dm_update_help_points` (0x395280) of step 168 of `x2_comsol_spline`, `gdb` measured for a spline
/// and a point `help_parameter` with the bit 0 at 1, `DCM2_get_dimension_points` 3, and no `DCM2_dm_help_point` and
/// no turning point. This function takes the label 42 (the turning point) in each case. The logs agree, but the path
/// with the bit 0 at 1 (refer to [`point_spline_dimension_points`]) is not ported for this order.
///
/// With no agreement, the type bit 0x20 of a spline is in the mask 0xD0070, thus the near point test does not run, and
/// `check_ends` (0x389c80, `spline_point_check_ends`) gives the result. `gdb` measured the CAD model of the seed 11172: 37 calls give 1, and
/// the last call (in `DCM_degree_of_singularity`) gives 0.
///
/// # Panics
///
/// For the panics of [`spline_point_dimension_points`].
#[must_use]
pub fn spline_point_correct_dimension_points(
    spline: &BondGeometry,
    point: &BondGeometry,
    data: &DimensionData,
    target: f64,
    globals: &BondGlobals,
) -> (i32, HelpParameter) {
    let ctx = &globals.view;
    let (points, h1, h2) = spline_point_dimension_points(spline, point, data, globals);
    if points == 0 {
        return spline_point_check_ends(spline, point, data, 0, target, globals);
    }
    let w2 = h2.vector(ctx.state, true);
    let w1 = help_parameter_point(spline, &h1, ctx);
    let e = (w1 - w2).length() * 1.0;
    let agrees = |e: f64| !crate::branch::jbe(globals.linear, (e - target).abs());
    if agrees(e) {
        (1, h1)
    } else if agrees(-e) {
        (-1, h1)
    } else {
        spline_point_check_ends(spline, point, data, 0, target, globals)
    }
}

/// `check_ends(g1, g2, target, h1, h2)` (0x389c80) of `DCM2_correct_dimension_points` (0x38f3c0, `LABEL_18`) for a
/// spline and a point, with the spline at the end `end` of the data: the result 1 if the point is at an end of the
/// spline, else 0, and the help parameter of the spline. O(p²) in the degree of the spline.
///
/// 1. With |target| ≥ L (`comisd` with `jnb`), the result is 0.
/// 2. A point g2 (the type 0) gives no exchange of the two ends. A point g1 and a spline g2 change places, with their
///    help points. The alias of a spline (slot 3) is 3.
/// 3. The limits (slot 66, `hi` first): a geometry with no limits gives 0.
/// 4. q is the point (slot 50 with `true`). P(hi) (slot 61 with `transformed` and the side 2): if L > |P − q|, the help
///    point of the spline gets `new_parameter(hi)` (slot 8) and the result is 1. Else the same test with P(lo). Else
///    the result is 0.
///
/// The help vector of the point gets q (slot 7). The callers do not read it.
///
/// A result 0 leaves the help parameter of the caller as it is: the caller makes it again with
/// `DCM2_get_improved_dimension_points`.
fn spline_point_check_ends(
    spline: &BondGeometry,
    point: &BondGeometry,
    data: &DimensionData,
    end: usize,
    target: f64,
    globals: &BondGlobals,
) -> (i32, HelpParameter) {
    let ctx = &globals.view;
    let unmapped = data.parameters[end].is_some_and(|e| e.help.unmapped);
    let mut h1 = HelpParameter::new(unmapped);
    let limits = spline.spline_limits();
    if !crate::branch::jb(target.abs(), globals.linear) || !limits.limited {
        return (0, h1);
    }
    let q = point.value(ctx);
    for t in [limits.hi, limits.lo] {
        let p = curve_point(spline, ctx, t, PN_DEFAULT);
        if globals.linear > (p - q).length() {
            h1.new_parameter(t, limits, globals.epsilon);
            return (1, h1);
        }
    }
    (0, h1)
}

/// `DCM2_get_dimension_points(g1, g2, data, root, h1, h2)` (0x38dea0) for a spline g1 with a help parameter at end 0
/// and a line g2 with no help object. The result is the result of the original (3, or 0 for a failure), the help
/// parameter h1, and the help vector h2. O(k) in the iterations of the solve.
///
/// The steps 1 thru 3 of [`spline_point_dimension_points`] give the new help parameter w1 of the spline. Then:
///
/// - With the bit 0 of the flag word +36 of end 0 (a solve wrote the parameter): the manager globals byte +19
///   (`use_best_code`) is 0, thus h1 gets a copy of w1 (slot 6), and h2 gets `DCM2_gm_projected_point` of P(t) onto
///   the line (`new_vector`), which does not fail. The type bits of the line are not in the mask 0x405, thus the
///   original reads the two tangent directions (`DCM2_geometry::tangent_direction`) and their cross product, which no
///   step uses. The result is 3.
/// - Without the bit, the decompiled label 42 (the line has no type bit of 0x404): `DCM2_dm_help_point` gives 1 for
///   w1 and 0 for the help vector w2 of the line, thus w2 gets `DCM2_gm_projected_point` of `vector(true)` of w1 onto
///   the line. Then `DCM2_gm_turning_point(g1, w1, g2, w2, h1, h2, null)` (0x5cf0e0): the type 5 goes to the line
///   case of `DCM2_parametric_turning_point` (0x781de0, [`parametric_line_turning_point`] with the mode 0), which
///   does not read w2. A failure gives h1 and h2 `new_value` of w1 and w2 (slot 6), and the result 0. Else
///   `find_help_points(g1, g2, root, h1, h2, 0)` (0x38a0b0): two ends with no radius give 3.
///
/// Measured with `gdb` in 30 generated `wide` models (565 calls from `satisfied` of a TANGENT of a spline and a line
/// with the option 1): the label 42, `DCM2_gm_turning_point` 1, and `find_help_points` 3.
///
/// # Panics
///
/// For other types or other help points (task B.3), for an end 0 with no help parameter, for the bit 0 with
/// `use_best_code` (the turning point with an `nr_info`, task B.3), and for the panics of [`help_parameter_point`]
/// and [`parametric_line_turning_point`].
#[must_use]
pub fn spline_line_dimension_points(
    spline: &BondGeometry,
    line: &BondGeometry,
    data: &DimensionData,
    globals: &BondGlobals,
) -> (i32, HelpParameter, HelpVector) {
    assert!(
        spline.kind == GeometryKind::SPLINE
            && line.kind == GeometryKind::LINE
            && help_point_available_at(data, true, spline.kind)
            && !help_point_available_at(data, false, line.kind),
        "DCM2_get_dimension_points (0x38dea0) of the types {} and {} with these help points comes with task B.3",
        spline.kind.0,
        line.kind.0
    );
    let Some(end) = data.parameters[0] else {
        panic!("DCM2_get_dimension_points (0x38dea0) of a spline end with no help parameter comes with task G.7")
    };
    let ctx = &globals.view;
    let limits = spline.spline_limits();
    if end.mask & 1 != 0 {
        assert!(
            !globals.best_code,
            "DCM2_get_dimension_points (0x38dea0) of a spline and a line with use_best_code comes with task B.3"
        );
        let mut h1 = HelpParameter::new(end.help.unmapped);
        h1.new_parameter(end.help.parameter(ctx.state, true), limits, globals.epsilon);
        let (q, _) =
            crate::measure::dimension_points::gm_projected_point(help_parameter_point(spline, &h1, ctx), line, globals);
        let mut h2 = HelpVector::default();
        h2.new_vector(q);
        return (3, h1, h2);
    }
    let mut w1 = HelpParameter::new(end.help.unmapped);
    let _ = spline_end_help_point(data, true, &mut w1, limits, globals);
    let (q, _) =
        crate::measure::dimension_points::gm_projected_point(help_parameter_point(spline, &w1, ctx), line, globals);
    let mut w2 = HelpVector::default();
    w2.new_vector(q);
    match parametric_line_turning_point(spline, &w1, line, globals, 0) {
        Some((h1, h2)) => (3, h1, h2),
        None => {
            let mut h1 = HelpParameter::new(end.help.unmapped);
            h1.new_value(&w1, ctx.state);
            let mut h2 = HelpVector::default();
            h2.new_vector(w2.vector(ctx.state, true));
            (0, h1, h2)
        }
    }
}

/// `DCM2_get_dimension_points(g1, g2, data, root, h1, h2)` (0x38dea0) for a line g1 with no help object and a spline
/// g2 with a help parameter at end 1: the order of [`spline_line_dimension_points`] with the two ends exchanged. The
/// result is the result of the original (3, or 0 for a failure), the help vector h1, and the help parameter h2. O(k)
/// in the iterations of the solve.
///
/// `help_point_available` is `false` for the line and `true` for the spline. The new help parameter v of the spline
/// (`DCM2_new_help_point` with the `unmapped` byte of h2) is not locked, thus slot 15 of the data
/// (`help_parameter(false, &t)`, 0x37fdf0) of end 1 runs: t is `parameter(true)` of the help object, and the result
/// is the bit 0 of +36. The two sides (slot 11 of the data) are 2.
///
/// - With the bit 0 (a solve wrote the parameter), v and h2 get `new_parameter(t)`. The manager globals byte +19
///   (`use_best_code`) is 0, thus h2 gets a copy of v (slot 6), and h1 gets `DCM2_gm_projected_point` of
///   `vector(true)` of v onto the line (`new_vector`, the decompiled lines 404 thru 423), which does not fail. The
///   result is 3.
/// - Without the bit, the line has no type bit of 0x404, thus the label 42: `DCM2_dm_help_point` gives 0 for the help
///   vector w1 of the line (its value) and 1 for v, thus w1 gets `DCM2_gm_projected_point` of `vector(true)` of v
///   onto the line. `DCM2_gm_turning_point(g1, w1, g2, v, h1, h2, null)` (0x5cf0e0) exchanges a line and a curve
///   (the case 1), and goes to the line case of `DCM2_parametric_turning_point` (0x781de0,
///   [`parametric_line_turning_point`] with the mode 0). A failure gives h1 and h2 `new_value` of w1 and v (slot 6),
///   and the result 0. Else `find_help_points(g1, g2, root, h1, h2, 0)` (0x38a0b0): two ends with no radius give 3.
///
/// # Panics
///
/// For other types or other help points (task B.3), for an end 1 with no help parameter, for the bit 0 with
/// `use_best_code` (the turning point with an `nr_info`, task B.3), for the bit 0 with a parametric curve of the
/// application (task CB.P), and for the panics of [`help_parameter_point`] and [`parametric_line_turning_point`]. A
/// parametric curve of the application with no bit 0 takes the same steps as a spline. A conic takes the steps of a
/// spline on each path: its type bit 0x40 is in the masks of the function (as in [`spline_point_dimension_points`]),
/// and its evaluator calls nothing.
#[must_use]
pub fn line_spline_dimension_points(
    line: &BondGeometry,
    spline: &BondGeometry,
    data: &DimensionData,
    globals: &BondGlobals,
) -> (i32, HelpVector, HelpParameter) {
    assert!(
        matches!(
            spline.kind,
            GeometryKind::SPLINE | GeometryKind::PARAMETRIC | GeometryKind::CONIC
        ) && line.kind == GeometryKind::LINE
            && help_point_available_at(data, false, spline.kind)
            && !help_point_available_at(data, true, line.kind),
        "DCM2_get_dimension_points (0x38dea0) of the types {} and {} with these help points comes with task B.3",
        line.kind.0,
        spline.kind.0
    );
    let Some(end) = data.parameters[1] else {
        panic!("DCM2_get_dimension_points (0x38dea0) of a spline end with no help parameter comes with task G.7")
    };
    let ctx = &globals.view;
    let limits = spline.spline_limits();
    if end.mask & 1 != 0 {
        assert!(
            !globals.best_code,
            "DCM2_get_dimension_points (0x38dea0) of a line and a spline with use_best_code comes with task B.3"
        );
        let mut h2 = HelpParameter::new(end.help.unmapped);
        h2.new_parameter(end.help.parameter(ctx.state, true), limits, globals.epsilon);
        let (q, _) =
            crate::measure::dimension_points::gm_projected_point(help_parameter_point(spline, &h2, ctx), line, globals);
        let mut h1 = HelpVector::default();
        h1.new_vector(q);
        assert!(
            spline.kind != GeometryKind::PARAMETRIC,
            "DCM2_get_dimension_points (0x38dea0) of a line and a solved parametric curve of the application (the \
             decompiled lines 404 thru 423) comes with task CB.P"
        );
        return (3, h1, h2);
    }
    let mut w2 = HelpParameter::new(end.help.unmapped);
    let _ = spline_end_help_point(data, false, &mut w2, limits, globals);
    let (q, _) =
        crate::measure::dimension_points::gm_projected_point(help_parameter_point(spline, &w2, ctx), line, globals);
    let mut w1 = HelpVector::default();
    w1.new_vector(q);
    match parametric_line_turning_point(spline, &w2, line, globals, 0) {
        Some((h2, h1)) => (3, h1, h2),
        None => {
            let mut h2 = HelpParameter::new(end.help.unmapped);
            h2.new_value(&w2, ctx.state);
            let mut h1 = HelpVector::default();
            h1.new_vector(w1.vector(ctx.state, true));
            (0, h1, h2)
        }
    }
}

/// `DCM2_correct_dimension_points(g1, g2, data, root, target, h1, h2)` (0x38f3c0) for a line g1 and a spline g2 with
/// a help parameter at end 1: [`spline_line_correct_dimension_points`] with the two ends exchanged. The result 3 of
/// [`line_spline_dimension_points`] gives e = |w1 − w2|·1.0, with `vector(true)` of the two help points. If L > |e −
/// target|, the result is 1, else if L > |−e − target|, the result is −1 (`comisd` with `ja`). Else, and for the result
/// 0 of the dimension points, `check_ends` (0x389c80) gives 0, because no end is a point. O(k) in the iterations of
/// the solve.
///
/// # Panics
///
/// For the panics of [`line_spline_dimension_points`].
#[must_use]
pub fn line_spline_correct_dimension_points(
    line: &BondGeometry,
    spline: &BondGeometry,
    data: &DimensionData,
    target: f64,
    globals: &BondGlobals,
) -> (i32, HelpParameter) {
    let ctx = &globals.view;
    let (points, h1, h2) = line_spline_dimension_points(line, spline, data, globals);
    let fresh = HelpParameter::new(data.parameters[1].is_some_and(|e| e.help.unmapped));
    if points == 0 {
        return (0, fresh);
    }
    let e = (h1.vector(ctx.state, true) - help_parameter_point(spline, &h2, ctx)).length() * 1.0;
    let agrees = |e: f64| globals.linear > (e - target).abs();
    if agrees(e) {
        (1, h2)
    } else if agrees(-e) {
        (-1, h2)
    } else {
        (0, fresh)
    }
}

/// `DCM2_correct_dimension_points(g1, g2, data, root, target, h1, h2)` (0x38f3c0) for a spline g1 with a help
/// parameter at end 0 and a line g2. The result is the result of the original. O(k) in the iterations of the solve.
///
/// The result 3 of [`spline_line_dimension_points`] gives s = 1.0 and e = |w1 − w2|·s, with `vector(true)` of the two
/// help points. If L > |e − target|, the result is 1. The two types have no radius (the mask 0x404), thus if L > |−e −
/// target|, the result is −1. Each compare is `comisd` with `ja`: a NaN does not agree. Else the type bit 0x20 of the
/// spline is in the mask 0xD0070, thus the near point test does not run, and `check_ends` (0x389c80) gives 0, because
/// no end is a point. The result 0 of [`spline_line_dimension_points`] also goes to `check_ends`.
///
/// The second part of the result is the help parameter of the spline end after the call: for the result 1 or −1,
/// the help parameter of the dimension points (slot 6, `new_value`). Else the help point of the caller does not
/// change, and the result has a new help parameter (`DCM2_help_point(g1, unmapped)`, as the callers make it).
///
/// # Panics
///
/// For the panics of [`spline_line_dimension_points`].
#[must_use]
pub fn spline_line_correct_dimension_points(
    spline: &BondGeometry,
    line: &BondGeometry,
    data: &DimensionData,
    target: f64,
    globals: &BondGlobals,
) -> (i32, HelpParameter) {
    let ctx = &globals.view;
    let (points, h1, h2) = spline_line_dimension_points(spline, line, data, globals);
    let fresh = HelpParameter::new(data.parameters[0].is_some_and(|e| e.help.unmapped));
    if points == 0 {
        return (0, fresh);
    }
    let e = (help_parameter_point(spline, &h1, ctx) - h2.vector(ctx.state, true)).length() * 1.0;
    let agrees = |e: f64| globals.linear > (e - target).abs();
    if agrees(e) {
        (1, h1)
    } else if agrees(-e) {
        (-1, h1)
    } else {
        (0, fresh)
    }
}

/// `DCM2_get_dimension_points(g1, g2, data, root, h1, h2)` (0x38dea0) for a spline or a parametric curve of the
/// application with a help parameter at the end `end`, and a circle (the types 2 and 12) at the other end. The result
/// is the result of the original, the help parameter of the curve end, and the help vector of the circle. O(k) in the
/// iterations of the solve.
///
/// The circle has no help point (its type is not in the mask 0x3C107C), thus the steps of the label 17 run:
///
/// - Bit 0 of the end set (a solve wrote the parameter): the type bits 0x404 of a circle are in the mask 0x405, thus
///   the byte `best_code` has no effect. The curve end gets `new_parameter` of `parameter(true)` of the help object of
///   the end, and the circle gets `DCM2_gm_projected_point` (0x5c4bb0) of P(t) onto the circle, which does not fail.
///   The type bits of a circle skip the tangent directions. The result is 3.
/// - Bit 0 clear: the type bits 0x404 of the circle skip the label 42. `DCM2_dm_help_point` (0x38c5c0) gives the help
///   parameter w of the curve end (`spline_end_help_point`), and the help vector of the circle gets the projection of
///   P(w) onto the circle. Then `DCM2_gm_turning_point(g1, h1, g2, h2, h1′, h2′, null)` (0x5cf0e0): with the circle
///   first, `circle_turning_point` (0x5ce3b0) gives the curve to `DCM2_gm_turning_point` with the ends exchanged. The
///   case of a circle of `DCM2_parametric_turning_point` (0x781de0, `parametric_circle_turning_point` with the mode
///   0) gives the result 3, with `new_parameter(t)` for the curve end and the point of the circle. A failure gives the
///   result 0, and the original writes no help point. The original does not call `find_help_points` on this path.
///
/// A circle with a help point (its type bit 0x4 is in the mask 0x3C107C) takes the label 42, or the label 56 for a
/// curve end with bit 0: the help parameter of the curve (of the solve, or of `DCM2_dm_help_point`), and the help
/// vector of the circle of `DCM2_dm_help_point` ([`crate::measure::dimension_points::dm_help_point_with_byte`]). Each
/// end has a help object, thus no projection occurs. Then the turning point, and `find_help_points` (0x38a0b0) with
/// the case 0 of the two points (`circle_help`, the circle root and the tolerances of the caller), which gives the
/// result. A failed turning point gives 0.
///
/// # Panics
///
/// For other types (task B.3), for an end with no help parameter (task G.7), for the results 1 and 2 of
/// `find_help_points` (the cases 1 thru 7 of `DCM2_get_improved_dimension_points` and the label 37 of
/// `DCM2_dm_distance`, task B.3), and for the panics of [`help_parameter_point`] and of the turning point.
#[must_use]
pub fn curve_circle_dimension_points(
    curve: &BondGeometry,
    circle: &BondGeometry,
    data: &DimensionData,
    end: usize,
    globals: &BondGlobals,
    circle_help: (i32, crate::measure::correct_points::PointTolerances),
) -> (i32, HelpParameter, HelpVector) {
    let first = end == 0;
    assert!(
        matches!(curve.kind, GeometryKind::SPLINE | GeometryKind::PARAMETRIC)
            && matches!(circle.kind, GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE)
            && help_point_available_at(data, first, curve.kind),
        "DCM2_get_dimension_points (0x38dea0) of the types {} and {} with these help points comes with task B.3",
        curve.kind.0,
        circle.kind.0
    );
    let Some(help) = data.parameters[end] else {
        panic!("DCM2_get_dimension_points (0x38dea0) of a curve end with no help parameter comes with task G.7")
    };
    let ctx = &globals.view;
    let limits = curve.spline_limits();
    if help_point_available_at(data, !first, circle.kind) {
        let mut hs = HelpParameter::new(help.help.unmapped);
        if help.mask & 1 != 0 {
            hs.new_parameter(help.help.parameter(ctx.state, true), limits, globals.epsilon);
        } else {
            let _ = spline_end_help_point(data, first, &mut hs, limits, globals);
        }
        let mut hc = HelpVector::default();
        let _ = crate::measure::dimension_points::dm_help_point_with_byte(
            circle,
            data,
            !first,
            &mut hc,
            ctx,
            globals.accuracy,
            globals.prepare_undone,
        );
        let t0 = hs.parameter(ctx.state, true);
        let Some((t, q)) = parametric_circle_turning_point(curve, t0, circle, &hc, globals, 0).0 else {
            return (0, hs, hc);
        };
        let mut hs_out = HelpParameter::new(help.help.unmapped);
        hs_out.new_parameter(t, limits, globals.epsilon);
        let mut hc_out = HelpVector::default();
        hc_out.new_vector(q);
        let mut hv = HelpVector::default();
        hv.new_vector(help_parameter_point(curve, &hs_out, ctx));
        let (root, tol) = circle_help;
        let result = if first {
            crate::measure::correct_points::find_help_points(curve, circle, root, &mut hv, &mut hc_out, 0, ctx, tol)
        } else {
            crate::measure::correct_points::find_help_points(circle, curve, root, &mut hc_out, &mut hv, 0, ctx, tol)
        };
        assert!(
            result != 1,
            "the result 1 of find_help_points (0x38a0b0) of a curve and a circle with a help point (the cases 1 thru 7 \
             of DCM2_get_improved_dimension_points, and the label 37 of DCM2_dm_distance) comes with task B.3"
        );
        return (result, hs_out, hc_out);
    }
    let project = |h: &HelpParameter| {
        crate::measure::dimension_points::gm_projected_point(help_parameter_point(curve, h, ctx), circle, globals).0
    };
    let mut hc = HelpVector::default();
    if help.mask & 1 != 0 {
        let mut hs = HelpParameter::new(help.help.unmapped);
        hs.new_parameter(help.help.parameter(ctx.state, true), limits, globals.epsilon);
        hc.new_vector(project(&hs));
        return (3, hs, hc);
    }
    let mut w = HelpParameter::new(help.help.unmapped);
    let _ = spline_end_help_point(data, first, &mut w, limits, globals);
    hc.new_vector(project(&w));
    let t0 = w.parameter(ctx.state, true);
    let mut hs_out = HelpParameter::new(help.help.unmapped);
    let mut hc_out = HelpVector::default();
    match parametric_circle_turning_point(curve, t0, circle, &hc, globals, 0).0 {
        Some((t, q)) => {
            hs_out.new_parameter(t, limits, globals.epsilon);
            hc_out.new_vector(q);
            (3, hs_out, hc_out)
        }
        None => (0, hs_out, hc_out),
    }
}

/// The decompiled lines 404 thru 423 of `DCM2_get_dimension_points(g1, g2, data, root, h1, h2)` (0x38dea0) for a point
/// g1 with no help object and a spline g2 with a help parameter at end 1 that a solve wrote (the bit 0 of the flag word
/// +36 is 1). The result is the result of the original (3, or 0 for a failed turning point of the bit 0 at 0), the
/// point h1, and the help parameter h2. O(p²) in the degree of the spline.
///
/// 1. `help_point_available` is `false` for the point and `true` for the spline.
/// 2. The new help point v of the spline (`DCM2_new_help_point` with the `unmapped` byte of h2, 0) is not locked, thus
///    `DCM2_dimension_data::help_parameter(false, &t)` (slot 15, 0x37fdf0) of end 1: with the manager globals byte
///    +146 at 0, `frustum_dimension_parameter` (0x386340) gives t = `parameter(true)` of the help object, and the
///    result is the bit 0 of +36. With the result 1, v and h2 get `new_parameter(t)`.
/// 3. The two sides (slot 11 of the data) are 2, thus no discontinuity.
/// 4. The point has no help point, and the type bits of the point are in the mask 0x405: h2 gets a copy of v (slot 6),
///    and h1 gets `DCM2_gm_projected_point` of `vector(true)` of v onto the point, which is the point (slot 169) and
///    does not fail. The result is 3.
///
/// `gdb` measured the call from `satisfied` of the COINCIDENT 31 of the point 16 and the spline 30 of
/// `x2_comsol_spline` (step 168): the bit 0 at 1, the byte +146 at 0, t = 0.40063145171301889, no callback, and the
/// result 3.
///
/// # Panics
///
/// For a help object at the end of the point, for no help parameter at the end of the spline, and for a specified
/// discontinuity side (task B.3). Also for the panics of [`help_parameter_point`] and of
/// `point_spline_turning_points` (the bit 0 at 0, the label 42).
#[must_use]
pub fn point_spline_dimension_points(
    point: &BondGeometry,
    spline: &BondGeometry,
    data: &DimensionData,
    globals: &BondGlobals,
) -> (i32, Vec2, HelpParameter) {
    let ctx = &globals.view;
    assert!(
        data.parameters[0].is_none() && data.vectors[0].is_none(),
        "DCM2_get_dimension_points (0x38dea0) of a point with a help object and a spline comes with task B.3"
    );
    let Some(end) = data.parameters[1] else {
        panic!(
            "DCM2_get_dimension_points (0x38dea0) of a point and a spline with no help parameter comes with task B.3"
        )
    };
    if end.mask & 1 == 0 {
        return point_spline_turning_points(point, spline, data, globals);
    }
    assert!(
        end.mask & 0x10 == 0,
        "get_dim_pts_at_discon in DCM2_get_dimension_points (0x38dea0) of a point and a spline comes with task B.3"
    );
    let t = end.help.parameter(ctx.state, true);
    let mut h2 = HelpParameter::new(false);
    h2.new_parameter(t, spline.spline_limits(), globals.epsilon);
    // `vector(true)` of v (0x38e388): the point of the curve, which a parametric curve of the application asks for
    // (measured with `gdb` in `cb_parametric_closed`). The projection onto the point is the point, thus the value
    // has no effect, and the evaluation of a spline or a conic calls nothing.
    if spline.kind == GeometryKind::PARAMETRIC {
        let _ = curve_point(spline, ctx, h2.vector_parameter(ctx.state, true), PN_DEFAULT);
    }
    (3, point.value(ctx), h2)
}

/// The decompiled label 42 of `DCM2_get_dimension_points(g1, g2, data, root, h1, h2)` (0x38dea0) for a point g1 with
/// no help object and a spline g2 with a help parameter at end 1 that a solve did not write (the bit 0 of +36 is 0):
/// the order of [`spline_point_turning_points`] with the two ends exchanged. The result is 3 (or 0 for a failed
/// projection), the point h1 (`vector(true)`), and the help parameter h2. O(k) in the iterations of the projection.
///
/// 1. The type bits of the point have no bit of 0x404, thus the label 42. `DCM2_dm_help_point(g1, data, true, w1)`
///    gives the point (slot 169) and 0, and `DCM2_dm_help_point(g2, data, false, w2)` gives `new_parameter` of the
///    parameter of the help object of end 1 and 1.
/// 2. The results 0 and 1: w1 gets `DCM2_gm_projected_point` of `vector(true)` of w2 onto the point.
/// 3. `DCM2_gm_turning_point(g1, w1, g2, w2, h1, h2, null)` (0x5cf0e0): a point g1 calls it with the spline first
///    (`point_turning_point`, 0x5cf2e0), thus `DCM2_parametric_turning_point` (0x781de0): h1 gets the point (slot 50
///    with `true`), and [`parametric_projected_point`] of `vector(true)` of h1 from `parameter(true)` of w2 gives t.
///    h2 gets `new_parameter(t)`.
/// 4. `find_help_points(g1, g2, root, h1, h2, 0)` (0x38a0b0): two ends with no radius give 3.
///
/// A failed projection gives 0: h1 and h2 get `new_value` of w1 and w2 (slot 6), as in
/// [`spline_point_turning_points`].
///
/// # Panics
///
/// For the panics of [`help_parameter_point`] and [`parametric_projected_point`].
fn point_spline_turning_points(
    point: &BondGeometry,
    spline: &BondGeometry,
    data: &DimensionData,
    globals: &BondGlobals,
) -> (i32, Vec2, HelpParameter) {
    let ctx = &globals.view;
    let state = ctx.state;
    let limits = spline.spline_limits();
    let unmapped = data.parameters[1].is_some_and(|e| e.help.unmapped);
    let mut w2 = HelpParameter::new(unmapped);
    let _ = spline_end_help_point(data, false, &mut w2, limits, globals);
    let mut w1 = HelpVector::default();
    w1.new_vector(point.value(ctx));
    let (q, _) =
        crate::measure::dimension_points::gm_projected_point(help_parameter_point(spline, &w2, ctx), point, globals);
    w1.new_vector(q);
    let mut h1 = HelpVector::default();
    h1.new_vector(point.value(ctx));
    let p = h1.vector(state, true);
    let (ok, _, t) = parametric_projected_point(p, w2.parameter(state, true), spline, globals);
    let mut h2 = HelpParameter::new(unmapped);
    if !ok {
        let mut h1 = HelpVector::default();
        h1.new_vector(w1.vector(state, true));
        h2.new_value(&w2, state);
        return (0, h1.vector(state, true), h2);
    }
    h2.new_parameter(t, limits, globals.epsilon);
    (3, p, h2)
}

/// `DCM2_correct_dimension_points(g1, g2, data, root, target, h1, h2)` (0x38f3c0) for a point g1 and a spline g2 with a
/// help parameter at end 1. The result is the result of the original and the help parameter h2. O(p²) in the degree of
/// the spline.
///
/// The result 0 of [`point_spline_dimension_points`] (a failed turning point) goes to `check_ends` (`LABEL_18`). Else
/// the result is 3, thus s = 1.0 and e = |w1 − w2|·s, with `vector(true)` of the two help points. If L > |e − target|, the result is 1. The two types have no radius (the mask 0x404), thus if L >
/// |−e − target|, the result is −1. Each compare is `comisd` with `ja`: a NaN does not agree.
///
/// `gdb` measured the call of [`point_spline_dimension_points`] from `DCM2_dm_distance` (the result 1, and m = 0) and
/// from `DCM2_dm_update_help_points` (0x395280) in step 168 of `x2_comsol_spline`: `help_parameter` with the bit 0 at
/// 1, the result 3, and the correction 1, with no `DCM2_dm_help_point` and no turning point.
///
/// With no agreement, the type bit 0x20 of a spline is in the mask 0xD0070, thus `check_ends` (0x389c80) gives the
/// result. The point g1 has the type 0 and the spline g2 does not, thus `check_ends` exchanges the two ends, and h2
/// gets the parameter of the end of the spline.
///
/// # Panics
///
/// For the panics of [`point_spline_dimension_points`].
#[must_use]
pub fn point_spline_correct_dimension_points(
    point: &BondGeometry,
    spline: &BondGeometry,
    data: &DimensionData,
    target: f64,
    globals: &BondGlobals,
) -> (i32, HelpParameter) {
    let ctx = &globals.view;
    let (points, w1, h2) = point_spline_dimension_points(point, spline, data, globals);
    if points == 0 {
        return spline_point_check_ends(spline, point, data, 1, target, globals);
    }
    let w2 = help_parameter_point(spline, &h2, ctx);
    let e = (w1 - w2).length() * 1.0;
    let agrees = |e: f64| !crate::branch::jbe(globals.linear, (e - target).abs());
    if agrees(e) {
        (1, h2)
    } else if agrees(-e) {
        (-1, h2)
    } else {
        spline_point_check_ends(spline, point, data, 1, target, globals)
    }
}

/// `DCM2_dm_like_minimum_distance(g1, g2, root, data)` (0x391440) for a spline and a point or a line (end 0 is g1,
/// end 1 is g2). The result is `true` if the help parameter of the spline gives the near point of the point, or the
/// tangent point that touches the line. O(k) in the iterations of the solve.
///
/// The two types are not circles, thus the root has no effect. The larger type is 5, and the other type is 0 or 1
/// (not more than 1). The type bit 0x20 is in the mask 0xD0070. Thus:
///
/// 1. The help points of the two ends (`dm_help_point`), end 0 first: the parameter of the end of the spline, and the
///    value of the point or the line.
/// 2. `DCM2_gm_turning_point(g1, h1, g2, h2, h1, h2, null)` (0x5cf0e0): a point or a line g1 calls it again with the
///    spline first (`point_turning_point`, 0x5cf2e0, and the case 1 of the switch). Then
///    `DCM2_parametric_turning_point` (0x781de0). Its case of a point: the help vector gets the point, and
///    [`parametric_projected_point`] from the parameter of the help point of the spline writes the help parameter
///    with `new_parameter`. Its case of a line: [`parametric_line_turning_point`], which writes the two help points.
/// 3. The result is `true` if the solve succeeds and L > |h1 − h2|, with `vector(true)` of each help point.
///
/// `gdb` measured the 6 calls of the TANGENT 56 of the line 2 (g1) and the spline 53 of `x2_comsol_spline` from
/// `DCM2_d_node::classify_help_point_type` (0x40b020): the solve of [`parametric_line_turning_point`] of the same
/// bits as in `DCM2_r_l_pa`, then the results 0, 0, 0, 1, 1, and 1.
///
/// # Panics
///
/// For two types that are not a spline and a point or a line, for an end of the spline with no help parameter (task
/// G.7), and for the panics of the two solves and of [`help_parameter_point`].
#[must_use]
pub fn dm_like_minimum_distance(
    g1: &BondGeometry,
    g2: &BondGeometry,
    data: &DimensionData,
    globals: &BondGlobals,
) -> bool {
    let (spline_first, curve, other) = match (g1.kind, g2.kind) {
        (k1, GeometryKind::POINT | GeometryKind::LINE) if in_relax_mask(k1) => (true, g1, g2),
        (GeometryKind::POINT | GeometryKind::LINE, k2) if in_relax_mask(k2) => (false, g2, g1),
        (k1, k2) => panic!(
            "DCM2_dm_like_minimum_distance (0x391440) of the types {} and {} comes with task B.3",
            k1.0, k2.0
        ),
    };
    let ctx = &globals.view;
    let state = ctx.state;
    let limits = curve.spline_limits();
    let mut he = HelpParameter::new(false);
    // The help points in the order of the two ends: a line with no cache logs the read of its value.
    // An end with a help vector (the member point of `make_para_point_coi`, 0x25f690) gets `dm_help_point` of the help
    // vector.
    let mut hp = if spline_first {
        spline_end_help_point(data, true, &mut he, limits, globals);
        super::ellipse::dim_end_help_point(data, false, other, globals)
    } else {
        let hp = super::ellipse::dim_end_help_point(data, true, other, globals);
        spline_end_help_point(data, false, &mut he, limits, globals);
        hp
    };
    let t0 = he.parameter(state, true);
    if other.kind == GeometryKind::LINE {
        // The null `nr_info` of the caller gives a new `nr_info` with the mode 0.
        let Some((he, hp)) = parametric_line_turning_point(curve, &he, other, globals, 0) else {
            return false;
        };
        let on_curve = help_parameter_point(curve, &he, ctx);
        let on_line = hp.vector(state, true);
        let w = if spline_first {
            on_curve - on_line
        } else {
            on_line - on_curve
        };
        return globals.linear > w.length();
    }
    hp.new_vector(other.value(ctx));
    let p = hp.vector(state, true);
    let (ok, _, t) = parametric_projected_point(p, t0, curve, globals);
    he.new_parameter(t, limits, globals.epsilon);
    if !ok {
        return false;
    }
    let on_curve = help_parameter_point(curve, &he, ctx);
    let w = if spline_first { on_curve - p } else { p - on_curve };
    globals.linear > w.length()
}

/// `DCM2_dim_end::dm_get_parameter(&t, curve, other, nr)` (0x392ea0) for the end `first` with a help parameter of a
/// spline. The result is the success and t. O(k) in the iterations of the projection.
///
/// An end that is not locked gives [`dm_relax_parameter`]. A locked end (+28 or +32 of its help object is 1, for
/// example after the compute of an equal parameter) gives `true` and `parameter(true)` of the help point, after slot
/// 227 (`snapped_parameter`, which gives its argument for a spline).
///
/// With a locked end and an `nr_info` of the caller, slot 199 (`bounds_handler`) of the spline gives its
/// `DCM2_para_limits`, and `BH_bracket_parameter` (0x2b9b00) brackets a copy of t. Then the limits get the
/// `DCM2_check_para` action (vtable 0xd8eb98), which has only `handle_g1_dcon` (0x3962e0): a parametric limit calls the
/// empty `handle_plim` (0x2c20a0). The `nr_info` of the caller becomes a new `nr_info` with no discontinuity. The two
/// callers (`DCM2_t_p_pa`, 0x788c50, and `DCM2_t_l_pa`, 0x78a1a0) read only its discontinuity, which is null as
/// before. Thus the port does not keep the `nr_info`.
///
/// # Panics
///
/// For a locked end of a parametric curve of the application (its discontinuities, task C.1gc), and for the panics
/// of [`dm_relax_parameter`].
#[must_use]
pub fn dm_get_parameter(
    data: &DimensionData,
    first: bool,
    curve: &BondGeometry,
    other: &BondGeometry,
    globals: &BondGlobals,
) -> (bool, f64) {
    dm_get_parameter_in_mode(data, first, curve, other, globals, 0)
}

/// [`dm_get_parameter`] with the solving mode `mode` of the `nr_info` of the caller (+64). O(k) in the iterations of
/// the projection.
///
/// # Panics
///
/// For the panics of [`dm_get_parameter`].
#[must_use]
pub fn dm_get_parameter_in_mode(
    data: &DimensionData,
    first: bool,
    curve: &BondGeometry,
    other: &BondGeometry,
    globals: &BondGlobals,
    mode: i32,
) -> (bool, f64) {
    let unmapped = data.parameters[end_index(first)].is_some_and(|e| e.help.unmapped);
    let mut hp = HelpParameter::new(unmapped);
    if spline_end_help_point(data, first, &mut hp, curve.spline_limits(), globals) {
        assert!(
            !matches!(curve.kind, GeometryKind::PARAMETRIC | GeometryKind::OFFSET_PARAMETRIC),
            "dm_get_parameter (0x392ea0) of a locked help parameter of a parametric curve or its offset (the \
             discontinuities of its bound handler) comes with task C.1gc"
        );
        return (true, hp.parameter(globals.view.state, true));
    }
    dm_relax_parameter_in_mode(data, first, curve, other, globals, mode)
}

/// `DCM2_help_parameter::jiggle(factor, size)` (0x61b850) of a help parameter t on the spline `curve`: the new value
/// before `map_to_parametric_limits` (slot 15) and `set_value`. O(p²) in the degree.
///
/// 1. m = `mapped_parameter(t)` (slot 225). Slot 66 (`has_limits(&hi, &lo)`) gives the limits, and hi gets slot 225.
/// 2. v = |P′(`unmapped_parameter(m)`)| (slot 226, then slot 61 with `true` and the side 2). If the linear accuracy
///    of the g2 globals (+88) is more than v (`comisd` with `jbe`), v = (hi − lo) × 0.01.
/// 3. s = ((factor + 1) × 1.97865342) × (size / v), and s is negated if 0.5 < factor (`cmpltsd`, `blendvpd`). A spline
///    is not of the type 3, thus `map_into_range` does not occur. The value is s + m.
/// 4. With limits: a value more than hi gives m − s, and s changes its sign. Then lo more than the value gives m − s.
///    Then a value more than hi gives m + (hi − lo) × 0.5, or m − (hi − lo) × 0.5 if that is also more than hi. Each
///    compare is `comisd` with `ja`, thus a NaN does not change the value.
/// 5. The result is `unmapped_parameter` (slot 226) of the value.
///
/// A conic (the type 6) takes the same steps with its limits [0, 1] and its evaluator. The port keeps no
/// discontinuity map, thus slots 225 and 226 give their argument. `gdb` measured this identity in
/// `x2_comsol_spline`, and the bits of the first jiggle: t = 0.6447060189835317 (0x3FE4A16E8462322B), the factor 0.6,
/// the size 0.00034641016151377546, v = 2.743385148144875 (0x4005F273E99CEA32), and the value 0.6443062643074431
/// (0x3FE49E282BB9DE6A).
///
/// # Panics
///
/// For a spline with no limits (the periodic `map_to_period` of the evaluator, task B.3), and for the panics of
/// [`BondGeometry::spline_evaluator`].
#[must_use]
pub fn spline_jiggle_value(curve: &BondGeometry, t: f64, factor: f64, size: f64, globals: &BondGlobals) -> f64 {
    let limits = curve.spline_limits();
    let (hi, lo) = (limits.hi, limits.lo);
    let m = t;
    // Slot 61 asks for P and P′ (0x61b8f0). A parametric curve of the application has no gap in its map here (its
    // evaluator stops by name at a gap), thus slots 225 and 226 give their argument.
    let first = if curve.kind == GeometryKind::PARAMETRIC {
        curve
            .parametric_app_evaluator(&globals.view, m, true, PN_DEFAULT, super::parametric::POINT_AND_TANGENT)
            .first
    } else if curve.kind == GeometryKind::CONIC {
        // Slot 61 of `DCM2_conic` with `true`: the evaluator of the conic in the present view.
        curve.conic_evaluator(&globals.view, m, true).first
    } else {
        transformed_spline_evaluator(curve, &globals.view, globals.accuracy, m).first
    };
    let mut v = first.length();
    if globals.accuracy > v {
        v = (hi - lo) * f64::from_bits(0x3F84_7AE1_47AE_147B);
    }
    let mut s = ((factor + 1.0) * f64::from_bits(0x3FFF_A890_7D10_4BFE)) * (size / v);
    if 0.5 < factor {
        s = -s;
    }
    let mut value = s + m;
    if limits.limited {
        if value > hi {
            value = m - s;
            s = -s;
        }
        if lo > value {
            value = m - s;
        }
        if value > hi {
            let half = (hi - lo) * 0.5;
            value = m + half;
            if value > hi {
                value = m - half;
            }
        }
    }
    value
}

#[cfg(test)]
mod tests {
    use std::sync::LazyLock;

    use super::*;
    use crate::construct::bond::tests::{globals, point};
    use crate::model::geometry::GeometryValue;
    use crate::model::help_parameter::ParameterEnd;
    use crate::model::kinds::ConstraintKind;

    /// The limits [0, 1] of the two splines of the scenarios.
    const UNIT: ParametricLimits = ParametricLimits {
        limited: true,
        lo: 0.0,
        hi: 1.0,
    };

    /// The four control points of the two splines of the scenarios.
    fn control_points() -> Vec<[f64; 3]> {
        vec![[0.0, 0.0, 1.0], [1.0, 2.0, 1.0], [3.0, 2.0, 1.0], [4.0, 0.0, 1.0]]
    }

    /// The curve of the fixed quadratic spline of `b3_spline_point`.
    static QUADRATIC: LazyLock<BsCurve> =
        LazyLock::new(|| BsCurve::new(2, vec![0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0], control_points()));

    /// The curve of the cubic spline of `b3_comsol_spline` with its two clamped ends.
    static CUBIC: LazyLock<BsCurve> =
        LazyLock::new(|| BsCurve::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], control_points()));

    /// A spline geometry that borrows `curve`, with the limits [0, 1].
    fn spline(curve: &BsCurve) -> BondGeometry<'_> {
        BondGeometry {
            spline: Some(SplineRef::new(curve, UNIT)),
            ..BondGeometry::new(GeometryKind::SPLINE, GeometryValue::Spline)
        }
    }

    /// The fixed quadratic spline of `b3_spline_point`.
    fn quadratic() -> BondGeometry<'static> {
        spline(&QUADRATIC)
    }

    /// The cubic spline of `b3_comsol_spline` with its two clamped ends.
    fn cubic() -> BondGeometry<'static> {
        spline(&CUBIC)
    }

    /// A COINCIDENT with the help parameter `t` at the end `spline_end` of the spline.
    fn coincident(spline_end: usize, t: f64) -> DimensionData {
        let kinds = if spline_end == 0 {
            (GeometryKind::SPLINE, GeometryKind::POINT)
        } else {
            (GeometryKind::POINT, GeometryKind::SPLINE)
        };
        let mut data = DimensionData::new(ConstraintKind::COINCIDENT, false, 0.0, 0, None, Some(kinds));
        let mut end = ParameterEnd::new(false);
        end.help.new_parameter(t, UNIT, globals().epsilon);
        data.parameters[spline_end] = Some(end);
        data.help_points[spline_end] = true;
        data
    }

    #[test]
    fn the_residual_of_b3_spline_point_gives_the_bits_of_the_original() {
        // Measured with gdb at NR1_data (0x76e870): x, then the bits of r and d.
        let mut data = ParaPointData {
            curve: quadratic(),
            point: Vec2::new(1.2, 1.6),
            globals: globals(),
        };
        let cases = [
            (
                0x3FD0_0000_0000_0000_u64,
                0x3FCB_2724_7AFF_148F_u64,
                0xC016_0FCD_A3EF_40B4_u64,
            ),
            (0x3FCF_FFFF_FFFF_FFB0, 0x3FCB_2724_7AFF_1649, 0xC016_0FCD_A3EF_40D0),
            (0x3FD2_7627_6276_2762, 0x3F80_94A2_052D_A648, 0xC014_61D9_D39F_AD44),
            (0x3FD2_903A_C252_08CF, 0x3CA8_8000_0000_0000, 0xC014_5026_A3B7_6ADC),
        ];
        for (x, r_bits, d_bits) in cases {
            let (mut r, mut d) = (0.0, 0.0);
            assert!(data.data(&mut r, &mut d, f64::from_bits(x)));
            assert_eq!((r.to_bits(), d.to_bits()), (r_bits, d_bits), "x = {x:#x}");
        }
    }

    #[test]
    fn a_point_on_a_spline_with_a_solved_help_parameter_gives_the_point_and_the_parameter() {
        let g = globals();
        let mut data = coincident(1, 0.25);
        // The cubic at 0.5 is (2, 1.5): the help parameter of a solve (the bit 0) at 0.5.
        let end = data.parameters[1].as_mut().expect("the spline end");
        end.help.new_parameter(0.5, UNIT, g.epsilon);
        end.mask |= 1;
        let on = point(2.0, 1.5);
        let (result, w1, h2) = point_spline_dimension_points(&on, &cubic(), &data, &g);
        assert_eq!((result, w1), (3, Vec2::new(2.0, 1.5)));
        assert_eq!(h2.parameter(g.view.state, true), 0.5);
        let (corrected, help) = point_spline_correct_dimension_points(&on, &cubic(), &data, 0.0, &g);
        assert_eq!((corrected, help.parameter(g.view.state, true)), (1, 0.5));
    }

    #[test]
    fn a_point_on_a_spline_with_a_help_parameter_that_no_solve_wrote_gets_the_turning_point() {
        let g = globals();
        let end = coincident(1, 0.5).parameters[1].expect("an end");
        let q = help_parameter_point(&cubic(), &end.help, &g.view);
        let (result, p, help) = point_spline_dimension_points(&point(q.x, q.y), &cubic(), &coincident(1, 0.4), &g);
        assert_eq!((result, p), (3, q));
        assert!((help.parameter(g.view.state, true) - 0.5).abs() < 1.0e-9);
    }

    /// A TANGENT of the cubic (end 0) and a line (end 1) with the help parameter `t` of the cubic, and the bit 0 of the
    /// flag word +36 of the end if `solved`.
    fn tangent(t: f64, solved: bool) -> DimensionData {
        let kinds = (GeometryKind::SPLINE, GeometryKind::LINE);
        let mut data = DimensionData::new(ConstraintKind::TANGENT, false, 0.0, 0, None, Some(kinds));
        let mut end = ParameterEnd::new(false);
        end.help.new_parameter(t, UNIT, globals().epsilon);
        end.mask |= u32::from(solved);
        data.parameters[0] = Some(end);
        data.help_points[0] = true;
        data
    }

    /// `DCM2_get_dimension_points` (0x38dea0) with the help points of each type
    /// ([`crate::measure::help_point::get_dimension_points`]) gives the bits of the paths of a spline and a point
    /// ([`spline_point_dimension_points`], measured in `b3_comsol_spline` and `x2_comsol_spline`) and of a spline and
    /// a line ([`spline_line_dimension_points`], measured in 30 `wide` sessions), with bit 0 of the end set and clear.
    #[test]
    fn the_general_dimension_points_agree_with_the_paths_of_a_spline_and_a_point_or_a_line() {
        use crate::measure::correct_points::PointTolerances;
        use crate::measure::help_point::{HelpPoint, get_dimension_points};
        let g = globals();
        let state = g.view.state;
        let tol = PointTolerances {
            linear: g.linear,
            accuracy: g.accuracy,
            prepare_undone: false,
            circle_help_points: true,
        };
        let bits = |v: Vec2| (v.x.to_bits(), v.y.to_bits());
        let general = |other: &BondGeometry, data: &DimensionData| {
            let (mut h1, mut h2) = (
                HelpPoint::stack(GeometryKind::SPLINE, false),
                HelpPoint::stack(other.kind, false),
            );
            let result = get_dimension_points(&cubic(), other, data, 0, &mut h1, &mut h2, &g, tol);
            (result, h1.parameter(state).to_bits(), bits(h2.vector(other, &g)))
        };
        let q = point(2.0, 1.5);
        for data in [coincident(0, 0.4), solved_coincident(0, 0.4)] {
            let (points, h1, h2) = spline_point_dimension_points(&cubic(), &q, &data, &g);
            let expected = (
                points,
                h1.parameter(state, true).to_bits(),
                bits(h2.vector(state, true)),
            );
            assert_eq!(general(&q, &data), expected);
        }
        let line = crate::construct::bond::tests::line((0.0, 1.5), (1.0, 0.0));
        for data in [tangent(0.4, false), tangent(0.5, true)] {
            let (points, h1, h2) = spline_line_dimension_points(&cubic(), &line, &data, &g);
            let expected = (
                points,
                h1.parameter(state, true).to_bits(),
                bits(h2.vector(state, true)),
            );
            assert_eq!(general(&line, &data), expected);
        }
    }

    #[test]
    fn a_tangent_line_that_no_solve_wrote_gets_the_turning_point_of_the_line() {
        // The cubic has the horizontal tangent at P(0.5) = (2, 1.5).
        let g = globals();
        let line = crate::construct::bond::tests::line((0.0, 1.5), (1.0, 0.0));
        let data = tangent(0.4, false);
        let (result, h1, h2) = spline_line_dimension_points(&cubic(), &line, &data, &g);
        assert_eq!(result, 3);
        assert!((h1.parameter(g.view.state, true) - 0.5).abs() < 1.0e-9);
        assert!((h2.vector(g.view.state, true) - Vec2::new(2.0, 1.5)).length() < 1.0e-9);
        let (result, corrected) = spline_line_correct_dimension_points(&cubic(), &line, &data, 0.0, &g);
        assert_eq!((result, corrected), (1, h1));
        // A parallel line at the distance 1.5 has the same turning point, and the distance does not agree with 0.
        let above = crate::construct::bond::tests::line((0.0, 3.0), (1.0, 0.0));
        let (result, _, h2) = spline_line_dimension_points(&cubic(), &above, &data, &g);
        assert_eq!(result, 3);
        assert!((h2.vector(g.view.state, true) - Vec2::new(2.0, 3.0)).length() < 1.0e-9);
        assert_eq!(
            spline_line_correct_dimension_points(&cubic(), &above, &data, 0.0, &g),
            (0, HelpParameter::new(false))
        );
        assert_eq!(
            spline_line_correct_dimension_points(&cubic(), &above, &data, -1.5, &g).0,
            -1
        );
    }

    #[test]
    fn a_tangent_line_with_a_solved_help_parameter_gets_the_projection_of_the_point() {
        let g = globals();
        let line = crate::construct::bond::tests::line((0.0, 1.0), (1.0, 0.0));
        let (result, h1, h2) = spline_line_dimension_points(&cubic(), &line, &tangent(0.5, true), &g);
        assert_eq!((result, h1.parameter(g.view.state, true)), (3, 0.5));
        assert_eq!(h2.vector(g.view.state, true), Vec2::new(2.0, 1.0));
    }

    #[test]
    fn the_turning_point_of_a_spline_and_a_circle_gives_the_bits_of_the_original() {
        // The TANGENT of the circle 17 and the cubic spline 16 of `feat_2687_12` (step 19, `add_d`), with the help
        // parameter 0.5 at the spline end. Measured with gdb in `measured_circle_root` (0x2b7070): the projection
        // (0x77dc90) of the centre from 0.5, the two vectors of the help points after `DCM2_parametric_turning_point`
        // (0x781de0), and the root 1.
        let g = globals();
        let points = [
            [105.015, -5.966, 1.0],
            [105.953, -4.996, 1.0],
            [107.032, -4.977, 1.0],
            [107.957_000_000_000_01, -5.966, 1.0],
        ];
        let curve = BsCurve::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], points.to_vec());
        let s = spline(&curve);
        let c = crate::construct::bond::tests::circle(107.5, -4.0, 0.6);
        let kinds = (GeometryKind::CIRCLE, GeometryKind::SPLINE);
        let mut data = DimensionData::new(ConstraintKind::TANGENT, false, 0.0, 0, None, Some(kinds));
        let mut end = ParameterEnd::new(false);
        end.help.new_parameter(0.5, UNIT, g.epsilon);
        data.parameters[1] = Some(end);
        data.help_points[1] = true;
        let bits = |v: Vec2| (v.x.to_bits(), v.y.to_bits());
        let mut ho = HelpVector::default();
        let spline_point = help_parameter_point(&s, &end.help, &g.view);
        ho.new_vector(crate::measure::dimension_points::gm_projected_point(spline_point, &c, &g).0);
        let (out, _) = parametric_circle_turning_point(&s, 0.5, &c, &ho, &g, 0);
        let (t, q) = out.expect("the projection of the centre converges");
        assert_eq!(t.to_bits(), 0x3FE5_C5CE_3479_3572, "the parameter of the turning point");
        assert_eq!(
            bits(q),
            (0x405A_D338_E287_4E99, 0xC012_4363_2ACC_86F1),
            "the point of the circle"
        );
        let mut hs = HelpParameter::new(false);
        hs.new_parameter(t, UNIT, g.epsilon);
        assert_eq!(
            bits(help_parameter_point(&s, &hs, &g.view)),
            (0x405A_C215_1BCA_1DBE, 0xC015_4C8F_714E_67EF),
            "the point of the spline"
        );
        let root = crate::measure::help_root::measured_curve_circle_root(&c, &s, &data, false, &g);
        assert_eq!(root.0, 1);
    }

    #[test]
    fn a_point_off_a_spline_gives_check_ends() {
        let g = globals();
        let mut data = coincident(1, 0.5);
        data.parameters[1].as_mut().expect("the spline end").mask |= 1;
        let (result, _) = point_spline_correct_dimension_points(&point(2.0, 3.0), &cubic(), &data, 0.0, &g);
        assert_eq!(result, 0);
        // The point at the lower end of the spline gives the parameter of that end to the spline (end 1).
        let (result, help) = point_spline_correct_dimension_points(&point(0.0, 0.0), &cubic(), &data, 0.0, &g);
        assert_eq!((result, help.parameter(g.view.state, true)), (1, 0.0));
    }

    #[test]
    fn the_projection_of_b3_spline_point_converges_to_the_parameter_of_the_original() {
        // Measured with gdb: five Newton steps from 0.25, then improve_solution with no change.
        let g = globals();
        let (ok, p, t) = parametric_projected_point(Vec2::new(1.2, 1.6), 0.25, &quadratic(), &g);
        assert!(ok);
        assert_eq!(t.to_bits(), 0x3FD2_903A_C252_08CF);
        assert_eq!(p, quadratic().spline_evaluator(&g.view, t, true, PN_DEFAULT).point);
        let data = coincident(1, 0.25);
        let (ok, relaxed) = dm_get_parameter(&data, false, &quadratic(), &point(1.2, 1.6), &g);
        assert!(ok);
        assert_eq!(relaxed.to_bits(), 0x3FD2_903A_C252_08CF);
        // The point is not on the curve: the original gives 0 for the two calls of the add.
        assert!(!dm_like_minimum_distance(&point(1.2, 1.6), &quadratic(), &data, &g));
    }

    #[test]
    fn the_clamped_ends_of_b3_comsol_spline_project_onto_their_knots() {
        // Measured with gdb in DCM2_r_pa_p: t, P, and P′ at the two ends, and v = (q − P) × P′.
        let g = globals();
        let cases = [
            (
                0.0,
                Vec2::new(0.0, 0.0),
                [0x4008_0000_0000_0000_u64, 0x4018_0000_0000_0000],
                0_u64,
            ),
            (
                1.0,
                Vec2::new(4.0, 0.0),
                [0x4008_0000_0000_0000, 0xC018_0000_0000_0000],
                0x8000_0000_0000_0000,
            ),
        ];
        for (end, q, first_bits, v_bits) in cases {
            let data = coincident(0, end);
            let (ok, t) = dm_relax_parameter(&data, true, &cubic(), &point(q.x, q.y), &g);
            assert!(ok);
            assert_eq!(t.to_bits(), f64::to_bits(end));
            let (p, first) = parametric_point(&cubic(), &g.view, t, PN_DEFAULT);
            assert_eq!(p, q);
            assert_eq!([first.x.to_bits(), first.y.to_bits()], first_bits);
            assert_eq!((q - p).cross(first).to_bits(), v_bits);
            assert!(dm_like_minimum_distance(&cubic(), &point(q.x, q.y), &data, &g));
        }
    }

    /// The data of [`coincident`] with the bit 0 of the flag word +36 of the end of the spline (a solve wrote the
    /// parameter), as at the abort count 246 of `b3_comsol_spline`.
    fn solved_coincident(spline_end: usize, t: f64) -> DimensionData {
        let mut data = coincident(spline_end, t);
        data.parameters[spline_end].as_mut().expect("a help parameter").mask |= 1;
        data
    }

    #[test]
    fn the_help_points_of_the_clamped_ends_of_b3_comsol_spline_give_the_bits_of_the_original() {
        // Measured with gdb at 0x395280 (the abort counts 246 and 692): t, P(t) = the point, e = 0, and the result 1.
        let g = globals();
        for (t, q) in [(1.0, Vec2::new(4.0, 0.0)), (0.0, Vec2::new(0.0, 0.0))] {
            let data = solved_coincident(0, t);
            let (points, h1, h2) = spline_point_dimension_points(&cubic(), &point(q.x, q.y), &data, &g);
            assert_eq!(points, 3);
            assert_eq!(h1.base.to_bits(), f64::to_bits(t));
            assert_eq!(h1.reset_state, 3);
            assert_eq!(help_parameter_point(&cubic(), &h1, &g.view), q);
            assert_eq!(h2.vector(g.view.state, true), q);
            let (result, help) = spline_point_correct_dimension_points(&cubic(), &point(q.x, q.y), &data, 0.0, &g);
            assert_eq!(result, 1);
            assert_eq!(help, h1);
        }
    }

    #[test]
    fn the_opposite_sign_of_the_distance_gives_the_result_minus_1() {
        let g = globals();
        let data = solved_coincident(0, 1.0);
        let (result, _) = spline_point_correct_dimension_points(&cubic(), &point(4.0, 1.0), &data, -1.0, &g);
        assert_eq!(result, -1);
    }

    #[test]
    fn the_jiggle_of_an_end_parameter_turns_back_into_the_limits() {
        // The clamped cubic has P′(1) = 3 (P3 − P2) = (3, −6) and P′(0) = 3 (P1 − P0) = (3, 6), thus |P′| = √45 at
        // the two ends. The factor 0.4 keeps the sign of s, and the factor 0.6 negates it.
        let g = globals();
        let size = 1.0e-3;
        let len = Vec2::new(3.0, -6.0).length();
        let step = |factor: f64| ((factor + 1.0) * f64::from_bits(0x3FFF_A890_7D10_4BFE)) * (size / len);
        let high = spline_jiggle_value(&cubic(), 1.0, 0.4, size, &g);
        assert_eq!(high.to_bits(), (1.0 - step(0.4)).to_bits(), "more than hi gives m − s");
        let low = spline_jiggle_value(&cubic(), 0.0, 0.6, size, &g);
        assert_eq!(
            low.to_bits(),
            (0.0 + step(0.6)).to_bits(),
            "less than lo gives m − (−s)"
        );
        let middle = spline_jiggle_value(&cubic(), 0.5, 0.4, size, &g);
        assert!(middle > 0.5 && middle < 0.5 + 1.0e-3);
    }

    #[test]
    fn an_end_that_no_solve_wrote_gets_the_turning_point_of_the_point() {
        // The label 42: the projection of the point (2.0, 1.5) from t = 0.4 gives t = 0.5, where the clamped cubic
        // gives the point. The help vector of the point is the point.
        let g = globals();
        let q = Vec2::new(2.0, 1.5);
        let data = coincident(0, 0.4);
        let (points, h1, h2) = spline_point_dimension_points(&cubic(), &point(q.x, q.y), &data, &g);
        assert_eq!(points, 3);
        assert!((h1.parameter(g.view.state, true) - 0.5).abs() < 1.0e-12);
        assert!((help_parameter_point(&cubic(), &h1, &g.view) - q).length() < g.linear);
        assert_eq!(h2.vector(g.view.state, true), q);
        let (result, help) = spline_point_correct_dimension_points(&cubic(), &point(q.x, q.y), &data, 0.0, &g);
        assert_eq!(result, 1);
        assert_eq!(help, h1);
    }

    #[test]
    #[should_panic(expected = "DCM2_get_dimension_points (0x38dea0) of the types 0 and 5 with these help points")]
    fn a_point_before_the_spline_stops() {
        let _ = spline_point_dimension_points(&point(4.0, 0.0), &cubic(), &solved_coincident(1, 1.0), &globals());
    }

    #[test]
    fn check_ends_finds_a_point_at_an_end_of_the_spline() {
        let (data, g) = (solved_coincident(0, 0.5), globals());
        // A target far from the distance and far from zero gives 0.
        let (result, _) = spline_point_correct_dimension_points(&cubic(), &point(4.0, 0.0), &data, 2.0, &g);
        assert_eq!(result, 0);
        // The upper end comes first, then the lower end.
        let ends = [(4.0, 0.0, 1.0), (0.0, 0.0, 0.0)];
        for (x, y, t) in ends {
            let (result, help) = spline_point_check_ends(&cubic(), &point(x, y), &data, 0, 0.0, &g);
            assert_eq!((result, help.parameter(g.view.state, true)), (1, t));
        }
        let (result, _) = spline_point_check_ends(&cubic(), &point(2.0, 5.0), &data, 0, 0.0, &g);
        assert_eq!(result, 0);
    }

    #[test]
    fn the_unit_tangent_and_its_derivative_follow_the_first_two_derivatives() {
        let g = globals();
        let e = parametric_derivatives(&cubic(), 0.5, PN_DEFAULT, &g);
        // P′(0.5) = (4.5, 0) and P″(0.5) = (0, −12): T = (1, 0) and T′ = (0, −12)/4.5.
        assert_eq!((e.first, e.second), (Vec2::new(4.5, 0.0), Vec2::new(0.0, -12.0)));
        assert_eq!(e.tangent, Vec2::new(1.0, 0.0));
        assert_eq!(e.tangent_derivative, Vec2::new(0.0, -12.0 / 4.5));
    }

    #[test]
    fn the_curve_bounds_go_into_the_solver() {
        let mut solver = Newton1d {
            x: 0.0,
            ..Newton1d::default()
        };
        assert!(bracket_parameter(&mut solver, 0.0, 1.0, 1e-8));
        assert_eq!((solver.lower, solver.upper), (0.0, 1.0));
    }

    #[test]
    fn a_parameter_outside_the_limits_moves_to_the_limit() {
        let mut solver = Newton1d {
            x: 1.5,
            ..Newton1d::default()
        };
        assert!(!bracket_parameter(&mut solver, 0.0, 1.0, 1e-8));
        assert_eq!(solver.x, 1.0);
        solver.x = -0.5;
        assert!(!bracket_parameter(&mut solver, 0.0, 1.0, 1e-8));
        assert_eq!(solver.x, 0.0);
        // Within the accuracy, the parameter stays.
        solver.x = 1.0 + 1e-9;
        assert!(bracket_parameter(&mut solver, 0.0, 1.0, 1e-8));
    }

    #[test]
    #[should_panic(expected = "DCM2_parametric::discon_evaluator of a spline with the side 0")]
    fn a_side_of_a_discontinuity_stops() {
        let _ = cubic().spline_evaluator(&globals().view, 0.5, true, 0);
    }

    #[test]
    #[should_panic(expected = "the evaluator (slot 61) of the parametric type 0 comes with task G.7")]
    fn the_evaluator_of_a_point_stops() {
        let _ = parametric_point(&point(0.0, 0.0), &globals().view, 0.5, PN_DEFAULT);
    }

    #[test]
    #[should_panic(expected = "a read of a spline curve of the geometry type 5 with no curve")]
    fn a_spline_with_no_curve_stops() {
        let _ = BondGeometry::new(GeometryKind::SPLINE, GeometryValue::Spline).spline_limits();
    }

    #[test]
    fn two_references_are_equal_only_for_the_same_curve() {
        let copy = CUBIC.clone();
        assert_eq!(cubic(), cubic());
        assert_ne!(cubic(), spline(&copy));
        let wide = ParametricLimits { hi: 2.0, ..UNIT };
        assert_ne!(cubic().spline, Some(SplineRef::new(&CUBIC, wide)));
    }

    #[test]
    fn the_direction_of_an_open_spline_is_the_unit_chord() {
        let view = globals().view;
        // The clamped cubic goes from (0, 0) to (4, 0).
        assert_eq!(cubic().spline_direction(&view, true, false), Vec2::new(1.0, 0.0));
        assert_eq!(cubic().direction(&view), Vec2::new(1.0, 0.0));
    }

    #[test]
    fn the_direction_of_a_closed_spline_goes_to_the_second_control_point() {
        let closed = BsCurve::new(
            3,
            vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
            vec![[0.0, 0.0, 1.0], [1.0, 2.0, 1.0], [3.0, 2.0, 1.0], [0.0, 0.0, 1.0]],
        );
        let g = spline(&closed);
        let view = globals().view;
        assert_eq!(g.spline_direction(&view, true, false), Vec2::new(1.0, 2.0));
        assert_eq!(g.spline_direction(&view, true, true), Vec2::new(1.0, 2.0).normalised());
    }

    /// A copy of a closed spline (`DCM2_copy_geometry`) reads the direction of the spline with `(false, true)`, thus
    /// normalised and not turned, and turns it with its own transform. The value is the start of the curve with the
    /// transform of the copy.
    #[test]
    fn a_copy_of_a_spline_turns_the_normalised_direction_of_the_spline() {
        let closed = BsCurve::new(
            3,
            vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
            vec![[1.0, 0.0, 1.0], [1.0, 2.0, 1.0], [3.0, 2.0, 1.0], [1.0, 0.0, 1.0]],
        );
        let mut view = globals().view;
        view.state = crate::model::view::ApplyState(1);
        let mut copy = BondGeometry {
            copy: true,
            ..spline(&closed)
        };
        copy.slots.slots[view.state.slot()].set_rotation(core::f64::consts::FRAC_PI_2);
        let t = copy.transform(&view);
        let d = Vec2::new(0.0, 2.0).normalised();
        let turned = Vec2::new((t.c * d.x) + (d.y * t.s), ((-t.s) * d.x) + (d.y * t.c));
        assert_eq!(copy.spline_direction(&view, true, false), turned);
        assert_eq!(copy.direction(&view), turned.normalised());
        assert_eq!(copy.spline_direction(&view, false, false), d);
        assert_eq!(
            copy.value(&view),
            t.apply_with_tolerance(Vec2::new(1.0, 0.0), view.epsilon)
        );
    }

    #[test]
    #[should_panic(expected = "the scale direction (+688) of the scalability 2")]
    fn the_direction_of_a_scalable_spline_stops() {
        let g = BondGeometry {
            spline: Some(SplineRef {
                scalability: 2,
                ..SplineRef::new(&CUBIC, UNIT)
            }),
            ..cubic()
        };
        let _ = g.spline_direction(&globals().view, true, true);
    }

    /// A residual f(x) for the bracket search, with a record of the evaluations.
    struct Probe<F: Fn(f64) -> f64> {
        f: F,
        xs: Vec<f64>,
    }

    impl<F: Fn(f64) -> f64> Nr1Interface for Probe<F> {
        fn data(&mut self, r: &mut f64, d: &mut f64, x: f64) -> bool {
            self.xs.push(x);
            *r = (self.f)(x);
            *d = 0.0;
            true
        }
        fn solved(&self, r: f64) -> bool {
            1e-8 > r.abs()
        }
        fn solved_low(&self, r: f64) -> bool {
            1e-8 > r.abs()
        }
        fn max_step(&self) -> Option<f64> {
            None
        }
    }

    fn solver_at(x: f64, residual: f64) -> Newton1d {
        Newton1d {
            x,
            residual,
            lower: 0.0,
            upper: 1.0,
            ..Newton1d::default()
        }
    }

    #[test]
    fn the_bracket_search_steps_up_then_bisects_to_the_root() {
        let acc = 1.0e-10;
        let c = 0.5 + 5.0 * acc;
        let mut si = Probe {
            f: |x| x - c,
            xs: Vec::new(),
        };
        let mut solver = solver_at(0.5, 0.5 - c);
        bracket_search(&mut si, &mut solver, acc);
        // x, a, b, the two up steps (the second has the sign change), then L and R of the bisection.
        let b1 = (0.5 + acc) + ((0.5 + acc) - (0.5 - acc)) * 1.6;
        let b2 = b1 + (b1 - (0.5 - acc)) * 1.6;
        assert_eq!(si.xs[..7], [0.5, 0.5 - acc, 0.5 + acc, b1, b2, 0.5, b2]);
        assert!((solver.x - c).abs() < acc, "{} {}", solver.x, c);
        assert_eq!(solver.residual, solver.x - c);
    }

    #[test]
    fn the_bracket_search_with_no_sign_change_keeps_the_smaller_end() {
        // A minimum of |r| at 0.25 with no root: the steps go down and up to the bounds of the solver, and the
        // residual at x is the smallest.
        let mut si = Probe {
            f: |x| 1.0e-9 + (x - 0.25) * (x - 0.25),
            xs: Vec::new(),
        };
        let mut solver = solver_at(0.25, 2.0);
        bracket_search(&mut si, &mut solver, 0.01);
        assert_eq!(solver.x, 0.25);
        assert_eq!(solver.residual, 1.0e-9);
        // A start residual that is larger than r(a) gives the solver the pair of a.
        let mut si = Probe {
            f: |x| 1.0e-9 + (x - 0.25),
            xs: Vec::new(),
        };
        let mut solver = solver_at(0.75, 0.5);
        bracket_search(&mut si, &mut solver, 0.01);
        assert!(solver.x < 0.75);
        assert_eq!(solver.residual, (si.f)(solver.x));
    }

    #[test]
    fn a_failed_turning_point_gives_0_and_the_correction_goes_to_check_ends() {
        // The projection of (−2, −4) onto the clamped cubic from t = 0.1 does not converge.
        let g = globals();
        let q = Vec2::new(-2.0, -4.0);
        assert!(!parametric_projected_point(q, 0.1, &cubic(), &g).0);
        let data = coincident(0, 0.1);
        let (points, h1, h2) = spline_point_dimension_points(&cubic(), &point(q.x, q.y), &data, &g);
        assert_eq!((points, h1.base, h1.reset_state), (0, 0.1, 3));
        assert_eq!(h2.vector(g.view.state, true), q);
        let (result, _) = spline_point_correct_dimension_points(&cubic(), &point(q.x, q.y), &data, 0.0, &g);
        assert_eq!(result, 0);
        // The same order with the point first.
        let data = coincident(1, 0.1);
        let (points, p, h2) = point_spline_dimension_points(&point(q.x, q.y), &cubic(), &data, &g);
        assert_eq!((points, p, h2.base), (0, q, 0.1));
        let (result, _) = point_spline_correct_dimension_points(&point(q.x, q.y), &cubic(), &data, 0.0, &g);
        assert_eq!(result, 0);
    }

    #[test]
    fn a_relax_past_the_upper_limit_gives_the_limit_outside_the_kept_states() {
        // A point on the tangent past the end t = 1 of the cubic: the projection steps to the upper limit two times
        // and stops with the status 8 and the result 1.0.
        let g = globals();
        let (end, tangent) = parametric_point(&cubic(), &g.view, 1.0, PN_DEFAULT);
        let q = end + tangent * (2.0 / tangent.length());
        let (ok, _, t, info) = projected_point_in_mode(q, 0.7, &cubic(), &g, 0);
        assert_eq!((ok, t, info.status, info.result), (false, 0.7, 8, 1.0));
        let data = coincident(1, 0.7);
        for (state, expected) in [(0, 1.0), (4, 1.0), (11, 1.0), (2, 0.7), (7, 0.7), (12, 0.7)] {
            let mut g = globals();
            g.view.state = crate::model::view::ApplyState(state);
            let relaxed = dm_relax_parameter(&data, false, &cubic(), &point(q.x, q.y), &g);
            assert_eq!(relaxed, (false, expected), "the state {state}");
        }
        assert_eq!(
            (0..15).filter(|&s| relax_keeps_help_parameter(s)).collect::<Vec<_>>(),
            [2, 5, 6, 7, 8, 9, 12, 13]
        );
        // Another failed status keeps the help parameter in each state.
        let other = NrSolveInfo {
            status: 15,
            result: 0.25,
        };
        assert_eq!(failed_relax_parameter(0, other, 0.7), 0.7);
    }
}
