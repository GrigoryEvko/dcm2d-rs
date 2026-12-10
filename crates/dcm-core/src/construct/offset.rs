//! The offset curves in the constructions: the evaluator of `DCM2_offset_curve` and the base curve of an offset.
//!
//! An offset curve has no own shape. Its value at the parameter t is the value of its base curve (+392) at t, moved by
//! the signed distance along the unit normal of the base curve (`DCM2_geometry::build_offset_data`, 0x5d8540). The base
//! curve uses its own transforms, and the offset uses only the offset 1 of its own transform: the distance
//! (`offset_distance`, slot 129). Thus the rigid transform of an offset is the rigid transform of its base
//! (`DCM2_offset_curve::rigid_body`, 0x5d6ca0).
//!
//! The port has the offset of an ellipse. A bond geometry of an offset curve has the type of the offset, the value of
//! its base curve, and an [`OffsetCurve`] with the transforms of the base and the distance.

use d3u::geom::Vec2;

use super::geometry::{BondGeometry, ViewContext};
use super::spline_root::CurveDerivatives;
use crate::model::kinds::GeometryKind;
use crate::model::status::TStatus;
use crate::model::view::TransformSlots;

/// The curve of the base of an offset curve that a bond borrows from its system: the spline, the conic, or the
/// parametric curve of the application of the base geometry (+392). An ellipse base borrows nothing.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct BaseCurve<'a> {
    /// The spline of a spline base
    pub spline: Option<super::spline_root::SplineRef<'a>>,
    /// The conic of a conic base
    pub conic: Option<super::geometry::ConicRef<'a>>,
    /// The parametric curve of the application of a parametric base
    pub parametric: Option<super::parametric::ParametricRef<'a>>,
}

/// The offset part of a bond geometry: the base curve and the distance of a `DCM2_orig_offset_curve`.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct OffsetCurve<'a> {
    /// The type of the base curve (+392)
    pub base_kind: GeometryKind,
    /// The five transform slots of the base curve
    pub base_slots: TransformSlots,
    /// The signed distance from the parent (+416)
    pub distance: f64,
    /// The parent (+400, slot 116 `offset_parent`) is the base curve, not an other offset curve
    pub parent_is_base: bool,
    /// The manager globals byte +19 (`use_best_code`): the second derivative of [`build_offset_data`] reads the third
    /// derivative of the base with slot 61 if it is set
    pub best_code: bool,
    /// The curve of the base that the bond borrows
    pub base_curve: BaseCurve<'a>,
}

/// Return `s·v`: the operator `operator*(double, D3U_vec2 const&)` rounds each product. O(1).
fn scaled(s: f64, v: Vec2) -> Vec2 {
    Vec2::new(s * v.x, s * v.y)
}

/// The point and the first two derivatives of an offset curve with the distance `d`, from the point P, the derivatives
/// P′ and P″ of the base curve, and the third derivative P‴ of the base curve (or `None` if the caller asks for no
/// second derivative): `DCM2_geometry::build_offset_data(curve_data, d, &Q, &Q′, &Q″)` (0x5d8540). O(1).
///
/// With w = |P′| (`D3U_vec2::length`): if ε₁₀ ≤ w (`comisd` with `jbe`, thus a NaN takes this branch too), u =
/// `normalise(P′)` and n = (u.y, −u.x). Then Q = P + d·n, k = u·P″, Q′ = P′ + (d/w)·((P″.y, −P″.x) − k·n), and Q″ =
/// P″ + (d/w²)·((w·(P‴.y, −P‴.x) − (k + k)·(P″.y, −P″.x)) + ((k·k)·3 − P′·P‴ − P″·P″)·n). Else Q = P, Q′ = P′, and
/// Q″ = P″.
#[must_use]
pub fn build_offset_data(e: CurveDerivatives, third: Option<Vec2>, d: f64, epsilon: f64) -> CurveDerivatives {
    let (p, first, second) = (e.point, e.first, e.second);
    let w = first.length();
    if !crate::branch::jbe(epsilon, w) {
        return e;
    }
    let u = first.normalised();
    let n = Vec2::new(u.y, -u.x);
    let point = p + scaled(d, n);
    let k = u.dot(second);
    let normal_second = Vec2::new(second.y, -second.x);
    let first_out = first + scaled(d / w, normal_second - scaled(k, n));
    let second_out = third.map_or(second, |p3| {
        let normal_third = Vec2::new(p3.y, -p3.x);
        let c = k * k * 3.0 - first.dot(p3);
        let c = c - second.dot(second);
        let v = scaled(w, normal_third) - scaled(k + k, normal_second);
        let v = v + scaled(c, n);
        second + scaled(d / (w * w), v)
    });
    CurveDerivatives {
        point,
        first: first_out,
        second: second_out,
    }
}

/// P″ at the parameter `t` of the base curve `base` of an offset: slot 61 with `true`, the side 2, and only the output
/// P″ (a parametric curve of the application asks its evaluator only for P″). O(p²) in the degree of a spline.
///
/// # Panics
///
/// For a base that is not an ellipse, a spline, a conic, or a parametric curve (task C.1ew).
fn base_second_derivative(base: &BondGeometry, ctx: &ViewContext, t: f64) -> Vec2 {
    let side = super::spline_root::PN_DEFAULT;
    match base.kind {
        GeometryKind::ELLIPSE => base.ellipse_evaluator(ctx, t, true).second,
        GeometryKind::SPLINE => base.spline_evaluator(ctx, t, true, side).second,
        GeometryKind::CONIC => base.conic_evaluator(ctx, t, true).second,
        GeometryKind::PARAMETRIC => {
            base.parametric_app_evaluator(ctx, t, true, side, [false, false, true])
                .second
        }
        other => panic!(
            "the evaluator of the base of the geometry type {} of an offset curve comes with task C.1ew",
            other.0
        ),
    }
}

/// `DCM2_geometry::estimate_3rd_derivative(t, true, DCM_PN_DEFAULT)` (0x77ae00) of the base curve of an offset with
/// no extension: the difference quotient of P″ (slot 61 with `true`, [`base_second_derivative`]). O(p²) in the degree
/// of a spline.
///
/// 1. P″(t).
/// 2. The step h is 100 times the parametric accuracy of the base (+440, slot 187: `calc_par_acc` of its limits).
/// 3. Slot 199 (`bounds_handler`): the `DCM2_period_limits` of an ellipse and of a curve with no limits (a periodic
///    spline, or a periodic parametric curve with no discontinuity) gives 0 (`BH_step_over_bound`, 0x2b9c70), thus h
///    keeps its sign. The `DCM2_para_limits` of a spline, a conic, or a parametric curve with limits gives
///    `DCM2_limit_handler::BH_step_over_bound` (0x2b9a40, [`crate::numeric::second_rows::step_over_bound`]): 1 negates
///    h, and 2 gives (0, 0).
/// 4. The side `DCM_PN_DEFAULT` skips the discontinuity test (`is_discon` runs only for the sides 0 and 1).
/// 5. The result is (P″(t + h) − P″(t))/h, with `D3U_vec2::operator/`.
///
/// # Panics
///
/// For a base with a `DCM2_gen_bound_handler` (the discontinuities of a parametric curve): its `BH_step_over_bound`
/// comes with task C.1ew. Also for the panics of [`base_second_derivative`].
fn estimate_base_third_derivative(base: &BondGeometry, ctx: &ViewContext, t: f64) -> Vec2 {
    let p2 = base_second_derivative(base, ctx, t);
    let mut h;
    if base.kind == GeometryKind::ELLIPSE {
        h = crate::model::help_parameter::ParametricLimits::ELLIPSE.accuracy(ctx.epsilon) * 100.0;
    } else {
        let general = base.parametric.is_some_and(|r| {
            matches!(
                r.curve.handler,
                Some(crate::model::parametric::BoundHandler::General(_))
            )
        });
        assert!(
            !general,
            "BH_step_over_bound of the base of the geometry type {} with discontinuities in estimate_3rd_derivative \
             (0x77ae00) of an offset curve comes with task C.1ew",
            base.kind.0
        );
        let limits = base.spline_limits();
        let accuracy = limits.accuracy(ctx.epsilon);
        h = accuracy * 100.0;
        // A base with no limits has a `DCM2_period_limits`, whose `BH_step_over_bound` (0x2b9c70) gives 0.
        if limits.limited {
            let bounds = crate::numeric::parameter_bounds::ParaLimits {
                hi: limits.hi,
                lo: limits.lo,
                accuracy,
            };
            match crate::numeric::second_rows::step_over_bound(bounds, t, h) {
                1 => h = -h,
                2 => return Vec2::new(0.0, 0.0),
                _ => {}
            }
        }
    }
    let q2 = base_second_derivative(base, ctx, t + h);
    let d = q2 - p2;
    Vec2::new(d.x / h, d.y / h)
}

impl<'a> BondGeometry<'a> {
    /// The offset part of the geometry.
    ///
    /// # Panics
    ///
    /// If the geometry is not an offset curve.
    #[must_use]
    pub fn offset_curve(&self) -> OffsetCurve<'a> {
        self.offset.expect("the bond geometry is an offset curve")
    }

    /// The base curve of an offset curve: slot 114 (`offset_base`, 0x5d6d00), the geometry +392 with its own
    /// transforms, and the spline, the conic, or the parametric curve that it borrows. O(1).
    ///
    /// # Panics
    ///
    /// If the geometry is not an offset curve.
    #[must_use]
    pub fn offset_base(&self) -> BondGeometry<'a> {
        let offset = self.offset_curve();
        BondGeometry {
            slots: offset.base_slots,
            spline: offset.base_curve.spline,
            conic: offset.base_curve.conic,
            parametric: offset.base_curve.parametric,
            ..BondGeometry::new(offset.base_kind, self.value)
        }
    }
}

impl BondGeometry<'_> {
    /// Slot 129 of an offset curve: `DCM2_orig_offset_curve::offset_distance(transformed)` (0x5d7940). The distance
    /// +416, and with `transformed` and a state other than 0 the offset 1 of the transform of the offset curve
    /// (`apply_tr_offset_1_to`, 0x5b86d0). O(1).
    ///
    /// # Panics
    ///
    /// If the geometry is not an offset curve.
    #[must_use]
    pub fn offset_distance(&self, ctx: &ViewContext, transformed: bool) -> f64 {
        let d = self.offset_curve().distance;
        if transformed && ctx.state.0 != 0 {
            self.apply_offset_1_to(d, ctx)
        } else {
            d
        }
    }

    /// Slot 130 of an offset of an ellipse: `DCM2_offset_curve::offset_vector(t, transformed)` (0x5d6de0), the vector
    /// from the base curve to the offset curve at the parameter t. O(1).
    ///
    /// P′ is the first derivative of the base curve (+392, slot 61 with `transformed` and the side 2), and w = |P′|.
    /// If E ≤ w (the manager globals +104, `comisd` with `jbe`: a NaN also takes this branch), u = P′/w
    /// (`operator/=`). Else u = (0, 0). The result is d·(u.y, −u.x), with d = `offset_distance(transformed)` (slot
    /// 129).
    ///
    /// # Panics
    ///
    /// If the geometry is not an offset of an ellipse.
    #[must_use]
    pub fn offset_vector(&self, ctx: &ViewContext, t: f64, transformed: bool) -> Vec2 {
        let base = self.offset_base();
        assert!(
            base.kind == GeometryKind::ELLIPSE,
            "the offset vector of an offset of the geometry type {} (0x5d6de0) has no port (task C.1ew)",
            base.kind.0
        );
        let first = base.ellipse_evaluator(ctx, t, transformed).first;
        let w = first.length();
        let u = if crate::branch::jbe(ctx.epsilon, w) {
            Vec2::new(first.x / w, first.y / w)
        } else {
            Vec2::ZERO
        };
        scaled(self.offset_distance(ctx, transformed), Vec2::new(u.y, -u.x))
    }

    /// Slot 61 of an offset curve with no extension and the side 2: [`Self::offset_curve_evaluator`] with
    /// `DCM_PN_DEFAULT`. O(p²) in the degree of a spline base.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::offset_curve_evaluator`].
    #[must_use]
    pub fn offset_evaluator(&self, ctx: &ViewContext, t: f64, transformed: bool, second: bool) -> CurveDerivatives {
        self.offset_curve_evaluator(ctx, t, transformed, super::spline_root::PN_DEFAULT, second)
    }

    /// Slot 61 of an offset curve with no extension: `DCM2_offset_curve::parametric_evaluator(t, &Q, &Q′, &Q″, null,
    /// transformed, side, false)` (0x5d8b60). O(p²) in the degree of a spline base.
    ///
    /// d = `offset_distance(transformed)` (slot 129), then `DCM2_curve_data(base, t, transformed, side)` (0x2c0370)
    /// gives P, P′, and P″ of the base curve (slot 61 of the base with the three outputs, thus a parametric curve of the
    /// application gets one callback with the three outputs), then [`build_offset_data`]. The extensions of the base
    /// are off during the call (`DCM2_disable_parametric_extensions`), and the port has none. With `second`, the base
    /// gives P‴ for Q″: slot 61 with `transformed` and the side 2 if the manager globals byte +19
    /// ([`OffsetCurve::best_code`]) is set, else `DCM2_geometry::estimate_3rd_derivative(t, true, DCM_PN_DEFAULT)`
    /// (0x77ae00, the private function `estimate_base_third_derivative`). The side has no effect on an ellipse and on
    /// a conic.
    ///
    /// # Panics
    ///
    /// For a base that is not an ellipse, a spline, a conic, or a parametric curve, for the exact P‴ of a base that is
    /// not an ellipse or a spline, and for the panics of the evaluators of the base.
    #[must_use]
    pub fn offset_curve_evaluator(
        &self,
        ctx: &ViewContext,
        t: f64,
        transformed: bool,
        side: i32,
        second: bool,
    ) -> CurveDerivatives {
        let base = self.offset_base();
        let d = self.offset_distance(ctx, transformed);
        let curve = match base.kind {
            GeometryKind::ELLIPSE => {
                let e = base.ellipse_evaluator(ctx, t, transformed);
                CurveDerivatives {
                    point: e.point,
                    first: e.first,
                    second: e.second,
                }
            }
            GeometryKind::SPLINE => base.spline_evaluator(ctx, t, transformed, side),
            GeometryKind::CONIC => base.conic_evaluator(ctx, t, transformed),
            GeometryKind::PARAMETRIC => {
                base.parametric_app_evaluator(ctx, t, transformed, side, super::parametric::ALL_THREE)
            }
            other => panic!(
                "the evaluator of an offset of the geometry type {} (0x5d8b60) comes with task C.1ew",
                other.0
            ),
        };
        let third = second.then(|| {
            if self.offset_curve().best_code {
                match base.kind {
                    GeometryKind::ELLIPSE => base.ellipse_evaluator(ctx, t, true).third,
                    GeometryKind::SPLINE => base.spline_third_derivative(ctx, t, true, super::spline_root::PN_DEFAULT),
                    other => panic!(
                        "the exact third derivative (slot 61) of the base of the geometry type {} of an offset curve \
                         in build_offset_data (0x5d8540) comes with task C.1ew",
                        other.0
                    ),
                }
            } else {
                estimate_base_third_derivative(&base, ctx, t)
            }
        });
        build_offset_data(curve, third, d, ctx.epsilon)
    }
}

/// Slot 129 of a bond geometry with `transformed`: the distance of an offset curve
/// ([`BondGeometry::offset_distance`]), or 0.0 for each other geometry (`DCM2_geometry::offset_distance`, 0x5d6d30).
/// O(1).
#[must_use]
pub fn slot_offset_distance(g: &BondGeometry, ctx: &ViewContext) -> f64 {
    if g.offset.is_some() {
        g.offset_distance(ctx, true)
    } else {
        0.0
    }
}

/// The root of a bond between two curves of one offset tree: `DCM2_r_offset_offset(b)` (0x7693d0). O(1).
///
/// With d1 = slot 129 of the geometry that moves and d2 = slot 129 of the partner (each with `true`): the root is 2 if
/// d1 > d2 (`comisd` and `setnbe`, thus a NaN gives `false`), else 1. With the order byte (+40) clear, the root is 1 if
/// d1 > d2, else 2. `set_root` writes the root, and the result is the root.
///
/// # Panics
///
/// If the bond has no geometry that moves or no partner.
pub fn r_offset_offset(b: &mut super::bond::BondData) -> i32 {
    let ctx = b.globals.view;
    let fixed = slot_offset_distance(b.fixed(), &ctx);
    let moving = slot_offset_distance(b.moving(), &ctx);
    let above = moving > fixed;
    let root = if b.order {
        i32::from(above) + 1
    } else if above {
        1
    } else {
        2
    };
    b.set_root(root);
    root
}

/// The construction of an offset curve that moves: `DCM2_c_offset_g(b)` (0x769590). The offset curve changes its
/// distance, not its position. O(k) in the iterations of the measure.
///
/// 1. `DCM2_m_1d(b, info)` ([`m_1d_info`](crate::measure::m_1d::m_1d_info)). A `false` flag gives
///    [`TStatus::Failed`] with no change.
/// 2. m = `meas()`, v = `pos_dir()`, and t = `t1()` of the info.
/// 3. P′ is slot 61 of the parent of the offset curve (slot 116, `offset_parent`) at t, with `true` and the side 2. u =
///    `D3U_vec2::normalised(P′)` and w = `!u` = (u.y, −u.x).
/// 4. s = −1.0 if 0 ≥ v·w (`cmpgesd` and `blendvpd`, thus a NaN gives 1.0), else 1.0. δ = (+64 − m)·s.
/// 5. With d = slot 129 of the offset curve (`true`), read two times: `then_offset_1((δ + d) − d, false)` on the slot of
///    the present state of the offset curve. The result is [`TStatus::Exact`].
///
/// # Panics
///
/// For a parent that is an offset curve (an offset of an offset, task C.1ew), and for the panics of the measure.
pub fn c_offset_g(b: &mut super::bond::BondData) -> TStatus {
    let (ok, info) = crate::measure::m_1d::m_1d_info(b);
    if !ok {
        return TStatus::Failed;
    }
    let meas = info.meas();
    let direction = info.pos_dir();
    let ctx = b.globals.view;
    let moving = *b.moving();
    assert!(
        moving.offset_curve().parent_is_base,
        "slot 61 of the parent of an offset of an offset curve in DCM2_c_offset_g (0x769590) comes with task C.1ew"
    );
    let parent = moving.offset_base();
    let (_, first) = super::spline_root::parametric_point(&parent, &ctx, info.t1(), 2);
    let u = first.normalised();
    let w = Vec2::new(u.y, -u.x);
    let sign = if 0.0 >= direction.dot(w) { -1.0 } else { 1.0 };
    let delta = (b.value - meas) * sign;
    let moved = delta + moving.offset_distance(&ctx, true);
    let distance = moving.offset_distance(&ctx, true);
    let k = ctx.state.slot();
    let geometry = b.moving.as_mut().expect("the bond has the offset curve that moves");
    super::circle_centre::then_offset_1(&mut geometry.slots.slots[k], moved - distance);
    TStatus::Exact
}

/// The construction of a bond between two curves of one offset tree: `DCM2_c_offset_offset(b)` (0x769450). The
/// geometry that moves changes only its distance. O(1).
///
/// 1. v = +64 (the value of the bond). With r the root ([`BondData::kept_root`](super::bond::BondData::kept_root)), v
///    becomes −v if the order byte (+40) is set and r = 1, or if it is clear and r = 2.
/// 2. With d_f slot 129 (`true`) of the partner and d slot 129 (`true`) of the geometry that moves
///    ([`slot_offset_distance`]): `then_offset_1((v + d_f) − d, false)` on the slot of the present state of the geometry
///    that moves.
/// 3. If the base curve (slot 114) of the geometry that moves is not the base curve of the partner, `make_equivalent`
///    (0x5c7fe0) of the two bases with the component of the first base. Two geometries of one offset tree that are not
///    copies have the root of the tree as their base, thus this step does not act for them.
///
/// The result is [`TStatus::Exact`].
///
/// # Panics
///
/// For a copy at one end (`DCM2_copy_offset_curve`, whose base can be a different copy: `make_equivalent` of the two
/// bases, task C.1fb), and for a scaled transform of the geometry that moves.
pub fn c_offset_offset(b: &mut super::bond::BondData) -> TStatus {
    let ctx = b.globals.view;
    let (moving, partner) = (*b.moving(), *b.fixed());
    assert!(
        !moving.copy && !partner.copy,
        "DCM2_c_offset_offset (0x769450) of a copy: make_equivalent (0x5c7fe0) of two different bases comes with task \
         C.1fb"
    );
    let root = b.kept_root();
    let value = if (b.order && root == 1) || (!b.order && root == 2) {
        -b.value
    } else {
        b.value
    };
    let fixed = slot_offset_distance(&partner, &ctx);
    let delta = (value + fixed) - slot_offset_distance(&moving, &ctx);
    let k = ctx.state.slot();
    let geometry = b.moving.as_mut().expect("the bond has a geometry that moves");
    super::circle_centre::then_offset_1(&mut geometry.slots.slots[k], delta);
    TStatus::Exact
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_offset_of_a_circle_shaped_curve_moves_the_point_along_the_normal() {
        // The base P(t) = (cos t, sin t) at t = 0: P = (1, 0), P′ = (0, 1), P″ = (−1, 0), P‴ = (0, −1). The normal
        // (u.y, −u.x) of u = (0, 1) is (1, 0), thus the distance 0.5 gives the circle of the radius 1.5.
        let e = CurveDerivatives {
            point: Vec2::new(1.0, 0.0),
            first: Vec2::new(0.0, 1.0),
            second: Vec2::new(-1.0, 0.0),
        };
        let q = build_offset_data(e, Some(Vec2::new(0.0, -1.0)), 0.5, 1.0e-15);
        assert_eq!(q.point, Vec2::new(1.5, 0.0));
        assert_eq!(q.first, Vec2::new(0.0, 1.5));
        assert_eq!(q.second, Vec2::new(-1.5, 0.0));
    }

    /// `DCM2_c_offset_g`: an offset at the distance 0.5 of the circle-shaped ellipse with the radius 2 at the origin,
    /// and a point at (3, 0) with a DISTANCE of 0.25 and no help parameter. The measure goes along the normal at the
    /// near parameter 0, thus the new distance of the offset is 0.75 or 0.25, by the root.
    /// An offset at the distance `distance` of the circle-shaped ellipse with the radius 2 at the origin.
    fn offset_of_circle(distance: f64) -> BondGeometry<'static> {
        use crate::model::geometry::GeometryValue;
        BondGeometry {
            offset: Some(OffsetCurve {
                base_kind: GeometryKind::ELLIPSE,
                base_slots: TransformSlots::default(),
                distance,
                parent_is_base: true,
                best_code: false,
                base_curve: BaseCurve::default(),
            }),
            ..BondGeometry::new(
                GeometryKind::OFFSET_ELLIPSE,
                GeometryValue::Ellipse {
                    centre: Vec2::ZERO,
                    direction: Vec2::new(1.0, 0.0),
                    major_radius: 2.0,
                    minor_radius: 2.0,
                },
            )
        }
    }

    /// `DCM2_c_offset_offset`: two offsets of one base at the distances 0.5 and 0.25 with a DISTANCE of 1. The new
    /// distance of the geometry that moves is (±1 + 0.25), with the sign of the root and the order byte.
    #[test]
    fn c_offset_offset_sets_the_distance_from_the_partner() {
        use crate::construct::bond::BondData;
        use crate::construct::bond::tests::globals;
        use crate::model::dimension::DimensionData;
        use crate::model::kinds::ConstraintKind;
        let (moving, partner) = (offset_of_circle(0.5), offset_of_circle(0.25));
        for (order, root, expected) in [(true, 2, 1.25), (true, 1, -0.75), (false, 2, -0.75), (false, 1, 1.25)] {
            let mut data = DimensionData::new(
                ConstraintKind::DISTANCE,
                true,
                1.0,
                0,
                None,
                Some((moving.kind, partner.kind)),
            );
            data.set_root(root, true, 0);
            let mut bond = BondData::new(Some(moving), Some(partner), Some(data), order, 1.0, None, globals());
            assert_eq!(c_offset_offset(&mut bond), TStatus::Exact);
            let ctx = bond.globals.view;
            let d = bond.moving.expect("the offset curve").offset_distance(&ctx, true);
            assert!((d - expected).abs() < 1.0e-12, "order {order}, root {root}: {d}");
        }
    }

    #[test]
    fn c_offset_g_changes_only_the_distance_of_the_offset() {
        use crate::construct::bond::BondData;
        use crate::construct::bond::tests::{globals, point};
        use crate::model::dimension::DimensionData;
        use crate::model::kinds::ConstraintKind;
        let offset = offset_of_circle(0.5);
        let p = point(3.0, 0.0);
        let data = DimensionData::new(
            ConstraintKind::DISTANCE,
            true,
            0.25,
            0,
            None,
            Some((offset.kind, p.kind)),
        );
        let mut bond = BondData::new(Some(offset), Some(p), Some(data), true, 0.25, None, globals());
        assert_eq!(c_offset_g(&mut bond), TStatus::Exact);
        let moved = bond.moving.expect("the offset curve");
        let ctx = bond.globals.view;
        assert_eq!(moved.value, offset.value, "the base curve does not move");
        let d = moved.offset_distance(&ctx, true);
        assert!((d - 0.75).abs() < 1.0e-12 || (d - 0.25).abs() < 1.0e-12, "{d}");
    }

    /// `DCM2_geometry::build_offset_data` (0x5d8540) of the offset of a parametric curve, measured with `gdb` in the
    /// `feat` session of the seed 3301 (the root of a COINCIDENT of a point and the offset at the add, step 70): the
    /// base gives P = (131.5, 3.22), P′ = (1, 0.7), and P″ = (0, 0.7) at t = 1 (the callback with the three outputs),
    /// the distance is 0.12, and the caller asks for Q and Q′ only.
    #[test]
    fn the_offset_of_a_parametric_curve_agrees_with_the_original() {
        let v = |x: u64, y: u64| Vec2::new(f64::from_bits(x), f64::from_bits(y));
        let e = CurveDerivatives {
            point: v(0x4060_7000_0000_0000, 0x4009_c28f_5c28_f5c2),
            first: v(0x3ff0_0000_0000_0000, 0x3fe6_6666_6666_6667),
            second: v(0x0000_0000_0000_0000, 0x3fe6_6666_6666_6667),
        };
        let q = build_offset_data(e, None, f64::from_bits(0x3fbe_b851_eb85_1eb8), 1.0e-14);
        let bits = |p: Vec2| (p.x.to_bits(), p.y.to_bits());
        assert_eq!(bits(q.point), (0x4060_7233_bc86_37ca, 0x4008_f939_be82_c00c));
        assert_eq!(bits(q.first), (0x3ff0_bd2c_5d25_9eb5, 0x3fe7_6f3e_1c01_77cb));
    }

    #[test]
    fn a_zero_tangent_gives_the_base_values() {
        let e = CurveDerivatives {
            point: Vec2::new(1.0, 2.0),
            first: Vec2::ZERO,
            second: Vec2::new(3.0, 4.0),
        };
        assert_eq!(build_offset_data(e, None, 0.5, 1.0e-15), e);
    }
}
