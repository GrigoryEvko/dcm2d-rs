//! The construction of an ellipse with a CONCENTRIC bond and a DISTANCE bond to a point: `DCM2_t_e_conp_1d`
//! (0x450c90) and `t_e_p_scale` (0x450280), the cases 4 and 52 of `ellipse_compute_from_two` (task CD.1).
//!
//! The CONCENTRIC bond moves the centre of the ellipse to its partner. Then the 2-D Newton solve of a
//! `DCM2_ell_po_data` ([`EllPoData`], [`crate::system::newton_2d`]) finds the parameter t and the scale s of the two
//! radii that put the point at the distance of the DISTANCE bond. `gdb` measured the path in the CAD seeds 6824,
//! 2608, 500, 104, and 493: +1660 of the solver is 3, the dword +224 of the two bonds is 0, and each call goes to
//! `DCM2_t_e_conp_1d` and then to `t_e_p_scale` with a plain ellipse (`DCM2_ell_po_data`).

use d3u::geom::Vec2;

use super::bond::{BondData, BondGlobals};
use super::ellipse::{dm_get_parameter, dm_set_help_parameter, ellipse_point};
use super::geometry::BondGeometry;
use super::spline_root::{PN_DEFAULT, parametric_derivatives};
use crate::model::help_parameter::ParametricLimits;
use crate::model::kinds::GeometryKind;
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;
use crate::system::newton_1d::{ANGLE_MAX_STEP, Nr1Geometry, Nr1Limits};
use crate::system::newton_2d::{Newton2d, Nr2Derivs, Nr2Interface};

/// The factor of the maximum step of the scale: `DCM2_ext_ell_po_data::NR2_max_step_v` (0x44dda0) reads the double
/// `0x3FECCCCCCCCCCCCD` (0.9) at 0xb90e08.
const SCALE_MAX_STEP: f64 = 0.9;

/// Panic for a function that this port does not have yet.
fn not_ported(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) comes with task {task}")
}

/// `DCM2_geometry::then_offset_1(delta, false)` (0x5bad50) or `then_offset_2` (0x5baef0) of a copy of an ellipse: the
/// offset of the slot of the present state increases by `delta`. O(1).
///
/// # Panics
///
/// For a slot with a scale of a kind other than 0 (the division by the scale, task B.5).
fn offset_geometry(g: &mut BondGeometry, second: bool, delta: f64, state: crate::model::view::ApplyState) {
    let slot = &mut g.slots.slots[state.slot()];
    assert!(
        slot.scale.kind() == 0,
        "the offset of a scaled transform of an ellipse comes with task B.5"
    );
    if second {
        slot.offset_2 += delta;
    } else {
        slot.offset_1 += delta;
    }
}

/// The data of the scale of an ellipse through a point: `DCM2_ell_po_data` (constructor 0x44e7b0, vtable 0xd8f3d8),
/// the interface of the 2-D Newton solve of [`t_e_p_scale`]. u is the parameter t of the ellipse, v is the scale s of
/// the two radii.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct EllPoData<'a> {
    /// The point p (+8)
    pub point: Vec2,
    /// The ellipse (+24)
    pub ellipse: BondGeometry<'a>,
    /// The signed distance d (+32)
    pub distance: f64,
    /// The centre c of the ellipse (+40): slot 55 with `true` at the construction
    pub centre: Vec2,
    /// The globals of the ellipse: L (manager +88), Lg (g2 +88), A (manager +96), and ε₁₀ (manager +104)
    pub globals: BondGlobals,
}

impl<'a> EllPoData<'a> {
    /// `DCM2_ell_po_data(p, g, d)` (0x44e7b0). The limit handler of u (+56) is a `DCM2_ellipse_limits` with the curve
    /// limits ±10π and the byte +176 clear. The limit handler of v (+184) has the two function bounds 1/A (+224) and A
    /// (+248). O(1).
    #[must_use]
    pub fn new(point: Vec2, ellipse: BondGeometry<'a>, distance: f64, globals: &BondGlobals) -> Self {
        Self {
            point,
            ellipse,
            distance,
            centre: ellipse.ellipse_centre(&globals.view, true),
            globals: *globals,
        }
    }
}

impl Nr2Interface for EllPoData<'_> {
    /// `DCM2_ell_po_data::NR2_data(derivs, t, s)` (0x44f140). O(1).
    ///
    /// 1. A copy of the ellipse gets the offset 1 a·(s − 1) with a = slot 57 with `true` of the copy, then the
    ///    offset 2 b·(s − 1) with b = slot 58 with `true` of the copy after the first offset.
    /// 2. P, P′, T, and T′ of the copy at t (`DCM2_parametric_derivatives` with `DCM_PN_DEFAULT`).
    /// 3. w = P − p, e = `DCM2_ellipse_point(g, t)` − c of the ellipse (not the copy), n = (T.y, −T.x), and
    ///    n′ = (T′.y, −T′.x).
    /// 4. r1 = w·n − d, r2 = w·T, ∂r1/∂t = w·n′ + P′·n, ∂r1/∂s = e·n, ∂r2/∂t = w·T′ + P′·T, ∂r2/∂s = e·T.
    ///
    /// The result is `true`.
    fn data(&mut self, derivs: &mut Nr2Derivs, u: f64, v: f64) -> bool {
        let g = &self.globals;
        let ctx = g.view;
        let mut copy = BondGeometry {
            copy: true,
            ..self.ellipse
        };
        let a = copy.ellipse_major_radius(&ctx, true);
        offset_geometry(&mut copy, false, a * (v - 1.0), ctx.state);
        let b = copy.ellipse_minor_radius(&ctx, true);
        offset_geometry(&mut copy, true, b * (v - 1.0), ctx.state);
        let e = parametric_derivatives(&copy, u, PN_DEFAULT, g);
        let w = e.point - self.point;
        let radial = ellipse_point(&self.ellipse, u, &ctx) - self.centre;
        let t = e.tangent;
        let n = Vec2::new(t.y, -t.x);
        derivs.r1 = w.dot(n) - self.distance;
        derivs.r2 = w.dot(t);
        let first_normal = e.first.dot(Vec2::new(t.y, -t.x));
        let dt = e.tangent_derivative;
        derivs.r1_u = w.dot(Vec2::new(dt.y, -dt.x)) + first_normal;
        let first_tangent = e.first.dot(t);
        derivs.r2_u = w.dot(dt) + first_tangent;
        derivs.r1_v = radial.dot(Vec2::new(t.y, -t.x));
        derivs.r2_v = radial.dot(t);
        true
    }

    /// `DCM2_ell_po_data::NR2_solved(r1, r2)` (0x450f80): Lg > |r1| and Lg > |r2|.
    fn solved(&self, r1: f64, r2: f64) -> bool {
        let lg = self.globals.accuracy;
        lg > r1.abs() && lg > r2.abs()
    }

    /// `DCM2_ell_po_data::NR2_solved_low(r1, r2)` (0x450fc0): L > |r1| and L > |r2|.
    fn solved_low(&self, r1: f64, r2: f64) -> bool {
        let l = self.globals.linear;
        l > r1.abs() && l > r2.abs()
    }

    /// `DCM2_ext_ell_po_data::NR2_bounds_u` (0x44dd30): the `DCM2_ellipse_limits` at +56.
    fn bounds_u(&self) -> Option<Nr1Limits> {
        Some(Nr1Limits::Ellipse { unmapped: false })
    }

    /// `DCM2_ell_po_data::NR2_bounds_v` (0x44dd40): the limit handler at +184 with the bounds A and 1/A.
    fn bounds_v(&self) -> Option<Nr1Limits> {
        let a = self.globals.angular;
        Some(Nr1Limits::Bounds {
            lo: a.to_bits(),
            hi: (1.0 / a).to_bits(),
        })
    }

    /// `DCM2_ell_po_data::NR2_max_step_u` (0x44ddc0): π/2 (the double at 0xb879b0).
    fn max_step_u(&self, _: f64) -> Option<f64> {
        Some(ANGLE_MAX_STEP)
    }

    /// `DCM2_ext_ell_po_data::NR2_max_step_v(s)` (0x44dda0): s·0.9.
    fn max_step_v(&self, v: f64) -> Option<f64> {
        Some(v * SCALE_MAX_STEP)
    }

    /// `DCM2_ell_po_data::u_geom` (0x451000): the ellipse, which does not snap a parameter.
    fn u_geometry(&self) -> Option<Nr1Geometry> {
        Some(Nr1Geometry {
            kind: self.ellipse.kind,
            accuracy: ParametricLimits::ELLIPSE.accuracy(self.globals.epsilon),
        })
    }
}

/// The front of `DCM2_t_e_conp_1d(a1, a2, T)` (0x450c90) and `DCM2_t_e_conp_1dx` (0x44f640): T gets the translation
/// v = `gm_value_f(a1)` − `gm_value(a1)` (`then_translate`), and the result is a copy of `a2` that has a copy of its
/// geometry that moves (`DCM2_copy_geometry`, `load_geom(copy, false)`) with the translation v (`then_translate(v,
/// false)` on the slot of the present state). O(1).
fn translated_copy<'a>(a1: &BondData<'a>, a2: &BondData<'a>, t: &mut Transform2d) -> BondData<'a> {
    let v = a1.gm_value_f() - a1.gm_value();
    t.then_translate(v);
    let mut copy = BondGeometry {
        copy: true,
        ..*a2.moving()
    };
    copy.slots.slots[a2.globals.view.state.slot()].then_translate(v);
    let mut b = *a2;
    b.load_geom(copy, false);
    b
}

/// `DCM2_t_e_conp_1d(a1, a2, T)` (0x450c90) with the CONCENTRIC bond `a1` and the DISTANCE bond `a2`. O(k) in the
/// iterations of the solve.
///
/// After the translation of T and of a copy of `a2` (`translated_copy`), the alias of the partner of the copy selects the construction: a point gives
/// [`t_e_p_scale`], and the other aliases (but a line) give `Failed`. The dimension data of the copy goes back to
/// `a2`, because the original writes the help parameter through the pointer of the copy.
///
/// # Panics
///
/// For a line partner (`t_e_l_scale`, 0x450a20, task B.3), and for the panics of [`t_e_p_scale`].
pub fn t_e_conp_1d(a1: &BondData, a2: &mut BondData, t: &mut Transform2d) -> TStatus {
    let mut b = translated_copy(a1, a2, t);
    match b.gm_alias_f() {
        GeometryKind::POINT => {
            let status = t_e_p_scale(&mut b, t);
            a2.dimension = b.dimension;
            status
        }
        GeometryKind::LINE => not_ported("t_e_l_scale", 0x45_0a20, "B.3"),
        _ => TStatus::Failed,
    }
}

/// `DCM2_t_e_conp_1d_1a(a1, a2, a3, T)` (0x450da0) with the CONCENTRIC bond `a1`, the DISTANCE bond `a2`, and the
/// angle bond `a3` (the classes 4, 0, and 1 of `ellipse_compute_from_three`). O(k) in the iterations of the solve.
///
/// 1. `DCM2_t_pa_l_a(a3, T)` turns the ellipse. A failure gives `Failed`.
/// 2. T gets the translation v = `gm_value_f(a1)` − `gm_value(a1)` (`then_translate`).
/// 3. A copy of `a2` gets a copy of its geometry that moves (`DCM2_copy_geometry`, `load_geom(copy, false)`), and
///    T moves the copy (`DCM2_gm_transform`).
/// 4. The alias of the partner of the copy selects the construction: a point gives [`t_e_p_scale`], and the other
///    aliases (but a line) give the status of step 1. Else the result is the worse of the two statuses. The
///    dimension data of the copy goes back to `a2`, as in [`t_e_conp_1d`].
///
/// Measured with `gdb` in `cad_31025_30`: the path of `ellipse_compute_from_three` goes to this function and then to
/// `t_e_p_scale`.
///
/// # Panics
///
/// For a line partner (`t_e_l_scale`, 0x450a20, task B.3), and for the panics of [`t_e_p_scale`].
pub fn t_e_conp_1d_1a(a1: &BondData, a2: &mut BondData, a3: &BondData, t: &mut Transform2d) -> TStatus {
    let turned = super::line_curve::t_pa_l_a(a3, t);
    if turned == TStatus::Failed {
        return turned;
    }
    let centre = a1.gm_value();
    t.then_translate(a1.gm_value_f() - centre);
    let view = a2.globals.view;
    let mut b = *a2;
    b.load_geom(
        BondGeometry {
            copy: true,
            ..*a2.moving()
        },
        false,
    );
    if let Some(m) = b.moving.as_mut() {
        m.apply_transform(t, &view);
    }
    let scaled = match b.gm_alias_f() {
        GeometryKind::POINT => {
            let status = t_e_p_scale(&mut b, t);
            a2.dimension = b.dimension;
            status
        }
        GeometryKind::LINE => not_ported("t_e_l_scale", 0x45_0a20, "B.3"),
        _ => return turned,
    };
    turned.worse(scaled)
}

/// `t_e_p_scale(b, T)` (0x450280) of a bond `b` with a plain ellipse that moves and a point partner: the scale s of
/// the two radii and the parameter t of the help point that put the point at the distance of the bond. The result is
/// [`TStatus::Exact`] or [`TStatus::Failed`]. O(k) in the iterations of the solve.
///
/// 1. d = v (+64) for the root 2 ([`BondData::kept_root`]), else −v (`mulsd` of ±1.0 and v).
/// 2. `DCM2_dim_end::dm_get_parameter` of the end of the ellipse ([`dm_get_parameter`]) gives the start t₀. A failure
///    gives `Failed`.
/// 3. `DCM2_newtraph_2D::run_solver(&t, &s, t₀, 1.0, mg, g2)` of [`EllPoData`] (p = `gm_value_f`, the ellipse, d).
/// 4. A failure, or L > a·s or L > b·s (`comisd` with `ja`, thus a NaN continues), with a and b the radii of slots 57
///    and 58 with `true`, gives `Failed`.
/// 5. T gets the offset 1 a·(s − 1) (`DCM2_transform_2d::then_offset_1` with E) and the offset 2 b·(s − 1), with a
///    second read of each radius.
/// 6. `DCM2_dm_set_help_parameter` of the ellipse with t ([`dm_set_help_parameter`]), and `Exact`.
///
/// # Panics
///
/// For an ellipse with an extension (slots 108 or 109, the `DCM2_ext_ell_po_data` branch, 0x44e650), for a bond with
/// no dimension data, for a scaled T, and for the panics of [`dm_get_parameter`] and of the solve.
pub fn t_e_p_scale(b: &mut BondData, t: &mut Transform2d) -> TStatus {
    let g = *b.moving();
    if g.kind != GeometryKind::ELLIPSE {
        not_ported("the DCM2_ext_ell_po_data branch of t_e_p_scale", 0x45_0280, "B.3");
    }
    let globals = b.globals;
    let ctx = globals.view;
    let point = b.gm_value_f();
    let sign = if b.kept_root() == 2 { 1.0 } else { -1.0 };
    let distance = sign * b.value;
    let data = b
        .dimension
        .expect("t_e_p_scale (0x450280) of a bond with no dimension data comes with task B.3");
    let (ok, start) = dm_get_parameter(&data, b.order, &g, b.fixed(), &globals);
    if !ok {
        return TStatus::Failed;
    }
    let mut si = EllPoData::new(point, g, distance, &globals);
    let mut solver = Newton2d::default();
    let Some([parameter, scale]) = solver.run_solver(&mut si, [start, 1.0], globals.angular, globals.epsilon) else {
        return TStatus::Failed;
    };
    let l = globals.linear;
    if l > g.ellipse_major_radius(&ctx, true) * scale || l > g.ellipse_minor_radius(&ctx, true) * scale {
        return TStatus::Failed;
    }
    super::circle_centre::then_offset_1(t, g.ellipse_major_radius(&ctx, true) * (scale - 1.0));
    crate::numeric::identity::then_offset_2(t, g.ellipse_minor_radius(&ctx, true) * (scale - 1.0));
    if let Some(d) = b.dimension.as_mut() {
        dm_set_help_parameter(d, b.order, g.kind, parameter, ctx.state);
    }
    TStatus::Exact
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::construct::bond::tests::globals;
    use crate::model::geometry::GeometryValue;

    fn ellipse() -> BondGeometry<'static> {
        BondGeometry {
            copy: true,
            ..BondGeometry::new(
                GeometryKind::ELLIPSE,
                GeometryValue::Ellipse {
                    centre: Vec2::new(1.0, 0.5),
                    direction: Vec2::new(0.6, 0.8),
                    major_radius: 3.0,
                    minor_radius: 1.5,
                },
            )
        }
    }

    fn residuals(si: &mut EllPoData, u: f64, v: f64) -> Nr2Derivs {
        let mut d = Nr2Derivs::default();
        assert!(si.data(&mut d, u, v));
        d
    }

    #[test]
    fn the_derivatives_of_the_data_agree_with_the_differences_of_the_residuals() {
        let mut si = EllPoData::new(Vec2::new(4.0, 3.0), ellipse(), 0.25, &globals());
        let (u, v, h) = (0.7, 1.2, 1.0e-6);
        let d = residuals(&mut si, u, v);
        let du = residuals(&mut si, u + h, v);
        let dv = residuals(&mut si, u, v + h);
        let near = |a: f64, b: f64| (a - b).abs() < 1.0e-4 * (1.0 + b.abs());
        assert!(near((du.r1 - d.r1) / h, d.r1_u), "{d:?}");
        assert!(near((du.r2 - d.r2) / h, d.r2_u), "{d:?}");
        assert!(near((dv.r1 - d.r1) / h, d.r1_v), "{d:?}");
        assert!(near((dv.r2 - d.r2) / h, d.r2_v), "{d:?}");
    }

    #[test]
    fn the_solve_scales_the_ellipse_through_the_point() {
        let g = globals();
        let p = Vec2::new(4.0, 3.0);
        let mut si = EllPoData::new(p, ellipse(), 0.0, &g);
        let mut solver = Newton2d::default();
        let [t, s] = solver
            .run_solver(&mut si, [0.5, 1.0], g.angular, g.epsilon)
            .expect("the solve converges");
        assert_eq!(solver.status, 2);
        // The point of the ellipse with the radii a·s and b·s at t is p.
        let mut copy = ellipse();
        let k = g.view.state.slot();
        copy.slots.slots[k].offset_1 = 3.0 * (s - 1.0);
        copy.slots.slots[k].offset_2 = 1.5 * (s - 1.0);
        let q = copy.copy_ellipse_evaluator(&g.view, t, true, g.accuracy).point;
        assert!((q - p).length() < 1.0e-9, "{q:?} {s} {t}");
    }

    #[test]
    fn the_bounds_of_the_scale_are_the_angular_resolution_and_its_inverse() {
        let g = globals();
        let si = EllPoData::new(Vec2::new(4.0, 3.0), ellipse(), 0.0, &g);
        assert_eq!(
            si.bounds_v(),
            Some(Nr1Limits::Bounds {
                lo: g.angular.to_bits(),
                hi: (1.0 / g.angular).to_bits()
            })
        );
        assert_eq!(si.max_step_v(2.0), Some(2.0 * 0.9));
        assert_eq!(si.max_step_u(0.0), Some(core::f64::consts::FRAC_PI_2));
    }
}
