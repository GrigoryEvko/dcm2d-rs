//! The intersection of a line and a parametric curve: the line cases of `DCM2_ellipse_intersection_point` (0x446230)
//! and of `DCM2_parametric_intersection_point` (0x782630), which `DCM2_gm_intersection_point` (0x5c5c40) calls for a
//! line and an ellipse, a spline, a conic, a parametric curve, or an offset curve, in the two orders.
//!
//! An ellipse with no extension (slots 108 and 109 give null) has a closed form: `DCM2_ell_line_intersection`
//! (0x440580). The other curves use a 1-D Newton solve of a `DCM2_para_line_int_data` (vtable 0xd980d0) from the
//! parameter of the help point of the curve.
//!
//! `DCM2_normal_d_node::get_help_points` (0x73fa20) calls these functions through `relax_normal_parameters`
//! (0x73d850) with option 10290 (`DCM_OP_NORMAL_ROTATION`) on. `gdb` measured the call in the wide sessions of the
//! seeds 19533 (a line and an ellipse) and 3496 (a line and a spline).

use d3u::geom::Vec2;

use super::bond::BondGlobals;
use super::ellipse::ellipse_point;
use super::geometry::BondGeometry;
use super::spline_root::{PN_DEFAULT, curve_point, improve_curve_solution, parametric_derivatives};
use crate::branch::jbe;
use crate::model::kinds::GeometryKind;
use crate::system::newton_1d::{ANGLE_MAX_STEP, Newton1d, Nr1Geometry, Nr1Interface, Nr1Limits};

/// The factor 4.0 of the discriminant (`qword_B88240`).
const FOUR: f64 = 4.0;
/// The factor 0.5 of the linear resolution (`dbl_B89010`).
const HALF: f64 = 0.5;

/// `DCM2_ell_line_intersection(e, q, D, near, &t, null)` (0x440580): the parameter of an intersection of the ellipse
/// `e` and the line through `q` along the unit direction `D`, or `None` if the line does not cut the ellipse. Of the
/// two intersections, the parameter of the point nearer to `near` is the result. O(1).
///
/// With n = (D.y, −D.x), (A, B) of [`BondGeometry::ellipse_vectors`], and c the centre (slot 55 with `true`):
/// a = A·n, b = B·n, and s = (c − q)·n. Then u = s − a, w = b + b, and the discriminant δ = w·w − (a + s)·(4·u).
///
/// 1. If 0 > δ (`comisd` with `ja`, thus a NaN continues), the result is `None`.
/// 2. If 0.5·L > |u| (`comisd` with `ja`), t₁ = π and t₂ = 0. Else, with r = √δ (`sqrtsd`), t₁ = 2·atan((r − w)/(u
///    + u)) and t₂ = 2·atan((−w − r)/(u + u)).
/// 3. P₁ and P₂ are [`ellipse_point`] at t₁ and t₂, and d₁ = |near − P₁| and d₂ = |near − P₂|. If ε₁₀ ≤ |d₁ − d₂|
///    (`comisd` with `jbe`, thus a NaN also), the result is t₁ if d₁ < d₂ (`cmpltsd` and `blendvpd`), else t₂. Else
///    the result is t₁.
#[must_use]
pub fn ell_line_intersection(e: &BondGeometry, q: Vec2, d: Vec2, near: Vec2, globals: &BondGlobals) -> Option<f64> {
    let ctx = &globals.view;
    let n = Vec2::new(d.y, -d.x);
    let (major, minor) = e.ellipse_vectors(ctx);
    let a = major.dot(n);
    let b = minor.dot(n);
    let s = (e.ellipse_centre(ctx, true) - q).dot(n);
    let u = s - a;
    let w = b + b;
    let delta = w * w - (a + s) * (FOUR * u);
    if 0.0 > delta {
        return None;
    }
    let (t1, t2) = if HALF * globals.linear > u.abs() {
        (core::f64::consts::PI, 0.0)
    } else {
        let r = d3u::maths::sqrt(delta);
        let first = d3u::maths::atan((r - w) / (u + u));
        let second = d3u::maths::atan((-w - r) / (u + u));
        (first + first, second + second)
    };
    let p1 = ellipse_point(e, t1, ctx);
    let p2 = ellipse_point(e, t2, ctx);
    let d1 = (near - p1).length();
    let d2 = (near - p2).length();
    if jbe(globals.epsilon, (d1 - d2).abs()) {
        return Some(if d1 < d2 { t1 } else { t2 });
    }
    Some(t1)
}

/// The data of the intersection of a curve and a line: `DCM2_para_line_int_data` (vtable 0xd980d0, a
/// `DCM2_parasolve_NR1D`), the interface of the 1-D Newton solve of [`parametric_line_intersection`].
///
/// The slots 0, 1, 4, 6, 8 thru 12 are the base functions of `DCM2_parasolve_NR1D` and `DCM2_SI_newtraph_1D`. Slot 7
/// (`NR1_zero_deriv_tolerance`) is the base function, which writes nothing. Slot 5 (`NR1_solved_at_g1_dcon`,
/// 0x76ed60) is for a discontinuity, which the curves of the port do not have.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct ParaLineIntData<'a> {
    /// The curve (+8)
    pub curve: BondGeometry<'a>,
    /// The point q of the line (+24)
    pub point: Vec2,
    /// The direction D of the line (+40)
    pub direction: Vec2,
    /// The globals of the curve: A (manager +96), ε₁₀ (manager +104), and Lg (g2 +88)
    pub globals: BondGlobals,
}

impl Nr1Interface for ParaLineIntData<'_> {
    /// `DCM2_parasolve_NR1D::NR1_data(r, d, x)` (0x76e870) and `DCM2_para_line_int_data::get_data` (0x76fde0) with
    /// the curve data at x and the side `DCM_PN_DEFAULT`: r = (P − q) × D and d = P′ × D (`D3U_vec2::operator*`),
    /// with P and P′ of [`parametric_derivatives`]. The result is `true`. O(p²) in the degree.
    fn data(&mut self, r: &mut f64, d: &mut f64, x: f64) -> bool {
        let e = parametric_derivatives(&self.curve, x, PN_DEFAULT, &self.globals);
        *r = (e.point - self.point).cross(self.direction);
        *d = e.first.cross(self.direction);
        true
    }

    /// `DCM2_para_line_int_data::NR1_solved(r)` (0x784cc0): ε₁₀ > |r|.
    fn solved(&self, r: f64) -> bool {
        self.globals.epsilon > r.abs()
    }

    /// `DCM2_para_line_int_data::NR1_solved_low(r)` (0x784ce0): A > |r|.
    fn solved_low(&self, r: f64) -> bool {
        self.globals.angular > r.abs()
    }

    /// `DCM2_parasolve_NR1D::NR1_max_step` (0x76d3d0): π/2 only for the type 3.
    fn max_step(&self) -> Option<f64> {
        (self.curve.kind == GeometryKind::ELLIPSE).then_some(ANGLE_MAX_STEP)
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

    /// `DCM2_newtraph_1D::improve_solution()` (0x747980): [`improve_curve_solution`]. O(p²) in the degree.
    fn improve_solution(&mut self, solver: &mut Newton1d) {
        let (curve, globals) = (self.curve, self.globals);
        improve_curve_solution(self, &curve, &globals, solver);
    }
}

/// The case of a line (the type 1) of `DCM2_parametric_intersection_point(g, hg, line, hl, hg′, hl′, nr_info)`
/// (0x782630) for a curve g that is not an ellipse with no extension: the parameter of an intersection of the curve
/// and the line, from the start parameter `t` (`parameter(true)` of hg), and the point of the curve there. `None` for
/// a failed solve. O(k) in the iterations of the solve.
///
/// 1. q = slot 51 of the line with `true`, then D = slot 52 with `(true, true)`.
/// 2. The 1-D Newton solve (`run_solver` with the option 10120 and the solving mode 0) of [`ParaLineIntData`].
/// 3. A success gives P at the result (slot 61 with `true`, the side 2, and P only, [`curve_point`]). The caller
///    writes `new_parameter(t)` into hg′ and `new_vector(P)` into hl′.
///
/// # Panics
///
/// For the panics of [`Newton1d::run_solver`] and of the evaluator.
#[must_use]
pub fn parametric_line_intersection(
    curve: &BondGeometry,
    t: f64,
    line: &BondGeometry,
    globals: &BondGlobals,
) -> Option<(f64, Vec2)> {
    let ctx = &globals.view;
    let point = line.line_base_point(ctx);
    let direction = line.line_direction(ctx, true, true);
    let mut data = ParaLineIntData {
        curve: *curve,
        point,
        direction,
        globals: *globals,
    };
    let mut solver = Newton1d::default();
    let (ok, value) = solver.run_solver(
        &mut data,
        t,
        globals.minimize_help_parameter_change,
        0,
        globals.angular,
        globals.epsilon,
    );
    if !ok {
        return None;
    }
    let t = value.unwrap_or(t);
    Some((t, curve_point(curve, ctx, t, PN_DEFAULT)))
}

/// The case of a line (the type 1) of `DCM2_ellipse_intersection_point(e, he, line, hl, he′, hl′)` (0x446230) for an
/// ellipse with no extension: [`ell_line_intersection`] with q (slot 51 of the line with `true`), D (slot 52 with
/// `(true, true)`), and `near`, the point of he (`vector(true)`). A success gives the parameter t and P =
/// [`ellipse_point`] at t. The caller writes `new_parameter(t)` into he′ and `new_vector(P)` into hl′. O(1).
#[must_use]
pub fn ellipse_line_intersection(
    e: &BondGeometry,
    near: Vec2,
    line: &BondGeometry,
    globals: &BondGlobals,
) -> Option<(f64, Vec2)> {
    let ctx = &globals.view;
    let q = line.line_base_point(ctx);
    let d = line.line_direction(ctx, true, true);
    let t = ell_line_intersection(e, q, d, near, globals)?;
    Some((t, ellipse_point(e, t, ctx)))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::construct::bond::tests::{globals, line};
    use crate::model::geometry::GeometryValue;

    /// An ellipse at the origin along the x axis, with the radii 2 and 1.
    fn ellipse() -> BondGeometry<'static> {
        BondGeometry::new(
            GeometryKind::ELLIPSE,
            GeometryValue::Ellipse {
                centre: Vec2::ZERO,
                direction: Vec2::new(1.0, 0.0),
                major_radius: 2.0,
                minor_radius: 1.0,
            },
        )
    }

    /// The line y = 0.5 cuts the ellipse at the parameters π/6 and 5π/6. The point near the help point is the
    /// result.
    #[test]
    fn the_intersection_of_an_ellipse_and_a_line_is_near_the_help_point() {
        let (e, g) = (ellipse(), globals());
        let l = line((-5.0, 0.5), (1.0, 0.0));
        let (t, p) = ellipse_line_intersection(&e, Vec2::new(1.9, 0.3), &l, &g).expect("an intersection");
        assert!((t - core::f64::consts::FRAC_PI_6).abs() < 1.0e-12);
        assert!((p - Vec2::new(d3u::maths::sqrt(3.0), 0.5)).length() < 1.0e-12);
        let (t, _) = ellipse_line_intersection(&e, Vec2::new(-1.9, 0.3), &l, &g).expect("an intersection");
        assert!((t - 5.0 * core::f64::consts::FRAC_PI_6).abs() < 1.0e-12);
    }

    /// A line outside the ellipse gives no intersection, and a line through the centre gives π or 0.
    #[test]
    fn a_line_outside_the_ellipse_gives_no_intersection() {
        let (e, g) = (ellipse(), globals());
        let outside = line((0.0, 2.0), (1.0, 0.0));
        assert_eq!(ellipse_line_intersection(&e, Vec2::ZERO, &outside, &g), None);
        let vertical = line((0.0, -3.0), (0.0, 1.0));
        let t = ell_line_intersection(&e, Vec2::new(0.0, -3.0), Vec2::new(0.0, 1.0), Vec2::new(0.1, 0.9), &g);
        assert!(t.is_some_and(|t| (t - core::f64::consts::FRAC_PI_2).abs() < 1.0e-12));
        let near = ellipse_line_intersection(&e, Vec2::new(0.1, -0.9), &vertical, &g).map(|(_, p)| p);
        assert!(near.is_some_and(|p| (p - Vec2::new(0.0, -1.0)).length() < 1.0e-12));
    }
}
