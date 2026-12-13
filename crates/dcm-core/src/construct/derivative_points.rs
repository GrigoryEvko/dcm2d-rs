//! The relax of the two help parameters of an equal curvature: `DCM2_dm_relax_derivative_parameters` (0x393ad0) with
//! `DCM2_parametric_curvature_points` (0x783340) and `DCM2_parametric_radius_points` (0x783060). The two solves use
//! the 2-D Newton solve ([`Newton2d`]) with the interfaces `DCM2_curv_points_data` (vtable 0xd97bd0) and
//! `DCM2_radius_points_data` (vtable 0xd97c70), which derive from `DCM2_parasolve_NR2D`.
//!
//! The relocations of the vtable 0xd97bd0 give the slots: 0 is `DCM2_parasolve_NR2D::NR2_data` (0x76e8c0, the two
//! curve data with `DCM_PN_DEFAULT`, then slot 17), 1 and 2 are the bounds of the two curves (slot 199 of each), 3 and
//! 4 are the base maximum steps (no maximum), 5 and 6 are `NR2_solved` (0x76d660) and `NR2_solved_low` (0x76d680), 13
//! and 14 are the base minimum steps, 15 and 16 are the two curves, and 17 is `get_data` (0x77b4e0). The vtable
//! 0xd97c70 has the slots 5, 6, and 17 of the radius (0x76d6a0, 0x76d6c0, 0x77b900), and the vtable 0xd97d18 of
//! `DCM2_cur_der_points_data` (`DCM2_parametric_curvature_derivative_points`, 0x7831d0) those of the curvature
//! derivative (0x76d6e0, 0x76d710, 0x775870).

use d3u::geom::Vec2;

use super::bond::BondGlobals;
use super::direction_point::{RelaxKind, third_derivative};
use super::geometry::BondGeometry;
use super::spline_root::{parametric_derivatives, relax_keeps_help_parameter};
use crate::measure::curvature::curvature_derivatives;
use crate::model::help_parameter::{HelpParameter, ParametricLimits};
use crate::model::kinds::GeometryKind;
use crate::system::newton_1d::{Nr1Geometry, Nr1Limits};
use crate::system::newton_2d::{Newton2d, Nr2Derivs, Nr2Interface};

/// The side `DCM_PN_DEFAULT` (2) of the two curve data of `NR2_data` (0x76e8c0).
const PN_DEFAULT: i32 = 2;

/// The type bits of `DCM2_nr_info::hit_maximum` (0x74c620) and `hit_minimum` (0x74c4a0) for which the geometry has
/// parametric limits (slot 66): 0xF0078.
const LIMITED_TYPE_BITS: u32 = 0xF_0078;

/// The `nr_info` of a 2-D solve: the fields +4 thru +56 of `DCM2_nr_info` in the solver (+96 of `DCM2_newtraph_2D`).
/// The solver kind (+4) is 2, and the two geometries (+32 and +40) are the two curves.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Nr2Info {
    /// The status of the solve (+8)
    pub status: i32,
    /// The result of the solve (+48 and +56)
    pub result: [f64; 2],
}

/// The parametric limits (slot 66) and the parametric accuracy (slot 187) of an ellipse, a spline, a conic, or a
/// parametric curve of the application ([`BondGeometry::spline_limits`]). O(1).
///
/// # Panics
///
/// For a geometry of another type (task B.3).
pub(crate) fn curve_limits(curve: &BondGeometry, globals: &BondGlobals) -> (ParametricLimits, f64) {
    let limits = match curve.kind {
        // Slot 66 of an offset of an ellipse (`DCM2_offset_curve::parametric_limits`, 0x5d7e90) gives the limits of
        // its base ellipse with no extension.
        GeometryKind::ELLIPSE | GeometryKind::OFFSET_ELLIPSE => ParametricLimits::ELLIPSE,
        kind if super::spline_root::in_relax_mask(kind) => curve.spline_limits(),
        kind => panic!(
            "the limits of DCM2_parasolve_NR2D of the geometry type {} come with task B.3",
            kind.0
        ),
    };
    (limits, limits.accuracy(globals.epsilon))
}

/// The data of the 2-D solve of the curvatures (or the radii of curvature) of two curves: `DCM2_curv_points_data` or
/// `DCM2_radius_points_data`. The curves are +8 and +16, the byte +25 is `aligned`.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct CurvPointsData<'a> {
    /// The measure: [`RelaxKind::Curvature`] or [`RelaxKind::Radius`]
    pub kind: RelaxKind,
    /// The first curve (+8), the variable u
    pub first: BondGeometry<'a>,
    /// The second curve (+16), the variable v
    pub second: BondGeometry<'a>,
    /// The byte +25: the measured side of the dimension data
    pub aligned: bool,
    /// The globals of the curves
    pub globals: BondGlobals,
}

/// The curvature of a curve and its derivative by the parameter, for the residual of `DCM2_curv_points_data::get_data`
/// (0x77b4e0). With l = |P′|: if l > Lg (`comisd` with `ja`), m = (l·l)·l, κ = (P′ × P″)/m, and κ′ = (m·(P′ × P‴) −
/// ((P′ × P″)·3.0·l)·(P′ · P″))/(m·m). Else κ = 0 and κ′ = 1.0. O(p²) in the degree of a spline.
fn curvature_and_derivative(curve: &BondGeometry, t: f64, globals: &BondGlobals) -> (f64, f64) {
    let e = parametric_derivatives(curve, t, PN_DEFAULT, globals);
    let p3 = third_derivative(curve, t, globals);
    let (p1, p2) = (e.first, e.second);
    let l = p1.length();
    if l > globals.accuracy {
        let m = l * l * l;
        let k = p1.cross(p2) / m;
        let a = m * p1.cross(p3);
        let b = p1.cross(p2) * 3.0 * l;
        (k, (a - b * p1.dot(p2)) / (m * m))
    } else {
        (0.0, 1.0)
    }
}

/// The radius of curvature of a curve and its derivative by the parameter, for the residual of
/// `DCM2_radius_points_data::get_data` (0x77b900). With l = |P′| and c = P′ × P″: if c > Lg·Lg (`comisd` with `ja`,
/// with no absolute value), R = ((l·l)·l)/c and R′ = (((c·3.0)·l)·(P′ · P″) − ((l·l)·l)·(P′ × P‴))/(c·c). Else R = 0
/// and R′ = 1.0. O(p²) in the degree of a spline.
fn radius_and_derivative(curve: &BondGeometry, t: f64, globals: &BondGlobals) -> (f64, f64) {
    let e = parametric_derivatives(curve, t, PN_DEFAULT, globals);
    let p3 = third_derivative(curve, t, globals);
    let (p1, p2) = (e.first, e.second);
    let l = p1.length();
    let c = p1.cross(p2);
    let lg = globals.accuracy;
    if c > lg * lg {
        let m = l * l * l;
        let a = c * 3.0 * l * p1.dot(p2);
        (m / c, (a - m * p1.cross(p3)) / (c * c))
    } else {
        (0.0, 1.0)
    }
}

impl CurvPointsData<'_> {
    /// `DCM2_deriv1_points_data::get_data` (0x76fb40) and `DCM2_deriv2_points_data::get_data` (0x77bd00) at (u, v).
    /// O(p²) in the degree of a spline.
    ///
    /// The derivative D₁ and its derivative D′₁ of the first curve at u, and D₂ and D′₂ of the second curve at v: P′
    /// and P″ of `DCM2_parametric_derivatives` for the first derivative, P″ and P‴ (`third_derivative`) for the
    /// second. With the sign s = −1.0 for `aligned` and 1.0 else: r1 = s·D₂.x + D₁.x, r2 = s·D₂.y + D₁.y, ∂r1/∂u =
    /// D′₁.x, ∂r1/∂v = s·D′₂.x, ∂r2/∂u = D′₁.y, and ∂r2/∂v = s·D′₂.y.
    fn derivative_data(&self, derivs: &mut Nr2Derivs, u: f64, v: f64) {
        let pair = |curve: &BondGeometry, t: f64| {
            let e = parametric_derivatives(curve, t, PN_DEFAULT, &self.globals);
            if self.kind == RelaxKind::SecondDerivative {
                (e.second, third_derivative(curve, t, &self.globals))
            } else {
                (e.first, e.second)
            }
        };
        let (d1, e1) = pair(&self.first, u);
        let (d2, e2) = pair(&self.second, v);
        let s = if self.aligned { -1.0 } else { 1.0 };
        *derivs = Nr2Derivs {
            r1: s * d2.x + d1.x,
            r2: s * d2.y + d1.y,
            r1_u: e1.x,
            r1_v: s * e2.x,
            r2_u: e1.y,
            r2_v: e2.y * s,
        };
    }
}

impl Nr2Interface for CurvPointsData<'_> {
    /// `NR2_data(derivs, u, v)` (0x76e8c0) and `get_data` (0x77b4e0, or 0x77b900 for the radius). O(p²) in the degree
    /// of a spline.
    ///
    /// The measure m₁ and its derivative d₁ of the first curve at u, then m₂ and d₂ of the second curve at v. With
    /// `aligned`, m₂ and d₂ are negated. r1 = m₂ + m₁, r2 = 0, ∂r1/∂u = d₁, ∂r1/∂v = d₂, and ∂r2/∂u = ∂r2/∂v = 1.0.
    /// The result is `true`.
    ///
    /// The curvature derivative (`DCM2_cur_der_points_data::get_data`, 0x775870) has k′ and k″ of
    /// `curvature_derivatives` (`DCM_PN_DEFAULT`) as the measure and its derivative, with the sign s = −1.0 for
    /// `aligned` and 1.0 else: r1 = k′₂·s + k′₁, ∂r1/∂u = k″₁, and ∂r1/∂v = s·k″₂.
    fn data(&mut self, derivs: &mut Nr2Derivs, u: f64, v: f64) -> bool {
        if self.kind.vector() {
            self.derivative_data(derivs, u, v);
            return true;
        }
        if self.kind == RelaxKind::CurvatureDerivative {
            let (_, k1, d1) = curvature_derivatives(&self.first, u, PN_DEFAULT, &self.globals, true);
            let (_, k2, d2) = curvature_derivatives(&self.second, v, PN_DEFAULT, &self.globals, true);
            let sign = if self.aligned { -1.0 } else { 1.0 };
            *derivs = Nr2Derivs {
                r1: k2 * sign + k1,
                r2: 0.0,
                r1_u: d1,
                r1_v: sign * d2,
                r2_u: 1.0,
                r2_v: 1.0,
            };
            return true;
        }
        let measure = if self.kind == RelaxKind::Curvature {
            curvature_and_derivative
        } else {
            radius_and_derivative
        };
        let (m1, d1) = measure(&self.first, u, &self.globals);
        let (mut m2, mut d2) = measure(&self.second, v, &self.globals);
        if self.aligned {
            (m2, d2) = (-m2, -d2);
        }
        *derivs = Nr2Derivs {
            r1: m2 + m1,
            r2: 0.0,
            r1_u: d1,
            r1_v: d2,
            r2_u: 1.0,
            r2_v: 1.0,
        };
        true
    }

    /// `NR2_solved(r1, r2)` (0x76d660 and 0x76d6a0): Lg (g2 globals +88 of the first curve) ≥ |r1|. The curvature
    /// derivative (0x76d6e0): A/((L/A)·(L/A)) ≥ |r1|. The derivatives (0x76d750, 0x76d7d0): Lg ≥ |r1| and Lg ≥ |r2|.
    fn solved(&self, r1: f64, r2: f64) -> bool {
        let g = &self.globals;
        if self.kind.vector() {
            return g.accuracy >= r1.abs() && g.accuracy >= r2.abs();
        }
        if self.kind == RelaxKind::CurvatureDerivative {
            let ratio = g.linear / g.angular;
            return g.angular / (ratio * ratio) >= r1.abs();
        }
        g.accuracy >= r1.abs()
    }

    /// `NR2_solved_low(r1, r2)` (0x76d680 and 0x76d6c0): L (manager globals +88 of the first curve) ≥ |r1|. The
    /// curvature derivative (0x76d710): L/((Lg/E)·(Lg/E)·(Lg/E)) ≥ |r1|. The derivatives (0x76d790, 0x76d810): L ≥
    /// |r1| and L ≥ |r2|.
    fn solved_low(&self, r1: f64, r2: f64) -> bool {
        let g = &self.globals;
        if self.kind.vector() {
            return g.linear >= r1.abs() && g.linear >= r2.abs();
        }
        if self.kind == RelaxKind::CurvatureDerivative {
            let ratio = g.accuracy / g.epsilon;
            return g.linear / (ratio * ratio * ratio) >= r1.abs();
        }
        g.linear >= r1.abs()
    }

    /// `NR2_bounds_u` (0x76d400): slot 199 of the first curve. An ellipse has no bound handler, a spline has its
    /// limits.
    fn bounds_u(&self) -> Option<Nr1Limits> {
        curve_bounds(&self.first)
    }

    /// `NR2_bounds_v` (0x76d410): slot 199 of the second curve.
    fn bounds_v(&self) -> Option<Nr1Limits> {
        curve_bounds(&self.second)
    }

    /// `u_geom` (0x7847e0): the first curve.
    fn u_geometry(&self) -> Option<Nr1Geometry> {
        Some(nr_geometry(&self.first, &self.globals))
    }

    /// `v_geom` (0x7847f0): the second curve.
    fn v_geometry(&self) -> Option<Nr1Geometry> {
        Some(nr_geometry(&self.second, &self.globals))
    }

    /// Slot 61 of the first (`i` = 0) or the second curve: P″ of the evaluator with the side `DCM_PN_DEFAULT`. O(p²)
    /// in the degree of a spline.
    fn geometry_second_derivative(&self, i: usize, t: f64) -> Vec2 {
        let curve = if i == 0 { &self.first } else { &self.second };
        parametric_derivatives(curve, t, PN_DEFAULT, &self.globals).second
    }

    /// Slot 66 of the first or the second curve (`curve_limits`). O(1).
    fn geometry_limits(&self, i: usize) -> ParametricLimits {
        curve_limits(if i == 0 { &self.first } else { &self.second }, &self.globals).0
    }

    /// Slot 199 of the first or the second curve (`curve_bounds`). O(1).
    fn geometry_bounds_handler(&self, i: usize) -> Option<Nr1Limits> {
        curve_bounds(if i == 0 { &self.first } else { &self.second })
    }
}

/// Slot 199 (`bounds_handler`) of a curve: `None` for an ellipse (the handler +456 is null), else the limit handler
/// of a curve of `DCM2_parametric` (0x76d300): a spline, a conic, or a parametric curve of the application. O(1).
///
/// The handler of a curve with limits is a `DCM2_para_limits` with the first output of slot 66 as the upper bound
/// (`BH_bracket_parameter`, 0x2b9b00). Thus an application curve that gives its limits in the order (−1, 1) has the
/// upper bound −1, and a start value of 1 fails the bracket of `DCM2_newtraph_2D::initialise` (0x7469d0).
pub(crate) fn curve_bounds(curve: &BondGeometry) -> Option<Nr1Limits> {
    matches!(
        curve.kind,
        GeometryKind::SPLINE | GeometryKind::CONIC | GeometryKind::PARAMETRIC
    )
    .then(|| curve.nr1_curve_limits())
}

/// The geometry of a variable of the solve: the type and the parametric accuracy (slot 187). O(1).
pub(crate) fn nr_geometry(curve: &BondGeometry, globals: &BondGlobals) -> Nr1Geometry {
    Nr1Geometry {
        kind: curve.kind,
        accuracy: curve_limits(curve, globals).1,
    }
}

/// `DCM2_nr_info::hit_maximum(g)` (0x74c620) and `hit_minimum(g)` (0x74c4a0) of the `nr_info` of a 2-D solve for the
/// variable `i` (0 for u, 1 for v), whose curve is `curve`. O(1).
///
/// With the limits of slot 66 (a curve with no limits gives `false`): the statuses 8, 11, and 12 for u (13, 10, and
/// 11 for v) are a maximum, and the statuses 7, 13, and 14 for u (9, 12, and 14 for v) are a minimum. Else the
/// result of the solve is at the limit if the parametric accuracy is more than its distance to the limit (`comisd`
/// with `jbe`, thus a NaN is not at the limit).
pub(crate) fn hit_limit(info: Nr2Info, i: usize, maximum: bool, curve: &BondGeometry, globals: &BondGlobals) -> bool {
    let (limits, accuracy) = curve_limits(curve, globals);
    if curve.type_bit() & LIMITED_TYPE_BITS != 0 && !limits.limited {
        return false;
    }
    let statuses: [i32; 3] = match (maximum, i) {
        (true, 0) => [8, 11, 12],
        (true, _) => [13, 10, 11],
        (false, 0) => [7, 13, 14],
        (false, _) => [9, 12, 14],
    };
    if statuses.contains(&info.status) {
        return true;
    }
    let limit = if maximum { limits.hi } else { limits.lo };
    curve.type_bit() & LIMITED_TYPE_BITS != 0 && accuracy > (info.result[i] - limit).abs()
}

/// `DCM2_dm_relax_derivative_parameters(&t1, &t2, g1, g2, data, is_curvature, null)` (0x393ad0) of the type 20 with
/// `DCM2_parametric_curvature_points` (0x783340) or `DCM2_parametric_radius_points` (0x783060): the success, t1, and
/// t2. `start` holds the two help points of `DCM2_dm_help_point` (0x38c5c0) of the two ends. O(k) in the iterations
/// of the solve, a maximum of 40.
///
/// 1. t1 and t2 are the parameters of the two start help points (`parameter(true)`).
/// 2. `run_solver(&u, &v, t1, t2)` of [`Newton2d`] with [`CurvPointsData`]. A failure gives the start values. The two
///    results go into new help points of the curves (`new_parameter`, slot 64).
/// 3. A success gives the parameters of the two new help points. A failure gives t1 and t2, but in a state that
///    [`relax_keeps_help_parameter`] does not accept, a variable at the maximum (or the minimum) of its curve
///    (`hit_limit`) gets that limit (slot 66). The test of the maximum comes first.
///
/// # Panics
///
/// For a curve that is not an ellipse or a spline (task B.3), and for the panics of the solve.
#[must_use]
pub fn relax_curvature_points(
    kind: RelaxKind,
    aligned: bool,
    curves: [&BondGeometry; 2],
    start: [&HelpParameter; 2],
    globals: &BondGlobals,
) -> (bool, f64, f64) {
    let state = globals.view.state;
    let t = start.map(|h| h.parameter(state, true));
    let mut data = CurvPointsData {
        kind,
        first: *curves[0],
        second: *curves[1],
        aligned,
        globals: *globals,
    };
    let mut solver = Newton2d::default();
    let solved = solver.run_solver(&mut data, t, globals.angular, globals.epsilon);
    let info = Nr2Info {
        status: solver.status,
        result: solver.result,
    };
    if let Some(x) = solved {
        let snapped = |i: usize| {
            let mut help = HelpParameter::new(false);
            help.new_parameter(x[i], curve_limits(curves[i], globals).0, globals.epsilon);
            help.parameter(state, true)
        };
        return (true, snapped(0), snapped(1));
    }
    let mut out = t;
    if !relax_keeps_help_parameter(state.0) {
        for (i, curve) in curves.iter().enumerate() {
            let limits = curve_limits(curve, globals).0;
            if hit_limit(info, i, true, curve, globals) {
                out[i] = limits.hi;
            } else if hit_limit(info, i, false, curve, globals) {
                out[i] = limits.lo;
            }
        }
    }
    (false, out[0], out[1])
}

#[cfg(test)]
mod tests {
    use d3u::geom::Vec2;

    use super::*;
    use crate::construct::bond::tests::globals;
    use crate::model::geometry::GeometryValue;

    /// An ellipse with the centre `centre` and the radii a and b along the axes.
    fn ellipse(centre: Vec2, a: f64, b: f64) -> BondGeometry<'static> {
        BondGeometry::new(
            GeometryKind::ELLIPSE,
            GeometryValue::Ellipse {
                centre,
                direction: Vec2::new(1.0, 0.0),
                major_radius: a,
                minor_radius: b,
            },
        )
    }

    /// The two cubic Bézier splines of the EQUAL_FIRST_DERIVATIVE app#22 of the wide model 285 (size 30), at the first
    /// zero curvature step (`gdb` at 0x74b1f0): the control points of app#16, then of app#21. They share app#15.
    fn wide_285_curve(second: bool) -> crate::model::spline::BsCurve {
        let bits: [[u64; 2]; 4] = if second {
            [
                [0x4004_6666_6666_6667, 0x3FF4_CCCC_CCCC_CCCD],
                [0x4003_9999_9999_999A, 0x3FFC_CCCC_CCCC_CCCD],
                [0x4002_CCCC_CCCC_CCCD, 0x4002_6666_6666_6667],
                [0x4004_6666_6666_6667, 0x4005_9999_9999_999A],
            ]
        } else {
            [
                [0x4008_6666_6666_6667, 0xBFA9_9999_9999_999A],
                [0x4006_0000_0000_0000, 0x3FD0_0000_0000_0000],
                [0x4005_3333_3333_3334, 0x3FE8_0000_0000_0000],
                [0x4004_6666_6666_6667, 0x3FF4_CCCC_CCCC_CCCD],
            ]
        };
        let points = bits.map(|[x, y]| [f64::from_bits(x), f64::from_bits(y), 1.0]).to_vec();
        crate::model::spline::BsCurve::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], points)
    }

    #[test]
    fn the_zero_curvature_step_of_wide_285_finds_no_direction() {
        use crate::construct::spline_root::SplineRef;
        let g = globals();
        let unit = ParametricLimits {
            limited: true,
            lo: 0.0,
            hi: 1.0,
        };
        let (c1, c2) = (wide_285_curve(false), wide_285_curve(true));
        let spline = |curve| BondGeometry {
            spline: Some(SplineRef::new(curve, unit)),
            ..BondGeometry::new(GeometryKind::SPLINE, GeometryValue::Spline)
        };
        let mut data = CurvPointsData {
            kind: RelaxKind::FirstDerivative,
            first: spline(&c1),
            second: spline(&c2),
            aligned: true,
            globals: g,
        };
        // The derivatives at (1, 0), which the solver keeps at +216 (measured with `gdb`).
        let mut d = Nr2Derivs::default();
        assert!(data.data(&mut d, 1.0, 0.0));
        let bits = [d.r1, d.r2, d.r1_u, d.r1_v, d.r2_u, d.r2_v].map(f64::to_bits);
        assert_eq!(
            bits,
            [
                0xBCD0_0000_0000_0000,
                0x3FC3_3333_3333_3340,
                0xBCF0_0000_0000_0000,
                0x8000_0000_0000_0000,
                0x3FD3_3333_3333_3340,
                0x8000_0000_0000_0000
            ]
        );
        // The determinant is 0: P″ of the second spline at 0 is 0, thus `zero_derivative_dir` of v (0x746be0) gives
        // 0, and the original gives the step (0, 0), `false` at 0x74b950, and the status 17.
        let mut s = Newton2d::default();
        assert_eq!(s.run_solver(&mut data, [1.0, 0.0], g.angular, g.epsilon), None);
        assert_eq!((s.status, s.step, s.active), (17, [0.0; 2], [None; 2]));
    }

    #[test]
    fn the_curvature_points_find_two_points_of_equal_curvature() {
        let g = globals();
        let (e1, e2) = (
            ellipse(Vec2::new(0.0, 0.0), 3.0, 1.5),
            ellipse(Vec2::new(5.0, 0.0), 2.0, 1.0),
        );
        let start = [0.3, 0.4].map(|t| {
            let mut h = HelpParameter::new(false);
            h.new_parameter(t, ParametricLimits::ELLIPSE, g.epsilon);
            h
        });
        let (ok, t1, t2) = relax_curvature_points(RelaxKind::Curvature, true, [&e1, &e2], [&start[0], &start[1]], &g);
        let k = |e: &BondGeometry, t: f64| crate::measure::curvature::curvature(e, t, PN_DEFAULT, &g);
        assert!(ok && (k(&e1, t1) - k(&e2, t2)).abs() < 1.0e-6, "{ok} {t1} {t2}");
        // The radius solve gives the same points of equal radius of curvature.
        let (ok, t1, t2) = relax_curvature_points(RelaxKind::Radius, true, [&e1, &e2], [&start[0], &start[1]], &g);
        let r = |e: &BondGeometry, t: f64| crate::measure::curvature::radius_of_curvature(e, t, PN_DEFAULT, &g);
        assert!(ok && (r(&e1, t1) - r(&e2, t2)).abs() < 1.0e-6, "{ok} {t1} {t2}");
    }
}
