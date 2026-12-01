//! The parameter of a parametric curve at which the tangent has a given direction: `DCM2_parametric_direction_point`
//! (0x77e6d0 and 0x77e400) with the interface `DCM2_dir_point_data` (vtable 0xd97580, a `DCM2_parasolve_NR1D`) of the
//! 1-D Newton solve. The relax of the help parameters of the EQUAL_DIRECTION (19) constraints and of their internal
//! d nodes of the type 49 (`DERIV1_DIR`) uses it.

use d3u::geom::Vec2;

use super::bond::BondGlobals;
use super::geometry::BondGeometry;
use super::spline_root::{NrSolveInfo, improve_curve_solution, parametric_derivatives};
use crate::measure::curvature::{curvature, curvature_derivative, curvature_derivatives, radius_of_curvature};
use crate::model::help_parameter::{HelpParameter, ParametricLimits};
use crate::model::kinds::GeometryKind;
use crate::system::newton_1d::{Newton1d, Nr1Geometry, Nr1Interface, Nr1Limits};

/// The side `DCM_PN_DEFAULT` (2) of `pn_discon_side`.
const PN_DEFAULT: i32 = 2;

/// The data of the solve: `DCM2_dir_point_data` (vtable 0xd97580). The curve is +8 and the target angle is +24.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct DirPointData<'a> {
    /// The curve (+8): an ellipse or a spline
    pub curve: BondGeometry<'a>,
    /// The target angle of the tangent (+24)
    pub target: f64,
    /// The globals of the curve: Lg (g2 +88), A (manager +96), and ε₁₀ (manager +104)
    pub globals: BondGlobals,
}

impl DirPointData<'_> {
    /// The parametric limits of the curve: the limits of a spline, or 0 thru 2π for an ellipse. O(1).
    fn parametric_limits(&self) -> ParametricLimits {
        if self.curve.kind == GeometryKind::SPLINE {
            self.curve.spline_limits()
        } else {
            ParametricLimits::ELLIPSE
        }
    }
}

impl Nr1Interface for DirPointData<'_> {
    /// `DCM2_parasolve_NR1D::NR1_data(r, d, x)` (0x76e870) and `DCM2_dir_point_data::get_data` (0x76f400) with the
    /// curve data at x and the side `DCM_PN_DEFAULT`. O(p²) in the degree of a spline.
    ///
    /// P′ and P″ of `DCM2_parametric_derivatives` ([`parametric_derivatives`]). r = target − `argument(P′)`, put into
    /// [−π, π] with steps of 2π (`while −π > r`, `while r > π`, thus a NaN stays). d = −(P′ × P″)/|P′|² if |P′|² >
    /// Lg·Lg (`comisd` with `ja`), else 1.0. The result is `true`.
    fn data(&mut self, r: &mut f64, d: &mut f64, x: f64) -> bool {
        use core::f64::consts::{PI, TAU};
        let e = parametric_derivatives(&self.curve, x, PN_DEFAULT, &self.globals);
        let angle = e.first.argument();
        let square = e.first.length_squared();
        let mut v = self.target - angle;
        while -PI > v {
            v += TAU;
        }
        while v > PI {
            v -= TAU;
        }
        *r = v;
        let lg = self.globals.accuracy;
        *d = if square > lg * lg {
            -e.first.cross(e.second) / square
        } else {
            1.0
        };
        true
    }

    /// `DCM2_dir_point_data::NR1_solved(r)` (0x784800): 2π·ε₁₀ ≥ |r| (`setnb`, thus a NaN gives `false`).
    fn solved(&self, r: f64) -> bool {
        core::f64::consts::TAU * self.globals.epsilon >= r.abs()
    }

    /// `DCM2_dir_point_data::NR1_solved_low(r)` (0x784830): A ≥ |r|.
    fn solved_low(&self, r: f64) -> bool {
        self.globals.angular >= r.abs()
    }

    /// `DCM2_parasolve_NR1D::NR1_max_step` (0x76d3d0): π/2 for the type 3 (an ellipse), else no maximum.
    fn max_step(&self) -> Option<f64> {
        (self.curve.kind == GeometryKind::ELLIPSE).then_some(core::f64::consts::FRAC_PI_2)
    }

    /// `DCM2_parasolve_NR1D::NR1_bounds` (0x76d3b0): slot 199 of the curve. The handler +456 of an ellipse is null
    /// after its constructor (0x43e210), thus the solve takes the default handler. A spline gives the bounds of its
    /// limits.
    fn limits(&self) -> Nr1Limits {
        if self.curve.kind == GeometryKind::SPLINE {
            let limits = self.curve.spline_limits();
            Nr1Limits::Curve {
                lo: limits.lo.to_bits(),
                hi: limits.hi.to_bits(),
            }
        } else {
            Nr1Limits::Default
        }
    }

    /// `DCM2_parasolve_NR1D::geom` (0x2e1430): the curve, with its parametric accuracy (slot 187, +440).
    fn geometry(&self) -> Option<Nr1Geometry> {
        Some(Nr1Geometry {
            kind: self.curve.kind,
            accuracy: self.parametric_limits().accuracy(self.globals.epsilon),
        })
    }

    /// `DCM2_newtraph_1D::improve_solution()` (0x747980) of a spline: [`improve_curve_solution`].
    fn improve_solution(&mut self, solver: &mut Newton1d) {
        let (curve, globals) = (self.curve, self.globals);
        improve_curve_solution(self, &curve, &globals, solver);
    }
}

/// The static `parametric_direction_point(target, t, g, &t′, nr_info)` (0x77e300): the 1-D Newton solve of
/// [`DirPointData`] from t (`run_solver` with the option 10120 and the solving mode 0). The result is the success,
/// t′ (the result of the solve, or t after a failure), and the `nr_info` of the solver. O(k) in the iterations of the
/// solve, a maximum of 40.
///
/// # Panics
///
/// For the panics of [`Newton1d::run_solver`] and of the evaluators.
#[must_use]
pub fn solve_direction_point(
    target: f64,
    t: f64,
    curve: &BondGeometry,
    globals: &BondGlobals,
) -> (bool, f64, NrSolveInfo) {
    let mut data = DirPointData {
        curve: *curve,
        target,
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
    let info = NrSolveInfo {
        status: solver.status,
        result: solver.result,
    };
    let t = if ok { value.unwrap_or(t) } else { t };
    (ok, t, info)
}

/// The target angle of `DCM2_parametric_direction_point(aligned, g, h, s, …)` (0x77e6d0): s if `aligned`, else s + π,
/// with −2π if the sum is more than π (`comisd` with `ja`). O(1).
#[must_use]
pub fn aligned_target(aligned: bool, s: f64) -> f64 {
    use core::f64::consts::{PI, TAU};
    if aligned {
        return s;
    }
    let v = s + PI;
    if v > PI { v - TAU } else { v }
}

/// The tail of `DCM2_dim_end::dm_relax_derivative_parameter_double` (0x3927c0) and of
/// `DCM2_dm_relax_derivative_parameter` (0x3922b0) after `DCM2_parametric_direction_point`: the success and the
/// parameter. O(k) in the iterations of the solve.
///
/// With the side `side` of the curve end not `DCM_PN_DEFAULT`, no solve runs: the result is `true` and the start t.
/// Else the solve of [`solve_direction_point`] from t. A success gives the result in a new help parameter of the curve
/// (`new_parameter`, slot 8). Then [`relax_result`] in the apply state (g2 globals +0) gives the parameter: a failure
/// gives the start t, or the limit of the statuses 7 and 8.
///
/// # Panics
///
/// For a curve that is not an ellipse or a spline, and for the panics of [`solve_direction_point`].
#[must_use]
pub fn relax_direction(
    target: f64,
    start: &HelpParameter,
    side: i32,
    curve: &BondGeometry,
    globals: &BondGlobals,
) -> (bool, f64) {
    relax_derivative_parameter(RelaxKind::Direction, target, start, side, curve, globals)
}

/// The kind of the solve of `DCM2_dim_end::dm_relax_derivative_parameter_double` (0x3927c0): the type of the dimension
/// data selects it.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum RelaxKind {
    /// The types 49 and 73: `DCM2_parametric_direction_point` (0x77e6d0), [`DirPointData`]
    Direction,
    /// The types 51 and 75 with `is_curvature`: `DCM2_parametric_curvature_point` (0x77ebc0), [`CurvPointData`]
    Curvature,
    /// The types 51 and 75 without `is_curvature`: `DCM2_parametric_radius_point` (0x77f0b0), [`RadiusPointData`]
    Radius,
    /// The type 52: `DCM2_parametric_curvature_derivative_point` (0x77f590), [`CurDerPointData`]
    CurvatureDerivative,
    /// The type 21 and its internal type 53: `DCM2_parametric_deriv1_point` (0x77f900) with a vector target
    /// ([`relax_derivative_vector`]), and `DCM2_parametric_deriv1_points` (0x782ef0) for two ends
    FirstDerivative,
    /// The type 22 and its internal type 54: `DCM2_parametric_deriv2_point` (0x77fc90) and
    /// `DCM2_parametric_deriv2_points` (0x782d80)
    SecondDerivative,
}

impl RelaxKind {
    /// `true` for the two relaxes with a vector target: [`Self::FirstDerivative`] and [`Self::SecondDerivative`]. O(1).
    #[must_use]
    pub const fn vector(self) -> bool {
        matches!(self, Self::FirstDerivative | Self::SecondDerivative)
    }
}

/// [`relax_direction`] for the three kinds of [`RelaxKind`]. The target of a curvature or a radius is the size, negated
/// by the caller for a d node that is not aligned (`DCM2_parametric_curvature_point` and
/// `DCM2_parametric_radius_point` write `−s` for `aligned` false). O(k) in the iterations of the solve.
///
/// # Panics
///
/// For a curve that is not an ellipse or a spline, for the kinds with a vector target (refer to
/// [`relax_derivative_vector`]), and for the panics of the solves.
#[must_use]
pub fn relax_derivative_parameter(
    kind: RelaxKind,
    target: f64,
    start: &HelpParameter,
    side: i32,
    curve: &BondGeometry,
    globals: &BondGlobals,
) -> (bool, f64) {
    let limits = match curve.kind {
        GeometryKind::ELLIPSE => ParametricLimits::ELLIPSE,
        GeometryKind::SPLINE => curve.spline_limits(),
        kind => panic!(
            "DCM2_parametric_direction_point (0x77e6d0) of the geometry type {} comes with task B.3",
            kind.0
        ),
    };
    let state = globals.view.state;
    let t0 = start.parameter(state, true);
    let snapped = |t: f64| {
        let mut help = HelpParameter::new(start.unmapped);
        help.new_parameter(t, limits, globals.epsilon);
        help.parameter(state, true)
    };
    if side != PN_DEFAULT {
        return (true, snapped(t0));
    }
    let (ok, t, info) = match kind {
        RelaxKind::Direction => solve_direction_point(target, t0, curve, globals),
        RelaxKind::Curvature => solve_point(&mut CurvPointData::new(curve, target, globals), t0, globals),
        RelaxKind::Radius => solve_point(&mut RadiusPointData::new(curve, target, globals), t0, globals),
        RelaxKind::CurvatureDerivative => solve_point(&mut CurDerPointData::new(curve, target, globals), t0, globals),
        RelaxKind::FirstDerivative | RelaxKind::SecondDerivative => {
            panic!("relax_derivative_parameter has a scalar target: the derivatives relax with relax_derivative_vector")
        }
    };
    (ok, relax_result(state.0, ok, Some(info), t0, snapped(t)))
}

/// `DCM2_dim_end::dm_relax_derivative_parameter_vec(&t, g, v, aligned, null)` (0x392a20) of the internal types 53
/// and 54, and the vector case of `DCM2_dm_relax_derivative_parameter` (0x3922b0) for the types 21 and 22: the relax of
/// the parameter of the curve `curve` (the start help point `start` and the side `side`) to the derivative `target`.
/// The result is the success and the parameter. O(k) in the iterations of the solve.
///
/// `DCM2_parametric_deriv1_point(aligned, g, hp, v, out, nr, side)` (0x77f900) and `DCM2_parametric_deriv2_point`
/// (0x77fc90): the target is −v if `aligned` is `false` (`operator*=(−1.0)`). With the side `DCM_PN_DEFAULT`, the
/// static `parametric_deriv1_point(v, t, g, &t′, nr)` (0x77f680, or `parametric_deriv2_point`, 0x77fa10) runs the
/// 1-D Newton solve of [`DerivPointData`] from t (`run_solver` with the option 10120 and the solving mode 0), and the
/// result goes into a new help point of the curve (slot 64). With a different side, the start parameter goes into that
/// help point with no solve, and the result is `true`. Then [`relax_result`] in the apply state.
///
/// # Panics
///
/// For a kind that is not [`RelaxKind::FirstDerivative`] or [`RelaxKind::SecondDerivative`], for a curve that is not
/// an ellipse or a spline, and for the panics of the solve.
#[must_use]
pub fn relax_derivative_vector(
    kind: RelaxKind,
    target: Vec2,
    aligned: bool,
    start: &HelpParameter,
    side: i32,
    curve: &BondGeometry,
    globals: &BondGlobals,
) -> (bool, f64) {
    assert!(kind.vector(), "relax_derivative_vector is the relax of a derivative");
    let limits = match curve.kind {
        GeometryKind::ELLIPSE => ParametricLimits::ELLIPSE,
        GeometryKind::SPLINE => curve.spline_limits(),
        k => panic!(
            "DCM2_parametric_deriv1_point (0x77f900) of the geometry type {} comes with task B.3",
            k.0
        ),
    };
    let state = globals.view.state;
    let t0 = start.parameter(state, true);
    let snapped = |t: f64| {
        let mut help = HelpParameter::new(false);
        help.new_parameter(t, limits, globals.epsilon);
        help.parameter(state, true)
    };
    let target = if aligned { target } else { target * -1.0 };
    if side != PN_DEFAULT {
        return (true, relax_result(state.0, true, None, t0, snapped(t0)));
    }
    let mut data = DerivPointData {
        curve: *curve,
        target,
        second: kind == RelaxKind::SecondDerivative,
        globals: *globals,
    };
    let (ok, t, info) = solve_point(&mut data, t0, globals);
    (ok, relax_result(state.0, ok, Some(info), t0, snapped(t)))
}

/// The data of the derivative solves: `DCM2_deriv1_point_data` (vtable 0xd97780) and `DCM2_deriv2_point_data`, with
/// the curve +8 and the target vector +24. The slots 1, 4 thru 9, and 11 thru 13 are those of [`DirPointData`].
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct DerivPointData<'a> {
    /// The curve (+8): an ellipse or a spline
    pub curve: BondGeometry<'a>,
    /// The target derivative (+24)
    pub target: Vec2,
    /// `true` for the second derivative (`DCM2_deriv2_point_data`)
    pub second: bool,
    /// The globals of the curve
    pub globals: BondGlobals,
}

impl DerivPointData<'_> {
    /// The direction data with the same curve and globals, for the base slots. O(1).
    const fn base(&self) -> DirPointData<'_> {
        DirPointData {
            curve: self.curve,
            target: 0.0,
            globals: self.globals,
        }
    }
}

impl Nr1Interface for DerivPointData<'_> {
    /// `DCM2_deriv1_point_data::get_data(r, d, curve)` (0x76f520) and `DCM2_deriv2_point_data::get_data` (0x77b360)
    /// at x. O(p²) in the degree of a spline.
    ///
    /// The derivative D and its derivative D′: P′ and P″ of `DCM2_parametric_derivatives` for the first derivative, P″
    /// and P‴ (`third_derivative`) for the second. With e = target − D, r = `sqrtsd`(e.x·e.x + e.y·e.y). d = 1.0 if
    /// r ≤ Lg (`comisd` with `jbe`, thus also for a NaN), else d = −((e.x·D′.x + e.y·D′.y)/r). The result is `true`.
    fn data(&mut self, r: &mut f64, d: &mut f64, x: f64) -> bool {
        let e = parametric_derivatives(&self.curve, x, PN_DEFAULT, &self.globals);
        let (value, derivative) = if self.second {
            (e.second, third_derivative(&self.curve, x, &self.globals))
        } else {
            (e.first, e.second)
        };
        let ex = self.target.x - value.x;
        let ey = self.target.y - value.y;
        let length = d3u::maths::sqrt(ex * ex + ey * ey);
        *r = length;
        *d = if crate::branch::jbe(length, self.globals.accuracy) {
            1.0
        } else {
            -((ex * derivative.x + ey * derivative.y) / length)
        };
        true
    }

    /// `NR1_solved(r)` (0x784970, 0x7849c0): Lg (g2 +88) ≥ |r|.
    fn solved(&self, r: f64) -> bool {
        self.globals.accuracy >= r.abs()
    }

    /// `NR1_solved_low(r)` (0x784990, 0x7849e0): L (manager +88) ≥ |r|.
    fn solved_low(&self, r: f64) -> bool {
        self.globals.linear >= r.abs()
    }

    fn max_step(&self) -> Option<f64> {
        self.base().max_step()
    }

    fn limits(&self) -> Nr1Limits {
        self.base().limits()
    }

    fn geometry(&self) -> Option<Nr1Geometry> {
        self.base().geometry()
    }

    /// Slot 10 of the data (`NR1_improve_solution`, 0x7849b0 and 0x784a00) gives 0, as for [`CurvPointData`].
    fn improve_solution(&mut self, solver: &mut Newton1d) {
        let _ = solver;
    }
}

/// The tail of `DCM2_dm_relax_derivative_parameter` (0x3922b0) and of `DCM2_dim_end::
/// dm_relax_derivative_parameter_double` (0x3927c0): the parameter of the end after the solve. `info` is the
/// `nr_info` of the 1-D solve, or `None` if no solve ran (the solver kind +4 of the `nr_info` is 0, thus its status
/// is read as 0). `start` is the parameter of the start help point, and `solved` the parameter of the result help
/// point. O(1).
///
/// - In a state that [`crate::construct::spline_root::relax_keeps_help_parameter`] accepts: `start` for the status 5
///   or a failed solve, else `solved`.
/// - In each other state: `solved` for a success. A failure gives the result of the solve (+48 of the `nr_info`) for
///   the statuses 7 and 8, else `start`.
#[must_use]
pub fn relax_result(state: i32, ok: bool, info: Option<NrSolveInfo>, start: f64, solved: f64) -> f64 {
    let status = info.map_or(0, |i| i.status);
    if crate::construct::spline_root::relax_keeps_help_parameter(state) {
        return if status == 5 || !ok { start } else { solved };
    }
    match info {
        _ if ok => solved,
        Some(i) if matches!(status, 7 | 8) => i.result,
        _ => start,
    }
}

/// The curvature (or the radius of curvature) of the geometry `g` at t for the curvature relaxes: [`curvature`] for
/// [`RelaxKind::Curvature`], else [`radius_of_curvature`], each with `true` and the side `side`. O(p²) in the degree
/// of a spline.
#[must_use]
pub fn curvature_measure(kind: RelaxKind, g: &BondGeometry, t: f64, side: i32, globals: &BondGlobals) -> f64 {
    if kind == RelaxKind::Curvature {
        curvature(g, t, side, globals)
    } else {
        radius_of_curvature(g, t, side, globals)
    }
}

/// The target of `DCM2_parametric_curvature_derivative_point(aligned, g, hp, g2, hp2, out, out2, nr, side, side2)`
/// (0x77f2a0) for the other geometry `other`: the success and the target, or `None` for a geometry that is not a curve,
/// a circle (the type 2), or a line. O(p²) in the degree of a spline.
///
/// A curve whose `alias()` is 3 gives the success and k′ of [`curvature_derivative`] at `other_t` with `other_side`,
/// negated if `aligned` is `false`. A circle and a line give `true` and 0.0, which is not negated.
fn curvature_derivative_target(
    aligned: bool,
    other: &BondGeometry,
    other_t: f64,
    other_side: i32,
    globals: &BondGlobals,
) -> Option<(bool, f64)> {
    if other.alias() == GeometryKind::ELLIPSE {
        let (ok, k) = curvature_derivative(other, other_t, other_side, globals);
        return Some((ok, if aligned { k } else { -k }));
    }
    matches!(other.kind, GeometryKind::CIRCLE | GeometryKind::LINE).then_some((true, 0.0))
}

/// `DCM2_parametric_curvature_point(aligned, g, hp, g2, hp2, out, out2, nr, side, side2)` (0x77e8e0) and
/// `DCM2_parametric_radius_point` (0x77edb0) with the tail of `DCM2_dm_relax_derivative_parameter` (0x3922b0): the
/// relax of the parameter of the curve `curve` (the start help point `start` and the side `side`) to the curvature
/// of the other geometry `other` (its parameter `other_t` and its side `other_side`). The result is the success and
/// the parameter of the curve. O(k) in the iterations of the solve.
///
/// The target s of the solve:
///
/// - An other geometry whose `alias()` is 3: the measure of `other` at `other_t` with `other_side`.
/// - A circle (only the type 2): the measure of the circle at 0.0 with `DCM_PN_DEFAULT`.
/// - A line: 0.0 for a curvature, and the radius of curvature of the line for a radius.
/// - Each other geometry: no solve, `false`, and the start parameter.
///
/// The target is −s if `aligned` is `false`, but the curvature 0.0 of a line is not negated. With the side
/// `DCM_PN_DEFAULT`, the 1-D solve of [`CurvPointData`] (or [`RadiusPointData`]) from the start parameter gives the
/// result. With a different side, the result is the start parameter with no solve. Then [`relax_result`] with the
/// result in a new help point of the curve (`new_parameter`, slot 64).
///
/// [`RelaxKind::CurvatureDerivative`] is `DCM2_parametric_curvature_derivative_point` (0x77f2a0) with the target of
/// `curvature_derivative_target` and the solve of [`CurDerPointData`]: a failed curvature derivative of the other curve
/// gives `false` and the start parameter with no solve.
///
/// # Panics
///
/// For [`RelaxKind::Direction`], for a curve that is not an ellipse or a spline, and for the panics of the measures
/// and of the solve.
#[allow(clippy::too_many_arguments)]
#[must_use]
pub fn relax_curvature_against(
    kind: RelaxKind,
    aligned: bool,
    curve: &BondGeometry,
    start: &HelpParameter,
    side: i32,
    other: &BondGeometry,
    other_t: f64,
    other_side: i32,
    globals: &BondGlobals,
) -> (bool, f64) {
    assert!(
        kind != RelaxKind::Direction && !kind.vector(),
        "relax_curvature_against is the relax of a curvature or of a radius"
    );
    let limits = match curve.kind {
        GeometryKind::ELLIPSE => ParametricLimits::ELLIPSE,
        GeometryKind::SPLINE => curve.spline_limits(),
        k => panic!(
            "DCM2_parametric_curvature_point (0x77e8e0) of the geometry type {} comes with task B.3",
            k.0
        ),
    };
    let state = globals.view.state;
    let t0 = start.parameter(state, true);
    let snapped = |t: f64| {
        let mut help = HelpParameter::new(false);
        help.new_parameter(t, limits, globals.epsilon);
        help.parameter(state, true)
    };
    let signed = |s: f64| if aligned { s } else { -s };
    let target = if kind == RelaxKind::CurvatureDerivative {
        // 0x77f2a0: the success of the curvature derivative of a curve at the other end selects the solve.
        match curvature_derivative_target(aligned, other, other_t, other_side, globals) {
            Some((true, target)) => target,
            _ => return (false, relax_result(state.0, false, None, t0, t0)),
        }
    } else if other.alias() == GeometryKind::ELLIPSE {
        signed(curvature_measure(kind, other, other_t, other_side, globals))
    } else if other.kind == GeometryKind::CIRCLE {
        signed(curvature_measure(kind, other, 0.0, PN_DEFAULT, globals))
    } else if other.kind == GeometryKind::LINE {
        if kind == RelaxKind::Curvature {
            0.0
        } else {
            signed(radius_of_curvature(other, 0.0, PN_DEFAULT, globals))
        }
    } else {
        return (false, relax_result(state.0, false, None, t0, t0));
    };
    if side != PN_DEFAULT {
        return (true, relax_result(state.0, true, None, t0, snapped(t0)));
    }
    let (ok, t, info) = match kind {
        RelaxKind::Curvature => solve_point(&mut CurvPointData::new(curve, target, globals), t0, globals),
        RelaxKind::Radius => solve_point(&mut RadiusPointData::new(curve, target, globals), t0, globals),
        _ => solve_point(&mut CurDerPointData::new(curve, target, globals), t0, globals),
    };
    (ok, relax_result(state.0, ok, Some(info), t0, snapped(t)))
}

/// The angle of the direction of a line or of the tangent of a curve for the tests of the equal directions:
/// `D3U_vec2::argument` of `v`, with `v` negated (`operator*=(−1.0)`) if `aligned` is `false`. O(1).
#[must_use]
pub fn direction_angle(v: Vec2, aligned: bool) -> f64 {
    if aligned { v.argument() } else { (v * -1.0).argument() }
}

/// The static solves `parametric_curvature_point(target, t, g, &t′, nr_info)` (0x77e7e0) and
/// `parametric_radius_point` (0x77ecb0): the 1-D Newton solve of `data` from t, as [`solve_direction_point`]. O(k) in
/// the iterations of the solve, a maximum of 40.
///
/// # Panics
///
/// For the panics of [`Newton1d::run_solver`] and of the evaluators.
fn solve_point(data: &mut impl Nr1Interface, t: f64, globals: &BondGlobals) -> (bool, f64, NrSolveInfo) {
    let mut solver = Newton1d::default();
    let (ok, value) = solver.run_solver(
        data,
        t,
        globals.minimize_help_parameter_change,
        0,
        globals.angular,
        globals.epsilon,
    );
    let info = NrSolveInfo {
        status: solver.status,
        result: solver.result,
    };
    let t = if ok { value.unwrap_or(t) } else { t };
    (ok, t, info)
}

/// `DCM2_geometry::estimate_3rd_derivative(t, true, DCM_PN_DEFAULT)` (0x77ae00) of an ellipse or a spline: a
/// difference of the second derivatives of slot 61, for a curve with no g node. O(p²) in the degree of a spline.
/// [`crate::system::System::help_parameter_third_derivative`] is the same function for the g node of a help
/// parameter.
///
/// 1. P″(t) of slot 61 with `true` and the side 2 ([`parametric_derivatives`]).
/// 2. h = 100·a, with a the parametric accuracy (slot 187).
/// 3. Slot 199 (`bounds_handler`): an ellipse has none. The `DCM2_para_limits` of a spline gives
///    [`crate::numeric::second_rows::step_over_bound`]: 1 negates h, and 2 gives (0, 0).
/// 4. The side 2 does not test the discontinuities (`is_discon` runs only for the sides 0 and 1).
/// 5. The result is (P″(t + h) − P″(t)) / h (`D3U_vec2::operator/`, the two components divided by h).
///
/// # Panics
///
/// For a curve that is not an ellipse or a spline (task B.3), for a periodic spline (`DCM2_period_limits`, task N.3),
/// and for the panics of the evaluators.
#[must_use]
pub fn estimate_third_derivative(curve: &BondGeometry, t: f64, globals: &BondGlobals) -> Vec2 {
    let second = parametric_derivatives(curve, t, PN_DEFAULT, globals).second;
    let limits = match curve.kind {
        GeometryKind::ELLIPSE => ParametricLimits::ELLIPSE,
        GeometryKind::SPLINE => curve.spline_limits(),
        kind => panic!(
            "DCM2_geometry::estimate_3rd_derivative (0x77ae00) of the geometry type {} comes with task B.3",
            kind.0
        ),
    };
    let mut h = limits.accuracy(globals.epsilon) * 100.0;
    if curve.kind == GeometryKind::SPLINE {
        assert!(
            limits.limited,
            "BH_step_over_bound (0x2b9a40) of the DCM2_period_limits of a periodic spline in estimate_3rd_derivative \
             (0x77ae00) comes with task N.3"
        );
        let bounds = crate::numeric::parameter_bounds::ParaLimits {
            hi: limits.hi,
            lo: limits.lo,
            accuracy: limits.accuracy(globals.epsilon),
        };
        match crate::numeric::second_rows::step_over_bound(bounds, t, h) {
            1 => h = -h,
            2 => return Vec2::new(0.0, 0.0),
            _ => {}
        }
    }
    let next = parametric_derivatives(curve, t + h, PN_DEFAULT, globals).second;
    let v = next - second;
    Vec2::new(v.x / h, v.y / h)
}

/// The third derivative P‴ of the data functions of the curvature and the radius: slot 61 with `true` and the side 2
/// with the manager globals byte +19 ("use best code"), else [`estimate_third_derivative`]. O(p²) in the degree of a
/// spline.
///
/// # Panics
///
/// With "use best code" (the exact P‴ of slot 61, task C.1fc), and for the panics of [`estimate_third_derivative`].
pub(crate) fn third_derivative(curve: &BondGeometry, t: f64, globals: &BondGlobals) -> Vec2 {
    assert!(
        !globals.best_code,
        "the third derivative of slot 61 with \"use best code\" in DCM2_curv_point_data::get_data (0x77afd0) comes \
         with task C.1fc"
    );
    estimate_third_derivative(curve, t, globals)
}

/// The data of the curvature solve: `DCM2_curv_point_data` (vtable 0xd97600, a `DCM2_parasolve_NR1D`). The curve is
/// +8 and the target curvature is +24. The slots 1, 6, and 8 are the functions of [`DirPointData`].
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct CurvPointData<'a> {
    /// The direction data with the same curve and globals: the base slots
    base: DirPointData<'a>,
}

impl<'a> CurvPointData<'a> {
    /// The data of the curve `curve` with the target `target`. O(1).
    #[must_use]
    pub const fn new(curve: &BondGeometry<'a>, target: f64, globals: &BondGlobals) -> Self {
        Self {
            base: DirPointData {
                curve: *curve,
                target,
                globals: *globals,
            },
        }
    }
}

impl Nr1Interface for CurvPointData<'_> {
    /// `DCM2_curv_point_data::get_data(r, d, curve)` (0x77afd0) at x. O(p²) in the degree of a spline.
    ///
    /// P′ and P″ of `DCM2_parametric_derivatives`, and P‴ (`third_derivative`). With l = |P′|: if l > Lg
    /// (`comisd` with `ja`), with m = (l·l)·l, r = target − (P′ × P″)/m and d = −((P′ × P‴)·m − (((P′ × P″)·3.0)·l)·
    /// (P′ · P″))/(m·m). Else r = target and d = 1.0. The result is `true`.
    fn data(&mut self, r: &mut f64, d: &mut f64, x: f64) -> bool {
        let data = &self.base;
        let e = parametric_derivatives(&data.curve, x, PN_DEFAULT, &data.globals);
        let p3 = third_derivative(&data.curve, x, &data.globals);
        let (p1, p2) = (e.first, e.second);
        let l = p1.length();
        if l > data.globals.accuracy {
            let m = l * l * l;
            *r = data.target - p1.cross(p2) / m;
            let a = p1.cross(p3) * m;
            let b = p1.cross(p2) * 3.0 * l;
            *d = -(a - b * p1.dot(p2)) / (m * m);
        } else {
            *r = data.target;
            *d = 1.0;
        }
        true
    }

    /// `DCM2_curv_point_data::NR1_solved(r)` (0x784850): Lg (g2 +88) ≥ |r|.
    fn solved(&self, r: f64) -> bool {
        self.base.globals.accuracy >= r.abs()
    }

    /// `DCM2_curv_point_data::NR1_solved_low(r)` (0x784870): L (manager +88) ≥ |r|.
    fn solved_low(&self, r: f64) -> bool {
        self.base.globals.linear >= r.abs()
    }

    fn max_step(&self) -> Option<f64> {
        self.base.max_step()
    }

    fn limits(&self) -> Nr1Limits {
        self.base.limits()
    }

    fn geometry(&self) -> Option<Nr1Geometry> {
        self.base.geometry()
    }

    /// Slot 10 of the data (`NR1_improve_solution`, 0x784890) gives 0, thus `nr_solve` does not call
    /// `DCM2_newtraph_1D::improve_solution`.
    fn improve_solution(&mut self, solver: &mut Newton1d) {
        let _ = solver;
    }
}

/// The data of the radius solve: `DCM2_radius_point_data` (vtable 0xd97680), with the same fields and base slots as
/// [`CurvPointData`]. The target is a radius of curvature.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct RadiusPointData<'a> {
    /// The direction data with the same curve and globals: the base slots
    base: DirPointData<'a>,
}

impl<'a> RadiusPointData<'a> {
    /// The data of the curve `curve` with the target `target`. O(1).
    #[must_use]
    pub const fn new(curve: &BondGeometry<'a>, target: f64, globals: &BondGlobals) -> Self {
        Self {
            base: DirPointData {
                curve: *curve,
                target,
                globals: *globals,
            },
        }
    }
}

impl Nr1Interface for RadiusPointData<'_> {
    /// `DCM2_radius_point_data::get_data(r, d, curve)` (0x77b180) at x. O(p²) in the degree of a spline.
    ///
    /// P′, P″, and P‴ as [`CurvPointData`]. With l = |P′| and c = P′ × P″: if |c| > Lg·Lg (`comisd` with `ja`), with
    /// m = (l·l)·l, r = target − m/c and d = ((((c·3.0)·l)·(P′ · P″)) − m·(P′ × P‴))/(c·c). Else r = target and
    /// d = 1.0. The result is `true`.
    fn data(&mut self, r: &mut f64, d: &mut f64, x: f64) -> bool {
        let data = &self.base;
        let e = parametric_derivatives(&data.curve, x, PN_DEFAULT, &data.globals);
        let p3 = third_derivative(&data.curve, x, &data.globals);
        let (p1, p2) = (e.first, e.second);
        let l = p1.length();
        let c = p1.cross(p2);
        let lg = data.globals.accuracy;
        if c.abs() > lg * lg {
            let m = l * l * l;
            *r = data.target - m / c;
            let a = c * 3.0 * l * p1.dot(p2);
            *d = (a - m * p1.cross(p3)) / (c * c);
        } else {
            *r = data.target;
            *d = 1.0;
        }
        true
    }

    /// `DCM2_radius_point_data::NR1_solved(r)` (0x7848a0): Lg (g2 +88) ≥ |r|.
    fn solved(&self, r: f64) -> bool {
        self.base.globals.accuracy >= r.abs()
    }

    /// `DCM2_radius_point_data::NR1_solved_low(r)` (0x7848c0): L (manager +88) ≥ |r|.
    fn solved_low(&self, r: f64) -> bool {
        self.base.globals.linear >= r.abs()
    }

    fn max_step(&self) -> Option<f64> {
        self.base.max_step()
    }

    fn limits(&self) -> Nr1Limits {
        self.base.limits()
    }

    fn geometry(&self) -> Option<Nr1Geometry> {
        self.base.geometry()
    }

    /// Slot 10 of the data (`NR1_improve_solution`, 0x7848e0) gives 0, as for [`CurvPointData`].
    fn improve_solution(&mut self, solver: &mut Newton1d) {
        let _ = solver;
    }
}

/// The data of the curvature derivative solve: `DCM2_cur_der_point_data` (vtable 0xd97700), with the same fields and
/// base slots as [`CurvPointData`]. The target is a derivative of the curvature by the arc length.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct CurDerPointData<'a> {
    /// The direction data with the same curve and globals: the base slots
    base: DirPointData<'a>,
}

impl<'a> CurDerPointData<'a> {
    /// The data of the curve `curve` with the target `target`. O(1).
    #[must_use]
    pub const fn new(curve: &BondGeometry<'a>, target: f64, globals: &BondGlobals) -> Self {
        Self {
            base: DirPointData {
                curve: *curve,
                target,
                globals: *globals,
            },
        }
    }
}

impl Nr1Interface for CurDerPointData<'_> {
    /// `DCM2_cur_der_point_data::get_data(r, d, curve)` (0x7757f0) at x. O(p²) in the degree of a spline.
    ///
    /// `curvature_derivatives(&k′, &k″, x, true, DCM_PN_DEFAULT)` ([`curvature_derivatives`]): with a success, r =
    /// target − k′ and d = −k″. Else r = target and d = 1.0. The result is `true`.
    fn data(&mut self, r: &mut f64, d: &mut f64, x: f64) -> bool {
        let data = &self.base;
        let (ok, k1, k2) = curvature_derivatives(&data.curve, x, PN_DEFAULT, &data.globals, true);
        if ok {
            *r = data.target - k1;
            *d = -k2;
        } else {
            *r = data.target;
            *d = 1.0;
        }
        true
    }

    /// `DCM2_cur_der_point_data::NR1_solved(r)` (0x7848f0): A/((L/A)·(L/A)) ≥ |r|, with L and A the linear and the
    /// angular resolutions.
    fn solved(&self, r: f64) -> bool {
        let g = &self.base.globals;
        let ratio = g.linear / g.angular;
        g.angular / (ratio * ratio) >= r.abs()
    }

    /// `DCM2_cur_der_point_data::NR1_solved_low(r)` (0x784920): L/((Lg/E)·(Lg/E)·(Lg/E)) ≥ |r|, with Lg the linear
    /// accuracy and E = 10ε.
    fn solved_low(&self, r: f64) -> bool {
        let g = &self.base.globals;
        let ratio = g.accuracy / g.epsilon;
        g.linear / (ratio * ratio * ratio) >= r.abs()
    }

    fn max_step(&self) -> Option<f64> {
        self.base.max_step()
    }

    fn limits(&self) -> Nr1Limits {
        self.base.limits()
    }

    fn geometry(&self) -> Option<Nr1Geometry> {
        self.base.geometry()
    }

    /// Slot 10 of the data (`NR1_improve_solution`, 0x784960) gives 0, as for [`CurvPointData`].
    fn improve_solution(&mut self, solver: &mut Newton1d) {
        let _ = solver;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::construct::bond::tests::globals;
    use crate::model::geometry::GeometryValue;

    /// An ellipse with the centre (1, 0.5), the direction (0.6, 0.8), and the radii 3 and 1.5.
    fn ellipse() -> BondGeometry<'static> {
        BondGeometry::new(
            GeometryKind::ELLIPSE,
            GeometryValue::Ellipse {
                centre: Vec2::new(1.0, 0.5),
                direction: Vec2::new(0.6, 0.8),
                major_radius: 3.0,
                minor_radius: 1.5,
            },
        )
    }

    #[test]
    fn the_estimated_third_derivative_of_an_ellipse_is_near_the_exact_one() {
        let g = globals();
        let e = ellipse();
        let t = 0.7;
        let exact = e.ellipse_evaluator(&g.view, t, true).third;
        // h = 100·a is approximately 1.4e-12 for the parametric accuracy a of an ellipse, thus the difference of the
        // second derivatives has a rounding error of approximately 1e-4.
        let estimate = estimate_third_derivative(&e, t, &g);
        assert!((estimate - exact).length() < 1.0e-3, "{estimate:?} {exact:?}");
    }

    #[test]
    fn the_curvature_relax_finds_the_parameter_of_a_curvature() {
        let g = globals();
        let e = ellipse();
        // The curvature of the ellipse is between b/a² (1/6) and a/b² (4/3): the solve from t = 0.2 finds a point with
        // the curvature 1.
        let mut start = HelpParameter::new(false);
        start.new_parameter(0.2, ParametricLimits::ELLIPSE, g.epsilon);
        let (ok, t) = relax_derivative_parameter(RelaxKind::Curvature, 1.0, &start, PN_DEFAULT, &e, &g);
        let p = e.ellipse_evaluator(&g.view, t, true);
        let k = p.first.cross(p.second) / (p.first.length() * p.first.length() * p.first.length());
        assert!(ok && (k - 1.0).abs() < 1.0e-6, "{ok} {t} {k}");
    }
}
