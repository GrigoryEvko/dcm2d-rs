//! The parameter of a parametric curve at which the tangent has a given direction: `DCM2_parametric_direction_point`
//! (0x77e6d0 and 0x77e400) with the interface `DCM2_dir_point_data` (vtable 0xd97580, a `DCM2_parasolve_NR1D`) of the
//! 1-D Newton solve. The relax of the help parameters of the EQUAL_DIRECTION (19) constraints and of their internal
//! d nodes of the type 49 (`DERIV1_DIR`) uses it.

use d3u::geom::Vec2;

use super::bond::BondGlobals;
use super::geometry::BondGeometry;
use super::spline_root::{NrSolveInfo, failed_relax_parameter, improve_curve_solution, parametric_derivatives};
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
/// (`new_parameter`, slot 8). A failure gives `false` and the parameter of [`failed_relax_parameter`] in the apply
/// state (g2 globals +0): the start t, or the limit of the statuses 7 and 8.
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
    let (ok, t, info) = solve_direction_point(target, t0, curve, globals);
    if ok {
        (true, snapped(t))
    } else {
        (false, failed_relax_parameter(state.0, info, t0))
    }
}

/// The angle of the direction of a line or of the tangent of a curve for the tests of the equal directions:
/// `D3U_vec2::argument` of `v`, with `v` negated (`operator*=(−1.0)`) if `aligned` is `false`. O(1).
#[must_use]
pub fn direction_angle(v: Vec2, aligned: bool) -> f64 {
    if aligned { v.argument() } else { (v * -1.0).argument() }
}
