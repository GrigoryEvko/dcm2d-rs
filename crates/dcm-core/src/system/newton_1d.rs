//! The 1-D Newton solve of a non-linear equation with one unknown variable: `DCM2_newtraph_1D` (constructor
//! 0x7475a0, vtable 0xd974d8) with the interface `DCM2_SI_newtraph_1D` (notes section 47.6).
//!
//! `DCM2_e_node::nl_required_value` (0x45b7d0) makes the solver with a `DCM2_solve_1_var` (vtable 0xd8f508) and calls
//! `run_solver` with the solving mode 0. The port has the path that `e2_comsol` and `e2_equation_g_node` take (measured
//! with `gdb`):
//!
//! 1. `nr_solve` evaluates the residual r and the derivative d at the start value x.
//! 2. `generate_step` evaluates the function again at x − ε₁₀ (ε₁₀ = 10ε, the relative resolution of the manager
//!    globals +104). If the two derivatives agree, the step is the Newton step −r/d.
//! 3. `reduce_residual` evaluates the function at x + step. If the residual decreases, x + step is the new x. Else it
//!    halves the step, a maximum of 19 times.
//! 4. The loop stops when |r| is less than the tolerance of `NR1_solved`, a maximum of 40 times.
//!
//! A step past a function bound, an ellipse limit, or a parametric limit goes to the bound (`DCM2_step_action::get_step`),
//! and a second step past the same bound ends the solve with the status 7 or 8. A zero derivative with no bound takes
//! a fake derivative (`fake_derivative`). A failed solve with a sign change goes to the bracketed solve
//! (`bracketed_solve`). The solving mode 2 stops with a named panic. The field
//! documentation gives the offset of each field in `DCM2_newtraph_1D`.
//!
//! `ellipse_projected_point` (0x4451b0) uses the same solver with a `DCM2_ell_proj_point_data` (vtable 0xd8f0a8). That
//! interface has a geometry (`geom`, slot 8) and its own limit handler (`NR1_bounds`, slot 1). Refer to [`Nr1Limits`]
//! and [`Nr1Geometry`] for the differences.

use super::solve_statuses::{Stat, Write, record};
use crate::model::kinds::GeometryKind;

/// The bound of the curve limits of `DCM2_ell_proj_point_data` (0x4429e0): the double `0x403F6A7A2955385E` (10π) at
/// 0xb90ce8 for the upper `DCM2_curve_limit`, and its negative at 0xb90cf0 for the lower one.
pub const ELLIPSE_BOUND: f64 = f64::from_bits(0x403F_6A7A_2955_385E);

/// The limit handler of the interface (slot 1, `NR1_bounds`).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Nr1Limits {
    /// No handler: `initialise` (0x7468e0) makes the default limit handler with the bounds ±1e10
    /// (`DCM2_limit_handler::BH_bracket_parameter`, 0x2b9b00)
    Default,
    /// `DCM2_ellipse_limits` (vtable 0xd8c938) of `DCM2_ell_proj_point_data` with the bounds ±10π. Its
    /// `BH_bracket_parameter` (0x2b9c80) puts x into (−ε₁₀, 2π] unless the byte +120 (`unmapped`) is set.
    Ellipse {
        /// The byte +120 of the handler (+192 of the data): the parameter is not mapped
        unmapped: bool,
    },
    /// The handler of a parametric curve with limits and no extension: `DCM2_parametric::bounds_handler` (slot 199,
    /// 0x76d300) gives the handler at +456 with the two limits of the curve as the bounds. `gdb` measured a
    /// `DCM2_para_limits` for a spline (`x2_comsol_spline`, step 151). The fields hold the bits of lo and hi, because the type derives `Eq`. Refer to
    /// [`crate::construct::spline_root`].
    Curve {
        /// The bits of the lower limit
        lo: u64,
        /// The bits of the upper limit
        hi: u64,
    },
    /// A `DCM2_limit_handler` (vtable 0xdbe340, the slots of the default handler) with two `DCM2_function_bound`
    /// (vtable 0xd8cad0) of the values `hi` (the first bound, slots 2 and 3) and `lo` (the second bound, slots 4 and
    /// 5): the handler +72 of `DCM2_pp_pel_data`. `BH_bracket_parameter` (0x2b9b00) is the one of [`Self::Default`].
    /// The fields hold the bits.
    Bounds {
        /// The bits of the value of the lower bound
        lo: u64,
        /// The bits of the value of the upper bound
        hi: u64,
    },
}

/// The geometry of the interface (slot 8, `geom`) for the steps of `DCM2_newtraph_1D` that read it.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Nr1Geometry {
    /// The type of the geometry (+24): the types 4 to 6 call `improve_solution` after a converged solve
    pub kind: GeometryKind,
    /// `parametric_accuracy` (slot 187, 0x76d350): the offset of the probe of `generate_step`
    pub accuracy: f64,
}

impl Nr1Geometry {
    /// `snapped_parameter(t)` (slot 227, 0x307ba0) of the geometry: `DCM2_discontinuity_map::snapped_parameter`
    /// (0x3c1210). An ellipse has no limits and no discontinuity, thus the result is `t`. The discontinuity map of a
    /// spline holds no discontinuity (its `refresh`, 0x3c07b0, writes the count 0 for the type 5), thus the result is
    /// also `t` (measured in `b3_comsol_spline` and `b3_spline_point`). A conic has no external discontinuity
    /// (`DCM2_conic::parametric_n_discons`, 0x307ae0, gives 0), thus `construct_internal_discontinuities` (0x3c05b0)
    /// clears the byte +48 of the map, and the result is `t`. O(1).
    ///
    /// The map of a parametric curve of the application with a gap stops by name at each evaluation of the curve
    /// (`DiscontinuityMap::snapped_parameter`), thus a solve that reaches this function has a map with no gap, and
    /// the result is `t`.
    ///
    /// # Panics
    ///
    /// For a geometry that is not an ellipse, a parametric curve, a spline, or a conic (the discontinuity maps of the
    /// curves, task B.3).
    pub(crate) fn snapped_parameter(&self, t: f64) -> f64 {
        assert!(
            matches!(
                self.kind,
                GeometryKind::ELLIPSE | GeometryKind::PARAMETRIC | GeometryKind::SPLINE | GeometryKind::CONIC
            ),
            "snapped_parameter (0x307ba0) of the geometry type {} comes with task B.3",
            self.kind.0
        );
        t
    }

    /// `in_parameter_discontinuity(t, null, null, null)` (slot 228) of the geometry: `DCM2_parametric` (0x307b90)
    /// asks its discontinuity map (+448), and `DCM2_discontinuity_map::in_parameter_discontinuity` (0x3c1100) gives
    /// `false` when the byte +48 of the map is clear. Only `construct_internal_discontinuities` (0x3c05b0) sets that
    /// byte, and `refresh` (0x3c07b0) does not call it for an ellipse or a spline. Thus the result is `false`. O(1).
    ///
    /// # Panics
    ///
    /// For a geometry that is not an ellipse, a spline, or a conic (the discontinuity maps of the curves, task B.3). The
    /// map of a conic has the byte +48 clear (refer to [`Self::snapped_parameter`]).
    fn in_parameter_discontinuity(&self, t: f64) -> bool {
        let _ = t;
        assert!(
            matches!(
                self.kind,
                GeometryKind::ELLIPSE | GeometryKind::PARAMETRIC | GeometryKind::SPLINE | GeometryKind::CONIC
            ),
            "in_parameter_discontinuity (slot 228, 0x307b90) of the geometry type {} comes with task B.3",
            self.kind.0
        );
        false
    }
}

/// The result of [`bracket_limits`]: the success, the parameter, and the values of the two bounds.
#[derive(Clone, Copy, PartialEq, Debug)]
pub(crate) struct Bracketed {
    /// The result of `BH_bracket_parameter`
    pub ok: bool,
    /// The parameter after the bracket
    pub x: f64,
    /// The value of the lower bound
    pub lower: f64,
    /// The value of the upper bound
    pub upper: f64,
}

/// `BH_bracket_parameter` (slot 7) of a limit handler that is not [`Nr1Limits::Curve`]: the bounds of the handler,
/// and the parameter `x` in the bounds. `lower` and `upper` are the values of the bounds of [`Nr1Limits::Default`].
/// O(1), and O(k) in the periods of an ellipse parameter.
///
/// - [`Nr1Limits::Ellipse`] (`DCM2_ellipse_limits::BH_bracket_parameter`, 0x2b9c80) sets the bounds ±10π and gives
///   `true`. Unless the parameter is unmapped, an x more than 2π decreases by 2π until it is not more than 2π, then an
///   x less than −ε₁₀ increases by 2π until it is not less (a NaN does not change).
/// - The other handlers (`DCM2_limit_handler::BH_bracket_parameter`, 0x2b9b00, with the accuracy
///   `BH_parameter_accuracy(relative)`, which gives its argument): an x more than the upper value plus the accuracy
///   becomes the upper value, and an x less than the lower value minus the accuracy becomes the lower value. Both
///   give `false`. The two compares are `comisd` with `jbe` (0x2b9b4b and 0x2b9b8a), thus a NaN x is in the bounds.
///
/// # Panics
///
/// For [`Nr1Limits::Curve`], which has its own function ([`crate::construct::spline_root::bracket_parameter`]).
pub(crate) fn bracket_limits(limits: Nr1Limits, x: f64, lower: f64, upper: f64, relative: f64) -> Bracketed {
    let (lower, upper) = match limits {
        Nr1Limits::Curve { .. } => {
            panic!("bracket_limits of the limits of a curve: use spline_root::bracket_parameter")
        }
        Nr1Limits::Ellipse { unmapped } => {
            let mut v = x;
            if !unmapped {
                if v > TAU {
                    v -= TAU;
                    while v > TAU {
                        v -= TAU;
                    }
                }
                while -relative > v {
                    v += TAU;
                }
            }
            return Bracketed {
                ok: true,
                x: v,
                lower: -ELLIPSE_BOUND,
                upper: ELLIPSE_BOUND,
            };
        }
        Nr1Limits::Bounds { lo, hi } => (f64::from_bits(lo), f64::from_bits(hi)),
        Nr1Limits::Default => (lower, upper),
    };
    let (ok, x) = if !crate::branch::jbe(x, upper + relative) {
        (false, upper)
    } else if !crate::branch::jbe(lower - relative, x) {
        (false, lower)
    } else {
        (true, x)
    };
    Bracketed { ok, x, lower, upper }
}

/// The bound of the default limit handler (`DCM2_newtraph_1D::initialise`, 0x7468e0): the value 1e10 of the upper
/// `DCM2_function_bound` (`0x4202A05F20000000`) and −1e10 of the lower one.
pub const BOUND: f64 = 1.0e10;
/// The maximum number of iterations of `nr_solve` (the start value of its limit).
const ITERATIONS: i32 = 40;
/// The number of the halvings of the step in `reduce_residual`.
const HALVINGS: i32 = 19;
/// The maximum step of an angle variable: `DCM2_solve_1_var::NR1_max_step` (0x4588b0) reads the double
/// `0x3FF921FB54442D18` (π/2) at 0xb879b0.
pub const ANGLE_MAX_STEP: f64 = core::f64::consts::FRAC_PI_2;

/// The status (+64) of a converged solve.
const SOLVED: i32 = 2;
/// The status (+64) during the iterations.
const ITERATING: i32 = 6;

/// The interface `DCM2_SI_newtraph_1D` of the solver: the slots of `DCM2_solve_1_var` (vtable 0xd8f508) that the
/// path of the port calls. The other slots of the vtable are the base functions, which the solver does not call.
pub trait Nr1Interface {
    /// Slot 0, `DCM2_solve_1_var::NR1_data(r, d, x)` (0x458660): set the variable to `x`, then write the residual into
    /// `r` and the derivative into `d`. The result is `false` if the residual or the derivative fails. A failed
    /// residual writes 1.0 into `r` and does not write `d`.
    fn data(&mut self, r: &mut f64, d: &mut f64, x: f64) -> bool;

    /// Slot 16, `DCM2_solve_1_var::NR1_solved(r)` (0x45bed0): `true` if |r| is less than the tolerance (+32).
    fn solved(&self, r: f64) -> bool;

    /// Slot 24, `DCM2_solve_1_var::NR1_solved_low(r)` (0x45bef0): `true` if |r| is less than the low tolerance (+40).
    fn solved_low(&self, r: f64) -> bool;

    /// Slot 48, `DCM2_solve_1_var::NR1_max_step(&max)` (0x4588b0): the maximum step, or `None` for no maximum.
    fn max_step(&self) -> Option<f64>;

    /// Slot 1, `NR1_bounds`: the limit handler. The base function gives no handler.
    fn limits(&self) -> Nr1Limits {
        Nr1Limits::Default
    }

    /// Slot 8, `geom`: the geometry. `DCM2_solve_1_var::geom` (0x45bf10) gives null.
    fn geometry(&self) -> Option<Nr1Geometry> {
        None
    }

    /// Slot 7, `NR1_zero_deriv_tolerance(&tol)`: the tolerance of the zero derivative of `generate_step`, or `None`
    /// for the base function `DCM2_SI_newtraph_1D::NR1_zero_deriv_tolerance` (0x2e13e0), which writes nothing. Then
    /// the tolerance stays |r|·ε₁₀.
    fn zero_deriv_tolerance(&self) -> Option<f64> {
        None
    }

    /// `DCM2_newtraph_1D::improve_solution()` (0x747980): `nr_solve` calls it after a converged solve of an
    /// interface with a geometry of the types 4 to 6. The function reads the derivatives of the geometry.
    ///
    /// # Panics
    ///
    /// The base gives a named panic: an interface with such a geometry must give the function (task B.3).
    fn improve_solution(&mut self, solver: &mut Newton1d) {
        let _ = solver;
        panic!("DCM2_newtraph_1D::improve_solution (0x747980) comes with task B.3")
    }
}

/// The state of one 1-D Newton solve: the fields of `DCM2_newtraph_1D` that the path of the port reads.
///
/// The constructor (0x7475a0) writes the factor of `fake_derivative` (+184 and +192, the double 0.001 at 0xba1630)
/// and its growth (+200, the double 10.0 at 0xba1640).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Newton1d {
    /// The failure kind (+56): the solve writes 0
    pub failure: i32,
    /// The status (+64): 1 at the start, 6 during the iterations, 2 for a converged solve, 17 for a failed first
    /// evaluation, and 3, 4, or 15 for a solve that did not converge
    pub status: i32,
    /// The result (+104): the last x of the solve
    pub result: f64,
    /// The solving mode (+120): 0, 1, or 2
    pub mode: i32,
    /// The step (+144)
    pub step: f64,
    /// The variable value x (+152)
    pub x: f64,
    /// The residual at x (+160)
    pub residual: f64,
    /// The derivative at x (+168)
    pub derivative: f64,
    /// The zero derivative flag (+176) of `generate_step`
    pub zero_derivative: bool,
    /// The two start values of the brackets (+208, +216) of `find_brackets_around_solution`
    pub bracket_start: [f64; 2],
    /// The two bracket flags (+224, +225) of `find_brackets_around_solution`
    pub bracket_found: [bool; 2],
    /// The flags (+226, +227) of a point with a negative residual and of a point with a positive residual
    pub sign_found: [bool; 2],
    /// The point (x, r) with the negative residual nearest to 0 (+232, +240)
    pub negative: (f64, f64),
    /// The point (x, r) with the positive residual nearest to 0 (+248, +256)
    pub positive: (f64, f64),
    /// The value of the lower bound (+8, a `DCM2_function_bound` with the value −1e10)
    pub lower: f64,
    /// The value of the upper bound (+16, a `DCM2_function_bound` with the value 1e10)
    pub upper: f64,
    /// The active bound (+24): `Some(false)` for the lower bound (+8), `Some(true)` for the upper bound (+16), and
    /// `None` with no active bound. A step to a bound (`DCM2_step_action::get_step`) writes it, and `update_bounds`
    /// clears it.
    pub active: Option<bool>,
    /// The state (the dword +8 of the bound object) of the lower and of the upper bound: 0 after `BH_initialise`
    /// (0x2b99e0), 2 after a step to the bound, and 1 after a second step past the bound
    pub bound_states: [i32; 2],
    /// The limit handler of the solve (slot 1 of the interface), which selects the bound classes
    pub handler: Nr1Limits,
    /// The factor (+184) of `fake_derivative`: each fake derivative multiplies it by the growth (+200), and each
    /// other step of `generate_step` sets it to its start value (+192)
    pub step_factor: f64,
    /// The start value (+192) of the factor
    pub step_factor_reset: f64,
    /// The growth (+200) of the factor
    pub step_factor_growth: f64,
}

/// The start value 0.001 of the factor of `fake_derivative` (+184 and +192): the double `0x3F50624DD2F1A9FC` at
/// 0xba1630
const STEP_FACTOR: f64 = 0.001;
/// The growth 10.0 of the factor of `fake_derivative` (+200): the double at 0xba1640
const STEP_FACTOR_GROWTH: f64 = 10.0;

/// The value 2π of `DCM2_bound_update::handle_elim` (0x744520): the double `0x401921FB54442D18`.
const TAU: f64 = core::f64::consts::TAU;

/// The offset h of `estimate_zero_gradient` (0x747280) and the minimum step of `determine_initial_step_size`
/// (0x7489d0): the double `0x3F1A36E2EB1C432D` (1e-4) at 0xb91470. Its negative is the double at 0xba1608.
const ZERO_GRADIENT_STEP: f64 = 1.0e-4;

/// The maximum number of the steps of `step_over_turning_pt` (0x748ad0): `cmp ebx, 32h` at 0x748cae.
const STEPS_OVER_TURNING_POINT: i32 = 50;

/// The fields +56 thru +136 of `DCM2_newtraph_1D` that `run_solver` (0x74a730) copies and writes back in its solving
/// mode 1: the fields of the port in that range.
#[derive(Clone, Copy, PartialEq, Debug)]
struct SavedState {
    /// The failure kind (+56)
    failure: i32,
    /// The status (+64)
    status: i32,
    /// The result (+104)
    result: f64,
    /// The solving mode (+120)
    mode: i32,
}

impl SavedState {
    /// The copy of the fields of the solver. O(1).
    const fn of(solver: &Newton1d) -> Self {
        Self {
            failure: solver.failure,
            status: solver.status,
            result: solver.result,
            mode: solver.mode,
        }
    }

    /// Write the fields back into the solver. O(1).
    const fn restore(self, solver: &mut Newton1d) {
        solver.failure = self.failure;
        solver.status = self.status;
        solver.result = self.result;
        solver.mode = self.mode;
    }
}

impl Default for Newton1d {
    /// The constructor `DCM2_newtraph_1D(SI)` (0x7475a0) and the bounds of the default limit handler.
    fn default() -> Self {
        Self {
            failure: 0,
            status: 1,
            result: 0.0,
            mode: 0,
            step: 0.0,
            x: 0.0,
            residual: 0.0,
            derivative: 0.0,
            zero_derivative: false,
            bracket_start: [0.0; 2],
            bracket_found: [false; 2],
            sign_found: [false; 2],
            negative: (0.0, 0.0),
            positive: (0.0, 0.0),
            lower: -BOUND,
            upper: BOUND,
            active: None,
            bound_states: [0; 2],
            handler: Nr1Limits::Default,
            step_factor: STEP_FACTOR,
            step_factor_reset: STEP_FACTOR,
            step_factor_growth: STEP_FACTOR_GROWTH,
        }
    }
}

impl Newton1d {
    /// `DCM2_newtraph_1D::run_solver(&out, x, a3, mg, g2, mode)` (0x74a730) with the solving modes 0 and 1. The result
    /// is the success and the value. O(k) in the iterations: a maximum of 40 for each of three solves, and 50 for each
    /// of three walks past a turning point.
    ///
    /// The solving mode (+120) is 2 if `a3` (option 10120) is set, else `mode`. The start pass (slot 11) and
    /// `use_solution` (slot 12) of the interfaces of the port are the base functions, which do nothing. Then
    /// `nr_solve`. A failed solve with the two sign brackets (+226 and +227) calls `bracketed_solve` (0x74a700,
    /// the private `bracketed_solve` of the port), and its result is the result of the solve.
    ///
    /// - The mode 0 goes to `LABEL_24` with the result of the solve: the value is the output of `nr_solve`.
    /// - The mode 1 with a solve that succeeds goes to `LABEL_24` in the same way (`cmp ebx, 1` at 0x74a7da, then the
    ///   AND with the result at 0x74a7e4). A failed solve goes to `LABEL_11`, the search for a solution past a
    ///   turning point (`turning_point_tail`, below).
    /// - The mode 2 always goes to `LABEL_11`.
    ///
    /// # Panics
    ///
    /// For the mode 2 (`find_nearest_to`, 0x7477e0, task B.2), and in the walk past a turning point, for the limits of
    /// an ellipse and a failed `determine_initial_step_size` (0x7489d0).
    pub fn run_solver(
        &mut self,
        si: &mut impl Nr1Interface,
        x: f64,
        a3: bool,
        mode: i32,
        angular: f64,
        relative: f64,
    ) -> (bool, Option<f64>) {
        let mode = if a3 { 2 } else { mode };
        self.mode = mode;
        assert!(
            matches!(mode, 0 | 1),
            "DCM2_newtraph_1D::step_over_turning_pt (0x748ad0) of the solving mode {mode} of run_solver (0x74a730) \
             comes with task B.2 (the bracketed 1-D solve)"
        );
        let (mut ok, mut value) = self.nr_solve(si, x, angular, relative);
        if !ok && self.sign_found[0] && self.sign_found[1] {
            // `bracketed_solve` writes the output (`v66`) only through its `nr_solve`.
            let (bracketed, output) = self.bracketed_solve(si, angular, relative);
            ok = bracketed;
            value = output.or(value);
        }
        if ok || mode == 0 {
            return (ok, value);
        }
        self.turning_point_tail(si, x, value, angular, relative)
    }

    /// `LABEL_11` of `run_solver` (0x74a730) for the solving mode 1 after a failed solve from `x`, whose output is
    /// `value`. The result is the success and the value. O(k) in the steps, a maximum of 150 steps and two solves.
    ///
    /// The `starting_pass` (slot 11) and `use_solution` (slot 12) of the interfaces of the port are the base
    /// functions, which do nothing. The fields +56 thru +136 of the solver (the failure kind, the status, the result,
    /// and the solving mode of the port: [`SavedState`]) go back to an earlier state where the original copies them
    /// back.
    ///
    /// 1. [`Self::step_over_turning_pt`] from `x` with `turn`. The result 2 gives its parameter as the solution. The
    ///    result 1 gives a new `nr_solve` from its parameter, and a success of that solve is the solution. Each
    ///    solution gives `true`.
    /// 2. Else the saved fields of the state after step 1 come back (`LABEL_18`). `step_over_turning_pt` from `x`
    ///    without `turn`, then from its parameter with `turn`. If the two do not give 0, `nr_solve` from the
    ///    parameter of the second. A success is the solution.
    /// 3. Else the result is `false` with `value`, and the fields of the state before the last solve come back
    ///    (`LABEL_22`).
    ///
    /// `gdb` measured this path in the `DCM2_pp_lpa_data` solve of the CAD session 2794 (an ellipse with the default
    /// limits ±1e10): the step 1 gives the parameter 0.5103576059822972 (0x3fe054d9795eaea8) and a failed solve, the
    /// step 2 gives 4.339635141501947 (0x40115bc950854af4) and then 8.089382550890242 (0x40202dc38cb9d034), and its
    /// solve also fails. The result is `false` with the start value. The port gives the same parameters of each call
    /// of `NR1_data`, and the same bits.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::step_over_turning_pt`] and of [`Self::nr_solve`].
    fn turning_point_tail(
        &mut self,
        si: &mut impl Nr1Interface,
        x: f64,
        value: Option<f64>,
        angular: f64,
        relative: f64,
    ) -> (bool, Option<f64>) {
        let (kind, at) = self.step_over_turning_pt(si, x, true, relative);
        let saved = SavedState::of(self);
        if kind != 0 {
            let (ok, solution) = if kind == 2 {
                (true, Some(at))
            } else {
                self.nr_solve(si, at, angular, relative)
            };
            if ok {
                return (true, solution);
            }
        }
        saved.restore(self);
        let (kind, at) = self.step_over_turning_pt(si, x, false, relative);
        if kind == 0 {
            return (false, value);
        }
        let (kind, at) = self.step_over_turning_pt(si, at, true, relative);
        if kind == 0 {
            return (false, value);
        }
        let saved = SavedState::of(self);
        let (ok, solution) = self.nr_solve(si, at, angular, relative);
        if ok {
            return (true, solution);
        }
        saved.restore(self);
        (false, value)
    }

    /// `DCM2_newtraph_1D::bracketed_solve(&out, mg, g2)` (0x74a700, with the body 0x74a4e0) after a failed
    /// `nr_solve` with the two sign points (+226 and +227). The result is the success and the value that its
    /// `nr_solve` wrote into `out`. O(k): a maximum of 21 evaluations, then one `nr_solve`.
    ///
    /// The bracket is a = x of the negative point (+232) and b = x of the positive point (+248). The two ends do not
    /// change in the loop. x starts at (a + b)·0.5. A failed call of the function (`NR1_data`) gives `false`, and
    /// `out` does not change. Each step, with (r, d) the values at x and e the step of two steps before (b − a at the
    /// start):
    ///
    /// 1. If `((x − b)·d − r)·((x − a)·d − r) > 0`, or `|r + r| > |e·d|` (`comisd` with `ja`, thus a NaN does not
    ///    take this path), the step is (b − a)·0.5 and x = a + (b − a)·0.5.
    /// 2. Else the step is r/d and x = x − r/d.
    ///
    /// Then the function at x. A residual that `NR1_solved` accepts, and the 20th evaluation of the loop, give
    /// `nr_solve` from x.
    fn bracketed_solve(&mut self, si: &mut impl Nr1Interface, angular: f64, relative: f64) -> (bool, Option<f64>) {
        let (a, b) = (self.negative.0, self.positive.0);
        let range = b - a;
        let mut x = (a + b) * 0.5;
        let (mut r, mut d) = (0.0, 0.0);
        if !si.data(&mut r, &mut d, x) {
            return (false, None);
        }
        // `rbp` and `xmm5` of the loop: the step of the last iteration, and the step before it.
        let (mut last, mut before) = (range, range);
        for count in (1..=20).rev() {
            let bisect = ((x - b) * d - r) * ((x - a) * d - r) > 0.0 || (r + r).abs() > (before * d).abs();
            let step = if bisect {
                let half = 0.5 * range;
                x = a + half;
                half
            } else {
                let newton = r / d;
                x -= newton;
                newton
            };
            if !si.data(&mut r, &mut d, x) {
                return (false, None);
            }
            if si.solved(r) || count == 1 {
                break;
            }
            before = last;
            last = step;
        }
        self.nr_solve(si, x, angular, relative)
    }

    /// `BH_parameter_accuracy(relative)` (slot 11) of the limit handler: the parametric accuracy of the curve (slot
    /// 187) for `DCM2_para_limits` (0x2b9c60), else `relative` (`DCM2_limit_handler` and `DCM2_ellipse_limits`,
    /// 0x2b9be0). O(1).
    ///
    /// # Panics
    ///
    /// For the limits of a curve on an interface with no geometry (slot 8).
    fn parameter_accuracy(&self, si: &impl Nr1Interface, relative: f64) -> f64 {
        match self.handler {
            Nr1Limits::Curve { .. } => {
                si.geometry()
                    .expect("an interface with the limits of a curve has the curve (slot 8)")
                    .accuracy
            }
            Nr1Limits::Default | Nr1Limits::Ellipse { .. } | Nr1Limits::Bounds { .. } => relative,
        }
    }

    /// `DCM2_limit_handler::BH_bracket_parameter(&upper, &lower, &x, mg, flag)` (0x2b9b00, slot 7) on the value `x`
    /// with the accuracy a of slot 11: an x more than the upper value plus a becomes the upper value, and an x less
    /// than the lower value minus a becomes the lower value. Each of the two gives `false`. O(1).
    ///
    /// The two compares are `comisd` with `jbe` and `ja`, as in [`Self::initialise`], thus a NaN x is in the bounds.
    /// Slot 7 of `DCM2_function_limits` (vtable 0xdbe340, read with `gdb`) and of `DCM2_para_limits` (vtable
    /// 0xd8c8b0) is this base function.
    ///
    /// # Panics
    ///
    /// For the limits of an ellipse: slot 7 of `DCM2_ellipse_limits` is 0x2b9c80, and no `step_over_turning_pt` of
    /// such a handler is measured.
    fn bracket_value(&self, x: &mut f64, accuracy: f64) -> bool {
        assert!(
            !matches!(self.handler, Nr1Limits::Ellipse { .. }),
            "step_over_turning_pt (0x748ad0) with the limits of an ellipse (BH_bracket_parameter, 0x2b9c80) is not in \
             the port"
        );
        if !crate::branch::jbe(*x, self.upper + accuracy) {
            *x = self.upper;
            return false;
        }
        if self.lower - accuracy > *x {
            *x = self.lower;
            return false;
        }
        true
    }

    /// `DCM2_newtraph_1D::estimate_zero_gradient(x, &out, mg)` (0x747280): the parameter offset from x to the point
    /// where the derivative is 0, from a parabola through two values. The result is `None` if a call of the function
    /// fails, if x is at the two bounds, or if the parabola is flat. O(1): two evaluations.
    ///
    /// The function gives (r₀, d₀) at x. Then [`Self::bracket_value`] of a copy x′ of x (with the flag 0). The
    /// handler gives the bounds (`BH_limits`, slot 6, if the bracket fails: the same two values). With h = 1e-4: if
    /// the upper value is more than x′ + h, the probe is x′ + h. Else if x′ − h is not more than the lower value
    /// (`comisd` with `jbe`), the result is `None`. Else the probe is x′ − h, and h becomes −1e-4 (the double at
    /// 0xba1608). The probe gives r₁. Then c = (2·((r₁ − r₀) − d₀·h))/(h·h). If |c| is not more than `relative`, the
    /// result is `None`. Else d₀/(c + c).
    fn estimate_zero_gradient(&self, si: &mut impl Nr1Interface, x: f64, relative: f64) -> Option<f64> {
        let (mut r0, mut d0) = (0.0, 0.0);
        if !si.data(&mut r0, &mut d0, x) {
            return None;
        }
        let mut at = x;
        let accuracy = self.parameter_accuracy(si, relative);
        let _ = self.bracket_value(&mut at, accuracy);
        let mut h = ZERO_GRADIENT_STEP;
        let probe = if self.upper > at + h {
            at + h
        } else {
            let below = at - h;
            if crate::branch::jbe(below, self.lower) {
                return None;
            }
            h = -ZERO_GRADIENT_STEP;
            below
        };
        let (mut r1, mut d1) = (0.0, 0.0);
        if !si.data(&mut r1, &mut d1, probe) {
            return None;
        }
        let c = (((r1 - r0) - d0 * h) + ((r1 - r0) - d0 * h)) / (h * h);
        if crate::branch::jbe(c.abs(), relative) {
            return None;
        }
        Some(d0 / (c + c))
    }

    /// `DCM2_newtraph_1D::determine_initial_step_size(x, accuracy, &step, estimate_zero_gradient, mg)` (0x7489d0):
    /// the first step of [`Self::step_over_turning_pt`]. The result is `None` if the function fails at x. O(1): a
    /// maximum of three evaluations.
    ///
    /// With a result g of [`Self::estimate_zero_gradient`], v = |0.1·g|. Else the function at x gives (r, d): v =
    /// |(0.01·r)/d| if |d| is more than `relative`, else 1e-4. The step is 1e-4 if `accuracy` is more than v, else v.
    fn determine_initial_step_size(
        &self,
        si: &mut impl Nr1Interface,
        x: f64,
        accuracy: f64,
        relative: f64,
    ) -> Option<f64> {
        let v = if let Some(g) = self.estimate_zero_gradient(si, x, relative) {
            (0.1 * g).abs()
        } else {
            let (mut r, mut d) = (0.0, 0.0);
            if !si.data(&mut r, &mut d, x) {
                return None;
            }
            if d.abs() > relative {
                ((0.01 * r) / d).abs()
            } else {
                ZERO_GRADIENT_STEP
            }
        };
        Some(if accuracy > v { ZERO_GRADIENT_STEP } else { v })
    }

    /// `DCM2_newtraph_1D::step_over_turning_pt(&out, x, mg, turn)` (0x748ad0): a walk from x to the point past a
    /// turning point of the residual, where a new solve can start. The result is the kind (0 for no point, 1 for a
    /// point, and 2 for a discontinuity) and the point (`out`, x for the kind 0). O(k) in the steps, a maximum of 50.
    ///
    /// 1. x′ is x after [`Self::bracket_value`] (the kind 0 if it fails). The function at x′ gives (r, d), and
    ///    [`Self::determine_initial_step_size`] gives the step s (a failure leaves the stack value of the original, thus
    ///    a named stop). With `turn`, s goes against the descent of |r| (a negative r·d makes s negative), else with
    ///    it (a positive r·d makes s negative). An r·d of 0 (or a NaN) keeps s positive.
    /// 2. If |d| is less than `relative`, the sign of s points away from a bound that is nearer than the accuracy a:
    ///    positive at the lower bound, else negative at the upper bound. The bounds of the port have no discontinuity
    ///    (slot 8 is the base `DCM2_bound::discontinuity`, 0x2c2020, which gives null).
    /// 3. The walk from t = x′: each step evaluates the function at t, which gives (r′, d′). With the prediction
    ///    p = (d·s) + r, the step becomes 1.5·s if 0.1 is more than |p − r′|/(|r′| + ε₁₀), else 0.5·s. Then (r, d) =
    ///    (r′, d′).
    /// 4. The point t is the result 1 if `turn` and −ε₁₀ > (d·r)·s, or without `turn` and (d·r)·s > ε₁₀, or if ε₁₀ is
    ///    more than the product of r and the r of the step before.
    /// 5. Else t becomes s + t. A t on the other side of x′ than the t before gives the kind 0, and so does the 50th
    ///    step. A t nearer to a bound than a also gives the kind 0: the bounds have no discontinuity, and
    ///    `BH_next_lower` and `BH_next_higher` (slots 10 and 9, 0x2b9bd0, of each handler of the port) give 0.
    ///
    /// The `gdb` census of the mode 1 in the CAD sessions 2794, 409, 1759, and 3491: `DCM2_pp_lpa_data` with the
    /// default limits ±1e10 (`DCM2_function_limits`, vtable 0xdbe340) of an ellipse. Refer to
    /// [`Self::turning_point_tail`].
    ///
    /// # Panics
    ///
    /// For the limits of an ellipse ([`Self::bracket_value`]), and for a failure of
    /// [`Self::determine_initial_step_size`].
    fn step_over_turning_pt(&self, si: &mut impl Nr1Interface, x: f64, turn: bool, relative: f64) -> (i32, f64) {
        let accuracy = self.parameter_accuracy(si, relative);
        let mut start = x;
        if !self.bracket_value(&mut start, accuracy) {
            return (0, x);
        }
        let (mut r, mut d) = (0.0, 0.0);
        if !si.data(&mut r, &mut d, start) {
            return (0, x);
        }
        let step = self.determine_initial_step_size(si, start, accuracy, relative).expect(
            "determine_initial_step_size (0x7489d0) of step_over_turning_pt (0x748ad0) fails: the original reads an \
             uninitialised step",
        );
        let rd = r * d;
        let negate = if 0.0 > rd { turn } else { rd > 0.0 && !turn };
        let signed = if negate { -step } else { step };
        let mut step = signed;
        if relative > d.abs() {
            if self.lower + accuracy > start {
                step = signed.abs();
            } else if start > self.upper - accuracy {
                step = -signed.abs();
            }
        }
        let mut before = r;
        let mut t = start;
        let mut last = t;
        for i in 0..STEPS_OVER_TURNING_POINT {
            if i != 0 {
                if 0.0 > (last - start) * (t - start) {
                    return (0, x);
                }
                if self.lower + accuracy > t || t > self.upper - accuracy {
                    return (0, x);
                }
            }
            let (mut r1, mut d1) = (0.0, 0.0);
            if !si.data(&mut r1, &mut d1, t) {
                return (0, x);
            }
            let predicted = d * step + r;
            r = r1;
            let ratio = (predicted - r1).abs() / (r1.abs() + relative);
            d = d1;
            step = if 0.1 > ratio { step * 1.5 } else { step * 0.5 };
            let v = (d * r) * step;
            let past = if turn { -relative > v } else { v > relative };
            if past || relative > before * r {
                return (1, t);
            }
            last = t;
            // The original adds in the sequence step + t: an addition gives the same bits in the two sequences.
            t += step;
            before = r;
        }
        (0, x)
    }

    /// `DCM2_newtraph_1D::nr_solve(&out, x, mg, g2)` (0x749de0). The result is the success and the value that the solve
    /// wrote into `out`. O(k) in the iterations, a maximum of 40.
    ///
    /// `DCM2_solve_1_var::geom` (0x45bf10) gives null, thus the steps of the geometry do not apply. The two counters of
    /// `DCM2_solve_statuses` (25 after the first residual, 24 after the loop) and the worst counter 2 go to the log of
    /// the thread (`solve_statuses::record`), because the solver has no system.
    ///
    /// `check_parameters` (0x7476b0) gives 0 for each limit handler of the port: the bound action of the check is not
    /// accepted (refer to the private `check_parameters` of the port). The limit
    /// statuses 7 and 8 (`DCM2_find_limit_parameter`) give `false` and the start value.
    ///
    /// # Panics
    ///
    /// For the panics of the steps (`generate_step`, `reduce_residual`, and `update_bounds`).
    pub fn nr_solve(&mut self, si: &mut impl Nr1Interface, x: f64, angular: f64, relative: f64) -> (bool, Option<f64>) {
        self.x = x;
        let geometry = si.geometry();
        if let Some(g) = geometry {
            self.x = g.snapped_parameter(self.x);
        }
        let limits = si.limits();
        if !self.initialise(limits, relative, geometry.map(|g| g.accuracy)) {
            (self.status, self.failure) = (0, 0);
            self.result = self.x;
            return (false, None);
        }
        self.check_parameters(relative, limits);
        self.status = 1;
        self.failure = 0;
        let start = self.x;
        let mut out = start;
        self.find_brackets_around_solution();
        self.sign_found = [false; 2];
        (self.negative, self.positive) = ((0.0, 0.0), (0.0, 0.0));
        let (mut r, mut d) = (self.residual, self.derivative);
        let ok = si.data(&mut r, &mut d, start);
        (self.residual, self.derivative) = (r, d);
        if !ok {
            (self.status, self.failure) = (17, 0);
            self.result = self.x;
            return (false, Some(out));
        }
        // The solve status 25 of the g2 globals of the caller gets 1 (refer to `solve_statuses::record`).
        record(Write::Increment(Stat::Nr1Calls, 1));
        let low_at_start = si.solved_low(self.residual);
        (self.status, self.failure) = (ITERATING, 0);
        let mut iteration = 0;
        let limit = ITERATIONS;
        loop {
            if si.solved(self.residual) {
                (self.status, self.failure) = (SOLVED, 0);
                break;
            }
            self.keep_sign_point();
            if !self.generate_step(si, iteration, angular, relative) {
                break;
            }
            // An active bound (+24) extends the limit to the iteration plus 40 if the count of the parametric
            // discontinuities (slot 73 of the geometry) plus 39 is not less than the limit. An ellipse
            // (`parametric_n_discons`, 0x449fd0, `xor eax, eax`) and a spline (a discontinuity map with the count 0)
            // give 0, and the limit stays 40.
            if !self.reduce_residual(si, relative) || !self.update_bounds(si, relative) {
                break;
            }
            iteration += 1;
            if limit <= iteration {
                break;
            }
        }
        // LABEL_51: the status 24 gets the iteration count, and the worst value 2 the same count.
        record(Write::Increment(Stat::Nr1TotLoops, iteration));
        record(Write::Worst(Stat::WorstNr1Steps, iteration));
        if matches!(self.status, SOLVED | 5) {
            // `improve_solution` runs only for the status 2 and a geometry of the types 4 to 6.
            if self.status == SOLVED && geometry.is_some_and(|g| (4..=6).contains(&g.kind.0)) {
                si.improve_solution(self);
            }
            out = self.x;
            self.result = self.x;
            return (true, Some(out));
        }
        let low = si.solved_low(self.residual);
        if low_at_start {
            self.status = 3;
            self.failure = 0;
            self.result = start;
            return (true, Some(start));
        }
        if low {
            out = self.x;
            (self.status, self.failure) = (4, 0);
            self.result = self.x;
            return (true, Some(out));
        }
        if matches!(self.status, 7 | 8) {
            // `DCM2_find_limit_parameter` (0x7459c0) with the bound of the status: `accept_action` of a function bound
            // and of an ellipse limit calls only the empty base functions (0x2c2080 and 0x2c20e0). Thus the result
            // +104 gets an uninitialised stack value (`rsp+0x28`), which the port does not write. A parametric limit
            // calls `handle_plim` (0x744360), which gives the value of the limit. `out` keeps the start value.
            if matches!(self.handler, Nr1Limits::Curve { .. }) {
                self.result = if self.status == 8 { self.upper } else { self.lower };
            }
            return (false, Some(out));
        }
        if limit == iteration {
            (self.status, self.failure) = (15, 0);
        }
        self.result = self.x;
        (false, Some(out))
    }

    /// `DCM2_newtraph_1D::initialise(mg)` (slot 0, 0x7468e0) with the default limit handler: `NR1_bounds` of the
    /// interface is the base function, which gives no bound handler. The result is `false` if x is not in the
    /// bounds. O(1).
    ///
    /// `DCM2_limit_handler::BH_bracket_parameter` (0x2b9b00) with the accuracy `BH_parameter_accuracy(relative)`, which
    /// gives its argument: an x more than the upper value plus the accuracy becomes the upper value, and an x less
    /// than the lower value minus the accuracy becomes the lower value. `BH_initialise` (0x2b99e0) gives `true`.
    ///
    /// The two compares are `comisd` with `jbe` (0x2b9b4b and 0x2b9b8a), thus a NaN x is in the bounds. The handler
    /// of [`Nr1Limits::Bounds`] is the same handler with the values of its two bounds.
    ///
    /// The limits of an ellipse (`DCM2_ellipse_limits::BH_bracket_parameter`, 0x2b9c80) set the bounds ±10π and give
    /// `true`. Unless the parameter is unmapped, an x more than 2π decreases by 2π until it is not more than 2π, then
    /// an x less than −ε₁₀ increases by 2π until it is not less (a NaN does not change).
    ///
    /// The limits of a curve (`DCM2_para_limits`) use the same base function with the parametric accuracy of the curve
    /// (`curve_accuracy`, slot 187 of the geometry of slot 8).
    fn initialise(&mut self, limits: Nr1Limits, relative: f64, curve_accuracy: Option<f64>) -> bool {
        self.handler = limits;
        let ok = self.bracket_parameter(limits, relative, curve_accuracy);
        if ok {
            // +24 becomes null, and `BH_initialise` (slot 5, 0x2b99e0, also of `DCM2_ellipse_limits`) writes 0 into
            // the state +8 of the two bounds.
            self.active = None;
            self.bound_states = [0; 2];
        }
        ok
    }

    /// `BH_bracket_parameter` (slot 7) of the limit handler of [`Self::initialise`]. O(1), and O(k) in the periods
    /// of an ellipse parameter.
    ///
    /// # Panics
    ///
    /// For the limits of a curve with no curve accuracy (an interface with no geometry in slot 8).
    fn bracket_parameter(&mut self, limits: Nr1Limits, relative: f64, curve_accuracy: Option<f64>) -> bool {
        if let Nr1Limits::Curve { lo, hi } = limits {
            let accuracy = curve_accuracy.expect("an interface with the limits of a curve has the curve (slot 8)");
            return crate::construct::spline_root::bracket_parameter(
                self,
                f64::from_bits(lo),
                f64::from_bits(hi),
                accuracy,
            );
        }
        let b = bracket_limits(limits, self.x, self.lower, self.upper, relative);
        (self.x, self.lower, self.upper) = (b.x, b.lower, b.upper);
        b.ok
    }

    /// `DCM2_newtraph_1D::check_parameters(x, &out, angular, relative)` (0x7476b0): nothing for each limit handler of
    /// the port. O(1).
    ///
    /// The accuracy a is `BH_parameter_accuracy(relative)` (slot 11 of the handler). An x below the lower value plus a
    /// gives `accept_action(&action, angular, relative)` (slot 9) of the lower bound, and an x above the upper value
    /// minus a the same call of the upper bound. The two compares are `comisd` with `jbe` (0x747711 and 0x74776c),
    /// thus a NaN x is in the bounds. Only an action whose byte +8 is set writes `out` (the value of the bound), the
    /// status 5 (+64), +72, and the failure kind 0 (+56).
    ///
    /// The action is a `DCM2_check_discontinuity` (vtable 0xd97328). `gdb` read its slots: `handle_bnd` (slot 0),
    /// `handle_c_bnd`, `handle_plim`, `handle_periodic`, `handle_dcon`, and `handle_elim` (slot 6) are the base
    /// functions of `DCM2_bound_action` (0x2c2080 thru 0x2c20e0), each a `ret`. Only `handle_g1_dcon` (0x744f40) is
    /// different. `DCM2_function_bound::accept_action` (0x2bf9d0, the bounds of [`Nr1Limits::Default`] and
    /// [`Nr1Limits::Bounds`]) and `DCM2_ellipse_limit::accept_action` (0x2bf910, the bounds of
    /// [`Nr1Limits::Ellipse`]) call no base function. The bounds of a curve ([`Nr1Limits::Curve`]) do not accept the
    /// action either: `gdb` measured the byte 0 at the two limits of the spline of `b3_comsol_spline`. Thus the byte
    /// +8 stays 0, and the function changes nothing.
    const fn check_parameters(&self, relative: f64, limits: Nr1Limits) {
        let _ = (self, relative, limits);
    }

    /// `DCM2_newtraph_1D::find_brackets_around_solution(mg)` (0x7491c0) for the solving modes 0 and 1: the two bracket
    /// flags become `false`, and the two bracket start values become x. O(1).
    fn find_brackets_around_solution(&mut self) {
        self.bracket_found = [false; 2];
        self.bracket_start = [self.x; 2];
    }

    /// The part of the loop of `nr_solve` (0x749de0, the decompiled lines from `LABEL_39`) that keeps the point with a
    /// negative residual and the point with a positive residual nearest to 0. O(1).
    ///
    /// The four compares are `comisd` with `jbe` to the next test (0x74a195 thru 0x74a055), thus a NaN residual keeps
    /// no point.
    fn keep_sign_point(&mut self) {
        let (x, r) = (self.x, self.residual);
        if 0.0 > r && (!self.sign_found[0] || self.negative.1.abs() > r.abs()) {
            self.sign_found[0] = true;
            self.negative = (x, r);
        } else if r > 0.0 && (!self.sign_found[1] || self.positive.1.abs() > r.abs()) {
            self.sign_found[1] = true;
            self.positive = (x, r);
        }
    }

    /// `DCM2_newtraph_1D::generate_step(iteration, angular, relative)` (0x749300). The result is `true` if the status
    /// is 6. O(1).
    ///
    /// 1. The zero derivative flag (+176): the tolerance is not less than |d|. The tolerance is |r|·relative, or the
    ///    value of slot 7 ([`Nr1Interface::zero_deriv_tolerance`]) if the interface overrides it.
    /// 2. The offset h is `relative` when the interface has no geometry (`DCM2_solve_1_var::geom` gives null), else the
    ///    parametric accuracy of the geometry (slot 187).
    /// 3. The bound path: in the first iteration, an x nearer to a bound than h (`comisd` with `ja`, 0x74940a and
    ///    0x74941c) reads the limits (slot 6 of the limit handler +48) and the range w = |upper − lower|. The flag b is
    ///    "the limits give 0 and h is not more than w" (`setnbe`, thus a NaN sets it). With b, the derivative is zero
    ///    if |r|/|d| (the maximum double for |d| not more than `relative`) is more than 10·w (`comisd` with `jbe`).
    /// 4. The function at x − h (x + h if x − h is below the lower bound): if |d(x − h) − d|·0.5 plus the tolerance of
    ///    step 1 is not less than |d|, the derivative is zero.
    /// 5. With a derivative that is not zero: n = |d|·x − s·r with s = 1 for d ≥ 0 (and a NaN), else −1. If n is in
    ///    (lower·|d|, upper·|d|), the step is (−r)/d. An angle variable limits the step to ±π/2. The flag b of step 3
    ///    has no effect on this path. An n at or below lower·|d| gives the step to the lower bound, and an n at or above
    ///    upper·|d| the step to the upper bound ([`Self::step_to_bound`]).
    /// 6. With a zero derivative (LABEL_32): a residual that `NR1_solved_low` accepts gives `false`. Else, with the
    ///    flag b, an x below lower + h steps to the lower bound, an x above upper − h steps to the upper bound, and
    ///    the other x take the Newton step. Without the flag b, [`Self::fake_derivative`] replaces the derivative, the
    ///    factor (+184) increases by its growth (+200), and the path of step 5 follows with the fake derivative.
    /// 7. Each path but the fake derivative sets the factor to its start value (+192).
    ///
    /// The limits of step 3 are `DCM2_limit_handler::BH_limits` (0x2b9a00): the slot 6 of `DCM2_limit_handler`,
    /// `DCM2_ellipse_limits`, and `DCM2_para_limits`. It writes the two bound values into the locals and gives 0.
    /// `gdb` measured the bound path in the add of the COINCIDENT 31 of `x2_comsol_spline` (step 151, a point on a
    /// spline with the help parameter 0): x = 0 at the lower limit, h = 1e-11, the handler `DCM2_para_limits`, w = 1,
    /// |r|/|d| = 0.34, and then the Newton step 0.34055223072714103 (0x3fd5cb9b956362fe).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::step_to_bound`] and [`Self::fake_derivative`].
    fn generate_step(&mut self, si: &mut impl Nr1Interface, iteration: i32, angular: f64, relative: f64) -> bool {
        let _ = angular;
        let r_abs = self.residual.abs();
        let d_abs = self.derivative.abs();
        // Slot 7 (`NR1_zero_deriv_tolerance`) can replace the tolerance |r|·relative (0x749360 thru 0x749371 and
        // the call at 0x749830).
        let mut tolerance = si.zero_deriv_tolerance().unwrap_or(r_abs * relative);
        self.zero_derivative = tolerance >= d_abs;
        // With a geometry, the offset is its parametric accuracy (slot 187).
        let h = si.geometry().map_or(relative, |g| g.accuracy);
        let near_lower = self.lower + h;
        let near_upper = self.upper - h;
        let mut bound_step = false;
        if iteration == 0 && (near_lower > self.x || self.x > near_upper) {
            // `BH_limits` (0x2b9a00) of each handler of the port gives 0.
            let range = (self.upper - self.lower).abs();
            // `setnbe` of `comisd h, w`, then the `xor 1`: the flag is `jbe(h, w)`.
            bound_step = crate::branch::jbe(h, range);
            if bound_step {
                let ratio = if d_abs > relative { r_abs / d_abs } else { f64::MAX };
                if ratio > range * 10.0 {
                    self.zero_derivative = true;
                }
            }
        }
        if !self.zero_derivative {
            let mut probe = self.x - h;
            if self.lower > probe {
                probe = h + self.x;
            }
            let (mut r, mut d) = (0.0, 0.0);
            if si.data(&mut r, &mut d, probe) {
                // The original adds in the sequence ((|d′ − d|·0.5) + t): an addition gives the same bits in the two
                // sequences.
                tolerance += (d - self.derivative).abs() * 0.5;
                if tolerance >= d_abs {
                    self.zero_derivative = true;
                }
            }
        }
        if !self.zero_derivative {
            self.step_factor = self.step_factor_reset;
            return self.newton_step(si, relative);
        }
        // LABEL_32: a residual that `NR1_solved_low` accepts ends the loop with the status 6.
        if si.solved_low(self.residual) {
            return false;
        }
        if !bound_step {
            // LABEL_34 without the bound flag (0x749680): the fake derivative replaces the derivative (+168), and the
            // factor (+184) increases by the growth (+200). Then LABEL_18 with the fake derivative.
            self.derivative = self.fake_derivative(si, self.step_factor, angular, relative);
            self.step_factor *= self.step_factor_growth;
            return self.newton_step(si, relative);
        }
        self.step_factor = self.step_factor_reset;
        // LABEL_34 with the bound flag (0x749750): `comisd` with `ja` (0x749781), then with `jbe` (0x749794).
        if near_lower > self.x {
            self.step_to_bound(false, relative);
        } else if self.x > near_upper {
            self.step_to_bound(true, relative);
        } else {
            self.take_newton_step(si);
        }
        self.status == ITERATING
    }

    /// LABEL_18 of `generate_step` (0x749300) with the derivative d (+168): n = |d|·x − s·r with s = 1 for d ≥ 0 (and
    /// a NaN), else −1. If n is in (lower·|d|, upper·|d|), the Newton step ([`Self::take_newton_step`]). An n at or
    /// below lower·|d| gives the step to the lower bound, and an n at or above upper·|d| the step to the upper bound
    /// ([`Self::step_to_bound`]). The result is `true` if the status is 6. O(1).
    fn newton_step(&mut self, si: &mut impl Nr1Interface, relative: f64) -> bool {
        let d_abs = self.derivative.abs();
        let sign = if self.derivative < 0.0 { -1.0 } else { 1.0 };
        let n = d_abs * self.x - sign * self.residual;
        // LABEL_18: `comisd` with `jnb` (0x74954f and 0x74955f), thus a NaN takes the Newton step.
        if self.lower * d_abs >= n {
            self.step_to_bound(false, relative);
        } else if n >= self.upper * d_abs {
            self.step_to_bound(true, relative);
        } else {
            self.take_newton_step(si);
        }
        self.status == ITERATING
    }

    /// LABEL_20 of `generate_step` (0x749300): the step (−r)/d, limited to ± the maximum step of the interface (slot
    /// 6). Then LABEL_24: an active bound (+24) sets the factor (+184) to its start value (+192). O(1).
    fn take_newton_step(&mut self, si: &mut impl Nr1Interface) {
        self.step = -self.residual / self.derivative;
        if let Some(max) = si.max_step()
            && self.step.abs() > max
        {
            self.step = if self.step < 0.0 { -max } else { max };
        }
        if self.active.is_some() {
            self.step_factor = self.step_factor_reset;
        }
    }

    /// `DCM2_newtraph_1D::fake_derivative(f, angular, relative)` (0x748200): a derivative d for the Newton step
    /// (−r)/d to a target t, thus d = r/(x − t). `f` is the factor (+184). O(1): a maximum of four evaluations.
    ///
    /// The accuracy a is `BH_parameter_accuracy(relative)` of the limit handler: `relative` for
    /// `DCM2_limit_handler` and `DCM2_ellipse_limits` (0x2b9be0), and the parametric accuracy of the curve (slot 187)
    /// for `DCM2_para_limits` (0x2b9c60). `BH_limits` (0x2b9a00, of the three handlers) gives 0, thus the parameter
    /// is not periodic, and `map_to_period` does not occur. Slot 8 (`discontinuity`) of each bound of the port is the
    /// base `DCM2_bound::discontinuity` (0x2c2020), which gives null, and slots 2 and 4 give the value of the bound
    /// (measured with `gdb` in the vtables of `DCM2_function_bound`, `DCM2_ellipse_limit`, and
    /// `DCM2_parametric_limit`).
    ///
    /// 1. An x that is not nearer to a bound than a (`comisd` with `jbe` at 0x7482ae, 0x7482bc, and 0x748473): the
    ///    function at the upper bound and then at the lower bound. If only one of the two residuals is solved (slot
    ///    2), the target is x + |f| for the upper bound or x − |f| for the lower bound. If the two are solved, the
    ///    target is x + |f| if |lower − x| is not less than |upper − x|, else x − |f|. These results have no test of
    ///    the denominator.
    /// 2. Else the two probes p₁ = `maxsd`(lower, b₁ − a) and p₂ = `minsd`(upper, b₂ + a). With x near the lower
    ///    bound only, b₁ = b₂ = lower. With x near the upper bound only, b₁ = b₂ = upper. With x near the two
    ///    bounds, b₁ = upper and b₂ = lower. For an x of step 1, b₁ = lower and b₂ = upper.
    /// 3. The function at p₁ gives (r₁, d₁), and at p₂ gives (r₂, d₂). The sign s is 1 if |r₁| is not less than |r₂|
    ///    (`cmpnltsd`, thus also a NaN), else −1. If |d₁| and |d₂| are more than `relative`, with cᵢ = −1 for rᵢ and
    ///    dᵢ of the same sign (0 is positive) and else 1: s = 1 with two −1 becomes −1, and s = −1 with two 1 becomes 1.
    /// 4. The target is (lower, or upper, or x) + |f|·s: lower if x is nearer to the lower bound than a, else upper if
    ///    x is nearer to the upper bound, else x. The result is 0 if `relative` is more than |x − target|.
    ///
    /// Measured with `gdb` in the CAD session 12361 (the pp_pel solve of step 10): refer to the test of the lower
    /// bound. The port gives the same bits (0xc07b800000000012).
    ///
    /// # Panics
    ///
    /// For the limits of a curve on an interface with no geometry (slot 8).
    fn fake_derivative(&mut self, si: &mut impl Nr1Interface, factor: f64, angular: f64, relative: f64) -> f64 {
        let _ = angular;
        let accuracy = self.parameter_accuracy(si, relative);
        let (x, lower, upper) = (self.x, self.lower, self.upper);
        let f = factor.abs();
        let near_lower = accuracy + lower > x;
        let near_upper = x > upper - accuracy;
        let (b1, b2) = match (near_lower, near_upper) {
            (true, true) => (upper, lower),
            (true, false) => (lower, lower),
            (false, true) => (upper, upper),
            (false, false) => {
                let (mut r, mut d) = (0.0, 0.0);
                let _ = si.data(&mut r, &mut d, upper);
                let solved_upper = si.solved(r);
                let _ = si.data(&mut r, &mut d, lower);
                let solved_lower = si.solved(r);
                match (solved_upper, solved_lower) {
                    (true, false) => return self.residual / (x - (f + x)),
                    (true, true) => {
                        let to_upper = (upper - x).abs();
                        let sign = if (lower - x).abs() < to_upper { -1.0 } else { 1.0 };
                        return self.residual / (x - (sign * f + x));
                    }
                    (false, true) => return self.residual / (x - (x - f)),
                    (false, false) => (lower, upper),
                }
            }
        };
        // `maxsd` and `minsd` (0x7482fd and 0x748320): the second operand for a NaN.
        let v1 = b1 - accuracy;
        let p1 = if lower > v1 { lower } else { v1 };
        let v2 = accuracy + b2;
        let p2 = if upper < v2 { upper } else { v2 };
        let (mut r1, mut d1, mut r2, mut d2) = (0.0, 0.0, 0.0, 0.0);
        let _ = si.data(&mut r1, &mut d1, p1);
        let _ = si.data(&mut r2, &mut d2, p2);
        let mut sign = if r1.abs() < r2.abs() { -1.0 } else { 1.0 };
        if d1.abs() > relative && d2.abs() > relative {
            // 0x7486c0: `comisd 0, r` with `cmova`, and `comisd 0, d` with `cmovbe`.
            let c = |r: f64, d: f64| -> i32 {
                if 0.0 > d {
                    if 0.0 > r { -1 } else { 1 }
                } else if 0.0 > r {
                    1
                } else {
                    -1
                }
            };
            let (c1, c2) = (c(r1, d1), c(r2, d2));
            if sign > 0.0 && (c1 & c2) < 0 {
                sign = -1.0;
            } else if 0.0 > sign && c1 > 0 && c2 > 0 {
                sign = 1.0;
            }
        }
        let q = f * sign;
        let base = if near_lower {
            lower
        } else if near_upper {
            upper
        } else {
            x
        };
        let denominator = x - (base + q);
        if relative > denominator.abs() {
            return 0.0;
        }
        self.residual / denominator
    }

    /// The step to a bound of `generate_step` (0x749300, the blocks at 0x74979a and 0x7497d8): a new
    /// `DCM2_step_action` (0x7450c0), `get_step(bound, angular, relative)` (0x7450e0), and +24 gets the bound. `upper`
    /// selects the upper bound (+16), which sets the byte +16 of the action. O(1).
    ///
    /// The bound gives `accept_action` (slot 9). A `DCM2_function_bound` (0x2bf9d0, the bounds of [`Nr1Limits::Default`]
    /// and [`Nr1Limits::Bounds`]) calls `DCM2_step_action::handle_bnd` (0x744c40), and a `DCM2_ellipse_limit`
    /// (0x2bf910, the bounds ±10π of [`Nr1Limits::Ellipse`]) calls `handle_elim` (0x744ff0), which has the same
    /// steps. A `DCM2_parametric_limit` (0x2bf970, the limits of [`Nr1Limits::Curve`], measured with `gdb` in the CAD
    /// model of seed 177) calls `handle_plim` (0x744d40): the bounds handler of the curve (slot 199) is a
    /// `DCM2_para_limits`, whose `gen_bound_handler` (slot 2, 0x2bb360) gives null, thus the function goes to
    /// `handle_bnd`. With the state s (+8) of the bound:
    ///
    /// - s = 0: the step is `value − x` (the slot 2 or 4 of the bound gives the value), and s becomes 2.
    /// - s = 2: `set_failure(7 + upper, 0)` (the status +64 becomes 7 or 8, and +56 becomes 0), and s becomes 1. The
    ///   step is the 0.0 of the action.
    /// - Else: `set_failure(17, 0)`, and the step is 0.0.
    fn step_to_bound(&mut self, upper: bool, relative: f64) {
        let _ = relative;
        let k = usize::from(upper);
        let mut step = 0.0;
        match self.bound_states[k] {
            0 => {
                let value = if upper { self.upper } else { self.lower };
                step = value - self.x;
                self.bound_states[k] = 2;
            }
            2 => {
                (self.status, self.failure) = (7 + i32::from(upper), 0);
                self.bound_states[k] = 1;
            }
            _ => (self.status, self.failure) = (17, 0),
        }
        self.step = step;
        self.active = Some(upper);
        // LABEL_24: the active bound sets the factor of `fake_derivative` to its start value.
        self.step_factor = self.step_factor_reset;
    }

    /// `DCM2_newtraph_1D::reduce_residual(relative)` (0x7499a0) with no geometry of the interface. The result is
    /// `true` if a step decreases the residual. O(1): a maximum of 19 evaluations, then the steps of 0.1.
    ///
    /// The function at x + step: the new point is accepted if `relative` is more than |step|, if |r| is more than the
    /// new |r|, or with the zero derivative flag. The new point writes the derivative (+168) directly. Else the step
    /// is halved. After 19 halvings, [`Self::reduce_residual_by_tenths`].
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::reduce_residual_by_tenths`].
    fn reduce_residual(&mut self, si: &mut impl Nr1Interface, relative: f64) -> bool {
        let r_abs = self.residual.abs();
        let mut step = self.step;
        let geometry = si.geometry();
        for _ in 0..HALVINGS {
            let mut r = 0.0;
            let mut d = self.derivative;
            // With a geometry, the function takes the snapped parameter (slot 227), but x gets the sum.
            let at = geometry.map_or(step + self.x, |g| g.snapped_parameter(step + self.x));
            let ok = si.data(&mut r, &mut d, at);
            self.derivative = d;
            if ok && (relative > self.step.abs() || r_abs > r.abs() || self.zero_derivative) {
                // The original computes step + x: the same bits as x + step.
                self.x += self.step;
                self.residual = r;
                return true;
            }
            step = self.step * 0.5;
            self.step = step;
        }
        self.reduce_residual_by_tenths(si, step, r_abs, relative)
    }

    /// The steps of 0.1 of `DCM2_newtraph_1D::reduce_residual` (0x7499a0, the decompiled lines from `LABEL_9`), after
    /// 19 halvings of the step `step`. The result is `true` if a step decreases the residual. O(k) in the steps.
    ///
    /// The minimum step is m = `maxsd(relative, |x|·relative)`. Each try evaluates the function at `step + x` (the
    /// derivative goes directly into +168). A success with |r| less than the start |r| (or with the zero derivative
    /// flag) accepts `x + step`. A failed evaluation (the status 17) or a residual that does not decrease (the status
    /// 16) ends the function with `false` if the step is the minimum step already. Else the step becomes 0.1 times
    /// the step (+144), or ±m if that is less than m (`comisd` with `jbe` at the test `m ≤ |0.1·step|`).
    ///
    /// With a geometry, each try first asks slot 228 of the geometry at `step + x`
    /// ([`Nr1Geometry::in_parameter_discontinuity`], 0x749b11). A `true` result is a failed evaluation with no call of
    /// the function.
    ///
    /// # Panics
    ///
    /// For the panics of [`Nr1Geometry::in_parameter_discontinuity`].
    fn reduce_residual_by_tenths(
        &mut self,
        si: &mut impl Nr1Interface,
        mut step: f64,
        r_abs: f64,
        relative: f64,
    ) -> bool {
        let geometry = si.geometry();
        // `maxsd` (0x749ac7): the second operand for a NaN or for two equal values.
        let scaled = self.x.abs() * relative;
        let minimum = if relative > scaled { relative } else { scaled };
        let mut at_minimum = false;
        loop {
            let mut r = -1.234_567;
            let mut d = self.derivative;
            let at = step + self.x;
            let skip = geometry.is_some_and(|g| g.in_parameter_discontinuity(at));
            let ok = !skip && si.data(&mut r, &mut d, at);
            self.derivative = d;
            let failure = if ok {
                // `comisd` with `ja` (0x749b57): a NaN residual does not decrease.
                if r_abs > r.abs() || self.zero_derivative {
                    self.x += self.step;
                    self.residual = r;
                    return true;
                }
                16
            } else {
                17
            };
            if at_minimum {
                (self.status, self.failure) = (failure, 0);
                return false;
            }
            step = 0.1 * self.step;
            if !crate::branch::jbe(minimum, step.abs()) {
                step = if step < 0.0 { -minimum } else { minimum };
                at_minimum = true;
            }
            self.step = step;
        }
    }

    /// `DCM2_newtraph_1D::update_bounds(mg)` (0x749d20): the result is `true` if the status is 6. O(1).
    ///
    /// With an active bound (+24), a `DCM2_bound_update` (0x745670) gives `get_next_value(bound, angular, relative)`
    /// (0x745690), which starts with x, and x gets the result. +24 becomes null. A `DCM2_function_bound` calls no
    /// function of the update (its slot 0 is the empty `DCM2_bound_action::handle_bnd`, 0x2c2080), thus x does not
    /// change. A `DCM2_ellipse_limit` calls `DCM2_bound_update::handle_elim` (0x744520): an x with |x| more than 2π
    /// becomes `fmod(x, 2π)`, and then an x less than −relative increases by 2π. A `DCM2_parametric_limit` calls
    /// `handle_plim` (0x744ce0), which writes the state 0 into a limit in the state 2 that is more than `relative`
    /// from x. With the status 6, slot 0 of the
    /// interface (`NR1_data`) writes the residual and the derivative at x (its result is not read), and
    /// `find_brackets_around_solution` follows. The two bounds of the handler do not change, thus the sign flags
    /// (+226) stay.
    fn update_bounds(&mut self, si: &mut impl Nr1Interface, relative: f64) -> bool {
        if self.active.is_none() {
            return self.status == ITERATING;
        }
        match self.handler {
            Nr1Limits::Ellipse { .. } => {
                let mut v = self.x;
                if v.abs() > TAU {
                    v %= TAU;
                }
                if -relative > v {
                    v += TAU;
                }
                self.x = v;
            }
            Nr1Limits::Curve { .. } => {
                // `DCM2_bound_update::handle_plim` (0x744ce0): a limit in the state 2 that x left by more than
                // `relative` gets the state 0 again.
                let k = usize::from(self.active == Some(true));
                let value = if k == 1 { self.upper } else { self.lower };
                if self.bound_states[k] == 2 && (value - self.x).abs() > relative {
                    self.bound_states[k] = 0;
                }
            }
            Nr1Limits::Default | Nr1Limits::Bounds { .. } => {}
        }
        self.active = None;
        if self.status == ITERATING {
            let (mut r, mut d) = (self.residual, self.derivative);
            let _ = si.data(&mut r, &mut d, self.x);
            (self.residual, self.derivative) = (r, d);
            self.find_brackets_around_solution();
        }
        self.status == ITERATING
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The function r = c + k·x, with a log of each x of `data`.
    struct Affine {
        c: f64,
        k: f64,
        xs: Vec<f64>,
        max: Option<f64>,
    }

    impl Nr1Interface for Affine {
        fn data(&mut self, r: &mut f64, d: &mut f64, x: f64) -> bool {
            self.xs.push(x);
            *r = self.c + self.k * x;
            *d = self.k;
            true
        }
        fn solved(&self, r: f64) -> bool {
            2.220_446_049_250_313e-15 > r.abs()
        }
        fn solved_low(&self, r: f64) -> bool {
            1.0e-11 > r.abs()
        }
        fn max_step(&self) -> Option<f64> {
            self.max
        }
    }

    const ANGULAR: f64 = 1.0e-11;
    const RELATIVE: f64 = 2.220_446_049_250_313e-15;

    /// The bracketed solve starts at the middle of the two sign points. For an affine function, the Newton step from
    /// the middle is the root, and the solve that follows converges at once.
    #[test]
    fn the_bracketed_solve_starts_at_the_middle_of_the_sign_points() {
        let mut f = Affine {
            c: -1.0,
            k: 2.0,
            xs: Vec::new(),
            max: None,
        };
        let mut solver = Newton1d {
            sign_found: [true, true],
            negative: (0.0, -1.0),
            positive: (2.0, 3.0),
            ..Newton1d::default()
        };
        let (ok, value) = solver.bracketed_solve(&mut f, ANGULAR, RELATIVE);
        assert_eq!((ok, value), (true, Some(0.5)));
        assert_eq!(f.xs[..2], [1.0, 0.5]);
    }

    /// A step out of the bracket (the Newton step of a large residual) gives the bisection a + (b − a)·0.5. A failed
    /// evaluation gives `false` and no output.
    #[test]
    fn the_bracketed_solve_bisects_and_stops_at_a_failed_evaluation() {
        struct Steep(Vec<f64>);
        impl Nr1Interface for Steep {
            fn data(&mut self, r: &mut f64, d: &mut f64, x: f64) -> bool {
                self.0.push(x);
                *r = x * x * x - 1.0;
                *d = 1.0e-3;
                self.0.len() < 3
            }
            fn solved(&self, r: f64) -> bool {
                1.0e-12 > r.abs()
            }
            fn solved_low(&self, r: f64) -> bool {
                1.0e-12 > r.abs()
            }
            fn max_step(&self) -> Option<f64> {
                None
            }
        }
        let mut f = Steep(Vec::new());
        let mut solver = Newton1d {
            sign_found: [true, true],
            negative: (0.0, -1.0),
            positive: (4.0, 63.0),
            ..Newton1d::default()
        };
        assert_eq!(solver.bracketed_solve(&mut f, ANGULAR, RELATIVE), (false, None));
        assert_eq!(f.0, vec![2.0, 2.0, 2.0]);
    }

    #[test]
    fn the_solve_of_e2_comsol_probes_x_minus_10_epsilon_then_steps_to_the_root() {
        // w − 4 = 0 from the jiggled start value of the record.
        let mut f = Affine {
            c: -4.0,
            k: 1.0,
            xs: Vec::new(),
            max: None,
        };
        let mut solver = Newton1d::default();
        let (ok, value) = solver.run_solver(&mut f, 2.000_960_268_459_539_6, false, 0, ANGULAR, RELATIVE);
        assert_eq!((ok, value), (true, Some(4.0)));
        assert_eq!(f.xs, vec![2.000_960_268_459_539_6, 2.000_960_268_459_537_3, 4.0]);
        assert_eq!((solver.status, solver.result, solver.residual), (SOLVED, 4.0, 0.0));
        assert!(solver.sign_found[0] && !solver.sign_found[1]);
    }

    #[test]
    fn a_step_that_does_not_decrease_the_residual_is_halved_and_an_angle_step_is_limited() {
        // r = x·x − 2 is not in the interface: an affine function with a wrong derivative halves the step.
        struct Wrong(Vec<f64>);
        impl Nr1Interface for Wrong {
            fn data(&mut self, r: &mut f64, d: &mut f64, x: f64) -> bool {
                self.0.push(x);
                *r = x - 1.0;
                *d = 0.25;
                true
            }
            fn solved(&self, r: f64) -> bool {
                1.0e-3 > r.abs()
            }
            fn solved_low(&self, r: f64) -> bool {
                1.0e-3 > r.abs()
            }
            fn max_step(&self) -> Option<f64> {
                None
            }
        }
        let mut solver = Newton1d::default();
        let mut f = Wrong(Vec::new());
        solver.x = 2.0;
        (solver.residual, solver.derivative, solver.step) = (1.0, 0.25, -4.0);
        assert!(solver.reduce_residual(&mut f, RELATIVE));
        // x + step = −2 gives |r| = 3, then the half step 0 gives |r| = 1, and the quarter step 1 gives 0.
        assert_eq!(f.0, vec![-2.0, 0.0, 1.0]);
        assert_eq!((solver.x, solver.step, solver.residual), (1.0, -1.0, 0.0));
        let mut angle = Affine {
            c: -4.0,
            k: 1.0,
            xs: Vec::new(),
            max: Some(ANGLE_MAX_STEP),
        };
        let mut solver = Newton1d {
            status: ITERATING,
            x: 0.0,
            residual: -4.0,
            derivative: 1.0,
            ..Newton1d::default()
        };
        assert!(solver.generate_step(&mut angle, 0, ANGULAR, RELATIVE));
        assert_eq!(solver.step, ANGLE_MAX_STEP);
    }

    #[test]
    fn a_failed_first_evaluation_gives_the_status_17_and_an_x_out_of_the_bounds_fails() {
        struct Fail;
        impl Nr1Interface for Fail {
            fn data(&mut self, r: &mut f64, _: &mut f64, _: f64) -> bool {
                *r = 1.0;
                false
            }
            fn solved(&self, _: f64) -> bool {
                false
            }
            fn solved_low(&self, _: f64) -> bool {
                false
            }
            fn max_step(&self) -> Option<f64> {
                None
            }
        }
        let mut solver = Newton1d::default();
        assert_eq!(
            solver.run_solver(&mut Fail, 1.0, false, 0, ANGULAR, RELATIVE),
            (false, Some(1.0))
        );
        assert_eq!(solver.status, 17);
        let mut solver = Newton1d::default();
        assert_eq!(
            solver.run_solver(&mut Fail, 2.0e10, false, 0, ANGULAR, RELATIVE),
            (false, None)
        );
        assert_eq!((solver.status, solver.x), (0, BOUND));
    }

    #[test]
    fn a_zero_derivative_inside_the_bounds_takes_the_fake_derivative_to_x_plus_the_factor() {
        // r = −4 everywhere: the two bounds are not solved, thus the probes are the two bounds. |r₁| = |r₂| gives
        // s = 1, and the target is x + 0.001.
        let mut f = Affine {
            c: -4.0,
            k: 0.0,
            xs: Vec::new(),
            max: None,
        };
        let mut solver = Newton1d {
            status: ITERATING,
            x: 1.0,
            residual: -4.0,
            ..Newton1d::default()
        };
        assert!(solver.generate_step(&mut f, 1, ANGULAR, RELATIVE));
        assert_eq!(f.xs, vec![BOUND, -BOUND, -BOUND, BOUND]);
        let fake = -4.0 / (1.0 - (1.0 + STEP_FACTOR));
        assert_eq!(solver.derivative.to_bits(), fake.to_bits());
        assert_eq!(solver.step.to_bits(), (4.0 / fake).to_bits());
        assert_eq!(
            solver.step_factor.to_bits(),
            (STEP_FACTOR * STEP_FACTOR_GROWTH).to_bits()
        );
    }

    #[test]
    fn the_fake_derivative_at_the_lower_bound_of_the_cad_session_12361_steps_to_the_bound_again() {
        // Measured with `gdb` (the pp_pel solve of step 10): x = 0 at the lower bound 0, after a first step to the
        // bound. The probes 0 and ε₁₀ give |r₁| < |r₂|, thus s = −1, and the fake derivative is
        // −440.000000000001 (0xc07b800000000012). The step to the bound in the state 2 gives the status 7.
        struct Probe;
        impl Nr1Interface for Probe {
            fn data(&mut self, r: &mut f64, d: &mut f64, x: f64) -> bool {
                (*r, *d) = if x == 0.0 {
                    (
                        f64::from_bits(0xbfdc_28f5_c28f_5c3c),
                        f64::from_bits(0xbca0_0000_0000_0000),
                    )
                } else {
                    (
                        f64::from_bits(0xbfdc_28f5_c28f_5c40),
                        f64::from_bits(0xbcee_0000_0000_0000),
                    )
                };
                true
            }
            fn solved(&self, r: f64) -> bool {
                1.0e-11 > r.abs()
            }
            fn solved_low(&self, r: f64) -> bool {
                1.0e-9 > r.abs()
            }
            fn max_step(&self) -> Option<f64> {
                Some(ANGLE_MAX_STEP)
            }
        }
        let mut solver = Newton1d {
            status: ITERATING,
            x: 0.0,
            residual: f64::from_bits(0xbfdc_28f5_c28f_5c3c),
            derivative: f64::from_bits(0xbca0_0000_0000_0000),
            lower: 0.0,
            upper: 1.0,
            bound_states: [2, 0],
            ..Newton1d::default()
        };
        assert!(!solver.generate_step(&mut Probe, 1, ANGULAR, RELATIVE));
        assert_eq!(solver.derivative.to_bits(), 0xc07b_8000_0000_0012);
        assert_eq!((solver.status, solver.step, solver.active), (7, 0.0, Some(false)));
    }

    /// The solver in the first iteration at the lower bound 0 of the bounds [0, 1], with r = 1.2 and the derivative
    /// `d`.
    fn at_the_lower_bound(d: f64) -> Newton1d {
        Newton1d {
            status: ITERATING,
            x: 0.0,
            residual: 1.2,
            derivative: d,
            lower: 0.0,
            upper: 1.0,
            ..Newton1d::default()
        }
    }

    #[test]
    fn the_bound_path_with_a_small_ratio_takes_the_newton_step() {
        // The affine function r = 1.2 − 3.5 x of the spline point of `x2_comsol_spline` (|r|/|d| = 0.34).
        let mut f = Affine {
            c: 1.2,
            k: -3.5,
            xs: Vec::new(),
            max: None,
        };
        let mut solver = at_the_lower_bound(-3.5);
        assert!(solver.generate_step(&mut f, 0, ANGULAR, RELATIVE));
        // The probe x − h is below the lower bound, thus it is x + h.
        assert_eq!(f.xs, [RELATIVE]);
        assert_eq!(solver.step, -1.2 / -3.5);
        assert!(!solver.zero_derivative);
    }

    #[test]
    fn the_bound_path_with_a_large_ratio_steps_to_the_lower_bound() {
        // |r|/|d| = 12 is more than 10 times the range 1: the derivative is zero, with no probe. The x 0 is below
        // lower + h, thus the step goes to the lower bound: the step 0 − 0, the state 2, and the active lower bound.
        let mut f = Affine {
            c: 1.2,
            k: -0.1,
            xs: Vec::new(),
            max: None,
        };
        let mut solver = at_the_lower_bound(-0.1);
        assert!(solver.generate_step(&mut f, 0, ANGULAR, RELATIVE));
        assert!(f.xs.is_empty());
        assert_eq!(
            (solver.step, solver.active, solver.bound_states),
            (0.0, Some(false), [2, 0])
        );
        // A second step past the same bound gives the status 7, the state 1, and `false`.
        assert!(!solver.generate_step(&mut f, 0, ANGULAR, RELATIVE));
        assert_eq!((solver.status, solver.bound_states, solver.step), (7, [1, 0], 0.0));
    }

    #[test]
    fn the_update_of_an_ellipse_limit_maps_the_parameter() {
        let mut f = Affine {
            c: 0.0,
            k: 1.0,
            xs: Vec::new(),
            max: None,
        };
        let mut solver = Newton1d {
            status: ITERATING,
            x: -7.0,
            active: Some(false),
            handler: Nr1Limits::Ellipse { unmapped: false },
            ..Newton1d::default()
        };
        assert!(solver.update_bounds(&mut f, RELATIVE));
        // fmod(−7, 2π) is negative, thus 2π goes back on. The data at the new x gives r and d.
        let x = -7.0 % TAU + TAU;
        assert_eq!(
            (solver.x, solver.active, solver.residual, solver.derivative),
            (x, None, x, 1.0)
        );
        assert_eq!(f.xs, [x]);
    }

    #[test]
    fn the_steps_of_a_tenth_end_at_the_minimum_step() {
        // r = 1 + x² does not decrease from x = 0: 19 halvings, then the steps of 0.1 to the minimum step, then the
        // status 16.
        struct Bowl(usize);
        impl Nr1Interface for Bowl {
            fn data(&mut self, r: &mut f64, d: &mut f64, x: f64) -> bool {
                self.0 += 1;
                *r = 1.0 + x * x;
                *d = 2.0 * x;
                true
            }
            fn solved(&self, _: f64) -> bool {
                false
            }
            fn solved_low(&self, _: f64) -> bool {
                false
            }
            fn max_step(&self) -> Option<f64> {
                None
            }
        }
        let mut bowl = Bowl(0);
        let mut solver = Newton1d {
            status: ITERATING,
            x: 0.0,
            residual: 1.0,
            step: 1.0,
            ..Newton1d::default()
        };
        assert!(!solver.reduce_residual(&mut bowl, RELATIVE));
        assert_eq!((solver.status, solver.x, solver.step), (16, 0.0, RELATIVE));
        assert!(bowl.0 > 19);
    }

    #[test]
    fn the_bound_path_is_only_for_the_first_iteration() {
        let mut f = Affine {
            c: 1.2,
            k: -0.1,
            xs: Vec::new(),
            max: None,
        };
        let mut solver = at_the_lower_bound(-0.1);
        // The Newton step 12 goes past the upper bound: the bound path of a later iteration does not apply, and the
        // step goes to the upper bound 1.
        assert!(solver.generate_step(&mut f, 1, ANGULAR, RELATIVE));
        assert_eq!(
            (solver.step, solver.active, solver.bound_states),
            (1.0, Some(true), [0, 2])
        );
    }

    #[test]
    fn the_mode_1_with_a_solve_that_succeeds_gives_the_value_of_the_mode_0() {
        let mut f = Affine {
            c: -4.0,
            k: 1.0,
            xs: Vec::new(),
            max: None,
        };
        let mut solver = Newton1d::default();
        assert_eq!(
            solver.run_solver(&mut f, 1.0, false, 1, ANGULAR, RELATIVE),
            (true, Some(4.0))
        );
        assert_eq!(solver.mode, 1);
    }

    #[test]
    fn the_mode_1_after_a_failed_evaluation_finds_no_turning_point() {
        struct Fail(usize);
        impl Nr1Interface for Fail {
            fn data(&mut self, r: &mut f64, _: &mut f64, _: f64) -> bool {
                self.0 += 1;
                *r = 1.0;
                false
            }
            fn solved(&self, _: f64) -> bool {
                false
            }
            fn solved_low(&self, _: f64) -> bool {
                false
            }
            fn max_step(&self) -> Option<f64> {
                None
            }
        }
        // The solve and each of the two walks stop at the first evaluation.
        let mut f = Fail(0);
        let mut solver = Newton1d::default();
        assert_eq!(
            solver.run_solver(&mut f, 1.0, false, 1, ANGULAR, RELATIVE),
            (false, Some(1.0))
        );
        assert_eq!((f.0, solver.status), (3, 17));
    }

    /// The residual cos(x) + 1.5, which has no root: |r| has its minimum at π and its maximum at 0.
    struct Wave(Vec<f64>);

    impl Nr1Interface for Wave {
        fn data(&mut self, r: &mut f64, d: &mut f64, x: f64) -> bool {
            self.0.push(x);
            *r = d3u::maths::cos(x) + 1.5;
            *d = -d3u::maths::sin(x);
            true
        }
        fn solved(&self, r: f64) -> bool {
            RELATIVE > r.abs()
        }
        fn solved_low(&self, r: f64) -> bool {
            ANGULAR > r.abs()
        }
        fn max_step(&self) -> Option<f64> {
            None
        }
    }

    #[test]
    fn the_walk_with_turn_goes_up_the_residual_and_stops_past_its_maximum() {
        let mut f = Wave(Vec::new());
        let solver = Newton1d::default();
        let (kind, t) = solver.step_over_turning_pt(&mut f, 3.0, true, RELATIVE);
        // r·d is negative at 3, thus the step is negative: the walk goes to the maximum at 0 and stops past it.
        assert_eq!(kind, 1);
        assert!(0.0 > t && t > -1.0, "{t}");
        // The first three evaluations: x, then the parabola of `estimate_zero_gradient` from x and x + 1e-4.
        assert_eq!(f.0[..3], [3.0, 3.0, 3.0 + ZERO_GRADIENT_STEP]);
        // Without turn, the walk goes down the residual to the minimum at π and stops past it.
        let mut f = Wave(Vec::new());
        let (kind, t) = solver.step_over_turning_pt(&mut f, 3.0, false, RELATIVE);
        assert_eq!(kind, 1);
        assert!(t > core::f64::consts::PI, "{t}");
    }

    #[test]
    #[should_panic(expected = "the solving mode 2")]
    fn the_option_10120_gives_the_mode_2_which_stops() {
        let mut f = Affine {
            c: -4.0,
            k: 1.0,
            xs: Vec::new(),
            max: None,
        };
        let _ = Newton1d::default().run_solver(&mut f, 1.0, true, 0, ANGULAR, RELATIVE);
    }

    /// The affine function with the limits and the geometry of an ellipse.
    struct OnEllipse(Affine, bool);

    impl Nr1Interface for OnEllipse {
        fn data(&mut self, r: &mut f64, d: &mut f64, x: f64) -> bool {
            self.0.data(r, d, x)
        }
        fn solved(&self, r: f64) -> bool {
            self.0.solved(r)
        }
        fn solved_low(&self, r: f64) -> bool {
            self.0.solved_low(r)
        }
        fn max_step(&self) -> Option<f64> {
            self.0.max_step()
        }
        fn limits(&self) -> Nr1Limits {
            Nr1Limits::Ellipse { unmapped: self.1 }
        }
        fn geometry(&self) -> Option<Nr1Geometry> {
            Some(Nr1Geometry {
                kind: GeometryKind::ELLIPSE,
                accuracy: 0.25,
            })
        }
    }

    #[test]
    fn the_limits_of_an_ellipse_wrap_the_start_and_the_probe_uses_the_accuracy() {
        let tau = core::f64::consts::TAU;
        let affine = |c: f64| Affine {
            c,
            k: 1.0,
            xs: Vec::new(),
            max: None,
        };
        // The start 15.0 is more than 2π: it becomes 15 − 2π − 2π. The probe is at x − 0.25.
        let mut f = OnEllipse(affine(-1.0), false);
        let mut solver = Newton1d::default();
        let (ok, value) = solver.run_solver(&mut f, 15.0, false, 0, ANGULAR, RELATIVE);
        assert_eq!((ok, value), (true, Some(1.0)));
        let start = (15.0 - tau) - tau;
        assert_eq!(f.0.xs[..2], [start, start - 0.25]);
        assert_eq!((solver.lower, solver.upper), (-ELLIPSE_BOUND, ELLIPSE_BOUND));
        assert_eq!(ELLIPSE_BOUND, 10.0 * core::f64::consts::PI);
        // A negative start increases by 2π. An unmapped start does not change.
        let mut f = OnEllipse(affine(-1.0), false);
        let _ = Newton1d::default().run_solver(&mut f, -1.0, false, 0, ANGULAR, RELATIVE);
        assert_eq!(f.0.xs[0], -1.0 + tau);
        let mut f = OnEllipse(affine(-1.0), true);
        let _ = Newton1d::default().run_solver(&mut f, -1.0, false, 0, ANGULAR, RELATIVE);
        assert_eq!(f.0.xs[0], -1.0);
    }
}
