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
//! (`bracketed_solve`). The solving mode 2 (option 10120) marches two brackets around the solution, keeps the steps in
//! them, and selects the nearer of two solutions (`find_nearest_to`). A parametric curve with discontinuities has a
//! `DCM2_gen_bound_handler` ([`Nr1Limits::General`]): its bounds are the limits and the discontinuities, and a step
//! goes over a discontinuity to the next interval. The field documentation gives the offset of each field in
//! `DCM2_newtraph_1D`.
//!
//! `ellipse_projected_point` (0x4451b0) uses the same solver with a `DCM2_ell_proj_point_data` (vtable 0xd8f0a8). That
//! interface has a geometry (`geom`, slot 8) and its own limit handler (`NR1_bounds`, slot 1). Refer to [`Nr1Limits`]
//! and [`Nr1Geometry`] for the differences.

use super::period_limits::PeriodLimits;
use super::solve_statuses::{Stat, Write, record};
use crate::construct::parametric_bounds::{BoundKind, GenBounds};
use crate::measure::parametric::CurveData;
use crate::model::help_parameter::map_to_period;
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
    /// The `DCM2_gen_bound_handler` (vtable 0xd8ca38) of a parametric curve of the application with discontinuities:
    /// [`Nr1Interface::gen_bounds`] gives its bounds (refer to [`crate::construct::parametric_bounds`])
    General,
    /// The `DCM2_period_limits` (vtable 0xd8c9c0) of a curve with no limits and no discontinuity, with two
    /// `DCM2_periodic_limit` bounds: refer to [`super::period_limits`]
    Period(PeriodLimits),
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
    /// the result is `t`. An offset of a parametric curve, of a conic, or of a spline (the vtables 0xdac350, 0xdabbf8,
    /// and 0xddeff0) has the base function `DCM2_geometry::snapped_parameter` (0x2745c0), which gives `t`. An offset
    /// of an ellipse also has the base function.
    ///
    /// # Panics
    ///
    /// For a geometry that is not an ellipse, a parametric curve, a spline, a conic, or an offset of one of them (the
    /// discontinuity maps of the curves, task B.3).
    pub(crate) fn snapped_parameter(&self, t: f64) -> f64 {
        assert!(
            matches!(
                self.kind,
                GeometryKind::ELLIPSE
                    | GeometryKind::PARAMETRIC
                    | GeometryKind::SPLINE
                    | GeometryKind::CONIC
                    | GeometryKind::OFFSET_ELLIPSE
            ) || crate::construct::spline_root::is_offset_curve(self.kind),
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
    /// map of a conic has the byte +48 clear (refer to [`Self::snapped_parameter`]). An offset of a parametric curve,
    /// of a conic, or of a spline has the base function `DCM2_geometry::in_parameter_discontinuity` (0x2745d0), which
    /// gives `false`.
    fn in_parameter_discontinuity(&self, t: f64) -> bool {
        let _ = t;
        assert!(
            matches!(
                self.kind,
                GeometryKind::ELLIPSE | GeometryKind::PARAMETRIC | GeometryKind::SPLINE | GeometryKind::CONIC
            ) || crate::construct::spline_root::is_offset_curve(self.kind),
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
/// - [`Nr1Limits::Period`] (`DCM2_period_limits::BH_bracket_parameter`, 0x2ba1c0) maps x into the period
///   ([`PeriodLimits::bracket`] with `relative`), sets its two limits as the bounds, and gives `true`.
///
/// # Panics
///
/// For [`Nr1Limits::Curve`], which has its own function ([`crate::construct::spline_root::bracket_parameter`]).
pub(crate) fn bracket_limits(limits: Nr1Limits, x: f64, lower: f64, upper: f64, relative: f64) -> Bracketed {
    let (lower, upper) = match limits {
        Nr1Limits::Period(p) => {
            return Bracketed {
                ok: true,
                x: p.bracket(x, relative),
                lower: p.lo(),
                upper: p.hi(),
            };
        }
        Nr1Limits::Curve { .. } => {
            panic!("bracket_limits of the limits of a curve: use spline_root::bracket_parameter")
        }
        Nr1Limits::General => {
            panic!("DCM2_gen_bound_handler::BH_bracket_parameter (0x2bb1e0) outside a 1-D solve comes with task CB.P")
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

    /// Slot 9, `NR1_use_bracketed_solver()`: the base (0x2e13f0) gives `true`. The solving mode 2 reads it.
    fn use_bracketed_solver(&self) -> bool {
        true
    }

    /// The bounds of a [`Nr1Limits::General`] handler: the `DCM2_gen_bound_handler` of the curve of the interface.
    /// The base gives `None`.
    fn gen_bounds(&self) -> Option<GenBounds<'_>> {
        None
    }

    /// Slot 13 of a `DCM2_parasolve_NR1D`, `get_data(&r, &d, curve_data)`: its result, and the residual and the
    /// derivative of the curve data `c`. `NR1_solved_at_dcon` (slot 4, `DCM2_parasolve_NR1D::NR1_solved_at_dcon`,
    /// 0x76e940) reads it. `None` is an interface with the base slot 4 (`DCM2_SI_newtraph_1D::NR1_solved_at_dcon`,
    /// 0x449f10), which the callers do not call.
    fn curve_data_residual(&mut self, c: &CurveData) -> Option<(bool, f64, f64)> {
        let _ = c;
        None
    }

    /// Slot 5, `NR1_solved_at_g1_dcon(dcon, a, b)`. The base (0x449f20) gives `false`, and `None` marks it: some
    /// callers do not call the base.
    ///
    /// # Panics
    ///
    /// An interface that overrides the slot gives a named panic until its function has a port.
    fn solved_at_g1_dcon(&mut self) -> Option<bool> {
        None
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
    /// The indices of the lower bound (+8) and of the upper bound (+16) in a [`Nr1Limits::General`] handler. Then
    /// [`Self::lower`] is the upper value of the lower bound, and [`Self::upper`] the lower value of the upper bound,
    /// and the states of the bounds are in the handler
    pub bound_index: [usize; 2],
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
            bound_index: [0; 2],
            step_factor: STEP_FACTOR,
            step_factor_reset: STEP_FACTOR,
            step_factor_growth: STEP_FACTOR_GROWTH,
        }
    }
}

impl Newton1d {
    /// `DCM2_newtraph_1D::run_solver(&out, x, a3, mg, g2, mode)` (0x74a730) with the solving modes 0, 1, and 2. The result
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
    /// - The mode 2 always goes to `LABEL_11`, with its own steps (`nearest_solution`, below).
    ///
    /// # Panics
    ///
    /// In the walk past a turning point, for a general bound handler and a failed `determine_initial_step_size`
    /// (0x7489d0), and for the panics of `nr_solve`.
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
        let (mut ok, mut value) = self.nr_solve(si, x, angular, relative);
        if !ok && self.sign_found[0] && self.sign_found[1] {
            // `bracketed_solve` writes the output (`v66`) only through its `nr_solve`.
            let (bracketed, output) = self.bracketed_solve(si, angular, relative);
            ok = bracketed;
            value = output.or(value);
        }
        if mode == 0 || (ok && mode == 1) {
            return (ok, value);
        }
        if mode == 2 {
            return self.nearest_solution(si, x, ok, value, angular, relative);
        }
        self.turning_point_tail(si, x, value, angular, relative)
    }

    /// `LABEL_11` of `run_solver` (0x74a730) for the solving mode 2 after the solve from `x` with the result `ok` and
    /// the output `value`: a second solution past a turning point, and the nearer of the two. The result is the
    /// success and the value. O(k) in the steps, a maximum of 50 steps and one solve.
    ///
    /// [`Self::step_over_turning_pt`] from `x` with `turn`. The kind 2 gives its point as the second solution, the
    /// kind 1 gives `nr_solve` from its point, and a success of that solve gives the second solution v. Then with a
    /// first solution (`ok`), the output is `find_nearest_to(x, value, v)` ([`Self::find_nearest_to`]), else v. The
    /// result is `true`. With no second solution (`LABEL_24`), the output is `value` and the result is `ok`. The
    /// fields of the state are not written back in this mode.
    fn nearest_solution(
        &mut self,
        si: &mut impl Nr1Interface,
        x: f64,
        ok: bool,
        value: Option<f64>,
        angular: f64,
        relative: f64,
    ) -> (bool, Option<f64>) {
        let (kind, at) = self.step_over_turning_pt(si, x, true, relative);
        let second = match kind {
            0 => None,
            2 => Some(at),
            _ => match self.nr_solve(si, at, angular, relative) {
                (true, solution) => Some(solution.unwrap_or(at)),
                (false, _) => None,
            },
        };
        let Some(second) = second else {
            return (ok, value);
        };
        if !ok {
            return (true, Some(second));
        }
        let first = value.unwrap_or(x);
        (true, Some(self.find_nearest_to(si, x, first, second, relative)))
    }

    /// `DCM2_newtraph_1D::find_nearest_to(x, a, b, relative)` (0x7477e0): the solution of a and b that is nearer to x.
    /// O(1).
    ///
    /// With no periodic handler (`BH_limits`, slot 6, gives 0): b if |b − x| is not more than |a − x| (`comisd` with
    /// `ja` to a), else a. A periodic handler with the limits (hi, lo) and the period P = hi − lo maps x, a, and b into
    /// the period (`map_to_period` with `relative`). The forward distances are dₐ = a − x and d_b = b − x, and the
    /// backward distances eₐ = x − a and e_b = x − b, each plus P if it is negative. The result is a if
    /// `minsd(d_b, e_b) > minsd(dₐ, eₐ)` (`comisd` with `ja`), else b.
    fn find_nearest_to(&self, si: &impl Nr1Interface, x: f64, a: f64, b: f64, relative: f64) -> f64 {
        let (periodic, hi, lo) = self.handler_limits(si);
        if !periodic {
            return if (b - x).abs() > (a - x).abs() { a } else { b };
        }
        let mx = map_to_period(x, relative, hi, lo);
        let ma = map_to_period(a, relative, hi, lo);
        let mb = map_to_period(b, relative, hi, lo);
        let period = hi - lo;
        let wrap = |v: f64| if 0.0 > v { v + period } else { v };
        let (da, db) = (wrap(ma - mx), wrap(mb - mx));
        let (ea, eb) = (wrap(mx - ma), wrap(mx - mb));
        // `minsd`: the second operand for a NaN.
        let minsd = |p: f64, q: f64| if p < q { p } else { q };
        if minsd(db, eb) > minsd(da, ea) { a } else { b }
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
    /// 187) for `DCM2_para_limits` (0x2b9c60), else `relative` (`DCM2_limit_handler`, `DCM2_ellipse_limits`, and
    /// `DCM2_period_limits`, 0x2b9be0). O(1).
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
            Nr1Limits::General => Self::bounds_of(si).accuracy(),
            Nr1Limits::Default | Nr1Limits::Ellipse { .. } | Nr1Limits::Bounds { .. } | Nr1Limits::Period(_) => {
                relative
            }
        }
    }

    /// The bounds of the [`Nr1Limits::General`] handler of the interface. O(1).
    ///
    /// # Panics
    ///
    /// If the interface gives no general handler: a named stop for the interfaces whose solve on a curve with
    /// discontinuities has no port.
    fn bounds_of(si: &impl Nr1Interface) -> GenBounds<'_> {
        si.gen_bounds().unwrap_or_else(|| {
            panic!(
                "a DCM2_gen_bound_handler (0x2bb1e0) in the 1-D solve of this interface (NR1_bounds) comes with task \
                 CB.P"
            )
        })
    }

    /// The value of a bound of the solve: the side `upper_side` of the upper bound (+16) if `upper_bound`, else of the
    /// lower bound (+8). A handler that is not [`Nr1Limits::General`] has one value for each bound. A discontinuity
    /// reads the curve data of the side, thus a callback for a side that the map does not keep. O(1).
    fn bound_value(&self, si: &impl Nr1Interface, upper_bound: bool, upper_side: bool) -> f64 {
        if self.handler == Nr1Limits::General {
            let i = self.bound_index[usize::from(upper_bound)];
            let b = Self::bounds_of(si);
            return if upper_side { b.upper_value(i) } else { b.lower_value(i) };
        }
        if upper_bound { self.upper } else { self.lower }
    }

    /// `BH_limits(&hi, &lo)` (slot 6) of the handler: the periodic flag and the two limits. `DCM2_limit_handler`
    /// (0x2b9a00) gives the two bounds and `false`, and so do its subclasses of the port. `DCM2_gen_bound_handler`
    /// (0x2b9e30) gives its two limits and the byte +49. `DCM2_period_limits` (0x2b9d80) gives its two limits and
    /// `true`. O(1).
    fn handler_limits(&self, si: &impl Nr1Interface) -> (bool, f64, f64) {
        match self.handler {
            Nr1Limits::General => Self::bounds_of(si).limits(),
            Nr1Limits::Period(p) => (true, p.hi(), p.lo()),
            _ => (false, self.upper, self.lower),
        }
    }

    /// Make the bounds `pair` of the general handler the bounds of the solve (+8 and +16), with their two values.
    /// O(1).
    fn set_gen_bounds(&mut self, si: &impl Nr1Interface, pair: [usize; 2]) {
        let b = Self::bounds_of(si);
        self.bound_index = pair;
        self.lower = b.upper_value(pair[0]);
        self.upper = b.lower_value(pair[1]);
    }

    /// `DCM2_limit_handler::BH_bracket_parameter(&upper, &lower, &x, mg, flag)` (0x2b9b00, slot 7) on the value `x`
    /// with the accuracy a of slot 11: an x more than the upper value plus a becomes the upper value, and an x less
    /// than the lower value minus a becomes the lower value. Each of the two gives `false`. O(1).
    ///
    /// The two compares are `comisd` with `jbe` and `ja`, as in [`Self::initialise`], thus a NaN x is in the bounds.
    /// Slot 7 of `DCM2_function_limits` (vtable 0xdbe340, read with `gdb`) and of `DCM2_para_limits` (vtable
    /// 0xd8c8b0) is this base function.
    ///
    /// The limits of an ellipse (`DCM2_ellipse_limits::BH_bracket_parameter`, 0x2b9c80) and of a periodic curve
    /// (`DCM2_period_limits::BH_bracket_parameter`, 0x2ba1c0) map x as in [`bracket_limits`] and give `true`. A
    /// [`Nr1Limits::General`] handler gives `GenBounds::bracket_parameter` with the flag 0.
    ///
    /// The result is the success, x after the bracket, and the two values of the bounds of the bracket: the upper
    /// value of the lower bound and the lower value of the upper bound.
    fn bracket_copy(&self, si: &impl Nr1Interface, x: f64, relative: f64) -> (bool, f64, f64, f64) {
        match self.handler {
            Nr1Limits::Ellipse { .. } | Nr1Limits::Period(_) => {
                let b = bracket_limits(self.handler, x, self.lower, self.upper, relative);
                (b.ok, b.x, b.lower, b.upper)
            }
            Nr1Limits::General => {
                let b = Self::bounds_of(si);
                let mut at = x;
                match b.bracket_parameter(&mut at, false) {
                    Some(pair) => (true, at, b.upper_value(pair[0]), b.lower_value(pair[1])),
                    None => (false, at, self.lower, self.upper),
                }
            }
            Nr1Limits::Default | Nr1Limits::Bounds { .. } | Nr1Limits::Curve { .. } => {
                let accuracy = self.parameter_accuracy(si, relative);
                let (ok, at) = if !crate::branch::jbe(x, self.upper + accuracy) {
                    (false, self.upper)
                } else if self.lower - accuracy > x {
                    (false, self.lower)
                } else {
                    (true, x)
                };
                (ok, at, self.lower, self.upper)
            }
        }
    }

    /// `BH_bracket_parameter(&upper, &lower, &x, mg, flag)` (slot 7) of a copy of `x` (refer to
    /// [`Self::bracket_copy`]) for `estimate_zero_gradient` (0x747280) and `estimate_zero_value` (0x7473e0): the
    /// copy, and the bound values of the bracket, or of `BH_limits` (slot 6) for a failed bracket. O(1).
    fn bracket_or_limits(&self, si: &impl Nr1Interface, x: f64, relative: f64) -> (f64, f64, f64) {
        let (ok, at, lower, upper) = self.bracket_copy(si, x, relative);
        if ok {
            return (at, lower, upper);
        }
        let (_, hi, lo) = self.handler_limits(si);
        (at, lo, hi)
    }

    /// The probe of `estimate_zero_gradient` (0x747280) and `estimate_zero_value` (0x7473e0): with h = 1e-4, x + h if
    /// the upper value is more than x + h (`comisd` with `ja`). Else `None` if x − h is not more than the lower value
    /// (`comisd` with `jbe`), else x − h with h = −1e-4 (the double at 0xba1608). O(1).
    fn probe(x: f64, lower: f64, upper: f64) -> Option<(f64, f64)> {
        let h = ZERO_GRADIENT_STEP;
        if upper > x + h {
            return Some((x + h, h));
        }
        let below = x - h;
        if crate::branch::jbe(below, lower) {
            return None;
        }
        Some((below, -ZERO_GRADIENT_STEP))
    }

    /// `DCM2_newtraph_1D::estimate_zero_gradient(x, &out, mg)` (0x747280): the parameter offset from x to the point
    /// where the derivative is 0, from a parabola through two values. The result is `None` if a call of the function
    /// fails, if x is at the two bounds, or if the parabola is flat. O(1): two evaluations.
    ///
    /// The function gives (r₀, d₀) at x. Then [`Self::bracket_or_limits`] of a copy x′ of x and the probe of
    /// [`Self::probe`] give r₁. Then c = (2·((r₁ − r₀) − d₀·h))/(h·h). If |c| is not more than `relative`, the result
    /// is `None`. Else d₀/(c + c).
    fn estimate_zero_gradient(&self, si: &mut impl Nr1Interface, x: f64, relative: f64) -> Option<f64> {
        let (mut r0, mut d0) = (0.0, 0.0);
        if !si.data(&mut r0, &mut d0, x) {
            return None;
        }
        let (at, lower, upper) = self.bracket_or_limits(si, x, relative);
        let (probe, h) = Self::probe(at, lower, upper)?;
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

    /// `DCM2_newtraph_1D::estimate_zero_value(x, &out, mg)` (0x7473e0): the parameter offset from x to the zero of the
    /// residual on a parabola through two values. The result is `None` if a call of the function fails, if x is at
    /// the two bounds, if the parabola is flat, or if it has no zero. O(1): two evaluations.
    ///
    /// As [`Self::estimate_zero_gradient`] up to c. If |c| is not more than `relative`, `None`. With q = (c + c)·r₀:
    /// if d₀² < q (`comisd` with `jnb` to the next step), `None`. Else (√(d₀² − q) − d₀)/c.
    fn estimate_zero_value(&self, si: &mut impl Nr1Interface, x: f64, relative: f64) -> Option<f64> {
        let (mut r0, mut d0) = (0.0, 0.0);
        if !si.data(&mut r0, &mut d0, x) {
            return None;
        }
        let (at, lower, upper) = self.bracket_or_limits(si, x, relative);
        let (probe, h) = Self::probe(at, lower, upper)?;
        let (mut r1, mut d1) = (0.0, 0.0);
        if !si.data(&mut r1, &mut d1, probe) {
            return None;
        }
        let c = (((r1 - r0) - d0 * h) + ((r1 - r0) - d0 * h)) / (h * h);
        if crate::branch::jbe(c.abs(), relative) {
            return None;
        }
        let q = (c + c) * r0;
        let square = d0 * d0;
        if crate::branch::jb(square, q) {
            return None;
        }
        Some((d3u::maths::sqrt(square - q) - d0) / c)
    }

    /// `DCM2_newtraph_1D::determine_initial_step_size(x, accuracy, &step, estimate, mg)` (0x7489d0): the first step
    /// of [`Self::step_over_turning_pt`] (with `estimate_zero_gradient`) and of the brackets of the solving mode 2
    /// (with `estimate_zero_value`, `zero_value`). The result is `None` if the function fails at x. O(1): a maximum
    /// of three evaluations.
    ///
    /// With a result g of the estimate, v = |0.1·g|. Else the function at x gives (r, d): v = |(0.01·r)/d| if |d| is
    /// more than `relative`, else 1e-4. The step is 1e-4 if `accuracy` is more than v, else v.
    fn determine_initial_step_size(
        &self,
        si: &mut impl Nr1Interface,
        x: f64,
        accuracy: f64,
        relative: f64,
        zero_value: bool,
    ) -> Option<f64> {
        let estimate = if zero_value {
            self.estimate_zero_value(si, x, relative)
        } else {
            self.estimate_zero_gradient(si, x, relative)
        };
        let v = if let Some(g) = estimate {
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
    /// 1. x′ is x after [`Self::bracket_copy`] (the kind 0 if it fails). The function at x′ gives (r, d), and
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
    ///    step. A t nearer to a bound than a: the bounds have no discontinuity, and `BH_next_lower` or `BH_next_higher`
    ///    (slots 10 and 9) follows ([`Self::wrap_over_bound`]). No next interval gives the kind 0. Else t goes to
    ///    the wrapped value, the step becomes the signed step of step 1 again, and the function at t gives (r, d) with
    ///    no prediction. The tests of step 4 follow.
    ///
    /// The `gdb` census of the mode 1 in the CAD sessions 2794, 409, 1759, and 3491: `DCM2_pp_lpa_data` with the
    /// default limits ±1e10 (`DCM2_function_limits`, vtable 0xdbe340) of an ellipse. Refer to
    /// [`Self::turning_point_tail`].
    ///
    /// # Panics
    ///
    /// For a [`Nr1Limits::General`] handler (its discontinuities, task CB.P), and for a failure of
    /// [`Self::determine_initial_step_size`].
    fn step_over_turning_pt(&self, si: &mut impl Nr1Interface, x: f64, turn: bool, relative: f64) -> (i32, f64) {
        assert!(
            self.handler != Nr1Limits::General,
            "step_over_turning_pt (0x748ad0) with a DCM2_gen_bound_handler (BH_next_higher, 0x2b9f20) comes with task \
             CB.P"
        );
        let accuracy = self.parameter_accuracy(si, relative);
        let (ok, start, _, _) = self.bracket_copy(si, x, relative);
        if !ok {
            return (0, x);
        }
        let (mut r, mut d) = (0.0, 0.0);
        if !si.data(&mut r, &mut d, start) {
            return (0, x);
        }
        let step = self.determine_initial_step_size(si, start, accuracy, relative, false).expect(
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
            let mut wrapped = None;
            if i != 0 {
                if 0.0 > (last - start) * (t - start) {
                    return (0, x);
                }
                let near = if self.lower + accuracy > t {
                    Some(false)
                } else if t > self.upper - accuracy {
                    Some(true)
                } else {
                    None
                };
                if let Some(upper) = near {
                    let Some(w) = self.wrap_over_bound(upper, accuracy) else {
                        return (0, x);
                    };
                    wrapped = Some(w);
                }
            }
            if let Some(w) = wrapped {
                // LABEL_27 (0x748d75): the function at the wrapped t, and the first signed step again, with no
                // prediction.
                t = w;
                step = signed;
                if !si.data(&mut r, &mut d, t) {
                    return (0, x);
                }
            } else {
                let (mut r1, mut d1) = (0.0, 0.0);
                if !si.data(&mut r1, &mut d1, t) {
                    return (0, x);
                }
                let predicted = d * step + r;
                r = r1;
                let ratio = (predicted - r1).abs() / (r1.abs() + relative);
                d = d1;
                step = if 0.1 > ratio { step * 1.5 } else { step * 0.5 };
            }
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

    /// The wrap of [`Self::step_over_turning_pt`] (0x748d35 and 0x748f0f) at the lower or the `upper` bound of the
    /// walk, with the accuracy a: `BH_next_lower` (slot 10) or `BH_next_higher` (slot 9) of the handler with the
    /// flag 1. The result is the new t, or `None` if the handler has no next interval. O(1).
    ///
    /// `DCM2_limit_handler::BH_next_lower` (0x2b9bd0, of each handler but the periodic one) gives 0.
    /// `DCM2_period_limits` (0x2b9dc0) gives its two limits again: then t is the lower value of the new upper bound
    /// minus a·5 (hi − a·5) after the lower bound, or (a·5) plus the upper value of the new lower bound (lo) after the
    /// upper bound. The double 5.0 is at 0xb8fa10.
    fn wrap_over_bound(&self, upper: bool, accuracy: f64) -> Option<f64> {
        let Nr1Limits::Period(p) = self.handler else {
            return None;
        };
        Some(if upper {
            accuracy * 5.0 + p.lo()
        } else {
            p.hi() - accuracy * 5.0
        })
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
        if !self.initialise(si, limits, relative, geometry.map(|g| g.accuracy)) {
            (self.status, self.failure) = (0, 0);
            self.result = self.x;
            return (false, None);
        }
        self.check_parameters(si, angular, relative);
        self.status = 1;
        self.failure = 0;
        let start = self.x;
        let mut out = start;
        self.find_brackets_around_solution(si, relative);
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
        let mut limit = ITERATIONS;
        // Slot 73 of the geometry: an ellipse (`parametric_n_discons`, 0x449fd0, `xor eax, eax`) and a spline (a
        // discontinuity map with the count 0) give 0. A parametric curve gives the count of its map: the general
        // handler has the count plus 2 bounds.
        let discontinuities = si
            .gen_bounds()
            .map_or(0, |b| i32::try_from(b.count() - 2).unwrap_or(i32::MAX));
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
            // discontinuities plus 39 is not less than the limit.
            if self.active.is_some() && discontinuities + 39 >= limit {
                limit = iteration + ITERATIONS;
            }
            // The solving mode 2 with `NR1_use_bracketed_solver`: a step past a bracket (+208 with +224, else +216
            // with +225) ends at the bracket.
            if self.mode == 2 && si.use_bracketed_solver() {
                let x = self.x;
                if self.bracket_found[0] && self.bracket_start[0] > self.step + x {
                    self.step = self.bracket_start[0] - x;
                } else if self.bracket_found[1] && self.step + x > self.bracket_start[1] {
                    self.step = self.bracket_start[1] - x;
                }
            }
            if !self.reduce_residual(si, relative) || !self.update_bounds(si, angular, relative) {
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
            self.result = self.failing_limit_parameter(si);
            return (false, Some(out));
        }
        if limit == iteration {
            (self.status, self.failure) = (15, 0);
        }
        self.result = self.x;
        (false, Some(out))
    }

    /// The result +104 of a solve that stops at a limit (the statuses 7 and 8): `DCM2_find_limit_parameter`
    /// (0x7459c0) on the bound of the status, the lower bound (+8) for the status 7 and the upper bound (+16) for the
    /// status 8. `accept_action` (slot 9) of the bound calls the handler of its class, which writes the parameter of
    /// the limit into the local `rsp+0x28` of `nr_solve` (0x749de0). O(1).
    ///
    /// - A `DCM2_parametric_limit` (`handle_plim`, 0x744360) gives the value of the limit.
    /// - A discontinuity (`handle_dcon`, 0x744c10, or `handle_g1_dcon`, 0x744fa0) gives its upper value for the status
    ///   7, else its lower value.
    /// - A `DCM2_function_bound` (the handlers [`Nr1Limits::Default`] and [`Nr1Limits::Bounds`]), a
    ///   `DCM2_ellipse_limit` ([`Nr1Limits::Ellipse`]), and a `DCM2_periodic_limit` ([`Nr1Limits::Period`], and the
    ///   periodic limits of [`Nr1Limits::General`]) give the value of the bound.
    ///
    /// A defect of the original: `DCM2_find_limit_parameter` has no handler for the classes of the last item, thus
    /// `accept_action` calls the empty base functions (`handle_bnd` 0x2c2080, `handle_elim` 0x2c20e0, and
    /// `handle_periodic` 0x2c20b0), and `nr_solve` copies the uninitialised local `rsp+0x28` into +104 (the read at
    /// 0x74a4a5, the write at 0x74a4b3). The port gives the value of the bound: the parameter of the limit, which the
    /// name of the class and the two handlers of the other classes give.
    fn failing_limit_parameter(&self, si: &impl Nr1Interface) -> f64 {
        let upper = self.status == 8;
        let bound = if upper { self.upper } else { self.lower };
        if self.handler != Nr1Limits::General {
            return bound;
        }
        let i = self.bound_index[usize::from(upper)];
        let b = Self::bounds_of(si);
        match b.kind(i) {
            BoundKind::Discontinuity(_) if upper => b.lower_value(i),
            BoundKind::Discontinuity(_) => b.upper_value(i),
            BoundKind::LowerLimit | BoundKind::UpperLimit if !b.periodic() => b.lower_value(i),
            BoundKind::LowerLimit | BoundKind::UpperLimit => bound,
        }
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
    ///
    /// A [`Nr1Limits::General`] handler gives `GenBounds::bracket_parameter` with the current bounds set, and
    /// `BH_initialise` (0x2b9de0) writes 0 into the state of each of its bounds.
    fn initialise(
        &mut self,
        si: &impl Nr1Interface,
        limits: Nr1Limits,
        relative: f64,
        curve_accuracy: Option<f64>,
    ) -> bool {
        self.handler = limits;
        if limits == Nr1Limits::General {
            let b = Self::bounds_of(si);
            let mut x = self.x;
            let Some(pair) = b.bracket_parameter(&mut x, true) else {
                return false;
            };
            self.x = x;
            self.set_gen_bounds(si, pair);
            self.active = None;
            Self::bounds_of(si).initialise();
            return true;
        }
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
    ///
    /// The bounds of a [`Nr1Limits::General`] handler: the limits call the empty base functions too. A discontinuity
    /// (`DCM2_discontinuity::accept_action`, 0x2c0b50) gets its type, which reads its curve data. Only the type 2
    /// calls `handle_g1_dcon`, which calls slot 5 of the interface if the interface overrides it.
    ///
    /// # Panics
    ///
    /// For a discontinuity of the type 2 and an interface with its own slot 5 (task CB.P).
    fn check_parameters(&self, si: &mut impl Nr1Interface, angular: f64, relative: f64) {
        if self.handler != Nr1Limits::General {
            return;
        }
        let b = Self::bounds_of(si);
        let accuracy = b.accuracy();
        let x = self.x;
        let k = if crate::branch::jbe(self.bound_value(si, false, true) + accuracy, x) {
            if crate::branch::jbe(x, self.bound_value(si, true, false) - accuracy) {
                return;
            }
            1
        } else {
            0
        };
        let i = self.bound_index[k];
        if matches!(b.kind(i), BoundKind::Discontinuity(_)) && b.dcon_type(i, angular, relative) == 2 {
            assert!(
                si.solved_at_g1_dcon() != Some(true),
                "the status 5 of DCM2_check_discontinuity::handle_g1_dcon (0x744f40) in check_parameters (0x7476b0) \
                 comes with task CB.P"
            );
        }
    }

    /// `DCM2_newtraph_1D::find_brackets_around_solution(mg)` (0x7491c0): the two bracket flags become `false`, and the
    /// two bracket start values become x. O(1) for the solving modes 0 and 1. O(k) evaluations for the mode 2, a
    /// maximum of 64.
    ///
    /// The mode 2 with `NR1_use_bracketed_solver` (slot 9): the function at x gives r₀ (no brackets for a failure),
    /// and [`Self::determine_initial_step_size`] with `estimate_zero_value` and the accuracy of slot 11 gives the step
    /// s (no brackets for a failure). Then the upper bracket (+216, the flag +225) of [`Self::march_bracket`] with s,
    /// then the lower bracket (+208, the flag +224) with −s.
    fn find_brackets_around_solution(&mut self, si: &mut impl Nr1Interface, relative: f64) {
        let x = self.x;
        self.bracket_found = [false; 2];
        self.bracket_start = [x; 2];
        if self.mode != 2 || !si.use_bracketed_solver() {
            return;
        }
        let (mut r0, mut d0) = (0.0, 0.0);
        if !si.data(&mut r0, &mut d0, x) {
            return;
        }
        let accuracy = self.parameter_accuracy(si, relative);
        let Some(step) = self.determine_initial_step_size(si, x, accuracy, relative, true) else {
            return;
        };
        self.bracket_found[1] = self.march_bracket(si, 1, r0, step, relative);
        self.bracket_found[0] = self.march_bracket(si, 0, r0, -step, relative);
    }

    /// `DCM2_newtraph_1D::march_bracket(&b, r₀, s, mg)` (0x749030) on the bracket start value `k` (+208 for 0, +216
    /// for 1): a walk from b with the steps s, 1.5·s, 1.5²·s, … to a sign change of the residual from r₀. The result
    /// is `true` for a sign change. O(k) evaluations, a maximum of 30.
    ///
    /// `BH_bracket_parameter` of a copy b′ of b with the flag 0 ([`Self::bracket_copy`]): `false` for a failed
    /// bracket. With the shift e = b − b′, the low value is e plus the upper value of the lower bound and the high
    /// value is e plus the lower value of the upper bound. Then with r = r₀, while r·r₀ > 0 (`comisd` with `jbe`): b
    /// becomes `minsd(high, maxsd(low, b + s))` and s becomes 1.5·s, and the function at b gives r. A failure writes b′
    /// into b and gives `false`. A b at the high or at the low value, or the 30th step, ends the walk. The result is
    /// 0 > r·r₀.
    fn march_bracket(&mut self, si: &mut impl Nr1Interface, k: usize, r0: f64, step: f64, relative: f64) -> bool {
        let (ok, mapped, lower, upper) = self.bracket_copy(si, self.bracket_start[k], relative);
        if !ok {
            return false;
        }
        let shift = self.bracket_start[k] - mapped;
        let low = shift + lower;
        let high = shift + upper;
        let mut step = step;
        let mut r = r0;
        for _ in 0..30 {
            if crate::branch::jbe(r * r0, 0.0) {
                break;
            }
            let next = self.bracket_start[k] + step;
            step *= 1.5;
            // `maxsd` and `minsd`: the second operand for a NaN.
            let v = if low > next { low } else { next };
            let v = if high < v { high } else { v };
            self.bracket_start[k] = v;
            let mut d = 0.0;
            let mut rn = r;
            if !si.data(&mut rn, &mut d, v) {
                self.bracket_start[k] = mapped;
                return false;
            }
            r = rn;
            if v == high || v == low {
                break;
            }
        }
        0.0 > r * r0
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
            // `BH_limits` (0x2b9a00) of each handler but a periodic `DCM2_gen_bound_handler` gives 0.
            let (periodic, _, _) = self.handler_limits(si);
            let range = (self.upper - self.lower).abs();
            // `setnbe` of `comisd h, w`, then the OR with the result of `BH_limits` and the `xor 1`.
            bound_step = !periodic && crate::branch::jbe(h, range);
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
            return self.newton_step(si, angular, relative);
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
            return self.newton_step(si, angular, relative);
        }
        self.step_factor = self.step_factor_reset;
        // LABEL_34 with the bound flag (0x749750): `comisd` with `ja` (0x749781), then with `jbe` (0x749794).
        if near_lower > self.x {
            self.step_to_bound(si, false, angular, relative);
        } else if self.x > near_upper {
            self.step_to_bound(si, true, angular, relative);
        } else {
            self.take_newton_step(si);
        }
        self.status == ITERATING
    }

    /// LABEL_18 of `generate_step` (0x749300) with the derivative d (+168): n = |d|·x − s·r with s = 1 for d ≥ 0 (and
    /// a NaN), else −1. If n is in (lower·|d|, upper·|d|), the Newton step ([`Self::take_newton_step`]). An n at or
    /// below lower·|d| gives the step to the lower bound, and an n at or above upper·|d| the step to the upper bound
    /// ([`Self::step_to_bound`]). The result is `true` if the status is 6. O(1).
    fn newton_step(&mut self, si: &mut impl Nr1Interface, angular: f64, relative: f64) -> bool {
        let d_abs = self.derivative.abs();
        let sign = if self.derivative < 0.0 { -1.0 } else { 1.0 };
        let n = d_abs * self.x - sign * self.residual;
        // LABEL_18: `comisd` with `jnb` (0x74954f and 0x74955f), thus a NaN takes the Newton step.
        if self.lower * d_abs >= n {
            self.step_to_bound(si, false, angular, relative);
        } else if n >= self.upper * d_abs {
            self.step_to_bound(si, true, angular, relative);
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
        let accuracy = self.parameter_accuracy(si, relative);
        let (periodic, hi, lo) = self.handler_limits(si);
        let (x, lower, upper) = (self.x, self.lower, self.upper);
        let f = factor.abs();
        let near_lower = accuracy + lower > x;
        let near_upper = x > upper - accuracy;
        // `v9` and `v11` of the original: `true` selects the upper bound (+16). b₁ is the lower value of `v11`, and
        // b₂ is the upper value of `v9`.
        let (v9, v11) = match (near_lower, near_upper) {
            (true, true) => (false, true),
            (true, false) => (false, false),
            (false, true) => (true, true),
            (false, false) => {
                let solved_upper = self.solved_at_bound(si, true, angular, relative);
                let solved_lower = self.solved_at_bound(si, false, angular, relative);
                match (solved_upper, solved_lower) {
                    (true, false) => return self.residual / (x - (f + x)),
                    (true, true) => {
                        let to_upper = (upper - x).abs();
                        let sign = if (lower - x).abs() < to_upper { -1.0 } else { 1.0 };
                        return self.residual / (x - (sign * f + x));
                    }
                    (false, true) => return self.residual / (x - (x - f)),
                    (false, false) => (true, false),
                }
            }
        };
        let v1 = self.bound_value(si, v11, false) - accuracy;
        let (p1, p2) = if periodic {
            let p1 = map_to_period(v1, relative, hi, lo);
            let v2 = self.bound_value(si, v9, true) + accuracy;
            (p1, map_to_period(v2, relative, hi, lo))
        } else {
            // `maxsd` and `minsd` (0x7482fd and 0x748320): the second operand for a NaN.
            let p1 = if lo > v1 { lo } else { v1 };
            let v2 = accuracy + self.bound_value(si, v9, true);
            (p1, if hi < v2 { hi } else { v2 })
        };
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
        // The lower value of the lower bound, or the upper value of the upper bound.
        let base = if near_lower {
            self.bound_value(si, false, false)
        } else if near_upper {
            self.bound_value(si, true, true)
        } else {
            x
        };
        let denominator = x - (base + q);
        if relative > denominator.abs() {
            return 0.0;
        }
        self.residual / denominator
    }

    /// The test of a bound in step 1 of [`Self::fake_derivative`]: a discontinuity of the type 2 gives slot 5 of the
    /// interface (`NR1_solved_at_g1_dcon(dcon, false, false)`, the base gives `false`). Else the function at the
    /// value of the bound (the lower value of the upper bound, or the upper value of the lower bound) and slot 2
    /// (`NR1_solved`). O(1): one evaluation.
    fn solved_at_bound(&mut self, si: &mut impl Nr1Interface, upper: bool, angular: f64, relative: f64) -> bool {
        if self.handler == Nr1Limits::General {
            let i = self.bound_index[usize::from(upper)];
            let b = Self::bounds_of(si);
            if matches!(b.kind(i), BoundKind::Discontinuity(_)) && b.dcon_type(i, angular, relative) == 2 {
                return si.solved_at_g1_dcon().unwrap_or(false);
            }
        }
        let value = if upper { self.upper } else { self.lower };
        let (mut r, mut d) = (0.0, 0.0);
        let _ = si.data(&mut r, &mut d, value);
        si.solved(r)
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
    ///
    /// The bounds of a [`Nr1Limits::General`] handler: refer to [`Self::general_step`]. A `DCM2_periodic_limit` of a
    /// [`Nr1Limits::Period`] handler calls `handle_periodic` (0x744380): refer to [`Self::step_to_periodic_limit`].
    fn step_to_bound(&mut self, si: &mut impl Nr1Interface, upper: bool, angular: f64, relative: f64) {
        self.step = if self.handler == Nr1Limits::General {
            self.general_step(si, upper, angular, relative)
        } else if let Nr1Limits::Period(p) = self.handler {
            let k = usize::from(upper);
            let (step, state) =
                self.periodic_step(si, self.bound_states[k], p.value(upper), p.next_bound(upper), upper);
            if let Some(s) = state {
                self.bound_states[k] = s;
            }
            step
        } else {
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
            step
        };
        self.active = Some(upper);
        // LABEL_24: the active bound sets the factor of `fake_derivative` to its start value.
        self.step_factor = self.step_factor_reset;
    }

    /// `DCM2_step_action::get_step` (0x7450e0) on the lower or the `upper` bound of a [`Nr1Limits::General`]
    /// handler: the step of `accept_action` (slot 9) of the bound. O(1), and a maximum of one evaluation.
    ///
    /// - A discontinuity calls `handle_dcon` or `handle_g1_dcon` (the same function 0x745470): refer to
    ///   [`Self::step_over_discontinuity`].
    /// - A `DCM2_periodic_limit` calls `handle_periodic` (0x744380): refer to [`Self::step_to_periodic_limit`].
    /// - A `DCM2_parametric_limit` calls `handle_plim` (0x744d40). The bound of the index 1 of the handler is a
    ///   discontinuity, and the last bound is the limit itself, whose slot 8 (`discontinuity`) gives null. Thus the
    ///   function goes to `handle_bnd` ([`Self::general_handle_bnd`]).
    fn general_step(&mut self, si: &mut impl Nr1Interface, upper: bool, angular: f64, relative: f64) -> f64 {
        let i = self.bound_index[usize::from(upper)];
        let b = Self::bounds_of(si);
        match b.kind(i) {
            BoundKind::Discontinuity(_) => self.step_over_discontinuity(si, i, upper, angular, relative),
            BoundKind::LowerLimit | BoundKind::UpperLimit if b.periodic() => self.step_to_periodic_limit(si, i, upper),
            BoundKind::LowerLimit | BoundKind::UpperLimit => self.general_handle_bnd(si, i, upper),
        }
    }

    /// `DCM2_step_action::handle_bnd(bound, relative)` (0x744c40) on the bound `i` of a [`Nr1Limits::General`]
    /// handler, with its state s (+8): for s = 0, the step is the value of the bound (the lower value of the upper
    /// bound, else the upper value) minus x, and s becomes 2. For s = 2, the status 7 or 8 and s = 1. Else the
    /// status 17. The step is 0.0 for the two failures. O(1).
    fn general_handle_bnd(&mut self, si: &impl Nr1Interface, i: usize, upper: bool) -> f64 {
        let b = Self::bounds_of(si);
        match b.state(i) {
            0 => {
                let value = if upper { b.lower_value(i) } else { b.upper_value(i) };
                b.set_state(i, 2);
                value - self.x
            }
            2 => {
                (self.status, self.failure) = (7 + i32::from(upper), 0);
                b.set_state(i, 1);
                0.0
            }
            _ => {
                (self.status, self.failure) = (17, 0);
                0.0
            }
        }
    }

    /// `DCM2_step_action::handle_g1_dcon(dcon)` (0x745470) on the discontinuity `i`, the lower or the `upper` bound
    /// of the solve. The result is the step. O(1), and a maximum of two evaluations of curve data.
    ///
    /// 1. A discontinuity in the state 1 gives the status 18 and the step 0.0.
    /// 2. The near value v₈ is the lower value of an upper bound (else the upper value), and v₉ is the other value.
    ///    Then the type of the discontinuity ([`GenBounds::dcon_type`]).
    /// 3. `handle_end_dcon` ([`Self::end_of_curve_step`]) can give the step.
    /// 4. The type 1 with `NR1_solved_at_dcon` ([`Self::solved_at_discontinuity`]): x becomes v₈ with the status 5
    ///    and the step 0.0. The type 2 calls slot 5 of the interface.
    /// 5. Else the step is (v₉ − x) + (±2)·a (+2 for the upper bound) with the parametric accuracy a, and the state
    ///    becomes 3: the step goes over the discontinuity.
    ///
    /// # Panics
    ///
    /// For the status 5 of slot 5 of the interface (task CB.P).
    fn step_over_discontinuity(
        &mut self,
        si: &mut impl Nr1Interface,
        i: usize,
        upper: bool,
        angular: f64,
        relative: f64,
    ) -> f64 {
        let b = Self::bounds_of(si);
        if b.state(i) == 1 {
            (self.status, self.failure) = (18, 0);
            return 0.0;
        }
        let (near, far) = if upper {
            (b.lower_value(i), b.upper_value(i))
        } else {
            (b.upper_value(i), b.lower_value(i))
        };
        let kind = b.dcon_type(i, angular, relative);
        if let Some(step) = self.end_of_curve_step(si, i, upper) {
            return step;
        }
        if kind == 1 {
            if self.solved_at_discontinuity(si, i) {
                self.x = near;
                (self.status, self.failure) = (5, 0);
                return 0.0;
            }
        } else if kind == 2 {
            assert!(
                si.solved_at_g1_dcon() != Some(true),
                "the status 5 of DCM2_step_action::handle_g1_dcon (0x745470) at a corner comes with task CB.P"
            );
        }
        let b = Self::bounds_of(si);
        let sign = if upper { 2.0 } else { -2.0 };
        let step = (far - self.x) + sign * b.accuracy();
        b.set_state(i, 3);
        step
    }

    /// `DCM2_step_action::handle_end_dcon(dcon, relative)` (0x745110): `None` for a periodic curve (`BH_limits` of
    /// slot 199 of the curve gives 1). Else, with the parametric accuracy a, the far value v₉ and the near value v₇ of
    /// the discontinuity `i` (refer to [`Self::step_over_discontinuity`]), and the limit L of the side of the bound
    /// (hi for the upper bound) and the other limit L′: if a > |v₉ − L|, the step of `handle_bnd` on the
    /// discontinuity. Else if a > |v₇ − L′|, the step 0.0 and the state 1. Else `None`. O(1).
    fn end_of_curve_step(&mut self, si: &impl Nr1Interface, i: usize, upper: bool) -> Option<f64> {
        let b = Self::bounds_of(si);
        let (periodic, hi, lo) = b.limits();
        if periodic {
            return None;
        }
        let (near, far) = if upper {
            (b.lower_value(i), b.upper_value(i))
        } else {
            (b.upper_value(i), b.lower_value(i))
        };
        let (limit, other) = if upper { (hi, lo) } else { (lo, hi) };
        let accuracy = b.accuracy();
        if accuracy > (far - limit).abs() {
            return Some(self.general_handle_bnd(si, i, upper));
        }
        if accuracy > (near - other).abs() {
            b.set_state(i, 1);
            return Some(0.0);
        }
        None
    }

    /// `DCM2_parasolve_NR1D::NR1_solved_at_dcon(dcon)` (0x76e940, slot 4) of the interface at the discontinuity `i`.
    /// An interface with the base slot 4 gives `false` (the callers do not call it). O(1).
    ///
    /// - A discontinuity that is not tolerant: `pt_on_curve(G, true)` (the curve data of the active side, with the
    ///   transform), slot 13 (`get_data`), and `NR1_solved` of its residual.
    /// - A tolerant discontinuity: `true` if the residual r₁ of the lower side is solved. Else `true` if the residual
    ///   r₂ of the upper side is solved or r₁·r₂ < 0.
    fn solved_at_discontinuity(&mut self, si: &mut impl Nr1Interface, i: usize) -> bool {
        let b = Self::bounds_of(si);
        if !b.tolerant(i) {
            // The result of `get_data` is not read here.
            let c = b.pt_on_curve(i, true);
            return si.curve_data_residual(&c).is_some_and(|(_, r, _)| si.solved(r));
        }
        let lower = b.side_data(i, false);
        let mut r1 = 0.0;
        if let Some((ok, r, _)) = si.curve_data_residual(&lower) {
            r1 = r;
            if ok && si.solved(r) {
                return true;
            }
        }
        let upper = Self::bounds_of(si).side_data(i, true);
        si.curve_data_residual(&upper)
            .is_some_and(|(ok, r2, _)| ok && (si.solved(r2) || r1 * r2 < 0.0))
    }

    /// `DCM2_step_action::handle_periodic(limit, relative)` (0x744380) on the periodic limit `i`, the lower or the
    /// `upper` bound of the solve. The result is the step. O(1): one evaluation.
    ///
    /// A limit in the state 1 gives the status 18. Else the function at the value v of the limit: a residual that
    /// `NR1_solved` accepts makes x the value and the residual (+160) the new residual, with the status 2. Else the
    /// state becomes 3, and with n = `next_bound` (0x2c08f0) of the limit and s = x·|d| − (±1)·r (`scaled_new_t`,
    /// 0x7481b0, with +1 for d ≥ 0): for the upper bound, s < n·|d| gives the Newton step −(r/d), and for the lower
    /// bound n·|d| < s. Else the step is (n·99 + v)·0.01 − x.
    fn step_to_periodic_limit(&mut self, si: &mut impl Nr1Interface, i: usize, upper: bool) -> f64 {
        let b = Self::bounds_of(si);
        let (state, value, next) = (b.state(i), b.lower_value(i), b.next_bound(i));
        let (step, new_state) = self.periodic_step(si, state, value, next, upper);
        if let Some(s) = new_state {
            Self::bounds_of(si).set_state(i, s);
        }
        step
    }

    /// The steps of `DCM2_step_action::handle_periodic(limit, relative)` (0x744380) on a periodic limit with the
    /// state `state`, the value `value`, and `next_bound` `next`, the lower or the `upper` bound of the solve: refer
    /// to [`Self::step_to_periodic_limit`]. The result is the step and the new state of the limit (`None` for no
    /// change). O(1): one evaluation.
    fn periodic_step(
        &mut self,
        si: &mut impl Nr1Interface,
        state: i32,
        value: f64,
        next: f64,
        upper: bool,
    ) -> (f64, Option<i32>) {
        if state == 1 {
            (self.status, self.failure) = (18, 0);
            return (0.0, None);
        }
        let (mut r, mut d) = (0.0, 0.0);
        let _ = si.data(&mut r, &mut d, value);
        if si.solved(r) {
            self.x = value;
            self.residual = r;
            (self.status, self.failure) = (SOLVED, 0);
            return (0.0, None);
        }
        let slope = self.derivative.abs();
        let sign = if self.derivative >= 0.0 { 1.0 } else { -1.0 };
        let scaled = self.x * slope - sign * self.residual;
        // `comisd` with `jnb` (0x744425) and with `jb` (0x744468): a NaN takes the Newton step.
        let newton = if upper {
            crate::branch::jb(scaled, next * slope)
        } else {
            crate::branch::jb(next * slope, scaled)
        };
        let step = if newton {
            -(self.residual / self.derivative)
        } else {
            (next * 99.0 + value) * 0.01 - self.x
        };
        (step, Some(3))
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
    ///
    /// The bounds of a [`Nr1Limits::General`] handler: refer to [`Self::general_next_value`]. A change of the bounds
    /// (+8 or +16) clears the two sign flags (+226 and +227).
    fn update_bounds(&mut self, si: &mut impl Nr1Interface, angular: f64, relative: f64) -> bool {
        let Some(active) = self.active else {
            return self.status == ITERATING;
        };
        let before = self.bound_index;
        match self.handler {
            Nr1Limits::General => self.x = self.general_next_value(si, active, angular, relative),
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
            Nr1Limits::Period(p) => self.x = self.next_value_at_period_limit(p, active, relative),
            Nr1Limits::Default | Nr1Limits::Bounds { .. } => {}
        }
        self.active = None;
        if self.status == ITERATING {
            let (mut r, mut d) = (self.residual, self.derivative);
            let _ = si.data(&mut r, &mut d, self.x);
            (self.residual, self.derivative) = (r, d);
            self.find_brackets_around_solution(si, relative);
        }
        if self.bound_index != before {
            self.sign_found = [false; 2];
        }
        self.status == ITERATING
    }

    /// `DCM2_bound_update::get_next_value(bound, angular, relative)` (0x745690) on the lower or the `upper` bound of
    /// a [`Nr1Limits::General`] handler: the new x, which starts at x. O(1).
    ///
    /// - A discontinuity calls `handle_any_dcon` (0x7456c0): refer to [`Self::next_value_at_discontinuity`].
    /// - A `DCM2_periodic_limit` calls `handle_periodic(limit, relative)` (0x7446a0): refer to
    ///   [`Self::next_value_at_periodic_limit`].
    /// - A `DCM2_parametric_limit` calls `handle_plim` (0x744ce0): a limit in the state 2 that x left by more than
    ///   `relative` gets the state 0 again.
    fn general_next_value(&mut self, si: &mut impl Nr1Interface, upper: bool, angular: f64, relative: f64) -> f64 {
        let i = self.bound_index[usize::from(upper)];
        let b = Self::bounds_of(si);
        match b.kind(i) {
            BoundKind::Discontinuity(_) => self.next_value_at_discontinuity(si, i, upper, angular, relative),
            BoundKind::LowerLimit | BoundKind::UpperLimit if b.periodic() => {
                self.next_value_at_periodic_limit(si, i, upper, relative)
            }
            BoundKind::LowerLimit | BoundKind::UpperLimit => {
                if b.state(i) == 2 && (b.lower_value(i) - self.x).abs() > relative {
                    b.set_state(i, 0);
                }
                self.x
            }
        }
    }

    /// `DCM2_bound_update::handle_any_dcon(dcon)` (0x7456c0) on the discontinuity `i`, the lower or the `upper` bound
    /// of the solve. The result is the new x. O(1).
    ///
    /// A discontinuity in the state 2: with its near value (the lower value of the upper bound), the state becomes 0
    /// if |value − x| > `relative`, and x does not change. Else, with the parametric accuracy a, the near value v and
    /// the far value w, and the type:
    ///
    /// 1. If x did not pass the discontinuity (x ≤ v − a for the upper bound, v + a ≤ x for the lower bound), x does
    ///    not change.
    /// 2. `BH_next_higher` (upper) or `BH_next_lower` (lower) with `set`. No next interval gives the state 1 and x =
    ///    v ∓ 10·a (− for the upper bound).
    /// 3. The type 1 with `NR1_solved_at_dcon`: x becomes v with the status 5. The type 2 calls slot 5.
    /// 4. Else the new interval becomes the bounds of the solve, x becomes (u − v)·0.01 + w with u the near value of
    ///    the new bound on the far side (the lower value of the new upper bound, or the upper value of the new lower
    ///    bound), and the state of the discontinuity becomes 0.
    ///
    /// # Panics
    ///
    /// For the status 5 of slot 5 of the interface (task CB.P).
    fn next_value_at_discontinuity(
        &mut self,
        si: &mut impl Nr1Interface,
        i: usize,
        upper: bool,
        angular: f64,
        relative: f64,
    ) -> f64 {
        let b = Self::bounds_of(si);
        let x = self.x;
        if b.state(i) == 2 {
            let near = if upper { b.lower_value(i) } else { b.upper_value(i) };
            if (near - x).abs() > relative {
                b.set_state(i, 0);
            }
            return x;
        }
        let accuracy = b.accuracy();
        let (near, far) = if upper {
            (b.lower_value(i), b.upper_value(i))
        } else {
            (b.upper_value(i), b.lower_value(i))
        };
        let kind = b.dcon_type(i, angular, relative);
        let next = if upper {
            if crate::branch::jbe(x, near - accuracy) {
                return x;
            }
            b.next_higher(i, true)
        } else {
            if crate::branch::jbe(near + accuracy, x) {
                return x;
            }
            b.next_lower(i, true)
        };
        let Some(pair) = next else {
            b.set_state(i, 1);
            let sign = if upper { -10.0 } else { 10.0 };
            return sign * accuracy + near;
        };
        if kind == 1 {
            if self.solved_at_discontinuity(si, i) {
                (self.status, self.failure) = (5, 0);
                return near;
            }
        } else if kind == 2 {
            assert!(
                si.solved_at_g1_dcon() != Some(true),
                "the status 5 of DCM2_bound_update::handle_any_dcon (0x7456c0) at a corner comes with task CB.P"
            );
        }
        self.set_gen_bounds(si, pair);
        let b = Self::bounds_of(si);
        let across = if upper {
            b.lower_value(pair[1])
        } else {
            b.upper_value(pair[0])
        };
        let step = (across - near) * 0.01;
        b.set_state(i, 0);
        step + far
    }

    /// `DCM2_bound_update::handle_periodic(limit, relative)` (0x7446a0) on the periodic limit `i`, the lower or the
    /// `upper` bound of the solve. The result is the new x. O(1).
    ///
    /// With the value v of the limit: for the upper bound, an x that is not more than v − `relative` (for the lower
    /// bound, v + `relative` not more than x) gives the state 0 and no change. Else `BH_next_higher` (upper) or
    /// `BH_next_lower` (lower) with `set`: no next interval gives the state 1 and x = v. Else the new interval becomes
    /// the bounds of the solve, x moves by one period (− for the upper bound), and the state becomes 0.
    fn next_value_at_periodic_limit(&mut self, si: &impl Nr1Interface, i: usize, upper: bool, relative: f64) -> f64 {
        let b = Self::bounds_of(si);
        let x = self.x;
        let value = b.lower_value(i);
        let next = if upper {
            if crate::branch::jbe(x, value - relative) {
                b.set_state(i, 0);
                return x;
            }
            b.next_higher(i, true)
        } else {
            if crate::branch::jbe(value + relative, x) {
                b.set_state(i, 0);
                return x;
            }
            b.next_lower(i, true)
        };
        let Some(pair) = next else {
            b.set_state(i, 1);
            return value;
        };
        let period = b.period();
        let shift = if upper { -period } else { period };
        self.set_gen_bounds(si, pair);
        Self::bounds_of(si).set_state(i, 0);
        x + shift
    }

    /// `DCM2_bound_update::handle_periodic(limit, relative)` (0x7446a0) on the lower or the `upper` limit of a
    /// [`Nr1Limits::Period`] handler `p`: the steps of [`Self::next_value_at_periodic_limit`]. The result is the new x.
    /// O(1).
    ///
    /// `BH_next_higher` and `BH_next_lower` of `DCM2_period_limits` (0x2b9dc0) give the same two limits, thus the
    /// bounds of the solve do not change, and x past the limit moves by one period (− for the upper limit).
    fn next_value_at_period_limit(&mut self, p: PeriodLimits, upper: bool, relative: f64) -> f64 {
        let k = usize::from(upper);
        let x = self.x;
        let value = p.value(upper);
        // `comisd` with `ja` (0x7446ed) and with `jbe` (0x744720): a NaN x does not move.
        let stays = if upper {
            crate::branch::jbe(x, value - relative)
        } else {
            crate::branch::jbe(value + relative, x)
        };
        self.bound_states[k] = 0;
        if stays {
            return x;
        }
        let shift = if upper { -p.period() } else { p.period() };
        x + shift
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
    fn a_periodic_handler_maps_the_start_into_the_period() {
        /// The function r = x − 0.25 with the periodic limits [0, 1].
        struct Periodic(Affine);
        impl Nr1Interface for Periodic {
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
                None
            }
            fn limits(&self) -> Nr1Limits {
                Nr1Limits::Period(PeriodLimits::new(1.0, 0.0, 1.0))
            }
        }
        let mut f = Periodic(Affine {
            c: -0.25,
            k: 1.0,
            xs: Vec::new(),
            max: None,
        });
        let mut solver = Newton1d::default();
        assert_eq!(solver.nr_solve(&mut f, 2.25, ANGULAR, RELATIVE), (true, Some(0.25)));
        assert_eq!((solver.lower, solver.upper), (0.0, 1.0));
        assert_eq!(f.0.xs[0], 0.25);
    }

    /// A Newton step past the upper periodic limit goes to `handle_periodic` (0x744380): the function at the limit is
    /// solved, thus x becomes the limit with the status 2.
    #[test]
    fn a_step_past_a_periodic_limit_that_solves_at_the_limit_stops_there() {
        struct Sine;
        impl Nr1Interface for Sine {
            fn data(&mut self, r: &mut f64, d: &mut f64, x: f64) -> bool {
                *r = d3u::maths::sin(TAU * x);
                *d = TAU * d3u::maths::cos(TAU * x);
                true
            }
            fn solved(&self, r: f64) -> bool {
                1.0e-14 > r.abs()
            }
            fn solved_low(&self, r: f64) -> bool {
                1.0e-14 > r.abs()
            }
            fn max_step(&self) -> Option<f64> {
                None
            }
            fn limits(&self) -> Nr1Limits {
                Nr1Limits::Period(PeriodLimits::new(1.0, 0.0, 1.0))
            }
        }
        let mut solver = Newton1d::default();
        assert_eq!(solver.nr_solve(&mut Sine, 0.95, ANGULAR, RELATIVE), (true, Some(1.0)));
        assert_eq!(solver.status, SOLVED);
    }

    /// A solve that stops at a function bound gives the value of that bound as its result, where the original gives
    /// an uninitialised stack value (0x74a4a5).
    #[test]
    fn a_solve_that_stops_at_a_function_bound_gives_the_value_of_the_bound() {
        /// An affine function with the function bounds [0, 1].
        struct Bounded(Affine);
        impl Nr1Interface for Bounded {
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
                None
            }
            fn limits(&self) -> Nr1Limits {
                Nr1Limits::Bounds {
                    lo: 0.0_f64.to_bits(),
                    hi: 1.0_f64.to_bits(),
                }
            }
        }
        for (c, status, bound) in [(-5.0, 8, 1.0), (5.0, 7, 0.0)] {
            let mut f = Bounded(Affine {
                c,
                k: 1.0,
                xs: Vec::new(),
                max: None,
            });
            let mut solver = Newton1d::default();
            let (ok, _) = solver.nr_solve(&mut f, 0.5, ANGULAR, RELATIVE);
            assert_eq!(
                (ok, solver.status, solver.result),
                (false, status, bound),
                "the root {}",
                -c
            );
        }
    }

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
        assert!(solver.update_bounds(&mut f, ANGULAR, RELATIVE));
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

    /// The option 10120 gives the mode 2: the brackets march from the start, and the solution is the root.
    #[test]
    fn the_option_10120_gives_the_mode_2_with_the_brackets() {
        let mut f = Affine {
            c: -4.0,
            k: 1.0,
            xs: Vec::new(),
            max: None,
        };
        let mut solver = Newton1d::default();
        let (ok, value) = solver.run_solver(&mut f, 1.0, true, 0, ANGULAR, RELATIVE);
        assert!(ok);
        assert_eq!(value, Some(4.0));
        assert_eq!(solver.mode, 2);
        // The upper bracket finds the sign change, and the lower bracket does not.
        assert!(solver.bracket_found[1] && !solver.bracket_found[0]);
    }

    /// `find_nearest_to` of a handler with no period gives the solution nearer to the start.
    #[test]
    fn the_nearest_solution_with_no_period_is_the_nearer_one() {
        let f = Affine {
            c: 0.0,
            k: 1.0,
            xs: Vec::new(),
            max: None,
        };
        let solver = Newton1d::default();
        assert_eq!(solver.find_nearest_to(&f, 1.0, 3.0, 0.5, RELATIVE), 0.5);
        assert_eq!(solver.find_nearest_to(&f, 1.0, 1.5, 3.0, RELATIVE), 1.5);
        // An equal distance gives the second solution.
        assert_eq!(solver.find_nearest_to(&f, 1.0, 0.5, 1.5, RELATIVE), 1.5);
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
