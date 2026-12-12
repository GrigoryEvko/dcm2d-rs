//! The 2-D Newton solve of two non-linear equations with two unknown variables u and v: `DCM2_newtraph_2D`
//! (constructor 0x74ad10, vtable 0xd97500) with the interface `DCM2_SI_newtraph_2D`.
//!
//! `t_e_p_scale` (0x450280, `crate::construct::ellipse_scale`) makes the solver with a `DCM2_ell_po_data` (vtable
//! 0xd8f3d8) and calls `run_solver` (0x74bf10). `gdb` measured the path of the CAD seed 6824:
//!
//! 1. `initialise` brackets the two start values with the limit handlers of the interface (slots 1 and 2).
//! 2. The interface evaluates the two residuals and their four derivatives at the start (slot 0, `NR2_data`).
//! 3. `check_parameters` brackets the start values again, and does a test of the distance to each bound.
//! 4. The loop, a maximum of 40 times: `NR2_solved` (slot 5) stops the loop. Else `generate_step` (the Newton step
//!    of the 2 × 2 system, limited by `NR2_max_step_u` and `NR2_max_step_v`), `reduce_residual` (a maximum of 10
//!    halvings of the step), and `update_bounds`.
//!
//! A step that gets to a bound takes the `DCM2_nr2_step` action (vtable 0xd973b8) of `generate_step`
//! (`Newton2d::step_to_bound`), and `update_bounds` the `DCM2_nr2_bounds` action (vtable 0xd97400), whose
//! functions for a `DCM2_function_bound` and a `DCM2_parametric_limit` are the empty base functions, and for a
//! `DCM2_ellipse_limit` a map of the value into the period. A step with a small determinant
//! (`generate_zero_curvature_step`) goes to a bound in the direction of `zero_derivative_dir`. The counters of `DCM2_solve_statuses` (26 and 27) and
//! the worst counter 4 go to the log of the thread (`solve_statuses::record`), as in [`super::newton_1d`]. The field
//! documentation gives the offset of each field in `DCM2_newtraph_2D`.

use d3u::geom::Vec2;

use super::newton_1d::{BOUND, Nr1Geometry, Nr1Limits, bracket_limits};
use super::period_limits::PeriodLimits;
use super::solve_statuses::{Stat, Write, record};
use crate::model::help_parameter::ParametricLimits;

/// The length of the scaled step below which `generate_step` fails: the double 1e-20 at 0xb88cb0 (also the limit of
/// `D3U_normalise`).
const NORMALISE_LIMIT: f64 = 1e-20;

/// The minimum step of the base functions `DCM2_SI_newtraph_2D::NR2_min_step_u` (0x449fb0) and `NR2_min_step_v`
/// (0x449fc0): the double 1e-14 at 0xb90cd8.
pub const MIN_STEP: f64 = 1.0e-14;
/// The maximum number of iterations of `run_solver` (`cmp r13d, 28h`).
const ITERATIONS: i32 = 40;
/// The number of the halvings of the step in `reduce_residual` (`mov ebx, 0Ah`).
const HALVINGS: i32 = 10;
/// The status (+104) of a converged solve.
const SOLVED: i32 = 2;
/// The status (+104) during the iterations.
const ITERATING: i32 = 6;

/// The two residuals and their derivatives: `DCM2_nr2_derivs` (constructor 0x74aca0), +216 thru +256 of the solver.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct Nr2Derivs {
    /// The first residual (+0)
    pub r1: f64,
    /// The second residual (+8)
    pub r2: f64,
    /// ∂r1/∂u (+16)
    pub r1_u: f64,
    /// ∂r1/∂v (+24)
    pub r1_v: f64,
    /// ∂r2/∂u (+32)
    pub r2_u: f64,
    /// ∂r2/∂v (+40)
    pub r2_v: f64,
}

/// The interface `DCM2_SI_newtraph_2D` of the solver: the slots that the path of the port calls. A default method is
/// the base function of `DCM2_SI_newtraph_2D`.
pub trait Nr2Interface {
    /// Slot 0, `NR2_data(derivs, u, v)`: write the residuals and the derivatives at (u, v). The result is `false` if
    /// the evaluation fails.
    fn data(&mut self, derivs: &mut Nr2Derivs, u: f64, v: f64) -> bool;

    /// Slot 5, `NR2_solved(r1, r2)`.
    fn solved(&self, r1: f64, r2: f64) -> bool;

    /// Slot 6, `NR2_solved_low(r1, r2)`.
    fn solved_low(&self, r1: f64, r2: f64) -> bool;

    /// Slot 1, `NR2_bounds_u`: the limit handler of u, or `None` for the default handler with the bounds ±1e10.
    fn bounds_u(&self) -> Option<Nr1Limits> {
        None
    }

    /// Slot 2, `NR2_bounds_v`: the limit handler of v, or `None` for the default handler with the bounds ±1e10.
    fn bounds_v(&self) -> Option<Nr1Limits> {
        None
    }

    /// Slot 3, `NR2_max_step_u(u, &max)` (base 0x449f30, no maximum).
    fn max_step_u(&self, u: f64) -> Option<f64> {
        let _ = u;
        None
    }

    /// Slot 4, `NR2_max_step_v(v, &max)` (base 0x449f40, no maximum).
    fn max_step_v(&self, v: f64) -> Option<f64> {
        let _ = v;
        None
    }

    /// Slot 13, `NR2_min_step_u()` (base 0x449fb0): 1e-14.
    fn min_step_u(&self) -> f64 {
        MIN_STEP
    }

    /// Slot 14, `NR2_min_step_v()` (base 0x449fc0): 1e-14.
    fn min_step_v(&self) -> f64 {
        MIN_STEP
    }

    /// Slot 15, `u_geom()`: the geometry of u, which snaps a value of u (slot 227), or `None`.
    fn u_geometry(&self) -> Option<Nr1Geometry> {
        None
    }

    /// Slot 16, `v_geom()`: the geometry of v, or `None`.
    fn v_geometry(&self) -> Option<Nr1Geometry> {
        None
    }

    /// Slot 61 of the geometry of the variable `i` (0 for u, 1 for v) at `t`, with the arguments (null, null, &P″,
    /// null, 1, t, 2, 0) of `generate_zero_curvature_step` (0x74b1f0): P″, the second derivative (the third pointer,
    /// as in `DCM2_parametric_derivatives`, 0x77c850), with the transform and the side `DCM_PN_DEFAULT`. Only an
    /// interface with a geometry of the variable gets this call.
    ///
    /// # Panics
    ///
    /// The base function stops: the interface has no curve for the zero curvature step.
    fn geometry_second_derivative(&self, i: usize, t: f64) -> Vec2 {
        let _ = t;
        panic!(
            "slot 61 of the geometry of the variable {i} in generate_zero_curvature_step (0x74b1f0) of this interface comes with task B.3"
        )
    }

    /// Slot 66 (`has_limits(&hi, &lo)`) of the geometry of the variable `i`, for `zero_derivative_dir` (0x746be0).
    ///
    /// # Panics
    ///
    /// The base function stops: the interface has no curve for the zero curvature step.
    fn geometry_limits(&self, i: usize) -> ParametricLimits {
        panic!(
            "slot 66 of the geometry of the variable {i} in zero_derivative_dir (0x746be0) of this interface comes with task B.3"
        )
    }

    /// Slot 199 (`bounds_handler`) of the geometry of the variable `i`, for `zero_derivative_dir` (0x746be0): `None`
    /// for a geometry with no handler.
    ///
    /// # Panics
    ///
    /// The base function stops: the interface has no curve for the zero curvature step.
    fn geometry_bounds_handler(&self, i: usize) -> Option<Nr1Limits> {
        panic!(
            "slot 199 of the geometry of the variable {i} in zero_derivative_dir (0x746be0) of this interface comes with task B.3"
        )
    }
}

/// The number of the walks of the bound handler in `zero_derivative_dir` (0x746be0): the counter 99 at `rsp+4Ch`.
const ZERO_DIR_WALKS: i32 = 99;

/// The state of one 2-D Newton solve: the fields of `DCM2_newtraph_2D` that the path of the port reads. Index 0 is u
/// and index 1 is v.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Newton2d {
    /// The failure kind (+96): the solve writes 0
    pub failure: i32,
    /// The status (+104): 1 at the start, 6 during the iterations, 2 for a converged solve, 0 for a failed
    /// `initialise`, 17 for a failed evaluation or step, 16 for a residual that does not decrease, and 3, 4, or 15
    /// for a solve that did not converge
    pub status: i32,
    /// The result (+144, +152)
    pub result: [f64; 2],
    /// The step (+184, +192)
    pub step: [f64; 2],
    /// The variable values (+200, +208)
    pub x: [f64; 2],
    /// The residuals and the derivatives at x (+216)
    pub derivs: Nr2Derivs,
    /// The values of the lower bounds of u and v (the bound objects +8 and +24)
    pub lower: [f64; 2],
    /// The values of the upper bounds of u and v (the bound objects +16 and +32)
    pub upper: [f64; 2],
    /// The active bounds of u (+40) and v (+48): `Some(false)` for the lower bound, `Some(true)` for the upper bound,
    /// and `None` with no active bound
    pub active: [Option<bool>; 2],
    /// The state (the dword +8 of the bound object) of the lower and the upper bound of u and of v: 0 after
    /// `BH_initialise`, and 2 after a step to the bound
    pub bound_states: [[i32; 2]; 2],
    /// The limit handlers of u (+80) and v (+88), which select the bound classes
    pub handlers: [Nr1Limits; 2],
}

impl Default for Newton2d {
    /// The constructor `DCM2_newtraph_2D(SI)` (0x74ad10): the status 1, and the bounds of the default limit handler
    /// (`initialise`, 0x7469d0).
    fn default() -> Self {
        Self {
            failure: 0,
            status: 1,
            result: [0.0; 2],
            step: [0.0; 2],
            x: [0.0; 2],
            derivs: Nr2Derivs::default(),
            lower: [-BOUND; 2],
            upper: [BOUND; 2],
            active: [None; 2],
            bound_states: [[0; 2]; 2],
            handlers: [Nr1Limits::Default; 2],
        }
    }
}

impl Newton2d {
    /// `DCM2_newtraph_2D::run_solver(&u, &v, u0, v0, mg, g2)` (0x74bf10). The result is the output pair (u, v) of a
    /// solve that succeeds, or `None`. `angular` and `relative` are A and ε₁₀ of the manager globals (+96, +104). O(k)
    /// in the iterations, a maximum of 40, each with a maximum of 11 evaluations.
    ///
    /// 1. The start value of u (of v) is `snapped_parameter` (slot 227) of `u_geom` (of `v_geom`) if the interface
    ///    has one. x gets the start values, then `initialise` (slot 0). A failure gives the status 0 and `None`.
    /// 2. The status 1. The output is x. The evaluation at x; a failure gives the status 17 and `None`.
    /// 3. The status 6, the flag of `NR2_solved_low` at the start, and `check_parameters` with the start values.
    /// 4. The loop. `NR2_solved` gives the status 2 and the output x.
    /// 5. After the loop: the status 5 gives the output x. Else the flag of the start gives the status 3 and the
    ///    output of the start values. Else `NR2_solved_low` gives the status 4 and the output x. Else 40 iterations
    ///    with a status that is not 7 thru 14 give the status 15, and the result is `None`.
    ///
    /// The result (+144) is x at each end, but the start values for the status 3.
    ///
    /// # Panics
    ///
    /// For a small determinant (`generate_zero_curvature_step`): task B.3.
    pub fn run_solver(
        &mut self,
        si: &mut impl Nr2Interface,
        start: [f64; 2],
        angular: f64,
        relative: f64,
    ) -> Option<[f64; 2]> {
        let mut start = start;
        if let Some(g) = si.u_geometry() {
            start[0] = g.snapped_parameter(start[0]);
        }
        if let Some(g) = si.v_geometry() {
            start[1] = g.snapped_parameter(start[1]);
        }
        self.x = start;
        if !self.initialise(si, relative) {
            (self.status, self.failure) = (0, 0);
            self.result = self.x;
            return None;
        }
        (self.status, self.failure) = (1, 0);
        let mut derivs = self.derivs;
        let ok = si.data(&mut derivs, self.x[0], self.x[1]);
        self.derivs = derivs;
        if !ok {
            (self.status, self.failure) = (17, 0);
            self.result = self.x;
            return None;
        }
        (self.status, self.failure) = (ITERATING, 0);
        let low_at_start = si.solved_low(self.derivs.r1, self.derivs.r2);
        if self.check_parameters(si, start, relative) {
            // The bound actions give the status 5 and the outputs. The port stops before them.
            self.result = self.x;
            return Some(self.x);
        }
        // The solve status 27 of the g2 globals of the caller gets 1. Each end of the loop gives the iteration count to
        // the status 26 and to the worst value 4 (refer to `solve_statuses::record`).
        record(Write::Increment(Stat::Nr2Calls, 1));
        let mut iteration = 0;
        loop {
            if si.solved(self.derivs.r1, self.derivs.r2) {
                (self.status, self.failure) = (SOLVED, 0);
                self.result = self.x;
                record(Write::Increment(Stat::Nr2TotLoops, iteration));
                record(Write::Worst(Stat::WorstNr2Steps, iteration));
                return Some(self.x);
            }
            if !self.generate_step(si, angular, relative)
                || !self.reduce_residual(si)
                || !self.update_bounds(si, relative)
            {
                break;
            }
            iteration += 1;
            if iteration == ITERATIONS {
                break;
            }
        }
        record(Write::Increment(Stat::Nr2TotLoops, iteration));
        record(Write::Worst(Stat::WorstNr2Steps, iteration));
        if self.status == 5 {
            self.result = self.x;
            return Some(self.x);
        }
        if low_at_start {
            (self.status, self.failure) = (3, 0);
            self.result = start;
            return Some(start);
        }
        if si.solved_low(self.derivs.r1, self.derivs.r2) {
            (self.status, self.failure) = (4, 0);
            self.result = self.x;
            return Some(self.x);
        }
        if iteration == ITERATIONS && !(7..=14).contains(&self.status) {
            (self.status, self.failure) = (15, 0);
        }
        self.result = self.x;
        None
    }

    /// `DCM2_newtraph_2D::initialise(mg)` (slot 0, 0x7469d0): the limit handlers of u and v (slots 1 and 2 of the
    /// interface, or the default handler), and `BH_bracket_parameter` (slot 7) of x in each handler. The result is
    /// `false` if one bracket fails. `BH_initialise` (slot 5, 0x2b99e0) gives `true`. O(1).
    fn initialise(&mut self, si: &impl Nr2Interface, relative: f64) -> bool {
        self.active = [None; 2];
        self.bound_states = [[0; 2]; 2];
        self.bracket(si, relative)
    }

    /// The two brackets of [`Self::initialise`] and [`Self::check_parameters`]: u, then v if u succeeds. O(1).
    ///
    /// The limits of a curve (`DCM2_para_limits`) use the base `DCM2_limit_handler::BH_bracket_parameter` (0x2b9b00)
    /// with the accuracy of [`Self::parameter_accuracy`] ([`crate::construct::spline_root::bracket_parameter`]).
    fn bracket(&mut self, si: &impl Nr2Interface, relative: f64) -> bool {
        let handlers = [
            si.bounds_u().unwrap_or(Nr1Limits::Default),
            si.bounds_v().unwrap_or(Nr1Limits::Default),
        ];
        self.handlers = handlers;
        for (i, limits) in handlers.into_iter().enumerate() {
            let b = if let Nr1Limits::Curve { lo, hi } = limits {
                let (lo, hi) = (f64::from_bits(lo), f64::from_bits(hi));
                let a = Self::parameter_accuracy(si, i, limits, relative);
                let x = self.x[i];
                let (ok, x) = if !crate::branch::jbe(x, hi + a) {
                    (false, hi)
                } else if lo - a > x {
                    (false, lo)
                } else {
                    (true, x)
                };
                super::newton_1d::Bracketed {
                    ok,
                    x,
                    lower: lo,
                    upper: hi,
                }
            } else {
                bracket_limits(limits, self.x[i], -BOUND, BOUND, relative)
            };
            (self.x[i], self.lower[i], self.upper[i]) = (b.x, b.lower, b.upper);
            if !b.ok {
                return false;
            }
        }
        true
    }

    /// `BH_parameter_accuracy(relative)` (slot 11) of the limit handler of the variable `i`: the parametric accuracy
    /// (slot 187) of the geometry of the variable (`u_geom` or `v_geom`) for the limits of a curve
    /// (`DCM2_para_limits`, 0x2b9c60), else `relative`. O(1).
    ///
    /// # Panics
    ///
    /// For the limits of a curve on an interface with no geometry of the variable.
    fn parameter_accuracy(si: &impl Nr2Interface, i: usize, limits: Nr1Limits, relative: f64) -> f64 {
        if !matches!(limits, Nr1Limits::Curve { .. }) {
            return relative;
        }
        let geometry = if i == 0 { si.u_geometry() } else { si.v_geometry() };
        geometry
            .expect("an interface with the limits of a curve has the geometry of the variable")
            .accuracy
    }

    /// `DCM2_newtraph_2D::check_parameters(u0, v0, &u, &v, mg)` (0x74aeb0): x gets the start values, and the two
    /// brackets of [`Self::initialise`] run again. A failed bracket gives `false`. Then, with the accuracy
    /// `BH_parameter_accuracy(ε₁₀)` (slot 11, [`Self::parameter_accuracy`]), u is near a bound if the accuracy is more
    /// than |u − lower| or |u − upper| (`comisd` with `jbe` to the next test, thus a NaN is not near), and the same
    /// for v. A value near a bound gets the bound action (slot 9 of the bound, `accept_action`) with
    /// `DCM2_check_u_discontinuity` (vtable 0xd97448) or `DCM2_check_v_discontinuity` (vtable 0xd97490). These two
    /// actions replace only `handle_g1_dcon` (0x744e80 and 0x744ee0). The bounds of the port are a
    /// `DCM2_function_bound` (the default handler and [`Nr1Limits::Bounds`]), a `DCM2_ellipse_limit`, and a
    /// `DCM2_parametric_limit` (the limits of a curve), whose `accept_action` (0x2bf9d0, 0x2bf910, 0x2bf970) calls the
    /// base `handle_bnd`, `handle_elim`, or `handle_plim` of the action, which do nothing. Thus the byte +16 of the action
    /// stays 0, and the result is `false`. O(1).
    fn check_parameters(&mut self, si: &impl Nr2Interface, start: [f64; 2], relative: f64) -> bool {
        self.x = start;
        let _ = self.bracket(si, relative);
        false
    }

    /// `DCM2_newtraph_2D::generate_step(A, ε₁₀)` (0x74b520): the Newton step of the 2 × 2 system. The result is
    /// `true` for a step that does not get to a bound, else the status 6 thru 14 after the bound action. O(1).
    ///
    /// With the derivatives at x, det = r2_v·r1_u − r2_u·r1_v and D = |det|:
    ///
    /// 1. If ε₁₀ > D (`comisd` with `ja`, thus a NaN continues), [`Self::generate_zero_curvature_step`]`(A, ε₁₀)`.
    ///    Its success gives `true`, and its failure the status 17 and `false` (0x74b950).
    /// 2. s = −1.0 if 0 ≥ det (`cmpnltsd`, thus also for a NaN), else 1.0. du = ((r1_v·r2 − r2_v·r1)·s)/D and dv =
    ///    ((r1·r2_u − r2·r1_u)·s)/D.
    /// 3. `NR2_max_step_u(u)`: a maximum m with |du| > m gives du = −m if du < 0, else m. The same for dv with
    ///    `NR2_max_step_v(v)`.
    /// 4. With U = u·D + du·D: if lower(u)·D ≥ U (`comisd` with `jb`), the step of u is lower(u) − u and u gets to the
    ///    bound. Else if U ≥ upper(u)·D (`comisd` with `jb`), the step is upper(u) − u and u gets to the bound. Else
    ///    the step is (du·D)/D. The same for v with V = v·D + dv·D. A variable at a bound gets that bound as its active
    ///    bound (+40 or +48). An active bound of an earlier step stays until `update_bounds` or `scale_step` clears it.
    /// 5. With no active bound, the result is `true`.
    /// 6. Else the scaled step (du·D, dv·D) with a length of 1e-20 or less (`comisd` with `jbe`) gives the status 17 and
    ///    `false`. Its unit vector d is the direction of the action. With one active bound, the action goes to it. With
    ///    two, and s the int of the code (1 for two lower or two upper bounds of this step, −1 for one of each, and 0
    ///    for an active bound of an earlier step): if the parametric accuracy of u is more than |step_u| and |step_v|,
    ///    a v bound that is not a limit (`is_limit`, slot 6) with the state 2 of u and not of v keeps only v, and else
    ///    a u bound that is not a limit with the state 2 of v and not of u keeps only u. Else the cross product of
    ///    (step_u, step_v)·s and d keeps u if it is 0 or less (`jbe`, also for a NaN), and v if it is more. The other
    ///    variable has no active bound, and [`Self::step_to_bound`] follows.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::generate_zero_curvature_step`] and of [`Self::step_to_bound`].
    fn generate_step(&mut self, si: &mut impl Nr2Interface, angular: f64, relative: f64) -> bool {
        let d = self.derivs;
        let det = d.r2_v * d.r1_u - d.r2_u * d.r1_v;
        let size = det.abs();
        if relative > size {
            // 0x74b950: a zero curvature step that fails gives the status 17.
            if self.generate_zero_curvature_step(si, angular, relative) {
                return true;
            }
            (self.status, self.failure) = (17, 0);
            return false;
        }
        let sign = if 0.0 < det { 1.0 } else { -1.0 };
        let mut du = ((d.r1_v * d.r2 - d.r2_v * d.r1) * sign) / size;
        let mut dv = (d.r1 * d.r2_u - d.r2 * d.r1_u) * sign;
        if let Some(m) = si.max_step_u(self.x[0]) {
            du = limited(du, m);
        }
        dv /= size;
        if let Some(m) = si.max_step_v(self.x[1]) {
            dv = limited(dv, m);
        }
        let (su, sv) = (du * size, dv * size);
        let targets = [self.x[0] * size + su, self.x[1] * size + sv];
        let scaled = [su, sv];
        let mut at_bound = [None; 2];
        for i in 0..2 {
            if !crate::branch::jb(self.lower[i] * size, targets[i]) {
                self.step[i] = self.lower[i] - self.x[i];
                at_bound[i] = Some(false);
            } else if !crate::branch::jb(targets[i], self.upper[i] * size) {
                self.step[i] = self.upper[i] - self.x[i];
                at_bound[i] = Some(true);
            } else {
                self.step[i] = scaled[i] / size;
            }
            if at_bound[i].is_some() {
                self.active[i] = at_bound[i];
            }
        }
        if self.active == [None, None] {
            return true;
        }
        // The int of `operator*=` (`cvtsi2sd ebp`): u gives −1 at its upper bound and 1 at its lower bound, then v
        // keeps it at its lower bound, takes 1 or −1 (the value of u) at its upper bound, and gives 0 in its bounds.
        let (u_value, mut sign) = match at_bound[0] {
            None => (0, 0),
            Some(true) => (1, -1),
            Some(false) => (-1, 1),
        };
        match at_bound[1] {
            Some(false) => {}
            Some(true) => sign = u_value,
            None => sign = 0,
        }
        let direction = Vec2::new(su, sv);
        // `comisd` with `jbe` (0x74b73e): a NaN length fails.
        if crate::branch::jbe(direction.length(), NORMALISE_LIMIT) {
            (self.status, self.failure) = (17, 0);
            return false;
        }
        let direction = direction.normalised();
        let target = match self.active {
            [None, _] => 1,
            [_, None] => 0,
            [Some(upper_u), Some(upper_v)] => {
                let steps = Vec2::new(self.step[0], self.step[1]) * f64::from(sign);
                let accuracy = Self::parameter_accuracy(si, 0, self.handlers[0], relative);
                let state_u = self.bound_states[0][usize::from(upper_u)];
                let state_v = self.bound_states[1][usize::from(upper_v)];
                let small = accuracy > self.step[0].abs() && accuracy > self.step[1].abs();
                let keep_v = small && !is_limit(self.handlers[1]) && state_u == 2 && state_v != 2;
                let keep_u = !keep_v
                    && ((small && !is_limit(self.handlers[0]) && state_u != 2 && state_v == 2)
                        || crate::branch::jbe(steps.cross(direction), 0.0));
                usize::from(!keep_u)
            }
        };
        self.active[1 - target] = None;
        let upper = self.active[target].expect("the action goes to an active bound");
        self.step_to_bound(si, target, upper, direction, relative);
        (6..=14).contains(&self.status)
    }

    /// `DCM2_newtraph_2D::generate_zero_curvature_step(A, ε)` (0x74b1f0): the step of a solve whose determinant is
    /// less than ε. The step goes to a bound of u or of v, in the direction that `zero_derivative_dir`
    /// ([`Self::zero_derivative_dir`]) finds. The result is `true` for a status 6 thru 14 after the bound action, and
    /// `false` with the step (0, 0) if no direction is found. O(k) evaluations of the interface, a maximum of 4 × 99.
    ///
    /// 1. If the interface has a geometry of u (`u_geom`, slot 15) and A > |P″(u)| (slot 61 of the geometry,
    ///    `D3U_vec2::length`; a NaN length does not pass), d_u = `zero_derivative_dir` of u. Else d_u = 0.
    /// 2. With no geometry of v (`v_geom`, slot 16): the step becomes (0, 0), and d_u decides as in step 4.
    /// 3. If A > |P″(v)| (a NaN length does not pass), d_v = `zero_derivative_dir` of v, and the step becomes (0, 0).
    ///    A d_u that is not 0 decides as in step 4. Else d_v < 0 gives the step lower(v) − v with the lower bound of
    ///    v as the active bound of v (+48), d_v > 0 the step upper(v) − v with the upper bound, and d_v = 0 gives
    ///    `false`. Else the step becomes (0, 0), and d_u decides.
    /// 4. d_u < 0 gives the step lower(u) − u with the lower bound of u as the active bound of u (+40), d_u > 0 the
    ///    step upper(u) − u with the upper bound, and d_u = 0 gives `false`.
    /// 5. The direction is `D3U_normalise` of the step. The action `DCM2_nr2_step` goes to the active bound of u, or
    ///    to the active bound of v if u has none ([`Self::step_to_bound`]). An active bound of u from an earlier step
    ///    thus also takes a step of v.
    ///
    /// # Panics
    ///
    /// For an interface with no curve operations ([`Nr2Interface::geometry_second_derivative`]), and for the panics of
    /// [`Self::zero_derivative_dir`].
    fn generate_zero_curvature_step(&mut self, si: &mut impl Nr2Interface, angular: f64, relative: f64) -> bool {
        let x = self.x;
        // `comisd A, |P″|` with `ja` (0x74b260): a NaN length is not small.
        let u_small = si.u_geometry().is_some() && angular > si.geometry_second_derivative(0, x[0]).length();
        let du = if u_small {
            self.zero_derivative_dir(si, 0, relative)
        } else {
            0
        };
        let mut v_direction = None;
        if si.v_geometry().is_some() && angular > si.geometry_second_derivative(1, x[1]).length() {
            let dv = self.zero_derivative_dir(si, 1, relative);
            v_direction = Some(dv);
        }
        self.step = [0.0; 2];
        if du < 0 {
            self.step[0] = self.lower[0] - x[0];
            self.active[0] = Some(false);
        } else if du > 0 {
            self.step[0] = self.upper[0] - x[0];
            self.active[0] = Some(true);
        } else {
            match v_direction {
                Some(dv) if dv < 0 => {
                    self.step[1] = self.lower[1] - x[1];
                    self.active[1] = Some(false);
                }
                Some(dv) if dv > 0 => {
                    self.step[1] = self.upper[1] - x[1];
                    self.active[1] = Some(true);
                }
                _ => return false,
            }
        }
        let direction = Vec2::new(self.step[0], self.step[1]).normalised();
        let i = usize::from(self.active[0].is_none());
        let upper = self.active[i].expect("the zero curvature step has an active bound");
        self.step_to_bound(si, i, upper, direction, relative);
        (6..=14).contains(&self.status)
    }

    /// `zero_derivative_dir(u, v, is_u, g, lower, upper, SI)` (0x746be0): the direction of the variable `i` (0 for u
    /// with `is_u`, 1 for v) to a bound, for a step with a determinant less than ε. The result is −1 (to the lower
    /// bound), 1 (to the upper bound), or 0 (no direction). O(k) evaluations of the interface, a maximum of 2 × 99.
    ///
    /// The geometry g is the geometry of the variable, and the bounds start as the bounds of the variable in the
    /// solver (the bound objects +8 and +16, or +24 and +32). With a the parametric accuracy of g (slot 187) times
    /// 10.0, a loop of a maximum of 99 times:
    ///
    /// 1. l and h are the values of the two bounds (slots 4 and 2 of a bound give its value). If l > h, the result is
    ///    0.
    /// 2. Two evaluations of the interface (slot 0): the variable at l − a and at h + a, and the other variable at its
    ///    value in the solver. Slots 225 and 226 of a spline or an ellipse give their argument, thus the port does not
    ///    call them. If slot 66 of g gives the limits [lo, hi], a value less than lo (more than hi, each `comisd` with
    ///    `ja`) becomes lo (hi), and that evaluation is not valid. A geometry with no limits gives valid evaluations.
    /// 3. The first evaluation not valid gives the result 1 if the second is valid, else 0. The second not valid gives
    ///    −1.
    /// 4. For each evaluation, det = r1_u·r2_v − r1_v·r2_u, s = 1.0 if 0 < det, else −1.0 (`cmpnltsd`, thus −1.0 for a
    ///    NaN), and
    ///    n = s·(r1_v·r2 − r2_v·r1) for u, or s·(r2_u·r1 − r1_u·r2) for v.
    /// 5. If |det₁| > ε, the loop stops (step 7). Else if |det₂| > ε, the result is 1.
    /// 6. Else slot 199 of g (`bounds_handler`) with no handler gives 0. With a handler, `BH_bracket_parameter` (slot
    ///    7) of l − a gives the lower bound of the handler as the new lower bound if it succeeds, and of h + a the upper
    ///    bound of the handler as the new upper bound. The 99th pass gives 0.
    /// 7. |det₂| ≤ ε (also a NaN) gives −1. Else with q₁ = n₁/|det₁| and q₂ = n₂/|det₂|: q₁ < 0 and q₂ < 0 give −1, and q₁ > 0
    ///    and q₂ > 0 give 1. Else, with the sums of the squares of the residuals m₁ and m₂: m₂ > m₁ gives −1, m₁ > m₂
    ///    gives 1, and else 0.
    ///
    /// # Panics
    ///
    /// For a bound handler that is not the limits of a curve (task B.3), and for the panics of the curve operations of
    /// the interface.
    fn zero_derivative_dir(&self, si: &mut impl Nr2Interface, i: usize, relative: f64) -> i32 {
        let geometry = if i == 0 { si.u_geometry() } else { si.v_geometry() };
        let geometry = geometry.expect("zero_derivative_dir (0x746be0) has the geometry of the variable");
        let a = geometry.accuracy * 10.0;
        let limits = si.geometry_limits(i);
        let handler = si.geometry_bounds_handler(i);
        let (mut lower, mut upper) = (self.lower[i], self.upper[i]);
        let mut walks = ZERO_DIR_WALKS;
        let x = self.x;
        let ([d1, d2], [n1, n2]) = loop {
            let (l, h) = (lower, upper);
            if l > h {
                return 0;
            }
            let mut evaluate = |t: f64| {
                let (t, valid) = if !limits.limited {
                    (t, true)
                } else if limits.lo > t {
                    (limits.lo, false)
                } else if t > limits.hi {
                    (limits.hi, false)
                } else {
                    (t, true)
                };
                let mut d = Nr2Derivs::default();
                let (u, v) = if i == 0 { (t, x[1]) } else { (x[0], t) };
                si.data(&mut d, u, v);
                (d, valid)
            };
            let (d1, valid1) = evaluate(l - a);
            let (d2, valid2) = evaluate(h + a);
            if !valid1 {
                return i32::from(valid2);
            }
            if !valid2 {
                return -1;
            }
            let numerator = |d: &Nr2Derivs| {
                let det = d.r1_u * d.r2_v - d.r1_v * d.r2_u;
                // `cmpnltsd` with `blendvpd` (0x746ecc): −1.0 also for a NaN.
                let s = if 0.0 < det { 1.0 } else { -1.0 };
                let n = if i == 0 {
                    s * (d.r1_v * d.r2 - d.r2_v * d.r1)
                } else {
                    s * (d.r2_u * d.r1 - d.r1_u * d.r2)
                };
                (det.abs(), n)
            };
            let ((det1, n1), (det2, n2)) = (numerator(&d1), numerator(&d2));
            if det1 > relative {
                break ([(d1, det1), (d2, det2)], [n1, n2]);
            }
            if det2 > relative {
                return 1;
            }
            let Some(handler) = handler else {
                return 0;
            };
            match handler {
                Nr1Limits::Curve { lo, hi } => {
                    let (lo, hi) = (f64::from_bits(lo), f64::from_bits(hi));
                    let accuracy = Self::parameter_accuracy(si, i, handler, relative);
                    // `DCM2_limit_handler::BH_bracket_parameter` (0x2b9b00): t ≤ hi + accuracy and lo − accuracy ≤
                    // t, each `comisd` with `jbe` (a NaN passes).
                    let bracket = |t: f64| crate::branch::jbe(t, hi + accuracy) && crate::branch::jbe(lo - accuracy, t);
                    if bracket(l - a) {
                        lower = lo;
                    }
                    if bracket(h + a) {
                        upper = hi;
                    }
                }
                Nr1Limits::Period(p) => {
                    // `DCM2_period_limits::BH_bracket_parameter` (0x2ba1c0) gives 1 with its two limits, and the
                    // mapped parameter goes into a local.
                    lower = p.lo();
                    upper = p.hi();
                }
                _ => panic!(
                    "BH_bracket_parameter of the bound handler {handler:?} in zero_derivative_dir (0x746be0) comes with task B.3"
                ),
            }
            let last = walks == 1;
            walks -= 1;
            if last {
                return 0;
            }
        };
        let ((d1, det1), (d2, det2)) = (d1, d2);
        // `comisd` with `jbe` (0x746f60): a NaN gives −1.
        if crate::branch::jbe(det2, relative) {
            return -1;
        }
        let (q1, q2) = (n1 / det1, n2 / det2);
        if 0.0 > q1 && 0.0 > q2 {
            return -1;
        }
        if q1 > 0.0 && q2 > 0.0 {
            return 1;
        }
        let m1 = d1.r1 * d1.r1 + d1.r2 * d1.r2;
        let m2 = d2.r1 * d2.r1 + d2.r2 * d2.r2;
        if m2 <= m1 { i32::from(m1 > m2) } else { -1 }
    }

    /// `accept_action(DCM2_nr2_step(this, direction), A, ε)` (slot 9) of the active bound `upper` of the variable `i`,
    /// which calls `DCM2_nr2_step::handle_bnd(bound, ε)` (0x743ef0): a `DCM2_parametric_limit` calls `handle_plim`
    /// (0x743ed0) and a `DCM2_ellipse_limit` (the bounds ±10π of [`Nr1Limits::Ellipse`]) calls `handle_elim` (0x743ee0),
    /// which call `handle_bnd` again. O(1).
    ///
    /// With the state s (+8) of the bound, its value b, and the other variable j:
    ///
    /// - s = 0: `set_failure(c, 0)` with c = 7 (the lower bound of u), 8 (the upper bound of u), 9 (the lower bound of
    ///   v), or 10 (the upper bound of v), and s becomes 2. The step of i becomes b − x_i. If |step_i| > ε (`comisd`
    ///   with `ja`), the step of j follows the direction: ((step_i/d_i)·d_j + x_j) − x_j.
    /// - s = 2: the step of i becomes b − x_i, and the step of j does not change.
    /// - Else: `set_failure(17, 0)` and no other change.
    ///
    /// Then, for s = 0 or 2, with w = x_j + step_j: w more than the upper bound of j (`comisd` with `jbe`) gives
    /// `set_failure` 11 or 13 for i = u (the upper and the lower bound of u) and 11 or 12 for i = v, and the lower
    /// bound of j more than w gives 12 or 14 for i = u and 13 or 14 for i = v. The branch of the original for a step
    /// less than ε at the start (the sign of step·d) cannot occur after the test |step_i| > ε.
    ///
    /// A `DCM2_periodic_limit` of a [`Nr1Limits::Period`] handler calls `DCM2_nr2_step::handle_periodic` (0x7447f0):
    /// refer to [`Self::step_to_periodic_limit`].
    fn step_to_bound(&mut self, si: &mut impl Nr2Interface, i: usize, upper: bool, direction: Vec2, relative: f64) {
        if matches!(self.handlers[i], Nr1Limits::Period(_)) {
            self.step_to_periodic_limit(si, i, upper, direction, relative);
            return;
        }
        let k = usize::from(upper);
        let j = 1 - i;
        let value = if upper { self.upper[i] } else { self.lower[i] };
        let d = [direction.x, direction.y];
        match self.bound_states[i][k] {
            0 => {
                (self.status, self.failure) = ([[7, 8], [9, 10]][i][k], 0);
                self.bound_states[i][k] = 2;
                self.step[i] = value - self.x[i];
                if self.step[i].abs() > relative {
                    self.step[j] = (self.step[i] / d[i] * d[j] + self.x[j]) - self.x[j];
                }
            }
            2 => self.step[i] = value - self.x[i],
            _ => {
                (self.status, self.failure) = (17, 0);
                return;
            }
        }
        let w = self.x[j] + self.step[j];
        let upper_flag = i32::from(upper);
        if w > self.upper[j] {
            let code = if i == 0 { 13 - 2 * upper_flag } else { 12 - upper_flag };
            (self.status, self.failure) = (code, 0);
        }
        if self.lower[j] > w {
            let code = if i == 0 { 14 - 2 * upper_flag } else { 14 - upper_flag };
            (self.status, self.failure) = (code, 0);
        }
    }

    /// `DCM2_nr2_step::handle_periodic(limit, ε)` (0x7447f0) on the periodic limit `upper` of the variable `i`, with
    /// the unit direction d of the step. O(1): one evaluation.
    ///
    /// 1. A limit in the state 1 gives `set_failure(18, i + 1)`: the failure kind is 1 for the active bound of u
    ///    (+40), else 2.
    /// 2. With the value b of the limit and the other variable j: w = b − x_i. If ε > |w| and ε > |d_i| (`comisd` with
    ///    `jbe` to the division, thus a NaN divides), q = −1.0 for w·d_i < 0, else 1.0 (`cmpnltsd`, thus 1.0 for a
    ///    NaN). Else q = w/d_i. The trial point has b for the variable i, and q·d_j + x_j for j.
    /// 3. `NR2_data` at the trial point into local derivatives (its result is not read). `NR2_solved` of the local
    ///    residuals makes x the trial point with `set_failure(2, 0)`. Else the step is the trial point minus x, and
    ///    the state of the limit becomes 3.
    fn step_to_periodic_limit(
        &mut self,
        si: &mut impl Nr2Interface,
        i: usize,
        upper: bool,
        direction: Vec2,
        relative: f64,
    ) {
        let Nr1Limits::Period(p) = self.handlers[i] else {
            unreachable!("the step to a periodic limit has a DCM2_period_limits handler")
        };
        let k = usize::from(upper);
        if self.bound_states[i][k] == 1 {
            let kind = i32::try_from(i).expect("the variable is 0 or 1") + 1;
            (self.status, self.failure) = (18, kind);
            return;
        }
        let j = 1 - i;
        let d = [direction.x, direction.y];
        let value = p.value(upper);
        let w = value - self.x[i];
        let q = if relative > w.abs() && relative > d[i].abs() {
            if w * d[i] < 0.0 { -1.0 } else { 1.0 }
        } else {
            w / d[i]
        };
        let mut trial = [0.0; 2];
        trial[i] = value;
        trial[j] = q * d[j] + self.x[j];
        let mut local = Nr2Derivs::default();
        let _ = si.data(&mut local, trial[0], trial[1]);
        if si.solved(local.r1, local.r2) {
            self.x = trial;
            (self.status, self.failure) = (SOLVED, 0);
            return;
        }
        self.step = [trial[0] - self.x[0], trial[1] - self.x[1]];
        self.bound_states[i][k] = 3;
    }

    /// `DCM2_nr2_bounds::handle_periodic(limit, ε)` (0x744a90) on the periodic limit `upper` of the variable `i`.
    /// O(1).
    ///
    /// With the value b of the limit: for the upper limit, x_i ≤ b − ε (`comisd` with `ja` to the next step, thus also
    /// a NaN) gives the state 0 and no change. For the lower limit, b + ε ≤ x_i (`comisd` with `jbe`, thus also a
    /// NaN) gives the same. Else `BH_next_higher` (upper) or `BH_next_lower` of `DCM2_period_limits` (0x2b9dc0) gives
    /// the same two limits, which become the bounds of the variable again. Then x_i becomes `other_value` of the
    /// limit (b − P for the upper limit, P + b for the lower limit), and the state becomes 0.
    fn next_value_at_periodic_limit(&mut self, p: PeriodLimits, i: usize, upper: bool, relative: f64) {
        let k = usize::from(upper);
        let value = p.value(upper);
        let x = self.x[i];
        let stays = if upper {
            crate::branch::jbe(x, value - relative)
        } else {
            crate::branch::jbe(value + relative, x)
        };
        if !stays {
            (self.lower[i], self.upper[i]) = (p.lo(), p.hi());
            self.x[i] = p.other_value(upper);
        }
        self.bound_states[i][k] = 0;
    }

    /// `DCM2_newtraph_2D::reduce_residual(g2)` (0x74bbc0): the step that decreases the residual. The result is `true`
    /// for an accepted step. O(k) evaluations, a maximum of 10.
    ///
    /// With q = r2·r2 + r1·r1 at x, a maximum of 10 times: the trial (u + du, v + dv), each snapped by the geometry of
    /// its variable, gets the evaluation into local derivatives. The step is accepted if `NR2_min_step_u()` > |du|,
    /// or `NR2_min_step_v()` > |dv|, or q > r1′·r1′ + r2′·r2′ (each `comisd` with `ja`). Then the derivatives become
    /// the local ones, and x becomes x + step (not snapped). Else `scale_step(0.5)`. After 10 halvings, the status
    /// 16 and `false`. The result of the evaluation is not read.
    fn reduce_residual(&mut self, si: &mut impl Nr2Interface) -> bool {
        let q = self.derivs.r2 * self.derivs.r2 + self.derivs.r1 * self.derivs.r1;
        let (gu, gv) = (si.u_geometry(), si.v_geometry());
        for _ in 0..HALVINGS {
            let mut u = self.x[0] + self.step[0];
            let mut v = self.x[1] + self.step[1];
            if let Some(g) = gu {
                u = g.snapped_parameter(u);
            }
            if let Some(g) = gv {
                v = g.snapped_parameter(v);
            }
            let mut local = Nr2Derivs::default();
            si.data(&mut local, u, v);
            let small = si.min_step_u() > self.step[0].abs() || si.min_step_v() > self.step[1].abs();
            if small || q > local.r1 * local.r1 + local.r2 * local.r2 {
                self.derivs = local;
                self.x = [self.step[0] + self.x[0], self.step[1] + self.x[1]];
                return true;
            }
            self.scale_step(0.5);
        }
        (self.status, self.failure) = (16, 0);
        false
    }

    /// `DCM2_newtraph_2D::scale_step(f)` (0x74ade0): the step becomes (f·du, f·dv). Then, for u and then v, if the
    /// new value x + step is strictly between the two bounds (two `comisd` with `ja`), an active bound gets the state
    /// 0 and the variable has no active bound. O(1).
    fn scale_step(&mut self, f: f64) {
        self.step = [f * self.step[0], f * self.step[1]];
        for i in 0..2 {
            let w = self.x[i] + self.step[i];
            if self.upper[i] > w
                && w > self.lower[i]
                && let Some(upper) = self.active[i].take()
            {
                self.bound_states[i][usize::from(upper)] = 0;
            }
        }
    }

    /// `DCM2_newtraph_2D::update_bounds(A, ε₁₀)` (0x74be50): the result is `true` for a status 6 thru 14. O(1).
    ///
    /// The active bound of u, else the active bound of v, gets `accept_action` with a `DCM2_nr2_bounds` (vtable
    /// 0xd97400): a `DCM2_function_bound` and a `DCM2_parametric_limit` call the empty base functions `handle_bnd`
    /// (0x2c2080) and `handle_plim` (0x2c20a0). A `DCM2_ellipse_limit` calls `DCM2_nr2_bounds::handle_elim(ε, bound)`
    /// (0x7445a0): a value x of the variable with |x| > 2π becomes `fmod(x, 2π)`, and then an x less than −ε increases
    /// by 2π. A `DCM2_periodic_limit` calls `handle_periodic` (0x744a90): refer to
    /// [`Self::next_value_at_periodic_limit`]. Then that variable has no active bound (only one of the two in a call), and with a status 6 thru 14,
    /// slot 0 of the interface (`NR2_data`) writes the residuals and the derivatives at x (its result is not read).
    fn update_bounds(&mut self, si: &mut impl Nr2Interface, relative: f64) -> bool {
        use core::f64::consts::TAU;
        let Some(i) = (0..2).find(|&i| self.active[i].is_some()) else {
            return (6..=14).contains(&self.status);
        };
        match self.handlers[i] {
            Nr1Limits::Ellipse { .. } => {
                let mut v = self.x[i];
                if v.abs() > TAU {
                    v %= TAU;
                }
                if -relative > v {
                    v += TAU;
                }
                self.x[i] = v;
            }
            Nr1Limits::Period(p) => {
                let upper = self.active[i].expect("the variable has an active bound");
                self.next_value_at_periodic_limit(p, i, upper, relative);
            }
            _ => {}
        }
        self.active[i] = None;
        if !(6..=14).contains(&self.status) {
            return false;
        }
        let mut derivs = self.derivs;
        let _ = si.data(&mut derivs, self.x[0], self.x[1]);
        self.derivs = derivs;
        (6..=14).contains(&self.status)
    }
}

/// `is_limit` (slot 6) of a bound: 1 for a `DCM2_parametric_limit` (0x2c2050, the limits of a curve), 0 for a
/// `DCM2_function_bound` (0x2c2030) and for a `DCM2_ellipse_limit` (`DCM2_curve_limit::is_limit`, 0x2c2040). O(1).
const fn is_limit(handler: Nr1Limits) -> bool {
    matches!(handler, Nr1Limits::Curve { .. })
}

/// The limit of a step by a maximum m (`generate_step`, 0x74bab1 and 0x74bb30): if |d| > m (`comisd` with `jbe`),
/// −m for d < 0 (`cmpltsd` and `blendvpd`) and m for the others. Else d. O(1).
fn limited(d: f64, m: f64) -> f64 {
    if d.abs() > m { if d < 0.0 { -m } else { m } } else { d }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The system u + v = 3 and u − v = 1, with the root (2, 1).
    struct Linear(usize);

    impl Nr2Interface for Linear {
        fn data(&mut self, d: &mut Nr2Derivs, u: f64, v: f64) -> bool {
            self.0 += 1;
            *d = Nr2Derivs {
                r1: u + v - 3.0,
                r2: u - v - 1.0,
                r1_u: 1.0,
                r1_v: 1.0,
                r2_u: 1.0,
                r2_v: -1.0,
            };
            true
        }
        fn solved(&self, r1: f64, r2: f64) -> bool {
            1e-12 > r1.abs() && 1e-12 > r2.abs()
        }
        fn solved_low(&self, r1: f64, r2: f64) -> bool {
            1e-8 > r1.abs() && 1e-8 > r2.abs()
        }
    }

    #[test]
    fn a_linear_system_converges_in_one_step() {
        let mut si = Linear(0);
        let mut s = Newton2d::default();
        let out = s.run_solver(&mut si, [0.0, 0.0], 1e-11, 1e-15);
        assert_eq!(out, Some([2.0, 1.0]));
        assert_eq!(s.status, SOLVED);
        // The evaluations at the start and at the trial.
        assert_eq!(si.0, 2);
    }

    #[test]
    fn a_maximum_step_limits_the_step_and_a_start_out_of_the_bounds_fails() {
        struct Limited(Linear);
        impl Nr2Interface for Limited {
            fn data(&mut self, d: &mut Nr2Derivs, u: f64, v: f64) -> bool {
                self.0.data(d, u, v)
            }
            fn solved(&self, r1: f64, r2: f64) -> bool {
                self.0.solved(r1, r2)
            }
            fn solved_low(&self, r1: f64, r2: f64) -> bool {
                self.0.solved_low(r1, r2)
            }
            fn max_step_u(&self, _: f64) -> Option<f64> {
                Some(0.5)
            }
            fn bounds_v(&self) -> Option<Nr1Limits> {
                Some(Nr1Limits::Bounds {
                    lo: (-5.0f64).to_bits(),
                    hi: 5.0f64.to_bits(),
                })
            }
        }
        let mut si = Limited(Linear(0));
        let mut s = Newton2d::default();
        assert_eq!(s.run_solver(&mut si, [0.0, 0.0], 1e-11, 1e-15), Some([2.0, 1.0]));
        assert_eq!(s.lower[1], -5.0);
        let mut s = Newton2d::default();
        assert_eq!(s.run_solver(&mut si, [0.0, 6.0], 1e-11, 1e-15), None);
        assert_eq!((s.status, s.result), (0, [0.0, 5.0]));
    }

    #[test]
    fn a_step_to_a_bound_moves_the_other_variable_along_the_direction() {
        /// The linear system with u bounded by [−5, 1.5]: the root (2, 1) is past the upper bound of u.
        struct Bounded(Linear);
        impl Nr2Interface for Bounded {
            fn data(&mut self, d: &mut Nr2Derivs, u: f64, v: f64) -> bool {
                self.0.data(d, u, v)
            }
            fn solved(&self, r1: f64, r2: f64) -> bool {
                self.0.solved(r1, r2)
            }
            fn solved_low(&self, r1: f64, r2: f64) -> bool {
                self.0.solved_low(r1, r2)
            }
            fn bounds_u(&self) -> Option<Nr1Limits> {
                Some(Nr1Limits::Bounds {
                    lo: (-5.0f64).to_bits(),
                    hi: 1.5f64.to_bits(),
                })
            }
        }
        let mut si = Bounded(Linear(0));
        let mut s = Newton2d::default();
        assert!(s.initialise(&si, 1e-15));
        let mut derivs = s.derivs;
        assert!(si.data(&mut derivs, 0.0, 0.0));
        s.derivs = derivs;
        s.status = ITERATING;
        // The Newton step (2, 1) gets to the upper bound of u: the failure code 8, the step 1.5 of u, and the step
        // of v along the direction (2, 1)/|(2, 1)|.
        assert!(s.generate_step(&mut si, 1e-11, 1e-15));
        assert_eq!(s.status, 8);
        assert_eq!(s.active, [Some(true), None]);
        assert_eq!(s.bound_states[0], [0, 2]);
        assert_eq!(s.step[0], 1.5);
        assert!((s.step[1] - 0.75).abs() < 1e-15, "{}", s.step[1]);
        // A half step is in the bounds: the active bound gets the state 0 again.
        s.scale_step(0.5);
        assert_eq!((s.active, s.bound_states[0]), ([None, None], [0, 0]));
    }

    #[test]
    fn a_zero_curvature_step_goes_to_the_bound_with_the_smaller_residual() {
        /// r1 = u², r2 = v with u in [−1, 3] and a straight u curve (P″ = 0), with no limits and no bound handler.
        struct Square;
        impl Nr2Interface for Square {
            fn data(&mut self, d: &mut Nr2Derivs, u: f64, v: f64) -> bool {
                *d = Nr2Derivs {
                    r1: u * u,
                    r2: v,
                    r1_u: 2.0 * u,
                    r1_v: 0.0,
                    r2_u: 0.0,
                    r2_v: 1.0,
                };
                true
            }
            fn solved(&self, _: f64, _: f64) -> bool {
                false
            }
            fn solved_low(&self, _: f64, _: f64) -> bool {
                false
            }
            fn bounds_u(&self) -> Option<Nr1Limits> {
                Some(Nr1Limits::Bounds {
                    lo: (-1.0f64).to_bits(),
                    hi: 3.0f64.to_bits(),
                })
            }
            fn u_geometry(&self) -> Option<Nr1Geometry> {
                Some(Nr1Geometry {
                    kind: crate::model::kinds::GeometryKind::ELLIPSE,
                    accuracy: 1e-12,
                })
            }
            fn geometry_second_derivative(&self, _: usize, _: f64) -> Vec2 {
                Vec2::ZERO
            }
            fn geometry_limits(&self, _: usize) -> ParametricLimits {
                ParametricLimits::ELLIPSE
            }
            fn geometry_bounds_handler(&self, _: usize) -> Option<Nr1Limits> {
                None
            }
        }
        let mut si = Square;
        let mut s = Newton2d::default();
        assert!(s.initialise(&si, 1e-15));
        let mut derivs = s.derivs;
        assert!(si.data(&mut derivs, 0.0, 0.0));
        s.derivs = derivs;
        s.status = ITERATING;
        // At u = 0 the determinant 2u is 0. Near the two bounds of u the determinants are not 0, and the two
        // quotients have different signs: the residual u⁴ at the lower bound is smaller, thus the direction is −1.
        assert_eq!(s.zero_derivative_dir(&mut si, 0, 1e-15), -1);
        assert!(s.generate_step(&mut si, 1e-11, 1e-15));
        assert_eq!((s.status, s.active, s.step), (7, [Some(false), None], [-1.0, 0.0]));
    }

    #[test]
    fn a_zero_determinant_with_no_geometry_gives_no_step() {
        struct Flat;
        impl Nr2Interface for Flat {
            fn data(&mut self, d: &mut Nr2Derivs, _: f64, _: f64) -> bool {
                *d = Nr2Derivs {
                    r1: 1.0,
                    r2: 1.0,
                    ..Nr2Derivs::default()
                };
                true
            }
            fn solved(&self, _: f64, _: f64) -> bool {
                false
            }
            fn solved_low(&self, _: f64, _: f64) -> bool {
                false
            }
        }
        let mut s = Newton2d::default();
        assert_eq!(s.run_solver(&mut Flat, [0.0, 0.0], 1e-11, 1e-15), None);
        // `generate_zero_curvature_step` with no `u_geom` and no `v_geom`: the step (0, 0) and no direction, thus
        // `generate_step` gives the status 17.
        assert_eq!((s.status, s.step, s.active), (17, [0.0; 2], [None; 2]));
    }
}
