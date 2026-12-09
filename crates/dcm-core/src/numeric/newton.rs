//! The Newton class of the numeric node compute: `DCM2_subdiagram_nr` (vtable 0xd99e78) and the start of
//! `DCM2_subdiagram::solve_numerically` (0x75fe60, notes sections 62.2 and 63.2).
//!
//! `DCM2_subdiagram_nr::build` (0xad74a0) selects `DCM2_subdiagram_nr` for a subdiagram with no inequality row. The
//! numeric scenarios have no inequality row. `initialise_internal_data` (slot 0 of the vtable 0xd99e78, 0xad66c0)
//! calls `DCM2_subdiagram::initialise_accuracies` (0x75cae0) and makes the state of the loop.
//!
//! The trace of the original under `gdb` (task N.7) gives this path for each compute of the numeric node in the two
//! scenarios: five calls of `try_this_pass`, `process_for_compute(false)`, `solve_numerically(normal, true, false)`,
//! `initialise_internal_data`, `initialise_accuracies`, `skip_if_no_constraints`, then for each iteration
//! `update_equations`, `check_convergence(false)`, `pre_step`, `take_valid_step`, `take_step_that_improves_solution`,
//! and `start_next_step`. The last convergence test passes, then `post_process_result` and `compute_succeeded(false)`
//! run. No `process_failure`, no `jiggle_and_restart`, no `minimise`, and no homotopy occur in those two scenarios.
//! A failed linear solve goes to `process_failure` (0xad2a20, [`System::process_failure`]).
//!
//! The pass that runs is the row 4 of `pass_configs` (1 1 1 1 0 0 1 0 0), but the third argument of
//! `solve_numerically` is 0, not f2. At `initialise_accuracies`, the byte "use best code" is 0, S_o is 1.0, +256 is
//! 3.0 (`process_for_compute` writes it), and the angle scale is 1/(2π).

use dcm_frustum::app::Application;
use dcm_matrix::{Matrix, maths_frustum_solve_general_linear, solve_degenerate_linear};

use super::inequality_row::NrClass;
use super::simplex::SimplexNr;
use super::subdiagram::Subdiagram;
use crate::branch;
use crate::model::arena::Id;
use crate::system::System;
use crate::system::nodes::{DNode, VNode};
use crate::system::solve_statuses::Stat;

/// The start factor of the uniform scale of `take_valid_step` (0xad2d20): 1.1.
const SCALE_START: f64 = 1.1;

/// The number of trials at the iteration 5 if `consider_minimum_row` gives 0 (`take_step_that_improves_solution`).
const TRIALS_AT_5: i32 = 5;

/// The status 3 of the state: converged with the tight tolerances.
pub const SOLVED_TIGHT: i32 = 3;

/// The status 2 of the state: converged after a degenerate step, or with the resolutions.
pub const SOLVED_LOOSE: i32 = 2;

/// The parameters of `solve_numerically` (`DCM2_subdiagram_nr_parameters`, the 12 bytes at `rsp+0x14` of 0x75fe60).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct NewtonParameters {
    /// The byte +0: the argument a3, the out flag of `process_for_compute`
    pub process_flag: bool,
    /// The byte +1: the argument a6 (f6 == 0 of the pass)
    pub translations: bool,
    /// The byte +2: the argument a1 (the normal pass)
    pub normal: bool,
    /// The dword +4: the limit of the degenerate attempts, 7
    pub degenerate_attempts: i32,
    /// The byte +8: the argument a2 (f2 == 1 of the pass): the degenerate solver is permitted
    pub degenerate: bool,
}

/// A `DCM2_subdiagram_nr` during `solve_numerically` (0x75fe60): the internal data, the arrays (+24), and the
/// fields of the state (+32) that [`NewtonState`] does not hold.
#[derive(Clone, PartialEq, Debug)]
pub struct NewtonLoop {
    /// The class of the loop (the vtable that `DCM2_subdiagram_nr::build`, 0xad74a0, selects)
    pub class: NrClass,
    /// The data of `initialise_internal_data` (0xad66c0)
    pub data: NewtonData,
    /// The status (+0 of the state)
    pub status: i32,
    /// The residual Σr² (+8 of the state)
    pub residual: f64,
    /// The last residual (+16 of the state)
    pub last_residual: f64,
    /// The byte +32 of the state: a set byte stops `start_next_step`
    pub stopped: bool,
    /// The dword +40 of the state
    pub dword_40: i32,
    /// The byte +44 of the state
    pub byte_44: bool,
    /// The last norm of the step (+56 of the state). The minimisation of `DCM2_subdiagram_nr_simplex` keeps the
    /// position along the step δ of its line search in the same field (`move_to`, 0xad38a0).
    pub last_step_norm: f64,
    /// The norm of the step (+64 of the state)
    pub step_norm: f64,
    /// The byte +72 of the state: an abort or a failed step sets it
    pub ended: bool,
    /// The Jacobian J, s × s (+0 of the arrays)
    pub j: Matrix,
    /// The step limits, n values (+224 of the arrays)
    pub limits: Vec<f64>,
    /// The residuals, s values (+368 of the arrays)
    pub r: Vec<f64>,
    /// The step δ, n values (+512 of the arrays)
    pub delta: Vec<f64>,
    /// The dword +36 of the state: the count of the jiggles of `process_failure` (0xad2a20) and
    /// `change_conditions_and_try_again_if_possible` (0xad2320)
    pub jiggles: i32,
    /// The fields of `DCM2_subdiagram_nr_simplex` (+152 to +187) for the class [`NrClass::Simplex`]
    pub simplex: SimplexNr,
}

/// The outputs of `solve_numerically` (0x75fe60): the status, `fmin(residual, last residual)` (a4), the iteration
/// count (a7), and the limit (a8).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct NewtonResult {
    /// The status: 3, 2, 1, or 0
    pub status: i32,
    /// `fmin` of the residual and the last residual
    pub residual: f64,
    /// The iteration count (+24 of the state)
    pub iterations: i32,
    /// The iteration limit (+28 of the state)
    pub limit: i32,
}

/// `fmin(a, b)` of the C library: the smaller value, and the other value if one is a NaN.
fn fmin(a: f64, b: f64) -> f64 {
    a.min(b)
}

/// The minimum of two values as `minsd a, b` gives it: `a` if `a < b`, else `b`.
fn minsd(a: f64, b: f64) -> f64 {
    if a < b { a } else { b }
}

/// The maximum of two values as `maxsd a, b` gives it: `a` if `a > b`, else `b`.
fn maxsd(a: f64, b: f64) -> f64 {
    if a > b { a } else { b }
}

/// The iteration limit (+28 of the state) that `initialise_internal_data` (0xad66c0) writes: 40.
pub const ITERATION_LIMIT: i32 = 40;

/// The number of halving trials (+48 of the state) that `initialise_internal_data` (0xad66c0) writes: 40.
pub const HALVING_TRIALS: i32 = 40;

/// The state of the Newton loop: `DCM2_subdiagram_nr_state` (80 bytes, +32 of `DCM2_subdiagram_nr`). Each field
/// gives its offset. `initialise_internal_data` (0xad66c0) writes zeros into the bytes that have no field here.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct NewtonState {
    /// The iteration counter (+24). `start_next_step` (0xad1710) continues while it is less than [`Self::limit`].
    pub iteration: i32,
    /// The iteration limit (+28)
    pub limit: i32,
    /// The byte +46: `initialise_internal_data` writes 1
    pub byte_46: bool,
    /// The byte +47: a degenerate step sets it, and `pre_step` clears it. A pass of the convergence test gives the
    /// status 3 minus this byte.
    pub degenerate: bool,
    /// The number of halving trials (+48)
    pub trials: i32,
    /// The byte +45: `change_conditions_and_try_again_if_possible` (0xad2320) sets it before its first
    /// `unfix_parameters`
    pub unfix_tried: bool,
}

/// The internal data of a `DCM2_subdiagram_nr` after `initialise_internal_data` (0xad66c0): the state at +32, the
/// byte +16, and the sizes of the arrays at +24 (`DCM2_subdiagram_nr_arrays(s, n)`, 0x290 bytes).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct NewtonData {
    /// The state of the loop (+32)
    pub state: NewtonState,
    /// The byte +16: `initialise_internal_data` writes 1
    pub initialised: bool,
    /// The side s (subdiagram +164) of the arrays
    pub side: i32,
    /// The number of unknowns n (subdiagram +148) of the arrays
    pub n: i32,
}

impl<F: Application> System<F> {
    /// `DCM2_subdiagram::initialise_accuracies()` (0x75cae0, notes section 62.2): the tolerances a_lin (+272) and a_ang
    /// (+280) of the Newton loop of `solve_numerically`. O(n) for [`Self::parameter_size`].
    ///
    /// The order of the disassembly, with ε10 = 10ε (manager globals +104), the angular resolution A (+96), the linear
    /// resolution L (+88), S_o (+248), and the angle scale S/(2π) (+400):
    ///
    /// 1. a_lin = ε10 × S_o. If `parameter_size` > S_o (`comisd` and `jbe`), a_lin = `parameter_size` × ε10.
    /// 2. With the byte "use best code" (+19), a_ang = ε10 × S/(2π). Else a_ang = a_lin.
    /// 3. Let v = S/(2π) × A. If a_ang > v, or a_lin > L (`comisd` and `ja`, and `jbe`), then a_ang = v. Then, if
    ///    ε10 > v, a_ang = ε10 and the angle scale becomes 1.0 (`set_angle_scale_factor`, 0x3612b0). Then a_lin = L.
    ///
    /// The inline copy at the start of `solve_constraints` ([`Self::initialise_accuracies_inline`]) is different: it
    /// reads no "use best code" and has no test of ε10 against v. The byte "use best code" is 0 in the numeric
    /// scenarios, thus the test of `dcm-oracle` does not compare the branch of step 2 with the byte.
    ///
    /// # Panics
    ///
    /// Before `estimate_size`, and for the panics of [`Self::parameter_size`].
    pub fn subdiagram_initialise_accuracies(&self, s: &mut Subdiagram) {
        let r = &self.globals.resolutions;
        let size_origin = s
            .size
            .expect("estimate_size runs before initialise_accuracies")
            .size_origin;
        s.a_lin = r.relative * size_origin;
        let p = self.parameter_size(s);
        if !crate::branch::jbe(p, size_origin) {
            s.a_lin = p * r.relative;
        }
        let scale = s.scales.scales[0];
        let a_ang = if self.globals.use_best_code {
            r.relative * scale
        } else {
            s.a_lin
        };
        let v = scale * r.angular;
        s.a_ang = a_ang;
        // 0x75cb41 and 0x75cb4f: `ja` and `jbe`, thus a NaN gives no change. 0x75cb63: `ja`.
        if a_ang > v || s.a_lin > r.linear {
            s.a_ang = v;
            if r.relative > v {
                s.a_ang = r.relative;
                s.scales.scales[0] = 1.0;
            }
            s.a_lin = r.linear;
        }
    }

    /// `DCM2_subdiagram_nr::initialise_internal_data()` (slot 0, 0xad66c0): [`Self::subdiagram_initialise_accuracies`], then
    /// the arrays for s (+164) and n (+148), and the state of the loop with the iteration limit 40 and 40 halving
    /// trials. O(n) for the accuracies.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::subdiagram_initialise_accuracies`].
    pub fn initialise_internal_data(&self, s: &mut Subdiagram) -> NewtonData {
        self.subdiagram_initialise_accuracies(s);
        NewtonData {
            state: NewtonState {
                iteration: 0,
                limit: ITERATION_LIMIT,
                byte_46: true,
                degenerate: false,
                trials: HALVING_TRIALS,
                unfix_tried: false,
            },
            initialised: true,
            side: s.side,
            n: s.n,
        }
    }

    /// `DCM2_subdiagram::solve_numerically(a1, a2, a3, residual, done, a6, iterations, limit)` (0x75fe60, notes
    /// section 63.2): the Newton loop of the numeric node compute. O(iterations · (m·k + n³)).
    ///
    /// 1. `DCM2_subdiagram_pre_solve(subdiagram)` and `pre_solve_geometries`: the pre-solve cases 1 to 4 until one
    ///    gives a value that is not 0, else the case 5.
    /// 2. The parameters (refer to [`NewtonParameters`]), then [`Self::newton_build`] and
    ///    [`Self::initialise_settings`].
    /// 3. Each iteration, while the count is less than the limit: the abort test (option 10040),
    ///    [`Self::update_equations`], and the convergence test with (a_lin, a_ang). A pass gives the status 3 minus
    ///    the degenerate byte and stops the loop. Else [`Self::pre_step`], [`Self::solve_linear_system`] (a failed
    ///    solve goes to [`Self::process_failure`], and its result `true` skips the step), [`Self::take_valid_step`], `move_parameters_over_discontinuities` (slot 552 of each row, empty),
    ///    `solve_inequalities_to_boundary` (no inequality row: 1), and `post_iteration_check(δ, false, true)`.
    ///    Slot 560 of each row is empty. Then `start_next_step` (0xad1710).
    /// 4. The solve statuses of the g2 globals of the subdiagram (`DCM2_solve_statuses`, module `solve_statuses`):
    ///    the position 28 and the worst value 6 get the iteration count. [`Self::initialise_settings`] writes 29.
    /// 5. [`Self::post_process_result`], then `compute_succeeded` for the statuses 2 and 3. For the statuses 0 and 1,
    ///    `reset_geometry_transform(true)` of each member and `reset_variables` of each parametric row.
    /// 6. The byte +371 gets the byte +44 of the state if its dword +40 is 0.
    ///
    /// # Panics
    ///
    /// For an inequality row, for the occurrence rows (+312), and for the panics of the steps.
    pub fn solve_numerically(&mut self, s: &mut Subdiagram, params: &NewtonParameters) -> NewtonResult {
        let case = self.pre_solve_case_1(s)
            || self.pre_solve_case_2(s)
            || self.pre_solve_case_3(s)
            || self.pre_solve_case_4(s);
        if !case {
            let _ = self.pre_solve_case_5(s);
        }
        let mut nr = self.newton_build(s);
        self.initialise_settings(s, &mut nr, params);
        while nr.data.state.limit > nr.data.state.iteration {
            if self.user_abort(false) {
                nr.ended = true;
                break;
            }
            if !self.update_equations(s, &mut nr, params) {
                if self.nr_check_convergence(s, &mut nr, false) {
                    nr.status = SOLVED_TIGHT - i32::from(nr.data.state.degenerate);
                    break;
                }
                self.pre_step(s, &mut nr);
                // `find_step_direction` (0xad2220) is slot 48. A failed solve goes to `process_failure`, and its
                // result `true` goes to LABEL_27 (slot 560 of each row, empty) and `start_next_step`.
                let skip_step = !self.solve_linear_system(s, &mut nr) && self.process_failure(s, &mut nr, params);
                if !skip_step && self.take_valid_step(s, &mut nr) {
                    // `move_parameters_over_discontinuities` does nothing.
                    self.solve_inequalities_to_boundary(s, &mut nr);
                    if self.post_iteration_check(s, &nr.delta, false, true) {
                        self.update_residual(s, &mut nr);
                        Self::update_last_residual(s, &mut nr);
                    }
                }
            }
            if !start_next_step(&mut nr) {
                break;
            }
        }
        // LABEL_18: the solve statuses of the g2 globals of the subdiagram (+16) get the iteration count of the state
        // (+24) in the position 28 and in the worst value 6.
        let statuses = self.subdiagram_statuses(s);
        statuses.increment(Stat::SubdiagramNumTotLoops, nr.data.state.iteration);
        statuses.set_worst(Stat::WorstNumSubdiagramSteps, nr.data.state.iteration);
        self.post_process_result(s, &mut nr);
        if s.last_chance {
            // Slot 4 (`update_last_chance_cost(1)`, 0x67d240): the cost +26064 gets `1·n·m·m` (`imul` of dwords).
            let cost = s.n.wrapping_mul(s.m).wrapping_mul(s.m);
            s.last_chance_cost = s.last_chance_cost.wrapping_add(cost);
        }
        match nr.status {
            SOLVED_LOOSE => self.compute_succeeded(s, true),
            SOLVED_TIGHT => self.compute_succeeded(s, false),
            status if status < SOLVED_LOOSE => {
                // Slot 241 (`reset_geometry_transform(true)`) of each member, then slot 50 of each row from the head
                // of the list +304: `reset_variables` of a parametric row, and the empty 0x6cf370 of the other rows.
                for r in &s.g {
                    self.reset_geometry_transform(r.node);
                }
                for row in s.rows.iter().rev() {
                    if let Some(p) = &row.parametric {
                        self.parametric_reset_variables(s, p);
                    }
                    // `DCM2_equal_derivative_row::reset_variables` (0x6cf850): slot 11 of its help parameter.
                    if let Some(e) = &row.equal_derivative {
                        self.parameter_reset_variables(s, &e.parameter);
                    }
                    if let Some(c) = &row.curve_length {
                        self.curve_length_reset_variables(c);
                    }
                }
            }
            _ => {}
        }
        s.flag_371 = nr.dword_40 == 0 && nr.byte_44;
        NewtonResult {
            status: nr.status,
            residual: fmin(nr.residual, nr.last_residual),
            iterations: nr.data.state.iteration,
            limit: nr.data.state.limit,
        }
    }

    /// `DCM2_subdiagram_nr::build(subdiagram)` (0xad74a0, notes section 63.1) and `initialise_internal_data` (slot 0,
    /// [`Self::initialise_internal_data`]). O(n) and the arrays.
    ///
    /// With no inequality row (the list +328 is empty), the class is `DCM2_subdiagram_nr` (vtable 0xd99e78), also with
    /// +372: the function reads +372 only after the test of the first inequality row ([`Subdiagram::nr_class`]). A
    /// `DCM2_inequality_row` at the head with +372 clear gives `DCM2_subdiagram_nr_old_inequalities` (vtable 0xe1d898):
    /// its slot 0 (0xad7d80) writes the iteration limit 80. The arrays are J (s × s), the limits (n), the residuals
    /// (s), and the step (n), all 0.
    ///
    /// `DCM2_subdiagram_nr_simplex` (vtable 0xd99f28) has its own fields ([`SimplexNr`]), and its slot 0 (0xad6770)
    /// calls [`System::update_n_matrix`] before `initialise_accuracies`.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::initialise_internal_data`].
    pub fn newton_build(&self, s: &mut Subdiagram) -> NewtonLoop {
        let class = s.nr_class();
        if class == NrClass::Simplex {
            Self::update_n_matrix(s);
        }
        let mut data = self.initialise_internal_data(s);
        if class == NrClass::OldInequalities {
            data.state.limit = super::old_inequalities::OLD_INEQUALITIES_LIMIT;
        }
        let side = usize::try_from(data.side).expect("the side is not negative");
        let n = usize::try_from(data.n).expect("n is not negative");
        NewtonLoop {
            class,
            data,
            status: 0,
            residual: 0.0,
            last_residual: 0.0,
            stopped: false,
            dword_40: 0,
            byte_44: false,
            last_step_norm: 0.0,
            step_norm: 0.0,
            ended: false,
            j: Matrix::zeros(side, side),
            limits: vec![0.0; n],
            r: vec![0.0; side],
            delta: vec![0.0; n],
            jiggles: 0,
            simplex: SimplexNr::new(s.minimum),
        }
    }

    /// `DCM2_subdiagram_nr::initialise_settings(parameters)` (0xad2180). O(m·k).
    ///
    /// `set_up_initial_rows` (slot 112, 0xad0b10): `lock_parameters` and `process_zero_curvature_parameters` call the
    /// slots 488 and 536 of each row, which are empty for a `DCM2_dimension_row`. Then `skip_numerical_solve`
    /// (0xad1750). If it does not skip, `update_residual` (slot 32). Last, the solve status 29 of the g2 globals of
    /// the subdiagram gets 1, and `update_last_residual` (slot 40).
    ///
    /// A skip with m > n gives the limit 0. Thus the loop of `solve_numerically` does no iteration, and
    /// [`Self::post_process_result`] gives the status 0.
    ///
    /// `DCM2_subdiagram_nr_old_inequalities` first calls `update_inequalities(r, true)` in its slot 112 (0xad7da0),
    /// and with m not equal to +156 its slot 16 is [`Self::old_skip_if_active_inequalities`].
    ///
    /// `DCM2_subdiagram_nr_simplex` also calls `update_inequalities(r, true)` first in its slot 112 (0xad0b30). Its
    /// slot 8 (0xad0a10) skips only with no row and no minimum (+356), and its slot 16 is 0xad09f0 (0).
    pub fn initialise_settings(&mut self, s: &mut Subdiagram, nr: &mut NewtonLoop, params: &NewtonParameters) {
        let old = nr.class == NrClass::OldInequalities;
        if old || nr.class == NrClass::Simplex {
            let _ = self.update_inequalities(s, &nr.r, true);
        }
        let skip = if old && s.m != 0 && s.m != s.m_156 {
            self.old_skip_if_active_inequalities(s, nr, params.normal)
        } else {
            skip_numerical_solve(s, nr, params)
        };
        if !skip {
            self.update_residual(s, nr);
        }
        self.subdiagram_statuses(s).increment(Stat::SubdiagramNumCalls, 1);
        Self::update_last_residual(s, nr);
    }

    /// Slot 32 (`update_residual`) of the class: the residual (+8 of the state) gets `DCM2_subdiagram::residuals` of
    /// the arrays +368. O(m·k).
    ///
    /// `DCM2_subdiagram_nr_simplex::update_residual` (0xad0e70) of a subdiagram with a minimum (+356) first writes the
    /// drag residual (+168): slot 312 (`minimum_distance`, [`Self::minimum_distance`]) of the minimum row, if the
    /// list +336 has one.
    pub fn update_residual(&mut self, s: &Subdiagram, nr: &mut NewtonLoop) {
        if nr.class == NrClass::Simplex && s.minimum && !s.min_rows.is_empty() {
            nr.simplex.drag_residual = self.minimum_distance(s);
        }
        nr.residual = self.residuals(s, &mut nr.r);
    }

    /// Slot 40 (`update_last_residual`) of the class: the last residual (+16 of the state) gets the residual (+8).
    /// `DCM2_subdiagram_nr_simplex::update_last_residual` (0xad0aa0) of a subdiagram with a minimum (+356) first
    /// copies the drag residual (+168) into +176. O(1).
    pub fn update_last_residual(s: &Subdiagram, nr: &mut NewtonLoop) {
        if nr.class == NrClass::Simplex && s.minimum {
            nr.simplex.last_drag_residual = nr.simplex.drag_residual;
        }
        nr.last_residual = nr.residual;
    }

    /// Slot 88 (`solution_has_improved`) of the class: the last residual is not less than the residual (`comisd` with
    /// `jnb`). O(m·k) for the convergence test.
    ///
    /// `DCM2_subdiagram_nr_simplex::solution_has_improved` (0xad0dc0) with the minimisation (+186, slot 64
    /// `consider_minimum_row`): at the iteration 0, the last drag residual (+176) is not less than the drag residual
    /// (+168). Else the convergence test (`DCM2_subdiagram::check_convergence(r, false, 0)`, its result into +187)
    /// selects the drag residuals if it passes, and the residuals if it fails.
    fn solution_has_improved(&self, s: &Subdiagram, nr: &mut NewtonLoop) -> bool {
        if nr.class != NrClass::Simplex || !nr.simplex.minimisation {
            return nr.last_residual >= nr.residual;
        }
        if nr.data.state.iteration == 0 {
            return nr.simplex.last_drag_residual >= nr.simplex.drag_residual;
        }
        let converged = self.check_convergence(s, &nr.r, false);
        nr.simplex.converged = converged;
        if converged {
            nr.simplex.last_drag_residual >= nr.simplex.drag_residual
        } else {
            nr.last_residual >= nr.residual
        }
    }

    /// `DCM2_subdiagram_nr::update_equations(parameters)` (0xad1880). The result is `true` if the loop must skip the
    /// convergence test and the step. O(m).
    ///
    /// The slot 504 of each row (`apply(505)`), `unlock_parameters` (slot 496 of each row), and
    /// `new_parameter_equation` (slot 544 of each row, 0) do nothing for a `DCM2_dimension_row`. Slot 24 of the class
    /// (`pre_step_different_active_inequalities(normal)`) gives 0 for `DCM2_subdiagram_nr` (0xad09f0), and is
    /// [`Self::old_pre_step_different_active_inequalities`] for `DCM2_subdiagram_nr_old_inequalities`.
    pub fn update_equations(&mut self, s: &mut Subdiagram, nr: &mut NewtonLoop, params: &NewtonParameters) -> bool {
        match nr.class {
            NrClass::OldInequalities => self.old_pre_step_different_active_inequalities(s, nr, params.normal),
            NrClass::Simplex => {
                self.simplex_pre_step_different_active_inequalities(s, nr);
                false
            }
            NrClass::Plain => false,
        }
    }

    /// `DCM2_subdiagram_nr_simplex::pre_step_different_active_inequalities(normal)` (slot 24, 0xad1480). The result
    /// is 0. O(i·(t + m) + m·k).
    ///
    /// At the iteration 0 the function does nothing. Else the byte +184 becomes 0, and a result 1 of
    /// `update_inequalities(r, false)` (a row came into the matrix) sets it and calls `update_residual` (slot 32) and
    /// `update_last_residual` (slot 40).
    fn simplex_pre_step_different_active_inequalities(&mut self, s: &mut Subdiagram, nr: &mut NewtonLoop) {
        if nr.data.state.iteration == 0 {
            return;
        }
        nr.simplex.changed = false;
        if self.update_inequalities(s, &nr.r, false) == 1 {
            nr.simplex.changed = true;
            self.update_residual(s, nr);
            Self::update_last_residual(s, nr);
        }
    }

    /// Slot 120 (`check_convergence(strict)`) of the class: `DCM2_subdiagram::check_convergence(r, strict, 0)`.
    /// O(m·k).
    ///
    /// `DCM2_subdiagram_nr_simplex::check_convergence` (0xad0ca0) also writes the result into the byte +187. A pass
    /// with a minimum (+356) needs one more test: after the iteration 0 or without the minimisation (+186), a_lin
    /// (+272) must be more than the largest `|δᵢ|` (`fmax` from 0.0). At the iteration 0 with the minimisation, the
    /// linear resolution (manager globals +88) must be more than |the drag residual (+168)|.
    pub fn nr_check_convergence(&self, s: &Subdiagram, nr: &mut NewtonLoop, strict: bool) -> bool {
        let result = self.check_convergence(s, &nr.r, strict);
        if nr.class != NrClass::Simplex {
            return result;
        }
        nr.simplex.converged = result;
        if !result || !s.minimum {
            return result;
        }
        if nr.data.state.iteration != 0 || !nr.simplex.minimisation {
            let largest = nr.delta.iter().fold(0.0, |a: f64, d| d.abs().max(a));
            s.a_lin > largest
        } else {
            self.globals.resolutions.linear > nr.simplex.drag_residual.abs()
        }
    }

    /// `DCM2_subdiagram_nr::pre_step()` (0xad21e0): the byte +47 of the state becomes 0. `pre_iteration_check`
    /// (0x75a310, [`Self::subdiagram_pre_iteration_check`]) calls slot 320 of each row. If one row changes its
    /// equation, `update_residual` (slot 32) and `update_last_residual` (slot 40) run. Then `derivatives` (0xabd360)
    /// writes J and the step limits ([`Self::subdiagram_derivatives`]). O(m·k).
    pub fn pre_step(&mut self, s: &Subdiagram, nr: &mut NewtonLoop) {
        nr.data.state.degenerate = false;
        if self.subdiagram_pre_iteration_check(s) {
            self.update_residual(s, nr);
            Self::update_last_residual(s, nr);
        }
        self.subdiagram_derivatives(s, &mut nr.j, &mut nr.limits);
    }

    /// `DCM2_subdiagram_nr::solve_linear_system()` (slot 48, 0xad6910): copy the m × n part of J and the first m
    /// residuals, and solve `J_mn δ = r` with `DCM2_internal_maths_frustum::solve_general_linear` (0x55b6a0). The
    /// result is `true` if the solve succeeds. O(n³) for the dense solve.
    ///
    /// `DCM2_subdiagram_nr_simplex::solve_linear_system` (slot 48, 0xad6c50) gives this step only with no slack
    /// column (+160) and no minimum (+356). Else, after the iteration 34 the minimisation (+186) stops
    /// (`deactivate_minimisation`, slot 10), and [`System::simplex_solve`] gives the step with the byte +186 and the
    /// byte +185.
    pub fn solve_linear_system(&mut self, s: &mut Subdiagram, nr: &mut NewtonLoop) -> bool {
        if nr.class == NrClass::Simplex && (s.m_160 != 0 || s.minimum) {
            if nr.data.state.iteration > SIMPLEX_MINIMISATION_LIMIT {
                nr.simplex.minimisation = false;
            }
            let flags = (nr.simplex.minimisation, nr.simplex.toggle);
            return self.simplex_solve(s, &nr.j, &nr.r, flags, &mut nr.delta);
        }
        let (m, n) = (
            usize::try_from(s.m).expect("m is not negative"),
            usize::try_from(s.n).expect("n is not negative"),
        );
        let mut jmn = Matrix::zeros(m, n);
        for row in 0..m {
            for column in 0..n {
                *jmn.get_mut(row, column).expect("in J_mn") = nr.j.get(row, column).expect("in J");
            }
        }
        self.solve_general_linear_line(jmn.rows(), jmn.cols());
        let outcome = maths_frustum_solve_general_linear(&jmn, &nr.r[..m], &mut nr.delta, None, None);
        self.note_maths_frustum(s, outcome.used_lapack);
        outcome.solved
    }

    /// `DCM2_subdiagram_nr::take_valid_step()` (0xad2d20, notes section 65). The result is `true` if a step that
    /// improves the residual occurs. O(n) and the trials.
    ///
    /// 1. f = 1.1. For each |δᵢ| more than its limit (`comisd` and `jbe`), f = `minsd(limitᵢ / |δᵢ|, f)`. If 1.0 > f,
    ///    δ ← f·δ.
    /// 2. The byte +365 (`contains_offset_loop_constraints`) is clear.
    /// 3. [`Self::check_step`] with the flag 0. Then [`Self::take_step_that_improves_solution`] (slot 72), and after
    ///    a success `update_last_residual` (slot 40).
    /// 4. A step that `check_step` rejects: [`Self::post_iteration_check`] with δ and the two flags 0. If it asks
    ///    for new values, `update_residual` (slot 32) and `update_last_residual` (slot 40). The result is `false`.
    ///
    /// # Panics
    ///
    /// For the panics of the steps.
    pub fn take_valid_step(&mut self, s: &mut Subdiagram, nr: &mut NewtonLoop) -> bool {
        scale_to_limits(&mut nr.delta, &nr.limits);
        // `process_offset_loop_circle_inversions` runs only with the byte +365.
        assert!(
            !contains_offset_loop_constraints(s),
            "process_offset_loop_circle_inversions (0x75d540) of take_valid_step (0xad2d20) has no port (task C.1mg)"
        );
        if !self.check_step(s, &mut nr.delta, false) {
            if self.post_iteration_check(s, &nr.delta, false, false) {
                self.update_residual(s, nr);
                Self::update_last_residual(s, nr);
            }
            return false;
        }
        let improved = if nr.class == NrClass::Simplex {
            self.simplex_take_step_that_improves_solution(s, nr)
        } else {
            self.take_step_that_improves_solution(s, nr)
        };
        if improved {
            Self::update_last_residual(s, nr);
            return true;
        }
        false
    }

    /// `DCM2_subdiagram_nr::take_step_that_improves_solution()` (slot 72, 0xad24b0, notes section 65). The result is
    /// `true` if a trial step decreases the residual or keeps it. O(trials · (n + m·k)).
    ///
    /// `new_parameter_equation` gives 0. At the iteration 5, `consider_minimum_row` (slot 64, 0xad7b00) gives 0, thus
    /// the number of trials becomes 5. Each trial: [`Self::modify_geometries`] with δ, the slot 504 of each row
    /// (empty), the last norm of the step (+56) gets the norm (+64), and the norm becomes `sqrt(Σ δᵢ²)` in the index
    /// order. Then `update_residual` (slot 32), and `solution_has_improved` (slot 88, 0xad0ad0): last ≥ new gives
    /// `true`. Else δ ← −0.5·δ the first time and 0.5·δ after that. `process_scalable_sets` (0x75cd10) acts only for
    /// a seed with scalable sets.
    ///
    /// After the last trial (LABEL_27, 0xad2702): if the residual (+8) is more than t = `maxsd`((m·a_lin)·a_lin,
    /// ε₁₀·residual) (`comisd` with `jbe`), the geometries go back to the start of the step: `modify_geometries`
    /// with a copy of δ in which each value is δᵢ + δᵢ, and then `update_residual`. Then
    /// [`Self::change_conditions_and_try_again_if_possible`] with `false`, the byte +72 becomes 1, and the result is
    /// `false`.
    ///
    /// Measured with `gdb` in the CAD session 2082: at the iteration 5 or 6 with 5 trials, the undo and then
    /// `change_conditions` give the status 0 and the byte +32, and `solve_numerically` gives the status 0.
    pub fn take_step_that_improves_solution(&mut self, s: &mut Subdiagram, nr: &mut NewtonLoop) -> bool {
        // Slot 64 (`consider_minimum_row`) is the byte +186 for `DCM2_subdiagram_nr_simplex` (0xad7b60).
        let consider_minimum_row = nr.class == NrClass::Simplex && nr.simplex.minimisation;
        if nr.data.state.iteration == TRIALS_AT_5 && !consider_minimum_row {
            nr.data.state.trials = TRIALS_AT_5;
        }
        let mut trial = 0;
        while trial < nr.data.state.trials {
            self.modify_geometries(s, &nr.delta);
            nr.last_step_norm = nr.step_norm;
            let sum = nr.delta.iter().fold(0.0, |sum, d| sum + d * d);
            nr.step_norm = d3u::maths::sqrt(sum);
            self.update_residual(s, nr);
            if self.solution_has_improved(s, nr) {
                return true;
            }
            assert!(
                !contains_offset_loop_constraints(s),
                "process_offset_loop_circle_inversions (0x75d540) of take_step_that_improves_solution (0xad24b0) has \
                 no port (task C.1mg)"
            );
            let factor = if trial == 0 { -0.5 } else { 0.5 };
            for d in &mut nr.delta {
                *d *= factor;
            }
            self.process_scalable_set_steps(s, &mut nr.delta);
            trial += 1;
        }
        let m = f64::from(s.m);
        let relative = self.globals.resolutions.relative;
        // 0xad2734: `maxsd`, then `comisd` with `jbe`.
        let threshold = maxsd((m * s.a_lin) * s.a_lin, relative * nr.residual);
        if nr.residual > threshold {
            let undo: Vec<f64> = nr.delta.iter().map(|&d| d + d).collect();
            self.modify_geometries(s, &undo);
            self.update_residual(s, nr);
        }
        self.change_conditions_and_try_again_if_possible(s, nr, false);
        nr.ended = true;
        false
    }

    /// `DCM2_subdiagram_nr_simplex::take_step_that_improves_solution()` (slot 72, 0xad3eb0). The result is `true` if
    /// the step is taken. O(n + trials · (n + m·k)).
    ///
    /// The position of the step (+56 of the state) becomes 0.0. Without the minimisation (+186, slot 64
    /// `consider_minimum_row`), [`Self::take_step_that_improves_solution`]. Else:
    ///
    /// 1. If a_lin (+272) is more than the largest `|δᵢ|` (`fmax` from 0.0), `deactivate_minimisation` and `true`.
    /// 2. [`Self::prepare_for_linear_search_minimum`], a copy of δ, and `line_search_minimum::doit(n)` on the
    ///    functions of the class ([`MinimumLineSearch`]) with n = `(int)(log(largest / L) / ln 2 + 1.0)` (L the linear
    ///    resolution, manager globals +88).
    /// 3. A search that fails: δ gets its copy back, `update_residual`, and the base function.
    /// 4. With the position p = 0.0 and the minimisation (always), `deactivate_minimisation` and `true` (LABEL_79).
    ///    Else δ ← p·δ.
    /// 5. If the iteration (+24) is not 0 or the last residual (+16) is not less than ε₁₀, the byte +184 is clear,
    ///    and p < 1.0: a drag residual (+168) that is not less than the last drag residual (+176) gives
    ///    `deactivate_minimisation` and `false`.
    /// 6. If a_lin is not more than the largest `|δᵢ|`: the byte +185 toggles if the residual is more than the last
    ///    residual, and `true`. Else `deactivate_minimisation` and `true`.
    fn simplex_take_step_that_improves_solution(&mut self, s: &mut Subdiagram, nr: &mut NewtonLoop) -> bool {
        nr.last_step_norm = 0.0;
        if !nr.simplex.minimisation {
            return self.take_step_that_improves_solution(s, nr);
        }
        let largest = largest_size(&nr.delta);
        if s.a_lin > largest {
            nr.simplex.minimisation = false;
            return true;
        }
        self.prepare_for_linear_search_minimum(s, nr);
        let saved = nr.delta.clone();
        let largest = largest_size(&nr.delta);
        let n = cvttsd2si(d3u::maths::log(largest / self.globals.resolutions.linear) / core::f64::consts::LN_2 + 1.0);
        let found = d3u::search::LineSearchMinimum::default().doit(
            &mut MinimumLineSearch {
                system: self,
                s,
                nr: &mut *nr,
            },
            n,
        );
        if !found {
            nr.delta = saved;
            self.update_residual(s, nr);
            return self.take_step_that_improves_solution(s, nr);
        }
        let position = nr.last_step_norm;
        if position == 0.0 {
            nr.simplex.minimisation = false;
            return true;
        }
        for d in &mut nr.delta {
            *d *= position;
        }
        let relative = self.globals.resolutions.relative;
        if (nr.data.state.iteration != 0 || relative <= nr.last_residual)
            && !nr.simplex.changed
            && position < 1.0
            && nr.simplex.drag_residual >= nr.simplex.last_drag_residual
        {
            nr.simplex.minimisation = false;
            return false;
        }
        if s.a_lin <= largest_size(&nr.delta) {
            if nr.residual > nr.last_residual {
                nr.simplex.toggle = !nr.simplex.toggle;
            }
            return true;
        }
        nr.simplex.minimisation = false;
        true
    }

    /// `DCM2_subdiagram_nr_simplex::prepare_for_linear_search_minimum()` (0xad3c80). O(n + m·k).
    ///
    /// [`Self::move_to`] 1.0 and `update_residual`: r₁ is the residual. [`Self::move_to`] 0.0, `update_residual`, and
    /// `update_last_residual`: r₀ is the residual. If ε₁₀ (manager globals +104) is more than r₀, the weight of the
    /// drag residual (+160) becomes 1000.0 if r₁ < ε₁₀ (`cmpltsd` and `blendvpd`), else 1e-8. Else the weight gets
    /// the value of +152, times 0.75 after the iteration 10, and +152 gets the weight.
    fn prepare_for_linear_search_minimum(&mut self, s: &mut Subdiagram, nr: &mut NewtonLoop) {
        self.move_to(s, nr, 1.0);
        self.update_residual(s, nr);
        let at_one = nr.residual;
        self.move_to(s, nr, 0.0);
        self.update_residual(s, nr);
        Self::update_last_residual(s, nr);
        let at_zero = nr.residual;
        let relative = self.globals.resolutions.relative;
        if relative > at_zero {
            nr.simplex.line_search[1] = if at_one < relative { 1000.0 } else { 1e-8 };
            return;
        }
        let mut weight = nr.simplex.line_search[0];
        if nr.data.state.iteration > 10 {
            weight *= 0.75;
        }
        nr.simplex.line_search = [weight, weight];
    }

    /// `DCM2_subdiagram_nr_simplex::move_to(x)` (0xad38a0): the geometries move to the position x along δ. The
    /// position is the field +56 of the state. O(n + m) for each move.
    ///
    /// Nothing changes if x is the position p. Else, with p not 0.0, `apply_inverse_step` of p·δ. Then the position
    /// becomes x, and with x not 0.0, `modify_geometries` of x·δ with no step data.
    fn move_to(&mut self, s: &mut Subdiagram, nr: &mut NewtonLoop, x: f64) {
        let position = nr.last_step_norm;
        if x == position {
            return;
        }
        if position != 0.0 {
            let back: Vec<f64> = nr.delta.iter().map(|d| d * position).collect();
            self.apply_inverse_step(s, &back);
        }
        nr.last_step_norm = x;
        if x == 0.0 {
            return;
        }
        let step: Vec<f64> = nr.delta.iter().map(|d| d * x).collect();
        self.modify_geometries(s, &step);
    }

    /// `DCM2_subdiagram_nr::change_conditions_and_try_again_if_possible(jiggle)` (0xad2320). The result is `true`.
    /// O(m) for `unfix_parameters`.
    ///
    /// 1. The first call sets the byte +45 and calls `DCM2_subdiagram::unfix_parameters` (0x75e760): a `true`
    ///    ends the function.
    /// 2. With `jiggle` (LABEL_10): `jiggle_and_restart(1.0, true)`, the jiggle counter (+36) increments, the last
    ///    residual (+16) gets `residuals` of the arrays +368, and the byte +46 becomes 0.
    /// 3. Slot 10 (`deactivate_minimisation`, 0xad7b10) gives 0 for `DCM2_subdiagram_nr`.
    /// 4. A subdiagram with no linear inequality row (`has_linear_inequality_rows`, 0xab0220, reads the list +328 and
    ///    not +372) gives the status 0 (+0) and the byte +32, which stops the loop. A subdiagram with linear
    ///    inequality rows that is not a last chance (slot 112, `is_last_chance`, is the base function) gives the same.
    ///
    /// `DCM2_subdiagram_nr_simplex::deactivate_minimisation` (0xad0a60) gives the byte +186 and clears it.
    ///
    /// # Panics
    ///
    /// For a last-chance subdiagram with linear inequality rows: the test of its members and the jiggles with the
    /// factors 0.125, 0.0625, and 0.03125 have no port.
    pub fn change_conditions_and_try_again_if_possible(
        &mut self,
        s: &mut Subdiagram,
        nr: &mut NewtonLoop,
        jiggle: bool,
    ) {
        if !nr.data.state.unfix_tried {
            nr.data.state.unfix_tried = true;
            if self.subdiagram_unfix_parameters(s) {
                return;
            }
        }
        if jiggle {
            self.newton_jiggle(s, nr, 1.0);
            nr.data.state.byte_46 = false;
            return;
        }
        if nr.class == NrClass::Simplex && nr.simplex.minimisation {
            nr.simplex.minimisation = false;
            return;
        }
        // LABEL_19 of 0xad2320: a last-chance subdiagram with linear inequality rows and only fixed or frozen
        // neighbours gets up to three jiggles with the factors 0.125, 0.0625, and 0.03125 (by the count +36).
        if s.has_linear_inequality_rows() && s.last_chance && self.fixed_neighbours_held(s) && !s.minimum {
            let factor = match nr.jiggles {
                0 => Some(0.125),
                1 => Some(0.0625),
                2 => Some(0.03125),
                _ => None,
            };
            if let Some(factor) = factor {
                self.newton_jiggle(s, nr, factor);
                nr.data.state.byte_46 = false;
                return;
            }
        }
        nr.status = 0;
        nr.stopped = true;
    }

    /// The test of the fixed neighbours (+80 and +88) in `DCM2_subdiagram_nr_simplex::try_degenerate_solver`
    /// (0xad0fe0) and `change_conditions_and_try_again_if_possible` (0xad2320): each node has the fixed state (+140)
    /// 0 or 1 (an unsigned test) and the bit 0x20 of the byte +490 (the bit 21 of the flag word +488) clear. O(k).
    #[must_use]
    pub fn fixed_neighbours_held(&self, s: &Subdiagram) -> bool {
        s.fixed.iter().all(|r| {
            let node = &self.g_nodes[r.node];
            u32::try_from(node.fixed.0).is_ok_and(|f| f <= 1) && node.flags & FIXED_NEIGHBOUR_BIT_21 == 0
        })
    }

    /// The jiggle of `process_failure` (0xad2a20) and of `change_conditions_and_try_again_if_possible` (0xad2320):
    /// `jiggle_and_restart(factor, true)`, the jiggle counter (+36 of the state) increments, and the last residual
    /// (+16) gets `residuals` of the arrays +368. O(n + m·k).
    fn newton_jiggle(&mut self, s: &mut Subdiagram, nr: &mut NewtonLoop, factor: f64) {
        let _ = self.jiggle_and_restart(s, factor, true);
        nr.jiggles += 1;
        nr.last_residual = self.residuals(s, &mut nr.r);
    }

    /// `DCM2_subdiagram_nr::process_failure(parameters)` (0xad2a20, notes section 66): the linear solve of the step
    /// failed. The result is `true` if `solve_numerically` must skip the step (LABEL_27). Else the step δ of the
    /// degenerate solve goes to [`Self::take_valid_step`]. O(n³) for the degenerate solve.
    ///
    /// 1. Slot 7 (`process_failures_in_inequalities(normal)`) gives 0 for `DCM2_subdiagram_nr` (0xad7af0). For
    ///    `DCM2_subdiagram_nr_old_inequalities` it is [`Self::old_process_failures_in_inequalities`], and its result
    ///    `true` is the result.
    /// 2. With the byte +365 (`contains_offset_loop_constraints`) and a jiggle counter (+36) not more than 9: a
    ///    jiggle with the factor 0.1 (`jiggle_and_restart(0.1, true)`, the counter increments, and the last
    ///    residual +16 gets `residuals`), and `true`.
    /// 3. If the strict convergence test (`check_convergence(r, true, false)`) passes: the status 2, the byte +32,
    ///    and `true`.
    /// 4. If `try_degenerate_solver` (slot 18, 0xad0a80: the byte +8 of the parameters if the limit +4 is more than
    ///    the dword +40): the dword +40 increments, or the byte +44 becomes 1 at a G1
    ///    discontinuity ([`Self::at_g1_discontinuity`]). Then [`Self::degenerate_linear_solve`] (slot 19). After a
    ///    solve, with the byte +46 set, let a be the largest |δᵢ| (`andpd` and `maxsd` from 0.0, in the index
    ///    order). If the linear accuracy of the g2 globals (+88) is more than a (`comisd` and `ja`): a jiggle with
    ///    1.0, the byte +46 becomes 0, and `true`. Else the byte +47 becomes 1, and `false`. A failed solve goes to
    ///    the step 5 with `false`.
    /// 5. Without the degenerate solver, the argument is the byte +46.
    ///    [`Self::change_conditions_and_try_again_if_possible`] with it, and `true`.
    ///
    /// # Panics
    ///
    /// With the byte +365 (a loop hub of a pattern), and for the panics of the steps.
    pub fn process_failure(&mut self, s: &mut Subdiagram, nr: &mut NewtonLoop, params: &NewtonParameters) -> bool {
        if nr.class == NrClass::OldInequalities && self.old_process_failures_in_inequalities(s, nr, params.normal) {
            return true;
        }
        if contains_offset_loop_constraints(s) && nr.jiggles <= OFFSET_LOOP_JIGGLES {
            self.newton_jiggle(s, nr, OFFSET_LOOP_JIGGLE);
            return true;
        }
        if self.check_convergence(s, &nr.r, true) {
            nr.status = SOLVED_LOOSE;
            nr.stopped = true;
            return true;
        }
        let jiggle = if try_degenerate_solver(s, nr, params, || self.fixed_neighbours_held(s)) {
            if self.at_g1_discontinuity(s) {
                nr.byte_44 = true;
            } else {
                nr.dword_40 += 1;
            }
            if self.degenerate_linear_solve(s, nr) {
                if nr.data.state.byte_46 {
                    // 0xad2b20: `andpd` with the sign mask, then `maxsd xmm0, xmm1` with the value first.
                    let largest = nr.delta.iter().fold(0.0, |a, d| maxsd(d.abs(), a));
                    if self.globals.linear_accuracy > largest {
                        self.newton_jiggle(s, nr, 1.0);
                        nr.data.state.byte_46 = false;
                        return true;
                    }
                }
                nr.data.state.degenerate = true;
                return false;
            }
            false
        } else {
            nr.data.state.byte_46
        };
        self.change_conditions_and_try_again_if_possible(s, nr, jiggle);
        true
    }

    /// `DCM2_subdiagram_nr::degenerate_linear_solve()` (slot 19, 0xad6d50). The result is `true` if the solve
    /// succeeds. O(s³) for the singular value decomposition.
    ///
    /// The manager globals byte +240 (`DCM2_set_compute_singular`) selects `compute_degenerate_step`, and it is 0 in
    /// the port. Thus, with n (+148) not less than m (+152), `DCM2_solve_degenerate_linear` (0x681e60) solves with a
    /// copy of the full J (s × s), the residuals (+368), and the step δ (+512). It reads the angular resolution
    /// (+96) and ε₁₀ (+104) of the manager globals. With m > n, the result is `false`.
    ///
    /// `DCM2_subdiagram_nr_simplex::degenerate_linear_solve` (0xad6e30) has no test of m and n: with k = max(m, n),
    /// `copy_existing_arrays(J', r', k)` (0xad1be0) gives the k × k top left part of J and the first m residuals,
    /// `DCM2_solve_degenerate_linear` solves into a vector of k values, and the step gets its first n values.
    pub fn degenerate_linear_solve(&self, s: &Subdiagram, nr: &mut NewtonLoop) -> bool {
        let res = self.globals.resolutions;
        if nr.class == NrClass::Simplex {
            let k = usize::try_from(s.m.max(s.n)).expect("m and n are not negative");
            let m = usize::try_from(s.m).expect("m is not negative");
            let mut j = Matrix::zeros(k, k);
            for column in 0..k.min(nr.j.cols()) {
                for row in 0..k.min(nr.j.rows()) {
                    *j.get_mut(row, column).expect("in J'") = nr.j.get(row, column).expect("in J");
                }
            }
            let mut r = vec![0.0; k];
            r[..m].copy_from_slice(&nr.r[..m]);
            let mut solution = vec![0.0; k];
            self.maths_frustum_svd_line(&j);
            let outcome = solve_degenerate_linear(&j, &r, &mut solution, res.angular, res.relative, None, None);
            self.note_maths_frustum(s, outcome.used_lapack);
            let n = nr.delta.len();
            nr.delta.copy_from_slice(&solution[..n]);
            return outcome.solved;
        }
        if s.n < s.m {
            return false;
        }
        // `DCM2_solve_degenerate_linear` (0x681e60) calls `form_nr_svd`, which takes a journal line number, under the
        // test of `DCM2_matrix_rank`.
        self.maths_frustum_svd_line(&nr.j);
        let outcome = solve_degenerate_linear(&nr.j, &nr.r, &mut nr.delta, res.angular, res.relative, None, None);
        self.note_maths_frustum(s, outcome.used_lapack);
        outcome.solved
    }

    /// `DCM2_subdiagram::at_g1_discontinuity()` (0x75e870): a row of the list +304, from the head, with a numeric
    /// parameter that is locked at a discontinuity. O(m).
    ///
    /// `DCM2_matrix_row::at_g1_discontinuity` (0x6de760) reads +32 of each numeric parameter (slots 27 and 28 of
    /// the row). Slot 27 gives 0 for a `DCM2_dimension_row`, a radius row, a `DCM2_pp_on_l_row`, and a
    /// `DCM2_singular_tangent_row` (0x6cf9d0). For a parametric row, it gives the two help parameters (0x6cf9f0
    /// and 0x6cfa80), and for an equal derivative row its help parameter (0x6cfc10 and 0x6cfa90). `set_locked_dcon`
    /// (0x74fa20) writes +32 and the byte +24 together, and `reset_locked_dcon` (0x74fd20) clears them together. Thus
    /// the port reads the byte +24.
    #[must_use]
    pub fn at_g1_discontinuity(&self, s: &Subdiagram) -> bool {
        s.rows
            .iter()
            .any(|row| row.numeric_parameters().iter().any(|q| q.numeric.locked))
    }

    /// `DCM2_subdiagram::unfix_parameters()` (0x75e760): the OR of slot 64 of each row of the list +304, from the
    /// head. Slot 64 is `DCM2_parametric_row::unfix_parameters` (0x6d05e0, [`Self::parametric_unfix_parameters`])
    /// for a parametric row, and 0x6cf240 (`xor eax, eax`) for each other row class of the port (measured with `gdb`
    /// in the vtables). The loop of the members that follows needs `use_t_nodes`, which is false in the port. O(m).
    ///
    /// # Panics
    ///
    /// With `use_t_nodes` (the t nodes, task N.4).
    fn subdiagram_unfix_parameters(&self, s: &mut Subdiagram) -> bool {
        let mut unfixed = false;
        for row in s.rows.iter_mut().rev() {
            if let Some(p) = &mut row.parametric {
                unfixed |= Self::parametric_unfix_parameters(p);
            }
        }
        assert!(
            s.g.is_empty() || !self.use_t_nodes(self.partition_of(s.seed)),
            "the members of DCM2_subdiagram::unfix_parameters (0x75e760) with use_t_nodes come with task N.4"
        );
        unfixed
    }

    /// `DCM2_subdiagram_nr::post_process_result()` (0xad7260). O(m·k).
    ///
    /// If the loop stopped at the limit or with the byte +72, `update_inequalities` and the strict convergence test
    /// give the status 2 or 0. The polish of `polish_singular_roots` runs only with the manager globals byte +240
    /// (`DCM2_set_compute_singular`), which is 0 in the port.
    ///
    /// [`Self::update_inequalities`] with `false` (measured with `gdb` in the CAD session 2082, 30 calls). The result
    /// 2 gives the status 0. The result 1 gives `update_residual` (slot 4). Then the strict test (slot 15,
    /// `check_convergence(true)`) gives the status 2, or 0 if it fails.
    pub fn post_process_result(&mut self, s: &mut Subdiagram, nr: &mut NewtonLoop) {
        if nr.data.state.iteration != nr.data.state.limit && !nr.ended {
            return;
        }
        let updated = self.update_inequalities(s, &nr.r, false);
        if updated == super::ie_tracker::TOO_MANY_ROWS {
            nr.status = 0;
            return;
        }
        if updated == 1 {
            self.update_residual(s, nr);
        }
        nr.status = if self.nr_check_convergence(s, nr, true) {
            SOLVED_LOOSE
        } else {
            0
        };
    }

    /// `DCM2_subdiagram::compute_succeeded(loose)` (0x75e170). O(n + m).
    ///
    /// Slot 49 (`variables_at_compute_success`, the offset 392) of each row of the list +304, from the head. The slot of
    /// a `DCM2_dimension_row` (0x6d30b0) and of a `DCM2_pp_on_l_row` (0x6d30f0) acts only for an internal equal distance
    /// (`an_internal_equal_distance`): its equal size (slot 274) gets `update_internal_values(true)`
    /// (`equal_scalar_update_internal_values`), and each internal distance of the size with a v record in the
    /// subdiagram gets the size as its value. The slot of the radius, singular tangent, pattern, and symmetry rows is
    /// empty (0x6cf370, read in the vtables of the loaded library). The slot of a `DCM2_parametric_row` (0x6cf810) calls
    /// slot 10 of its two help parameters (+80, +88): [`Self::parametric_variables_at_compute_success`]. The slot of an
    /// equal derivative row is [`Self::equal_derivative_variables_at_compute_success`] (0x6d3bb0), and the slot of a
    /// `DCM2_sing_tang_para_row` is [`Self::sing_tang_para_variables_at_compute_success`] (0x6d1bf0).
    ///
    /// Then the same slot of each matrix row of the list +320 from its head. The slot of an equation row and of an
    /// inequality row is empty. With `loose`, the byte +360 ([`Subdiagram::inaccurate`]), or the state 3 (+196), each member gets the
    /// worst t status 1. The probe `the_numeric_compute_steps_agree` measures 0 at +360 after `resolve_more`. A point and
    /// a line have none of the types 7 to 9, 11, 13, and 27, which have more steps. The types 7 to 9 call slot 77
    /// (`set_t_statuses(1)`): each member that is not fixed, then the set, gets the worst t
    /// status 1. The types 11 and 13 call slot
    /// 272 (`equal_para`), and with a result `synch_help_points(false)` (0x484a10) of the equal parameter. Slot 272 of a `DCM2_equal_para` gives the node itself. Slot 272 of an
    /// equal distance (`DCM2_equal_dist`, vtable 0xdc6670) is the base function (0x277550), thus such an equal size
    /// goes to the next member with no change. Slot 272 of a `DCM2_variable_g_node` is also the base function
    /// (`DCM2_g_node::equal_para`, read in the vtable of the class), thus a public variable and the variable of a
    /// chain also go to the next member. A size of the application (the type 11, vtable 0xdce8e0) has the same base
    /// slot 272.
    ///
    /// # Panics
    ///
    /// For a member of the types 11, 13, or 27 that is not an equal size or a variable g node, and for the panics of
    /// `synch_help_points` (the byte +560 of the equal parameter, and the limits of a curve of the port).
    pub fn compute_succeeded(&mut self, s: &Subdiagram, loose: bool) {
        for row in s.rows.iter().rev() {
            self.row_variables_at_compute_success(s, row);
        }
        // The rows of the list +320 from its head (decompiled lines 41 thru 49). The slot of an equation row and of an
        // inequality row (0x6cf0f0 for the vtable 0xdf2a68) is empty.
        for row in s.variable_rows.iter().rev() {
            if let super::row_lists::VariableRow::Matrix(row) = row {
                self.row_variables_at_compute_success(s, row);
            }
        }
        if loose || s.inaccurate || s.state == 3 {
            for r in &s.g {
                self.set_worst_t_status(r.node, crate::model::status::TStatus::Resolution);
            }
        }
        for r in &s.g {
            match self.geometry(r.node).kind.0 {
                // Slot 77 of a scalable set (`DCM2_set_g_node::set_t_statuses(1)`, 0x732050): the members that are
                // not fixed, then the set itself, get the worst t status 1.
                7..=9 => self.set_t_statuses(r.node, crate::model::status::TStatus::Resolution),
                11 | 13 => {
                    assert!(
                        self.g_nodes[r.node].equal_size.is_some() || self.is_variable_g(r.node),
                        "compute_succeeded (0x75e170) of the types 11 or 13 is not in the slice"
                    );
                    // Slot 272 (`equal_para`) of an equal parameter gives the node itself.
                    if self.is_equal_para(r.node) {
                        self.equal_para_synch_help_points(r.node);
                    }
                }
                27 => panic!("compute_succeeded (0x75e170) of the type 27 is not in the slice"),
                _ => {}
            }
        }
    }

    /// Slot 49 (`variables_at_compute_success`, the offset 392) of the matrix row `row` in
    /// [`Self::compute_succeeded`]. O(h) in the hes nodes of an equal size.
    ///
    /// # Panics
    ///
    /// For a `DCM2_singular_parametric_row` (task N.3, part s).
    fn row_variables_at_compute_success(&mut self, s: &Subdiagram, row: &super::process::MatrixRow) {
        let in_subdiagram = |d: Id<DNode>| s.v.iter().any(|v| v.node == VNode::D(d));
        // Slot 49 of a loop row is 0x6cf370, one `retn`.
        if row.loop_row.is_some() {
            return;
        }
        if let Some(e) = &row.equal_derivative {
            self.equal_derivative_variables_at_compute_success(e);
            return;
        }
        if let Some(c) = &row.curve_length {
            self.curve_length_variables_at_compute_success(c);
            return;
        }
        if let Some(p) = &row.parametric {
            self.parametric_variables_at_compute_success(s, p);
            return;
        }
        if let Some(st) = &row.singular {
            match st.class {
                super::singular_tangent_row::SingularClass::Tangent => {}
                super::singular_tangent_row::SingularClass::TangPara(_) => {
                    self.sing_tang_para_variables_at_compute_success(s, row);
                }
                super::singular_tangent_row::SingularClass::Parametric => panic!(
                    "DCM2_singular_parametric_row::variables_at_compute_success (0x6d1b50) comes with task N.3 \
                     (part s)"
                ),
            }
            return;
        }
        let dimension_row =
            row.singular.is_none() && row.pattern.is_none() && row.parametric.is_none() && row.scale.is_none();
        if let VNode::D(d) = row.d
            && dimension_row
            && self.an_internal_equal_distance(d)
        {
            let size = self
                .equal_size_of_d(d)
                .expect("an internal distance has its equal size (slot 274)");
            self.equal_scalar_update_internal_values(size, true, &in_subdiagram);
        }
    }

    /// `DCM2_subdiagram::process_scalable_sets(δ)` (0x75cd10): the scale steps of the anisotropically scalable sets
    /// after a change of the step δ in `take_step_that_improves_solution`. O(n).
    ///
    /// The function acts only if the global data of the seed (g node +56) counts a uni- or a bi-scalable set (+108
    /// and +112). For each member of the types 8 and 9 (slot 117, `any_kind_of_anisotropically_scalable_set`), the
    /// record (`use_numericg`) gives the column j of the component 3. A negative j skips the member. With S the scale
    /// of the record (+80) and x = δj / S: if |1 − (x + x)| ≥ E (the relative resolution, +104), δj becomes
    /// `((1 − x) / (1 − (x + x)) − 1)·S`. A bi-scalable set does the same with the column of the component 4.
    ///
    /// # Panics
    ///
    /// For a bi-scalable set with a fixed component 4: the original then reads the vector at a negative index.
    pub fn process_scalable_set_steps(&self, s: &Subdiagram, delta: &mut [f64]) {
        let data = &self.partitions[self.partition_of(s.seed)].global_data;
        if data.uni_scalable_sets + data.bi_scalable_sets == 0 {
            return;
        }
        let relative = self.globals.resolutions.relative;
        let correct = |d: &mut f64, scale: f64| {
            let x = *d / scale;
            if (1.0 - (x + x)).abs() >= relative {
                *d = ((1.0 - x) / (1.0 - (x + x)) - 1.0) * scale;
            }
        };
        for r in &s.g {
            let kind = self.geometry(r.node).kind.0;
            if !matches!(kind, 8 | 9) {
                continue;
            }
            let record = s.record(self.use_numericg(s, r.node));
            let Some(Ok(first)) = record.columns.get(3).map(|&c| usize::try_from(c)) else {
                continue;
            };
            correct(&mut delta[first], record.scale_scale);
            if kind == 9 {
                let second = usize::try_from(record.columns[4])
                    .expect("process_scalable_sets (0x75cd10) of a fixed second scale reads a negative index");
                correct(&mut delta[second], record.scale_scale);
            }
        }
    }
}

/// The uniform scale of `take_valid_step` (0xad2d20, the code from 0xad2d60 to 0xad2e59). O(n).
///
/// f = 1.1. For each |δᵢ| more than its limit (`comisd` and `jbe`), f = `minsd(limitᵢ / |δᵢ|, f)`. If 1.0 > f
/// (`comisd` and `ja`), δ ← f·δ.
pub fn scale_to_limits(delta: &mut [f64], limits: &[f64]) {
    let mut scale = SCALE_START;
    for (d, &limit) in delta.iter().zip(limits) {
        let size = d.abs();
        if !branch::jbe(size, limit) {
            scale = minsd(limit / size, scale);
        }
    }
    if 1.0 > scale {
        for d in delta {
            *d *= scale;
        }
    }
}

/// `DCM2_subdiagram::contains_offset_loop_constraints()` (0x75cd00): the byte +365 of the subdiagram
/// ([`Subdiagram::offset_loops`]). O(1).
const fn contains_offset_loop_constraints(s: &Subdiagram) -> bool {
    s.offset_loops
}

/// The limit of the jiggle counter (+36 of the state) for the offset loops of `process_failure` (0xad2a20): 9.
const OFFSET_LOOP_JIGGLES: i32 = 9;

/// The jiggle factor of `process_failure` (0xad2a20) for the offset loops: 0.1.
const OFFSET_LOOP_JIGGLE: f64 = 0.1;

/// `DCM2_subdiagram_nr::skip_numerical_solve(parameters)` (0xad1750). The result is `true` if the Newton loop does not
/// start. O(1).
///
/// 1. `skip_if_no_constraints` (slot 8, 0xad09c0): m (+152) = 0 gives the status 3, the limit −1, and `true`.
/// 2. With m equal to +156 and m > n (+148) (`jg`):
///    - The out flag (the byte +0 of the parameters) gives the limit 0. The status stays 0.
///    - Else the byte +448 (the fixed help-point pass, [`Subdiagram::fixed_hp_pass`]) gives the status 0 and the
///      limit 0.
///    - Else, with the byte +1 of the parameters clear, slot 112 of the subdiagram (`is_last_chance`) runs if it is
///      not the base function, but the code does not use its result. Then the status 0 and the limit 0.
///
///    Each of the three gives `true`.
/// 3. With m equal to +156 and m not more than n: `false`.
/// 4. With m not equal to +156: `skip_if_active_inequalities(normal)` (slot 16, 0xad09f0), which gives 0 with no
///    inequality row.
fn skip_numerical_solve(s: &Subdiagram, nr: &mut NewtonLoop, params: &NewtonParameters) -> bool {
    // `DCM2_subdiagram_nr_simplex::skip_if_no_constraints` (slot 8, 0xad0a10) gives 0 for a subdiagram with a
    // minimum (+356).
    let minimum = nr.class == NrClass::Simplex && s.minimum;
    if s.m == 0 && !minimum {
        nr.status = SOLVED_TIGHT;
        nr.data.state.limit = -1;
        return true;
    }
    if s.m != s.m_156 || s.m <= s.n {
        return false;
    }
    if params.process_flag {
        nr.data.state.limit = 0;
        return true;
    }
    // The byte +448 and the byte +1 of the parameters select only the call of slot 112, which has no effect.
    nr.status = 0;
    nr.data.state.limit = 0;
    true
}

/// `DCM2_subdiagram_nr::try_degenerate_solver(parameters)` (slot 18, 0xad0a80): the byte +8 of the parameters (the
/// degenerate solver is permitted) if the limit +4 of the parameters is more than the dword +40 of the state. O(1).
///
/// `DCM2_subdiagram_nr_simplex::try_degenerate_solver` (0xad0fe0) also needs no minimum (+356) and a last-chance
/// subdiagram (slot 112, `is_last_chance`, not the base function), whose members all have +140 not more than 1 and
/// the bit 0x20 of +490 clear.
///
/// The argument `held` is the test of the fixed neighbours ([`System::fixed_neighbours_held`]).
fn try_degenerate_solver(s: &Subdiagram, nr: &NewtonLoop, params: &NewtonParameters, held: impl Fn() -> bool) -> bool {
    if !(params.degenerate_attempts > nr.dword_40 && params.degenerate) {
        return false;
    }
    if nr.class != NrClass::Simplex {
        return true;
    }
    if s.minimum || !s.last_chance {
        return false;
    }
    held()
}

/// The bit 21 of the g node flag word +488 (the bit 0x20 of the byte +490) that the tests of the fixed neighbours of a
/// last-chance simplex read.
const FIXED_NEIGHBOUR_BIT_21: u32 = 0x20_0000;

/// The iteration after which `DCM2_subdiagram_nr_simplex::solve_linear_system` (0xad6c50) stops the minimisation:
/// 34.
const SIMPLEX_MINIMISATION_LIMIT: i32 = 34;

/// The largest `|δᵢ|` as the simplex class gives it: `fmax(|δᵢ|, a)` from 0.0 in the index order. O(n).
fn largest_size(delta: &[f64]) -> f64 {
    delta.iter().fold(0.0, |a: f64, d| d.abs().max(a))
}

/// The conversion `cvttsd2si` of a `double` to an `int`: the value with no fraction, or `i32::MIN` (the integer
/// indefinite value) for a NaN or a value out of the range. O(1).
#[expect(
    clippy::cast_possible_truncation,
    reason = "a value in the range of i32 only loses its fraction"
)]
fn cvttsd2si(x: f64) -> i32 {
    if x.is_nan() || !(-2_147_483_648.0..2_147_483_648.0).contains(&x) {
        i32::MIN
    } else {
        x as i32
    }
}

/// The interface of `DCM2_subdiagram_nr_simplex` at +40 for `line_search_minimum::doit` (0xb67970): the thunks of
/// `lsm_initial_bound` (0xad4990), `lsm_tolerance` (0xad0ee0), and `lsm_function_value` (0xad48c0).
struct MinimumLineSearch<'a, F: Application> {
    /// The system
    system: &'a mut System<F>,
    /// The subdiagram
    s: &'a mut Subdiagram,
    /// The Newton loop of the class
    nr: &'a mut NewtonLoop,
}

impl<F: Application> MinimumLineSearch<'_, F> {
    /// `DCM2_subdiagram_nr_simplex::lsm_residual()` (0xad0af0): the weight (+160) times the drag residual (+168),
    /// plus the residual (+8 of the state). O(1).
    fn lsm_residual(&self) -> f64 {
        self.nr.simplex.line_search[1] * self.nr.simplex.drag_residual + self.nr.residual
    }
}

impl<F: Application> d3u::search::LineSearchProblem for MinimumLineSearch<'_, F> {
    /// `lsm_initial_bound(&x0, &f0, &x1, &f1)` (0xad4680): `move_to(0.0)`, x0 = 0.0 and x1 = 1.0, f0 is
    /// [`Self::lsm_residual`]. Then `modify_geometries` of δ with no step data, the position (+56) becomes 1.0,
    /// `update_residual`, and f1 is [`Self::lsm_residual`]. The result is `true`.
    fn initial_bound(&mut self) -> Option<[f64; 4]> {
        self.system.move_to(self.s, self.nr, 0.0);
        let f0 = self.lsm_residual();
        let delta = self.nr.delta.clone();
        self.system.modify_geometries(self.s, &delta);
        self.nr.last_step_norm = 1.0;
        self.system.update_residual(self.s, self.nr);
        Some([0.0, f0, 1.0, self.lsm_residual()])
    }

    /// `lsm_tolerance()` (0xad0ba0): `fmax(ε₁₀, L / ‖δ‖)·10.0`, with ε₁₀ (+104) and L (+88) of the manager globals.
    fn tolerance(&mut self) -> f64 {
        let res = &self.system.globals.resolutions;
        let sum = self.nr.delta.iter().fold(0.0, |sum, d| sum + d * d);
        res.relative.max(res.linear / d3u::maths::sqrt(sum)) * 10.0
    }

    /// `lsm_function_value(x)` (0xad47f0): `move_to(x)`, `update_residual`, and [`Self::lsm_residual`].
    fn function_value(&mut self, x: f64) -> f64 {
        self.system.move_to(self.s, self.nr, x);
        self.system.update_residual(self.s, self.nr);
        self.lsm_residual()
    }
}

/// `DCM2_subdiagram_nr_state::start_next_step()` (0xad1710): if the byte +32 is clear, the counter increments, and the
/// result is `true` if the limit is more than the counter.
fn start_next_step(nr: &mut NewtonLoop) -> bool {
    if nr.stopped {
        return false;
    }
    nr.data.state.iteration += 1;
    nr.data.state.limit > nr.data.state.iteration
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::numeric::params::SubResolvabilityParameters;
    use crate::numeric::subdiagram::tests::free_angle_lines;

    /// The subdiagram of the line 2 after `resolvable`.
    fn resolved() -> (System<crate::system::test_app::TestApp>, Subdiagram) {
        let (mut s, [_, l2, ..], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        let mut params = SubResolvabilityParameters::global(true, false, false);
        assert_eq!(s.subdiagram_resolvable(&mut sub, &mut params, true, None), 1);
        (s, sub)
    }

    #[test]
    fn the_accuracies_are_ten_epsilon_times_the_size() {
        let (s, mut sub) = resolved();
        sub.a_lin = 0.0;
        sub.a_ang = 0.0;
        s.subdiagram_initialise_accuracies(&mut sub);
        let size_origin = sub.size.expect("a size").size_origin;
        let expected = s.globals.resolutions.relative * size_origin;
        assert_eq!(sub.a_lin.to_bits(), expected.to_bits());
        assert_eq!(sub.a_ang.to_bits(), expected.to_bits());
    }

    #[test]
    fn a_large_size_gives_the_resolutions() {
        let (s, mut sub) = resolved();
        let r = s.globals.resolutions;
        let mut size = sub.size.expect("a size");
        size.size_origin = 1.0e20;
        sub.size = Some(size);
        s.subdiagram_initialise_accuracies(&mut sub);
        assert_eq!(sub.a_lin.to_bits(), r.linear.to_bits());
        assert_eq!(sub.a_ang.to_bits(), (sub.scales.scales[0] * r.angular).to_bits());
        // A very small angle scale: a_ang is 10ε, and the angle scale becomes 1.0.
        sub.scales.scales[0] = 1.0e-30;
        s.subdiagram_initialise_accuracies(&mut sub);
        assert_eq!(sub.a_ang.to_bits(), r.relative.to_bits());
        assert_eq!(sub.scales.scales[0].to_bits(), 1.0_f64.to_bits());
    }

    /// The parameters of the pass 4 with the out flag 0.
    const PASS_4: NewtonParameters = NewtonParameters {
        process_flag: false,
        translations: false,
        normal: true,
        degenerate_attempts: 7,
        degenerate: true,
    };

    #[test]
    fn solve_numerically_converges_with_the_tight_tolerances() {
        let (mut s, mut sub) = resolved();
        let main = s.main;
        assert_eq!(
            s.process_for_compute(main, &mut sub, false, false, false),
            (true, false)
        );
        assert_eq!((sub.n, sub.m, sub.m_156, sub.m_160, sub.side), (4, 4, 4, 0, 4));
        let result = s.solve_numerically(&mut sub, &PASS_4);
        assert_eq!((result.status, result.limit), (SOLVED_TIGHT, 40));
        assert!(result.iterations < 40);
        let mut r = vec![0.0; 4];
        let sum = s.residuals(&sub, &mut r);
        assert!(s.check_convergence(&sub, &r, false));
        assert_eq!(result.residual.to_bits(), sum.to_bits());
        assert!(!sub.flag_371);
    }

    #[test]
    fn the_steps_of_the_loop() {
        let (mut s, mut sub) = resolved();
        let main = s.main;
        let _ = s.process_for_compute(main, &mut sub, false, false, false);
        let mut nr = s.newton_build(&mut sub);
        assert_eq!((nr.j.rows(), nr.r.len(), nr.delta.len(), nr.limits.len()), (4, 4, 4, 4));
        s.initialise_settings(&mut sub, &mut nr, &PASS_4);
        assert_eq!(nr.residual.to_bits(), nr.last_residual.to_bits());
        assert!(!s.update_equations(&mut sub, &mut nr, &PASS_4));
        nr.data.state.degenerate = true;
        s.pre_step(&sub, &mut nr);
        assert!(!nr.data.state.degenerate);
        assert!(nr.limits.iter().all(|&l| l > 0.0));
        assert!(s.solve_linear_system(&mut sub, &mut nr));
        // `start_next_step` stops at the limit, and the byte +32 stops it at once.
        nr.data.state.iteration = 38;
        assert!(start_next_step(&mut nr));
        assert!(!start_next_step(&mut nr));
        nr.stopped = true;
        assert!(!start_next_step(&mut nr));
        assert_eq!(nr.data.state.iteration, 40);
        assert_eq!(fmin(f64::NAN, 1.0), 1.0);
        assert_eq!(minsd(f64::NAN, 1.0), 1.0);
        assert!(minsd(1.0, f64::NAN).is_nan());
    }

    #[test]
    fn more_rows_than_unknowns_skip_the_loop() {
        let (mut s, mut sub) = resolved();
        let main = s.main;
        let _ = s.process_for_compute(main, &mut sub, false, false, false);
        let mut nr = s.newton_build(&mut sub);
        // m = n: no skip.
        assert!(!skip_numerical_solve(&sub, &mut nr, &PASS_4));
        sub.n = 3;
        nr.status = 7;
        assert!(skip_numerical_solve(&sub, &mut nr, &PASS_4));
        assert_eq!((nr.status, nr.data.state.limit), (0, 0));
        // The out flag writes only the limit.
        nr.status = 7;
        nr.data.state.limit = 40;
        let out = NewtonParameters {
            process_flag: true,
            ..PASS_4
        };
        assert!(skip_numerical_solve(&sub, &mut nr, &out));
        assert_eq!((nr.status, nr.data.state.limit), (7, 0));
        // m different from +156: `skip_if_active_inequalities` gives 0.
        sub.m_156 = sub.m + 1;
        assert!(!skip_numerical_solve(&sub, &mut nr, &PASS_4));
        sub.m = 0;
        assert!(skip_numerical_solve(&sub, &mut nr, &PASS_4));
        assert_eq!((nr.status, nr.data.state.limit), (SOLVED_TIGHT, -1));
    }

    #[test]
    fn the_degenerate_solver_has_seven_attempts() {
        let (s, mut sub) = resolved();
        let mut nr = s.newton_build(&mut sub);
        let held = || true;
        assert!(try_degenerate_solver(&sub, &nr, &PASS_4, held));
        nr.dword_40 = 7;
        assert!(!try_degenerate_solver(&sub, &nr, &PASS_4, held));
        nr.dword_40 = 6;
        let no = NewtonParameters {
            degenerate: false,
            ..PASS_4
        };
        assert!(!try_degenerate_solver(&sub, &nr, &no, held));
        // The simplex class tries the degenerate solver only in a last chance with held neighbours.
        nr.class = NrClass::Simplex;
        assert!(!try_degenerate_solver(&sub, &nr, &PASS_4, held));
        sub.last_chance = true;
        assert!(try_degenerate_solver(&sub, &nr, &PASS_4, held));
        assert!(!try_degenerate_solver(&sub, &nr, &PASS_4, || false));
        assert!(s.fixed_neighbours_held(&sub));
        sub.last_chance = false;
        assert!(!s.at_g1_discontinuity(&sub));
        assert!(!contains_offset_loop_constraints(&sub));
    }

    #[test]
    fn a_failed_solve_with_a_solution_gives_the_status_2() {
        let (mut s, mut sub) = resolved();
        let main = s.main;
        let _ = s.process_for_compute(main, &mut sub, false, false, false);
        let result = s.solve_numerically(&mut sub, &PASS_4);
        assert_eq!(result.status, SOLVED_TIGHT);
        // At the solution, the strict convergence test of `process_failure` passes.
        let mut nr = s.newton_build(&mut sub);
        s.initialise_settings(&mut sub, &mut nr, &PASS_4);
        assert!(s.process_failure(&mut sub, &mut nr, &PASS_4));
        assert_eq!((nr.status, nr.stopped), (SOLVED_LOOSE, true));
        assert_eq!((nr.dword_40, nr.jiggles), (0, 0));
    }

    #[test]
    fn a_large_step_gets_a_uniform_scale() {
        let limits = [1.0, 2.0, 3.0];
        let mut delta = [4.0, -1.0, 0.5];
        scale_to_limits(&mut delta, &limits);
        assert_eq!(delta, [1.0, -0.25, 0.125]);
        // A step in the limits keeps its values: the factor 1.1 is not less than 1.
        let mut delta = [1.0, -2.0, 0.0];
        scale_to_limits(&mut delta, &limits);
        assert_eq!(delta, [1.0, -2.0, 0.0]);
        // A NaN component does not change the factor (`jbe` is taken for an unordered compare).
        let mut delta = [f64::NAN, 4.0, 0.0];
        scale_to_limits(&mut delta, &limits);
        assert_eq!(delta[1], 2.0);
    }

    #[test]
    fn the_largest_dimension_value_of_the_rows() {
        let (mut s, mut sub) = resolved();
        let main = s.main;
        let _ = s.process_for_compute(main, &mut sub, false, false, false);
        let largest = sub
            .v
            .iter()
            .map(|v| s.d_nodes[v.d_node("the test")].data.value().abs())
            .fold(0.0, f64::max);
        assert_eq!(s.largest_dimension_value(&sub).to_bits(), largest.to_bits());
        assert_eq!(sub.size_256.to_bits(), largest.to_bits());
    }

    #[test]
    fn the_steps_of_the_line_search_count_from_the_largest_value() {
        assert_eq!(largest_size(&[0.5, -2.0, f64::NAN, 1.0]), 2.0);
        assert_eq!(largest_size(&[]), 0.0);
        assert_eq!(cvttsd2si(7.9), 7);
        assert_eq!(cvttsd2si(-7.9), -7);
        assert_eq!(cvttsd2si(f64::NAN), i32::MIN);
        assert_eq!(cvttsd2si(3.0e9), i32::MIN);
        // A step of 1.0 with L = 1e-8: log2(1e8) + 1 gives 27 steps.
        assert_eq!(
            cvttsd2si(d3u::maths::log(1.0 / 1e-8) / core::f64::consts::LN_2 + 1.0),
            27
        );
    }

    #[test]
    fn the_internal_data_has_the_limits_40() {
        let (s, mut sub) = resolved();
        let data = s.initialise_internal_data(&mut sub);
        assert_eq!((data.state.iteration, data.state.limit, data.state.trials), (0, 40, 40));
        assert!(data.initialised && data.state.byte_46 && !data.state.degenerate);
        assert_eq!((data.side, data.n), (4, 4));
    }
}
