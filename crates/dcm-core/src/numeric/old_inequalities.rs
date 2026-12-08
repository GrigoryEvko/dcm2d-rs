//! The Newton class `DCM2_subdiagram_nr_old_inequalities` (vtable 0xe1d898, 0x28 bytes) and the subdiagram
//! functions that it calls (task C.1le): `solve_overconstrained` (0x7644d0), `check_overdefined_inequalities`
//! (0x767ef0), and `check_inequality_loop` (0x768230).
//!
//! `DCM2_subdiagram_nr::build` (0xad74a0) selects the class for a subdiagram whose inequality list +328 has a
//! `DCM2_inequality_row` (the type 6) at its head and the byte +372 clear. The class replaces these slots of
//! `DCM2_subdiagram_nr` (read in the vtable of the loaded library):
//!
//! | Slot | Function |
//! |---|---|
//! | 0 | `initialise_internal_data` (0xad7d80): the base, then the iteration limit 80 |
//! | 16 | `skip_if_active_inequalities(normal)` (0xad7ca0) |
//! | 24 | `pre_step_different_active_inequalities(normal)` (0xad7b70) |
//! | 56 | `process_failures_in_inequalities(normal)` (0xad2280) |
//! | 112 | `set_up_initial_rows` (0xad7da0): `update_inequalities(v, true)`, then the base |

use dcm_frustum::app::Application;
use dcm_matrix::{Matrix, maths_frustum_solve_general_linear, matrix_rank_with_dependence};

use super::ie_tracker::{LOOPING, TOO_MANY_ROWS};
use super::newton::{NewtonLoop, SOLVED_LOOSE, scale_to_limits};
use super::rank::{RowDependence, zero_matrix_values};
use super::row_lists::RecordRow;
use super::solve::RowAt;
use super::subdiagram::Subdiagram;
use crate::model::arena::Id;
use crate::system::System;
use crate::system::e_node::{ENode, EType};
use crate::system::nodes::VNode;

/// The iteration limit (+28 of the state) of `DCM2_subdiagram_nr_old_inequalities::initialise_internal_data`
/// (0xad7d80): 80.
pub const OLD_INEQUALITIES_LIMIT: i32 = 80;

/// The count of the steps of `solve_overconstrained` (0x7644d0): 20.
const OVERCONSTRAINED_STEPS: i32 = 20;

/// The count of the trials of one step of `solve_overconstrained` (0x7644d0): 10.
const OVERCONSTRAINED_TRIALS: i32 = 10;

/// The factor of the jiggle of `process_failures_in_inequalities` (0xad2280): 10.0.
const INEQUALITY_JIGGLE: f64 = 10.0;

/// The result 1 of `solve_overconstrained` (0x7644d0): more rows than unknowns, or 20 steps.
pub const OVERCONSTRAINED: u32 = 1;

/// The result 3 of `solve_overconstrained` (0x7644d0): no row moved between the lists.
pub const OVERCONSTRAINED_SOLVED: u32 = 3;

/// The status 3 (over-defined) of `set_overdefined` (slot 408).
const OVER_DEFINED: i32 = 3;

impl<F: Application> System<F> {
    /// `DCM2_subdiagram_nr_old_inequalities::skip_if_active_inequalities(normal)` (slot 16, 0xad7ca0). The result is
    /// `true`. O(steps · (n³ + m·k)).
    ///
    /// A new matrix (s × s) and the arrays of the loop go to [`Self::solve_overconstrained`]:
    ///
    /// - The result 1: with `normal`, the status 1, the byte +178 of the subdiagram, then
    ///   `check_overdefined_inequalities(true)` and the limit −1. Without `normal`, only the status 0.
    /// - The results 2 and 3: `update_residual` (slot 32).
    /// - The result 0: the status 0 and the limit −1.
    ///
    /// # Panics
    ///
    /// For the panics of the steps.
    pub fn old_skip_if_active_inequalities(&mut self, s: &mut Subdiagram, nr: &mut NewtonLoop, normal: bool) -> bool {
        let side = usize::try_from(s.side).expect("the side is not negative");
        let mut j = Matrix::zeros(side, side);
        let result = self.solve_overconstrained(s, &mut j, nr);
        match result {
            OVERCONSTRAINED => {
                if normal {
                    nr.status = 1;
                    s.modified = true;
                    let _ = self.check_overdefined_inequalities(s, true);
                    nr.data.state.limit = -1;
                } else {
                    nr.status = 0;
                }
            }
            2 | OVERCONSTRAINED_SOLVED => nr.residual = self.residuals(s, &mut nr.r),
            _ => {
                nr.status = 0;
                nr.data.state.limit = -1;
            }
        }
        true
    }

    /// `DCM2_subdiagram_nr_old_inequalities::pre_step_different_active_inequalities(normal)` (slot 24, 0xad7b70): the
    /// last step of `update_equations` (0xad1880). The result `true` skips the convergence test and the step. O(i·(t
    /// + m)) and the cost of the tests.
    ///
    /// `update_inequalities(r, false)` gives:
    ///
    /// - 2: the status 1 and the byte +178 of the subdiagram. With `normal`, `check_overdefined_inequalities(true)`,
    ///   else the status 0. Then the byte +32 and `true`.
    /// - 3: `update_residual` and `update_last_residual`. The strict convergence test gives the status 2. Else, with
    ///   m kept, `check_inequality_loop(normal)` that gives `false` puts the old m back, and the result is `true`
    ///   with no byte +32. A loop gives the status `normal`. The status 2 and the loop set the byte +32 and give
    ///   `true`.
    /// - 1: `update_residual` and `update_last_residual`, and `false`.
    /// - 0: `false`.
    pub fn old_pre_step_different_active_inequalities(
        &mut self,
        s: &mut Subdiagram,
        nr: &mut NewtonLoop,
        normal: bool,
    ) -> bool {
        match self.update_inequalities(s, &nr.r, false) {
            TOO_MANY_ROWS => {
                nr.status = 1;
                s.modified = true;
                if normal {
                    let _ = self.check_overdefined_inequalities(s, true);
                } else {
                    nr.status = 0;
                }
                nr.stopped = true;
                true
            }
            LOOPING => {
                nr.residual = self.residuals(s, &mut nr.r);
                nr.last_residual = nr.residual;
                if self.check_convergence(s, &nr.r, true) {
                    nr.status = SOLVED_LOOSE;
                } else {
                    let m = s.m;
                    if !self.check_inequality_loop(s, normal) {
                        s.m = m;
                        return true;
                    }
                    nr.status = i32::from(normal);
                }
                nr.stopped = true;
                true
            }
            1 => {
                nr.residual = self.residuals(s, &mut nr.r);
                nr.last_residual = nr.residual;
                false
            }
            _ => false,
        }
    }

    /// `DCM2_subdiagram_nr_old_inequalities::process_failures_in_inequalities(normal)` (slot 56, 0xad2280), the first
    /// step of `process_failure` (0xad2a20). The result `true` ends `process_failure`. O(n + m·k).
    ///
    /// With n < m or a jiggle count (+36) that is not 0: `check_overdefined_inequalities(normal)`, and its result
    /// `true` gives the status 1, the byte +178 of the subdiagram, and the byte +32. Else `jiggle_and_restart(10.0,
    /// true)`, the jiggle count adds 1, the last residual (+16) gets `residuals`, and the result is `true`.
    pub fn old_process_failures_in_inequalities(
        &mut self,
        s: &mut Subdiagram,
        nr: &mut NewtonLoop,
        normal: bool,
    ) -> bool {
        if s.n < s.m || nr.jiggles != 0 {
            let overdefined = self.check_overdefined_inequalities(s, normal);
            if overdefined {
                nr.status = 1;
                s.modified = true;
                nr.stopped = true;
            }
            return overdefined;
        }
        let _ = self.jiggle_and_restart(s, INEQUALITY_JIGGLE, true);
        nr.jiggles += 1;
        nr.last_residual = self.residuals(s, &mut nr.r);
        true
    }

    /// Slot 55 (`omit_from_solve_overconstrained`) of the row `at` of the list +304: 0 keeps the row, 1 omits it, and
    /// 2 omits it and moves it to the list +320 at the end of [`Self::solve_overconstrained`]. O(t) in the terms.
    ///
    /// - `DCM2_dimension_row` (0x6d3130): 0 for a d node that is not a dimension (`a_dimension`, 0xb86360) or an
    ///   internal equal dimension. A variable (+128) that is a simple inequality variable gives 2. Else 1 if the d node
    ///   does not depend on an inequality (the bit 0 of +228), else 0.
    /// - `DCM2_radius_row` (0x6d26f0): 1, but an r node that depends on an inequality and has a variable gives 2 for
    ///   a simple inequality variable.
    /// - `DCM2_equation_row` (0x6cfbf0): 0 for a scale invariant equation (slot 108, [`Self::e_scale_invariant`]),
    ///   else 1. `DCM2_nl_equation_row` (0x6cfc10): 1.
    /// - `DCM2_pp_on_l_row` (0x6d31a0): as a dimension row with no test of the type, but the rigidity bit (+232 bit
    ///   0) of the d node also gives 0.
    /// - `DCM2_matrix_row` (0x6cf9d0): 0 for the singular tangent rows, the star rows, and the scale rows.
    /// - The parametric, midstar, equal derivative, and parameter rows use the function of `DCM2_dimension_row`.
    #[must_use]
    pub fn omit_from_solve_overconstrained(&self, s: &Subdiagram, at: RowAt) -> i32 {
        let row = match at {
            RowAt::Equation(index) => {
                let e = s.equations[index];
                if self.e_nodes[e].equation.kind == EType::NON_LINEAR {
                    return 1;
                }
                return i32::from(!self.e_scale_invariant(e));
            }
            RowAt::Matrix(i) => &s.rows[i],
        };
        // `DCM2_pgm_loop_dimension_row::omit_from_solve_overconstrained` (0x6d6080): the d node (+72) is null, which
        // gives 1.
        if row.loop_row.is_some() {
            return 1;
        }
        let simple = |v: Option<Id<crate::system::nodes::GNode>>| v.is_some_and(|v| self.simple_inequality_variable(v));
        if row.pp_on_l.is_some() {
            // `DCM2_pp_on_l_row::omit_from_solve_overconstrained` (0x6d31a0): the d node (+96) needs no type test,
            // but an internal equal dimension or the rigidity bit (+232 bit 0) gives 0.
            let d = row.d_node("DCM2_pp_on_l_row::omit_from_solve_overconstrained (0x6d31a0)");
            if self.an_internal_equal_dimension(d) || self.d_nodes[d].rigid {
                return 0;
            }
            let variable = self.variable_of_dimension(d);
            if variable.is_some() && simple(variable) {
                return 2;
            }
            return i32::from(!self.d_nodes[d].depends_on_inequality);
        }
        // `DCM2_matrix_row::omit_from_solve_overconstrained` (0x6cf9d0) gives 0: the slot 55 of the singular tangent
        // rows (`DCM2_singular_tangent_row`, `DCM2_sing_tang_para_row`, `DCM2_singular_parametric_row`), the star rows
        // (`DCM2_pattern_row`, `DCM2_symmetry_row`), and the scale rows (`DCM2_scale_row`, `DCM2_scale_factor_row`,
        // `DCM2_pp_scale_row`). The other row classes of the port (the parametric, the midstar, the equal derivative,
        // and the parameter rows) have the slot 55 of `DCM2_dimension_row` (0x6d3130), which reads the d node at +72.
        // Read from the vtables of the classes (`_ZTV` + 16 + 440).
        if row.singular.is_some() || row.pattern.is_some() || row.scale.is_some() {
            return 0;
        }
        match row.d {
            VNode::D(d) => {
                if !super::cache::a_dimension(self.d_nodes[d].kind) || self.an_internal_equal_dimension(d) {
                    return 0;
                }
                let variable = self.variable_of_dimension(d);
                if variable.is_some() && simple(variable) {
                    return 2;
                }
                i32::from(!self.d_nodes[d].depends_on_inequality)
            }
            VNode::R(r) => {
                let node = &self.r_nodes[r];
                if node.depends_on_inequality && node.variable.is_some() {
                    return 1 + i32::from(simple(node.variable));
                }
                1
            }
        }
    }

    /// The renumber of the rows of the list +304 from its head in `solve_overconstrained` (0x7644d0, decompiled lines
    /// 123 thru 142): a row with `omit_from_solve_overconstrained` more than 0 gets `omit_row(-1)`, and each other row
    /// gets `set_row_numbers_from(m)`, and m adds its count of rows. +156 gets m. O(m).
    fn renumber_for_overconstrained(&self, s: &mut Subdiagram) {
        s.m = 0;
        for at in s.rows_from_head() {
            let omit = self.omit_from_solve_overconstrained(s, at);
            let m = s.m;
            let numbers = s.row_numbers_mut(at);
            if omit > 0 {
                numbers.fill(-1);
                continue;
            }
            for (number, i) in numbers.iter_mut().zip(0..) {
                *number = m + i;
            }
            s.m += i32::try_from(numbers.len()).expect("a row has few numbers");
        }
        s.m_156 = s.m;
    }

    /// `DCM2_subdiagram::solve_overconstrained(J, r, limits, δ)` (0x7644d0): the solve of the rows that depend on the
    /// inequalities, with the active inequality rows. The arrays r (+368), the limits (+224), and δ (+512) are those
    /// of `nr`. The result is 0 (a failure), 1 ([`OVERCONSTRAINED`]), 2, or 3 ([`OVERCONSTRAINED_SOLVED`]). O(20 ·
    /// 10 · (n³ + m·k)).
    ///
    /// 1. The renumber of the rows of the list +304 ([`Self::omit_from_solve_overconstrained`]). +156 gets m.
    /// 2. `update_inequalities(r, false)` with the result 2 gives the result 1 at once.
    /// 3. Slot 488 of each row (empty), the residual v91 = `residuals`, and the step count 0.
    /// 4. Each step: slot 496 of each row (empty), and the OR of slot 544 (`new_parameter_equation`, 0 for each row
    ///    class of the port) gives new residuals. Then `update_inequalities(r, false)`: 2 and 3 give the result 0. 1
    ///    with m equal to +156 gives the result 3, and 1 with a different m gives new residuals v91. Then the solve:
    ///    `derivatives` into J, J_mn and the first m residuals to `solve_general_linear` (0x55b6a0) into δ. With +372
    ///    and +160 not 0, the solve is `DCM2_simplex_solve` (0xad4b10). A failed solve gives the result 0.
    /// 5. The uniform scale of δ to the limits ([`scale_to_limits`]). A step that `check_step` rejects goes to
    ///    `post_iteration_check(δ, false, false)`, which can give new residuals. Else up to 10 trials: the step
    ///    (`modify_geometries`), the residual v89, and v89 ≤ v91 (`comisd` with `jbe`) accepts the trial: then
    ///    `post_iteration_check(δ, false, true)`, and new residuals if it asks for them, else v91 = v89. A rejected
    ///    trial multiplies δ by −0.5 (the first) or 0.5. The tenth rejected trial gives the result 0.
    /// 6. The 20th step gives the result 1. Else the next step.
    /// 7. LABEL_22: each row of the list +304 from its head with `omit_from_solve_overconstrained` 2 goes to the head
    ///    of the list +320 with `omit_row(-1)`. Each other row gets `set_row_numbers_from(m)`. +156 gets m. Then
    ///    `update_inequalities(r, true)`, and the result 3 if m equals +156.
    ///
    /// # Panics
    ///
    /// For the simplex solve (+372 and +160), and for the panics of the steps.
    pub fn solve_overconstrained(&mut self, s: &mut Subdiagram, j: &mut Matrix, nr: &mut NewtonLoop) -> u32 {
        self.renumber_for_overconstrained(s);
        if self.update_inequalities(s, &nr.r, false) == TOO_MANY_ROWS {
            return OVERCONSTRAINED;
        }
        let mut steps = 0;
        let mut residual = self.residuals(s, &mut nr.r);
        let result = 'steps: loop {
            match self.update_inequalities(s, &nr.r, false) {
                TOO_MANY_ROWS | LOOPING => break 'steps 0,
                1 if s.m == s.m_156 => break 'steps OVERCONSTRAINED_SOLVED,
                1 => residual = self.residuals(s, &mut nr.r),
                _ => {}
            }
            if !self.overconstrained_solve(s, j, nr) {
                break 'steps 0;
            }
            scale_to_limits(&mut nr.delta, &nr.limits);
            if !self.check_step(s, &mut nr.delta, false) {
                if self.post_iteration_check(s, &nr.delta, false, false) {
                    residual = self.residuals(s, &mut nr.r);
                }
            } else {
                let mut trial = 0;
                loop {
                    self.modify_geometries(s, &nr.delta);
                    let new = self.residuals(s, &mut nr.r);
                    if crate::branch::jbe(new, residual) {
                        if self.post_iteration_check(s, &nr.delta, false, true) {
                            residual = self.residuals(s, &mut nr.r);
                        } else {
                            residual = new;
                        }
                        break;
                    }
                    trial += 1;
                    let factor = if trial == 1 { -0.5 } else { 0.5 };
                    for d in &mut nr.delta {
                        *d *= factor;
                    }
                    if trial == OVERCONSTRAINED_TRIALS {
                        break 'steps 0;
                    }
                }
            }
            steps += 1;
            if steps == OVERCONSTRAINED_STEPS {
                break 'steps OVERCONSTRAINED;
            }
        };
        self.end_solve_overconstrained(s, &nr.r);
        if s.m_156 == s.m {
            return OVERCONSTRAINED_SOLVED;
        }
        result
    }

    /// The solve of step 4 of [`Self::solve_overconstrained`]: `derivatives` into J (the limits of `nr`), J_mn
    /// (`copy_submatrix`) and the first m residuals, and `solve_general_linear` (0x55b6a0) into δ. O(n³).
    ///
    /// # Panics
    ///
    /// For the simplex solve (+372 with +160 not 0).
    fn overconstrained_solve(&mut self, s: &Subdiagram, j: &mut Matrix, nr: &mut NewtonLoop) -> bool {
        self.subdiagram_derivatives(s, j, &mut nr.limits);
        let (m, n) = (
            usize::try_from(s.m).expect("m is not negative"),
            usize::try_from(s.n).expect("n is not negative"),
        );
        let mut jmn = Matrix::zeros(m, n);
        for row in 0..m {
            for column in 0..n {
                *jmn.get_mut(row, column).expect("in J_mn") = j.get(row, column).expect("in J");
            }
        }
        assert!(
            !(s.linear_inequalities && s.m_160 != 0),
            "DCM2_simplex_solve (0xad4b10) of solve_overconstrained (0x7644d0) comes with the simplex (task C.1le, \
             step 4)"
        );
        self.solve_general_linear_line(jmn.rows(), jmn.cols());
        let outcome = maths_frustum_solve_general_linear(&jmn, &nr.r[..m], &mut nr.delta, None, None);
        self.note_maths_frustum(s, outcome.used_lapack);
        outcome.solved
    }

    /// LABEL_22 of [`Self::solve_overconstrained`]: the rows with `omit_from_solve_overconstrained` 2 go to the head
    /// of the list +320 with `omit_row(-1)`, the other rows of the list +304 get new numbers from 0, +156 gets m, and
    /// `update_inequalities(r, true)` runs. O(m²) in the moves.
    fn end_solve_overconstrained(&mut self, s: &mut Subdiagram, r: &[f64]) {
        s.m = 0;
        let mut moves = Vec::new();
        for at in s.rows_from_head() {
            let omit = self.omit_from_solve_overconstrained(s, at);
            let m = s.m;
            let numbers = s.row_numbers_mut(at);
            if omit == 2 {
                numbers.fill(-1);
                moves.push(match at {
                    RowAt::Matrix(i) => RecordRow::Matrix(s.rows[i].v),
                    RowAt::Equation(e) => RecordRow::Equation(e),
                });
                continue;
            }
            for (number, i) in numbers.iter_mut().zip(0..) {
                *number = m + i;
            }
            s.m += i32::try_from(numbers.len()).expect("a row has few numbers");
        }
        for owner in moves {
            let place = s.find_record_row(owner).expect("the moved row is in the list +304");
            let _ = s.move_to_variable_list(place);
        }
        s.m_156 = s.m;
        let _ = self.update_inequalities(s, r, true);
    }

    /// `DCM2_subdiagram::check_overdefined_inequalities(propagate)` (0x767ef0). The result is `true` if the rank of J is
    /// less than m. O(s³) for the decomposition.
    ///
    /// With m = 0 the result is `false`. Else s (+164) becomes max(n + +160, m), the row dependence +200 gets
    /// `re_init`, and `derivatives` writes a new J (s × s) and a new vector of limits. The linear inequality rows of
    /// a head of the type 59 with the byte +88 get −1.0 in their slack column. Then `DCM2_matrix_rank(J, +200)`: a
    /// rank equal to m gives `false`. Else, with `propagate`, `set_od_statuses_from_row_dependence(true)`, and the
    /// result `true`.
    ///
    /// # Panics
    ///
    /// For a linear inequality row at the head (the simplex), and for the panics of the steps.
    pub fn check_overdefined_inequalities(&mut self, s: &mut Subdiagram, propagate: bool) -> bool {
        if s.m == 0 {
            return false;
        }
        s.side = (s.n + s.m_160).max(s.m);
        let side = usize::try_from(s.side).expect("the side is not negative");
        let mut j = Matrix::zeros(side, side);
        let mut limits = vec![0.0; side];
        self.subdiagram_derivatives(s, &mut j, &mut limits);
        assert!(
            !s.has_linear_inequality_rows(),
            "the slack columns of check_overdefined_inequalities (0x767ef0) come with the simplex (task C.1le, step 4)"
        );
        self.maths_frustum_svd_line(&j);
        let r = &self.globals.resolutions;
        let (rank, dependence) = matrix_rank_with_dependence(&j, false, 0, r.angular, r.relative, None, None);
        let values = dependence.unwrap_or_else(|| zero_matrix_values(side, side));
        s.dependence = RowDependence::of_values(self.globals.resolutions.angular, values);
        if rank.rank == s.m {
            return false;
        }
        if propagate {
            self.set_od_statuses_from_row_dependence(s, true);
        }
        true
    }

    /// `DCM2_subdiagram::check_inequality_loop(propagate)` (0x768230). The result is the result of
    /// `check_overdefined_inequalities(propagate)`. O(i·(t + m)) and the cost of the test.
    ///
    /// With a head of the type 6, each inequality row from the head with the count of rows −1 that loops (slot 736):
    /// its variable row ([`Self::inequality_variable_g_row`]) in the list +320 gets `measure_variable_g`, the number
    /// m + k (k the running count), and goes to the tail of the list +304, and k adds its count of rows. Then the
    /// inequality row gets the count 1 (`set_n_rows`) and the number m + k, and k adds 1. Each looping row then adds the
    /// running count k to m (the original adds k, not the count of the row).
    ///
    /// After [`Self::check_overdefined_inequalities`] with the result `false`, each looping inequality row gets the
    /// byte +96.
    pub fn check_inequality_loop(&mut self, s: &mut Subdiagram, propagate: bool) -> bool {
        let mut count = 0;
        if s.inequality_head().is_some_and(|row| !row.linear) {
            for k in (0..s.inequality_rows.len()).rev() {
                let row = &s.inequality_rows[k];
                if !row.in_inequality_list() || row.num_rows != -1 || !row.looping() {
                    continue;
                }
                if let Some((place, v)) = self.inequality_variable_g_row(s, k)
                    && s.place_in_variable_list(place)
                {
                    self.row_measure_variable_g(s, place, v);
                    s.set_place_first_number(place, count + s.m);
                    count += s.place_n_rows(place);
                    let _ = s.move_to_main_tail(place);
                }
                let m = s.m;
                let row = &mut s.inequality_rows[k];
                row.num_rows = 1;
                row.number = count + m;
                count += row.num_rows;
                s.m += count;
            }
        }
        let overdefined = self.check_overdefined_inequalities(s, propagate);
        if !overdefined && s.inequality_head().is_some_and(|row| !row.linear) {
            for row in &mut s.inequality_rows {
                if row.in_inequality_list() && row.looping() {
                    row.byte_96 = true;
                }
            }
        }
        overdefined
    }

    /// `DCM2_inequality_row::set_overdefined()` (slot 408, 0x6cf880): the e node and the variable of its newest term
    /// get the status 3 (slot 232 with no callback). O(1).
    pub fn inequality_row_set_overdefined(&mut self, e: Id<ENode>) {
        self.set_e_status(e, OVER_DEFINED);
        if let Some(v) = self.inequality_term_variable(e) {
            self.set_node_status(v, OVER_DEFINED);
        }
    }
}
