//! The simplex step of a subdiagram with linear inequalities (task C.1lr): `DCM2_simplex_solve` (0xad4b10), its
//! callbacks `constraints_satisfied` (0xad1090) and `aborting_simplex` (0xad0d70), and the state of
//! `DCM2_subdiagram_nr_simplex` (vtable 0xd99f28, 0xc0 bytes) that the Newton loop of [`super::newton`] uses.
//!
//! `DCM2_subdiagram_nr_simplex::solve_linear_system` (0xad6c50) gives the plain Newton step of
//! `DCM2_subdiagram_nr::solve_linear_system` if the subdiagram has no slack column (+160) and no minimum (+356).
//! Else `DCM2_simplex_solve` writes the linear program of the step: each unknown δⱼ is `x⁺ − x⁻` with two columns
//! that are not negative (the columns 2j and 2j + 1), each linear inequality row in the matrix has a slack column
//! (2n + k), and the rows are `J δ − s = −r`. The objective is the sum of the columns, thus the step with the least
//! L1 norm, with a larger weight for an unknown near a bound of its variable. The two-phase tableau of
//! [`dcm_matrix::Simplex`] solves the program.

use dcm_frustum::app::Application;
use dcm_matrix::{Matrix, Simplex, SimplexCallbacks};

use super::subdiagram::Subdiagram;
use crate::model::view::ApplyState;
use crate::system::System;

/// The weight of `DCM2_simplex_solve` for each column, times the column count (`dbl_B883E0`): 10.0.
const COLUMN_WEIGHT: f64 = 10.0;

/// The fields of `DCM2_subdiagram_nr_simplex` (0xc0 bytes) after the base `DCM2_subdiagram_nr`. The constructor
/// (0xad18f0, inline in `DCM2_subdiagram_nr::build`, 0xad74a0) writes them.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct SimplexNr {
    /// The two doubles +152 and +160: 0.005 each (0xba82d0). The line search of the minimum reads them.
    pub line_search: [f64; 2],
    /// The value of the minimum row (+168): `update_residual` writes it with a minimum
    pub drag_residual: f64,
    /// The last value of the minimum row (+176)
    pub last_drag_residual: f64,
    /// The byte +184: `pre_step_different_active_inequalities` sets it if a row came into the matrix
    pub changed: bool,
    /// The byte +185: 1 after the constructor. `take_step_that_improves_solution` of a minimum toggles it, and
    /// `DCM2_simplex_solve` gets it as its last argument.
    pub toggle: bool,
    /// The byte +186: the minimisation is active. The constructor copies the byte +356 of the subdiagram.
    pub minimisation: bool,
    /// The byte +187: the result of the last convergence test (slot 120)
    pub converged: bool,
}

impl SimplexNr {
    /// The constructor `DCM2_subdiagram_nr_simplex(subdiagram)` (0xad18f0) for a subdiagram with the minimum byte
    /// +356 `minimum`. It also writes 1 into the byte +9 of the object +16 of the subdiagram, and the destructor
    /// (0xad7940) writes 0. O(1).
    #[must_use]
    pub const fn new(minimum: bool) -> Self {
        Self {
            line_search: [0.005, 0.005],
            drag_residual: 0.0,
            last_drag_residual: 0.0,
            changed: false,
            toggle: true,
            minimisation: minimum,
            converged: false,
        }
    }
}

/// The callbacks of the simplex in `DCM2_simplex_solve`: the data `{columns, minimisation, subdiagram}` (+712).
struct Callbacks<'a, F: Application> {
    /// The system
    system: &'a mut System<F>,
    /// The subdiagram (+8 of the data)
    s: &'a Subdiagram,
    /// The byte +4 of the data: the minimisation flag of `DCM2_simplex_solve`
    minimisation: bool,
}

impl<F: Application> SimplexCallbacks for Callbacks<'_, F> {
    /// `constraints_satisfied(data, flag, r)` (0xad1090). The flag has no effect. O(m·k).
    ///
    /// The first m (+152) values of `r` are the residuals of the rows. With the minimisation flag, the sum of the
    /// squares of the values of the minimum row after them must be less than a_lin² (else `false`). Each row of the
    /// list +304 with an active row number must be solved with (a_lin, a_ang) and pass slot 480
    /// (`check_parameters(false)`), and each inequality row in the matrix (the byte +88) must be solved
    /// (slot 10 of the interface).
    fn constraints_satisfied(&mut self, _flag: bool, r: &[f64]) -> bool {
        let s = self.s;
        let m = usize::try_from(s.m).expect("m is not negative");
        let values = &r[..m.min(r.len())];
        if self.minimisation {
            // The k rows of the minimum row (its count +64) follow the m rows. `comisd` with `jb`: a sum that is not
            // less than a_lin² fails, and a NaN goes on.
            let k = s.min_rows.last().map_or(0, |row| row.numbers.len());
            let sum = r[m..m + k].iter().fold(0.0, |sum, v| sum + v * v);
            if sum >= s.a_lin * s.a_lin {
                return false;
            }
        }
        if !self.system.main_rows_solved(s, values, s.a_lin, s.a_ang) {
            return false;
        }
        s.inequality_rows
            .iter()
            .rev()
            .filter(|row| row.included && row.in_inequality_list())
            .all(|row| self.system.inequality_row_solved(row, values, s.a_lin))
    }

    /// `aborting_simplex(data)` (0xad0d70): option 10040 and `DCM2_user_abort(f, globals, 0)`.
    fn aborting(&mut self) -> bool {
        self.system.user_abort(false)
    }
}

/// The weights of the two columns of an unknown with a bound in `DCM2_simplex_solve` (the code from 0xad5138 to
/// 0xad533f). The result is (the weight of x⁺, the weight of x⁻). O(1).
///
/// With the apply states 2, 5, 6, 7 to 9, 12, and 13 (`CSWTCH_184`, then `state − 7 <= 2`), and |value − bound| more
/// than t (`comisd` with `jbe`): w = t / |bound − value| + c · 10.0, with c the column count. The column that moves
/// the value to the bound gets w: x⁺ if `bound > value`, else x⁻. With the minimisation flag and t > |value −
/// bound| (any state), the two columns get c · 10.0. Else the two weights are 0.0.
#[must_use]
pub fn bound_weights(
    state: ApplyState,
    value: f64,
    bound: f64,
    t: f64,
    columns: i32,
    minimisation: bool,
) -> (f64, f64) {
    let near_state = state.slot() == 2 || (7..=9).contains(&state.0);
    let base = f64::from(columns) * COLUMN_WEIGHT;
    if near_state && !crate::branch::jbe((value - bound).abs(), t) {
        let w = t / (bound - value).abs() + base;
        return if bound > value { (w, 0.0) } else { (0.0, w) };
    }
    if minimisation && t > (value - bound).abs() {
        return (base, base);
    }
    (0.0, 0.0)
}

impl<F: Application> System<F> {
    /// `nearest_bound(&bound, v, false)` (0xad15a0) of the variable g node `v`: the bound of its value that is
    /// nearest, or `None` with no bound. O(t) in the cf nodes.
    ///
    /// With only a maximum or only a minimum, that bound. With the two, the minimum if the value is less than
    /// `(max + min)·0.5` (`cmpltsd` and `blendvpd`), else the maximum. The argument `false` of each caller skips the
    /// tests that give no bound for a value inside the range.
    #[must_use]
    pub fn nearest_bound(&self, v: crate::model::arena::Id<crate::system::nodes::GNode>) -> Option<f64> {
        let value = self.variable_g_value_in(v, self.globals.apply_state);
        let bounds = self.variable_bounds_data(v);
        match (bounds.minimum, bounds.maximum) {
            (None, None) => None,
            (None, Some(maximum)) => Some(maximum),
            (Some(minimum), None) => Some(minimum),
            (Some(minimum), Some(maximum)) => Some(if value < (maximum + minimum) * 0.5 {
                minimum
            } else {
                maximum
            }),
        }
    }

    /// `DCM2_simplex_solve(J, r, m, n, inequalities, min_row, &slack, subdiagram, &step, minimisation, toggle)`
    /// (0xad4b10). The result is `true` if the simplex gives the result 0 or 1, and then `delta` gets the step.
    /// O(iterations · (m + n)²).
    ///
    /// 1. The program: the columns 2j and 2j + 1 hold the column j of J and its negative, for the first m rows. The
    ///    right-hand side is −r. A head of the type 6 puts 1.0 at (row, n + dword +92) for each inequality row with a
    ///    count of rows (+64) of 0 or more and a row number of 0 or more. A head of the type 59 puts −1.0 there for
    ///    each linear inequality row in the matrix (+88).
    /// 2. The objective of phase 2 is 0.0, and the objective of phase 3 is 1.0 for each column, with the weights of
    ///    [`bound_weights`] for the columns of the component 0 of each member that is a variable g node with a
    ///    record and a column, and 0.0 for the slack columns.
    /// 3. `simplex(A, b, lower, cost, data, constraints_satisfied, out, aborting_simplex, −1, true)` and `solve`.
    ///    The step is `out[2j] − out[2j + 1]`.
    ///
    /// With the minimisation flag, the minimum row (`min_row`, the head of the list +336) adds its k rows (its count
    /// +64) after the m rows, and two columns for each of them after the 2n + slack columns: the row m + i holds the
    /// derivatives D(i, j) of the minimum row and their negatives in the columns 2j and 2j + 1, 1.0 and −1.0 in its
    /// two columns, and the right-hand side −(the residual i of the minimum row). The objective of phase 2 (`lower`)
    /// is 1.0 in the two columns of each minimum row, and the objective of phase 3 is 0.0 there. Without a minimum
    /// row the result is `false`. The row numbers of the minimum row become 0 to k − 1 (`set_row_number(i, i)`), and
    /// D and the residuals come from [`System::minimum_row_derivatives`].
    ///
    /// # Panics
    ///
    /// For an inequality row of the type 6 with a negative slack column, and for the panics of
    /// [`System::minimum_row_derivatives`].
    pub fn simplex_solve(
        &mut self,
        s: &mut Subdiagram,
        j: &Matrix,
        r: &[f64],
        (minimisation, toggle): (bool, bool),
        delta: &mut [f64],
    ) -> bool {
        if minimisation && s.min_rows.is_empty() {
            return false;
        }
        let (m, n) = (
            usize::try_from(s.m).expect("m is not negative"),
            usize::try_from(s.n).expect("n is not negative"),
        );
        let slack = usize::try_from(s.m_160).expect("the slack count is not negative");
        let k = if minimisation {
            s.min_rows.last().map_or(0, |row| row.numbers.len())
        } else {
            0
        };
        let base = 2 * n + slack;
        let columns = base + 2 * k;
        let mut a = Matrix::zeros(m + k, columns);
        let mut b: Vec<f64> = r[..m].iter().map(|v| -v).collect();
        b.resize(m + k, 0.0);
        if k > 0 {
            let row = s.min_rows.last_mut().expect("a minimisation has a minimum row");
            for (i, number) in row.numbers.iter_mut().enumerate() {
                *number = i32::try_from(i).expect("a row number fits in i32");
            }
        }
        let s = &*s;
        if m > 0 {
            for c in 0..n {
                for i in 0..m {
                    let v = j.get(i, c).expect("in J");
                    *a.get_mut(i, 2 * c).expect("in A") = v;
                    *a.get_mut(i, 2 * c + 1).expect("in A") = -v;
                }
            }
        }
        let head_linear = s.has_linear_inequality_rows();
        for row in s.inequality_rows.iter().rev().filter(|row| row.in_inequality_list()) {
            let (include, value) = if head_linear {
                (row.included, -1.0)
            } else {
                (row.num_rows >= 0 && row.number >= 0, 1.0)
            };
            if !include {
                continue;
            }
            let number = usize::try_from(row.number).expect("a row in the matrix has a row number");
            let column =
                usize::try_from(s.n + row.dword_92).expect("an inequality row in the matrix has a slack column");
            *a.get_mut(number, column).expect("in A") = value;
        }
        let mut lower = vec![0.0; columns];
        let mut cost = vec![1.0; columns];
        if minimisation {
            let (d, residuals) = self.minimum_row_derivatives(s, k, columns, toggle);
            for i in 0..k {
                for c in 0..n {
                    let v = d.get(i, c).expect("in D");
                    *a.get_mut(m + i, 2 * c).expect("in A") = v;
                    *a.get_mut(m + i, 2 * c + 1).expect("in A") = -v;
                }
                *a.get_mut(m + i, base + 2 * i).expect("in A") = 1.0;
                *a.get_mut(m + i, base + 2 * i + 1).expect("in A") = -1.0;
                lower[base + 2 * i] = 1.0;
                lower[base + 2 * i + 1] = 1.0;
                cost[base + 2 * i] = 0.0;
                cost[base + 2 * i + 1] = 0.0;
                b[m + i] = -residuals[i];
            }
        }
        let count = i32::try_from(columns).expect("the column count fits in i32");
        for record in &s.g {
            let g = record.node;
            if !self.is_variable_g(g) || self.g_nodes[g].rho_variable.is_some() {
                continue;
            }
            let Some(&first) = record.columns.first() else {
                continue;
            };
            let Ok(c) = usize::try_from(first) else {
                continue;
            };
            let value = self.variable_g_value_in(g, self.globals.apply_state);
            let res = &self.globals.resolutions;
            let t = if self.variable_resolution_byte(g) {
                res.linear
            } else {
                res.angular
            };
            let (plus, minus) = match self.nearest_bound(g) {
                Some(bound) => bound_weights(self.globals.apply_state, value, bound, t, count, minimisation),
                None => (0.0, 0.0),
            };
            cost[2 * c] = plus;
            cost[2 * c + 1] = minus;
        }
        for c in &mut cost[2 * n..2 * n + slack] {
            *c = 0.0;
        }
        let mut out = vec![0.0; columns];
        let mut simplex = Simplex::new(&a, &b, &lower, &cost, -1, true);
        let mut callbacks = Callbacks {
            system: self,
            s,
            minimisation,
        };
        if simplex.solve(&mut callbacks, &mut out) > 1 {
            return false;
        }
        for (i, d) in delta.iter_mut().enumerate().take(n) {
            *d = out[2 * i] - out[2 * i + 1];
        }
        true
    }

    /// The derivatives (k × `columns`) and the k residuals of the minimum row in `DCM2_simplex_solve` (0xad4b10): slot
    /// 280 (`write_derivative`, 0x709c50) and slot 304 (`write_residual`, 0x719da0) of the row. The limits of slot 280
    /// are a vector of `columns` zeros that the function does not keep. O(k) in the freedoms of the two ends.
    ///
    /// With `toggle` (the byte +185), the original moves the row into the list +304 (slot 20, `move_to_list`) for the
    /// two calls, and then back into its list +336. Thus the row is not `min_row()` during the calls: slot 280 writes
    /// the derivatives of the distance ([`System::write_derivative`]). Without `toggle`, the row is `min_row()`, and
    /// slot 280 writes the derivatives of the squared distance ([`System::write_minimum_derivative`]).
    ///
    /// For the residual, `min_row()` selects `dm_minimum_residual` (0x3ed5b0) in place of `dm_residual`
    /// ([`System::write_residual_of`]).
    ///
    /// # Panics
    ///
    /// For the panics of the two slots.
    pub fn minimum_row_derivatives(
        &self,
        s: &Subdiagram,
        k: usize,
        columns: usize,
        toggle: bool,
    ) -> (Matrix, Vec<f64>) {
        let row = s.min_rows.last().expect("a minimisation has a minimum row");
        let mut d = Matrix::zeros(k, columns);
        let mut limits = vec![0.0; columns];
        if toggle {
            self.write_derivative(s, row, &mut d, &mut limits);
        } else {
            self.write_minimum_derivative(s, row, &mut d, &mut limits);
        }
        let mut residuals = vec![0.0; k];
        self.write_residual_of(s, row, &mut residuals, !toggle);
        (d, residuals)
    }

    /// `DCM2_subdiagram::update_n_matrix()` (0x75cbc0): with +372, the side +164 becomes at least m + 2·(the count of
    /// the inequality rows). O(1).
    pub fn update_n_matrix(s: &mut Subdiagram) {
        if s.linear_inequalities {
            let count = i32::try_from(s.inequality_rows.len()).expect("the row count fits in i32");
            s.side = s.side.max(s.m + 2 * count);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_bound_in_a_drag_state_weights_the_column_that_moves_to_it() {
        let state = ApplyState(2);
        let (plus, minus) = bound_weights(state, 1.0, 3.0, 0.5, 4, false);
        assert_eq!((plus, minus), (0.5 / 2.0 + 40.0, 0.0));
        let (plus, minus) = bound_weights(ApplyState(8), 5.0, 3.0, 0.5, 4, false);
        assert_eq!((plus, minus), (0.0, 0.25 + 40.0));
        // A value at the bound, or a state with no weight, gives 0.0.
        assert_eq!(bound_weights(state, 3.0, 3.0, 0.5, 4, false), (0.0, 0.0));
        assert_eq!(bound_weights(ApplyState(1), 1.0, 3.0, 0.5, 4, false), (0.0, 0.0));
        assert_eq!(bound_weights(ApplyState(1), 3.0, 3.0, 0.5, 4, true), (40.0, 40.0));
    }

    #[test]
    fn the_initial_state_of_the_class() {
        let nr = SimplexNr::new(false);
        assert!(nr.toggle && !nr.minimisation && !nr.changed);
        assert_eq!(nr.line_search, [0.005, 0.005]);
    }
}
