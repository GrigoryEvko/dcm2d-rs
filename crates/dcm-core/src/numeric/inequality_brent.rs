//! The line search of a Newton step to the boundary of the linear inequalities (task C.1lr):
//! `DCM2_subdiagram_nr::solve_inequalities_to_boundary` (0xad2ef0) and `DCM2_inequality_brent` (constructor
//! 0xabbc10), a subclass of `DCubed::dcm2::utility::v1::brent` ([`d3u::search::Brent`]).
//!
//! The search moves the geometry to `t·δ` for t in [0, 1], with δ the step that `take_valid_step` accepted. The
//! function is the smallest residual (the sum of the linear terms, `DCM2_e_node::residual`, 0x459250) of a linear
//! inequality row that is not more than the negative tolerance: the first inequality that the step violates. Brent
//! finds the t where that residual is 0.0. The rows with a residual less than the tolerance at t = 0 do not count:
//! `initial_bound` puts a flag of the brent (+176, a `DCM2_flag`) into their flags (+32), and the destructor
//! (0xabbf70) clears it.

use dcm_frustum::app::Application;

use super::newton::NewtonLoop;
use super::subdiagram::Subdiagram;
use crate::system::System;

/// The step limit of the brent (+152): 20.
const STEP_LIMIT: i32 = 20;

/// A `DCM2_inequality_brent` with its subdiagram (+352), the step vector of the Newton loop (+344), and the copy of
/// the start step (+328).
struct InequalityBrent<'a, F: Application> {
    /// The system
    system: &'a mut System<F>,
    /// The subdiagram (+352)
    s: &'a mut Subdiagram,
    /// The step δ of the Newton loop (+344, the vector +512 of the arrays)
    delta: &'a mut Vec<f64>,
    /// The copy of the step at the start (+328)
    start: Vec<f64>,
    /// The inequality row of the present function value (+368), an index of [`Subdiagram::inequality_rows`]
    row: Option<usize>,
    /// The flag of the brent (+184) in the flags (+32) of each inequality row
    excluded: Vec<bool>,
}

impl<F: Application> InequalityBrent<'_, F> {
    /// `DCM2_inequality_brent::tolerance()` (0xaa34c0): the relative tolerance (manager globals +104) if the row
    /// +368 is a linear inequality row of an angle equation (slot 153), else the linear accuracy (+88 of the g2
    /// globals of the global data). O(t).
    fn tolerance(&self) -> f64 {
        let angle = self.row.is_some_and(|k| {
            let row = &self.s.inequality_rows[k];
            row.linear && self.system.inequality_angle_equation(row.e)
        });
        if angle {
            self.system.globals.resolutions.relative
        } else {
            self.system.globals.linear_accuracy
        }
    }

    /// The function value of the inequality row `k` (`function_value(row)`, 0xac4220): the residual of its e node
    /// (`DCM2_e_node::residual`, 0x459250: the sum of the linear terms), times the angle scale (+400) for an angle
    /// equation. O(t).
    fn residual(&self, k: usize) -> f64 {
        let e = self.s.inequality_rows[k].e;
        let r = self.system.sum_linear_terms(e);
        if self.system.inequality_angle_equation(e) {
            self.s.scales.scales[0] * r
        } else {
            r
        }
    }

    /// `move_to_position(t)` (0xabc700): `apply_inverse_step` of the present step, the step becomes `start·t`, then
    /// `modify_geometries` with it and [`Self::update_non_active_variables`]. O(n + m).
    fn move_to_position(&mut self, t: f64) {
        self.system.apply_inverse_step(self.s, self.delta);
        *self.delta = self.start.iter().map(|d| d * t).collect();
        self.system.modify_geometries(self.s, self.delta);
        self.update_non_active_variables();
    }

    /// `update_non_active_variables_in_linear_ineq()` (0xabc610): for each linear inequality row from the head, a
    /// variable row (`variable_g_row`, slot 6 of the interface) in the list +320 gets `measure_variable_g` (slot
    /// 424). O(i·(t + m)).
    fn update_non_active_variables(&mut self) {
        if !self.s.has_linear_inequality_rows() {
            return;
        }
        for k in (0..self.s.inequality_rows.len()).rev() {
            if let Some((place @ super::row_lists::RowPlace::Variable(_), v)) =
                self.system.inequality_variable_g_row(self.s, k)
            {
                self.system.row_measure_variable_g(self.s, place, v);
            }
        }
    }

    /// `move_to_solved_position(t)` (0xabc120): if `‖start·t − δ‖² > L²` (L the linear resolution, manager globals
    /// +88), `apply_inverse_step` of δ and `modify_geometries` with `start·t`. δ does not change. O(n + m).
    fn move_to_solved_position(&mut self, t: f64) {
        let target: Vec<f64> = self.start.iter().map(|d| d * t).collect();
        let mut difference = target.clone();
        if difference.len() == self.delta.len() {
            for (x, d) in difference.iter_mut().zip(self.delta.iter()) {
                *x -= d;
            }
        }
        let squares = difference.iter().fold(0.0, |s, x| s + x * x);
        let linear = self.system.globals.resolutions.linear;
        if squares > linear * linear {
            self.system.apply_inverse_step(self.s, self.delta);
            self.system.modify_geometries(self.s, &target);
        }
    }

    /// `eval_at_position(&f, flag)` (0xac4280). The result is `false` if no row gives a value. O(i·t).
    ///
    /// With a flag and a linear head: each row without the flag of the brent whose residual r is not more than the
    /// negative tolerance is a candidate, and the least r (`minsd`) gives the row +368. A new row sets the flag.
    /// Else (no flag, or no candidate) the row +368 gives its residual, if it has one.
    fn eval_at_position(&mut self, f: &mut f64, flag: Option<&mut bool>) -> bool {
        if let Some(flag) = flag {
            if !self.s.has_linear_inequality_rows() {
                return false;
            }
            let previous = self.row;
            let mut best = f64::MAX;
            let mut found = None;
            for k in (0..self.s.inequality_rows.len()).rev() {
                if self.excluded[k] {
                    continue;
                }
                let r = self.residual(k);
                let tolerance = self.tolerance();
                if r <= -tolerance {
                    // `comisd best, r` with `setbe`, then the row for a false test (also for a NaN).
                    let kept = best <= r;
                    if !kept {
                        found = Some(k);
                    }
                    best = if r < best { r } else { best };
                }
            }
            if let Some(k) = found {
                self.row = Some(k);
                if found != previous {
                    *flag = true;
                }
                *f = best;
                return true;
            }
        }
        match self.row {
            Some(k) => {
                *f = self.residual(k);
                true
            }
            None => false,
        }
    }
}

impl<F: Application> d3u::search::BrentProblem for InequalityBrent<'_, F> {
    /// `initial_bound(&a, &b, &fa, &fb)` (0xac45e0): at t = 0 each linear inequality row with a residual less than
    /// the tolerance gets the flag of the brent. Then the row +368 is cleared, b = 0.0, a = 1.0, fa is the function
    /// value at 1.0 (with a flag), and fb the residual of the row +368 at 0.0 (`false` if no row).
    fn initial_bound(&mut self, a: &mut f64, b: &mut f64, fa: &mut f64, fb: &mut f64) -> bool {
        self.move_to_position(0.0);
        if self.s.has_linear_inequality_rows() {
            for k in (0..self.s.inequality_rows.len()).rev() {
                let r = self.residual(k);
                if r < self.tolerance() {
                    self.excluded[k] = true;
                }
            }
        }
        self.row = None;
        *b = 0.0;
        *a = 1.0;
        let mut changed = false;
        self.move_to_position(1.0);
        if !self.eval_at_position(fa, Some(&mut changed)) {
            return false;
        }
        self.move_to_position(*b);
        match self.row {
            Some(k) => {
                *fb = self.residual(k);
                true
            }
            None => false,
        }
    }

    /// `function_value(&x, &f, flag)` (0xac4570): [`InequalityBrent::move_to_position`] and
    /// [`InequalityBrent::eval_at_position`].
    fn function_value(&mut self, x: f64, f: &mut f64, flag: Option<&mut bool>) -> bool {
        self.move_to_position(x);
        self.eval_at_position(f, flag)
    }

    fn tolerance(&mut self) -> f64 {
        InequalityBrent::tolerance(self)
    }
}

impl<F: Application> System<F> {
    /// `DCM2_subdiagram_nr::solve_inequalities_to_boundary()` (0xad2ef0) after an accepted step. Its result has no
    /// reader. O(20·(n + m + i·t)).
    ///
    /// The function acts only with a linear inequality row at the head of the list +328 and a step δ whose largest
    /// size (`maxsd`) is not less than a_lin (+272, `comisd` with `ja` to the end). Then `brent::doit` with a
    /// `DCM2_inequality_brent` of δ:
    ///
    /// - The result 1 (the two values have the same sign): `move_to_solved_position(1.0)`, and δ gets its start value
    ///   back.
    /// - The results 0 and 4 with the abscissa t: `move_to_solved_position(t)`, and δ becomes `start·t`.
    /// - Each other result keeps the geometry and δ of the last function value.
    pub fn solve_inequalities_to_boundary(&mut self, s: &mut Subdiagram, nr: &mut NewtonLoop) {
        if !s.has_linear_inequality_rows() {
            return;
        }
        let largest = nr.delta.iter().fold(0.0, |a, d| if d.abs() > a { d.abs() } else { a });
        // `comisd a_lin, largest` with `ja`: an unordered pair gives no line search.
        let search = largest >= s.a_lin;
        if !search {
            return;
        }
        let start = nr.delta.clone();
        let rows = s.inequality_rows.len();
        let mut brent = InequalityBrent {
            system: self,
            s,
            delta: &mut nr.delta,
            start,
            row: None,
            excluded: vec![false; rows],
        };
        let (result, x) = d3u::search::Brent::new(STEP_LIMIT).doit(&mut brent);
        match (result, x) {
            (1, _) => {
                brent.move_to_solved_position(1.0);
                let start = brent.start.clone();
                *brent.delta = start;
            }
            (0 | 4, Some(t)) => {
                brent.move_to_solved_position(t);
                let step: Vec<f64> = brent.start.iter().map(|d| d * t).collect();
                *brent.delta = step;
            }
            _ => {}
        }
    }
}
