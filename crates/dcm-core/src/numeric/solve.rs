//! `DCM2_subdiagram::solve_constraints(i, flag)` (0x765850): the tolerances of the subdiagram and its own Newton
//! loop.
//!
//! `solve_constraints` runs one time in the two numeric scenarios, from `full_pre_solve` (0x871240) in
//! `DCM2_subdiagram_pre_solve::execute` (0x871360). Its start (0x76587b) is an inline copy of
//! `initialise_accuracies` (0x75cae0).
//!
//! The Newton loop is not `solve_numerically` (0x75fe60) of notes section 63.2. It has its own steps: the
//! convergence test with the resolutions, the Jacobian of `derivatives`, the solve of the m × n part of J, a
//! uniform scale of the step with the start factor 1.1, `check_step`, and up to 20 halvings of the step. A run of
//! the original under `gdb` gives three iterations in the two scenarios, each with the first trial step.

use dcm_frustum::app::Application;
use dcm_matrix::{Matrix, maths_frustum_solve_general_linear};

use super::dependence_row::ChildRow;
use super::jiggled_collection::JiggledCollection;
use super::process::MatrixRow;
use super::subdiagram::{NO_EQUATION_ROW, NumericG, Subdiagram};
use crate::branch;
use crate::construct::ellipse::dm_get_parameter;
use crate::construct::geometry::BondGeometry;
use crate::construct::spline_root::PN_DEFAULT;
use crate::measure::correct_points::{PointTolerances, dm_residual_distance};
use crate::measure::dimension_points::dm_measured_distance;
use crate::measure::residual::{
    CurvePoint, EffectiveValue, RowTarget, d_node_angle, d_node_effective_value, dimension_row_solved,
    dm_residual_with_curve, equal_distance_concentric_measure, equal_distance_target, measured_radius, r_node_an_angle,
    r_node_residual, row_residual, uses_node_target,
};
use crate::measure::roots::CircleRoot;
use crate::model::arena::Id;
use crate::model::dimension::DimensionData;
use crate::model::dimension::flags::{self, NEGATE_POINT_DISTANCE};
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::system::System;
use crate::system::e_node::EType;
use crate::system::nodes::{DNode, FixedState, GNode, RNode, VNode};

/// The type bits of a circle (+28 of the geometry) that `write_residual` (0x719da0) tests for the radii of the target
/// of an internal equal distance.
const CIRCLE_TYPE_BITS: u32 = 0x404;

/// The start value of the target v62 of each component in `write_residual` (0x719da0): the qword 0xba0fd0,
/// −1.2345e66.
const ROW_TARGET_START: f64 = f64::from_bits(0xcda7_71ce_78db_cd5f);

/// The smaller value of `get_large_system_n_dof_threshold` (0x75f950): 210. `solve_constraints(check, rank,
/// count)` (0x766e70) has an inline copy. The other value 215 needs option 17803, which `resolvable` stops at.
const LARGE_SYSTEM_N_DOF_THRESHOLD: i32 = 210;

/// The key of option 10330: with `check`, `solve_constraints(check, rank, count)` sets +450 if the option is 2.
const OPTION_10330: i32 = 10_330;

/// The key of option 10100: LABEL_29 of `solve_constraints(check, rank, count)` goes to LABEL_144 for the last
/// command 9 if the option is not 1.
const OPTION_10100: i32 = 10_100;

/// The limit of the Newton iterations of `solve_constraints` (the counter at `rsp+0x40` against 40).
const MAX_ITERATIONS: i32 = 40;

/// The start factor of the uniform scale of the step (0xba0bf8).
const SCALE_START: f64 = 1.1;

/// The result of the Newton loop of one level of `solve_constraints` (0x765850): the variable v69 and the
/// occurrence path LABEL_231.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum NewtonLevel {
    /// The loop converged, and each removed row is satisfied (v69 = 1)
    Solved,
    /// The loop did not converge, or a removed row that is not satisfied cannot come back (v69 = 0)
    Failed,
    /// A removed row came back (LABEL_231): the mode 1 solves the same level again
    Again,
}

/// A scale factor below this value causes one jiggle (0xb91470).
const SCALE_JIGGLE: f64 = 1.0e-4;

/// A trial step is accepted if the new sum of squares is not more than this factor times the old sum (0xb9a0c0).
pub(super) const ACCEPT_FACTOR: f64 = 0.99;

/// The step limit of each row: `DCM2_matrix_row::check_step` (slot 344, 0x6cf2d0) gives 2.0.
const ROW_STEP_LIMIT: f64 = 2.0;

/// The minimum of two values as `minsd a, b` gives it: `a` if `a < b`, else `b`.
fn minsd(a: f64, b: f64) -> f64 {
    if a < b { a } else { b }
}

impl MatrixRow {
    /// `DCM2_matrix_row::set_row_numbers_from(first)` (0x6dbff0): the row i gets the number `first + i`. O(k).
    pub fn set_row_numbers_from(&mut self, first: i32) {
        for (number, i) in self.numbers.iter_mut().zip(0..) {
            *number = first + i;
        }
    }

    /// `DCM2_matrix_row::omit_row(number)` (0x6dbf50): each row gets `number`. O(k).
    pub fn omit_row(&mut self, number: i32) {
        self.numbers.fill(number);
    }
}

/// A row of the list +304 for [`Subdiagram::renumber_rows`]: a d or r row of [`Subdiagram::rows`], or the equation
/// row of the e record with this index of [`Subdiagram::equations`].
#[derive(Clone, Copy, Debug)]
pub enum RowRef<'a> {
    /// A row of [`Subdiagram::rows`]
    Matrix(&'a MatrixRow),
    /// The equation row of an e record
    Equation(usize),
}

/// The position of a row in the list +304: the index of a row of [`Subdiagram::rows`], or the index of an e record
/// of [`Subdiagram::equations`] for its equation row.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum RowAt {
    /// A row of [`Subdiagram::rows`]
    Matrix(usize),
    /// The equation row of the e record with this index
    Equation(usize),
}

impl Subdiagram {
    /// `true` if the row list +304 has no row: no matrix row ([`Self::rows`]) and no equation row
    /// ([`Self::nl_rows`]). O(1).
    #[must_use]
    pub fn row_list_empty(&self) -> bool {
        self.rows.is_empty() && self.nl_rows.is_empty()
    }

    /// The rows of the list +304 in the order of the construction (the walk from the tail with +24). The equation
    /// row of each e record is at its position ([`Self::equation_row_after`]), and the equation rows at one position
    /// are in the sequence of [`Self::equation_order`]. O(m).
    #[must_use]
    pub fn construction_order(&self) -> Vec<RowAt> {
        let count = self.equation_row_after.len();
        let sequence: Vec<usize> = if self.equation_order.len() == count {
            self.equation_order.clone()
        } else {
            (0..count).collect()
        };
        // An e record with no equation row (an inequality, refer to `NO_EQUATION_ROW`) is not in the list.
        let sequence: Vec<usize> = sequence
            .into_iter()
            .filter(|&e| self.equation_row_after[e] != NO_EQUATION_ROW)
            .collect();
        let mut order = Vec::with_capacity(self.rows.len() + count);
        let mut next = 0;
        for i in 0..=self.rows.len() {
            while let Some(&e) = sequence.get(next)
                && self.equation_row_after[e] <= i
            {
                order.push(RowAt::Equation(e));
                next += 1;
            }
            if i < self.rows.len() {
                order.push(RowAt::Matrix(i));
            }
        }
        order
    }

    /// The rows of the list +304 from its head (the walk with +16): the reverse of
    /// [`Self::construction_order`]. O(m).
    #[must_use]
    pub fn rows_from_head(&self) -> Vec<RowAt> {
        let mut order = self.construction_order();
        order.reverse();
        order
    }

    /// Put the rows of the list +304 into a new order of the construction. `order` holds each row one time: the
    /// matrix rows go into [`Self::rows`] in the new order, and the equation rows get their new positions. O(m + c)
    /// in the rows and the children of the dependence rows.
    ///
    /// A child of a dependence row (+96 of a `DCM2_dependence_row`) holds a pointer to its matrix row in the
    /// original. Thus a child of the port keeps its row: its index changes to the new position of the row.
    ///
    /// # Panics
    ///
    /// If `order` does not hold each matrix row one time.
    pub fn set_construction_order(&mut self, order: &[RowAt]) {
        let mut old: Vec<Option<MatrixRow>> = std::mem::take(&mut self.rows).into_iter().map(Some).collect();
        let mut moved = vec![usize::MAX; old.len()];
        self.equation_order.clear();
        for &at in order {
            match at {
                RowAt::Matrix(i) => {
                    moved[i] = self.rows.len();
                    self.rows
                        .push(old[i].take().expect("each row goes to the list one time"));
                }
                RowAt::Equation(e) => {
                    self.equation_order.push(e);
                    self.equation_row_after[e] = self.rows.len();
                }
            }
        }
        // The e records with no equation row keep their place in the sequence of the e records.
        for e in 0..self.equation_row_after.len() {
            if self.equation_row_after[e] == NO_EQUATION_ROW {
                self.equation_order.push(e);
            }
        }
        for child in self.dependence_rows.iter_mut().flat_map(|row| row.children.iter_mut()) {
            if let ChildRow::Row(i) = &mut child.row {
                *i = moved[*i];
            }
        }
    }

    /// The row numbers of the row `at` of the list +304: the numbers of a matrix row, or the one number of an
    /// equation row. O(1).
    #[must_use]
    pub fn row_numbers(&self, at: RowAt) -> &[i32] {
        match at {
            RowAt::Matrix(i) => &self.rows[i].numbers,
            RowAt::Equation(e) => std::slice::from_ref(&self.nl_rows[e]),
        }
    }

    /// The row numbers of the row `at`, for a change. O(1).
    pub fn row_numbers_mut(&mut self, at: RowAt) -> &mut [i32] {
        match at {
            RowAt::Matrix(i) => &mut self.rows[i].numbers,
            RowAt::Equation(e) => std::slice::from_mut(&mut self.nl_rows[e]),
        }
    }

    /// m becomes 0, and each component of each row of the list +304, in the order of the construction, whose number
    /// `keep` keeps gets the next number (`DCM2_matrix_row::set_row_number`). The other numbers do not change. O(m).
    pub fn renumber_components(&mut self, keep: impl Fn(i32) -> bool) {
        let mut m = 0;
        for at in self.construction_order() {
            for number in self.row_numbers_mut(at) {
                if keep(*number) {
                    *number = m;
                    m += 1;
                }
            }
        }
        self.m = m;
    }

    /// `DCM2_subdiagram::restore_rows()` (0x75f500): m becomes 0, and each row of the list +304, in the order of
    /// the construction (the walk from the tail with +24), gets the next row numbers (`set_row_numbers_from`).
    /// Then m is the sum of the counts, and s (+164) becomes max(m, n). O(m).
    pub fn restore_rows(&mut self) {
        let _ = self.renumber_rows(|_| true);
        self.side = self.m.max(self.n);
    }

    /// The walk of the list +304 in the order of the construction (from the tail with +24): each row that `keep`
    /// keeps gets the next row numbers (`set_row_numbers_from`, 0x6dbff0), and each other row gets −1 (`omit_row`,
    /// 0x6dbf50). m becomes the count of the numbers. The result is the count of the removed rows. O(m).
    ///
    /// The equation rows of a local subdiagram are in the list at their positions ([`Self::equation_row_after`]),
    /// and each one has one row.
    pub fn renumber_rows(&mut self, mut keep: impl FnMut(RowRef<'_>) -> bool) -> i32 {
        let (mut m, mut removed) = (0, 0);
        for at in self.construction_order() {
            let kept = match at {
                RowAt::Equation(e) => keep(RowRef::Equation(e)),
                RowAt::Matrix(i) => keep(RowRef::Matrix(&self.rows[i])),
            };
            let numbers = self.row_numbers_mut(at);
            if kept {
                for (number, i) in numbers.iter_mut().zip(0..) {
                    *number = m + i;
                }
                m += i32::try_from(numbers.len()).unwrap_or(i32::MAX);
            } else {
                numbers.fill(-1);
                removed += 1;
            }
        }
        self.m = m;
        removed
    }
}

impl<F: Application> System<F> {
    /// `DCM2_subdiagram::solve_constraints(check, rank, count)` (0x766e70): the solve of the trial path of
    /// `resolvable` (0xaca400) after a rank that does not agree with m. The result is 0, 2, or 3. O(m) and the cost
    /// of the solves and the ranks.
    ///
    /// The path of the calls 2 and 3 of `o4_tangent_circles` (measured with `gdb`):
    ///
    /// 1. n above the large system threshold calls `large_system_diagnostics`, unless the g2 byte +104
    ///    (`solving_for_foa`) is set.
    /// 2. `DCM2_jiggled_collection(subdiagram)` (0x760f30, [`Self::jiggled_collection`]). +450 gets `check`, or
    ///    with `check` the test that option 10330 is 2.
    /// 3. The loop of the levels i = 0, 1, …: [`Self::remove_dimensions`] with the level i. With rows that stay
    ///    (m > 0) the loop stops.
    /// 4. `solve_constraints(0, true)` (0x765850). After a success, `matrix_rank(null, null, &c, false, 0)` gives
    ///    the rank r and the count c of the rows that stay. With no removed row, (r, c) replace the rank and the
    ///    count of the arguments.
    /// 5. With c = 0 and r = m, the rows get back their numbers ([`Subdiagram::restore_rows`]), and
    ///    `relax_dimensions`. With no removed row, the result is 2. Else `matrix_rank` of all the rows gives (r, c)
    ///    again. If `r + c = m`,
    ///    the result is 2. If the last `remove_dimensions` gave `false` and `r ≠ m`, the result is 0.
    /// 6. The destructor of the jiggled collection ([`Self::reset_jiggled_collection`], 0x767029) resets the jiggled
    ///    nodes on each path, before the one `retn` of the function.
    ///
    /// A failed solve, or a count that is not 0 or a rank that is not m after the solve, goes to the paths of
    /// `solve_constraints_occurrences` (LABEL_28, LABEL_29, and LABEL_144).
    ///
    /// # Panics
    ///
    /// For each other path: a large system, no row after a removal, a second level, and the panics of the numerical
    /// occurrences of LABEL_29 (task N.4).
    pub fn solve_constraints_with_rank(&mut self, s: &mut Subdiagram, check: bool, rank: i32, count: i32) -> i32 {
        // `use_large_system_diagnostics` (0x75f9a0) gives `false` with the g2 byte +104 (`solving_for_foa`).
        assert!(
            s.n <= LARGE_SYSTEM_N_DOF_THRESHOLD || self.subdiagram_solving_for_foa(s),
            "large_system_diagnostics of solve_constraints (0x766e70) is not in the slice"
        );
        let mut collection = self.jiggled_collection(s);
        let result = self.solve_constraints_jiggled(s, check, rank, count);
        self.reset_jiggled_collection(s, &mut collection);
        result
    }

    /// The steps 2 thru 5 of [`Self::solve_constraints_with_rank`] after the construction of the jiggled
    /// collection. `rank` and `count` are the arguments a2 and a3. O(m) and the cost of the solves and the ranks.
    ///
    /// A failed solve, and a solve after which the rows have a count that is not 0 or a rank that is not m, go to
    /// [`Self::solve_constraints_occurrences`] (LABEL_28, LABEL_29, and LABEL_144). With no removed row, the rank and
    /// the count after the solve replace the arguments (decompiled lines 268 to 273).
    fn solve_constraints_jiggled(&mut self, s: &mut Subdiagram, check: bool, rank: i32, count: i32) -> i32 {
        s.flag_450 = check && self.globals.options.get(OPTION_10330) == 2;
        let (more, removed) = self.remove_dimensions(s, 0);
        if s.m == 0 {
            // No row stays: with `more`, the loop goes to the next level. Else the path goes to LABEL_12 with no
            // solve (through LABEL_27 if no row was removed).
            assert!(
                !more,
                "the second level of remove_dimensions with no row (solve_constraints, 0x766e70) is not in the slice"
            );
        } else {
            if !self.solve_constraints(s, 0, true) {
                // Decompiled lines 255 to 264: without +233, LABEL_144. Else LABEL_29 with v129 = 0.
                return self.solve_constraints_occurrences(s, false, None, more, (rank, count));
            }
            let after = self.subdiagram_matrix_rank(s, false, 0);
            if after.count != 0 || after.rank != s.m {
                let first = (removed == 0).then_some(after.rank);
                let args = if removed == 0 {
                    (after.rank, after.count)
                } else {
                    (rank, count)
                };
                return self.solve_constraints_occurrences(s, true, first, more, args);
            }
        }
        // LABEL_12.
        s.restore_rows();
        self.relax_dimensions(s);
        if removed == 0 {
            return 2;
        }
        let all = self.subdiagram_matrix_rank(s, false, 0);
        let (rank, count) = (all.rank, all.count);
        if rank + count == s.m {
            return 2;
        }
        assert!(
            !more,
            "the second level of remove_dimensions (solve_constraints, 0x766e70) is not in the slice"
        );
        if s.m != rank || rank > s.n {
            return 0;
        }
        if s.fixed_components == s.non_rigid && s.n <= rank + 2 && self.subdiagram_globally_overconstrained(s) {
            return 0;
        }
        2
    }

    /// The paths of `solve_constraints(check, rank, count)` (0x766e70) after the first solve of the rows that stay:
    /// LABEL_28 (a solve after which the rank is not m or the count is not 0), and the failed solve (decompiled lines
    /// 255 to 264). `solved` is v25. `first` is the rank a2 of the solve if no row was removed (then v129 is set).
    /// `more` is the result v15 of `remove_dimensions`. The result is 0 or 3. O(m) and the cost of the ranks.
    ///
    /// 1. LABEL_28 without "allow numerical occurrences" (manager globals +233, [`System::globals`]): the rows get back
    ///    their numbers ([`Subdiagram::restore_rows`]). The rank a2 is the rank of all the rows, or `first`. The result
    ///    is 3 if a2 = m, else 0.
    /// 2. A failed solve without +233 goes to LABEL_144: the rows get back their numbers, and the result is 0.
    /// 3. LABEL_29: the last command 9 of the partition of the subdiagram (+32, then +2800) with an option 10100 that
    ///    is not 1 goes to LABEL_144.
    /// 4. A single subdiagram (+176): the rows get back their numbers. With v129 and a2 = m, the result is 3
    ///    (LABEL_142). A failed solve gives 0. Else the result is 3 if the rank of all the rows is m, else 0.
    /// 5. Else the numerical occurrences: with `more`, the second level of `remove_dimensions`. Then each row of the
    ///    list +304 gets `omit_row(-1)`, m = 0, and s = 0. `solve_constraints(1, true)` solves the occurrence rows
    ///    level by level. Then `occurrences_solved` or `occurrences_not_solved`. `args` are the rank a2 and the count
    ///    a3 after the replacement of the decompiled lines 268 to 273.
    ///
    /// Measured with `gdb` in the generated CAD model of seed 6: the two calls of 0x766e70 give 3 with the byte +176
    /// set, m = 3, and n = 3 after the return. In the generated CAD model of seed 187, the two calls with the
    /// occurrences (m = 6, n = 5, and m = 9, n = 11) add rows at the levels 1 and 3, `remove_overconstraining_equation`
    /// gives 0, and the result is 0. The port gives the same values.
    ///
    /// # Panics
    ///
    /// For the second level of `remove_dimensions` (task N.4), and for the panics of the steps.
    fn solve_constraints_occurrences(
        &mut self,
        s: &mut Subdiagram,
        solved: bool,
        first: Option<i32>,
        more: bool,
        args: (i32, i32),
    ) -> i32 {
        if !self.globals.allow_num_occ {
            s.restore_rows();
            if !solved {
                return 0;
            }
            let rank = first.unwrap_or_else(|| self.subdiagram_matrix_rank(s, false, 0).rank);
            return if rank == s.m { 3 } else { 0 };
        }
        let last_command_9 = s.partition.is_some_and(|p| self.partitions[p].last_command == 9);
        if last_command_9 && self.globals.options.get(OPTION_10100) != 1 {
            s.restore_rows();
            return 0;
        }
        if s.single {
            s.restore_rows();
            if first == Some(s.m) {
                return 3;
            }
            if !solved {
                return 0;
            }
            let rank = self.subdiagram_matrix_rank(s, false, 0).rank;
            return if rank == s.m { 3 } else { 0 };
        }
        assert!(
            !more,
            "the second level of remove_dimensions of LABEL_29 (solve_constraints, 0x766e70) comes with task N.4"
        );
        // Decompiled lines 450 to 465: each row from the head gets `omit_row(-1)` and the byte +69 = 0. Then +145 =
        // 0, m = 0, and s = 0.
        for row in &mut s.rows {
            row.omit_row(-1);
        }
        for number in &mut s.nl_rows {
            *number = -1;
        }
        (s.m, s.side) = (0, 0);
        if self.solve_constraints(s, 1, true) {
            self.occurrences_solved(s)
        } else {
            self.occurrences_not_solved(s, args)
        }
    }

    /// The path of LABEL_29 of `solve_constraints(check, rank, count)` (0x766e70) after a failed
    /// `solve_constraints(1, true)` (the decompiled lines 467 to 523). `args` are the rank a2 and the count a3. The
    /// result is 0 or 1. O(m) and the cost of the ranks.
    ///
    /// 1. The rows get back their numbers in the order of the construction, and s = max(m, n).
    /// 2. m > n gives 0 (LABEL_21).
    /// 3. With the fixed components (+168) equal to the non-rigid components (+172) and n ≤ m + 2,
    ///    `globally_overconstrained` (0xab8530).
    /// 4. If a2 + a3 ≠ m, a2 = m, and [`Self::omit_rigid_dimensions`] gives `true`: `solve_constraints(0, true)`.
    ///    After a success, `matrix_rank(null, null, &c, false, 0)` gives the rank r and the count c, and the result is
    ///    2 if c = 0 and r = m, else 1. A failed solve gives 1. Then the rows get back their numbers
    ///    ([`Subdiagram::restore_rows`]). Else the result is 1 (LABEL_155).
    ///
    /// Measured with `gdb` in the generated CAD model of seed 12742: the original calls `omit_rigid_dimensions` in
    /// the `re_evaluate` calls of the steps 82, 84, and 112, after the third `solve_constraints` (0x766e70) of each.
    ///
    /// # Panics
    ///
    /// For the panics of `globally_overconstrained` and of the solve.
    fn occurrences_not_solved(&mut self, s: &mut Subdiagram, args: (i32, i32)) -> i32 {
        s.restore_rows();
        if s.n < s.m {
            return 0;
        }
        if s.fixed_components == s.non_rigid && s.n <= s.m + 2 && self.subdiagram_globally_overconstrained(s) {
            return 0;
        }
        let (rank, count) = args;
        if rank + count == s.m || rank != s.m || !self.omit_rigid_dimensions(s) {
            return 1;
        }
        let result = if self.solve_constraints(s, 0, true) {
            let after = self.subdiagram_matrix_rank(s, false, 0);
            if after.count == 0 && after.rank == s.m { 2 } else { 1 }
        } else {
            1
        };
        s.restore_rows();
        result
    }

    /// `DCM2_subdiagram::omit_rigid_dimensions()` (0x75f710). The result is `true` if a row of the list +304 has a
    /// rigid d node. O(m).
    ///
    /// The d node of a row is slot 656 (`my_dnode`): the d node of a dimension row (0x6e30d0, also a parametric
    /// row) and of a pp on l row (0x6e3280). The base (0x4566e0) of a radius row, a singular tangent row, a pattern
    /// row, and an equation row gives null. A d node is rigid if
    /// [`Self::numerical_occ_rigid_renormalised_distance`] or the bit 0 of +232 is set.
    ///
    /// 1. The walk of the rows in the order of the construction (from the tail with +24) looks for a rigid d node.
    ///    With none, the result is `false` and nothing changes.
    /// 2. m becomes 0. The same walk gives each row with a rigid d node the number −1 (`omit_row(-1)`), and each
    ///    other row the next row numbers (`set_row_numbers_from`). m is the count of the numbers, and s (+164)
    ///    becomes max(m, n).
    pub fn omit_rigid_dimensions(&self, s: &mut Subdiagram) -> bool {
        let rigid = |row: RowRef<'_>| match row {
            RowRef::Matrix(row)
                if row.singular.is_none() && row.pattern.is_none() && row.scale.is_none() && row.loop_row.is_none() =>
            {
                match row.d {
                    VNode::D(d) => self.numerical_occ_rigid_renormalised_distance(d) || self.d_nodes[d].rigid,
                    VNode::R(_) => false,
                }
            }
            _ => false,
        };
        let order = s.construction_order();
        let any = order.iter().any(|&at| match at {
            RowAt::Matrix(i) => rigid(RowRef::Matrix(&s.rows[i])),
            RowAt::Equation(e) => rigid(RowRef::Equation(e)),
        });
        if !any {
            return false;
        }
        let _ = s.renumber_rows(|row| !rigid(row));
        s.side = s.m.max(s.n);
        true
    }

    /// The path of LABEL_29 of `solve_constraints(check, rank, count)` (0x766e70) after a successful
    /// `solve_constraints(1, true)` (the decompiled lines 525 to 900). The result is 0, 1, 2, or 3. O(s³) for each
    /// rank, and the cost of the solves.
    ///
    /// 1. Each row gets the byte +69 = 0. With the byte +145 (the Newton loop of the mode 1 removed one component),
    ///    m becomes 0, and each component that is not −1, in the order of the construction, gets the next number.
    ///    Else each row from the head with the first row number −2 gets the next row numbers from m. s = max(m, n).
    /// 2. The Jacobian of s × s (`derivatives`, [`Self::subdiagram_derivatives`]). The byte +145 becomes 0.
    /// 3. The loop of the removals ([`Self::occurrence_removals`]).
    /// 4. Let m₁ = m and r₁ the rank of the rows (`matrix_rank`). Each component of each row, in the order of the
    ///    construction, whose row number is not −4 gets the next number (`set_row_number`). s = max(m, n). Let r₂
    ///    be the new rank, and m₂ = m.
    /// 5. With no removal, or after a failed solve of the mode 2 (v136): m₂ > n gives 0 after the rows get back
    ///    their numbers (LABEL_126). With the fixed components (+168) equal to the non-rigid components (+172) and
    ///    n ≤ m₂ + 2, `globally_overconstrained` can also give 0. If m₂ − m₁ ≠ r₂ − r₁, the result is 1 (LABEL_155).
    ///    Else 3: with no removal at once (LABEL_142), and after a failed solve through LABEL_180.
    /// 6. After a successful removal: if m₂ = r₂, the result is 2 through LABEL_180. Else 0 after the rows get back
    ///    their numbers.
    /// 7. LABEL_180 ([`Self::occurrence_move_transforms`]).
    ///
    /// Measured with `gdb` in the generated CAD model of seed 7115 (the first call of 0x766e70, m = 8, n = 6): the
    /// mode 1 solve gives m = 4 and one row with −2. The removal of the mode 3 gives 1 and marks that row
    /// (`DCM2_dimension_row::mark_occ_row(-1, true, 0)` and `mark_occ_vn` of its `DCM2_renormalise_d_node`). Then
    /// `solve_constraints(2, true)` gives 1 with m = 4, and the result is 0.
    ///
    /// The equation rows of a local subdiagram keep the number −1 through the levels of the mode 1, and the last
    /// walk gives them numbers in the order of the construction ([`Subdiagram::renumber_components`]).
    ///
    /// # Panics
    ///
    /// For the panics of the steps.
    fn occurrences_solved(&mut self, s: &mut Subdiagram) -> i32 {
        for row in &mut s.rows {
            row.occ = false;
        }
        if s.removed_occ_component {
            s.renumber_components(|x| x != -1);
        } else {
            for i in (0..s.rows.len()).rev() {
                s.rows[i].occ = false;
                if s.rows[i].numbers.first() == Some(&-2) {
                    s.rows[i].set_row_numbers_from(s.m);
                    s.m += i32::try_from(s.rows[i].numbers.len()).unwrap_or(i32::MAX);
                }
            }
        }
        s.side = s.m.max(s.n);
        s.removed_occ_component = false;
        let removals = self.occurrence_removals(s);
        let Some((removed, failed)) = removals else {
            return 1;
        };
        let (m1, r1) = (s.m, self.subdiagram_matrix_rank(s, false, 0).rank);
        s.renumber_components(|x| x != -4);
        s.side = s.m.max(s.n);
        let r2 = self.subdiagram_matrix_rank(s, false, 0).rank;
        let result = if !removed || failed {
            if s.m > s.n
                || (s.fixed_components == s.non_rigid && s.n <= s.m + 2 && self.subdiagram_globally_overconstrained(s))
            {
                s.restore_rows();
                return 0;
            }
            if s.m - m1 != r2 - r1 {
                return 1;
            }
            if !removed {
                return 3;
            }
            3
        } else {
            if s.m != r2 {
                s.restore_rows();
                return 0;
            }
            2
        };
        if self.occurrence_move_transforms(s) {
            result
        } else {
            s.restore_rows();
            0
        }
    }

    /// The loop of the removals of `solve_constraints(check, rank, count)` (0x766e70, the decompiled lines 590 to
    /// 769). The result is `None` after a user abort (LABEL_155, the result 1 of the caller). Else it is `(removed,
    /// failed)`: v44 = 1 and v136. O(r · (s³ + solve)) for r removals.
    ///
    /// The Jacobian J of s × s and the step limits come from `derivatives`. Then for each pass:
    ///
    /// 1. `remove_overconstraining_equation(J, 3, false, &row, &k)` ([`Self::remove_overconstraining_equation`])
    ///    marks one row (−4). A result of 0 or less stops the loop with no change of v44 (0 in the first pass).
    /// 2. `jiggle_and_restart(1.0, false)` and `solve_constraints(2, true)`. v44 is the failure of the solve.
    /// 3. With the byte +145, m becomes 0, and each component that is not −1, in the order of the construction, gets
    ///    the next number, except a −4 after a successful solve. After a failed solve, a −4 first gets slot 600
    ///    (`mark_occ_row(k, false, 0)`).
    /// 4. Else each row from the head with the first number −3 gets the next row numbers from m. After a failed
    ///    solve, a row with the first number −4 also gets `mark_occ_row(-1, false, 0)` and the next numbers. Then
    ///    s = max(m, n), and the loop stops with v136 = 1.
    /// 5. s = max(m, n). A failed solve or a result of 1 stops the loop. Else J gets the new side and the new
    ///    derivatives, and the user abort test (option 10040) can stop the function. The manager globals +132 is
    ///    never 2 in the port, thus the sticky abort flag does not change here.
    fn occurrence_removals(&mut self, s: &mut Subdiagram) -> Option<(bool, bool)> {
        let side = usize::try_from(s.side).expect("the side is not negative");
        let n = usize::try_from(s.n).expect("n is not negative");
        let mut j = Matrix::zeros(side, side);
        let mut limits = vec![0.0; n];
        self.subdiagram_derivatives(s, &mut j, &mut limits);
        let mut removed = false;
        loop {
            let excess = self.remove_overconstraining_equation(s, &j, 3, false);
            if excess <= 0 {
                return Some((removed, false));
            }
            let _ = self.jiggle_and_restart(s, 1.0, false);
            let failed = !self.solve_constraints(s, 2, true);
            if s.removed_occ_component {
                let mut m = 0;
                for at in s.construction_order() {
                    for k in 0..s.row_numbers(at).len() {
                        let x = s.row_numbers(at)[k];
                        if x == -1 || (x == -4 && !failed) {
                            continue;
                        }
                        if let (-4, RowAt::Matrix(index)) = (x, at) {
                            self.mark_occ_row(s, index, i32::try_from(k).unwrap_or(i32::MAX), false, 0);
                        }
                        s.row_numbers_mut(at)[k] = m;
                        m += 1;
                    }
                }
                s.m = m;
            } else {
                for index in (0..s.rows.len()).rev() {
                    let first = s.rows[index].numbers.first().copied();
                    if first == Some(-3) {
                        s.rows[index].set_row_numbers_from(s.m);
                        s.m += i32::try_from(s.rows[index].numbers.len()).unwrap_or(i32::MAX);
                    }
                    if failed && s.rows[index].numbers.first() == Some(&-4) {
                        self.mark_occ_row(s, index, -1, false, 0);
                        s.rows[index].set_row_numbers_from(s.m);
                        s.m += i32::try_from(s.rows[index].numbers.len()).unwrap_or(i32::MAX);
                    }
                }
                if failed {
                    s.side = s.m.max(s.n);
                    return Some((true, true));
                }
            }
            s.side = s.m.max(s.n);
            if failed || excess == 1 {
                return Some((true, failed));
            }
            let side = usize::try_from(s.side).expect("the side is not negative");
            j = Matrix::zeros(side, side);
            self.subdiagram_derivatives(s, &mut j, &mut limits);
            if self.user_abort(false) {
                return None;
            }
            removed = true;
        }
    }

    /// LABEL_180 of `solve_constraints(check, rank, count)` (0x766e70): `true` if the result of the caller stays.
    /// O(1) without the last command 4 or 7, else the cost of the solve.
    ///
    /// 1. `DCM2_idimension_system::apply_move_transforms(subdiagram)` ([`Self::subdiagram_move_transforms`] with
    ///    `true`). With the result `false`, the result of the caller stays.
    /// 2. Else `solve_constraints(0, false)`. After a success, each occurrence row (+312, `occ_row_solved`) and
    ///    `numerical_occs_solved` must be solved. The port makes no occurrence row (refer to `d_node_compute_row`).
    /// 3. `reset_move_transforms(subdiagram)` ([`Self::subdiagram_move_transforms`] with `false`) in the two
    ///    cases. The result is the result of step 2: with `false`, the caller gives the rows their numbers again, and
    ///    its result is 0.
    ///
    /// Measured with `gdb` in the wide models of the seeds 3142 and 4460 (size 30): one call with the last command 4
    /// and one entry of the model changes, which gives 1.
    ///
    /// # Panics
    ///
    /// As [`Self::subdiagram_move_transforms`] and [`Self::solve_constraints`].
    fn occurrence_move_transforms(&mut self, s: &mut Subdiagram) -> bool {
        if !self.subdiagram_move_transforms(s, true) {
            return true;
        }
        let solved = self.solve_constraints(s, 0, false) && self.numerical_occs_solved(s);
        self.subdiagram_move_transforms(s, false);
        solved
    }

    /// `DCM2_idimension_system::apply_move_transforms(subdiagram)` (0x763ca0) with `apply`, else
    /// `reset_move_transforms(subdiagram)` (0x763ea0). The result is `true` if an entry acted. O(e·n) in the entries
    /// of the model changes and the records.
    ///
    /// The two functions act only with the last command 4 or 7 of the system (+2800) and without t nodes
    /// ([`Self::use_t_nodes`]). Else the result is `false`. A flag of a `DCM2_auto_reset_flag` goes onto the node of
    /// each fixed neighbour record (the array +88, `set_flag_on_gnodes(flag, true, false, false)`). Each entry of the
    /// model changes (+2664) whose node has the flag acts, in the sequence of the arrays:
    ///
    /// - With the flags [`crate::system::move_evaluate::SHAPE_CHANGE`]: a spline or a conic gets its update, and a
    ///   node with no bit 7 of +488 gets `apply_shape_change` (slot 295).
    /// - Else the apply gives the node its move transform ([`Self::set_move_transform`]), and the reset gives it slot
    ///   241 (`reset_geometry_transform(false)`: [`Self::reset_transform`] with `false` for a geometry). Then
    ///   [`Self::solve_equivalences`] of the node.
    ///
    /// # Panics
    ///
    /// For an entry with a shape change: task B.3. And as [`Self::solve_equivalences`].
    fn subdiagram_move_transforms(&mut self, s: &Subdiagram, apply: bool) -> bool {
        let Some(p) = s.partition else {
            return false;
        };
        if !matches!(self.partitions[p].last_command, 4 | 7) || self.use_t_nodes(p) {
            return false;
        }
        let changes = self.partitions[p].model_changes.clone().unwrap_or_default();
        let mut acted = false;
        for (i, &g) in changes.nodes.iter().enumerate() {
            if !s.fixed.iter().any(|r| r.node == g) {
                continue;
            }
            assert!(
                changes.flags[i] != crate::system::move_evaluate::SHAPE_CHANGE,
                "the shape change of DCM2_idimension_system::apply_move_transforms (0x763ca0) or \
                 reset_move_transforms (0x763ea0) of a subdiagram comes with task B.3"
            );
            if apply {
                self.set_move_transform(g, &changes.transforms[i]);
            } else if !self.geometry(g).is_not_geometry() {
                self.reset_transform(g, false);
            }
            self.solve_equivalences(s, g);
            acted = true;
        }
        acted
    }

    /// `DCubed_dcm2_num_solv_helpers::DCM2_jiggled_collection(subdiagram)` (0x760f30) for the slice. O(n + m) and
    /// the cost of the jiggles.
    ///
    /// The collection jiggles ([`Self::jiggle`]) the drag partner of each member ([`Self::jiggle_drag_partner`]), and
    /// for a set the drag partners of its members first. Then it jiggles
    /// each frozen fixed neighbour (+140 = 1) that is a geometry, and the ends of each renormalised d node (slot 656, slot 82)
    /// in a rigid set. Its destructor (0x760b50, [`Self::reset_jiggled_collection`]) resets these nodes. The port has
    /// no renormalised d node (slot 82 of a `DCM2_directed_d_node` is also `false`). Slot 26 of a member that is not a set gives no list of set members. The jiggle of a frozen
    /// neighbour is from reading only: no scenario of the oracle has one.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::jiggle`].
    pub fn jiggled_collection(&mut self, s: &Subdiagram) -> JiggledCollection {
        let mut collection = JiggledCollection::new();
        for r in &s.g {
            // Slot 26 of a set gives its member list: each member, from the head, comes before the set.
            if self.geometry(r.node).type_bit & 0x0400_0380 != 0 {
                for m in self.set_members(r.node) {
                    self.jiggle_drag_partner(s, &mut collection, m);
                }
            }
            self.jiggle_drag_partner(s, &mut collection, r.node);
        }
        for r in &s.fixed {
            if !self.geometry(r.node).is_not_geometry() && self.g_nodes[r.node].fixed == FixedState::FROZEN {
                self.jiggle(s, &mut collection, r.node);
            }
        }
        collection
    }

    /// `DCM2_jiggled_collection::jiggle_drag_partner(g)` (0x760db0). O(n) in the fixed neighbours and the cost of
    /// the jiggle.
    ///
    /// The collection jiggles ([`Self::jiggle`]) the drag partner of `g` only if the partner is a point with the
    /// fixed state 0, its transform in the present state (`DCM2_geometry::transform`) is the identity
    /// (`am_i_identity` with 10ε and the linear accuracy), and it is a fixed neighbour of the subdiagram
    /// (`contains(partner, true, false)`).
    pub fn jiggle_drag_partner(&mut self, s: &Subdiagram, collection: &mut JiggledCollection, g: Id<GNode>) {
        let Some(partner) = self.drag_partner(g) else {
            return;
        };
        if self.geometry(partner).kind.0 != 0 || self.g_nodes[partner].fixed != FixedState::FIXED {
            return;
        }
        let r = &self.globals.resolutions;
        let t = self
            .geometry(partner)
            .slots
            .read(self.globals.apply_state, r.angular, r.relative);
        let identity = t.am_i_identity(r.relative, self.globals.linear_accuracy);
        if identity && s.fixed.iter().any(|x| x.node == partner) {
            self.jiggle(s, collection, partner);
        }
    }

    /// `DCM2_subdiagram::remove_dimensions(level, &count)` (0x75f870): m becomes 0. Each row of the list +304, in
    /// the order of the construction, that slot 624 keeps gets the next row numbers. Each other row gets −1, and the
    /// count increases. s (+164) becomes max(m, n). O(m).
    ///
    /// The result is `true` if slot 624 with the level i + 1 keeps a removed row. Slot 624 of the row classes is
    /// `pre_solve_constraints_row` (0x6cfe80), which calls slot 632 ([`Self::solve_constraints_row`]) with no level.
    /// Thus the result is `false`. Slot 632 of an equation row (`DCM2_equation_row::solve_constraints_row`,
    /// 0x6cfe90) gives the rigid flag (+232 bit 0) of its e node, which no e node of the port has (refer to
    /// [`Self::rigid_equation_variable`]). Thus an equation row goes.
    pub fn remove_dimensions(&self, s: &mut Subdiagram, level: i32) -> (bool, i32) {
        let _ = level;
        let equations = s.equations.clone();
        let removed = s.renumber_rows(|row| match row {
            RowRef::Matrix(row) => self.solve_constraints_row(row),
            RowRef::Equation(index) => self.e_nodes[equations[index]].equation.kind == EType::RIGID_LINEAR,
        });
        s.side = s.m.max(s.n);
        (false, removed)
    }

    /// `DCM2_subdiagram::solve_constraints(mode, check_occs)` (0x765850) for the modes 0, 1, and 2. The result is 1
    /// if the loop converged with the resolutions. O(levels · iterations · (m·k + n³)).
    ///
    /// 1. A subdiagram with no row gives 1. Else [`Self::initialise_accuracies_inline`]. Slot 2072 of each member is
    ///    empty.
    /// 2. With the modes 0 and 2, the Newton loop (`solve_constraints_newton`) runs one time, and again after a row
    ///    comes back. The mode 2 removes the rows with the number −3 (`~2`). With the mode 1, the
    ///    levels 0 thru 4 (the decompiled lines 320 to 390 and 1093 to 1096): each level adds its rows
    ///    ([`Self::occurrence_level_pass`]). A level that adds no row gives 1 with no solve. Else the Newton loop
    ///    solves the rows that are active, and a failure stops the levels with 0. The count of the small scales
    ///    (`v155`) continues from one level to the next.
    /// 3. Last, [`Self::unfix_parameters`].
    ///
    /// # Panics
    ///
    /// For a mode that is not 0 or 1, for a member of the type 4 (`a_regenerated_parametric`), and for the panics of
    /// the steps.
    pub fn solve_constraints(&mut self, s: &mut Subdiagram, mode: i32, check_occs: bool) -> bool {
        // The head of the row list +304: an equation row is also a row. Measured with `gdb` in the API model of
        // seed 4190: the pre-solve of a subdiagram with only the equation row of a circle computes its residual.
        if s.row_list_empty() {
            return true;
        }
        self.initialise_accuracies_inline(s);
        // The decompiled lines 212 to 222: slot 259 (`initialise_variable`) of each member, as `initialise_variables`.
        self.initialise_variables(s);
        assert!(
            (0..=2).contains(&mode),
            "solve_constraints (0x765850) with the mode {mode} comes with task N.4"
        );
        assert!(
            s.g.iter().all(|r| self.geometry(r.node).kind.0 != 4),
            "the regenerated parametrics of solve_constraints (0x765850) are not in the slice"
        );
        let mut small_scales = 0;
        let result = if mode != 1 {
            // A pass stops the loop at LABEL_101 (v157 = mode & ~2 is 0). A row that comes again (LABEL_231) jiggles,
            // and the do-while loop (v156 stays 0) solves again. The mode 2 also gives its mode to the removals.
            loop {
                match self.solve_constraints_newton(s, mode, check_occs, &mut small_scales) {
                    NewtonLevel::Solved => break true,
                    NewtonLevel::Failed => break false,
                    NewtonLevel::Again => {
                        let _ = self.jiggle_and_restart(s, 1.0, false);
                    }
                }
            }
        } else {
            // v156 is the level and v160 the flag of an added row. A row that comes again (LABEL_231) solves the
            // same level again, with v160 = `check_occs` (v159), after `jiggle_and_restart(1.0, false)`.
            let (mut result, mut level, mut carry) = (true, 0, false);
            while level <= 4 {
                let added = self.occurrence_level_pass(s, level) || carry;
                carry = false;
                level += 1;
                if !added {
                    continue;
                }
                match self.solve_constraints_newton(s, mode, check_occs, &mut small_scales) {
                    NewtonLevel::Solved => {}
                    NewtonLevel::Failed => {
                        result = false;
                        break;
                    }
                    NewtonLevel::Again => {
                        level -= 1;
                        carry = check_occs;
                        let _ = self.jiggle_and_restart(s, 1.0, false);
                    }
                }
            }
            result
        };
        let _ = self.unfix_parameters(s);
        result
    }

    /// The Newton loop of `solve_constraints(mode, check_occs)` (0x765850, the decompiled lines 391 to 1092) for one
    /// level. `small_scales` is the count `v155`. The result is the result `v69` of the level. O(iterations · (m·k +
    /// n³)).
    ///
    /// 1. s = max(m, n). The residuals r of s values, and the sum of squares q ([`Self::residuals`]).
    /// 2. Each iteration: if the strict test ([`Self::check_convergence`] with the resolutions) passes, and
    ///    [`Self::numerical_occs_solved`] or the test with (a_lin, a_ang) passes, the loop stops with success.
    ///    Else the Jacobian ([`Self::subdiagram_derivatives`]), the solve of `J_mn δ = −r` through the maths
    ///    adapter, the scale `f = min(1.1, limit_i / |δ_i|)` over each `|δ_i| > limit_i`, and `δ ← f·δ` if
    ///    `f < 1`. Then [`Self::check_step`], and the trial steps ([`Self::trial_steps`]). Then
    ///    [`Self::post_iteration_check`], and q becomes the new sum.
    /// 3. A failed solve, a failed `check_step`, or 20 rejected trial steps stop the loop, as do 40 iterations. Then
    ///    the strict test decides. With a mode that is not 0, the first three first call
    ///    `remove_overconstraining_equation(J, mode, true, null, &k)` ([`Self::remove_overconstraining_equation`]).
    ///    If it removes a row, the loop goes on: s = max(m, n), J and r get the new size,
    ///    [`Self::jiggle_and_restart`] with the factor 1.0, the new residuals, and the count of the iteration.
    /// 4. A scale f less than 1e-4 increments the count v155. If the count was 0, the iteration makes no step: it
    ///    calls [`Self::jiggle_and_restart`] with the factor 1.0, gets the new residuals, and counts the iteration.
    /// 5. On success with `check_occs`, [`Self::numerical_occs_solved`] decides.
    ///
    /// A singular tangent row has its own slots 528 (`reset_equations`, 0x6e3270, which clears the byte +70) and 320
    /// (`pre_iteration_check`, 0x6d3570, which can ask for new residuals). The other slots of the rows that the loop
    /// calls (520, 488, 528, 496, 544, 320, 336, 552, and 560) are empty for
    /// a `DCM2_dimension_row`, or give 0. The step data of `modify_geometries` goes only to slot 2000 of a node,
    /// which is the base `corrected_increment_on_freedom`.
    ///
    /// # Panics
    ///
    /// For the panics of the steps.
    fn solve_constraints_newton(
        &mut self,
        s: &mut Subdiagram,
        mode: i32,
        check_occs: bool,
        small_scales: &mut i32,
    ) -> NewtonLevel {
        s.side = s.m.max(s.n);
        let side = usize::try_from(s.side).expect("the side is not negative");
        let n = usize::try_from(s.n).expect("n is not negative");
        let mut j = Matrix::zeros(side, side);
        let mut r = vec![0.0; side];
        let mut delta = vec![0.0; n];
        let mut limits = vec![0.0; n];
        // Slot 528 of each row, from the head: `reset_equations` (0x6e3270) of a singular tangent row.
        for row in s.rows.iter().rev() {
            if let Some(st) = &row.singular {
                st.safe.set(false);
            }
        }
        let mut sum = self.residuals(s, &mut r);
        let mut iterations = 0;
        let converged = loop {
            if self.check_convergence(s, &r, true)
                && (self.numerical_occs_solved(s) || self.check_convergence(s, &r, false))
            {
                break true;
            }
            // Slot 320 of each row, from the head (decompiled lines 552 to 564): a singular tangent row that changes
            // its equation asks for new residuals.
            let mut again = false;
            for row in s.rows.iter().rev() {
                if row.singular.is_some() && self.singular_pre_iteration_check(s, row) {
                    again = true;
                }
            }
            if again {
                sum = self.residuals(s, &mut r);
            }
            self.subdiagram_derivatives(s, &mut j, &mut limits);
            let m = usize::try_from(s.m).expect("m is not negative");
            let mut jmn = Matrix::zeros(m, n);
            for row in 0..m {
                for column in 0..n {
                    *jmn.get_mut(row, column).expect("in J_mn") = j.get(row, column).expect("in J");
                }
            }
            // A failed solve, a failed `check_step`, and 20 rejected trial steps (LABEL_135) give `None`. The first
            // small scale also gives `None`, with `jiggled`.
            let mut jiggled = false;
            let step: Option<f64> = 'step: {
                self.solve_general_linear_line(jmn.rows(), jmn.cols());
                let outcome = maths_frustum_solve_general_linear(&jmn, &r[..m], &mut delta, None, None);
                self.note_maths_frustum(s, outcome.used_lapack);
                if !outcome.solved {
                    break 'step None;
                }
                let mut scale = SCALE_START;
                for (d, &limit) in delta.iter().zip(&limits) {
                    // `andpd`, then `comisd` with `jbe` (0x7662c2), then `divsd` and `minsd`.
                    let size = d.abs();
                    if !branch::jbe(size, limit) {
                        scale = minsd(limit / size, scale);
                    }
                }
                // Decompiled line 739: a scale less than 1e-4 increments v155. If v155 was 0, the step does not
                // occur (the decompiled lines 907 to 912).
                if !branch::jbe(SCALE_JIGGLE, scale) {
                    *small_scales += 1;
                    if *small_scales == 1 {
                        jiggled = true;
                        break 'step None;
                    }
                }
                if 1.0 > scale {
                    for d in &mut delta {
                        *d *= scale;
                    }
                }
                // LABEL_131: in the mode 0, slot 336 of the rows (v81) before `check_step`.
                let hit = mode == 0 && self.rows_hit_limit(s, &delta);
                if !self.check_step(s, &mut delta, true) {
                    break 'step None;
                }
                self.trial_steps(s, &mut delta, &mut r, sum, hit)
            };
            let Some(trial) = step else {
                if jiggled {
                    // The decompiled lines 907 to 931: `jiggle_and_restart(1.0, false)`, the new residuals, v155 =
                    // 1, slot 560 of each row (empty for the rows of the port), and the count of the iteration
                    // (LABEL_98). J and r keep their size.
                    let _ = self.jiggle_and_restart(s, 1.0, false);
                    sum = self.residuals(s, &mut r);
                    *small_scales = 1;
                    iterations += 1;
                    if iterations == MAX_ITERATIONS {
                        break self.check_convergence(s, &r, true);
                    }
                    continue;
                }
                // The decompiled lines 686 to 706 and 790 to 807: with a mode that is not 0,
                // `remove_overconstraining_equation(J, mode, true, null, &k)` (0x765490). A result that is more than
                // 0 gives s = max(m, n), the new sizes of the two matrices, `jiggle_and_restart(1.0, false)`, and the
                // new residuals. Then the loop counts the iteration (LABEL_93).
                if mode == 0 || self.remove_overconstraining_equation(s, &j, mode, true) <= 0 {
                    break self.check_convergence(s, &r, true);
                }
                s.side = s.m.max(s.n);
                let side = usize::try_from(s.side).expect("the side is not negative");
                j = Matrix::zeros(side, side);
                r = vec![0.0; side];
                let _ = self.jiggle_and_restart(s, 1.0, false);
                sum = self.residuals(s, &mut r);
                iterations += 1;
                if iterations == MAX_ITERATIONS {
                    break self.check_convergence(s, &r, true);
                }
                continue;
            };
            // The decompiled lines 870 to 889: a row that asks for new residuals in `post_iteration_check` gives the
            // residuals again (LABEL_245). Slot 68 of each row, the second test, is the base function of the rows of
            // the port.
            sum = if self.post_iteration_check(s, &delta, true, true) {
                self.residuals(s, &mut r)
            } else {
                trial
            };
            iterations += 1;
            if iterations == MAX_ITERATIONS {
                break self.check_convergence(s, &r, true);
            }
        };
        if !converged {
            return NewtonLevel::Failed;
        }
        if !check_occs {
            return NewtonLevel::Solved;
        }
        // LABEL_144: a v record that is not solved goes to LABEL_149.
        match self.numerical_occ_not_solved(s) {
            None => NewtonLevel::Solved,
            Some(v) if self.numerical_occ_add_again(s, v, mode) => NewtonLevel::Again,
            Some(_) => NewtonLevel::Failed,
        }
    }

    /// `DCM2_subdiagram::residuals(r)` (0x75e3e0): write the residual of each row and return the sum of squares.
    /// O(s + m·k).
    ///
    /// The vector becomes zero. Each row from the head of the list +304 with an active row number writes its
    /// residuals ([`Self::write_residual`]). The inequality rows of the list +328 come next, and the function does
    /// not read +372. The sum adds `r_i · r_i` to 0.0 in the order of the index.
    ///
    /// With a head of the type 6, each inequality row from the head with a count of rows (+64) of 0 or more writes its
    /// residual ([`Self::write_inequality_residual`]). With a head of the type 59, each linear inequality row with the
    /// count 0 or more and the byte +88. Slot 304 of a linear inequality row is `DCM2_equation_row::write_residual`
    /// ([`Self::write_linear_inequality_residual`]).
    pub fn residuals(&mut self, s: &Subdiagram, r: &mut [f64]) -> f64 {
        r.fill(0.0);
        self.write_main_residuals(s, r);
        // An inequality row that a tracker moved into the list +304 writes its residual in the walk of that list.
        for row in s.inequality_rows.iter().rev().filter(|row| row.moved_into_main()) {
            if row.linear {
                self.write_linear_inequality_residual(s, row, r);
            } else {
                self.write_inequality_residual(s, row, r);
            }
        }
        let head_linear = s.has_linear_inequality_rows();
        for row in s.inequality_rows.iter().rev().filter(|row| row.in_inequality_list()) {
            if row.num_rows < 0 || (head_linear && !row.included) {
                continue;
            }
            if row.linear {
                self.write_linear_inequality_residual(s, row, r);
            } else {
                self.write_inequality_residual(s, row, r);
            }
        }
        r.iter().fold(0.0, |sum, x| sum + x * x)
    }

    /// The residuals of the rows of the list +304 from its head in [`Self::residuals`]. O(m·k).
    fn write_main_residuals(&mut self, s: &Subdiagram, r: &mut [f64]) {
        for at in s.rows_from_head() {
            let row = match at {
                RowAt::Matrix(i) => &s.rows[i],
                RowAt::Equation(index) => {
                    self.write_equation_residual(s, index, r);
                    continue;
                }
            };
            if row.n_active_rows() == 0 {
                continue;
            }
            // The residual of a loop row can compute the dependee solver of its hub, which changes the copies.
            if row.loop_row.is_some() {
                self.loop_write_residual_with_solver(s, row, r);
                continue;
            }
            match &row.pp_on_l {
                Some(pp) => self.pp_on_l_write_residual(row, pp, r),
                None => self.write_residual(s, row, r),
            }
        }
    }

    /// `DCM2_equation_row::write_residual(r)` (slot 304, 0x71a6e0) of the equation row of the e record `index`, if
    /// the row has an active row number. O(t) in the terms.
    ///
    /// The `DCM2_nl_equation_row` has the same slot. The row gets `r[row] = scale · residual`. The residual of an
    /// angle equation (slot 153) that is a linear equation (slot 154) is
    /// [`Self::minimum_residual_in_angle_equation`]. Else it is `DCM2_e_node::residual(subdiagram)` (slot 83,
    /// 0x458120), which gives the second value of slot 84 ([`Self::e_residual`]): for a non-linear equation, the
    /// callback `equation_residual`, and 1.0 after a failure. The scale is [`Self::equation_residual_scaling`].
    ///
    /// # Panics
    ///
    /// Where [`Self::minimum_residual_in_angle_equation`] panics.
    fn write_equation_residual(&self, s: &Subdiagram, index: usize, r: &mut [f64]) {
        let Ok(row) = usize::try_from(s.nl_rows[index]) else {
            return;
        };
        let e = s.equations[index];
        let residual = if self.angle_equation(e) && self.e_nodes[e].equation.linear_equation() {
            self.minimum_residual_in_angle_equation(e)
        } else {
            self.e_residual(e).1
        };
        r[row] = self.equation_residual_scaling(s, e) * residual;
    }

    /// `DCM2_e_node::minimum_residual_in_angle_equation()` (0x45ad60): the residual r of slot 83 (refer to
    /// [`Self::e_residual`]), moved by whole turns of the angle terms. O(t²) in the terms.
    ///
    /// The terms of the stack (+240) are sorted by the absolute value of the cached coefficient c, the smallest
    /// first. An insertion sort keeps the stack order of equal values. Then each term of an angle freedom (cf slot
    /// 41: a public variable of the kind 1) with the period p = 2π·c and |r| > |0.5·p| changes r. With q = ⌊−r/p⌋,
    /// a = −r − p·q, and b = −r − (q + 1)·p, r becomes −b if |b| < |a|, else −a.
    ///
    /// # Panics
    ///
    /// For more than 35 terms: the original sorts them with its quicksort and a random pivot, which has no port (task
    /// B.2, angle variables).
    #[must_use]
    pub fn minimum_residual_in_angle_equation(&self, e: Id<crate::system::e_node::ENode>) -> f64 {
        let mut r = self.e_residual(e).1;
        let mut terms = self.e_nodes[e].terms.clone();
        assert!(
            terms.len() <= 35,
            "the quicksort of more than 35 terms in minimum_residual_in_angle_equation (0x45ad60) comes with task B.2 \
             (angle variables)"
        );
        for i in 1..terms.len() {
            let term = terms[i];
            let mut j = i;
            while j > 0 && terms[j - 1].value.abs() > term.value.abs() {
                terms[j] = terms[j - 1];
                j -= 1;
            }
            terms[j] = term;
        }
        for term in &terms {
            if !(self.is_public_variable(term.variable) && self.public_variable(term.variable).kind == 1) {
                continue;
            }
            let period = term.value * std::f64::consts::TAU;
            if r.abs() > (0.5 * period).abs() {
                let negated = -r;
                let q = (negated / period).floor();
                let a = negated - period * q;
                let b = negated - (q + 1.0) * period;
                r = if b.abs() < a.abs() { -b } else { -a };
            }
        }
        r
    }

    /// `DCM2_e_node::angle_equation()` (slot 153, 0x458c70): a linear expression (slot 155) with a term of an angle
    /// freedom (cf slot 41, `angle_freedom`: a public variable of the kind 1). A non-linear equation and an e node
    /// with no term give `false`. O(t).
    #[must_use]
    pub fn angle_equation(&self, e: Id<crate::system::e_node::ENode>) -> bool {
        let node = &self.e_nodes[e];
        node.equation.kind != EType::NON_LINEAR
            && node
                .terms
                .iter()
                .any(|t| self.is_public_variable(t.variable) && self.public_variable(t.variable).kind == 1)
    }

    /// `DCM2_equation_row::residual_scaling()` (slot 86, 0x71a790) of the row of `e`. O(t·n) in the terms and the
    /// records.
    ///
    /// The start value is the angle scale +400 of the subdiagram for an angle equation (slot 153), else 1.0
    /// (0xb883e8): the equation is not a rho equation (`rho_equation`, 0x45a030: no g node of the port is a rho
    /// variable, which would give +424). Then the first term of the stack (+240) whose g node is a variable (slot 310,
    /// `variable_g`) with a record (+296) multiplies the value by the scale +48 of its numeric geometry
    /// ([`super::subdiagram::NumericG::parameter_scale`]), the `mulsd` at 0x71a835.
    #[must_use]
    pub fn equation_residual_scaling(&self, s: &Subdiagram, e: Id<crate::system::e_node::ENode>) -> f64 {
        let start = if self.angle_equation(e) {
            s.scales.angle_scale()
        } else {
            1.0
        };
        let first = self.e_nodes[e].terms.iter().find_map(|t| {
            self.is_variable_g(t.variable)
                .then(|| s.g.iter().chain(&s.fixed).find(|r| r.node == t.variable))
                .flatten()
        });
        first.map_or(start, |r| start * r.parameter_scale)
    }

    /// `DCM2_dimension_row::write_residual(r)` (slot 304, 0x719da0) for the slice. O(k) in the components.
    ///
    /// A singular tangent row goes to its own slot 304 (0x71ad40, [`Self::write_singular_residual`]), a pattern row to
    /// slot 304 of 0xdea2e0 (0x71aa20, [`Self::write_pattern_residual`]), a midstar row to its slot 304 (0x71ceb0,
    /// [`Self::write_midstar_residual`]), a parametric row to its slot 304 (0x71b0d0,
    /// [`Self::parametric_write_residual`]), an equal direction row to its slot 304 (0x71da00,
    /// [`Self::equal_direction_write_residual`]), a parameter row to its slot 304 (0x71c9c0 or 0x71cd70,
    /// [`Self::parameter_write_residual`]), and a radius row to
    /// [`Self::write_radius_residual`]. For each component k with a row number of 0 or more: the target is the effective value of the d node (slot
    /// 156, with the circle root at +244, `row_effective_value`), because the circle root is a
    /// minimum-distance root. The measure is
    /// `dm_residual(g1, g2, data, k)`. The residual is `m − t`, and an angle (the effective type 1) wraps into
    /// `[−π, π]` and multiplies by S/(2π) (+400). Refer to [`row_residual`]. The reads of a part child in `dm_residual`
    /// go into the read log in the sequence of the original (`System::dm_residual_reads`).
    ///
    /// Measured with `gdb` in the generated CAD model of seed 344 (the stores at 0x719f54): the 12 residuals of the
    /// renormalised d nodes (vtable 0xdbbea0) have the target 0x3ff90b410d07f01d and the residuals 0x3f80517b658a2480,
    /// 0, 0xbf804fa881161680, 0x3cb0000000000000, and so on. The port gives the same bits.
    ///
    /// # Panics
    ///
    /// For an internal equal angle.
    ///
    /// The measures read the dimension data that slot 170 (`compute_dimension_data`) of the d node gives: for a
    /// renormalised d node, the data of the active member of its ring ([`System::dimension_data_owner`]), which can be
    /// the partner. Measured with `gdb` in the CAD model of the seed 19814 (size 30): a renormalised point-line
    /// DISTANCE that is not active has the roots 1 and 1, its active partner the roots 2 and 2, and `dm_residual`
    /// reads the partner (the residual is negated).
    ///
    /// A TANGENT whose data has a specified alignment goes to `write_fa_residual` (`fa_residual`, 0x4c00a0) before the other paths. A
    /// renormalised DIRECTED_DISTANCE with the byte +377 clear takes the component k of `directed_vector(true)`
    /// ([`System::d_directed_vector`]) as its target.
    pub fn write_residual(&self, s: &Subdiagram, row: &MatrixRow, r: &mut [f64]) {
        self.write_residual_of(s, row, r, false);
    }

    /// [`Self::write_residual`] of the row `row`, which is `min_row()` (0x6f2ef0) if `minimum` is set. For the minimum
    /// row, a minimum-distance root or the byte +377 takes `dm_minimum_residual` (0x3ed5b0, the squared distance of
    /// the two points, [`super::minimise::dm_minimum_residual`]) as the measure in place of `dm_residual`. The help
    /// point path writes the measure of `DCM2_dm_residual_distance` over it, thus it does not change. O(k) in the
    /// components.
    ///
    /// # Panics
    ///
    /// For an internal equal distance as the minimum row, and for the panics of [`Self::write_residual`].
    pub fn write_residual_of(&self, s: &Subdiagram, row: &MatrixRow, r: &mut [f64], minimum: bool) {
        if row.loop_row.is_some() {
            self.loop_write_residual(s, row, r);
            return;
        }
        if let Some(scale) = &row.scale {
            // `DCM2_scale_row::write_residual` (0x71c900): the residual of its row number is 0. The original writes
            // with no test of the number. A row that is not active writes before the vector, which the port skips.
            // `DCM2_pp_scale_row::write_residual` (0x71c920): `length(Q − P) − d` of the values (slot 50,
            // `value(true)`) of its two points P and Q, P read first, with d the distance of the construction.
            let value = scale.pp.map_or(0.0, |pp| {
                let view = self.bond_globals().view;
                let p = self.bond_geometry(pp.nodes[0]).value(&view);
                let q = self.bond_geometry(pp.nodes[1]).value(&view);
                (q - p).length() - pp.distance
            });
            if let Ok(number) = usize::try_from(row.numbers[0]) {
                r[number] = value;
            }
            return;
        }
        if row.singular.is_some() {
            self.write_singular_residual(s, row, r);
            return;
        }
        if row.pattern.is_some() {
            self.write_pattern_residual(s, row, r);
            return;
        }
        if row.midstar.is_some() {
            self.write_midstar_residual(row, r);
            return;
        }
        if let VNode::R(n) = row.d {
            self.write_radius_residual(s, row, n, r);
            return;
        }
        if row.parametric.is_some() {
            self.parametric_write_residual(s, row, r);
            return;
        }
        if row.curve_length.is_some() {
            self.curve_length_write_residual(row, r);
            return;
        }
        if Self::is_equal_curvature_row(row) {
            self.equal_curvature_write_residual(s, row, r);
            return;
        }
        if Self::is_equal_curvature_derivative_row(row) {
            self.equal_curvature_derivative_write_residual(s, row, r);
            return;
        }
        if Self::is_equal_vector_row(row) {
            self.equal_vector_write_residual(row, r);
            return;
        }
        if row.equal_derivative.is_some() {
            self.equal_direction_write_residual(s, row, r);
            return;
        }
        if row.parameter.is_some() {
            self.parameter_write_residual(s, row, r);
            return;
        }
        let d_id = row.d_node("DCM2_dimension_row::write_residual (0x719da0)");
        // Slot 170 of the d node (vtable +1360) before the loop: the reads of a renormalised d node. The measures read
        // the data that the slot gives: the data of the active member of the ring of a renormalised d node.
        self.compute_dimension_data_reads(d_id);
        let d = &self.d_nodes[d_id];
        let data = &self.d_nodes[self.dimension_data_owner(d_id)].data;
        if data.kind == ConstraintKind::TANGENT && data.flags & flags::ALIGNMENT_SPECIFIED != 0 {
            self.write_fa_residual(row, d_id, r);
            return;
        }
        let root = CircleRoot(d.circle_roots[1]);
        // v52 = v55 | is_min_dist_root: with the byte +377 (the pass 9 of `compute`), a help-point root takes the path
        // of a minimum-distance root.
        if !uses_node_target(root, s.flag_377) {
            self.write_help_point_residual(s, row, d_id, r);
            return;
        }
        // The minimum residual (`dm_minimum_residual`) is only for the row that is `min_row()` (0x6f2ef0), the head of
        // the list +336 (`Subdiagram::min_rows`). This function reads only the rows of the list +304.
        // The decompiled lines 197 thru 206: a renormalised d node (slot 82) of the type 43 (DIRECTED_DISTANCE) with
        // the byte +377 clear takes the component k of `directed_vector(true)` (slot 157) as the target.
        let directed = d.kind == ConstraintKind::DIRECTED_DISTANCE && self.d_renormalised(d_id) && !s.flag_377;
        if self.write_pattern_parallel_residual(s, row, d_id, r) {
            return;
        }
        let [g1, g2] = self.d_ends(d_id);
        let record = |g| Self::numeric_record(s, g).expect("each end of a row has a record");
        let v1 = self.numeric_geometry(record(g1)).value;
        let v2 = self.numeric_geometry(record(g2)).value;
        let res = &self.globals.resolutions;
        let internal = self.an_internal_equal_distance(d_id);
        for (k, &number) in row.numbers.iter().enumerate() {
            let Ok(number) = usize::try_from(number) else {
                continue;
            };
            let k = i32::try_from(k).unwrap_or(i32::MAX);
            let measure = if minimum {
                assert!(
                    !internal,
                    "the minimum row of write_residual (0x719da0) as an internal equal distance is not in the slice"
                );
                super::minimise::dm_minimum_residual(
                    crate::measure::residual::position(&v1),
                    crate::measure::residual::position(&v2),
                )
            } else {
                self.dm_residual_reads(data.kind, g1, g2);
                let curve = |first| self.curve_end_point(d_id, [g1, g2], first);
                dm_residual_with_curve(&v1, &v2, data.kind, data.roots[1], k, res.relative, curve)
            };
            let (measure, target) = if internal {
                self.internal_equal_distance_residual(d_id, [g1, g2], [&v1, &v2], measure)
            } else if directed {
                let v = self.d_directed_vector(d_id, true);
                (measure, RowTarget::DirectedVector(if k == 0 { v.x } else { v.y }))
            } else {
                assert!(
                    !self.an_internal_equal_dimension(d_id),
                    "the residual of an internal equal angle in write_residual (0x719da0) comes with task B.5"
                );
                (measure, RowTarget::Effective(self.row_effective_value(d_id, &v1, &v2)))
            };
            r[number] = row_residual(measure, target, s.scales.scales[0]);
        }
    }

    /// The point P(t) and P′(t) of the curve end of the d node `d` at its help parameter t, for `dm_residual` (0x3d3320)
    /// and `dm_derivatives` (0x3f48e0). `ends` gives the g nodes of the two ends, and `first` selects g1 (the dim end
    /// +32 of the data) as the curve. The other end is the other geometry. O(k) in the iterations of the projection.
    ///
    /// The original calls `DCM2_dim_end::dm_get_parameter(end, &t, curve, other, nr_info)` (0x392ea0, refer to
    /// [`dm_get_parameter`]) and ignores its result. Then slot 61 of the curve gives P and P′ at t in the present view.
    ///
    /// # Panics
    ///
    /// A spline uses `DCM2_spline::parametric_evaluator` (0x5dc540) with the side `DCM_PN_DEFAULT` (2), as the
    /// original passes it in `dm_derivatives`.
    ///
    /// # Panics
    ///
    /// For a curve that is not an ellipse or a spline (the evaluator of slot 61), and for the panics of
    /// [`dm_get_parameter`].
    pub(crate) fn curve_end_point(&self, d: Id<DNode>, ends: [Id<GNode>; 2], first: bool) -> CurvePoint {
        let (curve, other) = if first { (ends[0], ends[1]) } else { (ends[1], ends[0]) };
        let (curve, other) = (self.bond_geometry(curve), self.bond_geometry(other));
        let globals = self.bond_globals();
        let (_, t) = dm_get_parameter(&self.d_nodes[d].data, first, &curve, &other, &globals);
        let (point, first) = match curve.kind {
            GeometryKind::ELLIPSE => {
                let at = curve.slot_61_ellipse(&globals.view, t, true, globals.accuracy);
                (at.point, at.first)
            }
            GeometryKind::SPLINE => {
                let at = curve.spline_evaluator(&globals.view, t, true, PN_DEFAULT);
                (at.point, at.first)
            }
            kind => panic!("slot 61 of the curve type {kind} in dm_derivatives (0x3f48e0) comes with task B.3"),
        };
        CurvePoint {
            point,
            first,
            parameter: t,
        }
    }

    /// The target of one component of the dimension row of `d` in `write_residual` (0x719da0, the decompiled lines
    /// 203 to 219): the type v58 and the value v62 that slot 156 (`effective_value(&v58, &v62, null, null)`) writes.
    /// `v1` and `v2` are the values of the two ends. O(log n) in the renormalised d nodes.
    ///
    /// Before the call, the original writes v58 = 0 and v62 = −1.2345e66 for each component. A plain d node gives
    /// `DCM2_d_node::effective_value` (0x403810, [`d_node_effective_value`]). A renormalised d node gives
    /// [`System::renormalised_effective_written`]: if no member of its ring has the byte +320, the slot writes
    /// nothing, and the two start values stay. Then the type 1 (ANGLE) gives `angle_in_range(v62)`
    /// ([`RowTarget::resolve`]).
    pub(super) fn row_effective_value(&self, d: Id<DNode>, v1: &GeometryValue, v2: &GeometryValue) -> EffectiveValue {
        let node = &self.d_nodes[d];
        if !self.d_renormalised(d) {
            let root = CircleRoot(node.circle_roots[1]);
            return d_node_effective_value(&node.data, root, v1, v2, self.globals.resolutions.linear);
        }
        self.renormalised_effective_written(d).unwrap_or(EffectiveValue {
            kind: ConstraintKind(0),
            value: ROW_TARGET_START,
            valid: false,
        })
    }

    /// The residual of the row of a TANGENT `d` whose data has a specified alignment (the type 7 of the data with the
    /// bit 0x40 of +120): the first branch of the loop of `write_residual` (0x719da0, decompiled lines 110 thru 117).
    /// The first component with a row number of 0 or more gets `DCM2_derivatives::fa_residual(g1, g2, data)`
    /// (0x4c00a0, [`System::fa_residual`]) of the geometries of the two ends, and the function returns. O(k) in the
    /// components.
    fn write_fa_residual(&self, row: &MatrixRow, d_id: Id<DNode>, r: &mut [f64]) {
        let Some(number) = row.numbers.iter().find_map(|&n| usize::try_from(n).ok()) else {
            return;
        };
        let [g1, g2] = self.d_ends(d_id);
        let (b1, b2) = (self.bond_geometry(g1), self.bond_geometry(g2));
        r[number] = self.fa_residual(&b1, &b2, &self.d_nodes[self.dimension_data_owner(d_id)].data);
    }

    /// `DCM2_derivatives::fa_residual(g1, g2, data)` (0x4c00a0): the residual of a TANGENT with a specified alignment.
    /// A circle is the type 2 or 12. Two circles take `fa_circ_circ_residual(g1, g2)`. Else the line is the end that
    /// is not a circle (g1 if neither is a circle), and the result is `fa_line_circ_residual(line, other)`. O(1).
    ///
    /// - `fa_line_circ_residual(L, C)` (0x4bfb10): v = (c − p) × n, with n the direction of L (slot 52,
    ///   `line_direction(true, true)`), p the base point of L (slot 51), and c the centre of C (slot 169). With r the
    ///   radius of C (slot 54), the result is −(r + v) with the measured side (the bit 0x10 of +120), else v − r.
    /// - `fa_circ_circ_residual(C1, C2)` (0x4bfdc0): d = |c1 − c2|. The result is d − |r1 − r2| with the measured
    ///   side, else d − (r2 + r1).
    pub(crate) fn fa_residual(&self, g1: &BondGeometry, g2: &BondGeometry, data: &DimensionData) -> f64 {
        let view = self.bond_globals().view;
        let circle = |g: &BondGeometry| matches!(g.kind.0, 2 | 12);
        let side = data.flags & flags::MEASURED_SIDE != 0;
        let line_circ = |l: &BondGeometry, c: &BondGeometry| {
            let n = l.line_direction(&view, true, true);
            let p = l.line_base_point(&view);
            let centre = c.value(&view);
            let v = (centre - p).cross(n);
            let radius = c.radius(&view);
            if side { -(radius + v) } else { v - radius }
        };
        match (circle(g1), circle(g2)) {
            (true, true) => {
                let r1 = g1.radius(&view);
                let r2 = g2.radius(&view);
                let c2 = g2.value(&view);
                let d = (g1.value(&view) - c2).length();
                if side { d - (r1 - r2).abs() } else { d - (r2 + r1) }
            }
            (true, false) => line_circ(g2, g1),
            _ => line_circ(g1, g2),
        }
    }

    /// The residual of a dimension row of `d` with a help-point root (bit 6 of `circle_root(1)` set) and the byte +377
    /// clear: the path of `write_residual` (0x719da0) where `v52` is false. O(k) in the components.
    ///
    /// For each component k with a row number of 0 or more:
    ///
    /// 1. The target is `DCM2_dimension_data::value` (slot 170 of the d node), with no root.
    /// 2. The measure of `dm_residual` (LABEL_9) is not used. `DCM2_dm_residual_distance(&m, g1, g2, data, root,
    ///    &side, f)` ([`dm_residual_distance`]) gives m with the geometries of the two g nodes (+208), and f is
    ///    `use_hp_for_deriv_and_residual` or `solving_mode_localising` of the partition. If its result is false, the
    ///    measure is `DCM2_dm_measured_distance(root, g1, g2, true, data)`.
    /// 3. A side flag `false` sets the byte +378 of the subdiagram.
    /// 4. The residual is m − t (LABEL_12), with no wrap: the row is not an angle row (v58 = 0).
    ///
    /// # Panics
    ///
    /// For an internal equal distance or angle (an equal handler at +288): task N.3. Also for the panics of
    /// [`dm_residual_distance`] and `dm_measured_distance`.
    fn write_help_point_residual(&self, s: &Subdiagram, row: &MatrixRow, d_id: Id<DNode>, r: &mut [f64]) {
        let d = &self.d_nodes[d_id];
        assert!(
            !self.an_internal_equal_dimension(d_id),
            "the help-point residual of an internal equal distance or angle (write_residual, 0x719da0) comes with task \
             N.3"
        );
        let [g1, g2] = self.d_ends(d_id);
        let (b1, b2) = (self.bond_geometry(g1), self.bond_geometry(g2));
        let globals = self.bond_globals();
        let res = &self.globals.resolutions;
        let tol = PointTolerances {
            linear: res.linear,
            accuracy: globals.accuracy,
            prepare_undone: self.globals.prepare_undone,
            circle_help_points: globals.circle_help_points,
        };
        let localising =
            self.use_hp_for_deriv_and_residual(s, d_id) || self.solving_mode_localising(self.partition_of_d(d_id));
        let root = d.circle_roots[1];
        // The data of slot 170 (vtable +1360): the data of the active member of the ring of a renormalised d node.
        let data = &self.d_nodes[self.dimension_data_owner(d_id)].data;
        let target = data.value();
        for &number in &row.numbers {
            let Ok(number) = usize::try_from(number) else {
                continue;
            };
            // The measure of `dm_residual` is not used, but it reads a part child (measured with `gdb` in the CAD
            // model of the seed 15921, size 30: the direction, then the base point, before `gm_is_outside_circle`).
            self.dm_residual_reads(data.kind, g1, g2);
            let (ok, m, side) = dm_residual_distance(&b1, &b2, data, root, globals, tol, localising);
            let measure = if ok {
                m
            } else {
                dm_measured_distance(root, &b1, &b2, true, data, &globals.view, (res.linear, res.angular))
            };
            if !side {
                s.flag_378.set(true);
            }
            r[number] = row_residual(measure, RowTarget::DataValue(target), s.scales.scales[0]);
        }
    }

    /// The measure and the target of the row of an internal equal distance `d` in `write_residual` (0x719da0), with
    /// a minimum-distance root. `measure` is the result of `dm_residual`. O(1).
    ///
    /// 1. The target is slot 377 of the equal scalar (slot 274 of the d node, [`System::equal_scalar_size`]), not the
    ///    value of the dimension data. With the bit 0 of the byte +122 of the data, `DCM2_dm_factorisable_chirality`
    ///    can negate it. With an end that is a circle (the type bits 0x404) and ends that are not concentric, the radii
    ///    change it (refer to [`equal_distance_target`]).
    /// 2. If g1 and g2 are concentric (`DCM2_g_node::concentric`, 0x48d0f0), the measure of a circle and a point is
    ///    the radius with a sign (refer to [`equal_distance_concentric_measure`]).
    ///
    /// Measured with `gdb` (the store at 0x719f54): in `b4_equal_distance` (step 3), the target of the internal
    /// distance with the creation number 3 is 0x40083f07b357f684, the second value of `DCM2_equal_dist::sensible_value`
    /// (0x483de0), and the two residuals are 0x3fc205da3857a6f0 and 0. In `b4e_comsol_equal_lengths`, the targets are
    /// 0x4008ce664ccfff80 and 0x4004000000000001, and the residuals 0xbfc68b92e0ddcc30, 0, 0x3fe04d4dd6c6f0a0, and 0.
    /// The port gives the same bits.
    ///
    /// # Panics
    ///
    /// For the bit 0 of the byte +122 (`DCM2_dm_factorisable_chirality`) and for two concentric circles
    /// (`DCM2_dm_measured_distance`): task B.4.
    fn internal_equal_distance_residual(
        &self,
        d: Id<DNode>,
        g: [Id<GNode>; 2],
        values: [&GeometryValue; 2],
        measure: f64,
    ) -> (f64, RowTarget) {
        let node = &self.d_nodes[d];
        let root = CircleRoot(node.circle_roots[1]);
        assert!(
            node.data.flags & NEGATE_POINT_DISTANCE == 0,
            "DCM2_dm_factorisable_chirality in write_residual (0x719da0) of an internal equal distance comes with task \
             B.4"
        );
        let size = self.equal_scalar_size(
            self.equal_size_of_d(d)
                .expect("an internal distance has its equal size"),
        );
        let has_radius = g.map(|x| self.geometry(x).type_bit & CIRCLE_TYPE_BITS != 0);
        let concentric = self.concentric_classes(g[0], g[1]);
        // The decompiled lines 132 thru 162: slot 54 (`radius(true)`) of each end with a radius, g1 first.
        let radii = (root.is_minimum_distance() && (has_radius[0] || has_radius[1]) && !concentric).then(|| {
            let radius = |k: usize| {
                if has_radius[k] {
                    crate::measure::residual::radius(values[k])
                        .expect("an end with the type bits 0x404 in write_residual (0x719da0) has a radius")
                } else {
                    0.0
                }
            };
            (radius(0), radius(1))
        });
        let target = equal_distance_target(size, false, root, radii);
        let measure = if concentric {
            equal_distance_concentric_measure(root, values[0], values[1], measure, || {
                panic!(
                    "DCM2_dm_measured_distance of two concentric circles in write_residual (0x719da0) comes with task \
                     B.4"
                )
            })
        } else {
            measure
        };
        (measure, RowTarget::EqualDistance(target))
    }

    /// `DCM2_radius_row::write_residual(r)` (slot 304 of the vtable 0xde9250, 0x71a620): the first row number of the
    /// row gets slot 664 of the r node, `DCM2_r_node::residual(subdiagram)` (0x93ff90). O(1).
    ///
    /// For the types 3, 10, 11, and 35, the measure is `DCM2_dm_measured_radius` of the geometry of the node
    /// (`use_gnode`). The target is slot 158 of the r node (`effective_value`): the value of the dimension data of a
    /// plain r node (`r_effective_value`, 0x93e070), and the radius of the circle of the defining r node of a
    /// renormalise r node (0x93f750, [`Self::renormalise_effective_value`]). Refer to [`r_node_residual`]. The type 27
    /// (the step of a pattern) goes to [`Self::write_step_residual`].
    ///
    /// Measured with `gdb` in the CAD model 1567: the residual of the first Newton step of the original is
    /// −0.005862078431375095, the radius 0.5741379215686249 of the child circle minus the radius 0.58 of the parent
    /// circle. The radius freedom has the status 13 in `solve_numerically` (thus the tail of the hren list defines the
    /// radius) because `DCM2_subdiagram::resolve` of `seek_numerical` passified the hren node of the child
    /// ([`Self::radius_freedom_radius_resolved`]).
    ///
    /// # Panics
    ///
    /// For an r node of the types 0, 56 thru 59, and 73 thru 75 (the measures of slot 92 and of a type 24 node), for a
    /// row with no active row number, and for a renormalise r node of an ellipse. Each other type (LOCK_CENTRE, 33,
    /// for example) is the default case of the switch: the measure −1000000.0.
    pub fn write_radius_residual(&self, s: &Subdiagram, row: &MatrixRow, n: Id<RNode>, r: &mut [f64]) {
        let node = &self.r_nodes[n];
        if node.kind.0 == 27 {
            self.write_step_residual(s, row, n, r);
            return;
        }
        if node.kind == ConstraintKind::DISTANCE_SIZE_VALUE {
            // The case 0x27: slot 268 of the size of `use_gnode` (the size itself), then slot 377 (`size`). Slot 105
            // (`an_angle`) is `false`, thus no angle scale.
            let measure = self.equal_scalar_size(self.use_gnode(s, self.radius_bond_owner(n)));
            let residual = r_node_residual(node.kind, Some(measure), self.r_effective_value(n), false, 1.0);
            let number = usize::try_from(row.numbers[0]).expect("the radius row has an active row number");
            r[number] = residual;
            return;
        }
        // The types 0 (the measure of a type 24 node), 56 thru 59, and 73 thru 75 (slot 92) measure a value. The
        // default case of the switch keeps the start value −1000000.0 as the measure: LOCK_CENTRE (33), for example.
        assert!(
            !matches!(node.kind.0, 0 | 56..=59 | 73..=75),
            "DCM2_r_node::residual (0x93ff90) of the type {} is not in the slice",
            node.kind.0
        );
        if !matches!(node.kind.0, 3 | 10 | 11 | 35) {
            let target = self
                .renormalise_effective_value(n)
                .unwrap_or_else(|| self.r_effective_value(n));
            let circular = self.geometry(self.radius_bond_owner(n)).kind.0 == 17;
            let residual = r_node_residual(
                node.kind,
                None,
                target,
                r_node_an_angle(node.kind, circular),
                s.scales.scales[0],
            );
            let number = usize::try_from(row.numbers[0]).expect("the radius row has an active row number");
            r[number] = residual;
            return;
        }
        // `use_gnode` of the g node of the radius bond (+120, then +8 and +24): a split child after `split_position`,
        // or the node of the parent record after `remove_children` (decompiled 0x93f930 and 0xab0460).
        let owner = self.radius_bond_owner(n);
        let used = self.use_gnode(s, owner);
        let record =
            s.g.iter()
                .chain(&s.fixed)
                .find(|x| x.node == used)
                .expect("the geometry of a radius row has a record");
        let value = self.numeric_geometry(record).value;
        let circular = self.geometry(owner).kind.0 == 17;
        // Slot 158 (`effective_value`): the radius of the defining circle of a renormalise r node (0x93f750).
        let target = self
            .renormalise_effective_value(n)
            .unwrap_or_else(|| self.r_effective_value(n));
        let residual = r_node_residual(
            node.kind,
            measured_radius(node.kind, &value),
            target,
            r_node_an_angle(node.kind, circular),
            s.scales.scales[0],
        );
        let number = usize::try_from(row.numbers[0]).expect("the radius row has an active row number");
        r[number] = residual;
    }

    /// `DCM2_subdiagram::check_convergence(r, strict, flag)` (0x759e10). O(m·k).
    ///
    /// The tolerances are the resolutions (L, A·S/(2π)) with `strict`, and (a_lin, a_ang) without it. Each row
    /// with an active row number must be solved (slot 384, [`Self::row_solved`], [`Self::singular_row_solved`] for
    /// a singular tangent row, [`Self::pattern_row_solved`] for a pattern row, [`Self::midstar_row_solved`] for a
    /// midstar row, [`Self::equal_direction_row_solved`] for an equal direction row, or [`Self::parameter_row_solved`]
    /// for a parameter row). The slice has no inequality
    /// row,
    /// and slot 480 (`check_parameters`) gives 1 for the other row classes (0x6cf260) and
    /// [`Self::parametric_check_parameters`] for a parametric row (0x6d0470). With `strict`, each row of a
    /// tangent (type 7) with an end that is [`Self::circle_radius_pegged`] must also be solved with (a_lin, a_ang).
    ///
    /// A minimum (+356) also selects the resolutions, but only with a row in the list +344 of the dependence rows
    /// (`make_dependence_row`, the type 15 of `d_node_row`). Slot 384 of a dependence row (0x6cf6e0) gives `true`,
    /// and its row number is −1, thus the walk does not read it.
    ///
    /// The row of a linear equation (`DCM2_equation_row`) uses [`Self::equation_row_solved`]. The row of a
    /// non-linear equation (`DCM2_nl_equation_row`) has the slot 384 of `DCM2_parameter_row` (0x6cf4d0): `tol1 >
    /// |r|` (`comisd` with `seta`), with no accuracy factor. Measured with `gdb` in the `wide` model 18317: the
    /// residual 5.77e-15 of a non-linear row with a_lin 4.3e-15 is not solved, and the loop does one more step.
    #[must_use]
    pub fn check_convergence(&self, s: &Subdiagram, r: &[f64], strict: bool) -> bool {
        let res = &self.globals.resolutions;
        let (tol1, tol2) = if strict || (s.minimum && !s.dependence_rows.is_empty()) {
            (res.linear, res.angular * s.scales.scales[0])
        } else {
            (s.a_lin, s.a_ang)
        };
        if !self.main_rows_solved(s, r, tol1, tol2) {
            return false;
        }
        // Decompiled lines 45 thru 80 of 0x759e10: each inequality row of the list +328 from its head, with slot 10 of
        // the interface (`solved`) and the tolerances (a_lin, a_ang) for each test. The third argument of the
        // function is 0 for each caller, thus a row that is not in the matrix also gets the test.
        for row in s.inequality_rows.iter().rev().filter(|row| row.in_inequality_list()) {
            if !self.inequality_row_solved(row, r, s.a_lin) {
                return false;
            }
        }
        if !strict {
            return true;
        }
        self.pegged_rows_solved(s, r)
    }

    /// The rows of the list +304 in `check_convergence` (0x759e10) and in `constraints_satisfied` (0xad1090): each
    /// row with an active row number must be solved (slot 384 with `tol1` and `tol2`), and slot 480
    /// (`check_parameters`) of each row must give `true`. O(m·k).
    #[must_use]
    pub fn main_rows_solved(&self, s: &Subdiagram, r: &[f64], tol1: f64, tol2: f64) -> bool {
        for row in s.rows.iter().rev() {
            if row.n_active_rows() == 0 {
                continue;
            }
            if !self.matrix_row_solved(s, row, r, tol1, tol2) {
                return false;
            }
        }
        // Slot 480 of a parametric row (`check_parameters`, 0x6d0470) asks `in_arc` (0xacfb40) of its help parameters.
        for row in s.rows.iter().rev() {
            if let Some(p) = &row.parametric
                && !self.parametric_check_parameters(p)
            {
                return false;
            }
        }
        // The equation rows are in the same list. The test has no side effect, thus the order does not change the
        // result.
        for index in 0..s.equations.len() {
            let Ok(row) = usize::try_from(s.nl_rows[index]) else {
                continue;
            };
            // `process_for_compute` (0xac8e20) makes a `DCM2_nl_equation_row` (vtable 0xde9a98) for a non-linear
            // equation (slot 1248). Its slot 384 is 0x6cf4d0: `tol1 > |r|`, with no accuracy factor.
            if !self.equation_record_solved(s, index, row, r, tol1, tol2) {
                return false;
            }
        }
        // An inequality row that a tracker moved into the list +304: slot 384 with `tol1`.
        s.inequality_rows
            .iter()
            .rev()
            .filter(|row| row.moved_into_main())
            .all(|row| self.inequality_row_solved(row, r, tol1))
    }

    /// The strict end of `check_convergence` (0x759e10): the rows with a pegged circle end must also be solved with
    /// (a_lin, a_ang). O(m·k).
    fn pegged_rows_solved(&self, s: &Subdiagram, r: &[f64]) -> bool {
        // The rows with a d node (slot 656, `my_dnode`: null for a radius row, a singular tangent row, and a pattern
        // row) of the type 7 with a pegged circle end must also be solved with (a_lin, a_ang).
        for row in s.rows.iter().rev() {
            let VNode::D(d) = row.d else {
                continue;
            };
            if row.singular.is_some() || row.pattern.is_some() || row.scale.is_some() || row.loop_row.is_some() {
                continue;
            }
            if self.d_nodes[d].kind.0 != 7 {
                continue;
            }
            let [g1, g2] = self.d_ends(d);
            let pegged = self.circle_radius_pegged(s, g1) || self.circle_radius_pegged(s, g2);
            let solved = |tol1, tol2| match &row.parametric {
                Some(p) => self.parametric_row_solved(row, p, r, tol1, tol2),
                None => self.row_solved(row, r, tol1, tol2),
            };
            if pegged && !solved(s.a_lin, s.a_ang) {
                return false;
            }
        }
        true
    }

    /// Slot 384 (`solved(r, tol1, tol2)`) of the matrix row `row` of each class of the port. O(k) in the components.
    #[must_use]
    pub fn matrix_row_solved(&self, s: &Subdiagram, row: &MatrixRow, r: &[f64], tol1: f64, tol2: f64) -> bool {
        if let Some(p) = &row.parametric {
            self.parametric_row_solved(row, p, r, tol1, tol2)
        } else if row.curve_length.is_some() {
            Self::curve_length_row_solved(row, r, tol1)
        } else if row.loop_row.is_some() {
            self.loop_row_solved(s, row, r, tol1)
        } else if row.scale.is_some() {
            // The base `DCM2_matrix_row::solved` (0x6cf380): each active residual with |r| more than tol1 (`ja`, thus
            // a NaN is solved) gives `false`.
            row.numbers
                .iter()
                .filter_map(|&x| usize::try_from(x).ok())
                .all(|x| r[x].abs() <= tol1 || r[x].is_nan())
        } else if row.singular.is_some() {
            self.singular_row_solved(s, row, r, tol1, tol2)
        } else if row.pattern.is_some() {
            self.pattern_row_solved(s, row, r, tol1, tol2)
        } else if row.midstar.is_some() {
            Self::midstar_row_solved(row, r, tol1)
        } else if Self::is_equal_curvature_row(row) {
            self.equal_curvature_row_solved(s, row, r, tol1)
        } else if Self::is_equal_curvature_derivative_row(row) {
            self.equal_curvature_derivative_row_solved(s, row, r, tol1)
        } else if Self::is_equal_vector_row(row) {
            Self::equal_vector_row_solved(row, r, tol1)
        } else if row.equal_derivative.is_some() {
            Self::equal_direction_row_solved(row, r, tol2)
        } else if row.parameter.is_some() {
            Self::parameter_row_solved(row, r, tol1)
        } else {
            self.row_solved(row, r, tol1, tol2)
        }
    }

    /// Slot 384 (`solved(r, tol1, tol2)`) of the equation row of the e record `index` with the row number `number`:
    /// a `DCM2_nl_equation_row` (vtable 0xde9a98) has the slot 0x6cf4d0, `tol1 > |r|`, and a `DCM2_equation_row` has
    /// [`Self::equation_row_solved`]. O(t) in the terms.
    #[must_use]
    pub fn equation_record_solved(
        &self,
        s: &Subdiagram,
        index: usize,
        number: usize,
        r: &[f64],
        tol1: f64,
        tol2: f64,
    ) -> bool {
        let e = s.equations[index];
        if self.e_nodes[e].equation.kind == crate::system::e_node::EType::NON_LINEAR {
            tol1 > r[number].abs()
        } else {
            self.equation_row_solved(e, r[number], tol1, tol2)
        }
    }

    /// Slot 384 (`solved(r, tol1, tol2)`) of a row. O(k) in the components.
    ///
    /// - A `DCM2_dimension_row` (0x6cf3e0): [`dimension_row_solved`] with the angle test of `angle(false)`.
    /// - A radius row (`DCM2_radius_row::solved`, 0x6cf480): `tol1 > |r|` for the first row number (`comisd` with
    ///   `setnbe`, thus a NaN is not solved). The type 46 multiplies `tol1` by the scale +48 of the numeric geometry.
    ///
    /// # Panics
    ///
    /// For a radius row of the type 46.
    #[must_use]
    pub fn row_solved(&self, row: &MatrixRow, r: &[f64], tol1: f64, tol2: f64) -> bool {
        assert!(
            row.singular.is_none(),
            "row_solved of a singular tangent row: use singular_row_solved (0x6cf540)"
        );
        assert!(
            row.pattern.is_none(),
            "row_solved of a pattern row: use pattern_row_solved (0x6d1140)"
        );
        match row.d {
            VNode::D(d) => dimension_row_solved(r, &row.numbers, tol1, tol2, d_node_angle(self.d_nodes[d].kind, false)),
            VNode::R(n) => {
                assert!(
                    self.r_nodes[n].kind.0 != 46,
                    "DCM2_radius_row::solved (0x6cf480) of the type 46 is not in the slice"
                );
                let number = usize::try_from(row.numbers[0]).expect("the radius row has an active row number");
                tol1 > r[number].abs()
            }
        }
    }

    /// `DCM2_equation_row::solved(r, tol1, tol2)` (slot 384, 0x6d10b0) for the residual `residual` of the row of
    /// `e`: `f·t > |residual|` with f = [`Self::accuracy_factor`] and t = `tol2` if [`Self::solve_to_machine`], else
    /// `tol1`. The compare is `comisd` with `seta`, thus a NaN is not solved. O(t) in the terms.
    #[must_use]
    pub fn equation_row_solved(
        &self,
        e: Id<crate::system::e_node::ENode>,
        residual: f64,
        tol1: f64,
        tol2: f64,
    ) -> bool {
        let factor = self.accuracy_factor(e);
        let tolerance = if self.solve_to_machine(e) {
            factor * tol2
        } else {
            factor * tol1
        };
        tolerance > residual.abs()
    }

    /// `DCM2_subdiagram::circle_radius_pegged(g)` (0x759a40): a circle (type 2) that does not allow a zero radius
    /// (slot 472, [`Self::allow_zero_radius`]), with a record (g node +296) of 3 components, the fixed type 4 for the
    /// radius, and a radius less than `(L + L) · 1.1`. The tests are in this order, thus each circle asks
    /// `allow_zero_radius`. O(n) in the records.
    #[must_use]
    pub fn circle_radius_pegged(&self, s: &Subdiagram, g: Id<GNode>) -> bool {
        if self.geometry(g).kind.0 != 2 || self.allow_zero_radius(g) {
            return false;
        }
        let Some(record) = s.g.iter().chain(&s.fixed).find(|x| x.node == g) else {
            return false;
        };
        let l = self.globals.resolutions.linear;
        record.fixed.len() == 3 && record.fixed[2] == 4 && (l + l) * 1.1 > self.circle_radius(g, true)
    }

    /// `DCM2_subdiagram::check_step(δ, flag)` (0x75deb0): the bounds of the variables and the limits of the rows.
    /// The result is `false` if the factor is less than 10ε. O(n + m).
    ///
    /// The factor starts at 2.0. A member with no children and no t parametric (slot 2352) can give a factor at a
    /// bound of a variable. A free component with a negative step and a minimum (`variable_has_minimum`) gives
    /// `minsd(variable_restriction, f)` ([`Self::variable_restriction`]). A positive step with a maximum
    /// (`variable_has_maximum`) gives `minsd((maximum − value) / δ, f)`, but no node of the slice has a maximum. Each
    /// row from the head gives its limit (slot 344): 2.0 for a dimension row and a radius row (0x6cf2d0), and
    /// [`Self::parametric_check_step`] for a parametric row. If the factor is less than 1, δ gets the factor.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::variable_has_minimum`] and [`Self::variable_has_maximum`].
    pub fn check_step(&self, s: &Subdiagram, delta: &mut [f64], flag: bool) -> bool {
        let mut scale = 2.0;
        for r in &s.g {
            if r.children != 0 {
                continue;
            }
            // Slot 294 (`t_parametric`, 0x2776a0) gives 0 for each node of the port: only a t node overrides it.
            for c in 0..self.subdiagram_n_freedoms(s, r.node) {
                if r.fixed_type(c) != 0 {
                    continue;
                }
                let column = usize::try_from(r.comp(c)).expect("a free component has a column");
                let step = delta[column];
                // `comisd` with `jbe` (0x75dfb5): the minimum only for a negative step, the maximum only for a
                // positive step.
                if step < 0.0 {
                    if let Some((value, minimum)) = self.variable_has_minimum(r, c) {
                        let restriction = self.variable_restriction(value, step, minimum, r, flag);
                        scale = minsd(restriction, scale);
                    }
                } else if step > 0.0 {
                    if let Some((value, maximum)) = self.variable_has_maximum(r.node, c) {
                        scale = minsd((maximum - value) / step, scale);
                    }
                }
            }
        }
        for row in s.rows.iter().rev() {
            let limit = match &row.parametric {
                Some(p) => self.parametric_check_step(s, p, delta),
                None => ROW_STEP_LIMIT,
            };
            scale = minsd(limit, scale);
        }
        // `comisd 10ε, f` with `ja` (0x75e077): a NaN factor does not fail.
        if self.globals.resolutions.relative > scale {
            return false;
        }
        if 1.0 > scale {
            for d in delta.iter_mut() {
                *d *= scale;
            }
        }
        true
    }

    /// `DCM2_subdiagram::variable_restriction(value, δ, minimum, bounded, g, flag)` (0x75dc60) for the record `r` of
    /// the node g. The result is the largest factor of a negative step δ. O(1).
    ///
    /// `bounded` is the flag of `variable_has_minimum`, which only a circle radius and an ellipse radius set (the
    /// types 2 and 3).
    ///
    /// With `bounded`: `v = value + δ`. Without `flag`, a circle (the types 2 and 12) that can have a zero radius
    /// (slot 472, [`Self::allow_zero_radius`], asked only in this case) with the linear accuracy a (g2 globals +88)
    /// more than `|v|` (`comisd` with `ja` at 0x75dd78, thus a NaN goes on) gives `(a − value) / δ` (LABEL_8). Else
    /// the result is 1.0 unless `(L + L) · 1.01 > v` (`ja` at 0x75dca6, thus a NaN gives 1.0). Then, if `1.01 · 10L ≤
    /// value` (`jbe` at 0x75dd98, also for a NaN), the result is `((10L − value) · 0.8) / δ`. Else it is `(L + L −
    /// value) / δ`.
    ///
    /// Without `bounded`: a node that is not a scalable set of the type 7 and not an anisotropically scalable set
    /// (slot 117, the types 8 and 9) gives `(minimum − value) / δ` (LABEL_8). Else s is the angle scale of the
    /// record (+40) for the type 7, and the scale of the record (+80) for the types 8 and 9. t is 1000·minimum if
    /// `1.01 · 1000 · minimum < value` (`cmpltsd` and `blendvpd`, thus a NaN gives the minimum), else the minimum. The
    /// result is `(t / value − 1) · s / δ` if `t > (δ / s + 1) · value`, else 1.0.
    #[must_use]
    pub fn variable_restriction(&self, value: f64, delta: f64, minimum: f64, r: &NumericG, flag: bool) -> f64 {
        let g = r.node;
        let kind = self.geometry(g).kind.0;
        if !matches!(kind, 2 | 3) {
            let scale = match kind {
                7 => r.angle_scale,
                8 | 9 => r.scale_scale,
                _ => return (minimum - value) / delta,
            };
            let thousand = 1000.0 * minimum;
            let t = if 1.01 * thousand < value { thousand } else { minimum };
            return if t > (delta / scale + 1.0) * value {
                (t / value - 1.0) * scale / delta
            } else {
                1.0
            };
        }
        let l = self.globals.resolutions.linear;
        let twice = l + l;
        let v = value + delta;
        if !flag && matches!(self.geometry(g).kind.0, 2 | 12) && self.allow_zero_radius(g) {
            let accuracy = self.globals.linear_accuracy;
            if accuracy > v.abs() {
                return (accuracy - value) / delta;
            }
        }
        if branch::jbe(twice * 1.01, v) {
            return 1.0;
        }
        let ten = l * 10.0;
        if branch::jbe(1.01 * ten, value) {
            (ten - value) * 0.8 / delta
        } else {
            (twice - value) / delta
        }
    }

    /// `DCM2_subdiagram::post_iteration_check(δ, skip, flag)` (0x75d8a0). The result is `true` if a row or a
    /// circle asks for new residuals. O(n + m).
    ///
    /// With `skip`, the function only calls slot 328 of each row, which gives 0 for a `DCM2_dimension_row`
    /// (0x6cf250). Without `skip`, each free component of each member with no children goes to the bound tests
    /// ([`Self::radius_bounds`]), and a circle that it inverts asks for new residuals. Then, in the two modes, slot
    /// 328 of each row runs: a singular tangent row gives `singular_post_iteration_check` (0x6e30a0), a parametric
    /// row [`Self::parametric_post_iteration_check`], and an equal curvature row or an equal curvature derivative row
    /// [`Self::equal_curvature_rows_recalculate_scales`] (0x6dc9e0, 0x6dcbb0).
    ///
    /// # Panics
    ///
    /// Without `skip`, for the panics of [`Self::radius_bounds`].
    #[must_use]
    pub fn post_iteration_check(&mut self, s: &mut Subdiagram, delta: &[f64], skip: bool, flag: bool) -> bool {
        let inverted = !skip && self.radius_bounds(s);
        // Slot 328 of each row, from the head (LABEL_26): a singular tangent row, a parametric row, and an equal
        // curvature row can ask for new residuals.
        let mut again = inverted;
        for index in (0..s.rows.len()).rev() {
            let asks = if s.rows[index].parametric.is_some() {
                self.parametric_post_iteration_check(s, index, delta, flag)
            } else if s.rows[index].equal_derivative.is_some() {
                self.equal_curvature_rows_recalculate_scales(s, index)
            } else {
                s.rows[index].singular.is_some() && self.singular_post_iteration_check(&s.rows[index])
            };
            again |= asks;
        }
        again
    }

    /// The bound tests of `post_iteration_check` (0x75d8a0, the decompiled lines 48 to 151). O(n) in the members and
    /// their components.
    ///
    /// For each record with no children (+60), from the record 0, and each free component from 0, the function calls
    /// `variable_has_minimum` ([`Self::variable_has_minimum`]) and then `variable_has_maximum`
    /// ([`Self::variable_has_maximum`]). Thus a circle radius asks `allow_zero_radius` (slot 472) at this point, which
    /// can call the frustum function `circle_allow_zero_radius`.
    ///
    /// 1. A minimum with the flag set (the radius of a circle, the radii of an ellipse): a free value less than
    ///    (L + L)·1.1 (`comisd` with `ja`) goes to `DCM2_invert_circle(g, false)` ([`Self::invert_circle`]) if the
    ///    record is a circle (the types 2 and 12) with the byte +68 clear. An inversion sets the byte, and the result
    ///    is `true`. Else the component gets the fixed type 4 (`DCM2_numeric_g::set_fixed`, 0x74d4b0), and the object
    ///    of slot 3 of a last chance ([`Subdiagram::removed_components`]) gets the component of the record whose
    ///    radius the record shares (+112), or of the record itself.
    /// 2. Else, for a type that is not 7 and with the base slot 117 (`any_kind_of_anisotropically_scalable_set`,
    ///    which each node of the port has): a minimum without the flag that is not less than the value, or a maximum
    ///    that is not more than the value, gives the fixed type 4. The two functions give no such bound in the slice.
    ///
    /// Measured with `gdb` in the generated CAD models 29671 and 10907 (single sessions with breakpoints at
    /// `DCM2_invert_circle` and `toggle_inversion_flag`): the last chance of the original calls `DCM2_invert_circle`
    /// from this function 40 and 28 times, `can_be_inverted` gives `false` each time, and the radius gets the fixed
    /// type 4.
    ///
    /// # Panics
    ///
    /// For a maximum, and for the panics of the two bound functions and of [`Self::invert_circle`].
    pub fn radius_bounds(&mut self, s: &mut Subdiagram) -> bool {
        let l = self.globals.resolutions.linear;
        let bound = (l + l) * 1.1;
        let mut inverted = false;
        for i in 0..s.g.len() {
            if s.g[i].children != 0 {
                continue;
            }
            let node = s.g[i].node;
            for c in 0..self.subdiagram_n_freedoms(s, node) {
                if s.g[i].fixed_type(c) != 0 {
                    continue;
                }
                let minimum = self.variable_has_minimum(&s.g[i], c);
                let maximum = self.variable_has_maximum(node, c);
                // A scale minimum of a set (the types 7 thru 9) has no `bounded` flag. The original then tests a
                // node that is not a set of the type 7 and not an anisotropically scalable set (slot 117), thus a set
                // changes nothing.
                if matches!(self.geometry(node).kind.0, 7..=9) {
                    continue;
                }
                if let Some((value, _)) = minimum {
                    // `comisd (L + L)·1.1, value` with `jbe` (0x75d957): a NaN does not fix the component.
                    if branch::jbe(bound, value) {
                        continue;
                    }
                    let circle = matches!(self.geometry(node).kind.0, 2 | 12);
                    if circle && !s.g[i].inverted && self.invert_circle(node, false) {
                        s.g[i].inverted = true;
                        inverted = true;
                        continue;
                    }
                    // `set_fixed` (0x74d4b0) writes nothing for a component outside the record (the count +48).
                    if let Some(fixed) = s.g[i].fixed.get_mut(c) {
                        *fixed = 4;
                    }
                    let owner = match s.g[i].radius_to {
                        0 => node,
                        index => s.record(super::children::index_record(index)).node,
                    };
                    if let Some(removed) = s.removed_components.as_mut() {
                        removed.add(owner, c);
                    }
                } else if let Some((value, max)) = maximum {
                    // `v34 >= v36` as `comisd` with `jb`: a NaN does not fix the component.
                    assert!(
                        branch::jb(value, max),
                        "set_fixed (4) of a maximum in post_iteration_check (0x75d8a0) is not in the slice"
                    );
                }
            }
        }
        inverted
    }

    /// `DCM2_subdiagram::numerical_occs_solved(null, null, false)` (0x760670): `true` if each overconstrained
    /// row is satisfied. O(m) and the cost of the satisfied tests.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::numerical_occ_not_solved`].
    #[must_use]
    pub fn numerical_occs_solved(&self, s: &Subdiagram) -> bool {
        self.numerical_occ_not_solved(s).is_none()
    }

    /// `DCM2_subdiagram::numerical_occs_solved(&v, null, false)` (0x760670): the index of the first v record whose
    /// removed rows are not satisfied, or `None`. O(m) and the cost of the satisfied tests.
    ///
    /// The subdiagram has no occurrence row (+312), thus the part 0x75fbe0 runs. For each v record from the record
    /// 0: in the diagnostic mode (+177), a record whose row has a number below −1 (`contains_occ`, 0x6d5320) asks
    /// its d node. Out of the diagnostic mode, a record with no singular tangent iq (+64) and a row with the status 0
    /// asks it. The d node (slot 3, then slot 65) is not solved if slot 107 (`satisfied(0, 0, 0)`,
    /// [`Self::d_node_satisfied`]) is `false`. An r node (slot 7, then slot 67, which gives the node itself) is not
    /// solved if its slot 107 ([`Self::r_node_satisfied`]) is `false`. A satisfied PARAMETER_VALUE (46) is not solved if
    /// [`Self::parameter_bond_satisfied`] gives `false`.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::parameter_bond_satisfied`], [`Self::d_node_satisfied`], and
    /// [`Self::r_node_satisfied`].
    #[must_use]
    pub fn numerical_occ_not_solved(&self, s: &Subdiagram) -> Option<usize> {
        for (i, v) in s.v.iter().enumerate() {
            let asks = if s.diagnostic {
                s.row_of_record(i)
                    .is_some_and(|row| s.rows[row].numbers.iter().any(|&x| x < -1))
            } else {
                v.singular_iq.is_none() && v.any_status_equal(0)
            };
            if !asks {
                continue;
            }
            let d = match v.node {
                VNode::D(d) => d,
                // Slot 3 (`a_d_node`) of an r node is false and slot 7 (`an_r_node`, 0xb85550) is true. Slot 67 of
                // each r node class is `DCM2_r_node::actual_r_node` (0x93de10), which gives the node itself. Then
                // slot 107 of the r node decides (measured in the vtables of the seven r node classes).
                VNode::R(r) => {
                    if !self.r_node_satisfied(r) {
                        return Some(i);
                    }
                    continue;
                }
            };
            if !self.d_node_satisfied(d) || (self.d_nodes[d].kind.0 == 46 && !self.parameter_bond_satisfied(s, d)) {
                return Some(i);
            }
        }
        None
    }

    /// `DCM2_subdiagram::parameter_bond_satisfied(d)` (0x75fb20) of the PARAMETER_VALUE `d` in the subdiagram `s`.
    /// O(m·k) in the rows and their numeric parameters.
    ///
    /// The p node P of the g node G of the first bond h of `d` (`DCM2_g_node::parameter_node(h)`) decides. A p node
    /// that is not fixed (+248 is not 0), or whose bond (+112) has a d node T that is not a TANGENT (the type 7), gives
    /// `true`. Else, with t the value of P (`DCM2_p_node::parameter_value`, `p_node_parameter_value`), each row of
    /// the list +304 from the head whose first row number is 0 or more and whose d node (slot 656, `my_dnode`) is T
    /// gets `DCM2_matrix_row::parameter_value_at(G, t)` (0x6de7c0): each numeric parameter of the row (slot 216 and
    /// slot 224) on the geometry of G (+64) must have a value v with `parameter_values_equal(v, t)` (slot 85 of the
    /// geometry). The first such parameter that is not equal gives `false`.
    ///
    /// Measured with `gdb` in the wide model of the seed 10020 (size 30): five calls, each with one call of
    /// `parameter_value_at`.
    ///
    /// # Panics
    ///
    /// For no p node (the original reads +248 of null), and as `parameter_values_equal` (task B.3 for a geometry
    /// that is not an ellipse, a spline, or a conic).
    #[must_use]
    pub fn parameter_bond_satisfied(&self, s: &Subdiagram, d: Id<DNode>) -> bool {
        let h = self.d_nodes[d].bonds[0];
        let g = self.bonds[h].g_node;
        let p = self
            .parameter_node_of_bond(g, h)
            .expect("the first bond of a PARAMETER_VALUE in parameter_bond_satisfied (0x75fb20) has its p node");
        let node = &self.p_nodes.nodes[p];
        let tangent = self.bonds[node.bond].d_node;
        if node.fixed != crate::system::nodes::FixedState::FIXED
            || self.d_nodes[tangent].kind != ConstraintKind::TANGENT
        {
            return true;
        }
        let t = self.p_node_parameter_value(p);
        s.rows.iter().rev().all(|row| {
            let of_tangent = row.numbers.first().is_some_and(|&x| x >= 0)
                && row.singular.is_none()
                && row.pattern.is_none()
                && row.scale.is_none()
                && row.loop_row.is_none()
                && row.d == VNode::D(tangent);
            !of_tangent
                || row
                    .numeric_parameters()
                    .iter()
                    .filter(|q| q.g == g)
                    .all(|q| self.parameter_values_equal(g, q.numeric.value, t))
        })
    }

    /// The occurrence path of the Newton loop of `solve_constraints(mode, true)` (0x765850, LABEL_149 thru
    /// LABEL_231) for the v record `v` that [`Self::numerical_occ_not_solved`] gives. The result is `true` if the
    /// function adds a row again. O(m).
    ///
    /// The row of the record (+8) must have a number −2 or −3 (`(x + 3)` as unsigned is not more than 1). Else the
    /// result is `false` (LABEL_253). Without the byte +145, the row gets the next row numbers from m, m increases
    /// by its count, and the row gets the byte +69. With the byte +145, m becomes 0, and each row in the order of
    /// the construction renumbers its numbers that are not −1: a number `~mode` stays, except in the row of the
    /// record, which gets the byte +69 and a new number. Each other number that is not −4 gets the next number.
    ///
    /// # Panics
    ///
    /// For a record with no row.
    pub fn numerical_occ_add_again(&self, s: &mut Subdiagram, v: usize, mode: i32) -> bool {
        let index = s
            .row_of_record(v)
            .expect("the v record of an occurrence of numerical_occs_solved (0x75fbe0) has a matrix row");
        // `(x + 3)` as unsigned not more than 1 (the decompiled line 1016): the numbers −3 and −2.
        if !s.rows[index].numbers.iter().any(|&x| matches!(x, -3 | -2)) {
            return false;
        }
        if !s.removed_occ_component {
            let row = &mut s.rows[index];
            row.set_row_numbers_from(s.m);
            s.m += i32::try_from(row.numbers.len()).unwrap_or(i32::MAX);
            row.occ = true;
            return true;
        }
        let mut m = 0;
        for (i, row) in s.rows.iter_mut().enumerate() {
            for k in 0..row.numbers.len() {
                let x = row.numbers[k];
                if x == -1 || (x == !mode && i != index) {
                    continue;
                }
                if x == !mode {
                    row.occ = true;
                }
                if x != -4 {
                    row.numbers[k] = m;
                    m += 1;
                }
            }
        }
        s.m = m;
        true
    }

    /// `DCM2_subdiagram::unfix_parameters()` (0x75e760). The result is `true` if a component became free. O(m + n).
    ///
    /// Slot 512 of each row from the head (0x6cf240 for the other rows) gives 0, except for a parametric row
    /// ([`Self::parametric_unfix_parameters`]). The members change only with t nodes: refer to
    /// `unfix_t_members`.
    #[must_use]
    pub fn unfix_parameters(&self, s: &mut Subdiagram) -> bool {
        let mut unfixed = false;
        for row in s.rows.iter_mut().rev() {
            if let Some(p) = row.parametric.as_deref_mut() {
                unfixed |= Self::parametric_unfix_parameters(p);
            }
        }
        self.unfix_t_members(s) || unfixed
    }

    /// The member loop of `DCM2_subdiagram::unfix_parameters()` (0x75e760): with `use_t_nodes` of the system (+32),
    /// each member that is a t node (slot 279) or a t value g node (slot 287), whose component 0 has the fixed type 4
    /// and a column that is not negative, gets the fixed type 0 in its component 0. The result is `true` if a member
    /// changed. O(n) in the members.
    pub(crate) fn unfix_t_members(&self, s: &mut Subdiagram) -> bool {
        if !self.subdiagram_t_nodes(s) {
            return false;
        }
        let mut unfixed = false;
        for r in &mut s.g {
            let node = &self.g_nodes[r.node];
            let t_like = node.t_node.is_some()
                || node
                    .value_node
                    .as_deref()
                    .is_some_and(|v| v.kind == crate::system::value_nodes::ValueKind::T);
            if t_like && r.fixed_type(0) == 4 && r.comp(0) >= 0 {
                super::freedoms::set_fixed(r, 0, 0);
                unfixed = true;
            }
        }
        unfixed
    }
    /// The inline accuracies at the start of `solve_constraints` (0x76587b). O(n) in the members.
    ///
    /// 1. a_lin (+272) = 10ε × S_o (+248). If `parameter_size` is more than S_o (`comisd` and `ja`), a_lin =
    ///    `parameter_size` × 10ε.
    /// 2. a_ang (+280) = a_lin.
    /// 3. Let v = A × S/(2π) (+400). If a_lin > v or a_lin > L (`comisd` and `ja`, a NaN gives no change), a_lin = L
    ///    and a_ang = v.
    ///
    /// The original then calls slot 259 of each member ([`Self::initialise_variables`]). A subdiagram with no row
    /// returns 1 before step 1.
    ///
    /// This differs from notes section 62.2: the inline copy reads no "use best code", and it has no `max(v, 10ε)`.
    ///
    /// # Panics
    ///
    /// Before `estimate_size`, and for the panics of [`Self::parameter_size`].
    pub fn initialise_accuracies_inline(&self, s: &mut Subdiagram) {
        if s.row_list_empty() {
            return;
        }
        let r = &self.globals.resolutions;
        let size_origin = s.size.expect("estimate_size runs before solve_constraints").size_origin;
        s.a_lin = r.relative * size_origin;
        let p = self.parameter_size(s);
        if p > size_origin {
            s.a_lin = p * r.relative;
        }
        let v = r.angular * s.scales.scales[0];
        s.a_ang = s.a_lin;
        if s.a_lin > v || s.a_lin > r.linear {
            s.a_lin = r.linear;
            s.a_ang = v;
        }
    }

    /// `DCM2_subdiagram::parameter_size()` (0xaa9320): the size of the parameters of the parametric geometries. O(n).
    ///
    /// The result is 0.0 if the counts of the ellipses (+16), the parametric curves (+20), and the splines (+28) of
    /// the global data (+24) are 0, or if the subdiagram has no v record. Else, for each end of each d record (the
    /// first bond, then its pair) on an alias parametric g node with a help point (`help_point_available`: no type
    /// bit of 0xA703800, and a help object at the end) and a record in `s`: the maximum m = `maxsd(t·S, m)`, with t
    /// the help parameter (`enquire_help_parameter`, `parameter(true)`) and S the parameter scale of the record. The
    /// result is m·0.2.
    ///
    /// `gdb` measured the counts 0, 0, and 1 in the generated CAD model of seed 7987 (a point on a spline).
    #[must_use]
    pub fn parameter_size(&self, s: &Subdiagram) -> f64 {
        let data = &self.partitions[self.subdiagram_partition(s)].global_data;
        if data.ellipses + data.parametrics + data.splines == 0 || s.v.is_empty() {
            return 0.0;
        }
        let state = self.globals.apply_state;
        let mut size = 0.0;
        for r in &s.v {
            let VNode::D(d) = r.node else {
                continue;
            };
            let first = self.d_nodes[d].bonds[0];
            let pair = self.bonds[first].pair.expect("a bond of a d node has a pair");
            for (end, h) in [first, pair].into_iter().enumerate() {
                let g = self.bonds[h].g_node;
                if !self.an_alias_parametric(g) || self.geometry(g).type_bit & 0xA70_3800 != 0 {
                    continue;
                }
                let help = &self.d_nodes[d].data;
                let Some(e) = help.parameters[end] else {
                    assert!(
                        help.vectors[end].is_none(),
                        "the help vector of an alias parametric end in parameter_size (0xaa9320) comes with task N.3"
                    );
                    continue;
                };
                let Some(record) = Self::numeric_record(s, g) else {
                    continue;
                };
                let t = e.help.parameter(state, true) * record.parameter_scale;
                // `maxsd xmm0, m`: a NaN product gives m.
                size = if t > size { t } else { size };
            }
        }
        size * 0.2
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::measure::residual::dm_residual;
    use crate::numeric::subdiagram::tests::free_angle_lines;

    /// The subdiagram of the line 2 after `process_for_resolve`.
    fn processed() -> (System<crate::system::test_app::TestApp>, Subdiagram) {
        let (mut s, [_, l2, ..], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        sub.params_374 = true;
        s.collect_members(&mut sub);
        s.estimate_size(&mut sub);
        assert!(s.process_for_resolve(&mut sub, false));
        (s, sub)
    }

    /// An equation row between the two rows of the list +304 gets its number in the order of the construction, and an
    /// omitted equation row gets −1. The v array puts the e record at its position.
    #[test]
    fn the_row_walk_numbers_an_equation_row_at_its_position() {
        use crate::model::arena::Arena;
        use crate::system::e_node::ENode;
        let (_, mut sub) = processed();
        let rows = sub.rows.len();
        assert!(rows >= 2, "the subdiagram has two rows or more");
        let e = Arena::<ENode>::new().next_id();
        (sub.equations, sub.equation_slots) = (vec![e], vec![1]);
        (sub.nl_rows, sub.equation_row_after) = (vec![0], vec![1]);
        let first = i32::try_from(sub.rows[0].numbers.len()).expect("a small count");
        assert_eq!(sub.renumber_rows(|_| true), 0);
        assert_eq!(
            (sub.rows[0].numbers[0], sub.nl_rows[0], sub.rows[1].numbers[0]),
            (0, first, first + 1)
        );
        assert_eq!(sub.renumber_rows(|row| matches!(row, RowRef::Matrix(_))), 1);
        assert_eq!((sub.nl_rows[0], sub.rows[1].numbers[0]), (-1, first));
        let array = sub.v_array();
        assert_eq!(array[1], crate::numeric::subdiagram::VRecord::E(e));
        assert_eq!(array.len(), sub.v.len() + 1);
    }

    /// The model of the test does not satisfy its dimensions. After the jiggle, the Newton loop solves the rows
    /// with the resolutions.
    #[test]
    fn solve_constraints_solves_the_jiggled_rows() {
        let (mut s, mut sub) = processed();
        let mut r = vec![0.0; 4];
        assert!(s.jiggle_and_restart(&mut sub, 1.0, false));
        let jiggled = s.residuals(&sub, &mut r);
        assert!(!s.check_convergence(&sub, &r, true));
        assert!(s.solve_constraints(&mut sub, 0, true));
        let solved = s.residuals(&sub, &mut r);
        assert!(solved < jiggled && s.check_convergence(&sub, &r, true));
        assert_eq!(r.iter().fold(0.0, |q, x| q + x * x), solved);
    }

    /// The steps of the loop: the row limit 2.0 does not scale the step, a removed row asks its d node, and the slots
    /// of the rows give no change.
    #[test]
    fn the_steps_of_the_newton_loop() {
        let (mut s, mut sub) = processed();
        let mut delta = vec![0.5, -0.25, 0.0, 3.0];
        assert!(s.check_step(&sub, &mut delta, true));
        assert_eq!(delta, [0.5, -0.25, 0.0, 3.0]);
        assert!(!s.post_iteration_check(&mut sub, &delta, true, true));
        assert!(!s.unfix_parameters(&mut sub));
        assert!(s.numerical_occs_solved(&sub));
        sub.diagnostic = true;
        assert!(s.numerical_occs_solved(&sub));
        // A removed row (−2) in the diagnostic mode asks its d node. The DISTANCE of the model is satisfied.
        sub.rows[0].numbers[0] = -2;
        let d = sub.rows[0].d_node("the test");
        assert_eq!(s.numerical_occs_solved(&sub), s.d_node_satisfied(d));
        // Without the byte +145, the removed row comes again with the next numbers from m and the byte +69.
        let (v, m, k) = (sub.rows[0].v, sub.m, sub.rows[0].numbers.len());
        assert!(s.numerical_occ_add_again(&mut sub, v, 1));
        assert!(sub.rows[0].occ);
        assert_eq!(sub.rows[0].numbers[0], m);
        assert_eq!(sub.m, m + i32::try_from(k).expect("a small count"));
        // A row with no number −2 or −3 does not come again.
        assert!(!s.numerical_occ_add_again(&mut sub, v, 1));
    }

    /// `post_iteration_check` (0x75d8a0) without `skip`: a circle radius of 1 has no bound, and a radius less than
    /// (L + L)·1.1 that cannot be inverted gets the fixed type 4. The last chance object gets the radius one time.
    #[test]
    fn a_small_radius_gets_the_fixed_type_4() {
        use crate::numeric::subdiagram::NumericG;
        use crate::system::test_app::{Shape, TestApp};
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Circle([0.0, 0.0], 1.0e-9)),
            (2, Shape::Circle([5.0, 0.0], 1.0)),
        ]);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let [small, large] = [1, 2].map(|a| s.add_g(dcm_types::AppPtr::from_addr(a)).expect("a circle"));
        let record = |g| NumericG {
            fixed: vec![0; 3],
            columns: vec![0, 1, 2],
            ..NumericG::new(g)
        };
        let mut sub = Subdiagram::new(large, false);
        sub.g = vec![record(large)];
        assert!(!s.post_iteration_check(&mut sub, &[0.0; 3], false, true));
        sub.g.push(record(small));
        sub.removed_components = Some(crate::numeric::subdiagram::RemovedComponents {
            to_be_removed: vec![(large, 0)],
            removed: Vec::new(),
        });
        assert!(!s.post_iteration_check(&mut sub, &[0.0; 6], false, true));
        assert_eq!(
            (sub.g[0].fixed.clone(), sub.g[1].fixed.clone()),
            (vec![0; 3], vec![0, 0, 4])
        );
        assert!(!sub.g[1].inverted);
        sub.g[1].fixed[2] = 0;
        assert!(!s.post_iteration_check(&mut sub, &[0.0; 6], false, true));
        assert_eq!(
            sub.removed_components.map(|r| r.to_be_removed),
            Some(vec![(small, 2), (large, 0)])
        );
    }

    /// With S = S_o = 1, a_lin = a_ang = 10ε (the measured values of the two scenarios). A large S_o gives the
    /// linear resolution and A × S/(2π).
    #[test]
    fn the_accuracies_of_the_free_angle_lines() {
        let (mut s, [_, l2, ..], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        sub.diagnostic = true;
        sub.params_374 = true;
        s.collect_members(&mut sub);
        s.estimate_size(&mut sub);
        s.re_order_nodes(&mut sub);
        s.initialise_accuracies_inline(&mut sub);
        assert_eq!((sub.a_lin, sub.a_ang), (0.0, 0.0), "no row: no change");
        assert!(s.process_for_resolve(&mut sub, false));
        assert_eq!(s.parameter_size(&sub), 0.0);
        s.initialise_accuracies_inline(&mut sub);
        let relative = s.globals.resolutions.relative;
        assert_eq!(sub.a_lin.to_bits(), (relative * 1.0).to_bits());
        assert_eq!(sub.a_ang.to_bits(), 2.220_446_049_250_313e-15_f64.to_bits());
        let mut size = sub.size.expect("the sizes");
        size.size_origin = 1.0e12;
        sub.size = Some(size);
        s.initialise_accuracies_inline(&mut sub);
        let r = &s.globals.resolutions;
        assert_eq!((sub.a_lin, sub.a_ang), (r.linear, r.angular * sub.scales.scales[0]));
    }

    /// The row of the internal distance of the pair (1, 2) of `b4_equal_distance` measures against the size of the
    /// equal scalar (+552), not against the value of its dimension data. The row also stays in a solve without the
    /// dimensions (`solve_constraints_row`).
    #[test]
    fn the_row_of_an_internal_distance_measures_against_the_size() {
        use crate::numeric::subdiagram::{NumericG, NumericV};
        let (mut s, size, internal, _) = crate::system::equal_size::tests::prepared();
        let [g1, g2] = s.d_ends(internal[0]);
        let mut sub = Subdiagram::new(g2, false);
        sub.g = vec![NumericG::new(g2)];
        sub.fixed = vec![NumericG::new(g1)];
        let row = MatrixRow::of_record(0, &NumericV::new(VNode::D(internal[0])), 0);
        s.d_nodes[internal[0]].data.set_value(100.0);
        let mut r = vec![0.0; 1];
        s.write_residual(&sub, &row, &mut r);
        let [v1, v2] = [g1, g2].map(|g| s.view_value(g));
        let relative = s.globals.resolutions.relative;
        let data = &s.d_nodes[internal[0]].data;
        let measure = dm_residual(&v1, &v2, data.kind, data.roots[1], 0, relative);
        let target = s.equal_scalar_size(size);
        assert_ne!(target, 100.0);
        assert_eq!(r[0].to_bits(), (measure - target).to_bits());
        assert!(s.solve_constraints_row(&row));
        assert!(s.an_internal_equal_dimension(internal[0]));
    }
}
