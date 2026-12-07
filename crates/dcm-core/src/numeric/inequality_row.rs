//! The inequality rows of a subdiagram (task C.1lc): `DCM2_inequality_row` (0x68 bytes, constructor 0x6da5c0, the
//! type 6) and `DCM2_linear_inequality_row` (0x60 bytes, vtable 0xdf2dd8, the type 59), and the class of the Newton
//! loop that `DCM2_subdiagram_nr::build` (0xad74a0) selects for them.
//!
//! `process_for_compute` (0xac8e20) makes one inequality row for each e record of an inequality e node (slot 160), in
//! the sequence of the v array. The rows go into the inequality list +328 (a `DCM2_inequality_list`), not into the
//! row list +304. Thus they do not add to m (+152). `process_for_resolve` (0xac7e40) makes no row for such a record.
//!
//! The e node decides the kind (decompiled lines 384 thru 448 of 0xac8e20): slot 154 (`linear_equation`), slot 157
//! (`conic_circular_rho_equation`), and slot 156 (`non_linear_equation`) are false for the two inequality e nodes.
//! Then slot 155 (`linear_expression`) gives the kind: a `DCM2_linear_inequality` (0x45d950) gives 1, thus a
//! `DCM2_linear_inequality_e_node` gets a linear inequality row, and a `DCM2_inequality_e_node` (the base
//! `DCM2_equation::linear_expression`, 0x45d770, gives 0) gets an inequality row.

use dcm_frustum::app::Application;

use super::row_lists::{RecordRow, RowPlace, VariableRow};
use super::solve::RowAt;
use super::subdiagram::Subdiagram;
use crate::model::arena::Id;
use crate::system::System;
use crate::system::e_node::{EClass, ENode};
use crate::system::nodes::{GNode, VNode};
use crate::system::variable_solve::Cf;

/// `DCM2_inequality_row::type()` (0x6cee10): 6.
pub const INEQUALITY_ROW_TYPE: i32 = 6;

/// `DCM2_linear_inequality_row::type()` (0x6cee20): 59.
pub const LINEAR_INEQUALITY_ROW_TYPE: i32 = 59;

/// One row of the inequality list +328 of a subdiagram.
///
/// The base `DCM2_matrix_row(record, 0, list, flags, 1)` (0x6da2b0) calls `set_nrows(1)` of the e record and gives
/// the row one number: 0 for a record row with the status 2 or 3, else −1. An e record of the port has no
/// `DCM2_numeric_v`: its one row is new, with the status 3, thus the number is 0. Then the constructor writes −1 into
/// the count of the rows (+64), and `set_num_rows` (0x6e3130) and `set_ineq_row` (0x6e3150) change the count and the
/// number later.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct InequalityRow {
    /// The index of the e record in [`Subdiagram::equations`]
    pub record: usize,
    /// The e node (+72)
    pub e: Id<ENode>,
    /// `true` for a `DCM2_linear_inequality_row` (the type 59), `false` for a `DCM2_inequality_row` (the type 6)
    pub linear: bool,
    /// The row number (the first item of the array +56): `set_ineq_row` writes it
    pub number: i32,
    /// The count of the rows (+64, `num_rows`): −1 after the constructor
    pub num_rows: i32,
    /// The byte +88 (`included_in_matrix`): 0 after the constructor
    pub included: bool,
    /// The dword +92: −1 after the constructor. `write_derivative` (0x70aa60) and `solved` (0x6d4750) of an
    /// inequality row read it
    pub dword_92: i32,
    /// The byte +96 of an inequality row: 0 after the constructor. `active` (0x6d3420) gives `true` with it, and
    /// `looping` (0x6cfea0) gives `false` with it
    pub byte_96: bool,
    /// The dword +100 of an inequality row: `update_included_in_matrix` (0x6d4d90) adds 1 for each change of +88, and
    /// writes 0 for no change. `looping` gives `true` for a count more than 10
    pub changes: i32,
    /// The list that holds the row (+8): the inequality list +328 after the constructor. A tracker can move the row
    /// into the row list +304 as the variable row of a different inequality row, and then into the list +320
    pub list: InequalityList,
}

/// The list of an inequality row (+8 of the row).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum InequalityList {
    /// The inequality list +328
    Inequality,
    /// The row list +304: `DCM2_ie_row_tracker::add_variable_g_row` (0x651620) moved the row there
    Main,
    /// The list +320: `DCM2_ie_row_tracker::remove_variable_g_row` (0x6515c0) moved the row there from the list +304
    Variable,
}

impl InequalityRow {
    /// The constructors `DCM2_inequality_row(e, list, flags)` (0x6da5c0) and `DCM2_linear_inequality_row` (the inline
    /// copy in `process_for_compute`, 0xac8e20, with the vtables 0xdf2dd8 and 0xdf30d8): the byte +88 is 0 and the
    /// dword +92 is −1. The count +64 becomes −1 for an inequality row. The linear row keeps the count 1 of its base
    /// constructor. O(1).
    #[must_use]
    pub const fn new(record: usize, e: Id<ENode>, linear: bool) -> Self {
        Self {
            record,
            e,
            linear,
            number: 0,
            num_rows: if linear { 1 } else { -1 },
            included: false,
            dword_92: -1,
            byte_96: false,
            changes: 0,
            list: InequalityList::Inequality,
        }
    }

    /// `true` if the row is in the inequality list +328. O(1).
    #[must_use]
    pub fn in_inequality_list(&self) -> bool {
        self.list == InequalityList::Inequality
    }

    /// `true` if a tracker moved the row into the list +304 and the row has an active row number: the walks of the
    /// list +304 (the residuals, the derivatives, and the convergence test) read it. O(1).
    #[must_use]
    pub fn moved_into_main(&self) -> bool {
        self.list == InequalityList::Main && self.num_rows > 0 && self.number >= 0
    }

    /// Slot 416 (`type`): 59 for a linear inequality row (0x6cee20), 6 for an inequality row (0x6cee10). O(1).
    #[must_use]
    pub const fn row_type(&self) -> i32 {
        if self.linear {
            LINEAR_INEQUALITY_ROW_TYPE
        } else {
            INEQUALITY_ROW_TYPE
        }
    }

    /// `update_included_in_matrix(included)` (slot 4 of the interface): the byte +88 gets `included`, and the result
    /// is `true` if it changed. O(1).
    ///
    /// `DCM2_inequality_row` (0x6d4d90) also counts the changes in the dword +100: a change adds 1, and no change
    /// writes 0. `DCM2_linear_inequality_row` (0x6d4df0) has no count.
    pub const fn update_included_in_matrix(&mut self, included: bool) -> bool {
        let changed = self.included != included;
        if !self.linear {
            self.changes = if changed { self.changes + 1 } else { 0 };
        }
        self.included = included;
        changed
    }

    /// `looping()` (slot 5 of the interface): `DCM2_inequality_row::looping` (0x6cfea0) gives `true` if the byte +96
    /// is clear and the count of the changes (+100) is more than 10. `DCM2_linear_inequality_row` has the base
    /// function (0x6e3100), which gives `false`. O(1).
    #[must_use]
    pub const fn looping(&self) -> bool {
        !self.linear && !self.byte_96 && self.changes > LOOPING_CHANGES
    }
}

/// The count of the changes of +88 that `DCM2_inequality_row::looping` (0x6cfea0) permits: 10.
const LOOPING_CHANGES: i32 = 10;

/// The class of the Newton loop of a subdiagram (`DCM2_subdiagram_nr::build`, 0xad74a0).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum NrClass {
    /// `DCM2_subdiagram_nr` (vtable 0xd99e78, 0x28 bytes): no inequality row, or a head row of a different type
    Plain,
    /// `DCM2_subdiagram_nr_simplex` (vtable 0xd99f28, 0xc0 bytes): a linear inequality row at the head, or an
    /// inequality row at the head with the byte +372
    Simplex,
    /// `DCM2_subdiagram_nr_old_inequalities` (vtable 0xe1d898, 0x28 bytes): an inequality row at the head and the
    /// byte +372 clear
    OldInequalities,
}

impl Subdiagram {
    /// The head of the inequality list +328: the last row of the construction that is in the list, because each new
    /// row goes to the head of the list. O(i).
    #[must_use]
    pub fn inequality_head(&self) -> Option<&InequalityRow> {
        self.inequality_rows.iter().rev().find(|row| row.in_inequality_list())
    }

    /// The rows of the inequality list +328 from its head: the indices of [`Subdiagram::inequality_rows`] in the
    /// reverse order of the construction, without the rows that a tracker moved into a different list. O(i).
    #[must_use]
    pub fn inequality_list(&self) -> Vec<usize> {
        (0..self.inequality_rows.len())
            .rev()
            .filter(|&k| self.inequality_rows[k].in_inequality_list())
            .collect()
    }

    /// `DCM2_subdiagram::has_linear_inequality_rows()` (0xab0220): the head row of the list +328 has the type 59.
    /// O(1).
    #[must_use]
    pub fn has_linear_inequality_rows(&self) -> bool {
        self.inequality_head().is_some_and(|row| row.linear)
    }

    /// The class test of `DCM2_subdiagram_nr::build` (0xad74a0). O(1).
    ///
    /// 1. No head row, or a head row of a type other than 6 and 59: `DCM2_subdiagram_nr`.
    /// 2. A head row of the type 6 with the byte +372 clear: `DCM2_subdiagram_nr_old_inequalities`.
    /// 3. Else (the type 59, or the type 6 with +372): `DCM2_subdiagram_nr_simplex`. Its constructor (0xad18f0) also
    ///    sets the byte +9 of the object +16 of the subdiagram, and the destructor clears it.
    #[must_use]
    pub fn nr_class(&self) -> NrClass {
        match self.inequality_head() {
            None => NrClass::Plain,
            Some(row) if !row.linear && !self.linear_inequalities => NrClass::OldInequalities,
            Some(_) => NrClass::Simplex,
        }
    }
}

impl<F: Application> System<F> {
    /// The inequality row of the e record `record` of `s` in `process_for_compute` (0xac8e20): a new row at the head
    /// of the list +328. m (+152) does not change. O(1).
    pub(crate) fn make_inequality_row(&self, s: &mut Subdiagram, record: usize) {
        let e = s.equations[record];
        let linear = self.e_nodes[e].class == EClass::LinearInequality;
        s.inequality_rows.push(InequalityRow::new(record, e, linear));
    }

    /// `DCM2_subdiagram::contains_linear_inequalities_in_v_array()` (0xab0190): `true` if an e record (slot 32) of the
    /// v array is a linear expression (slot 155) and an inequality (slot 160): a `DCM2_linear_inequality_e_node`.
    /// O(e).
    #[must_use]
    pub fn contains_linear_inequalities_in_v_array(&self, s: &Subdiagram) -> bool {
        s.equations
            .iter()
            .any(|&e| self.e_nodes[e].class == EClass::LinearInequality)
    }

    /// The variable of the newest term of the inequality e node `e` (the index 0 of the stack +240, slot 2472), or
    /// `None` with no term. O(1).
    #[must_use]
    pub fn inequality_term_variable(&self, e: Id<ENode>) -> Option<Id<GNode>> {
        self.e_nodes[e].terms.first().map(|term| term.variable)
    }

    /// `DCM2_inequality_e_node::variable_value()` (0x65bac0): the value of the variable of the newest term in the
    /// present state (`DCM2_variable::value(var, 1)`), or 0.0 with no term. O(1).
    #[must_use]
    pub fn inequality_variable_value(&self, e: Id<ENode>) -> f64 {
        self.inequality_term_variable(e)
            .map_or(0.0, |v| self.public_variable(v).value_in(self.globals.apply_state))
    }

    /// `DCM2_inequality_e_node::threshold()` (0x65ba10): the threshold +296. O(1).
    ///
    /// With the flag +304 clear, the function sets it and writes the angular resolution (manager globals +96) for an
    /// angle equation (slot 153, [`Self::inequality_angle_equation`]), else the linear resolution (+88). `satisfied`
    /// (0x65b630) has the same code inline. Only the constructor clears the flag. Thus the first read replaces the
    /// value of `mark_dependents` (0x65afb0, in `initialise_nodes`), but a value that `mark_dependents` writes in a
    /// later evaluate stays: measured with `gdb` in the ineq session 2913, where the second evaluate reads the
    /// relative tolerance 10ε (manager globals +104) for the RADIUS variable, and not the linear resolution.
    #[must_use]
    pub fn inequality_threshold(&self, e: Id<ENode>) -> f64 {
        let node = &self.e_nodes[e];
        if node.threshold_set.get() {
            return node.threshold.get();
        }
        let r = &self.globals.resolutions;
        let threshold = if self.inequality_angle_equation(e) {
            r.angular
        } else {
            r.linear
        };
        let node = &self.e_nodes[e];
        node.threshold_set.set(true);
        node.threshold.set(threshold);
        threshold
    }

    /// `DCM2_inequality_row::active()` (0x6d3420, read in the disassembly). O(1).
    ///
    /// The byte +96 gives `true`. With a maximum (slot 18 of the equation object), the variable value v more than
    /// max + t (`comisd` with `jbe`, t the threshold) gives `true`. Else, with a minimum (slot 17), the result is
    /// min − t > v (`comisd` with `setnbe`). The decompiled text drops t.
    ///
    /// `DCM2_linear_inequality_row::active` (0x6d2e80) is [`Self::at_or_outside_bounds`] of its e node.
    #[must_use]
    pub fn inequality_row_active(&self, row: &InequalityRow) -> bool {
        if row.linear {
            return self.at_or_outside_bounds(row.e);
        }
        if row.byte_96 {
            return true;
        }
        let bounds = self.e_nodes[row.e].equation.bounds;
        if bounds.has_maximum {
            let v = self.inequality_variable_value(row.e);
            let maximum = bounds.maximum;
            let t = self.inequality_threshold(row.e);
            if !crate::branch::jbe(v, maximum + t) {
                return true;
            }
        }
        if bounds.has_minimum {
            let v = self.inequality_variable_value(row.e);
            let minimum = bounds.minimum;
            let t = self.inequality_threshold(row.e);
            return minimum - t > v;
        }
        false
    }

    /// `DCM2_inequality_e_node::residual(subdiagram)` (slot 83, 0x65b240, read in the disassembly). O(1).
    ///
    /// With v the variable value: a maximum with v − max > 0.0 (`comisd` with `jbe`) gives v − max. Else a minimum
    /// with min − v > 0.0 gives min − v. Else 0.0.
    #[must_use]
    pub fn inequality_residual(&self, e: Id<ENode>) -> f64 {
        let v = self.inequality_variable_value(e);
        let bounds = self.e_nodes[e].equation.bounds;
        if bounds.has_maximum && !crate::branch::jbe(v - bounds.maximum, 0.0) {
            return v - bounds.maximum;
        }
        if bounds.has_minimum && !crate::branch::jbe(bounds.minimum - v, 0.0) {
            return bounds.minimum - v;
        }
        0.0
    }

    /// `DCM2_inequality_e_node::satisfied(option, k, flag)` (slot 107, 0x65b630). O(1).
    ///
    /// With v the variable value and t the threshold: a maximum with (v − max) − t > 0.0 gives `false`. Then a
    /// minimum gives (min − t) − v ≤ 0.0, and no minimum gives `true`.
    #[must_use]
    pub fn inequality_satisfied(&self, e: Id<ENode>) -> bool {
        let v = self.inequality_variable_value(e);
        let bounds = self.e_nodes[e].equation.bounds;
        if bounds.has_maximum && (v - bounds.maximum) - self.inequality_threshold(e) > 0.0 {
            return false;
        }
        if !bounds.has_minimum {
            return true;
        }
        (bounds.minimum - self.inequality_threshold(e)) - v <= 0.0
    }

    /// `DCM2_inequality_row::solved(r, tol1, tol2)` (slot 384, 0x6d4750, read in the disassembly). O(1).
    ///
    /// With a slack column (+92 not negative): `tol1 > |r[row]|` (`comisd` with `setnbe`). Else the e node must be
    /// satisfied ([`Self::inequality_satisfied`]), and its threshold must be more than the absolute residual
    /// ([`Self::inequality_residual`]).
    ///
    /// `DCM2_linear_inequality_row::solved` (0x6d47e0) has the same slack test. With no slack, it gives slot 107 of
    /// its e node ([`Self::linear_inequality_satisfied`]).
    #[must_use]
    pub fn inequality_row_solved(&self, row: &InequalityRow, r: &[f64], tol1: f64) -> bool {
        if row.dword_92 >= 0 {
            let number = usize::try_from(row.number).expect("an inequality row with a slack has a row number");
            return tol1 > r[number].abs();
        }
        if row.linear {
            return self.linear_inequality_satisfied(row.e);
        }
        if !self.inequality_satisfied(row.e) {
            return false;
        }
        let residual = self.inequality_residual(row.e);
        self.inequality_threshold(row.e) > residual.abs()
    }

    /// `DCM2_equation_row::residual_scaling()` (slot 86, 0x71a790, read in the disassembly) of an inequality row: the
    /// angle scale +400 for an angle equation (slot 153), else 1.0, times the scale +48 of the numeric geometry of the
    /// first variable term with a record (+296). The inequality e node is not a rho equation. O(t·n).
    #[must_use]
    pub fn inequality_residual_scaling(&self, s: &Subdiagram, e: Id<ENode>) -> f64 {
        let start = if self.inequality_angle_equation(e) {
            s.scales.scales[0]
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

    /// `DCM2_equation_row::write_residual(r)` (slot 304, 0x71a6e0) of an inequality row: `r[row]` gets the residual
    /// (slot 83, [`Self::inequality_residual`]), then `r[row]` times [`Self::inequality_residual_scaling`]. The slot 154
    /// of an inequality e node is false, thus the angle path does not run. O(t·n).
    pub fn write_inequality_residual(&self, s: &Subdiagram, row: &InequalityRow, r: &mut [f64]) {
        let number = usize::try_from(row.number).expect("an inequality row in the matrix has a row number");
        r[number] = self.inequality_residual(row.e);
        let scale = self.inequality_residual_scaling(s, row.e);
        r[number] *= scale;
    }

    /// `DCM2_equation_row::write_residual(r)` (slot 304, 0x71a6e0) of a linear inequality row: `r[row]` gets
    /// `DCM2_linear_inequality_e_node::residual(subdiagram)` (slot 83, 0x65b0f0), the sum of the linear terms s if
    /// `0.0 > s` (`cmpgtsd` and `blendvpd`), else 0.0. Then `r[row]` times [`Self::inequality_residual_scaling`].
    /// Slot 154 (`linear_equation`) of the e node is false, thus the angle path does not run. O(t·n).
    pub fn write_linear_inequality_residual(&self, s: &Subdiagram, row: &InequalityRow, r: &mut [f64]) {
        let number = usize::try_from(row.number).expect("an inequality row in the matrix has a row number");
        let sum = self.sum_linear_terms(row.e);
        r[number] = if 0.0 > sum { sum } else { 0.0 };
        let scale = self.inequality_residual_scaling(s, row.e);
        r[number] *= scale;
    }

    /// `DCM2_inequality_e_node::derivative_value(v)` (0x65bb10, read in the disassembly): 1.0 for a maximum with v >
    /// max (`comisd` with `ja`), else −1.0 for a minimum with min > v, else 0.0. O(1).
    #[must_use]
    pub fn inequality_derivative_value(&self, e: Id<ENode>, v: f64) -> f64 {
        let bounds = self.e_nodes[e].equation.bounds;
        if bounds.has_maximum && v > bounds.maximum {
            return 1.0;
        }
        if bounds.has_minimum && bounds.minimum > v {
            return -1.0;
        }
        0.0
    }

    /// `DCM2_inequality_row::write_derivative(J, limits)` (slot 280, 0x70aa60, read in the disassembly). O(n) in the
    /// records.
    ///
    /// The variable of the newest term must have a record (+296) whose component 0 is free (fixed type 0). With the
    /// column c of that component and the row number k: with a slack (+92 not negative), `J[k][c]` = 1.0 for a maximum
    /// (slot 18), else −1.0. Else `J[k][c]` adds [`Self::inequality_derivative_value`] of the variable value, and if
    /// the angular resolution (manager globals +96) is more than `|J[k][c]|` (`comisd` with `jbe`), `J[k][c]` adds 1.0.
    pub fn write_inequality_derivative(&self, s: &Subdiagram, row: &InequalityRow, j: &mut dcm_matrix::Matrix) {
        let Some(v) = self.inequality_term_variable(row.e) else {
            return;
        };
        let Some(record) = s.g.iter().chain(&s.fixed).find(|r| r.node == v) else {
            return;
        };
        if record.fixed_type(0) != 0 {
            return;
        }
        let column = usize::try_from(record.comp(0)).expect("a free component has a column");
        let number = usize::try_from(row.number).expect("an inequality row in the matrix has a row number");
        if row.dword_92 >= 0 {
            let value = if self.e_nodes[row.e].equation.bounds.has_maximum {
                1.0
            } else {
                -1.0
            };
            *j.get_mut(number, column).expect("in J") = value;
            return;
        }
        let value = self.public_variable(v).value_in(self.globals.apply_state);
        let d = self.inequality_derivative_value(row.e, value);
        let entry = j.get_mut(number, column).expect("in J");
        // `addsd xmm0, [rax]`: d + J, the same bits as J + d.
        *entry += d;
        if !crate::branch::jbe(self.globals.resolutions.angular, entry.abs()) {
            *entry += 1.0;
        }
    }

    /// `DCM2_inequality_row::variable_g_row(&v)` (0x6d2740) of the inequality row `k` of `s`: the row of the other
    /// constraint of its simple inequality variable, and the variable. O(t log t + m) in the cf nodes and the rows.
    ///
    /// The variable v of the newest term must be a simple inequality variable ([`Self::simple_inequality_variable`]).
    /// The cf node at the head of the cf list (+344) of v, or the next one if the head belongs to this e node, gives
    /// the owner. Its numeric v (slot 103) and its matrix row (+8) give the row. No record, no row, or a parametric
    /// row (the type 11) gives `None`. `DCM2_linear_inequality_row::variable_g_row` (0x6d2830) has the same steps.
    ///
    /// # Panics
    ///
    /// For an owner whose row is a minimum row (+336) or a dependence row (+344).
    #[must_use]
    pub fn inequality_variable_g_row(&self, s: &Subdiagram, k: usize) -> Option<(RowPlace, Id<GNode>)> {
        let row = &s.inequality_rows[k];
        let v = self.inequality_term_variable(row.e)?;
        if !self.simple_inequality_variable(v) {
            return None;
        }
        let cfs = self.public_cf_list(v);
        let mut owner = cfs.first().map(|&(cf, _)| cf)?;
        if owner == Cf::Equation(row.e) {
            owner = cfs.get(1).map(|&(cf, _)| cf)?;
        }
        // The owner is an inequality e record: its numeric v (slot 103) holds its inequality row (the type 59 or 6,
        // not 11). Measured with `gdb` in the ineq session 3892 (the second move): `variable_g_row` (0x6d2830) of the
        // row at the head of the list +328 gives the row of the other rigid inequality of the variable.
        if let Cf::Equation(e) = owner
            && self.e_nodes[e].class.inequality()
        {
            let index = s.equations.iter().position(|&x| x == e)?;
            let k = s.inequality_rows.iter().position(|r| r.record == index)?;
            return Some((RowPlace::Inequality(k), v));
        }
        let record = match owner {
            Cf::Equation(e) => RecordRow::Equation(s.equations.iter().position(|&x| x == e)?),
            Cf::Dimension(d) => RecordRow::Matrix(s.v.iter().position(|r| r.node == VNode::D(d))?),
            Cf::Radius(n) => RecordRow::Matrix(s.v.iter().position(|r| r.node == VNode::R(n))?),
        };
        if let RecordRow::Matrix(j) = record {
            assert!(
                !s.min_rows.iter().any(|row| row.attaches(j)) && !s.dependence_rows.iter().any(|row| row.v == j),
                "the minimum row or the dependence row of a simple inequality variable (variable_g_row, 0x6d2740) is \
                 not in the slice"
            );
        }
        let place = s.find_record_row(record)?;
        let parametric = match place {
            RowPlace::Main(RowAt::Matrix(i)) => s.rows[i].parametric.is_some(),
            RowPlace::Variable(i) => {
                matches!(&s.variable_rows[i], VariableRow::Matrix(row) if row.parametric.is_some())
            }
            RowPlace::Main(RowAt::Equation(_)) | RowPlace::Inequality(_) => false,
        };
        (!parametric).then_some((place, v))
    }

    /// Slot 424 (`measure_variable_g(v)`) of the row at `place`. O(t) in the terms.
    ///
    /// - `DCM2_dimension_row::measure_variable_g` (0x6d2490): `DCM2_variable_g_node::measure` (0xb7cf50,
    ///   [`Self::variable_measure`]), and with a value, slot 369 (`set_value(value, 0, 0)`).
    /// - `DCM2_equation_row::measure_variable_g` (0x6cfb30): the active cf node of v whose owner is the e node of the
    ///   row gives the value of slot 94 (`required_value`, [`Self::required_value`]), and 0.0 if no cf node or no
    ///   value. Then slot 369 with that value.
    /// - `DCM2_radius_row::measure_variable_g` (0x6cfaf0): slot 92 of the r node (`DCM2_r_node::measured_value`,
    ///   0x93e1f0, [`Self::removed_measured_value`]), then slot 369 with the measured value.
    /// - `DCM2_pp_on_l_row::measure_variable_g` (0x6d24d0): [`Self::m_p_pl`], then slot 369 with that value. Measured
    ///   with `gdb` in the ineq models 282 and 3367: the inequality tracker of `set_up_initial_rows` reads the
    ///   direction of the line in `DCM2_m_p_pl`, and no point of the line.
    ///
    /// # Panics
    ///
    /// For a special row (a singular tangent row or a parametric row), and for the panics of
    /// [`Self::removed_measured_value`].
    pub fn row_measure_variable_g(&mut self, s: &Subdiagram, place: RowPlace, v: Id<GNode>) {
        let owner = match place {
            RowPlace::Main(RowAt::Matrix(i)) => Some(&s.rows[i]),
            RowPlace::Variable(i) => match &s.variable_rows[i] {
                VariableRow::Matrix(row) => Some(&**row),
                VariableRow::Equation { .. } => None,
            },
            RowPlace::Main(RowAt::Equation(_)) | RowPlace::Inequality(_) => None,
        };
        if let Some(row) = owner {
            assert!(
                row.singular.is_none() && row.parametric.is_none(),
                "measure_variable_g (slot 424) of a special row is not in the slice"
            );
            if let Some(pp) = &row.pp_on_l {
                // `DCM2_pp_on_l_row::measure_variable_g` (0x6d24d0): `DCM2_m_p_pl(p1, p2, line, data)` (0xb23c90),
                // then slot 369 of the variable with the value.
                let value = self.m_p_pl(row, pp);
                self.public_variable_set_value(v, value);
                return;
            }
            if let VNode::R(r) = row.d {
                // `DCM2_radius_row::measure_variable_g` (0x6cfaf0): slot 92 of the r node (+72),
                // `measured_value(&m, null, null)`, then slot 369 of the variable with m. Slot 92 gives 1 for each
                // type that `removed_measured_value` reads.
                let value = self
                    .removed_measured_value(VNode::R(r))
                    .expect("DCM2_r_node::measured_value (0x93e1f0) of a radius row gives a value");
                self.public_variable_set_value(v, value);
                return;
            }
            if let Some(value) = self.variable_measure(v) {
                self.public_variable_set_value(v, value);
            }
            return;
        }
        let record = match place {
            RowPlace::Main(RowAt::Equation(e)) => e,
            RowPlace::Variable(i) => match &s.variable_rows[i] {
                VariableRow::Equation { record, .. } => *record,
                VariableRow::Matrix(_) => unreachable!("a matrix row has its owner"),
            },
            RowPlace::Main(RowAt::Matrix(_)) => unreachable!("a matrix row has its owner"),
            // Slot 424 of a linear inequality row (the vtable 0xdf2dd8) is `DCM2_equation_row::measure_variable_g`.
            RowPlace::Inequality(k) => s.inequality_rows[k].record,
        };
        let e = s.equations[record];
        let term = self.active_cfs(v).contains(&Cf::Equation(e));
        let value = if term {
            self.required_value(e, v).unwrap_or(0.0)
        } else {
            0.0
        };
        self.public_variable_set_value(v, value);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::arena::Arena;
    use crate::system::nodes::GNode;

    /// The head row and the byte +372 select the class of the Newton loop.
    #[test]
    fn the_head_row_and_the_byte_372_select_the_class() {
        let g: Id<GNode> = Arena::new().next_id();
        let e: Id<ENode> = Arena::new().next_id();
        let mut s = Subdiagram::new(g, false);
        assert_eq!(s.nr_class(), NrClass::Plain);
        s.inequality_rows.push(InequalityRow::new(0, e, true));
        s.inequality_rows.push(InequalityRow::new(1, e, false));
        assert_eq!(s.nr_class(), NrClass::OldInequalities);
        assert!(!s.has_linear_inequality_rows());
        s.linear_inequalities = true;
        assert_eq!(s.nr_class(), NrClass::Simplex);
        s.linear_inequalities = false;
        s.inequality_rows.reverse();
        assert_eq!(s.nr_class(), NrClass::Simplex);
        assert!(s.has_linear_inequality_rows());
        assert_eq!(
            (s.inequality_rows[0].row_type(), s.inequality_rows[0].num_rows),
            (INEQUALITY_ROW_TYPE, -1)
        );
    }
}
