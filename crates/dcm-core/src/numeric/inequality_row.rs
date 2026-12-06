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

use super::subdiagram::Subdiagram;
use crate::model::arena::Id;
use crate::system::System;
use crate::system::e_node::{EClass, ENode};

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
        }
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
}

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
    /// The head of the inequality list +328: the last row of the construction, because each new row goes to the
    /// head of the list. O(1).
    #[must_use]
    pub fn inequality_head(&self) -> Option<&InequalityRow> {
        self.inequality_rows.last()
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
