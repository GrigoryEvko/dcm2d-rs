//! The lists of the rows of a subdiagram (task C.1le): the row list +304, the list +320 of the rows of the simple
//! inequality variables, and `DCM2_subdiagram::list(v)` (0xaaa6c0), which selects the list of a new row.
//!
//! The port keeps the rows of the list +304 in [`Subdiagram::rows`] (the d and r rows) and at the positions of
//! [`Subdiagram::equation_row_after`] (the equation rows). The rows of the list +320 are in
//! [`Subdiagram::variable_rows`]. A row of the list +320 is not in the matrix: the walks of the list +304 (the
//! residuals, the derivatives, the convergence tests, and the row numbers) do not see it, and it adds nothing to m.
//!
//! The rows move between the two lists:
//!
//! - `process_for_compute` (0xac8e20) puts the row of a simple inequality variable into the list +320.
//! - The trackers of the inequality rows (`DCM2_ie_row_tracker`, 0x651620 and 0x6515c0) move the row of the variable
//!   of an inequality row to the tail of the list +304 when the inequality is active, and back to the head of the
//!   list +320 when it is not active.
//! - `solve_overconstrained` (0x7644d0) and `jiggle_and_restart` (0x761b90) move rows to the list +320.
//!
//! A move to the tail of the list +304 (`move_to_list(+304, 0)`, then `DCM2_node::move_to_tail`, 0x7307d0) makes the
//! row the first row of the construction order. A move to the list +320 (`move_to_list(+320, 0)`) makes the row the
//! head of that list, which is the last item of [`Subdiagram::variable_rows`].

use dcm_frustum::app::Application;

use super::dependence_row::ChildRow;
use super::inequality_row::InequalityList;
use super::process::MatrixRow;
use super::solve::RowAt;
use super::subdiagram::{NO_EQUATION_ROW, Subdiagram};
use crate::model::arena::Id;
use crate::system::System;
use crate::system::e_node::ENode;
use crate::system::nodes::{GNode, VNode};

/// The list that `DCM2_subdiagram::list(v)` (0xaaa6c0) gives for a new row.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum RowList {
    /// The row list +304
    Main,
    /// The list +320 of the rows of the simple inequality variables
    Variable,
    /// The list +336 of the minimum rows
    Minimum,
}

/// The owner of a new row for `DCM2_subdiagram::list(v)` (0xaaa6c0): the v node of a d or r record, or the e node of
/// an e record.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ListOwner {
    /// The v node of a d or r record
    V(VNode),
    /// The e node of an e record
    Equation(Id<ENode>),
}

/// A row of the list +320.
#[derive(Clone, PartialEq, Debug)]
pub enum VariableRow {
    /// The row of a d or r record
    Matrix(Box<MatrixRow>),
    /// The equation row of the e record with this index of [`Subdiagram::equations`]
    Equation {
        /// The index of the e record
        record: usize,
        /// The row number (the first item of the array +56)
        number: i32,
    },
}

impl VariableRow {
    /// The row number of the first row (the first item of the array +56). O(1).
    #[must_use]
    pub fn first_number(&self) -> i32 {
        match self {
            Self::Matrix(row) => row.numbers.first().copied().unwrap_or(-1),
            Self::Equation { number, .. } => *number,
        }
    }

    /// The count of the rows (+64): the count of the numbers of a matrix row, and 1 for an equation row. O(1).
    #[must_use]
    pub fn n_rows(&self) -> i32 {
        match self {
            Self::Matrix(row) => i32::try_from(row.numbers.len()).expect("a row has few numbers"),
            Self::Equation { .. } => 1,
        }
    }

    /// `true` if this row is the row of `owner`. O(1).
    #[must_use]
    pub fn is_row_of(&self, owner: RecordRow) -> bool {
        match (self, owner) {
            (Self::Matrix(row), RecordRow::Matrix(j)) => row.attaches(j),
            (Self::Equation { record, .. }, RecordRow::Equation(e)) => *record == e,
            _ => false,
        }
    }
}

/// The row that a record owns: the matrix row (+8) of its numeric v.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum RecordRow {
    /// The row of the v record with this index of [`Subdiagram::v`]
    Matrix(usize),
    /// The equation row of the e record with this index of [`Subdiagram::equations`]
    Equation(usize),
}

/// The place of a row of a record.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum RowPlace {
    /// A row of the list +304
    Main(RowAt),
    /// The row with this index of [`Subdiagram::variable_rows`]
    Variable(usize),
    /// The inequality row with this index of [`Subdiagram::inequality_rows`], in the list of its field `list`
    Inequality(usize),
}

impl Subdiagram {
    /// The place of the row of `owner` in the lists +304 and +320, or `None` if the record has no row in these
    /// lists. O(m) in the rows.
    #[must_use]
    pub fn find_record_row(&self, owner: RecordRow) -> Option<RowPlace> {
        let main = match owner {
            RecordRow::Matrix(j) => self.rows.iter().position(|row| row.attaches(j)).map(RowAt::Matrix),
            RecordRow::Equation(e) => {
                (self.equation_row_after.get(e).is_some_and(|&k| k != NO_EQUATION_ROW)).then_some(RowAt::Equation(e))
            }
        };
        if let Some(at) = main {
            return Some(RowPlace::Main(at));
        }
        self.variable_rows
            .iter()
            .position(|row| row.is_row_of(owner))
            .map(RowPlace::Variable)
    }

    /// `true` if the row at `place` is in the list +304. O(1).
    #[must_use]
    pub fn place_in_main_list(&self, place: RowPlace) -> bool {
        match place {
            RowPlace::Main(_) => true,
            RowPlace::Variable(_) => false,
            RowPlace::Inequality(k) => self.inequality_rows[k].list == InequalityList::Main,
        }
    }

    /// `true` if the row at `place` is in the list +320. O(1).
    #[must_use]
    pub fn place_in_variable_list(&self, place: RowPlace) -> bool {
        match place {
            RowPlace::Main(_) => false,
            RowPlace::Variable(_) => true,
            RowPlace::Inequality(k) => self.inequality_rows[k].list == InequalityList::Variable,
        }
    }

    /// The first row number of the row at `place`. O(1).
    #[must_use]
    pub fn place_first_number(&self, place: RowPlace) -> i32 {
        match place {
            RowPlace::Main(at) => self.row_numbers(at).first().copied().unwrap_or(-1),
            RowPlace::Variable(k) => self.variable_rows[k].first_number(),
            RowPlace::Inequality(k) => self.inequality_rows[k].number,
        }
    }

    /// `DCM2_matrix_row::set_row_number(0, number)` (0x6db790) of the row at `place`. O(1).
    pub fn set_place_first_number(&mut self, place: RowPlace, number: i32) {
        match place {
            RowPlace::Main(at) => {
                if let Some(first) = self.row_numbers_mut(at).first_mut() {
                    *first = number;
                }
            }
            RowPlace::Variable(k) => match &mut self.variable_rows[k] {
                VariableRow::Matrix(row) => {
                    if let Some(first) = row.numbers.first_mut() {
                        *first = number;
                    }
                }
                VariableRow::Equation { number: n, .. } => *n = number,
            },
            RowPlace::Inequality(k) => self.inequality_rows[k].number = number,
        }
    }

    /// The count of the rows (+64) of the row at `place`. O(1).
    #[must_use]
    pub fn place_n_rows(&self, place: RowPlace) -> i32 {
        match place {
            RowPlace::Main(RowAt::Matrix(i)) => i32::try_from(self.rows[i].numbers.len()).expect("few numbers"),
            RowPlace::Main(RowAt::Equation(_)) => 1,
            RowPlace::Variable(k) => self.variable_rows[k].n_rows(),
            RowPlace::Inequality(k) => self.inequality_rows[k].num_rows,
        }
    }

    /// Remove the row `at` from the list +304. The indices of the other matrix rows and the positions of the
    /// equation rows do not change their order. A matrix row of a child of a dependence row cannot move. O(m + c).
    ///
    /// # Panics
    ///
    /// If a child of a dependence row holds the row.
    pub fn take_main_row(&mut self, at: RowAt) -> VariableRow {
        match at {
            RowAt::Matrix(i) => {
                let row = self.rows.remove(i);
                for k in &mut self.equation_row_after {
                    if *k != NO_EQUATION_ROW && *k > i {
                        *k -= 1;
                    }
                }
                for child in self.dependence_rows.iter_mut().flat_map(|row| row.children.iter_mut()) {
                    if let ChildRow::Row(c) = &mut child.row {
                        assert!(
                            *c != i,
                            "the row of a child of a dependence row moves out of the list +304"
                        );
                        if *c > i {
                            *c -= 1;
                        }
                    }
                }
                VariableRow::Matrix(Box::new(row))
            }
            RowAt::Equation(e) => {
                let number = self.nl_rows[e];
                self.nl_rows[e] = -1;
                self.equation_row_after[e] = NO_EQUATION_ROW;
                VariableRow::Equation { record: e, number }
            }
        }
    }

    /// Put `row` at the tail of the list +304: the first row of the construction order. O(m + c).
    pub fn push_main_tail(&mut self, row: VariableRow) {
        match row {
            VariableRow::Matrix(row) => {
                self.rows.insert(0, *row);
                for k in &mut self.equation_row_after {
                    if *k != NO_EQUATION_ROW {
                        *k += 1;
                    }
                }
                for child in self.dependence_rows.iter_mut().flat_map(|row| row.children.iter_mut()) {
                    if let ChildRow::Row(c) = &mut child.row {
                        *c += 1;
                    }
                }
            }
            VariableRow::Equation { record, number } => {
                let count = self.equation_row_after.len();
                if self.equation_order.len() != count {
                    self.equation_order = (0..count).collect();
                }
                self.equation_order.retain(|&e| e != record);
                self.equation_order.insert(0, record);
                self.equation_row_after[record] = 0;
                self.nl_rows[record] = number;
            }
        }
    }

    /// `DCM2_node::move_to_list(+320, 0)` of the row at `place`: the row goes to the head of the list +320. A row of
    /// the list +320 does not move. The result is the new place. O(m + c).
    pub fn move_to_variable_list(&mut self, place: RowPlace) -> RowPlace {
        match place {
            RowPlace::Variable(_) => place,
            RowPlace::Inequality(k) => {
                self.inequality_rows[k].list = InequalityList::Variable;
                place
            }
            RowPlace::Main(at) => {
                let row = self.take_main_row(at);
                self.variable_rows.push(row);
                RowPlace::Variable(self.variable_rows.len() - 1)
            }
        }
    }

    /// `DCM2_node::move_to_list(+304, 0)` and `DCM2_node::move_to_tail` (0x7307d0) of the row at `place`. The result is
    /// the new place. O(m + c).
    pub fn move_to_main_tail(&mut self, place: RowPlace) -> RowPlace {
        let row = match place {
            RowPlace::Variable(k) => self.variable_rows.remove(k),
            RowPlace::Main(at) => self.take_main_row(at),
            RowPlace::Inequality(k) => {
                self.inequality_rows[k].list = InequalityList::Main;
                return place;
            }
        };
        let at = match &row {
            VariableRow::Matrix(_) => RowAt::Matrix(0),
            VariableRow::Equation { record, .. } => RowAt::Equation(*record),
        };
        self.push_main_tail(row);
        RowPlace::Main(at)
    }
}

impl<F: Application> System<F> {
    /// `DCM2_subdiagram::list(v)` (0xaaa6c0): the list of the new row of `owner`, or `None` for no list. O(t·g) in
    /// the terms and the members.
    ///
    /// - A d or r node with a variable (the cf node +128, `DCM2_v_node::variable_g`): if the variable is a simple
    ///   inequality variable ([`Self::simple_inequality_variable`]) and a member of `s` or the set (`my_set`) of a
    ///   member, the list +320, or no list in the diagnostic mode (+177). Else the row list +304. The minimum test
    ///   does not run.
    /// - An e node: the same test for the variable (slot 2472) of each term that is a variable (slot 2480), from the
    ///   index 0 of the stack (+240). The first variable that passes gives the list +320, or no list in the diagnostic
    ///   mode. Else the row list +304.
    /// - A d node with no variable whose slot 976 (`is_a_minimum`) gives `true`: the list +336 of the minimum rows,
    ///   or in the diagnostic mode the row list +304 for a `required` record and no list for another record. The
    ///   rows of `make_rows` come only from required records. Else the row list +304.
    #[must_use]
    pub fn subdiagram_list(&self, s: &Subdiagram, owner: ListOwner) -> Option<RowList> {
        let inequality_member = |v: Id<GNode>| {
            self.simple_inequality_variable(v) && s.g.iter().any(|r| r.node == v || self.my_set(v) == Some(r.node))
        };
        let variable_list = || (!s.diagnostic).then_some(RowList::Variable);
        match owner {
            ListOwner::Equation(e) => {
                let variables = self.e_nodes[e].terms.iter().map(|t| t.variable);
                for v in variables {
                    if self.is_public_variable(v) && inequality_member(v) {
                        return variable_list();
                    }
                }
                Some(RowList::Main)
            }
            ListOwner::V(node) => {
                let variable = match node {
                    VNode::D(d) => self.variable_of_dimension(d),
                    VNode::R(r) => self.r_nodes[r].variable,
                };
                if let Some(v) = variable {
                    if self.is_public_variable(v) && inequality_member(v) {
                        return variable_list();
                    }
                    return Some(RowList::Main);
                }
                match node {
                    VNode::D(d) if self.is_a_minimum(d) && !s.diagnostic => Some(RowList::Minimum),
                    _ => Some(RowList::Main),
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::arena::Arena;
    use crate::numeric::process::MatrixRow;

    /// A subdiagram with three matrix rows (the records 0, 1, 2) and two equation rows at the positions 1 and 3.
    fn rows() -> Subdiagram {
        let g: Id<GNode> = Arena::new().next_id();
        let mut s = Subdiagram::new(g, false);
        let node = VNode::D(Arena::new().next_id());
        for j in 0..3 {
            s.rows
                .push(MatrixRow::without_record(j, node, 1, i32::try_from(j).unwrap_or(0)));
        }
        s.nl_rows = vec![3, 4];
        s.equation_row_after = vec![1, 3];
        s
    }

    /// A move to the list +320 and back to the tail of the list +304 makes the row the first row of the
    /// construction order. The equation rows keep their place among the other rows.
    #[test]
    fn a_row_goes_to_the_list_320_and_back_to_the_tail() {
        let mut s = rows();
        let place = s
            .find_record_row(RecordRow::Matrix(1))
            .expect("the row of the record 1");
        assert_eq!(place, RowPlace::Main(RowAt::Matrix(1)));
        let moved = s.move_to_variable_list(place);
        assert_eq!(moved, RowPlace::Variable(0));
        assert_eq!(s.rows.len(), 2);
        assert_eq!(s.equation_row_after, vec![1, 2]);
        let back = s.move_to_main_tail(moved);
        assert_eq!(back, RowPlace::Main(RowAt::Matrix(0)));
        assert_eq!(s.rows[0].v, 1);
        assert_eq!(s.equation_row_after, vec![2, 3]);
        assert_eq!(
            s.construction_order(),
            vec![
                RowAt::Matrix(0),
                RowAt::Matrix(1),
                RowAt::Equation(0),
                RowAt::Matrix(2),
                RowAt::Equation(1)
            ]
        );
    }

    /// An equation row keeps its row number in the list +320, and a move to the tail makes it the first row.
    #[test]
    fn an_equation_row_keeps_its_number_in_the_list_320() {
        let mut s = rows();
        let place = s
            .find_record_row(RecordRow::Equation(1))
            .expect("the row of the e record 1");
        let moved = s.move_to_variable_list(place);
        assert_eq!(s.place_first_number(moved), 4);
        assert_eq!(s.nl_rows, vec![3, -1]);
        s.set_place_first_number(moved, -1);
        let back = s.move_to_main_tail(moved);
        assert_eq!(back, RowPlace::Main(RowAt::Equation(1)));
        assert_eq!(s.construction_order()[0], RowAt::Equation(1));
        assert_eq!(s.nl_rows, vec![3, -1]);
    }
}
