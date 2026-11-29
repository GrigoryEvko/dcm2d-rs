//! The numerical occurrences of the solve: the levels of `solve_constraints(1, check_occs)` (0x765850), slot 448 of
//! each row class (`omit_from_solve_constraints(level)`), and `remove_overconstraining_equation` (0x765490).
//!
//! The mode 1 adds the rows of the list +304 level by level (0 thru 4). A row that is not active and has the row
//! number −1 asks slot 448 with the level. If slot 448 gives `false`, the row gets the next row numbers and stays.
//! Each level moves the rows between the lists of the original, thus the sequence of the list changes. The port
//! keeps that sequence in [`Subdiagram::rows`].
//!
//! Measured with `gdb` in the generated CAD model of seed 187 (the second call of `solve_constraints(check, rank,
//! count)`, 0x766e70): slot 448 runs on five rows at the level 0 (a radius row of a RADIUS, the pattern row, a
//! dimension row of a DISTANCE, a radius row of a PATTERN_VALUE, and a dimension row of the type 7), and each row
//! gives 1. The level 1 asks the same rows in the opposite sequence, and the pattern row (its d node has the type
//! 42 and a star) gives 0. The level 2 asks the four other rows in the opposite sequence again. The level 3 keeps
//! the dimension row of the type 7. Each slot 592 is the base `new_parameter_equation` (0x6cf240).

use std::collections::VecDeque;

use dcm_frustum::app::Application;

use super::process::MatrixRow;
use super::solve::RowAt;
use super::subdiagram::Subdiagram;
use crate::model::arena::Id;
use crate::system::System;
use crate::system::e_node::EType;
use crate::system::nodes::{DNode, VNode};

/// The type 5 of `add_yet`: the level 1 adds it.
const TYPE_5: i32 = 5;
/// The type 7 of `add_yet`: the level 3 adds it, and the level 2 does not.
const TYPE_7: i32 = 7;
/// The type 25 of `add_yet`: the level 4 adds it, and the level 2 does not.
const TYPE_25: i32 = 25;
/// The type 40 (a symmetry star bond) of `add_yet`: the level 0 adds it.
const TYPE_40: i32 = 40;

impl<F: Application> System<F> {
    /// `DCM2_matrix_row::add_yet(d, level)` (0x6d50c0, the part of 0x6dc060 after slot 592): `true` if the level adds
    /// the row of the d node `d`. O(1).
    ///
    /// - 0: the d node makes a component equal (`equivalence_constraining(false)`, 0x27b420), or it has the type 40.
    /// - 1: slot 279 (`star_node`) is not the base function and gives a star ([`Self::star_of_d`]), or the type is 5.
    ///   Else the result is `true` if slot 64 (`n_constraints`, the base 0x266950 reads +248) is more than 1.
    /// - 2: the type is not 7 or 25, and the d node is not an internal equal dimension.
    /// - 3: the type is 7.
    /// - 4: the d node is an internal equal dimension, or the type is 25.
    /// - Each other level gives `false`.
    #[must_use]
    pub fn add_yet(&self, d: Id<DNode>, level: i32) -> bool {
        let node = &self.d_nodes[d];
        let kind = node.kind.0;
        match level {
            0 => self.equivalence_constraining(d, false).is_some() || kind == TYPE_40,
            1 => self.star_of_d(d).is_some() || kind == TYPE_5 || node.rows > 1,
            2 => kind != TYPE_7 && !self.an_internal_equal_dimension(d) && kind != TYPE_25,
            3 => kind == TYPE_7,
            4 => self.an_internal_equal_dimension(d) || kind == TYPE_25,
            _ => false,
        }
    }

    /// Slot 448 (`omit_from_solve_constraints(level)`) of the row `at` of the list +304: `true` if the level does not
    /// add the row. O(1).
    ///
    /// - An equation row (the base 0x6cfc20): the opposite of slot 632, the rigid flag of its e node (a
    ///   `DCM_RIGID_LINEAR_EQUATION`).
    /// - A radius row (0x6d55e0): with slot 632 ([`Self::solve_constraints_row`]: the rigid r node), `level != 0`.
    ///   Else `true`. An r node of the port has no variable.
    /// - A pattern row (`DCM2_star_row`, 0x6d9000): slot 592 is the base function (0 with no write), thus the
    ///   opposite of [`Self::add_yet`] of the first star d node (+528 of the star). The row does not read slot 632.
    /// - A pp on l row (0x6d7810): the steps of its slot 632, but without
    ///   `numerical_occ_rigid_renormalised_angle`, then the opposite of [`Self::add_yet`].
    /// - A dimension row and a parametric row (0x6d5ec0): `true` if slot 632 is `false`. Else the opposite of
    ///   [`Self::add_yet`], because slot 592 gives 0.
    ///
    /// # Panics
    ///
    /// For a singular tangent row (task N.4).
    #[must_use]
    pub fn omit_from_solve_constraints(&self, s: &Subdiagram, at: RowAt, level: i32) -> bool {
        let row = match at {
            RowAt::Equation(index) => {
                return self.e_nodes[s.equations[index]].equation.kind != EType::RIGID_LINEAR;
            }
            RowAt::Matrix(i) => &s.rows[i],
        };
        assert!(
            row.singular.is_none(),
            "slot 448 (omit_from_solve_constraints) of a singular tangent row comes with task N.4"
        );
        if row.pattern.is_some() {
            let VNode::D(d) = row.d else {
                unreachable!("the first star d node of a pattern row is a d node");
            };
            return !self.add_yet(d, level);
        }
        if let VNode::R(_) = row.d {
            return !self.solve_constraints_row(row) || level != 0;
        }
        if row.pp_on_l.is_some() {
            return self.pp_on_l_omit_from_solve_constraints(row, level);
        }
        if !self.solve_constraints_row(row) {
            return true;
        }
        let d = match &row.parametric {
            // Slot 592 of a parametric row (0x6d0980) is `new_parameter_equation` (0xad0020) of the two help
            // parameters: the byte +96 of the numeric parameter, which the function clears. Only `unlock_para`
            // (0x71f370) of a locked parameter (+24) sets it, and no parameter of the port is locked. Thus the slot
            // gives 0 with no write.
            Some(p) => p.d,
            None => row.d_node("DCM2_dimension_row::omit_from_solve_constraints (0x6d5ec0)"),
        };
        !self.add_yet(d, level)
    }

    /// `DCM2_pp_on_l_row::omit_from_solve_constraints(level)` (0x6d7810) with its own slot 632. O(1).
    ///
    /// A d node that is not a dimension, a d node whose variable is a rigid equation variable, and an internal equal
    /// dimension go to the test of the level. Each other d node goes to the test only with
    /// [`Self::numerical_occ_rigid_renormalised_distance`] or the rigid bit (+232 bit 0). Else the result is
    /// `true`. The test of the level is the opposite of [`Self::add_yet`], because slot 592 is the base function.
    fn pp_on_l_omit_from_solve_constraints(&self, row: &MatrixRow, level: i32) -> bool {
        let d = row.d_node("DCM2_pp_on_l_row::omit_from_solve_constraints (0x6d7810)");
        let node = &self.d_nodes[d];
        let variable_rigid = || {
            self.v_variable_g(VNode::D(d))
                .is_some_and(|v| self.rigid_equation_variable(v))
        };
        let tested = !super::cache::a_dimension(node.kind)
            || variable_rigid()
            || self.an_internal_equal_dimension(d)
            || self.numerical_occ_rigid_renormalised_distance(d)
            || node.rigid;
        !tested || !self.add_yet(d, level)
    }

    /// The pass of the level `level` of `solve_constraints(1, check_occs)` (0x765850, the decompiled lines 322 to
    /// 390). The result is `true` if the level added a row (`v160`). O(m) and the cost of slot 448.
    ///
    /// The original moves all the rows of the list +304 to a first temporary list. Each move puts the row at the head
    /// of its new list, thus the first temporary list holds the rows in the order of the construction of +304. Then,
    /// for each row from the head of that list:
    ///
    /// 1. A row with an active row number (`n_active_rows`) goes back to the head of +304.
    /// 2. A row with the first row number −1 asks slot 448 ([`Self::omit_from_solve_constraints`]). A row that the
    ///    level does not add gets `omit_row(-1)` and goes to the head of a second temporary list. Each other row gets
    ///    the next row numbers from m (`set_row_numbers_from`), m increases by its count, and the row goes back to the
    ///    head of +304.
    /// 3. Each other row goes to the head of the second temporary list.
    ///
    /// Last, `DCM2_node_list::move_to_list` (0x730b20) moves each row of the second list, from its head, to the head
    /// of +304.
    ///
    /// # Panics
    ///
    /// For a subdiagram with equation rows, whose positions in [`Subdiagram::equation_row_after`] cannot change the
    /// sequence of the e records (task N.4), and for the panics of slot 448.
    pub fn occurrence_level_pass(&self, s: &mut Subdiagram, level: i32) -> bool {
        assert!(
            s.equations.is_empty(),
            "the level pass of solve_constraints (0x765850) with the mode 1 and equation rows comes with task N.4"
        );
        let mut list: VecDeque<usize> = VecDeque::with_capacity(s.rows.len());
        let mut omitted: VecDeque<usize> = VecDeque::new();
        let mut added = false;
        for i in 0..s.rows.len() {
            let row = &s.rows[i];
            if row.n_active_rows() > 0 {
                list.push_front(i);
            } else if row.numbers.first() == Some(&-1) {
                if self.omit_from_solve_constraints(s, RowAt::Matrix(i), level) {
                    s.rows[i].omit_row(-1);
                    omitted.push_front(i);
                } else {
                    let row = &mut s.rows[i];
                    row.set_row_numbers_from(s.m);
                    s.m += i32::try_from(row.numbers.len()).unwrap_or(i32::MAX);
                    list.push_front(i);
                    added = true;
                }
            } else {
                omitted.push_front(i);
            }
        }
        for i in omitted {
            list.push_front(i);
        } // The list from the head is the opposite of the order of the construction.
        let mut old: Vec<Option<MatrixRow>> = std::mem::take(&mut s.rows).into_iter().map(Some).collect();
        s.rows = list
            .iter()
            .rev()
            .map(|&i| old[i].take().expect("each row goes to the list one time"))
            .collect();
        added
    }

    /// `DCM2_subdiagram::remove_overconstraining_equation(J, mode, shift, &row, &k)` (0x765490) of a subdiagram with
    /// the Jacobian `j` and `shift` false: the result is the number of the rows of J that are more than its rank.
    /// O(s³) for the rank.
    ///
    /// A single subdiagram (+176) and a subdiagram with no row give 0. Then `DCM2_matrix_rank(globals, g2, J,
    /// dependence, null, &c, false, shift, 0, null, null)` (0x6812f0) gives the rank r, and the result is m − r. A
    /// result that is not more than 0 gives 0, with no change.
    ///
    /// # Panics
    ///
    /// With linear inequalities (+372: slot 416 of the first inequality row), with `shift` (the count c of the
    /// rank), and for a result that is more than 0: the walk of the row dependence and the removal of a row (task
    /// N.4).
    pub fn remove_overconstraining_equation(&mut self, s: &Subdiagram, j: &dcm_matrix::Matrix, shift: bool) -> i32 {
        if s.single || (s.rows.is_empty() && s.equations.is_empty()) {
            return 0;
        }
        assert!(
            !s.linear_inequalities,
            "slot 416 of the first inequality row in remove_overconstraining_equation (0x765490) is not in the slice"
        );
        assert!(
            !shift,
            "the count of DCM2_matrix_rank with the shift flag in remove_overconstraining_equation (0x765490) comes \
             with task N.4"
        );
        self.maths_frustum_svd_line(j);
        let res = &self.globals.resolutions;
        let rank = dcm_matrix::matrix_rank(j, false, 0, res.angular, res.relative, None, None).rank;
        let excess = s.m - rank;
        assert!(
            excess <= 0,
            "the removal of a row of remove_overconstraining_equation (0x765490) with {excess} rows more than the \
             rank comes with task N.4"
        );
        0
    }
}

impl<F: Application> System<F> {
    /// `DCM2_subdiagram::globally_overconstrained()` (0xab8530): `true` if n < m + k, with k the count of the global
    /// freedoms of the members. O(n · f) in the members and their freedoms.
    ///
    /// Each member that is a geometry (none of the type bits 0xA703800) starts with t = 0 and u = 0. Then each free
    /// component i (fixed type 0), while the member has no active dependee
    /// ([`Self::g_has_active_dependees`]):
    ///
    /// 1. A type in the mask 0x43E17FD with i ≤ 1, and a line (1) with i = 0, increase t.
    /// 2. A type in the mask 0x4080788 with i = 2, a type in the mask 0x10002 with i = 1, the component
    ///    `scale_component1` (3 for the types 7 thru 9, else −1), and the component 4 of the type 9 increase u.
    ///
    /// Then the type of the member selects its group. The types 3 thru 10 make a new group, and add t and u. The
    /// types 0, 2, 12, and 17 compare the concentric class (+152) with the class c of the first group: the first
    /// member gives c and adds t, and a different class makes a new group and adds t. The types 1 and 16 compare the
    /// parallel class (+148) with c: the first member gives c and adds t and u, and a different class makes a new
    /// group and adds t and u. Last, k = min(T, 3) + (U > 0), with 3 for k = 4 and U > 0, and k − 1 for one group.
    /// No member gives k = −1.
    ///
    /// # Panics
    ///
    /// For a free component of the types 4, 5, 6, 18, 20, and 21 (the mask 0x340070): the walk of the owner of the
    /// list of the member (slot 13 of the list +120) and `my_set` (task N.4).
    #[must_use]
    pub fn subdiagram_globally_overconstrained(&self, s: &Subdiagram) -> bool {
        if s.g.is_empty() {
            return s.n < s.m - 1;
        }
        let (mut class, mut total_t, mut total_u, mut groups) = (0, 0, 0, 1);
        for r in &s.g {
            let geometry = self.geometry(r.node);
            if geometry.type_bit & 0x0A70_3800 != 0 {
                continue;
            }
            let kind = geometry.kind.0;
            let (mut t, mut u) = (0, 0);
            let mut i = 0;
            while !self.g_has_active_dependees(s, r.node) && i < self.n_freedoms(r.node) {
                let component = i;
                i += 1;
                if r.fixed.get(component).copied() != Some(0) {
                    continue;
                }
                let bit = u32::try_from(kind).ok().filter(|&k| k <= 26).map_or(0, |k| 1_u64 << k);
                if bit & 0x43E_17FD != 0 {
                    if component <= 1 {
                        t += 1;
                    }
                } else if kind == 1 && component == 0 {
                    t += 1;
                }
                assert!(
                    bit & 0x34_0070 == 0,
                    "the walk of the list owner of globally_overconstrained (0xab8530) for the type {kind} comes with \
                     task N.4"
                );
                let rotation = if bit & 0x408_0788 != 0 {
                    Some(2)
                } else if bit & 0x1_0002 != 0 {
                    Some(1)
                } else {
                    None
                };
                let scale = if (7..=9).contains(&kind) { Some(3) } else { None };
                if rotation == Some(component) || scale == Some(component) || (kind == 9 && component == 4) {
                    u += 1;
                }
            }
            let bit = u32::try_from(kind).ok().filter(|&k| k <= 17).map_or(0, |k| 1_u32 << k);
            if bit & 0x7F8 != 0 {
                groups += 1;
                total_t += t;
                total_u += u;
            } else if bit & 0x2_1005 != 0 {
                let own = self.g_nodes[r.node].classes[1];
                if class == 0 {
                    total_t += t;
                    class = own;
                } else if class != own {
                    groups += 1;
                    total_t += t;
                }
            } else if bit & 0x1_0002 != 0 {
                let own = self.g_nodes[r.node].classes[0];
                if class == 0 {
                    total_t += t;
                    total_u += u;
                    class = own;
                } else if class != own {
                    groups += 1;
                    total_t += t;
                    total_u += u;
                }
            }
        }
        let rotations = i32::from(total_u > 0);
        let mut k = rotations + total_t.min(3);
        if k == 4 {
            k = rotations + 2;
        }
        if groups == 1 {
            k -= 1;
        }
        s.n < s.m + k
    }
}

#[cfg(test)]
mod tests {
    use crate::model::kinds::ConstraintKind;
    use crate::numeric::subdiagram::tests::free_angle_lines;

    /// The levels of `add_yet` for the third d node (one row) as the type 7, and as a DISTANCE. The level 5 adds
    /// nothing. Two rows add a DISTANCE at the level 1.
    #[test]
    fn add_yet_adds_the_type_7_at_the_level_3_and_a_distance_at_the_level_2() {
        let (mut s, _, d) = free_angle_lines();
        let d = d[2];
        s.d_nodes[d].kind = ConstraintKind(7);
        s.d_nodes[d].rows = 1;
        let levels: Vec<bool> = (0..=5).map(|level| s.add_yet(d, level)).collect();
        assert_eq!(levels, [false, false, false, true, false, false]);
        s.d_nodes[d].kind = ConstraintKind::DISTANCE;
        let levels: Vec<bool> = (0..=5).map(|level| s.add_yet(d, level)).collect();
        assert_eq!(levels, [false, false, true, false, false, false]);
        s.d_nodes[d].rows = 2;
        assert!(s.add_yet(d, 1));
    }
}
