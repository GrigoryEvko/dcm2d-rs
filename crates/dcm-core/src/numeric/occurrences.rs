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

use dcm_matrix::matrix_rank_with_shifted_dependence;

use super::RowDependence;
use super::process::MatrixRow;
use super::rank::zero_matrix_values;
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
    /// - An equal derivative row (0x6cfc70): [`Self::equal_derivative_omit_from_solve_constraints`].
    /// - A parameter row and a scale row (0x6cfc60): `level != 0`.
    /// - A singular tangent row (0x6cfc40): `level != 3`.
    #[must_use]
    pub fn omit_from_solve_constraints(&self, s: &Subdiagram, at: RowAt, level: i32) -> bool {
        let row = match at {
            RowAt::Equation(index) => {
                return self.e_nodes[s.equations[index]].equation.kind != EType::RIGID_LINEAR;
            }
            RowAt::Matrix(i) => &s.rows[i],
        };
        // `DCM2_sing_tang_para_row::omit_from_solve_constraints` (0x6cfc40), also slot 448 of a singular tangent row:
        // only the level 3 adds the row.
        if row.singular.is_some() {
            return level != 3;
        }
        // `DCM2_pgm_loop_dimension_row::omit_from_solve_constraints` (0x6e32f0): not slot 370 of the hub
        // (`is_centroid`).
        if let Some(lr) = &row.loop_row {
            return !self.hub_is_centroid(lr.hub);
        }
        // Slot 448 of a scale row is `DCM2_parameter_row::omit_from_solve_constraints` (0x6cfc60).
        if row.scale.is_some() {
            return level != 0;
        }
        if row.pattern.is_some() {
            // `DCM2_star_row::omit_from_solve_constraints` (0x6d9000): slot 592 (`preferred_occ_row`) first.
            if self.star_row_preferred_occ_row(row) {
                return level != 4;
            }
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
        if let Some(e) = &row.equal_derivative {
            return self.equal_derivative_omit_from_solve_constraints(e, level);
        }
        // `DCM2_parameter_row::omit_from_solve_constraints` (0x6cfc60). A var row has its own slot (0x6cfc50), which
        // gives 1.
        if let Some(p) = row.parameter.as_deref() {
            return p.kind == super::parameter_row::ParameterRowKind::Var || level != 0;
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
        !self.pp_on_l_solve_constraints_row(row) || !self.add_yet(d, level)
    }

    /// The steps of `DCM2_pp_on_l_row::solve_constraints_row` (slot 632) that 0x6d7810 and 0x6d8770 copy, without
    /// `numerical_occ_rigid_renormalised_angle`: `true` for a d node that is not a dimension, a d node whose variable
    /// is a rigid equation variable, an internal equal dimension, [`Self::numerical_occ_rigid_renormalised_distance`],
    /// or the rigid bit (+232 bit 0). O(1).
    fn pp_on_l_solve_constraints_row(&self, row: &MatrixRow) -> bool {
        let d = row.d_node("DCM2_pp_on_l_row::solve_constraints_row (0x6d7810)");
        let node = &self.d_nodes[d];
        let variable_rigid = || {
            self.v_variable_g(VNode::D(d))
                .is_some_and(|v| self.rigid_equation_variable(v))
        };
        !super::cache::a_dimension(node.kind)
            || variable_rigid()
            || self.an_internal_equal_dimension(d)
            || self.numerical_occ_rigid_renormalised_distance(d)
            || node.rigid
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
    /// The equation rows of a local subdiagram move with the other rows ([`Subdiagram::set_construction_order`]).
    /// Slot 632 of an equation row is `false` (a rigid linear equation gets no row), thus slot 448 omits it at each
    /// level.
    ///
    /// # Panics
    ///
    /// For the panics of slot 448.
    pub fn occurrence_level_pass(&self, s: &mut Subdiagram, level: i32) -> bool {
        let mut list: VecDeque<RowAt> = VecDeque::with_capacity(s.rows.len() + s.nl_rows.len());
        let mut omitted: VecDeque<RowAt> = VecDeque::new();
        let mut added = false;
        for at in s.construction_order() {
            let numbers = s.row_numbers(at);
            if numbers.iter().any(|&x| x >= 0) {
                list.push_front(at);
            } else if numbers.first() == Some(&-1) {
                if self.omit_from_solve_constraints(s, at, level) {
                    s.row_numbers_mut(at).fill(-1);
                    omitted.push_front(at);
                } else {
                    let m = s.m;
                    let numbers = s.row_numbers_mut(at);
                    for (number, i) in numbers.iter_mut().zip(0..) {
                        *number = m + i;
                    }
                    s.m += i32::try_from(numbers.len()).unwrap_or(i32::MAX);
                    list.push_front(at);
                    added = true;
                }
            } else {
                omitted.push_front(at);
            }
        }
        for at in omitted {
            list.push_front(at);
        }
        // The list from the head is the opposite of the order of the construction.
        let order: Vec<RowAt> = list.into_iter().rev().collect();
        s.set_construction_order(&order);
        added
    }

    /// `DCM2_subdiagram::remove_overconstraining_equation(J, mode, shift, &row, &k)` (0x765490) of a subdiagram with
    /// the square Jacobian `j` (s × s): the result is the number e of the rows of J that are more than its rank. A
    /// row that the function removes gets the number `~mode` (slot 616, `DCM2_matrix_row::remove_row`, 0x6d55b0).
    /// O(s³) for the rank, and O(m²) for the walk.
    ///
    /// 1. A single subdiagram (+176) and a subdiagram with no row give 0.
    /// 2. `DCM2_matrix_rank(globals, g2, J, dependence, null, &c, false, shift, 0, null, null)` (0x6812f0,
    ///    [`matrix_rank_with_shifted_dependence`]) gives the rank r, the count c, and the values of a
    ///    `DCM2_row_dependence` (a failure gives the values of `zero_matrix`). e = m − r, and with `shift` e − c. An
    ///    e of 0 or less gives 0 with no change.
    /// 3. With "use best code" (manager globals +19), with a row that has the byte +69, or with t nodes (+376,
    ///    [`Self::subdiagram_t_nodes`]), the dependence gets [`RowDependence::eliminate_weak_dependences`].
    /// 4. The walk of the row numbers i from m − 1 down to 0, for each dependent i (`A > d_i` is false). For each row
    ///    from the head of the list +304 without the byte +69: a row with a count not more than e, the first number
    ///    i, slot 584 (`possible_occ_row(false)`, [`Self::possible_occ_row`]), and only dependent numbers is the
    ///    row: all its numbers go. Else the first row with a count that is not 1 and slot 584 with `true` keeps the
    ///    component k of the number i, if it has one, as the second choice.
    /// 5. After the walk, the second choice gives the row and its component k, and the byte +145 becomes 1. With no
    ///    row, the result is 0.
    /// 6. The mode 3 calls slot 600 (`mark_occ_row(k, true, 0)`, [`Self::mark_occ_row`]). Each other mode calls slot
    ///    616 (`remove_row(k, ~mode)`): the component k, or each component for k = −1, gets the number `~mode`. Then
    ///    m becomes 0, and each number of each row that is not negative, in the order of the construction, gets the
    ///    next number (`set_row_number`, [`Subdiagram::renumber_components`]).
    ///
    /// An equation row of a local subdiagram is never the row of the walk: its byte +69 is 0 after the clear of the
    /// occurrence path, its count is 1, and slot 584 (the base 0x6cfcb0) gives its slot 632, which is `false`
    /// because a rigid linear equation gets no row. Thus the walk reads only the rows of [`Subdiagram::rows`]. The
    /// equation rows get their new numbers with the other rows.
    ///
    /// # Panics
    ///
    /// For slot 584 of a pattern row (the d node +544 of its star), and for the panics of [`Self::mark_occ_row`] (task
    /// N.4).
    pub fn remove_overconstraining_equation(
        &mut self,
        s: &mut Subdiagram,
        j: &dcm_matrix::Matrix,
        mode: i32,
        shift: bool,
    ) -> i32 {
        if s.single || (s.rows.is_empty() && s.equations.is_empty()) {
            return 0;
        }
        // With +372, slot 416 of the first inequality row of the list +328.
        assert!(
            !s.linear_inequalities || s.inequality_rows.is_empty(),
            "the inequality row of the list +328 in the occurrence rank with +372 comes with task C.1lc"
        );
        self.maths_frustum_svd_line(j);
        let res = &self.globals.resolutions;
        let (rank, values) =
            matrix_rank_with_shifted_dependence(j, false, shift, 0, res.angular, res.relative, None, None);
        let side = j.rows();
        let mut dependence =
            RowDependence::of_values(res.angular, values.unwrap_or_else(|| zero_matrix_values(side, side)));
        let mut excess = s.m - rank.rank;
        if shift {
            excess -= rank.count;
        }
        if excess <= 0 {
            return 0;
        }
        let occ_rows = s.rows.iter().any(|row| row.occ);
        let t_nodes = self.subdiagram_t_nodes(s);
        if self.globals.use_best_code || occ_rows || t_nodes {
            dependence.eliminate_weak_dependences();
        }
        let independent = |i: i32| usize::try_from(i).is_ok_and(|i| dependence.base_independent(i));
        let mut second: Option<(usize, i32)> = None;
        let mut chosen = None;
        'numbers: for number in (0..s.m).rev() {
            if independent(number) {
                continue;
            }
            for index in (0..s.rows.len()).rev() {
                let row = &s.rows[index];
                if row.occ {
                    continue;
                }
                let count = i32::try_from(row.numbers.len()).unwrap_or(i32::MAX);
                let whole = excess >= count
                    && row.numbers.first() == Some(&number)
                    && self.possible_occ_row(row, false, t_nodes)
                    && row.numbers.iter().all(|&x| x < 0 || !independent(x));
                if whole {
                    chosen = Some((index, -1));
                    break 'numbers;
                }
                if second.is_none() && count != 1 && self.possible_occ_row(row, true, t_nodes) {
                    if let Some(k) = row.numbers.iter().position(|&x| x == number) {
                        second = Some((index, i32::try_from(k).unwrap_or(i32::MAX)));
                    }
                }
            }
        }
        let (index, k) = match chosen {
            Some(c) => c,
            None => {
                let Some(c) = second else {
                    return 0;
                };
                s.removed_occ_component = true;
                c
            }
        };
        if mode == 3 {
            // Measured with `gdb` in the generated CAD model of seed 469 (step 258): the original calls the mode 3 in
            // a subdiagram of five lines (two fixed neighbours), and `resolvable` gives 0.
            self.mark_occ_row(s, index, k, true, 0);
        } else {
            let row = &mut s.rows[index];
            match usize::try_from(k) {
                Ok(k) => row.numbers[k] = !mode,
                Err(_) => row.omit_row(!mode),
            }
            // `DCM2_equal_derivative_row::remove_row` (0x6d56d0): the same writes, then the p node tests.
            if let Some(e) = &s.rows[index].equal_derivative {
                self.equal_derivative_remove_row(e);
            }
        }
        s.renumber_components(|x| x >= 0);
        excess
    }

    /// Slot 584 (`possible_occ_row(a1)`) of a row of the list +304: `true` if the row can go out of the solve.
    /// O(1).
    ///
    /// - A dimension row (0x6d46e0): `false` with `a1` and the bit 0 of +296 or the type 2 (CONCENTRIC), and
    ///   `false` if one end (the g node of the first bond, or of its pair) has the global fixed state 1. Else slot
    ///   632 ([`Self::solve_constraints_row`]).
    /// - A radius row and an equation row (the base 0x6cfcb0): slot 632.
    /// - A pp on l row (0x6d8770): `false` if one of its two points (+72 and +80) has the global fixed state 1. Else
    ///   the tests of its own slot 632, as [`Self::omit_from_solve_constraints`] without the level.
    /// - A parametric row (0x6cfe50) and a singular tangent row (0x6cfcc0): "use best code" (manager globals +19).
    ///   The parametric row reads the t nodes first (`t_nodes`, the byte +376 of the subdiagram): with one row
    ///   number (+64), the result is `true`.
    /// - A pattern row (`DCM2_star_row::possible_occ_row`, 0x6d2960): `false` if `gact_node`, `goth_node`, or the g
    ///   node of the first bond of the third star d node (+544) of its star has the global fixed state 1.
    /// - An equal derivative row (0x6d3240): [`Self::equal_derivative_possible_occ_row`].
    /// - A parameter row (0x6d5f30, 0x6cfce0): [`Self::parameter_possible_occ_row`].
    /// - A scale row (0x6cfce0): `false`.
    #[must_use]
    pub fn possible_occ_row(&self, row: &MatrixRow, a1: bool, t_nodes: bool) -> bool {
        // Slot 584 of a scale row is 0x6cfce0, which gives 0.
        if row.scale.is_some() {
            return false;
        }
        // `DCM2_pgm_loop_dimension_row::possible_occ_row` (0x6d01b0): slot 370 of the hub (`is_centroid`), and not
        // the argument.
        if let Some(lr) = &row.loop_row {
            return self.hub_is_centroid(lr.hub) && !a1;
        }
        // The two parametric subclasses of the singular tangent row have 0x6cfce0, which gives 0.
        if let Some(st) = &row.singular
            && st.class != super::singular_tangent_row::SingularClass::Tangent
        {
            return false;
        }
        // `DCM2_parametric_row::possible_occ_row` (0x6cfe50): with t nodes (the byte +376 of the subdiagram of the
        // row) and one row number (the count +64), the result is `true`.
        if row.parametric.is_some() && row.numbers.len() == 1 && t_nodes {
            return true;
        }
        if row.parametric.is_some() || row.singular.is_some() {
            return self.globals.use_best_code;
        }
        if let Some(e) = &row.equal_derivative {
            return self.equal_derivative_possible_occ_row(e, a1);
        }
        if row.parameter.is_some() {
            return self.parameter_possible_occ_row(row, a1);
        }
        if let Some(star) = row.pattern {
            let ends = [self.gact_node(star), self.goth_node(star), self.star_third_node(star)];
            return ends.iter().all(|&g| self.global_fixed_state(g) != 1);
        }
        let VNode::D(d) = row.d else {
            return self.solve_constraints_row(row);
        };
        let fixed = |h| self.global_fixed_state(self.bonds[h].g_node) == 1;
        let [h1, h2] = self.d_nodes[d].bonds;
        if let Some(pp) = &row.pp_on_l {
            if [pp.p1, pp.p2].iter().any(|&g| self.global_fixed_state(g) == 1) {
                return false;
            }
            return self.pp_on_l_solve_constraints_row(row);
        }
        let node = &self.d_nodes[d];
        if a1 && (node.flags & 1 != 0 || node.kind.0 == 2) || fixed(h1) || fixed(h2) {
            return false;
        }
        self.solve_constraints_row(row)
    }

    /// Slot 600 (`mark_occ_row(k, mark, status)`) of the row `index` of the list +304. O(k) in the components.
    ///
    /// The dimension row (0x6d62f0, also of a parametric row), the radius row (0x6d6250), the pp on l row
    /// (0x6d61b0), and the equation row (0x6d6390) have the same steps: with `mark`, the component k (or each
    /// component for k = −1) gets the number −4, else −1. Then slot 608 (the base `mark_occ_vn`, 0x6d29c0,
    /// `Self::mark_occ_vn`) of the v node of the row (+72, and +96 for a pp on l row). A pattern row
    /// (`DCM2_star_row::mark_occ_row`, 0x6d66f0) calls `mark_occ_vn` for each of the three star d nodes of its star
    /// (+528, +536, and +544), with the numbers of the row. A midstar row has the steps of the dimension row, and its
    /// slot 608 (`DCM2_midstar_row::mark_occ_vn`, 0x6d2b50) calls the base `mark_occ_vn` for each of the three star d
    /// nodes of the star of its d node (slot 297). A scale row has the base function (0x6d5b00), which writes the
    /// numbers and calls no `mark_occ_vn`.
    ///
    /// # Panics
    ///
    /// For a singular tangent row (0x6d6800: the byte +72 of the v record of `dnode_with_nv`), task N.4, and for a
    /// star d node with no v record (the original reads a null record).
    pub fn mark_occ_row(&self, s: &mut Subdiagram, index: usize, k: i32, mark: bool, status: i32) {
        let row = &mut s.rows[index];
        // `DCM2_equal_derivative_row::mark_occ_row` (0x6d6f20) without `mark` has the steps of the dimension row.
        assert!(
            !mark || row.equal_derivative.is_none(),
            "DCM2_equal_derivative_row::mark_occ_row (0x6d6f20) with the mark (remove_equal_pnodes and slot 202 of \
             the d node) comes with task C.1fc"
        );
        assert!(
            row.singular.is_none(),
            "DCM2_singular_tangent_row::mark_occ_row (0x6d6800) comes with task N.4"
        );
        // `DCM2_pgm_loop_dimension_row::mark_occ_row` (0x6d9530) does nothing for a hub that is not a centroid
        // (slot 370). The row of a centroid hub stops at its constructor.
        if row.loop_row.is_some() {
            return;
        }
        let number = if mark { -4 } else { -1 };
        match usize::try_from(k) {
            Ok(k) => row.numbers[k] = number,
            Err(_) => row.omit_row(number),
        }
        // The base `DCM2_matrix_row::mark_occ_row` (0x6d5b00) of a scale row writes only the numbers.
        if row.scale.is_some() {
            return;
        }
        let negative = i32::try_from(row.numbers.iter().filter(|&&x| x < 0).count()).unwrap_or(i32::MAX);
        let records = match row.pattern.or(row.midstar) {
            Some(star) => self
                .star_data_of(star)
                .d_nodes
                .map(|d| {
                    let d = d.expect("a star g node has three star d nodes");
                    s.v.iter()
                        .position(|v| v.node == VNode::D(d))
                        .expect("slot 824 (numeric_v) of a star d node of a pattern row gives its v record")
                })
                .to_vec(),
            None => vec![row.v],
        };
        for v in records {
            Self::mark_occ_vn(&mut s.v[v], negative, k, mark, status);
        }
    }

    /// `DCM2_matrix_row::mark_occ_vn(v, k, mark, status)` (0x6d29c0) of the v record `v` (slot 824 of the v node).
    /// `negative` is the count of the numbers of the row that are negative. O(r) in the rows of the record.
    ///
    /// - With `mark`: the status of the row k (or each status for k = −1) becomes `status`. The constraint
    ///   correction (+56) becomes `negative`.
    /// - Else for k = −1: each status becomes 3, and the correction becomes 0. Else the status of the row k becomes 3,
    ///   and the correction decreases by 1.
    fn mark_occ_vn(v: &mut super::subdiagram::NumericV, negative: i32, k: i32, mark: bool, status: i32) {
        let k = usize::try_from(k).ok();
        if mark {
            match k {
                Some(k) => v.statuses[k] = status,
                None => v.statuses.fill(status),
            }
            v.constraint_correction = negative;
            return;
        }
        match k {
            Some(k) => {
                v.statuses[k] = 3;
                v.constraint_correction -= 1;
            }
            None => {
                v.statuses.fill(3);
                v.constraint_correction = 0;
            }
        }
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
            while !self.g_has_active_dependees(s, r.node) && i < self.subdiagram_n_freedoms(s, r.node) {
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

    /// The mark of the mode 3 gives the number −4 and the status 0 to the row, and the constraint correction is the
    /// count of the negative numbers. The unmark of one component gives −1, the status 3, and one less correction.
    #[test]
    fn mark_occ_row_marks_the_row_and_its_v_record() {
        use crate::numeric::process::MatrixRow;
        use crate::numeric::subdiagram::{NumericV, Subdiagram};
        use crate::system::nodes::VNode;
        let (s, [l1, ..], d) = free_angle_lines();
        let mut sub = Subdiagram::new(l1, false);
        let mut v = NumericV::new(VNode::D(d[2]));
        v.set_nrows(2);
        sub.rows.push(MatrixRow::of_record(0, &v, 0));
        sub.v.push(v);
        s.mark_occ_row(&mut sub, 0, -1, true, 0);
        assert_eq!(sub.rows[0].numbers, [-4, -4]);
        assert_eq!(
            (sub.v[0].statuses.clone(), sub.v[0].constraint_correction),
            (vec![0, 0], 2)
        );
        s.mark_occ_row(&mut sub, 0, 1, false, 0);
        assert_eq!(sub.rows[0].numbers, [-4, -1]);
        assert_eq!(
            (sub.v[0].statuses.clone(), sub.v[0].constraint_correction),
            (vec![0, 3], 1)
        );
        s.mark_occ_row(&mut sub, 0, -1, false, 0);
        assert_eq!(
            (sub.v[0].statuses.clone(), sub.v[0].constraint_correction),
            (vec![3, 3], 0)
        );
    }

    /// The equation rows keep their sequence in the order of the construction, and a new order moves them with the
    /// matrix rows. The walk of the components renumbers in that order.
    #[test]
    fn the_construction_order_moves_the_equation_rows() {
        use crate::numeric::process::MatrixRow;
        use crate::numeric::solve::RowAt;
        use crate::numeric::subdiagram::{NumericV, Subdiagram};
        use crate::system::nodes::VNode;
        let (_, [l1, ..], d) = free_angle_lines();
        let mut sub = Subdiagram::new(l1, false);
        for &x in &d[..2] {
            sub.rows.push(MatrixRow::of_record(0, &NumericV::new(VNode::D(x)), 0));
        }
        (sub.nl_rows, sub.equation_row_after, sub.equation_order) = (vec![-1, -1], vec![1, 1], vec![1, 0]);
        let order = sub.construction_order();
        let expected = [
            RowAt::Matrix(0),
            RowAt::Equation(1),
            RowAt::Equation(0),
            RowAt::Matrix(1),
        ];
        assert_eq!(order, expected);
        let reversed: Vec<RowAt> = order.iter().rev().copied().collect();
        sub.set_construction_order(&reversed);
        assert_eq!(sub.equation_row_after, [1, 1]);
        assert_eq!(sub.equation_order, [0, 1]);
        sub.renumber_components(|_| true);
        assert_eq!(
            (
                sub.rows[0].numbers.clone(),
                sub.nl_rows.clone(),
                sub.rows[1].numbers.clone()
            ),
            (vec![0], vec![1, 2], vec![3])
        );
    }

    /// A child of a dependence row keeps its matrix row when a new order of the construction moves the row, as the
    /// pointer of the original does. A child of the list +336 does not change.
    #[test]
    fn the_construction_order_keeps_the_rows_of_the_dependence_children() {
        use std::cell::RefCell;

        use crate::numeric::dependence_row::{ChildRow, DependenceChild, DependenceRow};
        use crate::numeric::process::MatrixRow;
        use crate::numeric::solve::RowAt;
        use crate::numeric::subdiagram::{NumericV, Subdiagram};
        use crate::system::nodes::VNode;
        let (_, [l1, l2, ..], d) = free_angle_lines();
        let mut sub = Subdiagram::new(l1, false);
        for &x in &d[..3] {
            sub.rows.push(MatrixRow::of_record(0, &NumericV::new(VNode::D(x)), 0));
        }
        let child = |row| DependenceChild {
            row,
            matrix: RefCell::new(Vec::new()),
        };
        sub.dependence_rows.push(DependenceRow {
            v: 0,
            d: d[0],
            dependent: l1,
            dependee: l2,
            identical: Vec::new(),
            angle_step: 0.0,
            step: 0.0,
            children: vec![
                child(ChildRow::Row(0)),
                child(ChildRow::Row(2)),
                child(ChildRow::Minimum(0)),
            ],
        });
        sub.set_construction_order(&[RowAt::Matrix(2), RowAt::Matrix(0), RowAt::Matrix(1)]);
        let rows: Vec<ChildRow> = sub.dependence_rows[0].children.iter().map(|c| c.row).collect();
        assert_eq!(rows, [ChildRow::Row(1), ChildRow::Row(0), ChildRow::Minimum(0)]);
        assert_eq!(sub.rows[1].d, VNode::D(d[0]));
        assert_eq!(sub.rows[0].d, VNode::D(d[2]));
    }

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
