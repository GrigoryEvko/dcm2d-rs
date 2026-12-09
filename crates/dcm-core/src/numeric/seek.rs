//! `DCM2_idimension_system::seek_numerical` (0x648f90, notes section 36.3) and the path of the backdoor
//! `DCM2_set_all_numerical` in `resolve_more` (0x64a0a0).

use dcm_frustum::app::Application;

use super::params::{ANALYSE_OVERDEFINED, ANALYSE_UNSOLVED, SubResolvabilityParameters};
use super::subdiagram::Subdiagram;
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::{NodeList, move_all, move_to_head, move_to_list, nodes_of};
use crate::options::keys::SOLVE_NON_ALGEBRAIC;
use crate::system::nodes::{FixedState, GNode, UNMOVABLE_IF_FIXED, VNode};
use crate::system::{Partition, System};

/// The type bits of a set geometry (0x4000380).
const SET_TYPE_BITS: u32 = 0x0400_0380;

/// The geometry type 15: `seek_numerical` gives a node of this type back to `unresolved_list`.
const TYPE_15: GeometryKind = GeometryKind(15);

impl<F: Application> System<F> {
    /// The path of `resolve_more(global)` (0x64a0a0, from 0x64a5b0) when the manager globals byte +236 or +237 is
    /// set: while `unknown_list` has a node, move `unknown_list` into `unresolved_list` and call
    /// `seek_numerical(build_for_global_subdiagram(global, 0, 0), false, global, false, false)`. The result is
    /// `true`. O(n) calls of `seek_numerical`.
    ///
    /// # Panics
    ///
    /// Where `seek_numerical` panics.
    pub fn resolve_all_numerically(&mut self, p: Id<Partition>, global: bool) -> bool {
        let (unknown, unresolved) = (self.partitions[p].unknown, self.partitions[p].unresolved);
        while self.g_lists[unknown].head().is_some() {
            move_list(self, unknown, unresolved);
            let params = SubResolvabilityParameters::global(global, false, false);
            self.seek_numerical(p, params, false, global, false, false);
        }
        true
    }

    /// `DCM2_idimension_system::unmovable` of a g node: `DCM2_g_node::unmovable(null)` (slot 94, 0x5e6530). O(m) in
    /// the members of a set.
    ///
    /// For a node of a partition list, the slots 7 (`owning_set`) and 10 of the list give a null value, thus the set
    /// steps do not occur. `contains_fixed` (slot 87, 0x5e5a30) is `+140 == 0`. With bit 3 of +492, the result is
    /// `contains_fixed`: the node is fixed. Without that bit, the result is `true` if the fixed state (+140) is not 2
    /// (free).
    ///
    /// For a member of a set (`my_set`), the fixed state s of the set replaces the own state: a fixed member gives
    /// `true`, a frozen member with bit 31 of +488 gives `true`, a free or frozen member gives `true` if s is not 2,
    /// and then `contains_fixed`. Then the result is slot 94 of the set. A set g node has its own slot 94
    /// ([`Self::set_unmovable`]).
    ///
    /// The evidence is the disassembly of 0x5e6530. 0x5e6552 tests bit 3 of +492. Without the bit, 0x5e6570 returns 1
    /// if +140 is not 2, and a free node gets the result of slot 87 (0x5e65cb). With the bit, the code goes to 0x5e65c4
    /// and returns the result of slot 87.
    #[must_use]
    pub fn unmovable(&self, g: Id<GNode>) -> bool {
        if self.is_app_set(g) {
            return self.set_unmovable(g);
        }
        let node = &self.g_nodes[g];
        let set = self.my_set(g);
        let test_state = match set {
            Some(s) => {
                let state = self.g_nodes[s].fixed;
                match node.fixed.0 {
                    0 => return true,
                    1 if node.flags & 0x8000_0000 != 0 => return true,
                    1 | 2 => Some(state),
                    _ => None,
                }
            }
            None if node.flags_492 & UNMOVABLE_IF_FIXED != 0 => None,
            None => Some(node.fixed),
        };
        if test_state.is_some_and(|state| state != FixedState::FREE) {
            return true;
        }
        if node.fixed == FixedState::FIXED {
            return true;
        }
        set.is_some_and(|s| self.set_unmovable(s))
    }

    /// `true` if `seek_numerical` (0x648f90, lines 212 to 220 of the decompiled text) gives the seed back to
    /// `unresolved_list`: the node is unmovable, or its status is 0 or 11, or it is not a set and it has the type 15
    /// or no active bond, no active radius bond, and no active cf node (`DCM2_g_node::n_active_cf`,
    /// [`Self::n_active_cf`]). Thus a variable with an active cf node is a seed.
    #[must_use]
    pub fn not_a_numeric_seed(&self, g: Id<GNode>) -> bool {
        let node = &self.g_nodes[g];
        let status = self.s_status(g);
        let free = node.bond_counts.0[0] == 0 && node.radius_bond_counts.0[0] == 0 && self.n_active_cf(g) == 0;
        self.unmovable(g)
            || status == 0
            || status == 11
            || (self.geometry(g).type_bit & SET_TYPE_BITS == 0 && (self.geometry(g).kind == TYPE_15 || free))
    }

    /// The drag test of a variable seed in `seek_numerical` (0x648f90, decompiled lines 226 thru 267): `true` if the
    /// seed goes back to `unresolved_list` (LABEL_58). O(1).
    ///
    /// Slot 309 (`variable_g`) of the seed gives the variable, and `variable_v` its v node. If the v node depends on an
    /// inequality (the bit 0 of +228), each end of the v node is tested: the circle of the radius bond of an r node
    /// (slot 7, `an_r_node`), or the ends of the two bonds of a d node (slot 3, `a_d_node`), in this order. An end
    /// with the fixed state 0 (+140) that is dragged (`being_dragged_complete`, 0x42ece0) gives `true`. Thus, in a
    /// drag, the variable of a d node to the dragged point is not a seed while the point is fixed: the ineq session
    /// 534 (measured with `gdb`) then unfixes the point, and the next seek has the point as a member.
    fn inequality_seed_dragged(&self, seed: Id<GNode>) -> bool {
        if !self.is_public_variable(seed) && self.g_nodes[seed].variable.is_none() {
            return false;
        }
        let ends = match self.variable_v(seed) {
            Some(VNode::R(r)) if self.r_nodes[r].depends_on_inequality => {
                vec![self.radius_bonds[self.r_nodes[r].bond].g_node]
            }
            Some(VNode::D(d)) if self.d_nodes[d].depends_on_inequality => {
                self.d_nodes[d].bonds.iter().map(|&h| self.bonds[h].g_node).collect()
            }
            _ => return false,
        };
        ends.into_iter()
            .any(|g| self.g_nodes[g].fixed == FixedState::FIXED && self.being_dragged_complete(g))
    }

    /// `DCM2_g_node::being_dragged_complete()` (0x42ece0): the drag status of the node, of its graph node (its set),
    /// or of its original set (`my_original_set`, 0x5e3d20) is not 0. O(1).
    #[must_use]
    pub fn being_dragged_complete(&self, g: Id<GNode>) -> bool {
        self.drag_status(g) != 0
            || self.drag_status(self.graph_node(g)) != 0
            || self.g_nodes[g]
                .original_set
                .is_some_and(|set| self.drag_status(set) != 0)
    }

    /// `DCM2_idimension_system::seek_numerical(params, single, a3, a4, a5)` (0x648f90, notes section 36.3). The
    /// result is `true` if a subdiagram becomes a plan node.
    ///
    /// With `use_t_nodes` (0xaf7ca0), a named stop (refer to the module `t_nodes`). A variable g node with an active cf
    /// node is a seed (slot 309), as each other node.
    ///
    /// After `resolvable` and its abort test:
    ///
    /// - The state 0 gives the nodes of the subdiagram back to `unresolved_list`
    ///   ([`Self::subdiagram_move_to_list`]). If a node moved, the loop continues with the next seed. Else the loop
    ///   stops with the result `false`.
    /// - The state 1 makes a numeric node if option 10030 (`FSOLVE_NON_ALGEBRAIC`) is on, or `always_solve` is true,
    ///   or the mode is 2. The node goes into the plan ([`Self::new_numerical_g_node`] and
    ///   [`Self::subdiagram_resolve`]), and the loop stops with the result `true`. Else, without `a3`, the subdiagram
    ///   gives its nodes back to `unresolved_list`, and with `a3` it gets [`Self::subdiagram_set_non_algebraic`].
    ///   Then a node in `unknown_list` stops the loop with the result `true` (LABEL_43).
    /// - The state 2 makes a partly over-defined node ([`Self::new_part_od_g_node`]), and the loop continues.
    /// - The state 3 (singular) is a state 1 if `inserted` (a numeric solve of a singular subdiagram) is true. Else
    ///   the nodes go back to `unresolved_list`, and the loop continues.
    /// - A state above 3 continues the loop with no other step.
    ///
    /// With `a5` and no plan node, the nodes of `unresolved_list` get their order of the start again (O(n)).
    ///
    /// The measured path of `o4_tangent_circles` (with `gdb`): one `subdiagram_decomposition` calls `seek_numerical`
    /// three times, and each call starts with `unresolved_list` (1, 2, 4). The seed is the circle 2 each time, and the
    /// subdiagram has the member 2, the v records 10, 15, and 11 (the radius), and the fixed neighbours 1 and 4. Each
    /// `resolvable` gives 0, and `DCM2_subdiagram::move_to_list` (0x649777) gives 1.
    ///
    /// # Panics
    ///
    /// - For the panics of the steps, for example of [`Self::subdiagram_set_non_algebraic`].
    pub fn seek_numerical(
        &mut self,
        p: Id<Partition>,
        mut params: SubResolvabilityParameters,
        single: bool,
        a3: bool,
        a4: bool,
        a5: bool,
    ) -> bool {
        let mode = self.partitions[p].mode;
        let resolve_singular = self.resolve_singular_subsystems(p);
        params.apply_user_options(
            self.globals.options.flag(ANALYSE_UNSOLVED),
            self.globals.options.flag(ANALYSE_OVERDEFINED),
            resolve_singular,
        );
        let unresolved = self.partitions[p].unresolved;
        if self.g_lists[unresolved].head().is_none() {
            return false;
        }
        // Decompiled line 103: with `use_t_nodes`, `apply_necessary_move_transforms`, and at the end
        // `reset_necessary_move_transforms` (line 398). They act only in a move with model changes.
        if self.use_t_nodes(p) {
            self.necessary_move_transforms_gate(p, "DCM2_idimension_system::seek_numerical", 0x64_8f90);
        }
        // With `a5`, a stack keeps `unresolved_list` from the head to the tail (decompiled lines 112 to 190).
        let order = if a5 {
            nodes_of(&self.g_nodes, &self.g_lists, unresolved)
        } else {
            Vec::new()
        };
        // A `DCM2_temp_ds_g_node_list` of the system (decompiled line 106): slot 6 of the list gives the partition, thus
        // `idim_sys` of a set in the list is the partition (measured with `gdb` in the wide seed 7007).
        let temp = self.g_lists.insert(NodeList::new());
        self.owner.insert(temp, p);
        move_list(self, unresolved, temp);
        // `inserted` of the decompiled text (0x6491e5): a numeric solve of a result 3. +3280 is null.
        let solve_singular = a4
            || (a3 && !single)
            || (!self.globals.singular_mode && !matches!(mode, 4 | 5) && !self.solving_for_foa(p));
        let mut result = false;
        while let Some(seed) = self.g_lists[temp].head() {
            if self.not_a_numeric_seed(seed) {
                move_to_list(&mut self.g_nodes, &mut self.g_lists, seed, Some(unresolved), None);
                continue;
            }
            // Measured with `gdb` in the generated CAD model of seed 18751 (step 126): the second and the third call
            // give the variable 8 the first `g_hit` of the walk.
            if self.inequality_seed_dragged(seed) {
                move_to_list(&mut self.g_nodes, &mut self.g_lists, seed, Some(unresolved), None);
                continue;
            }
            if self.user_abort(false) {
                let (unresolvable, unknown) = (self.partitions[p].plan.unresolvable, self.partitions[p].unknown);
                if let Some(unresolvable) = unresolvable {
                    move_list(self, unresolvable, unknown);
                }
                result = false;
                break;
            }
            self.note_subdiagram();
            let mut subdiagram = Subdiagram::new(seed, single).with_simplex(self.simplex());
            subdiagram.partition = Some(p);
            let mut estimate = 0.0;
            let state = self.subdiagram_resolvable(&mut subdiagram, &mut params, true, Some(&mut estimate));
            if self.user_abort(false) {
                // The decompiled lines 285 to 289: the subdiagram is deleted, and the result is 0 (LABEL_60).
                let (unresolvable, unknown) = (self.partitions[p].plan.unresolvable, self.partitions[p].unknown);
                if let Some(unresolvable) = unresolvable {
                    move_list(self, unresolvable, unknown);
                }
                result = false;
                break;
            }
            if state == 0 {
                // 0x649777: the subdiagram moves its nodes back to `unresolved_list`, and slot 11 deletes it. If no
                // node moved, the loop stops with the result 0 (LABEL_61). Else the next seed follows (LABEL_59).
                let moved = self.subdiagram_move_to_list(&subdiagram, unresolved);
                if !moved {
                    break;
                }
                continue;
            }
            // The decompiled lines 291 to 333 compare the state unsigned: a negative state goes to LABEL_59 as a state
            // above 3 does.
            match state {
                2 => {
                    // A partly over-defined subdiagram: the new node takes the subdiagram, and the next seed follows
                    // (LABEL_59).
                    self.new_part_od_g_node(p, subdiagram);
                    continue;
                }
                3 if !solve_singular => {
                    // +3280 is null, thus only `inserted` decides. The subdiagram gives its nodes back to
                    // `unresolved_list`, slot 11 deletes it, and the next seed follows.
                    self.subdiagram_move_to_list(&subdiagram, unresolved);
                    continue;
                }
                1 | 3 => {}
                // A state above 3 goes to LABEL_59 with no move and no delete.
                _ => continue,
            }
            let solve = self.globals.options.flag(SOLVE_NON_ALGEBRAIC) || self.always_solve(&subdiagram) || mode == 2;
            if !solve {
                // The decompiled lines 343 to 352. With `a3`, `set_non_algebraic` (0xaaa5f0) gives the members the
                // status 0 and moves them to the unresolvable list (+88), and gives each v record the status 0. Else
                // the members go back to `unresolved_list`.
                if a3 {
                    let unresolvable = self.partitions[p]
                        .plan
                        .unresolvable
                        .expect("the resolve stage of seek_numerical (0x648f90) has the unresolvable list (+88)");
                    let unknown = self.partitions[p].unknown;
                    self.subdiagram_set_non_algebraic(p, &subdiagram, unresolvable, unknown);
                } else {
                    self.subdiagram_move_to_list(&subdiagram, unresolved);
                }
                // LABEL_43: a node in `unknown_list` stops the loop with the result 1.
                if self.g_lists[self.partitions[p].unknown].head().is_some() {
                    result = true;
                    break;
                }
                continue;
            }
            let node = self.new_numerical_g_node(p, subdiagram);
            let (resolved, unknown) = (self.partitions[p].resolved, self.partitions[p].unknown);
            self.subdiagram_resolve(p, node, resolved, unknown);
            // The decompiled lines 365 thru 375: with the byte +2428 (the balance is valid) or `solving_for_foa`, the
            // constraints (+2452) lose `n_constraints_correction`, and a correction more than 0 sets the solve status
            // 10 (`NumOccUsed`) of the g2 globals.
            if self.partitions[p].balance_valid || self.solving_for_foa(p) {
                let sub = self.g_nodes[node]
                    .subdiagram
                    .as_deref()
                    .expect("the numerical node of seek_numerical (0x648f90) has its subdiagram");
                let correction = self.n_constraints_correction(sub);
                let counts = &mut self.partitions[p].balance_counts;
                counts[1] = counts[1].wrapping_sub(correction);
                if correction > 0 {
                    self.partitions[p]
                        .solve_statuses
                        .set_value(crate::system::solve_statuses::Stat::NumOccUsed, 1);
                }
            }
            result = true;
            break;
        }
        // LABEL_61, LABEL_46, and LABEL_94: the remaining seeds go to `unknown_list` if byte +236 or +237 is set,
        // else to `unresolved_list`.
        let target = if self.numerical_backdoor() {
            self.partitions[p].unknown
        } else {
            unresolved
        };
        move_list(self, temp, target);
        self.g_lists.remove(temp);
        self.owner.remove(&temp);
        // LABEL_47: with no plan node and `a5`, each node of the stack goes to the head of its list, from the top of
        // the stack (the old tail). Thus the old order comes back.
        if !result {
            for &g in order.iter().rev() {
                move_to_head(&mut self.g_nodes, &mut self.g_lists, g);
            }
        }
        result
    }
}

/// `DCM2_node_list::move_to_list(source, target)` (0x730b20): move the head of `source` to the head of `target`
/// until `source` is empty. Thus the order reverses. O(n).
fn move_list<F: Application>(s: &mut System<F>, source: Id<NodeList<GNode>>, target: Id<NodeList<GNode>>) {
    move_all(
        &mut s.g_nodes,
        &mut s.g_lists,
        source,
        Some(target),
        |nodes, lists, node, target| {
            move_to_list(nodes, lists, node, target, None);
        },
    );
}

#[cfg(test)]
mod tests {
    use crate::model::list::nodes_of;
    use crate::system::test_app::{Shape, TestApp};
    use crate::system::{System, nodes::GNode};
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::arena::Id;

    /// The model of `o4_angle_lines` after the preparation of `evaluate`, with the lines 1 and 2, and the points 3
    /// and 4. The lines 1 and the point 4 are fixed.
    fn angle_lines() -> (System<TestApp>, [Id<GNode>; 4]) {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Line([0.0, 0.0], [1.0, 0.0])),
            (2, Shape::Line([1.0, 1.0], [0.8, 0.6])),
            (3, Shape::Point([1.0, 1.0])),
            (4, Shape::Point([0.0, 0.0])),
        ]);
        let dims = [
            (10, DType::Angle, 0.5, 1, 2),
            (11, DType::Coincident, 0.0, 3, 2),
            (12, DType::Distance, 2.0, 3, 1),
            (13, DType::Coincident, 0.0, 4, 1),
            (14, DType::Distance, 3.0, 4, 3),
        ];
        app.dimensions.extend(dims.iter().map(|&(a, t, v, _, _)| (a, (t, v))));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<Id<GNode>> = (1..=4)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        for &(a, _, _, g1, g2) in &dims {
            s.add_d(AppPtr::from_addr(a), g[g1 - 1], g[g2 - 1])
                .expect("a dimension");
        }
        s.fix(g[0]);
        s.fix(g[3]);
        let main = s.main;
        assert!(s.evaluate_prepare(main, 1, &[]));
        (s, [g[0], g[1], g[2], g[3]])
    }

    #[test]
    fn the_fixed_nodes_are_unmovable_and_are_no_seeds() {
        let (s, [l1, l2, p3, p4]) = angle_lines();
        assert!(s.unmovable(l1) && s.unmovable(p4));
        assert!(!s.unmovable(l2) && !s.unmovable(p3));
        assert!(s.not_a_numeric_seed(l1) && s.not_a_numeric_seed(p4));
        assert!(!s.not_a_numeric_seed(l2) && !s.not_a_numeric_seed(p3));
    }

    #[test]
    fn with_a5_seek_numerical_gives_the_order_of_the_start_again() {
        let (mut s, [l1, _, _, p4]) = angle_lines();
        let main = s.main;
        let unresolved = s.partitions[main].unresolved;
        for g in [p4, l1] {
            super::move_to_list(&mut s.g_nodes, &mut s.g_lists, g, Some(unresolved), None);
        }
        assert_eq!(nodes_of(&s.g_nodes, &s.g_lists, unresolved), [l1, p4]);
        let params = super::SubResolvabilityParameters::global(true, true, true);
        assert!(!s.seek_numerical(main, params, false, false, true, true));
        assert_eq!(nodes_of(&s.g_nodes, &s.g_lists, unresolved), [l1, p4]);
    }

    /// A member with the status 2 makes `not_resolvable` true, thus `resolvable` gives 0. The state-0 branch gives the
    /// members back to `unresolved_list`, and the loop goes on with the remaining seeds. No plan node occurs.
    #[test]
    fn the_state_0_gives_the_members_back_and_the_loop_continues() {
        let (mut s, [l1, l2, p3, p4]) = angle_lines();
        let main = s.main;
        let k = crate::system::edit::status_slot(s.globals.apply_state.0);
        s.g_nodes[p3].s_status[k] = 2;
        let unresolved = s.partitions[main].unresolved;
        for g in [p4, l2, l1] {
            super::move_to_list(&mut s.g_nodes, &mut s.g_lists, g, Some(unresolved), None);
        }
        let params = super::SubResolvabilityParameters::global(true, false, false);
        assert!(!s.seek_numerical(main, params, false, true, false, false));
        let after = nodes_of(&s.g_nodes, &s.g_lists, unresolved);
        assert_eq!(after.len(), 4);
        assert!([l1, l2, p3, p4].iter().all(|g| after.contains(g)));
        assert!(s.g_nodes[l2].subdiagram.is_none() && s.g_nodes[p3].subdiagram.is_none());
    }

    #[test]
    fn seek_numerical_gives_the_fixed_nodes_back_and_the_occurrence_solve_of_this_model_resolves() {
        let (mut s, [l1, _, _, p4]) = angle_lines();
        let main = s.main;
        s.globals.all_numerical = true;
        let unresolved = s.partitions[main].unresolved;
        // Only the fixed nodes: the two go back to `unresolved_list`, and no subdiagram occurs.
        for g in [l1, p4] {
            super::move_to_list(&mut s.g_nodes, &mut s.g_lists, g, Some(unresolved), None);
        }
        let params = super::SubResolvabilityParameters::global(true, false, false);
        let before = nodes_of(&s.g_nodes, &s.g_lists, unresolved);
        assert!(!s.seek_numerical(main, params, false, true, false, false));
        let after = nodes_of(&s.g_nodes, &s.g_lists, unresolved);
        assert_eq!(after.len(), 2);
        // Two reversals: the list keeps its order.
        assert_eq!(after, before);
        // The free nodes reach `resolvable`. In this model, the trial path goes through `full_pre_solve` (0x871240)
        // to the outer solve `solve_constraints` (0x766e70). After a failed solve, the occurrence solve of the mode 1
        // removes a row in its Newton loop (`remove_overconstraining_equation`, 0x765490), adds it again, and then
        // marks a row in the mode 3 of the same function (slot 600, `mark_occ_row`), before the solve of the mode 2.
        // The cause of the occurrence path is open (task N.7): the model of the oracle scenario gives the state 1
        // with no such step.
        assert!(s.resolve_all_numerically(main, true));
    }
}
