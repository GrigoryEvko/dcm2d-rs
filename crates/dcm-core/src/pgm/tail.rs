//! The manager functions of the slots of the evaluate script after `set_statuses` (slot 81): 82
//! (`correct_for_failing_bonds`), 118 (`convert_overdefined_to_not_consistent`), and 120
//! (`propagate_not_changed_for_everything`), and of slot 80 (`set_output_statuses`).

use std::collections::HashSet;

use dcm_frustum::app::Application;
use dcm_types::enums::MAndEOutcome;

use super::not_ported;
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, nodes_of};
use crate::model::transform::Transform2d;
use crate::system::edit::status_slot;
use crate::system::nodes::{DNode, GNode};
use crate::system::statuses::worse_d_node_status;
use crate::system::{Partition, System};

/// The public d status `D_NOT_CHANGED`
const D_NOT_CHANGED: i32 = 10;
/// The public d status `D_SOLVED`
const D_SOLVED: i32 = 11;
/// The internal status `NOT_CONSISTENT_UNKNOWN`: the status of a node that is not satisfied
const NOT_SATISFIED: i32 = 8;
/// The type bits of a g node that is not a geometry (a set, a variable, a star node, and the others)
const NOT_GEOMETRY_BITS: u32 = 0x0A70_3800;

impl<F: Application> System<F> {
    /// `DCM2_idim_sys_manager::set_output_statuses(&changed, &outcome)` (0x819550) of slot 80 (0x810b50): the flag
    /// `changed` and the `DCM_m_and_e_outcome` of the outputs. The manager function gives `true`, thus the status of
    /// the slot is 0. O(n) in the nodes, plus the measures.
    ///
    /// `changed` is 0 at the start. Each partition of the stack, from the top (the walk order of
    /// [`Self::stack_partitions`]: the original reads the stack from index 0, the last push), gets
    /// `tidy_up_set_output_statuses` (0x648ad0), and a result that is not 1 writes 1 into `changed`. The loop of the
    /// original calls the function one time for each partition. The outcome is that of the last partition.
    ///
    /// # Panics
    ///
    /// For the stops of `tidy_up_set_output_statuses`.
    pub fn pgm_set_output_statuses(&mut self) -> (bool, MAndEOutcome) {
        let mut changed = false;
        let mut outcome = MAndEOutcome::Solved;
        for p in self.stack_partitions() {
            self.use_g2(p);
            let (ok, last) = self.tidy_up_set_output_statuses(p);
            outcome = last;
            changed |= !ok;
        }
        (changed, outcome)
    }

    /// `DCM2_idimension_system::tidy_up_set_output_statuses(&outcome)` (0x648ad0) of the partition `p`: the result
    /// and the outcome. O(n) in the nodes, plus the measures.
    ///
    /// `process_statuses(0, 1, 1, 0)`, then at most two more passes: if `post_solve_satisfied(&outcome)` (0x63b640)
    /// gives `true` and the last `process_statuses` gave `false`, the loop ends. Else the result becomes `false`, and
    /// `process_statuses(k, 0, 1, 0)` with k = 1, then 2. Then `verify_support_statuses` (0x72e5d0) of the dimension
    /// list. Each `post_solve_satisfied` writes `DCM_M_AND_E_SOLVED` at its start and `DCM_M_AND_E_FAILED` for a node
    /// that is not solved or not satisfied.
    ///
    /// # Panics
    ///
    /// For the stops of `process_statuses`, `post_solve_satisfied`, and `verify_support_statuses`.
    pub(crate) fn tidy_up_set_output_statuses(&mut self, p: Id<Partition>) -> (bool, MAndEOutcome) {
        let saved = self.post_solve_outcome.replace(MAndEOutcome::Failed);
        let mut result = true;
        let mut again = self.process_statuses_with(p, 0, true, true, false);
        let mut pass = 0;
        loop {
            if self.post_solve_satisfied(p) && !again {
                break;
            }
            pass += 1;
            result = false;
            again = self.process_statuses_with(p, pass, false, true, false);
            if pass == 2 {
                break;
            }
        }
        let outcome = self.post_solve_outcome.take().unwrap_or(MAndEOutcome::Failed);
        self.post_solve_outcome = saved;
        self.verify_support_statuses(p);
        (result, outcome)
    }

    /// `DCM2_idim_sys_manager::correct_for_failing_bonds()` (0x81d240) of slot 82 (0x810c00). The result is `true`.
    /// O(n) in the nodes, plus the measures and the walks of `not_changed`.
    ///
    /// 1. [`Self::internal_post_solve_satisfied`] of each partition of the stack (`stack_partitions`), from the
    ///    bottom. The results have no reader.
    /// 2. On each partition of the ring from the second: `regenerate_some_parametrics(0)` (0x635f70) and
    ///    `regenerate_all_splines_and_conics(false, false)`, as in slot 85.
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::internal_post_solve_satisfied`] and of [`Self::regenerate_ring`].
    pub(crate) fn correct_for_failing_bonds(&mut self) -> bool {
        for p in self.stack_partitions() {
            self.internal_post_solve_satisfied(p);
        }
        self.regenerate_ring(false);
        true
    }

    /// `DCM2_idimension_system::internal_post_solve_satisfied(null)` (0x81c990) of the partition `p`: the variant of
    /// `post_solve_satisfied` (0x63b640) for the PGM. The result is `false` if a node is not satisfied. O(n) in the
    /// nodes, plus the measures and the walks of `not_changed`.
    ///
    /// Two temporary flags mark the nodes (`DCM2_flag` A and B on the flag controller of the global data +140). The
    /// statuses are the internal statuses of the apply state of the g2 globals of `p`.
    ///
    /// 1. Each d node of the dimension list (+104), from the head: S is slot 276 (`constraint_solvability_state(0, 0,
    ///    0)`), and s is slot 42 (`compute_output_status`) of its public d status (`dcm_status`). With a passive
    ///    first bond or a passive pair, `compute_pruned_output_status` (0x415330) can make s worse. A d node with s
    ///    not `D_SOLVED` and S not 2 gets A. A d node with S 2 and s not `D_NOT_CHANGED` gets B.
    /// 2. Each high-level node: A if slot 42 of its `dcm_status` is not `D_SOLVED`.
    /// 3. Each r node of the radius list (+160) and each e node of the equation list (+184): A if slot 42 of the
    ///    `dcm_status` of the head of the dimension list is not `D_SOLVED` (the original reads the head of the
    ///    dimension list, not the node: a decompiled variable of the first walk).
    /// 4. The d nodes without two passive bonds, then the d nodes with two passive bonds, each walk from the head: a
    ///    d node with no A that slot 107 (`satisfied(0, 0, false)`) does not satisfy gives `false`. Then slot 72 of
    ///    the g node g1 of the first bond (`not_changed(true, g2, true, null)`, g2 the g node of the pair), and slot
    ///    29 (`set_status(8, false)`) with B, else slot 30 (`set_worse_status(8)`).
    /// 5. Each high-level node with no A that slot 107 ([`Self::loop_node_satisfied`]) does not satisfy gives
    ///    `false`: slot 72 of its hub (slot 333, `not_changed(false, null, false, null)`), then slot 30 with 8.
    /// 6. Each r node with no A that slot 107 does not satisfy gives `false`: slot 72 of the g node of its radius bond
    ///    (`not_changed(false, null, false, null)`), then slot 30 with 8.
    /// 7. Each e node with no A that slot 107 does not satisfy gives `false`: with a term (+240, +1040), slot 72 of
    ///    the g node of the newest term (`not_changed(true, null, false, null)`), then slot 30 with 8.
    ///
    /// # Panics
    ///
    /// For an r node or an e node with an empty dimension list (the original reads the status of a null node), for
    /// slot 42 of the d nodes of the classes with their own slot 43 (refer to [`Self::d_compute_output_status`]), and
    /// for the stops of the measures.
    pub(crate) fn internal_post_solve_satisfied(&mut self, p: Id<Partition>) -> bool {
        self.use_g2(p);
        let mut flag_a: HashSet<Id<DNode>> = HashSet::new();
        let mut flag_b: HashSet<Id<DNode>> = HashSet::new();
        let dimensions = nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].dimensions);
        for &d in &dimensions {
            let state = self.constraint_solvability_state(d, 0);
            let mut s = self.pgm_d_compute_output_status(d, self.d_dcm_status(d));
            let h1 = self.d_nodes[d].bonds[0];
            let h2 = self.bonds[h1].pair.expect("a bond of a d node has a pair");
            if (self.bonds[h1].passive || self.bonds[h2].passive)
                && let Some(pruned) = self.compute_pruned_output_status(d)
            {
                s = worse_d_node_status(s, pruned);
            }
            if s == D_SOLVED || state == 2 {
                if s != D_NOT_CHANGED && state == 2 {
                    flag_b.insert(d);
                }
            } else {
                flag_a.insert(d);
            }
        }
        let main = p == self.main;
        let high_level: Vec<_> = if main { self.pgm.order.clone() } else { Vec::new() };
        let mut high_level_a = HashSet::new();
        for &h in &high_level {
            let s = worse_d_node_status(self.pgm.nodes[h].status, self.high_level_dcm_status(h));
            if s != D_SOLVED {
                high_level_a.insert(h);
            }
        }
        let radii = self.partitions[p]
            .radii
            .map(|l| nodes_of(&self.r_nodes, &self.r_lists, l))
            .unwrap_or_default();
        let equations = self.partitions[p]
            .equations
            .map(|l| nodes_of(&self.e_nodes, &self.e_lists, l))
            .unwrap_or_default();
        let head_status = match dimensions.first() {
            Some(&d) => Some(self.d_dcm_status(d)),
            None if radii.is_empty() && equations.is_empty() => None,
            None => not_ported(
                "an r node or an e node with an empty dimension list in internal_post_solve_satisfied (the status of \
                 a null node)",
                0x81_c990,
            ),
        };
        let head_status = head_status.unwrap_or(0);
        let radii_a: HashSet<_> = radii
            .iter()
            .copied()
            .filter(|&r| worse_d_node_status(self.r_nodes[r].status, head_status) != D_SOLVED)
            .collect();
        let equations_a: HashSet<_> = equations
            .iter()
            .copied()
            .filter(|&e| worse_d_node_status(self.e_nodes[e].status, head_status) != D_SOLVED)
            .collect();
        let mut result = true;
        for two_passive in [false, true] {
            for &d in &dimensions {
                let [h1, h2] = self.d_nodes[d].bonds;
                if (self.bonds[h1].passive && self.bonds[h2].passive) != two_passive || flag_a.contains(&d) {
                    continue;
                }
                if !matches!(
                    self.d_nodes[d].kind,
                    ConstraintKind::SYMMETRIC | ConstraintKind::EQUAL_DISTANCE
                ) && !self.p_nodes.equal_parameters.contains_key(&d)
                {
                    self.stop_at_override(d, 107);
                }
                if self.d_node_satisfied(d) {
                    continue;
                }
                result = false;
                let [g1, g2] = [h1, h2].map(|h| self.bonds[h].g_node);
                self.not_changed(g1, true, Some(g2), true, None);
                if flag_b.contains(&d) {
                    self.set_d_status(d, NOT_SATISFIED);
                } else {
                    self.set_worse_d_status(d, NOT_SATISFIED);
                }
            }
        }
        for &h in &high_level {
            if high_level_a.contains(&h) || self.loop_node_satisfied(h) {
                continue;
            }
            result = false;
            let hub = self.pgm.nodes[h]
                .hub
                .unwrap_or_else(|| not_ported("slot 72 of the null hub of a loop node", 0x81_c990));
            self.not_changed(hub, false, None, false, None);
            let k = self.high_level_status_slot();
            let node = &mut self.pgm.nodes[h];
            if node.s_status[k] > NOT_SATISFIED {
                node.s_status[k] = NOT_SATISFIED;
            }
        }
        for &r in &radii {
            if radii_a.contains(&r) || self.r_node_satisfied(r) {
                continue;
            }
            result = false;
            let g = self.radius_bond_owner(r);
            self.not_changed(g, false, None, false, None);
            self.set_worse_r_status(r, NOT_SATISFIED);
        }
        for &e in &equations {
            if equations_a.contains(&e) || self.e_node_satisfied(e) {
                continue;
            }
            if let Some(term) = self.e_nodes[e].terms.first() {
                let g = term.variable;
                self.not_changed(g, true, None, false, None);
            }
            result = false;
            let _ = self.set_worse_e_status(e, NOT_SATISFIED);
        }
        result
    }

    /// Slot 42 (`compute_output_status(s)`) of the d node `d` in `internal_post_solve_satisfied`
    /// ([`Self::d_compute_output_status`]). O(1).
    ///
    /// # Panics
    ///
    /// For a copy, a directed or a normal d node, an EQUAL_DISTANCE, and the d nodes of a pattern: the port has their
    /// slot 42 only inside their slot 43.
    fn pgm_d_compute_output_status(&self, d: Id<DNode>, s: i32) -> i32 {
        let special = self.split_nodes.copies.contains_key(&d)
            || self.d_is_directed(d)
            || self.is_normal_d(d)
            || self.d_nodes[d].kind == ConstraintKind::EQUAL_DISTANCE
            || self.patterned.contains_key(&d)
            || self.pattern_star_origin(d).is_some();
        if special {
            not_ported(
                "slot 42 (compute_output_status) of a copy, a directed, a normal, an EQUAL_DISTANCE, or a pattern d \
                 node in internal_post_solve_satisfied",
                0x81_c990,
            );
        }
        self.d_compute_output_status(d, s)
    }

    /// `DCM2_idim_sys_manager::convert_statuses(valid_overdefined_status, 8)` (0x81c710) of slot 118
    /// (`convert_overdefined_to_not_consistent`, 0x8117a0). The result is `true`. O(1) in the port.
    ///
    /// `convert_list_statuses` (0x815000) on the lists of each partition converts a node with the internal status 1
    /// thru 3 (`valid_overdefined_status`, 0x80e4c0) to 8 only if its entry of the nodes info cache (the cache pointer
    /// of the s node, +104) holds statuses that are not 1 thru 3. Slot 77 deletes the nodes info cache (manager
    /// +2464) before this slot, and the destructor of the cache clears the cache pointer of each node, thus no node
    /// changes. Each list of the walk exists (the constructor of the partition makes it), thus the result is `true`.
    ///
    /// # Panics
    ///
    /// With a nodes info cache.
    pub(crate) fn convert_overdefined_to_not_consistent(&mut self) -> bool {
        if self.pgm.info_cache.is_some() {
            not_ported(
                "convert_statuses with the nodes info cache (the cache pointers of the s nodes)",
                0x81_c710,
            );
        }
        true
    }

    /// `DCM2_idim_sys_manager::propagate_not_changed(g, a1, a2)` (0x8178c0) of slot 119 (0x811800): a null `g` gives
    /// `false` (the status 2). Else slot 72 of `g` (`not_changed(a1, null, a2, null)`, [`Self::not_changed`]) in the
    /// g2 globals of its partition, and `true`. O(n) in the walk of `not_changed`.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::not_changed`].
    pub fn pgm_propagate_not_changed(&mut self, g: Option<Id<GNode>>, a1: bool, a2: bool) -> bool {
        let Some(g) = g else {
            return false;
        };
        let p = self.partition_of(g);
        self.use_g2(p);
        self.not_changed(g, a1, None, a2, None);
        true
    }

    /// `DCM2_idim_sys_manager::propagate_not_changed_for_everything(a1, a2)` (0x822fc0) of slot 120 (0x811870): on each
    /// partition of the list, from the head, `DCM2_idimension_system::propagate_not_changed_for_everything` (0x822e90).
    /// The result is `true`. O(n) in the nodes, plus the walks of `not_changed`.
    ///
    /// 1. `DCM2_g_node_list::propagate_not_changed(a1, a2)` (0x822da0) on the resolved list (+72), the unknown list
    ///    (+56), the unresolved list (+80), and the level-1 list (+64): [`Self::propagate_not_changed_list`].
    /// 2. `DCM2_s_node_list::set_status(8, false)` (0x9d76b0, slot 29 of each node) on the dimension list (+104), the
    ///    system dimension list (+144), the system radius list (+152), the radius list (+160), the equation list
    ///    (+184), and the system equation list (+200). The lists +136 and +176 have no node in the port.
    pub(crate) fn propagate_not_changed_for_everything_of_manager(&mut self, a1: bool, a2: bool) -> bool {
        for p in self.partition_list.clone() {
            self.use_g2(p);
            let q = &self.partitions[p];
            let lists = [
                Some(q.resolved),
                Some(q.unknown),
                Some(q.unresolved),
                q.plan.level_1_list,
            ];
            for list in lists.into_iter().flatten() {
                self.propagate_not_changed_list(list, a1, a2);
            }
            let q = &self.partitions[p];
            let d_lists = [q.dimensions, q.system_dimensions];
            let r_lists = [q.system_radii, q.radii];
            let e_lists = [q.equations, q.system_equations];
            for d in d_lists
                .into_iter()
                .flat_map(|list| nodes_of(&self.d_nodes, &self.d_lists, list))
                .collect::<Vec<_>>()
            {
                self.set_d_status(d, NOT_SATISFIED);
            }
            for r in r_lists
                .into_iter()
                .flatten()
                .flat_map(|list| nodes_of(&self.r_nodes, &self.r_lists, list))
                .collect::<Vec<_>>()
            {
                self.set_r_status(r, NOT_SATISFIED);
            }
            for e in e_lists
                .into_iter()
                .flatten()
                .flat_map(|list| nodes_of(&self.e_nodes, &self.e_lists, list))
                .collect::<Vec<_>>()
            {
                self.set_e_status(e, NOT_SATISFIED);
            }
        }
        true
    }

    /// `DCM2_idim_sys_manager::propagate_false_undo_for_dynamic_statuses()` (0x81c580) of slot 100 (0x811320): on each
    /// partition of the list, from the head, `DCM2_idimension_system::propagate_false_undo_for_dynamic_statuses`
    /// (0x81c410). The result is `true`. O(n + b) in the nodes and their bonds.
    ///
    /// A temporary flag F (the flag controller of the manager globals +292) marks the nodes of the walk. The list
    /// walk (`DCM2_g_node_util::propagate_false_undo_for_dynamic_statuses(list, F, stack)`, 0x606210) runs on the
    /// resolved list (+72), the unknown list (+56), the unresolved list (+80), and the level-1 list (+64), then F
    /// goes from each node of the stack. Refer to [`Self::false_undo_list`].
    pub(crate) fn propagate_false_undo_for_dynamic_statuses(&mut self) -> bool {
        for p in self.partition_list.clone() {
            let q = &self.partitions[p];
            let lists = [
                Some(q.resolved),
                Some(q.unknown),
                Some(q.unresolved),
                q.plan.level_1_list,
            ];
            let mut flag = HashSet::new();
            for list in lists.into_iter().flatten() {
                self.false_undo_list(list, &mut flag);
            }
        }
        true
    }

    /// `DCM2_idim_sys_manager::regenerate_parametrics_splines_and_conics(1, false)` (0x8192b0) of slot 86
    /// (`regenerate_loop_parametrics`, 0x810d80), in the scope of a `DCM2_internal_evaluate_manager`: the walk of slot
    /// 85 with the update type 1, which only `regenerate_some_parametrics` reads. O(n) in the nodes.
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::regenerate_ring`].
    pub(crate) fn regenerate_loop_parametrics(&mut self) -> bool {
        self.in_internal_evaluate_manager(|s| s.regenerate_ring(false))
    }

    /// `DCM2_idim_sys_manager::update_copy_parametrics()` (0x8193a0) of slot 87 (0x810e50), in the scope of a
    /// `DCM2_internal_evaluate_manager`: on each partition of the ring from the second,
    /// `DCM2_g_node_list::update_copy_parametrics` (0x72cdf0) on the unknown list (+56), the resolved list (+72), and
    /// the unresolved list (+80). The result is `true`. O(n) in the nodes.
    ///
    /// The list walk goes from the head into the member list of each node with a set type bit (0x4000380). A copy
    /// node with slot 304 (`rigid_copy_base`, 0x31d4d0) gets slot 175 of its geometry (`update_cached_value(true)`).
    ///
    /// # Panics
    ///
    /// For a copy node (`DCM2_copy_g_node`): `rigid_copy_base` and the update of its geometry have no port.
    pub(crate) fn update_copy_parametrics_of_manager(&mut self) -> bool {
        self.in_internal_evaluate_manager(|s| {
            for p in s.ring_from_second() {
                let q = &s.partitions[p];
                for list in [q.unknown, q.resolved, q.unresolved] {
                    s.update_copy_parametrics_of_list(list);
                }
            }
            true
        })
    }

    /// The partitions of the ring from the second (`*(*(manager +24) +8) +24`), as `regenerate_ring` walks them.
    fn ring_from_second(&self) -> Vec<Id<Partition>> {
        let mut out = self.partition_list.clone();
        if !out.is_empty() {
            out.rotate_left(1);
        }
        out
    }

    /// `DCM2_g_node_list::update_copy_parametrics()` (0x72cdf0) on the list `list`. O(n).
    fn update_copy_parametrics_of_list(&mut self, list: Id<NodeList<GNode>>) {
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            if self.g_nodes[g].copy_of.is_some() {
                not_ported(
                    "update_copy_parametrics of a copy node (rigid_copy_base, 0x31d4d0, and slot 175 of its geometry)",
                    0x72_cdf0,
                );
            }
            if self.geometry(g).type_bit & 0x0400_0380 != 0
                && let Some(members) = self.g_nodes[g].app_set.as_ref().map(|data| data.members)
            {
                self.update_copy_parametrics_of_list(members);
            }
        }
    }

    /// `DCM2_idim_sys_manager::restore_variable_dimensions()` (0x8193f0) of slot 88 (0x810ed0), in the scope of a
    /// `DCM2_internal_evaluate_manager`: on each partition of the ring from the second,
    /// `DCM2_g_node_list::restore_variable_dimensions` (0x8210e0) on the unknown list (+56), the resolved list (+72),
    /// and the unresolved list (+80). The result is `true`. O(n) in the nodes.
    ///
    /// Each variable g node of a list (slot 310, `variable_g`) with a variable dimension (`variable_v`, 0xb7c0c0) gives
    /// the value of the variable to slot 117 of the dimension (`set_dimension_value(value, false)`). The walk does not
    /// go into the member lists.
    ///
    /// # Panics
    ///
    /// For a variable g node in a list: `variable_v` and `set_dimension_value` have no port here.
    pub(crate) fn restore_variable_dimensions_of_manager(&mut self) -> bool {
        self.in_internal_evaluate_manager(|s| {
            for p in s.ring_from_second() {
                let q = &s.partitions[p];
                for list in [q.unknown, q.resolved, q.unresolved] {
                    if nodes_of(&s.g_nodes, &s.g_lists, list)
                        .into_iter()
                        .any(|g| s.is_variable_g(g))
                    {
                        not_ported(
                            "restore_variable_dimensions of a variable g node (variable_v and set_dimension_value)",
                            0x82_10e0,
                        );
                    }
                }
            }
            true
        })
    }

    /// `DCM2_idim_sys_manager::correct_for_undo_to_initial()` (0x818310) of slot 63 (0x810410): each partition of the
    /// list with the `e_status` (+2788) 2 gets `initialise_for_resolve(false)`, `delete_rigid`,
    /// `splines_and_conics_previous_eq_current(true, true)`, and `splines_and_conics_inter_eq_current(true)`. The
    /// result is `true`. O(p) with no such partition.
    ///
    /// # Panics
    ///
    /// For a partition with the `e_status` 2: the four calls have no port here.
    pub(crate) fn correct_for_undo_to_initial(&mut self) -> bool {
        if self.partition_list.iter().any(|&p| self.partitions[p].e_status == 2) {
            not_ported(
                "correct_for_undo_to_initial of a partition with the e_status 2 (delete_rigid and the spline copies)",
                0x81_8310,
            );
        }
        true
    }

    /// The g node lists of the walks of the slots 64, 65, and 66 on the partition `p`: the resolved list (+72), the
    /// unknown list (+56), the unresolved list (+80), the level-1 list (+64), and the unresolvable list (+88). The
    /// port makes the last two at the first solve, thus a missing list has no node.
    fn positions_lists(&self, p: Id<Partition>) -> Vec<Id<NodeList<GNode>>> {
        let q = &self.partitions[p];
        [
            Some(q.resolved),
            Some(q.unknown),
            Some(q.unresolved),
            q.plan.level_1_list,
            q.plan.unresolvable,
        ]
        .into_iter()
        .flatten()
        .collect()
    }

    /// The nodes of the list walk of the slots 64 and 65 (`DCM2_g_node_list::store_cached_non_regenerated_parametric_
    /// fvalues`, 0x81fe80, and `position_non_regenerated_parametrics_from_cached_fvalues`, 0x820070) on `list`: the
    /// member list of a set (slot 26) in place of the set, else the node, after the g node list of its dependee solver
    /// (+368). O(n).
    fn positions_walk(&self, list: Id<NodeList<GNode>>, out: &mut Vec<Id<GNode>>) {
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            if let Some(members) = self.g_nodes[g].app_set.as_ref().map(|data| data.members) {
                self.positions_walk(members, out);
                continue;
            }
            if let Some(solver) = self.g_nodes[g].dependee_solver {
                self.positions_walk(self.dependee_solvers[solver].nodes, out);
            }
            out.push(g);
        }
    }

    /// Slot 64 `store_cached_non_regenerated_parametric_fvalues` (0x810460, `DCM2_idim_sys_manager` 0x81ff80) and slot
    /// 65 `position_non_regenerated_parametrics_from_cached_fvalues` (0x8104b0, 0x820ce0). O(n) in the nodes.
    ///
    /// Each partition of the list, from the head, walks its five lists ([`Self::positions_lists`]) with the geometry
    /// positions cache (manager globals +352). With no cache, each list walk gives `false`, thus the result is
    /// `false`. A list walk acts only on a parametric curve of the application (the type 4) that is not regenerated,
    /// whose geometry is its own original, and that has a parametric position cache (+384). Slot 65 then calls
    /// `DCM2_g_node_list::update_copy_geometry_transforms_from_originals(true)` (0x8209f0) on the resolved, the
    /// unknown, and the unresolved list: with `true`, it acts only on the geometries of the type 4.
    ///
    /// # Panics
    ///
    /// For a parametric curve of the type 4 in a list: its position cache has no port.
    pub(crate) fn non_regenerated_parametrics_slot(&mut self, index: usize) -> bool {
        if self.pgm.positions.is_none() {
            return false;
        }
        let mut nodes = Vec::new();
        for p in self.partition_list.clone() {
            for list in self.positions_lists(p) {
                self.positions_walk(list, &mut nodes);
            }
        }
        if nodes.iter().any(|&g| self.geometry(g).kind.0 == 4) {
            let address = if index == 64 { 0x81_ff80 } else { 0x82_0ce0 };
            not_ported(
                "the parametric position cache of a parametric curve of the application (the slots 64 and 65)",
                address,
            );
        }
        true
    }

    /// `DCM2_idim_sys_manager::update_geometry_positions_and_transforms(a1)` (0x820930) of slot 66 (0x810500): on each
    /// partition of the list, from the head, `DCM2_idimension_system::update_geometry_positions_and_transforms(a1)`
    /// (0x820530). The result is `true`. O(n) in the nodes, plus the identicals of the d nodes with a help point.
    ///
    /// The partition, with its g2 globals, walks its five lists ([`Self::positions_lists`]) twice with
    /// `DCM2_g_node_list::update_geometry_positions_and_transforms(a1, a2)` (0x820460): first with `a2` true (the
    /// geometries that are their own original), then with `a2` false (the copies), refer to
    /// [`Self::update_positions_list`]. Then `DCM2_v_node::update_help_point_positions_and_transforms` (0x81f960) of
    /// each d node of the dimension and the system dimension list ([`Self::update_help_point_positions`]). The sets of
    /// the unknown, the resolved, the unresolved, and the level-1 list get slot 373 only in an internal evaluate (the
    /// manager globals byte +24).
    ///
    /// With `a1`, slot 321 of a node acts only on a geometry with a PGM frustum pointer
    /// (`DCM2_geometry_freedom::pgm_frustum_pointer`, the geometry +48, which slot 31 `register_geometry` writes).
    /// Measured in the pgm seed 3022: the point of `app#115` gets its transformed position and the identity
    /// transforms here, thus `tidy_up(0)` (slot 96) after it sends no `transform` of slot 31 of the profile manager
    /// for the point (`am_i_offset_and_scale_only` in `DCM2_gm_apply_transform`, 0x5c1e40).
    ///
    /// # Panics
    ///
    /// For `a1` false, in an internal evaluate, and for the stops of [`Self::update_node_position`] and
    /// [`Self::update_help_point_positions`].
    pub(crate) fn update_geometry_positions_and_transforms_of_manager(&mut self, a1: bool) -> bool {
        if !a1 || self.pgm.internal_evaluate {
            not_ported(
                "update_geometry_positions_and_transforms with a1 false or in an internal evaluate",
                0x82_0530,
            );
        }
        for p in self.partition_list.clone() {
            self.use_g2(p);
            for originals in [true, false] {
                for list in self.positions_lists(p) {
                    self.update_positions_list(list, originals);
                }
            }
            self.update_help_point_positions(p);
        }
        true
    }

    /// `DCM2_g_node_list::update_geometry_positions_and_transforms(true, originals)` (0x820460) on `list`, from the
    /// head. The result of the original is always `true`. O(n) in the nodes, their members, and the nodes of their
    /// dependee solvers.
    ///
    /// A node with a member list (slot 26, a set) first walks its members. Then only an anisotropically scalable set
    /// (`any_kind_of_anisotropically_scalable_set`, slot 117: a uni- or a bi-scalable set, the types 8 and 9) takes the
    /// next two steps. Each node with no member list takes them: the walk of the g node list of its dependee solver
    /// (+368, the list +16), then slot 321 of the node ([`Self::update_node_position`]).
    fn update_positions_list(&mut self, list: Id<NodeList<GNode>>, originals: bool) {
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            if let Some(members) = self.g_nodes[g].app_set.as_ref().map(|data| data.members) {
                self.update_positions_list(members, originals);
                if !matches!(self.geometry(g).kind.0, 8 | 9) {
                    continue;
                }
            }
            if let Some(solver) = self.g_nodes[g].dependee_solver {
                let nodes = self.dependee_solvers[solver].nodes;
                self.update_positions_list(nodes, originals);
            }
            self.update_node_position(g, originals);
        }
    }

    /// Slot 321 of the g node `g` with `a1` true: `DCM2_g_node::update_geometry_positions_and_transforms(true,
    /// originals)` (0x823e60), or `DCM2_variable_g_node::update_geometry_positions_and_transforms` (0x825050) of a
    /// variable. O(1).
    ///
    /// A node with a type bit of 0xA703800 and a geometry with no PGM frustum pointer do not change. A copy geometry
    /// (slot 177, `original`, is not the geometry) acts only in the walk of the copies, and each other geometry only in
    /// the walk of the originals. Outside an internal evaluate (the manager globals byte +24), slot 44 of the geometry
    /// (`update_geometry_positions_and_transforms`) then writes the value of the present state into the cached value,
    /// and the transforms go: slot 24 (`initialise_for_resolve`, 0x5b1bb0: the five slots become the identity; the
    /// port takes the g2 byte +23 as 0) and slot 25 (`delete_rigid`, 0x5b0ae0).
    ///
    /// - A point (0x825230): `set_fvalue(point_value(true))` (slots 205 and 50).
    /// - A line (0x825290): the direction `line_direction(true, true)` (slot 52) as a `D3U_dir2(v, 0)` (0xb5b430),
    ///   then the base point `line_base_point(true)` (slot 51), and `initialise_line` (0x5d2000: `set_fbase_point`
    ///   and `set_fdirection`).
    /// - A circle (0x825370): the radius `circle_radius(true)` (slot 54), the centre `circle_centre(true)` (slot 53),
    ///   and `initialise_circle` (0x815190: `set_fcentre` and `set_fradius`).
    ///
    /// # Panics
    ///
    /// For a variable with a PGM frustum pointer (`DCM2_variable::value` and `set_start_value`), and for a geometry
    /// with a PGM frustum pointer that is not a point, a line, or a circle with a cache, or that is a copy.
    fn update_node_position(&mut self, g: Id<GNode>, originals: bool) {
        let geometry = self.geometry(g);
        if self.is_variable_g(g) {
            if !geometry.pgm.pointer.is_null() {
                not_ported(
                    "update_geometry_positions_and_transforms of a variable g node with a PGM frustum pointer",
                    0x82_5050,
                );
            }
            return;
        }
        if geometry.is_not_geometry() || geometry.pgm.pointer.is_null() {
            return;
        }
        if geometry.original.is_none() != originals {
            return;
        }
        if geometry.original.is_some() || geometry.cached.is_none() {
            not_ported(
                "update_geometry_positions_and_transforms of a copy geometry or a geometry with no cache that has a \
                 PGM frustum pointer",
                0x82_3e60,
            );
        }
        let kind = geometry.kind;
        let view = self.bond_globals().view;
        let b = self.bond_geometry(g);
        let value = match kind {
            GeometryKind::POINT => GeometryValue::Point {
                position: b.value(&view),
            },
            GeometryKind::LINE => {
                let direction = b.line_direction(&view, true, true).normalised();
                GeometryValue::Line {
                    point: b.line_base_point(&view),
                    direction,
                }
            }
            GeometryKind::CIRCLE => {
                let radius = b.radius(&view);
                GeometryValue::Circle {
                    centre: b.value(&view),
                    radius,
                }
            }
            _ => not_ported(
                "update_geometry_positions_and_transforms of a geometry with a PGM frustum pointer that is not a \
                 point, a line, or a circle",
                0x82_3e60,
            ),
        };
        let geometry = self.geometry_mut(g);
        geometry.cached = Some(value);
        geometry.slots.slots = [Transform2d::IDENTITY; 5];
        geometry.slots.rigid = None;
        geometry.slots.rigid_copy = None;
    }

    /// `DCM2_v_node::update_help_point_positions_and_transforms(stack, flag, true)` (0x81f960) of each d node of the
    /// dimension list (+104) and then of the system dimension list (+144) of the partition `p`, from the head. O(d·k)
    /// in the d nodes and the identicals of their ends.
    ///
    /// A d node acts only if one of its g nodes is identical to a geometry with a PGM frustum pointer
    /// (`identical_to_pgm_geometry`, 0x8154b0, [`Self::identical_to_pgm_geometry`]): the g node of its first bond,
    /// the g node of the second bond, then slots 175, 176, and 177 (`third_gnode` and the next two, null in the base
    /// class). Then each of its two dim ends calls `DCM2_dim_end::update_help_point_positions_and_transforms`
    /// (0x80d1e0), which acts only on a dim end with a help point (+24). Thus a d node with no help point does not
    /// change.
    ///
    /// # Panics
    ///
    /// For a d node with a help point that acts (slot 38 of the help point), and for a d node with a help point whose
    /// type overrides slot 175, 176, or 177.
    fn update_help_point_positions(&self, p: Id<Partition>) {
        let lists = [self.partitions[p].dimensions, self.partitions[p].system_dimensions];
        for list in lists {
            for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
                if !self.d_nodes[d].data.help_points.iter().any(|&help| help) {
                    continue;
                }
                let [g1, g2] = self.d_ends(d);
                if !self.identical_to_pgm_geometry(g1) && !self.identical_to_pgm_geometry(g2) {
                    // The slots 175 thru 177 of the original are the slots 174 thru 176 of the override tables.
                    for slot in [174, 175, 176] {
                        self.stop_at_override(d, slot);
                    }
                    continue;
                }
                not_ported(
                    "update_help_point_positions_and_transforms of a help point of a d node on a geometry with a PGM \
                     frustum pointer (DCM2_dim_end, slot 38 of the help point)",
                    0x80_d1e0,
                );
            }
        }
    }

    /// `identical_to_pgm_geometry(g)` (0x8154b0): `true` if `g` or one of its identicals (`stack_all_identicals`,
    /// 0x5fc4c0) has a geometry with no type bit of 0xA703800 and a PGM frustum pointer. O(k·b) in the identicals and
    /// their bonds.
    pub(super) fn identical_to_pgm_geometry(&self, g: Id<GNode>) -> bool {
        self.prg_stack_all_identicals(g).into_iter().any(|h| {
            let geometry = self.geometry(h);
            !geometry.is_not_geometry() && !geometry.pgm.pointer.is_null()
        })
    }

    /// `DCM2_idim_sys_manager::set_apply_transforms(state)` (0x817b30) of slot 102 (0x8113d0): the state (0 if it is
    /// not 1 thru 13) goes into the g2 globals of each partition of the list. O(p).
    pub(crate) fn set_apply_transforms_of_manager(&mut self, state: i32) {
        let state = if (1..=13).contains(&state) { state } else { 0 };
        for p in self.partition_list.clone() {
            self.set_partition_apply_state(p, crate::model::view::ApplyState(state));
        }
    }

    /// `DCM2_idim_sys_manager::apply_transforms()` (0x817b10) of slot 101 (0x811370): the apply state of the g2
    /// globals of the main partition, or 0 if it is not 1 thru 13. O(1).
    #[must_use]
    pub(crate) fn apply_transforms_of_manager(&self) -> i32 {
        let state = self.partition_g2(self.main).apply_state.0;
        if (1..=13).contains(&state) { state } else { 0 }
    }

    /// `DCM2_idim_sys_manager::output_statuses_to_application()` (0x8196f0) of slot 83 (0x810c50): on the stack of
    /// the partitions (`stack_partitions`), first the g statuses of each partition (`output_all_g_statuses`,
    /// 0x634f20), then the v statuses of each (`output_all_v_statuses`, 0x635140: the d nodes, the r nodes, and the e
    /// nodes), then the high-level statuses of each (0x6351b0). Each partition uses its selector (+2820) and its g2
    /// globals. The result is `true`. O(n) in the nodes.
    pub(crate) fn output_statuses_to_application(&mut self) -> bool {
        self.send_frustum_reads();
        let stack = self.stack_partitions();
        for &p in &stack {
            self.use_g2(p);
            let sel = self.partitions[p].selector;
            self.output_all_g_statuses(p, sel);
        }
        for &p in &stack {
            self.use_g2(p);
            let sel = self.partitions[p].selector;
            self.output_d_statuses(p, sel);
            self.output_e_statuses(p, sel);
        }
        if stack.contains(&self.main) {
            let main = self.main;
            self.use_g2(main);
            self.output_high_level_statuses();
        }
        true
    }

    /// `DCM2_idim_sys_manager::output_transforms_to_application()` (0x819790) of slot 84 (0x810ca0): on the stack of
    /// the partitions, each step on each partition in turn: `notify_inversions_to_application` (0x6387f0),
    /// `output_all_help_points` (0x6362f0), `output_changed_splines` (0x634ee0), `output_changed_conics` (0x634f00),
    /// `output_all_transforms` (0x634db0), `output_all_pattern_values`, and `output_all_winding_angles`. Then the
    /// cache status 4 of each partition. The result is `true`. O(n) in the nodes.
    pub(crate) fn output_transforms_to_application(&mut self) -> bool {
        self.send_frustum_reads();
        let stack = self.stack_partitions();
        for &p in &stack {
            self.use_g2(p);
            let sel = self.partitions[p].selector;
            self.notify_inversions_to_application(p, sel);
        }
        for &p in &stack {
            self.use_g2(p);
            self.output_help_points(p);
        }
        for kind in [5, 6] {
            for &p in &stack {
                self.use_g2(p);
                let q = &self.partitions[p];
                for list in [q.unknown, q.resolved, q.unresolved] {
                    self.output_changed_curves(list, kind);
                }
            }
        }
        for &p in &stack {
            self.use_g2(p);
            self.output_all_transforms(p);
        }
        for &p in &stack {
            self.use_g2(p);
            self.output_all_pattern_values(p);
        }
        for &p in &stack {
            self.use_g2(p);
            self.output_winding_angles(p);
        }
        for &p in &stack {
            self.use_g2(p);
            self.update_cache_status(4);
        }
        true
    }

    /// `DCM2_g_node_list::output_changed_splines()` (0x729b10) for `kind` 5, and `output_changed_conics()` (0x729bb0)
    /// for `kind` 6, on the list `list`, from the head. O(n) in the nodes and the control points.
    ///
    /// The walk goes into the member list of a set (slot 26) in place of the set. A node that is not a system node
    /// (slot 55), with a geometry of the type `kind`, whose original (slot 62) is a regenerated curve parent
    /// (`a_regenerated_curve_parent`, 0x2952a0), gets `output_changed_spline` or `output_changed_conic` of its node
    /// data.
    fn output_changed_curves(&mut self, list: Id<NodeList<GNode>>, kind: i32) {
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            if let Some(members) = self.g_nodes[g].app_set.as_ref().map(|data| data.members) {
                self.output_changed_curves(members, kind);
                continue;
            }
            if self.system_node(g) || self.geometry(g).kind.0 != kind {
                continue;
            }
            let original = self.split_original(g);
            if !self.regenerated_curve_parent(original) {
                continue;
            }
            if kind == 5 {
                let _ = self.output_changed_spline(g);
            } else {
                let _ = self.output_changed_conic(g);
            }
        }
    }

    /// `a_regenerated_curve_parent(g)` (0x2952a0, static): a spline or a conic (the types 5 and 6) that is not rigid
    /// (slot 24 of the node data), not fixed (+140 is not 0), and not in a set of the type 10, whose split children
    /// (`DCM2_g_node::child(i)` from 0) are each a regenerated curve parent. O(c) in the split family.
    fn regenerated_curve_parent(&self, g: Id<GNode>) -> bool {
        let kind = self.geometry(g).kind.0;
        if !(5..=6).contains(&kind) {
            return false;
        }
        let rigid = if kind == 5 {
            self.spline(g).rigidity == 0
        } else {
            self.conic(g).rigidity == 0
        };
        if rigid || self.g_nodes[g].fixed == crate::system::nodes::FixedState::FIXED {
            return false;
        }
        if self.my_set(g).is_some_and(|set| self.geometry(set).kind.0 == 10) {
            return false;
        }
        let children = self.split_nodes.children.get(&g).cloned().unwrap_or_default();
        children.into_iter().all(|child| self.regenerated_curve_parent(child))
    }

    /// `DCM2_idim_sys_manager::on_pgm_compute_end(type)` (0x817b80) of slot 43 (`inform_dcm_of_pgm_compute_end`,
    /// 0x80f9e0). The result is `true`. O(n) in the nodes.
    ///
    /// 1. `mark_second_order_flip_nodes` (0x6348d0) of each partition of the list: each f node (+208) gets the byte
    ///    +52.
    /// 2. With a rigidity analyser (manager +2480), `determine_rigidities`.
    /// 3. The manager globals byte +370 becomes 0, and the two nodes info caches (+2464, +2472) go.
    /// 4. `restore_broken_numerical_occs` (0x638770) of each partition: the subdiagram of each numeric node of the
    ///    resolved list (slot 124) gets `restore_num_occ_statuses` (0x761570).
    /// 5. `set_help_points_in_computed_positions(false)`.
    /// 6. For the type 6 (a move), the `DCM2_mande_cleanup` of the drag positions cache.
    ///
    /// # Panics
    ///
    /// For the type 6.
    pub(crate) fn on_pgm_compute_end(&mut self, kind: i32) -> bool {
        for p in self.partition_list.clone() {
            for f in self.partitions[p].flips.clone() {
                self.f_nodes[f].second_order = true;
            }
        }
        self.determine_rigidities();
        self.pgm.in_compute = false;
        self.pgm.info_cache = None;
        self.pgm.temporary_cache = None;
        for p in self.partition_list.clone() {
            for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].resolved) {
                if let Some(sub) = self.g_nodes[g].subdiagram.as_deref_mut() {
                    let _ = sub.restore_num_occ_statuses();
                }
            }
        }
        self.pgm.help_points_in_computed_positions = false;
        if kind == 6 {
            not_ported("the DCM2_mande_cleanup of on_pgm_compute_end for a move", 0x81_7b80);
        }
        true
    }

    /// `DCM2_profile_itf_impl::tidy_up(a1)` (0x811180, slot 96): `DCM2_idim_sys_manager::output_data(stack, a1)`
    /// (0x69ad10) on the stack of the partitions ([`Self::output_data`]). With `a1`, the refresh of the geometries
    /// follows: `update_cache(stack, false, 0, 3, 1)` (0x69aaf0), one `Cache_updater` for each partition with the full
    /// byte 0, the update options 0, the update type 3, and the mask 1. The result is `true`. O(n) in the nodes.
    pub(crate) fn pgm_tidy_up(&mut self, a1: bool) -> bool {
        let stack = self.stack_partitions();
        self.output_data(&stack);
        if a1 {
            self.send_frustum_reads();
            let old = std::mem::replace(&mut self.pgm.update_type, 3);
            self.flagged_parents = Some(Vec::new());
            for &p in &stack {
                self.use_g2(p);
                self.refresh_partition_with(p, false, 0, 1);
            }
            self.flagged_parents = None;
            self.pgm.update_type = old;
            self.send_frustum_reads();
        }
        true
    }

    /// `DCM2_idim_sys_manager::clean_up_lock_bonds()` (0x819360) of slot 90 (0x810e30): `clean_up_nodes` (0x640850)
    /// of each partition of the ring from the second. The result is `true`. O(n) in the nodes.
    pub(crate) fn clean_up_lock_bonds(&mut self) -> bool {
        for p in self.ring_from_second() {
            self.clean_up_nodes(p);
        }
        true
    }

    /// The undo flag of the variable g node `g` (the byte +128 of its scalar freedom, slot 309 `variable_g`), or
    /// `None` for a node that is not a variable. O(1).
    fn variable_undo_for_dynamic(&self, g: Id<GNode>) -> Option<bool> {
        let node = &self.g_nodes[g];
        if let Some(rho) = node.rho_variable.as_deref() {
            return Some(rho.undo_for_dynamic);
        }
        match (node.public_variable.as_deref(), node.variable.as_deref()) {
            (Some(public), _) => Some(public.undo_for_dynamic),
            (None, Some(chain)) => Some(chain.undo_for_dynamic),
            (None, None) => None,
        }
    }

    /// `DCM2_g_node_util::propagate_false_undo_for_dynamic_statuses(list, F, stack)` (0x606210) on the list `list`,
    /// from the head. O(n + b).
    ///
    /// Each g node with no F: the walk goes into its member list first (slot 26). Then the node walk
    /// ([`Self::false_undo_node`]) runs for a variable whose undo flag is clear, and for a node that is not a variable
    /// if its geometry has a type bit of 0xA703800 or bit 0 of +372 (`DCM2_geometry::flag(0)`) clear.
    fn false_undo_list(&mut self, list: Id<NodeList<GNode>>, flag: &mut HashSet<Id<GNode>>) {
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            if flag.contains(&g) {
                continue;
            }
            if let Some(members) = self.g_nodes[g].app_set.as_ref().map(|data| data.members) {
                self.false_undo_list(members, flag);
            }
            let walk = match self.variable_undo_for_dynamic(g) {
                Some(undo) => !undo,
                None => {
                    let geometry = self.geometry(g);
                    geometry.type_bit & NOT_GEOMETRY_BITS != 0 || geometry.flags_372 & 1 == 0
                }
            };
            if walk {
                self.false_undo_node(g, flag);
            }
        }
    }

    /// `DCM2_g_node_util::propagate_false_undo_for_dynamic_statuses(g, F, stack)` (0x605d00). O(n + b) in the nodes of
    /// the walk and their bonds.
    ///
    /// The node gets the undo flag `false` (the scalar freedom of a variable, else slot 41 of a geometry with none of
    /// the type bits 0xA703800: [`Self::base_set_g_undo_for_dynamic`]) and F. Then the walk goes to each node with no
    /// F, in this sequence: the split children (`DCM2_g_node::child(i)` from 0), the original (slot 62) if it is not
    /// `g`, the other g node of each bond (+168) of a DEPENDENCE or a SIMPLE_DEPENDENCE, the control points of a
    /// spline (`spline_dependee(i)`), the drag partner, the set of a member if it has a member list, and each member
    /// of its own member list whose geometry has none of the type bits 0xA703800.
    ///
    /// # Panics
    ///
    /// For a spline with interpolation conditions (`DCM_BS_DEPENDENCE` 1) and for a conic with control g nodes.
    fn false_undo_node(&mut self, g: Id<GNode>, flag: &mut HashSet<Id<GNode>>) {
        self.base_set_g_undo_for_dynamic(g, false);
        flag.insert(g);
        let children = self.split_nodes.children.get(&g).cloned().unwrap_or_default();
        for child in children {
            if !flag.contains(&child) {
                self.false_undo_node(child, flag);
            }
        }
        let original = self.split_original(g);
        if original != g && !flag.contains(&original) {
            self.false_undo_node(original, flag);
        }
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let kind = self.d_nodes[self.bonds[h].d_node].kind;
            if kind != ConstraintKind::DEPENDENCE && kind != ConstraintKind::SIMPLE_DEPENDENCE {
                continue;
            }
            let other = self.other_node(h);
            if !flag.contains(&other) {
                self.false_undo_node(other, flag);
            }
        }
        match self.geometry(g).kind.0 {
            5 => {
                if self.spline(g).dependence == 1 {
                    not_ported(
                        "propagate_false_undo_for_dynamic_statuses of a spline with interpolation conditions",
                        0x60_5d00,
                    );
                }
                for i in 0..self.spline(g).control_nodes.len() {
                    if let Some(c) = self.control_point(g, i)
                        && !flag.contains(&c)
                    {
                        self.false_undo_node(c, flag);
                    }
                }
            }
            6 => not_ported(
                "propagate_false_undo_for_dynamic_statuses of a conic (its control g nodes)",
                0x60_5d00,
            ),
            _ => {}
        }
        if let Some(partner) = self.drag_partner(g)
            && !flag.contains(&partner)
        {
            self.false_undo_node(partner, flag);
        }
        if let Some(set) = self.my_set(g)
            && self.g_nodes[set].app_set.is_some()
            && !flag.contains(&set)
        {
            self.false_undo_node(set, flag);
        }
        if let Some(members) = self.g_nodes[g].app_set.as_ref().map(|data| data.members) {
            for m in nodes_of(&self.g_nodes, &self.g_lists, members) {
                if !flag.contains(&m) && self.geometry(m).type_bit & NOT_GEOMETRY_BITS == 0 {
                    self.false_undo_node(m, flag);
                }
            }
        }
    }

    /// `DCM2_g_node_list::propagate_not_changed(a1, a2)` (0x822da0) on the list `list`, from the head. O(n), plus the
    /// walks of `not_changed`.
    ///
    /// Each g node with an internal status that is not 0 thru 3, 6 thru 9 (`DCM2_not_consistent`), or 10 gets slot 72
    /// (`not_changed(a1, null, a2, null)`). Then the walk goes into the member list of a set (slot 26), else into the
    /// g node list (+16) of its dependee solver (+368).
    fn propagate_not_changed_list(&mut self, list: Id<NodeList<GNode>>, a1: bool, a2: bool) {
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            let k = status_slot(self.globals.apply_state.0);
            let status = self.g_nodes[g].s_status[k];
            if status <= 3 || (6..=10).contains(&status) {
                continue;
            }
            self.not_changed(g, a1, None, a2, None);
            if let Some(data) = &self.g_nodes[g].app_set {
                let members = data.members;
                self.propagate_not_changed_list(members, a1, a2);
            } else if let Some(solver) = self.g_nodes[g].dependee_solver {
                let nodes = self.dependee_solvers[solver].nodes;
                self.propagate_not_changed_list(nodes, a1, a2);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use d3u::geom::Vec2;
    use dcm_types::AppPtr;

    use crate::model::geometry::GeometryValue;
    use crate::model::transform::Transform2d;
    use crate::model::view::ApplyState;
    use crate::pgm::hub::tests::loop_system;
    use crate::system::test_app::Shape;

    /// `gdb` in the pgm seed 3022 at `DCM2_point::update_geometry_positions_and_transforms` (0x825230) of slot 66: the
    /// point of `app#115` in the state 1 has the value (284.2, −25) and the translation (−149.31138457126386,
    /// 28.243385072805832) in slot 2. The state 1 reads slot 0, the identity, thus the value stays (284.2, −25) after
    /// `set_fvalue` (0x825261). The transforms then become the identity. A geometry with no PGM frustum pointer does
    /// not change.
    #[test]
    fn slot_66_writes_the_present_value_of_a_pgm_point_and_the_identity() {
        let shapes = [Shape::Circle([0.0, 0.0], 2.0), Shape::Point([2.0, 0.0])];
        let (mut s, g, _) = loop_system(&shapes, &[(0, 1)], (None, 0, None));
        let p = s.main;
        s.set_partition_apply_state(p, ApplyState(1));
        let point = Vec2::new(284.2, -25.0);
        let geometry = s.geometry_mut(g[1]);
        geometry.cached = Some(GeometryValue::Point { position: point });
        geometry.pgm.pointer = AppPtr::from_addr(0x7a11);
        geometry.slots.slots[2].set_translation(Vec2::new(-149.311_384_571_263_86, 28.243_385_072_805_832));
        s.geometry_mut(g[0]).slots.slots[2].set_translation(Vec2::new(1.0, 0.0));
        assert!(s.update_geometry_positions_and_transforms_of_manager(true));
        let geometry = s.geometry(g[1]);
        assert_eq!(geometry.cached, Some(GeometryValue::Point { position: point }));
        assert_eq!(geometry.slots.slots, [Transform2d::IDENTITY; 5]);
        assert_eq!(s.geometry(g[0]).slots.slots[2].tx, 1.0);
    }
}
