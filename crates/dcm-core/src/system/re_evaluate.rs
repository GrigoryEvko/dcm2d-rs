//! The partition solve of `re_evaluate`: `DCM2_idimension_system::re_evaluate_compute` (0x64f940, notes section
//! 26.1) and its state check.
//!
//! The function has two paths. Path A makes a new plan, and path B uses the plan of the last solve again. Path B
//! occurs only if the mode is the saved mode and the last command is 1, 2, or 6. `re_evaluate_internal` writes the
//! last command 0 when that is not true. Thus the first `re_evaluate` and each `re_evaluate` after a reset take path
//! A, and a `re_evaluate` after a solve with no reset takes path B.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::nodes::GNode;
use super::statuses::ComputeBranches;
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::list::nodes_of;
use crate::model::view::ApplyState;
use crate::options::keys;

/// The internal status `UNKNOWN` (16), which `clean_up_abort` writes into each node.
const UNKNOWN: i32 = 16;

/// The bit of the g node flag word +488 that `DCM2_g_node_list::set_fully_incremental` (0x72a310) sets.
/// `DCM_last_evaluation_type_g` reads it.
const G_FULLY_INCREMENTAL: u32 = 0x8;

/// The bit of the d node flag word +296 that `DCM2_d_node_list::set_fully_incremental` (0x72dd90) sets.
const D_FULLY_INCREMENTAL: u32 = 0x200;

/// The result of `DCM2_state_check::verify_state`: the state agrees with the saved state.
pub const STATE_SAME: i32 = 0;
/// The result of `DCM2_state_check::verify_state`: the mode is not the saved mode.
pub const STATE_MODE_CHANGED: i32 = 1;
/// The result of `DCM2_state_check::verify_state`: the listed nodes are not the saved nodes.
pub const STATE_NODES_CHANGED: i32 = 2;

impl<F: Application> System<F> {
    /// `DCM2_state_check::verify_state(mode, n, list)` (0x9cd920) on the state check of a partition (+2440). O(n) in
    /// the nodes, with a hash set in place of the node flags of the original.
    ///
    /// The result is [`STATE_MODE_CHANGED`] if the mode is not the saved mode, [`STATE_NODES_CHANGED`] if the count
    /// is not the saved count or a listed node is not a saved node, and [`STATE_SAME`] if not.
    #[must_use]
    pub fn verify_state(&self, p: Id<Partition>, mode: i32, list: &[Id<GNode>]) -> i32 {
        let (saved_mode, saved) = self.partitions[p]
            .state_check
            .as_ref()
            .map_or((1, &[][..]), |(m, nodes)| (*m, nodes.as_slice()));
        if saved_mode != mode {
            return STATE_MODE_CHANGED;
        }
        if saved.len() != list.len() {
            return STATE_NODES_CHANGED;
        }
        let saved: HashSet<Id<GNode>> = saved.iter().copied().collect();
        if list.iter().all(|g| saved.contains(g)) {
            STATE_SAME
        } else {
            STATE_NODES_CHANGED
        }
    }

    /// `DCM2_idimension_system::verify_re_evaluate_state(n, list, mode)` (0x6417a0). O(n) in the nodes.
    ///
    /// A changed mode resets the partition (`reset(P, true)`: the plan, the last command, and the state check nodes
    /// go), and then saves the new state. Changed nodes with option 10190 (`FMANAGE_CHANGING_SOFT_REFS`) on reset the
    /// transforms of the resolved list, and then save the state. Changed nodes with the option off save nothing.
    ///
    /// # Panics
    ///
    /// For changed nodes with option 10190 on: `DCM2_g_node_list::reset_transforms` (0x728a00) comes with task K.4.
    /// COMSOL gives no node list, thus the count is always the saved count 0.
    pub fn verify_re_evaluate_state(&mut self, p: Id<Partition>, list: &[Id<GNode>], mode: i32) {
        match self.verify_state(p, mode, list) {
            STATE_MODE_CHANGED => {
                self.reset(p, true);
                self.save_state(p, mode, list);
            }
            STATE_NODES_CHANGED if self.globals.options.flag(keys::MANAGE_CHANGING_SOFT_REFS) => {
                panic!("reset_transforms for a changed node list of re_evaluate comes with task K.4")
            }
            _ => {}
        }
    }

    /// `DCM2_idimension_system::re_evaluate_compute(n, list, flag, mode, undo_mode)` (0x64f940, notes section 26.1).
    /// The result is `true` if the partition used its plan again (path B). O(n log n) in the nodes, as `prepare`, plus
    /// the plan and the compute.
    ///
    /// 1. The reuse decision: the mode is the mode of the state check, and the last command is 1, 2, or 6. The code
    ///    reads it before the state check.
    /// 2. [`Self::verify_re_evaluate_state`], [`Self::set_solving_mode`], and the byte +2436 = `flag`.
    /// 3. If the changed status is 4, [`Self::calculate_changed_status`]. Then the copy +2780 gets the changed
    ///    status. The byte +64 of the object at +2712 = 1 has no reader in the port.
    /// 4. [`Self::enable_cacheing`] on the unknown, the resolved, and the unresolved list.
    /// 5. [`Self::prepare_with_last`] with the command 6 if `undo_mode` is true (`DCM_UNDO_TO_PREVIOUS`), else 2. If
    ///    `prepare` gives `None` (a user abort), the result is `false` with no other step. The state after `prepare`
    ///    (v30 in the decompiled text) is 4 after `prepare(6)`. After `prepare(2)`, it is 4 if the g2 globals byte
    ///    +136 is set, else 1.
    /// 6. The byte +2786: with the flag, `value != 1` of option 17703. Without the flag, 1.
    /// 7. Path A: `resolve_geometries`, `process_soft_references` only for listed nodes, `process_chirality_changes`,
    ///    `initialise_for_resolve(false)` on the resolved, the unknown, and the unresolved list (in this order),
    ///    `initialise_help_point_transforms` on the dimension list and the system dimension list,
    ///    and [`Self::compute_and_statuses`] with the flag, the step handlers, the pre-jiggle state 5, and the last
    ///    status 0 of the full path of `prepare`.
    /// 8. Path B: [`Self::re_evaluate_path_b`] with the state after `prepare` and the last status of `prepare`.
    /// 9. The end: the byte +2805 = `!flag`, the byte +2806 = 1, the manager byte +1120 = 0 (no reader in the port),
    ///    and `reset_changed_status(true, false)`. Path B then marks the node lists "fully incremental"
    ///    ([`Self::set_fully_incremental`]). The byte +2786 becomes 1. Path A gives `false`, and path B gives `true`.
    ///
    /// A failed step calls [`Self::clean_up_abort`], writes the byte +2786 = 1, and gives `false` (path A) or `true`
    /// (path B) with no end step. Thus a failed reuse also counts as incremental. Path A writes the state after
    /// `prepare` only in the pre-jiggle branch, between the states 5 and 4, thus path A does not need it. Path A also
    /// stops at a failed `check_constraints_satisfied`, which `evaluate` ignores. That function always gives `true` in
    /// the slice.
    pub fn re_evaluate_compute(
        &mut self,
        p: Id<Partition>,
        list: &[Id<GNode>],
        flag: bool,
        mode: i32,
        undo_mode: bool,
    ) -> bool {
        let q = &self.partitions[p];
        let saved_mode = q.state_check.as_ref().map_or(1, |(m, _)| *m);
        let reuse = mode == saved_mode && matches!(q.last_command, 1 | 2 | 6);
        self.verify_re_evaluate_state(p, list, mode);
        self.set_solving_mode(p, mode);
        self.partitions[p].compute_statuses = flag;
        if self.partitions[p].changed_status == 4 {
            self.calculate_changed_status(p);
        }
        let q = &mut self.partitions[p];
        q.changed_status_copy = q.changed_status;
        // The changed flag of the deduce object (+2712, its +64).
        q.deduce.changed = true;
        let (unknown, resolved, unresolved) = (q.unknown, q.resolved, q.unresolved);
        for l in [unknown, resolved, unresolved] {
            self.enable_cacheing(l);
        }
        let Some(last) = self.prepare_with_last(p, if undo_mode { 6 } else { 2 }, false) else {
            return false;
        };
        let state = ApplyState(if undo_mode || self.globals.prepare_undone { 4 } else { 1 });
        let post = flag && self.globals.options.get(keys::STATUSES_MODE) == 1;
        self.partitions[p].jiggle_mode = !post;
        let solved = if reuse {
            self.re_evaluate_path_b(p, list, flag, state, last)
        } else {
            self.re_evaluate_path_a(p, list, flag)
        };
        if !solved {
            self.clean_up_abort(p);
            self.partitions[p].jiggle_mode = true;
            return reuse;
        }
        let q = &mut self.partitions[p];
        q.stale = !flag;
        q.evaluated = true;
        self.second_jiggle_starts_set = false;
        self.reset_changed_status(p, true, false);
        if reuse {
            self.set_fully_incremental(p);
        }
        self.partitions[p].jiggle_mode = true;
        reuse
    }

    /// Path B of `re_evaluate_compute` (0x64f940, the decompiled lines 176 thru 277): the solve with the plan of the
    /// last solve. The result is `false` after a failed step. O(n) in the nodes, plus the compute.
    ///
    /// 1. [`Self::process_chirality_changes`].
    /// 2. Slot 81 (`update_solve_sigs`, 0x5f6230) on each node of the resolved list: it only adds 1 to a counter of
    ///    the solve statuses, which the port does not keep.
    /// 3. [`Self::update_ambiguous_roots_of_partition`]: if the global data +12 (the count of the circles) or +208 is
    ///    not 0, `DCM2_g_node::update_ambiguous_roots` (0x5f62b0) on each node of the resolved list.
    /// 4. One of four branches. `state` is the state after `prepare`:
    ///    - The post mode (the flag, option 17703 = 1): `state`, `reset_for_compute(false)`, the step handlers,
    ///      `compute_resolved(false, false, false)`, [`Self::compute_jiggled_from_solved`] (`true`, thus the state
    ///      13), [`Self::set_failing_statuses_post_evaluate`], and `check_constraints_satisfied(2)`.
    ///    - The pre-jiggle mode (the flag, option 17703 not 1): the state 5 if `state` is 4, else 2,
    ///      `reset_for_compute(false)`, the step handlers, the jiggle of the resolved and the unresolved list, the
    ///      dynamic root update of the d lists, and `compute_resolved(true, false, false)`. Then the plain compute.
    ///    - No flag and the changed status 1 ([`Self::incremental_re_evaluate_possible`]): `state`,
    ///      `initialise_step_handlers(false)`, and `incremental_compute_resolved` (0x65abc0).
    ///    - No flag and a different changed status: the plain compute.
    ///
    ///    The plain compute is `state`, `reset_for_compute(false)`, `initialise_step_handlers(true)`, and
    ///    `compute_resolved(false, false, false)`. After the three branches that are not the post mode,
    ///    `check_constraints_satisfied(2)` runs, and its result has no effect.
    /// 5. [`Self::set_solved_statuses`] with the flag only, `position_soft_references(n, list, false)`
    ///    ([`Self::position_soft_references_listed`]), and [`Self::tidy_up`] with the last status of `prepare`.
    ///
    /// # Panics
    ///
    /// For the panics of the computes.
    pub fn re_evaluate_path_b(
        &mut self,
        p: Id<Partition>,
        list: &[Id<GNode>],
        flag: bool,
        state: ApplyState,
        last: bool,
    ) -> bool {
        if !self.process_chirality_changes(p) {
            return false;
        }
        // The decompiled lines 183 thru 190: slot 81 (`update_solve_sigs`) of each node of the resolved list.
        self.update_solve_sigs(p);
        self.update_ambiguous_roots_of_partition(p);
        let post = flag && self.globals.options.get(keys::STATUSES_MODE) == 1;
        if post {
            self.globals.apply_state = state;
            let computed = self.reset_for_compute(p, false)
                && self.initialise_step_handlers(p, true)
                && self.compute_resolved(p, false, false, false)
                && self.compute_jiggled_from_solved(p, true)
                && self.set_failing_statuses_post_evaluate(p)
                && self.check_constraints_satisfied(p, 2, false, false);
            return computed && self.set_solved_statuses(p) && self.re_evaluate_path_b_end(p, list, last);
        }
        let computed = if flag {
            self.globals.apply_state = ApplyState(if state.0 == 4 { 5 } else { 2 });
            if !self.reset_for_compute(p, false) || !self.initialise_step_handlers(p, true) {
                return false;
            }
            self.jiggle_resolved_list(p, 1.0);
            self.jiggle_unresolved_list(p, 1.0);
            self.dynamic_root_update_lists(p);
            if !self.compute_resolved(p, true, false, false) {
                return false;
            }
            self.globals.apply_state = state;
            self.plain_compute(p, state)
        } else if self.incremental_re_evaluate_possible(p) {
            self.globals.apply_state = state;
            if !self.initialise_step_handlers(p, false) {
                return false;
            }
            self.incremental_compute_resolved(p)
        } else {
            self.plain_compute(p, state)
        };
        if !computed {
            return false;
        }
        self.check_constraints_satisfied(p, 2, false, false);
        if flag && !self.set_solved_statuses(p) {
            return false;
        }
        self.re_evaluate_path_b_end(p, list, last)
    }

    /// The plain compute of path B (0x64f940, the decompiled lines 270 thru 276): the state after `prepare`,
    /// `reset_for_compute(false)`, `initialise_step_handlers(true)`, and `compute_resolved(false, false, false)`. The
    /// result is `false` after a failed step. O(n) in the nodes, plus the compute.
    fn plain_compute(&mut self, p: Id<Partition>, state: ApplyState) -> bool {
        self.globals.apply_state = state;
        self.reset_for_compute(p, false)
            && self.initialise_step_handlers(p, true)
            && self.compute_resolved(p, false, false, false)
    }

    /// `DCM2_idimension_system::incremental_compute_resolved()` (0x65abc0): the compute of path B for a partition with
    /// the changed status 1. The result is `false` after a failed step. O(n) in the nodes, plus the computes.
    ///
    /// 1. With the incremental status (+2816) 0 or 2: each node of the resolved list loses the incremental bit (bit 0
    ///    of +488). A `DCM2_apply_transforms` sets the state 5 if the state is 4, 5, 8, or 13 (the mask 0x2130), else
    ///    2, and gives the old state back at its end. Then `reset_for_compute(false)`, [`Self::jiggle_changed`] (the
    ///    manager is not configuring, thus no `jiggle_for_configure`), and `compute_resolved(false, true, false)`.
    ///    After a success, the incremental status 4 marks each node of the resolved list (`mark_incremental`) and
    ///    gives 1, a compute that is not complete (+2813) marks each node and gives 3, and else the status is 1. Then
    ///    [`Self::unjiggle_all`] and `DCM2_g_node_list::reset_transforms` (0x728a00) of the resolved list
    ///    ([`Self::reset_list_transforms`]). A failed compute gives `unjiggle_all` and `false`, and a failed reset
    ///    gives `false`.
    /// 2. With the drag arrays (+2552 is more than 0): `reset_for_compute_for_drag(true)` (a failure gives
    ///    `clean_up_abort` and `false`) and `prepare_dragged_geometries_for_compute`. Else `reset_for_compute(false)`.
    /// 3. [`Self::compute_incrementally`]. With a complete compute, the incremental status 3 becomes 0.
    fn incremental_compute_resolved(&mut self, p: Id<Partition>) -> bool {
        use super::drag_compute::G_INCREMENTAL;
        let status = self.partitions[p].incremental_status;
        if status & !2 == 0 {
            let resolved = self.partitions[p].resolved;
            for g in nodes_of(&self.g_nodes, &self.g_lists, resolved) {
                self.g_nodes[g].flags &= !G_INCREMENTAL;
            }
            let saved = self.globals.apply_state;
            let state = u32::try_from(saved.0).unwrap_or(u32::MAX);
            let jiggled = state <= 13 && (0x2130_u32 >> state) & 1 != 0;
            self.globals.apply_state = ApplyState(if jiggled { 5 } else { 2 });
            let computed = self.reset_for_compute(p, false) && {
                self.jiggle_changed(p);
                let computed = self.compute_resolved(p, false, true, false);
                if computed {
                    let complete = self.partitions[p].compute_complete;
                    let incremental = self.partitions[p].incremental_status;
                    if incremental == 4 || !complete {
                        for g in nodes_of(&self.g_nodes, &self.g_lists, resolved) {
                            self.mark_incremental(g);
                        }
                    }
                    self.partitions[p].incremental_status = if incremental != 4 && !complete { 3 } else { 1 };
                }
                self.unjiggle_all(p);
                if computed {
                    self.reset_list_transforms(resolved);
                }
                computed
            };
            self.globals.apply_state = saved;
            if !computed {
                return false;
            }
        }
        if self.partitions[p].drag_arrays.nodes.is_empty() {
            if !self.reset_for_compute(p, false) {
                return false;
            }
        } else {
            if !self.reset_for_compute_for_drag(p, true) {
                self.clean_up_abort(p);
                return false;
            }
            self.prepare_dragged_geometries_for_compute(p);
        }
        if !self.compute_incrementally(p) {
            return false;
        }
        if self.partitions[p].compute_complete && self.partitions[p].incremental_status == 3 {
            self.partitions[p].incremental_status = 0;
        }
        true
    }

    /// `DCM2_idimension_system::jiggle_changed()` (0x659c80): the offsets of the changed v nodes (the change mark +144
    /// is not 2). With k = L/√A (the manager globals +88 and +96) and a counter c from 1 that goes back to 1 after
    /// 10, the offset is (c·0.1 + 1.0)·(1.92837465·k): the data offset (+112 of slot 40) of each d node of the
    /// dimension list (+104) and of each r node of the radius list (+160), then the offset (+24) of the equation of
    /// each e node of the e node list (+184). O(n) in the v nodes.
    fn jiggle_changed(&mut self, p: Id<Partition>) {
        let r = &self.globals.resolutions;
        let k = r.linear / d3u::maths::sqrt(r.angular);
        let mut c = 1_i32;
        let mut next = || {
            let offset = (f64::from(c) * 0.1 + 1.0) * (1.928_374_65 * k);
            c += 1;
            if c > 10 {
                c = 1;
            }
            offset
        };
        for d in nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].dimensions) {
            if self.d_nodes[d].changed != 2 {
                self.d_nodes[d].data.offset = next();
            }
        }
        if let Some(list) = self.partitions[p].radii {
            for x in nodes_of(&self.r_nodes, &self.r_lists, list) {
                if self.r_nodes[x].changed != 2 {
                    self.r_nodes[x].data.offset = next();
                }
            }
        }
        if let Some(list) = self.partitions[p].equations {
            for e in nodes_of(&self.e_nodes, &self.e_lists, list) {
                if self.e_nodes[e].changed != 2 {
                    self.e_nodes[e].equation.offset = next();
                }
            }
        }
    }

    /// `DCM2_idimension_system::unjiggle_all()` (0x65a180): the offsets of [`Self::jiggle_changed`] become 0.0 for
    /// each node of the three lists. O(n) in the v nodes.
    fn unjiggle_all(&mut self, p: Id<Partition>) {
        for d in nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].dimensions) {
            self.d_nodes[d].data.offset = 0.0;
        }
        if let Some(list) = self.partitions[p].radii {
            for x in nodes_of(&self.r_nodes, &self.r_lists, list) {
                self.r_nodes[x].data.offset = 0.0;
            }
        }
        if let Some(list) = self.partitions[p].equations {
            for e in nodes_of(&self.e_nodes, &self.e_lists, list) {
                self.e_nodes[e].equation.offset = 0.0;
            }
        }
    }

    /// `DCM2_g_node_list::reset_transforms()` (0x728a00): slot 27 (`reset_transform(false)`) of slot 20
    /// (`geometry_freedom`) of the geometry of each node, then the same for the member list of a set (slot 26), as
    /// the first step of [`Self::reset_during_steps`]. O(n) in the nodes and the members.
    pub(crate) fn reset_list_transforms(&mut self, list: Id<crate::model::list::NodeList<GNode>>) {
        let (state, undone) = (self.globals.apply_state, self.globals.prepare_undone);
        let epsilon = self.globals.resolutions.relative;
        for g in self.g_list_tree(list) {
            if let Some(size) = self.g_nodes[g].equal_size.as_deref_mut() {
                let undo = size.undo_for_dynamic;
                crate::model::scalar_freedom::reset_transform(
                    &mut size.transforms,
                    state,
                    false,
                    undo,
                    undone,
                    epsilon,
                );
            } else if self.is_variable_g(g) {
                let (transforms, undo) = self.variable_g_transforms_mut(g);
                crate::model::scalar_freedom::reset_transform(transforms, state, false, undo, undone, epsilon);
            } else {
                self.reset_transform(g, false);
            }
        }
    }

    /// The end of path B (0x64f940, LABEL_59): `position_soft_references(n, list, false)` and `tidy_up(null, last,
    /// null)`. The result is `false` after a failed step. O(n) in the nodes.
    fn re_evaluate_path_b_end(&mut self, p: Id<Partition>, list: &[Id<GNode>], last: bool) -> bool {
        self.position_soft_references_listed(p, list) && self.tidy_up(p, last)
    }

    /// `DCM2_idimension_system::incremental_re_evaluate_possible()` (0x659c70): the changed status (+2776) is 1.
    #[must_use]
    pub fn incremental_re_evaluate_possible(&self, p: Id<Partition>) -> bool {
        self.partitions[p].changed_status == 1
    }

    /// `DCM2_idimension_system::is_array_same(n, list)` (0x97fef0): the array index (+312) of the i-th listed node is
    /// i, and each node of the resolved, the unresolved, and the unknown list has an array index less than n. O(n) in
    /// the nodes.
    #[must_use]
    pub fn is_array_same(&self, p: Id<Partition>, list: &[Id<GNode>]) -> bool {
        let listed = list
            .iter()
            .enumerate()
            .all(|(i, &g)| usize::try_from(self.g_nodes[g].array_index).is_ok_and(|a| a == i));
        let n = i32::try_from(list.len()).expect("a list of less than 2^31 nodes");
        let q = &self.partitions[p];
        listed
            && [q.resolved, q.unresolved, q.unknown].into_iter().all(|l| {
                nodes_of(&self.g_nodes, &self.g_lists, l)
                    .into_iter()
                    .all(|g| self.g_nodes[g].array_index < n)
            })
    }

    /// `DCM2_idimension_system::position_soft_references(n, list, false)` (0x980980): the call of path B. The result
    /// is `true`. O(n) in the nodes.
    ///
    /// If [`Self::is_array_same`] is false, the soft references (+216) go (slot 21, `DCM2_soft_reference::erase`, of
    /// each from the head), and [`Self::process_soft_references`] runs. Then [`Self::position_soft_references`]. The
    /// full path of `prepare` writes the array index −1 into each node, thus with no listed node the arrays are the
    /// same. But after a move, the moved nodes keep their indices: a solve with no listed node then erases the soft
    /// references of the move (measured with `gdb` in `api_3501_30`).
    pub fn position_soft_references_listed(&mut self, p: Id<Partition>, list: &[Id<GNode>]) -> bool {
        if !self.is_array_same(p, list) {
            self.partitions[p].soft_references.clear();
            self.process_soft_references(p, list);
        }
        self.position_soft_references(p)
    }

    /// `set_fully_incremental` on the node lists (0x64f940, the decompiled lines 156 thru 164): each node of the
    /// unknown, the resolved, and the unresolved list gets the bit 3 of +488 (`DCM2_g_node_list::set_fully_incremental`,
    /// 0x72a310), and each d node of the dimension list gets the bit 9 of +296 (0x72dd90). O(n) in the nodes.
    ///
    /// The r lists (+160, +168) set the bit 0 of r node +248 (0x72ecb0, [`super::nodes::RNode::fully_incremental`]),
    /// and the e lists (+184, +192) the bit 0 of e node +272 (0x72f2c0, [`super::e_node::ENode::fully_incremental`]).
    /// The port keeps the radius list (+160) and the e node list (+184). The d list +112 is empty.
    ///
    /// The g list function walks the member list (slot 26) of a node with one, after the node
    /// ([`Self::g_list_tree`]). Then the p node list of the node (slot 27, g node +184) gets the bit 1 of the flag word
    /// +184 on each p node (`DCM2_p_node_list::set_fully_incremental`, 0x854810, [`super::p_node::INCREMENTAL`]).
    pub fn set_fully_incremental(&mut self, p: Id<Partition>) {
        let q = &self.partitions[p];
        let radii = q.radii;
        for l in [q.unknown, q.resolved, q.unresolved] {
            for g in self.g_list_tree(l) {
                self.g_nodes[g].flags |= G_FULLY_INCREMENTAL;
                for n in self.p_nodes_of_g(g) {
                    self.p_nodes.nodes[n].flags |= super::p_node::INCREMENTAL;
                }
            }
        }
        for d in nodes_of(&self.d_nodes, &self.d_lists, q.dimensions) {
            self.d_nodes[d].flags |= D_FULLY_INCREMENTAL;
        }
        if let Some(radii) = radii {
            for r in nodes_of(&self.r_nodes, &self.r_lists, radii) {
                self.r_nodes[r].fully_incremental = true;
            }
        }
        if let Some(equations) = self.partitions[p].equations {
            for e in nodes_of(&self.e_nodes, &self.e_lists, equations) {
                self.e_nodes[e].fully_incremental = true;
            }
        }
    }

    /// `DCM2_idimension_system::clean_up_abort()` (0x642780): the clean-up after a failed step of a solve. O(n) in
    /// the nodes.
    ///
    /// 1. The level-1 heap and the undesirable heap with their hash tables go. The resolve stage of the port makes
    ///    its own heaps.
    /// 2. `reset(true, true, true, false)` ([`Self::reset_with`]): `clean_up_nodes`, `e_status` 0, the last command 0,
    ///    and the changed status 4. The list at +208 is empty in the slice.
    /// 3. Slot 29 (`set_status(16, false)`) on each node of the unknown list, the dimension list, and the radius list,
    ///    in the slot of the state. The e list (+184) is empty. `DCM2_node::check_all_flags` is a debug check.
    /// 4. `reset_drag_and_move_arrays(true)` and `reset_incremental_things(false)`.
    /// 5. `disable_cacheing` on the three g lists turns the cache of each parametric curve off. Then the
    ///    apply-transforms state 0, and `switch_off_temp_t_nodes` (module `t_nodes`).
    pub fn clean_up_abort(&mut self, p: Id<Partition>) {
        self.reset_with(p, true, true, true, false);
        let k = super::edit::status_slot(self.globals.apply_state.0);
        let q = &self.partitions[p];
        let (unknown, dimensions, radii) = (q.unknown, q.dimensions, q.radii);
        for g in nodes_of(&self.g_nodes, &self.g_lists, unknown) {
            self.set_g_status(g, UNKNOWN);
        }
        for d in nodes_of(&self.d_nodes, &self.d_lists, dimensions) {
            self.d_nodes[d].s_status[k] = UNKNOWN;
        }
        if let Some(radii) = radii {
            for r in nodes_of(&self.r_nodes, &self.r_lists, radii) {
                self.r_nodes[r].s_status[k] = UNKNOWN;
            }
        }
        self.reset_drag_and_move_arrays(p);
        self.reset_incremental_things(p, false);
        self.disable_parametric_cacheing(p);
        self.switch_off_temp_t_nodes();
        self.globals.apply_state = ApplyState(0);
    }

    /// The steps of path A of `re_evaluate_compute` (0x64f940, the decompiled lines 76 thru 175) from
    /// `resolve_geometries` to `tidy_up`. The result is `false` after a failed step. O(n) in the nodes, plus the plan
    /// and the compute.
    fn re_evaluate_path_a(&mut self, p: Id<Partition>, list: &[Id<GNode>], flag: bool) -> bool {
        // TODO(task K.4): the original stops the path at a failed `resolve_geometries` (0x64f940, line 76), and the
        // port ignores the result.
        self.resolve_geometries_listed(p, list);
        if !list.is_empty() && !self.process_soft_references(p, list) {
            return false;
        }
        if !self.process_chirality_changes(p) {
            return false;
        }
        let q = &self.partitions[p];
        for l in [q.resolved, q.unknown, q.unresolved] {
            self.initialise_for_resolve(l, false);
        }
        self.initialise_help_point_transforms(p);
        let branches = ComputeBranches {
            flag,
            step_handlers: true,
            pre_jiggle_state: ApplyState(5),
            last: false,
        };
        self.compute_and_statuses(p, branches)
    }
}

#[cfg(test)]
mod tests {

    use super::*;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;

    fn system() -> (System<TestApp>, [Id<GNode>; 2]) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Point([1.0, 0.0]));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        s.ds_app = AppPtr::from_addr(77);
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("a point");
        s.app.take_log();
        (s, [g1, g2])
    }

    #[test]
    fn verify_state_compares_the_mode_the_count_and_the_set_of_nodes() {
        let (mut s, [g1, g2]) = system();
        let main = s.main;
        // The constructor saves the mode 1 and no node.
        assert_eq!(s.verify_state(main, 1, &[]), STATE_SAME);
        assert_eq!(s.verify_state(main, 4, &[]), STATE_MODE_CHANGED);
        assert_eq!(s.verify_state(main, 1, &[g1]), STATE_NODES_CHANGED);
        s.save_state(main, 1, &[g1, g2]);
        assert_eq!(s.verify_state(main, 1, &[g2, g1]), STATE_SAME);
        assert_eq!(s.verify_state(main, 1, &[g2, g2]), STATE_SAME);
        s.save_state(main, 1, &[g1, g1]);
        assert_eq!(s.verify_state(main, 1, &[g1, g2]), STATE_NODES_CHANGED);
    }

    #[test]
    fn a_changed_mode_resets_the_partition_and_saves_the_state() {
        let (mut s, [g1, _]) = system();
        let main = s.main;
        s.partitions[main].last_command = 1;
        s.partitions[main].changed_status = 0;
        s.verify_re_evaluate_state(main, &[], 1);
        assert_eq!(s.partitions[main].last_command, 1);
        s.verify_re_evaluate_state(main, &[], 2);
        let q = &s.partitions[main];
        assert_eq!(
            (q.last_command, q.changed_status, q.state_check.clone()),
            (0, 4, Some((2, Vec::new())))
        );
        // Changed nodes with option 10190 off save nothing.
        s.verify_re_evaluate_state(main, &[g1], 2);
        assert_eq!(s.partitions[main].state_check, Some((2, Vec::new())));
    }

    #[test]
    fn path_a_runs_to_its_end_on_an_empty_partition() {
        let (mut s, _) = system();
        let main = s.main;
        s.globals.options.set_key(keys::CALL_ABORT, 1, || false);
        s.partitions[main].changed_status = 4;
        // Path A gives the result 0 (no reuse of a plan).
        assert!(!s.re_evaluate_compute(main, &[], true, 1, true));
        // The abort test of `prepare` is the first callback.
        assert_eq!(s.app.take_log().first().map(String::as_str), Some("abort_dcm(77)"));
        let q = &s.partitions[main];
        // `calculate_changed_status` gives 0 before `prepare`.
        assert_eq!(q.changed_status_copy, 0);
        assert_eq!((q.last_command, q.mode, q.compute_statuses), (1, 1, true));
        // The end of the solve writes +2786 = 1 again.
        assert!(q.jiggle_mode);
    }

    #[test]
    fn a_second_solve_uses_the_plan_again_and_marks_the_nodes() {
        let (mut s, [g1, g2]) = system();
        let main = s.main;
        s.partitions[main].changed_status = 4;
        assert!(!s.re_evaluate_compute(main, &[], true, 1, true));
        let resolved = nodes_of(&s.g_nodes, &s.g_lists, s.partitions[main].resolved);
        assert_eq!(resolved.len(), 2);
        let q = &s.partitions[main];
        assert_eq!((q.e_status, q.last_command, q.selector), (1, 1, false));
        // Path B: the same mode and the last command 1. The result is 1, and the selector is the last status 1.
        assert!(s.re_evaluate_compute(main, &[], true, 1, true));
        let q = &s.partitions[main];
        assert_eq!((q.e_status, q.last_command, q.selector), (1, 6, true));
        assert_eq!(nodes_of(&s.g_nodes, &s.g_lists, q.resolved), resolved);
        assert!(q.jiggle_mode && !q.stale);
        for g in [g1, g2] {
            assert_eq!(s.g_nodes[g].flags & G_FULLY_INCREMENTAL, G_FULLY_INCREMENTAL);
        }
        // A different mode resets the partition and takes path A again.
        assert!(!s.re_evaluate_compute(main, &[], true, 2, true));
        assert_eq!(s.partitions[main].last_command, 1);
    }

    #[test]
    fn the_array_test_needs_the_index_of_each_listed_node() {
        let (mut s, [g1, g2]) = system();
        let main = s.main;
        for g in [g1, g2] {
            s.g_nodes[g].array_index = -1;
        }
        assert!(s.is_array_same(main, &[]));
        assert!(!s.is_array_same(main, &[g1]));
        s.g_nodes[g1].array_index = 0;
        assert!(s.is_array_same(main, &[g1]));
        assert!(!s.is_array_same(main, &[]));
        // `position_soft_references` with a different array erases the soft references of the move and writes the
        // index −1 again. With the same array, the soft references stay.
        let sr = crate::system::soft_reference::SoftReference {
            node: g2,
            freedom: crate::system::soft_reference::BodyFreedom::default(),
            rotate: true,
        };
        s.partitions[main].soft_references.push(sr);
        assert!(s.position_soft_references_listed(main, &[]));
        assert_eq!(s.g_nodes[g1].array_index, -1);
        assert!(s.partitions[main].soft_references.is_empty());
        s.partitions[main].soft_references.push(sr);
        assert!(s.position_soft_references_listed(main, &[]));
        assert_eq!(s.partitions[main].soft_references, [sr]);
    }

    #[test]
    fn clean_up_abort_resets_the_partition_and_the_statuses() {
        let (mut s, [g1, g2]) = system();
        let main = s.main;
        assert!(!s.re_evaluate_compute(main, &[], true, 1, true));
        s.globals.apply_state = ApplyState(4);
        s.clean_up_abort(main);
        let q = &s.partitions[main];
        assert_eq!((q.e_status, q.last_command, q.changed_status), (0, 0, 4));
        assert!(s.g_lists[q.resolved].is_empty());
        assert_eq!(nodes_of(&s.g_nodes, &s.g_lists, q.unknown).len(), 2);
        for g in [g1, g2] {
            assert_eq!(s.g_nodes[g].s_status[0], UNKNOWN);
        }
        assert_eq!(s.globals.apply_state, ApplyState(0));
    }

    #[test]
    fn the_release_of_a_fixed_point_gives_the_resolve_order_of_a_new_pair() {
        use dcm_types::enums::{DType, SolvingMode};
        // The solve with the fixed point 1 passifies its bond. The initialise of the d node activates it again,
        // thus the next plan is the plan of two points that were never fixed: point 2 first.
        let run = |release: bool| {
            let mut app = TestApp::default();
            app.shapes.insert(1, Shape::Point([0.0, 0.0]));
            app.shapes.insert(2, Shape::Point([5.0, 0.0]));
            app.dimensions.insert(101, (DType::Distance, 5.0));
            let mut s = System::new(app, 1.0e-8, 1000.0);
            let g1 = s.add_g(AppPtr::from_addr(1)).expect("a point");
            let g2 = s.add_g(AppPtr::from_addr(2)).expect("a point");
            let d = s.add_d(AppPtr::from_addr(101), g1, g2).expect("a distance");
            if release {
                s.fix(g1);
                s.evaluate(SolvingMode::StandardSolve);
                assert!(s.d_nodes[d].bonds.iter().any(|&h| s.bonds[h].passive));
                s.fix(g1);
            }
            s.re_evaluate(true, SolvingMode::StandardSolve);
            let p = s.partition_of(g1);
            nodes_of(&s.g_nodes, &s.g_lists, s.partitions[p].resolved)
        };
        let (fresh, released) = (run(false), run(true));
        assert_eq!(fresh.len(), 2);
        assert_eq!(fresh, released);
    }

    #[test]
    fn an_abort_in_prepare_stops_re_evaluate_compute() {
        let (mut s, _) = system();
        let main = s.main;
        s.globals.options.set_key(keys::CALL_ABORT, 1, || false);
        s.app.abort_answer = true;
        s.partitions[main].jiggle_mode = true;
        assert!(!s.re_evaluate_compute(main, &[], false, 1, false));
        assert_eq!(s.app.take_log(), ["abort_dcm(77)"]);
        let q = &s.partitions[main];
        // No `prepare` step and no write of +2786 occur.
        assert_eq!((q.last_command, q.compute_statuses, q.jiggle_mode), (0, false, true));
    }
}
