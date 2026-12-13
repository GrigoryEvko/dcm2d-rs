//! The drag (task K.5): `DCM_dynamic_evaluateg`, `DCM2_idim_sys_manager::dynamic_evaluate` (0x69dda0) and
//! `dynamic_evaluate_internal` (0x69d330), and the partition entry `DCM2_idimension_system::dynamic_evaluate`
//! (0x4394e0) with `drag` (0x438850) (notes section 72).
//!
//! The manager splits the drags by partition, refreshes the caches with the call 4, and solves each partition. A
//! partition with `e_status` 0 takes the first-call path of `drag`: a new plan with the dragged geometries, a full
//! compute, and an incremental compute. In a move, COMSOL calls `reset(0)` only before the first drag (notes section
//! 6.7). Thus the next drags of the move find `e_status` 1, and `drag` uses the plan of the last drag again.
//!
//! The port has the manager frame, the checkers, the partition entry, and the two paths of `drag` for points and
//! lines with the drag type 0, for points and circles with the drag type 1, and for circles with the drag type 2 (the
//! radius drag). From the third call with one configuration, only the partitions of the dragged nodes solve. The plan
//! steps are in `drag_plan`, the compute steps in `drag_compute`, the release of a dragged circle in `drag_circle`, and
//! the radius drag in `drag_radius`. The undo to the previous state after a failed drag leaves `e_status` 3, thus the
//! next drag of the move uses the plan again. The drag after the undo to the initial state with no reset (`e_status`
//! 2) and the other drag types stop with the name of task K.5.

use dcm_frustum::app::Application;
use dcm_types::enums::{DraggingResult, EvaluationType, SolvingMode, UndoMode};

use super::nodes::GNode;
use super::refresh::ManagerCall;
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::view::ApplyState;

/// The mask of `update_cache` in `dynamic_evaluate_internal`: all four parts of the refresh.
const FULL_MASK: u32 = 15;

impl ManagerCall {
    /// `dynamic_evaluate_internal`
    pub const DYNAMIC_EVALUATE: Self = Self(4);
}

/// One dragged geometry of `DCM_dynamic_evaluateg`: the element of the four input arrays.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Drag {
    /// The g node
    pub node: Id<GNode>,
    /// The 3×3 transform in row order
    pub matrix: [[f64; 3]; 3],
    /// The value of the drag, for example the radius of a radius drag
    pub value: f64,
    /// The `DCM_dragging_transformation` value
    pub transformation: i32,
}

/// `DCM2_dynamic_evaluate_checker` (48 bytes, constructor 0x6a2480): the configuration of the last drag.
#[derive(Clone, PartialEq, Eq, Debug)]
pub struct DynamicEvaluateChecker {
    /// The count of the calls with the same configuration (+8). The constructor writes 0.
    pub count: i32,
    /// The dragged g nodes (+12 the count, +16 the array)
    pub nodes: Vec<Id<GNode>>,
    /// The creation number of each node (+40): slot 22 of the g node (0x5e5290)
    pub creation_numbers: Vec<i32>,
    /// The `DCM_dragging_transformation` of each node (+24)
    pub transformations: Vec<i32>,
    /// The `DCM_dragging_option` (+32)
    pub option: i32,
    /// The solving mode (+36)
    pub mode: i32,
}

/// `DCM2_drag_state_check` (partition +2600, `save_state` 0x9cd700): the configuration of the last drag of a
/// partition. The constructor (0x9cd680) saves no node.
#[derive(Clone, PartialEq, Eq, Debug, Default)]
pub struct DragStateCheck {
    /// The dragged g nodes (+8 the count, +16 the array)
    pub nodes: Vec<Id<GNode>>,
    /// The creation number of each node (+24)
    pub creation_numbers: Vec<i32>,
    /// The `DCM_dragging_transformation` of each node (+32)
    pub transformations: Vec<i32>,
    /// The `DCM_dragging_option` (+40)
    pub option: i32,
    /// The solving mode (+44)
    pub mode: i32,
    /// The byte +48: the argument a8 of `drag`, which `dynamic_evaluate` gives as `false`
    pub byte_48: bool,
    /// The byte +49: the undo mode of the drag (`e_status` is not 2)
    pub undo_previous: bool,
    /// The dword +4: the command 5 if [`Self::undo_previous`], else 3
    pub command: i32,
}

impl<F: Application> System<F> {
    /// `DCM_dynamic_evaluateg(ds, n, nodes, matrices, values, transformations, &result, option, mode)`:
    /// `dimension_system::dynamic_evaluate` (0x3a7540) calls `DCM2_idim_sys_manager::dynamic_evaluate` (0x69dda0)
    /// with no PGM.
    ///
    /// The manager clears the solve signatures, sets the solve iteration (+2224) to 1, and calls
    /// [`Self::dynamic_evaluate_internal`]. With option 1038100 on, option 10440 is 0 during the call. The port has no
    /// change of the options for option 1038100, as `re_evaluate`. The timer and the signatures give no callback.
    ///
    /// The result is the evaluation type (0 if no partition used its plan again) and the dragging result of the
    /// output argument.
    ///
    /// With an active PGM (slot 5 of the profile manager), slot 13 of the profile manager
    /// ([`crate::pgm::ProfileManager::dynamic_evaluate`]) gets the drag, and its two results are the results.
    pub fn dynamic_evaluate(
        &mut self,
        drags: &[Drag],
        option: i32,
        mode: SolvingMode,
    ) -> (EvaluationType, DraggingResult) {
        self.assert_no_frustum_reads();
        // `dimension_system::dynamic_evaluate` (0x3a7540): with a profile manager whose slot 5 answers `true`, slot 13
        // of the profile manager gets the drag in place of the manager.
        if let Some(manager) = self.pgm.shared_manager()
            && manager.is_active()
        {
            let (evaluation, result) = manager.dynamic_evaluate(self, drags, option, mode as i32);
            let evaluation = EvaluationType::try_from(dcm_types::ffi::DCM_evaluation_type(evaluation))
                .unwrap_or(EvaluationType::EvalAborted);
            let result =
                DraggingResult::try_from(dcm_types::ffi::DCM_dragging_result(result)).unwrap_or(DraggingResult::Failed);
            return (evaluation, result);
        }
        self.set_manager_entry_name("DCM2 DYNAMIC_EVALUATE");
        self.solve_iteration = 1;
        let result = self.dynamic_evaluate_internal(drags, option, mode as i32);
        // `output_signatures_and_checksums_drag` (0x698a90): the fill of the transformation achieved signature.
        self.fill_achieved_signature(drags);
        self.send_frustum_reads();
        result
    }

    /// `DCM_dynamic_evaluate_partitionsg(ds, n1, partitions, n2, nodes, …)` (0x39ada0):
    /// `dimension_system::dynamic_evaluate_partitions` (0x3a7bf0) calls
    /// `DCM2_idim_sys_manager::dynamic_evaluate_partitions` (0x69dca0), which clears the solve signatures, sets the
    /// solve iteration to 1, and calls `dynamic_evaluate_internal(n1, partitions, …, true)` (0x69d330).
    ///
    /// A partition list with at least one node gives the stack of [`Self::active_partitions`] with all of them, also
    /// for the third call with one configuration (decompiled line 208). An empty list gives the steps of
    /// [`Self::dynamic_evaluate`]. `output_signatures_and_checksums_drag` (0x698a90) fills the transformation achieved
    /// signature ([`Self::fill_achieved_signature`]). Its print of the signatures needs the manager globals byte +255,
    /// which the port does not set. The list changes only the stack, thus a system with
    /// variables and equations takes the steps of [`Self::dynamic_evaluate`] for each partition of the stack.
    pub fn dynamic_evaluate_partitions(
        &mut self,
        partitions: &[Id<GNode>],
        drags: &[Drag],
        option: i32,
        mode: SolvingMode,
    ) -> (EvaluationType, DraggingResult) {
        self.assert_no_frustum_reads();
        self.set_manager_entry_name("DCM2 DYNAMIC_EVALUATE_PARTITIONS");
        self.solve_iteration = 1;
        let result = self.dynamic_evaluate_listed(Some(partitions), drags, option, mode as i32);
        // `output_signatures_and_checksums_drag` (0x698a90): the fill of the transformation achieved signature.
        self.fill_achieved_signature(drags);
        self.send_frustum_reads();
        result
    }

    /// `dynamic_evaluate_internal(0, null, n, nodes, matrices, values, transformations, &result, option, mode, false)`
    /// (0x69d330). O(n) in the partitions and the drags, plus the solves.
    ///
    /// 1. `reset_checkers_excluding(1)`: the re-evaluate checker goes. The dragging result becomes
    ///    `DCM_DRAG_FAILED`, and the last result (+1124) 3 (`DCM_EVAL_ABORTED`).
    /// 2. The abort test with a reset, `partition()`, and the abort test without a reset. An abort gives the last
    ///    result.
    /// 3. If the qword at manager +2240 ([`System::manager_changed`], the changes of `DCM_changed_d`) is not 0, the
    ///    manager calculates the changed status of each partition and writes the worst one into the dword +2240.
    /// 4. The checker: [`DynamicEvaluateChecker`] with the same configuration counts the call again. A different
    ///    configuration makes a new checker. If the counter object at manager +2200 is not null, its count
    ///    increases, and the count goes to `reset_changed_status` at the end.
    /// 5. `DCM2_partition_dragged` divides the drags by partition ([`Self::partition_drags`]: a part child of a
    ///    dragged node gets a copy of the drag in its own partition). The stack is all partitions (the walk is the
    ///    opposite of the list order) for the first two calls with one configuration. From the third call, the stack
    ///    is [`Self::dragged_partitions`] (decompiled lines 142 thru 195), then, with the manager qword +2240, the
    ///    changed partitions of `partition_changed` (0x6a9730).
    /// 6. For each partition of the stack: if `next_dynamic_evaluate_is_full`, the last command becomes 0.
    /// 7. The refresh with the call 4 and the mask 15. The slot `configured` of the manager is the base function.
    /// 8. For each partition: [`Self::dynamic_evaluate_partition`], then the abort test without a reset. An abort
    ///    gives the last result 3 with no output. The journal markers 6 and 7 need an open `XMIT` journal.
    /// 9. The output of the stack. The dragging result is `DCM_DRAG_FAILED` if a partition gives it, else
    ///    `DCM_DRAG_SUCCEEDED`. The last result is 0 if no partition gives a result that is not 0, 2 if all do, and 1
    ///    if some do. Then, if the manager qword +2240 is not 0, [`Self::reset_manager_changed_status`] with
    ///    `count != 1` (the count of step 4, 0 with no counter object).
    ///
    /// # Panics
    ///
    /// Where [`Self::dynamic_evaluate_partition`] panics.
    pub fn dynamic_evaluate_internal(
        &mut self,
        drags: &[Drag],
        option: i32,
        mode: i32,
    ) -> (EvaluationType, DraggingResult) {
        self.dynamic_evaluate_listed(None, drags, option, mode)
    }

    /// `dynamic_evaluate_internal(n1, partitions, …, a11)` (0x69d330), with `partitions` `Some` for `a11`. Refer to
    /// [`Self::dynamic_evaluate_internal`]. O(n) in the partitions and the drags, plus the solves.
    fn dynamic_evaluate_listed(
        &mut self,
        partitions: Option<&[Id<GNode>]>,
        drags: &[Drag],
        option: i32,
        mode: i32,
    ) -> (EvaluationType, DraggingResult) {
        self.open_master_statuses();
        let result = self.dynamic_evaluate_window(partitions, drags, option, mode);
        self.close_master_statuses();
        result
    }

    /// The steps of [`Self::dynamic_evaluate_listed`] between the unlock of the master solve statuses and their lock.
    /// The stack gets `DCM2_unlock_ids_stack_solve_statuses` (0x63cfd0, 0x63d040) from before the last commands of
    /// its partitions to the output, also after an abort.
    fn dynamic_evaluate_window(
        &mut self,
        partitions: Option<&[Id<GNode>]>,
        drags: &[Drag],
        option: i32,
        mode: i32,
    ) -> (EvaluationType, DraggingResult) {
        self.re_evaluate_checker = None;
        self.last_result = EvaluationType::EvalAborted;
        if self.user_abort(true) {
            return (self.last_result, DraggingResult::Failed);
        }
        self.partition();
        if self.user_abort(false) {
            return (self.last_result, DraggingResult::Failed);
        }
        let changed = self.manager_changed != [0, 0];
        if changed {
            self.manager_changed[0] = self.worst_partition_changed_status();
        }
        let configuration = self.drag_configuration(drags, option, mode);
        let checker = match self.dynamic_checker.take() {
            Some(c) if c.verify_state(&configuration) => c,
            _ => configuration,
        };
        let count = checker.count + 1;
        self.dynamic_checker = Some(DynamicEvaluateChecker { count, ..checker });
        let changes = self.changed_counter.as_mut().map_or(0, |c| {
            *c += 1;
            *c
        });
        // The constructor of `DCM2_partition_dragged` (0x6ab000) calls `DCM2_partition::partition` (0x6a9920) only
        // for at least one drag, and that function calls `partition_changed` with the manager qword +2240.
        let changed_partitions = if changed && !drags.is_empty() {
            self.partition_changed(drags)
        } else {
            Vec::new()
        };
        let stack = match partitions {
            Some(listed) if !listed.is_empty() => self.active_partitions(listed, true, UndoMode::Initial),
            _ if count <= 2 => self.stack_partitions(),
            _ => {
                let mut stack = self.dragged_partitions(drags);
                stack.extend(changed_partitions);
                stack
            }
        };
        let split: Vec<Vec<Drag>> = stack.iter().map(|&p| self.partition_drags(p, drags)).collect();
        self.unlock_partition_statuses(&stack);
        let result = self.dynamic_evaluate_stack(&stack, &split, option, mode, changes);
        self.lock_partition_statuses(&stack);
        result
    }

    /// The worst changed status of the partitions in the list order (0x69d330, after the second abort test):
    /// [`Self::calculate_changed_status`] of each partition. The status 4 of one partition gives 4. Else the first
    /// status that is not 0 is the result, and a different status that is not 0 makes it 3. O(n) in the nodes.
    fn worst_partition_changed_status(&mut self) -> i32 {
        let mut worst = 0;
        for p in self.partition_list.clone() {
            let status = self.calculate_changed_status(p);
            worst = fold_changed_status(worst, status);
        }
        worst
    }

    /// `DCM2_partition::partition_changed(list)` (0x6a9730) after the dragged partitions of
    /// `DCM2_partition::partition` (0x6a9920): the partitions in the list order that have no flag and that have a
    /// changed status (+2776) that is not 0 or the byte +2784. Each of them gets the byte +2784 = (changed status is
    /// not 0). The flagged partitions are the partitions of the dragged nodes and of their part children. O(n·k) in
    /// the partitions and the drags.
    fn partition_changed(&mut self, drags: &[Drag]) -> Vec<Id<Partition>> {
        let mut flagged = Vec::new();
        for drag in drags {
            flagged.push(self.partition_of(drag.node));
            for &child in &self.g_nodes[drag.node].part_children {
                flagged.push(self.partition_of(child));
            }
        }
        let mut changed = Vec::new();
        for p in self.partition_list.clone() {
            let q = &mut self.partitions[p];
            if flagged.contains(&p) || (q.changed_status == 0 && !q.changed_in_drag) {
                continue;
            }
            q.changed_in_drag = q.changed_status != 0;
            changed.push(p);
        }
        changed
    }

    /// `DCM2_idim_sys_manager::reset_changed_status(a1)` (0x698960): [`Self::reset_changed_status`] with `(a1, true)`
    /// of each partition in the list order, then the manager words: +2240 gets the worst changed status of the
    /// partitions (the fold of the drag), and +2244 gets the last value of +2240. If
    /// the two words are 0, the counter object (+2200) goes. O(n) in the nodes.
    pub fn reset_manager_changed_status(&mut self, a1: bool) {
        let mut worst = 0;
        for p in self.partition_list.clone() {
            self.reset_changed_status(p, a1, true);
            worst = fold_changed_status(worst, self.partitions[p].changed_status);
        }
        self.manager_changed = [worst, self.manager_changed[0]];
        if self.manager_changed == [0, 0] {
            self.changed_counter = None;
        }
    }

    /// The steps of [`Self::dynamic_evaluate_listed`] on the stack: the last commands, the refresh, the solves, the
    /// output, and the reset of the changed status of the manager. `split` holds the drags of each partition of the
    /// stack, and `changes` is the count of the counter object (+2200) after this drag, or 0 with no counter.
    fn dynamic_evaluate_stack(
        &mut self,
        stack: &[Id<Partition>],
        split: &[Vec<Drag>],
        option: i32,
        mode: i32,
        changes: i32,
    ) -> (EvaluationType, DraggingResult) {
        for (&p, drags) in stack.iter().zip(split) {
            if self.next_dynamic_evaluate_is_full(p, drags, option, mode) {
                self.partitions[p].last_command = 0;
            }
        }
        self.update_cache(stack, ManagerCall::DYNAMIC_EVALUATE, FULL_MASK);
        // The transmit sections `start_dyn_eval` and `end_dyn_eval` of the journal: the test of `re_evaluate` with no
        // mode change (0x69d330).
        let sections = self.re_evaluate_xmits(false);
        if sections {
            self.xmit_into_journal(crate::journal_xmit::XmitSection::StartDynEval);
        }
        let (mut reused, mut counted, mut failed) = (0, 0, false);
        for (&p, drags) in stack.iter().zip(split) {
            self.use_g2(p);
            let solved = self.dynamic_evaluate_partition(p, drags, option, mode);
            if self.user_abort(false) {
                return (self.last_result, DraggingResult::Failed);
            }
            let (incremental, result) = solved.expect("the partition solve gives a result when there is no abort");
            // With the manager byte +32 (`partitioned`), the main partition does not count (0x69d8db thru 0x69d8f2).
            if !self.partitioned || p != self.main {
                counted += 1;
                if incremental {
                    reused += 1;
                }
            }
            failed |= result == DraggingResult::Failed;
        }
        if sections {
            self.xmit_into_journal(crate::journal_xmit::XmitSection::EndDynEval);
        }
        self.output_data(stack);
        let outcome = if failed {
            DraggingResult::Failed
        } else {
            DraggingResult::Succeeded
        };
        self.last_result = match reused {
            0 => EvaluationType::FullEval,
            r if counted <= r => EvaluationType::FullyIncrementalEval,
            _ => EvaluationType::PartiallyIncrementalEval,
        };
        // After `output_data`, the original reads the manager qword +2240 again.
        if self.manager_changed != [0, 0] {
            self.reset_manager_changed_status(changes != 1);
        }
        (self.last_result, outcome)
    }

    /// The stack of the third call and each later call with one configuration: the partitions of
    /// `DCM2_partition_dragged` (0x6ab000) in the read order of the solve. O(n·k) in the drags and the partitions.
    ///
    /// `DCM2_partition::partition(a8)` (0x6a9920) walks the dragged nodes in their order. The partition (slot 224) of
    /// each node and of each of its part children gets a flag and goes onto the stack of the object when it has no
    /// flag. `dynamic_evaluate_internal` (0x69d330) then pushes the entries from the top of that stack onto its own
    /// stack, and the solve reads that stack from the top. Thus the order is the order of the first dragged node of
    /// each partition, and a partition with no dragged node (for example the empty main partition) is not in the
    /// stack. With the manager qword +2240, the changed partitions of `partition_changed` come after these.
    ///
    /// The part children of each dragged node (`DCM2_g_node::part_child(k)` from the index 0) flag their partitions
    /// after the partition of the node.
    #[must_use]
    pub fn dragged_partitions(&self, drags: &[Drag]) -> Vec<Id<Partition>> {
        let mut stack = Vec::new();
        for drag in drags {
            let children = self.g_nodes[drag.node].part_children.iter().copied();
            for g in std::iter::once(drag.node).chain(children) {
                let p = self.partition_of(g);
                if !stack.contains(&p) {
                    stack.push(p);
                }
            }
        }
        stack
    }

    /// The per-partition array of the drags of the partition `p` that `DCM2_partition::partition` (0x6a9920) makes
    /// with slot 0 (`DCM2_partition_dragged::copy`, 0x6a2c60). O(n·k) in the drags and their part children.
    ///
    /// The walk takes the dragged nodes in their order. A node in `p` gets its drag, and then each part child of the
    /// node (`part_child(k)` from the index 0) in `p` gets a copy of the drag of its parent: the same transform, value,
    /// and dragging transformation. Measured with `gdb` in the `matrix` seed 3898 (the drag of
    /// `DCM_dynamic_evaluateg` at the step 1309, task C.1px): the dragged line is in one partition and its part child,
    /// a plain `DCM2_geometry`, in another. Each of the two partitions calls `set_depths` with its one node, and the
    /// `set_depth` walk from the part child reads the application.
    #[must_use]
    pub fn partition_drags(&self, p: Id<Partition>, drags: &[Drag]) -> Vec<Drag> {
        let mut out = Vec::new();
        for drag in drags {
            if self.partition_of(drag.node) == p {
                out.push(*drag);
            }
            for &child in &self.g_nodes[drag.node].part_children {
                if self.partition_of(child) == p {
                    out.push(Drag { node: child, ..*drag });
                }
            }
        }
        out
    }

    /// The configuration of a drag as a new [`DynamicEvaluateChecker`] with the count 0 (0x6a2480). O(n) in the drags.
    fn drag_configuration(&self, drags: &[Drag], option: i32, mode: i32) -> DynamicEvaluateChecker {
        DynamicEvaluateChecker {
            count: 0,
            nodes: drags.iter().map(|drag| drag.node).collect(),
            creation_numbers: drags
                .iter()
                .map(|drag| self.geometry(drag.node).creation_number)
                .collect(),
            transformations: drags.iter().map(|drag| drag.transformation).collect(),
            option,
            mode,
        }
    }

    /// `DCM2_idimension_system::next_dynamic_evaluate_is_full(n, nodes, transformations, option, mode)` (0x435c20):
    /// `true` if `e_status` is 0, else the negation of [`Self::verify_drag_state`] with the byte 0 and the undo mode
    /// (`e_status` is not 2). O(n) in the drags.
    #[must_use]
    pub fn next_dynamic_evaluate_is_full(&self, p: Id<Partition>, drags: &[Drag], option: i32, mode: i32) -> bool {
        let e_status = self.partitions[p].e_status;
        e_status == 0 || !self.verify_drag_state(p, drags, option, mode, false, e_status != 2)
    }

    /// `DCM2_drag_state_check::verify_state(command, e_status, n, nodes, transformations, option, mode, a8, a9)`
    /// (0x9cd870) with the last command and `e_status` of the partition. O(n) in the drags.
    ///
    /// `true` only if the mode, the option, and the byte +48 are the saved values, the last command is 3 or 5,
    /// `e_status` is 1, 2, or 3, the count is the saved count, and each node, transformation, and creation number is
    /// the saved one. The argument a9 is not read.
    #[must_use]
    pub fn verify_drag_state(
        &self,
        p: Id<Partition>,
        drags: &[Drag],
        option: i32,
        mode: i32,
        byte_48: bool,
        undo_previous: bool,
    ) -> bool {
        let _ = undo_previous;
        let q = &self.partitions[p];
        let saved = &q.drag_state;
        saved.mode == mode
            && saved.option == option
            && saved.byte_48 == byte_48
            && ((q.last_command - 3) & !2) == 0
            && (1..=3).contains(&q.e_status)
            && saved.nodes.len() == drags.len()
            && drags.iter().enumerate().all(|(i, drag)| {
                saved.nodes[i] == drag.node
                    && saved.transformations[i] == drag.transformation
                    && saved.creation_numbers[i] == self.geometry(drag.node).creation_number
            })
    }

    /// `DCM2_drag_state_check::save_state(n, nodes, transformations, option, mode, a6, a7)` (0x9cd700): the option, the
    /// mode, the two bytes, the command 5 if `a7` else 3, and a copy of the arrays. O(n) in the drags.
    pub fn save_drag_state(
        &mut self,
        p: Id<Partition>,
        drags: &[Drag],
        option: i32,
        mode: i32,
        byte_48: bool,
        undo_previous: bool,
    ) {
        let creation_numbers = drags
            .iter()
            .map(|drag| self.geometry(drag.node).creation_number)
            .collect();
        self.partitions[p].drag_state = DragStateCheck {
            nodes: drags.iter().map(|drag| drag.node).collect(),
            creation_numbers,
            transformations: drags.iter().map(|drag| drag.transformation).collect(),
            option,
            mode,
            byte_48,
            undo_previous,
            command: if undo_previous { 5 } else { 3 },
        };
    }

    /// `DCM2_idimension_system::dynamic_evaluate(n, nodes, matrices, values, transformations, &result, option, mode)`
    /// (0x4394e0): the drag of one partition. The result is `None` after a user abort, else the result of
    /// [`Self::drag`]. O(n) in the drags, plus the solve.
    ///
    /// The abort test without a reset comes first. Then the drag state check of the partition: if it does not agree,
    /// the partition saves the new state, and a last command that is not 0 becomes 0. Then `set_solving_mode` and
    /// `drag(…, false, e_status != 2, true)`.
    pub fn dynamic_evaluate_partition(
        &mut self,
        p: Id<Partition>,
        drags: &[Drag],
        option: i32,
        mode: i32,
    ) -> Option<(bool, DraggingResult)> {
        let undo_previous = self.partitions[p].e_status != 2;
        if self.user_abort(false) {
            return None;
        }
        if !self.verify_drag_state(p, drags, option, mode, false, undo_previous) {
            self.save_drag_state(p, drags, option, mode, false, undo_previous);
            self.partitions[p].last_command = 0;
        }
        self.set_solving_mode(p, mode);
        Some(self.drag(p, drags, option, false, undo_previous, true))
    }

    /// `DCM2_idimension_system::drag(n, nodes, matrices, values, transformations, option, &result, a8,
    /// undo_previous, a10)` (0x438850, notes section 72). The result is `true` if the partition used its plan again,
    /// and the dragging result. O(n²) in the nodes, as the plan, plus the computes.
    ///
    /// `dynamic_evaluate` gives `(false, e_status != 2, true)`, and `old_transform_and_evaluate` (0x438fa0) gives
    /// `(a8, false, false)`. The argument a10 acts only with the manager qword +2240 (step 6).
    ///
    /// 1. The byte +2436 (compute the statuses) becomes 0, and the byte +2592 becomes the argument a8. Then
    ///    the validation: slot 270 (`equal_dist`) of a g node of the slice is the base function, which the original
    ///    does not call. A pattern reference node (the types 16 and 17) or a relative transform node (the type 26)
    ///    sends a debug message and gives `DCM_DRAG_FAILED`. The slice has none of these types. The result starts
    ///    as `DCM_DRAG_FAILED`, and `enable_parametric_cacheing` acts only on a spline.
    /// 2. [`Self::prepare_drag`] with the command 5 (`undo_previous`) or 3. An abort gives `false`.
    /// 3. With `e_status` 0: [`Self::resolve_geometries_with`] with the dragged nodes and the jiggle. The code does not
    ///    read its result. Then the abort test: an abort gives `reset_drag` on each drag and [`Self::clean_up_abort`].
    ///    With `e_status` (the drag after a drag with no reset): `update_solve_sigs` (0x63c8e0) and the plan of the
    ///    last drag, with no step 4.
    /// 4. `initialise_for_resolve(false)` on the resolved, the unknown, and the unresolved list, the help point
    ///    transforms, and `initialise_step_handlers(false)`.
    /// 5. The full compute, if the incremental status (+2816) is 0: the apply-transforms state 2 (`mov esi, 2` at
    ///    0x438c92), [`Self::reset_for_compute_for_drag`], `jiggle_dragged_geometries(true, false)` between the
    ///    activation and the passivation of the transient bonds, `set_incrementals(false)`, `compute_resolved(false,
    ///    true, false)`, `check_constraints_satisfied(1)`, and the incremental status: 1 with `set_incrementals(true)`
    ///    for the status 4, 1 if the compute is complete (+2813), else 3 with `set_incrementals(true)`. Then the
    ///    abort test.
    /// 6. With `undo_previous` and the incremental status 0: `set_incrementals(true)`. With a10, the status 2, and the
    ///    manager +2240: the same. Then [`Self::update_ambiguous_roots_of_partition`].
    /// 7. The incremental compute: the apply-transforms state 4 with `undo_previous`, else 1 (refer to
    ///    `drag_incremental_compute`),
    ///    [`Self::reset_for_compute_for_drag`], [`Self::prepare_dragged_geometries_for_compute`], the dynamic root
    ///    update of the d lists, `apply_to_gd(update_bounds)` (an empty function), and
    ///    [`Self::compute_incrementally`] (its failure gives `false` with `DCM_DRAG_FAILED`). Then
    ///    `check_constraints_satisfied(1)`, the incremental status 0 for a complete compute with the status 3,
    ///    [`Self::dragged_geometry_result`], and [`Self::tidy_up_with_output`]. Its first output forces
    ///    `DCM_DRAG_FAILED`.
    ///    The last abort test has no effect on the result.
    ///
    /// The first call of a partition returns the result of its abort test, thus `false`, with no
    /// `set_fully_incremental`. A partition that uses its plan again returns the result of `prepare_drag` (`true`),
    /// after `set_fully_incremental`. Each failed step gives `false` and `DCM_DRAG_FAILED`.
    ///
    /// # Panics
    ///
    /// For a refused geometry type, and where [`Self::prepare_drag`] panics.
    pub fn drag(
        &mut self,
        p: Id<Partition>,
        drags: &[Drag],
        option: i32,
        a8: bool,
        undo_previous: bool,
        a10: bool,
    ) -> (bool, DraggingResult) {
        const FAILED: (bool, DraggingResult) = (false, DraggingResult::Failed);
        self.partitions[p].compute_statuses = false;
        self.partitions[p].drag_a8 = a8;
        for drag in drags {
            let kind = self.geometry(drag.node).kind.0;
            assert!(
                !matches!(kind, 16 | 17 | 26),
                "the refused drag of the geometry type {kind} (0x438850) is not in the port"
            );
        }
        let q = &self.partitions[p];
        for l in [q.unknown, q.resolved, q.unresolved] {
            self.enable_cacheing(l);
        }
        let command = if undo_previous { 5 } else { 3 };
        let Some(last) = self.prepare_drag(p, drags, command) else {
            return FAILED;
        };
        // The decompiled lines 170 thru 175: a partition with `e_status` (the drag after a drag with no reset) uses
        // its plan again. `update_solve_sigs` (0x63c8e0) gives slot 81 to each node of the resolved list, which only
        // counts the solve statuses.
        let reused = self.partitions[p].e_status != 0;
        if reused {
            self.update_solve_sigs(p);
        } else {
            let nodes = self.partitions[p].drag_arrays.nodes.clone();
            self.resolve_geometries_with(p, &nodes, true);
            if self.user_abort(false) {
                let arrays = self.partitions[p].drag_arrays.clone();
                for (&g, &kind) in arrays.nodes.iter().zip(&arrays.types) {
                    self.reset_drag(g, kind);
                }
                self.clean_up_abort(p);
                return FAILED;
            }
            let q = &self.partitions[p];
            for l in [q.resolved, q.unknown, q.unresolved] {
                self.initialise_for_resolve(l, false);
            }
            self.initialise_help_point_transforms(p);
            self.initialise_step_handlers(p, false);
        }
        if self.partitions[p].incremental_status == super::drag_compute::incremental::NONE && !self.drag_full_compute(p)
        {
            self.clean_up_abort(p);
            return FAILED;
        }
        // The full compute leaves the status 1 or 3. Thus `set_incrementals(true)` for the status 0 (line 251) does
        // not run. A change mark gives the status 2 (`note_partition_change`) with no full compute.
        if a10 && self.partitions[p].incremental_status == 2 && self.manager_changed != [0, 0] {
            self.set_incrementals(p, true);
        }
        self.update_ambiguous_roots_of_partition(p);
        self.drag_incremental_compute(p, option, last, undo_previous, reused)
    }

    /// The full compute of `drag` (0x438850, the decompiled lines 212 thru 241): step 5 of [`Self::drag`]. The result
    /// is `false` after a failed step or an abort. O(n), plus the compute.
    fn drag_full_compute(&mut self, p: Id<Partition>) -> bool {
        use super::drag_compute::incremental;
        self.globals.apply_state = ApplyState(2);
        if !self.reset_for_compute_for_drag(p, false) {
            return false;
        }
        let resolved = self.partitions[p].resolved;
        self.activate_transient_bonds_of_list(resolved);
        self.jiggle_dragged_geometries(p, true, false);
        self.passify_transient_bonds_of_list(resolved);
        self.set_incrementals(p, false);
        if !self.compute_resolved(p, false, true, false) {
            return false;
        }
        self.check_constraints_satisfied(p, 1, false, false);
        if self.partitions[p].incremental_status == 4 {
            self.set_incrementals(p, true);
            self.set_incremental_status(p, incremental::COMPLETE);
        } else if self.partitions[p].compute_complete {
            self.set_incremental_status(p, incremental::COMPLETE);
        } else {
            self.set_incrementals(p, true);
            self.set_incremental_status(p, incremental::NOT_COMPLETE);
        }
        !self.user_abort(false)
    }

    /// The incremental compute of `drag` (0x438850, the decompiled lines 253 thru 290): step 7 of [`Self::drag`].
    /// O(n), plus the compute.
    ///
    /// The decompiled text gives one call of `set_apply_transforms` with a lost state. The disassembly has four
    /// entries to it (0x438a3a): the state 1 after the path with no `undo_previous` (0x438a35), the state 4 after the
    /// two paths with `undo_previous` (0x438da3 and 0x438dcc), and `undo_previous ? 4 : 1` after the path of the
    /// status 2 (`cmp r12b, 1`, `sbb`, `and`, `add` at 0x438e3a thru 0x438e43). Thus a COMSOL drag computes in the
    /// state 4, which reads slot 0 ∘ slot 1.
    fn drag_incremental_compute(
        &mut self,
        p: Id<Partition>,
        option: i32,
        last: bool,
        undo_previous: bool,
        reused: bool,
    ) -> (bool, DraggingResult) {
        use super::drag_compute::incremental;
        self.globals.apply_state = ApplyState(if undo_previous { 4 } else { 1 });
        if !self.reset_for_compute_for_drag(p, false) {
            self.clean_up_abort(p);
            return (false, DraggingResult::Failed);
        }
        self.prepare_dragged_geometries_for_compute(p);
        self.dynamic_root_update_lists(p);
        if !self.compute_incrementally(p) {
            return (false, DraggingResult::Failed);
        }
        self.check_constraints_satisfied(p, 1, false, false);
        if self.partitions[p].compute_complete && self.partitions[p].incremental_status == incremental::NOT_COMPLETE {
            self.set_incremental_status(p, incremental::NONE);
        }
        let mut result = self.dragged_geometry_result(p, option);
        if self.tidy_up_with_output(p, last) {
            result = DraggingResult::Failed;
        }
        self.user_abort(false);
        // The decompiled lines 279 thru 282: a partition that used its plan again (the result of `prepare_drag` is
        // still in v29) gets `set_fully_incremental`.
        if reused {
            self.set_fully_incremental(p);
        }
        (reused, result)
    }
}

/// One step of the fold of the partition changed statuses in `dynamic_evaluate_internal` (0x69d330) and in
/// `DCM2_idim_sys_manager::reset_changed_status` (0x698960): 4 stays 4, the status 4 gives 4, the worst status 0 takes
/// the status, and a different status that is not 0 gives 3. O(1).
const fn fold_changed_status(worst: i32, status: i32) -> i32 {
    if worst == 4 || status == 4 {
        4
    } else if worst == 0 {
        status
    } else if status != 0 && status != worst {
        3
    } else {
        worst
    }
}

impl DynamicEvaluateChecker {
    /// `verify_state(n, nodes, transformations, option, mode)` (0x6a2670): `true` if the count of the nodes, the
    /// option, the mode, and each node, creation number, and transformation agree with `other`. O(n) in the drags.
    #[must_use]
    pub fn verify_state(&self, other: &Self) -> bool {
        self.nodes.len() == other.nodes.len()
            && self.option == other.option
            && self.mode == other.mode
            && self.nodes == other.nodes
            && self.creation_numbers == other.creation_numbers
            && self.transformations == other.transformations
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
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("a point");
        (s, [g1, g2])
    }

    fn translation(node: Id<GNode>) -> Drag {
        Drag {
            node,
            matrix: [[1.0, 0.0, 1.0], [0.0, 1.0, 0.5], [0.0, 0.0, 1.0]],
            value: 0.0,
            transformation: 0,
        }
    }

    #[test]
    fn the_checker_compares_the_nodes_the_types_and_the_option() {
        let (s, [g1, g2]) = system();
        let a = s.drag_configuration(&[translation(g1)], 0, 1);
        assert!(a.verify_state(&s.drag_configuration(&[translation(g1)], 0, 1)));
        assert!(!a.verify_state(&s.drag_configuration(&[translation(g2)], 0, 1)));
        assert!(!a.verify_state(&s.drag_configuration(&[translation(g1)], 1, 1)));
        let mut other = translation(g1);
        other.transformation = 1;
        assert!(!a.verify_state(&s.drag_configuration(&[other], 0, 1)));
    }

    #[test]
    fn the_drag_state_needs_a_drag_command_and_a_solved_partition() {
        let (mut s, [g1, _]) = system();
        let main = s.main;
        let drags = [translation(g1)];
        // A new partition has `e_status` 0: the next drag is full.
        assert!(s.next_dynamic_evaluate_is_full(main, &drags, 0, 1));
        s.save_drag_state(main, &drags, 0, 1, false, true);
        assert_eq!(s.partitions[main].drag_state.command, 5);
        s.partitions[main].e_status = 1;
        assert!(!s.verify_drag_state(main, &drags, 0, 1, false, true));
        s.partitions[main].last_command = 5;
        assert!(s.verify_drag_state(main, &drags, 0, 1, false, true));
        assert!(!s.next_dynamic_evaluate_is_full(main, &drags, 0, 1));
        assert!(!s.verify_drag_state(main, &drags, 0, 4, false, true));
        s.partitions[main].e_status = 5;
        assert!(s.next_dynamic_evaluate_is_full(main, &drags, 0, 1));
    }

    #[test]
    fn an_abort_before_the_drag_gives_the_failed_result() {
        let (mut s, [g1, _]) = system();
        s.globals.options.set_key(crate::options::keys::CALL_ABORT, 1, || false);
        s.app.abort_answer = true;
        let (result, outcome) = s.dynamic_evaluate(&[translation(g1)], 0, SolvingMode::StandardSolve);
        assert_eq!((result, outcome), (EvaluationType::EvalAborted, DraggingResult::Failed));
        assert_eq!(s.solve_iteration, 1);
        assert!(s.dynamic_checker.is_none());
    }

    #[test]
    fn the_first_drag_makes_a_checker_and_deletes_the_re_evaluate_checker() {
        let (mut s, [g1, _]) = system();
        s.re_evaluate_checker = Some(super::super::manager::ReEvaluateChecker::new(
            &[],
            true,
            SolvingMode::StandardSolve,
        ));
        let drags = [translation(g1)];
        let result = s.dynamic_evaluate(&drags, 0, SolvingMode::StandardSolve);
        // The first call of a partition gives the result of its abort test (false), thus no plan is used again.
        assert_eq!(result, (EvaluationType::FullEval, DraggingResult::Succeeded));
        assert!(s.re_evaluate_checker.is_none());
        assert_eq!(s.dynamic_checker.as_ref().map(|c| c.count), Some(1));
        let p = s.partition_of(g1);
        assert_eq!(s.partitions[p].drag_state.command, 5);
        assert_eq!(s.partitions[p].last_command, 5);
        assert!(s.partitions[p].drag_arrays.nodes.is_empty());
    }

    #[test]
    fn the_third_drag_with_one_configuration_solves_only_the_dragged_partitions() {
        let (mut s, [g1, g2]) = system();
        // The first call makes the partitions: each free point has its own partition.
        s.dynamic_evaluate(&[translation(g1)], 0, SolvingMode::StandardSolve);
        let (p1, p2) = (s.partition_of(g1), s.partition_of(g2));
        assert!(p1 != p2 && p1 != s.main && p2 != s.main);
        // The order of the first dragged node of each partition, with no main partition and no repeat.
        let drags = [translation(g2), translation(g1), translation(g2)];
        assert_eq!(s.dragged_partitions(&drags), vec![p2, p1]);
        // `DCM2_partition::partition` (0x6a9920): a part child flags its partition after the partition of its parent,
        // and gets a copy of the drag of its parent in its own partition.
        s.g_nodes[g1].part_children.push(g2);
        let mut drag = translation(g1);
        drag.transformation = 1;
        assert_eq!(s.dragged_partitions(&[drag]), vec![p1, p2]);
        assert_eq!(s.partition_drags(p1, &[drag]), vec![drag]);
        assert_eq!(s.partition_drags(p2, &[drag]), vec![Drag { node: g2, ..drag }]);
        s.g_nodes[g1].part_children.clear();
        let mut checker = s.drag_configuration(&[translation(g1)], 0, 1);
        checker.count = 2;
        s.dynamic_checker = Some(checker);
        let (_, outcome) = s.dynamic_evaluate(&[translation(g1)], 0, SolvingMode::StandardSolve);
        assert_eq!(outcome, DraggingResult::Succeeded);
        assert_eq!(s.dynamic_checker.as_ref().map(|c| c.count), Some(3));
    }

    #[test]
    fn the_drag_of_a_partition_with_no_drag_succeeds() {
        let (mut s, [g1, _]) = system();
        let p = s.partition_of(g1);
        assert_eq!(s.drag(p, &[], 0, false, true, true), (false, DraggingResult::Succeeded));
        assert_eq!((s.partitions[p].last_command, s.partitions[p].e_status), (5, 1));
    }

    #[test]
    fn the_second_drag_with_no_reset_uses_the_plan_again() {
        let (mut s, [g1, _]) = system();
        let p = s.partition_of(g1);
        assert_eq!(s.drag(p, &[], 0, false, true, true), (false, DraggingResult::Succeeded));
        assert_eq!(s.partitions[p].e_status, 1);
        // The partition is not reset: `prepare_drag` keeps the plan, and the result is `true`.
        assert_eq!(s.drag(p, &[], 0, false, true, true), (true, DraggingResult::Succeeded));
        assert_eq!((s.partitions[p].last_command, s.partitions[p].e_status), (5, 1));
        // `set_fully_incremental` gives each node of the three lists the bit 3 of +488.
        let q = &s.partitions[p];
        let nodes: Vec<Id<GNode>> = [q.unknown, q.resolved, q.unresolved]
            .into_iter()
            .flat_map(|l| crate::model::list::nodes_of(&s.g_nodes, &s.g_lists, l))
            .collect();
        assert_eq!(nodes.len(), 2);
        assert!(nodes.iter().all(|&g| s.g_nodes[g].flags & 0x8 != 0));
    }
}
