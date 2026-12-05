//! The manager layer of a solve: `DCM2_idim_sys_manager` (notes sections 25, 75, 97.1, and 110.3).
//!
//! The manager makes a stack of the partitions, refreshes the caches of each partition, solves each partition, and
//! then sends the output of each partition. The three walks use the same stack, thus the same order.

use dcm_types::enums::{EvaluationType, FOutcome, SolvingMode, TaskOutcome, UndoMode};

use dcm_frustum::app::{Application, TaskSet};

use super::nodes::GNode;
use super::refresh::ManagerCall;
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::view::ApplyState;
use crate::options::keys;

/// The mask of `update_cache` in `evaluate_internal` and `re_evaluate_internal`: all four parts of the refresh.
const FULL_MASK: u32 = 15;

/// The tasks of one call of `run_multiple_tasks`: one task for each partition of the stack.
///
/// The port runs no task for the application: `DCM_run_single_task` (`dimension_system::run_single_task`, 0x3abc20)
/// comes with task B.8. Thus [`TaskSet::run`] stops the solve.
#[derive(Debug)]
struct PartitionTasks(usize);

impl TaskSet for PartitionTasks {
    fn count(&self) -> usize {
        self.0
    }

    fn run(&self, index: usize) -> TaskOutcome {
        panic!(
            "DCM_run_single_task (0x3abc20) for the task {index}: the parallel solve of the partitions comes with task B.8"
        )
    }
}

impl ManagerCall {
    /// `old_re_evaluate`: the call of `update_cache_if_required(1)` (0x69a9f0)
    pub const OLD_RE_EVALUATE: Self = Self(1);
}

/// One entry of the arrays of `DCM_move_and_evaluate(ds, n, gns, mats, values1, values2, mode)` (0x39adb0).
///
/// The arrays `mats`, `values1`, and `values2` can each be null, and each entry of `mats` is a pointer that can be
/// null (`update_moved_internal_parametrics`, 0x6931b0, and the accessors of `DCM2_partition_moved`, 0x6aa650 thru
/// 0x6aa6d0, test them). `None` stands for a null array or a null entry.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Move {
    /// The g node
    pub node: Id<GNode>,
    /// The 3×3 transform in row order (`mats[i]`)
    pub matrix: Option<[[f64; 3]; 3]>,
    /// The first value (`values1[i]`, the radius 1 of `DCM2_partition_moved`)
    pub value1: Option<f64>,
    /// The second value (`values2[i]`, the radius 2 of `DCM2_partition_moved`)
    pub value2: Option<f64>,
}

/// `DCM2_re_evaluate_checker` (32 bytes, constructor 0x6a2270): the arguments of the last `re_evaluate`.
#[derive(Clone, PartialEq, Eq, Debug)]
pub struct ReEvaluateChecker {
    /// The count of the calls with the same arguments (+8). The constructor writes 0.
    pub count: i32,
    /// The listed g nodes (+12 the count, +16 the copy of the array)
    pub nodes: Vec<Id<GNode>>,
    /// The flag argument (+24)
    pub flag: bool,
    /// The solving mode (+28)
    pub mode: SolvingMode,
}

impl ReEvaluateChecker {
    /// Make a checker with the count 0: the constructor (0x6a2270).
    #[must_use]
    pub fn new(nodes: &[Id<GNode>], flag: bool, mode: SolvingMode) -> Self {
        Self {
            count: 0,
            nodes: nodes.to_vec(),
            flag,
            mode,
        }
    }

    /// `verify_state(n, list, flag, mode)` (0x6a2370): `true` if the flag, the mode, the count of the nodes, and
    /// each node agree with the last call. O(n) nodes.
    #[must_use]
    pub fn verify_state(&self, nodes: &[Id<GNode>], flag: bool, mode: SolvingMode) -> bool {
        self.flag == flag && self.mode == mode && self.nodes == nodes
    }
}

impl<F: Application> System<F> {
    /// `DCM2_user_abort(option 10040, globals, reset)` (0x55b210): the abort test of the application.
    ///
    /// With `reset`, the sticky flag (globals +264) becomes false first. Without `reset`, a set flag gives `true`
    /// with no callback. Then, only if option 10040 (`FCALL_ABORT`) is on, the callback `abort_dcm` gives the new
    /// value of the flag.
    pub fn user_abort(&mut self, reset: bool) -> bool {
        // The reads of a geometry with no cache before this test come before its callback.
        self.send_frustum_reads();
        if reset {
            self.globals.abort_flag = false;
        } else if self.globals.abort_flag {
            return true;
        }
        if !self.globals.options.flag(keys::CALL_ABORT) {
            return false;
        }
        self.globals.abort_flag = self.app.abort_dcm(self.ds_app);
        self.globals.abort_flag
    }

    /// `stack_partitions` (0x68c2b0): the partition stack of `evaluate`, in its walk order. O(n) partitions.
    ///
    /// The original pushes the partitions from the head of the list, and the walk starts at the last push. Thus
    /// the walk order is the opposite of the list order (notes section 110.3).
    #[must_use]
    pub fn stack_partitions(&self) -> Vec<Id<Partition>> {
        self.partition_list.iter().rev().copied().collect()
    }

    /// `DCM2_idim_sys_manager::update_cache(stack, call, type 0, mask)` (0x69a3a0): one refresh for each
    /// partition, in stack order (notes section 97.1), with the g2 globals of the partition ([`Self::use_g2`]). O(n)
    /// nodes.
    ///
    /// The refresh is serial also in the parallel mode 1 of option 10400 (`FMULTITHREAD_PARTS_MODE`): the original
    /// calls no `run_multiple_tasks` for it in `evaluate` and `re_evaluate` (measured in `cb_tasks`).
    ///
    /// # Panics
    ///
    /// For an other value of the option than 0 and 1: the refresh of the size rule is not measured (task B.8).
    pub fn update_cache(&mut self, stack: &[Id<Partition>], call: ManagerCall, mask: u32) {
        let mode = self.globals.options.get(keys::MULTITHREAD_PARTS_MODE);
        assert!(
            matches!(mode, 0 | 1),
            "the refresh with the parallel mode {mode} of option 10400 comes with task B.8"
        );
        self.send_frustum_reads();
        // `execute_in_serial` (0x796ea0) makes one `DCM2_flagged_nodes` for all the partitions, because the global
        // data of the first updater (0x796eb8) is not null. Its destructor clears the flags.
        self.flagged_parents = Some(Vec::new());
        for &p in stack {
            self.use_g2(p);
            self.refresh_partition(p, call, mask);
        }
        self.flagged_parents = None;
    }

    /// `output_data(stack, false)` (0x69ad10): the output of each partition, in stack order (notes section 75), with
    /// the g2 globals of the partition ([`Self::use_g2`]). Thus each output reads the apply-transforms state of the
    /// solve of its partition.
    ///
    /// The geometry positioning object (globals +400) is not set for the slice. The output is always serial. At the
    /// end, a rigidity analyser of the application (manager +2480) runs `determine_rigidities` (module `rigidity`).
    pub fn output_data(&mut self, stack: &[Id<Partition>]) {
        self.send_frustum_reads();
        for &p in stack {
            self.use_g2(p);
            let selector = self.partitions[p].selector;
            self.output_partition(p, selector);
        }
        self.determine_rigidities();
    }

    /// `get_active_partitions(n, list, stack, globals, all, mode)` (0x6892f0): the stack of the solve functions with a
    /// partition list, in the walk order. O(n) in the listed nodes and their part children, times the stack.
    ///
    /// For each listed node from the start (a null entry of the C array does nothing): its partition (slot 224) gets a
    /// flag, and with `all`, or if [`Self::needs_undo`] with `mode`, a push. A partition with the flag gets no second
    /// push. Then each part child of the node: its partition gets the flag and a push, with no undo test. The walk reads
    /// the stack from the last push, thus the order is the opposite of the push order. The flags of the pushed
    /// partitions go at the end.
    #[must_use]
    pub fn active_partitions(&self, nodes: &[Id<GNode>], all: bool, mode: UndoMode) -> Vec<Id<Partition>> {
        let mut flagged: Vec<Id<Partition>> = Vec::new();
        let mut pushed = Vec::new();
        for &g in nodes {
            let p = self.partition_of(g);
            if !flagged.contains(&p) {
                flagged.push(p);
                if all || self.needs_undo(p, mode) {
                    pushed.push(p);
                }
            }
            for &child in &self.g_nodes[g].part_children {
                let q = self.partition_of(child);
                if !flagged.contains(&q) {
                    flagged.push(q);
                    pushed.push(q);
                }
            }
        }
        pushed.reverse();
        pushed
    }

    /// `DCM2_partition(n, list, partitions, flags, true)` (0x6a9e20, `partition(false)` at 0x6a9920): the listed nodes
    /// of each partition of `stack`. O(n) in the listed nodes and their part children, times the stack.
    ///
    /// Each listed node and then each of its part children go to the array of their own partition, thus each array
    /// keeps the list order. A partition with no listed node gets an empty array (`n_gnode` 0x6a9f20 gives 0, and
    /// `gnode` 0x6a9f60 null).
    #[must_use]
    pub fn listed_by_partition(&self, stack: &[Id<Partition>], nodes: &[Id<GNode>]) -> Vec<Vec<Id<GNode>>> {
        let mut expanded = Vec::with_capacity(nodes.len());
        for &g in nodes {
            expanded.push(g);
            expanded.extend(self.g_nodes[g].part_children.iter().copied());
        }
        stack
            .iter()
            .map(|&p| {
                expanded
                    .iter()
                    .copied()
                    .filter(|&g| self.partition_of(g) == p)
                    .collect()
            })
            .collect()
    }

    /// `DCM_evaluate` without a node list: `evaluate_partitions` (0x69ed00), then `evaluate_internal` (0x69e5a0).
    ///
    /// The result is [`EvaluationType::FullEval`], or [`EvaluationType::EvalAborted`] if the application aborts.
    /// The solve signatures and the timer of `evaluate_partitions` give no callbacks.
    pub fn evaluate(&mut self, mode: SolvingMode) -> EvaluationType {
        self.evaluate_with(None, &[], mode)
    }

    /// `dimension_system::evaluate(n, list, mode)` (0x3a9350): `DCM2_idim_sys_manager::evaluate` (0x69eb90) calls
    /// `evaluate_internal(0, null, n, list, mode, false)` (0x69e5a0). The C functions `DCM_evaluate_mode` (0x39abb0)
    /// and `DCM_evaluate_sr` (0x39aba0) call it. The listed nodes go to the solve of their partitions. With no listed
    /// node, the steps are the steps of [`Self::evaluate`]. The listed nodes go only to `save_state`,
    /// `prepare_for_resolve`, and `process_soft_references`, which read no e node: a system with variables and
    /// equations takes the same steps.
    ///
    /// # Panics
    ///
    /// Where [`Self::evaluate_partition_listed`] panics.
    pub fn evaluate_nodes(&mut self, nodes: &[Id<GNode>], mode: SolvingMode) -> EvaluationType {
        self.evaluate_with(None, nodes, mode)
    }

    /// `dimension_system::evaluate_partitions(n1, partitions, n2, list, mode)` (0x3a9690):
    /// `DCM2_idim_sys_manager::evaluate_partitions` (0x69ed00) calls `evaluate_internal(n1, partitions, n2, list, mode,
    /// true)`. The partitions of the g nodes `partitions` ([`Self::active_partitions`] with all of them) are the stack.
    /// An empty partition list gives the stack of [`Self::evaluate`].
    ///
    /// A listed partition changes only the stack, and the listed nodes are those of [`Self::evaluate_nodes`]: thus a
    /// system with variables and equations takes the steps of [`Self::evaluate`] for each partition of the stack.
    ///
    /// # Panics
    ///
    /// Where [`Self::evaluate_partition_listed`] panics.
    pub fn evaluate_partitions(
        &mut self,
        partitions: &[Id<GNode>],
        nodes: &[Id<GNode>],
        mode: SolvingMode,
    ) -> EvaluationType {
        self.evaluate_with(Some(partitions), nodes, mode)
    }

    /// The manager steps of the three evaluate forms around [`Self::evaluate_internal`]: the solve iteration (+2224) 1,
    /// and the frustum reads of the geometries with no cache. The solve signatures and the timer give no callbacks.
    fn evaluate_with(
        &mut self,
        partitions: Option<&[Id<GNode>]>,
        nodes: &[Id<GNode>],
        mode: SolvingMode,
    ) -> EvaluationType {
        self.assert_no_frustum_reads();
        self.solve_iteration = 1;
        let result = self.evaluate_internal(partitions, nodes, mode);
        self.send_frustum_reads();
        result
    }

    /// `evaluate_internal(n1, partitions, n2, list, mode, a6)` (0x69e5a0), with `partitions` `Some` for `a6`. O(n)
    /// partitions and listed nodes, plus the solves.
    ///
    /// The two checkers go first. The steps that give no callback and that the slice does not read are not here: the
    /// check of the flags, and the unlock and the reset of the solve statuses (task K.2). A partition list with at
    /// least one node gives the stack of [`Self::active_partitions`]. After the refresh, [`Self::listed_by_partition`]
    /// divides the listed nodes, and with at least one listed node the manager byte +56 is 0 during the solves.
    fn evaluate_internal(
        &mut self,
        partitions: Option<&[Id<GNode>]>,
        nodes: &[Id<GNode>],
        mode: SolvingMode,
    ) -> EvaluationType {
        self.open_master_statuses();
        let result = self.evaluate_internal_window(partitions, nodes, mode);
        self.close_master_statuses();
        result
    }

    /// The steps of [`Self::evaluate_internal`] between the unlock of the master solve statuses and their lock. The
    /// stack of the partitions gets `DCM2_unlock_ids_stack_solve_statuses` (0x63cfd0, 0x63d040) from the refresh
    /// to the output, also after an abort.
    fn evaluate_internal_window(
        &mut self,
        partitions: Option<&[Id<GNode>]>,
        nodes: &[Id<GNode>],
        mode: SolvingMode,
    ) -> EvaluationType {
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        self.last_result = EvaluationType::EvalAborted;
        if self.user_abort(true) {
            return self.last_result;
        }
        self.partition();
        if self.user_abort(false) {
            return self.last_result;
        }
        let stack = match partitions {
            Some(listed) if !listed.is_empty() => self.active_partitions(listed, true, UndoMode::Initial),
            _ => self.stack_partitions(),
        };
        self.unlock_partition_statuses(&stack);
        let result = self.evaluate_stack(&stack, nodes, mode);
        self.lock_partition_statuses(&stack);
        result
    }

    /// The steps of [`Self::evaluate_internal`] on the stack: the refresh, the solves, and the output.
    fn evaluate_stack(&mut self, stack: &[Id<Partition>], nodes: &[Id<GNode>], mode: SolvingMode) -> EvaluationType {
        // The slot `configured` of the manager is the base function, thus the refresh always runs.
        self.update_cache(stack, ManagerCall::EVALUATE, FULL_MASK);
        if self.journalling_xmits() {
            self.xmit_into_journal(crate::journal_xmit::XmitSection::StartEval);
        }
        // The solve of the inequalities has no port (task B.2).
        self.stop_at_equation_solve();
        let lists = self.listed_by_partition(stack, nodes);
        let byte_56 = self.depths_from_driving;
        if !nodes.is_empty() {
            self.depths_from_driving = false;
        }
        // `Task_distributor<Evaluator>::execute_all` (0x6a10d0): one task for each partition. In series, the abort
        // test without a reset follows each task, and an abort after the last task also stops the output. The
        // parallel path (`execute_in_parallel`, 0x6a0c40) has no abort test.
        let parallel = self.distribute_tasks(stack.len());
        for (&p, list) in stack.iter().zip(&lists) {
            self.evaluate_partition_listed(p, mode, list);
            if !parallel && self.user_abort(false) {
                self.depths_from_driving = byte_56;
                return EvaluationType::EvalAborted;
            }
        }
        // The original tests the journal options again: the sections can change during the solves.
        if self.journalling_xmits() {
            self.xmit_into_journal(crate::journal_xmit::XmitSection::EndEval);
        }
        self.output_data(stack);
        self.depths_from_driving = byte_56;
        self.last_result = EvaluationType::FullEval;
        self.last_result
    }

    /// `DCM_re_evaluate` without a node list: `re_evaluate_partitions` (0x6a00e0), then `re_evaluate_internal`
    /// (0x69f3e0) with the flag `flag` (notes section 25). COMSOL gives the flag `true`.
    ///
    /// The result is [`EvaluationType::FullEval`] if no partition used its plan again,
    /// [`EvaluationType::FullyIncrementalEval`] if all did, [`EvaluationType::PartiallyIncrementalEval`] if some
    /// did, and [`EvaluationType::EvalAborted`] if the application aborts. While the partitions are active (manager
    /// byte +32), the main partition does not count.
    pub fn re_evaluate(&mut self, flag: bool, mode: SolvingMode) -> EvaluationType {
        self.re_evaluate_with(None, &[], flag, mode)
    }

    /// `dimension_system::re_evaluate(n1, list, n2, mode)` (0x3a9dc0): `DCM2_idim_sys_manager::re_evaluate` (0x69ff60)
    /// calls `re_evaluate_internal(0, null, n1, list, n2 != 0, mode, false)`. The C functions `DCM_re_evaluate_mode`
    /// (0x39ac40) and `DCM_re_evaluate_sr` (0x39ac30) call it. With no listed node, the steps are the steps of
    /// [`Self::re_evaluate`].
    ///
    /// # Panics
    ///
    /// Where [`Self::re_evaluate_partition_listed`] panics.
    pub fn re_evaluate_nodes(&mut self, nodes: &[Id<GNode>], flag: bool, mode: SolvingMode) -> EvaluationType {
        self.re_evaluate_with(None, nodes, flag, mode)
    }

    /// `dimension_system::re_evaluate_partitions(n1, partitions, n2, list, n3, mode)` (0x3aa130):
    /// `DCM2_idim_sys_manager::re_evaluate_partitions` (0x6a00e0) calls `re_evaluate_internal(n1, partitions, n2, list,
    /// n3 != 0, mode, true)`. A partition list with at least one node gives the stack of [`Self::active_partitions`]
    /// with all of them, and no partition is skipped.
    ///
    /// # Panics
    ///
    /// Where [`Self::re_evaluate_partition_listed`] panics.
    pub fn re_evaluate_partitions(
        &mut self,
        partitions: &[Id<GNode>],
        nodes: &[Id<GNode>],
        flag: bool,
        mode: SolvingMode,
    ) -> EvaluationType {
        self.re_evaluate_with(Some(partitions), nodes, flag, mode)
    }

    /// The manager steps of the three re-evaluate forms around [`Self::re_evaluate_internal`], as
    /// [`Self::evaluate_with`].
    fn re_evaluate_with(
        &mut self,
        partitions: Option<&[Id<GNode>]>,
        nodes: &[Id<GNode>],
        flag: bool,
        mode: SolvingMode,
    ) -> EvaluationType {
        self.assert_no_frustum_reads();
        self.solve_iteration = 1;
        let result = self.re_evaluate_internal(partitions, nodes, flag, mode);
        self.send_frustum_reads();
        result
    }

    /// `re_evaluate_internal(n1, partitions, n2, list, flag, mode, a7)` (0x69f3e0), with `partitions` `Some` for
    /// `a7`. O(n) partitions and listed nodes, plus the solves.
    ///
    /// The steps that give no callback and that the slice does not read are not here: the check of the flags,
    /// the solve statuses (task K.2), the journal (task B.7), and the flags of the partitions. The dynamic evaluate
    /// checker goes first (`reset_checkers_excluding(0)`). The checker compares the listed nodes too.
    ///
    /// After the refresh, the listed nodes of a partition on the stack, and the listed nodes with part children, go
    /// to [`Self::listed_by_partition`] (0x69f97b thru 0x69f9c9). With at least one such node, the manager byte +56 is
    /// 0 during the solves. The filter reads a flag that only the stack walk with no partition list puts on the
    /// partitions (`set_flag` at 0x69f6f4): `get_active_partitions` (0x6892f0) uses a flag of its own. Thus with a
    /// partition list, only the listed nodes with part children stay (measured with `gdb` in `api_4544_30` and
    /// api 3843: `set_depths` gets n = 0).
    fn re_evaluate_internal(
        &mut self,
        partitions: Option<&[Id<GNode>]>,
        nodes: &[Id<GNode>],
        flag: bool,
        mode: SolvingMode,
    ) -> EvaluationType {
        self.open_master_statuses();
        let result = self.re_evaluate_internal_window(partitions, nodes, flag, mode);
        self.close_master_statuses();
        result
    }

    /// The steps of [`Self::re_evaluate_internal`] between the unlock of the master solve statuses and their lock. The
    /// stack gets `DCM2_unlock_ids_stack_solve_statuses` (0x63cfd0, 0x63d040) from before the last commands of its
    /// partitions to the output, also after an abort. A skipped partition stays locked.
    fn re_evaluate_internal_window(
        &mut self,
        partitions: Option<&[Id<GNode>]>,
        nodes: &[Id<GNode>],
        flag: bool,
        mode: SolvingMode,
    ) -> EvaluationType {
        // `reset_checkers_excluding(0)`: the dynamic evaluate checker goes.
        self.dynamic_checker = None;
        self.last_result = EvaluationType::EvalAborted;
        if self.user_abort(true) {
            return self.last_result;
        }
        self.partition();
        if self.user_abort(false) {
            return self.last_result;
        }
        // The checker. A checker with other arguments and another solving mode gives `mode_changed` (v97), which only
        // the test of the transmit section of the journal reads.
        let mut mode_changed = false;
        let checker = match self.re_evaluate_checker.take() {
            Some(c) if c.verify_state(nodes, flag, mode) => c,
            Some(c) => {
                mode_changed = c.mode != mode;
                ReEvaluateChecker::new(nodes, flag, mode)
            }
            None => ReEvaluateChecker::new(nodes, flag, mode),
        };
        let count = checker.count + 1;
        self.re_evaluate_checker = Some(ReEvaluateChecker { count, ..checker });
        self.changes_marked = self
            .partition_list
            .iter()
            .any(|&p| matches!(self.partitions[p].changed_status, 1..=3));
        // The stack: from the tail of the list to the head, thus the walk is in list order. A partition that did
        // not change since a solve with the same arguments stays out of the stack, and counts as incremental. A
        // partition list gives its own stack with no skip.
        let mut skipped = 0;
        let listed_partitions = partitions.is_some_and(|listed| !listed.is_empty());
        let stack = match partitions {
            Some(listed) if !listed.is_empty() => self.active_partitions(listed, true, UndoMode::Initial),
            _ => {
                let mut stack = Vec::with_capacity(self.partition_list.len());
                for &p in self.partition_list.iter().rev() {
                    if count > 2 && self.changes_marked && self.unchanged_since_solve(p) {
                        skipped += 1;
                    } else {
                        stack.push(p);
                    }
                }
                stack.reverse();
                stack
            }
        };
        self.unlock_partition_statuses(&stack);
        let kept = self.re_evaluate_kept_nodes(nodes, &stack, listed_partitions);
        let result = self.re_evaluate_stack(&stack, skipped, &kept, flag, mode, mode_changed);
        self.lock_partition_statuses(&stack);
        result
    }

    /// The listed node filter of `re_evaluate_internal` (0x69f97b thru 0x69f9c9): a node stays if its partition has the
    /// flag of the stack walk, or if it has part children. Only the walk with no partition list puts that flag on the
    /// partitions of `stack`. With a partition list (`listed_partitions`), `get_active_partitions` (0x6892f0) uses a
    /// flag of its own, thus only the nodes with part children stay. O(n·k) in the nodes and the stack.
    #[must_use]
    pub fn re_evaluate_kept_nodes(
        &self,
        nodes: &[Id<GNode>],
        stack: &[Id<Partition>],
        listed_partitions: bool,
    ) -> Vec<Id<GNode>> {
        let flagged: &[Id<Partition>] = if listed_partitions { &[] } else { stack };
        nodes
            .iter()
            .copied()
            .filter(|&g| flagged.contains(&self.partition_of(g)) || !self.g_nodes[g].part_children.is_empty())
            .collect()
    }

    /// The steps of [`Self::re_evaluate_internal`] on the stack: the last commands, the refresh, the transmit section
    /// `start_re_eval` of the journal ([`Self::re_evaluate_xmits`] with `mode_changed`), the solves, the section
    /// `end_re_eval` after a start section, and the output. `skipped` is the count of the partitions that stay out of
    /// the stack. `kept` holds the listed nodes that the filter of [`Self::re_evaluate_internal`] keeps.
    fn re_evaluate_stack(
        &mut self,
        stack: &[Id<Partition>],
        skipped: usize,
        kept: &[Id<GNode>],
        flag: bool,
        mode: SolvingMode,
        mode_changed: bool,
    ) -> EvaluationType {
        for &p in stack {
            if !self.next_re_evaluate_type(p, mode) {
                self.partitions[p].last_command = 0;
            }
        }
        // The slot `configured` of the manager is the base function, thus the refresh always runs.
        self.update_cache(stack, ManagerCall::RE_EVALUATE, FULL_MASK);
        let sections = self.re_evaluate_xmits(mode_changed);
        if sections {
            self.xmit_into_journal(crate::journal_xmit::XmitSection::StartReEval);
        }
        let lists = self.listed_by_partition(stack, kept);
        let byte_56 = self.depths_from_driving;
        if !kept.is_empty() {
            self.depths_from_driving = false;
        }
        // The solve of the non-linear equations starts here (task B.2).
        self.stop_at_equation_solve();
        // `Task_distributor<Re_evaluator>::execute_all` (0x6a1660): the same loop as `evaluate`. The parallel path
        // (`execute_in_parallel`, 0x6a11d0) has no abort test.
        let parallel = self.distribute_tasks(stack.len());
        let mut incremental = Vec::with_capacity(stack.len());
        for (&p, list) in stack.iter().zip(&lists) {
            incremental.push(self.re_evaluate_partition_listed(p, list, flag, mode));
            if !parallel && self.user_abort(false) {
                self.depths_from_driving = byte_56;
                return EvaluationType::EvalAborted;
            }
        }
        self.depths_from_driving = byte_56;
        // With the manager byte +32 (`partitioned`), the main partition of the stack does not count (0x69fbf9 thru
        // 0x69fc36: the compare of +32, then of each entry with main at +16). A skipped partition always counts.
        let counted: Vec<bool> = stack
            .iter()
            .zip(&incremental)
            .filter(|&(&p, _)| !self.partitioned || p != self.main)
            .map(|(_, &reused)| reused)
            .collect();
        let total = skipped + counted.len();
        let reused = skipped + counted.iter().filter(|&&b| b).count();
        if sections {
            self.xmit_into_journal(crate::journal_xmit::XmitSection::EndReEval);
        }
        self.output_data(stack);
        self.last_result = match reused {
            0 => EvaluationType::FullEval,
            r if total <= r => EvaluationType::FullyIncrementalEval,
            _ => EvaluationType::PartiallyIncrementalEval,
        };
        self.last_result
    }

    /// The skip rule of `re_evaluate_internal` (notes section 25, step 5) without the count and the marks: the
    /// `e_status` and the last `e_status` are 1, the changed status and its copy are 0, and the list at +208 is
    /// empty. The slice has no node in the list at +208.
    fn unchanged_since_solve(&self, p: Id<Partition>) -> bool {
        let q = &self.partitions[p];
        q.e_status == 1 && q.last_e_status == 1 && q.changed_status == 0 && q.changed_status_copy == 0
    }

    /// `DCM2_idimension_system::next_re_evaluate_type(mode)` (0x635ea0): `true` if the mode is the mode of the state
    /// check (+2440) and the last command is 1, 2, or 6. A reset state check has no mode.
    #[must_use]
    pub fn next_re_evaluate_type(&self, p: Id<Partition>, mode: SolvingMode) -> bool {
        let q = &self.partitions[p];
        let saved = q.state_check.as_ref().is_some_and(|(m, _)| *m == mode as i32);
        saved && matches!(q.last_command, 1 | 2 | 6)
    }

    /// The solve of one partition in `re_evaluate`: `Re_evaluator::execute` (0x6501f0). The result is `true` if the
    /// partition used its plan again.
    ///
    /// The undo mode is `DCM_UNDO_TO_PREVIOUS` (1) if `e_status` is not 2, else `DCM_UNDO_TO_INITIAL` (0). The g2
    /// globals of the partition become active ([`Self::use_g2`]), and their byte +136 becomes 0 before and after
    /// [`Self::re_evaluate_compute`], which gets no node list. O(n log n) in the nodes, as `re_evaluate_compute`.
    ///
    /// # Panics
    ///
    /// At `resolve_geometries` (the plan comes with the tasks L.3 to L.6).
    pub fn re_evaluate_partition(&mut self, p: Id<Partition>, flag: bool, mode: SolvingMode) -> bool {
        self.re_evaluate_partition_listed(p, &[], flag, mode)
    }

    /// [`Self::re_evaluate_partition`] with the listed nodes of the partition: `Re_evaluator::execute` (0x6501f0)
    /// gives them to `re_evaluate_compute`. O(n log n) in the nodes, as `re_evaluate_compute`.
    ///
    /// # Panics
    ///
    /// Where [`Self::re_evaluate_compute`] panics: for listed nodes, `process_soft_reference` and the reset of the
    /// transforms of a changed node list have no port.
    pub fn re_evaluate_partition_listed(
        &mut self,
        p: Id<Partition>,
        list: &[Id<GNode>],
        flag: bool,
        mode: SolvingMode,
    ) -> bool {
        let undo_mode = self.partitions[p].e_status != 2;
        self.re_evaluate_partition_with(p, list, flag, mode, undo_mode)
    }

    /// The partition call of `Re_evaluator::execute` (0x6501f0) and of `DCM2_idimension_system::old_re_evaluate`
    /// (0x650180): the g2 globals of the partition become active ([`Self::use_g2`]), and their byte +136 is 0 before
    /// and after [`Self::re_evaluate_compute`] with the undo mode `undo_mode`.
    fn re_evaluate_partition_with(
        &mut self,
        p: Id<Partition>,
        list: &[Id<GNode>],
        flag: bool,
        mode: SolvingMode,
        undo_mode: bool,
    ) -> bool {
        self.use_g2(p);
        self.globals.prepare_undone = false;
        let reused = self.re_evaluate_compute(p, list, flag, mode as i32, undo_mode);
        self.globals.prepare_undone = false;
        reused
    }

    /// `dimension_system::old_re_evaluate(n1, list, n2, mode)` (0x3a9a40): `DCM2_idim_sys_manager::old_re_evaluate(n1,
    /// list, n2 != 0, mode)` (0x69ede0), the incremental solve of the previous interface. The C functions
    /// `DCM_old_re_evaluate` (0x39abd0), `DCM_old_re_evaluate_sr` (0x39abf0), and `DCM_old_re_evaluate_mode`
    /// (0x39ac00) call it. O(n) partitions and listed nodes, plus the solves.
    ///
    /// The steps that are different from [`Self::re_evaluate_nodes`]:
    ///
    /// 1. The two checkers go, as in `evaluate`. The last result becomes 3. An abort before or after `partition()`
    ///    gives `false`. The solve iteration (+2224) becomes 1 after the first abort test.
    /// 2. Each partition of the list (from the head) gets the last command 0 if [`Self::next_re_evaluate_type`] is
    ///    `false`. No partition is skipped, and no task goes to the application.
    /// 3. `update_cache_if_required(1)` (0x69a9f0): the refresh with the call 1 and the mask 15 on the stack of
    ///    [`Self::stack_partitions`].
    /// 4. [`Self::listed_by_partition`] with all listed nodes. With at least one, the manager byte +56 is 0.
    /// 5. Each partition, from the head of the list: `DCM2_idimension_system::old_re_evaluate` (0x650180), which is
    ///    `re_evaluate_compute` with `DCM_UNDO_TO_INITIAL`, then an abort test. An abort gives `false` with no
    ///    output. With the manager byte +32, the main partition does not count.
    /// 6. The output of the stack of [`Self::stack_partitions`]: the opposite order of the solves.
    /// 7. The last result is 0 if no partition used its plan, 2 if all did, and 1 if some did. The result is `true`
    ///    only if all did.
    ///
    /// # Panics
    ///
    /// Where [`Self::re_evaluate_compute`] panics.
    pub fn old_re_evaluate(&mut self, nodes: &[Id<GNode>], flag: bool, mode: SolvingMode) -> bool {
        self.assert_no_frustum_reads();
        let result = self.old_re_evaluate_internal(nodes, flag, mode);
        self.send_frustum_reads();
        result
    }

    /// The body of [`Self::old_re_evaluate`] (0x69ede0) after the clear of the solve signatures.
    fn old_re_evaluate_internal(&mut self, nodes: &[Id<GNode>], flag: bool, mode: SolvingMode) -> bool {
        self.open_master_statuses();
        let result = self.old_re_evaluate_window(nodes, flag, mode);
        self.close_master_statuses();
        result
    }

    /// The steps of [`Self::old_re_evaluate`] between the unlock of the master solve statuses and their lock. After
    /// `partition()`, the partition list gets `DCM2_unlock_ids_list_solve_statuses` (0x63cf20, 0x63cf70) until the
    /// output, also after an abort.
    fn old_re_evaluate_window(&mut self, nodes: &[Id<GNode>], flag: bool, mode: SolvingMode) -> bool {
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        self.last_result = EvaluationType::EvalAborted;
        if self.user_abort(true) {
            return false;
        }
        self.solve_iteration = 1;
        self.partition();
        if self.user_abort(false) {
            return false;
        }
        let order = self.partition_list.clone();
        self.unlock_partition_statuses(&order);
        let result = self.old_re_evaluate_list(&order, nodes, flag, mode);
        let list = self.partition_list.clone();
        self.lock_partition_statuses(&list);
        result
    }

    /// The steps of [`Self::old_re_evaluate`] on the partition list `order`: the last commands, the refresh, the
    /// solves, and the output.
    fn old_re_evaluate_list(
        &mut self,
        order: &[Id<Partition>],
        nodes: &[Id<GNode>],
        flag: bool,
        mode: SolvingMode,
    ) -> bool {
        for &p in order {
            if !self.next_re_evaluate_type(p, mode) {
                self.partitions[p].last_command = 0;
            }
        }
        let output = self.stack_partitions();
        self.update_cache(&output, ManagerCall::OLD_RE_EVALUATE, FULL_MASK);
        // The test of the transmit section has no mode change in `old_re_evaluate` (0x69ede0).
        let sections = self.re_evaluate_xmits(false);
        if sections {
            self.xmit_into_journal(crate::journal_xmit::XmitSection::StartReEval);
        }
        let lists = self.listed_by_partition(order, nodes);
        let byte_56 = self.depths_from_driving;
        if !nodes.is_empty() {
            self.depths_from_driving = false;
        }
        // The solve of the non-linear equations starts here (task B.2).
        self.stop_at_equation_solve();
        let (mut reused, mut counted) = (0, 0);
        for (&p, list) in order.iter().zip(&lists) {
            let incremental = self.re_evaluate_partition_with(p, list, flag, mode, false);
            if self.user_abort(false) {
                self.depths_from_driving = byte_56;
                return false;
            }
            if !self.partitioned || p != self.main {
                counted += 1;
                reused += usize::from(incremental);
            }
        }
        self.depths_from_driving = byte_56;
        if sections {
            self.xmit_into_journal(crate::journal_xmit::XmitSection::EndReEval);
        }
        self.output_data(&output);
        let all = reused != 0 && counted <= reused;
        self.last_result = match reused {
            0 => EvaluationType::FullEval,
            _ if all => EvaluationType::FullyIncrementalEval,
            _ => EvaluationType::PartiallyIncrementalEval,
        };
        all
    }

    /// `DCM2_idim_sys_manager::next_re_evaluate_type(mode)` (0x6a0450): the type of the next `re_evaluate` with the
    /// mode, for `dimension_system::next_re_evaluate_type(n, list, mode)` (0x3b6350, `DCM_next_re_evaluate_type_mode`
    /// at 0x39adf0). The listed nodes go only to the journal. O(n) in the partitions and their lists.
    ///
    /// If the system needs a new partitioning (`requires_partitioning`, 0x6a6ea0: the manager byte +32, and the
    /// repartition stack is not empty or the main partition is not empty), the main partition and each partition of
    /// the repartition stack get a flag. Then each partition that is not empty (`DCM2_idimension_system::empty`,
    /// 0x63c270), from the tail of the list, counts. A counted partition with no flag uses its plan again if
    /// [`Self::next_re_evaluate_type`] is `true`. The result is [`EvaluationType::FullEval`] if no partition uses its
    /// plan again, [`EvaluationType::FullyIncrementalEval`] if all counted partitions do, and
    /// [`EvaluationType::PartiallyIncrementalEval`] if some do. No callback.
    #[must_use]
    pub fn next_re_evaluate_result(&self, mode: SolvingMode) -> EvaluationType {
        let requires = self.partitioned && (!self.repartition.is_empty() || !self.partition_is_empty(self.main));
        let flagged = |p: Id<Partition>| requires && (p == self.main || self.repartition.contains(&p));
        let (mut counted, mut reused) = (0, 0);
        for &p in self.partition_list.iter().rev() {
            if self.partition_is_empty(p) {
                continue;
            }
            counted += 1;
            if !flagged(p) && self.next_re_evaluate_type(p, mode) {
                reused += 1;
            }
        }
        match reused {
            0 => EvaluationType::FullEval,
            r if counted <= r => EvaluationType::FullyIncrementalEval,
            _ => EvaluationType::PartiallyIncrementalEval,
        }
    }

    /// `dimension_system::move_and_evaluate(n, gns, mats, values1, values2, mode)` (0x3a8320): the move of the listed
    /// geometries with their transforms, then a solve. `DCM_move_and_evaluate` (0x39adb0) calls it. Each entry of
    /// `moves` holds the node and its entries of the three arrays.
    ///
    /// The manager function (0x69df50) has these steps: the invalid input test (`invalid_m_and_e_input_data`,
    /// 0x693540: an equal distance size, a pattern reference node, or a relative transform node sends a debug message
    /// and gives the outcome 2), the solve statuses, `update_moved_internal_parametrics` (0x6931b0: the move
    /// transform of each moved point), `partition()`, `DCM2_partition_moved` (0x6a9fa0: the arrays of each
    /// partition), `DCM2_mande_setup::execute` (0x700370: bit 5 of +488 and `set_being_moved` of each moved
    /// geometry), the refresh with the call 0, and for each partition `DCM2_idimension_system::move_and_evaluate`
    /// (0x701cb0). That partition function is the evaluate sequence with the move form of `prepare` (0x6fee30, the
    /// last command 4 and a `DCM2_move_and_evaluate_model_changes`), and `apply_move_transforms(null)` (0x701400)
    /// after each `reset_for_compute`. The outcomes of the partitions combine: 3 wins, then 2, then 0, then 1. The
    /// stack of the partitions gets `output_data`.
    ///
    /// The port is in `move_evaluate` ([`Self::move_and_evaluate_manager`]). The C++ function calls the manager with
    /// no PGM (the manager globals +344 is null). The frustum reads of the geometries with no cache go out at the end.
    ///
    /// # Panics
    ///
    /// Where [`Self::move_and_evaluate_manager`] panics.
    pub fn move_and_evaluate(&mut self, moves: &[Move], mode: SolvingMode) -> dcm_types::enums::MAndEOutcome {
        self.assert_no_frustum_reads();
        let outcome = self.move_and_evaluate_manager(moves, mode);
        self.send_frustum_reads();
        outcome
    }

    /// `DCM2_idimension_system::empty()` (0x63c270): `true` if each node list of the partition is empty. The port
    /// keeps the unknown, the resolved, the unresolved, the dimension, the system dimension, the radius, the system
    /// radius, and the e node list. The other lists (+64, +96, +200, +208) are empty in the port. O(1).
    #[must_use]
    pub fn partition_is_empty(&self, p: Id<Partition>) -> bool {
        let q = &self.partitions[p];
        // The dormant list (+96) is a g list of `empty` (0x63c270) too.
        let g_empty = [q.unknown, q.resolved, q.unresolved]
            .into_iter()
            .chain(q.dormant)
            .all(|l| self.g_lists[l].is_empty());
        let d_empty = [q.dimensions, q.system_dimensions]
            .into_iter()
            .all(|l| self.d_lists[l].is_empty());
        let r_empty = [q.radii, q.system_radii]
            .into_iter()
            .flatten()
            .all(|l| self.r_lists[l].is_empty());
        let e_empty = q.equations.is_none_or(|l| self.e_lists[l].is_empty());
        g_empty && d_empty && r_empty && e_empty
    }

    /// The solve of one partition: the `Evaluator` task and `DCM2_idimension_system::evaluate` (0x64f570, notes
    /// section 26.2).
    ///
    /// The steps: the preparation with the full path of `prepare(1)`, `resolve_geometries`, the initialise steps,
    /// the compute branch of option 17703, then `check_constraints_satisfied(2)`, `set_solved_statuses`,
    /// `position_soft_references`, `tidy_up`, and `reset_changed_status`.
    ///
    /// The compute branches and the status steps (0x64f570, the decompiled lines 68 thru 98) are
    /// [`Self::compute_and_statuses`] with the flag, no second call of the step handlers, the pre-jiggle state 5,
    /// and the last status 0 of the full path of `prepare`. Then the bytes +2805 = 0 and +2806 = 1,
    /// `reset_changed_status(false, false)`, the user abort test without a reset, and the byte +2786 = 1. The
    /// manager byte +1120 = 0 has no reader in the port.
    ///
    /// Differences from section 26.1 of the notes (`re_evaluate_compute`): `evaluate` does not call
    /// `initialise_step_handlers` again in the branches, its pre-jiggle state is always 5, and it calls
    /// `reset_changed_status(false, false)`.
    ///
    /// A failed step calls [`Self::clean_up_abort`] (0x64f570, LABEL_17 and LABEL_22): a failed `prepare` (a user
    /// abort), `resolve_geometries`, or initialise step with no other step, and a failed compute or status step
    /// with the byte +2786 = 1.
    ///
    /// # Panics
    ///
    /// At `resolve_geometries`: the plan comes with the tasks L.3 to L.6, and the compute with task S.2.
    pub fn evaluate_partition(&mut self, p: Id<Partition>, mode: SolvingMode) {
        self.evaluate_partition_listed(p, mode, &[]);
    }

    /// [`Self::evaluate_partition`] with the listed nodes of the partition: `Evaluator::execute` (0x64f910) gives them
    /// to `save_state`, `resolve_geometries(n, list, 0, false, false)` ([`Self::resolve_geometries_listed`]), and
    /// `process_soft_references`.
    ///
    /// # Panics
    ///
    /// Where [`Self::evaluate_partition`] panics, and for listed nodes outside the modes 4 and 5:
    /// `process_soft_reference` (0x9800c0) has no port.
    pub fn evaluate_partition_listed(&mut self, p: Id<Partition>, mode: SolvingMode, list: &[Id<GNode>]) {
        self.use_g2(p);
        if !self.evaluate_prepare(p, mode as i32, list)
            || !self.resolve_geometries_listed(p, list)
            || !self.evaluate_initialise(p, list)
        {
            self.clean_up_abort(p);
            return;
        }
        let branches = super::statuses::ComputeBranches {
            flag: true,
            step_handlers: false,
            pre_jiggle_state: ApplyState(5),
            last: false,
        };
        if !self.compute_and_statuses(p, branches) {
            self.clean_up_abort(p);
            self.partitions[p].jiggle_mode = true;
            return;
        }
        let partition = &mut self.partitions[p];
        partition.stale = false;
        partition.evaluated = true;
        self.second_jiggle_starts_set = false;
        self.reset_changed_status(p, false, false);
        self.user_abort(false);
        self.partitions[p].jiggle_mode = true;
    }

    /// `DCM2_idim_sys_manager::reset(a1, a2)` (0x689710, slot 13): the reset of the system (notes section 27.6).
    /// O(n) in the partitions and the nodes.
    ///
    /// The re-evaluate checker (+2184) and the dynamic evaluate checker (+2192) go. Then each partition, from the head of the partition list, gets [`Self::reset_with`] with (a1, false,
    /// true, a2). Thus each partition loses its plan and its state check nodes, and gets the last command 0 and the
    /// changed status 4.
    ///
    /// The callers: `DCM_reset(ds, n)` (`dimension_system::reset`, 0x3a88a0) gives (n ≠ 0, true), and
    /// `DCM2_options_utilities::post_change_reset` (0x3363a0) gives (false, false) after the change of an option.
    pub fn reset_manager(&mut self, a1: bool, a2: bool) {
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        for p in self.partition_list.clone() {
            self.reset_with(p, a1, false, true, a2);
        }
    }

    /// The start of `Task_distributor::execute_all` (0x6a10d0) for `count` tasks: in the parallel mode, ask the
    /// application to run the tasks. Then the caller runs the tasks in series, in index order.
    ///
    /// With option 10400 (`FMULTITHREAD_PARTS_MODE`) = 0, the run is serial with no callback. With 1, the run is
    /// parallel: `DCM2_task_manager::call_frustum` (0xaeb470) calls `run_multiple_tasks` through the frustum
    /// (0x54b850), with the application pointer of the system and the number of tasks. For the results 2
    /// (`DCM_F_OUTCOME_NOT_IMPLEMENTED`) and 3 (`DCM_F_OUTCOME_NOT_REGISTERED`, the result of the default
    /// `singlethread_run_multiple_tasks` at 0x5410e0), the library runs the tasks itself in index order (measured in
    /// `cb_tasks_not_implemented` and `cb_tasks_unregistered`).
    ///
    /// The result is `true` for the parallel path (`execute_in_parallel`, 0x6a11d0 and 0x6a0c40). That path runs the
    /// tasks with no abort test between them: the distributor byte +24 (1 in `evaluate_internal` and
    /// `re_evaluate_internal`) only reads the task statuses 3 and 5 at the end, and a task that the library runs
    /// gets the status 2 (`Idim_sys_task::execute`, 0x796d60). Measured in api 2479: three partitions with option
    /// 10400 = 1 give no `abort_dcm` between the tasks.
    ///
    /// # Panics
    ///
    /// For an other value of the option, because the size rule of `run_in_parallel` needs the sizes of the
    /// partitions. For the results 0 and 1, and when the application runs a task: the port has no
    /// `DCM_run_single_task` (task B.8).
    fn distribute_tasks(&self, count: usize) -> bool {
        let mode = self.globals.options.get(keys::MULTITHREAD_PARTS_MODE);
        match mode {
            0 => return false,
            1 => {}
            _ => panic!("the size rule of the parallel mode {mode} of option 10400 comes with task B.8"),
        }
        match self.app.run_multiple_tasks(self.ds_app, &PartitionTasks(count)) {
            FOutcome::NotImplemented | FOutcome::NotRegistered => true,
            outcome => panic!(
                "run_multiple_tasks gave {outcome:?} with no run of a task: the parallel solve of the partitions comes \
                 with task B.8"
            ),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::test_app::TestApp;
    use dcm_types::AppPtr;

    fn system() -> System<TestApp> {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.ds_app = AppPtr::from_addr(77);
        s
    }

    #[test]
    fn the_abort_test_calls_the_application_only_with_the_option() {
        let mut s = system();
        assert!(!s.user_abort(true));
        assert!(s.app.take_log().is_empty());
        s.globals.options.set_key(keys::CALL_ABORT, 1, || false);
        assert!(!s.user_abort(false));
        assert_eq!(s.app.take_log(), ["abort_dcm(77)"]);
    }

    #[test]
    fn the_parallel_mode_asks_the_application_and_then_runs_in_series() {
        let mut s = system();
        // The test application has the default `run_multiple_tasks`, which gives `DCM_F_OUTCOME_NOT_REGISTERED`.
        assert!(!s.distribute_tasks(3));
        s.globals.options.set_key(keys::MULTITHREAD_PARTS_MODE, 1, || false);
        assert!(s.distribute_tasks(3));
        s.globals.options.set_key(keys::MULTITHREAD_PARTS_MODE, 2, || false);
        let size_rule = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| s.distribute_tasks(3)));
        assert!(size_rule.is_err());
        let run = std::panic::catch_unwind(|| PartitionTasks(2).run(1));
        assert!(run.is_err());
        assert_eq!(PartitionTasks(2).count(), 2);
    }

    #[test]
    fn a_true_answer_is_sticky_until_a_reset() {
        let mut s = system();
        s.globals.options.set_key(keys::CALL_ABORT, 1, || false);
        s.app.abort_answer = true;
        assert!(s.user_abort(false));
        s.app.abort_answer = false;
        // The flag stays set: no callback.
        assert!(s.user_abort(false));
        assert_eq!(s.app.take_log(), ["abort_dcm(77)"]);
        // A reset clears the flag, and the callback runs again.
        assert!(!s.user_abort(true));
        assert_eq!(s.app.take_log(), ["abort_dcm(77)"]);
    }

    #[test]
    fn an_abort_before_the_solve_gives_the_aborted_result_and_no_refresh() {
        let mut s = system();
        s.globals.options.set_key(keys::CALL_ABORT, 1, || false);
        s.app.abort_answer = true;
        assert_eq!(s.evaluate(SolvingMode::StandardSolve), EvaluationType::EvalAborted);
        assert_eq!(s.last_result, EvaluationType::EvalAborted);
        assert_eq!(s.solve_iteration, 1);
        assert_eq!(s.app.take_log(), ["abort_dcm(77)"]);
    }

    #[test]
    fn the_checker_counts_the_calls_with_the_same_arguments() {
        let mut s = system();
        s.globals.options.set_key(keys::CALL_ABORT, 1, || false);
        // An abort after `partition()` stops the call after the second abort test. The checker comes later.
        s.app.abort_answer = true;
        assert_eq!(
            s.re_evaluate(true, SolvingMode::StandardSolve),
            EvaluationType::EvalAborted
        );
        assert_eq!(s.re_evaluate_checker, None);
        let checker = ReEvaluateChecker::new(&[], true, SolvingMode::StandardSolve);
        assert!(checker.verify_state(&[], true, SolvingMode::StandardSolve));
        assert!(!checker.verify_state(&[], false, SolvingMode::StandardSolve));
        assert!(!checker.verify_state(&[], true, SolvingMode::RelaxationSolve));
        assert_eq!(checker.count, 0);
    }

    #[test]
    fn each_add_deletes_the_checker_also_for_a_null_result() {
        let mut s = system();
        s.re_evaluate_checker = Some(ReEvaluateChecker::new(&[], true, SolvingMode::StandardSolve));
        assert_eq!(s.add_g(AppPtr::NULL).map(|_| ()), Some(()));
        assert_eq!(s.re_evaluate_checker, None);
        let (g1, g2) = (s.add_g(AppPtr::NULL), s.add_g(AppPtr::NULL));
        s.re_evaluate_checker = Some(ReEvaluateChecker::new(&[], true, SolvingMode::StandardSolve));
        let (g1, g2) = (g1.expect("a node"), g2.expect("a node"));
        assert_eq!(s.add_d(AppPtr::NULL, g1, g2), None);
        assert_eq!(s.re_evaluate_checker, None);
    }

    #[test]
    fn the_next_type_needs_the_saved_mode_and_a_solve_command() {
        let mut s = system();
        let main = s.main;
        assert!(!s.next_re_evaluate_type(main, SolvingMode::StandardSolve));
        s.partitions[main].state_check = Some((1, Vec::new()));
        for (command, reuse) in [(0, false), (1, true), (2, true), (3, false), (6, true), (7, false)] {
            s.partitions[main].last_command = command;
            assert_eq!(s.next_re_evaluate_type(main, SolvingMode::StandardSolve), reuse);
        }
        assert!(!s.next_re_evaluate_type(main, SolvingMode::MinimumMoveSolve));
    }

    #[test]
    fn a_partition_list_keeps_only_the_listed_nodes_with_part_children() {
        let mut s = system();
        let (g1, g2) = (s.add_g(AppPtr::NULL), s.add_g(AppPtr::NULL));
        let (g1, g2) = (g1.expect("a node"), g2.expect("a node"));
        s.partition();
        let stack = [s.partition_of(g1), s.partition_of(g2)];
        assert_eq!(s.re_evaluate_kept_nodes(&[g1, g2], &stack, false), [g1, g2]);
        assert_eq!(s.re_evaluate_kept_nodes(&[g1, g2], &stack[..1], false), [g1]);
        assert!(s.re_evaluate_kept_nodes(&[g1, g2], &stack, true).is_empty());
        s.g_nodes[g2].part_children.push(g1);
        assert_eq!(s.re_evaluate_kept_nodes(&[g1, g2], &stack, true), [g2]);
    }

    #[test]
    fn the_stack_walks_the_partition_list_from_the_tail() {
        let mut s = system();
        let main = s.main;
        let p1 = s.partitions.insert(Partition::new(&mut s.g_lists, &mut s.d_lists));
        s.partition_list = vec![p1, main];
        assert_eq!(s.stack_partitions(), [main, p1]);
    }

    #[test]
    fn the_manager_reset_resets_each_partition_and_deletes_the_checker() {
        let mut s = system();
        let main = s.main;
        let p1 = s.partitions.insert(Partition::new(&mut s.g_lists, &mut s.d_lists));
        s.partition_list = vec![p1, main];
        s.re_evaluate_checker = Some(ReEvaluateChecker::new(&[], true, SolvingMode::StandardSolve));
        for p in [p1, main] {
            let q = &mut s.partitions[p];
            (q.last_command, q.changed_status, q.solved_statuses_set) = (1, 2, true);
            q.state_check = Some((5, Vec::new()));
        }
        s.partitions[p1].reset_locked = true;
        s.reset_manager(true, true);
        assert_eq!(s.re_evaluate_checker, None);
        let q = &s.partitions[main];
        assert_eq!(
            (
                q.last_command,
                q.changed_status,
                q.solved_statuses_set,
                q.state_check.clone()
            ),
            (0, 4, false, Some((5, Vec::new())))
        );
        // A locked partition does not change.
        assert_eq!((s.partitions[p1].last_command, s.partitions[p1].changed_status), (1, 2));
        assert!(s.app.take_log().is_empty());
    }
}
