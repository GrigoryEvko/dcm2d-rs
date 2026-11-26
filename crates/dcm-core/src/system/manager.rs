//! The manager layer of a solve: `DCM2_idim_sys_manager` (notes sections 25, 75, 97.1, and 110.3).
//!
//! The manager makes a stack of the partitions, refreshes the caches of each partition, solves each partition, and
//! then sends the output of each partition. The three walks use the same stack, thus the same order.

use dcm_types::enums::{EvaluationType, SolvingMode};

use dcm_frustum::app::Application;

use super::nodes::GNode;
use super::refresh::ManagerCall;
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::view::ApplyState;
use crate::options::keys;

/// The mask of `update_cache` in `evaluate_internal` and `re_evaluate_internal`: all four parts of the refresh.
const FULL_MASK: u32 = 15;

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
    /// partition, in stack order (notes section 97.1). O(n) nodes.
    ///
    /// # Panics
    ///
    /// If option 10400 (`FMULTITHREAD_PARTS_MODE`) is not 0: the parallel path comes with task B.8.
    pub fn update_cache(&mut self, stack: &[Id<Partition>], call: ManagerCall, mask: u32) {
        self.assert_serial();
        for &p in stack {
            self.refresh_partition(p, call, mask);
        }
    }

    /// `output_data(stack, false)` (0x69ad10): the output of each partition, in stack order (notes section 75).
    ///
    /// The geometry positioning object (globals +400) and the rigidity analyser are not set for the slice. The
    /// output is always serial.
    pub fn output_data(&mut self, stack: &[Id<Partition>]) {
        for &p in stack {
            let selector = self.partitions[p].selector;
            self.output_partition(p, selector);
        }
    }

    /// `DCM_evaluate` without a node list: `evaluate_partitions` (0x69ed00), then `evaluate_internal` (0x69e5a0).
    ///
    /// The result is [`EvaluationType::FullEval`], or [`EvaluationType::EvalAborted`] if the application aborts.
    /// The solve signatures and the timer of `evaluate_partitions` give no callbacks.
    pub fn evaluate(&mut self, mode: SolvingMode) -> EvaluationType {
        self.solve_iteration = 1;
        self.evaluate_internal(mode)
    }

    /// `evaluate_internal(0, null, 0, null, mode, true)` (0x69e5a0).
    ///
    /// The steps that give no callback and that the slice does not read are not here: the check of the flags,
    /// the unlock and the reset of the solve statuses (task K.2), and the delete of the dynamic evaluate checker
    /// (task K.5).
    fn evaluate_internal(&mut self, mode: SolvingMode) -> EvaluationType {
        self.re_evaluate_checker = None;
        self.last_result = EvaluationType::EvalAborted;
        if self.user_abort(true) {
            return self.last_result;
        }
        self.partition();
        if self.user_abort(false) {
            return self.last_result;
        }
        let stack = self.stack_partitions();
        // The slot `configured` of the manager is the base function, thus the refresh always runs.
        self.update_cache(&stack, ManagerCall::EVALUATE, FULL_MASK);
        // `Task_distributor<Evaluator>::execute_all` (0x6a10d0): one task for each partition, then the abort test
        // without a reset. An abort after the last task also stops the output.
        self.assert_serial();
        for &p in &stack {
            self.evaluate_partition(p, mode);
            if self.user_abort(false) {
                return EvaluationType::EvalAborted;
            }
        }
        self.output_data(&stack);
        self.last_result = EvaluationType::FullEval;
        self.last_result
    }

    /// `DCM_re_evaluate` without a node list: `re_evaluate_partitions` (0x6a00e0), then `re_evaluate_internal`
    /// (0x69f3e0) with the flag `flag` (notes section 25). COMSOL gives the flag `true`.
    ///
    /// The result is [`EvaluationType::FullEval`] if no partition used its plan again,
    /// [`EvaluationType::FullyIncrementalEval`] if all did, [`EvaluationType::PartiallyIncrementalEval`] if some
    /// did, and [`EvaluationType::EvalAborted`] if the application aborts.
    pub fn re_evaluate(&mut self, flag: bool, mode: SolvingMode) -> EvaluationType {
        self.solve_iteration = 1;
        self.re_evaluate_internal(flag, mode)
    }

    /// `re_evaluate_internal(0, null, 0, null, flag, mode, true)` (0x69f3e0). O(n) partitions plus the solves.
    ///
    /// The steps that give no callback and that the slice does not read are not here: the check of the flags,
    /// the solve statuses (task K.2), the delete of the dynamic evaluate checker (task K.5), the journal (task
    /// B.7), and the flags of the partitions.
    fn re_evaluate_internal(&mut self, flag: bool, mode: SolvingMode) -> EvaluationType {
        self.last_result = EvaluationType::EvalAborted;
        if self.user_abort(true) {
            return self.last_result;
        }
        self.partition();
        if self.user_abort(false) {
            return self.last_result;
        }
        // The checker. `mode_changed` goes only to the journal marker of task B.7.
        let checker = match self.re_evaluate_checker.take() {
            Some(c) if c.verify_state(&[], flag, mode) => c,
            _ => ReEvaluateChecker::new(&[], flag, mode),
        };
        let count = checker.count + 1;
        self.re_evaluate_checker = Some(ReEvaluateChecker { count, ..checker });
        self.changes_marked = self
            .partition_list
            .iter()
            .any(|&p| matches!(self.partitions[p].changed_status, 1..=3));
        // The stack: from the tail of the list to the head, thus the walk is in list order. A partition that did
        // not change since a solve with the same arguments stays out of the stack, and counts as incremental.
        let mut skipped = 0;
        let mut stack = Vec::with_capacity(self.partition_list.len());
        for &p in self.partition_list.iter().rev() {
            if count > 2 && self.changes_marked && self.unchanged_since_solve(p) {
                skipped += 1;
            } else {
                stack.push(p);
            }
        }
        stack.reverse();
        for &p in &stack {
            if !self.next_re_evaluate_type(p, mode) {
                self.partitions[p].last_command = 0;
            }
        }
        // The slot `configured` of the manager is the base function, thus the refresh always runs.
        self.update_cache(&stack, ManagerCall::RE_EVALUATE, FULL_MASK);
        // `Task_distributor<Re_evaluator>::execute_all`: the same loop as `evaluate`.
        self.assert_serial();
        let mut incremental = Vec::with_capacity(stack.len());
        for &p in &stack {
            incremental.push(self.re_evaluate_partition(p, flag, mode));
            if self.user_abort(false) {
                return EvaluationType::EvalAborted;
            }
        }
        // Manager byte +32 is 0 for the slice: each partition of the stack counts.
        let total = skipped + stack.len();
        let reused = skipped + incremental.iter().filter(|&&b| b).count();
        self.output_data(&stack);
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

    /// The solve of one partition in `re_evaluate`: the `Re_evaluator` task and `re_evaluate_compute` (0x64f940,
    /// notes section 26.1). The result is `true` if the partition used its plan again.
    ///
    /// # Panics
    ///
    /// Always at this time: the stages come with the tasks S.4 (the preparation and path A), K.4 (path B), L.3 to
    /// L.6 (the plan), S.2 (the compute), and S.3 (the statuses and `tidy_up`).
    pub fn re_evaluate_partition(&mut self, p: Id<Partition>, flag: bool, mode: SolvingMode) -> bool {
        let _ = (p, flag, mode);
        unimplemented!("the re-evaluation of a partition: the tasks S.4, K.4, L.3 to L.6, S.2, and S.3");
    }

    /// `DCM2_idim_sys_manager::partition()` (0x6ac5a0): the division of the main partition into its components.
    ///
    /// With an empty repartition stack and an empty main partition, the original only calls
    /// `update_partition_solve_sigs`, which gives no callback (notes section 110.3, step 1).
    ///
    /// # Panics
    ///
    /// In all other cases: the division moves the nodes into new partitions and changes the order of the lists.
    /// Task K.3 ports it.
    fn partition(&mut self) {
        let main = &self.partitions[self.main];
        let main_empty = [main.unknown, main.resolved, main.unresolved]
            .iter()
            .all(|&list| self.g_lists[list].is_empty())
            && self.d_lists[main.dimensions].is_empty();
        assert!(
            self.repartition.is_empty() && main_empty,
            "partition() with nodes in the main partition comes with task K.3"
        );
    }

    /// The solve of one partition: the `Evaluator` task and `DCM2_idimension_system::evaluate` (0x64f570, notes
    /// section 26.2).
    ///
    /// The steps: the preparation with the full path of `prepare(1)`, `resolve_geometries`, the initialise steps,
    /// the compute branch of option 17703, then `check_constraints_satisfied(2)`, `set_solved_statuses`,
    /// `position_soft_references`, `tidy_up`, and `reset_changed_status`.
    ///
    /// The compute branch (0x64f570, the decompiled lines 68 thru 109), with the step handlers of
    /// `evaluate_initialise`:
    ///
    /// - The pre-jiggle mode (option 17703 not 1, COMSOL 0): the state 5, `reset_for_compute(false)`, the jiggle of
    ///   the resolved and the unresolved list (1.0), `DCM2_dynamic_root_update_non_regenerated` on the d lists,
    ///   `compute_resolved(true, false, false)`, and `check_constraints_satisfied(1, false, +2813)`.
    /// - Then in all modes: the state 4, `reset_for_compute(false)`, slot 200 (`update_bounds`, empty) on the
    ///   geometry of the resolved list, and `compute_resolved(false, false, false)`.
    /// - The post mode (option 17703 = 1): `compute_jiggled_from_solved(false)` and
    ///   `set_failing_statuses_post_evaluate`.
    ///
    /// Then `check_constraints_satisfied(2, false, false)`, `set_solved_statuses`,
    /// `position_soft_references(0, null, true)`, and `tidy_up` with the last status 0 of the full path of `prepare`.
    /// The bytes +2805 = 0 and +2806 = 1, `reset_changed_status(false, false)`, the user abort test without a reset,
    /// and the byte +2786 = 1 end the solve. The manager byte +1120 = 0 has no reader in the port.
    ///
    /// Differences from section 26.1 of the notes (`re_evaluate_compute`): `evaluate` does not call
    /// `initialise_step_handlers` again in the branches, its pre-jiggle state is always 5, and it calls
    /// `reset_changed_status(false, false)`.
    ///
    /// # Panics
    ///
    /// At `resolve_geometries`: the plan comes with the tasks L.3 to L.6, and the compute with task S.2. A failed
    /// step calls `clean_up_abort`, which comes with task K.2.
    pub fn evaluate_partition(&mut self, p: Id<Partition>, mode: SolvingMode) {
        if !self.evaluate_prepare(p, mode as i32, &[]) {
            return;
        }
        self.resolve_geometries(p);
        if !self.evaluate_initialise(p, &[]) {
            return;
        }
        let post = !self.partitions[p].jiggle_mode;
        if !post {
            self.globals.apply_state = ApplyState(5);
            assert!(self.reset_for_compute(p, false), "clean_up_abort comes with task K.2");
            self.jiggle_resolved_list(p, 1.0);
            self.jiggle_unresolved_list(p, 1.0);
            self.dynamic_root_update_lists(p);
            assert!(
                self.compute_resolved(p, true, false, false),
                "clean_up_abort comes with task K.2"
            );
            let complete = self.partitions[p].compute_complete;
            self.check_constraints_satisfied(p, 1, false, complete);
        }
        self.globals.apply_state = ApplyState(4);
        let solved = self.reset_for_compute(p, false)
            && self.compute_resolved(p, false, false, false)
            && (!post || (self.compute_jiggled_from_solved(p, false) && self.set_failing_statuses_post_evaluate(p)));
        assert!(solved, "clean_up_abort comes with task K.2");
        self.check_constraints_satisfied(p, 2, false, false);
        let done = self.set_solved_statuses(p) && self.position_soft_references(p) && self.tidy_up(p, false);
        assert!(done, "clean_up_abort comes with task K.2");
        let partition = &mut self.partitions[p];
        partition.stale = false;
        partition.evaluated = true;
        self.reset_changed_status(p, false, false);
        self.user_abort(false);
        self.partitions[p].jiggle_mode = true;
    }

    /// `DCM2_idimension_system::compute_resolved(jiggled, incremental, steps_off)` (0x64c890, notes section 49): the
    /// compute walk of the plan. The result is `false` after a failure or a user abort.
    ///
    /// # Panics
    ///
    /// Always at this time: the compute walk comes with task S.2.
    pub fn compute_resolved(&mut self, p: Id<Partition>, jiggled: bool, incremental: bool, steps_off: bool) -> bool {
        let _ = (p, jiggled, incremental, steps_off);
        unimplemented!("compute_resolved comes with task S.2");
    }

    /// `DCM2_idimension_system::reset_for_compute(a1)` (0x638420): the reset of the statuses, of the geometry of
    /// the state, and of the roots before a compute. [`Self::reset_d_statuses`] is its d node part.
    ///
    /// # Panics
    ///
    /// Always at this time: the reset of the compute comes with task S.2.
    pub fn reset_for_compute(&mut self, p: Id<Partition>, a1: bool) -> bool {
        let _ = (p, a1);
        unimplemented!("reset_for_compute comes with task S.2");
    }

    /// `DCM2_idimension_system::resolve_geometries(n, list, 0, 0, 0)` (0x64f210, notes section 29): the plan.
    ///
    /// # Panics
    ///
    /// Always at this time: `prepare_for_resolve`, `resolve_more`, and the node resolve come with the tasks L.3 to
    /// L.6.
    pub fn resolve_geometries(&mut self, p: Id<Partition>) {
        let _ = p;
        unimplemented!("the plan of a partition: the tasks L.3 to L.6");
    }

    /// Make sure that the partitions run in series.
    ///
    /// # Panics
    ///
    /// If option 10400 (`FMULTITHREAD_PARTS_MODE`) is not 0: the parallel path comes with task B.8.
    fn assert_serial(&self) {
        assert_eq!(
            self.globals.options.get(keys::MULTITHREAD_PARTS_MODE),
            0,
            "the parallel solve of the partitions comes with task B.8"
        );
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
    fn the_stack_walks_the_partition_list_from_the_tail() {
        let mut s = system();
        let main = s.main;
        let p1 = s.partitions.insert(Partition::new(&mut s.g_lists, &mut s.d_lists));
        s.partition_list = vec![p1, main];
        assert_eq!(s.stack_partitions(), [main, p1]);
    }
}
