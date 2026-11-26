//! The manager layer of a solve: `DCM2_idim_sys_manager` (notes sections 25, 75, 97.1, and 110.3).
//!
//! The manager makes a stack of the partitions, refreshes the caches of each partition, solves each partition, and
//! then sends the output of each partition. The three walks use the same stack, thus the same order.

use dcm_types::enums::{EvaluationType, SolvingMode};

use dcm_frustum::app::Application;

use super::refresh::ManagerCall;
use super::{Partition, System};
use crate::model::arena::Id;
use crate::options::keys;

/// The mask of `update_cache` in `evaluate_internal` and `re_evaluate_internal`: all four parts of the refresh.
const FULL_MASK: u32 = 15;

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
        self.pgm_solve_iteration = 1;
        self.evaluate_internal(mode)
    }

    /// `evaluate_internal(0, null, 0, null, mode, true)` (0x69e5a0).
    ///
    /// The steps that give no callback and that the slice does not read are not here: the check of the flags,
    /// the unlock and the reset of the solve statuses (task K.2), and the delete of the two checkers (task K.4).
    fn evaluate_internal(&mut self, mode: SolvingMode) -> EvaluationType {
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

    /// `DCM2_idim_sys_manager::partition()` (0x6ac5a0): the division of the main partition into its components.
    ///
    /// The port at this time keeps all nodes in the main partition. Task K.3 ports this function.
    fn partition(&mut self) {
        debug_assert_eq!(self.partition_list, [self.main], "task K.3 adds the other partitions");
    }

    /// The solve of one partition: the `Evaluator` task and `DCM2_idimension_system::evaluate` (0x64f570, notes
    /// section 26.2).
    ///
    /// # Panics
    ///
    /// Always at this time: the stages come with the tasks S.4 (the preparation), L.3 to L.6 (the plan), S.2 (the
    /// compute), and S.3 (the statuses and `tidy_up`).
    pub fn evaluate_partition(&mut self, p: Id<Partition>, mode: SolvingMode) {
        let _ = (p, mode);
        unimplemented!("the solve of a partition: the tasks S.4, L.3 to L.6, S.2, and S.3");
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
        assert_eq!(s.pgm_solve_iteration, 1);
        assert_eq!(s.app.take_log(), ["abort_dcm(77)"]);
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
