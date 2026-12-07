//! The task distributor of the solves: `DCM2_par_idim_sys::Task_distributor` with its tasks (`Idim_sys_task`), the
//! task manager (`DCM2_task_manager`), and `DCM_run_single_task` (task B.8).
//!
//! `evaluate_internal` (0x69e5a0) and `re_evaluate_internal` (0x69f3e0) make one command for each partition of the
//! stack (an `Evaluator` or a `Re_evaluator`) and give the commands to `Task_distributor::execute_all` (0x6a10d0 and
//! 0x6a1660), with the byte +24 set. The predicate of option 10400 (`FMULTITHREAD_PARTS_MODE`, 0x796db0) selects the
//! serial or the parallel path:
//!
//! - Serial: the commands run in index order, each with an abort test without a reset after it. An abort stops the
//!   loop, and the result is `false`.
//! - Parallel (`execute_in_parallel`, 0x6a0c40 and 0x6a11d0): the library makes one task for each command, with the
//!   status 0, and calls `run_multiple_tasks` of the application (`DCM2_task_manager::call_frustum`, 0xaeb470). During
//!   the callback, the application runs tasks with `DCM_run_single_task` (`dimension_system::run_single_task`,
//!   0x3abc20, and `DCM2_idim_sys_manager::run_single_task`, 0x693c90), in its own order. For the results 2 and 3, the
//!   library then runs each task in index order. With the byte +24, the result is `false` if a task has the status 3
//!   or 5.
//!
//! The parallel path has no abort test between the tasks that the library runs: measured in api 2479, where three
//! partitions with option 10400 = 1 give no `abort_dcm` between the tasks, and in the scenarios
//! `cb_tasks_not_implemented` and `cb_tasks_unregistered`. Each `DCM_run_single_task` of the application tests for an
//! abort with a reset before its task (the slot 0 of the vtable of the task manager at 0xd9a138 is 0xaeb410).
//!
//! The port gives the application a [`TaskSet`] that holds the system as a raw pointer. The application calls
//! [`TaskSet::run`] from its callback, while the core waits in the callback. The core holds no reference into the
//! system during the callback: the manager frame keeps only the raw pointer, and the adapter of the application gives
//! the callback a reference to the application, which is in its own allocation (refer to
//! [`crate::frustum_adapter::AppFrustum`]). Thus each task takes the system as `&mut` for its run. The task set runs
//! one task at a time, and only on the thread of the solve, because the system has no locks.

use core::cell::{Cell, RefCell};
use std::thread::ThreadId;

use dcm_frustum::app::{Application, TaskSet};
use dcm_types::enums::{FOutcome, TaskOutcome};

use super::System;
use crate::frustum_adapter::AppFrustum;
use crate::model::list::nodes_of;
use crate::options::keys;

/// The status of a task (`D3U_task` +8). The constructor writes [`TaskStatus::New`].
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum TaskStatus {
    /// 0: the task did not run
    New,
    /// 1: the command of the task runs
    Running,
    /// 2: the command of the task ran
    Done,
    /// 3: the task found an abort request, and its command did not run
    Aborted,
    /// 5: `DCM_run_single_task` found an abort request (`DCM2_task_manager::abort_needed`, 0xaeb410)
    AbortNeeded,
}

/// The task set of one parallel run: the system, the command of the partitions, and the status of each task.
struct Tasks<'a, F, C> {
    /// The system of the solve. The manager frame that made the set does not use the system during the callback.
    system: *mut System<F>,
    /// The command of the task with an index: `Evaluator::execute` (0x64f910) or `Re_evaluator::execute` (0x6501f0)
    /// for the partition with that index in the stack
    command: RefCell<&'a mut C>,
    /// The status of each task
    statuses: RefCell<Vec<TaskStatus>>,
    /// The thread of the solve
    thread: ThreadId,
    /// `true` while a task of `run` runs
    running: Cell<bool>,
}

// SAFETY: `count` reads only the length of the statuses, which does not change after the constructor. `run` stops with
// a panic on each thread other than the thread of the solve before it reads a field or the system. Thus the fields
// and the system are used only on the thread that owns them.
unsafe impl<F, C> Sync for Tasks<'_, F, C> {}

/// Clear the flag of a running task at the end of `run`, also when the task stops with a panic.
struct RunningGuard<'a>(&'a Cell<bool>);

impl Drop for RunningGuard<'_> {
    fn drop(&mut self) {
        self.0.set(false);
    }
}

impl<F: Application, C: FnMut(&mut System<F>, usize)> Tasks<'_, F, C> {
    /// `Idim_sys_task::execute` (0x796d60) of the task `index`: the commands of `evaluate` and `re_evaluate` are
    /// abortable (0x651030, 0x651040). Thus a task with the status 5 gets the status 3 and does not run. Each other
    /// task gets the status 1, runs its command, and gets the status 2. A task that ran can run again.
    fn execute(&self, system: &mut System<F>, index: usize) {
        {
            let mut statuses = self.statuses.borrow_mut();
            if statuses[index] == TaskStatus::AbortNeeded {
                statuses[index] = TaskStatus::Aborted;
                return;
            }
            statuses[index] = TaskStatus::Running;
        }
        (self.command.borrow_mut())(system, index);
        self.statuses.borrow_mut()[index] = TaskStatus::Done;
    }
}

impl<F: Application, C: FnMut(&mut System<F>, usize)> TaskSet for Tasks<'_, F, C> {
    fn count(&self) -> usize {
        self.statuses.borrow().len()
    }

    /// `DCM_run_single_task(ds, tasks, index)`: the journal line of `dimension_system::run_single_task` (0x3abc20),
    /// then `DCM2_idim_sys_manager::run_single_task` (0x693c90). The abort test with a reset
    /// (`DCM2_task_manager::abort_needed`, 0xaeb410) comes first, also for an index out of the range, and an abort
    /// request gives the task the status 5. An index out of the range gives `DCM_TASK_OUTCOME_INVALID`. Else the task
    /// runs, and the result is `DCM_TASK_OUTCOME_OK`, also for a task that did not run because of an abort.
    ///
    /// # Panics
    ///
    /// On a thread other than the thread of the solve, and during a different task of the set: the port runs one task
    /// at a time on the thread of the solve. For an abort request with an index out of the range: the original throws
    /// `std::out_of_range` (`vector::_M_range_check`).
    fn run(&self, index: i32) -> TaskOutcome {
        assert!(
            std::thread::current().id() == self.thread,
            "DCM_run_single_task (0x3abc20) on a thread other than the thread of the solve: the port runs the tasks of a \
             parallel solve only on that thread"
        );
        assert!(
            !self.running.replace(true),
            "DCM_run_single_task (0x3abc20) during a different task of the same set: the port runs one task at a time"
        );
        let _running = RunningGuard(&self.running);
        // SAFETY: the manager frame that made the set waits in the callback of the application, and it holds no
        // reference into the system (refer to the module documentation). No other task runs (the flag above), and
        // this is the thread of the solve. Thus this is the only reference to the system until the end of the task.
        let system = unsafe { &mut *self.system };
        // The two lines `( %tasks index )` and `( %tasks index ) : DCM_task_outcome`, with the address of the task set
        // (refer to `AppFrustum::run_multiple_tasks_at`).
        let address = std::ptr::from_ref(self).addr();
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.pointer(address).int(index);
        };
        crate::journal::api_call(
            system,
            "DCM_run_single_task",
            write,
            |system| {
                // The lines of the task start with the tag `[ %tasks : index ]` (`set_current_task`, 0xb6c370).
                let journaller = system.app.journaller().clone();
                journaller.with_file(|f| f.set_current_task(Some((address, index))));
                let outcome = self.run_task(system, index);
                journaller.with_file(|f| f.set_current_task(None));
                outcome
            },
            |l, &outcome| {
                write(l);
                l.returning();
                let value = outcome as i32;
                l.enumeration(dcm_types::texts::DCM_task_outcome(value), value);
            },
        )
    }
}

impl<F: Application, C: FnMut(&mut System<F>, usize)> Tasks<'_, F, C> {
    /// The work of `DCM2_idim_sys_manager::run_single_task` (0x693c90) for the task `index`: refer to
    /// [`TaskSet::run`].
    ///
    /// # Panics
    ///
    /// For an abort request with an index out of the range: the original throws `std::out_of_range`.
    fn run_task(&self, system: &mut System<F>, index: i32) -> TaskOutcome {
        let count = self.count();
        let slot = usize::try_from(index).ok().filter(|&slot| slot < count);
        if system.user_abort(true) {
            let Some(slot) = slot else {
                panic!(
                    "DCM2_idim_sys_manager::run_single_task (0x693c90): an abort request for the task {index} of \
                     {count} tasks, where the original throws std::out_of_range"
                );
            };
            self.statuses.borrow_mut()[slot] = TaskStatus::AbortNeeded;
        }
        let Some(slot) = slot else {
            return TaskOutcome::Invalid;
        };
        self.execute(system, slot);
        // The original reads each geometry with no cache at once, thus the reads of the task come before its return
        // to the application.
        system.send_frustum_reads();
        TaskOutcome::Ok
    }
}

impl<F: Application> System<F> {
    /// `Evaluate_in_parallel_predicate::operator()` (0x796db0) for the partitions `stack`: the rule of
    /// [`crate::manager::run_in_parallel`] with the option 10400 and the number of g nodes of each partition in its
    /// lists +56 and +72 (the unknown and the resolved list). O(n) in the nodes of the stack.
    #[must_use]
    pub fn evaluate_in_parallel(&self, stack: &[super::Id<super::Partition>]) -> bool {
        let mode = self.globals.options.get(keys::MULTITHREAD_PARTS_MODE);
        if matches!(mode, 0 | 1) {
            return mode == 1;
        }
        let sizes: Vec<usize> = stack
            .iter()
            .map(|&p| {
                let partition = &self.partitions[p];
                [partition.unknown, partition.resolved]
                    .into_iter()
                    .map(|list| nodes_of(&self.g_nodes, &self.g_lists, list).len())
                    .sum()
            })
            .collect();
        crate::manager::run_in_parallel(mode, &sizes)
    }

    /// `Task_distributor<C>::execute_all` (0x6a10d0 for `Evaluator`, 0x6a1660 for `Re_evaluator`) with the byte +24
    /// set, for one command for each partition of `stack`. `command(system, index)` runs the command of the partition
    /// `stack[index]`. The result is `false` after an abort. O(n) in the partitions, plus the commands.
    ///
    /// An empty stack runs nothing and asks nothing. Else the predicate ([`Self::evaluate_in_parallel`]) selects the
    /// serial path, with the abort test without a reset after each command, or the parallel path of
    /// [`Self::execute_in_parallel`].
    pub(crate) fn execute_all<C: FnMut(&mut Self, usize)>(
        &mut self,
        stack: &[super::Id<super::Partition>],
        mut command: C,
    ) -> bool {
        if stack.is_empty() {
            return true;
        }
        if self.evaluate_in_parallel(stack) {
            return self.execute_in_parallel(stack.len(), &mut command);
        }
        for index in 0..stack.len() {
            command(self, index);
            if self.user_abort(false) {
                return false;
            }
        }
        true
    }

    /// `Task_distributor<C>::execute_in_parallel` (0x6a0c40 and 0x6a11d0) with the byte +24 set, for `count` tasks.
    ///
    /// The callback `run_multiple_tasks` gets the application pointer of the system and the task set. The application
    /// runs tasks with [`TaskSet::run`] during the callback. For the results 2 (`DCM_F_OUTCOME_NOT_IMPLEMENTED`) and 3
    /// (`DCM_F_OUTCOME_NOT_REGISTERED`), the library runs each task in index order, with no abort test, also a task
    /// that the application ran. The results 0 and 1 run nothing more, and a task that the application did not run
    /// keeps the status 0. The result is `false` if a task has the status 3 or 5. O(n) in the tasks, plus the
    /// commands.
    fn execute_in_parallel<C: FnMut(&mut Self, usize)>(&mut self, count: usize, command: &mut C) -> bool {
        let ds = self.ds_app;
        let this: *mut Self = self;
        let tasks = Tasks {
            system: this,
            command: RefCell::new(command),
            statuses: RefCell::new(vec![TaskStatus::New; count]),
            thread: std::thread::current().id(),
            running: Cell::new(false),
        };
        // SAFETY: `this` is the live system of this call, and this frame makes no reference into it until the
        // callback returns. The adapter has no mutable reference during the call.
        let outcome = unsafe { AppFrustum::run_multiple_tasks_at(&raw const (*this).app, ds, &tasks) };
        if matches!(outcome, FOutcome::NotImplemented | FOutcome::NotRegistered) {
            for index in 0..count {
                tasks.execute(self, index);
            }
        }
        !tasks
            .statuses
            .into_inner()
            .iter()
            .any(|status| matches!(status, TaskStatus::Aborted | TaskStatus::AbortNeeded))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::test_app::TestApp;
    use dcm_types::AppPtr;

    /// A system with the application pointer 77 and option 10400 set to `mode`.
    fn system(mode: i32) -> System<TestApp> {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.ds_app = AppPtr::from_addr(77);
        s.globals.options.set_key(keys::MULTITHREAD_PARTS_MODE, mode, || false);
        s
    }

    /// Run `execute_all` on `n` copies of the main partition. Each command records its index in the log of the
    /// application. The result is the result of `execute_all` and the log.
    fn run(s: &mut System<TestApp>, n: usize) -> (bool, Vec<String>) {
        let stack = vec![s.main; n];
        let done = s.execute_all(&stack, |s, index| s.app.record(format!("command({index})")));
        (done, s.app.take_log())
    }

    #[test]
    fn the_serial_path_tests_for_an_abort_after_each_command() {
        let mut s = system(0);
        assert_eq!(
            run(&mut s, 2),
            (true, vec!["command(0)".to_owned(), "command(1)".to_owned()])
        );
        s.globals.options.set_key(keys::CALL_ABORT, 1, || false);
        s.app.abort_answer = true;
        assert_eq!(
            run(&mut s, 2),
            (false, vec!["command(0)".to_owned(), "abort_dcm(77)".to_owned()])
        );
        assert_eq!(run(&mut s, 0), (true, Vec::new()));
    }

    #[test]
    fn the_library_runs_the_tasks_when_the_application_has_no_function() {
        let mut s = system(1);
        s.globals.options.set_key(keys::CALL_ABORT, 1, || false);
        let (done, log) = run(&mut s, 3);
        assert!(done);
        assert_eq!(log, ["command(0)", "command(1)", "command(2)"]);
    }

    #[test]
    fn the_application_runs_the_tasks_in_its_order() {
        let mut s = system(1);
        s.app.task_runs = Some(vec![2, 0, 7, -1]);
        let (done, log) = run(&mut s, 3);
        assert!(done);
        assert_eq!(
            log,
            [
                "run_multiple_tasks(77, 3)",
                "command(2)",
                "task(2) = 0",
                "command(0)",
                "task(0) = 0",
                "task(7) = 1",
                "task(-1) = 1"
            ]
        );
    }

    #[test]
    fn an_abort_in_a_task_of_the_application_stops_the_solve() {
        let mut s = system(1);
        s.globals.options.set_key(keys::CALL_ABORT, 1, || false);
        s.app.abort_answer = true;
        s.app.task_runs = Some(vec![1]);
        let (done, log) = run(&mut s, 2);
        assert!(!done);
        assert_eq!(log, ["run_multiple_tasks(77, 2)", "abort_dcm(77)", "task(1) = 0"]);
        s.app.task_runs = Some(vec![5]);
        let stop = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| run(&mut s, 2)));
        assert!(stop.is_err());
    }

    #[test]
    fn the_size_rule_selects_the_path_for_other_modes() {
        let s = system(2);
        assert!(!s.evaluate_in_parallel(&[s.main]));
        assert!(!s.evaluate_in_parallel(&[s.main, s.main]));
        assert!(!system(0).evaluate_in_parallel(&[s.main, s.main]));
        assert!(system(1).evaluate_in_parallel(&[s.main]));
    }
}
