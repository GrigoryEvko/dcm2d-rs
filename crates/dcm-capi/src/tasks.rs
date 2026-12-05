//! `DCM_run_single_task` and the task set that [`crate::frustum::CApp`] gives to `DCM_run_multiple_tasks` (tasks
//! CB.X6 and B.8).
//!
//! In the parallel mode of option 10400 (`FMULTITHREAD_PARTS_MODE`), the core asks the application to run one task for
//! each partition. The application calls `DCM_run_single_task(ds, tasks, n)` for each task, from its callback, and the
//! function runs the task of the core (refer to `dcm_core::system::tasks`). The task can stop with a panic of the core,
//! which must not go through the C frame of the application. Thus the function keeps the panic, gives
//! `DCM_TASK_OUTCOME_INVALID`, and runs no more task of the set. `CApp::run_multiple_tasks` continues the panic after
//! the callback returns, and the C function of the system catches it.

use core::ffi::{c_int, c_void};
use std::any::Any;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::Mutex;

use dcm_frustum::app::TaskSet;
use dcm_types::AppPtr;
use dcm_types::ffi;

use crate::app_pointer::ApplicationPointerScope;

/// The C form of a task set of the core: the `void *` argument of `DCM_run_multiple_tasks`.
pub struct CTasks<'a> {
    /// The tasks of the core
    tasks: &'a dyn TaskSet,
    /// The application pointer of the system: `dimension_system::run_single_task` (0x3abc20) sets
    /// `DCM_application_pointer` to it during the task (`DCM2_app_ptr_handler`)
    ds_app: AppPtr,
    /// The panic of the first task that stopped with a panic
    panic: Mutex<Option<Box<dyn Any + Send>>>,
}

impl core::fmt::Debug for CTasks<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("CTasks")
            .field("count", &self.tasks.count())
            .field("ds_app", &self.ds_app)
            .finish_non_exhaustive()
    }
}

impl<'a> CTasks<'a> {
    /// Make the C form of the task set `tasks` of the system with the application pointer `ds_app`.
    #[must_use]
    pub const fn new(tasks: &'a dyn TaskSet, ds_app: AppPtr) -> Self {
        Self {
            tasks,
            ds_app,
            panic: Mutex::new(None),
        }
    }

    /// Return the number of tasks as a C `int`. A number that is too large for an `int` gives `INT_MAX`.
    #[must_use]
    pub fn count(&self) -> c_int {
        c_int::try_from(self.tasks.count()).unwrap_or(c_int::MAX)
    }

    /// Return the panic of the task that stopped, and clear it. After a panic, the set runs no more task.
    #[must_use]
    pub fn take_panic(&self) -> Option<Box<dyn Any + Send>> {
        self.panic
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .take()
    }

    /// Return the pointer that the application gives back to `DCM_run_single_task`.
    #[must_use]
    pub fn as_ptr(&self) -> *mut c_void {
        core::ptr::from_ref(self).cast_mut().cast()
    }

    /// Run the task `n`, or give `DCM_TASK_OUTCOME_INVALID` after a panic of a task of the set. A new panic goes into
    /// the set.
    fn run(&self, n: c_int) -> ffi::DCM_task_outcome {
        let invalid = ffi::DCM_task_outcome::DCM_TASK_OUTCOME_INVALID;
        let lock = || self.panic.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        if lock().is_some() {
            return invalid;
        }
        // The lock is free during the task: the core stops a task inside a task, and a task of a different thread,
        // with a panic before it uses the system.
        let _scope = ApplicationPointerScope::enter(self.ds_app.as_raw());
        match catch_unwind(AssertUnwindSafe(|| self.tasks.run(n))) {
            Ok(outcome) => ffi::DCM_task_outcome(outcome as i32),
            Err(payload) => {
                lock().get_or_insert(payload);
                invalid
            }
        }
    }
}

/// `DCM_run_single_task(ds, tasks, n)` (`dimension_system::run_single_task`, 0x3abc20): run the task `n` of the task
/// set that the library gave to `DCM_run_multiple_tasks`. Refer to `dcm_core::system::tasks`.
///
/// The function uses the task set, which holds its system, and it does not read `ds`: the system is in the call of the
/// solve. A null `tasks` gives `DCM_TASK_OUTCOME_INVALID` (0x693c90), with no journal line. After a panic of a task of
/// the set, the result is `DCM_TASK_OUTCOME_INVALID` and no task runs.
///
/// # Safety
///
/// `tasks` must be null or the pointer that the library gave to the `DCM_run_multiple_tasks` call that is in progress,
/// as for the original.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_run_single_task(
    ds: *mut ffi::dimension_system,
    tasks: *mut c_void,
    n: c_int,
) -> ffi::DCM_task_outcome {
    let _ = ds;
    if tasks.is_null() {
        return ffi::DCM_task_outcome::DCM_TASK_OUTCOME_INVALID;
    }
    // SAFETY: the caller gives the pointer of the live `CTasks` of the call in progress, which `CApp` keeps on its
    // stack until the callback returns.
    let set = unsafe { &*tasks.cast::<CTasks<'_>>() };
    set.run(n)
}

#[cfg(test)]
mod tests {
    use super::*;
    use dcm_types::enums::TaskOutcome;

    /// A set of two tasks that records the last run and stops with a panic for the task 1.
    #[derive(Default)]
    struct Two {
        /// The index of the last run
        last: Mutex<Option<i32>>,
    }

    impl TaskSet for Two {
        fn count(&self) -> usize {
            2
        }

        fn run(&self, index: i32) -> TaskOutcome {
            *self.last.lock().expect("no other test thread") = Some(index);
            assert!(index != 1, "the task 1 stops");
            if index == 0 {
                TaskOutcome::Ok
            } else {
                TaskOutcome::Invalid
            }
        }
    }

    #[test]
    fn run_single_task_runs_the_task_and_keeps_a_panic() {
        let two = Two::default();
        let set = CTasks::new(&two, AppPtr::NULL);
        assert_eq!(set.count(), 2);
        // SAFETY: the pointer is the pointer of a live `CTasks`, and a null pointer is permitted.
        let run = |tasks: *mut c_void, n| unsafe { DCM_run_single_task(core::ptr::null_mut(), tasks, n) };
        let ok = ffi::DCM_task_outcome::DCM_TASK_OUTCOME_OK;
        let invalid = ffi::DCM_task_outcome::DCM_TASK_OUTCOME_INVALID;
        assert_eq!(run(set.as_ptr(), 0), ok);
        assert_eq!(run(set.as_ptr(), 5), invalid);
        assert_eq!(run(core::ptr::null_mut(), 0), invalid);
        assert!(set.take_panic().is_none());
        assert_eq!(run(set.as_ptr(), 1), invalid);
        assert_eq!(run(set.as_ptr(), 0), invalid);
        assert_eq!(*two.last.lock().expect("no other test thread"), Some(1));
        assert!(set.take_panic().is_some());
    }
}
