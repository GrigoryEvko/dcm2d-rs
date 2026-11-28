//! `DCM_run_single_task` and the task set that [`crate::frustum::CApp`] gives to `DCM_run_multiple_tasks` (task
//! CB.X6).
//!
//! In the parallel mode of option 10400 (`FMULTITHREAD_PARTS_MODE`), the core asks the application to run one task for
//! each partition. The application calls `DCM_run_single_task(ds, tasks, n)` for each task, from its callback. The
//! port has no parallel solve (task B.8), thus this function runs no task: it keeps the request, and
//! `CApp::run_multiple_tasks` stops the solve with a panic after the callback returns. The panic does not go through
//! the C frame of the application, thus the C function of the system catches it, and the process continues.

use core::cell::Cell;
use core::ffi::{c_int, c_void};

use dcm_frustum::app::TaskSet;
use dcm_types::ffi;

/// The C form of a task set of the core: the `void *` argument of `DCM_run_multiple_tasks`.
pub struct CTasks<'a> {
    /// The tasks of the core
    tasks: &'a dyn TaskSet,
    /// The index of the first task that the application asked for
    requested: Cell<Option<c_int>>,
}

impl core::fmt::Debug for CTasks<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("CTasks")
            .field("count", &self.tasks.count())
            .field("requested", &self.requested.get())
            .finish()
    }
}

impl<'a> CTasks<'a> {
    /// Make the C form of the task set `tasks`, with no request.
    #[must_use]
    pub const fn new(tasks: &'a dyn TaskSet) -> Self {
        Self {
            tasks,
            requested: Cell::new(None),
        }
    }

    /// Return the number of tasks as a C `int`. A number that is too large for an `int` gives `INT_MAX`.
    #[must_use]
    pub fn count(&self) -> c_int {
        c_int::try_from(self.tasks.count()).unwrap_or(c_int::MAX)
    }

    /// Return the index of the first task that the application asked for with `DCM_run_single_task`, or `None`.
    #[must_use]
    pub fn requested(&self) -> Option<c_int> {
        self.requested.get()
    }

    /// Return the pointer that the application gives back to `DCM_run_single_task`.
    #[must_use]
    pub fn as_ptr(&self) -> *mut c_void {
        core::ptr::from_ref(self).cast_mut().cast()
    }
}

/// `DCM_run_single_task(ds, tasks, n)` (`dimension_system::run_single_task`, 0x3abc20): run the task `n` of the task
/// set that the library gave to `DCM_run_multiple_tasks`.
///
/// The port runs no task (task B.8). The function keeps the index of the first request and gives
/// `DCM_TASK_OUTCOME_INVALID`. It does not use the system, because the solve of the system is in progress. A null
/// `tasks` also gives `DCM_TASK_OUTCOME_INVALID`.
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
    if !tasks.is_null() {
        // SAFETY: the caller gives the pointer of the live `CTasks` of the call in progress, which `CApp` keeps on its
        // stack until the callback returns. The function only reads and sets a `Cell`.
        let set = unsafe { &*tasks.cast::<CTasks<'_>>() };
        if set.requested.get().is_none() {
            set.requested.set(Some(n));
        }
    }
    ffi::DCM_task_outcome::DCM_TASK_OUTCOME_INVALID
}

#[cfg(test)]
mod tests {
    use super::*;
    use dcm_types::enums::TaskOutcome;

    /// A set of two tasks that must not run.
    struct Two;

    impl TaskSet for Two {
        fn count(&self) -> usize {
            2
        }

        fn run(&self, _: usize) -> TaskOutcome {
            unreachable!("DCM_run_single_task runs no task")
        }
    }

    #[test]
    fn run_single_task_keeps_the_first_request_and_runs_no_task() {
        let set = CTasks::new(&Two);
        assert_eq!((set.count(), set.requested()), (2, None));
        // SAFETY: the pointer is the pointer of a live `CTasks`, and a null pointer is permitted.
        let results = unsafe {
            [
                DCM_run_single_task(core::ptr::null_mut(), set.as_ptr(), 1),
                DCM_run_single_task(core::ptr::null_mut(), set.as_ptr(), 0),
                DCM_run_single_task(core::ptr::null_mut(), core::ptr::null_mut(), 0),
            ]
        };
        assert!(
            results
                .iter()
                .all(|&r| r == ffi::DCM_task_outcome::DCM_TASK_OUTCOME_INVALID)
        );
        assert_eq!(set.requested(), Some(1));
    }
}
