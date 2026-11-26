//! The manager of the dimension system: `DCM2_idim_sys_manager` and its caches.
//!
//! Units: `manager`, `man_*`, `idim_sys`, `par_idim_sys`, `globals`, `*_cache`, `update_cache_optimiser`,
//! `model_changes`, `*_observers`.
//!
//! `dimension_system` holds only a pointer to the manager. `dimension_system::evaluate` (0x3a9350)
//! writes the journal, then calls `DCM2_idim_sys_manager::evaluate` (0x69eb90). A `DCM2_pgm_itf`
//! at byte 344 of the manager globals can take the call in place of the manager.
//! `DCM2_profile_itf_impl::register_profile_manager` (0x80eb30) sets it.
//!
//! `DCM2_idim_sys_manager::evaluate_internal` (0x69e5a0) runs these stages:
//!
//! 1. Unlock and reset the solve statuses. Delete the checkers of `re_evaluate` and `dynamic_evaluate`.
//! 2. Do a check for a user abort (option 10040). Then divide the model into partitions:
//!    `DCM2_idim_sys_manager::partition` (0x6ac5a0, unit `man_part`). Then do the check again.
//! 3. Put the partitions on a stack: `stack_partitions` (0x68c2b0), or only the active partitions.
//! 4. Update the caches with one `Cache_updater` command for each partition: `update_cache` (0x69a3a0).
//! 5. Make one `Evaluator` command for each partition, and run them all with
//!    `DCM2_par_idim_sys::Task_distributor<Evaluator>::execute_all` (0x6a10d0). Refer to [`Command`].
//! 6. If all the commands are satisfactory, output the data: `output_data` (0x69ad10).
//!    It positions the geometries in the application with `App_outputter` commands.
//! 7. Compute the averages of the solve statuses, then lock them.
//!
//! The result is `DCM_FULL_EVAL` (0) if step 6 occurs. It is `DCM_EVAL_ABORTED` (3) after a user abort
//! or if the task distributor fails. Refer to [`dcm_types::enums::EvaluationType`].
//!
//! The options of these stages (measured in `DCM2_options::initialise_options`, 0x331230):
//!
//! - 10040, `FCALL_ABORT`, default false: the check for a user abort.
//! - 10400, `FMULTITHREAD_PARTS_MODE`, default 0: the selection of a parallel run. Refer to [`run_in_parallel`].
//! - 10440, `FDIRECTED_DISTANCE_MODE`, default true. `DCM2_idim_sys_manager::evaluate` sets it to false
//!   for the call if the option 1038100, `FX2D_BEHAVIOUR` (default false), is true.
//!
//! The library makes no thread. For a parallel run, it calls the application function
//! `DCM_run_multiple_tasks` through `DCM2_application_frustum::run_multiple_tasks` (0x54b850).
//! The application calls back `dimension_system::run_single_task` (0x3abc20) for each task.
//! If the application has no such function, the library runs the tasks itself, in the sequence of the stack.
//! `dynamic_evaluate_internal` (0x69d330) does not use the task distributor.

use d3u::maths;

/// Return `true` if the manager runs the commands of the partitions in parallel.
///
/// `DCM2_par_idim_sys::Evaluate_in_parallel_predicate::operator()` (0x796db0) reads the option 10400:
///
/// - 0 gives a serial run, and 1 gives a parallel run.
/// - Other values give a parallel run only if these conditions are all true: there is more than one
///   partition, the largest partition has more than 3 nodes, and it has less than 0.6 of all the nodes.
///
/// The size of a partition is the number of nodes in its two g_node lists (bytes 56 and 72). O(n).
#[must_use]
pub fn run_in_parallel(option_value: i32, partition_sizes: &[usize]) -> bool {
    match option_value {
        0 => false,
        1 => true,
        _ => {
            let largest = partition_sizes.iter().copied().max().unwrap_or(0);
            let total: usize = partition_sizes.iter().sum();
            // The original compares in f64: the cast keeps the same result.
            partition_sizes.len() > 1 && largest > 3 && (total as f64) * 0.6 > largest as f64
        }
    }
}

/// A command that the task distributor runs for one partition: `DCM2_idimension_system::Command`.
///
/// The vtable of each command has the destructors, `execute` (slot 2), and `abortable` (slot 3).
/// These classes derive from it (measured with `dcu2d_classes.json`):
///
/// - `Evaluator`: `execute` (0x64f910) calls `DCM2_idimension_system::evaluate` and always returns `true`.
///   `abortable` (0x651030) returns `true`.
/// - `Re_evaluator`: it calls the partition `re_evaluate`. Its `abortable` (0x651040) returns `true`.
/// - `Cache_updater` (0x6512d0) and `App_outputter` (0x634fe0): they use `Command::abortable` (0x651020),
///   which returns `false`.
/// - `Constraint_balance_calculator`: its `abortable` (0x651050) returns `true`.
pub trait Command {
    /// Run the command for its partition. Return `false` if the command failed.
    fn execute(&mut self) -> bool;

    /// Return `true` if a user abort can stop the command.
    fn abortable(&self) -> bool;
}

/// The resolutions of the manager: bytes 88, 96, and 104 of `DCM2_manager_globals`.
///
/// `dimension_system` gives the linear resolution 1e-8 and the size 1000.0 to the manager.
/// `DCM2_manager_globals::calculate_resolutions` (0x5a6910) makes the resolutions from these two values.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Resolutions {
    /// The linear resolution (byte 88). The solver compares the residual of a distance row with it.
    pub linear: f64,
    /// The angular resolution (byte 96): the linear resolution divided by the size.
    pub angular: f64,
    /// The relative tolerance (byte 104): `10 * f64::EPSILON`. The solver uses it as a floor of the step,
    /// of the pivot, and of the singular values.
    pub relative: f64,
}

impl Resolutions {
    /// The linear resolution that `dimension_system` gives to the manager.
    pub const DEFAULT_LINEAR: f64 = 1.0e-8;
    /// The size of the model that `dimension_system` gives to the manager.
    pub const DEFAULT_SIZE: f64 = 1000.0;
    /// The resolutions that `calculate_resolutions` uses for inputs outside the permitted ranges.
    /// They are the constant at 0xb98670.
    pub const FALLBACK: Self = Self {
        linear: 1.0e-8,
        angular: 1.0e-11,
        relative: 10.0 * f64::EPSILON,
    };

    /// Return `true` if the constructor of the globals accepts the two values.
    ///
    /// The linear resolution must be more than 1e-20 and less than 1e20. The size must be more
    /// than 1e-10 and less than 1e10. Each test is `comisd` with `jbe` to the fallback, and an
    /// unordered compare takes `jbe`. Thus a NaN value gives `false` (porting notes section 95.5).
    #[must_use]
    pub fn accepts(linear: f64, size: f64) -> bool {
        linear > 1.0e-20 && linear < 1.0e20 && size > 1.0e-10 && size < 1.0e10
    }

    /// Calculate the resolutions as the constructor `DCM2_manager_globals(app, lin, size)` (0x5a6ba0) does.
    /// The constructor has the calculation in its body. `calculate_resolutions` (0x5a6910) has the same rules.
    ///
    /// If [`Self::accepts`] gives `false`, the result is [`Self::FALLBACK`]. The globals then keep the
    /// requested pair at +112 (refer to [`Self::requested`]). If not, the angular resolution is
    /// `linear / size`. If that ratio is more than 0.1, the angular resolution is `sin(atan(ratio))`.
    #[must_use]
    pub fn calculate(linear: f64, size: f64) -> Self {
        if !Self::accepts(linear, size) {
            return Self::FALLBACK;
        }
        let ratio = linear / size;
        let angular = if ratio > 0.1 {
            maths::sin(maths::atan(ratio))
        } else {
            ratio
        };
        Self {
            linear,
            angular,
            relative: 10.0 * f64::EPSILON,
        }
    }

    /// Return the pair that the globals keep at +112: the requested values if the constructor used the
    /// fallback, or `None` (a null pointer) if it accepted them.
    #[must_use]
    pub fn requested(linear: f64, size: f64) -> Option<(f64, f64)> {
        (!Self::accepts(linear, size)).then_some((linear, size))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mode_two_needs_balanced_partitions() {
        assert!(!run_in_parallel(0, &[50, 50]));
        assert!(run_in_parallel(1, &[1]));
        assert!(run_in_parallel(2, &[5, 5]));
        assert!(!run_in_parallel(2, &[10]));
        assert!(!run_in_parallel(2, &[3, 3, 3]));
        // 0.6 * 10 = 6 is not more than the largest partition, 6.
        assert!(!run_in_parallel(2, &[6, 4]));
        assert!(run_in_parallel(2, &[5, 4, 1]));
    }

    #[test]
    fn default_resolutions_give_an_angular_resolution_of_1e_11() {
        let res = Resolutions::calculate(Resolutions::DEFAULT_LINEAR, Resolutions::DEFAULT_SIZE);
        assert_eq!(res.linear, 1.0e-8);
        assert_eq!(res.angular, 1.0e-8 / 1000.0);
        assert_eq!(res.relative.to_bits(), 0x3CE4_0000_0000_0000);
    }

    #[test]
    fn resolutions_outside_the_ranges_give_the_fallback() {
        assert_eq!(Resolutions::calculate(1.0e-20, 1000.0), Resolutions::FALLBACK);
        assert_eq!(Resolutions::calculate(1.0e-8, 1.0e10), Resolutions::FALLBACK);
        assert!(!Resolutions::accepts(f64::NAN, 1.0));
        assert!(!Resolutions::accepts(1.0e-8, f64::NAN));
        assert_eq!(Resolutions::calculate(f64::NAN, 1.0), Resolutions::FALLBACK);
        assert_eq!(
            Resolutions::calculate(1.0e-20, 1000.0).angular.to_bits(),
            0x3DA5_FD7F_E179_6495
        );
        assert_eq!(Resolutions::requested(1.0e-20, 1000.0), Some((1.0e-20, 1000.0)));
        assert_eq!(Resolutions::requested(1.0e-8, 1000.0), None);
        let large = Resolutions::calculate(1.0, 2.0);
        assert_eq!(large.angular, maths::sin(maths::atan(0.5)));
    }

    #[test]
    fn the_default_angular_resolution_has_the_bits_of_the_notes() {
        let res = Resolutions::calculate(Resolutions::DEFAULT_LINEAR, Resolutions::DEFAULT_SIZE);
        assert_eq!(res.angular.to_bits(), 0x3DA5_FD7F_E179_6496);
    }
}
