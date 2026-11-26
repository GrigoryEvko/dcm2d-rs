//! The manager of the dimension system: `DCM2_idim_sys_manager` and its caches.
//!
//! Units: `manager`, `man_*`, `idim_sys`, `par_idim_sys`, `globals`, `*_cache`, `update_cache_optimiser`,
//! `model_changes`, `*_observers`.
//!
//! `dimension_system` holds only a pointer to the manager. `dimension_system::evaluate` (0x3a9350)
//! writes the journal, then calls `DCM2_idim_sys_manager::evaluate` (0x69eb90). An object at byte 344
//! of the manager globals can take the call in place of the manager. Its class is not identified.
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
