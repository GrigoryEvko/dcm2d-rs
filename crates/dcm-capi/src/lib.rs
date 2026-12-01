//! The C interface of the 2D DCM library.
//!
//! This library exports the `DCM_*` functions of the original library, with the same names,
//! arguments, return types, and enum values. `include/dcm.h` declares them for C.
//!
//! Each of the 211 C functions has an implementation. A function that has no implementation is a stub in
//! `src/generated/stubs.rs`. A stub writes
//! its name to the standard error stream and stops the process. Thus no stub can give an
//! incorrect result. To implement a function, write it in a different module of this crate.
//! Then, run `cargo xtask gen`: the generator removes the stub of each function that another
//! module defines.
//!
//! The Linux build of the original library also exports the variable `DCM_application_pointer`.
//! This library exports it too, in `src/generated/globals.rs`.
//!
//! Two functions of the original library are not in this interface: `DCM2_license` and
//! `DCM2_file_construct_full`. Refer to `spec/capi.json` for the reasons.
//!
//! # The implemented functions
//!
//! The functions of the first solves and of COMSOL 6.4 call the core (`dcm-core`) with no logic of the solver here:
//!
//! - [`system`]: the constructors, `DCM_delete_dimension_system`, `DCM_register_frustum_functions`,
//!   `DCM_enquire_frustum_functions`, and the backdoor `DCM2_set_all_numerical`. A `dimension_system *` is an object
//!   of 8 bytes with a pointer to the inner system, as in the original. Thus the C++ methods of `dcm-cpp` use the same
//!   objects.
//! - [`edit`]: `DCM_add_g`, `DCM_add_d`, `DCM_add_r`, and `DCM_fix`
//! - [`solve`]: `DCM_evaluate`, `DCM_re_evaluate`, `DCM_reset`, `DCM_undo_evaluation`, and `DCM_dynamic_evaluateg`
//! - [`query`]: `DCM_status_g`, `DCM_status_d`, `DCM_status_r`, `DCM_set_option`, and `DCM_set_option2`.
//! - [`balance`]: the constraint balance, `DCM_constraint_balance`.
//! - [`accessors`]: the application pointers of the nodes and the evaluation types, `DCM_application_*_pointer`,
//!   `DCM_change_*_pointer`, and `DCM_last_evaluation_type*`.
//! - [`versions`]: the version queries and the option queries, `DCM_get_version`, `DCM_get_behaviour_version`,
//!   `DCM_set_behaviour_version`, `DCM_get_all_behaviour_versions`, `DCM_option_default`, and `DCM_option_state`.
//! - [`walks`]: the walks from one node to the nodes that it uses, `DCM_get_X_of_Y`, and the lists of the nodes,
//!   `DCM_list_X_nodes`.
//! - [`labels`]: the text labels `DCM_set_*_label`, the resets `DCM_reset_*`, and the change marks `DCM_changed_*`.
//! - [`journal`]: the journal file, `DCM_journal`, `DCM_journal2`, and `DCM_journal_by_name`.
//!
//! [`frustum`] calls the callbacks of the application, and [`handles`] gives the C pointers of the nodes.
//!
//! # Failures and stops
//!
//! A panic of the core does not go through a C frame. The system becomes failed: the function gives the value of
//! the error path of the original, and the system does no more work (refer to [`system`]).
//!
//! The library stops the process with a message on the standard error stream in these conditions:
//!
//! - A stub runs.
//! - The application gives a value that the port cannot use: a null system, a pointer that is not a live node of the
//!   system, or a C enum value with no path in the port. The original reads such a value with no check.
//! - The application calls a system during a call of the same system, for example from a callback.
//! - The library must call a callback that has no function and no default.

pub mod accessors;
pub mod app_pointer;
pub mod autoconstrain;
pub mod autodimension;
pub mod balance;
pub mod conics;
pub mod curves;
pub mod deduce;
pub mod dimension_enquiries;
pub mod edit;
pub mod enquiries;
pub mod equations;
pub mod frustum;
#[path = "generated/globals.rs"]
pub mod globals;
pub mod handles;
pub mod journal;
pub mod labels;
pub mod offsets;
pub mod patterns;
pub mod query;
pub mod solve;
pub mod solve_lists;
pub mod solve_values;
#[path = "generated/stubs.rs"]
pub mod stubs;
pub mod system;
pub mod tasks;
pub mod transforms;
pub mod versions;
pub mod walks;

/// Write the name of a function with no implementation, and stop the process.
///
/// Each C function has an implementation, thus `src/generated/stubs.rs` has no stub that calls this function. The
/// generator (`cargo xtask gen`) writes a call to it for each function of `spec/capi.json` that has no implementation.
#[cold]
#[inline(never)]
#[allow(
    dead_code,
    reason = "the generated stubs call it when a function of spec/capi.json has no implementation"
)]
pub(crate) fn not_implemented(name: &str) -> ! {
    eprintln!("dcm-capi: the function {name} has no implementation yet. The process stops.");
    std::process::abort()
}

/// Write the name of a function and the cause of a stop, and stop the process. Refer to the stops in the crate
/// documentation.
#[cold]
#[inline(never)]
pub(crate) fn fatal(name: &str, cause: &str) -> ! {
    eprintln!("dcm-capi: {name}: {cause}. The process stops.");
    std::process::abort()
}
