//! The C interface of the 2D DCM library.
//!
//! This library exports the `DCM_*` functions of the original library, with the same names,
//! arguments, return types, and enum values. `include/dcm.h` declares them for C.
//!
//! Each function that has no implementation is a stub in `src/generated/stubs.rs`. A stub writes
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

pub mod app_pointer;
#[path = "generated/globals.rs"]
pub mod globals;
#[path = "generated/stubs.rs"]
pub mod stubs;

/// Write the name of a function with no implementation, and stop the process.
#[cold]
#[inline(never)]
pub(crate) fn not_implemented(name: &str) -> ! {
    eprintln!("dcm-capi: the function {name} has no implementation yet. The process stops.");
    std::process::abort()
}
