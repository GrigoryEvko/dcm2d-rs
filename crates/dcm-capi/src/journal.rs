//! The C functions of the journal: `DCM_journal`, `DCM_journal2`, and `DCM_journal_by_name`. Refer to
//! `dcm_core::journal` for the open, the lines, and the close.
//!
//! `DCM_journal_by_ptr` and the three `DCM_debug_xmit` functions are stubs: the journal of a `DCM2_file` and the
//! transmit writer have no port (task B.7, part b).

use core::ffi::{CStr, c_char, c_int, c_uint};

use dcm_core::journal;
use dcm_core::system::System;
use dcm_types::ffi;

use crate::frustum::CApp;
use crate::system::with_system;

/// `DCM_journal(ds)` (0x39b230): `dimension_system::journal("dcm.jou")` (0x3b2670). The result is 1 if the call
/// opens the journal, and 0 if it closes the journal.
///
/// # Safety
///
/// `ds` must be a live system of this library.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_journal(ds: *mut ffi::dimension_system) -> c_int {
    let work = |system: &mut System<CApp>| c_int::from(journal::journal(system, c"dcm.jou"));
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, "DCM_journal", 0, work) }
}

/// `DCM_journal2(ds, name)` (0x39b240): `dimension_system::journal(name)` (0x3b2670). A null name stops the
/// process, because the original reads it with no check.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `text` a zero-terminated text.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_journal2(ds: *mut ffi::dimension_system, text: *const c_char) -> c_int {
    const NAME: &str = "DCM_journal2";
    if text.is_null() {
        crate::fatal(NAME, "the name is null, and the original reads it with no check");
    }
    // SAFETY: the caller guarantees a zero-terminated text, and it is not null.
    let name = unsafe { CStr::from_ptr(text) };
    let work = |system: &mut System<CApp>| c_int::from(journal::journal(system, name));
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, 0, work) }
}

/// `DCM_journal_by_name(ds, name, options, n)` (0x39b250): `dimension_system::journal_by_name` (0x3b1fb0). The
/// result is 1 if the options have `DCM_JOU_OPT_ON`. A null name closes the journal.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `text` null or a zero-terminated text.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_journal_by_name(
    ds: *mut ffi::dimension_system,
    text: *const c_char,
    n1: c_uint,
    n2: c_int,
) -> c_int {
    // SAFETY: the caller guarantees null or a zero-terminated text.
    let name = (!text.is_null()).then(|| unsafe { CStr::from_ptr(text) });
    let work = |system: &mut System<CApp>| c_int::from(journal::journal_by_name(system, name, n1, n2));
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, "DCM_journal_by_name", 0, work) }
}
