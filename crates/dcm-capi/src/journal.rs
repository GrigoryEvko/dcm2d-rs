//! The C functions of the journal: `DCM_journal`, `DCM_journal2`, `DCM_journal_by_name`, and `DCM_journal_by_ptr`.
//! Refer to `dcm_core::journal` for the open, the lines, and the close.
//!
//! The three functions `DCM_debug_xmit`, `DCM_debug_xmit_opts`, and `DCM_debug_xmit_opts2` write the transmit file
//! (refer to `dcm_core::journal_xmit`). The open of the journal on a `DCM2_file` (`DCM_journal_by_ptr` with
//! `DCM_JOU_OPT_ON`) stops in the core (task B.7, part b).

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

/// `DCM_journal_by_ptr(ds, file, options, n)` (0x39b260): `dimension_system::journal_by_ptr` (0x3b22d0). Refer to
/// `journal::journal_by_ptr` of the core. The lines write the `FILE *` at +0 of the file object. The original reads it
/// with no check, thus a null file object stops the process. The open of the journal on a file object stops in the
/// core (task B.7, part b).
///
/// # Safety
///
/// `ds` must be a live system of this library, and `file` a file object of the original library (its first field is a
/// `FILE *`) or null.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_journal_by_ptr(
    ds: *mut ffi::dimension_system,
    file: *mut ffi::DCM2_file,
    n1: c_uint,
    n2: c_int,
) -> c_int {
    if file.is_null() {
        crate::fatal(
            "DCM_journal_by_ptr",
            "the file object is null, and the original reads its FILE * with no check",
        );
    }
    // SAFETY: the caller guarantees a file object whose first field is a `FILE *`.
    let stream = unsafe { file.cast::<usize>().read_unaligned() };
    let work = |system: &mut System<CApp>| c_int::from(journal::journal_by_ptr(system, stream, n1, n2));
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, "DCM_journal_by_ptr", 0, work) }
}

/// The work of the three transmit functions: `dimension_system::debug_xmit(name, n, flush)` (0x3b0c20). A null name
/// stops the process, because the original reads it with no check.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `text` a zero-terminated text.
unsafe fn debug_xmit(ds: *mut ffi::dimension_system, name: &str, text: *const c_char, n: c_int, flush: c_int) -> c_int {
    if text.is_null() {
        crate::fatal(name, "the name is null, and the original reads it with no check");
    }
    // SAFETY: the caller guarantees a zero-terminated text, and it is not null.
    let file = unsafe { CStr::from_ptr(text) };
    let work = |system: &mut System<CApp>| c_int::from(journal::debug_xmit(system, file, n, flush));
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, name, 0, work) }
}

/// `DCM_debug_xmit(ds)` (0x39b1f0): `dimension_system::debug_xmit("dcmdebug.xmt", 10, 1)` (0x3b0c20). The result is
/// the result of the writer, also if the file does not open (refer to `dcm_core::journal_xmit::debug_xmit`).
///
/// # Safety
///
/// `ds` must be a live system of this library.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_debug_xmit(ds: *mut ffi::dimension_system) -> c_int {
    // SAFETY: the caller guarantees that `ds` is a live system of this library, and the name is a constant.
    unsafe { debug_xmit(ds, "DCM_debug_xmit", c"dcmdebug.xmt".as_ptr(), 10, 1) }
}

/// `DCM_debug_xmit_opts(ds, name, n)` (0x39b210): `dimension_system::debug_xmit(name, n, 1)` (0x3b0c20).
///
/// # Safety
///
/// `ds` must be a live system of this library, and `text` a zero-terminated text.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_debug_xmit_opts(ds: *mut ffi::dimension_system, text: *const c_char, n: c_int) -> c_int {
    // SAFETY: the caller guarantees a live system and a zero-terminated text.
    unsafe { debug_xmit(ds, "DCM_debug_xmit_opts", text, n, 1) }
}

/// `DCM_debug_xmit_opts2(ds, name, n1, n2)` (0x39b220): `dimension_system::debug_xmit(name, n1, n2)` (0x3b0c20). The
/// writer
/// flushes the file after each line if `n2` is not 0.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `text` a zero-terminated text.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_debug_xmit_opts2(
    ds: *mut ffi::dimension_system,
    text: *const c_char,
    n1: c_int,
    n2: c_int,
) -> c_int {
    // SAFETY: the caller guarantees a live system and a zero-terminated text.
    unsafe { debug_xmit(ds, "DCM_debug_xmit_opts2", text, n1, n2) }
}
