//! The backdoors of the solve statuses and of the transformation achieved signature (task C.1fm):
//! `DCM2_used_num_occ`, `DCM2_used_lc_solving`, the five functions with a `D3U_string`, and
//! `DCM2_get_transformation_achieved_signature`. `dcm_core::system::solve_statuses` has their work.
//!
//! # The strings
//!
//! A `D3U_string` of the original has 24 bytes: the characters (+0, null or a buffer of `operator new[]` with a zero
//! byte after the characters), the length (+8), and the capacity (+16, the buffer size minus 1). The class has no
//! exported symbol. Thus an application gets its strings from `DCM2_get_internal_string` and gives them back to
//! `DCM2_erase_internal_string`, or it makes an empty string (24 zero bytes) itself.
//!
//! This library uses the layout of the original and the C allocator: `malloc` for the 24 bytes and for each buffer,
//! and `free` for each release. The `operator new` and `operator new[]` of libstdc++ also call `malloc`, thus a string
//! of the original allocator can also come to this library. A write (`assign`) is `D3U_string::operator=`
//! (0xb75640): a text longer than the capacity gets a new buffer of `8·(n/8) + 8` bytes, and the capacity becomes
//! `8·(n/8) + 7`. A shorter text uses the buffer again, and an empty text frees it.

use core::ffi::{c_char, c_int, c_void};

use dcm_core::system::solve_statuses::{Diff, diff, entry_name};

use crate::backdoors::on_system;
use crate::fatal;

unsafe extern "C" {
    fn malloc(size: usize) -> *mut c_void;
    fn free(pointer: *mut c_void);
}

/// A `D3U_string` of the original: 24 bytes.
#[repr(C)]
#[derive(Debug)]
pub struct D3uString {
    /// The characters (+0), with a zero byte after them, or null
    data: *mut c_char,
    /// The number of characters (+8)
    len: usize,
    /// The capacity (+16): the size of the buffer minus 1, or 0 with no buffer
    cap: usize,
}

/// Return the characters of a string. A null buffer gives no character. O(n).
///
/// # Safety
///
/// `s` must point to a live string with `len` readable bytes at `data` (or a null `data`).
unsafe fn text_of(s: *const D3uString) -> Vec<u8> {
    // SAFETY: the caller guarantees a live string.
    let s = unsafe { &*s };
    if s.data.is_null() {
        return Vec::new();
    }
    // SAFETY: the string has `len` characters at `data`.
    unsafe { core::slice::from_raw_parts(s.data.cast::<u8>(), s.len) }.to_vec()
}

/// `D3U_string::is_empty()` (0xb76d10): `true` for a null buffer or a first byte 0. O(1).
///
/// # Safety
///
/// `s` must point to a live string.
unsafe fn is_empty(s: *const D3uString) -> bool {
    // SAFETY: the caller guarantees a live string, and a buffer has at least the zero byte.
    unsafe { (*s).data.is_null() || *(*s).data == 0 }
}

/// `D3U_string::operator=` (0xb75640) with the characters `text`. O(n).
///
/// # Safety
///
/// `s` must point to a live, writable string whose buffer is null or memory of `malloc` with `cap + 1` bytes.
unsafe fn assign(s: *mut D3uString, text: &[u8]) {
    // SAFETY (of each access below): the caller guarantees a live, writable string with a buffer of `cap + 1` bytes.
    unsafe {
        let n = text.len();
        let s = &mut *s;
        if n > s.cap {
            let size = 8 * (n >> 3) + 8;
            let buffer = malloc(size).cast::<c_char>();
            if buffer.is_null() {
                fatal("D3U_string::operator=", "the allocation of the characters fails");
            }
            if !s.data.is_null() {
                free(s.data.cast());
            }
            s.data = buffer;
            s.cap = size - 1;
        } else if n == 0 {
            if !s.data.is_null() {
                free(s.data.cast());
            }
            s.data = core::ptr::null_mut();
            s.len = 0;
            s.cap = 0;
            return;
        }
        s.len = n;
        core::ptr::copy_nonoverlapping(text.as_ptr(), s.data.cast::<u8>(), n);
        *s.data.add(n) = 0;
    }
}

/// Stop the process if a reference argument is null: the original reads it with no check.
fn non_null<T>(name: &str, pointer: *const T) {
    if pointer.is_null() {
        fatal(
            name,
            "a reference argument is null, and the original reads it with no check",
        );
    }
}

/// `DCM2_used_num_occ(ds)` (0x2aeb90): `true` if a solve made a numerical node with a constraint correction. A null
/// object gives `false`.
///
/// # Safety
///
/// `ds` must be null or an object of a constructor of this library.
#[unsafe(export_name = "_Z17DCM2_used_num_occPv")]
pub unsafe extern "C" fn used_num_occ(ds: *mut c_void) -> bool {
    // SAFETY: the caller obeys the contract.
    unsafe { on_system(ds, "DCM2_used_num_occ", false, |s| s.used_num_occ()) }
}

/// `DCM2_used_lc_solving(ds)` (0x2aec00): `true` if a last chance solve of the last solve solved records. A null
/// object gives `false`.
///
/// # Safety
///
/// `ds` must be null or an object of a constructor of this library.
#[unsafe(export_name = "_Z20DCM2_used_lc_solvingPv")]
pub unsafe extern "C" fn used_lc_solving(ds: *mut c_void) -> bool {
    // SAFETY: the caller obeys the contract.
    unsafe { on_system(ds, "DCM2_used_lc_solving", false, |s| s.used_lc_solving()) }
}

/// `DCM2_get_internal_string()` (0x2b0e70): a new empty string (24 bytes of `malloc`, all 0).
#[unsafe(export_name = "_Z24DCM2_get_internal_stringv")]
pub extern "C" fn get_internal_string() -> *mut D3uString {
    // SAFETY: `malloc` has no precondition.
    let s = unsafe { malloc(core::mem::size_of::<D3uString>()) }.cast::<D3uString>();
    if s.is_null() {
        fatal("DCM2_get_internal_string", "the allocation of the string fails");
    }
    // SAFETY: the memory is new, aligned for a pointer, and has 24 bytes.
    unsafe {
        s.write(D3uString {
            data: core::ptr::null_mut(),
            len: 0,
            cap: 0,
        });
    }
    s
}

/// `DCM2_erase_internal_string(s)` (0x2b0ea0): free the characters and the string. A null string does nothing.
///
/// # Safety
///
/// `s` must be null or a string of [`get_internal_string`] that is not erased.
#[unsafe(export_name = "_Z26DCM2_erase_internal_stringP10D3U_string")]
pub unsafe extern "C" fn erase_internal_string(s: *mut D3uString) {
    if s.is_null() {
        return;
    }
    // SAFETY: the caller guarantees a live string of `malloc`, whose buffer is null or memory of `malloc`.
    unsafe {
        if !(*s).data.is_null() {
            free((*s).data.cast());
        }
        free(s.cast());
    }
}

/// `DCM2_solve_statuses_output(ds, s)` (0x2b0ed0): the text of the master solve statuses replaces `s`. The result is
/// 1, or 0 for a null object.
///
/// # Safety
///
/// `ds` must be null or an object of a constructor of this library, and `s` a live string (refer to the module
/// documentation).
#[unsafe(export_name = "_Z26DCM2_solve_statuses_outputPvR10D3U_string")]
pub unsafe extern "C" fn solve_statuses_output(ds: *mut c_void, s: *mut D3uString) -> c_int {
    const NAME: &str = "DCM2_solve_statuses_output";
    // SAFETY: the caller obeys the contract.
    unsafe {
        on_system(ds, NAME, 0, |system| {
            non_null(NAME, s);
            assign(s, system.solve_statuses_output().as_bytes());
            1
        })
    }
}

/// `DCM2_solve_statuses_entry_string(ds, i, s)` (0x2b0ff0): the name of the entry i (1 thru 31) replaces `s`, and the
/// result is 1. Each other i gives 0 and no change. A null object gives 0.
///
/// # Safety
///
/// `ds` must be null or an object of a constructor of this library, and `s` a live string (refer to the module
/// documentation).
#[unsafe(export_name = "_Z32DCM2_solve_statuses_entry_stringPviR10D3U_string")]
pub unsafe extern "C" fn solve_statuses_entry_string(ds: *mut c_void, i: c_int, s: *mut D3uString) -> c_int {
    const NAME: &str = "DCM2_solve_statuses_entry_string";
    // SAFETY: the caller obeys the contract.
    unsafe {
        on_system(ds, NAME, 0, |_| match entry_name(i) {
            Some(name) => {
                non_null(NAME, s);
                assign(s, name.as_bytes());
                1
            }
            None => 0,
        })
    }
}

/// `DCM2_diff_solve_statuses(ds, s1, s2, &count, positions, msg, delta)` (0x2b0f50): the compare of the values of two
/// texts of the statuses ([`diff`]). `count` gets the number of the different positions, and `positions` gets them
/// in descending order. An empty `delta` gets the text of the differences, and an empty `msg` gets the message when
/// a position is different. The result is 0 (the same values) or 1, or 0 for a null object.
///
/// # Safety
///
/// `ds` must be null or an object of a constructor of this library, the four strings live strings (refer to the
/// module documentation), `count` writable, and `positions` writable for each position that is different (a maximum
/// of 23).
#[unsafe(export_name = "_Z24DCM2_diff_solve_statusesPvRK10D3U_stringS2_PiS3_RS0_S4_")]
pub unsafe extern "C" fn diff_solve_statuses(
    ds: *mut c_void,
    s1: *const D3uString,
    s2: *const D3uString,
    count: *mut c_int,
    positions: *mut c_int,
    msg: *mut D3uString,
    delta: *mut D3uString,
) -> c_int {
    const NAME: &str = "DCM2_diff_solve_statuses";
    // SAFETY: the caller obeys the contract.
    unsafe {
        on_system(ds, NAME, 0, |_| {
            for s in [s1, s2, msg.cast_const(), delta.cast_const()] {
                non_null(NAME, s);
            }
            let Diff {
                result,
                positions: found,
                message,
                delta: text,
            } = diff(&text_of(s1), &text_of(s2), is_empty(msg), is_empty(delta));
            if !count.is_null() {
                *count = 0;
            }
            if !found.is_empty() {
                non_null(NAME, positions);
                core::ptr::copy_nonoverlapping(found.as_ptr(), positions, found.len());
            }
            non_null(NAME, count);
            *count = c_int::try_from(found.len()).unwrap_or(c_int::MAX);
            if let Some(text) = text {
                assign(delta, text.as_bytes());
            }
            if let Some(text) = message {
                assign(msg, text.as_bytes());
            }
            result
        })
    }
}

/// `DCM2_get_transformation_achieved_signature(ds, &first, &count, values)` (0x2b3590): the first value (1), the
/// count of the values of the last drag, and a maximum of 512 values (1 for a node at its requested transform, else
/// 0). The call takes a journal line number and writes the comment `Backdoor call`. A null object writes nothing.
///
/// # Safety
///
/// `ds` must be null or an object of a constructor of this library, `first` and `count` writable, and `values`
/// writable for the count (a maximum of 512).
#[unsafe(export_name = "_Z42DCM2_get_transformation_achieved_signaturePvPiS0_S0_")]
pub unsafe extern "C" fn get_transformation_achieved_signature(
    ds: *mut c_void,
    first: *mut c_int,
    count: *mut c_int,
    values: *mut c_int,
) {
    const NAME: &str = "DCM2_get_transformation_achieved_signature";
    // SAFETY: the caller obeys the contract.
    unsafe {
        on_system(ds, NAME, (), |s| {
            let (f, n, shown) = s.transformation_achieved_signature();
            non_null(NAME, first);
            non_null(NAME, count);
            *first = f;
            *count = n;
            if !shown.is_empty() {
                non_null(NAME, values);
                core::ptr::copy_nonoverlapping(shown.as_ptr(), values, shown.len());
            }
        });
    }
}
