//! The C functions of the version queries and the option queries: `DCM_get_version`, `DCM_get_behaviour_version`,
//! `DCM_set_behaviour_version`, `DCM_get_all_behaviour_versions`, `DCM_option_default`, and `DCM_option_state`. Refer
//! to `dcm_core::system::versions`.
//!
//! The original has no error path in these functions. On a failed system, each function writes nothing and gives the
//! value that its documentation names.

use core::ffi::c_int;

use dcm_core::system::System;
use dcm_core::system::versions::OptionQuery;
use dcm_types::enums::{BehaviourVersionResult, SetOptionReturn};
use dcm_types::ffi;

use crate::fatal;
use crate::frustum::CApp;
use crate::system::with_system;

/// Return the C struct of a version.
const fn info(version: [i32; 3]) -> ffi::DCM_version_info {
    ffi::DCM_version_info {
        major: version[0],
        minor: version[1],
        patch: version[2],
    }
}

/// `DCM_get_version(ds, version_info)` (0x39aa10): `dimension_system::get_version` (0x3b7500) writes {78, 3, 0}. The
/// original writes the struct with no check, thus a null pointer stops the process.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `version_info` must point to a writable `DCM_version_info`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_get_version(ds: *mut ffi::dimension_system, version_info: *mut ffi::DCM_version_info) {
    const NAME: &str = "DCM_get_version";
    let work = |system: &mut System<CApp>| {
        if version_info.is_null() {
            fatal(
                NAME,
                "the version pointer is null, and the original writes it with no check",
            );
        }
        // SAFETY: the pointer is not null, and the caller guarantees a writable struct.
        unsafe { version_info.write(info(system.version())) };
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, (), work) }
}

/// `DCM_get_behaviour_version(ds, version_info)` (0x39b280): `dimension_system::get_behaviour_version` (0x3b2bd0). A
/// null pointer gives `DCM_BEHAVIOUR_VERSION_INVALID_INPUT`. Else the function writes the current behaviour version and
/// gives `DCM_BEHAVIOUR_VERSION_SET`. A failed system gives `DCM_BEHAVIOUR_VERSION_INVALID_INPUT`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `version_info` null or a pointer to a writable `DCM_version_info`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_get_behaviour_version(
    ds: *mut ffi::dimension_system,
    version_info: *mut ffi::DCM_version_info,
) -> ffi::DCM_behaviour_version_result {
    let work = |system: &mut System<CApp>| {
        if version_info.is_null() {
            return BehaviourVersionResult::InvalidInput.into();
        }
        // SAFETY: the pointer is not null, and the caller guarantees a writable struct.
        unsafe { version_info.write(info(system.behaviour_version())) };
        BehaviourVersionResult::Set.into()
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe {
        with_system(
            ds,
            "DCM_get_behaviour_version",
            BehaviourVersionResult::InvalidInput.into(),
            work,
        )
    }
}

/// `DCM_set_behaviour_version(ds, version)` (0x39b270): `dimension_system::set_behaviour_version` (0x3b29e0). Refer to
/// `System::set_behaviour_version`. A failed system gives `DCM_BEHAVIOUR_VERSION_INVALID_INPUT`.
///
/// # Safety
///
/// `ds` must be a live system of this library.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_set_behaviour_version(
    ds: *mut ffi::dimension_system,
    version: ffi::DCM_version_info,
) -> ffi::DCM_behaviour_version_result {
    let work = |system: &mut System<CApp>| {
        system
            .set_behaviour_version([version.major, version.minor, version.patch])
            .into()
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe {
        with_system(
            ds,
            "DCM_set_behaviour_version",
            BehaviourVersionResult::InvalidInput.into(),
            work,
        )
    }
}

/// `DCM_get_all_behaviour_versions(ds, n, version_info)` (0x39b290): `dimension_system::get_all_behaviour_versions`
/// (0x3b2e00). The function copies the versions of `System::all_behaviour_versions` and gives their count. The
/// original copies with `memmove` and no check, thus a null pointer stops the process if the function copies one or
/// more versions. A failed system gives 0. O(n) in the versions.
///
/// # Safety
///
/// `ds` must be a live system of this library. `version_info` must have room for the versions that the function
/// copies: `n` structs for a positive `n`, and all versions for a negative `n`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_get_all_behaviour_versions(
    ds: *mut ffi::dimension_system,
    n: c_int,
    version_info: *mut ffi::DCM_version_info,
) -> c_int {
    const NAME: &str = "DCM_get_all_behaviour_versions";
    let work = |system: &mut System<CApp>| {
        let (copied, count) = system.all_behaviour_versions(n);
        if !copied.is_empty() && version_info.is_null() {
            fatal(
                NAME,
                "the version pointer is null, and the original copies into it with no check",
            );
        }
        for (index, &version) in copied.iter().enumerate() {
            // SAFETY: the pointer is not null, and the caller guarantees room for the copied versions.
            unsafe { version_info.add(index).write(info(version)) };
        }
        count
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, 0, work) }
}

/// The work of the two option queries for the option `key`: the journal lines (`dcm_core::journal::option_query`),
/// the value, and the code. The manager writes the value with no check, thus a null pointer stops the process. A
/// failed system gives `DCM_SET_OPT_ERROR`, the failure value of `DCM_set_option2`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `value` must point to a writable `int`.
unsafe fn option_query(
    ds: *mut ffi::dimension_system,
    name: &'static str,
    key: c_int,
    value: *mut c_int,
    query: impl FnOnce(&System<CApp>) -> OptionQuery,
) -> ffi::DCM_set_option_return {
    let work = |system: &mut System<CApp>| {
        if value.is_null() {
            fatal(
                name,
                "the value pointer is null, and the original writes it with no check",
            );
        }
        let ask = |s: &mut System<CApp>| {
            let result = query(s);
            (result.value, ffi::DCM_set_option_return::from(result.code).0)
        };
        let (written, code) = dcm_core::journal::option_query(system, name, key, value.addr(), ask);
        // SAFETY: the pointer is not null, and the caller guarantees a writable `int`.
        unsafe { value.write(written) };
        ffi::DCM_set_option_return(code)
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, name, SetOptionReturn::Error.into(), work) }
}

/// `DCM_option_state(ds, key, value)` (0x39af20): `dimension_system::option_state` (0x3b1320) calls the manager
/// (0x966f90). Refer to `System::option_state`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `value` must point to a writable `int`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_option_state(
    ds: *mut ffi::dimension_system,
    n: c_int,
    counts: *mut c_int,
) -> ffi::DCM_set_option_return {
    // SAFETY: the caller obeys the contract of the helper.
    unsafe { option_query(ds, "DCM_option_state", n, counts, |system| system.option_state(n)) }
}

/// `DCM_option_default(ds, key, value)` (0x39af30): `dimension_system::option_default` (0x3b14e0) calls the manager
/// (0x966ff0). Refer to `System::option_default`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `value` must point to a writable `int`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_option_default(
    ds: *mut ffi::dimension_system,
    n: c_int,
    counts: *mut c_int,
) -> ffi::DCM_set_option_return {
    // SAFETY: the caller obeys the contract of the helper.
    unsafe { option_query(ds, "DCM_option_default", n, counts, |system| system.option_default(n)) }
}
