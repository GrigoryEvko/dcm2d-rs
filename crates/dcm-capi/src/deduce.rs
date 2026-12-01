//! The C functions of the deduce of constraints: `DCM_deduce_constraints0` thru `DCM_deduce_constraints4`.
//!
//! Each function is a thunk of the original (0x39b2d0 thru 0x39b310) to `dimension_system::deduce_constraints`
//! (0x3b3810, 0x3b3a00, 0x3b3c20, 0x3b3e60, and 0x3b40d0), which writes the journal lines and calls the manager. Refer
//! to the module `deduce` of the core. Each g node is read with no check in the original, thus a null or a dead g
//! node stops the process.

use core::ffi::c_int;

use dcm_core::system::System;
use dcm_types::ffi;

use crate::edit::g_node;
use crate::frustum::CApp;
use crate::system::with_system;

/// The result of a call on a failed system: no constraint.
const FAILED: c_int = 0;

/// `DCM_deduce_constraints0(ds, linear, angular, type)` (0x39b2d0): `DCM2_idim_sys_manager::deduce_constraints`
/// (0x6967f0). Refer to `System::deduce_constraints` of the core.
///
/// # Safety
///
/// `ds` must be a live system of this library.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_deduce_constraints0(
    ds: *mut ffi::dimension_system,
    value1: f64,
    value2: f64,
    d_type: ffi::DCM_d_type,
) -> c_int {
    const NAME: &str = "DCM_deduce_constraints0";
    let work = |system: &mut System<CApp>| system.deduce_constraints(value1, value2, d_type.0);
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, FAILED, work) }
}

/// `DCM_deduce_constraints1(ds, linear, angular, type, gn)` (0x39b2e0): `deduce_constraints_on_1` of the manager
/// (0x696900). Refer to `System::deduce_constraints_on_1` of the core.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `gn` a live g node of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_deduce_constraints1(
    ds: *mut ffi::dimension_system,
    value1: f64,
    value2: f64,
    d_type: ffi::DCM_d_type,
    gn: *mut ffi::g_node,
) -> c_int {
    const NAME: &str = "DCM_deduce_constraints1";
    let work = |system: &mut System<CApp>| {
        let g = g_node(system, NAME, gn);
        system.deduce_constraints_on_1(value1, value2, d_type.0, g)
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, FAILED, work) }
}

/// `DCM_deduce_constraints2(ds, linear, angular, type, gn1, gn2)` (0x39b2f0): `deduce_constraints_on_2` of the
/// manager (0x696a20). Refer to `System::deduce_constraints_on_2` of the core.
///
/// # Safety
///
/// `ds` must be a live system of this library, and each g node a live g node of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_deduce_constraints2(
    ds: *mut ffi::dimension_system,
    value1: f64,
    value2: f64,
    d_type: ffi::DCM_d_type,
    gn1: *mut ffi::g_node,
    gn2: *mut ffi::g_node,
) -> c_int {
    const NAME: &str = "DCM_deduce_constraints2";
    let work = |system: &mut System<CApp>| {
        let (g1, g2) = (g_node(system, NAME, gn1), g_node(system, NAME, gn2));
        system.deduce_constraints_on_2(value1, value2, d_type.0, g1, g2)
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, FAILED, work) }
}

/// `DCM_deduce_constraints3(ds, linear, angular, type, gn1, gn2, gn3)` (0x39b300): `deduce_constraints_on_3` of the
/// manager (0x696c50). Refer to `System::deduce_constraints_on_3` of the core.
///
/// # Safety
///
/// `ds` must be a live system of this library, and each g node a live g node of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_deduce_constraints3(
    ds: *mut ffi::dimension_system,
    value1: f64,
    value2: f64,
    d_type: ffi::DCM_d_type,
    gn1: *mut ffi::g_node,
    gn2: *mut ffi::g_node,
    gn3: *mut ffi::g_node,
) -> c_int {
    const NAME: &str = "DCM_deduce_constraints3";
    let work = |system: &mut System<CApp>| {
        let g = [gn1, gn2, gn3].map(|gn| g_node(system, NAME, gn));
        system.deduce_constraints_on_3(value1, value2, d_type.0, g)
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, FAILED, work) }
}

/// `DCM_deduce_constraints4(ds, linear, angular, type, gn1, gn2, gn3, gn4)` (0x39b310): `deduce_constraints_on_4` of
/// the manager (0x696df0). Refer to `System::deduce_constraints_on_4` of the core.
///
/// # Safety
///
/// `ds` must be a live system of this library, and each g node a live g node of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_deduce_constraints4(
    ds: *mut ffi::dimension_system,
    value1: f64,
    value2: f64,
    d_type: ffi::DCM_d_type,
    gn1: *mut ffi::g_node,
    gn2: *mut ffi::g_node,
    gn3: *mut ffi::g_node,
    gn4: *mut ffi::g_node,
) -> c_int {
    const NAME: &str = "DCM_deduce_constraints4";
    let work = |system: &mut System<CApp>| {
        let g = [gn1, gn2, gn3, gn4].map(|gn| g_node(system, NAME, gn));
        system.deduce_constraints_on_4(value1, value2, d_type.0, g)
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, FAILED, work) }
}
