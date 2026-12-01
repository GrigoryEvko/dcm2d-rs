//! The auto-dimension: `DCM_add_autodimension_mask`, `DCM_autodimension`, and `DCM_autodimension2` (task C.1ff).
//!
//! Each C function of the original is a thunk to a method of `dimension_system`, and the method calls the manager.
//! The methods write their journal lines (0x3b33d0, 0x3b3080, 0x3b3200), which have no port: they take their line
//! number in `with_system`, and they stop the process if the journal is open.

use core::ffi::c_int;

use dcm_core::system::System;
use dcm_core::system::autodim::{ABORTED, MaskRequest};
use dcm_types::ffi;

use crate::edit::g_node;
use crate::fatal;
use crate::frustum::CApp;
use crate::solve::elements;
use crate::system::with_system;

/// The result of an auto-dimension on a failed system: `DCM_AUTODIM_ABORTED`.
const FAILED: ffi::DCM_autodim_status = ffi::DCM_autodim_status(ABORTED);

/// `DCM_add_autodimension_mask(ds, g_type1, g_type2, d_type, option, n, gns1, gns2, values, gn)` (0x39b2c0):
/// `dimension_system::add_autodimension_mask` (0x3b33d0) calls `DCM2_idim_sys_manager::add_autodimension_mask`
/// (0x6966f0). Refer to `System::add_autodimension_mask` of the core.
///
/// The two arrays have `n` g nodes each if `n` is more than 0. `values` is the vector of a directed type (two
/// doubles), and `gn` its line. The functions of the original read the arrays and the vector only where they need
/// them, thus the port reads an array only if it is not null, and the vector only if it is not null.
///
/// # Safety
///
/// `ds` must be a live system of this library. A list that is not null must have `n` live g nodes of the system,
/// `values` must be null or point to two readable doubles, and `gn` must be null or a live g node of the system.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_add_autodimension_mask(
    ds: *mut ffi::dimension_system,
    autodim_g_type1: ffi::DCM_autodim_g_type,
    autodim_g_type2: ffi::DCM_autodim_g_type,
    autodim_d_type: ffi::DCM_autodim_d_type,
    autodim_mask_option: ffi::DCM_autodim_mask_option,
    n: c_int,
    gns1: *mut *mut ffi::g_node,
    gns2: *mut *mut ffi::g_node,
    values: *mut f64,
    gn: *mut ffi::g_node,
) {
    const NAME: &str = "DCM_add_autodimension_mask";
    let work = |system: &mut System<CApp>| {
        let list = |gns: *mut *mut ffi::g_node| {
            if gns.is_null() {
                return Vec::new();
            }
            // SAFETY: the caller guarantees `n` readable pointers at a list that is not null.
            let pointers = unsafe { elements(NAME, "g nodes", gns, n) };
            pointers.iter().map(|&pointer| g_node(system, NAME, pointer)).collect()
        };
        let vector = if values.is_null() {
            None
        } else {
            // SAFETY: the caller guarantees two readable doubles at `values`.
            Some(unsafe { values.cast::<[f64; 2]>().read_unaligned() })
        };
        let request = MaskRequest {
            g_type1: autodim_g_type1.0,
            g_type2: autodim_g_type2.0,
            d_type: autodim_d_type.0,
            option: autodim_mask_option.0,
            n,
            nodes1: list(gns1),
            nodes2: list(gns2),
            vector,
            line: (!gn.is_null()).then(|| g_node(system, NAME, gn)),
        };
        system.add_autodimension_mask(&request);
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, (), work) }
}

/// `DCM_autodimension(ds)` (0x39b2a0): `dimension_system::autodimension()` (0x3b3080) calls
/// `DCM2_idim_sys_manager::autodimension(false)` (0x698e30). Refer to `System::autodimension` of the core.
///
/// # Safety
///
/// `ds` must be a live system of this library.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_autodimension(ds: *mut ffi::dimension_system) -> ffi::DCM_autodim_status {
    let work = |system: &mut System<CApp>| ffi::DCM_autodim_status(system.autodimension(false));
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, "DCM_autodimension", FAILED, work) }
}

/// `DCM_autodimension2(ds, options)` (0x39b2b0): `dimension_system::autodimension(options)` (0x3b3200) calls
/// `DCM2_idim_sys_manager::autodimension(options)` (0x6990a0), which calls `autodimension(block)` with `block` true if
/// the second value of the options (`DCM_autodim_block_singular`) is 1. The version (the first value) has no effect.
/// The method reads the two values with no check, thus a null pointer stops the process.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `options` must point to a readable `DCM_autodim_options`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_autodimension2(
    ds: *mut ffi::dimension_system,
    autodim_options: *mut ffi::DCM_autodim_options,
) -> ffi::DCM_autodim_status {
    const NAME: &str = "DCM_autodimension2";
    let work = |system: &mut System<CApp>| {
        if autodim_options.is_null() {
            fatal(NAME, "the options are null, and the original reads them with no check");
        }
        // SAFETY: the pointer is not null, and the caller guarantees a readable `DCM_autodim_options`: the version at
        // the offset 0 and the `DCM_autodim_block_singular` at the offset 4, two C `int` values (0x3b3200 reads them
        // at these offsets).
        let [_version, block] = unsafe { autodim_options.cast::<[c_int; 2]>().read_unaligned() };
        ffi::DCM_autodim_status(system.autodimension(block == 1))
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, FAILED, work) }
}
