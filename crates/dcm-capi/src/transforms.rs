//! The C functions of the transform enquiries (`DCM_enquire_transform`, `DCM_enquire_transform2`,
//! `DCM_enquire_transform_from_initial`, and `DCM_enquire_transform_from_initial2`) and of the pattern values
//! (`DCM_pattern_value` and `DCM_pattern_2d_value`). Refer to `dcm_core::system::transform_enquiry`.
//!
//! Each transform enquiry writes the matrix and each value only for a pointer that is not null, and the result bits
//! depend on the pointers. A failed system gives 0 and writes no output.

use core::ffi::c_int;

use dcm_core::system::System;
use dcm_core::system::transform_enquiry::TransformEnquiry;
use dcm_types::ffi;

use crate::edit::g_node;
use crate::fatal;
use crate::frustum::CApp;
use crate::system::with_system;

/// The work of the four C functions: the enquiry of the core for the g node `gn`, then the writes of the outputs that
/// are not null.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `gn` a live g node of it. `mat` must be null or point to three
/// writable rows of three values, and each value pointer must be null or writable.
unsafe fn enquire(
    ds: *mut ffi::dimension_system,
    name: &str,
    gn: *mut ffi::g_node,
    mat: *mut [f64; 3],
    values: [*mut f64; 4],
    from_initial: bool,
) -> c_int {
    let work = |system: &mut System<CApp>| {
        if gn.is_null() {
            fatal(name, "the g node is null, and the original reads it with no check");
        }
        let g = g_node(system, name, gn);
        let asked = values.map(|value| !value.is_null());
        let TransformEnquiry {
            flags,
            matrix,
            values: written,
        } = if from_initial {
            system.enquire_transform_from_initial(g, asked)
        } else {
            system.enquire_transform(g, asked)
        };
        if !mat.is_null() {
            // SAFETY: the caller guarantees three writable rows of three values at `mat`.
            unsafe { mat.cast::<[[f64; 3]; 3]>().write_unaligned(matrix) };
        }
        for (pointer, value) in values.into_iter().zip(written) {
            // SAFETY: the caller guarantees that a value pointer that is not null is writable.
            if let Some(out) = unsafe { pointer.as_mut() } {
                *out = value;
            }
        }
        flags
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, name, 0, work) }
}

/// `DCM_enquire_transform(ds, gn, mat, &v1, &v2, &v3)` (0x39a930): `dimension_system::transform(gn, mat, v1, v2, v3,
/// null)` (0x3a4b00). Refer to `System::enquire_transform` of the core.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `gn` a live g node of it. `mat` must be null or point to three
/// writable rows of three values, and each value pointer must be null or writable.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_enquire_transform(
    ds: *mut ffi::dimension_system,
    gn: *mut ffi::g_node,
    mat: *mut [f64; 3],
    values1: *mut f64,
    values2: *mut f64,
    values3: *mut f64,
) -> c_int {
    let values = [values1, values2, values3, core::ptr::null_mut()];
    // SAFETY: the caller obeys the contract of the function.
    unsafe { enquire(ds, "DCM_enquire_transform", gn, mat, values, false) }
}

/// `DCM_enquire_transform2(ds, gn, mat, &v1, &v2, &v3, &v4)` (0x39a950): `dimension_system::transform` (0x3a4b00).
///
/// # Safety
///
/// `ds` must be a live system of this library, and `gn` a live g node of it. `mat` must be null or point to three
/// writable rows of three values, and each value pointer must be null or writable.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_enquire_transform2(
    ds: *mut ffi::dimension_system,
    gn: *mut ffi::g_node,
    mat: *mut [f64; 3],
    values1: *mut f64,
    values2: *mut f64,
    values3: *mut f64,
    values4: *mut f64,
) -> c_int {
    let values = [values1, values2, values3, values4];
    // SAFETY: the caller obeys the contract of the function.
    unsafe { enquire(ds, "DCM_enquire_transform2", gn, mat, values, false) }
}

/// `DCM_enquire_transform_from_initial(ds, gn, mat, &v1, &v2, &v3)`: `dimension_system::transform_from_initial(gn,
/// mat, v1, v2, v3, null)`. Refer to `System::enquire_transform_from_initial` of the core.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `gn` a live g node of it. `mat` must be null or point to three
/// writable rows of three values, and each value pointer must be null or writable.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_enquire_transform_from_initial(
    ds: *mut ffi::dimension_system,
    gn: *mut ffi::g_node,
    mat: *mut [f64; 3],
    values1: *mut f64,
    values2: *mut f64,
    values3: *mut f64,
) -> c_int {
    let values = [values1, values2, values3, core::ptr::null_mut()];
    // SAFETY: the caller obeys the contract of the function.
    unsafe { enquire(ds, "DCM_enquire_transform_from_initial", gn, mat, values, true) }
}

/// `DCM_pattern_value(ds, gn)` (0x39aa00): `dimension_system::pattern_value` (0x3a37b0). Refer to
/// `System::enquire_pattern_value` of the core. A failed system gives 0.0.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `gn` a live g node of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_pattern_value(ds: *mut ffi::dimension_system, gn: *mut ffi::g_node) -> f64 {
    const NAME: &str = "DCM_pattern_value";
    let work = |system: &mut System<CApp>| {
        let g = g_node(system, NAME, gn);
        system.enquire_pattern_value(g)
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, 0.0, work) }
}

/// `DCM_pattern_2d_value(ds, gn, &v1, &v2)` (0x39a9f0): `dimension_system::pattern_2d_value`. Refer to
/// `System::enquire_pattern_2d_value` of the core. The manager writes the two values with no check of the pointers.
///
/// # Safety
///
/// `ds` must be a live system of this library, `gn` a live g node of it, and the two value pointers writable.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_pattern_2d_value(
    ds: *mut ffi::dimension_system,
    gn: *mut ffi::g_node,
    values1: *mut f64,
    values2: *mut f64,
) {
    const NAME: &str = "DCM_pattern_2d_value";
    let work = |system: &mut System<CApp>| {
        let g = g_node(system, NAME, gn);
        let [v1, v2] = system.enquire_pattern_2d_value(g);
        // SAFETY: the caller guarantees two writable values.
        match unsafe { (values1.as_mut(), values2.as_mut()) } {
            (Some(out1), Some(out2)) => (*out1, *out2) = (v1, v2),
            _ => fatal(
                NAME,
                "a value pointer is null, and the original writes it with no check",
            ),
        }
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, (), work) }
}

/// `DCM_enquire_transform_from_initial2(ds, gn, mat, &v1, &v2, &v3, &v4)`: `dimension_system::transform_from_initial`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `gn` a live g node of it. `mat` must be null or point to three
/// writable rows of three values, and each value pointer must be null or writable.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_enquire_transform_from_initial2(
    ds: *mut ffi::dimension_system,
    gn: *mut ffi::g_node,
    mat: *mut [f64; 3],
    values1: *mut f64,
    values2: *mut f64,
    values3: *mut f64,
    values4: *mut f64,
) -> c_int {
    let values = [values1, values2, values3, values4];
    // SAFETY: the caller obeys the contract of the function.
    unsafe { enquire(ds, "DCM_enquire_transform_from_initial2", gn, mat, values, true) }
}

/// `DCM_query_copy_transform(ds, gn, mat)` (0x39a9e0): `dimension_system::query_copy_transform` (0x3a35f0). Refer to
/// `System::query_copy_transform` of the core. The function writes the matrix only if the core gives one. A null g node
/// stops the process: the manager (0x692310) reads it with no check. A failed system gives 0.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `gn` a live g node of it. `mat` must point to three writable rows
/// of three values if the core gives a matrix.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_query_copy_transform(
    ds: *mut ffi::dimension_system,
    gn: *mut ffi::g_node,
    mat: *mut [f64; 3],
) -> c_int {
    const NAME: &str = "DCM_query_copy_transform";
    let work = |system: &mut System<CApp>| {
        if gn.is_null() {
            fatal(NAME, "the g node is null, and the manager reads it with no check");
        }
        let (result, matrix) = system.query_copy_transform(g_node(system, NAME, gn));
        if let Some(matrix) = matrix {
            if mat.is_null() {
                fatal(NAME, "the matrix is null, and the original writes it with no check");
            }
            // SAFETY: the caller guarantees three writable rows of three values at `mat`.
            unsafe { mat.cast::<[[f64; 3]; 3]>().write_unaligned(matrix) };
        }
        result
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, 0, work) }
}
