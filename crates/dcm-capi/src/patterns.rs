//! The C functions that add a pattern, a 2D pattern, a relative transform, or a copy of a geometry.
//!
//! The core has the linear, the circular, and the 2D patterns, the relative transforms, and the copy of a point, a
//! line, a circle, or an ellipse, which is null. A core function that stops with a panic (task B.4) goes to
//! [`with_system`]: it catches the panic, the system becomes failed, and the function gives null. Thus a scenario of
//! the oracle stops in the same step on the port and on this library.

use core::ffi::c_void;
use core::ptr::null_mut;

use dcm_core::system::System;
use dcm_types::AppPtr;
use dcm_types::ffi;

use crate::edit::g_node;
use crate::frustum::CApp;
use crate::handles::NodeId;
use crate::system::with_system;

/// `DCM_add_pattern(ds, app_ptr, gn)` (0x39a8a0): a linear or a circular pattern of the reference `gn`. Refer to
/// `System::add_pattern` of the core.
///
/// The manager function (0x690020) returns null with no other step if `gn` is null.
///
/// # Safety
///
/// `ds` must be a live system of this library. `gn` must be null or a live g node of the system.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_add_pattern(
    ds: *mut ffi::dimension_system,
    app_ptr: *mut c_void,
    gn: *mut ffi::g_node,
) -> *mut ffi::g_node {
    const NAME: &str = "DCM_add_pattern";
    let work = |system: &mut System<CApp>| {
        if gn.is_null() {
            return null_mut();
        }
        let g = g_node(system, NAME, gn);
        system
            .add_pattern(AppPtr::from_raw(app_ptr), g)
            .map_or(null_mut(), |node| system.app.pointer(NodeId::G(node)).cast())
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, null_mut(), work) }
}

/// `DCM_add_pattern_2d(ds, app_ptr, gn1, gn2)` (0x39a8b0): a 2D pattern of the references `gn1` and `gn2`. Refer to
/// `System::add_pattern_2d` of the core.
///
/// The manager function (0x690120) returns null with no other step if `gn1` or `gn2` is null.
///
/// # Safety
///
/// `ds` must be a live system of this library. `gn1` and `gn2` must be null or live g nodes of the system.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_add_pattern_2d(
    ds: *mut ffi::dimension_system,
    app_ptr: *mut c_void,
    gn1: *mut ffi::g_node,
    gn2: *mut ffi::g_node,
) -> *mut ffi::g_node {
    const NAME: &str = "DCM_add_pattern_2d";
    let work = |system: &mut System<CApp>| {
        if gn1.is_null() || gn2.is_null() {
            return null_mut();
        }
        let g1 = g_node(system, NAME, gn1);
        let g2 = g_node(system, NAME, gn2);
        system
            .add_pattern_2d(AppPtr::from_raw(app_ptr), g1, g2)
            .map_or(null_mut(), |node| system.app.pointer(NodeId::G(node)).cast())
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, null_mut(), work) }
}

/// `DCM_add_relative_transform(ds, app_ptr)` (0x39a6d0): a relative transform node. Refer to
/// `System::add_relative_transform` of the core.
///
/// # Safety
///
/// `ds` must be a live system of this library.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_add_relative_transform(
    ds: *mut ffi::dimension_system,
    app_ptr: *mut c_void,
) -> *mut ffi::g_node {
    const NAME: &str = "DCM_add_relative_transform";
    let work = |system: &mut System<CApp>| {
        system
            .add_relative_transform(AppPtr::from_raw(app_ptr))
            .map_or(null_mut(), |node| system.app.pointer(NodeId::G(node)).cast())
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, null_mut(), work) }
}

/// `DCM_add_copy_g(ds, app_ptr, gn)` (0x39a6b0): a copy of the geometry `gn`. Refer to `System::add_copy_g` of the
/// core.
///
/// The manager function (0x68c6b0) returns null with no other step if `gn` is null.
///
/// # Safety
///
/// `ds` must be a live system of this library. `gn` must be null or a live g node of the system.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_add_copy_g(
    ds: *mut ffi::dimension_system,
    app_ptr: *mut c_void,
    gn: *mut ffi::g_node,
) -> *mut ffi::g_node {
    const NAME: &str = "DCM_add_copy_g";
    let work = |system: &mut System<CApp>| {
        if gn.is_null() {
            return null_mut();
        }
        let g = g_node(system, NAME, gn);
        system
            .add_copy_g(AppPtr::from_raw(app_ptr), g)
            .map_or(null_mut(), |node| system.app.pointer(NodeId::G(node)).cast())
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, null_mut(), work) }
}
