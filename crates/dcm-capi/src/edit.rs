//! The C functions that change the model: `DCM_add_g`, `DCM_add_d`, `DCM_add_r`, and `DCM_fix`.
//!
//! Each function is a thunk of the original to a method of `dimension_system`, and that method calls the manager
//! (notes section 7.1). The manager checks a null g node only in `add_d`, `add_r`, and `fix`. The C functions with
//! three and four g nodes (`DCM_add_d3`, `DCM_add_d4`) stay stubs, because the core has no constraint on three or four
//! g nodes.

use core::ffi::c_void;
use core::ptr::null_mut;

use dcm_core::model::arena::Id;
use dcm_core::system::System;
use dcm_core::system::nodes::GNode;
use dcm_types::AppPtr;
use dcm_types::ffi;

use crate::fatal;
use crate::frustum::CApp;
use crate::handles::NodeId;
use crate::system::with_system;

/// Return the core node of a C pointer that is not null, or stop the process if the pointer is not a live g node of
/// the system. The original reads the node with no check. O(1).
pub fn g_node(system: &System<CApp>, name: &str, pointer: *mut ffi::g_node) -> Id<GNode> {
    match system.app.handles().find(pointer.cast()) {
        Some(NodeId::G(g)) if system.g_nodes.contains(g) => g,
        _ => fatal(
            name,
            &format!("the pointer {pointer:p} is not a live g node of this system, and the original reads it"),
        ),
    }
}

/// `DCM_add_g(ds, app_ptr)` (0x39a690): `dimension_system::add_g(void *)` (0x39ca60) calls
/// `DCM2_idim_sys_manager::add_g(app_ptr, false, false)` (0x68c4b0). Refer to `System::add_g` of the core.
///
/// The result is null if the core does not add the node.
///
/// # Safety
///
/// `ds` must be a live system of this library.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_add_g(ds: *mut ffi::dimension_system, app_ptr: *mut c_void) -> *mut ffi::g_node {
    let work = |system: &mut System<CApp>| {
        system
            .add_g(AppPtr::from_raw(app_ptr))
            .map_or(null_mut(), |g| system.app.pointer(NodeId::G(g)).cast())
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, "DCM_add_g", null_mut(), work) }
}

/// `DCM_add_d(ds, app_ptr, gn1, gn2)` (0x39a7a0): `dimension_system::add_d(void *, g_node *, g_node *)` (0x39f400)
/// calls `DCM2_idim_sys_manager::add_d` (0x68e830). Refer to `System::add_d` of the core.
///
/// The manager returns null with no other step if a g node is null. The result is also null if the core does not add
/// the node.
///
/// # Safety
///
/// `ds` must be a live system of this library. Each g node must be null or a live g node of the system.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_add_d(
    ds: *mut ffi::dimension_system,
    app_ptr: *mut c_void,
    gn1: *mut ffi::g_node,
    gn2: *mut ffi::g_node,
) -> *mut ffi::d_node {
    const NAME: &str = "DCM_add_d";
    let work = |system: &mut System<CApp>| {
        if gn1.is_null() || gn2.is_null() {
            return null_mut();
        }
        let (g1, g2) = (g_node(system, NAME, gn1), g_node(system, NAME, gn2));
        system
            .add_d(AppPtr::from_raw(app_ptr), g1, g2)
            .map_or(null_mut(), |d| system.app.pointer(NodeId::D(d)).cast())
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, null_mut(), work) }
}

/// `DCM_add_r(ds, app_ptr, gn)` (0x39a7f0): `dimension_system::add_r` calls `DCM2_idim_sys_manager::add_r` (0x68f5c0).
/// Refer to `System::add_r` of the core.
///
/// The manager returns null with no other step if the g node is null. The result is also null if the core does not
/// add the node.
///
/// # Safety
///
/// `ds` must be a live system of this library. `gn` must be null or a live g node of the system.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_add_r(
    ds: *mut ffi::dimension_system,
    app_ptr: *mut c_void,
    gn: *mut ffi::g_node,
) -> *mut ffi::r_node {
    const NAME: &str = "DCM_add_r";
    let work = |system: &mut System<CApp>| {
        if gn.is_null() {
            return null_mut();
        }
        let g = g_node(system, NAME, gn);
        system
            .add_r(AppPtr::from_raw(app_ptr), g)
            .map_or(null_mut(), |r| system.app.pointer(NodeId::R(r)).cast())
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, null_mut(), work) }
}

/// `DCM_fix(ds, gn)` (0x39ab60): `dimension_system::fix(g_node *)` (0x3a5fc0) calls `DCM2_idim_sys_manager::fix`
/// (0x692e70). Refer to `System::fix` of the core. A null g node does nothing.
///
/// # Safety
///
/// `ds` must be a live system of this library. `gn` must be null or a live g node of the system.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_fix(ds: *mut ffi::dimension_system, gn: *mut ffi::g_node) {
    const NAME: &str = "DCM_fix";
    let work = |system: &mut System<CApp>| {
        if !gn.is_null() {
            let g = g_node(system, NAME, gn);
            system.fix(g);
        }
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, (), work) }
}
