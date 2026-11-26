//! The C functions of the equation subsystem that start a variable, a p node, or an equation.
//!
//! The core has no equations yet (task B.2): each core entry panics. [`with_system`] catches the panic, the system
//! becomes failed, and the function gives null. Thus a scenario of the oracle with equations stops in the same step
//! on the port and on this library.

use core::ffi::c_void;
use core::ptr::null_mut;

use dcm_core::system::System;
use dcm_types::AppPtr;
use dcm_types::ffi;

use crate::edit::g_node;
use crate::fatal;
use crate::frustum::CApp;
use crate::handles::NodeId;
use crate::query::node;
use crate::system::with_system;

/// `DCM_add_v(ds, app_ptr)` (0x39a800): a free variable. Refer to `System::add_v` of the core.
///
/// # Safety
///
/// `ds` must be a live system of this library.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_add_v(ds: *mut ffi::dimension_system, app_ptr: *mut c_void) -> *mut ffi::v_node {
    const NAME: &str = "DCM_add_v";
    let work = |system: &mut System<CApp>| system.add_v(AppPtr::from_raw(app_ptr));
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, null_mut(), work) }
}

/// `DCM_add_vd(ds, app_ptr, dn)` (0x39a810): the variable of a d node. Refer to `System::add_vd` of the core.
///
/// # Safety
///
/// `ds` must be a live system of this library. `dn` must be a live d node of the system.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_add_vd(
    ds: *mut ffi::dimension_system,
    app_ptr: *mut c_void,
    dn: *mut ffi::d_node,
) -> *mut ffi::v_node {
    const NAME: &str = "DCM_add_vd";
    let work = |system: &mut System<CApp>| match node(system, NAME, dn.cast()) {
        NodeId::D(d) => system.add_vd(AppPtr::from_raw(app_ptr), d),
        _ => fatal(NAME, "the node is not a d node"),
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, null_mut(), work) }
}

/// `DCM_add_vr(ds, app_ptr, rn)` (0x39a820): the variable of an r node. Refer to `System::add_vr` of the core.
///
/// # Safety
///
/// `ds` must be a live system of this library. `rn` must be a live r node of the system.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_add_vr(
    ds: *mut ffi::dimension_system,
    app_ptr: *mut c_void,
    rn: *mut ffi::r_node,
) -> *mut ffi::v_node {
    const NAME: &str = "DCM_add_vr";
    let work = |system: &mut System<CApp>| match node(system, NAME, rn.cast()) {
        NodeId::R(r) => system.add_vr(AppPtr::from_raw(app_ptr), r),
        _ => fatal(NAME, "the node is not an r node"),
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, null_mut(), work) }
}

/// `DCM_add_e(ds, app_ptr)` (0x39a830): an equation. Refer to `System::add_e` of the core.
///
/// # Safety
///
/// `ds` must be a live system of this library.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_add_e(ds: *mut ffi::dimension_system, app_ptr: *mut c_void) -> *mut ffi::e_node {
    const NAME: &str = "DCM_add_e";
    let work = |system: &mut System<CApp>| system.add_e(AppPtr::from_raw(app_ptr));
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, null_mut(), work) }
}

/// `DCM_parameter_node(ds, app_ptr, gn, dn)` (0x39ab40): the p node of a dimension on a geometry. Refer to
/// `System::parameter_node` of the core.
///
/// # Safety
///
/// `ds` must be a live system of this library. `gn` and `dn` must be live nodes of the system.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_parameter_node(
    ds: *mut ffi::dimension_system,
    app_ptr: *mut c_void,
    gn: *mut ffi::g_node,
    dn: *mut ffi::d_node,
) -> *mut ffi::p_node {
    const NAME: &str = "DCM_parameter_node";
    let work = |system: &mut System<CApp>| {
        let g = g_node(system, NAME, gn);
        match node(system, NAME, dn.cast()) {
            NodeId::D(d) => system.parameter_node(AppPtr::from_raw(app_ptr), g, d),
            _ => fatal(NAME, "the node is not a d node"),
        }
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, null_mut(), work) }
}

/// `DCM_parameter_node_at_end(ds, app_ptr, dn, end)` (0x39ab50): the p node of an end of a dimension. Refer to
/// `System::parameter_node_at_end` of the core.
///
/// # Safety
///
/// `ds` must be a live system of this library. `dn` must be a live d node of the system.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_parameter_node_at_end(
    ds: *mut ffi::dimension_system,
    app_ptr: *mut c_void,
    dn: *mut ffi::d_node,
    end: ffi::DCM_constraint_end,
) -> *mut ffi::p_node {
    const NAME: &str = "DCM_parameter_node_at_end";
    let work = |system: &mut System<CApp>| match node(system, NAME, dn.cast()) {
        NodeId::D(d) => system.parameter_node_at_end(AppPtr::from_raw(app_ptr), d, end.0),
        _ => fatal(NAME, "the node is not a d node"),
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, null_mut(), work) }
}
