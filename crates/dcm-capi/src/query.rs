//! The C functions that read a status or set an option: `DCM_status_g`, `DCM_status_d`, `DCM_status_r`,
//! `DCM_set_option`, and `DCM_set_option2`.

use core::ffi::c_int;

use dcm_core::journal;
use dcm_core::system::System;
use dcm_types::enums::SetOptionReturn;
use dcm_types::ffi;

use crate::fatal;
use crate::frustum::CApp;
use crate::handles::NodeId;
use crate::system::with_system;

/// Return the core node of a C pointer, or stop the process if the pointer is not a live node of the system. The
/// status functions of the manager read the node with no check, also a null node. The erase functions also use it. O(1).
pub(crate) fn node(system: &System<CApp>, name: &str, pointer: *mut core::ffi::c_void) -> NodeId {
    let found = system.app.handles().find(pointer);
    let live = match found {
        Some(NodeId::G(g)) => system.g_nodes.contains(g),
        Some(NodeId::D(d)) => system.d_nodes.contains(d),
        Some(NodeId::R(r)) => system.r_nodes.contains(r),
        Some(NodeId::E(e)) => system.e_nodes.contains(e),
        Some(NodeId::V(v)) => system.g_nodes.contains(v),
        Some(NodeId::P(p)) => system.p_nodes.nodes.contains(p),
        None => false,
    };
    match found {
        Some(id) if live => id,
        _ => fatal(
            name,
            &format!("the pointer {pointer:p} is not a live node of this system, and the original reads it"),
        ),
    }
}

/// `DCM_status_g(ds, gn)` (0x39aa20): `dimension_system::status(g_node *)` (0x3a3b20) calls
/// `DCM2_idim_sys_manager::status` (0x692620). Refer to `System::status_g` of the core.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `gn` a live g node of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_status_g(ds: *mut ffi::dimension_system, gn: *mut ffi::g_node) -> ffi::g_node_status {
    const NAME: &str = "DCM_status_g";
    let work = |system: &mut System<CApp>| match node(system, NAME, gn.cast()) {
        NodeId::G(g) => system.status_g(g),
        _ => fatal(NAME, "the node is not a g node"),
    };
    let journalled = |s: &mut System<CApp>| ffi::g_node_status(journal::status(s, NAME, gn.addr(), work));
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, ffi::g_node_status(0), journalled) }
}

/// `DCM_status_d(ds, dn)` (0x39aa30): `dimension_system::status(d_node *)` (0x3a3cc0) calls
/// `DCM2_idim_sys_manager::status` (0x6926a0). Refer to `System::status_d` of the core.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `dn` a live d node of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_status_d(ds: *mut ffi::dimension_system, dn: *mut ffi::d_node) -> ffi::d_node_status {
    const NAME: &str = "DCM_status_d";
    let work = |system: &mut System<CApp>| match node(system, NAME, dn.cast()) {
        NodeId::D(d) => system.status_d(d),
        _ => fatal(NAME, "the node is not a d node"),
    };
    let journalled = |s: &mut System<CApp>| ffi::d_node_status(journal::status(s, NAME, dn.addr(), work));
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, ffi::d_node_status(0), journalled) }
}

/// `DCM_status_r(ds, rn)` (0x39aa40): `dimension_system::status(r_node *)` calls the manager. Refer to
/// `System::status_r` of the core.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `rn` a live r node of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_status_r(ds: *mut ffi::dimension_system, rn: *mut ffi::r_node) -> ffi::d_node_status {
    const NAME: &str = "DCM_status_r";
    let work = |system: &mut System<CApp>| match node(system, NAME, rn.cast()) {
        NodeId::R(r) => system.status_r(r),
        _ => fatal(NAME, "the node is not an r node"),
    };
    let journalled = |s: &mut System<CApp>| ffi::d_node_status(journal::status(s, NAME, rn.addr(), work));
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, ffi::d_node_status(0), journalled) }
}

/// `DCM_set_option(ds, option)` (0x39af00): `dimension_system::set_option(DCM_option)` (0x3b0fe0). Refer to
/// `System::set_option` of the core.
///
/// # Safety
///
/// `ds` must be a live system of this library.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_set_option(ds: *mut ffi::dimension_system, option: ffi::DCM_option) {
    let work = |system: &mut System<CApp>| system.set_option(option);
    let journalled = |s: &mut System<CApp>| journal::set_option(s, option.0, work);
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, "DCM_set_option", (), journalled) }
}

/// `DCM_set_option2(ds, key, value)` (0x39af10): `dimension_system::set_option(int, int)` (0x3b1160). Refer to
/// `System::set_option2` of the core.
///
/// # Safety
///
/// `ds` must be a live system of this library.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_set_option2(
    ds: *mut ffi::dimension_system,
    n1: c_int,
    n2: c_int,
) -> ffi::DCM_set_option_return {
    let work = |system: &mut System<CApp>| ffi::DCM_set_option_return::from(system.set_option2(n1, n2)).0;
    let journalled = |s: &mut System<CApp>| ffi::DCM_set_option_return(journal::set_option2(s, n1, n2, work));
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, "DCM_set_option2", SetOptionReturn::Error.into(), journalled) }
}

/// `DCM_set_non_algebraic(ds, n)` (0x39ad10): `dimension_system::set_non_algebraic(n)` (0x3b0a80) calls
/// `DCM2_idim_sys_manager::set_option2(10030, n != 0)` (`FSOLVE_NON_ALGEBRAIC`), with no result. Refer to
/// `System::set_option2` of the core.
///
/// # Safety
///
/// `ds` must be a live system of this library.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_set_non_algebraic(ds: *mut ffi::dimension_system, n: c_int) {
    let work = |system: &mut System<CApp>| {
        let _ = system.set_option2(dcm_core::options::keys::SOLVE_NON_ALGEBRAIC, c_int::from(n != 0));
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, "DCM_set_non_algebraic", (), work) }
}
