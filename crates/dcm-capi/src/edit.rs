//! The C functions that change the model: `DCM_add_g`, `DCM_add_d`, `DCM_add_d3`, `DCM_add_d4`, `DCM_add_r`,
//! `DCM_fix`, `DCM_erase_g`, `DCM_erase_d`, and `DCM_erase_r`.
//!
//! Each function is a thunk of the original to a method of `dimension_system`, and that method calls the manager
//! (notes section 7.1). The manager checks a null g node only in the `add_d` functions, `add_r`, and `fix`, and a null
//! node in each erase.
//!
//! An erase sends `DCM_erased_node` for each node that it erases. The callback gets the C pointer of the node, and the
//! allocation of that pointer stays until the callback returns (refer to `CApp::erased_node`).

use core::ffi::c_void;
use core::ptr::null_mut;

use dcm_core::journal;
use dcm_core::model::arena::Id;
use dcm_core::system::System;
use dcm_core::system::nodes::GNode;
use dcm_types::AppPtr;
use dcm_types::ffi;

use crate::fatal;
use crate::frustum::CApp;
use crate::handles::NodeId;
use crate::query::node;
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
    let journalled = |s: &mut System<CApp>| journal::add_g(s, app_ptr.addr(), work);
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, "DCM_add_g", null_mut(), journalled) }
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
    let journalled = |s: &mut System<CApp>| journal::add_d(s, app_ptr.addr(), &[gn1.addr(), gn2.addr()], work);
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, null_mut(), journalled) }
}

/// `DCM_move_to_set(ds, gn, set)` (0x39a8c0): `dimension_system::move_to_set(g_node *, g_node *)` (0x3a15d0) calls
/// `DCM2_idim_sys_manager::move_to_set` (0x690260). Refer to `System::move_to_set` of the core. The manager gives 0
/// for a null g node, with no other step. A null set moves the g node out of its set. A failed system gives 0.
///
/// # Safety
///
/// `ds` must be a live system of this library. `gn` and `set` must be null or live g nodes of the system.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_move_to_set(
    ds: *mut ffi::dimension_system,
    gn: *mut ffi::g_node,
    set: *mut ffi::g_node,
) -> core::ffi::c_int {
    const NAME: &str = "DCM_move_to_set";
    let work = |system: &mut System<CApp>| {
        if gn.is_null() {
            return 0;
        }
        let g = g_node(system, NAME, gn);
        let set = (!set.is_null()).then(|| g_node(system, NAME, set));
        system.move_to_set(g, set)
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, 0, work) }
}

/// `DCM_add_d3(ds, app_ptr, gn1, gn2, gn3)` (0x39a7c0): `dimension_system::add_d(void *, g_node *, g_node *, g_node *)`
/// (0x39f7e0) calls `DCM2_idim_sys_manager::add_d` (0x68ea70). Refer to `System::add_d3` of the core.
///
/// The manager returns null with no other step if a g node is null. The result is also null if the core does not add
/// the node.
///
/// # Safety
///
/// `ds` must be a live system of this library. Each g node must be null or a live g node of the system.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_add_d3(
    ds: *mut ffi::dimension_system,
    app_ptr: *mut c_void,
    gn1: *mut ffi::g_node,
    gn2: *mut ffi::g_node,
    gn3: *mut ffi::g_node,
) -> *mut ffi::d_node {
    const NAME: &str = "DCM_add_d3";
    let work = |system: &mut System<CApp>| {
        if gn3.is_null() || gn2.is_null() || gn1.is_null() {
            return null_mut();
        }
        let [g1, g2, g3] = [gn1, gn2, gn3].map(|gn| g_node(system, NAME, gn));
        system
            .add_d3(AppPtr::from_raw(app_ptr), g1, g2, g3)
            .map_or(null_mut(), |d| system.app.pointer(NodeId::D(d)).cast())
    };
    let gs = [gn1.addr(), gn2.addr(), gn3.addr()];
    let journalled = |s: &mut System<CApp>| journal::add_d(s, app_ptr.addr(), &gs, work);
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, null_mut(), journalled) }
}

/// `DCM_add_d4(ds, app_ptr, gn1, gn2, gn3, gn4)` (0x39a7d0): `dimension_system::add_d(void *, g_node *, g_node *,
/// g_node *, g_node *)` (0x39f9f0) calls `DCM2_idim_sys_manager::add_d` (0x68ece0). Refer to `System::add_d4` of the
/// core.
///
/// The manager returns null with no other step if a g node is null. The result is also null if the core does not add
/// the node.
///
/// # Safety
///
/// `ds` must be a live system of this library. Each g node must be null or a live g node of the system.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_add_d4(
    ds: *mut ffi::dimension_system,
    app_ptr: *mut c_void,
    gn1: *mut ffi::g_node,
    gn2: *mut ffi::g_node,
    gn3: *mut ffi::g_node,
    gn4: *mut ffi::g_node,
) -> *mut ffi::d_node {
    const NAME: &str = "DCM_add_d4";
    let work = |system: &mut System<CApp>| {
        if gn1.is_null() || gn2.is_null() || gn3.is_null() || gn4.is_null() {
            return null_mut();
        }
        let [g1, g2, g3, g4] = [gn1, gn2, gn3, gn4].map(|gn| g_node(system, NAME, gn));
        system
            .add_d4(AppPtr::from_raw(app_ptr), g1, g2, g3, g4)
            .map_or(null_mut(), |d| system.app.pointer(NodeId::D(d)).cast())
    };
    let gs = [gn1.addr(), gn2.addr(), gn3.addr(), gn4.addr()];
    let journalled = |s: &mut System<CApp>| journal::add_d(s, app_ptr.addr(), &gs, work);
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, null_mut(), journalled) }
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
    let journalled = |s: &mut System<CApp>| journal::add_r(s, app_ptr.addr(), gn.addr(), work);
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, null_mut(), journalled) }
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
    let journalled = |s: &mut System<CApp>| journal::fix(s, gn.addr(), work);
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, (), journalled) }
}

/// `DCM_erase_g(ds, gn)` (0x39a910): `dimension_system::erase(g_node *)` (0x3a1fb0) calls
/// `DCM2_idim_sys_manager::erase(DCM2_g_node *)` (0x691ca0). Refer to `System::erase_g` of the core. The manager
/// returns with no other step if the g node is null.
///
/// # Safety
///
/// `ds` must be a live system of this library. `gn` must be null or a live g node of the system. The application must
/// not use the pointer of an erased node after its `DCM_erased_node` callback.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_erase_g(ds: *mut ffi::dimension_system, gn: *mut ffi::g_node) {
    const NAME: &str = "DCM_erase_g";
    let work = |system: &mut System<CApp>| {
        if !gn.is_null() {
            let g = g_node(system, NAME, gn);
            system.erase_g(g);
        }
    };
    let journalled = |s: &mut System<CApp>| journal::erase(s, NAME, gn.addr(), work);
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, (), journalled) }
}

/// `DCM_erase_d(ds, dn)` (0x39a920): `dimension_system::erase(d_node *)` (0x3a2130) calls
/// `DCM2_idim_sys_manager::erase(DCM2_d_node *)` (0x691e10). Refer to `System::erase_d` of the core. The manager
/// returns with no other step if the d node is null.
///
/// # Safety
///
/// `ds` must be a live system of this library. `dn` must be null or a live d node of the system. The application must
/// not use the pointer of the erased node after its `DCM_erased_node` callback.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_erase_d(ds: *mut ffi::dimension_system, dn: *mut ffi::d_node) {
    const NAME: &str = "DCM_erase_d";
    let work = |system: &mut System<CApp>| {
        if !dn.is_null() {
            match node(system, NAME, dn.cast()) {
                NodeId::D(d) => system.erase_d(d),
                _ => fatal(NAME, "the node is not a d node"),
            }
        }
    };
    let journalled = |s: &mut System<CApp>| journal::erase(s, NAME, dn.addr(), work);
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, (), journalled) }
}

/// `DCM_erase_r(ds, rn)` (0x39a930): `dimension_system::erase(r_node *)` (0x3a22b0) calls
/// `DCM2_idim_sys_manager::erase(DCM2_r_node *)` (0x691fb0). Refer to `System::erase_r` of the core. The manager
/// returns with no other step if the r node is null.
///
/// # Safety
///
/// `ds` must be a live system of this library. `rn` must be null or a live r node of the system. The application must
/// not use the pointer of the erased node after its `DCM_erased_node` callback.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_erase_r(ds: *mut ffi::dimension_system, rn: *mut ffi::r_node) {
    const NAME: &str = "DCM_erase_r";
    let work = |system: &mut System<CApp>| {
        if !rn.is_null() {
            match node(system, NAME, rn.cast()) {
                NodeId::R(r) => system.erase_r(r),
                _ => fatal(NAME, "the node is not an r node"),
            }
        }
    };
    let journalled = |s: &mut System<CApp>| journal::erase(s, NAME, rn.addr(), work);
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, (), journalled) }
}
