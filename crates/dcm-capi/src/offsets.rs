//! The C functions of the offset curves: `DCM_add_offset_g` and `DCM_query_offset_distance`. Refer to
//! `dcm_core::system::offset`.

use core::ffi::c_void;
use core::ptr::null_mut;

use dcm_core::journal;
use dcm_core::system::System;
use dcm_types::AppPtr;
use dcm_types::ffi;

use crate::edit::g_node;
use crate::frustum::CApp;
use crate::handles::NodeId;
use crate::system::with_system;

/// `DCM_add_offset_g(ds, app_ptr, gn)` (0x39a6a0): `dimension_system::add_offset_g(void *, g_node *)` (0x39cc10) calls
/// `DCM2_idim_sys_manager::add_offset_g` (0x68c5b0). Refer to `System::add_offset_g` of the core.
///
/// The manager returns null with no other step if the g node is null. The result is also null if the type of `gn`
/// has no offset curve.
///
/// # Safety
///
/// `ds` must be a live system of this library. `gn` must be null or a live g node of the system.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_add_offset_g(
    ds: *mut ffi::dimension_system,
    app_ptr: *mut c_void,
    gn: *mut ffi::g_node,
) -> *mut ffi::g_node {
    const NAME: &str = "DCM_add_offset_g";
    let work = |system: &mut System<CApp>| {
        if gn.is_null() {
            return null_mut();
        }
        let parent = g_node(system, NAME, gn);
        system
            .add_offset_g(AppPtr::from_raw(app_ptr), parent)
            .map_or(null_mut(), |g| system.app.pointer(NodeId::G(g)).cast())
    };
    let journalled = |s: &mut System<CApp>| journal::add_offset_g(s, app_ptr.addr(), gn.addr(), work);
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, null_mut(), journalled) }
}

/// `DCM_query_offset_distance(ds, gn, side)` (0x39a9d0): `dimension_system::query_offset_distance` (0x3a33d0) calls
/// `DCM2_idim_sys_manager::query_offset_distance(gn, side, true)` (0x6922c0). Refer to `System::query_offset_distance`
/// of the core.
///
/// The result is the absolute distance of the offset curve `gn`, and `side` gets its `DCM_offset_side`. The manager
/// reads `gn` and writes `side` with no null test. A failed system gives 0.0 and writes nothing.
///
/// # Safety
///
/// `ds` must be a live system of this library, `gn` a live g node of the system, and `side` writable.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_query_offset_distance(
    ds: *mut ffi::dimension_system,
    gn: *mut ffi::g_node,
    side: *mut ffi::DCM_offset_side,
) -> f64 {
    const NAME: &str = "DCM_query_offset_distance";
    let work = |system: &mut System<CApp>| {
        let (distance, found) = system.query_offset_distance(g_node(system, NAME, gn));
        // SAFETY: the caller gives a writable side, as the original writes it with no null test.
        unsafe { side.write(found) };
        distance
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, 0.0, work) }
}
