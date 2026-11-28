//! The C functions of the enquiries of a dimension and of the freedoms of a geometry: `DCM_help_point`,
//! `DCM_underdefined_dof`, `DCM_check_type`, `DCM_change_chirality`, and `DCM_change_chirality_ex`.
//!
//! Each function is a thunk of the original to a method of `dimension_system`, which calls the manager. The method
//! writes each output only on the paths that the core describes, thus the C function writes only the outputs that the
//! core gives.

use core::ptr::null_mut;

use dcm_core::model::arena::Id;
use dcm_core::system::System;
use dcm_core::system::nodes::GNode;
use dcm_types::enums::ChiralityStatus;
use dcm_types::ffi;

use crate::edit::g_node;
use crate::fatal;
use crate::frustum::CApp;
use crate::handles::NodeId;
use crate::query::node;
use crate::system::with_system;

/// Return the core node of a g node pointer that can be null. O(1).
fn optional_g(system: &System<CApp>, name: &str, pointer: *mut ffi::g_node) -> Option<Id<GNode>> {
    (!pointer.is_null()).then(|| g_node(system, name, pointer))
}

/// The work of `DCM_change_chirality` and `DCM_change_chirality_ex`: `dimension_system::change_chirality(dn, gn1,
/// gn2)` (0x3b0e00) calls `DCM2_idim_sys_manager::change_chirality` (0x694a20). Refer to `System::change_chirality` of
/// the core. A null d node gives `DCM_CHIRALITY_UNKNOWN`. An r node stops the process: slot 224 of `DCM2_r_node` in
/// the manager has no port.
///
/// # Safety
///
/// `ds` must be a live system of this library. Each node must be null or a live node of it.
unsafe fn change_chirality(
    ds: *mut ffi::dimension_system,
    name: &str,
    dn: *mut ffi::d_node,
    gn1: *mut ffi::g_node,
    gn2: *mut ffi::g_node,
) -> ffi::DCM_chirality_status {
    let work = |system: &mut System<CApp>| {
        let d = (!dn.is_null()).then(|| match node(system, name, dn.cast()) {
            NodeId::D(d) => d,
            _ => fatal(name, "the node is not a d node. The change of an r node has no port"),
        });
        let (g1, g2) = (optional_g(system, name, gn1), optional_g(system, name, gn2));
        ffi::DCM_chirality_status::from(system.change_chirality(d, g1, g2))
    };
    let failed = ffi::DCM_chirality_status::from(ChiralityStatus::Unknown);
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, name, failed, work) }
}

/// `DCM_change_chirality(ds, dn, gn)` (0x39aee0): `change_chirality(dn, gn, null)`. Refer to the function above.
///
/// # Safety
///
/// `ds` must be a live system of this library. Each node must be null or a live node of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_change_chirality(
    ds: *mut ffi::dimension_system,
    dn: *mut ffi::d_node,
    gn: *mut ffi::g_node,
) -> ffi::DCM_chirality_status {
    // SAFETY: the caller obeys the contract of the function.
    unsafe { change_chirality(ds, "DCM_change_chirality", dn, gn, null_mut()) }
}

/// `DCM_change_chirality_ex(ds, dn, gn1, gn2)` (0x39aef0): `change_chirality(dn, gn1, gn2)`.
///
/// # Safety
///
/// `ds` must be a live system of this library. Each node must be null or a live node of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_change_chirality_ex(
    ds: *mut ffi::dimension_system,
    dn: *mut ffi::d_node,
    gn1: *mut ffi::g_node,
    gn2: *mut ffi::g_node,
) -> ffi::DCM_chirality_status {
    // SAFETY: the caller obeys the contract of the function.
    unsafe { change_chirality(ds, "DCM_change_chirality_ex", dn, gn1, gn2) }
}

/// `DCM_help_point(ds, gn, dn, point)` (0x39aaf0): `dimension_system::help_point` (0x3a5160) calls
/// `DCM2_idim_sys_manager::help_point` (0x692b00). Refer to `System::help_point` of the core. The function writes the
/// two values of `point` only if the core gives a point.
///
/// The manager reads the partition of `gn` and slot 196 of `dn` with no check. An r node stops the process: slot 196
/// of `DCM2_r_node` has no port.
///
/// # Safety
///
/// `ds` must be a live system of this library, `gn` a live g node of it, and `dn` a live d node of it. `point` must
/// point to two writable values.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_help_point(
    ds: *mut ffi::dimension_system,
    gn: *mut ffi::g_node,
    dn: *mut ffi::d_node,
    point: *mut f64,
) {
    const NAME: &str = "DCM_help_point";
    let work = |system: &mut System<CApp>| {
        if gn.is_null() || dn.is_null() {
            fatal(NAME, "a node is null, and the original reads it with no check");
        }
        let g = g_node(system, NAME, gn);
        let NodeId::D(d) = node(system, NAME, dn.cast()) else {
            fatal(NAME, "the node is not a d node. Slot 196 of an r node has no port");
        };
        if let Some(v) = system.help_point(g, d) {
            if point.is_null() {
                fatal(NAME, "the point is null, and the original writes it with no check");
            }
            // SAFETY: the caller guarantees two writable values at `point`.
            unsafe { point.cast::<[f64; 2]>().write_unaligned([v.x, v.y]) };
        }
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, (), work) }
}
