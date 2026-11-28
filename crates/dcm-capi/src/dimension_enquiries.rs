//! The C functions of the enquiries of a dimension and of the freedoms of a geometry: `DCM_help_point`,
//! `DCM_underdefined_dof`, `DCM_check_type`, `DCM_change_chirality`, and `DCM_change_chirality_ex`.
//!
//! Each function is a thunk of the original to a method of `dimension_system`, which calls the manager. The method
//! writes each output only on the paths that the core describes, thus the C function writes only the outputs that the
//! core gives.

use dcm_core::system::System;
use dcm_types::ffi;

use crate::edit::g_node;
use crate::fatal;
use crate::frustum::CApp;
use crate::handles::NodeId;
use crate::query::node;
use crate::system::with_system;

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
