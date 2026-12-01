//! The C functions of the enquiries of a dimension and of the freedoms of a geometry: `DCM_help_point`,
//! `DCM_underdefined_dof`, `DCM_check_type`, `DCM_change_chirality`, and `DCM_change_chirality_ex`.
//!
//! Each function is a thunk of the original to a method of `dimension_system`, which calls the manager. The method
//! writes each output only on the paths that the core describes, thus the C function writes only the outputs that the
//! core gives.

use core::ffi::c_int;
use core::ptr::null_mut;

use dcm_core::model::arena::Id;
use dcm_core::system::System;
use dcm_core::system::dof::DofWrite;
use dcm_core::system::nodes::{DNode, GNode};
use dcm_types::enums::{CheckResult, ChiralityStatus, DofResultStatus};
use dcm_types::ffi;

use crate::edit::g_node;
use crate::fatal;
use crate::frustum::CApp;
use crate::handles::NodeId;
use crate::query::node;
use crate::system::with_system;

/// Write one value through a pointer, or stop the process if it is null: the original writes it with no check.
///
/// # Safety
///
/// `pointer` must be null or writable.
unsafe fn write<T>(name: &str, pointer: *mut T, value: T) {
    // SAFETY: the caller guarantees that a pointer that is not null is writable.
    match unsafe { pointer.as_mut() } {
        Some(out) => *out = value,
        None => fatal(
            name,
            "an output pointer is null, and the original writes it with no check",
        ),
    }
}

/// Write two doubles at `pointer`, or stop the process if it is null.
///
/// # Safety
///
/// `pointer` must be null or point to two writable values.
unsafe fn write_vector(name: &str, pointer: *mut f64, v: [f64; 2]) {
    if pointer.is_null() {
        fatal(
            name,
            "an output pointer is null, and the original writes it with no check",
        );
    }
    // SAFETY: the caller guarantees two writable values at `pointer`.
    unsafe { pointer.cast::<[f64; 2]>().write_unaligned(v) };
}

/// `DCM_underdefined_dof(ds, gn, &rot, &trans, &int1, &int2, &type1, values1, &type2, values2)` (0x39aa90):
/// `dimension_system::underdefined_dof` (0x3a46b0). Refer to `System::underdefined_dof_outputs` of the core for the
/// writes of each path. The second type and the second values are written only if their pointers are not null.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `gn` null or a live g node of it. The four counts, the first type,
/// and the first two values must be writable. The second type and the two second values must be null or writable.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_underdefined_dof(
    ds: *mut ffi::dimension_system,
    gn: *mut ffi::g_node,
    counts1: *mut c_int,
    counts2: *mut c_int,
    counts3: *mut c_int,
    counts4: *mut c_int,
    dof_info_type1: *mut ffi::DCM_dof_info_type,
    values1: *mut f64,
    dof_info_type2: *mut ffi::DCM_dof_info_type,
    values2: *mut f64,
) -> ffi::DCM_dof_result_status {
    const NAME: &str = "DCM_underdefined_dof";
    let work = |system: &mut System<CApp>| {
        let g = optional_g(system, NAME, gn);
        let second = !dof_info_type2.is_null() && !values2.is_null();
        let (status, outputs) = system.underdefined_dof_outputs(g, second);
        // SAFETY: the caller guarantees the output pointers of the contract.
        unsafe {
            match outputs {
                DofWrite::Nothing => {}
                DofWrite::Cleared => {
                    for count in [counts1, counts2, counts4, counts3] {
                        write(NAME, count, 0);
                    }
                    write(NAME, dof_info_type1, ffi::DCM_dof_info_type(0));
                    if !dof_info_type2.is_null() {
                        write(NAME, dof_info_type2, ffi::DCM_dof_info_type(0));
                    }
                    write_vector(NAME, values1, [0.0, 0.0]);
                }
                DofWrite::Info(info) => {
                    write(NAME, counts1, info.rotations);
                    write(NAME, counts2, info.translations);
                    write(NAME, dof_info_type1, ffi::DCM_dof_info_type(info.types[0]));
                    if !dof_info_type2.is_null() {
                        write(NAME, dof_info_type2, ffi::DCM_dof_info_type(info.types[1]));
                    }
                    let [v1, v2] = info.values;
                    write_vector(NAME, values1, [v1.x, v1.y]);
                    if !values2.is_null() {
                        write_vector(NAME, values2, [v2.x, v2.y]);
                    }
                    write(NAME, counts3, c_int::from(info.internal[0]));
                    write(NAME, counts4, c_int::from(info.internal[1]));
                }
            }
        }
        ffi::DCM_dof_result_status::from(status)
    };
    let failed = ffi::DCM_dof_result_status::from(DofResultStatus::Unknown);
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, failed, work) }
}

/// `DCM_check_type(ds, type, gn1, gn2, gn3, gn4)` (0x39a8f0): `dimension_system::check(type, …)` (0x3a1b80) calls
/// `DCM2_idim_sys_manager::check` (0x691b50). Refer to `System::check_type` of the core. A null `gn1` stops the
/// process: the part replacement reads it with no check.
///
/// # Safety
///
/// `ds` must be a live system of this library, `gn1` a live g node of it, and each other g node null or a live g
/// node of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_check_type(
    ds: *mut ffi::dimension_system,
    d_type: ffi::DCM_d_type,
    gn1: *mut ffi::g_node,
    gn2: *mut ffi::g_node,
    gn3: *mut ffi::g_node,
    gn4: *mut ffi::g_node,
) -> ffi::DCM_check_result {
    const NAME: &str = "DCM_check_type";
    let work = |system: &mut System<CApp>| {
        if gn1.is_null() {
            fatal(
                NAME,
                "the first g node is null, and the original reads it with no check",
            );
        }
        let g = [gn1, gn2, gn3, gn4].map(|gn| optional_g(system, NAME, gn));
        ffi::DCM_check_result::from(system.check_type(d_type.0, g))
    };
    let failed = ffi::DCM_check_result::from(CheckResult::Unknown);
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, failed, work) }
}

/// `DCM_check_directed(ds, gn1, gn2, values)` (0x39a900): `dimension_system::check(g1, g2, double *)` (0x3a1db0) calls
/// `DCM2_idim_sys_manager::check(DISTANCE, g1, g2, null, values, null)` (0x691970). Refer to `System::check_directed`
/// of the core. A null `values` gives the check of a plain DISTANCE. A null `gn1` stops the process: the part
/// replacement reads it with no check.
///
/// # Safety
///
/// `ds` must be a live system of this library, `gn1` a live g node of it, and `gn2` null or a live g node of it.
/// `values` must be null or point to two readable values.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_check_directed(
    ds: *mut ffi::dimension_system,
    gn1: *mut ffi::g_node,
    gn2: *mut ffi::g_node,
    values: *mut f64,
) -> ffi::DCM_check_result {
    const NAME: &str = "DCM_check_directed";
    let work = |system: &mut System<CApp>| {
        if gn1.is_null() || gn2.is_null() {
            fatal(
                NAME,
                "a g node is null, and the port has no check of one geometry with a direction",
            );
        }
        let (g1, g2) = (g_node(system, NAME, gn1), g_node(system, NAME, gn2));
        // SAFETY: the caller gives a null pointer or two readable values.
        let vector = (!values.is_null()).then(|| unsafe { values.cast::<[f64; 2]>().read_unaligned() });
        ffi::DCM_check_result::from(system.check_directed(g1, g2, vector))
    };
    let failed = ffi::DCM_check_result::from(CheckResult::Unknown);
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, failed, work) }
}

/// `DCM_check_dimension(ds, app_ptr, gn1, gn2, gn3, gn4)` (0x39a8e0): `dimension_system::check(void *, …)` (0x3a1930)
/// calls `DCM2_idim_sys_manager::check(app_ptr, g1, g2, g3, g4, null)` (0x690530). Refer to
/// `System::check_application_dimension` of the core. A null `gn1` or a null application pointer stops the process:
/// the part replacement reads the g node, and the function reads the type of the null dimension.
///
/// # Safety
///
/// `ds` must be a live system of this library, `gn1` a live g node of it, and each other g node null or a live g
/// node of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_check_dimension(
    ds: *mut ffi::dimension_system,
    app_ptr: *mut core::ffi::c_void,
    gn1: *mut ffi::g_node,
    gn2: *mut ffi::g_node,
    gn3: *mut ffi::g_node,
    gn4: *mut ffi::g_node,
) -> ffi::DCM_check_result {
    const NAME: &str = "DCM_check_dimension";
    let work = |system: &mut System<CApp>| {
        if gn1.is_null() || app_ptr.is_null() {
            fatal(
                NAME,
                "the first g node or the application pointer is null, and the original reads it with no check",
            );
        }
        let g = [gn1, gn2, gn3, gn4].map(|gn| optional_g(system, NAME, gn));
        let ad = dcm_types::AppPtr::from_raw(app_ptr);
        ffi::DCM_check_result::from(system.check_application_dimension(ad, g))
    };
    let failed = ffi::DCM_check_result::from(CheckResult::Unknown);
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, failed, work) }
}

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

/// The three nodes of the two equal distance enquiries. The original reads the partitions and the slots of the nodes
/// with no check, thus a null node or an r node stops the process.
fn equal_distance_nodes(
    system: &System<CApp>,
    name: &str,
    gn1: *mut ffi::g_node,
    gn2: *mut ffi::g_node,
    dn: *mut ffi::d_node,
) -> (Id<GNode>, Id<GNode>, Id<DNode>) {
    if gn1.is_null() || gn2.is_null() || dn.is_null() {
        fatal(name, "a node is null, and the original reads it with no check");
    }
    let g1 = g_node(system, name, gn1);
    let g2 = g_node(system, name, gn2);
    let NodeId::D(d) = node(system, name, dn.cast()) else {
        fatal(name, "the node is not a d node. Slot 228 of an r node has no port");
    };
    (g1, g2, d)
}

/// `DCM_equal_distance_help_point(ds, gn1, gn2, dn, point)` (0x39ab20): `dimension_system::equal_distance_help_point`
/// (0x3a5710) calls the manager (0x692bc0). Refer to `System::equal_distance_help_point` of the core. The function
/// writes the two values of `point` only if the core gives a point.
///
/// # Safety
///
/// `ds` must be a live system of this library, `gn1` and `gn2` live g nodes of it, and `dn` a live d node of it.
/// `point` must point to two writable values.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_equal_distance_help_point(
    ds: *mut ffi::dimension_system,
    gn1: *mut ffi::g_node,
    gn2: *mut ffi::g_node,
    dn: *mut ffi::d_node,
    point: *mut f64,
) {
    const NAME: &str = "DCM_equal_distance_help_point";
    let work = |system: &mut System<CApp>| {
        let (g1, g2, d) = equal_distance_nodes(system, NAME, gn1, gn2, dn);
        if let Some((x, y)) = system.equal_distance_help_point(g1, g2, d) {
            if point.is_null() {
                fatal(NAME, "the point is null, and the original writes it with no check");
            }
            // SAFETY: the caller guarantees two writable values at `point`.
            unsafe { point.cast::<[f64; 2]>().write_unaligned([x, y]) };
        }
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, (), work) }
}

/// `DCM_equal_distance_help_parameter(ds, gn1, gn2, dn, value)` (0x39ab30):
/// `dimension_system::equal_distance_help_parameter` (0x3a5900) calls the manager (0x692c00). Refer to
/// `System::equal_distance_help_parameter` of the core. The function writes `value` only if the core gives a value.
///
/// # Safety
///
/// `ds` must be a live system of this library, `gn1` and `gn2` live g nodes of it, and `dn` a live d node of it.
/// `value` must point to one writable value.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_equal_distance_help_parameter(
    ds: *mut ffi::dimension_system,
    gn1: *mut ffi::g_node,
    gn2: *mut ffi::g_node,
    dn: *mut ffi::d_node,
    value: *mut f64,
) -> c_int {
    const NAME: &str = "DCM_equal_distance_help_parameter";
    let work = |system: &mut System<CApp>| -> c_int {
        let (g1, g2, d) = equal_distance_nodes(system, NAME, gn1, gn2, dn);
        let (result, written) = system.equal_distance_help_parameter(g1, g2, d);
        if let Some(v) = written {
            if value.is_null() {
                fatal(NAME, "the value is null, and the original writes it with no check");
            }
            // SAFETY: the caller guarantees one writable value at `value`.
            unsafe { value.write_unaligned(v) };
        }
        result
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, 0, work) }
}
