//! The C functions of the status queries (task X.1, part s). Refer to `dcm_core::system::enquiries`.
//!
//! The manager reads each node that is not null with no check, thus a stale node stops the process. A failed system
//! gives the failure value of each function and writes no output.

use core::ffi::{c_int, c_void};

use dcm_core::model::arena::Id;
use dcm_core::system::System;
use dcm_core::system::enquiries::SingularList;
use dcm_core::system::nodes::DNode;
use dcm_core::system::queries::Walked;
use dcm_types::ffi;

use crate::accessors::{is_d, is_e, is_g, is_r, is_v, node_of};
use crate::fatal;
use crate::frustum::CApp;
use crate::handles::NodeId;
use crate::system::with_system;

/// The result of a function of the singular lists for a failed system: `DCM_DOS_FAILED`.
const DOS_FAILED: ffi::DCM_dos_status = ffi::DCM_dos_status::DCM_DOS_FAILED;

/// Return the C node of a node of a list.
const fn node_id(walked: Walked) -> NodeId {
    match walked {
        Walked::G(g) => NodeId::G(g),
        Walked::V(v) => NodeId::V(v),
        Walked::D(d) => NodeId::D(d),
        Walked::R(r) => NodeId::R(r),
        Walked::E(e) => NodeId::E(e),
        Walked::P(p) => NodeId::P(p),
    }
}

/// Stop the process for a null count: the original writes it with no null test. O(1).
fn null_count(name: &str, counts: *mut c_int) {
    if counts.is_null() {
        fatal(
            name,
            "the count argument is null, and the original writes it with no check",
        );
    }
}

/// The work of each singular list `DCM_list_singular_X_nodes(counts, n, ds, nodes, app_ptrs)`: write 0 into
/// `counts`, do the list of `run`, write the entries into the arrays that are not null, write the count, and return
/// the status. O(k) in the entries, plus the list.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `counts` a writable `int`. Each array must be null or have room
/// for n entries.
unsafe fn singular_list(
    ds: *mut ffi::dimension_system,
    name: &str,
    counts: *mut c_int,
    arrays: [*mut *mut c_void; 2],
    run: impl FnOnce(&System<CApp>) -> SingularList,
) -> ffi::DCM_dos_status {
    let [nodes, apps] = arrays;
    let work = |system: &mut System<CApp>| {
        null_count(name, counts);
        // SAFETY: the caller guarantees that `counts` is writable, and it is not null.
        unsafe { counts.write(0) };
        let result = run(system);
        for &(index, listed, app) in &result.walk.written {
            if !nodes.is_null() {
                let pointer = system.app.pointer(node_id(listed));
                // SAFETY: the caller guarantees that the array has room for n entries, and the core writes the entries
                // 0 thru n − 1 only.
                unsafe { nodes.add(index).write(pointer) };
            }
            if !apps.is_null() {
                // SAFETY: as above, for the array of the application pointers.
                unsafe { apps.add(index).write(app.as_raw()) };
            }
        }
        // SAFETY: as for the first write.
        unsafe { counts.write(result.walk.count) };
        ffi::DCM_dos_status(result.status)
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, name, DOS_FAILED, work) }
}

/// `DCM_list_singular_d_nodes(counts, n, ds, dns, app_ptrs)` (0x39b350): `dimension_system::list_singular_d_nodes`
/// (0x3b81e0) calls the manager (0x6973d0). Refer to `System::list_singular_d_nodes`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `counts` a writable `int`. Each array must be null or have room
/// for n entries.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_list_singular_d_nodes(
    counts: *mut c_int,
    n: c_int,
    ds: *mut ffi::dimension_system,
    dns: *mut *mut ffi::d_node,
    app_ptrs: *mut *mut c_void,
) -> ffi::DCM_dos_status {
    let arrays = [dns.cast(), app_ptrs];
    // SAFETY: the caller obeys the contract of the helper.
    unsafe {
        singular_list(ds, "DCM_list_singular_d_nodes", counts, arrays, |s| {
            s.list_singular_d_nodes(n)
        })
    }
}

/// `DCM_list_singular_r_nodes(counts, n, ds, rns, app_ptrs)` (0x39b360): the manager (0x697460). Refer to
/// `System::list_singular_r_nodes`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `counts` a writable `int`. Each array must be null or have room
/// for n entries.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_list_singular_r_nodes(
    counts: *mut c_int,
    n: c_int,
    ds: *mut ffi::dimension_system,
    rns: *mut *mut ffi::r_node,
    app_ptrs: *mut *mut c_void,
) -> ffi::DCM_dos_status {
    let arrays = [rns.cast(), app_ptrs];
    // SAFETY: the caller obeys the contract of the helper.
    unsafe {
        singular_list(ds, "DCM_list_singular_r_nodes", counts, arrays, |s| {
            s.list_singular_r_nodes(n)
        })
    }
}

/// `DCM_list_singular_e_nodes(counts, n, ds, ens, app_ptrs)` (0x39b370): the manager (0x6974f0). Refer to
/// `System::list_singular_e_nodes`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `counts` a writable `int`. Each array must be null or have room
/// for n entries.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_list_singular_e_nodes(
    counts: *mut c_int,
    n: c_int,
    ds: *mut ffi::dimension_system,
    ens: *mut *mut ffi::e_node,
    app_ptrs: *mut *mut c_void,
) -> ffi::DCM_dos_status {
    let arrays = [ens.cast(), app_ptrs];
    // SAFETY: the caller obeys the contract of the helper.
    unsafe {
        singular_list(ds, "DCM_list_singular_e_nodes", counts, arrays, |s| {
            s.list_singular_e_nodes(n)
        })
    }
}

/// `DCM_is_evaluated(ds)` (0x39ae10): `dimension_system::is_evaluated` (0x3b6640) calls the manager (0x698120).
/// Refer to `System::is_evaluated`. A failed system gives `DCM_EVALUATED_NONE`.
///
/// # Safety
///
/// `ds` must be a live system of this library.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_is_evaluated(ds: *mut ffi::dimension_system) -> ffi::DCM_evaluated_outcome {
    let failure = ffi::DCM_evaluated_outcome::DCM_EVALUATED_NONE;
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe {
        with_system(ds, "DCM_is_evaluated", failure, |s| {
            ffi::DCM_evaluated_outcome(s.is_evaluated())
        })
    }
}

/// The work of the two functions of a d node with one value: a null node gives `null`, else `run` gives the result
/// and the value that the original writes.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `dn` null or a live d node of it. `value` must be writable if
/// the original writes it.
unsafe fn d_value(
    ds: *mut ffi::dimension_system,
    name: &str,
    dn: *mut ffi::d_node,
    value: *mut f64,
    null: c_int,
    run: impl FnOnce(&mut System<CApp>, Id<DNode>) -> (i32, Option<f64>),
) -> c_int {
    let work = |system: &mut System<CApp>| {
        if dn.is_null() {
            return null;
        }
        let NodeId::D(d) = node_of(system, name, dn.cast(), &[is_d]) else {
            fatal(name, "the node is not a d node");
        };
        let (result, written) = run(system, d);
        if let Some(x) = written {
            // SAFETY: the caller guarantees that `value` is writable when the original writes it.
            unsafe { value.write(x) };
        }
        result
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, name, null, work) }
}

/// `DCM_measured_value(ds, dn, value)` (0x39ae80): `dimension_system::measured_value` (0x3b7300) calls the manager
/// (0x697250). A null node gives 1 (`DCM_MEASURED_STATUS_CANNOT_MEASURE`). Refer to `System::measured_value`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `dn` null or a live d node of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_measured_value(
    ds: *mut ffi::dimension_system,
    dn: *mut ffi::d_node,
    values: *mut f64,
) -> ffi::DCM_measured_status {
    // SAFETY: the caller obeys the contract of the helper.
    let result = unsafe { d_value(ds, "DCM_measured_value", dn, values, 1, |s, d| s.measured_value(d)) };
    ffi::DCM_measured_status(result)
}

/// `DCM_enquire_winding_angle(ds, dn, angle)` (0x39ae90): `dimension_system::enquire_winding_angle` (0x3b76c0)
/// calls the manager (0x697270). A null node gives 0. Refer to `System::enquire_winding_angle`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `dn` null or a live d node of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_enquire_winding_angle(
    ds: *mut ffi::dimension_system,
    dn: *mut ffi::d_node,
    values: *mut f64,
) -> c_int {
    // SAFETY: the caller obeys the contract of the helper.
    unsafe {
        d_value(ds, "DCM_enquire_winding_angle", dn, values, 0, |s, d| {
            s.enquire_winding_angle(d)
        })
    }
}

/// The result of a satisfied query for a failed system: `DCM_SS_NOT_CHECKED`.
const NOT_CHECKED: ffi::DCM_satisfied_status = ffi::DCM_satisfied_status::DCM_SS_NOT_CHECKED;

/// The work of the three satisfied queries of a node: a null node gives 2 (`DCM_SS_UNSUPPORTED_TYPE`), else `run`
/// gives the result for the node of `kind`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `node` null or a live node of it of the kind.
unsafe fn satisfied(
    ds: *mut ffi::dimension_system,
    name: &str,
    node: *mut c_void,
    kind: fn(NodeId) -> bool,
    run: impl FnOnce(&mut System<CApp>, NodeId) -> i32,
) -> ffi::DCM_satisfied_status {
    let work = |system: &mut System<CApp>| {
        if node.is_null() {
            return ffi::DCM_satisfied_status::DCM_SS_UNSUPPORTED_TYPE;
        }
        let id = node_of(system, name, node, &[kind]);
        ffi::DCM_satisfied_status(run(system, id))
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, name, NOT_CHECKED, work) }
}

/// `DCM_d_satisfied(ds, dn, linear, size)` (0x39aeb0): `dimension_system::satisfied(d_node *, double, double)`
/// (0x3b7a70) calls the manager (0x6faff0). Refer to `System::d_satisfied`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `dn` null or a live d node of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_d_satisfied(
    ds: *mut ffi::dimension_system,
    dn: *mut ffi::d_node,
    value1: f64,
    value2: f64,
) -> ffi::DCM_satisfied_status {
    const NAME: &str = "DCM_d_satisfied";
    // SAFETY: the caller obeys the contract of the helper.
    unsafe {
        satisfied(ds, NAME, dn.cast(), is_d, |s, id| match id {
            NodeId::D(d) => s.d_satisfied(d, value1, value2),
            _ => fatal(NAME, "the node is not a d node"),
        })
    }
}

/// `DCM_r_satisfied(ds, rn, linear, size)` (0x39aed0): `dimension_system::satisfied(r_node *, double, double)`
/// (0x3b7c60) calls the manager (0x6fb270). Refer to `System::r_satisfied`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `rn` null or a live r node of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_r_satisfied(
    ds: *mut ffi::dimension_system,
    rn: *mut ffi::r_node,
    value1: f64,
    value2: f64,
) -> ffi::DCM_satisfied_status {
    const NAME: &str = "DCM_r_satisfied";
    // SAFETY: the caller obeys the contract of the helper.
    unsafe {
        satisfied(ds, NAME, rn.cast(), is_r, |s, id| match id {
            NodeId::R(r) => s.r_satisfied(r, value1, value2),
            _ => fatal(NAME, "the node is not an r node"),
        })
    }
}

/// `DCM_e_satisfied(ds, en, linear, size)` (0x39aec0): `dimension_system::satisfied(e_node *, double, double)`
/// (0x3b7e50) calls the manager (0x6fb480). Refer to `System::e_satisfied`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `en` null or a live e node of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_e_satisfied(
    ds: *mut ffi::dimension_system,
    en: *mut ffi::e_node,
    value1: f64,
    value2: f64,
) -> ffi::DCM_satisfied_status {
    const NAME: &str = "DCM_e_satisfied";
    // SAFETY: the caller obeys the contract of the helper.
    unsafe {
        satisfied(ds, NAME, en.cast(), is_e, |s, id| match id {
            NodeId::E(e) => s.e_satisfied(e, value1, value2),
            _ => fatal(NAME, "the node is not an e node"),
        })
    }
}

/// `DCM_model_satisfied(ds, all, linear, size)` (0x39aea0): `dimension_system::model_satisfied(int, double, double)`
/// (0x3b7880) calls the manager (0x6fdd40) with `all != 0` and the last argument `true`. Refer to
/// `System::model_satisfied`.
///
/// # Safety
///
/// `ds` must be a live system of this library.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_model_satisfied(
    ds: *mut ffi::dimension_system,
    n: c_int,
    value1: f64,
    value2: f64,
) -> ffi::DCM_satisfied_status {
    let work = |s: &mut System<CApp>| ffi::DCM_satisfied_status(s.model_satisfied(n != 0, value1, value2));
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, "DCM_model_satisfied", NOT_CHECKED, work) }
}

/// `DCM_degree_of_singularity(ds, &degree)` (0x39b340): `dimension_system::degree_of_singularity` (0x3b8040) calls
/// the manager (0x697310), which writes 0 into `degree` first with no null test. Refer to
/// `System::degree_of_singularity`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `counts` a writable `int`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_degree_of_singularity(
    ds: *mut ffi::dimension_system,
    counts: *mut c_int,
) -> ffi::DCM_dos_status {
    let work = |s: &mut System<CApp>| {
        null_count("DCM_degree_of_singularity", counts);
        // SAFETY: the caller guarantees that `counts` is writable, and it is not null.
        unsafe { counts.write(0) };
        let (status, degree) = s.degree_of_singularity();
        // SAFETY: as above.
        unsafe { counts.write(degree) };
        ffi::DCM_dos_status(status)
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, "DCM_degree_of_singularity", DOS_FAILED, work) }
}

/// `DCM_freeze(ds, gn)` (0x39ab80): `dimension_system::freeze(g_node *)` (0x3a62e0) calls the manager (0x6930c0),
/// which does nothing for a null node. Refer to `System::freeze`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `gn` null or a live g node of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_freeze(ds: *mut ffi::dimension_system, gn: *mut ffi::g_node) {
    const NAME: &str = "DCM_freeze";
    let work = |system: &mut System<CApp>| {
        if !gn.is_null() {
            let g = crate::edit::g_node(system, NAME, gn);
            system.freeze(g);
        }
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, (), work) }
}

/// `DCM_erase_all(ds)` (0x39a680): `dimension_system::erase_all` (0x39c890). Refer to `System::erase_all_nodes`.
///
/// # Safety
///
/// `ds` must be a live system of this library. The application must not use the pointer of an erased node after
/// its `DCM_erased_node` callback.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_erase_all(ds: *mut ffi::dimension_system) {
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, "DCM_erase_all", (), System::erase_all_nodes) }
}

/// `DCM_underdefined_status(ds, gn)` (0x39aa80): `dimension_system::underdefined_status` (0x3a4510) calls the
/// manager (0x692a10). A null node gives 0. Refer to `System::underdefined_status`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `gn` null or a live g node or variable of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_underdefined_status(ds: *mut ffi::dimension_system, gn: *mut ffi::g_node) -> c_int {
    const NAME: &str = "DCM_underdefined_status";
    let work = |system: &mut System<CApp>| {
        if gn.is_null() {
            return 0;
        }
        match node_of(system, NAME, gn.cast(), &[is_g, is_v]) {
            NodeId::G(g) | NodeId::V(g) => system.underdefined_status(g),
            _ => fatal(NAME, "the node is not a g node or a variable"),
        }
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, 0, work) }
}
