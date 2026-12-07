//! The C functions that walk from one node to the nodes that it uses: `DCM_get_X_of_Y`. Refer to
//! `dcm_core::system::queries`.
//!
//! Each function writes the first n entries of the walk into the two arrays of the application, if they are not null,
//! and returns the count of all the entries. A function with no count writes a maximum of one entry. The manager reads
//! the node with no check, thus a null node or a stale node stops the process. A failed system gives 0.
//!
//! The original selects the walk by the class of the node, not by the C function. Thus a function of a g node accepts
//! a variable, and a function of a variable accepts a g node.

use core::ffi::{c_int, c_void};

use dcm_core::model::arena::Id;
use dcm_core::system::System;
use dcm_core::system::e_node::ENode;
use dcm_core::system::nodes::{DNode, GNode, RNode};
use dcm_core::system::p_node::PNode;
use dcm_core::system::queries::{Walk, Walked};
use dcm_types::ffi;

use crate::accessors::{is_d, is_e, is_g, is_r, is_v, node_of};
use crate::equations::p_node;
use crate::fatal;
use crate::frustum::CApp;
use crate::handles::NodeId;
use crate::system::with_system;

/// Return the C node of a node of a walk.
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

/// Return the core g node of a g node or a variable.
fn g_of(name: &str, id: NodeId) -> Id<GNode> {
    match id {
        NodeId::G(g) | NodeId::V(g) => g,
        _ => fatal(name, "the node is not a g node or a variable"),
    }
}

/// Return the core d node of a d node.
fn d_of(name: &str, id: NodeId) -> Id<DNode> {
    match id {
        NodeId::D(d) => d,
        _ => fatal(name, "the node is not a d node"),
    }
}

/// Return the core r node of an r node.
fn r_of(name: &str, id: NodeId) -> Id<RNode> {
    match id {
        NodeId::R(r) => r,
        _ => fatal(name, "the node is not an r node"),
    }
}

/// Return the core e node of an e node.
fn e_of(name: &str, id: NodeId) -> Id<ENode> {
    match id {
        NodeId::E(e) => e,
        _ => fatal(name, "the node is not an e node"),
    }
}

/// The work of each walk: find the node of `node` (one of `kinds`), do the walk of `run`, write the entries into the
/// arrays that are not null, and return the count. O(k) in the entries, plus the walk.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `node` a live node of it. Each array must be null or have room for
/// each entry that the original writes: n entries, or one entry for a function with no count.
unsafe fn walk(
    ds: *mut ffi::dimension_system,
    name: &str,
    node: *mut c_void,
    kinds: &[fn(NodeId) -> bool],
    arrays: [*mut *mut c_void; 2],
    run: impl FnOnce(&System<CApp>, NodeId) -> Walk,
) -> c_int {
    let work = |system: &mut System<CApp>| {
        let result = run(system, node_of(system, name, node, kinds));
        // SAFETY: the caller guarantees room in the arrays for each entry that the original writes.
        unsafe { write_entries(system, &result, arrays) };
        result.count
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, name, 0, work) }
}

/// Write the entries of a walk into the two arrays (the nodes, then the application pointers) that are not null. O(k)
/// in the entries.
///
/// # Safety
///
/// Each array must be null or have room for each entry of the walk.
unsafe fn write_entries(system: &System<CApp>, result: &Walk, arrays: [*mut *mut c_void; 2]) {
    let [nodes, apps] = arrays;
    for &(index, walked, app) in &result.written {
        if !nodes.is_null() {
            let pointer = system.app.pointer(node_id(walked));
            // SAFETY: the caller guarantees that the array has room for each entry that the original writes.
            unsafe { nodes.add(index).write(pointer) };
        }
        if !apps.is_null() {
            // SAFETY: as above, for the array of the application pointers.
            unsafe { apps.add(index).write(app.as_raw()) };
        }
    }
}

/// The work of each list `DCM_list_*_nodes`: do the list of `run`, write the entries into the arrays that are not
/// null, and return the count. `arrays` holds the nodes, the variables of the d nodes or r nodes (null for the other
/// lists), and the application pointers. O(k) in the entries, plus the list.
///
/// # Safety
///
/// `ds` must be a live system of this library. Each array must be null or have room for n entries.
unsafe fn list(
    ds: *mut ffi::dimension_system,
    name: &str,
    arrays: [*mut *mut c_void; 3],
    run: impl FnOnce(&System<CApp>) -> Walk,
) -> c_int {
    let [nodes, variables, apps] = arrays;
    let work = |system: &mut System<CApp>| {
        let result = run(system);
        for (k, &(index, listed, app)) in result.written.iter().enumerate() {
            if !nodes.is_null() {
                let pointer = system.app.pointer(node_id(listed));
                // SAFETY: the caller guarantees that the array has room for n entries, and the core writes the
                // entries 0 thru n − 1 only.
                unsafe { nodes.add(index).write(pointer) };
            }
            if !variables.is_null() {
                let variable = result.variables.get(k).copied().flatten();
                let pointer = variable.map_or(core::ptr::null_mut(), |v| system.app.pointer(node_id(v)));
                // SAFETY: as above, for the array of the variables.
                unsafe { variables.add(index).write(pointer) };
            }
            if !apps.is_null() {
                // SAFETY: as above, for the array of the application pointers.
                unsafe { apps.add(index).write(app.as_raw()) };
            }
        }
        result.count
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, name, 0, work) }
}

/// `DCM_list_g_nodes(n, ds, gns, app_ptrs)` (0x39aff0): `dimension_system::list_g_nodes` (0x3abdd0) calls the manager
/// (0x693d40) with the list type 0. Refer to `System::list_of_g_nodes`.
///
/// # Safety
///
/// `ds` must be a live system of this library. Each array must be null or have room for n entries.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_list_g_nodes(
    n: c_int,
    ds: *mut ffi::dimension_system,
    gns: *mut *mut ffi::g_node,
    app_ptrs: *mut *mut c_void,
) -> c_int {
    let arrays = [gns.cast(), core::ptr::null_mut(), app_ptrs];
    // SAFETY: the caller obeys the contract of the helper.
    unsafe { list(ds, "DCM_list_g_nodes", arrays, |s| s.list_of_g_nodes(n)) }
}

/// `DCM_list_d_nodes(n, ds, dns, vns, app_ptrs)` (0x39b000): `dimension_system::list_d_nodes` (0x3ac050) calls the
/// manager (0x693dd0) with the list type 0. Refer to `System::list_of_d_nodes`.
///
/// # Safety
///
/// `ds` must be a live system of this library. Each array must be null or have room for n entries.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_list_d_nodes(
    n: c_int,
    ds: *mut ffi::dimension_system,
    dns: *mut *mut ffi::d_node,
    vns: *mut *mut ffi::v_node,
    app_ptrs: *mut *mut c_void,
) -> c_int {
    let arrays = [dns.cast(), vns.cast(), app_ptrs];
    // SAFETY: the caller obeys the contract of the helper.
    unsafe { list(ds, "DCM_list_d_nodes", arrays, |s| s.list_of_d_nodes(n)) }
}

/// `DCM_list_r_nodes(n, ds, rns, vns, app_ptrs)` (0x39b010): the manager (0x693e80). Refer to
/// `System::list_of_r_nodes`.
///
/// # Safety
///
/// `ds` must be a live system of this library. Each array must be null or have room for n entries.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_list_r_nodes(
    n: c_int,
    ds: *mut ffi::dimension_system,
    rns: *mut *mut ffi::r_node,
    vns: *mut *mut ffi::v_node,
    app_ptrs: *mut *mut c_void,
) -> c_int {
    let arrays = [rns.cast(), vns.cast(), app_ptrs];
    // SAFETY: the caller obeys the contract of the helper.
    unsafe { list(ds, "DCM_list_r_nodes", arrays, |s| s.list_of_r_nodes(n)) }
}

/// `DCM_list_e_nodes(n, ds, ens, app_ptrs)` (0x39b020): the manager (0x693f20). Refer to `System::list_of_e_nodes`.
///
/// # Safety
///
/// `ds` must be a live system of this library. Each array must be null or have room for n entries.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_list_e_nodes(
    n: c_int,
    ds: *mut ffi::dimension_system,
    ens: *mut *mut ffi::e_node,
    app_ptrs: *mut *mut c_void,
) -> c_int {
    let arrays = [ens.cast(), core::ptr::null_mut(), app_ptrs];
    // SAFETY: the caller obeys the contract of the helper.
    unsafe { list(ds, "DCM_list_e_nodes", arrays, |s| s.list_of_e_nodes(n)) }
}

/// `DCM_list_v_nodes(n, ds, vns, app_ptrs)` (0x39b030): the manager (0x693fa0). Refer to `System::list_of_v_nodes`.
///
/// # Safety
///
/// `ds` must be a live system of this library. Each array must be null or have room for n entries.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_list_v_nodes(
    n: c_int,
    ds: *mut ffi::dimension_system,
    vns: *mut *mut ffi::v_node,
    app_ptrs: *mut *mut c_void,
) -> c_int {
    let arrays = [vns.cast(), core::ptr::null_mut(), app_ptrs];
    // SAFETY: the caller obeys the contract of the helper.
    unsafe { list(ds, "DCM_list_v_nodes", arrays, |s| s.list_of_v_nodes(n)) }
}

/// `DCM_list_p_nodes(n, ds, pns, app_ptrs)` (0x39b040): the manager (0x694020). Refer to `System::list_of_p_nodes`.
///
/// # Safety
///
/// `ds` must be a live system of this library. Each array must be null or have room for n entries.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_list_p_nodes(
    n: c_int,
    ds: *mut ffi::dimension_system,
    pns: *mut *mut ffi::p_node,
    app_ptrs: *mut *mut c_void,
) -> c_int {
    let arrays = [pns.cast(), core::ptr::null_mut(), app_ptrs];
    // SAFETY: the caller obeys the contract of the helper.
    unsafe { list(ds, "DCM_list_p_nodes", arrays, |s| s.list_of_p_nodes(n)) }
}

/// The work of the walks from a p node: the manager reads the node with no check, thus a pointer that is not a live p
/// node stops the process. Then the walk of `run`, the entries into the arrays that are not null, and the count. O(k)
/// in the entries.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `pn` a live p node of it. Each array must be null or have room for
/// each entry that the original writes.
unsafe fn walk_of_p(
    ds: *mut ffi::dimension_system,
    name: &str,
    pn: *mut ffi::p_node,
    arrays: [*mut *mut c_void; 2],
    run: impl FnOnce(&System<CApp>, Id<PNode>) -> Walk,
) -> c_int {
    let work = |system: &mut System<CApp>| {
        let result = run(system, p_node(system, name, pn));
        // SAFETY: the caller guarantees room in the arrays for each entry that the original writes.
        unsafe { write_entries(system, &result, arrays) };
        result.count
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, name, 0, work) }
}

/// `DCM_get_d_of_g(ds, gn, n, dns, app_ptrs)` (0x39b0c0): `dimension_system::get_d_of_g` (0x3ada90) calls the manager
/// (0x6977f0). Refer to `System::get_d_of_g`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `gn` a live g node or variable of it. Each array must be null or
/// have room for n entries.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_get_d_of_g(
    ds: *mut ffi::dimension_system,
    gn: *mut ffi::g_node,
    n: c_int,
    dns: *mut *mut ffi::d_node,
    app_ptrs: *mut *mut c_void,
) -> c_int {
    const NAME: &str = "DCM_get_d_of_g";
    // SAFETY: the caller obeys the contract of the helper.
    unsafe {
        walk(ds, NAME, gn.cast(), &[is_g, is_v], [dns.cast(), app_ptrs], |s, id| {
            s.get_d_of_g(g_of(NAME, id), n)
        })
    }
}

/// `DCM_get_d_of_p(ds, pn, n, dns, app_ptrs)` (0x39b1c0): the manager (0x697f30) calls `DCM2_p_node::get_d`. Refer to
/// `System::get_d_of_p`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `pn` a live p node of it. Each array must be null or have room for
/// n entries.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_get_d_of_p(
    ds: *mut ffi::dimension_system,
    pn: *mut ffi::p_node,
    n: c_int,
    dns: *mut *mut ffi::d_node,
    app_ptrs: *mut *mut c_void,
) -> c_int {
    let arrays = [dns.cast(), app_ptrs];
    // SAFETY: the caller obeys the contract of the helper.
    unsafe { walk_of_p(ds, "DCM_get_d_of_p", pn, arrays, |s, p| s.get_d_of_p(p, n)) }
}

/// `DCM_get_d_of_v(ds, vn, n, dns, app_ptrs)` (0x39b1a0): the manager (0x697e80). Refer to `System::get_d_of_v`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `vn` a live variable or g node of it. Each array must be null or
/// have room for n entries.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_get_d_of_v(
    ds: *mut ffi::dimension_system,
    vn: *mut ffi::v_node,
    n: c_int,
    dns: *mut *mut ffi::d_node,
    app_ptrs: *mut *mut c_void,
) -> c_int {
    const NAME: &str = "DCM_get_d_of_v";
    // SAFETY: the caller obeys the contract of the helper.
    unsafe {
        walk(ds, NAME, vn.cast(), &[is_v, is_g], [dns.cast(), app_ptrs], |s, id| {
            s.get_d_of_v(g_of(NAME, id), n)
        })
    }
}

/// `DCM_get_e_of_g(ds, gn, n, ens, app_ptrs)` (0x39b0e0): the manager (0x6979d0). Refer to `System::get_e_of_g`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `gn` a live g node or variable of it. Each array must be null or
/// have room for n entries.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_get_e_of_g(
    ds: *mut ffi::dimension_system,
    gn: *mut ffi::g_node,
    n: c_int,
    ens: *mut *mut ffi::e_node,
    app_ptrs: *mut *mut c_void,
) -> c_int {
    const NAME: &str = "DCM_get_e_of_g";
    // SAFETY: the caller obeys the contract of the helper.
    unsafe {
        walk(ds, NAME, gn.cast(), &[is_g, is_v], [ens.cast(), app_ptrs], |s, id| {
            s.get_e_of_g(g_of(NAME, id), n)
        })
    }
}

/// `DCM_get_e_of_p(ds, pn, n, ens, app_ptrs)` (0x39b1e0): the manager (0x697fa0) calls `DCM2_p_node::get_e`. Refer to
/// `System::get_e_of_p`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `pn` a live p node of it. Each array must be null or have room for
/// n entries.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_get_e_of_p(
    ds: *mut ffi::dimension_system,
    pn: *mut ffi::p_node,
    n: c_int,
    ens: *mut *mut ffi::e_node,
    app_ptrs: *mut *mut c_void,
) -> c_int {
    let arrays = [ens.cast(), app_ptrs];
    // SAFETY: the caller obeys the contract of the helper.
    unsafe { walk_of_p(ds, "DCM_get_e_of_p", pn, arrays, |s, p| s.get_e_of_p(p, n)) }
}

/// `DCM_get_e_of_v(ds, vn, n, ens, app_ptrs)` (0x39b1b0): the manager (0x697ef0). Refer to `System::get_e_of_v`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `vn` a live variable or g node of it. Each array must be null or
/// have room for n entries.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_get_e_of_v(
    ds: *mut ffi::dimension_system,
    vn: *mut ffi::v_node,
    n: c_int,
    ens: *mut *mut ffi::e_node,
    app_ptrs: *mut *mut c_void,
) -> c_int {
    const NAME: &str = "DCM_get_e_of_v";
    // SAFETY: the caller obeys the contract of the helper.
    unsafe {
        walk(ds, NAME, vn.cast(), &[is_v, is_g], [ens.cast(), app_ptrs], |s, id| {
            s.get_e_of_v(g_of(NAME, id), n)
        })
    }
}

/// `DCM_get_g_of_d(ds, dn, n, gns, app_ptrs)` (0x39b110): the manager (0x697be0). Refer to `System::get_g_of_d`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `dn` a live d node of it. Each array must be null or have room for
/// n entries.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_get_g_of_d(
    ds: *mut ffi::dimension_system,
    dn: *mut ffi::d_node,
    n: c_int,
    gns: *mut *mut ffi::g_node,
    app_ptrs: *mut *mut c_void,
) -> c_int {
    const NAME: &str = "DCM_get_g_of_d";
    // SAFETY: the caller obeys the contract of the helper.
    unsafe {
        walk(ds, NAME, dn.cast(), &[is_d], [gns.cast(), app_ptrs], |s, id| {
            s.get_g_of_d(d_of(NAME, id), n)
        })
    }
}

/// `DCM_get_g_of_e(ds, en, n, gns, app_ptrs)` (0x39b160): the manager (0x697d80). Refer to `System::get_g_of_e`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `en` a live e node of it. Each array must be null or have room for
/// n entries.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_get_g_of_e(
    ds: *mut ffi::dimension_system,
    en: *mut ffi::e_node,
    n: c_int,
    gns: *mut *mut ffi::g_node,
    app_ptrs: *mut *mut c_void,
) -> c_int {
    const NAME: &str = "DCM_get_g_of_e";
    // SAFETY: the caller obeys the contract of the helper.
    unsafe {
        walk(ds, NAME, en.cast(), &[is_e], [gns.cast(), app_ptrs], |s, id| {
            s.get_g_of_e(e_of(NAME, id), n)
        })
    }
}

/// `DCM_get_g_of_g(ds, gn, n, gns, app_ptrs)` (0x39b0b0): the manager (0x697580). Refer to `System::get_g_of_g`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `gn` a live g node or variable of it. Each array must be null or
/// have room for n entries.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_get_g_of_g(
    ds: *mut ffi::dimension_system,
    gn: *mut ffi::g_node,
    n: c_int,
    gns: *mut *mut ffi::g_node,
    app_ptrs: *mut *mut c_void,
) -> c_int {
    const NAME: &str = "DCM_get_g_of_g";
    // SAFETY: the caller obeys the contract of the helper.
    unsafe {
        walk(ds, NAME, gn.cast(), &[is_g, is_v], [gns.cast(), app_ptrs], |s, id| {
            s.get_g_of_g(g_of(NAME, id), n)
        })
    }
}

/// `DCM_get_g_of_p(ds, pn, gns, app_ptrs)` (0x39b1d0): the manager (0x697f70) calls `DCM2_p_node::get_g`. Refer to
/// `System::get_g_of_p`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `pn` a live p node of it. Each array must be null or have room for
/// one entry.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_get_g_of_p(
    ds: *mut ffi::dimension_system,
    pn: *mut ffi::p_node,
    gns: *mut *mut ffi::g_node,
    app_ptrs: *mut *mut c_void,
) -> c_int {
    let arrays = [gns.cast(), app_ptrs];
    // SAFETY: the caller obeys the contract of the helper.
    unsafe { walk_of_p(ds, "DCM_get_g_of_p", pn, arrays, |s, p| s.get_g_of_p(p)) }
}

/// `DCM_get_g_of_r(ds, rn, gns, app_ptrs)` (0x39b140): the manager (0x697d20). Refer to `System::get_g_of_r`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `rn` a live r node of it. Each array must be null or have room for
/// one entry.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_get_g_of_r(
    ds: *mut ffi::dimension_system,
    rn: *mut ffi::r_node,
    gns: *mut *mut ffi::g_node,
    app_ptrs: *mut *mut c_void,
) -> c_int {
    const NAME: &str = "DCM_get_g_of_r";
    // SAFETY: the caller obeys the contract of the helper.
    unsafe {
        walk(ds, NAME, rn.cast(), &[is_r], [gns.cast(), app_ptrs], |s, id| {
            s.get_g_of_r(r_of(NAME, id))
        })
    }
}

/// `DCM_get_p_of_d(ds, dn, n, pns, app_ptrs)` (0x39b130): the manager (0x697c90). Refer to `System::get_p_of_d`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `dn` a live d node of it. Each array must be null or have room for
/// n entries.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_get_p_of_d(
    ds: *mut ffi::dimension_system,
    dn: *mut ffi::d_node,
    n: c_int,
    pns: *mut *mut ffi::p_node,
    app_ptrs: *mut *mut c_void,
) -> c_int {
    const NAME: &str = "DCM_get_p_of_d";
    let _ = n;
    // SAFETY: the caller obeys the contract of the helper.
    unsafe {
        walk(ds, NAME, dn.cast(), &[is_d], [pns.cast(), app_ptrs], |s, id| {
            s.get_p_of_d(d_of(NAME, id))
        })
    }
}

/// `DCM_get_p_of_e(ds, en, n, pns, app_ptrs)` (0x39b180): the manager (0x697e40). Refer to `System::get_p_of_e`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `en` a live e node of it. Each array must be null or have room for
/// n entries.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_get_p_of_e(
    ds: *mut ffi::dimension_system,
    en: *mut ffi::e_node,
    n: c_int,
    pns: *mut *mut ffi::p_node,
    app_ptrs: *mut *mut c_void,
) -> c_int {
    const NAME: &str = "DCM_get_p_of_e";
    let _ = n;
    // SAFETY: the caller obeys the contract of the helper.
    unsafe {
        walk(ds, NAME, en.cast(), &[is_e], [pns.cast(), app_ptrs], |s, id| {
            s.get_p_of_e(e_of(NAME, id))
        })
    }
}

/// `DCM_get_p_of_g(ds, gn, n, pns, app_ptrs)` (0x39b0f0): the manager (0x697b70). Refer to `System::get_p_of_g`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `gn` a live g node or variable of it. Each array must be null or
/// have room for n entries.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_get_p_of_g(
    ds: *mut ffi::dimension_system,
    gn: *mut ffi::g_node,
    n: c_int,
    pns: *mut *mut ffi::p_node,
    app_ptrs: *mut *mut c_void,
) -> c_int {
    const NAME: &str = "DCM_get_p_of_g";
    let _ = n;
    // SAFETY: the caller obeys the contract of the helper.
    unsafe {
        walk(ds, NAME, gn.cast(), &[is_g, is_v], [pns.cast(), app_ptrs], |s, id| {
            s.get_p_of_g(g_of(NAME, id))
        })
    }
}

/// `DCM_get_r_of_g(ds, gn, n, rns, app_ptrs)` (0x39b0d0): the manager (0x697990). Refer to `System::get_r_of_g`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `gn` a live g node or variable of it. Each array must be null or
/// have room for n entries, and for one entry with a variable.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_get_r_of_g(
    ds: *mut ffi::dimension_system,
    gn: *mut ffi::g_node,
    n: c_int,
    rns: *mut *mut ffi::r_node,
    app_ptrs: *mut *mut c_void,
) -> c_int {
    const NAME: &str = "DCM_get_r_of_g";
    // SAFETY: the caller obeys the contract of the helper.
    unsafe {
        walk(ds, NAME, gn.cast(), &[is_g, is_v], [rns.cast(), app_ptrs], |s, id| {
            s.get_r_of_g(g_of(NAME, id), n)
        })
    }
}

/// `DCM_get_r_of_v(ds, vn, rns, app_ptrs)` (0x39b190): the manager (0x697ec0). Refer to `System::get_r_of_v`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `vn` a live variable or g node of it. Each array must be null or
/// have room for one entry.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_get_r_of_v(
    ds: *mut ffi::dimension_system,
    vn: *mut ffi::v_node,
    rns: *mut *mut ffi::r_node,
    app_ptrs: *mut *mut c_void,
) -> c_int {
    const NAME: &str = "DCM_get_r_of_v";
    // SAFETY: the caller obeys the contract of the helper.
    unsafe {
        walk(ds, NAME, vn.cast(), &[is_v, is_g], [rns.cast(), app_ptrs], |s, id| {
            s.get_r_of_v(g_of(NAME, id))
        })
    }
}

/// `DCM_get_s_of_g(ds, gn, gns, app_ptrs)` (0x39b100): the manager (0x697bb0). Refer to `System::get_s_of_g`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `gn` a live g node or variable of it. Each array must be null or
/// have room for one entry.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_get_s_of_g(
    ds: *mut ffi::dimension_system,
    gn: *mut ffi::g_node,
    gns: *mut *mut ffi::g_node,
    app_ptrs: *mut *mut c_void,
) -> c_int {
    const NAME: &str = "DCM_get_s_of_g";
    // SAFETY: the caller obeys the contract of the helper.
    unsafe {
        walk(ds, NAME, gn.cast(), &[is_g, is_v], [gns.cast(), app_ptrs], |s, id| {
            s.get_s_of_g(g_of(NAME, id))
        })
    }
}

/// `DCM_get_v_of_d(ds, dn, vns, app_ptrs)` (0x39b120): the manager (0x697c60). Refer to `System::get_v_of_d`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `dn` a live d node of it. Each array must be null or have room for
/// one entry.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_get_v_of_d(
    ds: *mut ffi::dimension_system,
    dn: *mut ffi::d_node,
    vns: *mut *mut ffi::v_node,
    app_ptrs: *mut *mut c_void,
) -> c_int {
    const NAME: &str = "DCM_get_v_of_d";
    // SAFETY: the caller obeys the contract of the helper.
    unsafe {
        walk(ds, NAME, dn.cast(), &[is_d], [vns.cast(), app_ptrs], |s, id| {
            s.get_v_of_d(d_of(NAME, id))
        })
    }
}

/// `DCM_get_v_of_e(ds, en, n, vns, app_ptrs)` (0x39b170): the manager (0x697e00). Refer to `System::get_v_of_e`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `en` a live e node of it. Each array must be null or have room for
/// n entries.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_get_v_of_e(
    ds: *mut ffi::dimension_system,
    en: *mut ffi::e_node,
    n: c_int,
    vns: *mut *mut ffi::v_node,
    app_ptrs: *mut *mut c_void,
) -> c_int {
    const NAME: &str = "DCM_get_v_of_e";
    // SAFETY: the caller obeys the contract of the helper.
    unsafe {
        walk(ds, NAME, en.cast(), &[is_e], [vns.cast(), app_ptrs], |s, id| {
            s.get_v_of_e(e_of(NAME, id), n)
        })
    }
}

/// `DCM_get_v_of_r(ds, rn, vns, app_ptrs)` (0x39b150): the manager (0x697d50). Refer to `System::get_v_of_r`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `rn` a live r node of it. Each array must be null or have room for
/// one entry.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_get_v_of_r(
    ds: *mut ffi::dimension_system,
    rn: *mut ffi::r_node,
    vns: *mut *mut ffi::v_node,
    app_ptrs: *mut *mut c_void,
) -> c_int {
    const NAME: &str = "DCM_get_v_of_r";
    // SAFETY: the caller obeys the contract of the helper.
    unsafe {
        walk(ds, NAME, rn.cast(), &[is_r], [vns.cast(), app_ptrs], |s, id| {
            s.get_v_of_r(r_of(NAME, id))
        })
    }
}
