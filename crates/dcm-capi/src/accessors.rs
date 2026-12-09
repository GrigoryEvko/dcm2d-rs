//! The C functions that read or change one field of a node: `DCM_application_*_pointer`, `DCM_change_*_pointer`, and
//! `DCM_last_evaluation_type*`. Refer to `dcm_core::system::accessors`.
//!
//! The original gives an r node to each function of a d node, and a variable to each function of a g node, because
//! `DCM2_r_node` is a `DCM2_d_node` and `DCM2_variable_g_node` is a `DCM2_g_node`. Thus these functions accept the two
//! kinds.

use core::ffi::c_void;
use core::ptr::null_mut;

use dcm_core::journal;
use dcm_core::system::System;
use dcm_types::AppPtr;
use dcm_types::enums::EvaluationType;
use dcm_types::ffi;

use crate::equations::p_node;
use crate::fatal;
use crate::frustum::CApp;
use crate::handles::NodeId;
use crate::query::node;
use crate::system::with_system;

/// The result of `DCM_last_evaluation_type*` on a failed system: `DCM_EVAL_ABORTED`, the failure value of the solves
/// (refer to `crate::solve`). The original has no error path.
const ABORTED: ffi::DCM_evaluation_type = ffi::DCM_evaluation_type(EvaluationType::EvalAborted as i32);

/// Return the application pointer of a live node of the core. A d function accepts an r node, and a g function accepts
/// a variable. O(1).
fn pointer_of(system: &System<CApp>, id: NodeId) -> *mut c_void {
    match id {
        NodeId::G(g) | NodeId::V(g) => system.application_pointer_g(g),
        NodeId::D(d) => system.application_pointer_d(d),
        NodeId::R(r) => system.application_pointer_r(r),
        NodeId::E(e) => system.application_pointer_e(e),
        NodeId::P(p) => system.application_pointer_p(p),
    }
    .as_raw()
}

/// Write the application pointer of a live node of the core. O(n) in the part children of a g node.
fn change_of(system: &mut System<CApp>, id: NodeId, app: *mut c_void) {
    let app = AppPtr::from_raw(app);
    match id {
        NodeId::G(g) | NodeId::V(g) => system.change_pointer_g(g, app),
        NodeId::D(d) => system.change_pointer_d(d, app),
        NodeId::R(r) => system.change_pointer_r(r, app),
        NodeId::E(e) => system.change_pointer_e(e, app),
        NodeId::P(p) => system.change_pointer_p(p, app),
    }
}

/// Return the evaluation type of a live node of the core. O(1).
fn evaluation_type_of(system: &System<CApp>, id: NodeId) -> ffi::DCM_evaluation_type {
    ffi::DCM_evaluation_type(match id {
        NodeId::G(g) | NodeId::V(g) => system.last_evaluation_type_g(g),
        NodeId::D(d) => system.last_evaluation_type_d(d),
        NodeId::R(r) => system.last_evaluation_type_r(r),
        NodeId::E(e) => system.last_evaluation_type_e(e),
        NodeId::P(p) => system.last_evaluation_type_p(p),
    })
}

/// Return the node of `pointer` if its kind is one of `kinds`, or stop the process. O(1).
pub(crate) fn node_of(system: &System<CApp>, name: &str, pointer: *mut c_void, kinds: &[fn(NodeId) -> bool]) -> NodeId {
    let id = node(system, name, pointer);
    if !kinds.iter().any(|accept| accept(id)) {
        fatal(name, "the node is of a different kind");
    }
    id
}

/// Accept a g node.
pub(crate) const fn is_g(id: NodeId) -> bool {
    matches!(id, NodeId::G(_))
}

/// Accept a d node.
pub(crate) const fn is_d(id: NodeId) -> bool {
    matches!(id, NodeId::D(_))
}

/// Accept an r node.
pub(crate) const fn is_r(id: NodeId) -> bool {
    matches!(id, NodeId::R(_))
}

/// Accept an e node.
pub(crate) const fn is_e(id: NodeId) -> bool {
    matches!(id, NodeId::E(_))
}

/// Accept a variable.
pub(crate) const fn is_v(id: NodeId) -> bool {
    matches!(id, NodeId::V(_))
}

/// The work of `DCM_application_*_pointer` for the kinds other than p. The manager reads the node with no check. Thus
/// a null node stops the process. A failed system gives null.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `node` a live node of it.
unsafe fn application_pointer(
    ds: *mut ffi::dimension_system,
    (name, entry): (&'static str, &'static str),
    node: *mut c_void,
    kinds: &[fn(NodeId) -> bool],
) -> *mut c_void {
    let work = |system: &mut System<CApp>| pointer_of(system, node_of(system, name, node, kinds));
    let journalled = |s: &mut System<CApp>| journal::application_pointer(s, entry, node.addr(), work);
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, name, null_mut(), journalled) }
}

/// `DCM_application_g_pointer(ds, gn)` (0x39b050): `dimension_system::application_pointer(g_node *)` (0x3ace10) calls
/// the manager (0x6940a0). Refer to `System::application_pointer_g`. A null node stops the process.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `gn` a live g node or variable of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_application_g_pointer(
    ds: *mut ffi::dimension_system,
    gn: *mut ffi::g_node,
) -> *mut c_void {
    let names = ("DCM_application_g_pointer", "DCM_application_pointer_g");
    // SAFETY: the caller obeys the contract of the helper.
    unsafe { application_pointer(ds, names, gn.cast(), &[is_g, is_v]) }
}

/// `DCM_application_d_pointer(ds, dn)` (0x39b060): `dimension_system::application_pointer(d_node *)` (0x3acfb0) calls
/// the manager (0x6940c0). Refer to `System::application_pointer_d`. A null node stops the process.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `dn` a live d node or r node of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_application_d_pointer(
    ds: *mut ffi::dimension_system,
    dn: *mut ffi::d_node,
) -> *mut c_void {
    let names = ("DCM_application_d_pointer", "DCM_application_pointer_d");
    // SAFETY: the caller obeys the contract of the helper.
    unsafe { application_pointer(ds, names, dn.cast(), &[is_d, is_r]) }
}

/// `DCM_application_r_pointer(ds, rn)` (0x39b070): `dimension_system::application_pointer(r_node *)` (0x3ad150) calls
/// the manager (0x6940e0). Refer to `System::application_pointer_r`. A null node stops the process.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `rn` a live r node of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_application_r_pointer(
    ds: *mut ffi::dimension_system,
    rn: *mut ffi::r_node,
) -> *mut c_void {
    let names = ("DCM_application_r_pointer", "DCM_application_pointer_r");
    // SAFETY: the caller obeys the contract of the helper.
    unsafe { application_pointer(ds, names, rn.cast(), &[is_r]) }
}

/// `DCM_application_e_pointer(ds, en)` (0x39b080): `dimension_system::application_pointer(e_node *)` (0x3ad2f0) calls
/// the manager (0x694100). Refer to `System::application_pointer_e`. A null node stops the process.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `en` a live e node of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_application_e_pointer(
    ds: *mut ffi::dimension_system,
    en: *mut ffi::e_node,
) -> *mut c_void {
    let names = ("DCM_application_e_pointer", "DCM_application_pointer_e");
    // SAFETY: the caller obeys the contract of the helper.
    unsafe { application_pointer(ds, names, en.cast(), &[is_e]) }
}

/// `DCM_application_v_pointer(ds, vn)` (0x39b090): `dimension_system::application_pointer(v_node *)` (0x3ad490) calls
/// the manager (0x694120). Refer to `System::application_pointer_g`. A null node stops the process.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `vn` a live variable or g node of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_application_v_pointer(
    ds: *mut ffi::dimension_system,
    vn: *mut ffi::v_node,
) -> *mut c_void {
    let names = ("DCM_application_v_pointer", "DCM_application_pointer_v");
    // SAFETY: the caller obeys the contract of the helper.
    unsafe { application_pointer(ds, names, vn.cast(), &[is_v, is_g]) }
}

/// `DCM_application_p_pointer(ds, pn)` (0x39b0a0): `dimension_system::application_pointer(p_node *)` (0x3ad630) calls
/// the manager (0x694140). The core makes no p node, thus each pointer stops the process.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `pn` a live p node of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_application_p_pointer(
    ds: *mut ffi::dimension_system,
    pn: *mut ffi::p_node,
) -> *mut c_void {
    const NAME: &str = "DCM_application_p_pointer";
    let work = |system: &mut System<CApp>| system.application_pointer_p(p_node(system, NAME, pn)).as_raw();
    let journalled =
        |s: &mut System<CApp>| journal::application_pointer(s, "DCM_application_pointer_p", pn.addr(), work);
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, null_mut(), journalled) }
}

/// The work of `DCM_change_*_pointer` for the kinds other than p. The manager returns with no other step for a null
/// node.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `node` null or a live node of it.
unsafe fn change_pointer(
    ds: *mut ffi::dimension_system,
    name: &'static str,
    node: *mut c_void,
    kinds: &[fn(NodeId) -> bool],
    app_ptr: *mut c_void,
) {
    let work = |system: &mut System<CApp>| {
        if !node.is_null() {
            let id = node_of(system, name, node, kinds);
            change_of(system, id, app_ptr);
        }
    };
    let journalled = |s: &mut System<CApp>| journal::change_pointer(s, name, node.addr(), app_ptr.addr(), work);
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, name, (), journalled) }
}

/// `DCM_change_g_pointer(ds, gn, app_ptr)` (0x39af80): `dimension_system::change_pointer(g_node *, void *)` calls the
/// manager (0x693a40) with `false`. Refer to `System::change_pointer_g`. A null node does nothing.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `gn` null or a live g node or variable of it. The application must
/// accept the callbacks of the node with the new pointer.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_change_g_pointer(
    ds: *mut ffi::dimension_system,
    gn: *mut ffi::g_node,
    app_ptr: *mut c_void,
) {
    // SAFETY: the caller obeys the contract of the helper.
    unsafe { change_pointer(ds, "DCM_change_g_pointer", gn.cast(), &[is_g, is_v], app_ptr) }
}

/// `DCM_change_d_pointer(ds, dn, app_ptr)` (0x39af90): the manager (0x693ad0). Refer to `System::change_pointer_d`. A
/// null node does nothing.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `dn` null or a live d node or r node of it. The application must
/// accept the callbacks of the node with the new pointer.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_change_d_pointer(
    ds: *mut ffi::dimension_system,
    dn: *mut ffi::d_node,
    app_ptr: *mut c_void,
) {
    // SAFETY: the caller obeys the contract of the helper.
    unsafe { change_pointer(ds, "DCM_change_d_pointer", dn.cast(), &[is_d, is_r], app_ptr) }
}

/// `DCM_change_r_pointer(ds, rn, app_ptr)` (0x39afa0): the manager (0x693b10). Refer to `System::change_pointer_r`. A
/// null node does nothing.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `rn` null or a live r node of it. The application must accept the
/// callbacks of the node with the new pointer.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_change_r_pointer(
    ds: *mut ffi::dimension_system,
    rn: *mut ffi::r_node,
    app_ptr: *mut c_void,
) {
    // SAFETY: the caller obeys the contract of the helper.
    unsafe { change_pointer(ds, "DCM_change_r_pointer", rn.cast(), &[is_r], app_ptr) }
}

/// `DCM_change_v_pointer(ds, vn, app_ptr)` (0x39afb0): the manager (0x693b50). Refer to `System::change_pointer_g`. A
/// null node does nothing.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `vn` null or a live variable or g node of it. The application must
/// accept the callbacks of the node with the new pointer.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_change_v_pointer(
    ds: *mut ffi::dimension_system,
    vn: *mut ffi::v_node,
    app_ptr: *mut c_void,
) {
    // SAFETY: the caller obeys the contract of the helper.
    unsafe { change_pointer(ds, "DCM_change_v_pointer", vn.cast(), &[is_v, is_g], app_ptr) }
}

/// `DCM_change_e_pointer(ds, en, app_ptr)` (0x39afc0): the manager (0x693bd0). Refer to `System::change_pointer_e`. A
/// null node does nothing.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `en` null or a live e node of it. The application must accept the
/// callbacks of the node with the new pointer.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_change_e_pointer(
    ds: *mut ffi::dimension_system,
    en: *mut ffi::e_node,
    app_ptr: *mut c_void,
) {
    // SAFETY: the caller obeys the contract of the helper.
    unsafe { change_pointer(ds, "DCM_change_e_pointer", en.cast(), &[is_e], app_ptr) }
}

/// `DCM_change_p_pointer(ds, pn, app_ptr)` (0x39afd0): the manager (0x693b90). A null p node does nothing. The core
/// makes no p node, thus each other pointer stops the process.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `pn` null or a live p node of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_change_p_pointer(
    ds: *mut ffi::dimension_system,
    pn: *mut ffi::p_node,
    app_ptr: *mut c_void,
) {
    const NAME: &str = "DCM_change_p_pointer";
    let work = |system: &mut System<CApp>| {
        if !pn.is_null() {
            let p = p_node(system, NAME, pn);
            system.change_pointer_p(p, AppPtr::from_raw(app_ptr));
        }
    };
    let journalled = |s: &mut System<CApp>| journal::change_pointer(s, NAME, pn.addr(), app_ptr.addr(), work);
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, (), journalled) }
}

/// `DCM_last_evaluation_type(ds)` (0x39ae00): `dimension_system::last_evaluation_type()` (0x3b67c0) calls the manager
/// (0x696fc0). Refer to `System::last_evaluation_type`.
///
/// # Safety
///
/// `ds` must be a live system of this library.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_last_evaluation_type(ds: *mut ffi::dimension_system) -> ffi::DCM_evaluation_type {
    const NAME: &str = "DCM_last_evaluation_type";
    let work = |system: &mut System<CApp>| ffi::DCM_evaluation_type::from(system.last_evaluation_type()).0;
    let journalled =
        |s: &mut System<CApp>| ffi::DCM_evaluation_type(journal::last_evaluation_type(s, NAME, None, work));
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, ABORTED, journalled) }
}

/// The work of `DCM_last_evaluation_type_*` for the kinds other than p. For a null node, the manager gives the
/// evaluation type of the system.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `node` null or a live node of it.
unsafe fn evaluation_type(
    ds: *mut ffi::dimension_system,
    name: &'static str,
    node: *mut c_void,
    kinds: &[fn(NodeId) -> bool],
) -> ffi::DCM_evaluation_type {
    let work = |system: &mut System<CApp>| {
        if node.is_null() {
            return ffi::DCM_evaluation_type::from(system.last_evaluation_type()).0;
        }
        evaluation_type_of(system, node_of(system, name, node, kinds)).0
    };
    let journalled = |s: &mut System<CApp>| {
        ffi::DCM_evaluation_type(journal::last_evaluation_type(s, name, Some(node.addr()), work))
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, name, ABORTED, journalled) }
}

/// `DCM_last_evaluation_type_g(ds, gn)` (0x39ae20): the manager (0x696fd0). Refer to `System::last_evaluation_type_g`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `gn` null or a live g node or variable of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_last_evaluation_type_g(
    ds: *mut ffi::dimension_system,
    gn: *mut ffi::g_node,
) -> ffi::DCM_evaluation_type {
    // SAFETY: the caller obeys the contract of the helper.
    unsafe { evaluation_type(ds, "DCM_last_evaluation_type_g", gn.cast(), &[is_g, is_v]) }
}

/// `DCM_last_evaluation_type_d(ds, dn)` (0x39ae30): the manager (0x697050). Refer to `System::last_evaluation_type_d`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `dn` null or a live d node or r node of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_last_evaluation_type_d(
    ds: *mut ffi::dimension_system,
    dn: *mut ffi::d_node,
) -> ffi::DCM_evaluation_type {
    // SAFETY: the caller obeys the contract of the helper.
    unsafe { evaluation_type(ds, "DCM_last_evaluation_type_d", dn.cast(), &[is_d, is_r]) }
}

/// `DCM_last_evaluation_type_r(ds, rn)` (0x39ae40): the manager (0x6970d0). Refer to `System::last_evaluation_type_r`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `rn` null or a live r node of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_last_evaluation_type_r(
    ds: *mut ffi::dimension_system,
    rn: *mut ffi::r_node,
) -> ffi::DCM_evaluation_type {
    // SAFETY: the caller obeys the contract of the helper.
    unsafe { evaluation_type(ds, "DCM_last_evaluation_type_r", rn.cast(), &[is_r]) }
}

/// `DCM_last_evaluation_type_v(ds, vn)` (0x39ae50): `dimension_system::last_evaluation_type(v_node *)` (0x3b6e20) calls
/// the manager method of a g node (0x696fd0, read in the disassembly). Refer to `System::last_evaluation_type_g`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `vn` null or a live variable or g node of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_last_evaluation_type_v(
    ds: *mut ffi::dimension_system,
    vn: *mut ffi::v_node,
) -> ffi::DCM_evaluation_type {
    // SAFETY: the caller obeys the contract of the helper.
    unsafe { evaluation_type(ds, "DCM_last_evaluation_type_v", vn.cast(), &[is_v, is_g]) }
}

/// `DCM_last_evaluation_type_e(ds, en)` (0x39ae60): the manager (0x697150). Refer to `System::last_evaluation_type_e`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `en` null or a live e node of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_last_evaluation_type_e(
    ds: *mut ffi::dimension_system,
    en: *mut ffi::e_node,
) -> ffi::DCM_evaluation_type {
    // SAFETY: the caller obeys the contract of the helper.
    unsafe { evaluation_type(ds, "DCM_last_evaluation_type_e", en.cast(), &[is_e]) }
}

/// `DCM_last_evaluation_type_p(ds, pn)` (0x39ae70): `dimension_system::last_evaluation_type(p_node *)` (0x3b7160). A
/// null p node gives the evaluation type of the system. For a p node, the original reads outside the p node, and the
/// port gives the defined result of the p node method (refer to `System::last_evaluation_type_p_api`).
///
/// # Safety
///
/// `ds` must be a live system of this library, and `pn` null or a live p node of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_last_evaluation_type_p(
    ds: *mut ffi::dimension_system,
    pn: *mut ffi::p_node,
) -> ffi::DCM_evaluation_type {
    const NAME: &str = "DCM_last_evaluation_type_p";
    let work = |system: &mut System<CApp>| {
        if pn.is_null() {
            return ffi::DCM_evaluation_type::from(system.last_evaluation_type()).0;
        }
        system.last_evaluation_type_p_api(p_node(system, NAME, pn))
    };
    let journalled =
        |s: &mut System<CApp>| ffi::DCM_evaluation_type(journal::last_evaluation_type(s, NAME, Some(pn.addr()), work));
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, ABORTED, journalled) }
}
