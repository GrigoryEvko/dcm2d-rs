//! The C functions of the equation subsystem: variables (v nodes), equations (e nodes), and p nodes.
//!
//! Each function calls one entry of the core (`dcm_core::system::equations`). An entry that the core does not support
//! panics with its name. [`with_system`] catches the panic, the system becomes failed, and the function gives its
//! failure value. Thus a scenario of the oracle stops in the same step on the port and on this library.

use core::ffi::{c_int, c_void};
use core::ptr::null_mut;

use dcm_core::journal::{self, TermCoefficient};
use dcm_core::model::arena::Id;
use dcm_core::system::System;
use dcm_core::system::e_node::ENode;
use dcm_core::system::nodes::GNode;
use dcm_core::system::p_node::PNode;
use dcm_types::AppPtr;
use dcm_types::ffi;

use crate::edit::g_node;
use crate::fatal;
use crate::frustum::CApp;
use crate::handles::NodeId;
use crate::query::node;
use crate::system::with_system;

/// Return the core node of the C pointer of an e node, or stop the process if the pointer is not a live e node. O(1).
fn e_node(system: &System<CApp>, name: &str, pointer: *mut ffi::e_node) -> Id<ENode> {
    match node(system, name, pointer.cast()) {
        NodeId::E(e) => e,
        _ => fatal(name, "the node is not an e node"),
    }
}

/// Return the core node of the C pointer of a variable, or stop the process if the pointer is not a live variable.
/// O(1).
fn v_node(system: &System<CApp>, name: &str, pointer: *mut ffi::v_node) -> Id<GNode> {
    match node(system, name, pointer.cast()) {
        NodeId::V(v) => v,
        _ => fatal(name, "the node is not a v node"),
    }
}

/// Return the C pointer of a new variable of the core.
fn v_pointer(system: &System<CApp>, v: Id<GNode>) -> *mut ffi::v_node {
    system.app.pointer(NodeId::V(v)).cast()
}

/// Return the core node of the C pointer of a p node, or stop the process if the pointer is not a live p node. O(1).
pub(crate) fn p_node(system: &System<CApp>, name: &str, pointer: *mut ffi::p_node) -> Id<PNode> {
    match node(system, name, pointer.cast()) {
        NodeId::P(p) => p,
        _ => fatal(name, "the node is not a p node"),
    }
}

/// Return the C pointer of a p node of the core. The first call for a node makes its pointer. O(1) amortized.
fn p_pointer(system: &System<CApp>, p: Id<PNode>) -> *mut ffi::p_node {
    system.app.pointer(NodeId::P(p)).cast()
}

/// `DCM_add_v(ds, app_ptr)` (0x39a800): a free variable. Refer to `System::add_v` of the core.
///
/// # Safety
///
/// `ds` must be a live system of this library.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_add_v(ds: *mut ffi::dimension_system, app_ptr: *mut c_void) -> *mut ffi::v_node {
    const NAME: &str = "DCM_add_v";
    let work = |system: &mut System<CApp>| {
        let v = system.add_v(AppPtr::from_raw(app_ptr));
        v_pointer(system, v)
    };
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
        NodeId::D(d) => {
            let v = system.add_vd(AppPtr::from_raw(app_ptr), d);
            v_pointer(system, v)
        }
        _ => fatal(NAME, "the node is not a d node"),
    };
    let journalled = |s: &mut System<CApp>| journal::add_vd(s, app_ptr.addr(), dn.addr(), work);
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, null_mut(), journalled) }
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
        NodeId::R(r) => {
            let v = system.add_vr(AppPtr::from_raw(app_ptr), r);
            v_pointer(system, v)
        }
        _ => fatal(NAME, "the node is not an r node"),
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, null_mut(), work) }
}

/// `DCM_add_e(ds, app_ptr)` (0x39a830): an equation. Refer to `System::add_e` of the core. The result is null if the
/// core does not add the node.
///
/// # Safety
///
/// `ds` must be a live system of this library.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_add_e(ds: *mut ffi::dimension_system, app_ptr: *mut c_void) -> *mut ffi::e_node {
    const NAME: &str = "DCM_add_e";
    let work = |system: &mut System<CApp>| {
        system
            .add_e(AppPtr::from_raw(app_ptr))
            .map_or(null_mut(), |e| system.app.pointer(NodeId::E(e)).cast())
    };
    let journalled = |s: &mut System<CApp>| journal::add_e(s, app_ptr.addr(), work);
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, null_mut(), journalled) }
}

/// `DCM_add_v_to_e(ds, app_ptr, en, vn)` (0x39a860): add a variable to an equation. Refer to `System::add_v_to_e` of
/// the core.
///
/// # Safety
///
/// `ds` must be a live system of this library. `en` and `vn` must be a live e node and a live variable of the system.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_add_v_to_e(
    ds: *mut ffi::dimension_system,
    app_ptr: *mut c_void,
    en: *mut ffi::e_node,
    vn: *mut ffi::v_node,
) -> c_int {
    const NAME: &str = "DCM_add_v_to_e";
    let work = |system: &mut System<CApp>| {
        let e = e_node(system, NAME, en);
        let v = v_node(system, NAME, vn);
        system.add_v_to_e(AppPtr::from_raw(app_ptr), e, v)
    };
    let coefficient = TermCoefficient::App(app_ptr.addr());
    let journalled = |s: &mut System<CApp>| journal::add_term(s, NAME, coefficient, [en.addr(), vn.addr()], work);
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, 0, journalled) }
}

/// `DCM_add_e_value(ds, value)` (0x39a840): a linear equation with the fixed constant `value` and no application
/// pointer. Refer to `System::add_e_value` of the core. A failed system gives null.
///
/// # Safety
///
/// `ds` must be a live system of this library.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_add_e_value(ds: *mut ffi::dimension_system, value: f64) -> *mut ffi::e_node {
    const NAME: &str = "DCM_add_e_value";
    let work = |system: &mut System<CApp>| {
        let e = system.add_e_value(value);
        system.app.pointer(NodeId::E(e)).cast()
    };
    let journalled = |s: &mut System<CApp>| journal::add_e_value(s, value, work);
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, null_mut(), journalled) }
}

/// `DCM_add_e_pointer_value(ds, app_ptr, value)` (0x39a850): an equation with the application pointer `app_ptr` and
/// the fixed constant `value`. Refer to `System::add_e_pointer_value` of the core. A failed system gives null.
///
/// # Safety
///
/// `ds` must be a live system of this library.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_add_e_pointer_value(
    ds: *mut ffi::dimension_system,
    app_ptr: *mut c_void,
    value: f64,
) -> *mut ffi::e_node {
    const NAME: &str = "DCM_add_e_pointer_value";
    let work = |system: &mut System<CApp>| {
        let e = system.add_e_pointer_value(AppPtr::from_raw(app_ptr), value);
        system.app.pointer(NodeId::E(e)).cast()
    };
    let journalled = |s: &mut System<CApp>| journal::add_e_pointer_value(s, app_ptr.addr(), value, work);
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, null_mut(), journalled) }
}

/// `DCM_add_v_to_e_value(ds, value, en, vn)` (0x39a870): add the variable `vn` to the equation `en` with the fixed
/// coefficient `value`, or remove it. Refer to `System::add_v_to_e_value` of the core. The manager (0x68fd50) gives 0 for
/// a null node, with no other step. A failed system gives 0.
///
/// # Safety
///
/// `ds` must be a live system of this library. `en` and `vn` must be null or a live e node and a live variable of the
/// system.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_add_v_to_e_value(
    ds: *mut ffi::dimension_system,
    value: f64,
    en: *mut ffi::e_node,
    vn: *mut ffi::v_node,
) -> c_int {
    const NAME: &str = "DCM_add_v_to_e_value";
    let work = |system: &mut System<CApp>| {
        if en.is_null() || vn.is_null() {
            return 0;
        }
        let e = e_node(system, NAME, en);
        let v = v_node(system, NAME, vn);
        system.add_v_to_e_value(value, e, v)
    };
    let nodes = [en.addr(), vn.addr()];
    let journalled = |s: &mut System<CApp>| journal::add_term(s, NAME, TermCoefficient::Value(value), nodes, work);
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, 0, journalled) }
}

/// `DCM_add_dv(ds, app_ptr, gn, vn)` (0x39a7b0): `dimension_system::add_d(void *, g_node *, v_node *)` (0x39f5f0)
/// calls the manager `add_d(app_ptr, g, v, false)` (0x68e830), the function of `DCM_add_d`, with the variable as the
/// second g node. Refer to `System::add_dv` of the core. The manager returns null with no other step if a node is null.
/// A failed system gives null.
///
/// # Safety
///
/// `ds` must be a live system of this library. `gn` and `vn` must be null or a live g node and a live variable of the
/// system.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_add_dv(
    ds: *mut ffi::dimension_system,
    app_ptr: *mut c_void,
    gn: *mut ffi::g_node,
    vn: *mut ffi::v_node,
) -> *mut ffi::d_node {
    const NAME: &str = "DCM_add_dv";
    let work = |system: &mut System<CApp>| {
        if gn.is_null() || vn.is_null() {
            return null_mut();
        }
        let g = g_node(system, NAME, gn);
        let v = v_node(system, NAME, vn);
        system
            .add_dv(AppPtr::from_raw(app_ptr), g, v)
            .map_or(null_mut(), |d| system.app.pointer(NodeId::D(d)).cast())
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, null_mut(), work) }
}

/// `DCM_add_g_to_e(ds, app_ptr, en, gn)` (0x39a880): add a geometry to an equation. Refer to `System::add_g_to_e` of
/// the core.
///
/// # Safety
///
/// `ds` must be a live system of this library. `en` and `gn` must be a live e node and a live g node of the system.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_add_g_to_e(
    ds: *mut ffi::dimension_system,
    app_ptr: *mut c_void,
    en: *mut ffi::e_node,
    gn: *mut ffi::g_node,
) -> c_int {
    const NAME: &str = "DCM_add_g_to_e";
    let work = |system: &mut System<CApp>| {
        let e = e_node(system, NAME, en);
        let g = g_node(system, NAME, gn);
        system.add_g_to_e(AppPtr::from_raw(app_ptr), e, g)
    };
    let coefficient = TermCoefficient::App(app_ptr.addr());
    let journalled = |s: &mut System<CApp>| journal::add_term(s, NAME, coefficient, [en.addr(), gn.addr()], work);
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, 0, journalled) }
}

/// `DCM_add_p_to_e(ds, app_ptr, en, pn)` (0x39a890): add a p node to an equation. Refer to `System::add_p_to_e` of
/// the core, which makes no p node. The manager (0x68fec0) gives 0 for a null e node or a null p node, after the
/// reset of `dimension_system::add_p_to_e` (0x3a1010, `System::reset_for_add_p_to_e`).
///
/// # Safety
///
/// `ds` must be a live system of this library. `en` and `pn` must be null or a live e node and a live p node of the
/// system.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_add_p_to_e(
    ds: *mut ffi::dimension_system,
    app_ptr: *mut c_void,
    en: *mut ffi::e_node,
    pn: *mut ffi::p_node,
) -> c_int {
    const NAME: &str = "DCM_add_p_to_e";
    let work = |system: &mut System<CApp>| {
        if en.is_null() || pn.is_null() {
            system.reset_for_add_p_to_e();
            return 0;
        }
        let e = e_node(system, NAME, en);
        let p = p_node(system, NAME, pn);
        system.add_p_to_e(AppPtr::from_raw(app_ptr), e, p)
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, 0, work) }
}

/// `DCM_erase_e(ds, en)` (0x39a950): erase an equation. Refer to `System::erase_e` of the core. The manager returns with
/// no other step if the e node is null.
///
/// # Safety
///
/// `ds` must be a live system of this library. `en` must be null or a live e node of the system.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_erase_e(ds: *mut ffi::dimension_system, en: *mut ffi::e_node) {
    const NAME: &str = "DCM_erase_e";
    let work = |system: &mut System<CApp>| {
        if !en.is_null() {
            let e = e_node(system, NAME, en);
            system.erase_e(e);
        }
    };
    let journalled = |s: &mut System<CApp>| journal::erase(s, NAME, en.addr(), work);
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, (), journalled) }
}

/// `DCM_erase_v(ds, vn)` (0x39a940): erase a variable. Refer to `System::erase_v` of the core. The manager returns with
/// no other step if the variable is null.
///
/// # Safety
///
/// `ds` must be a live system of this library. `vn` must be null or a live variable of the system.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_erase_v(ds: *mut ffi::dimension_system, vn: *mut ffi::v_node) {
    const NAME: &str = "DCM_erase_v";
    let work = |system: &mut System<CApp>| {
        if !vn.is_null() {
            let v = v_node(system, NAME, vn);
            system.erase_v(v);
        }
    };
    let journalled = |s: &mut System<CApp>| journal::erase(s, NAME, vn.addr(), work);
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, (), journalled) }
}

/// `DCM_erase_p(ds, pn)` (0x39a960): erase a p node. Refer to `System::erase_p` of the core, which makes no p node.
/// The manager (0x6921e0) returns with no other step if the p node is null.
///
/// # Safety
///
/// `ds` must be a live system of this library. `pn` must be null or a live p node of the system.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_erase_p(ds: *mut ffi::dimension_system, pn: *mut ffi::p_node) {
    const NAME: &str = "DCM_erase_p";
    let work = |system: &mut System<CApp>| {
        if !pn.is_null() {
            let p = p_node(system, NAME, pn);
            system.erase_p(p);
        }
    };
    let journalled = |s: &mut System<CApp>| journal::erase(s, NAME, pn.addr(), work);
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, (), journalled) }
}

/// `DCM_status_e(ds, en)` (0x39aa60): the status of an equation. Refer to `System::status_e` of the core.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `en` a live e node of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_status_e(ds: *mut ffi::dimension_system, en: *mut ffi::e_node) -> ffi::d_node_status {
    const NAME: &str = "DCM_status_e";
    let work = |system: &mut System<CApp>| {
        let e = e_node(system, NAME, en);
        system.status_e(e)
    };
    let journalled = |s: &mut System<CApp>| ffi::d_node_status(journal::status(s, NAME, en.addr(), work));
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, ffi::d_node_status(0), journalled) }
}

/// `DCM_status_v(ds, vn)` (0x39aa50): the status of a variable. Refer to `System::status_v` of the core.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `vn` a live variable of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_status_v(ds: *mut ffi::dimension_system, vn: *mut ffi::v_node) -> ffi::g_node_status {
    const NAME: &str = "DCM_status_v";
    let work = |system: &mut System<CApp>| {
        let v = v_node(system, NAME, vn);
        system.status_v(v)
    };
    let journalled = |s: &mut System<CApp>| ffi::g_node_status(journal::status(s, NAME, vn.addr(), work));
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, ffi::g_node_status(0), journalled) }
}

/// `DCM_status_p(ds, pn)` (0x39aa70): the status of a p node. Refer to `System::status_p` of the core, which makes no p
/// node. The manager (0x692990) reads the p node with no null test.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `pn` a live p node of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_status_p(ds: *mut ffi::dimension_system, pn: *mut ffi::p_node) -> ffi::g_node_status {
    const NAME: &str = "DCM_status_p";
    let work = |system: &mut System<CApp>| {
        let p = p_node(system, NAME, pn);
        system.status_p(p)
    };
    let journalled = |s: &mut System<CApp>| ffi::g_node_status(journal::status(s, NAME, pn.addr(), work));
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, ffi::g_node_status(0), journalled) }
}

/// `DCM_value(ds, vn)` (0x39aae0): the value of a variable. Refer to `System::variable_value` of the core. The result
/// of a failed system is 0.0.
///
/// A residual callback of the same system can call this function during the solve, as COMSOL does. Then the reader of
/// the callback gives the value: refer to [`crate::solve_values`].
///
/// # Safety
///
/// `ds` must be a live system of this library, and `vn` a live variable of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_value(ds: *mut ffi::dimension_system, vn: *mut ffi::v_node) -> f64 {
    const NAME: &str = "DCM_value";
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    let app = unsafe { crate::system::app_address(ds) };
    if let Some(value) = crate::solve_values::value_in_callback(app, vn.cast()) {
        return value;
    }
    let work = |system: &mut System<CApp>| {
        let v = v_node(system, NAME, vn);
        system.variable_value(v)
    };
    let journalled = |s: &mut System<CApp>| journal::value(s, vn.addr(), work);
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, 0.0, journalled) }
}

/// `DCM_fix_p(ds, pn)` (0x39ab70): fix a p node. Refer to `System::fix_p` of the core, which makes no p node. The
/// manager (0x692f80) returns with no other step if the p node is null.
///
/// # Safety
///
/// `ds` must be a live system of this library. `pn` must be null or a live p node of the system.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_fix_p(ds: *mut ffi::dimension_system, pn: *mut ffi::p_node) {
    const NAME: &str = "DCM_fix_p";
    let work = |system: &mut System<CApp>| {
        if !pn.is_null() {
            let p = p_node(system, NAME, pn);
            system.fix_p(p);
        }
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, (), work) }
}

/// `DCM_add_dp(ds, app_ptr, pn1, pn2)` (0x39a7e0): the d node `DCM_EQUAL_PARAMETER` between two p nodes. Refer to
/// `System::add_dp` of the core, which gives null for a null p node.
///
/// # Safety
///
/// `ds` must be a live system of this library. `pn1` and `pn2` must be null or live p nodes of the system.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_add_dp(
    ds: *mut ffi::dimension_system,
    app_ptr: *mut c_void,
    pn1: *mut ffi::p_node,
    pn2: *mut ffi::p_node,
) -> *mut ffi::d_node {
    const NAME: &str = "DCM_add_dp";
    let work = |system: &mut System<CApp>| {
        let p1 = (!pn1.is_null()).then(|| p_node(system, NAME, pn1));
        let p2 = (!pn2.is_null()).then(|| p_node(system, NAME, pn2));
        system
            .add_dp(AppPtr::from_raw(app_ptr), p1, p2)
            .map_or(null_mut(), |d| system.app.pointer(NodeId::D(d)).cast())
    };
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
            NodeId::D(d) => system
                .parameter_node(AppPtr::from_raw(app_ptr), g, d)
                .map_or(null_mut(), |p| p_pointer(system, p)),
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
        NodeId::D(d) => system
            .parameter_node_at_end(AppPtr::from_raw(app_ptr), d, end.0)
            .map_or(null_mut(), |p| p_pointer(system, p)),
        _ => fatal(NAME, "the node is not a d node"),
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, null_mut(), work) }
}
