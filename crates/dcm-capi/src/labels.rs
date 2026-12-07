//! The C functions that change one node with no solve: the text labels `DCM_set_*_label`, the resets `DCM_reset_*`,
//! and the change marks `DCM_changed_*`. Refer to `dcm_core::system::queries`.
//!
//! The original gives an r node to each function of a d node, and a variable to each function of a g node, because
//! `DCM2_r_node` is a `DCM2_d_node` and `DCM2_variable_g_node` is a `DCM2_g_node`. Thus these functions accept the two
//! kinds.

use core::ffi::{CStr, c_char, c_void};

use dcm_core::journal;
use dcm_core::system::System;
use dcm_core::system::queries::Walked;
use dcm_types::ffi;

use crate::accessors::{is_d, is_e, is_g, is_r, is_v, node_of};
use crate::equations::p_node;
use crate::frustum::CApp;
use crate::handles::NodeId;
use crate::system::with_system;

/// Return the walk node of a C node.
const fn walked(id: NodeId) -> Walked {
    match id {
        NodeId::G(g) => Walked::G(g),
        NodeId::V(v) => Walked::V(v),
        NodeId::D(d) => Walked::D(d),
        NodeId::R(r) => Walked::R(r),
        NodeId::E(e) => Walked::E(e),
        // The kinds of each caller exclude a p node: `DCM_set_p_label` and `DCM_reset_p` have their own path.
        NodeId::P(_) => panic!("a p node has no walk node"),
    }
}

/// The work of `DCM_set_*_label` for the kinds other than p: the manager does nothing for a null node. O(k) in the
/// bytes of the text.
///
/// # Safety
///
/// `ds` must be a live system of this library, `node` null or a live node of it, and `text` null or a C string.
unsafe fn set_label(
    ds: *mut ffi::dimension_system,
    name: &str,
    node: *mut c_void,
    kinds: &[fn(NodeId) -> bool],
    text: *const c_char,
) {
    // SAFETY: the caller guarantees that `text` is null or a C string that stays valid during the call.
    let text = (!text.is_null()).then(|| unsafe { CStr::from_ptr(text) });
    let work = |system: &mut System<CApp>| {
        if !node.is_null() {
            let id = node_of(system, name, node, kinds);
            system.set_label(walked(id), text);
        }
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, name, (), work) }
}

/// `DCM_set_g_label(ds, gn, text)` (0x39a970): the manager (0x6924e0). Refer to `System::set_label`.
///
/// # Safety
///
/// `ds` must be a live system of this library, `gn` null or a live g node or variable of it, and `text` null or a C
/// string.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_set_g_label(ds: *mut ffi::dimension_system, gn: *mut ffi::g_node, text: *const c_char) {
    // SAFETY: the caller obeys the contract of the helper.
    unsafe { set_label(ds, "DCM_set_g_label", gn.cast(), &[is_g, is_v], text) }
}

/// `DCM_set_d_label(ds, dn, text)` (0x39a980): the manager (0x692520). Refer to `System::set_label`.
///
/// # Safety
///
/// `ds` must be a live system of this library, `dn` null or a live d node or r node of it, and `text` null or a C
/// string.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_set_d_label(ds: *mut ffi::dimension_system, dn: *mut ffi::d_node, text: *const c_char) {
    // SAFETY: the caller obeys the contract of the helper.
    unsafe { set_label(ds, "DCM_set_d_label", dn.cast(), &[is_d, is_r], text) }
}

/// `DCM_set_r_label(ds, rn, text)` (0x39a990): the manager (0x692560). Refer to `System::set_label`.
///
/// # Safety
///
/// `ds` must be a live system of this library, `rn` null or a live r node of it, and `text` null or a C string.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_set_r_label(ds: *mut ffi::dimension_system, rn: *mut ffi::r_node, text: *const c_char) {
    // SAFETY: the caller obeys the contract of the helper.
    unsafe { set_label(ds, "DCM_set_r_label", rn.cast(), &[is_r], text) }
}

/// `DCM_set_v_label(ds, vn, text)` (0x39a9a0): `dimension_system::set_label(v_node *)` (0x3a3010) calls the manager
/// method of a g node. Refer to `System::set_label`.
///
/// # Safety
///
/// `ds` must be a live system of this library, `vn` null or a live variable or g node of it, and `text` null or a C
/// string.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_set_v_label(ds: *mut ffi::dimension_system, vn: *mut ffi::v_node, text: *const c_char) {
    // SAFETY: the caller obeys the contract of the helper.
    unsafe { set_label(ds, "DCM_set_v_label", vn.cast(), &[is_v, is_g], text) }
}

/// `DCM_set_e_label(ds, en, text)` (0x39a9b0): the manager (0x6925a0). Refer to `System::set_label`.
///
/// # Safety
///
/// `ds` must be a live system of this library, `en` null or a live e node of it, and `text` null or a C string.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_set_e_label(ds: *mut ffi::dimension_system, en: *mut ffi::e_node, text: *const c_char) {
    // SAFETY: the caller obeys the contract of the helper.
    unsafe { set_label(ds, "DCM_set_e_label", en.cast(), &[is_e], text) }
}

/// `DCM_set_p_label(ds, pn, text)` (0x39a9c0): the manager (0x6925e0) does nothing for a null node. A pointer that is
/// not a live p node stops the process. The label of a live p node has no port: the system fails with a named panic
/// (task B.2, part p).
///
/// # Safety
///
/// `ds` must be a live system of this library, and `pn` null or a live p node of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_set_p_label(ds: *mut ffi::dimension_system, pn: *mut ffi::p_node, text: *const c_char) {
    const NAME: &str = "DCM_set_p_label";
    let _ = text;
    let work = |system: &mut System<CApp>| {
        if !pn.is_null() {
            let p = p_node(system, NAME, pn);
            panic!("the label of the p node {p:?} (0x6925e0) comes with task B.2 (part p)");
        }
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, (), work) }
}

/// The work of `DCM_reset_*` and `DCM_changed_*`: find the node of `node` (one of `kinds`), and call `run`. The
/// manager of a reset reads the node with no check, thus a null node stops the process. A change mark does nothing
/// for a null node (`skip_null`).
///
/// # Safety
///
/// `ds` must be a live system of this library, and `node` a live node of it, or null with `skip_null`.
unsafe fn node_call(
    ds: *mut ffi::dimension_system,
    name: &str,
    node: *mut c_void,
    kinds: &[fn(NodeId) -> bool],
    skip_null: bool,
    run: impl FnOnce(&mut System<CApp>, Walked),
) {
    let work = |system: &mut System<CApp>| {
        if skip_null && node.is_null() {
            return;
        }
        let id = node_of(system, name, node, kinds);
        run(system, walked(id));
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, name, (), work) }
}

/// The work of `DCM_reset_*` for the kinds other than p, with the journal lines of `dimension_system::reset`
/// ([`journal::reset_node`]). The manager reads the node with no check, thus a null node stops the process.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `node` a live node of it.
unsafe fn reset_call(
    ds: *mut ffi::dimension_system,
    name: &'static str,
    node: *mut c_void,
    kinds: &[fn(NodeId) -> bool],
) {
    let work = |system: &mut System<CApp>| {
        let id = node_of(system, name, node, kinds);
        system.reset_node(walked(id));
    };
    let journalled = |s: &mut System<CApp>| journal::reset_node(s, name, node.addr(), work);
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, name, (), journalled) }
}

/// `DCM_reset_g(ds, gn)` (0x39acb0): `dimension_system::reset(g_node *)` (0x3a8a30) calls the manager (0x693650).
/// Refer to `System::reset_node`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `gn` a live g node or variable of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_reset_g(ds: *mut ffi::dimension_system, gn: *mut ffi::g_node) {
    // SAFETY: the caller obeys the contract of the helper.
    unsafe { reset_call(ds, "DCM_reset_g", gn.cast(), &[is_g, is_v]) }
}

/// `DCM_reset_d(ds, dn)` (0x39acc0): the manager (0x693680). Refer to `System::reset_node`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `dn` a live d node or r node of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_reset_d(ds: *mut ffi::dimension_system, dn: *mut ffi::d_node) {
    // SAFETY: the caller obeys the contract of the helper.
    unsafe { reset_call(ds, "DCM_reset_d", dn.cast(), &[is_d, is_r]) }
}

/// `DCM_reset_r(ds, rn)` (0x39acd0): the manager (0x6936b0). Refer to `System::reset_node`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `rn` a live r node of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_reset_r(ds: *mut ffi::dimension_system, rn: *mut ffi::r_node) {
    // SAFETY: the caller obeys the contract of the helper.
    unsafe { reset_call(ds, "DCM_reset_r", rn.cast(), &[is_r]) }
}

/// `DCM_reset_v(ds, vn)` (0x39ace0): `dimension_system::reset(v_node *)` (0x3a9030) calls the manager (0x693710).
/// Refer to `System::reset_node`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `vn` a live variable or g node of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_reset_v(ds: *mut ffi::dimension_system, vn: *mut ffi::v_node) {
    // SAFETY: the caller obeys the contract of the helper.
    unsafe { reset_call(ds, "DCM_reset_v", vn.cast(), &[is_v, is_g]) }
}

/// `DCM_reset_e(ds, en)` (0x39acf0): the manager (0x6936e0). Refer to `System::reset_node`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `en` a live e node of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_reset_e(ds: *mut ffi::dimension_system, en: *mut ffi::e_node) {
    // SAFETY: the caller obeys the contract of the helper.
    unsafe { reset_call(ds, "DCM_reset_e", en.cast(), &[is_e]) }
}

/// `DCM_reset_p(ds, pn)` (0x39ad00): the manager (0x693740) reads the node with no check. A pointer that is not a live
/// p node stops the process. Refer to `System::reset_p`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `pn` a live p node of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_reset_p(ds: *mut ffi::dimension_system, pn: *mut ffi::p_node) {
    const NAME: &str = "DCM_reset_p";
    let work = |system: &mut System<CApp>| {
        let p = p_node(system, NAME, pn);
        system.reset_p(p);
    };
    let journalled = |s: &mut System<CApp>| journal::reset_node(s, NAME, pn.addr(), work);
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, (), journalled) }
}

/// `DCM_changed_g(ds, gn, longevity)` (0x39ac60): the manager (0x6937c0) does nothing for a null node. Refer to
/// `System::changed_node` and `System::changed_g`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `gn` null or a live g node or variable of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_changed_g(
    ds: *mut ffi::dimension_system,
    gn: *mut ffi::g_node,
    changed_longevity: ffi::DCM_changed_longevity,
) {
    let run = |s: &mut System<CApp>, node| s.changed_node(node, changed_longevity.0);
    // SAFETY: the caller obeys the contract of the helper.
    unsafe { node_call(ds, "DCM_changed_g", gn.cast(), &[is_g, is_v], true, run) }
}

/// `DCM_changed_d(ds, dn, longevity)` (0x39ac70): the manager (0x693840) does nothing for a null node. Refer to
/// `System::changed_node` and `System::changed_d`. An r node goes to `System::changed_r`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `dn` null or a live d node or r node of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_changed_d(
    ds: *mut ffi::dimension_system,
    dn: *mut ffi::d_node,
    changed_longevity: ffi::DCM_changed_longevity,
) {
    let run = |s: &mut System<CApp>, node| s.changed_node(node, changed_longevity.0);
    // SAFETY: the caller obeys the contract of the helper.
    unsafe { node_call(ds, "DCM_changed_d", dn.cast(), &[is_d, is_r], true, run) }
}

/// `DCM_changed_r(ds, rn, longevity)` (0x39ac80): the manager (0x693920). Refer to `System::changed_node` and
/// `System::changed_r`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `rn` null or a live r node of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_changed_r(
    ds: *mut ffi::dimension_system,
    rn: *mut ffi::r_node,
    changed_longevity: ffi::DCM_changed_longevity,
) {
    let run = |s: &mut System<CApp>, node| s.changed_node(node, changed_longevity.0);
    // SAFETY: the caller obeys the contract of the helper.
    unsafe { node_call(ds, "DCM_changed_r", rn.cast(), &[is_r], true, run) }
}

/// `DCM_changed_e(ds, en, longevity)` (0x39ac90): the manager (0x693a00). Refer to `System::changed_node` and
/// `System::changed_e_node`.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `en` null or a live e node of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_changed_e(
    ds: *mut ffi::dimension_system,
    en: *mut ffi::e_node,
    changed_longevity: ffi::DCM_changed_longevity,
) {
    let run = |s: &mut System<CApp>, node| s.changed_node(node, changed_longevity.0);
    // SAFETY: the caller obeys the contract of the helper.
    unsafe { node_call(ds, "DCM_changed_e", en.cast(), &[is_e], true, run) }
}
