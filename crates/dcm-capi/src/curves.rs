//! The C functions of the splines and of the help parameters: `DCM_add_spline_g`, `DCM_help_parameter`,
//! `DCM_help_parameters`, and `DCM_spline_evaluator`.
//!
//! `DCM_help_parameter` gives the help parameter of a d node on an ellipse. The core has no splines and no
//! `help_parameters` (task B.3): each of these core entries panics. [`with_system`] catches the panic, the system
//! becomes failed, and the function gives its failure value. Thus a scenario of the oracle with such a call stops in
//! the same step on the port and on this library.

use core::ffi::{c_int, c_void};
use core::ptr::null_mut;

use dcm_core::system::System;
use dcm_core::system::curves::HelpDimension;
use dcm_types::AppPtr;
use dcm_types::ffi;

use crate::edit::g_node;
use crate::fatal;
use crate::frustum::CApp;
use crate::handles::NodeId;
use crate::query::node;
use crate::system::with_system;

/// Return the dimension of a `d_node *` that can also be an r node.
fn help_dimension(system: &System<CApp>, name: &str, dn: *mut ffi::d_node) -> HelpDimension {
    match node(system, name, dn.cast()) {
        NodeId::D(d) => HelpDimension::D(d),
        NodeId::R(r) => HelpDimension::R(r),
        _ => fatal(name, "the node is not a d node or an r node"),
    }
}

/// `DCM_add_spline_g(ds, app_ptr, bs_data, bs_status)` (0x39a6c0): a B-spline from a `DCM_bs_data`. Refer to
/// `System::add_spline_g` of the core.
///
/// # Safety
///
/// `ds` must be a live system of this library.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_add_spline_g(
    ds: *mut ffi::dimension_system,
    app_ptr: *mut c_void,
    bs_data: *mut ffi::DCM_bs_data,
    bs_status: *mut ffi::DCM_bs_status,
) -> *mut ffi::g_node {
    const NAME: &str = "DCM_add_spline_g";
    let _ = (bs_data, bs_status);
    let work = |system: &mut System<CApp>| -> *mut ffi::g_node { system.add_spline_g(AppPtr::from_raw(app_ptr)) };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, null_mut(), work) }
}

/// `DCM_help_parameter(ds, gn, dn)` (0x39ab00): the help parameter of `dn` on `gn`. Refer to
/// `System::help_parameter` of the core.
///
/// # Safety
///
/// `ds` must be a live system of this library. `gn` and `dn` must be live nodes of the system.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_help_parameter(
    ds: *mut ffi::dimension_system,
    gn: *mut ffi::g_node,
    dn: *mut ffi::d_node,
) -> f64 {
    const NAME: &str = "DCM_help_parameter";
    let work = |system: &mut System<CApp>| -> f64 {
        let g = g_node(system, NAME, gn);
        let d = help_dimension(system, NAME, dn);
        system.help_parameter(g, d)
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, 0.0, work) }
}

/// `DCM_help_parameters(ds, dn, values)` (0x39ab10): the two help parameters of `dn`. Refer to
/// `System::help_parameters` of the core.
///
/// # Safety
///
/// `ds` must be a live system of this library. `dn` must be a live node of the system.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_help_parameters(
    ds: *mut ffi::dimension_system,
    dn: *mut ffi::d_node,
    values: *mut f64,
) -> c_int {
    const NAME: &str = "DCM_help_parameters";
    let _ = values;
    let work = |system: &mut System<CApp>| -> c_int {
        let d = help_dimension(system, NAME, dn);
        system.help_parameters(d)
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, 0, work) }
}

/// `DCM_spline_evaluator(ds, gn, value, n, discontinuity_side, values)` (0x39a730): the point and the first `n`
/// derivatives of a spline. Refer to `System::spline_evaluator` of the core.
///
/// # Safety
///
/// `ds` must be a live system of this library. `gn` must be a live g node of the system.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_spline_evaluator(
    ds: *mut ffi::dimension_system,
    gn: *mut ffi::g_node,
    value: f64,
    n: c_int,
    discontinuity_side: ffi::DCM_discontinuity_side,
    values: *mut f64,
) -> ffi::DCM_bs_status {
    const NAME: &str = "DCM_spline_evaluator";
    let _ = values;
    let work = |system: &mut System<CApp>| -> ffi::DCM_bs_status {
        let g = g_node(system, NAME, gn);
        system.spline_evaluator(g, value, n, discontinuity_side.0)
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, ffi::DCM_bs_status::DCM_BS_STATUS_BAD_DATA, work) }
}
