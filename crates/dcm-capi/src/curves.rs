//! The C functions of the splines and of the help parameters: `DCM_add_spline_g`, `DCM_help_parameter`,
//! `DCM_help_parameters`, and `DCM_spline_evaluator`.
//!
//! `DCM_help_parameter` gives the help parameter of a d node on an ellipse or a spline. The core has no
//! `help_parameters` (task B.3): this core entry panics. [`with_system`] catches the panic, the system becomes failed,
//! and the function gives its failure value. Thus a scenario of the oracle with such a call stops in the same step on
//! the port and on this library.
//!
//! The lifetime rule of the arrays of a `DCM_bs_data`: `DCM_add_spline_g` reads them only during the call, and the
//! core keeps a copy (`dcm_core::system::spline`). The caller can free them after the call.

use core::ffi::{c_int, c_void};
use core::ptr::null_mut;

use dcm_core::model::arena::Id;
use dcm_core::system::System;
use dcm_core::system::curves::HelpDimension;
use dcm_core::system::nodes::GNode;
use dcm_core::system::spline::{SplineInput, bits};
use dcm_types::AppPtr;
use dcm_types::enums::BsStatus;
use dcm_types::ffi;

use crate::edit::g_node;
use crate::fatal;
use crate::frustum::CApp;
use crate::handles::NodeId;
use crate::query::node;
use crate::system::with_system;

/// The C struct `DCM_bs_data`: 184 bytes with the offsets of the journal writer (0x669930) and of the COMSOL frame
/// (notes, sections 8 and 123.1). `ffi::DCM_bs_data` is opaque.
#[repr(C)]
struct BsData {
    /// The `DCM_bs_data_mask` of the given fields (offset 0)
    mask: u32,
    /// An output of the library: the mask bits of the bad fields (offset 4)
    bad_mask: u32,
    /// The rigidity, the periodicity, the rationality, the dependence, the solving mode, and the parameterisation
    /// (offsets 8 thru 28)
    fields: [c_int; 6],
    /// The degree (offset 32)
    degree: c_int,
    /// The knot vector (offset 40)
    knots: *const f64,
    /// The number of control points (offset 48)
    cp_n: c_int,
    /// The control g nodes (offset 56)
    cp_g_nodes: *const *mut ffi::g_node,
    /// The control vectors, (x, y) for each point (offset 64)
    cp_vectors: *const [f64; 2],
    /// The weights (offset 72)
    cp_weights: *const f64,
    /// The freedoms (offset 80)
    cp_freedoms: *const c_void,
    /// The number of interpolation conditions (offset 88)
    interp_n: c_int,
    /// The interpolation pointers (offsets 96 thru 168): the g nodes, the v nodes, the vectors, the parameters, the
    /// types, the weights, the durations, the statuses, `con_bal`, and the d statuses
    interp: [*const c_void; 10],
    /// The scale direction (offset 176)
    scale_direction: *const c_void,
}

const _: () = assert!(size_of::<BsData>() == 184);

/// The mask bits of the interpolation pointers of [`BsData::interp`], in their sequence. `con_bal` (0x400000) has no
/// null test in `is_spline` (0x99a040).
const INTERP_BITS: [u32; 10] = [
    bits::INTERP_G_NODES,
    bits::INTERP_V_NODES,
    bits::INTERP_VECTORS,
    bits::INTERP_PARAMETERS,
    bits::INTERP_TYPES,
    bits::INTERP_WEIGHTS,
    bits::INTERP_DURATIONS,
    bits::INTERP_STATUSES,
    0,
    bits::INTERP_D_STATUSES,
];

/// Return a slice of `count` values at `pointer`, or an empty slice if the mask has no `bit`, the pointer is null, or
/// the count is negative.
///
/// # Safety
///
/// If the mask has `bit` and the pointer is not null, the pointer must point to `count` values that live during
/// `'a`: the contract of `DCM_bs_data`.
unsafe fn array<'a, T>(mask: u32, bit: u32, pointer: *const T, count: c_int) -> &'a [T] {
    match usize::try_from(count) {
        Ok(n) if mask & bit != 0 && !pointer.is_null() && n > 0 => {
            // SAFETY: the caller guarantees `n` values at `pointer` during `'a`.
            unsafe { core::slice::from_raw_parts(pointer, n) }
        }
        _ => &[],
    }
}

/// `DCM_add_spline_g(ds, app_ptr, bs_data, bs_status)` (0x39a6c0): a B-spline from a `DCM_bs_data`. Refer to
/// `System::add_spline_g` of the core.
///
/// A null `bs_data` gives `BAD_DATA` with a null test of the status (0x68c7b0). Else the function writes the second
/// mask (offset 4) and the status. On the three paths of the manager with no null test of the status, a null status
/// stops the process: the original writes through it.
///
/// # Safety
///
/// `ds` must be a live system of this library. `bs_data` must be null or a writable `DCM_bs_data`. Each array of a
/// mask bit must hold the count of the data: `cp_n + degree + 1` knots, and `cp_n` g nodes, vectors, and weights.
/// Each control g node must be null or a live g node of the system. `bs_status` must be null or writable.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_add_spline_g(
    ds: *mut ffi::dimension_system,
    app_ptr: *mut c_void,
    bs_data: *mut ffi::DCM_bs_data,
    bs_status: *mut ffi::DCM_bs_status,
) -> *mut ffi::g_node {
    const NAME: &str = "DCM_add_spline_g";
    let work = |system: &mut System<CApp>| -> *mut ffi::g_node {
        // SAFETY: the caller gives a null or writable `DCM_bs_data`, which `BsData` lays out.
        let Some(data) = (unsafe { bs_data.cast::<BsData>().as_mut() }) else {
            // SAFETY: the caller gives a null or writable status.
            if let Some(status) = unsafe { bs_status.as_mut() } {
                *status = BsStatus::BadData.into();
            }
            return null_mut();
        };
        let mask = data.mask;
        let n = data.cp_n;
        // A spline that is not periodic has cp_n + degree + 1 knots. A periodic spline stops in the core (task B.3),
        // thus it gets no slice.
        let knot_count = if data.fields[1] == 1 || data.degree < 0 || n < 0 {
            -1
        } else {
            n.saturating_add(data.degree).saturating_add(1)
        };
        // SAFETY: the caller gives the arrays of the mask bits with the counts of the data, and they live during the
        // call.
        let (knots, pointers, cp_vectors, cp_weights) = unsafe {
            (
                array(mask, bits::KNOT_VECTOR, data.knots, knot_count),
                array(mask, bits::CP_G_NODES, data.cp_g_nodes, n),
                array(mask, bits::CP_VECTORS, data.cp_vectors, n),
                array(mask, bits::CP_WEIGHTS, data.cp_weights, n),
            )
        };
        let cp_g_nodes: Vec<Option<Id<GNode>>> = pointers
            .iter()
            .map(|&p| (!p.is_null()).then(|| g_node(system, NAME, p)))
            .collect();
        let pointer_bits = [
            (bits::KNOT_VECTOR, data.knots.is_null()),
            (bits::CP_G_NODES, data.cp_g_nodes.is_null()),
            (bits::CP_VECTORS, data.cp_vectors.is_null()),
            (bits::CP_WEIGHTS, data.cp_weights.is_null()),
            (bits::CP_FREEDOMS, data.cp_freedoms.is_null()),
            (bits::SCALE_DIRECTION, data.scale_direction.is_null()),
        ];
        let interp_bits = INTERP_BITS.iter().zip(data.interp).map(|(&bit, p)| (bit, p.is_null()));
        let given = pointer_bits
            .into_iter()
            .chain(interp_bits)
            .filter(|&(_, null)| !null)
            .fold(0, |given, (bit, _)| given | bit);
        let [
            rigidity,
            periodicity,
            rationality,
            dependence,
            solving_mode,
            parameterisation,
        ] = data.fields;
        let input = SplineInput {
            mask,
            given,
            rigidity,
            periodicity,
            rationality,
            dependence,
            solving_mode,
            parameterisation,
            degree: data.degree,
            cp_n: n,
            interp_n: data.interp_n,
            knots,
            cp_g_nodes: &cp_g_nodes,
            cp_vectors,
            cp_weights,
        };
        let added = system.add_spline_g(AppPtr::from_raw(app_ptr), &input);
        data.bad_mask = added.bad_mask;
        // SAFETY: the caller gives a null or writable status.
        match unsafe { bs_status.as_mut() } {
            Some(status) => *status = added.status.into(),
            None if !added.status_checked => fatal(
                NAME,
                "the status pointer is null, and the original writes the status of bad data through it",
            ),
            None => {}
        }
        added
            .node
            .map_or(null_mut(), |g| system.app.pointer(NodeId::G(g)).cast())
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, null_mut(), work) }
}

/// Return the dimension of a `d_node *` that can also be an r node.
fn help_dimension(system: &System<CApp>, name: &str, dn: *mut ffi::d_node) -> HelpDimension {
    match node(system, name, dn.cast()) {
        NodeId::D(d) => HelpDimension::D(d),
        NodeId::R(r) => HelpDimension::R(r),
        _ => fatal(name, "the node is not a d node or an r node"),
    }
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
/// derivatives of a spline, 2 (n + 1) values. Refer to `System::spline_evaluator` of the core.
///
/// A null `gn` gives `BAD_DATA` (0x98ba80). A null `values` gives `BAD_DATA` after the type test, with no write
/// (`external_parametric_evaluator`, 0x5dc7b0).
///
/// # Safety
///
/// `ds` must be a live system of this library. `gn` must be null or a live g node of the system. `values` must be null
/// or have room for 2 (n + 1) values.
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
    let work = |system: &mut System<CApp>| -> ffi::DCM_bs_status {
        if gn.is_null() {
            return BsStatus::BadData.into();
        }
        let g = g_node(system, NAME, gn);
        let (status, pairs) = system.spline_evaluator(g, value, n, discontinuity_side.0);
        if status != BsStatus::Ok {
            return status.into();
        }
        if values.is_null() {
            return BsStatus::BadData.into();
        }
        let flat = pairs.as_flattened();
        // SAFETY: the caller gives room for 2 (n + 1) values at `values`, and `flat` has 2 (n + 1) values.
        unsafe { core::ptr::copy_nonoverlapping(flat.as_ptr(), values, flat.len()) };
        status.into()
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, ffi::DCM_bs_status::DCM_BS_STATUS_BAD_DATA, work) }
}
