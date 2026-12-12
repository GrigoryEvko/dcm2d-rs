//! The C functions of the splines and of the help parameters: `DCM_add_spline_g`, `DCM_replace_spline`,
//! `DCM_update_spline`, `DCM_help_parameter`, `DCM_help_parameters`, `DCM_spline_evaluator`, `DCM_transform_spline`,
//! `DCM_spline_discontinuities`, and `DCM_update_extensions`.
//!
//! `DCM_help_parameter` gives the help parameter of a d node on an ellipse or a spline. The core has no
//! `help_parameters` (task B.3): this core entry panics. [`with_system`] catches the panic, the system becomes failed,
//! and the function gives its failure value. Thus a scenario of the oracle with such a call stops in the same step on
//! the port and on this library.
//!
//! The lifetime rule of the arrays of a `DCM_bs_data`: `DCM_add_spline_g` reads them only during the call, and the
//! core keeps a copy (`dcm_core::system::spline`). The caller can free them after the call.

use core::ffi::{c_int, c_uint, c_void};
use core::ptr::null_mut;

use dcm_core::model::arena::Id;
use dcm_core::system::System;
use dcm_core::system::curves::HelpDimension;
use dcm_core::system::nodes::GNode;
use dcm_core::system::spline::{InterpInput, SplineInput, bits};
use dcm_core::system::spline_enquiry::SplineFields;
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

/// Return the mask bits of the pointer fields of a `DCM_bs_data` that are not null. O(1).
fn given_bits(data: &BsData) -> u32 {
    let pointer_bits = [
        (bits::KNOT_VECTOR, data.knots.is_null()),
        (bits::CP_G_NODES, data.cp_g_nodes.is_null()),
        (bits::CP_VECTORS, data.cp_vectors.is_null()),
        (bits::CP_WEIGHTS, data.cp_weights.is_null()),
        (bits::CP_FREEDOMS, data.cp_freedoms.is_null()),
        (bits::SCALE_DIRECTION, data.scale_direction.is_null()),
    ];
    let interp_bits = INTERP_BITS.iter().zip(data.interp).map(|(&bit, p)| (bit, p.is_null()));
    pointer_bits
        .into_iter()
        .chain(interp_bits)
        .filter(|&(_, null)| !null)
        .fold(0, |given, (bit, _)| given | bit)
}

/// Read the data of a `DCM_bs_data` as a [`SplineInput`], and give it to `work` with the system. The slices live only
/// during the call of `work`. O(n) in the control points and the interpolation conditions.
///
/// A spline has `cp_n + degree + 1` knots, also a periodic spline (`update_spline`, 0x99c9f0, copies this count). With
/// PERIODICITY and a periodic spline, the conditions have `interp_n + 1` parameters (`get_interp_parameters`,
/// 0x99af00). Each control g node that is not null must be a node of the system.
///
/// # Safety
///
/// Each array of a mask bit must hold the count of the data (`cp_n` g nodes, vectors, and weights) and live during the
/// call.
unsafe fn with_input<R>(
    system: &mut System<CApp>,
    name: &str,
    data: &BsData,
    work: impl FnOnce(&mut System<CApp>, &SplineInput<'_>) -> R,
) -> R {
    let mask = data.mask;
    let n = data.cp_n;
    let knot_count = if data.degree < 0 || n < 0 {
        -1
    } else {
        n.saturating_add(data.degree).saturating_add(1)
    };
    // SAFETY: the caller gives the arrays of the mask bits with the counts of the data, and they live during the call.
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
        .map(|&p| (!p.is_null()).then(|| g_node(system, name, p)))
        .collect();
    let m = data.interp_n;
    let periodic = mask & bits::PERIODICITY != 0 && data.fields[1] == 1;
    let parameter_count = if periodic { m.saturating_add(1) } else { m };
    // SAFETY: the caller gives the interpolation arrays of the mask bits with `interp_n` values (two v nodes for each
    // condition, and one more parameter for a periodic spline), and they live during the call.
    let (interp_pointers, v_pointers, vectors, parameters, types, weights, durations) = unsafe {
        (
            array(mask, bits::INTERP_G_NODES, data.interp[0].cast::<*mut ffi::g_node>(), m),
            array(
                mask,
                bits::INTERP_V_NODES,
                data.interp[1].cast::<*const c_void>(),
                m.saturating_mul(2),
            ),
            array(mask, bits::INTERP_VECTORS, data.interp[2].cast::<[f64; 2]>(), m),
            array(
                mask,
                bits::INTERP_PARAMETERS,
                data.interp[3].cast::<f64>(),
                parameter_count,
            ),
            array(mask, bits::INTERP_TYPES, data.interp[4].cast::<c_int>(), m),
            array(mask, bits::INTERP_WEIGHTS, data.interp[5].cast::<f64>(), m),
            array(mask, bits::INTERP_DURATIONS, data.interp[6].cast::<c_int>(), m),
        )
    };
    let interp_g_nodes: Vec<Option<Id<GNode>>> = interp_pointers
        .iter()
        .map(|&p| (!p.is_null()).then(|| g_node(system, name, p)))
        .collect();
    let v_nodes: Vec<bool> = v_pointers.iter().map(|p| !p.is_null()).collect();
    let given = given_bits(data);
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
        interp: InterpInput {
            g_nodes: &interp_g_nodes,
            v_nodes: &v_nodes,
            vectors,
            parameters,
            types,
            weights,
            durations,
        },
    };
    work(system, &input)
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
        let ap = AppPtr::from_raw(app_ptr);
        // SAFETY: the caller gives the arrays of the mask bits with the counts of the data, and they live during the
        // call.
        let added = unsafe { with_input(system, NAME, data, |system, input| system.add_spline_g(ap, input)) };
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

/// The common work of `DCM_replace_spline` and of `DCM_update_spline` (with `update`): refer to
/// `System::replace_spline` and `System::update_spline` of the core.
///
/// A null g node gives `BAD_DATA`, and the second mask stays (the manager, 0x68dbe0 and 0x68d9f0). Else the function
/// writes the second mask if the core writes it. A failed system gives `BAD_DATA`.
///
/// # Safety
///
/// As [`DCM_replace_spline`].
unsafe fn change_spline(
    ds: *mut ffi::dimension_system,
    gn: *mut ffi::g_node,
    bs_data: *mut ffi::DCM_bs_data,
    name: &str,
    update: bool,
) -> ffi::DCM_bs_status {
    let work = |system: &mut System<CApp>| -> ffi::DCM_bs_status {
        if gn.is_null() {
            return BsStatus::BadData.into();
        }
        let g = g_node(system, name, gn);
        let change = |system: &mut System<CApp>, input: Option<&SplineInput<'_>>| {
            if update {
                system.update_spline(g, input)
            } else {
                system.replace_spline(g, input)
            }
        };
        // SAFETY: the caller gives a null or writable `DCM_bs_data`, which `BsData` lays out.
        let Some(data) = (unsafe { bs_data.cast::<BsData>().as_mut() }) else {
            return change(system, None).status.into();
        };
        // SAFETY: the caller gives the arrays of the mask bits with the counts of the data, and they live during the
        // call.
        let changed = unsafe { with_input(system, name, data, |system, input| change(system, Some(input))) };
        if let Some(bad) = changed.bad_mask {
            data.bad_mask = bad;
        }
        changed.status.into()
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, name, ffi::DCM_bs_status::DCM_BS_STATUS_BAD_DATA, work) }
}

/// `DCM_replace_spline(ds, gn, bs_data)` (0x39a6f0): replace the data of the spline `gn`, as COMSOL does in
/// `CGSpline::createOrUpdateGNode` (BCH 0x87230). Refer to `System::replace_spline` of the core. The lifetime rule of
/// the arrays is the rule of `DCM_add_spline_g`.
///
/// # Safety
///
/// `ds` must be a live system of this library. `gn` must be null or a live g node of the system. `bs_data` must be
/// null or a writable `DCM_bs_data` with the arrays of `DCM_add_spline_g`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_replace_spline(
    ds: *mut ffi::dimension_system,
    gn: *mut ffi::g_node,
    bs_data: *mut ffi::DCM_bs_data,
) -> ffi::DCM_bs_status {
    // SAFETY: the caller obeys the contract of this function.
    unsafe { change_spline(ds, gn, bs_data, "DCM_replace_spline", false) }
}

/// `DCM_update_spline(ds, gn, bs_data)` (0x39a6e0): change the data of the spline `gn`. Refer to
/// `System::update_spline` of the core. The lifetime rule of the arrays is the rule of `DCM_add_spline_g`.
///
/// # Safety
///
/// As [`DCM_replace_spline`].
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_update_spline(
    ds: *mut ffi::dimension_system,
    gn: *mut ffi::g_node,
    bs_data: *mut ffi::DCM_bs_data,
) -> ffi::DCM_bs_status {
    // SAFETY: the caller obeys the contract of this function.
    unsafe { change_spline(ds, gn, bs_data, "DCM_update_spline", true) }
}

/// Write one value at the index `index` of the array `array`.
///
/// # Safety
///
/// `array` must have room for an entry at `index`.
unsafe fn put<T>(array: *mut T, index: usize, value: T) {
    // SAFETY: the caller guarantees room for the entry.
    unsafe { array.add(index).write_unaligned(value) };
}

/// Write the fields of an enquiry into a `DCM_bs_data`: the scalar fields, and the entries of the arrays at their
/// indices. O(n + m) in the control points and the conditions.
///
/// # Safety
///
/// Each array of a field with a value must have room for its entries (`check_bs_data_arrays` makes sure that each array
/// of a mask bit is not null).
unsafe fn write_fields(system: &System<CApp>, data: &mut BsData, f: &SplineFields) {
    let scalars = [
        f.rigidity,
        f.periodicity,
        f.rationality,
        f.dependence,
        f.solving_mode,
        f.parameterisation,
    ];
    for (field, value) in data.fields.iter_mut().zip(scalars) {
        if let Some(value) = value {
            *field = value;
        }
    }
    if let Some(degree) = f.degree {
        data.degree = degree;
    }
    if let Some(n) = f.cp_n {
        data.cp_n = n;
    }
    if let Some(m) = f.interp_n {
        data.interp_n = m;
    }
    let g_pointer =
        |g: Option<Id<GNode>>| g.map_or(null_mut(), |g| system.app.pointer(NodeId::G(g)).cast::<ffi::g_node>());
    // SAFETY: the caller gives room for each entry of a field with a value.
    unsafe {
        for (i, &g) in f.cp_g_nodes.iter().enumerate() {
            put(data.cp_g_nodes.cast_mut(), i, g_pointer(g));
        }
        for (i, &v) in f.cp_vectors.iter().enumerate() {
            put(data.cp_vectors.cast_mut(), i, v);
        }
        for (i, &w) in f.cp_weights.iter().enumerate() {
            put(data.cp_weights.cast_mut(), i, w);
        }
        for (i, &freedom) in f.cp_freedoms.iter().enumerate() {
            put(data.cp_freedoms.cast_mut().cast::<c_int>(), i, freedom);
        }
        for (i, &k) in f.knots.iter().enumerate() {
            put(data.knots.cast_mut(), i, k);
        }
        let [
            g_nodes,
            v_nodes,
            vectors,
            parameters,
            types,
            weights,
            durations,
            statuses,
            _,
            d_statuses,
        ] = data.interp.map(<*const c_void>::cast_mut);
        for &(i, g) in &f.interp_g_nodes {
            put(g_nodes.cast::<*mut ffi::g_node>(), i, g_pointer(g));
        }
        for &i in &f.interp_v_nodes {
            put(v_nodes.cast::<*mut c_void>(), 2 * i, null_mut());
            put(v_nodes.cast::<*mut c_void>(), 2 * i + 1, null_mut());
        }
        for &(i, v) in &f.interp_vectors {
            put(vectors.cast::<[f64; 2]>(), i, v);
        }
        for &(i, t) in &f.interp_parameters {
            put(parameters.cast::<f64>(), i, t);
        }
        for &(i, kind) in &f.interp_types {
            put(types.cast::<c_int>(), i, kind);
        }
        for &(i, w) in &f.interp_weights {
            put(weights.cast::<f64>(), i, w);
        }
        for &(i, d) in &f.interp_durations {
            put(durations.cast::<c_int>(), i, d);
        }
        for &(i, s) in &f.interp_statuses {
            put(statuses.cast::<c_int>(), i, s);
        }
        for &(i, s) in &f.interp_d_statuses {
            put(d_statuses.cast::<c_int>(), i, s);
        }
    }
    if let Some(balance) = f.con_bal {
        // `set_interp_con_bal` (0x987e90) writes the `int` at offset 160, the first four bytes of the slot 8.
        // SAFETY: the slot is a field of the struct, with room for an `int` at its start.
        unsafe { (&raw mut data.interp[8]).cast::<c_int>().write_unaligned(balance) };
    }
}

/// `DCM_enquire_spline(ds, gn, bs_data)` (0x39a700): the fields of the mask of `bs_data` from the spline `gn`. Refer to
/// `System::enquire_spline` of the core.
///
/// Null data or a null g node gives `BAD_DATA` with no write (the manager, 0x68dde0). Else the function writes 0 into
/// the second mask (offset 4), adds the bits of the bad fields, and writes the fields of the core. A failed system
/// gives `BAD_DATA`.
///
/// # Safety
///
/// `ds` must be a live system of this library. `gn` must be null or a live g node of the system. `bs_data` must be null
/// or a writable `DCM_bs_data`. Each array of a mask bit must have room for the entries of the spline: n control points,
/// n + p + 1 knots, and an entry at the index of each condition (two v nodes for each).
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_enquire_spline(
    ds: *mut ffi::dimension_system,
    gn: *mut ffi::g_node,
    bs_data: *mut ffi::DCM_bs_data,
) -> ffi::DCM_bs_status {
    const NAME: &str = "DCM_enquire_spline";
    let work = |system: &mut System<CApp>| -> ffi::DCM_bs_status {
        // SAFETY: the caller gives a null or writable `DCM_bs_data`, which `BsData` lays out.
        let Some(data) = (unsafe { bs_data.cast::<BsData>().as_mut() }) else {
            return BsStatus::BadData.into();
        };
        if gn.is_null() {
            return BsStatus::BadData.into();
        }
        data.bad_mask = 0;
        let g = g_node(system, NAME, gn);
        let enquiry = system.enquire_spline(g, data.mask, given_bits(data));
        data.bad_mask |= enquiry.bad;
        // SAFETY: the caller gives room in each array of a mask bit, and the core gives values only for those bits.
        unsafe { write_fields(system, data, &enquiry.fields) };
        enquiry.status.into()
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, ffi::DCM_bs_status::DCM_BS_STATUS_BAD_DATA, work) }
}

/// `DCM_spline_parameter_limits(ds, gn, min, max)` (0x39a720): the parameter limits of the spline `gn`. Refer to
/// `System::spline_parameter_limits` of the core. A null g node gives `BAD_DATA`, and a g node that is not a spline
/// gives `NOT_A_SPLINE`, with no write. Else the function writes each output that is not null, and gives `OK`. A failed
/// system gives `BAD_DATA`.
///
/// # Safety
///
/// `ds` must be a live system of this library. `gn` must be null or a live g node of the system. `min` and `max` must
/// be null or writable.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_spline_parameter_limits(
    ds: *mut ffi::dimension_system,
    gn: *mut ffi::g_node,
    min: *mut f64,
    max: *mut f64,
) -> ffi::DCM_bs_status {
    const NAME: &str = "DCM_spline_parameter_limits";
    let work = |system: &mut System<CApp>| -> ffi::DCM_bs_status {
        if gn.is_null() {
            return BsStatus::BadData.into();
        }
        let (status, limits) = system.spline_parameter_limits(g_node(system, NAME, gn));
        if let Some((lo, hi)) = limits {
            // SAFETY: the caller gives null or writable outputs.
            unsafe {
                if let Some(min) = min.as_mut() {
                    *min = lo;
                }
                if let Some(max) = max.as_mut() {
                    *max = hi;
                }
            }
        }
        status.into()
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, ffi::DCM_bs_status::DCM_BS_STATUS_BAD_DATA, work) }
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
/// The original always writes the two values. For an end with no help object it writes an unset stack value: the port
/// writes `DEFINED_HELP_PARAMETER` (0.0) there (`System::defined_help_parameters` of the core).
///
/// # Safety
///
/// `ds` must be a live system of this library. `dn` must be a live node of the system. `values` must have room for
/// two values.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_help_parameters(
    ds: *mut ffi::dimension_system,
    dn: *mut ffi::d_node,
    values: *mut f64,
) -> c_int {
    const NAME: &str = "DCM_help_parameters";
    let work = |system: &mut System<CApp>| -> c_int {
        let d = help_dimension(system, NAME, dn);
        let (result, parameters) = system.defined_help_parameters(d);
        // SAFETY: the caller gives room for two values at `values`.
        unsafe { core::ptr::copy_nonoverlapping(parameters.as_ptr(), values, 2) };
        result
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

/// `DCM_transform_spline(ds, gn, mat)` (0x39a710): apply the transform `mat` to the control points of the spline `gn`.
/// Refer to `System::transform_spline` of the core. A null g node gives `BAD_DATA` (the manager, 0x68de40), and a null
/// matrix also gives `BAD_DATA`. A failed system gives `BAD_DATA`.
///
/// # Safety
///
/// `ds` must be a live system of this library. `gn` must be null or a live g node of the system. `mat` must be null or
/// point to three readable rows of three values.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_transform_spline(
    ds: *mut ffi::dimension_system,
    gn: *mut ffi::g_node,
    mat: *mut [f64; 3],
) -> ffi::DCM_bs_status {
    const NAME: &str = "DCM_transform_spline";
    let work = |system: &mut System<CApp>| -> ffi::DCM_bs_status {
        if gn.is_null() {
            return BsStatus::BadData.into();
        }
        let g = g_node(system, NAME, gn);
        // SAFETY: the caller gives a null matrix or three readable rows of three values.
        let matrix = (!mat.is_null()).then(|| unsafe { mat.cast::<[[f64; 3]; 3]>().read_unaligned() });
        system.transform_spline(g, matrix.as_ref()).into()
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, ffi::DCM_bs_status::DCM_BS_STATUS_BAD_DATA, work) }
}

/// `DCM_spline_discontinuities(ds, gn, n, &count, values)` (0x39a740): the discontinuities of the derivative `n` of the
/// spline `gn`. Refer to `System::spline_discontinuities` of the core. A null g node gives `BAD_DATA` (the manager,
/// 0x68df30). For `OK`, the function writes the count and the values for each pointer that is not null. A failed system
/// gives `BAD_DATA`.
///
/// # Safety
///
/// `ds` must be a live system of this library. `gn` must be null or a live g node of the system. `counts` must be null
/// or writable, and `values` must be null or have room for each discontinuity.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_spline_discontinuities(
    ds: *mut ffi::dimension_system,
    gn: *mut ffi::g_node,
    n: c_int,
    counts: *mut c_int,
    values: *mut f64,
) -> ffi::DCM_bs_status {
    const NAME: &str = "DCM_spline_discontinuities";
    let work = |system: &mut System<CApp>| -> ffi::DCM_bs_status {
        if gn.is_null() {
            return BsStatus::BadData.into();
        }
        let (status, found) = system.spline_discontinuities(g_node(system, NAME, gn), n);
        if let Some(found) = found {
            // SAFETY: the caller gives a null or writable count.
            if let Some(count) = unsafe { counts.as_mut() } {
                *count = c_int::try_from(found.len()).unwrap_or(c_int::MAX);
            }
            if !values.is_null() {
                // SAFETY: the caller gives room for each discontinuity at `values`.
                unsafe { core::ptr::copy_nonoverlapping(found.as_ptr(), values, found.len()) };
            }
        }
        status.into()
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, ffi::DCM_bs_status::DCM_BS_STATUS_BAD_DATA, work) }
}

/// `DCM_update_extensions(ds, gn)` (0x39a8d0): the update of the extensions of the geometry `gn`. Refer to
/// `System::update_extensions` of the core. A null g node gives 1 (the manager, 0x690480). A failed system gives 1.
///
/// # Safety
///
/// `ds` must be a live system of this library. `gn` must be null or a live g node of the system.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_update_extensions(ds: *mut ffi::dimension_system, gn: *mut ffi::g_node) -> c_uint {
    const NAME: &str = "DCM_update_extensions";
    let work = |system: &mut System<CApp>| -> c_uint {
        if gn.is_null() {
            return 1;
        }
        system.update_extensions(g_node(system, NAME, gn))
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, 1, work) }
}
