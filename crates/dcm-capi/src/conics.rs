//! The C functions of the conics: `DCM_add_conic_g`, `DCM_update_conic`, `DCM_enquire_conic`, `DCM_conic_evaluator`,
//! and `DCM_transform_conic`. Refer to `dcm_core::system::conic`.
//!
//! The lifetime rule of the arrays of a `DCM_conic_data`: the library reads them only during the call, and the core
//! keeps a copy of the control points. The caller can free them after the call.

use core::ffi::{c_int, c_void};
use core::ptr::null_mut;

use dcm_core::model::arena::Id;
use dcm_core::system::System;
use dcm_core::system::conic::{ConicInput, bits};
use dcm_core::system::nodes::GNode;
use dcm_types::AppPtr;
use dcm_types::enums::ConicStatus;
use dcm_types::ffi;

use crate::edit::g_node;
use crate::fatal;
use crate::frustum::CApp;
use crate::handles::NodeId;
use crate::system::with_system;

/// The C struct `DCM_conic_data`: 112 bytes with the offsets of the journal writer (0x66a7b0, notes, section 8).
/// `ffi::DCM_conic_data` is opaque.
#[repr(C)]
struct ConicData {
    /// The `DCM_conic_data_mask` of the given fields (offset 0)
    mask: u32,
    /// An output of the library: the mask bits of the bad fields (offset 4)
    bad_mask: u32,
    /// The `DCM_conic_type` (offset 8)
    kind: c_int,
    /// The `DCM_conic_shape` (offset 12)
    shape: c_int,
    /// The `DCM_conic_rigidity` (offset 16)
    rigidity: c_int,
    /// The Bezier rho (offset 24)
    rho: f64,
    /// The number of control points (offset 32)
    cp_n: c_int,
    /// The control g nodes (offset 40)
    cp_g_nodes: *mut *mut ffi::g_node,
    /// The control vectors, (x, y) for each point (offset 48)
    cp_vectors: *mut [f64; 2],
    /// The axis direction (offset 56), an output
    axis_direction: [f64; 2],
    /// The eccentricity (offset 72), an output
    eccentricity: f64,
    /// The near vertex (offset 80), an output
    near_vertex: [f64; 2],
    /// The near focus (offset 96), an output
    near_focus: [f64; 2],
}

const _: () = assert!(size_of::<ConicData>() == 112);
const _: () = assert!(core::mem::offset_of!(ConicData, rho) == 24);
const _: () = assert!(core::mem::offset_of!(ConicData, cp_g_nodes) == 40);
const _: () = assert!(core::mem::offset_of!(ConicData, near_focus) == 96);

/// Read the data of a `DCM_conic_data` as a [`ConicInput`], and give it to `work` with the system. The slices live only
/// during the call of `work`. O(n) in the control points.
///
/// The arrays have `cp_n` entries if their bit is in the mask and the pointer is not null. A null array gives `None`.
/// Each control g node that is not null must be a node of the system.
///
/// # Safety
///
/// Each array of a mask bit that is not null must hold `cp_n` entries and live during the call.
unsafe fn with_input<R>(
    system: &mut System<CApp>,
    name: &str,
    data: &ConicData,
    work: impl FnOnce(&mut System<CApp>, &ConicInput<'_>) -> R,
) -> R {
    let n = usize::try_from(data.cp_n).unwrap_or(0);
    let pointers: Option<&[*mut ffi::g_node]> = (data.mask & bits::CP_G_NODES != 0 && !data.cp_g_nodes.is_null())
        // SAFETY: the caller gives `cp_n` g nodes at the pointer, and they live during the call.
        .then(|| unsafe { core::slice::from_raw_parts(data.cp_g_nodes, n) });
    let vectors: Option<&[[f64; 2]]> = (data.mask & bits::CP_VECTORS != 0 && !data.cp_vectors.is_null())
        // SAFETY: the caller gives `cp_n` vectors at the pointer, and they live during the call.
        .then(|| unsafe { core::slice::from_raw_parts(data.cp_vectors, n) });
    let nodes: Option<Vec<Option<Id<GNode>>>> = pointers.map(|pointers| {
        pointers
            .iter()
            .map(|&p| (!p.is_null()).then(|| g_node(system, name, p)))
            .collect()
    });
    let input = ConicInput {
        mask: data.mask,
        kind: data.kind,
        shape: data.shape,
        rigidity: data.rigidity,
        rho: data.rho,
        cp_n: data.cp_n,
        cp_g_nodes: nodes.as_deref(),
        cp_vectors: vectors,
    };
    work(system, &input)
}

/// `DCM_add_conic_g(ds, app_ptr, conic_data, conic_status)` (0x39a750): a conic from a `DCM_conic_data`. Refer to
/// `System::add_conic_g` of the core.
///
/// The manager (0x68df80) reads the data with no null test: a null `conic_data` stops the process. The function writes
/// the second mask (offset 4), and the status if the pointer is not null.
///
/// # Safety
///
/// `ds` must be a live system of this library. `conic_data` must be a writable `DCM_conic_data`. Each array of a mask
/// bit must be null or hold `cp_n` entries. Each control g node must be null or a live g node of the system.
/// `conic_status` must be null or writable.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_add_conic_g(
    ds: *mut ffi::dimension_system,
    app_ptr: *mut c_void,
    conic_data: *mut ffi::DCM_conic_data,
    conic_status: *mut ffi::DCM_conic_status,
) -> *mut ffi::g_node {
    const NAME: &str = "DCM_add_conic_g";
    let work = |system: &mut System<CApp>| -> *mut ffi::g_node {
        // SAFETY: the caller gives a null or writable `DCM_conic_data`, which `ConicData` lays out.
        let Some(data) = (unsafe { conic_data.cast::<ConicData>().as_mut() }) else {
            fatal(NAME, "the conic data is null, and the original reads it with no check");
        };
        let ap = AppPtr::from_raw(app_ptr);
        // SAFETY: the caller gives the arrays of the mask bits with `cp_n` entries, and they live during the call.
        let added = unsafe { with_input(system, NAME, data, |system, input| system.add_conic_g(ap, input)) };
        data.bad_mask = added.bad_mask;
        // SAFETY: the caller gives a null or writable status.
        if let Some(status) = unsafe { conic_status.as_mut() } {
            *status = added.status.into();
        }
        added
            .node
            .map_or(null_mut(), |g| system.app.pointer(NodeId::G(g)).cast())
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, null_mut(), work) }
}

/// The answer of the application in the callback `DCM_conic_update`: the data of the call of `DCM_update_conic` in the
/// callback.
///
/// The port has no call into a system during a callback of the same system (the busy flag of [`with_system`]). Thus
/// the callback runs with an open slot of this thread, and the call of `DCM_update_conic` in the callback puts its data
/// into the slot and returns `OK` with the second mask 0. After the callback, the core applies the answer as
/// `frustum_response_update_conic` (0x30b550) does. If the core gives a different status, the process stops by name
/// (`CApp::conic_update_answered`). The slot accepts only the Bezier rho, which is the answer that the reason of the
/// cache refresh permits without control vectors.
pub(crate) struct AnswerSlot;

std::thread_local! {
    /// The slot of the callback of this thread: `None` when no callback runs, `Some(None)` in the callback before an
    /// answer, and `Some(Some(answer))` after the answer.
    static SLOT: core::cell::Cell<Option<Option<dcm_frustum::app::ConicUpdateAnswer>>> =
        const { core::cell::Cell::new(None) };
}

impl AnswerSlot {
    /// Open the slot for one callback. The guard closes it at its drop, also after a panic.
    pub(crate) fn open() -> Self {
        SLOT.with(|slot| slot.set(Some(None)));
        Self
    }

    /// Return the answer of the callback, if the application gave one.
    pub(crate) fn take() -> Option<dcm_frustum::app::ConicUpdateAnswer> {
        SLOT.with(|slot| slot.get().flatten())
    }

    /// Put the answer into an open slot. Return `false` if no slot is open.
    fn answer(answer: dcm_frustum::app::ConicUpdateAnswer) -> bool {
        SLOT.with(|slot| {
            if slot.get().is_some() {
                slot.set(Some(Some(answer)));
                true
            } else {
                false
            }
        })
    }
}

impl Drop for AnswerSlot {
    fn drop(&mut self) {
        SLOT.with(|slot| slot.set(None));
    }
}

/// `DCM_update_conic(ds, gn, conic_data)` (0x39a760): change the data of the conic `gn`. Refer to
/// `System::update_conic` of the core. In the callback `DCM_conic_update`, the call gives the answer of the callback:
/// refer to `AnswerSlot` of this module. A failed system gives `BAD_DATA`.
///
/// # Safety
///
/// `ds` must be a live system of this library. `gn` must be null or a live g node of the system. `conic_data` must be
/// null or a writable `DCM_conic_data` with the arrays of `DCM_add_conic_g`. In the callback, `gn` must be the conic of
/// the callback.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_update_conic(
    ds: *mut ffi::dimension_system,
    gn: *mut ffi::g_node,
    conic_data: *mut ffi::DCM_conic_data,
) -> ffi::DCM_conic_status {
    const NAME: &str = "DCM_update_conic";
    // SAFETY: the caller gives a null or writable `DCM_conic_data`, which `ConicData` lays out.
    if let Some(data) = unsafe { conic_data.cast::<ConicData>().as_mut() } {
        let answer = dcm_frustum::app::ConicUpdateAnswer {
            mask: data.mask,
            rho: data.rho,
        };
        let open = SLOT.with(|slot| slot.get().is_some());
        if open {
            if data.mask != bits::BEZIER_RHO {
                fatal(
                    NAME,
                    "the answer in the callback DCM_conic_update gives fields other than the Bezier rho. The port \
                     has no call into a system during a callback",
                );
            }
            AnswerSlot::answer(answer);
            data.bad_mask = 0;
            return ConicStatus::Ok.into();
        }
    }
    let work = |system: &mut System<CApp>| -> ffi::DCM_conic_status {
        let g = (!gn.is_null()).then(|| g_node(system, NAME, gn));
        // SAFETY: the caller gives a null or writable `DCM_conic_data`, which `ConicData` lays out.
        let Some(data) = (unsafe { conic_data.cast::<ConicData>().as_mut() }) else {
            return system.update_conic(g, None, None).status.into();
        };
        // SAFETY: the caller gives the arrays of the mask bits with `cp_n` entries, and they live during the call.
        let changed = unsafe {
            with_input(system, NAME, data, |system, input| {
                system.update_conic(g, Some(input), None)
            })
        };
        if let Some(bad) = changed.bad_mask {
            data.bad_mask = bad;
        }
        changed.status.into()
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, ffi::DCM_conic_status::DCM_CONIC_STATUS_BAD_DATA, work) }
}

/// `DCM_enquire_conic(ds, gn, conic_data)` (0x39a770): the fields of the conic `gn` that the mask asks for. Refer to
/// `System::enquire_conic` of the core. A null `gn` or a null `conic_data` gives `BAD_DATA` with no write (the
/// manager, 0x68e6b0). A failed system gives `BAD_DATA`.
///
/// # Safety
///
/// `ds` must be a live system of this library. `gn` must be null or a live g node of the system. `conic_data` must be
/// null or a writable `DCM_conic_data`; the arrays of `CP_G_NODES` and `CP_VECTORS` in the mask must be null or have
/// room for the control points of the conic.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_enquire_conic(
    ds: *mut ffi::dimension_system,
    gn: *mut ffi::g_node,
    conic_data: *mut ffi::DCM_conic_data,
) -> ffi::DCM_conic_status {
    const NAME: &str = "DCM_enquire_conic";
    let work = |system: &mut System<CApp>| -> ffi::DCM_conic_status {
        // SAFETY: the caller gives a null or writable `DCM_conic_data`, which `ConicData` lays out.
        let (false, Some(data)) = (gn.is_null(), unsafe { conic_data.cast::<ConicData>().as_mut() }) else {
            return ConicStatus::BadData.into();
        };
        let g = g_node(system, NAME, gn);
        let mut given = 0;
        if !data.cp_g_nodes.is_null() {
            given |= bits::CP_G_NODES;
        }
        if !data.cp_vectors.is_null() {
            given |= bits::CP_VECTORS;
        }
        let out = system.enquire_conic(g, data.mask, given);
        if out.status == ConicStatus::NotAConic as i32 {
            return ffi::DCM_conic_status(out.status);
        }
        data.bad_mask = out.bad_mask;
        if let Some(kind) = out.kind {
            data.kind = kind;
        }
        if let Some(shape) = out.shape {
            data.shape = shape;
        }
        if let Some(rigidity) = out.rigidity {
            data.rigidity = rigidity;
        }
        if let Some(rho) = out.rho {
            data.rho = rho;
        }
        if let Some(n) = out.cp_n {
            data.cp_n = n;
        }
        if let Some(nodes) = &out.cp_g_nodes {
            for (i, node) in nodes.iter().enumerate() {
                let pointer = node.map_or(null_mut(), |g| system.app.pointer(NodeId::G(g)).cast());
                // SAFETY: the caller gives room for the control points of the conic at the array.
                unsafe { data.cp_g_nodes.add(i).write(pointer) };
            }
        }
        if let Some(vectors) = &out.cp_vectors {
            for (i, vector) in vectors.iter().enumerate() {
                // SAFETY: the caller gives room for the control points of the conic at the array.
                unsafe { data.cp_vectors.add(i).write(*vector) };
            }
        }
        if let Some(direction) = out.axis_direction {
            data.axis_direction = direction;
        }
        if let Some(eccentricity) = out.eccentricity {
            data.eccentricity = eccentricity;
        }
        if let Some(vertex) = out.near_vertex {
            data.near_vertex = vertex;
        }
        if let Some(focus) = out.near_focus {
            data.near_focus = focus;
        }
        ffi::DCM_conic_status(out.status)
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, ffi::DCM_conic_status::DCM_CONIC_STATUS_BAD_DATA, work) }
}

/// `DCM_conic_evaluator(ds, gn, value, n, values)` (0x39a790): the point and the first `n` derivatives of a conic,
/// 2 (n + 1) values. Refer to `System::conic_evaluator` of the core.
///
/// A null `gn` gives `BAD_DATA` (the manager, 0x68e7b0). A null `values` gives `BAD_DATA` after the type test, with no
/// write (`external_parametric_evaluator`, 0x306930). A failed system gives `BAD_DATA`.
///
/// # Safety
///
/// `ds` must be a live system of this library. `gn` must be null or a live g node of the system. `values` must be null
/// or have room for 2 (n + 1) values.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_conic_evaluator(
    ds: *mut ffi::dimension_system,
    gn: *mut ffi::g_node,
    value: f64,
    n: c_int,
    values: *mut f64,
) -> ffi::DCM_conic_status {
    const NAME: &str = "DCM_conic_evaluator";
    let work = |system: &mut System<CApp>| -> ffi::DCM_conic_status {
        if gn.is_null() {
            return ConicStatus::BadData.into();
        }
        let g = g_node(system, NAME, gn);
        let (status, pairs) = system.conic_evaluator(g, value, n);
        if status == ConicStatus::NotAConic {
            return status.into();
        }
        if values.is_null() {
            return ConicStatus::BadData.into();
        }
        let flat = pairs.as_flattened();
        // SAFETY: the caller gives room for 2 (n + 1) values at `values`, and `flat` has 2 (n + 1) values or none.
        unsafe { core::ptr::copy_nonoverlapping(flat.as_ptr(), values, flat.len()) };
        status.into()
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, ffi::DCM_conic_status::DCM_CONIC_STATUS_BAD_DATA, work) }
}

/// `DCM_transform_conic(ds, gn, mat)` (0x39a780): move the conic `gn` with the rotation and the translation of `mat`.
/// Refer to `System::transform_conic` of the core. A null g node or a null matrix gives `BAD_DATA` (the manager,
/// 0x68e730). A failed system gives `BAD_DATA`.
///
/// # Safety
///
/// `ds` must be a live system of this library. `gn` must be null or a live g node of the system. `mat` must be null or
/// point to three readable rows of three values.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_transform_conic(
    ds: *mut ffi::dimension_system,
    gn: *mut ffi::g_node,
    mat: *mut [f64; 3],
) -> ffi::DCM_conic_status {
    const NAME: &str = "DCM_transform_conic";
    let work = |system: &mut System<CApp>| -> ffi::DCM_conic_status {
        if gn.is_null() || mat.is_null() {
            return ConicStatus::BadData.into();
        }
        let g = g_node(system, NAME, gn);
        // SAFETY: the caller gives three readable rows of three values.
        let matrix = unsafe { mat.cast::<[[f64; 3]; 3]>().read_unaligned() };
        system.transform_conic(g, Some(&matrix)).into()
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, ffi::DCM_conic_status::DCM_CONIC_STATUS_BAD_DATA, work) }
}
