//! The C functions that solve with a list of g nodes, a list of partitions, or the previous interface:
//! `DCM_evaluate_mode`, `DCM_evaluate_sr`, `DCM_evaluate_partitions`, `DCM_re_evaluate_mode`, `DCM_re_evaluate_sr`,
//! `DCM_re_evaluate_partitions`, the three `DCM_old_re_evaluate` forms, `DCM_next_re_evaluate_type_mode`,
//! `DCM_undo_evaluation_partitions`, `DCM_dynamic_evaluate_partitionsg`, and the five `DCM_old_transform_and_evaluate`
//! forms.
//!
//! Each C function of the original is one call of a method of `dimension_system`, and the method calls the manager.
//! The functions of this module convert the C arrays to the nodes of the core and call the methods of the core with
//! the same names. The journal lines of `dimension_system::re_evaluate` have a port. The other methods take their
//! journal line number in `with_system`, and they stop the process if the journal is open.

use core::ffi::{c_int, c_void};

use dcm_core::journal;
use dcm_core::model::arena::Id;
use dcm_core::system::System;
use dcm_core::system::drag::Drag;
use dcm_core::system::manager::Move;
use dcm_core::system::nodes::GNode;
use dcm_core::system::old_transform::OldTransformForm;
use dcm_types::enums::{DraggingResult, EvaluationType, SolvingMode, UndoMode};
use dcm_types::ffi;

use crate::edit::g_node;
use crate::fatal;
use crate::frustum::CApp;
use crate::solve::elements;
use crate::system::with_system;

/// The result of a solve on a failed system: `DCM_EVAL_ABORTED`.
const ABORTED: ffi::DCM_evaluation_type = ffi::DCM_evaluation_type(EvaluationType::EvalAborted as i32);

/// Return the solving mode of the core for a C value, or stop the process if the port has no path for it.
fn solving_mode(name: &str, mode: ffi::DCM_solving_mode) -> SolvingMode {
    SolvingMode::try_from(mode).unwrap_or_else(|_| fatal(name, &format!("the port has no solving mode {}", mode.0)))
}

/// Return the core nodes of a C array of `n` g nodes. The original reads each entry with no check, thus a pointer
/// that is not a live g node of the system stops the process. O(n).
///
/// # Safety
///
/// If `n` is more than 0, `gns` must be null or point to `n` readable pointers.
unsafe fn listed(system: &System<CApp>, name: &str, n: c_int, gns: *mut *mut ffi::g_node) -> Vec<Id<GNode>> {
    // SAFETY: the caller guarantees `n` readable pointers at `gns`.
    let pointers = unsafe { elements(name, "g nodes", gns, n) };
    pointers.iter().map(|&pointer| g_node(system, name, pointer)).collect()
}

/// Return the addresses of a C array of `n` g nodes for the journal lines, or `None` for a null array. O(n).
///
/// # Safety
///
/// If `n` is more than 0, `gns` must be null or point to `n` readable pointers.
unsafe fn journal_nodes(name: &str, n: c_int, gns: *mut *mut ffi::g_node) -> Option<Vec<usize>> {
    if gns.is_null() {
        return None;
    }
    // SAFETY: the caller guarantees `n` readable pointers at `gns`, and the pointer is not null.
    let pointers = unsafe { elements(name, "g nodes", gns, n) };
    Some(pointers.iter().map(|pointer| pointer.addr()).collect())
}

/// Return the core nodes of a C array of `n` partition nodes (`DCM2_node **`). `get_active_partitions` (0x6892f0)
/// skips a null entry, and it asks each other entry for its partition (slot 224). The port takes only g nodes. O(n).
///
/// # Safety
///
/// If `n` is more than 0, `nodes` must be null or point to `n` readable pointers.
unsafe fn partition_nodes(system: &System<CApp>, name: &str, n: c_int, nodes: *mut *mut c_void) -> Vec<Id<GNode>> {
    // SAFETY: the caller guarantees `n` readable pointers at `nodes`.
    let pointers = unsafe { elements(name, "partition nodes", nodes, n) };
    pointers
        .iter()
        .filter(|pointer| !pointer.is_null())
        .map(|&pointer| g_node(system, name, pointer.cast()))
        .collect()
}

/// `dimension_system::evaluate(n, gns, mode)` (0x3a9350) for the C function `name`. Refer to
/// `System::evaluate_nodes` of the core. The C++ method of `dcm-cpp` calls it too.
///
/// # Safety
///
/// `ds` must be a live system of this library. If `n` is more than 0, `gns` must point to `n` live g nodes of it.
pub unsafe fn evaluate_listed(
    ds: *mut ffi::dimension_system,
    name: &str,
    n: c_int,
    gns: *mut *mut ffi::g_node,
    mode: ffi::DCM_solving_mode,
) -> ffi::DCM_evaluation_type {
    let work = |system: &mut System<CApp>| {
        // SAFETY: the caller guarantees `n` live g nodes at `gns`.
        let nodes = unsafe { listed(system, name, n, gns) };
        ffi::DCM_evaluation_type::from(system.evaluate_nodes(&nodes, solving_mode(name, mode))).0
    };
    let journalled = |s: &mut System<CApp>| {
        // SAFETY: the caller guarantees `n` readable pointers at `gns`.
        let pointers = unsafe { journal_nodes(name, n, gns) };
        ffi::DCM_evaluation_type(journal::evaluate(s, n, pointers.as_deref(), mode.0, work))
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, name, ABORTED, journalled) }
}

/// `DCM_evaluate_mode(ds, n, gns, mode)` (0x39abb0): `dimension_system::evaluate(n, gns, mode)` (0x3a9350).
///
/// # Safety
///
/// `ds` must be a live system of this library. If `n` is more than 0, `gns` must point to `n` live g nodes of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_evaluate_mode(
    ds: *mut ffi::dimension_system,
    n: c_int,
    gns: *mut *mut ffi::g_node,
    solving_mode: ffi::DCM_solving_mode,
) -> ffi::DCM_evaluation_type {
    // SAFETY: the caller obeys the contract of the function.
    unsafe { evaluate_listed(ds, "DCM_evaluate_mode", n, gns, solving_mode) }
}

/// `DCM_evaluate_sr(ds, n, gns)` (0x39aba0): `dimension_system::evaluate(n, gns, DCM_STANDARD_SOLVE)` (0x3a9350).
///
/// # Safety
///
/// `ds` must be a live system of this library. If `n` is more than 0, `gns` must point to `n` live g nodes of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_evaluate_sr(
    ds: *mut ffi::dimension_system,
    n: c_int,
    gns: *mut *mut ffi::g_node,
) -> ffi::DCM_evaluation_type {
    let mode = ffi::DCM_solving_mode::from(SolvingMode::StandardSolve);
    // SAFETY: the caller obeys the contract of the function.
    unsafe { evaluate_listed(ds, "DCM_evaluate_sr", n, gns, mode) }
}

/// `DCM_evaluate_partitions(ds, n1, partitions, n2, gns, mode)` (0x39abc0):
/// `dimension_system::evaluate_partitions` (0x3a9690). Refer to `System::evaluate_partitions` of the core. The
/// original reads each entry of `partitions` as a node (`DCM2_node *`), not as an application pointer.
///
/// # Safety
///
/// `ds` must be a live system of this library. Each array must have its count of entries: live g nodes of the
/// system, or null entries in `partitions`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_evaluate_partitions(
    ds: *mut ffi::dimension_system,
    n1: c_int,
    app_ptrs: *mut *mut c_void,
    n2: c_int,
    gns: *mut *mut ffi::g_node,
    solving_mode: ffi::DCM_solving_mode,
) -> ffi::DCM_evaluation_type {
    const NAME: &str = "DCM_evaluate_partitions";
    let work = |system: &mut System<CApp>| {
        // SAFETY: the caller guarantees the entries of the two arrays.
        let (partitions, nodes) = unsafe {
            (
                partition_nodes(system, NAME, n1, app_ptrs),
                listed(system, NAME, n2, gns),
            )
        };
        let mode = self::solving_mode(NAME, solving_mode);
        system.evaluate_partitions(&partitions, &nodes, mode).into()
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, ABORTED, work) }
}

/// `dimension_system::re_evaluate(n1, gns, n2, mode)` (0x3a9dc0) for the C function `name`, with the journal lines of
/// `DCM_re_evaluate`. Refer to `System::re_evaluate_nodes` of the core. The C++ method of `dcm-cpp` calls it too.
///
/// # Safety
///
/// `ds` must be a live system of this library. If `n1` is more than 0, `gns` must point to `n1` live g nodes of it.
pub unsafe fn re_evaluate_listed(
    ds: *mut ffi::dimension_system,
    name: &str,
    n1: c_int,
    gns: *mut *mut ffi::g_node,
    n2: c_int,
    mode: ffi::DCM_solving_mode,
) -> ffi::DCM_evaluation_type {
    let work = |system: &mut System<CApp>| {
        // SAFETY: the caller guarantees `n1` live g nodes at `gns`.
        let nodes = unsafe { listed(system, name, n1, gns) };
        ffi::DCM_evaluation_type::from(system.re_evaluate_nodes(&nodes, n2 != 0, solving_mode(name, mode))).0
    };
    let journalled = |s: &mut System<CApp>| {
        // SAFETY: the caller guarantees `n1` readable pointers at `gns`.
        let pointers = unsafe { journal_nodes(name, n1, gns) };
        ffi::DCM_evaluation_type(journal::re_evaluate(s, n1, pointers.as_deref(), n2, mode.0, work))
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, name, ABORTED, journalled) }
}

/// `DCM_re_evaluate_mode(ds, n1, gns, n2, mode)` (0x39ac40): `dimension_system::re_evaluate(n1, gns, n2, mode)`
/// (0x3a9dc0).
///
/// # Safety
///
/// `ds` must be a live system of this library. If `n1` is more than 0, `gns` must point to `n1` live g nodes of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_re_evaluate_mode(
    ds: *mut ffi::dimension_system,
    n1: c_int,
    gns: *mut *mut ffi::g_node,
    n2: c_int,
    solving_mode: ffi::DCM_solving_mode,
) -> ffi::DCM_evaluation_type {
    // SAFETY: the caller obeys the contract of the function.
    unsafe { re_evaluate_listed(ds, "DCM_re_evaluate_mode", n1, gns, n2, solving_mode) }
}

/// `DCM_re_evaluate_sr(ds, n1, gns, n2)` (0x39ac30): `dimension_system::re_evaluate(n1, gns, n2,
/// DCM_STANDARD_SOLVE)` (0x3a9dc0).
///
/// # Safety
///
/// `ds` must be a live system of this library. If `n1` is more than 0, `gns` must point to `n1` live g nodes of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_re_evaluate_sr(
    ds: *mut ffi::dimension_system,
    n1: c_int,
    gns: *mut *mut ffi::g_node,
    n2: c_int,
) -> ffi::DCM_evaluation_type {
    let mode = ffi::DCM_solving_mode::from(SolvingMode::StandardSolve);
    // SAFETY: the caller obeys the contract of the function.
    unsafe { re_evaluate_listed(ds, "DCM_re_evaluate_sr", n1, gns, n2, mode) }
}

/// `DCM_re_evaluate_partitions(ds, n1, partitions, n2, gns, n3, mode)` (0x39ac50):
/// `dimension_system::re_evaluate_partitions` (0x3aa130). Refer to `System::re_evaluate_partitions` of the core.
///
/// # Safety
///
/// As [`DCM_evaluate_partitions`].
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_re_evaluate_partitions(
    ds: *mut ffi::dimension_system,
    n1: c_int,
    app_ptrs: *mut *mut c_void,
    n2: c_int,
    gns: *mut *mut ffi::g_node,
    n3: c_int,
    solving_mode: ffi::DCM_solving_mode,
) -> ffi::DCM_evaluation_type {
    const NAME: &str = "DCM_re_evaluate_partitions";
    let work = |system: &mut System<CApp>| {
        // SAFETY: the caller guarantees the entries of the two arrays.
        let (partitions, nodes) = unsafe {
            (
                partition_nodes(system, NAME, n1, app_ptrs),
                listed(system, NAME, n2, gns),
            )
        };
        let mode = self::solving_mode(NAME, solving_mode);
        system.re_evaluate_partitions(&partitions, &nodes, n3 != 0, mode).into()
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, ABORTED, work) }
}

/// `dimension_system::old_re_evaluate(n1, gns, n2, mode)` (0x3a9a40) for the C function `name`. Refer to
/// `System::old_re_evaluate` of the core. The result is 1 if each counted partition used its plan again.
///
/// # Safety
///
/// `ds` must be a live system of this library. If `n1` is more than 0, `gns` must point to `n1` live g nodes of it.
unsafe fn old_re_evaluate_listed(
    ds: *mut ffi::dimension_system,
    name: &str,
    n1: c_int,
    gns: *mut *mut ffi::g_node,
    n2: c_int,
    mode: ffi::DCM_solving_mode,
) -> c_int {
    let work = |system: &mut System<CApp>| {
        // SAFETY: the caller guarantees `n1` live g nodes at `gns`.
        let nodes = unsafe { listed(system, name, n1, gns) };
        c_int::from(system.old_re_evaluate(&nodes, n2 != 0, solving_mode(name, mode)))
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, name, 0, work) }
}

/// `DCM_old_re_evaluate(ds, n)` (0x39abd0): `dimension_system::old_re_evaluate(0, null, n, DCM_STANDARD_SOLVE)`
/// (0x3a9a40).
///
/// # Safety
///
/// `ds` must be a live system of this library.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_old_re_evaluate(ds: *mut ffi::dimension_system, n: c_int) -> c_int {
    let mode = ffi::DCM_solving_mode::from(SolvingMode::StandardSolve);
    // SAFETY: the caller guarantees that `ds` is a live system of this library, and the list is empty.
    unsafe { old_re_evaluate_listed(ds, "DCM_old_re_evaluate", 0, core::ptr::null_mut(), n, mode) }
}

/// `DCM_old_re_evaluate_mode(ds, n1, gns, n2, mode)` (0x39ac00): `dimension_system::old_re_evaluate` (0x3a9a40).
///
/// # Safety
///
/// `ds` must be a live system of this library. If `n1` is more than 0, `gns` must point to `n1` live g nodes of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_old_re_evaluate_mode(
    ds: *mut ffi::dimension_system,
    n1: c_int,
    gns: *mut *mut ffi::g_node,
    n2: c_int,
    solving_mode: ffi::DCM_solving_mode,
) -> c_int {
    // SAFETY: the caller obeys the contract of the function.
    unsafe { old_re_evaluate_listed(ds, "DCM_old_re_evaluate_mode", n1, gns, n2, solving_mode) }
}

/// `DCM_old_re_evaluate_sr(ds, n1, gns, n2)` (0x39abf0): `dimension_system::old_re_evaluate(n1, gns, n2,
/// DCM_STANDARD_SOLVE)` (0x3a9a40).
///
/// # Safety
///
/// `ds` must be a live system of this library. If `n1` is more than 0, `gns` must point to `n1` live g nodes of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_old_re_evaluate_sr(
    ds: *mut ffi::dimension_system,
    n1: c_int,
    gns: *mut *mut ffi::g_node,
    n2: c_int,
) -> c_int {
    let mode = ffi::DCM_solving_mode::from(SolvingMode::StandardSolve);
    // SAFETY: the caller obeys the contract of the function.
    unsafe { old_re_evaluate_listed(ds, "DCM_old_re_evaluate_sr", n1, gns, n2, mode) }
}

/// `DCM_next_re_evaluate_type_mode(ds, n, gns, mode)` (0x39adf0): `dimension_system::next_re_evaluate_type(n, gns,
/// mode)` (0x3b6350) gives only the mode to `DCM2_idim_sys_manager::next_re_evaluate_type` (0x6a0450). The listed
/// nodes go only to the journal. Refer to `System::next_re_evaluate_result` of the core.
///
/// # Safety
///
/// `ds` must be a live system of this library.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_next_re_evaluate_type_mode(
    ds: *mut ffi::dimension_system,
    n: c_int,
    gns: *mut *mut ffi::g_node,
    solving_mode: ffi::DCM_solving_mode,
) -> ffi::DCM_evaluation_type {
    const NAME: &str = "DCM_next_re_evaluate_type_mode";
    let _ = (n, gns);
    let work = |system: &mut System<CApp>| {
        system
            .next_re_evaluate_result(self::solving_mode(NAME, solving_mode))
            .into()
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, ABORTED, work) }
}

/// `DCM_undo_evaluation_partitions(ds, n, partitions, mode)` (0x39add0): `dimension_system::undo_evaluation_partitions`
/// (0x3aad90). Refer to `System::undo_evaluation_partitions` of the core. A mode that `DCM_undo_mode` does not name
/// stops the process, because the port has no path for it.
///
/// # Safety
///
/// `ds` must be a live system of this library. If `n` is more than 0, `partitions` must point to `n` entries: live g
/// nodes of the system or null.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_undo_evaluation_partitions(
    ds: *mut ffi::dimension_system,
    n: c_int,
    app_ptrs: *mut *mut c_void,
    undo_mode: ffi::DCM_undo_mode,
) {
    const NAME: &str = "DCM_undo_evaluation_partitions";
    let work = |system: &mut System<CApp>| {
        let mode = UndoMode::try_from(undo_mode).unwrap_or_else(|_| {
            fatal(
                NAME,
                &format!("the port has no undo for the DCM_undo_mode value {}", undo_mode.0),
            )
        });
        // SAFETY: the caller guarantees `n` entries at `app_ptrs`.
        let partitions = unsafe { partition_nodes(system, NAME, n, app_ptrs) };
        system.undo_evaluation_partitions(&partitions, mode);
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, (), work) }
}

/// `DCM_move_and_evaluate(ds, n, gns, mats, values1, values2, mode)` (0x39adb0): `dimension_system::move_and_evaluate`
/// (0x3a8320). Refer to `System::move_and_evaluate` of the core, which stops with a named panic.
///
/// # Safety
///
/// `ds` must be a live system of this library. If `n` is more than 0, `gns` must point to `n` live g nodes of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_move_and_evaluate(
    ds: *mut ffi::dimension_system,
    n: c_int,
    gns: *mut *mut ffi::g_node,
    mats: *mut *mut [f64; 3],
    values1: *mut f64,
    values2: *mut f64,
    solving_mode: ffi::DCM_solving_mode,
) -> ffi::DCM_m_and_e_outcome {
    const NAME: &str = "DCM_move_and_evaluate";
    let work = |system: &mut System<CApp>| {
        // SAFETY: the caller guarantees `n` live g nodes at `gns`.
        let nodes = unsafe { listed(system, NAME, n, gns) };
        let count = nodes.len();
        // The original tests each array and each matrix pointer for null (`update_moved_internal_parametrics`,
        // 0x6931b0, and the accessors of `DCM2_partition_moved`), thus a null array or entry is `None`.
        let at = |array: *mut f64, i: usize| {
            // SAFETY: a non-null array has `n` readable values, as the caller guarantees.
            (!array.is_null()).then(|| unsafe { array.add(i).read_unaligned() })
        };
        let moves: Vec<Move> = (0..count)
            .map(|i| {
                let matrix = if mats.is_null() {
                    None
                } else {
                    // SAFETY: a non-null `mats` has `n` pointers, and each non-null pointer has three rows of three
                    // values.
                    let row = unsafe { mats.add(i).read_unaligned() };
                    (!row.is_null()).then(|| unsafe { row.cast::<[[f64; 3]; 3]>().read_unaligned() })
                };
                Move {
                    node: nodes[i],
                    matrix,
                    value1: at(values1, i),
                    value2: at(values2, i),
                }
            })
            .collect();
        system
            .move_and_evaluate(&moves, self::solving_mode(NAME, solving_mode))
            .into()
    };
    // The failure value 0 is the first value of `DCM_m_and_e_outcome`.
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, ffi::DCM_m_and_e_outcome(0), work) }
}

/// The C arguments of an old transform call: the nodes, the transforms, the values, and the dragging
/// transformations of the form [`OldTransformForm::EachWithTypes`].
struct OldTransformArrays {
    /// The count of the g nodes
    n: c_int,
    /// The g nodes
    gns: *mut *mut ffi::g_node,
    /// The one transform of [`OldTransformForm::One`], else null
    mat: *mut [f64; 3],
    /// The transform of each g node for the other forms, else null
    mats: *mut *mut [f64; 3],
    /// The value of each g node, or null
    values: *mut f64,
    /// The dragging transformation of each g node for [`OldTransformForm::EachWithTypes`], else null
    transformations: *mut ffi::DCM_dragging_transformation,
}

/// `dimension_system::old_transform_and_evaluate` (0x3a6460, 0x3a6910, 0x3a6e80) for the C function `name`: the
/// drags of the C arrays, then `System::old_transform_and_evaluate` of the core. The result is 1 if each counted
/// partition used its plan again, else 0. The dragging result gets `DCM_DRAG_FAILED` first, thus a failed system gives
/// that result.
///
/// A null value array gives the type 9 to each drag (0x439160). The port has no path for a null transform, thus it
/// stops the process.
///
/// # Safety
///
/// `ds` must be a live system of this library. If `arrays.n` is more than 0, `arrays.gns` must point to `n` live g
/// nodes of it, the transforms of the form must have three rows of three values, and each other array that is not
/// null must have `n` entries. A `dragging_result` that is not null must be writable.
unsafe fn old_transform(
    ds: *mut ffi::dimension_system,
    name: &str,
    form: OldTransformForm,
    arrays: &OldTransformArrays,
    dragging_option: ffi::DCM_dragging_option,
    dragging_result: *mut ffi::DCM_dragging_result,
    mode: ffi::DCM_solving_mode,
) -> c_int {
    let work = |system: &mut System<CApp>| {
        // SAFETY: the caller guarantees `n` live g nodes at `gns`.
        let nodes = unsafe { listed(system, name, arrays.n, arrays.gns) };
        let read = |matrix: *mut [f64; 3], i: usize| {
            if matrix.is_null() {
                fatal(
                    name,
                    &format!("the transform of the drag {i} is null, and the port has no path for it"),
                );
            }
            // SAFETY: the caller guarantees three rows of three values at a transform that is not null.
            unsafe { matrix.cast::<[[f64; 3]; 3]>().read_unaligned() }
        };
        let drags: Vec<Drag> = (0..nodes.len())
            .map(|i| {
                let matrix = if form == OldTransformForm::One {
                    read(arrays.mat, i)
                } else {
                    // SAFETY: the caller guarantees `n` readable pointers at `mats`.
                    read(unsafe { elements(name, "matrices", arrays.mats, arrays.n)[i] }, i)
                };
                // SAFETY: a value array that is not null has `n` readable values, as the caller guarantees.
                let value = (!arrays.values.is_null()).then(|| unsafe { arrays.values.add(i).read_unaligned() });
                let transformation = if form == OldTransformForm::EachWithTypes {
                    // SAFETY: the caller guarantees `n` readable entries at `transformations`.
                    unsafe { elements(name, "dragging transformations", arrays.transformations, arrays.n)[i].0 }
                } else {
                    0
                };
                Drag {
                    node: nodes[i],
                    matrix,
                    value: value.unwrap_or(0.0),
                    transformation,
                }
            })
            .collect();
        let values = !arrays.values.is_null();
        let (all, outcome) =
            system.old_transform_and_evaluate(&drags, form, values, dragging_option.0, solving_mode(name, mode));
        // SAFETY: the caller guarantees that a pointer that is not null is writable.
        if let Some(out) = unsafe { dragging_result.as_mut() } {
            *out = outcome.into();
        }
        c_int::from(all)
    };
    // SAFETY: the caller guarantees that a pointer that is not null is writable.
    if let Some(out) = unsafe { dragging_result.as_mut() } {
        *out = DraggingResult::Failed.into();
    }
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, name, 0, work) }
}

/// `DCM_old_transform_and_evaluate(ds, n, gns, mat, values, option, &result)` (0x39ad20):
/// `dimension_system::old_transform_and_evaluate(…, DCM_MINIMUM_MOVE_SOLVE)` (0x3a6460) with one transform.
///
/// # Safety
///
/// `ds` must be a live system of this library. If `n` is more than 0, `gns` must point to `n` live g nodes of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_old_transform_and_evaluate(
    ds: *mut ffi::dimension_system,
    n: c_int,
    gns: *mut *mut ffi::g_node,
    mat: *mut [f64; 3],
    values: *mut f64,
    dragging_option: ffi::DCM_dragging_option,
    dragging_result: *mut ffi::DCM_dragging_result,
) -> c_int {
    let arrays = OldTransformArrays {
        n,
        gns,
        mat,
        mats: core::ptr::null_mut(),
        values,
        transformations: core::ptr::null_mut(),
    };
    let mode = ffi::DCM_solving_mode::from(SolvingMode::MinimumMoveSolve);
    let name = "DCM_old_transform_and_evaluate";
    // SAFETY: the caller obeys the contract of the function.
    unsafe {
        old_transform(
            ds,
            name,
            OldTransformForm::One,
            &arrays,
            dragging_option,
            dragging_result,
            mode,
        )
    }
}

/// `DCM_old_transform_and_evaluate_mode(ds, n, gns, mat, values, option, &result, mode)` (0x39ad40):
/// `dimension_system::old_transform_and_evaluate` (0x3a6460) with one transform.
///
/// # Safety
///
/// `ds` must be a live system of this library. If `n` is more than 0, `gns` must point to `n` live g nodes of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_old_transform_and_evaluate_mode(
    ds: *mut ffi::dimension_system,
    n: c_int,
    gns: *mut *mut ffi::g_node,
    mat: *mut [f64; 3],
    values: *mut f64,
    dragging_option: ffi::DCM_dragging_option,
    dragging_result: *mut ffi::DCM_dragging_result,
    solving_mode: ffi::DCM_solving_mode,
) -> c_int {
    let arrays = OldTransformArrays {
        n,
        gns,
        mat,
        mats: core::ptr::null_mut(),
        values,
        transformations: core::ptr::null_mut(),
    };
    let name = "DCM_old_transform_and_evaluate_mode";
    // SAFETY: the caller obeys the contract of the function.
    unsafe {
        old_transform(
            ds,
            name,
            OldTransformForm::One,
            &arrays,
            dragging_option,
            dragging_result,
            solving_mode,
        )
    }
}

/// `DCM_old_transform_and_evaluate2(ds, n, gns, mats, values, option, &result)` (0x39ad50):
/// `dimension_system::old_transform_and_evaluate(…, DCM_MINIMUM_MOVE_SOLVE)` (0x3a6910) with one transform for each
/// geometry.
///
/// # Safety
///
/// `ds` must be a live system of this library. If `n` is more than 0, `gns` must point to `n` live g nodes of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_old_transform_and_evaluate2(
    ds: *mut ffi::dimension_system,
    n: c_int,
    gns: *mut *mut ffi::g_node,
    mats: *mut *mut [f64; 3],
    values: *mut f64,
    dragging_option: ffi::DCM_dragging_option,
    dragging_result: *mut ffi::DCM_dragging_result,
) -> c_int {
    let arrays = OldTransformArrays {
        n,
        gns,
        mat: core::ptr::null_mut(),
        mats,
        values,
        transformations: core::ptr::null_mut(),
    };
    let mode = ffi::DCM_solving_mode::from(SolvingMode::MinimumMoveSolve);
    let name = "DCM_old_transform_and_evaluate2";
    // SAFETY: the caller obeys the contract of the function.
    unsafe {
        old_transform(
            ds,
            name,
            OldTransformForm::Each,
            &arrays,
            dragging_option,
            dragging_result,
            mode,
        )
    }
}

/// `DCM_old_transform_and_eval2_mode(ds, n, gns, mats, values, option, &result, mode)` (0x39ad70):
/// `dimension_system::old_transform_and_evaluate` (0x3a6910) with one transform for each geometry.
///
/// # Safety
///
/// `ds` must be a live system of this library. If `n` is more than 0, `gns` must point to `n` live g nodes of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_old_transform_and_eval2_mode(
    ds: *mut ffi::dimension_system,
    n: c_int,
    gns: *mut *mut ffi::g_node,
    mats: *mut *mut [f64; 3],
    values: *mut f64,
    dragging_option: ffi::DCM_dragging_option,
    dragging_result: *mut ffi::DCM_dragging_result,
    solving_mode: ffi::DCM_solving_mode,
) -> c_int {
    let arrays = OldTransformArrays {
        n,
        gns,
        mat: core::ptr::null_mut(),
        mats,
        values,
        transformations: core::ptr::null_mut(),
    };
    let name = "DCM_old_transform_and_eval2_mode";
    // SAFETY: the caller obeys the contract of the function.
    unsafe {
        old_transform(
            ds,
            name,
            OldTransformForm::Each,
            &arrays,
            dragging_option,
            dragging_result,
            solving_mode,
        )
    }
}

/// `DCM_old_transform_and_evaluate3(ds, n, gns, mats, values, transformations, option, &result, mode)` (0x39ad80):
/// `dimension_system::old_transform_and_evaluate` (0x3a6e80) with a transform and a dragging transformation for each
/// geometry.
///
/// # Safety
///
/// `ds` must be a live system of this library. If `n` is more than 0, `gns` must point to `n` live g nodes of it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_old_transform_and_evaluate3(
    ds: *mut ffi::dimension_system,
    n: c_int,
    gns: *mut *mut ffi::g_node,
    mats: *mut *mut [f64; 3],
    values: *mut f64,
    dragging_transformation: *mut ffi::DCM_dragging_transformation,
    dragging_option: ffi::DCM_dragging_option,
    dragging_result: *mut ffi::DCM_dragging_result,
    solving_mode: ffi::DCM_solving_mode,
) -> c_int {
    let arrays = OldTransformArrays {
        n,
        gns,
        mat: core::ptr::null_mut(),
        mats,
        values,
        transformations: dragging_transformation,
    };
    let (name, form) = ("DCM_old_transform_and_evaluate3", OldTransformForm::EachWithTypes);
    // SAFETY: the caller obeys the contract of the function.
    unsafe { old_transform(ds, name, form, &arrays, dragging_option, dragging_result, solving_mode) }
}

/// `DCM_dynamic_evaluate_partitionsg(ds, n1, partitions, n2, gns, mats, values, dragging_transformation,
/// dragging_result, dragging_option, solving_mode)` (0x39ada0): `dimension_system::dynamic_evaluate_partitions`
/// (0x3a7bf0). Refer to `System::dynamic_evaluate_partitions` of the core, and to `DCM_dynamic_evaluateg` for the
/// drags.
///
/// # Safety
///
/// `ds` must be a live system of this library. `partitions` must have `n1` entries (live g nodes or null). If `n2`
/// is more than 0, each drag array must have `n2` elements, each g node must be a live g node of the system, and each
/// matrix pointer must point to three rows of three values. `dragging_result` must be null or writable.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_dynamic_evaluate_partitionsg(
    ds: *mut ffi::dimension_system,
    n1: c_int,
    app_ptrs: *mut *mut c_void,
    n2: c_int,
    gns: *mut *mut ffi::g_node,
    mats: *mut *mut [f64; 3],
    values: *mut f64,
    dragging_transformation: *mut ffi::DCM_dragging_transformation,
    dragging_result: *mut ffi::DCM_dragging_result,
    dragging_option: ffi::DCM_dragging_option,
    solving_mode: ffi::DCM_solving_mode,
) -> ffi::DCM_evaluation_type {
    const NAME: &str = "DCM_dynamic_evaluate_partitionsg";
    let work = |system: &mut System<CApp>| {
        // SAFETY: the caller guarantees the entries of the arrays.
        let (partitions, nodes, matrices, values, kinds) = unsafe {
            (
                partition_nodes(system, NAME, n1, app_ptrs),
                elements(NAME, "g nodes", gns, n2),
                elements(NAME, "matrices", mats, n2),
                elements(NAME, "values", values, n2),
                elements(NAME, "dragging transformations", dragging_transformation, n2),
            )
        };
        let mode = self::solving_mode(NAME, solving_mode);
        let drags: Vec<Drag> = (0..nodes.len())
            .map(|i| {
                if matrices[i].is_null() {
                    fatal(
                        NAME,
                        &format!("the matrix of the drag {i} is null, and the original reads it"),
                    );
                }
                // SAFETY: the caller guarantees that each matrix pointer points to three rows of three values.
                let matrix = unsafe { matrices[i].cast::<[[f64; 3]; 3]>().read_unaligned() };
                Drag {
                    node: g_node(system, NAME, nodes[i]),
                    matrix,
                    value: values[i],
                    transformation: kinds[i].0,
                }
            })
            .collect();
        let (result, outcome) = system.dynamic_evaluate_partitions(&partitions, &drags, dragging_option.0, mode);
        // SAFETY: the caller guarantees that a pointer that is not null is writable.
        if let Some(out) = unsafe { dragging_result.as_mut() } {
            *out = outcome.into();
        }
        ffi::DCM_evaluation_type::from(result)
    };
    // `dynamic_evaluate_internal` (0x69d330) writes `DCM_DRAG_FAILED` first. Thus a failed system gives that result.
    // SAFETY: the caller guarantees that a pointer that is not null is writable.
    if let Some(out) = unsafe { dragging_result.as_mut() } {
        *out = DraggingResult::Failed.into();
    }
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, ABORTED, work) }
}
