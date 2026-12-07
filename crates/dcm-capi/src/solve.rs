//! The C functions that solve the model or move it back: `DCM_evaluate`, `DCM_re_evaluate`, `DCM_reset`,
//! `DCM_undo_evaluation`, and `DCM_dynamic_evaluateg`.

use core::ffi::c_int;

use dcm_core::journal;
use dcm_core::system::System;
use dcm_core::system::drag::Drag;
use dcm_types::enums::{DraggingResult, EvaluationType, SolvingMode, UndoMode};
use dcm_types::ffi;

use crate::edit::g_node;
use crate::fatal;
use crate::frustum::CApp;
use crate::system::with_system;

/// The result of a solve on a failed system: `DCM_EVAL_ABORTED`, the first result that
/// `dynamic_evaluate_internal` (0x69d330) writes.
const ABORTED: ffi::DCM_evaluation_type = ffi::DCM_evaluation_type(EvaluationType::EvalAborted as i32);

/// `DCM_evaluate(ds)` (0x39ab90): `dimension_system::evaluate(0, null, DCM_STANDARD_SOLVE)` (0x3a9350) calls
/// `DCM2_idim_sys_manager::evaluate` (0x69eb90). Refer to `System::evaluate` of the core.
///
/// # Safety
///
/// `ds` must be a live system of this library.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_evaluate(ds: *mut ffi::dimension_system) -> ffi::DCM_evaluation_type {
    let work =
        |system: &mut System<CApp>| ffi::DCM_evaluation_type::from(system.evaluate(SolvingMode::StandardSolve)).0;
    let mode = ffi::DCM_solving_mode::from(SolvingMode::StandardSolve).0;
    let journalled = |s: &mut System<CApp>| ffi::DCM_evaluation_type(journal::evaluate(s, 0, None, mode, work));
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, "DCM_evaluate", ABORTED, journalled) }
}

/// `DCM_re_evaluate(ds, n)` (0x39ac10): `dimension_system::re_evaluate(0, null, n, DCM_STANDARD_SOLVE)` (0x3a9dc0)
/// calls `DCM2_idim_sys_manager::re_evaluate` (0x69ff60) with `n != 0`. Refer to `System::re_evaluate` of the core.
///
/// # Safety
///
/// `ds` must be a live system of this library.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_re_evaluate(ds: *mut ffi::dimension_system, n: c_int) -> ffi::DCM_evaluation_type {
    let work = |system: &mut System<CApp>| {
        ffi::DCM_evaluation_type::from(system.re_evaluate(n != 0, SolvingMode::StandardSolve)).0
    };
    let mode = ffi::DCM_solving_mode::from(SolvingMode::StandardSolve).0;
    let journalled = |s: &mut System<CApp>| ffi::DCM_evaluation_type(journal::re_evaluate(s, 0, None, n, mode, work));
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, "DCM_re_evaluate", ABORTED, journalled) }
}

/// `DCM_reset(ds, n)` (0x39aca0): `dimension_system::reset(int)` (0x3a88a0) calls the virtual
/// `DCM2_idim_sys_manager::reset` (0x689710) with `(n != 0, true)`. Refer to `System::reset_manager` of the core.
///
/// # Safety
///
/// `ds` must be a live system of this library.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_reset(ds: *mut ffi::dimension_system, n: c_int) {
    let work = |system: &mut System<CApp>| system.reset_manager(n != 0, true);
    let journalled = |s: &mut System<CApp>| journal::reset(s, n, work);
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, "DCM_reset", (), journalled) }
}

/// `DCM_undo_evaluation(ds, undo_mode)` (0x39adc0): `dimension_system::undo_evaluation(DCM_undo_mode)` (0x3aabc0)
/// calls `DCM2_idim_sys_manager::undo_evaluation(mode, true)` (0x69b740). Refer to `System::undo_evaluation` of the
/// core. A mode that `DCM_undo_mode` does not name stops the process, because the port has no path for it.
///
/// # Safety
///
/// `ds` must be a live system of this library.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_undo_evaluation(ds: *mut ffi::dimension_system, undo_mode: ffi::DCM_undo_mode) {
    const NAME: &str = "DCM_undo_evaluation";
    let work = |system: &mut System<CApp>| {
        let mode = UndoMode::try_from(undo_mode).unwrap_or_else(|_| {
            fatal(
                NAME,
                &format!("the port has no undo for the DCM_undo_mode value {}", undo_mode.0),
            )
        });
        system.undo_evaluation(mode);
    };
    let journalled = |s: &mut System<CApp>| journal::undo_evaluation(s, undo_mode.0, work);
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, (), journalled) }
}

/// Return the elements of a C array of `n` elements as a slice. A count of 0 or less gives an empty slice.
///
/// # Safety
///
/// If `n` is more than 0, `array` must be null or point to `n` readable elements that stay valid during the call.
pub(crate) unsafe fn elements<'a, T>(name: &str, what: &str, array: *const T, n: c_int) -> &'a [T] {
    let count = usize::try_from(n).unwrap_or(0);
    if count == 0 {
        return &[];
    }
    if array.is_null() {
        fatal(
            name,
            &format!("the array of the {what} is null, and the original reads {count} elements of it"),
        );
    }
    // SAFETY: the caller guarantees `count` readable elements at `array`, and the pointer is not null.
    unsafe { core::slice::from_raw_parts(array, count) }
}

/// `DCM_dynamic_evaluateg(ds, n, gns, mats, values, dragging_transformation, dragging_result, dragging_option,
/// solving_mode)` (0x39ad90): `dimension_system::dynamic_evaluate` (0x3a7540) calls
/// `DCM2_idim_sys_manager::dynamic_evaluate` (0x69dda0). Refer to `System::dynamic_evaluate` of the core.
///
/// Element `i` of the four arrays gives one drag: the g node, the 3 by 3 matrix (`mats[i]` points to its first row),
/// the value, and the `DCM_dragging_transformation`. The function writes the `DCM_dragging_result` into
/// `dragging_result` if that pointer is not null. A solving mode that `DCM_solving_mode` does not name stops the
/// process, because the port has no path for it. O(n) in the drags, plus the solve.
///
/// # Safety
///
/// `ds` must be a live system of this library. If `n` is more than 0, each array must have `n` elements, each g node
/// must be a live g node of the system, and each matrix pointer must point to three rows of three values.
/// `dragging_result` must be null or writable.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_dynamic_evaluateg(
    ds: *mut ffi::dimension_system,
    n: c_int,
    gns: *mut *mut ffi::g_node,
    mats: *mut *mut [f64; 3],
    values: *mut f64,
    dragging_transformation: *mut ffi::DCM_dragging_transformation,
    dragging_result: *mut ffi::DCM_dragging_result,
    dragging_option: ffi::DCM_dragging_option,
    solving_mode: ffi::DCM_solving_mode,
) -> ffi::DCM_evaluation_type {
    const NAME: &str = "DCM_dynamic_evaluateg";
    let work = |system: &mut System<CApp>| {
        // SAFETY: the caller guarantees `n` elements in each array.
        let (nodes, matrices, values, kinds) = unsafe {
            (
                elements(NAME, "g nodes", gns, n),
                elements(NAME, "matrices", mats, n),
                elements(NAME, "values", values, n),
                elements(NAME, "dragging transformations", dragging_transformation, n),
            )
        };
        let mode = SolvingMode::try_from(solving_mode)
            .unwrap_or_else(|_| fatal(NAME, &format!("the port has no solving mode {}", solving_mode.0)));
        let drags: Vec<Drag> = (0..nodes.len())
            .map(|i| {
                if nodes[i].is_null() || matrices[i].is_null() {
                    fatal(
                        NAME,
                        &format!("the drag {i} has a null g node or matrix, and the original reads it"),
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
        let (result, outcome) = system.dynamic_evaluate(&drags, dragging_option.0, mode);
        // SAFETY: the caller guarantees that a pointer that is not null is writable.
        if let Some(out) = unsafe { dragging_result.as_mut() } {
            *out = outcome.into();
        }
        (
            ffi::DCM_evaluation_type::from(result).0,
            ffi::DCM_dragging_result::from(outcome).0,
        )
    };
    let journalled = |s: &mut System<CApp>| {
        // SAFETY: the caller guarantees `n` elements in each array.
        let (nodes, matrices, values, kinds) = unsafe {
            (
                elements(NAME, "g nodes", gns, n),
                elements(NAME, "matrices", mats, n),
                elements(NAME, "values", values, n),
                elements(NAME, "dragging transformations", dragging_transformation, n),
            )
        };
        let rows: Vec<[[f64; 3]; 3]> = matrices
            .iter()
            .map(|&matrix| {
                if matrix.is_null() {
                    fatal(NAME, "a matrix is null, and the original reads it");
                }
                // SAFETY: the caller guarantees that each matrix pointer points to three rows of three values.
                unsafe { matrix.cast::<[[f64; 3]; 3]>().read_unaligned() }
            })
            .collect();
        let addresses: Vec<usize> = nodes.iter().map(|node| node.addr()).collect();
        let kinds: Vec<i32> = kinds.iter().map(|kind| kind.0).collect();
        let args = journal::DragArguments {
            nodes: &addresses,
            matrices: &rows,
            values,
            transformations: &kinds,
            result: dragging_result.addr(),
            option: dragging_option.0,
            mode: solving_mode.0,
        };
        ffi::DCM_evaluation_type(journal::dynamic_evaluate(s, &args, work).0)
    };
    // `dynamic_evaluate_internal` (0x69d330) writes `DCM_DRAG_FAILED` first. Thus a failed system gives that result.
    // SAFETY: the caller guarantees that a pointer that is not null is writable.
    if let Some(out) = unsafe { dragging_result.as_mut() } {
        *out = DraggingResult::Failed.into();
    }
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, ABORTED, journalled) }
}
