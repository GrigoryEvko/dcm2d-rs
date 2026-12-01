//! The C++ methods of `dimension_system` as a [`DcmApi`] table, for the original and for the drop-in `libdcu2d.so` of
//! `dcm-cpp`.
//!
//! The calling convention of a C++ method that is not virtual is the C convention with `this` as the first argument.
//! The object is the same as the `dimension_system *` of the C functions. Thus each method with the same arguments as
//! its C wrapper goes directly into the table. Fourteen C functions of the table have different arguments, and an
//! adapter of this module calls the method for them:
//!
//! - `DCM_dimension_system1` and `DCM_dimension_system3`: the adapter allocates the 8 bytes of the object, as COMSOL
//!   does, and calls the constructor C1. Then the adapter returns the object.
//! - `DCM_delete_dimension_system`: the adapter calls the destructor D1 and frees the 8 bytes.
//! - `DCM_evaluate(ds)` and `DCM_re_evaluate(ds, n)`: the adapter calls `evaluate(0, NULL, DCM_STANDARD_SOLVE)` and
//!   `re_evaluate(0, NULL, n, DCM_STANDARD_SOLVE)`. The C wrappers set these arguments to constant values (notes,
//!   section 4.4).
//! - `DCM_list_g_nodes(n, ds, ...)` and the five other lists: the C function takes the count before the object, and
//!   the method `list_X_nodes(n, ...)` takes it after the object.
//! - `DCM_list_singular_d_nodes(counts, n, ds, ...)` and the two other singular lists: the C function takes the count
//!   and n before the object.
//!
//! The adapters find the methods in a variable of the process. Thus one process can use the C++ table of one library
//! only. A test that compares two libraries plays each library in a different process.

use std::ffi::{CStr, c_int, c_void};
use std::ptr::null_mut;
use std::sync::OnceLock;

use dcm_types::enums::SolvingMode;
use dcm_types::ffi;

use crate::api::{DcmApi, Nodes};
use crate::loader::{Error, Library};

/// The mangled name of the constructor C1 `dimension_system(void *, DCM_MEMORY_FUNCTIONS *)` (0x39c5a0).
const CONSTRUCTOR: &CStr = c"_ZN16dimension_systemC1EPvP20DCM_MEMORY_FUNCTIONS";

/// The C++ methods of `dimension_system` with the arguments of their C wrapper, for the functions of the step `call`
/// ([`crate::calls::CALLS`]) and of the steps of the API profile ([`crate::calls::STEP_FUNCTIONS`]): the C name and the
/// mangled name of the method. `spec/capi.json` gives each of these wrappers with no fixed argument, thus the method
/// with `this` first has the signature of the C function. `Runner::cpp_calls` calls the methods in place of the C
/// functions. A wrapper with a fixed argument (for example `DCM_enquire_transform`, which gives null for the fourth
/// value) is not in the table, and its step calls the C function.
pub const CALL_METHODS: [(&str, &CStr); 60] = [
    (
        "DCM_add_autodimension_mask",
        c"_ZN16dimension_system22add_autodimension_maskE18DCM_autodim_g_typeS0_18DCM_autodim_d_type23DCM_autodim_mask_optioniPP6g_nodeS5_PdS4_",
    ),
    ("DCM_add_dv", c"_ZN16dimension_system5add_dEPvP6g_nodeP6v_node"),
    ("DCM_add_e_pointer_value", c"_ZN16dimension_system5add_eEPvd"),
    ("DCM_add_e_value", c"_ZN16dimension_system5add_eEd"),
    ("DCM_add_v_to_e_value", c"_ZN16dimension_system10add_v_to_eEdP6e_nodeP6v_node"),
    ("DCM_autoconstrain", c"_ZN16dimension_system13autoconstrainEddiPP6g_nodeiS2_iS2_iS2_iS2_iS2_i"),
    ("DCM_autoconstrain2", c"_ZN16dimension_system13autoconstrainEP19DCM_autocon_options"),
    ("DCM_autodimension", c"_ZN16dimension_system13autodimensionEv"),
    ("DCM_autodimension2", c"_ZN16dimension_system13autodimensionEP19DCM_autodim_options"),
    ("DCM_change_chirality_ex", c"_ZN16dimension_system16change_chiralityEP6d_nodeP6g_nodeS3_"),
    ("DCM_changed_d", c"_ZN16dimension_system7changedEP6d_node21DCM_changed_longevity"),
    ("DCM_changed_e", c"_ZN16dimension_system7changedEP6e_node21DCM_changed_longevity"),
    ("DCM_changed_g", c"_ZN16dimension_system7changedEP6g_node21DCM_changed_longevity"),
    ("DCM_changed_r", c"_ZN16dimension_system7changedEP6r_node21DCM_changed_longevity"),
    ("DCM_check_dimension", c"_ZN16dimension_system5checkEPvP6g_nodeS2_S2_S2_"),
    ("DCM_check_directed", c"_ZN16dimension_system5checkEP6g_nodeS1_Pd"),
    ("DCM_check_type", c"_ZN16dimension_system5checkE10DCM_d_typeP6g_nodeS2_S2_S2_"),
    ("DCM_conic_evaluator", c"_ZN16dimension_system15conic_evaluatorEP6g_nodediPd"),
    ("DCM_deduce_constraints0", c"_ZN16dimension_system18deduce_constraintsEdd10DCM_d_type"),
    ("DCM_deduce_constraints1", c"_ZN16dimension_system18deduce_constraintsEdd10DCM_d_typeP6g_node"),
    ("DCM_deduce_constraints2", c"_ZN16dimension_system18deduce_constraintsEdd10DCM_d_typeP6g_nodeS2_"),
    ("DCM_deduce_constraints3", c"_ZN16dimension_system18deduce_constraintsEdd10DCM_d_typeP6g_nodeS2_S2_"),
    ("DCM_deduce_constraints4", c"_ZN16dimension_system18deduce_constraintsEdd10DCM_d_typeP6g_nodeS2_S2_S2_"),
    (
        "DCM_dynamic_evaluate_partitionsg",
        c"_ZN16dimension_system27dynamic_evaluate_partitionsEiPPviPP6g_nodePPA3_dPdP27DCM_dragging_transformationP19DCM_dragging_result19DCM_dragging_option16DCM_solving_mode",
    ),
    ("DCM_enquire_conic", c"_ZN16dimension_system13enquire_conicEP6g_nodeP14DCM_conic_data"),
    (
        "DCM_enquire_frustum_functions",
        c"_ZN16dimension_system25enquire_frustum_functionsEP21DCM_frustum_functions",
    ),
    (
        "DCM_enquire_maths_frustum_functions",
        c"_ZN16dimension_system31enquire_maths_frustum_functionsEP27DCM_maths_frustum_functions",
    ),
    ("DCM_enquire_spline", c"_ZN16dimension_system14enquire_splineEP6g_nodeP11DCM_bs_data"),
    ("DCM_enquire_transform2", c"_ZN16dimension_system9transformEP6g_nodePA3_dPdS4_S4_S4_"),
    (
        "DCM_enquire_transform_from_initial2",
        c"_ZN16dimension_system22transform_from_initialEP6g_nodePA3_dPdS4_S4_S4_",
    ),
    (
        "DCM_equal_distance_help_parameter",
        c"_ZN16dimension_system29equal_distance_help_parameterEP6g_nodeS1_P6d_nodePd",
    ),
    (
        "DCM_equal_distance_help_point",
        c"_ZN16dimension_system25equal_distance_help_pointEP6g_nodeS1_P6d_nodePd",
    ),
    ("DCM_evaluate_mode", c"_ZN16dimension_system8evaluateEiPP6g_node16DCM_solving_mode"),
    (
        "DCM_evaluate_partitions",
        c"_ZN16dimension_system19evaluate_partitionsEiPPviPP6g_node16DCM_solving_mode",
    ),
    ("DCM_help_point", c"_ZN16dimension_system10help_pointEP6g_nodeP6d_nodePd"),
    ("DCM_help_parameters", c"_ZN16dimension_system15help_parametersEP6d_nodePd"),
    ("DCM_journal2", c"_ZN16dimension_system7journalEPKc"),
    ("DCM_journal_by_ptr", c"_ZN16dimension_system14journal_by_ptrEP9DCM2_fileji"),
    (
        "DCM_move_and_evaluate",
        c"_ZN16dimension_system17move_and_evaluateEiPP6g_nodePPA3_dPdS6_16DCM_solving_mode",
    ),
    ("DCM_move_to_set", c"_ZN16dimension_system11move_to_setEP6g_nodeS1_"),
    (
        "DCM_next_re_evaluate_type_mode",
        c"_ZN16dimension_system21next_re_evaluate_typeEiPP6g_node16DCM_solving_mode",
    ),
    ("DCM_old_re_evaluate_mode", c"_ZN16dimension_system15old_re_evaluateEiPP6g_nodei16DCM_solving_mode"),
    (
        "DCM_old_transform_and_eval2_mode",
        c"_ZN16dimension_system26old_transform_and_evaluateEiPP6g_nodePPA3_dPd19DCM_dragging_optionP19DCM_dragging_result16DCM_solving_mode",
    ),
    (
        "DCM_old_transform_and_evaluate3",
        c"_ZN16dimension_system26old_transform_and_evaluateEiPP6g_nodePPA3_dPdP27DCM_dragging_transformation19DCM_dragging_optionP19DCM_dragging_result16DCM_solving_mode",
    ),
    (
        "DCM_old_transform_and_evaluate_mode",
        c"_ZN16dimension_system26old_transform_and_evaluateEiPP6g_nodePA3_dPd19DCM_dragging_optionP19DCM_dragging_result16DCM_solving_mode",
    ),
    ("DCM_pattern_2d_value", c"_ZN16dimension_system16pattern_2d_valueEP6g_nodePdS2_"),
    ("DCM_pattern_value", c"_ZN16dimension_system13pattern_valueEP6g_node"),
    ("DCM_query_copy_transform", c"_ZN16dimension_system20query_copy_transformEP6g_nodePA3_d"),
    (
        "DCM_query_offset_distance",
        c"_ZN16dimension_system21query_offset_distanceEP6g_nodeP15DCM_offset_side",
    ),
    ("DCM_re_evaluate_mode", c"_ZN16dimension_system11re_evaluateEiPP6g_nodei16DCM_solving_mode"),
    (
        "DCM_re_evaluate_partitions",
        c"_ZN16dimension_system22re_evaluate_partitionsEiPPviPP6g_nodei16DCM_solving_mode",
    ),
    (
        "DCM_register_maths_frustum_functions",
        c"_ZN16dimension_system32register_maths_frustum_functionsEP27DCM_maths_frustum_functions",
    ),
    ("DCM_set_non_algebraic", c"_ZN16dimension_system17set_non_algebraicEi"),
    ("DCM_spline_discontinuities", c"_ZN16dimension_system22spline_discontinuitiesEP6g_nodeiPiPd"),
    ("DCM_spline_parameter_limits", c"_ZN16dimension_system23spline_parameter_limitsEP6g_nodePdS2_"),
    ("DCM_transform_conic", c"_ZN16dimension_system15transform_conicEP6g_nodePA3_d"),
    ("DCM_transform_spline", c"_ZN16dimension_system16transform_splineEP6g_nodePA3_d"),
    (
        "DCM_underdefined_dof",
        c"_ZN16dimension_system16underdefined_dofEP6g_nodePiS2_S2_S2_P17DCM_dof_info_typePdS4_S5_",
    ),
    (
        "DCM_undo_evaluation_partitions",
        c"_ZN16dimension_system26undo_evaluation_partitionsEiPPv13DCM_undo_mode",
    ),
    ("DCM_update_extensions", c"_ZN16dimension_system17update_extensionsEP6g_node"),
];

/// The methods that the adapters call, and the address of the constructor, which identifies the library.
#[derive(Clone, Copy, Debug)]
struct Adapted {
    /// The address of [`CONSTRUCTOR`] in the library
    library: usize,
    /// The constructor C1 with the default resolutions (0x39c5a0)
    construct: unsafe extern "C" fn(*mut ffi::dimension_system, *mut c_void, *mut ffi::DCM_MEMORY_FUNCTIONS),
    /// The constructor C1 with two resolution values (0x39c640)
    construct_with_resolutions:
        unsafe extern "C" fn(*mut ffi::dimension_system, f64, f64, *mut c_void, *mut ffi::DCM_MEMORY_FUNCTIONS),
    /// The destructor D1 (0x39c6f0)
    destruct: unsafe extern "C" fn(*mut ffi::dimension_system),
    /// `evaluate(int, g_node **, DCM_solving_mode)` (0x3a9350)
    evaluate: unsafe extern "C" fn(
        *mut ffi::dimension_system,
        c_int,
        *mut *mut ffi::g_node,
        ffi::DCM_solving_mode,
    ) -> ffi::DCM_evaluation_type,
    /// `re_evaluate(int, g_node **, int, DCM_solving_mode)` (0x3a9dc0)
    re_evaluate: unsafe extern "C" fn(
        *mut ffi::dimension_system,
        c_int,
        *mut *mut ffi::g_node,
        c_int,
        ffi::DCM_solving_mode,
    ) -> ffi::DCM_evaluation_type,
    /// The methods `list_g_nodes`, `list_e_nodes`, `list_v_nodes`, and `list_p_nodes`, in this sequence: the count
    /// comes after the object
    lists: [ListMethod; 4],
    /// The methods `list_d_nodes` and `list_r_nodes`, which also write the variables
    variable_lists: [VariableListMethod; 2],
    /// The methods `list_singular_d_nodes`, `list_singular_r_nodes`, and `list_singular_e_nodes`, in this sequence:
    /// the count and n come after the object
    singular_lists: [SingularListMethod; 3],
}

/// The type of a method `list_singular_X_nodes(int *, int, X_node **, void **)`.
type SingularListMethod =
    unsafe extern "C" fn(*mut ffi::dimension_system, *mut c_int, c_int, Nodes, Nodes) -> ffi::DCM_dos_status;

/// The adapter of `DCM_list_singular_d_nodes(counts, n, ds, dns, app_ptrs)`: the method
/// `list_singular_d_nodes(counts, n, dns, app_ptrs)`.
unsafe extern "C" fn list_singular_d_nodes(
    counts: *mut c_int,
    n: c_int,
    ds: *mut ffi::dimension_system,
    nodes: Nodes,
    apps: Nodes,
) -> ffi::DCM_dos_status {
    // SAFETY: as for `list_g_nodes`.
    unsafe { (adapted().singular_lists[0])(ds, counts, n, nodes, apps) }
}

/// The adapter of `DCM_list_singular_r_nodes(counts, n, ds, rns, app_ptrs)`.
unsafe extern "C" fn list_singular_r_nodes(
    counts: *mut c_int,
    n: c_int,
    ds: *mut ffi::dimension_system,
    nodes: Nodes,
    apps: Nodes,
) -> ffi::DCM_dos_status {
    // SAFETY: as for `list_g_nodes`.
    unsafe { (adapted().singular_lists[1])(ds, counts, n, nodes, apps) }
}

/// The adapter of `DCM_list_singular_e_nodes(counts, n, ds, ens, app_ptrs)`.
unsafe extern "C" fn list_singular_e_nodes(
    counts: *mut c_int,
    n: c_int,
    ds: *mut ffi::dimension_system,
    nodes: Nodes,
    apps: Nodes,
) -> ffi::DCM_dos_status {
    // SAFETY: as for `list_g_nodes`.
    unsafe { (adapted().singular_lists[2])(ds, counts, n, nodes, apps) }
}

/// The type of a method `list_X_nodes(int, X_node **, void **)`.
type ListMethod = unsafe extern "C" fn(*mut ffi::dimension_system, c_int, Nodes, Nodes) -> c_int;

/// The type of a method `list_X_nodes(int, X_node **, v_node **, void **)`.
type VariableListMethod = unsafe extern "C" fn(*mut ffi::dimension_system, c_int, Nodes, Nodes, Nodes) -> c_int;

/// The adapter of `DCM_list_g_nodes(n, ds, gns, app_ptrs)`: the method `list_g_nodes(n, gns, app_ptrs)`.
unsafe extern "C" fn list_g_nodes(n: c_int, ds: *mut ffi::dimension_system, nodes: Nodes, apps: Nodes) -> c_int {
    // SAFETY: the caller obeys the contract of the C function, which is the contract of the method.
    unsafe { (adapted().lists[0])(ds, n, nodes, apps) }
}

/// The adapter of `DCM_list_e_nodes(n, ds, ens, app_ptrs)`: the method `list_e_nodes(n, ens, app_ptrs)`.
unsafe extern "C" fn list_e_nodes(n: c_int, ds: *mut ffi::dimension_system, nodes: Nodes, apps: Nodes) -> c_int {
    // SAFETY: as for `list_g_nodes`.
    unsafe { (adapted().lists[1])(ds, n, nodes, apps) }
}

/// The adapter of `DCM_list_v_nodes(n, ds, vns, app_ptrs)`: the method `list_v_nodes(n, vns, app_ptrs)`.
unsafe extern "C" fn list_v_nodes(n: c_int, ds: *mut ffi::dimension_system, nodes: Nodes, apps: Nodes) -> c_int {
    // SAFETY: as for `list_g_nodes`.
    unsafe { (adapted().lists[2])(ds, n, nodes, apps) }
}

/// The adapter of `DCM_list_p_nodes(n, ds, pns, app_ptrs)`: the method `list_p_nodes(n, pns, app_ptrs)`.
unsafe extern "C" fn list_p_nodes(n: c_int, ds: *mut ffi::dimension_system, nodes: Nodes, apps: Nodes) -> c_int {
    // SAFETY: as for `list_g_nodes`.
    unsafe { (adapted().lists[3])(ds, n, nodes, apps) }
}

/// The adapter of `DCM_list_d_nodes(n, ds, dns, vns, app_ptrs)`: the method `list_d_nodes(n, dns, vns, app_ptrs)`.
unsafe extern "C" fn list_d_nodes(
    n: c_int,
    ds: *mut ffi::dimension_system,
    nodes: Nodes,
    variables: Nodes,
    apps: Nodes,
) -> c_int {
    // SAFETY: as for `list_g_nodes`.
    unsafe { (adapted().variable_lists[0])(ds, n, nodes, variables, apps) }
}

/// The adapter of `DCM_list_r_nodes(n, ds, rns, vns, app_ptrs)`: the method `list_r_nodes(n, rns, vns, app_ptrs)`.
unsafe extern "C" fn list_r_nodes(
    n: c_int,
    ds: *mut ffi::dimension_system,
    nodes: Nodes,
    variables: Nodes,
    apps: Nodes,
) -> c_int {
    // SAFETY: as for `list_g_nodes`.
    unsafe { (adapted().variable_lists[1])(ds, n, nodes, variables, apps) }
}

/// The methods of the adapters in this process.
static ADAPTED: OnceLock<Adapted> = OnceLock::new();

/// The solving mode that the C wrappers `DCM_evaluate` and `DCM_re_evaluate` give to the method.
const STANDARD_SOLVE: ffi::DCM_solving_mode = ffi::DCM_solving_mode(SolvingMode::StandardSolve as i32);

/// Return the methods of the adapters. Only a table of [`DcmApi::load_cpp`] contains the adapters, and that function
/// sets the methods first. A panic cannot go through a C frame, thus a missing value stops the process.
fn adapted() -> &'static Adapted {
    ADAPTED.get().unwrap_or_else(|| {
        eprintln!("dcm-oracle: an adapter of the C++ table ran before DcmApi::load_cpp. The process stops.");
        std::process::abort()
    })
}

/// Allocate the 8 bytes of an object, as COMSOL does with `operator new(8)`. The constructor writes them.
fn allocate() -> *mut ffi::dimension_system {
    Box::into_raw(Box::new(0_usize)).cast()
}

/// The adapter of `DCM_dimension_system1(app_ptr)`: a new object and the constructor C1 with null memory functions.
unsafe extern "C" fn dimension_system1(app_ptr: *mut c_void) -> *mut ffi::dimension_system {
    let object = allocate();
    // SAFETY: `object` has 8 writable bytes, aligned for a pointer, and the object stays until the delete adapter.
    unsafe { (adapted().construct)(object, app_ptr, null_mut()) };
    object
}

/// The adapter of `DCM_dimension_system3(linear, size, app_ptr)`: a new object and the constructor C1 with two
/// resolution values and null memory functions.
unsafe extern "C" fn dimension_system3(linear: f64, size: f64, app_ptr: *mut c_void) -> *mut ffi::dimension_system {
    let object = allocate();
    // SAFETY: `object` has 8 writable bytes, aligned for a pointer, and the object stays until the delete adapter.
    unsafe { (adapted().construct_with_resolutions)(object, linear, size, app_ptr, null_mut()) };
    object
}

/// The adapter of `DCM_delete_dimension_system(ds)`: the destructor D1, then the free of the 8 bytes. A null object
/// does nothing, as the C function of the original (0x39a650).
unsafe extern "C" fn delete_dimension_system(ds: *mut ffi::dimension_system) {
    if ds.is_null() {
        return;
    }
    // SAFETY: the caller gives an object of an adapter of this module, which the constructor of the library made.
    unsafe { (adapted().destruct)(ds) };
    // SAFETY: `allocate` made the 8 bytes with `Box::into_raw`, and the destructor does not free them.
    drop(unsafe { Box::from_raw(ds.cast::<usize>()) });
}

/// The adapter of `DCM_evaluate(ds)`: `evaluate(0, NULL, DCM_STANDARD_SOLVE)`.
unsafe extern "C" fn evaluate(ds: *mut ffi::dimension_system) -> ffi::DCM_evaluation_type {
    // SAFETY: the caller gives a live object of the library. The count 0 lets the method ignore the null list.
    unsafe { (adapted().evaluate)(ds, 0, null_mut(), STANDARD_SOLVE) }
}

/// The adapter of `DCM_re_evaluate(ds, n)`: `re_evaluate(0, NULL, n, DCM_STANDARD_SOLVE)`.
unsafe extern "C" fn re_evaluate(ds: *mut ffi::dimension_system, n: c_int) -> ffi::DCM_evaluation_type {
    // SAFETY: the caller gives a live object of the library. The count 0 lets the method ignore the null list.
    unsafe { (adapted().re_evaluate)(ds, 0, null_mut(), n, STANDARD_SOLVE) }
}

/// Find a method by its mangled name, as a value of the function pointer type `F`.
///
/// # Safety
///
/// `F` must be a function pointer type with the signature of the method, with `this` first.
///
/// # Errors
///
/// If the library does not export the name.
unsafe fn find<F: Copy>(library: &Library, name: &CStr) -> Result<F, Error> {
    const { assert!(size_of::<F>() == size_of::<*mut c_void>()) };
    let address = library.symbol(name)?.as_ptr();
    // SAFETY: `F` has the size of a pointer, and the caller guarantees that it is the function pointer type of the
    // method at `address`.
    Ok(unsafe { std::mem::transmute_copy::<*mut c_void, F>(&address) })
}

/// Find a method by its mangled name with [`find`], with the type of the place that receives it.
macro_rules! method {
    ($library:expr, $name:literal) => {
        // SAFETY: the library exports the method with this mangled name. The type of the receiving place is the
        // signature of the method with `this` first (spec/methods.json, and the methods of dcm-cpp).
        unsafe { find($library, $name)? }
    };
}

impl DcmApi {
    /// Make the table of `library` from its C++ methods of `dimension_system`. Refer to the module documentation.
    ///
    /// # Errors
    ///
    /// If the library does not export one of the methods, or if a table of a different library is already in this
    /// process.
    pub fn load_cpp(library: &Library) -> Result<Self, Error> {
        let adapters = Adapted {
            library: library.symbol(CONSTRUCTOR)?.as_ptr().addr(),
            construct: method!(library, c"_ZN16dimension_systemC1EPvP20DCM_MEMORY_FUNCTIONS"),
            construct_with_resolutions: method!(library, c"_ZN16dimension_systemC1EddPvP20DCM_MEMORY_FUNCTIONS"),
            destruct: method!(library, c"_ZN16dimension_systemD1Ev"),
            evaluate: method!(library, c"_ZN16dimension_system8evaluateEiPP6g_node16DCM_solving_mode"),
            re_evaluate: method!(
                library,
                c"_ZN16dimension_system11re_evaluateEiPP6g_nodei16DCM_solving_mode"
            ),
            lists: [
                method!(library, c"_ZN16dimension_system12list_g_nodesEiPP6g_nodePPv"),
                method!(library, c"_ZN16dimension_system12list_e_nodesEiPP6e_nodePPv"),
                method!(library, c"_ZN16dimension_system12list_v_nodesEiPP6v_nodePPv"),
                method!(library, c"_ZN16dimension_system12list_p_nodesEiPP6p_nodePPv"),
            ],
            variable_lists: [
                method!(library, c"_ZN16dimension_system12list_d_nodesEiPP6d_nodePP6v_nodePPv"),
                method!(library, c"_ZN16dimension_system12list_r_nodesEiPP6r_nodePP6v_nodePPv"),
            ],
            singular_lists: [
                method!(library, c"_ZN16dimension_system21list_singular_d_nodesEPiiPP6d_nodePPv"),
                method!(library, c"_ZN16dimension_system21list_singular_r_nodesEPiiPP6r_nodePPv"),
                method!(library, c"_ZN16dimension_system21list_singular_e_nodesEPiiPP6e_nodePPv"),
            ],
        };
        if ADAPTED.get_or_init(|| adapters).library != adapters.library {
            return Err(Error::new(
                "the C++ table of a different library is already in this process. Use one process for each library",
            ));
        }
        Ok(Self {
            dimension_system1,
            dimension_system3,
            delete_dimension_system,
            register_frustum_functions: method!(
                library,
                c"_ZN16dimension_system26register_frustum_functionsEP21DCM_frustum_functions"
            ),
            add_g: method!(library, c"_ZN16dimension_system5add_gEPv"),
            add_d: method!(library, c"_ZN16dimension_system5add_dEPvP6g_nodeS2_"),
            add_d3: method!(library, c"_ZN16dimension_system5add_dEPvP6g_nodeS2_S2_"),
            add_d4: method!(library, c"_ZN16dimension_system5add_dEPvP6g_nodeS2_S2_S2_"),
            add_r: method!(library, c"_ZN16dimension_system5add_rEPvP6g_node"),
            fix: method!(library, c"_ZN16dimension_system3fixEP6g_node"),
            erase_g: method!(library, c"_ZN16dimension_system5eraseEP6g_node"),
            erase_d: method!(library, c"_ZN16dimension_system5eraseEP6d_node"),
            erase_r: method!(library, c"_ZN16dimension_system5eraseEP6r_node"),
            set_option: method!(library, c"_ZN16dimension_system10set_optionE10DCM_option"),
            set_option2: method!(library, c"_ZN16dimension_system10set_optionEii"),
            evaluate,
            re_evaluate,
            reset: method!(library, c"_ZN16dimension_system5resetEi"),
            undo_evaluation: method!(library, c"_ZN16dimension_system15undo_evaluationE13DCM_undo_mode"),
            dynamic_evaluate: method!(
                library,
                c"_ZN16dimension_system16dynamic_evaluateEiPP6g_nodePPA3_dPdP27DCM_dragging_transformationP19DCM_dragging_result19DCM_dragging_option16DCM_solving_mode"
            ),
            status_g: method!(library, c"_ZN16dimension_system6statusEP6g_node"),
            status_d: method!(library, c"_ZN16dimension_system6statusEP6d_node"),
            status_r: method!(library, c"_ZN16dimension_system6statusEP6r_node"),
            add_v: method!(library, c"_ZN16dimension_system5add_vEPv"),
            add_vd: method!(library, c"_ZN16dimension_system5add_vEPvP6d_node"),
            add_vr: method!(library, c"_ZN16dimension_system5add_vEPvP6r_node"),
            add_e: method!(library, c"_ZN16dimension_system5add_eEPv"),
            add_v_to_e: method!(library, c"_ZN16dimension_system10add_v_to_eEPvP6e_nodeP6v_node"),
            add_g_to_e: method!(library, c"_ZN16dimension_system10add_g_to_eEPvP6e_nodeP6g_node"),
            add_p_to_e: method!(library, c"_ZN16dimension_system10add_p_to_eEPvP6e_nodeP6p_node"),
            parameter_node: method!(library, c"_ZN16dimension_system14parameter_nodeEPvP6g_nodeP6d_node"),
            parameter_node_at_end: method!(
                library,
                c"_ZN16dimension_system14parameter_nodeEPvP6d_node18DCM_constraint_end"
            ),
            fix_p: method!(library, c"_ZN16dimension_system3fixEP6p_node"),
            erase_v: method!(library, c"_ZN16dimension_system5eraseEP6v_node"),
            erase_e: method!(library, c"_ZN16dimension_system5eraseEP6e_node"),
            erase_p: method!(library, c"_ZN16dimension_system5eraseEP6p_node"),
            status_v: method!(library, c"_ZN16dimension_system6statusEP6v_node"),
            status_e: method!(library, c"_ZN16dimension_system6statusEP6e_node"),
            status_p: method!(library, c"_ZN16dimension_system6statusEP6p_node"),
            value: method!(library, c"_ZN16dimension_system5valueEP6v_node"),
            add_pattern: method!(library, c"_ZN16dimension_system11add_patternEPvP6g_node"),
            add_pattern_2d: method!(library, c"_ZN16dimension_system14add_pattern_2dEPvP6g_nodeS2_"),
            add_relative_transform: method!(library, c"_ZN16dimension_system22add_relative_transformEPv"),
            add_copy_g: method!(library, c"_ZN16dimension_system10add_copy_gEPvP6g_node"),
            add_offset_g: method!(library, c"_ZN16dimension_system12add_offset_gEPvP6g_node"),
            constraint_balance: method!(library, c"_ZN16dimension_system18constraint_balanceEPiS0_S0_"),
            add_spline_g: method!(
                library,
                c"_ZN16dimension_system12add_spline_gEPvP11DCM_bs_dataP13DCM_bs_status"
            ),
            add_conic_g: method!(
                library,
                c"_ZN16dimension_system11add_conic_gEPvP14DCM_conic_dataP16DCM_conic_status"
            ),
            update_conic: method!(library, c"_ZN16dimension_system12update_conicEP6g_nodeP14DCM_conic_data"),
            help_parameter: method!(library, c"_ZN16dimension_system14help_parameterEP6g_nodeP6d_node"),
            help_parameters: method!(library, c"_ZN16dimension_system15help_parametersEP6d_nodePd"),
            spline_evaluator: method!(
                library,
                c"_ZN16dimension_system16spline_evaluatorEP6g_nodedi22DCM_discontinuity_sidePd"
            ),
            add_dp: method!(library, c"_ZN16dimension_system5add_dEPvP6p_nodeS2_"),
            application_g_pointer: method!(library, c"_ZN16dimension_system19application_pointerEP6g_node"),
            application_d_pointer: method!(library, c"_ZN16dimension_system19application_pointerEP6d_node"),
            application_r_pointer: method!(library, c"_ZN16dimension_system19application_pointerEP6r_node"),
            application_v_pointer: method!(library, c"_ZN16dimension_system19application_pointerEP6v_node"),
            application_e_pointer: method!(library, c"_ZN16dimension_system19application_pointerEP6e_node"),
            application_p_pointer: method!(library, c"_ZN16dimension_system19application_pointerEP6p_node"),
            change_g_pointer: method!(library, c"_ZN16dimension_system14change_pointerEP6g_nodePv"),
            change_d_pointer: method!(library, c"_ZN16dimension_system14change_pointerEP6d_nodePv"),
            change_r_pointer: method!(library, c"_ZN16dimension_system14change_pointerEP6r_nodePv"),
            change_v_pointer: method!(library, c"_ZN16dimension_system14change_pointerEP6v_nodePv"),
            change_e_pointer: method!(library, c"_ZN16dimension_system14change_pointerEP6e_nodePv"),
            change_p_pointer: method!(library, c"_ZN16dimension_system14change_pointerEP6p_nodePv"),
            last_evaluation_type: method!(library, c"_ZN16dimension_system20last_evaluation_typeEv"),
            last_evaluation_type_g: method!(library, c"_ZN16dimension_system20last_evaluation_typeEP6g_node"),
            last_evaluation_type_d: method!(library, c"_ZN16dimension_system20last_evaluation_typeEP6d_node"),
            last_evaluation_type_r: method!(library, c"_ZN16dimension_system20last_evaluation_typeEP6r_node"),
            last_evaluation_type_v: method!(library, c"_ZN16dimension_system20last_evaluation_typeEP6v_node"),
            last_evaluation_type_e: method!(library, c"_ZN16dimension_system20last_evaluation_typeEP6e_node"),
            last_evaluation_type_p: method!(library, c"_ZN16dimension_system20last_evaluation_typeEP6p_node"),
            get_version: method!(library, c"_ZN16dimension_system11get_versionEP16DCM_version_info"),
            get_behaviour_version: method!(
                library,
                c"_ZN16dimension_system21get_behaviour_versionEP16DCM_version_info"
            ),
            set_behaviour_version: method!(
                library,
                c"_ZN16dimension_system21set_behaviour_versionE16DCM_version_info"
            ),
            get_all_behaviour_versions: method!(
                library,
                c"_ZN16dimension_system26get_all_behaviour_versionsEiP16DCM_version_info"
            ),
            option_state: method!(library, c"_ZN16dimension_system12option_stateEiPi"),
            option_default: method!(library, c"_ZN16dimension_system14option_defaultEiPi"),
            replace_spline: method!(library, c"_ZN16dimension_system14replace_splineEP6g_nodeP11DCM_bs_data"),
            update_spline: method!(library, c"_ZN16dimension_system13update_splineEP6g_nodeP11DCM_bs_data"),
            enquire_spline: method!(library, c"_ZN16dimension_system14enquire_splineEP6g_nodeP11DCM_bs_data"),
            get_d_of_g: method!(library, c"_ZN16dimension_system10get_d_of_gEP6g_nodeiPP6d_nodePPv"),
            get_d_of_p: method!(library, c"_ZN16dimension_system10get_d_of_pEP6p_nodeiPP6d_nodePPv"),
            get_d_of_v: method!(library, c"_ZN16dimension_system10get_d_of_vEP6v_nodeiPP6d_nodePPv"),
            get_e_of_g: method!(library, c"_ZN16dimension_system10get_e_of_gEP6g_nodeiPP6e_nodePPv"),
            get_e_of_p: method!(library, c"_ZN16dimension_system10get_e_of_pEP6p_nodeiPP6e_nodePPv"),
            get_e_of_v: method!(library, c"_ZN16dimension_system10get_e_of_vEP6v_nodeiPP6e_nodePPv"),
            get_g_of_d: method!(library, c"_ZN16dimension_system10get_g_of_dEP6d_nodeiPP6g_nodePPv"),
            get_g_of_e: method!(library, c"_ZN16dimension_system10get_g_of_eEP6e_nodeiPP6g_nodePPv"),
            get_g_of_g: method!(library, c"_ZN16dimension_system10get_g_of_gEP6g_nodeiPS1_PPv"),
            get_g_of_p: method!(library, c"_ZN16dimension_system10get_g_of_pEP6p_nodePP6g_nodePPv"),
            get_g_of_r: method!(library, c"_ZN16dimension_system10get_g_of_rEP6r_nodePP6g_nodePPv"),
            get_p_of_d: method!(library, c"_ZN16dimension_system10get_p_of_dEP6d_nodeiPP6p_nodePPv"),
            get_p_of_e: method!(library, c"_ZN16dimension_system10get_p_of_eEP6e_nodeiPP6p_nodePPv"),
            get_p_of_g: method!(library, c"_ZN16dimension_system10get_p_of_gEP6g_nodeiPP6p_nodePPv"),
            get_r_of_g: method!(library, c"_ZN16dimension_system10get_r_of_gEP6g_nodeiPP6r_nodePPv"),
            get_r_of_v: method!(library, c"_ZN16dimension_system10get_r_of_vEP6v_nodePP6r_nodePPv"),
            get_s_of_g: method!(library, c"_ZN16dimension_system10get_s_of_gEP6g_nodePS1_PPv"),
            get_v_of_d: method!(library, c"_ZN16dimension_system10get_v_of_dEP6d_nodePP6v_nodePPv"),
            get_v_of_e: method!(library, c"_ZN16dimension_system10get_v_of_eEP6e_nodeiPP6v_nodePPv"),
            get_v_of_r: method!(library, c"_ZN16dimension_system10get_v_of_rEP6r_nodePP6v_nodePPv"),
            list_g_nodes,
            list_d_nodes,
            list_r_nodes,
            list_e_nodes,
            list_v_nodes,
            list_p_nodes,
            set_g_label: method!(library, c"_ZN16dimension_system9set_labelEP6g_nodePKc"),
            set_d_label: method!(library, c"_ZN16dimension_system9set_labelEP6d_nodePKc"),
            set_r_label: method!(library, c"_ZN16dimension_system9set_labelEP6r_nodePKc"),
            set_v_label: method!(library, c"_ZN16dimension_system9set_labelEP6v_nodePKc"),
            set_e_label: method!(library, c"_ZN16dimension_system9set_labelEP6e_nodePKc"),
            set_p_label: method!(library, c"_ZN16dimension_system9set_labelEP6p_nodePKc"),
            reset_g: method!(library, c"_ZN16dimension_system5resetEP6g_node"),
            reset_d: method!(library, c"_ZN16dimension_system5resetEP6d_node"),
            reset_r: method!(library, c"_ZN16dimension_system5resetEP6r_node"),
            reset_v: method!(library, c"_ZN16dimension_system5resetEP6v_node"),
            reset_e: method!(library, c"_ZN16dimension_system5resetEP6e_node"),
            reset_p: method!(library, c"_ZN16dimension_system5resetEP6p_node"),
            list_singular_d_nodes,
            list_singular_r_nodes,
            list_singular_e_nodes,
            is_evaluated: method!(library, c"_ZN16dimension_system12is_evaluatedEv"),
            measured_value: method!(library, c"_ZN16dimension_system14measured_valueEP6d_nodePd"),
            enquire_winding_angle: method!(library, c"_ZN16dimension_system21enquire_winding_angleEP6d_nodePd"),
            underdefined_status: method!(library, c"_ZN16dimension_system19underdefined_statusEP6g_node"),
            d_satisfied: method!(library, c"_ZN16dimension_system9satisfiedEP6d_nodedd"),
            r_satisfied: method!(library, c"_ZN16dimension_system9satisfiedEP6r_nodedd"),
            e_satisfied: method!(library, c"_ZN16dimension_system9satisfiedEP6e_nodedd"),
            model_satisfied: method!(library, c"_ZN16dimension_system15model_satisfiedEidd"),
            degree_of_singularity: method!(library, c"_ZN16dimension_system21degree_of_singularityEPi"),
            freeze: method!(library, c"_ZN16dimension_system6freezeEP6g_node"),
            erase_all: method!(library, c"_ZN16dimension_system9erase_allEv"),
            journal_by_name: method!(library, c"_ZN16dimension_system15journal_by_nameEPKcji"),
            debug_xmit_opts2: method!(library, c"_ZN16dimension_system10debug_xmitEPKcii"),
            // The application calls the C function in a callback, as COMSOL calls `DCM_value`. The C function and
            // the C++ methods use the same object.
            run_single_task: method!(library, c"DCM_run_single_task"),
        })
    }
}
