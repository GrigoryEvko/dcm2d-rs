//! The backdoors `DCM2_*` of the original: the exported C++ functions that debug and test the library (task C.1fj).
//! `dcm_core::system::backdoors` has their work, and `dcm-capi` exports `DCM2_set_all_numerical`.
//!
//! A backdoor takes the `dimension_system *` as a `void *`, or a public node pointer: the original gives the address
//! of its internal node as the `g_node *` of `DCM_add_g`, thus a `DCM2_g_node *` is a `g_node *` of the application.
//! The C pointer of a node of this library is the address of its anchor, which keeps the address of the system object
//! (refer to `dcm_capi::handles::Anchor`). Thus a backdoor with a node only finds the system, as the original finds the
//! manager through the node.
//!
//! A null system object, or an object whose constructor failed, gives the result of the original for a null object or
//! a null manager: no work, and 0 or the documented value. A node pointer that is not a live node of its system stops
//! the process with a message (refer to the Failures section of the crate documentation).

use core::ffi::{CStr, c_char, c_int, c_uint, c_void};

use dcm_capi::frustum::CApp;
use dcm_capi::handles::{Anchor, NodeId};
use dcm_capi::system::{app_address, with_system};
use dcm_core::system::System;
use dcm_core::system::backdoors::{self as core_backdoors, EnumKind, ErrorOutput, IntNode, SystemInt, SystemOnly};
use dcm_core::system::list_ints::ListBackdoor;
use dcm_core::system::queries::{PartKind, Walked};
use dcm_types::ffi;

use crate::fatal;

/// Run the work of the backdoor `name` on the system object `ds`. A null object or an object with no inner system
/// gives `failure`, as the original does for a null object or a null manager.
///
/// # Safety
///
/// `ds` must be null or an object of a constructor of this library.
pub(crate) unsafe fn on_system<R>(
    ds: *mut c_void,
    name: &str,
    failure: R,
    work: impl FnOnce(&mut System<CApp>) -> R,
) -> R {
    let ds: *mut ffi::dimension_system = ds.cast();
    // SAFETY: the caller guarantees null or an object of this library.
    if unsafe { app_address(ds) }.is_null() {
        return failure;
    }
    // SAFETY: the object has an inner system, and the caller guarantees an object of this library.
    unsafe { with_system(ds, name, failure, work) }
}

/// Run the work of the backdoor `name` on the node with the C pointer `node` and its system.
///
/// # Safety
///
/// `node` must be the C pointer of a live node of this library.
unsafe fn on_node<R>(
    node: *mut c_void,
    name: &str,
    failure: R,
    work: impl FnOnce(&mut System<CApp>, NodeId) -> R,
) -> R {
    // SAFETY: the caller guarantees the C pointer of a live node, which is the address of its anchor.
    let ds = core::ptr::with_exposed_provenance_mut::<ffi::dimension_system>(unsafe { Anchor::system_of(node) });
    let found = |system: &mut System<CApp>| {
        let id = system.app.handles().find(node);
        match id {
            Some(id) => work(system, id),
            None => fatal(name, "the pointer is not a live node of its system"),
        }
    };
    // SAFETY: the anchor of a live node keeps the address of its live system object.
    unsafe { on_system(ds.cast(), name, failure, found) }
}

/// Return the node of an `int` backdoor of the letter `letter`, or stop the process. A variable is a g node of the core.
fn int_node(name: &str, id: NodeId, letter: char) -> IntNode {
    match (letter, id) {
        ('g', NodeId::G(g) | NodeId::V(g)) => IntNode::G(g),
        ('d', NodeId::D(d)) => IntNode::D(d),
        ('r', NodeId::R(r)) => IntNode::R(r),
        ('e', NodeId::E(e)) => IntNode::E(e),
        _ => fatal(name, "the node is not of the kind of the backdoor"),
    }
}

/// Return the g node of a node, or stop the process. A variable is a g node of the core.
fn g_node(name: &str, id: NodeId) -> dcm_core::model::arena::Id<dcm_core::system::nodes::GNode> {
    match id {
        NodeId::G(g) | NodeId::V(g) => g,
        _ => fatal(name, "the node is not a g node"),
    }
}

/// Define the backdoors with the system and one `int` of [`SystemInt`].
macro_rules! system_int {
    ($($name:ident = $symbol:literal => $backdoor:ident;)*) => {$(
        #[doc = concat!("The backdoor `", $symbol, "`: refer to [`SystemInt::", stringify!($backdoor), "`].")]
        ///
        /// # Safety
        ///
        /// `ds` must be null or an object of a constructor of this library.
        #[unsafe(export_name = $symbol)]
        pub unsafe extern "C" fn $name(ds: *mut c_void, n: c_int) {
            let backdoor = SystemInt::$backdoor;
            // SAFETY: the caller obeys the contract.
            unsafe { on_system(ds, backdoor.name(), (), |s| s.system_int_backdoor(backdoor, n)) }
        }
    )*};
}

system_int! {
    allow_num_occ = "_Z18DCM2_allow_num_occPvi" => AllowNumOcc;
    pre_resolve_on = "_Z19DCM2_pre_resolve_onPvi" => PreResolveOn;
    preprocess_rigid_dimensions = "_Z32DCM2_preprocess_rigid_dimensionsPvi" => PreprocessRigidDimensions;
    set_verify_derivatives = "_Z27DCM2_set_verify_derivativesPvi" => VerifyDerivatives;
    set_curve_length_scaling = "_Z29DCM2_set_curve_length_scalingPvi" => CurveLengthScaling;
    set_do_splitting = "_Z21DCM2_set_do_splittingPvi" => DoSplitting;
    set_compute_singular = "_Z25DCM2_set_compute_singularPvi" => ComputeSingular;
    set_no_tform_prop = "_Z22DCM2_set_no_tform_propPvi" => NoTformProp;
    partition_solve_sigs = "_Z25DCM2_partition_solve_sigsPvi" => PartitionSolveSigs;
    set_order_dcm = "_Z18DCM2_set_order_dcmPvi" => OrderDcm;
    set_force_min_dist_drag = "_Z28DCM2_set_force_min_dist_dragPvi" => ForceMinDistDrag;
    set_order_by_creation = "_Z26DCM2_set_order_by_creationPvi" => OrderByCreation;
    set_maintain_dependee_constraints = "_Z38DCM2_set_maintain_dependee_constraintsPvi" => MaintainDependeeConstraints;
    set_movement_of_failing_geometries = "_Z39DCM2_set_movement_of_failing_geometriesPvi" => MovementOfFailingGeometries;
    set_splines_450 = "_Z20DCM2_set_splines_450Pvi" => Splines450;
    set_reparameterisation_allowed = "_Z35DCM2_set_reparameterisation_allowedPvi" => ReparameterisationAllowed;
    prevent_low_s_index_resolves = "_Z33DCM2_prevent_low_s_index_resolvesPvi" => PreventLowSIndexResolves;
    set_linear_inequalities_analytical_resolving
        = "_Z49DCM2_set_linear_inequalities_analytical_resolvingPvi" => LinearInequalitiesAnalytical;
    set_force_abort = "_Z20DCM2_set_force_abortPv20DCM2_abort_test_type" => ForceAbort;
    set_lapack_cutoff = "_Z22DCM2_set_lapack_cutoffPvi" => LapackCutoff;
    set_use_t_nodes = "_Z20DCM2_set_use_t_nodesPvi" => UseTNodes;
}

/// Define the backdoors with the system only of [`SystemOnly`].
macro_rules! system_only {
    ($($name:ident = $symbol:literal => $backdoor:ident;)*) => {$(
        #[doc = concat!("The backdoor `", $symbol, "`: refer to [`SystemOnly::", stringify!($backdoor), "`].")]
        ///
        /// # Safety
        ///
        /// `ds` must be null or an object of a constructor of this library.
        #[unsafe(export_name = $symbol)]
        pub unsafe extern "C" fn $name(ds: *mut c_void) {
            let backdoor = SystemOnly::$backdoor;
            // SAFETY: the caller obeys the contract.
            unsafe { on_system(ds, backdoor.name(), (), |s| s.system_backdoor(backdoor)) }
        }
    )*};
}

system_only! {
    please_check_constraints = "_Z29DCM2_please_check_constraintsPv" => PleaseCheckConstraints;
    enable_partitioning = "_Z24DCM2_enable_partitioningPv" => EnablePartitioning;
    disable_partitioning = "_Z25DCM2_disable_partitioningPv" => DisablePartitioning;
    toggle_simplex_for_inequalities = "_Z36DCM2_toggle_simplex_for_inequalitiesPv" => ToggleSimplex;
    reset_tag = "_Z14DCM2_reset_tagPv" => ResetTag;
}

/// `DCM2_set_max_partition_size(ds, n)` (0x2afeb0): refer to `System::set_max_partition_size`. A null object gives −1.
///
/// # Safety
///
/// `ds` must be null or an object of a constructor of this library.
#[unsafe(export_name = "_Z27DCM2_set_max_partition_sizePvi")]
pub unsafe extern "C" fn set_max_partition_size(ds: *mut c_void, n: c_int) -> c_int {
    // SAFETY: the caller obeys the contract.
    unsafe { on_system(ds, "DCM2_set_max_partition_size", -1, |s| s.set_max_partition_size(n)) }
}

/// `DCM2_seed_randomiser(ds, seed)` (0x2adcb0): refer to `System::seed_randomiser`.
///
/// # Safety
///
/// `ds` must be null or an object of a constructor of this library.
#[unsafe(export_name = "_Z20DCM2_seed_randomiserPvj")]
pub unsafe extern "C" fn seed_randomiser(ds: *mut c_void, seed: c_uint) {
    // SAFETY: the caller obeys the contract.
    unsafe { on_system(ds, "DCM2_seed_randomiser", (), |s| s.seed_randomiser(seed)) }
}

/// `DCM2_set_timing(ds, timing)` (0x2b0cd0): refer to `System::set_timing_null`. The port has no `D3U_timing_mgr`, thus
/// a timing manager that is not null stops the process.
///
/// # Safety
///
/// `ds` must be null or an object of a constructor of this library.
#[unsafe(export_name = "_Z15DCM2_set_timingPvP14D3U_timing_mgr")]
pub unsafe extern "C" fn set_timing(ds: *mut c_void, timing: *mut c_void) {
    const NAME: &str = "DCM2_set_timing";
    // SAFETY: the caller obeys the contract.
    unsafe {
        on_system(ds, NAME, (), |s| {
            if !timing.is_null() {
                fatal(NAME, "the timing manager D3U_timing_mgr has no port (task C.1fj)");
            }
            s.set_timing_null();
        });
    }
}

/// `DCM2_set_graph_pictures_level(ds, n)` (0x2afbe0): refer to `System::set_graph_pictures_level`.
///
/// # Safety
///
/// `ds` must be null or an object of a constructor of this library.
#[unsafe(export_name = "_Z29DCM2_set_graph_pictures_levelPvi")]
pub unsafe extern "C" fn set_graph_pictures_level(ds: *mut c_void, n: c_int) {
    // SAFETY: the caller obeys the contract.
    unsafe {
        on_system(ds, "DCM2_set_graph_pictures_level", (), |s| {
            s.set_graph_pictures_level(n)
        })
    }
}

/// `DCM2_get_graph_pictures_level(ds)` (0x2afc40): refer to `System::graph_pictures_level`. A null object gives 0.
///
/// # Safety
///
/// `ds` must be null or an object of a constructor of this library.
#[unsafe(export_name = "_Z29DCM2_get_graph_pictures_levelPv")]
pub unsafe extern "C" fn get_graph_pictures_level(ds: *mut c_void) -> c_int {
    // SAFETY: the caller obeys the contract.
    unsafe { on_system(ds, "DCM2_get_graph_pictures_level", 0, |s| s.graph_pictures_level()) }
}

/// `DCM2_set_journal_replay(ds, n)` (0x2b0950): refer to `System::set_journal_replay`.
///
/// # Safety
///
/// `ds` must be null or an object of a constructor of this library.
#[unsafe(export_name = "_Z23DCM2_set_journal_replayPvi")]
pub unsafe extern "C" fn set_journal_replay(ds: *mut c_void, n: c_int) {
    // SAFETY: the caller obeys the contract.
    unsafe { on_system(ds, "DCM2_set_journal_replay", (), |s| s.set_journal_replay(n)) }
}

/// `DCM2_reset_journalling(ds)` (0x2b08f0): refer to `System::reset_journalling`.
///
/// # Safety
///
/// `ds` must be null or an object of a constructor of this library.
#[unsafe(export_name = "_Z22DCM2_reset_journallingPv")]
pub unsafe extern "C" fn reset_journalling(ds: *mut c_void) {
    // SAFETY: the caller obeys the contract.
    unsafe { on_system(ds, "DCM2_reset_journalling", (), |s| s.reset_journalling()) }
}

/// `DCM2_send_errors_to_stdout(ds, n)` (0x2b09b0): the warnings go to the standard output stream if `n` is not 0,
/// else nowhere. A null object changes nothing.
///
/// # Safety
///
/// `ds` must be null or an object of a constructor of this library.
#[unsafe(export_name = "_Z26DCM2_send_errors_to_stdoutPvi")]
pub unsafe extern "C" fn send_errors_to_stdout(ds: *mut c_void, n: c_int) {
    // SAFETY: the caller obeys the contract.
    unsafe {
        on_system(ds, "DCM2_send_errors_to_stdout", (), |_| {
            core_backdoors::send_errors_to(ErrorOutput::Stdout, n != 0);
        });
    }
}

/// `DCM2_send_errors_to_stderr(ds, n)` (0x2b0a10): the warnings go to the standard error stream if `n` is not 0, else
/// nowhere. A null object changes nothing.
///
/// # Safety
///
/// `ds` must be null or an object of a constructor of this library.
#[unsafe(export_name = "_Z26DCM2_send_errors_to_stderrPvi")]
pub unsafe extern "C" fn send_errors_to_stderr(ds: *mut c_void, n: c_int) {
    // SAFETY: the caller obeys the contract.
    unsafe {
        on_system(ds, "DCM2_send_errors_to_stderr", (), |_| {
            core_backdoors::send_errors_to(ErrorOutput::Stderr, n != 0);
        });
    }
}

/// `DCM2_unit_tests(ds)` (0x2afca0): the build of the original has no unit tests, thus the result is 1, also for a
/// null object.
///
/// # Safety
///
/// `ds` must be null or an object of a constructor of this library.
#[unsafe(export_name = "_Z15DCM2_unit_testsPv")]
pub unsafe extern "C" fn unit_tests(ds: *mut c_void) -> c_int {
    // SAFETY: the caller obeys the contract.
    unsafe { on_system(ds, "DCM2_unit_tests", 1, |_| 1) }
}

/// `DCM2_test_FO_generation(ds, mode)` (0x2b2b40): the first-order test of each partition (refer to
/// `System::test_fo_generation_backdoor`). The result is a new array of `int` that starts with its count. A null
/// object gives null.
///
/// The original makes the array with `operator new[]`, and the caller owns it. This library uses `malloc`, as
/// `DCM2_my_partition` does, thus the `delete[]` of the caller releases it.
///
/// # Safety
///
/// `ds` must be null or an object of a constructor of this library.
#[unsafe(export_name = "_Z23DCM2_test_FO_generationPv16DCM_solving_mode")]
pub unsafe extern "C" fn test_fo_generation(ds: *mut c_void, mode: ffi::DCM_solving_mode) -> *mut c_int {
    const NAME: &str = "DCM2_test_FO_generation";
    let Ok(mode) = dcm_types::enums::SolvingMode::try_from(mode) else {
        fatal(NAME, "the solving mode is not a value of DCM_solving_mode")
    };
    let work = |s: &mut System<CApp>| {
        let array = s.test_fo_generation_backdoor(mode);
        // SAFETY: `malloc` has no precondition.
        let out = unsafe { malloc(core::mem::size_of_val(array.as_slice())) }.cast::<c_int>();
        if out.is_null() {
            fatal(NAME, "malloc gives no memory for the array");
        }
        // SAFETY: `out` has room for the values of `array`, and the two do not overlap.
        unsafe { core::ptr::copy_nonoverlapping(array.as_ptr(), out, array.len()) };
        out
    };
    // SAFETY: the caller obeys the contract.
    unsafe { on_system(ds, NAME, core::ptr::null_mut(), work) }
}

/// `DCM2_number_of_partitions(ds)` (0x2b0080): refer to `System::number_of_partitions`. A null object gives 0.
///
/// # Safety
///
/// `ds` must be null or an object of a constructor of this library.
#[unsafe(export_name = "_Z25DCM2_number_of_partitionsPv")]
pub unsafe extern "C" fn number_of_partitions(ds: *mut c_void) -> c_int {
    // SAFETY: the caller obeys the contract.
    unsafe { on_system(ds, "DCM2_number_of_partitions", 0, |s| s.number_of_partitions()) }
}

/// Define the backdoors `DCM2_X_int(node)`: the integer +48 of the node, or 0 for a null node.
macro_rules! node_int {
    ($($name:ident = $symbol:literal, $text:literal => $letter:literal;)*) => {$(
        #[doc = concat!("`", $text, "(node)`: the integer +48 of the node, or 0 for a null node.")]
        ///
        /// # Safety
        ///
        /// `node` must be null or the C pointer of a live node of this library.
        #[unsafe(export_name = $symbol)]
        pub unsafe extern "C" fn $name(node: *mut c_void) -> c_int {
            if node.is_null() {
                return 0;
            }
            // SAFETY: the caller guarantees a live node.
            unsafe { on_node(node, $text, 0, |s, id| s.node_int(int_node($text, id, $letter))) }
        }
    )*};
}

node_int! {
    g_int = "_Z10DCM2_g_intP11DCM2_g_node", "DCM2_g_int" => 'g';
    d_int = "_Z10DCM2_d_intP11DCM2_d_node", "DCM2_d_int" => 'd';
    r_int = "_Z10DCM2_r_intP11DCM2_r_node", "DCM2_r_int" => 'r';
    e_int = "_Z10DCM2_e_intP11DCM2_e_node", "DCM2_e_int" => 'e';
}

/// Define the backdoors `DCM2_set_X_int(node, n)`: refer to `System::set_node_int`. A null node does nothing.
macro_rules! set_node_int {
    ($($name:ident = $symbol:literal, $text:literal => $letter:literal;)*) => {$(
        #[doc = concat!("`", $text, "(node, n)`: write `n` into the integer +48 of the node.")]
        ///
        /// # Safety
        ///
        /// `node` must be null or the C pointer of a live node of this library.
        #[unsafe(export_name = $symbol)]
        pub unsafe extern "C" fn $name(node: *mut c_void, n: c_int) {
            if node.is_null() {
                return;
            }
            // SAFETY: the caller guarantees a live node.
            unsafe { on_node(node, $text, (), |s, id| s.set_node_int(int_node($text, id, $letter), n)) }
        }
    )*};
}

set_node_int! {
    set_g_int = "_Z14DCM2_set_g_intP11DCM2_g_nodei", "DCM2_set_g_int" => 'g';
    set_d_int = "_Z14DCM2_set_d_intP11DCM2_d_nodei", "DCM2_set_d_int" => 'd';
    set_r_int = "_Z14DCM2_set_r_intP11DCM2_r_nodei", "DCM2_set_r_int" => 'r';
    set_e_int = "_Z14DCM2_set_e_intP11DCM2_e_nodei", "DCM2_set_e_int" => 'e';
}

/// Return the g node of the C pointer `g` in the system `s`, or stop the process.
fn g_of(s: &System<CApp>, name: &str, g: *mut c_void) -> dcm_core::model::arena::Id<dcm_core::system::nodes::GNode> {
    match s.app.handles().find(g) {
        Some(id) => g_node(name, id),
        None => fatal(name, "the g node is not a live node of the system of the d node"),
    }
}

/// `DCM2_h_int(d, g)` (0x2ad960): the integer of the bond of `d` at `g`, or 0 if a node is null. Refer to
/// `System::h_int`.
///
/// # Safety
///
/// `d` and `g` must be null or the C pointers of a live d node and a live g node of one system of this library.
#[unsafe(export_name = "_Z10DCM2_h_intP11DCM2_d_nodeP11DCM2_g_node")]
pub unsafe extern "C" fn h_int(d: *mut c_void, g: *mut c_void) -> c_int {
    const NAME: &str = "DCM2_h_int";
    if d.is_null() || g.is_null() {
        return 0;
    }
    // SAFETY: the caller guarantees a live node.
    unsafe {
        on_node(d, NAME, 0, |s, id| match id {
            NodeId::D(d) => s.h_int(d, g_of(s, NAME, g)),
            _ => fatal(NAME, "the first node is not a d node"),
        })
    }
}

/// `DCM2_set_h_int(d, g, n)` (0x2ad540): refer to `System::set_h_int`. A null node does nothing.
///
/// # Safety
///
/// `d` and `g` must be null or the C pointers of a live d node and a live g node of one system of this library.
#[unsafe(export_name = "_Z14DCM2_set_h_intP11DCM2_d_nodeP11DCM2_g_nodei")]
pub unsafe extern "C" fn set_h_int(d: *mut c_void, g: *mut c_void, n: c_int) {
    const NAME: &str = "DCM2_set_h_int";
    if d.is_null() || g.is_null() {
        return;
    }
    // SAFETY: the caller guarantees a live node.
    unsafe {
        on_node(d, NAME, (), |s, id| match id {
            NodeId::D(d) => {
                let g = g_of(s, NAME, g);
                s.set_h_int(d, g, n);
            }
            _ => fatal(NAME, "the first node is not a d node"),
        });
    }
}

/// `DCM2_hr_int(r)` (0x2ad990): the integer of the radius bond of the r node, or 0 for a null node. Refer to
/// `System::hr_int`.
///
/// # Safety
///
/// `r` must be null or the C pointer of a live r node of this library.
#[unsafe(export_name = "_Z11DCM2_hr_intP11DCM2_r_node")]
pub unsafe extern "C" fn hr_int(r: *mut c_void) -> c_int {
    const NAME: &str = "DCM2_hr_int";
    if r.is_null() {
        return 0;
    }
    // SAFETY: the caller guarantees a live node.
    unsafe {
        on_node(r, NAME, 0, |s, id| match id {
            NodeId::R(r) => s.hr_int(r),
            _ => fatal(NAME, "the node is not an r node"),
        })
    }
}

/// `DCM2_set_hr_int(r, n)` (0x2ad730): refer to `System::set_hr_int`. A null node does nothing.
///
/// # Safety
///
/// `r` must be null or the C pointer of a live r node of this library.
#[unsafe(export_name = "_Z15DCM2_set_hr_intP11DCM2_r_nodei")]
pub unsafe extern "C" fn set_hr_int(r: *mut c_void, n: c_int) {
    const NAME: &str = "DCM2_set_hr_int";
    if r.is_null() {
        return;
    }
    // SAFETY: the caller guarantees a live node.
    unsafe {
        on_node(r, NAME, (), |s, id| match id {
            NodeId::R(r) => s.set_hr_int(r, n),
            _ => fatal(NAME, "the node is not an r node"),
        });
    }
}

/// Define the backdoors with the system only of [`ListBackdoor`].
macro_rules! list_backdoor {
    ($($name:ident = $symbol:literal => $backdoor:ident;)*) => {$(
        #[doc = concat!("The backdoor `", $symbol, "`: refer to [`ListBackdoor::", stringify!($backdoor), "`].")]
        ///
        /// # Safety
        ///
        /// `ds` must be null or an object of a constructor of this library.
        #[unsafe(export_name = $symbol)]
        pub unsafe extern "C" fn $name(ds: *mut c_void) {
            let backdoor = ListBackdoor::$backdoor;
            // SAFETY: the caller obeys the contract.
            unsafe { on_system(ds, backdoor.name(), (), |s| s.list_backdoor(backdoor)) }
        }
    )*};
}

list_backdoor! {
    set_ints = "_Z13DCM2_set_intsPv" => SetInts;
    reset_ints = "_Z15DCM2_reset_intsPv" => ResetInts;
    order_lists = "_Z16DCM2_order_listsPv" => OrderLists;
}

/// `DCM2_shuffle_lists(ds, n)` (0x2ade50): refer to `System::shuffle_lists`.
///
/// # Safety
///
/// `ds` must be null or an object of a constructor of this library.
#[unsafe(export_name = "_Z18DCM2_shuffle_listsPvi")]
pub unsafe extern "C" fn shuffle_lists(ds: *mut c_void, n: c_int) {
    // SAFETY: the caller obeys the contract.
    unsafe { on_system(ds, "DCM2_shuffle_lists", (), |s| s.shuffle_lists(n)) }
}

/// `DCM2_set_shuffle_partitions(ds, seed, n)` (0x2afa20): refer to `System::set_shuffle_partitions`.
///
/// # Safety
///
/// `ds` must be null or an object of a constructor of this library.
#[unsafe(export_name = "_Z27DCM2_set_shuffle_partitionsPvji")]
pub unsafe extern "C" fn set_shuffle_partitions(ds: *mut c_void, seed: c_uint, n: c_int) {
    // SAFETY: the caller obeys the contract.
    unsafe {
        on_system(ds, "DCM2_set_shuffle_partitions", (), |s| {
            s.set_shuffle_partitions(seed, n);
        });
    }
}

/// `DCM2_get_depth(g)` (0x2b0c60): the depth of the g node (+272), or −1 for a null node.
///
/// # Safety
///
/// `g` must be null or the C pointer of a live g node of this library.
#[unsafe(export_name = "_Z14DCM2_get_depthP11DCM2_g_node")]
pub unsafe extern "C" fn get_depth(g: *mut c_void) -> c_int {
    const NAME: &str = "DCM2_get_depth";
    if g.is_null() {
        return -1;
    }
    // SAFETY: the caller guarantees a live node.
    unsafe { on_node(g, NAME, -1, |s, id| s.depth_of(g_node(NAME, id))) }
}

/// `DCM2_force_fail(g)` (0x2b1240): bit 19 of the flag word +488 of the g node. The original reads the node with no
/// check, thus a null node stops the process.
///
/// # Safety
///
/// `g` must be the C pointer of a live g node of this library.
#[unsafe(export_name = "_Z15DCM2_force_failP11DCM2_g_node")]
pub unsafe extern "C" fn force_fail(g: *mut c_void) -> c_int {
    const NAME: &str = "DCM2_force_fail";
    if g.is_null() {
        fatal(NAME, "the node is null, and the original reads it with no check");
    }
    // SAFETY: the caller guarantees a live node.
    unsafe { on_node(g, NAME, 0, |s, id| s.force_fail(g_node(NAME, id))) }
}

/// `DCM2_set_force_fail(g, n)` (0x2b1070): refer to `System::set_force_fail`. A null node does nothing.
///
/// # Safety
///
/// `g` must be null or the C pointer of a live g node of this library.
#[unsafe(export_name = "_Z19DCM2_set_force_failP11DCM2_g_nodei")]
pub unsafe extern "C" fn set_force_fail(g: *mut c_void, n: c_int) {
    const NAME: &str = "DCM2_set_force_fail";
    if g.is_null() {
        return;
    }
    // SAFETY: the caller guarantees a live node.
    unsafe { on_node(g, NAME, (), |s, id| s.set_force_fail(g_node(NAME, id), n)) }
}

/// `DCM2_get_equation_type(e)` (0x2b2cf0): the type of the equation of the e node. The original reads the node with no
/// check, thus a null node stops the process.
///
/// # Safety
///
/// `e` must be the C pointer of a live e node of this library.
#[unsafe(export_name = "_Z22DCM2_get_equation_typeP11DCM2_e_node")]
pub unsafe extern "C" fn get_equation_type(e: *mut c_void) -> c_int {
    const NAME: &str = "DCM2_get_equation_type";
    if e.is_null() {
        fatal(NAME, "the node is null, and the original reads it with no check");
    }
    // SAFETY: the caller guarantees a live node.
    unsafe {
        on_node(e, NAME, 0, |s, id| match id {
            NodeId::E(e) => s.equation_type(e),
            _ => fatal(NAME, "the node is not an e node"),
        })
    }
}

/// `DCM2_tag(node)` (0x2b0ab0): the result is 0, and the function reads no argument.
#[unsafe(export_name = "_Z8DCM2_tagP9DCM2_node")]
pub extern "C" fn tag(node: *mut c_void) -> c_int {
    let _ = node;
    0
}

/// `DCM2_help_tag(d, g1, g2)` (0x2b0ad0): the result is 0, and the function reads no argument.
#[unsafe(export_name = "_Z13DCM2_help_tagP11DCM2_d_nodeP11DCM2_g_nodeS2_")]
pub extern "C" fn help_tag(d: *mut c_void, g1: *mut c_void, g2: *mut c_void) -> c_int {
    let _ = (d, g1, g2);
    0
}

/// `DCM2_collection_tag(collection)` (0x2b0ae0): the result is 0, and the function reads no argument.
#[unsafe(export_name = "_Z19DCM2_collection_tagP22DCM2_g_node_collection")]
pub extern "C" fn collection_tag(collection: *mut c_void) -> c_int {
    let _ = collection;
    0
}

/// `DCM2_partition_tag(g, &array, &count)` (0x2afea0): write null and 0 into the two outputs, and give 0. The function
/// does not read the node.
///
/// # Safety
///
/// `array` and `count` must be writable.
#[unsafe(export_name = "_Z18DCM2_partition_tagP11DCM2_g_nodePPiS1_")]
pub unsafe extern "C" fn partition_tag(g: *mut c_void, array: *mut *mut c_int, count: *mut c_int) -> c_int {
    let _ = g;
    // SAFETY: the caller guarantees two writable outputs, as the original writes them with no check.
    unsafe {
        count.write(0);
        array.write(core::ptr::null_mut());
    }
    0
}

/// `DCM2_available()` (0x2b0c80): the result is 1.
#[unsafe(export_name = "_Z14DCM2_availablev")]
pub extern "C" fn available() -> c_int {
    1
}

/// `DCM2_set_force_dnodes_to_be_satisfied(ds, n)` (0x2b0ac0): the function of the original has no body.
#[unsafe(export_name = "_Z37DCM2_set_force_dnodes_to_be_satisfiedPvi")]
pub extern "C" fn set_force_dnodes_to_be_satisfied(ds: *mut c_void, n: c_int) {
    let _ = (ds, n);
}

/// `DCM2_set_inspect_geometry_positioning(ds, positioner)` (0x2b2980): the function of the original has no body.
#[unsafe(export_name = "_Z37DCM2_set_inspect_geometry_positioningPvP15DCM2_positioner")]
pub extern "C" fn set_inspect_geometry_positioning(ds: *mut c_void, positioner: *mut c_void) {
    let _ = (ds, positioner);
}

/// Return the C text of an enum value, or null.
fn text_pointer(text: Option<&'static CStr>) -> *const c_char {
    text.map_or(core::ptr::null(), CStr::as_ptr)
}

/// `DCM2_bd_enum_to_string(DCM_m_and_e_outcome)` (0x2b0c90): the text of the value, or null.
#[unsafe(export_name = "_Z22DCM2_bd_enum_to_string19DCM_m_and_e_outcome")]
pub extern "C" fn enum_to_string_m_and_e_outcome(value: c_int) -> *const c_char {
    text_pointer(core_backdoors::enum_text(EnumKind::MAndEOutcome, value))
}

/// `DCM2_bd_enum_to_string(DCM_node_type)` (0x2b0ca0): the text of the value, or null.
#[unsafe(export_name = "_Z22DCM2_bd_enum_to_string13DCM_node_type")]
pub extern "C" fn enum_to_string_node_type(value: c_int) -> *const c_char {
    text_pointer(core_backdoors::enum_text(EnumKind::NodeType, value))
}

/// `DCM2_bd_enum_to_string(d_node_status)` (0x2b0cb0): the text of the value, or null.
#[unsafe(export_name = "_Z22DCM2_bd_enum_to_string13d_node_status")]
pub extern "C" fn enum_to_string_d_node_status(value: c_int) -> *const c_char {
    text_pointer(core_backdoors::enum_text(EnumKind::DNodeStatus, value))
}

/// `DCM2_bd_enum_to_string(DCM2_abort_test_type)` (0x2b0cc0): the text of the value, or null.
#[unsafe(export_name = "_Z22DCM2_bd_enum_to_string20DCM2_abort_test_type")]
pub extern "C" fn enum_to_string_abort_test_type(value: c_int) -> *const c_char {
    text_pointer(core_backdoors::enum_text(EnumKind::AbortTestType, value))
}

/// `DCM2_freeze_p_node(ds, p)` (0x2b3050): refer to `System::freeze_p_node_backdoor`. A null object gives 0, and a
/// null p node gives 1 with no work.
///
/// # Safety
///
/// `ds` must be null or an object of a constructor of this library, and `p` null or the C pointer of a live p node of
/// that system.
#[unsafe(export_name = "_Z18DCM2_freeze_p_nodePvP6p_node")]
pub unsafe extern "C" fn freeze_p_node(ds: *mut c_void, p: *mut c_void) -> c_int {
    const NAME: &str = "DCM2_freeze_p_node";
    let work = |s: &mut System<CApp>| {
        let node = if p.is_null() {
            None
        } else {
            match s.app.handles().find(p) {
                Some(NodeId::P(p)) => Some(p),
                _ => fatal(NAME, "the pointer is not a live p node of the system"),
            }
        };
        s.freeze_p_node_backdoor(node)
    };
    // SAFETY: the caller obeys the contract.
    unsafe { on_system(ds, NAME, 0, work) }
}

/// `DCM2_get_jiggled_compute_outcome(g)` (0x2aec70): refer to `System::jiggled_compute_outcome`. A null node gives 0.
///
/// # Safety
///
/// `g` must be null or the C pointer of a live g node of this library.
#[unsafe(export_name = "_Z32DCM2_get_jiggled_compute_outcomeP11DCM2_g_node")]
pub unsafe extern "C" fn get_jiggled_compute_outcome(g: *mut c_void) -> c_int {
    const NAME: &str = "DCM2_get_jiggled_compute_outcome";
    if g.is_null() {
        return 0;
    }
    // SAFETY: the caller guarantees a live node.
    unsafe { on_node(g, NAME, 0, |s, id| s.jiggled_compute_outcome(g_node(NAME, id))) }
}

/// `DCM2_get_equation_implicit_rigidity(e)` (0x2b2d00): refer to `System::equation_implicit_rigidity`. The original
/// calls slot 159 of the node with no check, thus a null node stops the process.
///
/// # Safety
///
/// `e` must be the C pointer of a live e node of this library.
#[unsafe(export_name = "_Z35DCM2_get_equation_implicit_rigidityP11DCM2_e_node")]
pub unsafe extern "C" fn get_equation_implicit_rigidity(e: *mut c_void) -> c_int {
    const NAME: &str = "DCM2_get_equation_implicit_rigidity";
    if e.is_null() {
        fatal(
            NAME,
            "the node is null, and the original calls slot 159 of the node with no check",
        );
    }
    // The original gives a `bool` in `al`. This function gives 0 or 1 in the full `eax`, which a caller of the `bool`
    // reads in the same way.
    // SAFETY: the caller guarantees a live node.
    unsafe {
        on_node(e, NAME, 0, |s, id| match id {
            NodeId::E(e) => c_int::from(s.equation_implicit_rigidity(e)),
            _ => fatal(NAME, "the node is not an e node"),
        })
    }
}

/// A virtual function of the PGM interface (`DCM2_profile_itf_impl`, 225 slots): the PGM engine has no port, thus a
/// call stops the process.
unsafe extern "C" fn pgm_slot(this: *mut c_void) {
    let _ = this;
    fatal(
        "DCM2_profile_itf_impl",
        "the virtual functions of the PGM interface (vtable 0xd98670) have no port (task C.1fm)",
    );
}

/// The virtual table of the PGM interface: the offset to the top and the type information (both 0), then the 225
/// slots.
#[repr(C)]
struct PgmTable {
    /// The offset to the top and the type information
    prefix: [usize; 2],
    /// The virtual functions
    slots: [unsafe extern "C" fn(*mut c_void); 225],
}

/// The one virtual table of the PGM interface objects of this library.
static PGM_TABLE: PgmTable = PgmTable {
    prefix: [0; 2],
    slots: [pgm_slot; 225],
};

/// `DCM2_idim_sys_manager::enquire_dcm_pgm_interface()` (0x8179d0): the PGM interface of the manager (+2448). The first
/// call makes the object of 24 bytes (the virtual table, the manager, and 0), and each call gives its address. The
/// object goes with the system. In this library the manager is the inner system of the object (the first word of a
/// `dimension_system`), and a call through the virtual table stops the process.
///
/// # Safety
///
/// `manager` must be the inner system of a live object of this library (`*(void **)ds`).
#[unsafe(export_name = "_ZN21DCM2_idim_sys_manager25enquire_dcm_pgm_interfaceEv")]
pub unsafe extern "C" fn enquire_dcm_pgm_interface(manager: *mut c_void) -> *mut c_void {
    const NAME: &str = "DCM2_idim_sys_manager::enquire_dcm_pgm_interface";
    // The word holds the inner system as the first word of a `dimension_system` does.
    let mut object = manager;
    let work = |s: &mut System<CApp>| {
        let table = (&raw const PGM_TABLE.slots).expose_provenance();
        let interface = s
            .pgm_interface
            .get_or_insert_with(|| Box::new([table, manager.expose_provenance(), 0]));
        core::ptr::from_mut::<[usize; 3]>(interface).cast::<c_void>()
    };
    // SAFETY: the caller guarantees a live inner system, thus the word is a `dimension_system` of this library.
    unsafe { on_system((&raw mut object).cast(), NAME, core::ptr::null_mut(), work) }
}

/// `DCM2_enable_itf2(manager)` (0x817a20): a jump to `enquire_dcm_pgm_interface` (0x8179d0).
///
/// # Safety
///
/// As for [`enquire_dcm_pgm_interface`].
#[unsafe(export_name = "_Z16DCM2_enable_itf2P21DCM2_idim_sys_manager")]
pub unsafe extern "C" fn enable_itf2(manager: *mut c_void) -> *mut c_void {
    // SAFETY: the caller obeys the contract.
    unsafe { enquire_dcm_pgm_interface(manager) }
}

/// Slot 2 of the application object of the rigidity analyser (`DCM2_rigidity_analyser_app`): the destructor of a
/// collection (0x271810) calls it with the collection and its tag.
type CollectionGoneSlot = unsafe extern "C" fn(*mut c_void, *mut c_void, *mut c_void);

/// Call slot 2 of the application object of the rigidity analyser: refer to
/// `dcm_core::system::rigidity::CollectionGone`.
fn rigidity_collection_gone(app: usize, collection: usize, tag: usize) {
    let app = core::ptr::with_exposed_provenance_mut::<c_void>(app);
    // SAFETY: the application gave a C++ object with a virtual table of at least three slots to
    // `DCM2_set_analyse_rigidity`, and it lives while the system lives.
    unsafe {
        let slot = app.cast::<*const CollectionGoneSlot>().read().add(2).read();
        slot(
            app,
            core::ptr::with_exposed_provenance_mut(collection),
            core::ptr::with_exposed_provenance_mut(tag),
        );
    }
}

/// `DCM2_set_analyse_rigidity(g, app)` (0x2b2a20): refer to `System::set_analyse_rigidity`. A null node or a null
/// application object gives null, and so does each call after the first of a system.
///
/// # Safety
///
/// `g` must be null or the C pointer of a live g node of this library. `app` must be null or a C++ object with a
/// virtual table of at least three slots, which lives while the system lives.
#[unsafe(export_name = "_Z25DCM2_set_analyse_rigidityPK11DCM2_g_nodePK26DCM2_rigidity_analyser_app")]
pub unsafe extern "C" fn set_analyse_rigidity(g: *mut c_void, app: *mut c_void) -> *mut c_void {
    const NAME: &str = "DCM2_set_analyse_rigidity";
    if g.is_null() || app.is_null() {
        return core::ptr::null_mut();
    }
    // SAFETY: the caller guarantees a live node, whose anchor keeps the address of the system object.
    let manager = unsafe {
        core::ptr::with_exposed_provenance_mut::<*mut c_void>(Anchor::system_of(g))
            .read()
            .expose_provenance()
    };
    let work = |s: &mut System<CApp>, id: NodeId| {
        let _ = g_node(NAME, id);
        s.set_analyse_rigidity(app.expose_provenance(), manager, rigidity_collection_gone)
            .map_or(core::ptr::null_mut(), core::ptr::with_exposed_provenance_mut)
    };
    // SAFETY: the caller guarantees a live node.
    unsafe { on_node(g, NAME, core::ptr::null_mut(), work) }
}

/// Run `work` on the system of the `DCM2_rigidity_analyser_dcm` object `this`: its first word is the internal, whose
/// word +24 holds the inner system (the first word of the `dimension_system`).
///
/// # Safety
///
/// `this` must be a `DCM2_rigidity_analyser_dcm` of `DCM2_set_analyse_rigidity` of a live system of this library.
unsafe fn on_analyser<R>(this: *mut c_void, name: &str, failure: R, work: impl FnOnce(&mut System<CApp>) -> R) -> R {
    // SAFETY: the caller guarantees the object and its internal.
    let mut object = unsafe { this.cast::<*const *mut c_void>().read().add(3).read() };
    // SAFETY: the word holds the inner system as the first word of a `dimension_system` does.
    unsafe { on_system((&raw mut object).cast(), name, failure, work) }
}

/// `DCM2_rigidity_analyser_dcm::add_collection(tag)` (0x271070): refer to `System::add_rigidity_collection`.
///
/// # Safety
///
/// `this` must be an analyser object of `DCM2_set_analyse_rigidity` of a live system of this library.
#[unsafe(export_name = "_ZNK26DCM2_rigidity_analyser_dcm14add_collectionEPv")]
pub unsafe extern "C" fn rigidity_add_collection(this: *mut c_void, tag: *mut c_void) -> *mut c_void {
    let work = |s: &mut System<CApp>| {
        core::ptr::with_exposed_provenance_mut(s.add_rigidity_collection(tag.expose_provenance()))
    };
    // SAFETY: the caller obeys the contract.
    unsafe {
        on_analyser(
            this,
            "DCM2_rigidity_analyser_dcm::add_collection",
            core::ptr::null_mut(),
            work,
        )
    }
}

/// `DCM2_rigidity_analyser_dcm::add_to_collection(g, c)` (0x271200): refer to `System::add_to_rigidity_collection`.
/// A null node or a null collection gives 0, else the result is 1.
///
/// # Safety
///
/// `this` must be an analyser object of a live system of this library, `g` null or a live g node of that system, and
/// `collection` null or a collection of the analyser.
#[unsafe(export_name = "_ZNK26DCM2_rigidity_analyser_dcm17add_to_collectionEP11DCM2_g_nodeP22DCM2_g_node_collection")]
pub unsafe extern "C" fn rigidity_add_to_collection(
    this: *mut c_void,
    g: *mut c_void,
    collection: *mut c_void,
) -> c_int {
    const NAME: &str = "DCM2_rigidity_analyser_dcm::add_to_collection";
    if g.is_null() || collection.is_null() {
        return 0;
    }
    let work = |s: &mut System<CApp>| {
        let g = g_of(s, NAME, g);
        s.add_to_rigidity_collection(g, collection.expose_provenance());
        1
    };
    // SAFETY: the caller obeys the contract.
    unsafe { on_analyser(this, NAME, 0, work) }
}

/// `DCM2_rigidity_analyser_dcm::remove_from_collection(g, c)` (0x272310): refer to
/// `System::remove_from_rigidity_collection`. A null node or a null collection gives 0, else the result is 1.
///
/// # Safety
///
/// As for [`rigidity_add_to_collection`].
#[unsafe(export_name = "_ZNK26DCM2_rigidity_analyser_dcm22remove_from_collectionEP11DCM2_g_nodeP22DCM2_g_node_collection")]
pub unsafe extern "C" fn rigidity_remove_from_collection(
    this: *mut c_void,
    g: *mut c_void,
    collection: *mut c_void,
) -> c_int {
    const NAME: &str = "DCM2_rigidity_analyser_dcm::remove_from_collection";
    if g.is_null() || collection.is_null() {
        return 0;
    }
    let work = |s: &mut System<CApp>| {
        let g = g_of(s, NAME, g);
        s.remove_from_rigidity_collection(g, collection.expose_provenance());
        1
    };
    // SAFETY: the caller obeys the contract.
    unsafe { on_analyser(this, NAME, 0, work) }
}

/// `DCM2_rigidity_analyser_dcm::erase_collection(c)` (0x2718b0): refer to `System::erase_rigidity_collection`. A null
/// collection gives 0, else the result is 1.
///
/// # Safety
///
/// `this` must be an analyser object of a live system of this library, and `collection` null or a collection of the
/// analyser.
#[unsafe(export_name = "_ZNK26DCM2_rigidity_analyser_dcm16erase_collectionEP22DCM2_g_node_collection")]
pub unsafe extern "C" fn rigidity_erase_collection(this: *mut c_void, collection: *mut c_void) -> c_int {
    if collection.is_null() {
        return 0;
    }
    let work = |s: &mut System<CApp>| {
        s.erase_rigidity_collection(collection.expose_provenance());
        1
    };
    // SAFETY: the caller obeys the contract.
    unsafe { on_analyser(this, "DCM2_rigidity_analyser_dcm::erase_collection", 0, work) }
}

/// `DCM2_rigidity_analyser_dcm::enquire_transform(c, m, &s)` (0x271340): refer to
/// `System::enquire_rigidity_transform`. A null collection gives 0 and writes nothing. Else the result is the status,
/// and for the statuses 0 thru 4 the 3×3 matrix goes into `m` and the first scale factor into `s`.
///
/// # Safety
///
/// `this` must be an analyser object of a live system of this library, `collection` null or a collection of the
/// analyser, `matrix` writable for nine doubles, and `scale` writable.
#[unsafe(export_name = "_ZNK26DCM2_rigidity_analyser_dcm17enquire_transformEP22DCM2_g_node_collectionPA3_dPd")]
pub unsafe extern "C" fn rigidity_enquire_transform(
    this: *mut c_void,
    collection: *mut c_void,
    matrix: *mut [f64; 3],
    scale: *mut f64,
) -> c_int {
    if collection.is_null() {
        return 0;
    }
    let work = |s: &mut System<CApp>| {
        let enquired = s.enquire_rigidity_transform(collection.expose_provenance());
        if let Some((m, l1)) = enquired.output {
            // SAFETY: the caller guarantees the two outputs.
            unsafe {
                for (row, values) in m.iter().enumerate() {
                    matrix.add(row).write(*values);
                }
                scale.write(l1);
            }
        }
        enquired.status
    };
    // SAFETY: the caller obeys the contract.
    unsafe { on_analyser(this, "DCM2_rigidity_analyser_dcm::enquire_transform", 0, work) }
}

/// `DCM2_set_dormant_state(type, node, on)` (0x2b1740): refer to `System::set_dormant_state`. A null node does
/// nothing. The type selects the class of the node in the original: a node of a different kind stops the process.
///
/// # Safety
///
/// `node` must be null or the C pointer of a live node of this library of the kind of `node_type` (0 a g node or a
/// variable, 1 a d node, 2 an r node, 3 an e node).
#[unsafe(export_name = "_Z22DCM2_set_dormant_state13DCM_node_typePvi")]
pub unsafe extern "C" fn set_dormant_state(node_type: c_int, node: *mut c_void, on: c_int) {
    const NAME: &str = "DCM2_set_dormant_state";
    if node.is_null() {
        return;
    }
    let work = |s: &mut System<CApp>, id: NodeId| {
        let walked = walked(NAME, id);
        let kind = match walked {
            Walked::G(_) | Walked::V(_) => 0,
            Walked::D(_) => 1,
            Walked::R(_) => 2,
            Walked::E(_) => 3,
            Walked::P(_) => -1,
        };
        if kind != node_type {
            fatal(NAME, "the node is not of the type of the call");
        }
        s.set_dormant_state(node_type, walked, on);
    };
    // SAFETY: the caller guarantees a live node.
    unsafe { on_node(node, NAME, (), work) }
}

/// Return the walked node of a C node.
fn walked(name: &str, id: NodeId) -> Walked {
    match id {
        NodeId::G(g) => Walked::G(g),
        NodeId::V(v) => Walked::V(v),
        NodeId::D(d) => Walked::D(d),
        NodeId::R(r) => Walked::R(r),
        NodeId::E(e) => Walked::E(e),
        _ => fatal(name, "the node is not a g, d, r, e, or v node"),
    }
}

/// Return the C node of a walked node.
const fn walked_id(node: Walked) -> NodeId {
    match node {
        Walked::G(g) => NodeId::G(g),
        Walked::V(v) => NodeId::V(v),
        Walked::D(d) => NodeId::D(d),
        Walked::R(r) => NodeId::R(r),
        Walked::E(e) => NodeId::E(e),
        Walked::P(p) => NodeId::P(p),
    }
}

/// The work of `DCM2_get_part_X_of_node(node, nodes, apps)`: refer to `System::part_nodes`. The original writes all
/// entries into each array that is not null, and gives the count. A null node stops the process: the original calls
/// slot 28 of the node before its test of null.
///
/// # Safety
///
/// `node` must be the C pointer of a live node of this library. Each array must be null or have room for each entry.
unsafe fn part_of_node(
    name: &str,
    kind: PartKind,
    node: *mut c_void,
    nodes: *mut *mut c_void,
    apps: *mut *mut c_void,
) -> c_int {
    if node.is_null() {
        fatal(
            name,
            "the node is null, and the original calls slot 28 of the node with no check",
        );
    }
    let work = |s: &mut System<CApp>, id: NodeId| {
        let walk = s.part_nodes(walked(name, id), kind);
        for &(index, node, app) in &walk.written {
            if !nodes.is_null() {
                // SAFETY: the caller guarantees room for each entry.
                unsafe { nodes.add(index).write(s.app.pointer(walked_id(node))) };
            }
            if !apps.is_null() {
                // SAFETY: as above.
                unsafe { apps.add(index).write(app.as_raw()) };
            }
        }
        walk.count
    };
    // SAFETY: the caller guarantees a live node.
    unsafe { on_node(node, name, 0, work) }
}

/// Define the backdoors `DCM2_get_part_X_of_node`.
macro_rules! part_of_node {
    ($($name:ident = $symbol:literal, $text:literal => $kind:ident;)*) => {$(
        #[doc = concat!("`", $text, "(node, nodes, apps)`: the nodes of the kind of the partition of the node and of its")]
        /// part children (refer to `System::part_nodes`).
        ///
        /// # Safety
        ///
        /// `node` must be the C pointer of a live node of this library. Each array must be null or have room for each
        /// entry.
        #[unsafe(export_name = $symbol)]
        pub unsafe extern "C" fn $name(node: *mut c_void, nodes: *mut *mut c_void, apps: *mut *mut c_void) -> c_int {
            // SAFETY: the caller obeys the contract.
            unsafe { part_of_node($text, PartKind::$kind, node, nodes, apps) }
        }
    )*};
}

part_of_node! {
    get_part_g_of_node = "_Z23DCM2_get_part_g_of_nodeP9DCM2_nodePP11DCM2_g_nodePPv", "DCM2_get_part_g_of_node" => G;
    get_part_d_of_node = "_Z23DCM2_get_part_d_of_nodeP9DCM2_nodePP11DCM2_d_nodePPv", "DCM2_get_part_d_of_node" => D;
    get_part_r_of_node = "_Z23DCM2_get_part_r_of_nodeP9DCM2_nodePP11DCM2_r_nodePPv", "DCM2_get_part_r_of_node" => R;
    get_part_e_of_node = "_Z23DCM2_get_part_e_of_nodeP9DCM2_nodePP11DCM2_e_nodePPv", "DCM2_get_part_e_of_node" => E;
    get_part_v_of_node
        = "_Z23DCM2_get_part_v_of_nodeP9DCM2_nodePP20DCM2_variable_g_nodePPv", "DCM2_get_part_v_of_node" => V;
}

unsafe extern "C" {
    /// The C function `malloc`. The original makes the array of `DCM2_my_partition` with `operator new[]`, which is
    /// `malloc` in the C++ library of glibc systems, and its `operator delete[]` is `free`. This library does not link
    /// the C++ library.
    fn malloc(size: usize) -> *mut c_void;
}

/// `DCM2_my_partition(g, out)` (0x2b2960): refer to `System::my_partition`. If `out` is not null, it gets a new array
/// with the application pointer of each node (with at least one byte, as `operator new[](0)` gives a pointer). The
/// result is the count. A null node stops the process: the original calls slot 28 of the node with no check.
///
/// # Safety
///
/// `g` must be the C pointer of a live g node of this library, and `out` null or writable.
#[unsafe(export_name = "_Z17DCM2_my_partitionP11DCM2_g_nodePPPv")]
pub unsafe extern "C" fn my_partition(g: *mut c_void, out: *mut *mut *mut c_void) -> c_int {
    const NAME: &str = "DCM2_my_partition";
    if g.is_null() {
        fatal(
            NAME,
            "the node is null, and the original calls slot 28 of the node with no check",
        );
    }
    let work = |s: &mut System<CApp>, id: NodeId| {
        let apps = s.my_partition(g_node(NAME, id));
        if !out.is_null() {
            let bytes = (apps.len() * core::mem::size_of::<*mut c_void>()).max(1);
            // SAFETY: `malloc` has no precondition.
            let array: *mut *mut c_void = unsafe { malloc(bytes) }.cast();
            if array.is_null() {
                fatal(NAME, "the allocation of the array failed");
            }
            for (index, app) in apps.iter().enumerate() {
                // SAFETY: the array has room for each pointer.
                unsafe { array.add(index).write(app.as_raw()) };
            }
            // SAFETY: the caller guarantees a writable `out`.
            unsafe { out.write(array) };
        }
        c_int::try_from(apps.len()).unwrap_or(c_int::MAX)
    };
    // SAFETY: the caller guarantees a live node.
    unsafe { on_node(g, NAME, 0, work) }
}

/// `DCM2_get_option_keys(ds, &n, cap, keys, all)` (0x2b3400): `DCM2_idim_sys_manager::get_option_keys` (0x696550).
/// With a null `n`: 0. Else `n` gets the count of `Options::keys(all)`. With a null `keys`, the result is `cap == 0`.
/// With a count less than `cap`, the result is 0. Else the original writes all keys, whatever `cap` is, and gives 1.
/// A null object gives 0.
///
/// # Safety
///
/// `ds` must be null or an object of a constructor of this library. `n` must be null or writable, and `keys` null or
/// with room for each key.
#[unsafe(export_name = "_Z20DCM2_get_option_keysPvPmmPib")]
pub unsafe extern "C" fn get_option_keys(
    ds: *mut c_void,
    n: *mut usize,
    cap: usize,
    keys: *mut c_int,
    all: bool,
) -> bool {
    let work = |_: &mut System<CApp>| {
        if n.is_null() {
            return false;
        }
        let listed = dcm_core::options::Options::keys(all);
        // SAFETY: the caller guarantees a writable `n`.
        unsafe { n.write(listed.len()) };
        if keys.is_null() {
            return cap == 0;
        }
        if listed.len() < cap {
            return false;
        }
        for (index, key) in listed.into_iter().enumerate() {
            // SAFETY: the caller guarantees room for each key.
            unsafe { keys.add(index).write(key) };
        }
        true
    };
    // SAFETY: the caller obeys the contract.
    unsafe { on_system(ds, "DCM2_get_option_keys", false, work) }
}

/// `DCM2_get_option_valid_states(ds, key, &n, cap, states)` (0x2b3480): `D3U_options_manager_base::
/// get_option_valid_states` (0x330380). A key that the table does not have, or a null `n`, gives 0. Else `n` gets the
/// count of the permitted values. With `cap` 0 and a null array, the result is 1. With an array and a `cap` of at least
/// the count, the array gets the values and the result is 1. Else 0. A null object gives 0.
///
/// # Safety
///
/// `ds` must be null or an object of a constructor of this library. `n` must be null or writable, and `states` null or
/// with room for `cap` values.
#[unsafe(export_name = "_Z28DCM2_get_option_valid_statesPviPmmPi")]
pub unsafe extern "C" fn get_option_valid_states(
    ds: *mut c_void,
    key: c_int,
    n: *mut usize,
    cap: usize,
    states: *mut c_int,
) -> bool {
    let work = |_: &mut System<CApp>| {
        let Some(valid) = dcm_core::options::Options::valid_states(key) else {
            return false;
        };
        if n.is_null() {
            return false;
        }
        // SAFETY: the caller guarantees a writable `n`.
        unsafe { n.write(valid.len()) };
        if cap == 0 && states.is_null() {
            return true;
        }
        if states.is_null() || cap < valid.len() {
            return false;
        }
        for (index, &state) in valid.iter().enumerate() {
            // SAFETY: the caller guarantees room for `cap` values, and `cap` is at least the count.
            unsafe { states.add(index).write(state) };
        }
        true
    };
    // SAFETY: the caller obeys the contract.
    unsafe { on_system(ds, "DCM2_get_option_valid_states", false, work) }
}

/// `strncpy(target, text, cap)`: the bytes of the text, then null bytes until `cap` bytes.
///
/// # Safety
///
/// `target` must have room for `cap` bytes, and `cap` must be more than the length of the text.
unsafe fn copy_padded(target: *mut c_char, text: &str, cap: usize) {
    for index in 0..cap {
        let byte = text.as_bytes().get(index).copied().unwrap_or(0);
        // SAFETY: the caller guarantees room for `cap` bytes.
        unsafe { target.add(index).write(c_char::from_ne_bytes([byte])) };
    }
}

/// `DCM2_get_option_strings(ds, key, name_cap, name, value_cap, value, &type, &flag)` (0x2b3500):
/// `D3U_options_manager_base::get_option_strings` (0x330230) with `Options::strings`. A null object, a key that the
/// table does not have, or an option with no name gives 0 with no output. Else:
///
/// 1. `type` and `flag` get their values if they are not null.
/// 2. With `name_cap` 1 or less, or a name of `name_cap` bytes or more, the result is 0. Else `strncpy` of the name.
/// 3. With `value_cap` more than 1: a null `value` gives 0. A text of the function to text (+104) goes with `strncpy`
///    if `value_cap` is more than its length, and the result is 1 for a text that is not empty. A `%d` text goes with
///    its null byte and no padding. A text that is too long gives a null byte at the start of `value` and 0.
/// 4. With `value_cap` 0 or 1: a non-null `value` gets a null byte and the result is 1, and a null `value` gives 1 for
///    `value_cap` 0 and 0 for `value_cap` 1.
///
/// # Safety
///
/// `ds` must be null or an object of a constructor of this library. The buffers must have room for their capacities,
/// and `kind` and `flag` must be null or writable.
#[unsafe(export_name = "_Z23DCM2_get_option_stringsPvimPcmS0_PN15D3U_option_base8xmt_typeEPb")]
pub unsafe extern "C" fn get_option_strings(
    ds: *mut c_void,
    key: c_int,
    name_cap: usize,
    name: *mut c_char,
    value_cap: usize,
    value: *mut c_char,
    kind: *mut c_int,
    flag: *mut bool,
) -> bool {
    const NAME: &str = "DCM2_get_option_strings";
    let work = |s: &mut System<CApp>| {
        let Some(strings) = s.globals.options.strings(key) else {
            return false;
        };
        // SAFETY (of each write below): the caller guarantees the buffers and the outputs.
        unsafe {
            if !kind.is_null() {
                kind.write(strings.transmit_type);
            }
            if !flag.is_null() {
                flag.write(strings.flag);
            }
            if name_cap <= 1 || strings.name.len() >= name_cap {
                return false;
            }
            if name.is_null() {
                fatal(
                    NAME,
                    "the name buffer is null, and the original writes it with no check",
                );
            }
            copy_padded(name, strings.name, name_cap);
            if value_cap <= 1 {
                if value.is_null() {
                    return value_cap == 0;
                }
                value.write(0);
                return true;
            }
            if value.is_null() {
                return false;
            }
            let text = strings.value.as_str();
            if value_cap <= text.len() {
                value.write(0);
                return false;
            }
            if dcm_core::options::Options::has_value_function(key) {
                copy_padded(value, text, value_cap);
            } else {
                copy_padded(value, text, text.len() + 1);
            }
            !text.is_empty()
        }
    };
    // SAFETY: the caller obeys the contract.
    unsafe { on_system(ds, NAME, false, work) }
}
