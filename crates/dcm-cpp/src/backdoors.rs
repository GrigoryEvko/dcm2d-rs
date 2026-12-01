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
