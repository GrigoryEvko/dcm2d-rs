//! The steps `backdoor` and `cpp_object` on a library: the exported C++ functions of the original that are not methods
//! of `dimension_system` (task C.1el).
//!
//! The original exports 159 such symbols (refer to the census of the task). Most are backdoors `DCM2_*` that take the
//! `dimension_system *` as a `void *` (the runner already calls `DCM2_set_all_numerical` in this way), a public node
//! (the `g_node *` of `DCM_add_g` is the `DCM2_g_node *` of the library), or the manager (`*(void **)ds`). The others
//! are small classes with no system: a random generator, two mutexes, a timer, two experiment classes, and helpers.
//!
//! [`BACKDOORS`] gives each function of the step `backdoor` with its [`Form`]: the types of its arguments and of its
//! result. [`CLASSES`] gives the sequences of the step `cpp_object`. The runner finds each symbol by its mangled name.
//!
//! Six symbols have no step: `DCM2_experiment::output_results` reads a null timer and stops the process, and
//! `brent::initialise`, `brent::doit`, `brent_stepper::take_step`, `line_search_minimum::doit`, and
//! `line_search_minimum::do_step` call virtual functions that only a C++ subclass gives.

use std::ffi::{CStr, c_char, c_int, c_uint, c_void};

use super::{NodePtr, Play, int, not_done, pointer_value};
use crate::calls::Arg;
use crate::log::Value;

/// The types of the arguments and of the result of a function of [`BACKDOORS`]. `ds` is the system as a `void *`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Form {
    /// `f(ds, int)` with no result. The argument is [`Arg::Int`]
    SystemInt,
    /// `f(ds, int) -> int`. The argument is [`Arg::Int`]
    SystemIntResult,
    /// `f(ds)` with no result
    System,
    /// `f(ds) -> int`
    SystemResult,
    /// `f(ds) -> bool`. The original reads the solve statuses, which the first solve makes: give it after a solve
    SystemBool,
    /// `f(ds, NULL)` with no result
    SystemNull,
    /// `f(ds, unsigned)` with no result. The argument is [`Arg::Int`]
    SystemUnsigned,
    /// `f(ds, unsigned, int)` with no result. The arguments are two [`Arg::Int`]
    SystemUnsignedInt,
    /// `f(ds, int)` and then `f(ds, 0)`: the function sets a variable of the process, and the second call sets it back.
    /// The argument is [`Arg::Int`]
    SystemIntThenOff,
    /// `f(ds, p) -> int` of a p node. The argument is [`Arg::Node`]
    SystemP,
    /// `f(manager) -> pointer`, two times: the log gives `1` if the first result is not null, and `1` if the second
    /// result is the first
    Manager,
    /// `f(node) -> int` of a node of the letter. The argument is [`Arg::Node`]
    Node(char),
    /// `f(node, int)` with no result. The arguments are [`Arg::Node`] and [`Arg::Int`]
    NodeInt(char),
    /// `f(d, g) -> int`: a d node and one of its geometries
    DG,
    /// `f(d, g, int)` with no result
    DGInt,
    /// `f(d, g1, g2) -> int`: a d node and two of its geometries
    DGG,
    /// `f(node, T **, void **) -> int`: first with null arrays for the count, then with arrays of the count
    Parts,
    /// `f(g, void ***) -> int` with a null output
    MyPartition,
    /// `f(g, int **, int *)` with no result: the log gives `1` if the first output is null, and the second output
    PartitionTag,
    /// `f(NULL) -> int`
    NullResult,
    /// `f(type, node, on)` with no result: the `DCM_node_type` of the node kind (0 g, 1 d, 2 r, 3 e). The arguments are
    /// [`Arg::Node`] and [`Arg::Int`]
    Dormant,
    /// `f(int) -> const char *`: the log gives the text, or null. The argument is [`Arg::Int`]
    EnumText,
    /// `f() -> int`
    NoArgResult,
    /// `DCM2_get_transformation_achieved_signature(ds, &first, &count, values)` with 512 values
    Signature,
    /// `DCM2_get_option_keys(ds, &n, cap, keys, b) -> int`: first with no buffer for the count, then with a buffer of
    /// the count. The argument is [`Arg::Int`] for `b`
    OptionKeys,
    /// `DCM2_get_option_valid_states(ds, key, &n, cap, states) -> int`, as [`Form::OptionKeys`]. The argument is
    /// [`Arg::Int`] for the key
    OptionValidStates,
    /// `DCM2_get_option_strings(ds, key, name_cap, name, value_cap, value, &type, &flag) -> int` with buffers of 256
    /// bytes. The argument is [`Arg::Int`] for the key
    OptionStrings,
    /// `DCM2_test_FO_generation(ds, mode) -> int *`: the array starts with its count. The argument is [`Arg::Int`]
    TestFo,
}

/// A row of [`BACKDOORS`]: the mangled name, the name of the log, and the form.
pub type Backdoor = (&'static CStr, &'static str, Form);

/// The functions of the step `backdoor`. Refer to the module documentation.
pub const BACKDOORS: [Backdoor; 104] = [
    (c"_Z18DCM2_allow_num_occPvi", "DCM2_allow_num_occ", Form::SystemInt),
    (c"_Z19DCM2_pre_resolve_onPvi", "DCM2_pre_resolve_on", Form::SystemInt),
    (
        c"_Z32DCM2_preprocess_rigid_dimensionsPvi",
        "DCM2_preprocess_rigid_dimensions",
        Form::SystemInt,
    ),
    (
        c"_Z27DCM2_set_verify_derivativesPvi",
        "DCM2_set_verify_derivatives",
        Form::SystemInt,
    ),
    (
        c"_Z22DCM2_set_all_numericalPvi",
        "DCM2_set_all_numerical",
        Form::SystemInt,
    ),
    (
        c"_Z29DCM2_set_curve_length_scalingPvi",
        "DCM2_set_curve_length_scaling",
        Form::SystemInt,
    ),
    (
        c"_Z21DCM2_set_do_splittingPvi",
        "DCM2_set_do_splitting",
        Form::SystemInt,
    ),
    (
        c"_Z25DCM2_set_compute_singularPvi",
        "DCM2_set_compute_singular",
        Form::SystemInt,
    ),
    (
        c"_Z22DCM2_set_no_tform_propPvi",
        "DCM2_set_no_tform_prop",
        Form::SystemInt,
    ),
    (
        c"_Z25DCM2_partition_solve_sigsPvi",
        "DCM2_partition_solve_sigs",
        Form::SystemInt,
    ),
    (c"_Z18DCM2_set_order_dcmPvi", "DCM2_set_order_dcm", Form::SystemInt),
    (
        c"_Z28DCM2_set_force_min_dist_dragPvi",
        "DCM2_set_force_min_dist_drag",
        Form::SystemInt,
    ),
    (
        c"_Z26DCM2_set_order_by_creationPvi",
        "DCM2_set_order_by_creation",
        Form::SystemInt,
    ),
    (
        c"_Z38DCM2_set_maintain_dependee_constraintsPvi",
        "DCM2_set_maintain_dependee_constraints",
        Form::SystemInt,
    ),
    (
        c"_Z39DCM2_set_movement_of_failing_geometriesPvi",
        "DCM2_set_movement_of_failing_geometries",
        Form::SystemInt,
    ),
    (c"_Z20DCM2_set_splines_450Pvi", "DCM2_set_splines_450", Form::SystemInt),
    (
        c"_Z35DCM2_set_reparameterisation_allowedPvi",
        "DCM2_set_reparameterisation_allowed",
        Form::SystemInt,
    ),
    (
        c"_Z33DCM2_prevent_low_s_index_resolvesPvi",
        "DCM2_prevent_low_s_index_resolves",
        Form::SystemInt,
    ),
    (
        c"_Z49DCM2_set_linear_inequalities_analytical_resolvingPvi",
        "DCM2_set_linear_inequalities_analytical_resolving",
        Form::SystemInt,
    ),
    (
        c"_Z23DCM2_set_journal_replayPvi",
        "DCM2_set_journal_replay",
        Form::SystemInt,
    ),
    (
        c"_Z29DCM2_set_graph_pictures_levelPvi",
        "DCM2_set_graph_pictures_level",
        Form::SystemInt,
    ),
    (
        c"_Z22DCM2_set_lapack_cutoffPvi",
        "DCM2_set_lapack_cutoff",
        Form::SystemInt,
    ),
    (
        c"_Z20DCM2_set_force_abortPv20DCM2_abort_test_type",
        "DCM2_set_force_abort",
        Form::SystemInt,
    ),
    (c"_Z20DCM2_set_use_t_nodesPvi", "DCM2_set_use_t_nodes", Form::SystemInt),
    (c"_Z18DCM2_shuffle_listsPvi", "DCM2_shuffle_lists", Form::SystemInt),
    (
        c"_Z37DCM2_set_force_dnodes_to_be_satisfiedPvi",
        "DCM2_set_force_dnodes_to_be_satisfied",
        Form::SystemInt,
    ),
    (
        c"_Z27DCM2_set_max_partition_sizePvi",
        "DCM2_set_max_partition_size",
        Form::SystemIntResult,
    ),
    (
        c"_Z29DCM2_please_check_constraintsPv",
        "DCM2_please_check_constraints",
        Form::System,
    ),
    (
        c"_Z24DCM2_enable_partitioningPv",
        "DCM2_enable_partitioning",
        Form::System,
    ),
    (
        c"_Z25DCM2_disable_partitioningPv",
        "DCM2_disable_partitioning",
        Form::System,
    ),
    (
        c"_Z36DCM2_toggle_simplex_for_inequalitiesPv",
        "DCM2_toggle_simplex_for_inequalities",
        Form::System,
    ),
    (c"_Z13DCM2_set_intsPv", "DCM2_set_ints", Form::System),
    (c"_Z15DCM2_reset_intsPv", "DCM2_reset_ints", Form::System),
    (c"_Z16DCM2_order_listsPv", "DCM2_order_lists", Form::System),
    (c"_Z22DCM2_reset_journallingPv", "DCM2_reset_journalling", Form::System),
    (c"_Z14DCM2_reset_tagPv", "DCM2_reset_tag", Form::System),
    (
        c"_Z29DCM2_get_graph_pictures_levelPv",
        "DCM2_get_graph_pictures_level",
        Form::SystemResult,
    ),
    (
        c"_Z25DCM2_number_of_partitionsPv",
        "DCM2_number_of_partitions",
        Form::SystemResult,
    ),
    (c"_Z15DCM2_unit_testsPv", "DCM2_unit_tests", Form::SystemResult),
    (c"_Z17DCM2_used_num_occPv", "DCM2_used_num_occ", Form::SystemBool),
    (c"_Z20DCM2_used_lc_solvingPv", "DCM2_used_lc_solving", Form::SystemBool),
    (
        c"_Z15DCM2_set_timingPvP14D3U_timing_mgr",
        "DCM2_set_timing",
        Form::SystemNull,
    ),
    (
        c"_Z37DCM2_set_inspect_geometry_positioningPvP15DCM2_positioner",
        "DCM2_set_inspect_geometry_positioning",
        Form::SystemNull,
    ),
    (
        c"_Z20DCM2_seed_randomiserPvj",
        "DCM2_seed_randomiser",
        Form::SystemUnsigned,
    ),
    (
        c"_Z27DCM2_set_shuffle_partitionsPvji",
        "DCM2_set_shuffle_partitions",
        Form::SystemUnsignedInt,
    ),
    (
        c"_Z26DCM2_send_errors_to_stdoutPvi",
        "DCM2_send_errors_to_stdout",
        Form::SystemIntThenOff,
    ),
    (
        c"_Z26DCM2_send_errors_to_stderrPvi",
        "DCM2_send_errors_to_stderr",
        Form::SystemIntThenOff,
    ),
    (c"_Z18DCM2_freeze_p_nodePvP6p_node", "DCM2_freeze_p_node", Form::SystemP),
    (
        c"_ZN21DCM2_idim_sys_manager25enquire_dcm_pgm_interfaceEv",
        "DCM2_idim_sys_manager::enquire_dcm_pgm_interface",
        Form::Manager,
    ),
    (
        c"_Z16DCM2_enable_itf2P21DCM2_idim_sys_manager",
        "DCM2_enable_itf2",
        Form::Manager,
    ),
    (c"_Z10DCM2_g_intP11DCM2_g_node", "DCM2_g_int", Form::Node('g')),
    (c"_Z10DCM2_d_intP11DCM2_d_node", "DCM2_d_int", Form::Node('d')),
    (c"_Z10DCM2_r_intP11DCM2_r_node", "DCM2_r_int", Form::Node('r')),
    (c"_Z10DCM2_e_intP11DCM2_e_node", "DCM2_e_int", Form::Node('e')),
    (c"_Z11DCM2_hr_intP11DCM2_r_node", "DCM2_hr_int", Form::Node('r')),
    (c"_Z14DCM2_get_depthP11DCM2_g_node", "DCM2_get_depth", Form::Node('g')),
    (c"_Z15DCM2_force_failP11DCM2_g_node", "DCM2_force_fail", Form::Node('g')),
    (
        c"_Z32DCM2_get_jiggled_compute_outcomeP11DCM2_g_node",
        "DCM2_get_jiggled_compute_outcome",
        Form::Node('g'),
    ),
    (
        c"_Z22DCM2_get_equation_typeP11DCM2_e_node",
        "DCM2_get_equation_type",
        Form::Node('e'),
    ),
    (
        c"_Z35DCM2_get_equation_implicit_rigidityP11DCM2_e_node",
        "DCM2_get_equation_implicit_rigidity",
        Form::Node('e'),
    ),
    (c"_Z8DCM2_tagP9DCM2_node", "DCM2_tag", Form::Node('g')),
    (
        c"_Z14DCM2_set_g_intP11DCM2_g_nodei",
        "DCM2_set_g_int",
        Form::NodeInt('g'),
    ),
    (
        c"_Z14DCM2_set_d_intP11DCM2_d_nodei",
        "DCM2_set_d_int",
        Form::NodeInt('d'),
    ),
    (
        c"_Z14DCM2_set_r_intP11DCM2_r_nodei",
        "DCM2_set_r_int",
        Form::NodeInt('r'),
    ),
    (
        c"_Z14DCM2_set_e_intP11DCM2_e_nodei",
        "DCM2_set_e_int",
        Form::NodeInt('e'),
    ),
    (
        c"_Z15DCM2_set_hr_intP11DCM2_r_nodei",
        "DCM2_set_hr_int",
        Form::NodeInt('r'),
    ),
    (
        c"_Z19DCM2_set_force_failP11DCM2_g_nodei",
        "DCM2_set_force_fail",
        Form::NodeInt('g'),
    ),
    (c"_Z10DCM2_h_intP11DCM2_d_nodeP11DCM2_g_node", "DCM2_h_int", Form::DG),
    (
        c"_Z14DCM2_set_h_intP11DCM2_d_nodeP11DCM2_g_nodei",
        "DCM2_set_h_int",
        Form::DGInt,
    ),
    (
        c"_Z13DCM2_help_tagP11DCM2_d_nodeP11DCM2_g_nodeS2_",
        "DCM2_help_tag",
        Form::DGG,
    ),
    (
        c"_Z23DCM2_get_part_g_of_nodeP9DCM2_nodePP11DCM2_g_nodePPv",
        "DCM2_get_part_g_of_node",
        Form::Parts,
    ),
    (
        c"_Z23DCM2_get_part_d_of_nodeP9DCM2_nodePP11DCM2_d_nodePPv",
        "DCM2_get_part_d_of_node",
        Form::Parts,
    ),
    (
        c"_Z23DCM2_get_part_r_of_nodeP9DCM2_nodePP11DCM2_r_nodePPv",
        "DCM2_get_part_r_of_node",
        Form::Parts,
    ),
    (
        c"_Z23DCM2_get_part_e_of_nodeP9DCM2_nodePP11DCM2_e_nodePPv",
        "DCM2_get_part_e_of_node",
        Form::Parts,
    ),
    (
        c"_Z23DCM2_get_part_v_of_nodeP9DCM2_nodePP20DCM2_variable_g_nodePPv",
        "DCM2_get_part_v_of_node",
        Form::Parts,
    ),
    (
        c"_Z17DCM2_my_partitionP11DCM2_g_nodePPPv",
        "DCM2_my_partition",
        Form::MyPartition,
    ),
    (
        c"_Z18DCM2_partition_tagP11DCM2_g_nodePPiS1_",
        "DCM2_partition_tag",
        Form::PartitionTag,
    ),
    (
        c"_Z19DCM2_collection_tagP22DCM2_g_node_collection",
        "DCM2_collection_tag",
        Form::NullResult,
    ),
    (
        c"_Z22DCM2_set_dormant_state13DCM_node_typePvi",
        "DCM2_set_dormant_state",
        Form::Dormant,
    ),
    (
        c"_Z22DCM2_bd_enum_to_string20DCM2_abort_test_type",
        "DCM2_bd_enum_to_string(DCM2_abort_test_type)",
        Form::EnumText,
    ),
    (
        c"_Z22DCM2_bd_enum_to_string19DCM_m_and_e_outcome",
        "DCM2_bd_enum_to_string(DCM_m_and_e_outcome)",
        Form::EnumText,
    ),
    (
        c"_Z22DCM2_bd_enum_to_string13DCM_node_type",
        "DCM2_bd_enum_to_string(DCM_node_type)",
        Form::EnumText,
    ),
    (
        c"_Z22DCM2_bd_enum_to_string13d_node_status",
        "DCM2_bd_enum_to_string(d_node_status)",
        Form::EnumText,
    ),
    (c"_Z14DCM2_availablev", "DCM2_available", Form::NoArgResult),
    (
        c"_Z42DCM2_get_transformation_achieved_signaturePvPiS0_S0_",
        "DCM2_get_transformation_achieved_signature",
        Form::Signature,
    ),
    (
        c"_Z20DCM2_get_option_keysPvPmmPib",
        "DCM2_get_option_keys",
        Form::OptionKeys,
    ),
    (
        c"_Z28DCM2_get_option_valid_statesPviPmmPi",
        "DCM2_get_option_valid_states",
        Form::OptionValidStates,
    ),
    (
        c"_Z23DCM2_get_option_stringsPvimPcmS0_PN15D3U_option_base8xmt_typeEPb",
        "DCM2_get_option_strings",
        Form::OptionStrings,
    ),
    (
        c"_Z23DCM2_test_FO_generationPv16DCM_solving_mode",
        "DCM2_test_FO_generation",
        Form::TestFo,
    ),
    // The rows after this line are the methods and the helpers of the step `cpp_object` (refer to [`CLASSES`]). The
    // step `backdoor` does not take them: their form is `NoArgResult`, and the step `cpp_object` gives their arguments.
    (
        c"_Z24DCM2_get_internal_stringv",
        "DCM2_get_internal_string",
        Form::NoArgResult,
    ),
    (
        c"_Z26DCM2_erase_internal_stringP10D3U_string",
        "DCM2_erase_internal_string",
        Form::NoArgResult,
    ),
    (
        c"_Z26DCM2_solve_statuses_outputPvR10D3U_string",
        "DCM2_solve_statuses_output",
        Form::NoArgResult,
    ),
    (
        c"_Z32DCM2_solve_statuses_entry_stringPviR10D3U_string",
        "DCM2_solve_statuses_entry_string",
        Form::NoArgResult,
    ),
    (
        c"_Z24DCM2_diff_solve_statusesPvRK10D3U_stringS2_PiS3_RS0_S4_",
        "DCM2_diff_solve_statuses",
        Form::NoArgResult,
    ),
    (
        c"_Z25DCM2_set_analyse_rigidityPK11DCM2_g_nodePK26DCM2_rigidity_analyser_app",
        "DCM2_set_analyse_rigidity",
        Form::NoArgResult,
    ),
    (
        c"_ZNK26DCM2_rigidity_analyser_dcm14add_collectionEPv",
        "DCM2_rigidity_analyser_dcm::add_collection",
        Form::NoArgResult,
    ),
    (
        c"_ZNK26DCM2_rigidity_analyser_dcm17add_to_collectionEP11DCM2_g_nodeP22DCM2_g_node_collection",
        "DCM2_rigidity_analyser_dcm::add_to_collection",
        Form::NoArgResult,
    ),
    (
        c"_ZNK26DCM2_rigidity_analyser_dcm17enquire_transformEP22DCM2_g_node_collectionPA3_dPd",
        "DCM2_rigidity_analyser_dcm::enquire_transform",
        Form::NoArgResult,
    ),
    (
        c"_ZNK26DCM2_rigidity_analyser_dcm22remove_from_collectionEP11DCM2_g_nodeP22DCM2_g_node_collection",
        "DCM2_rigidity_analyser_dcm::remove_from_collection",
        Form::NoArgResult,
    ),
    (
        c"_ZNK26DCM2_rigidity_analyser_dcm16erase_collectionEP22DCM2_g_node_collection",
        "DCM2_rigidity_analyser_dcm::erase_collection",
        Form::NoArgResult,
    ),
    (
        c"_ZN26DCM2_rigidity_analyser_dcmC1EP31DCM2_rigidity_analyser_internal",
        "DCM2_rigidity_analyser_dcm::DCM2_rigidity_analyser_dcm (C1)",
        Form::NoArgResult,
    ),
    (
        c"_ZN26DCM2_rigidity_analyser_dcmC2EP31DCM2_rigidity_analyser_internal",
        "DCM2_rigidity_analyser_dcm::DCM2_rigidity_analyser_dcm (C2)",
        Form::NoArgResult,
    ),
    (
        c"_ZN26DCM2_rigidity_analyser_dcmD1Ev",
        "DCM2_rigidity_analyser_dcm::~DCM2_rigidity_analyser_dcm (D1)",
        Form::NoArgResult,
    ),
    (
        c"_ZN26DCM2_rigidity_analyser_dcmD2Ev",
        "DCM2_rigidity_analyser_dcm::~DCM2_rigidity_analyser_dcm (D2)",
        Form::NoArgResult,
    ),
];

/// The number of rows of [`BACKDOORS`] that the step `backdoor` takes: the rows before the rows of the step
/// `cpp_object`.
pub const BACKDOOR_STEP_ROWS: usize = 89;

/// Return the row of [`BACKDOORS`] of a mangled name that the step `backdoor` takes, or `None`. O(n) in the rows.
#[must_use]
pub fn find(symbol: &str) -> Option<&'static Backdoor> {
    BACKDOORS[..BACKDOOR_STEP_ROWS]
        .iter()
        .find(|(name, ..)| name.to_bytes() == symbol.as_bytes())
}

/// The classes of the step `cpp_object`, and the mangled names of their methods in the sequence of the step.
pub const CLASSES: [(&str, &[&CStr]); 12] = [
    (
        "random_generator",
        &[
            c"_ZN6DCubed4dcm26common2v116random_generatorC1Ej",
            c"_ZN6DCubed4dcm26common2v116random_generatorC2Ej",
            c"_ZN6DCubed4dcm26common2v116random_generator8set_seedEj",
            c"_ZN6DCubed4dcm26common2v116random_generator12random_int64Ev",
            c"_ZN6DCubed4dcm26common2v116random_generator12random_int32Ev",
            c"_ZN6DCubed4dcm26common2v116random_generator13random_doubleEv",
        ],
    ),
    (
        "mutex",
        &[
            c"_ZN6DCubed4dcm26common2v15mutexC1Ev",
            c"_ZN6DCubed4dcm26common2v15mutexC2Ev",
            c"_ZN6DCubed4dcm26common2v15mutex4lockEv",
            c"_ZN6DCubed4dcm26common2v15mutex6unlockEv",
            c"_ZN6DCubed4dcm26common2v15mutexD1Ev",
            c"_ZN6DCubed4dcm26common2v15mutexD2Ev",
        ],
    ),
    (
        "recursive_mutex",
        &[
            c"_ZN6DCubed4dcm26common2v115recursive_mutexC1Ev",
            c"_ZN6DCubed4dcm26common2v115recursive_mutexC2Ev",
            c"_ZN6DCubed4dcm26common2v115recursive_mutex4lockEv",
            c"_ZN6DCubed4dcm26common2v115recursive_mutex6unlockEv",
            c"_ZN6DCubed4dcm26common2v115recursive_mutexD1Ev",
            c"_ZN6DCubed4dcm26common2v115recursive_mutexD2Ev",
        ],
    ),
    (
        "size_t_ptr",
        &[
            c"_ZN6DCubed4dcm27utility2v114new_size_t_ptrEm",
            c"_ZN6DCubed4dcm27utility2v117delete_size_t_ptrEPm",
            c"_ZN6DCubed4dcm27utility2v121new_atomic_size_t_ptrEm",
            c"_ZN6DCubed4dcm27utility2v124delete_atomic_size_t_ptrEPSt6atomicImE",
        ],
    ),
    (
        "env_variable",
        &[
            c"_ZN6DCubed4dcm26common2v112env_variableEPKci",
            c"_ZN6DCubed4dcm26common2v112env_variableEPKcS4_",
        ],
    ),
    (
        "timer",
        &[
            c"_ZN10DCM2_timerC1Ev",
            c"_ZN10DCM2_timerC2Ev",
            c"_ZN10DCM2_timer14new_experimentEPKcPd",
            c"_ZN10DCM2_timer6outputEd",
            c"_ZN10DCM2_timerD1Ev",
            c"_ZN10DCM2_timerD2Ev",
        ],
    ),
    (
        "experiment",
        &[
            c"_ZN15DCM2_experimentC1EPKc",
            c"_ZN15DCM2_experimentC2EPKc",
            c"_ZN15DCM2_experiment15inactive_objectEv",
            c"_ZN15DCM2_experimentD1Ev",
            c"_ZN15DCM2_experimentD2Ev",
            c"_ZN15DCM2_experimentD0Ev",
        ],
    ),
    (
        "experiment_base",
        &[
            c"_ZN20DCM2_experiment_baseC1Ev",
            c"_ZN20DCM2_experiment_baseC2Ev",
            c"_ZN20DCM2_experiment_base4stopEv",
            c"_ZN20DCM2_experiment_base13cleanup_timerEv",
            c"_ZN20DCM2_experiment_baseC1EPKc",
            c"_ZN20DCM2_experiment_baseC2EPKc",
            c"_ZN20DCM2_experiment_baseD1Ev",
            c"_ZN20DCM2_experiment_baseD2Ev",
            c"_ZN20DCM2_experiment_baseD0Ev",
        ],
    ),
    (
        "positioner",
        &[
            c"_ZN15DCM2_positioner11set_managerEPv",
            c"_ZN15DCM2_positioner20output_all_positionsEPKcj",
        ],
    ),
    (
        "line_search_minimum",
        &[c"_ZNK6DCubed4dcm27utility2v119line_search_minimum17quadratic_minimumEPd"],
    ),
    (
        "brent_stepper",
        &[c"_ZN6DCubed4dcm27utility2v113brent_stepper13current_boundEPdS4_"],
    ),
    ("solve_statuses", &[]),
];

/// The extra class of the step `cpp_object` that needs a g node: the rigidity analyser of
/// `DCM2_set_analyse_rigidity`.
pub const RIGIDITY: &str = "rigidity";

/// A function pointer of the original with no type.
type Raw = unsafe extern "C" fn();

/// Return the qualified name of a method of [`CLASSES`] for the log: the names of its nested name (`_ZN ... E` or
/// `_ZNK ... E`), and `C1`, `C2`, `D0`, `D1`, or `D2` for a constructor or a destructor. For example
/// `_ZN10DCM2_timerC1Ev` gives `DCM2_timer::C1`. O(n) in the characters.
#[must_use]
pub fn method_name(symbol: &CStr) -> String {
    let text = symbol.to_string_lossy();
    let mut rest = text
        .trim_start_matches("_Z")
        .trim_start_matches('N')
        .trim_start_matches('K');
    let mut parts: Vec<&str> = Vec::new();
    loop {
        let digits = rest.chars().take_while(char::is_ascii_digit).count();
        if digits == 0 {
            if let Some(special) = ["C1", "C2", "D0", "D1", "D2"].iter().find(|s| rest.starts_with(**s)) {
                parts.push(special);
            }
            break;
        }
        let Ok(length) = rest[..digits].parse::<usize>() else {
            break;
        };
        let Some(name) = rest.get(digits..digits + length) else {
            break;
        };
        parts.push(name);
        rest = &rest[digits + length..];
    }
    parts.join("::")
}

/// A D3U_string of the original: 24 bytes (`DCM2_get_internal_string` makes one with `operator new(0x18)`).
#[repr(C)]
#[derive(Debug)]
struct D3uString {
    /// The characters, or null
    data: *const c_char,
    /// The number of characters
    len: usize,
    /// The capacity
    cap: usize,
}

/// Return the text of a `D3U_string`, with no more than 4000 characters.
///
/// # Safety
///
/// `text` must be null or a live `D3U_string` of the original.
unsafe fn d3u_text(text: *const D3uString) -> Value {
    // SAFETY: the caller guarantees null or a live string.
    let Some(text) = (unsafe { text.as_ref() }) else {
        return Value::Null;
    };
    if text.data.is_null() {
        return Value::Text(String::new());
    }
    // SAFETY: the string has `len` characters at `data`.
    let bytes = unsafe { std::slice::from_raw_parts(text.data.cast::<u8>(), text.len.min(4000)) };
    Value::Text(String::from_utf8_lossy(bytes).into_owned())
}

/// The class function of a no-op slot of the vtable of the positioner: the library calls slot 0 at the start and slot
/// 12 at the end of `output_all_positions`.
unsafe extern "C" fn positioner_slot(_: *mut c_void) {}

/// The vtable of the positioner of the step `cpp_object`: 13 no-op slots.
static POSITIONER_SLOTS: [unsafe extern "C" fn(*mut c_void); 13] = [positioner_slot; 13];

/// A virtual function of the application object of the rigidity analyser: it does nothing and gives 0. The destructor
/// of a `DCM2_g_node_collection` (0x271810) calls slot 2 of the object with the collection and its tag.
unsafe extern "C" fn rigidity_slot(_: *mut c_void, _: *mut c_void, _: *mut c_void) -> usize {
    0
}

/// The vtable of the application object of the rigidity analyser: 16 slots of [`rigidity_slot`].
static RIGIDITY_SLOTS: [unsafe extern "C" fn(*mut c_void, *mut c_void, *mut c_void) -> usize; 16] = [rigidity_slot; 16];

/// The application object of the rigidity analyser (`DCM2_rigidity_analyser_app`): a C++ object with a vtable. The
/// library keeps its pointer until the delete of the system, thus it is a static.
#[repr(C)]
struct RigidityApp(*const [unsafe extern "C" fn(*mut c_void, *mut c_void, *mut c_void) -> usize; 16]);

// SAFETY: the object holds a pointer to a static table of functions, which no code changes.
unsafe impl Sync for RigidityApp {}

/// The one application object of the rigidity analyser of the process.
static RIGIDITY_APP: RigidityApp = RigidityApp(&RIGIDITY_SLOTS);

/// The callback of `DCM2_timer::new_experiment`, which the timer calls through its first word: it writes 0.
unsafe extern "C" fn timer_callback(value: *mut f64) {
    // SAFETY: the timer gives a writable double, or null.
    if let Some(value) = unsafe { value.as_mut() } {
        *value = 0.0;
    }
}

unsafe extern "C" {
    /// The C function `malloc`, for an object whose deleting destructor frees it with `operator delete`.
    fn malloc(size: usize) -> *mut c_void;
}

impl Play<'_> {
    /// Return the address of a mangled name in the library of the runner, or record why the runner does not do the step.
    fn symbol(&self, op: &str, symbol: &CStr) -> Option<Raw> {
        let address = symbol.to_str().ok().and_then(|name| self.calls.get(name));
        if address.is_none() {
            not_done(
                op,
                format!("the library of the runner does not export {}", symbol.to_string_lossy()),
            );
        }
        address
    }

    /// Return the node pointer of a node argument, or record why the runner does not do the step.
    fn backdoor_node(&self, op: &str, arg: Option<&Arg>) -> Option<(*mut c_void, NodePtr)> {
        let Some(Arg::Node(id)) = arg else {
            not_done(op, format!("the argument {arg:?} is not a node"));
            return None;
        };
        match self.nodes.get(id).copied() {
            Some(node) if !node.raw().is_null() => Some((node.raw(), node)),
            _ => {
                not_done(op, format!("the node {id} is not in the system"));
                None
            }
        }
    }

    /// The step `backdoor`: one function of [`BACKDOORS`] with the arguments of the step.
    #[expect(clippy::too_many_lines, reason = "one arm for each form of the table")]
    pub(super) fn backdoor(&mut self, function: &str, args: &[Arg]) {
        const OP: &str = "backdoor";
        let Some(&(symbol, name, form)) = find(function) else {
            not_done(OP, format!("{function} is not in the table of the step backdoor"));
            return;
        };
        if self.stop_before_stub(OP, function) {
            return;
        }
        let Some(raw) = self.symbol(OP, symbol) else {
            return;
        };
        let ds: *mut c_void = self.ds.cast();
        let number = |index: usize| match args.get(index) {
            Some(Arg::Int(value)) => *value,
            _ => 0,
        };
        // SAFETY (of each transmute and call below): the row gives the C signature of the function (the decompiled
        // original and the research of task C.1el), `ds` is the active system, and each node is an active node of it.
        unsafe {
            match form {
                Form::SystemInt => {
                    let f = std::mem::transmute::<Raw, unsafe extern "C" fn(*mut c_void, c_int)>(raw);
                    self.void_call(name, vec![int(number(0))], || f(ds, number(0)));
                }
                Form::SystemIntResult => {
                    let f = std::mem::transmute::<Raw, unsafe extern "C" fn(*mut c_void, c_int) -> c_int>(raw);
                    self.int_call(name, vec![int(number(0))], || f(ds, number(0)));
                }
                Form::System => {
                    let f = std::mem::transmute::<Raw, unsafe extern "C" fn(*mut c_void)>(raw);
                    self.void_call(name, Vec::new(), || f(ds));
                }
                Form::SystemResult => {
                    let f = std::mem::transmute::<Raw, unsafe extern "C" fn(*mut c_void) -> c_int>(raw);
                    self.int_call(name, Vec::new(), || f(ds));
                }
                Form::SystemBool => {
                    let f = std::mem::transmute::<Raw, unsafe extern "C" fn(*mut c_void) -> u8>(raw);
                    self.int_call(name, Vec::new(), || c_int::from(f(ds)));
                }
                Form::SystemNull => {
                    let f = std::mem::transmute::<Raw, unsafe extern "C" fn(*mut c_void, *mut c_void)>(raw);
                    self.void_call(name, vec![Value::Null], || f(ds, std::ptr::null_mut()));
                }
                Form::SystemUnsigned => {
                    let f = std::mem::transmute::<Raw, unsafe extern "C" fn(*mut c_void, c_uint)>(raw);
                    let seed = number(0).unsigned_abs();
                    self.void_call(name, vec![int(number(0))], || f(ds, seed));
                }
                Form::SystemUnsignedInt => {
                    let f = std::mem::transmute::<Raw, unsafe extern "C" fn(*mut c_void, c_uint, c_int)>(raw);
                    let seed = number(0).unsigned_abs();
                    self.void_call(name, vec![int(number(0)), int(number(1))], || f(ds, seed, number(1)));
                }
                Form::SystemIntThenOff => {
                    let f = std::mem::transmute::<Raw, unsafe extern "C" fn(*mut c_void, c_int)>(raw);
                    self.void_call(name, vec![int(number(0))], || f(ds, number(0)));
                    self.void_call(name, vec![int(0)], || f(ds, 0));
                }
                Form::SystemP => {
                    let Some((p, _)) = self.backdoor_node(OP, args.first()) else {
                        return;
                    };
                    let f = std::mem::transmute::<Raw, unsafe extern "C" fn(*mut c_void, *mut c_void) -> c_int>(raw);
                    self.int_call(name, vec![pointer_value(p)], || f(ds, p));
                }
                Form::Manager => {
                    let manager = *self.ds.cast::<*mut c_void>();
                    let f = std::mem::transmute::<Raw, unsafe extern "C" fn(*mut c_void) -> *mut c_void>(raw);
                    let first = self.call(name, Vec::new(), || f(manager));
                    self.finish_return(Some(int(c_int::from(!first.is_null()))), Vec::new());
                    let second = self.call(name, Vec::new(), || f(manager));
                    self.finish_return(Some(int(c_int::from(second == first))), Vec::new());
                }
                Form::Node(_) => {
                    let Some((node, _)) = self.backdoor_node(OP, args.first()) else {
                        return;
                    };
                    let f = std::mem::transmute::<Raw, unsafe extern "C" fn(*mut c_void) -> c_int>(raw);
                    self.int_call(name, vec![pointer_value(node)], || f(node));
                }
                Form::NodeInt(_) => {
                    let Some((node, _)) = self.backdoor_node(OP, args.first()) else {
                        return;
                    };
                    let f = std::mem::transmute::<Raw, unsafe extern "C" fn(*mut c_void, c_int)>(raw);
                    self.void_call(name, vec![pointer_value(node), int(number(1))], || f(node, number(1)));
                }
                Form::DG | Form::DGInt | Form::DGG => {
                    let Some((d, _)) = self.backdoor_node(OP, args.first()) else {
                        return;
                    };
                    let Some((g, _)) = self.backdoor_node(OP, args.get(1)) else {
                        return;
                    };
                    match form {
                        Form::DG => {
                            let f = std::mem::transmute::<Raw, unsafe extern "C" fn(*mut c_void, *mut c_void) -> c_int>(
                                raw,
                            );
                            self.int_call(name, vec![pointer_value(d), pointer_value(g)], || f(d, g));
                        }
                        Form::DGInt => {
                            let f =
                                std::mem::transmute::<Raw, unsafe extern "C" fn(*mut c_void, *mut c_void, c_int)>(raw);
                            let args = vec![pointer_value(d), pointer_value(g), int(number(2))];
                            self.void_call(name, args, || f(d, g, number(2)));
                        }
                        _ => {
                            let Some((g2, _)) = self.backdoor_node(OP, args.get(2)) else {
                                return;
                            };
                            let f = std::mem::transmute::<
                                Raw,
                                unsafe extern "C" fn(*mut c_void, *mut c_void, *mut c_void) -> c_int,
                            >(raw);
                            let args = vec![pointer_value(d), pointer_value(g), pointer_value(g2)];
                            self.int_call(name, args, || f(d, g, g2));
                        }
                    }
                }
                Form::Parts => {
                    let Some((node, _)) = self.backdoor_node(OP, args.first()) else {
                        return;
                    };
                    let f = std::mem::transmute::<
                        Raw,
                        unsafe extern "C" fn(*mut c_void, *mut *mut c_void, *mut *mut c_void) -> c_int,
                    >(raw);
                    let count = self.call(name, vec![pointer_value(node), Value::Null], || {
                        f(node, std::ptr::null_mut(), std::ptr::null_mut())
                    });
                    self.finish_return(Some(int(count)), Vec::new());
                    let Ok(size) = usize::try_from(count) else {
                        return;
                    };
                    if size == 0 || size > 256 {
                        return;
                    }
                    let mut nodes = vec![std::ptr::null_mut::<c_void>(); size];
                    let mut apps = vec![std::ptr::null_mut::<c_void>(); size];
                    let again = self.call(name, vec![pointer_value(node), int(count)], || {
                        f(node, nodes.as_mut_ptr(), apps.as_mut_ptr())
                    });
                    let out = nodes
                        .iter()
                        .chain(&apps)
                        .map(|pointer| pointer_value(pointer.cast_const()))
                        .collect();
                    self.finish_return(Some(int(again)), out);
                }
                Form::MyPartition => {
                    let Some((g, _)) = self.backdoor_node(OP, args.first()) else {
                        return;
                    };
                    let f = std::mem::transmute::<Raw, unsafe extern "C" fn(*mut c_void, *mut c_void) -> c_int>(raw);
                    self.int_call(name, vec![pointer_value(g), Value::Null], || f(g, std::ptr::null_mut()));
                }
                Form::PartitionTag => {
                    let Some((g, _)) = self.backdoor_node(OP, args.first()) else {
                        return;
                    };
                    let f =
                        std::mem::transmute::<Raw, unsafe extern "C" fn(*mut c_void, *mut *mut c_int, *mut c_int)>(raw);
                    let mut array = std::ptr::without_provenance_mut::<c_int>(1);
                    let mut count: c_int = -7;
                    self.call(name, vec![pointer_value(g)], || f(g, &raw mut array, &raw mut count));
                    self.finish_return(None, vec![int(c_int::from(array.is_null())), int(count)]);
                }
                Form::NullResult => {
                    let f = std::mem::transmute::<Raw, unsafe extern "C" fn(*mut c_void) -> c_int>(raw);
                    self.int_call(name, vec![Value::Null], || f(std::ptr::null_mut()));
                }
                Form::Dormant => {
                    let Some((node, kind)) = self.backdoor_node(OP, args.first()) else {
                        return;
                    };
                    let node_type = match kind {
                        NodePtr::D(_) => 1,
                        NodePtr::R(_) => 2,
                        NodePtr::E(_) => 3,
                        _ => 0,
                    };
                    let f = std::mem::transmute::<Raw, unsafe extern "C" fn(c_int, *mut c_void, c_int)>(raw);
                    let args = vec![int(node_type), pointer_value(node), int(number(1))];
                    self.void_call(name, args, || f(node_type, node, number(1)));
                }
                Form::EnumText => {
                    let f = std::mem::transmute::<Raw, unsafe extern "C" fn(c_int) -> *const c_char>(raw);
                    let text = self.call(name, vec![int(number(0))], || f(number(0)));
                    let value = if text.is_null() {
                        Value::Null
                    } else {
                        Value::Text(CStr::from_ptr(text).to_string_lossy().into_owned())
                    };
                    self.finish_return(Some(value), Vec::new());
                }
                Form::NoArgResult => {
                    let f = std::mem::transmute::<Raw, unsafe extern "C" fn() -> c_int>(raw);
                    self.int_call(name, Vec::new(), || f());
                }
                Form::Signature => {
                    let f = std::mem::transmute::<
                        Raw,
                        unsafe extern "C" fn(*mut c_void, *mut c_int, *mut c_int, *mut c_int),
                    >(raw);
                    let (mut first, mut count) = (-7, -7);
                    let mut values = vec![-7; 512];
                    self.call(name, Vec::new(), || {
                        f(ds, &raw mut first, &raw mut count, values.as_mut_ptr())
                    });
                    let shown = usize::try_from(count).unwrap_or(0).min(512);
                    let mut out = vec![int(first), int(count)];
                    out.extend(values[..shown].iter().map(|value| int(*value)));
                    self.finish_return(None, out);
                }
                Form::OptionKeys | Form::OptionValidStates => {
                    self.two_call_list(name, form, raw, number(0));
                }
                Form::OptionStrings => {
                    let f = std::mem::transmute::<
                        Raw,
                        unsafe extern "C" fn(
                            *mut c_void,
                            c_int,
                            usize,
                            *mut c_char,
                            usize,
                            *mut c_char,
                            *mut c_int,
                            *mut u8,
                        ) -> c_int,
                    >(raw);
                    let mut key_text = [0 as c_char; 256];
                    let mut value_text = [0 as c_char; 256];
                    let (mut kind, mut flag) = (-7, 7_u8);
                    let result = self.call(name, vec![int(number(0))], || {
                        f(
                            ds,
                            number(0),
                            256,
                            key_text.as_mut_ptr(),
                            256,
                            value_text.as_mut_ptr(),
                            &raw mut kind,
                            &raw mut flag,
                        )
                    });
                    let text = |buffer: &[c_char; 256]| {
                        Value::Text(CStr::from_ptr(buffer.as_ptr()).to_string_lossy().into_owned())
                    };
                    let out = vec![text(&key_text), text(&value_text), int(kind), int(c_int::from(flag))];
                    self.finish_return(Some(int(result & 0xff)), out);
                }
                Form::TestFo => {
                    let f = std::mem::transmute::<Raw, unsafe extern "C" fn(*mut c_void, c_int) -> *const c_int>(raw);
                    let array = self.call(name, vec![int(number(0))], || f(ds, number(0)));
                    // The library makes the array with `new[]`. The runner does not free it: a small leak of one
                    // process.
                    let out = match array.as_ref() {
                        None => vec![Value::Null],
                        Some(&count) => {
                            let shown = usize::try_from(count).unwrap_or(0).min(64);
                            std::slice::from_raw_parts(array, shown + 1)
                                .iter()
                                .map(|v| int(*v))
                                .collect()
                        }
                    };
                    self.finish_return(None, out);
                }
            }
        }
    }

    /// `DCM2_get_option_keys` or `DCM2_get_option_valid_states` with the two calls of [`Form::OptionKeys`].
    ///
    /// # Safety
    ///
    /// `raw` must be the function of `form`, and the system must be active.
    unsafe fn two_call_list(&self, name: &str, form: Form, raw: Raw, number: c_int) {
        let ds: *mut c_void = self.ds.cast();
        let call = |n: &mut usize, cap: usize, buffer: *mut c_int| -> c_int {
            // SAFETY: the caller guarantees the function and the system. The buffer has `cap` entries, or is null with
            // the capacity 0.
            unsafe {
                if form == Form::OptionKeys {
                    let f = std::mem::transmute::<
                        Raw,
                        unsafe extern "C" fn(*mut c_void, *mut usize, usize, *mut c_int, u8) -> c_int,
                    >(raw);
                    f(ds, n, cap, buffer, u8::from(number != 0))
                } else {
                    let f = std::mem::transmute::<
                        Raw,
                        unsafe extern "C" fn(*mut c_void, c_int, *mut usize, usize, *mut c_int) -> c_int,
                    >(raw);
                    f(ds, number, n, cap, buffer)
                }
            }
        };
        let mut count = 0_usize;
        let result = self.call(name, vec![int(number), int(0)], || {
            call(&mut count, 0, std::ptr::null_mut())
        });
        self.finish_return(
            Some(int(result & 0xff)),
            vec![Value::Int(i64::try_from(count).unwrap_or(-1))],
        );
        if count == 0 || count > 4096 {
            return;
        }
        let mut values = vec![-7; count];
        let mut again = 0_usize;
        let cap = c_int::try_from(count).unwrap_or(0);
        let result = self.call(name, vec![int(number), int(cap)], || {
            call(&mut again, count, values.as_mut_ptr())
        });
        let mut out = vec![Value::Int(i64::try_from(again).unwrap_or(-1))];
        out.extend(values.iter().map(|value| int(*value)));
        self.finish_return(Some(int(result & 0xff)), out);
    }

    /// The step `cpp_object`: the sequence of one class of [`CLASSES`], or of the rigidity analyser on the g node
    /// `node`.
    pub(super) fn cpp_object(&mut self, class: &str, node: Option<u32>) {
        const OP: &str = "cpp_object";
        if class == RIGIDITY {
            self.rigidity(node);
            return;
        }
        let Some((_, symbols)) = CLASSES.iter().find(|(name, _)| *name == class) else {
            not_done(OP, format!("{class} is not a class of the step cpp_object"));
            return;
        };
        if class == "solve_statuses" {
            self.solve_statuses();
            return;
        }
        let mut functions = Vec::with_capacity(symbols.len());
        for symbol in *symbols {
            let Some(raw) = self.symbol(OP, symbol) else {
                return;
            };
            functions.push(raw);
        }
        let name = |index: usize| method_name(symbols[index]);
        // SAFETY (of each transmute and call below): each function has the C signature of its method with `this`
        // first (the decompiled original and the research of task C.1el), and each object is a buffer of the runner
        // with the size and the alignment of the class, which lives until the destructor.
        unsafe {
            type This = unsafe extern "C" fn(*mut c_void);
            let this_only = |raw: Raw| std::mem::transmute::<Raw, This>(raw);
            match class {
                "random_generator" => {
                    let construct = std::mem::transmute::<Raw, unsafe extern "C" fn(*mut c_void, c_uint)>(functions[0]);
                    let construct2 =
                        std::mem::transmute::<Raw, unsafe extern "C" fn(*mut c_void, c_uint)>(functions[1]);
                    let seed = std::mem::transmute::<Raw, unsafe extern "C" fn(*mut c_void, c_uint)>(functions[2]);
                    let int64 = std::mem::transmute::<Raw, unsafe extern "C" fn(*mut c_void) -> i64>(functions[3]);
                    let int32 = std::mem::transmute::<Raw, unsafe extern "C" fn(*mut c_void) -> i32>(functions[4]);
                    let double = std::mem::transmute::<Raw, unsafe extern "C" fn(*mut c_void) -> f64>(functions[5]);
                    let mut object = [0_u64; 4];
                    let this: *mut c_void = object.as_mut_ptr().cast();
                    self.void_call(&name(0), vec![int(7)], || construct(this, 7));
                    self.void_call(&name(1), vec![int(11)], || construct2(this, 11));
                    self.void_call(&name(2), vec![int(5)], || seed(this, 5));
                    let value = self.call(&name(3), Vec::new(), || int64(this));
                    self.finish_return(Some(Value::Int(value)), Vec::new());
                    self.int_call(&name(4), Vec::new(), || int32(this));
                    let value = self.call(&name(5), Vec::new(), || double(this));
                    self.finish_return(Some(Value::F64(value.into())), Vec::new());
                }
                "mutex" | "recursive_mutex" => {
                    // The sequence C1, lock, unlock, D1, then C2 and D2 on the same buffer.
                    let mut object = [0_u64; 8];
                    let this: *mut c_void = object.as_mut_ptr().cast();
                    for index in [0, 2, 3, 4, 1, 5] {
                        let f = this_only(functions[index]);
                        self.void_call(&name(index), Vec::new(), || f(this));
                    }
                }
                "size_t_ptr" => {
                    // `new_size_t_ptr` and `delete_size_t_ptr`, then the atomic pair. Each delete also gets null.
                    for index in [0, 2] {
                        let made =
                            std::mem::transmute::<Raw, unsafe extern "C" fn(usize) -> *mut usize>(functions[index]);
                        let gone = std::mem::transmute::<Raw, unsafe extern "C" fn(*mut usize)>(functions[index + 1]);
                        let pointer = self.call(&name(index), vec![int(42)], || made(42));
                        let value = pointer
                            .as_ref()
                            .map_or(Value::Null, |v| Value::Int(i64::try_from(*v).unwrap_or(-1)));
                        self.finish_return(Some(value), Vec::new());
                        self.void_call(&name(index + 1), Vec::new(), || gone(pointer));
                        self.void_call(&name(index + 1), vec![Value::Null], || gone(std::ptr::null_mut()));
                    }
                }
                "env_variable" => {
                    let number =
                        std::mem::transmute::<Raw, unsafe extern "C" fn(*const c_char, c_int) -> c_int>(functions[0]);
                    let text = std::mem::transmute::<
                        Raw,
                        unsafe extern "C" fn(*const c_char, *const c_char) -> *const c_char,
                    >(functions[1]);
                    let unset = c"DCM_ORACLE_API_PROFILE_NO_SUCH_VARIABLE";
                    let fallback = c"none";
                    let label = Value::Text(unset.to_string_lossy().into_owned());
                    self.int_call(&name(0), vec![label.clone(), int(3)], || number(unset.as_ptr(), 3));
                    let value = self.call(&name(1), vec![label], || text(unset.as_ptr(), fallback.as_ptr()));
                    let value = value.as_ref().map_or(Value::Null, |_| {
                        Value::Text(CStr::from_ptr(value).to_string_lossy().into_owned())
                    });
                    self.finish_return(Some(value), Vec::new());
                }
                "timer" => {
                    let mut object = [0_u64; 3];
                    let this: *mut c_void = object.as_mut_ptr().cast();
                    let experiment = std::mem::transmute::<
                        Raw,
                        unsafe extern "C" fn(*mut c_void, *const c_char, *mut f64) -> c_int,
                    >(functions[2]);
                    let output = std::mem::transmute::<Raw, unsafe extern "C" fn(*mut c_void, f64)>(functions[3]);
                    let construct2 = this_only(functions[1]);
                    let destruct2 = this_only(functions[5]);
                    self.void_call(&name(1), Vec::new(), || construct2(this));
                    self.void_call(&name(5), Vec::new(), || destruct2(this));
                    let construct = this_only(functions[0]);
                    self.void_call(&name(0), Vec::new(), || construct(this));
                    // The first word of the timer is the function that `new_experiment` calls.
                    let callback: unsafe extern "C" fn(*mut f64) = timer_callback;
                    this.cast::<unsafe extern "C" fn(*mut f64)>().write(callback);
                    let mut value = 1.0_f64;
                    let label = c"api";
                    self.int_call(&name(2), vec![Value::Text("api".to_owned())], || {
                        experiment(this, label.as_ptr(), &raw mut value)
                    });
                    self.void_call(&name(3), vec![Value::F64(0.0.into())], || output(this, 0.0));
                    let destruct = this_only(functions[4]);
                    self.void_call(&name(4), Vec::new(), || destruct(this));
                }
                "experiment" | "experiment_base" => self.experiments(class, &functions, &name),
                "positioner" => {
                    let manager = *self.ds.cast::<*mut c_void>();
                    let mut object: [*const c_void; 2] = [POSITIONER_SLOTS.as_ptr().cast(), std::ptr::null()];
                    let this: *mut c_void = object.as_mut_ptr().cast();
                    let set = std::mem::transmute::<Raw, unsafe extern "C" fn(*mut c_void, *mut c_void)>(functions[0]);
                    let output = std::mem::transmute::<Raw, unsafe extern "C" fn(*mut c_void, *const c_char, c_uint)>(
                        functions[1],
                    );
                    self.void_call(&name(0), Vec::new(), || set(this, manager));
                    let label = c"api";
                    self.void_call(&name(1), vec![Value::Text("api".to_owned()), int(0)], || {
                        output(this, label.as_ptr(), 0);
                    });
                }
                "line_search_minimum" => {
                    let minimum =
                        std::mem::transmute::<Raw, unsafe extern "C" fn(*const c_void, *mut f64) -> u8>(functions[0]);
                    // The three points at +32, +40, +48 and their values at +80, +88, +96: a parabola with its minimum
                    // at 1.
                    let mut object = [0.0_f64; 16];
                    object[4..7].copy_from_slice(&[0.0, 0.5, 2.0]);
                    object[10..13].copy_from_slice(&[1.0, 0.25, 1.0]);
                    let mut x = f64::NAN;
                    let found = self.call(&name(0), Vec::new(), || minimum(object.as_ptr().cast(), &raw mut x));
                    self.finish_return(Some(int(c_int::from(found))), vec![Value::F64(x.into())]);
                }
                "brent_stepper" => {
                    let bound = std::mem::transmute::<Raw, unsafe extern "C" fn(*const c_void, *mut f64, *mut f64)>(
                        functions[0],
                    );
                    // The fields at +104, +112, and +120 that the method reads.
                    let mut object = [0.0_f64; 24];
                    object[13..16].copy_from_slice(&[0.25, 0.5, 0.75]);
                    let (mut low, mut high) = (f64::NAN, f64::NAN);
                    self.call(&name(0), Vec::new(), || {
                        bound(object.as_ptr().cast(), &raw mut low, &raw mut high)
                    });
                    self.finish_return(None, vec![Value::F64(low.into()), Value::F64(high.into())]);
                }
                _ => not_done(OP, format!("the class {class} has no sequence")),
            }
        }
    }

    /// The sequences of `DCM2_experiment` and `DCM2_experiment_base`.
    ///
    /// # Safety
    ///
    /// Each function must be the method of [`CLASSES`] for the class in the same position.
    unsafe fn experiments(&self, class: &str, functions: &[Raw], name: &dyn Fn(usize) -> String) {
        type This = unsafe extern "C" fn(*mut c_void);
        type Named = unsafe extern "C" fn(*mut c_void, *const c_char);
        let label = c"api";
        let text = Value::Text("api".to_owned());
        // SAFETY (of each transmute and call below): as for `cpp_object`. A deleting destructor frees the object with
        // `operator delete`, thus that object comes from `malloc`.
        unsafe {
            let this_only = |raw: Raw| std::mem::transmute::<Raw, This>(raw);
            let named = |raw: Raw| std::mem::transmute::<Raw, Named>(raw);
            if class == "experiment" {
                let mut object = [0_u64; 4];
                let this: *mut c_void = object.as_mut_ptr().cast();
                let inactive = std::mem::transmute::<Raw, unsafe extern "C" fn(*mut c_void) -> u8>(functions[2]);
                for (construct, destruct) in [(0, 3), (1, 4)] {
                    let make = named(functions[construct]);
                    self.void_call(&name(construct), vec![text.clone()], || make(this, label.as_ptr()));
                    let state = self.call(&name(2), Vec::new(), || inactive(this));
                    self.finish_return(Some(int(c_int::from(state))), Vec::new());
                    let end = this_only(functions[destruct]);
                    self.void_call(&name(destruct), Vec::new(), || end(this));
                }
                let heap = malloc(32);
                if !heap.is_null() {
                    let make = named(functions[0]);
                    self.void_call(&name(0), vec![text.clone()], || make(heap, label.as_ptr()));
                    let delete = this_only(functions[5]);
                    self.void_call(&name(5), Vec::new(), || delete(heap));
                }
                return;
            }
            let mut object = [0_u64; 2];
            let this: *mut c_void = object.as_mut_ptr().cast();
            // The constructor with no name, then `stop`, which ends its shared timer.
            for (construct, finish, destruct) in [(0, 2, 6), (1, 3, 7)] {
                let make = this_only(functions[construct]);
                self.void_call(&name(construct), Vec::new(), || make(this));
                let end_timer = this_only(functions[finish]);
                self.void_call(&name(finish), Vec::new(), || end_timer(this));
                let end = this_only(functions[destruct]);
                self.void_call(&name(destruct), Vec::new(), || end(this));
            }
            // The constructors with a name, which make no timer.
            for (construct, destruct) in [(4, 6), (5, 7)] {
                let make = named(functions[construct]);
                self.void_call(&name(construct), vec![text.clone()], || make(this, label.as_ptr()));
                let end = this_only(functions[destruct]);
                self.void_call(&name(destruct), Vec::new(), || end(this));
            }
            let heap = malloc(16);
            if !heap.is_null() {
                let make = named(functions[4]);
                self.void_call(&name(4), vec![text], || make(heap, label.as_ptr()));
                let delete = this_only(functions[8]);
                self.void_call(&name(8), Vec::new(), || delete(heap));
            }
        }
    }

    /// The sequence of the solve statuses: `DCM2_get_internal_string`, `DCM2_solve_statuses_output`,
    /// `DCM2_solve_statuses_entry_string` of the first two entries, `DCM2_diff_solve_statuses` of the two entries, and
    /// `DCM2_erase_internal_string` of each string.
    fn solve_statuses(&mut self) {
        const OP: &str = "cpp_object";
        let rows: Vec<(Raw, &str)> = BACKDOORS[BACKDOOR_STEP_ROWS..BACKDOOR_STEP_ROWS + 5]
            .iter()
            .filter_map(|(symbol, name, _)| self.symbol(OP, symbol).map(|raw| (raw, *name)))
            .collect();
        let [
            (new, new_name),
            (erase, erase_name),
            (output, output_name),
            (entry, entry_name),
            (diff, diff_name),
        ] = rows[..]
        else {
            return;
        };
        let ds: *mut c_void = self.ds.cast();
        // SAFETY (of each transmute and call below): the functions have the signatures of their mangled names, `ds` is
        // the active system, and each string comes from `DCM2_get_internal_string` until its erase.
        unsafe {
            let new = std::mem::transmute::<Raw, unsafe extern "C" fn() -> *mut D3uString>(new);
            let erase = std::mem::transmute::<Raw, unsafe extern "C" fn(*mut D3uString)>(erase);
            let output = std::mem::transmute::<Raw, unsafe extern "C" fn(*mut c_void, *mut D3uString) -> c_int>(output);
            let entry =
                std::mem::transmute::<Raw, unsafe extern "C" fn(*mut c_void, c_int, *mut D3uString) -> c_int>(entry);
            let diff = std::mem::transmute::<
                Raw,
                unsafe extern "C" fn(
                    *mut c_void,
                    *const D3uString,
                    *const D3uString,
                    *mut c_int,
                    *mut c_int,
                    *mut D3uString,
                    *mut D3uString,
                ) -> c_int,
            >(diff);
            let mut strings = Vec::new();
            for _ in 0..4 {
                let made = self.call(new_name, Vec::new(), || new());
                self.finish_return(Some(int(c_int::from(!made.is_null()))), Vec::new());
                if made.is_null() {
                    return;
                }
                strings.push(made);
            }
            let result = self.call(output_name, Vec::new(), || output(ds, strings[0]));
            self.finish_return(Some(int(result & 0xff)), vec![d3u_text(strings[0])]);
            for (index, string) in [(1, strings[0]), (2, strings[1])] {
                let result = self.call(entry_name, vec![int(index)], || entry(ds, index, string));
                self.finish_return(Some(int(result & 0xff)), vec![d3u_text(string)]);
            }
            let (mut first, mut second) = (-7, -7);
            let result = self.call(diff_name, Vec::new(), || {
                diff(
                    ds,
                    strings[0],
                    strings[1],
                    &raw mut first,
                    &raw mut second,
                    strings[2],
                    strings[3],
                )
            });
            let out = vec![int(first), int(second), d3u_text(strings[2]), d3u_text(strings[3])];
            self.finish_return(Some(int(result & 0xff)), out);
            for string in strings {
                self.void_call(erase_name, Vec::new(), || erase(string));
            }
        }
    }

    /// The sequence of the rigidity analyser on the g node `node`: `DCM2_set_analyse_rigidity`, a collection with the
    /// node, the enquiry of its transform, the remove, the erase of the collection, and the constructors and the
    /// destructors of a second analyser object on the internal analyser of the first.
    fn rigidity(&mut self, node: Option<u32>) {
        const OP: &str = "cpp_object";
        let Some(id) = node else {
            not_done(OP, "the class rigidity needs a g node".to_owned());
            return;
        };
        let Some(g) = self.g_node(id, OP) else {
            return;
        };
        let g: *mut c_void = g.cast();
        let rows: Vec<(Raw, &str)> = BACKDOORS[BACKDOOR_STEP_ROWS + 5..]
            .iter()
            .filter_map(|(symbol, name, _)| self.symbol(OP, symbol).map(|raw| (raw, *name)))
            .collect();
        let [
            (set, set_name),
            (add, add_name),
            (add_to, add_to_name),
            (enquire, enquire_name),
            (remove, remove_name),
            (erase, erase_name),
            (c1, c1_name),
            (c2, c2_name),
            (d1, d1_name),
            (d2, d2_name),
        ] = rows[..]
        else {
            return;
        };
        // SAFETY (of each transmute and call below): the functions have the signatures of their mangled names, `g` is
        // an active g node, and the analyser and the collection come from the library until the erase. The manager
        // frees the analyser with the system.
        unsafe {
            let set = std::mem::transmute::<Raw, unsafe extern "C" fn(*mut c_void, *const c_void) -> *mut c_void>(set);
            let add = std::mem::transmute::<Raw, unsafe extern "C" fn(*mut c_void, *mut c_void) -> *mut c_void>(add);
            let add_to =
                std::mem::transmute::<Raw, unsafe extern "C" fn(*mut c_void, *mut c_void, *mut c_void)>(add_to);
            let enquire = std::mem::transmute::<
                Raw,
                unsafe extern "C" fn(*mut c_void, *mut c_void, *mut f64, *mut f64) -> c_int,
            >(enquire);
            let remove =
                std::mem::transmute::<Raw, unsafe extern "C" fn(*mut c_void, *mut c_void, *mut c_void)>(remove);
            let erase = std::mem::transmute::<Raw, unsafe extern "C" fn(*mut c_void, *mut c_void)>(erase);
            let construct1 = std::mem::transmute::<Raw, unsafe extern "C" fn(*mut c_void, *mut c_void)>(c1);
            let construct2 = std::mem::transmute::<Raw, unsafe extern "C" fn(*mut c_void, *mut c_void)>(c2);
            let destruct1 = std::mem::transmute::<Raw, unsafe extern "C" fn(*mut c_void)>(d1);
            let destruct2 = std::mem::transmute::<Raw, unsafe extern "C" fn(*mut c_void)>(d2);
            let app: *const c_void = (&raw const RIGIDITY_APP).cast();
            let analyser = self.call(set_name, vec![pointer_value(g)], || set(g, app));
            self.finish_return(Some(int(c_int::from(!analyser.is_null()))), Vec::new());
            if analyser.is_null() {
                return;
            }
            let collection = self.call(add_name, Vec::new(), || add(analyser, std::ptr::null_mut()));
            self.finish_return(Some(int(c_int::from(!collection.is_null()))), Vec::new());
            if !collection.is_null() {
                self.void_call(add_to_name, vec![pointer_value(g)], || add_to(analyser, g, collection));
                let mut matrix = [f64::NAN; 9];
                let mut value = f64::NAN;
                let status = self.call(enquire_name, Vec::new(), || {
                    enquire(analyser, collection, matrix.as_mut_ptr(), &raw mut value)
                });
                self.finish_return(
                    Some(int(status)),
                    vec![Value::doubles(&matrix), Value::F64(value.into())],
                );
                self.void_call(remove_name, vec![pointer_value(g)], || remove(analyser, g, collection));
                self.void_call(erase_name, Vec::new(), || erase(analyser, collection));
            }
            // A second analyser object on the internal analyser of the first, which the constructors only keep.
            let internal = *analyser.cast::<*mut c_void>();
            let mut object = [0_u64; 1];
            let this: *mut c_void = object.as_mut_ptr().cast();
            self.void_call(c1_name, Vec::new(), || construct1(this, internal));
            self.void_call(d1_name, Vec::new(), || destruct1(this));
            self.void_call(c2_name, Vec::new(), || construct2(this, internal));
            self.void_call(d2_name, Vec::new(), || destruct2(this));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn each_symbol_of_the_tables_is_unique_and_the_step_rows_are_found() {
        let mut names: Vec<&CStr> = BACKDOORS.iter().map(|(symbol, ..)| *symbol).collect();
        names.extend(CLASSES.iter().flat_map(|(_, symbols)| symbols.iter().copied()));
        let count = names.len();
        names.sort_unstable();
        names.dedup();
        assert_eq!(names.len(), count);
        assert_eq!(
            find("_Z22DCM2_set_all_numericalPvi").map(|row| row.1),
            Some("DCM2_set_all_numerical")
        );
        assert!(find("_Z24DCM2_get_internal_stringv").is_none());
        assert_eq!(BACKDOORS[BACKDOOR_STEP_ROWS].1, "DCM2_get_internal_string");
        assert_eq!(method_name(c"_ZN10DCM2_timerC1Ev"), "DCM2_timer::C1");
        assert_eq!(
            method_name(c"_ZNK6DCubed4dcm27utility2v119line_search_minimum17quadratic_minimumEPd"),
            "DCubed::dcm2::utility::v1::line_search_minimum::quadratic_minimum"
        );
    }
}
