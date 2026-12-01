//! Play the backdoors `DCM2_*` with a port (task C.1fj) on the original and on the port, and compare the logs and the
//! journals.
//!
//! The scenario opens a journal, adds a small model, solves it, and calls each backdoor of the port. A backdoor that
//! changes a value of the manager globals calls the backdoor again with the default, because the port stops a
//! subsequent solve with a value that is not the default. Then the scenario solves again, calls the backdoors of the
//! nodes, and closes the journal. If the original is missing, the test stops with no error.

use dcm_oracle::journal::normal_form;
use dcm_oracle::port::{PortRunner, without_registration};
use dcm_oracle::{DcmApi, Library, Paths, Runner, Scenario, acquire, first_difference};

/// The model and the steps.
const SCENARIO: &str = r#"{
  "name": "c1fj_backdoors",
  "geometry": [
    {"id": 1, "point": [0.0, 0.0]},
    {"id": 2, "point": [3.0, 4.0]},
    {"id": 3, "point": [1.0, 2.0]},
    {"id": 4, "circle": {"center": [5.0, 1.0], "radius": 1.5}}
  ],
  "dimensions": [
    {"id": 10, "type": "DCM_DISTANCE", "value": 4.0, "geometry": [1, 2]},
    {"id": 11, "type": "DCM_DISTANCE", "value": 1.0, "geometry": [2, 3]},
    {"id": 12, "type": "DCM_RADIUS", "value": 2.0, "geometry": [4]}
  ],
  "steps": [
    {"op": "journal", "options": 1},
    {"op": "add_all"},
    {"op": "fix", "id": 1},
    {"op": "re_evaluate"},
    {"op": "backdoor", "function": "_Z18DCM2_allow_num_occPvi", "args": [{"int": 0}]},
    {"op": "backdoor", "function": "_Z18DCM2_allow_num_occPvi", "args": [{"int": 1}]},
    {"op": "backdoor", "function": "_Z19DCM2_pre_resolve_onPvi", "args": [{"int": 0}]},
    {"op": "backdoor", "function": "_Z19DCM2_pre_resolve_onPvi", "args": [{"int": 1}]},
    {"op": "backdoor", "function": "_Z32DCM2_preprocess_rigid_dimensionsPvi", "args": [{"int": 0}]},
    {"op": "backdoor", "function": "_Z32DCM2_preprocess_rigid_dimensionsPvi", "args": [{"int": 2}]},
    {"op": "backdoor", "function": "_Z27DCM2_set_verify_derivativesPvi", "args": [{"int": 1}]},
    {"op": "backdoor", "function": "_Z27DCM2_set_verify_derivativesPvi", "args": [{"int": 0}]},
    {"op": "backdoor", "function": "_Z22DCM2_set_all_numericalPvi", "args": [{"int": 1}]},
    {"op": "backdoor", "function": "_Z22DCM2_set_all_numericalPvi", "args": [{"int": 0}]},
    {"op": "backdoor", "function": "_Z29DCM2_set_curve_length_scalingPvi", "args": [{"int": 1}]},
    {"op": "backdoor", "function": "_Z29DCM2_set_curve_length_scalingPvi", "args": [{"int": 0}]},
    {"op": "backdoor", "function": "_Z21DCM2_set_do_splittingPvi", "args": [{"int": 0}]},
    {"op": "backdoor", "function": "_Z21DCM2_set_do_splittingPvi", "args": [{"int": 1}]},
    {"op": "backdoor", "function": "_Z25DCM2_set_compute_singularPvi", "args": [{"int": 1}]},
    {"op": "backdoor", "function": "_Z25DCM2_set_compute_singularPvi", "args": [{"int": 0}]},
    {"op": "backdoor", "function": "_Z22DCM2_set_no_tform_propPvi", "args": [{"int": 1}]},
    {"op": "backdoor", "function": "_Z22DCM2_set_no_tform_propPvi", "args": [{"int": 0}]},
    {"op": "backdoor", "function": "_Z25DCM2_partition_solve_sigsPvi", "args": [{"int": 1}]},
    {"op": "backdoor", "function": "_Z25DCM2_partition_solve_sigsPvi", "args": [{"int": 0}]},
    {"op": "backdoor", "function": "_Z18DCM2_set_order_dcmPvi", "args": [{"int": 0}]},
    {"op": "backdoor", "function": "_Z18DCM2_set_order_dcmPvi", "args": [{"int": 1}]},
    {"op": "backdoor", "function": "_Z28DCM2_set_force_min_dist_dragPvi", "args": [{"int": 1}]},
    {"op": "backdoor", "function": "_Z28DCM2_set_force_min_dist_dragPvi", "args": [{"int": 0}]},
    {"op": "backdoor", "function": "_Z26DCM2_set_order_by_creationPvi", "args": [{"int": 1}]},
    {"op": "backdoor", "function": "_Z26DCM2_set_order_by_creationPvi", "args": [{"int": 0}]},
    {"op": "backdoor", "function": "_Z38DCM2_set_maintain_dependee_constraintsPvi", "args": [{"int": 0}]},
    {"op": "backdoor", "function": "_Z38DCM2_set_maintain_dependee_constraintsPvi", "args": [{"int": 1}]},
    {"op": "backdoor", "function": "_Z39DCM2_set_movement_of_failing_geometriesPvi", "args": [{"int": 0}]},
    {"op": "backdoor", "function": "_Z39DCM2_set_movement_of_failing_geometriesPvi", "args": [{"int": 1}]},
    {"op": "backdoor", "function": "_Z20DCM2_set_splines_450Pvi", "args": [{"int": 1}]},
    {"op": "backdoor", "function": "_Z20DCM2_set_splines_450Pvi", "args": [{"int": 0}]},
    {"op": "backdoor", "function": "_Z35DCM2_set_reparameterisation_allowedPvi", "args": [{"int": 0}]},
    {"op": "backdoor", "function": "_Z35DCM2_set_reparameterisation_allowedPvi", "args": [{"int": 1}]},
    {"op": "backdoor", "function": "_Z33DCM2_prevent_low_s_index_resolvesPvi", "args": [{"int": 2}]},
    {"op": "backdoor", "function": "_Z49DCM2_set_linear_inequalities_analytical_resolvingPvi", "args": [{"int": 0}]},
    {"op": "backdoor", "function": "_Z49DCM2_set_linear_inequalities_analytical_resolvingPvi", "args": [{"int": 1}]},
    {"op": "backdoor", "function": "_Z20DCM2_set_force_abortPv20DCM2_abort_test_type", "args": [{"int": 3}]},
    {"op": "backdoor", "function": "_Z20DCM2_set_force_abortPv20DCM2_abort_test_type", "args": [{"int": 9}]},
    {"op": "backdoor", "function": "_Z20DCM2_set_force_abortPv20DCM2_abort_test_type", "args": [{"int": 0}]},
    {"op": "backdoor", "function": "_Z22DCM2_set_lapack_cutoffPvi", "args": [{"int": 50}]},
    {"op": "backdoor", "function": "_Z22DCM2_set_lapack_cutoffPvi", "args": [{"int": -1}]},
    {"op": "backdoor", "function": "_Z20DCM2_set_use_t_nodesPvi", "args": [{"int": 0}]},
    {"op": "backdoor", "function": "_Z29DCM2_set_graph_pictures_levelPvi", "args": [{"int": 2}]},
    {"op": "backdoor", "function": "_Z29DCM2_get_graph_pictures_levelPv"},
    {"op": "backdoor", "function": "_Z23DCM2_set_journal_replayPvi", "args": [{"int": 1}]},
    {"op": "backdoor", "function": "_Z27DCM2_set_max_partition_sizePvi", "args": [{"int": 10}]},
    {"op": "backdoor", "function": "_Z27DCM2_set_max_partition_sizePvi", "args": [{"int": 50}]},
    {"op": "backdoor", "function": "_Z25DCM2_disable_partitioningPv"},
    {"op": "backdoor", "function": "_Z24DCM2_enable_partitioningPv"},
    {"op": "backdoor", "function": "_Z36DCM2_toggle_simplex_for_inequalitiesPv"},
    {"op": "backdoor", "function": "_Z36DCM2_toggle_simplex_for_inequalitiesPv"},
    {"op": "backdoor", "function": "_Z14DCM2_reset_tagPv"},
    {"op": "backdoor", "function": "_Z25DCM2_number_of_partitionsPv"},
    {"op": "backdoor", "function": "_Z15DCM2_unit_testsPv"},
    {"op": "backdoor", "function": "_Z15DCM2_set_timingPvP14D3U_timing_mgr"},
    {"op": "backdoor", "function": "_Z37DCM2_set_inspect_geometry_positioningPvP15DCM2_positioner"},
    {"op": "backdoor", "function": "_Z20DCM2_seed_randomiserPvj", "args": [{"int": 7}]},
    {"op": "backdoor", "function": "_Z26DCM2_send_errors_to_stderrPvi", "args": [{"int": 1}]},
    {"op": "backdoor", "function": "_Z37DCM2_set_force_dnodes_to_be_satisfiedPvi", "args": [{"int": 1}]},
    {"op": "backdoor", "function": "_Z14DCM2_availablev"},
    {"op": "backdoor", "function": "_Z22DCM2_bd_enum_to_string20DCM2_abort_test_type", "args": [{"int": 2}]},
    {"op": "backdoor", "function": "_Z22DCM2_bd_enum_to_string19DCM_m_and_e_outcome", "args": [{"int": 1}]},
    {"op": "backdoor", "function": "_Z22DCM2_bd_enum_to_string19DCM_m_and_e_outcome", "args": [{"int": 7}]},
    {"op": "backdoor", "function": "_Z22DCM2_bd_enum_to_string13DCM_node_type", "args": [{"int": 4}]},
    {"op": "backdoor", "function": "_Z22DCM2_bd_enum_to_string13d_node_status", "args": [{"int": 10}]},
    {"op": "re_evaluate"},
    {"op": "backdoor", "function": "_Z25DCM2_number_of_partitionsPv"},
    {"op": "backdoor", "function": "_Z10DCM2_g_intP11DCM2_g_node", "args": [{"node": 2}]},
    {"op": "backdoor", "function": "_Z10DCM2_d_intP11DCM2_d_node", "args": [{"node": 10}]},
    {"op": "backdoor", "function": "_Z10DCM2_r_intP11DCM2_r_node", "args": [{"node": 12}]},
    {"op": "backdoor", "function": "_Z14DCM2_get_depthP11DCM2_g_node", "args": [{"node": 2}]},
    {"op": "backdoor", "function": "_Z15DCM2_force_failP11DCM2_g_node", "args": [{"node": 2}]},
    {"op": "backdoor", "function": "_Z8DCM2_tagP9DCM2_node", "args": [{"node": 3}]},
    {"op": "backdoor", "function": "_Z13DCM2_help_tagP11DCM2_d_nodeP11DCM2_g_nodeS2_", "args": [{"node": 10}, {"node": 1}, {"node": 2}]},
    {"op": "backdoor", "function": "_Z18DCM2_partition_tagP11DCM2_g_nodePPiS1_", "args": [{"node": 1}]},
    {"op": "backdoor", "function": "_Z19DCM2_collection_tagP22DCM2_g_node_collection"},
    {"op": "backdoor", "function": "_Z14DCM2_set_g_intP11DCM2_g_nodei", "args": [{"node": 2}, {"int": 5}]},
    {"op": "backdoor", "function": "_Z10DCM2_g_intP11DCM2_g_node", "args": [{"node": 2}]},
    {"op": "backdoor", "function": "_Z14DCM2_set_d_intP11DCM2_d_nodei", "args": [{"node": 11}, {"int": 6}]},
    {"op": "backdoor", "function": "_Z10DCM2_d_intP11DCM2_d_node", "args": [{"node": 11}]},
    {"op": "backdoor", "function": "_Z14DCM2_set_r_intP11DCM2_r_nodei", "args": [{"node": 12}, {"int": 7}]},
    {"op": "backdoor", "function": "_Z10DCM2_r_intP11DCM2_r_node", "args": [{"node": 12}]},
    {"op": "backdoor", "function": "_Z19DCM2_set_force_failP11DCM2_g_nodei", "args": [{"node": 4}, {"int": 1}]},
    {"op": "backdoor", "function": "_Z15DCM2_force_failP11DCM2_g_node", "args": [{"node": 4}]},
    {"op": "backdoor", "function": "_Z19DCM2_set_force_failP11DCM2_g_nodei", "args": [{"node": 4}, {"int": 0}]},
    {"op": "backdoor", "function": "_Z15DCM2_force_failP11DCM2_g_node", "args": [{"node": 4}]},
    {"op": "cpp_object", "class": "random_generator"},
    {"op": "cpp_object", "class": "mutex"},
    {"op": "cpp_object", "class": "recursive_mutex"},
    {"op": "cpp_object", "class": "size_t_ptr"},
    {"op": "cpp_object", "class": "env_variable"},
    {"op": "cpp_object", "class": "timer"},
    {"op": "cpp_object", "class": "experiment"},
    {"op": "cpp_object", "class": "experiment_base"},
    {"op": "cpp_object", "class": "experiment_base"},
    {"op": "cpp_object", "class": "positioner"},
    {"op": "cpp_object", "class": "line_search_minimum"},
    {"op": "cpp_object", "class": "brent_stepper"},
    {"op": "backdoor", "function": "_Z29DCM2_please_check_constraintsPv"},
    {"op": "backdoor", "function": "_Z22DCM2_reset_journallingPv"},
    {"op": "status", "id": 2}
  ]
}"#;

/// The list backdoors of task C.1fm: the integers of the nodes and of the bonds, the order of the lists by the
/// integers, the shuffle of the lists, and the shuffle of the partitions. The model has five partitions after its first
/// solve, thus the partition shuffle has an effect.
const LIST_SCENARIO: &str = r#"{
  "name": "c1fm_list_backdoors",
  "geometry": [
    {"id": 1, "point": [0.0, 0.0]},
    {"id": 2, "point": [3.0, 4.0]},
    {"id": 3, "point": [10.0, 2.0]},
    {"id": 4, "point": [12.0, 5.0]},
    {"id": 5, "point": [20.0, 0.0]},
    {"id": 6, "point": [22.0, 1.0]},
    {"id": 7, "point": [30.0, 3.0]},
    {"id": 8, "point": [30.0, 0.0]},
    {"id": 9, "circle": {"center": [40.0, 1.0], "radius": 1.5}},
    {"id": 20, "point": [5.0, 5.0]}
  ],
  "dimensions": [
    {"id": 10, "type": "DCM_DISTANCE", "value": 4.0, "geometry": [1, 2]},
    {"id": 11, "type": "DCM_DISTANCE", "value": 3.0, "geometry": [3, 4]},
    {"id": 12, "type": "DCM_DISTANCE", "value": 2.0, "geometry": [5, 6]},
    {"id": 13, "type": "DCM_DISTANCE", "value": 2.5, "geometry": [7, 8]},
    {"id": 14, "type": "DCM_RADIUS", "value": 2.0, "geometry": [9]},
    {"id": 15, "type": "DCM_DISTANCE", "value": 1.0, "geometry": [2, 20]},
    {"id": 16, "type": "DCM_DISTANCE", "value": 6.0, "geometry": [6, 9]}
  ],
  "steps": [
    {"op": "journal", "options": 1},
    {"op": "add", "id": 1}, {"op": "add", "id": 2}, {"op": "add", "id": 3}, {"op": "add", "id": 4},
    {"op": "add", "id": 5}, {"op": "add", "id": 6}, {"op": "add", "id": 7}, {"op": "add", "id": 8},
    {"op": "add", "id": 9}, {"op": "add", "id": 20},
    {"op": "add", "id": 10}, {"op": "add", "id": 11}, {"op": "add", "id": 12}, {"op": "add", "id": 13},
    {"op": "add", "id": 14}, {"op": "add", "id": 15},
    {"op": "fix", "id": 1},
    {"op": "fix", "id": 5},
    {"op": "backdoor", "function": "_Z13DCM2_set_intsPv"},
    {"op": "backdoor", "function": "_Z10DCM2_g_intP11DCM2_g_node", "args": [{"node": 1}]},
    {"op": "backdoor", "function": "_Z10DCM2_g_intP11DCM2_g_node", "args": [{"node": 9}]},
    {"op": "backdoor", "function": "_Z10DCM2_h_intP11DCM2_d_nodeP11DCM2_g_node", "args": [{"node": 15}, {"node": 2}]},
    {"op": "backdoor", "function": "_Z10DCM2_h_intP11DCM2_d_nodeP11DCM2_g_node", "args": [{"node": 10}, {"node": 2}]},
    {"op": "backdoor", "function": "_Z11DCM2_hr_intP11DCM2_r_node", "args": [{"node": 14}]},
    {"op": "backdoor", "function": "_Z14DCM2_set_g_intP11DCM2_g_nodei", "args": [{"node": 9}, {"int": 1}]},
    {"op": "backdoor", "function": "_Z14DCM2_set_g_intP11DCM2_g_nodei", "args": [{"node": 1}, {"int": 12}]},
    {"op": "backdoor", "function": "_Z14DCM2_set_h_intP11DCM2_d_nodeP11DCM2_g_nodei", "args": [{"node": 15}, {"node": 2}, {"int": 1}]},
    {"op": "backdoor", "function": "_Z15DCM2_set_hr_intP11DCM2_r_nodei", "args": [{"node": 14}, {"int": 55}]},
    {"op": "backdoor", "function": "_Z14DCM2_set_d_intP11DCM2_d_nodei", "args": [{"node": 15}, {"int": 0}]},
    {"op": "backdoor", "function": "_Z16DCM2_order_listsPv"},
    {"op": "backdoor", "function": "_Z10DCM2_g_intP11DCM2_g_node", "args": [{"node": 9}]},
    {"op": "backdoor", "function": "_Z10DCM2_h_intP11DCM2_d_nodeP11DCM2_g_node", "args": [{"node": 15}, {"node": 2}]},
    {"op": "backdoor", "function": "_Z11DCM2_hr_intP11DCM2_r_node", "args": [{"node": 14}]},
    {"op": "re_evaluate"},
    {"op": "status", "id": 2},
    {"op": "backdoor", "function": "_Z25DCM2_number_of_partitionsPv"},
    {"op": "backdoor", "function": "_Z27DCM2_set_shuffle_partitionsPvji", "args": [{"int": 3}, {"int": 0}]},
    {"op": "add", "id": 16},
    {"op": "re_evaluate"},
    {"op": "backdoor", "function": "_Z25DCM2_number_of_partitionsPv"},
    {"op": "erase", "id": 16},
    {"op": "re_evaluate"},
    {"op": "backdoor", "function": "_Z18DCM2_shuffle_listsPvi", "args": [{"int": 1}]},
    {"op": "backdoor", "function": "_Z13DCM2_set_intsPv"},
    {"op": "backdoor", "function": "_Z10DCM2_g_intP11DCM2_g_node", "args": [{"node": 2}]},
    {"op": "backdoor", "function": "_Z10DCM2_g_intP11DCM2_g_node", "args": [{"node": 3}]},
    {"op": "backdoor", "function": "_Z10DCM2_d_intP11DCM2_d_node", "args": [{"node": 11}]},
    {"op": "re_evaluate"},
    {"op": "status", "id": 3},
    {"op": "backdoor", "function": "_Z15DCM2_reset_intsPv"},
    {"op": "backdoor", "function": "_Z18DCM2_shuffle_listsPvi", "args": [{"int": 0}]},
    {"op": "set_value", "id": 10, "value": 5.0},
    {"op": "re_evaluate"},
    {"op": "backdoor", "function": "_Z27DCM2_set_shuffle_partitionsPvji", "args": [{"int": 77}, {"int": 1}]},
    {"op": "reset"},
    {"op": "re_evaluate"},
    {"op": "status", "id": 4},
    {"op": "status", "id": 9}
  ]
}"#;

/// The partition lists of a node and the option table of task C.1fm: `DCM2_get_part_X_of_node` and
/// `DCM2_my_partition` before and after the first solve (the fixed line gets a part child for the second point), and
/// the three option queries before and after a change of an option.
const PARTS_SCENARIO: &str = r#"{
  "name": "c1fm_parts_and_options",
  "geometry": [
    {"id": 1, "line": {"point": [0.0, 0.0], "direction": [1.0, 0.0]}},
    {"id": 2, "point": [2.0, 3.0]},
    {"id": 3, "point": [8.0, -4.0]},
    {"id": 9, "circle": {"center": [20.0, 1.0], "radius": 1.5}}
  ],
  "dimensions": [
    {"id": 10, "type": "DCM_DISTANCE", "value": 1.0, "geometry": [1, 2]},
    {"id": 11, "type": "DCM_DISTANCE", "value": 2.0, "geometry": [1, 3]},
    {"id": 12, "type": "DCM_RADIUS", "value": 2.0, "geometry": [9]}
  ],
  "steps": [
    {"op": "add_all"},
    {"op": "fix", "id": 1},
    {"op": "backdoor", "function": "_Z23DCM2_get_part_g_of_nodeP9DCM2_nodePP11DCM2_g_nodePPv", "args": [{"node": 1}]},
    {"op": "backdoor", "function": "_Z17DCM2_my_partitionP11DCM2_g_nodePPPv", "args": [{"node": 1}]},
    {"op": "backdoor", "function": "_Z23DCM2_get_part_d_of_nodeP9DCM2_nodePP11DCM2_d_nodePPv", "args": [{"node": 10}]},
    {"op": "backdoor", "function": "_Z23DCM2_get_part_r_of_nodeP9DCM2_nodePP11DCM2_r_nodePPv", "args": [{"node": 12}]},
    {"op": "backdoor", "function": "_Z23DCM2_get_part_e_of_nodeP9DCM2_nodePP11DCM2_e_nodePPv", "args": [{"node": 2}]},
    {"op": "backdoor", "function": "_Z23DCM2_get_part_v_of_nodeP9DCM2_nodePP20DCM2_variable_g_nodePPv", "args": [{"node": 2}]},
    {"op": "re_evaluate"},
    {"op": "backdoor", "function": "_Z23DCM2_get_part_g_of_nodeP9DCM2_nodePP11DCM2_g_nodePPv", "args": [{"node": 1}]},
    {"op": "backdoor", "function": "_Z17DCM2_my_partitionP11DCM2_g_nodePPPv", "args": [{"node": 1}]},
    {"op": "backdoor", "function": "_Z23DCM2_get_part_g_of_nodeP9DCM2_nodePP11DCM2_g_nodePPv", "args": [{"node": 2}]},
    {"op": "backdoor", "function": "_Z17DCM2_my_partitionP11DCM2_g_nodePPPv", "args": [{"node": 3}]},
    {"op": "backdoor", "function": "_Z23DCM2_get_part_g_of_nodeP9DCM2_nodePP11DCM2_g_nodePPv", "args": [{"node": 9}]},
    {"op": "backdoor", "function": "_Z23DCM2_get_part_g_of_nodeP9DCM2_nodePP11DCM2_g_nodePPv", "args": [{"node": 12}]},
    {"op": "backdoor", "function": "_Z23DCM2_get_part_d_of_nodeP9DCM2_nodePP11DCM2_d_nodePPv", "args": [{"node": 2}]},
    {"op": "backdoor", "function": "_Z23DCM2_get_part_r_of_nodeP9DCM2_nodePP11DCM2_r_nodePPv", "args": [{"node": 12}]},
    {"op": "backdoor", "function": "_Z20DCM2_get_option_keysPvPmmPib", "args": [{"int": 1}]},
    {"op": "backdoor", "function": "_Z20DCM2_get_option_keysPvPmmPib", "args": [{"int": 0}]},
    {"op": "backdoor", "function": "_Z28DCM2_get_option_valid_statesPviPmmPi", "args": [{"int": 10060}]},
    {"op": "backdoor", "function": "_Z28DCM2_get_option_valid_statesPviPmmPi", "args": [{"int": 1038300}]},
    {"op": "backdoor", "function": "_Z28DCM2_get_option_valid_statesPviPmmPi", "args": [{"int": 99}]},
    {"op": "backdoor", "function": "_Z23DCM2_get_option_stringsPvimPcmS0_PN15D3U_option_base8xmt_typeEPb", "args": [{"int": 10060}]},
    {"op": "backdoor", "function": "_Z23DCM2_get_option_stringsPvimPcmS0_PN15D3U_option_base8xmt_typeEPb", "args": [{"int": 10130}]},
    {"op": "backdoor", "function": "_Z23DCM2_get_option_stringsPvimPcmS0_PN15D3U_option_base8xmt_typeEPb", "args": [{"int": 17703}]},
    {"op": "backdoor", "function": "_Z23DCM2_get_option_stringsPvimPcmS0_PN15D3U_option_base8xmt_typeEPb", "args": [{"int": 1038300}]},
    {"op": "backdoor", "function": "_Z23DCM2_get_option_stringsPvimPcmS0_PN15D3U_option_base8xmt_typeEPb", "args": [{"int": 99}]},
    {"op": "backdoor", "function": "_Z23DCM2_get_option_stringsPvimPcmS0_PN15D3U_option_base8xmt_typeEPb", "args": [{"int": 10180}]},
    {"op": "set_option", "option": "DCM_OP_CHAIN_SOLVING_ON"},
    {"op": "backdoor", "function": "_Z23DCM2_get_option_stringsPvimPcmS0_PN15D3U_option_base8xmt_typeEPb", "args": [{"int": 10180}]},
    {"op": "backdoor", "function": "_Z23DCM2_get_option_stringsPvimPcmS0_PN15D3U_option_base8xmt_typeEPb", "args": [{"int": 10290}]},
    {"op": "backdoor", "function": "_Z23DCM2_get_option_stringsPvimPcmS0_PN15D3U_option_base8xmt_typeEPb", "args": [{"int": 10270}]},
    {"op": "evaluate"}
  ]
}"#;

/// The small backdoors of task C.1fm with a variable and a linear equation (the model of `e2_variable_distance`): the
/// implicit rigidity of the equation, the jiggled outcome of a g node before and after a solve, and the PGM interface.
const EQUATION_SCENARIO: &str = r#"{
  "name": "c1fm_equation_backdoors",
  "callbacks": ["variable_start_value", "variable_new_value", "equation_type", "equation_constant_value",
    "equation_coefficient_value"],
  "geometry": [{"id": 1, "point": [0.0, 0.0]}, {"id": 2, "point": [3.0, 4.0]}],
  "dimensions": [{"id": 3, "type": "DCM_DISTANCE", "value": 5.0, "geometry": [1, 2]}],
  "variables": [{"id": 4, "dimension": 3, "value": 5.0}],
  "equations": [{"id": 5, "constant": -7.0, "terms": [{"id": 6, "node": 4, "coefficient": 1.0}]}],
  "steps": [
    {"op": "add", "id": 1},
    {"op": "add", "id": 2},
    {"op": "add", "id": 3},
    {"op": "fix", "id": 1},
    {"op": "add", "id": 4},
    {"op": "add", "id": 5},
    {"op": "add", "id": 6},
    {"op": "backdoor", "function": "_Z35DCM2_get_equation_implicit_rigidityP11DCM2_e_node", "args": [{"node": 5}]},
    {"op": "backdoor", "function": "_Z32DCM2_get_jiggled_compute_outcomeP11DCM2_g_node", "args": [{"node": 2}]},
    {"op": "backdoor", "function": "_ZN21DCM2_idim_sys_manager25enquire_dcm_pgm_interfaceEv"},
    {"op": "backdoor", "function": "_Z16DCM2_enable_itf2P21DCM2_idim_sys_manager"},
    {"op": "cpp_object", "class": "rigidity", "node": 2},
    {"op": "re_evaluate"},
    {"op": "cpp_object", "class": "rigidity", "node": 1},
    {"op": "backdoor", "function": "_Z35DCM2_get_equation_implicit_rigidityP11DCM2_e_node", "args": [{"node": 5}]},
    {"op": "backdoor", "function": "_Z32DCM2_get_jiggled_compute_outcomeP11DCM2_g_node", "args": [{"node": 2}]},
    {"op": "backdoor", "function": "_Z32DCM2_get_jiggled_compute_outcomeP11DCM2_g_node", "args": [{"node": 1}]},
    {"op": "status", "id": 5}
  ]
}"#;

/// The dormant state of task C.1fm: an isolated point becomes dormant before a solve and after it, leaves the dormant
/// state, and is dormant again at the delete of the system. A d node gets the state 0.
const DORMANT_SCENARIO: &str = r#"{
  "name": "c1fm_dormant",
  "geometry": [
    {"id": 1, "point": [0.0, 0.0]},
    {"id": 2, "point": [3.0, 4.0]},
    {"id": 3, "point": [7.0, 1.0]}
  ],
  "dimensions": [{"id": 10, "type": "DCM_DISTANCE", "value": 4.0, "geometry": [1, 2]}],
  "steps": [
    {"op": "journal", "options": 1},
    {"op": "add_all"},
    {"op": "fix", "id": 1},
    {"op": "backdoor", "function": "_Z22DCM2_set_dormant_state13DCM_node_typePvi", "args": [{"node": 3}, {"int": 1}]},
    {"op": "backdoor", "function": "_Z23DCM2_get_part_g_of_nodeP9DCM2_nodePP11DCM2_g_nodePPv", "args": [{"node": 1}]},
    {"op": "backdoor", "function": "_Z17DCM2_my_partitionP11DCM2_g_nodePPPv", "args": [{"node": 3}]},
    {"op": "re_evaluate"},
    {"op": "status", "id": 3},
    {"op": "backdoor", "function": "_Z25DCM2_number_of_partitionsPv"},
    {"op": "backdoor", "function": "_Z22DCM2_set_dormant_state13DCM_node_typePvi", "args": [{"node": 10}, {"int": 0}]},
    {"op": "backdoor", "function": "_Z22DCM2_set_dormant_state13DCM_node_typePvi", "args": [{"node": 3}, {"int": 0}]},
    {"op": "re_evaluate"},
    {"op": "status", "id": 3},
    {"op": "backdoor", "function": "_Z22DCM2_set_dormant_state13DCM_node_typePvi", "args": [{"node": 3}, {"int": 1}]},
    {"op": "backdoor", "function": "_Z22DCM2_set_dormant_state13DCM_node_typePvi", "args": [{"node": 3}, {"int": 1}]},
    {"op": "re_evaluate"},
    {"op": "backdoor", "function": "_Z23DCM2_get_part_g_of_nodeP9DCM2_nodePP11DCM2_g_nodePPv", "args": [{"node": 3}]}
  ]
}"#;

/// Each scenario of the test, and a text that the first journal of the original must contain, or `None` for a
/// scenario with no journal (the backdoors of the partition lists and of the options write no journal line).
const SCENARIOS: [(&str, Option<&str>); 5] = [
    (DORMANT_SCENARIO, Some("DCM_G_NODE")),
    (SCENARIO, Some("ABORT_FROM_CREATE_CANDIDATE_DIM")),
    (LIST_SCENARIO, Some("DCM2_set_shuffle_partitions")),
    (PARTS_SCENARIO, None),
    (EQUATION_SCENARIO, None),
];

/// The exported backdoors of the drop-in `libdcu2d.so` give the log and the journals of the port. Cargo writes the
/// library of the dev-dependency `dcm-cpp` into the directory of this test program. Nextest runs each test in its own
/// process, thus this process loads only the drop-in library.
#[test]
fn the_drop_in_backdoors_agree_with_the_port() {
    let program = std::env::current_exe().expect("find the path of the test program");
    let path = program
        .parent()
        .expect("the test program is in a directory")
        .join("libdcu2d.so");
    let library = Library::open(&path).unwrap_or_else(|error| panic!("cannot open {}: {error}", path.display()));
    let api = DcmApi::load(&library).expect("load the C functions of the drop-in library");
    for (text, _) in SCENARIOS {
        let scenario = Scenario::from_json(text).expect("a correct scenario");
        let (log, journals) = Runner::with_library(&api, "libdcu2d.so (dcm-cpp)", &library)
            .stop_at_stubs()
            .run_journals(&scenario)
            .expect("run the scenario on the drop-in library");
        let name = &scenario.name;
        assert_eq!(
            log.errors().count(),
            0,
            "{name}: the log of the drop-in library has errors"
        );
        let port = PortRunner.run(&scenario).expect("run the scenario on the port");
        if let Some(difference) = first_difference(&port.log, &without_registration(&log)) {
            panic!("{name}: the drop-in library is different from the port:\n{difference}");
        }
        let normal = |texts: &[String]| texts.iter().map(|text| normal_form(text)).collect::<Vec<_>>();
        assert!(
            normal(&journals) == normal(&port.journals),
            "{name}: the journals of the drop-in library and of the port are different"
        );
    }
    // The process ends with the library open. A close of the library is not necessary, and it runs no Rust code.
    std::mem::forget(library);
}

/// The backdoors of the port give the log and the journal of the original.
#[test]
fn the_backdoors_agree_with_the_original() {
    let paths = Paths::from_environment().expect("read the paths of the original");
    if let Some(missing) = paths.first_missing() {
        eprintln!("the test stops with no error, because {} is missing", missing.display());
        return;
    }
    let oracle = acquire().expect("open the original").expect("the original is there");
    for (text, marker) in SCENARIOS {
        let scenario = Scenario::from_json(text).expect("a correct scenario");
        let name = &scenario.name;
        let port = PortRunner.run(&scenario).expect("run the scenario on the port");
        assert!(port.stop.is_none(), "{name}: the port stops: {:?}", port.stop);
        let (log, journals) = Runner::original(&oracle)
            .run_journals(&scenario)
            .expect("run the scenario on the original");
        assert_eq!(log.errors().count(), 0, "{name}: the log of the original has errors");
        if let Some(difference) = first_difference(&without_registration(&log), &port.log) {
            panic!("{name}: the port is different from the original:\n{difference}");
        }
        let theirs: Vec<String> = journals.iter().map(|text| normal_form(text)).collect();
        let ours: Vec<String> = port.journals.iter().map(|text| normal_form(text)).collect();
        assert_eq!(theirs.len(), ours.len(), "{name}: the number of journals");
        if let Some(marker) = marker {
            assert!(
                theirs
                    .first()
                    .is_some_and(|text| text.contains("Backdoor call") && text.contains(marker)),
                "{name}: the journal of the original has the lines of the backdoors"
            );
        }
        for (index, (theirs, ours)) in theirs.iter().zip(&ours).enumerate() {
            let line = theirs.lines().zip(ours.lines()).position(|(a, b)| a != b);
            assert!(
                line.is_none() && theirs.lines().count() == ours.lines().count(),
                "{name}: the journal {index} is different at the line {line:?}:\n{:?}\n{:?}",
                line.and_then(|n| theirs.lines().nth(n)),
                line.and_then(|n| ours.lines().nth(n))
            );
        }
    }
}
