//! The floors of the scenario tests: for each scenario variant, the minimum number of entries that the test of the
//! core compares (task O.6).
//!
//! The tests `tests/port.rs`, `tests/capi.rs`, and `tests/cpp.rs` compare the log of the port with the record of the
//! original. The comparison stops where the port stops. Thus, without a floor, a change that makes the port stop at a
//! previous step also passes. With a floor, the test fails if the number of compared entries is less than the floor.
//!
//! [`FLOORS`] gives the floors of the core (`tests/port.rs`). The log of `libdcm_capi.so` (`tests/capi.rs`) and the log
//! of the drop-in `libdcu2d.so` (`tests/cpp.rs`) have the registration entries before the entries of the core. Thus
//! their floor is the floor of the table plus [`REGISTRATION_ENTRIES`] (refer to [`library_floor`]). A scenario
//! variant with no row has the floor 0. A count that is more than the floor passes, because the floor is a minimum.
//!
//! Only the coordinator changes [`FLOORS`], after each merge into main, with the generator of `tests/port.rs`:
//!
//! ```text
//! DCM_ORACLE_FLOORS=1 cargo test -p dcm-oracle --test port write_the_floors -- --nocapture
//! ```
//!
//! The generator compares each scenario variant on the core again, and gives each row the maximum of the previous
//! floor and the new count. Thus it does not decrease a floor. A variant with a difference from its record gives no
//! count, thus its row does not change. The generator writes the rows sorted by name, and it prints each row that it
//! increased. It does not remove a row. To remove the row of a removed scenario, change the table by hand.
//!
//! The count of `tests/port.rs` does not include an unfinished run of identical entries at the end of the log of a
//! port that stopped, because the comparison cannot know if the port gives the same number of them. When the rule
//! that counts the entries changes, `DCM_ORACLE_FLOORS=exact` writes each count exactly, and a floor can decrease
//! (refer to [`reset`]). The change to this rule on 2026-11-27 decreased 28 rows: for example `x2_comsol_mirror` from
//! 818 to 478, because its last 340 entries were in an unfinished run of `abort_dcm` callbacks.
//!
//! # The reach
//!
//! The honest count cannot see a port that stops earlier inside the same unfinished run. On 2026-11-28 a new named
//! stop made `x2_comsol_pattern` stop at the abort 3926 in place of 4327, inside the same run of step 1219, and its
//! count stayed at 6922. Thus [`REACH`] gives, for each scenario variant with no known difference, the minimum length
//! of the log of the port, with the unfinished run. Each entry of that run agrees with the record, thus a shorter log
//! means that the port stops earlier. `tests/port.rs` checks both tables (refer to [`reach`] and [`check_reach`]), and
//! the generator writes both. An intentional earlier stop, for example a new named stop of a silent pass, needs
//! `DCM_ORACLE_FLOORS=exact`, so that the change is a decision and not a side effect.

use std::collections::BTreeMap;

use crate::known::REGISTRATION_ENTRIES;

/// The floors of the core: the name of a scenario variant (with the suffix of the variant) and the minimum number of
/// entries that `tests/port.rs` compares.
///
/// The generator of `tests/port.rs` writes the rows, sorted by name, with each name one time. Refer to the module
/// documentation.
pub const FLOORS: &[(&str, usize)] = &[
    ("b3_cad_centre_defined_ellipse", 139),
    ("b3_cad_centre_defined_ellipse_with_queries", 156),
    ("b3_cad_concentric_ellipse", 106),
    ("b3_cad_concentric_ellipse_with_queries", 114),
    ("b3_comsol_replace_spline", 400),
    ("b3_comsol_replace_spline_with_queries", 400),
    ("b3_comsol_spline", 825),
    ("b3_comsol_spline_with_queries", 825),
    ("b3_ellipse_point_radii", 409),
    ("b3_ellipse_point_radii_with_queries", 409),
    ("b3_point_ellipse_distance", 388),
    ("b3_point_ellipse_distance_with_queries", 388),
    ("b3_spline_point", 383),
    ("b3_spline_point_with_queries", 383),
    ("b4_comsol", 1281),
    ("b4_comsol_with_queries", 1290),
    ("b4_equal_distance", 74),
    ("b4_equal_distance_with_queries", 78),
    ("b4_equal_radius", 87),
    ("b4_equal_radius_with_queries", 93),
    ("b4_midpoint_lines", 67),
    ("b4_midpoint_lines_with_queries", 69),
    ("b4_midpoint_points", 61),
    ("b4_midpoint_points_with_queries", 65),
    ("b4_symmetric_points", 64),
    ("b4_symmetric_points_with_queries", 68),
    ("b4e_comsol_equal_lengths", 88),
    ("b4e_comsol_equal_lengths_with_queries", 94),
    ("b4e_comsol_shared_end", 1173),
    ("b4e_comsol_shared_end_with_queries", 1182),
    ("b4s_symmetric_lines", 84),
    ("b4s_symmetric_lines_with_queries", 87),
    ("c8_angle_lines", 1873),
    ("c8_angle_lines_with_queries", 1873),
    ("c8_arc", 1517),
    ("c8_arc_with_queries", 1517),
    ("c8_circle_tangent_lines", 1127),
    ("c8_circle_tangent_lines_with_queries", 1127),
    ("c8_fillet", 1305),
    ("c8_fillet_with_queries", 1305),
    ("c8_over_defined", 1544),
    ("c8_over_defined_rectangle", 2104),
    ("c8_over_defined_rectangle_with_queries", 2104),
    ("c8_over_defined_with_queries", 1544),
    ("c8_point_line_distance", 1208),
    ("c8_point_line_distance_with_queries", 1208),
    ("c8_polygon", 2076),
    ("c8_polygon_with_queries", 2076),
    ("c8_radius_drag", 1175),
    ("c8_radius_drag_with_queries", 1175),
    ("c8_rectangle", 1756),
    ("c8_rectangle_with_queries", 1756),
    ("cb_autocon", 167),
    ("cb_autocon_with_queries", 173),
    ("cb_autodim", 109),
    ("cb_autodim_with_queries", 117),
    ("cb_bi_scalable_set", 67),
    ("cb_bi_scalable_set_with_queries", 75),
    ("cb_conic_changed", 71),
    ("cb_conic_changed_with_queries", 75),
    ("cb_conic_update", 45),
    ("cb_conic_update_answer", 73),
    ("cb_conic_update_answer_with_queries", 77),
    ("cb_conic_update_option_off", 47),
    ("cb_conic_update_option_off_with_queries", 51),
    ("cb_conic_update_with_queries", 49),
    ("cb_deduce", 199),
    ("cb_deduce_with_queries", 209),
    ("cb_distance_size", 56),
    ("cb_distance_size_with_queries", 62),
    ("cb_equal_derivative_alignment", 62),
    ("cb_equal_derivative_alignment_opposite", 62),
    ("cb_equal_derivative_alignment_opposite_with_queries", 62),
    ("cb_equal_derivative_alignment_with_queries", 62),
    ("cb_equal_distance_half_space", 84),
    ("cb_equal_distance_half_space_with_queries", 88),
    ("cb_inequalities", 59),
    ("cb_inequalities_with_queries", 62),
    ("cb_offset_ellipse", 76),
    ("cb_offset_ellipse_with_queries", 88),
    ("cb_offset_inside", 88),
    ("cb_offset_inside_with_queries", 92),
    ("cb_p_node_discon_side", 73),
    ("cb_p_node_discon_side_with_queries", 77),
    ("cb_parametric_closed", 263),
    ("cb_parametric_closed_with_queries", 267),
    ("cb_parametric_extensions", 172),
    ("cb_parametric_extensions_with_queries", 176),
    ("cb_parametric_open", 75),
    ("cb_parametric_open_with_queries", 81),
    ("cb_scalable_set", 26),
    ("cb_scalable_set_origin", 26),
    ("cb_scalable_set_origin_with_queries", 30),
    ("cb_scalable_set_with_queries", 30),
    ("cb_spline_status", 84),
    ("cb_spline_status_with_queries", 84),
    ("cb_splines", 384),
    ("cb_splines_with_queries", 384),
    ("cb_tasks", 88),
    ("cb_tasks_not_implemented", 76),
    ("cb_tasks_not_implemented_with_queries", 84),
    ("cb_tasks_reverse", 88),
    ("cb_tasks_reverse_with_queries", 96),
    ("cb_tasks_unregistered", 74),
    ("cb_tasks_unregistered_with_queries", 82),
    ("cb_tasks_with_queries", 96),
    ("cb_uni_scalable_set", 48),
    ("cb_uni_scalable_set_with_queries", 52),
    ("cb_variables", 57),
    ("cb_variables_angle", 39),
    ("cb_variables_angle_with_queries", 40),
    ("cb_variables_with_queries", 60),
    ("cb_winding_angle", 62),
    ("cb_winding_angle_with_queries", 64),
    ("cb_zero_diamond", 89),
    ("cb_zero_diamond_points", 90),
    ("cb_zero_diamond_points_with_queries", 94),
    ("cb_zero_diamond_with_queries", 93),
    ("comsol_drag", 969),
    ("comsol_drag_failed", 806),
    ("comsol_drag_failed_with_queries", 806),
    ("comsol_drag_long_move", 1041),
    ("comsol_drag_long_move_with_queries", 1057),
    ("comsol_drag_minimum_move", 995),
    ("comsol_drag_minimum_move_with_queries", 1011),
    ("comsol_drag_with_queries", 985),
    ("e2_comsol", 890),
    ("e2_comsol_with_queries", 894),
    ("e2_equal_parameter", 1191),
    ("e2_equal_parameter_no_curve", 1092),
    ("e2_equal_parameter_no_curve_with_queries", 1092),
    ("e2_equal_parameter_with_queries", 1191),
    ("e2_equation_g_node", 121),
    ("e2_equation_g_node_with_queries", 124),
    ("e2_linear_two_variables", 92),
    ("e2_linear_two_variables_with_queries", 95),
    ("e2_p_node_term", 687),
    ("e2_p_node_term_with_queries", 687),
    ("e2_variable_distance", 59),
    ("e2_variable_distance_with_queries", 62),
    ("g1_internal_equal_support_bond", 21520),
    ("g1_internal_equal_support_bond_with_queries", 21520),
    ("g1_radius_implied_distance", 890),
    ("g1_radius_implied_distance_with_queries", 890),
    ("g1_zero_triangle_class_test", 1125),
    ("g1_zero_triangle_class_test_with_queries", 1125),
    ("g7_comsol_arc", 872),
    ("g7_comsol_arc_with_queries", 872),
    ("g7_triangle_no_abort", 68),
    ("g7_triangle_no_abort_with_queries", 80),
    ("g7_two_points_directed_mode", 38),
    ("g7_two_points_directed_mode_with_queries", 42),
    ("g7_two_points_statuses_mode", 38),
    ("g7_two_points_statuses_mode_with_queries", 42),
    ("g7_two_points_worst_partial", 38),
    ("g7_two_points_worst_partial_with_queries", 42),
    ("g7g_circle_level_1_tangents", 104),
    ("g7g_circle_level_1_tangents_with_queries", 112),
    ("j1_b4_journal", 1283),
    ("j1_b4_journal_with_queries", 1292),
    ("j2_c8_options_journal", 729),
    ("j2_c8_options_journal_with_queries", 729),
    ("j3_c8_drag_journal", 1069),
    ("j3_c8_drag_journal_with_queries", 1069),
    ("j4_two_points_close", 40),
    ("j4_two_points_close_with_queries", 44),
    ("j5_xmit_points", 57),
    ("j5_xmit_points_with_queries", 67),
    ("j6_xmit_lines_circles", 85),
    ("j6_xmit_lines_circles_with_queries", 97),
    ("j7_comsol_variable_journal", 109),
    ("j7_comsol_variable_journal_with_queries", 109),
    ("k2_not_consistent", 100),
    ("k2_not_consistent_pre_jiggle", 102),
    ("k2_not_consistent_pre_jiggle_with_queries", 114),
    ("k2_not_consistent_single", 90),
    ("k2_not_consistent_single_with_queries", 102),
    ("k2_not_consistent_with_queries", 112),
    ("k2_over_defined_point", 122),
    ("k2_over_defined_point_with_queries", 138),
    ("k2c_between_fixed", 136),
    ("k2c_between_fixed_before", 172),
    ("k2c_between_fixed_before_with_queries", 184),
    ("k2c_between_fixed_with_queries", 144),
    ("k2c_comsol", 1444),
    ("k2c_comsol_before", 1366),
    ("k2c_comsol_before_with_queries", 1387),
    ("k2c_comsol_with_queries", 1465),
    ("k2c_over_defined", 109),
    ("k2c_over_defined_before", 123),
    ("k2c_over_defined_before_with_queries", 153),
    ("k2c_over_defined_with_queries", 129),
    ("k2c_shared_fixed_line", 131),
    ("k2c_shared_fixed_line_before", 167),
    ("k2c_shared_fixed_line_before_with_queries", 176),
    ("k2c_shared_fixed_line_with_queries", 137),
    ("k2c_under_defined", 81),
    ("k2c_under_defined_before", 92),
    ("k2c_under_defined_before_with_queries", 107),
    ("k2c_under_defined_with_queries", 91),
    ("k2c_well_defined", 56),
    ("k2c_well_defined_before", 61),
    ("k2c_well_defined_before_with_queries", 73),
    ("k2c_well_defined_with_queries", 64),
    ("k3b_centre_order", 74),
    ("k3b_centre_order_with_queries", 86),
    ("k3b_fixed_order", 115),
    ("k3b_fixed_order_with_queries", 121),
    ("k3b_point_at_fixed_centre", 70),
    ("k3b_point_at_fixed_centre_with_queries", 82),
    ("k3b_point_on_fixed_circle", 70),
    ("k3b_point_on_fixed_circle_with_queries", 82),
    ("k3b_radius_partitions", 89),
    ("k3b_radius_partitions_with_queries", 107),
    ("k3b_shared_fixed_line", 136),
    ("k3b_shared_fixed_line_with_queries", 148),
    ("k3b_tangent_circles", 74),
    ("k3b_tangent_circles_with_queries", 86),
    ("k3c_between_fixed_line", 179),
    ("k3c_between_fixed_line_with_queries", 191),
    ("k3c_erase_shared_group", 153),
    ("k3c_erase_shared_group_with_queries", 163),
    ("k3c_join_shared_line", 114),
    ("k3c_join_shared_line_with_queries", 136),
    ("k3d_shared_slanted_line", 136),
    ("k3d_shared_slanted_line_with_queries", 148),
    ("k3d_shared_vertical_line", 138),
    ("k3d_shared_vertical_line_with_queries", 150),
    ("k5_comsol_drag_no_abort", 116),
    ("k5_comsol_drag_no_abort_with_queries", 132),
    ("k5_drag_line", 120),
    ("k5_drag_line_comsol", 128),
    ("k5_drag_line_comsol_with_queries", 144),
    ("k5_drag_line_with_queries", 136),
    ("k5_drag_point", 113),
    ("k5_drag_point_comsol", 121),
    ("k5_drag_point_comsol_with_queries", 137),
    ("k5_drag_point_with_queries", 129),
    ("k5_undo_initial", 97),
    ("k5_undo_initial_with_queries", 105),
    ("k5_undo_previous", 109),
    ("k5_undo_previous_with_queries", 117),
    ("k5_undo_then_solve", 114),
    ("k5_undo_then_solve_with_queries", 122),
    ("k6_chain_four", 685),
    ("k6_chain_four_with_queries", 703),
    ("k6_components_and_free", 903),
    ("k6_components_and_free_with_queries", 911),
    ("k6_point_line_distance", 354),
    ("k6_point_line_distance_chain_only", 85),
    ("k6_point_line_distance_chain_only_with_queries", 97),
    ("k6_point_line_distance_with_queries", 362),
    ("k6_point_on_line", 534),
    ("k6_point_on_line_with_queries", 538),
    ("k6_r5_chain", 344),
    ("k6_r5_chain_with_queries", 352),
    ("k6_r5_star", 342),
    ("k6_r5_star_with_queries", 350),
    ("k6_square", 397),
    ("k6_square_with_queries", 413),
    ("k6_triangle", 353),
    ("k6_triangle_with_queries", 365),
    ("k6_two_points", 318),
    ("k6_two_points_with_queries", 322),
    ("k7_lines_and_circle_abort", 450),
    ("k7_lines_and_circle_abort_with_queries", 460),
    ("l6_add_circle_line", 1269),
    ("l6_add_circle_line_with_queries", 1269),
    ("l6_add_distance", 999),
    ("l6_add_distance_with_queries", 999),
    ("l6_add_free_point", 1016),
    ("l6_add_free_point_with_queries", 1016),
    ("l6_comsol_position", 1042),
    ("l6_comsol_position_with_queries", 1042),
    ("l6_grow_segment", 1064),
    ("l6_grow_segment_with_queries", 1064),
    ("l6_oracle_grow_segment", 221),
    ("l6_oracle_grow_segment_with_queries", 225),
    ("l6_oracle_position", 173),
    ("l6_oracle_position_with_queries", 177),
    ("l6_two_adds", 1252),
    ("l6_two_adds_with_queries", 1252),
    ("lines_and_circle", 251),
    ("lines_and_circle_with_queries", 298),
    ("lk_lock_direction_point", 696),
    ("lk_lock_direction_point_with_queries", 696),
    ("lk_lock_direction_sweep", 465),
    ("lk_lock_direction_sweep_with_queries", 465),
    ("lk_vertical", 707),
    ("lk_vertical_with_queries", 707),
    ("n3_angle_lines_numerical", 102),
    ("n3_angle_lines_numerical_free", 97),
    ("n3_angle_lines_numerical_free_with_queries", 107),
    ("n3_angle_lines_numerical_with_queries", 112),
    ("o4_angle_lines", 100),
    ("o4_angle_lines_with_queries", 110),
    ("o4_circle_circle_distance", 84),
    ("o4_circle_circle_distance_with_queries", 94),
    ("o4_concentric_radius", 83),
    ("o4_concentric_radius_with_queries", 95),
    ("o4_not_consistent", 94),
    ("o4_not_consistent_with_queries", 106),
    ("o4_point_line_distance", 83),
    ("o4_point_line_distance_with_queries", 95),
    ("o4_rectangle", 218),
    ("o4_rectangle_with_queries", 245),
    ("o4_tangent_circles", 108),
    ("o4_tangent_circles_with_queries", 118),
    ("o4_twelve_geometries", 304),
    ("o4_twelve_geometries_with_queries", 334),
    ("p4_circular_pattern", 719),
    ("p4_circular_pattern_with_queries", 721),
    ("p4_copy", 522),
    ("p4_copy_with_queries", 526),
    ("p4_linear_pattern", 1147),
    ("p4_linear_pattern_numeric", 1137),
    ("p4_linear_pattern_numeric_with_queries", 1140),
    ("p4_linear_pattern_with_queries", 1150),
    ("p4_pattern_2d", 828),
    ("p4_pattern_2d_with_queries", 832),
    ("p4_relative_transform", 91),
    ("p4_relative_transform_with_queries", 95),
    ("r5_chain", 63),
    ("r5_chain_swapped", 63),
    ("r5_chain_swapped_with_queries", 71),
    ("r5_chain_with_queries", 71),
    ("r5_circle_radius_tangent", 58),
    ("r5_circle_radius_tangent_with_queries", 62),
    ("r5_line_angle_distance", 70),
    ("r5_line_angle_distance_with_queries", 76),
    ("r5_point_two_distances", 64),
    ("r5_point_two_distances_with_queries", 72),
    ("r5_star", 63),
    ("r5_star_swapped", 63),
    ("r5_star_swapped_with_queries", 71),
    ("r5_star_with_queries", 71),
    ("r5b_circle_radius", 58),
    ("r5b_circle_radius_with_queries", 67),
    ("r5b_comsol_statuses_mode", 173),
    ("r5b_comsol_statuses_mode_with_queries", 182),
    ("r5b_concentric_free_radius", 69),
    ("r5b_concentric_free_radius_with_queries", 75),
    ("r5b_free_circle", 49),
    ("r5b_free_circle_with_queries", 55),
    ("r5b_free_partners", 55),
    ("r5b_free_partners_with_queries", 67),
    ("r5b_line_angle", 43),
    ("r5b_line_angle_with_queries", 46),
    ("r5b_point_defined", 59),
    ("r5b_point_defined_with_queries", 71),
    ("r5b_point_on_line", 66),
    ("r5b_point_on_line_with_queries", 72),
    ("r5b_status_repeat", 88),
    ("r5b_status_repeat_with_queries", 100),
    ("r5c_components_and_free", 80),
    ("r5c_components_and_free_with_queries", 88),
    ("r5c_merge_after_solve", 80),
    ("r5c_merge_after_solve_with_queries", 96),
    ("r5c_release_fixed", 77),
    ("r5c_release_fixed_with_queries", 87),
    ("r5c_shared_fixed", 55),
    ("r5c_shared_fixed_with_queries", 63),
    ("r5c_size_limit", 773),
    ("r5c_size_limit_with_queries", 873),
    ("s3_not_satisfied", 65),
    ("s3_not_satisfied_with_queries", 73),
    ("s5_add_d3_stub", 46),
    ("s5_add_d3_stub_with_queries", 50),
    ("s5_erase_comsol", 175),
    ("s5_erase_comsol_with_queries", 203),
    ("s5_erase_dimension", 114),
    ("s5_erase_dimension_with_queries", 128),
    ("s5_erase_fixed_point", 72),
    ("s5_erase_fixed_point_with_queries", 86),
    ("s5_erase_free_point", 67),
    ("s5_erase_free_point_with_queries", 71),
    ("s5_erase_line_with_dimensions", 118),
    ("s5_erase_line_with_dimensions_with_queries", 129),
    ("s5_erase_radius", 82),
    ("s5_erase_radius_with_queries", 93),
    ("t4_enquiries", 144),
    ("t4_enquiries_with_queries", 160),
    ("t4_freedoms", 127),
    ("t4_freedoms_with_queries", 139),
    ("t4_help_chirality", 188),
    ("t4_help_chirality_with_queries", 210),
    ("t4_move_chirality", 111),
    ("t4_move_chirality_with_queries", 127),
    ("t4_p_nodes", 74),
    ("t4_p_nodes_with_queries", 74),
    ("t4_patterns", 719),
    ("t4_patterns_with_queries", 722),
    ("t4_solve_forms", 252),
    ("t4_solve_forms_with_queries", 280),
    ("t4_solve_modes", 159),
    ("t4_solve_modes_with_queries", 179),
    ("two_points", 56),
    ("two_points_with_queries", 62),
    ("vt_rectangle_sides", 974),
    ("vt_rectangle_sides_with_queries", 974),
    ("x1_accessors", 176),
    ("x1_accessors_equations", 130),
    ("x1_accessors_equations_with_queries", 133),
    ("x1_accessors_incremental", 132),
    ("x1_accessors_incremental_with_queries", 146),
    ("x1_accessors_with_queries", 187),
    ("x1_enquiries", 293),
    ("x1_enquiries_with_queries", 319),
    ("x1_freeze_erase_all", 252),
    ("x1_freeze_erase_all_with_queries", 286),
    ("x1_labels_resets", 342),
    ("x1_labels_resets_with_queries", 382),
    ("x1_lists", 263),
    ("x1_lists_with_queries", 289),
    ("x1_satisfied", 316),
    ("x1_satisfied_equations", 172),
    ("x1_satisfied_equations_with_queries", 178),
    ("x1_satisfied_with_queries", 358),
    ("x1_singularity", 225),
    ("x1_singularity_with_queries", 255),
    ("x1_versions", 96),
    ("x1_versions_with_queries", 100),
    ("x1_walks", 288),
    ("x1_walks_equations", 228),
    ("x1_walks_equations_with_queries", 231),
    ("x1_walks_midpoint", 92),
    ("x1_walks_midpoint_with_queries", 96),
    ("x1_walks_with_queries", 314),
    ("x2_comsol_circles", 18448),
    ("x2_comsol_circles_with_queries", 18448),
    ("x2_comsol_erase", 2561),
    ("x2_comsol_erase_with_queries", 2561),
    ("x2_comsol_fillet", 10573),
    ("x2_comsol_fillet_sys1", 493),
    ("x2_comsol_fillet_sys1_with_queries", 493),
    ("x2_comsol_fillet_sys5", 440),
    ("x2_comsol_fillet_sys5_with_queries", 440),
    ("x2_comsol_fillet_with_queries", 10573),
    ("x2_comsol_measure", 412),
    ("x2_comsol_measure_with_queries", 412),
    ("x2_comsol_mirror", 14047),
    ("x2_comsol_mirror_with_queries", 14047),
    ("x2_comsol_model1", 6349),
    ("x2_comsol_model1_with_queries", 6349),
    ("x2_comsol_model2", 4841),
    ("x2_comsol_model2_sys1", 1017),
    ("x2_comsol_model2_sys1_with_queries", 1017),
    ("x2_comsol_model2_with_queries", 4841),
    ("x2_comsol_model3", 1149),
    ("x2_comsol_model3_with_queries", 1149),
    ("x2_comsol_params", 2429),
    ("x2_comsol_params_with_queries", 2429),
    ("x2_comsol_pattern", 15833),
    ("x2_comsol_pattern_with_queries", 15833),
    ("x2_comsol_points", 10141),
    ("x2_comsol_points_with_queries", 10141),
    ("x2_comsol_polygon", 6161),
    ("x2_comsol_polygon_with_queries", 6161),
    ("x2_comsol_spline", 4352),
    ("x2_comsol_spline_with_queries", 4352),
    ("x2_fixed_direction", 38),
    ("x2_fixed_direction_with_queries", 38),
    ("x2_xy_distances", 1025),
    ("x2_xy_distances_with_queries", 1025),
];

/// The reach of the core: the name of a scenario variant with no known difference, and the minimum length of the log
/// of the port in `tests/port.rs`, with an unfinished run of identical entries at its end. Refer to the module
/// documentation.
///
/// The generator of `tests/port.rs` writes the rows, sorted by name, with each name one time.
pub const REACH: &[(&str, usize)] = &[
    ("b3_cad_centre_defined_ellipse", 139),
    ("b3_cad_centre_defined_ellipse_with_queries", 156),
    ("b3_cad_concentric_ellipse", 106),
    ("b3_cad_concentric_ellipse_with_queries", 114),
    ("b3_comsol_replace_spline", 400),
    ("b3_comsol_replace_spline_with_queries", 400),
    ("b3_comsol_spline", 825),
    ("b3_comsol_spline_with_queries", 825),
    ("b3_ellipse_point_radii", 409),
    ("b3_ellipse_point_radii_with_queries", 409),
    ("b3_point_ellipse_distance", 388),
    ("b3_point_ellipse_distance_with_queries", 388),
    ("b3_spline_point", 383),
    ("b3_spline_point_with_queries", 383),
    ("b4_comsol", 1281),
    ("b4_comsol_with_queries", 1290),
    ("b4_equal_distance", 74),
    ("b4_equal_distance_with_queries", 78),
    ("b4_equal_radius", 87),
    ("b4_equal_radius_with_queries", 93),
    ("b4_midpoint_lines", 67),
    ("b4_midpoint_lines_with_queries", 69),
    ("b4_midpoint_points", 61),
    ("b4_midpoint_points_with_queries", 65),
    ("b4_symmetric_points", 64),
    ("b4_symmetric_points_with_queries", 68),
    ("b4e_comsol_equal_lengths", 88),
    ("b4e_comsol_equal_lengths_with_queries", 94),
    ("b4e_comsol_shared_end", 1173),
    ("b4e_comsol_shared_end_with_queries", 1182),
    ("b4s_symmetric_lines", 84),
    ("b4s_symmetric_lines_with_queries", 87),
    ("c8_angle_lines", 1873),
    ("c8_angle_lines_with_queries", 1873),
    ("c8_arc", 1517),
    ("c8_arc_with_queries", 1517),
    ("c8_circle_tangent_lines", 1127),
    ("c8_circle_tangent_lines_with_queries", 1127),
    ("c8_fillet", 1305),
    ("c8_fillet_with_queries", 1305),
    ("c8_over_defined", 1544),
    ("c8_over_defined_rectangle", 2104),
    ("c8_over_defined_rectangle_with_queries", 2104),
    ("c8_over_defined_with_queries", 1544),
    ("c8_point_line_distance", 1208),
    ("c8_point_line_distance_with_queries", 1208),
    ("c8_polygon", 2076),
    ("c8_polygon_with_queries", 2076),
    ("c8_radius_drag", 1175),
    ("c8_radius_drag_with_queries", 1175),
    ("c8_rectangle", 1756),
    ("c8_rectangle_with_queries", 1756),
    ("cb_autocon", 167),
    ("cb_autocon_with_queries", 173),
    ("cb_autodim", 109),
    ("cb_autodim_with_queries", 117),
    ("cb_bi_scalable_set", 67),
    ("cb_bi_scalable_set_with_queries", 75),
    ("cb_conic_changed", 71),
    ("cb_conic_changed_with_queries", 75),
    ("cb_conic_update", 45),
    ("cb_conic_update_answer", 73),
    ("cb_conic_update_answer_with_queries", 77),
    ("cb_conic_update_option_off", 47),
    ("cb_conic_update_option_off_with_queries", 51),
    ("cb_conic_update_with_queries", 49),
    ("cb_deduce", 199),
    ("cb_deduce_with_queries", 209),
    ("cb_distance_size", 56),
    ("cb_distance_size_with_queries", 62),
    ("cb_equal_derivative_alignment", 62),
    ("cb_equal_derivative_alignment_opposite", 62),
    ("cb_equal_derivative_alignment_opposite_with_queries", 62),
    ("cb_equal_derivative_alignment_with_queries", 62),
    ("cb_equal_distance_half_space", 84),
    ("cb_equal_distance_half_space_with_queries", 88),
    ("cb_inequalities", 59),
    ("cb_inequalities_with_queries", 62),
    ("cb_offset_ellipse", 76),
    ("cb_offset_ellipse_with_queries", 88),
    ("cb_offset_inside", 88),
    ("cb_offset_inside_with_queries", 92),
    ("cb_p_node_discon_side", 73),
    ("cb_p_node_discon_side_with_queries", 77),
    ("cb_parametric_closed", 263),
    ("cb_parametric_closed_with_queries", 267),
    ("cb_parametric_extensions", 172),
    ("cb_parametric_extensions_with_queries", 176),
    ("cb_parametric_open", 75),
    ("cb_parametric_open_with_queries", 81),
    ("cb_scalable_set", 26),
    ("cb_scalable_set_origin", 26),
    ("cb_scalable_set_origin_with_queries", 30),
    ("cb_scalable_set_with_queries", 30),
    ("cb_spline_status", 84),
    ("cb_spline_status_with_queries", 84),
    ("cb_splines", 384),
    ("cb_splines_with_queries", 384),
    ("cb_tasks", 88),
    ("cb_tasks_not_implemented", 76),
    ("cb_tasks_not_implemented_with_queries", 84),
    ("cb_tasks_reverse", 88),
    ("cb_tasks_reverse_with_queries", 96),
    ("cb_tasks_unregistered", 74),
    ("cb_tasks_unregistered_with_queries", 82),
    ("cb_tasks_with_queries", 96),
    ("cb_uni_scalable_set", 48),
    ("cb_uni_scalable_set_with_queries", 52),
    ("cb_variables", 57),
    ("cb_variables_angle", 39),
    ("cb_variables_angle_with_queries", 40),
    ("cb_variables_with_queries", 60),
    ("cb_winding_angle", 62),
    ("cb_winding_angle_with_queries", 64),
    ("cb_zero_diamond", 89),
    ("cb_zero_diamond_points", 90),
    ("cb_zero_diamond_points_with_queries", 94),
    ("cb_zero_diamond_with_queries", 93),
    ("comsol_drag", 969),
    ("comsol_drag_failed", 806),
    ("comsol_drag_failed_with_queries", 806),
    ("comsol_drag_long_move", 1041),
    ("comsol_drag_long_move_with_queries", 1057),
    ("comsol_drag_minimum_move", 995),
    ("comsol_drag_minimum_move_with_queries", 1011),
    ("comsol_drag_with_queries", 985),
    ("e2_comsol", 890),
    ("e2_comsol_with_queries", 894),
    ("e2_equal_parameter", 1191),
    ("e2_equal_parameter_no_curve", 1092),
    ("e2_equal_parameter_no_curve_with_queries", 1092),
    ("e2_equal_parameter_with_queries", 1191),
    ("e2_equation_g_node", 121),
    ("e2_equation_g_node_with_queries", 124),
    ("e2_linear_two_variables", 92),
    ("e2_linear_two_variables_with_queries", 95),
    ("e2_p_node_term", 687),
    ("e2_p_node_term_with_queries", 687),
    ("e2_variable_distance", 59),
    ("e2_variable_distance_with_queries", 62),
    ("g1_internal_equal_support_bond", 21520),
    ("g1_internal_equal_support_bond_with_queries", 21520),
    ("g1_radius_implied_distance", 890),
    ("g1_radius_implied_distance_with_queries", 890),
    ("g1_zero_triangle_class_test", 1125),
    ("g1_zero_triangle_class_test_with_queries", 1125),
    ("g7_comsol_arc", 872),
    ("g7_comsol_arc_with_queries", 872),
    ("g7_triangle_no_abort", 68),
    ("g7_triangle_no_abort_with_queries", 80),
    ("g7_two_points_directed_mode", 38),
    ("g7_two_points_directed_mode_with_queries", 42),
    ("g7_two_points_statuses_mode", 38),
    ("g7_two_points_statuses_mode_with_queries", 42),
    ("g7_two_points_worst_partial", 38),
    ("g7_two_points_worst_partial_with_queries", 42),
    ("g7g_circle_level_1_tangents", 104),
    ("g7g_circle_level_1_tangents_with_queries", 112),
    ("j1_b4_journal", 1283),
    ("j1_b4_journal_with_queries", 1292),
    ("j2_c8_options_journal", 729),
    ("j2_c8_options_journal_with_queries", 729),
    ("j3_c8_drag_journal", 1069),
    ("j3_c8_drag_journal_with_queries", 1069),
    ("j4_two_points_close", 40),
    ("j4_two_points_close_with_queries", 44),
    ("j5_xmit_points", 57),
    ("j5_xmit_points_with_queries", 67),
    ("j6_xmit_lines_circles", 85),
    ("j6_xmit_lines_circles_with_queries", 97),
    ("j7_comsol_variable_journal", 109),
    ("j7_comsol_variable_journal_with_queries", 109),
    ("k2_not_consistent", 100),
    ("k2_not_consistent_pre_jiggle", 102),
    ("k2_not_consistent_pre_jiggle_with_queries", 114),
    ("k2_not_consistent_single", 90),
    ("k2_not_consistent_single_with_queries", 102),
    ("k2_not_consistent_with_queries", 112),
    ("k2_over_defined_point", 122),
    ("k2_over_defined_point_with_queries", 138),
    ("k2c_between_fixed", 136),
    ("k2c_between_fixed_before", 172),
    ("k2c_between_fixed_before_with_queries", 184),
    ("k2c_between_fixed_with_queries", 144),
    ("k2c_comsol", 1444),
    ("k2c_comsol_before", 1366),
    ("k2c_comsol_before_with_queries", 1387),
    ("k2c_comsol_with_queries", 1465),
    ("k2c_over_defined", 109),
    ("k2c_over_defined_before", 123),
    ("k2c_over_defined_before_with_queries", 153),
    ("k2c_over_defined_with_queries", 129),
    ("k2c_shared_fixed_line", 131),
    ("k2c_shared_fixed_line_before", 167),
    ("k2c_shared_fixed_line_before_with_queries", 176),
    ("k2c_shared_fixed_line_with_queries", 137),
    ("k2c_under_defined", 81),
    ("k2c_under_defined_before", 92),
    ("k2c_under_defined_before_with_queries", 107),
    ("k2c_under_defined_with_queries", 91),
    ("k2c_well_defined", 56),
    ("k2c_well_defined_before", 61),
    ("k2c_well_defined_before_with_queries", 73),
    ("k2c_well_defined_with_queries", 64),
    ("k3b_centre_order", 74),
    ("k3b_centre_order_with_queries", 86),
    ("k3b_fixed_order", 115),
    ("k3b_fixed_order_with_queries", 121),
    ("k3b_point_at_fixed_centre", 70),
    ("k3b_point_at_fixed_centre_with_queries", 82),
    ("k3b_point_on_fixed_circle", 70),
    ("k3b_point_on_fixed_circle_with_queries", 82),
    ("k3b_radius_partitions", 89),
    ("k3b_radius_partitions_with_queries", 107),
    ("k3b_shared_fixed_line", 136),
    ("k3b_shared_fixed_line_with_queries", 148),
    ("k3b_tangent_circles", 74),
    ("k3b_tangent_circles_with_queries", 86),
    ("k3c_between_fixed_line", 179),
    ("k3c_between_fixed_line_with_queries", 191),
    ("k3c_erase_shared_group", 153),
    ("k3c_erase_shared_group_with_queries", 163),
    ("k3c_join_shared_line", 114),
    ("k3c_join_shared_line_with_queries", 136),
    ("k3d_shared_slanted_line", 136),
    ("k3d_shared_slanted_line_with_queries", 148),
    ("k3d_shared_vertical_line", 138),
    ("k3d_shared_vertical_line_with_queries", 150),
    ("k5_comsol_drag_no_abort", 116),
    ("k5_comsol_drag_no_abort_with_queries", 132),
    ("k5_drag_line", 120),
    ("k5_drag_line_comsol", 128),
    ("k5_drag_line_comsol_with_queries", 144),
    ("k5_drag_line_with_queries", 136),
    ("k5_drag_point", 113),
    ("k5_drag_point_comsol", 121),
    ("k5_drag_point_comsol_with_queries", 137),
    ("k5_drag_point_with_queries", 129),
    ("k5_undo_initial", 97),
    ("k5_undo_initial_with_queries", 105),
    ("k5_undo_previous", 109),
    ("k5_undo_previous_with_queries", 117),
    ("k5_undo_then_solve", 114),
    ("k5_undo_then_solve_with_queries", 122),
    ("k6_chain_four", 685),
    ("k6_chain_four_with_queries", 703),
    ("k6_components_and_free", 903),
    ("k6_components_and_free_with_queries", 911),
    ("k6_point_line_distance", 354),
    ("k6_point_line_distance_chain_only", 85),
    ("k6_point_line_distance_chain_only_with_queries", 97),
    ("k6_point_line_distance_with_queries", 362),
    ("k6_point_on_line", 534),
    ("k6_point_on_line_with_queries", 538),
    ("k6_r5_chain", 344),
    ("k6_r5_chain_with_queries", 352),
    ("k6_r5_star", 342),
    ("k6_r5_star_with_queries", 350),
    ("k6_square", 397),
    ("k6_square_with_queries", 413),
    ("k6_triangle", 353),
    ("k6_triangle_with_queries", 365),
    ("k6_two_points", 318),
    ("k6_two_points_with_queries", 322),
    ("k7_lines_and_circle_abort", 450),
    ("k7_lines_and_circle_abort_with_queries", 460),
    ("l6_add_circle_line", 1269),
    ("l6_add_circle_line_with_queries", 1269),
    ("l6_add_distance", 999),
    ("l6_add_distance_with_queries", 999),
    ("l6_add_free_point", 1016),
    ("l6_add_free_point_with_queries", 1016),
    ("l6_comsol_position", 1042),
    ("l6_comsol_position_with_queries", 1042),
    ("l6_grow_segment", 1064),
    ("l6_grow_segment_with_queries", 1064),
    ("l6_oracle_grow_segment", 221),
    ("l6_oracle_grow_segment_with_queries", 225),
    ("l6_oracle_position", 173),
    ("l6_oracle_position_with_queries", 177),
    ("l6_two_adds", 1252),
    ("l6_two_adds_with_queries", 1252),
    ("lines_and_circle", 251),
    ("lines_and_circle_with_queries", 298),
    ("lk_lock_direction_point", 696),
    ("lk_lock_direction_point_with_queries", 696),
    ("lk_lock_direction_sweep", 465),
    ("lk_lock_direction_sweep_with_queries", 465),
    ("lk_vertical", 707),
    ("lk_vertical_with_queries", 707),
    ("n3_angle_lines_numerical", 102),
    ("n3_angle_lines_numerical_free", 97),
    ("n3_angle_lines_numerical_free_with_queries", 107),
    ("n3_angle_lines_numerical_with_queries", 112),
    ("o4_angle_lines", 100),
    ("o4_angle_lines_with_queries", 110),
    ("o4_circle_circle_distance", 84),
    ("o4_circle_circle_distance_with_queries", 94),
    ("o4_concentric_radius", 83),
    ("o4_concentric_radius_with_queries", 95),
    ("o4_not_consistent", 94),
    ("o4_not_consistent_with_queries", 106),
    ("o4_point_line_distance", 83),
    ("o4_point_line_distance_with_queries", 95),
    ("o4_rectangle", 218),
    ("o4_rectangle_with_queries", 245),
    ("o4_tangent_circles", 108),
    ("o4_tangent_circles_with_queries", 118),
    ("o4_twelve_geometries", 304),
    ("o4_twelve_geometries_with_queries", 334),
    ("p4_circular_pattern", 719),
    ("p4_circular_pattern_with_queries", 721),
    ("p4_copy", 522),
    ("p4_copy_with_queries", 526),
    ("p4_linear_pattern", 1147),
    ("p4_linear_pattern_numeric", 1137),
    ("p4_linear_pattern_numeric_with_queries", 1140),
    ("p4_linear_pattern_with_queries", 1150),
    ("p4_pattern_2d", 828),
    ("p4_pattern_2d_with_queries", 832),
    ("p4_relative_transform", 332),
    ("p4_relative_transform_with_queries", 336),
    ("r5_chain", 63),
    ("r5_chain_swapped", 63),
    ("r5_chain_swapped_with_queries", 71),
    ("r5_chain_with_queries", 71),
    ("r5_circle_radius_tangent", 58),
    ("r5_circle_radius_tangent_with_queries", 62),
    ("r5_line_angle_distance", 70),
    ("r5_line_angle_distance_with_queries", 76),
    ("r5_point_two_distances", 64),
    ("r5_point_two_distances_with_queries", 72),
    ("r5_star", 63),
    ("r5_star_swapped", 63),
    ("r5_star_swapped_with_queries", 71),
    ("r5_star_with_queries", 71),
    ("r5b_circle_radius", 58),
    ("r5b_circle_radius_with_queries", 67),
    ("r5b_comsol_statuses_mode", 173),
    ("r5b_comsol_statuses_mode_with_queries", 182),
    ("r5b_concentric_free_radius", 69),
    ("r5b_concentric_free_radius_with_queries", 75),
    ("r5b_free_circle", 49),
    ("r5b_free_circle_with_queries", 55),
    ("r5b_free_partners", 55),
    ("r5b_free_partners_with_queries", 67),
    ("r5b_line_angle", 43),
    ("r5b_line_angle_with_queries", 46),
    ("r5b_point_defined", 59),
    ("r5b_point_defined_with_queries", 71),
    ("r5b_point_on_line", 66),
    ("r5b_point_on_line_with_queries", 72),
    ("r5b_status_repeat", 88),
    ("r5b_status_repeat_with_queries", 100),
    ("r5c_components_and_free", 80),
    ("r5c_components_and_free_with_queries", 88),
    ("r5c_merge_after_solve", 80),
    ("r5c_merge_after_solve_with_queries", 96),
    ("r5c_release_fixed", 77),
    ("r5c_release_fixed_with_queries", 87),
    ("r5c_shared_fixed", 55),
    ("r5c_shared_fixed_with_queries", 63),
    ("r5c_size_limit", 773),
    ("r5c_size_limit_with_queries", 873),
    ("s3_not_satisfied", 65),
    ("s3_not_satisfied_with_queries", 73),
    ("s5_add_d3_stub", 46),
    ("s5_add_d3_stub_with_queries", 50),
    ("s5_erase_comsol", 175),
    ("s5_erase_comsol_with_queries", 203),
    ("s5_erase_dimension", 114),
    ("s5_erase_dimension_with_queries", 128),
    ("s5_erase_fixed_point", 72),
    ("s5_erase_fixed_point_with_queries", 86),
    ("s5_erase_free_point", 67),
    ("s5_erase_free_point_with_queries", 71),
    ("s5_erase_line_with_dimensions", 118),
    ("s5_erase_line_with_dimensions_with_queries", 129),
    ("s5_erase_radius", 82),
    ("s5_erase_radius_with_queries", 93),
    ("t4_enquiries", 144),
    ("t4_enquiries_with_queries", 160),
    ("t4_freedoms", 127),
    ("t4_freedoms_with_queries", 139),
    ("t4_help_chirality", 188),
    ("t4_help_chirality_with_queries", 210),
    ("t4_move_chirality", 111),
    ("t4_move_chirality_with_queries", 127),
    ("t4_p_nodes", 74),
    ("t4_p_nodes_with_queries", 74),
    ("t4_patterns", 719),
    ("t4_patterns_with_queries", 722),
    ("t4_solve_forms", 252),
    ("t4_solve_forms_with_queries", 280),
    ("t4_solve_modes", 159),
    ("t4_solve_modes_with_queries", 179),
    ("two_points", 56),
    ("two_points_with_queries", 62),
    ("vt_rectangle_sides", 974),
    ("vt_rectangle_sides_with_queries", 974),
    ("x1_accessors", 176),
    ("x1_accessors_equations", 130),
    ("x1_accessors_equations_with_queries", 133),
    ("x1_accessors_incremental", 132),
    ("x1_accessors_incremental_with_queries", 146),
    ("x1_accessors_with_queries", 187),
    ("x1_enquiries", 293),
    ("x1_enquiries_with_queries", 319),
    ("x1_freeze_erase_all", 252),
    ("x1_freeze_erase_all_with_queries", 286),
    ("x1_labels_resets", 342),
    ("x1_labels_resets_with_queries", 382),
    ("x1_lists", 263),
    ("x1_lists_with_queries", 289),
    ("x1_satisfied", 316),
    ("x1_satisfied_equations", 172),
    ("x1_satisfied_equations_with_queries", 178),
    ("x1_satisfied_with_queries", 358),
    ("x1_singularity", 225),
    ("x1_singularity_with_queries", 255),
    ("x1_versions", 96),
    ("x1_versions_with_queries", 100),
    ("x1_walks", 288),
    ("x1_walks_equations", 228),
    ("x1_walks_equations_with_queries", 231),
    ("x1_walks_midpoint", 92),
    ("x1_walks_midpoint_with_queries", 96),
    ("x1_walks_with_queries", 314),
    ("x2_comsol_circles", 18448),
    ("x2_comsol_circles_with_queries", 18448),
    ("x2_comsol_erase", 2561),
    ("x2_comsol_erase_with_queries", 2561),
    ("x2_comsol_fillet", 10573),
    ("x2_comsol_fillet_sys1", 493),
    ("x2_comsol_fillet_sys1_with_queries", 493),
    ("x2_comsol_fillet_sys5", 440),
    ("x2_comsol_fillet_sys5_with_queries", 440),
    ("x2_comsol_fillet_with_queries", 10573),
    ("x2_comsol_measure", 412),
    ("x2_comsol_measure_with_queries", 412),
    ("x2_comsol_mirror", 14047),
    ("x2_comsol_mirror_with_queries", 14047),
    ("x2_comsol_model1", 6349),
    ("x2_comsol_model1_with_queries", 6349),
    ("x2_comsol_model2", 4841),
    ("x2_comsol_model2_sys1", 1017),
    ("x2_comsol_model2_sys1_with_queries", 1017),
    ("x2_comsol_model2_with_queries", 4841),
    ("x2_comsol_model3", 1149),
    ("x2_comsol_model3_with_queries", 1149),
    ("x2_comsol_params", 2429),
    ("x2_comsol_params_with_queries", 2429),
    ("x2_comsol_pattern", 15964),
    ("x2_comsol_pattern_with_queries", 15964),
    ("x2_comsol_points", 10141),
    ("x2_comsol_points_with_queries", 10141),
    ("x2_comsol_polygon", 6161),
    ("x2_comsol_polygon_with_queries", 6161),
    ("x2_comsol_spline", 4364),
    ("x2_comsol_spline_with_queries", 4364),
    ("x2_fixed_direction", 38),
    ("x2_fixed_direction_with_queries", 38),
    ("x2_xy_distances", 1025),
    ("x2_xy_distances_with_queries", 1025),
];

/// The start of the line that starts the declaration of [`FLOORS`].
const DECLARATION: &str = "pub const FLOORS: &[(&str, usize)] = &[";

/// The start of the line that starts the declaration of [`REACH`].
const REACH_DECLARATION: &str = "pub const REACH: &[(&str, usize)] = &[";

/// The possible causes of a log that is shorter than its reach, in the message of [`check_reach`].
const REACH_CAUSES: &str = "a change made the port stop earlier inside an unfinished run of identical entries, or the \
                            reach is too high: refer to dcm_oracle::floors";

/// The line that ends the declaration of [`FLOORS`] if the table has rows.
const DECLARATION_END: &str = "];";

/// The possible causes of a count that is less than its floor, in the message of [`check`].
const CAUSES: &str = "a change made the port stop earlier, or the floor is too high: refer to dcm_oracle::floors";

/// Return the floor of a scenario variant in a table, or `None` if the table has no row for it. O(log n) in the rows,
/// because the rows are sorted by name.
fn row(table: &[(&str, usize)], scenario: &str) -> Option<usize> {
    table
        .binary_search_by(|&(name, _)| name.cmp(scenario))
        .ok()
        .map(|index| table[index].1)
}

/// Return the floor of a scenario variant on the core (`tests/port.rs`), or 0 if [`FLOORS`] has no row for it. O(log n)
/// in the rows.
#[must_use]
pub fn floor(scenario: &str) -> usize {
    row(FLOORS, scenario).unwrap_or(0)
}

/// Return the floor of a scenario variant through `libdcm_capi.so` or the drop-in `libdcu2d.so`. This floor is the floor
/// of the core plus [`REGISTRATION_ENTRIES`], or 0 if [`FLOORS`] has no row for it. O(log n) in the rows.
#[must_use]
pub fn library_floor(scenario: &str) -> usize {
    row(FLOORS, scenario).map_or(0, |floor| floor + REGISTRATION_ENTRIES)
}

/// Compare the number of compared entries of a scenario variant with its floor. `stop` tells where the port stopped, in
/// the words of the test.
///
/// # Errors
///
/// If `count` is less than `floor`, the error gives the scenario, the floor, the count, the stop, and the possible
/// causes.
pub fn check(scenario: &str, floor: usize, count: usize, stop: &str) -> Result<(), String> {
    if count >= floor {
        return Ok(());
    }
    Err(format!(
        "{scenario}: the test compared {count} entries, but the floor is {floor}. {stop}. Possible causes: {CAUSES}"
    ))
}

/// Return the reach of a scenario variant on the core (`tests/port.rs`), or 0 if [`REACH`] has no row for it. O(log n)
/// in the rows.
#[must_use]
pub fn reach(scenario: &str) -> usize {
    row(REACH, scenario).unwrap_or(0)
}

/// Compare the length of the log of the port of a scenario variant with its reach. `stop` tells where the port stopped,
/// in the words of the test.
///
/// # Errors
///
/// If `length` is less than `reach`, the error gives the scenario, the reach, the length, the stop, and the possible
/// causes.
pub fn check_reach(scenario: &str, reach: usize, length: usize, stop: &str) -> Result<(), String> {
    if length >= reach {
        return Ok(());
    }
    Err(format!(
        "{scenario}: the log of the port has {length} entries, but the reach is {reach}. {stop}. Possible causes: \
         {REACH_CAUSES}"
    ))
}

/// A row that the generator changed.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Change {
    /// The name of the scenario variant
    pub scenario: String,
    /// The floor in the previous table, or 0 if the previous table has no row for the variant
    pub previous: usize,
    /// The floor in the new table: the count of the present run
    pub new: usize,
}

/// Return the rows of a new table, and the rows that changed, sorted by name.
///
/// Each row of `previous` stays in the new table. For each count of `counts`, the new floor is the maximum of the
/// previous floor and the count. Thus the merge does not decrease a floor. O((n + m) log(n + m)) for n rows and m
/// counts.
#[must_use]
pub fn merge(previous: &[(&str, usize)], counts: &BTreeMap<String, usize>) -> (BTreeMap<String, usize>, Vec<Change>) {
    let mut rows: BTreeMap<String, usize> = BTreeMap::new();
    for &(name, floor) in previous {
        let kept = rows.entry(name.to_owned()).or_insert(floor);
        *kept = (*kept).max(floor);
    }
    let mut changes = Vec::new();
    for (name, &count) in counts {
        let floor = rows.get(name).copied().unwrap_or(0);
        if count > floor {
            changes.push(Change {
                scenario: name.clone(),
                previous: floor,
                new: count,
            });
            rows.insert(name.clone(), count);
        }
    }
    (rows, changes)
}

/// Return the rows of a new table in which each counted row gets its count exactly, and the rows that changed, sorted
/// by name.
///
/// Unlike [`merge`], this can decrease a floor. Use it only when the rule that counts the entries changes, for
/// example when the count stops excluding a kind of entry. A row with no count keeps its previous floor.
/// O((n + m) log(n + m)) for n rows and m counts.
#[must_use]
pub fn reset(previous: &[(&str, usize)], counts: &BTreeMap<String, usize>) -> (BTreeMap<String, usize>, Vec<Change>) {
    let mut rows: BTreeMap<String, usize> = previous.iter().map(|&(name, floor)| (name.to_owned(), floor)).collect();
    let mut changes = Vec::new();
    for (name, &count) in counts {
        let floor = rows.get(name).copied().unwrap_or(0);
        if count != floor {
            changes.push(Change {
                scenario: name.clone(),
                previous: floor,
                new: count,
            });
            rows.insert(name.clone(), count);
        }
    }
    (rows, changes)
}

/// Return `source` with a new declaration of [`FLOORS`] that has `rows`, sorted by name, with one row on each line.
/// The new declaration agrees with `cargo fmt`. O(n) in the length of `source` and of the rows.
///
/// # Errors
///
/// If no line of `source` starts with the declaration of [`FLOORS`], or if the declaration has no line `];`.
pub fn replace_table(source: &str, rows: &BTreeMap<String, usize>) -> Result<String, String> {
    replace_named_table(source, DECLARATION, rows)
}

/// Return `source` with a new declaration of [`REACH`] that has `rows`, in the form of [`replace_table`]. O(n) in the
/// length of `source` and of the rows.
///
/// # Errors
///
/// If no line of `source` starts with the declaration of [`REACH`], or if the declaration has no line `];`.
pub fn replace_reach_table(source: &str, rows: &BTreeMap<String, usize>) -> Result<String, String> {
    replace_named_table(source, REACH_DECLARATION, rows)
}

/// Return `source` with a new declaration that starts with `declaration` and has `rows`, sorted by name, with one row on
/// each line. O(n) in the length of `source` and of the rows.
///
/// # Errors
///
/// If no line of `source` starts with `declaration`, or if the declaration has no line `];`.
fn replace_named_table(source: &str, declaration: &str, rows: &BTreeMap<String, usize>) -> Result<String, String> {
    let lines: Vec<&str> = source.split_inclusive('\n').collect();
    let start = lines
        .iter()
        .position(|line| line.starts_with(declaration))
        .ok_or_else(|| format!("no line starts with `{declaration}`: write the declaration of the table again"))?;
    let end = if lines[start].trim_end() == format!("{declaration}{DECLARATION_END}") {
        start
    } else {
        lines[start + 1..]
            .iter()
            .position(|line| line.trim_end() == DECLARATION_END)
            .map(|offset| start + 1 + offset)
            .ok_or_else(|| {
                format!("the declaration `{declaration}` has no line `{DECLARATION_END}`: add it after the rows")
            })?
    };
    let text = if rows.is_empty() {
        format!("{declaration}{DECLARATION_END}\n")
    } else {
        let body: String = rows
            .iter()
            .map(|(name, floor)| format!("    ({name:?}, {floor}),\n"))
            .collect();
        format!("{declaration}\n{body}{DECLARATION_END}\n")
    };
    Ok([lines[..start].concat(), text, lines[end + 1..].concat()].concat())
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeMap;

    use super::{
        CAUSES, Change, DECLARATION, DECLARATION_END, FLOORS, REACH, REACH_CAUSES, REACH_DECLARATION,
        REGISTRATION_ENTRIES, check, check_reach, floor, library_floor, merge, reach, replace_reach_table,
        replace_table, reset, row,
    };

    /// A small table for the tests. It does not change when the generator writes [`FLOORS`] again.
    const TABLE: &[(&str, usize)] = &[("a_scenario", 40), ("a_scenario_with_queries", 42), ("b_scenario", 7)];

    /// Return a map of rows from a list.
    fn rows(list: &[(&str, usize)]) -> BTreeMap<String, usize> {
        list.iter().map(|&(name, floor)| (name.to_owned(), floor)).collect()
    }

    #[test]
    fn a_count_less_than_the_floor_fails_and_a_count_at_the_floor_or_more_passes() {
        let stop = "the port stopped at step 9 (add): the port panicked: no implementation";
        let message = check("a_scenario", 40, 39, stop).expect_err("39 is less than the floor 40");
        for part in ["a_scenario:", "39 entries", "the floor is 40", stop, CAUSES] {
            assert!(message.contains(part), "the message has no `{part}`: {message}");
        }
        assert!(CAUSES.starts_with("a change made the port stop earlier, or the floor is too high"));
        assert_eq!(check("a_scenario", 40, 40, stop), Ok(()));
        assert_eq!(check("a_scenario", 40, 41, "the port did all steps"), Ok(()));
    }

    #[test]
    fn a_scenario_with_no_row_has_the_floor_0() {
        assert_eq!(row(TABLE, "a_scenario"), Some(40));
        assert_eq!(row(TABLE, "a_scenario_with_queries"), Some(42));
        assert_eq!(row(TABLE, "b_scenario"), Some(7));
        assert_eq!(row(TABLE, "a"), None);
        assert_eq!(row(TABLE, "c_scenario"), None);
        assert_eq!(row(&[], "a_scenario"), None);
        assert_eq!(floor("no_such_scenario"), 0);
        assert_eq!(library_floor("no_such_scenario"), 0);
        assert_eq!(
            check(
                "no_such_scenario",
                floor("no_such_scenario"),
                0,
                "the port did all steps"
            ),
            Ok(())
        );
    }

    #[test]
    fn the_library_floor_is_the_core_floor_plus_the_registration_entries() {
        for &(name, floor_of_row) in FLOORS {
            assert_eq!(floor(name), floor_of_row, "{name}");
            assert_eq!(library_floor(name), floor_of_row + REGISTRATION_ENTRIES, "{name}");
        }
    }

    #[test]
    fn the_rows_are_sorted_by_name_and_each_name_occurs_one_time() {
        for pair in FLOORS.windows(2) {
            assert!(pair[0].0 < pair[1].0, "{} must be before {}", pair[1].0, pair[0].0);
        }
    }

    #[test]
    fn the_merge_keeps_the_maximum_and_never_decreases_a_floor() {
        let counts = rows(&[("a_scenario", 39), ("a_scenario_with_queries", 50), ("c_scenario", 12)]);
        let (new, changes) = merge(TABLE, &counts);
        assert_eq!(
            new,
            rows(&[
                ("a_scenario", 40),
                ("a_scenario_with_queries", 50),
                ("b_scenario", 7),
                ("c_scenario", 12),
            ])
        );
        assert_eq!(
            changes,
            [
                Change {
                    scenario: "a_scenario_with_queries".to_owned(),
                    previous: 42,
                    new: 50,
                },
                Change {
                    scenario: "c_scenario".to_owned(),
                    previous: 0,
                    new: 12,
                },
            ]
        );
        assert_eq!(merge(TABLE, &BTreeMap::new()), (rows(TABLE), Vec::new()));
    }

    #[test]
    fn the_reset_writes_each_count_exactly_and_keeps_the_rows_with_no_count() {
        let counts = rows(&[("a_scenario", 39), ("a_scenario_with_queries", 42), ("c_scenario", 12)]);
        let (new, changes) = reset(TABLE, &counts);
        assert_eq!(
            new,
            rows(&[
                ("a_scenario", 39),
                ("a_scenario_with_queries", 42),
                ("b_scenario", 7),
                ("c_scenario", 12),
            ])
        );
        assert_eq!(
            changes,
            [
                Change {
                    scenario: "a_scenario".to_owned(),
                    previous: 40,
                    new: 39,
                },
                Change {
                    scenario: "c_scenario".to_owned(),
                    previous: 0,
                    new: 12,
                },
            ]
        );
    }

    #[test]
    fn the_replacement_writes_one_row_on_each_line() {
        let empty = format!("//! Head\n\n/// The table\n{DECLARATION}{DECLARATION_END}\n\nfn tail() {{}}\n");
        let full = replace_table(&empty, &rows(&[("b_scenario", 7), ("a_scenario", 40)])).expect("replace the table");
        assert_eq!(
            full,
            format!(
                "//! Head\n\n/// The table\n{DECLARATION}\n    (\"a_scenario\", 40),\n    (\"b_scenario\", 7),\n\
                 {DECLARATION_END}\n\nfn tail() {{}}\n"
            )
        );
        assert_eq!(
            replace_table(&full, &rows(&[("b_scenario", 7), ("a_scenario", 40)])),
            Ok(full.clone())
        );
        assert_eq!(replace_table(&full, &BTreeMap::new()), Ok(empty));
        assert!(replace_table("fn tail() {}\n", &rows(TABLE)).is_err());
        assert!(replace_table(&format!("{DECLARATION}\n    (\"a\", 1),\n"), &rows(TABLE)).is_err());
    }

    #[test]
    fn this_file_holds_the_table_in_the_form_of_the_generator() {
        let source = include_str!("floors.rs");
        assert_eq!(replace_table(source, &rows(FLOORS)).as_deref(), Ok(source));
        assert_eq!(replace_reach_table(source, &rows(REACH)).as_deref(), Ok(source));
    }

    #[test]
    fn a_log_shorter_than_the_reach_fails_and_a_log_at_the_reach_or_longer_passes() {
        let stop = "the port stopped at step 1219 (re_evaluate): the port panicked: a zero triangle";
        let message = check_reach("a_scenario", 7439, 7038, stop).expect_err("7038 is less than the reach 7439");
        for part in ["a_scenario:", "7038 entries", "the reach is 7439", stop, REACH_CAUSES] {
            assert!(message.contains(part), "the message has no `{part}`: {message}");
        }
        assert_eq!(check_reach("a_scenario", 7439, 7439, stop), Ok(()));
        assert_eq!(check_reach("a_scenario", 7439, 7440, stop), Ok(()));
        assert_eq!(reach("no_such_scenario"), 0);
    }

    #[test]
    fn the_reach_rows_are_sorted_by_name_and_each_name_occurs_one_time() {
        for pair in REACH.windows(2) {
            assert!(pair[0].0 < pair[1].0, "{} must be before {}", pair[1].0, pair[0].0);
        }
    }

    #[test]
    fn the_reach_table_has_its_own_declaration() {
        let source = format!("{DECLARATION}{DECLARATION_END}\n{REACH_DECLARATION}{DECLARATION_END}\n");
        let written = replace_reach_table(&source, &rows(&[("a_scenario", 9)])).expect("replace the reach table");
        assert_eq!(
            written,
            format!(
                "{DECLARATION}{DECLARATION_END}\n{REACH_DECLARATION}\n    (\"a_scenario\", 9),\n{DECLARATION_END}\n"
            )
        );
        assert_eq!(
            replace_table(&written, &BTreeMap::new()).as_deref(),
            Ok(written.as_str())
        );
    }
}
