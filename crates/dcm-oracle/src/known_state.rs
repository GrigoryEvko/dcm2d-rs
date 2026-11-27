//! The known differences between the node states of the port and of the original (task X.6), for `tests/state.rs`.
//!
//! `tests/state.rs` plays each scenario variant on the two libraries and compares the state of the nodes of each
//! partition after each step (refer to [`crate::state`]). It gives the first difference of each field kind. Each row
//! of this list is one of these differences, in the text form of [`crate::state::StateDifference`].
//!
//! A row with the name of a scenario file is for the two variants of the scenario: the plain variant and the variant
//! with the query callbacks. Measured: the two variants of each scenario have the same differences. A row with the
//! name of one variant (with the suffix `_with_queries`) is for that variant only.
//!
//! The test fails if a difference is new, if it moves, or if it goes away. Thus each fix also changes this list.
//!
//! The rows of 2026-11-27, by cause:
//!
//! | Cause | Rows |
//! |---|---|
//! | [`SYSTEM_STATUSES`] | 31 |
//! | [`PASSIVE_BONDS`] | 24 |
//! | [`VARIABLE_NUMBER`] | 14 |
//! | [`IMPLIED_COINCIDENCES`] | 13 |
//! | [`SYSTEM_RADII`] | 2 |
//! | [`NOT_MEASURED`] | 26 |
//!
//! The merge of the zero triangle rule of `strip_zero_triangles` (0xa288e0, task B.5, part x) removed the 8 rows of
//! the second COINCIDENT in `x2_comsol_model1`, `model2`, `polygon`, and `fillet`: the type 6 (the port had 4) and the
//! order of the system dimension list.
//!
//! The sign bit 0x20000000 of the constructor of the dimension data (0x383d00, task X.6, part b) removed the 105 rows
//! of the data flags. Then the first data flags difference of `p4_linear_pattern` and `p4_linear_pattern_numeric` is
//! the root lock bit 0x00800000 of a system d node.

/// The suffix of the name of the variant with the query callbacks.
const QUERIES_SUFFIX: &str = "_with_queries";

/// The cause of the s statuses [11, 1, 1] and [11, 11, 1] of a system d node. `System::end_of_resolve`
/// (`crates/dcm-core/src/system/plan.rs`, 0x637e30) does not call `set_statuses_from_current(true)` on the system
/// dimension list (+144), the equation list (+184), and the system equation list (+200): the decompiled lines 29,
/// 34, and 35. Measured with watchpoints in `x2_comsol_model3`: the call from `end_of_resolve` writes 11 into +76 and
/// +80 of the PARALLEL of `split_angular`, where the port has [11, 1, 1]. The rows [11, 11, 1] (in a drag state with
/// the slot 1) and the two equation lists come from the decompiled text, not from a measurement. The comparison does
/// not walk the equation lists.
pub const SYSTEM_STATUSES: &str = "end_of_resolve (0x637e30) of the port skips the system dimension list +144";

/// The cause of the s statuses [1, 1, 1] and of the status 3 (the original has 11) of a system d node between two
/// fixed geometries. The plain path of `DCM2_g_node::resolve` in the port (`crates/dcm-core/src/system/resolve.rs`)
/// walks `active_bonds(g)` after `passify_all_active(g)`, thus it gets no bond. The loop 0x90f514 to 0x90f55f walks
/// each bond of +168, and slot 29 `set_status(11)` acts on each d node with the mask 2 of +296. Measured with a
/// watchpoint in `k3b_point_on_fixed_circle`: the COINCIDENT of `add_point_curve_coincidents` gets the status 11 at
/// 0x90f547, and then `set_list_output_statuses` writes +216 = 11. The other rows have the same values. In the four
/// rows of `x2_comsol_fillet`, `model1`, `model2`, and `polygon`, the node is a COINCIDENT, and a probe of the port gave
/// [1, 1, 1] and the status 3 at the position of the row.
pub const PASSIVE_BONDS: &str = "the plain path of resolve (0x90f230) of the port skips the passive bonds";

/// The cause of the creation number of a public variable and of the creation counter of the g nodes (manager +36).
/// `System::set_creation_number` (`crates/dcm-core/src/system/edit.rs`, 0x5e46c0) gives no number to a node that is
/// not a geometry. The original gives a number to a variable g node, because its slot 310 (`variable_g`) is not null.
/// Measured with the getter of the original (slot 22, 0x5e5290) after the `add` of the variable.
pub const VARIABLE_NUMBER: &str = "set_creation_number (0x5e46c0) of the port skips a variable g node";

/// The cause of the creation counter of the v nodes (manager +40), and of each creation number after it.
/// `DCM2_add_implied_line_point_coincidences` (0x9f2340, line 804 of `prune_overconstrained`) makes a d node at
/// 0x9f527b, and the original erases it in the same call. The port gives `false` for the rule and makes no node.
/// Measured with a breakpoint at the return 0x9f5280 in `x2_comsol_model1`, `model2`, `model3`, `polygon`, `fillet`,
/// `l6_comsol_position`, `l6_oracle_position`, and `l6_two_adds`: the counter at each hit is the value of the original
/// in the row. In `x2_comsol_model3`, the node gets the number 14, and the PARALLEL of `split_angular` gets 15 at the
/// same address.
pub const IMPLIED_COINCIDENCES: &str = "the port has no d node of DCM2_add_implied_line_point_coincidences (0x9f2340)";

/// The cause of the status 0 (the original has 8 or 11) of the r node of a radius drag in the system radius list
/// (+152). `set_list_output_statuses_r` (`crates/dcm-core/src/system/statuses.rs`) walks only the radius list (+160).
/// Step 4 of `process_statuses` (0x6480f0, decompiled lines 215 to 240) walks +160 and then +152 with slot 43
/// (`set_output_status`). The port keeps the status 0 of the constructor. From the decompiled text and the measured
/// values, not with `gdb`.
pub const SYSTEM_RADII: &str = "process_statuses (0x6480f0) of the port skips the system radius list +152";

/// The cause of a row that the task X.6 did not measure.
pub const NOT_MEASURED: &str = "the cause is not measured (task X.6)";

/// The known state differences: the scenario name (with no suffix for the two variants), the text of the difference,
/// and the cause.
#[rustfmt::skip]
pub const KNOWN_STATE: &[(&str, &str, &str)] = &[
    ("b4_comsol", "s_status after step 9, partition 0, list resolved, position 2, node 0: original [12, 13, 11], port [13, 13, 11]", NOT_MEASURED),
    ("b4_comsol", "status after step 9, partition 0, list resolved, position 2, node 0: original 10, port 11", NOT_MEASURED),
    ("b4_comsol", "underdefined after step 9, partition 0, list resolved, position 2, node 0: original Some(0), port Some(-1)", NOT_MEASURED),
    ("b4_equal_distance", "s_status after step 3, partition 0, list resolved, position 3, node 0: original [12, 13, 11], port [13, 13, 11]", NOT_MEASURED),
    ("b4_equal_distance", "status after step 3, partition 0, list resolved, position 3, node 0: original 10, port 11", NOT_MEASURED),
    ("b4_equal_distance", "underdefined after step 3, partition 0, list resolved, position 3, node 0: original Some(0), port Some(-1)", NOT_MEASURED),
    ("b4_midpoint_lines", "s_status after step 2, partition 0, list system_dimensions, position 0, node 0: original [11, 11, 11], port [11, 1, 1]", SYSTEM_STATUSES),
    ("b4_midpoint_points", "s_status after step 2, partition 0, list system_dimensions, position 0, node 0: original [11, 11, 11], port [11, 1, 1]", SYSTEM_STATUSES),
    ("b4_symmetric_points", "s_status after step 2, partition 0, list system_dimensions, position 0, node 0: original [11, 11, 11], port [11, 1, 1]", SYSTEM_STATUSES),
    ("b4e_comsol_equal_lengths", "s_status after step 9, partition 0, list resolved, position 3, node 0: original [12, 13, 11], port [13, 13, 11]", NOT_MEASURED),
    ("b4e_comsol_equal_lengths", "status after step 9, partition 0, list resolved, position 3, node 0: original 10, port 11", NOT_MEASURED),
    ("b4e_comsol_equal_lengths", "underdefined after step 9, partition 0, list resolved, position 3, node 0: original Some(0), port Some(-1)", NOT_MEASURED),
    ("b4e_comsol_shared_end", "s_status after step 8, partition 1, list resolved, position 2, node 0: original [12, 13, 11], port [13, 13, 11]", NOT_MEASURED),
    ("b4e_comsol_shared_end", "status after step 8, partition 1, list resolved, position 2, node 0: original 10, port 11", NOT_MEASURED),
    ("b4e_comsol_shared_end", "underdefined after step 8, partition 1, list resolved, position 2, node 0: original Some(0), port Some(-1)", NOT_MEASURED),
    ("b4s_symmetric_lines", "s_status after step 8, partition 0, list system_dimensions, position 0, node 0: original [11, 11, 11], port [11, 1, 1]", SYSTEM_STATUSES),
    ("c8_angle_lines", "s_status after step 47, partition 0, list system_dimensions, position 0, node 0: original [11, 11, 11], port [11, 1, 1]", SYSTEM_STATUSES),
    ("c8_arc", "s_status after step 47, partition 0, list system_dimensions, position 0, node 0: original [11, 11, 11], port [11, 1, 1]", SYSTEM_STATUSES),
    ("c8_circle_tangent_lines", "s_status after step 36, partition 0, list system_dimensions, position 0, node 0: original [11, 11, 11], port [11, 1, 1]", SYSTEM_STATUSES),
    ("c8_fillet", "s_status after step 25, partition 0, list system_dimensions, position 0, node 0: original [11, 11, 11], port [11, 1, 1]", SYSTEM_STATUSES),
    ("c8_over_defined_rectangle", "order after step 62, partition 0, list unresolved, position 2, node 0: original 0, port 1", NOT_MEASURED),
    ("c8_over_defined_rectangle", "s_status after step 138, partition 0, list system_dimensions, position 0, node 0: original [11, 11, 11], port [11, 11, 1]", SYSTEM_STATUSES),
    ("c8_polygon", "s_status after step 87, partition 0, list system_dimensions, position 0, node 0: original [11, 11, 11], port [11, 11, 1]", SYSTEM_STATUSES),
    ("c8_radius_drag", "status after step 40, partition 0, list system_radii, position 0, node 0: original 11, port 0", SYSTEM_RADII),
    ("c8_rectangle", "s_status after step 85, partition 0, list system_dimensions, position 0, node 0: original [11, 11, 11], port [11, 11, 1]", SYSTEM_STATUSES),
    ("comsol_drag_failed", "status after step 30, partition 0, list system_radii, position 0, node 0: original 8, port 0", SYSTEM_RADII),
    ("e2_comsol", "creation_number after step 9, partition 0, list unknown, position 0, node 4: original 3, port 0", VARIABLE_NUMBER),
    ("e2_comsol", "geometry_counter after step 9: original 3, port 2", VARIABLE_NUMBER),
    ("e2_equation_g_node", "creation_number after step 5, partition 0, list unknown, position 0, node 2: original 4, port 0", VARIABLE_NUMBER),
    ("e2_equation_g_node", "geometry_counter after step 5: original 4, port 3", VARIABLE_NUMBER),
    ("e2_linear_two_variables", "creation_number after step 4, partition 0, list unknown, position 0, node 2: original 3, port 0", VARIABLE_NUMBER),
    ("e2_linear_two_variables", "geometry_counter after step 4: original 3, port 2", VARIABLE_NUMBER),
    ("e2_variable_distance", "creation_number after step 4, partition 0, list unknown, position 0, node 4: original 3, port 0", VARIABLE_NUMBER),
    ("e2_variable_distance", "geometry_counter after step 4: original 3, port 2", VARIABLE_NUMBER),
    ("g7g_circle_level_1_tangents", "s_status after step 3, partition 0, list system_dimensions, position 0, node 0: original [11, 11, 11], port [1, 1, 1]", PASSIVE_BONDS),
    ("g7g_circle_level_1_tangents", "status after step 3, partition 0, list system_dimensions, position 0, node 0: original 11, port 3", PASSIVE_BONDS),
    ("j1_b4_journal", "s_status after step 10, partition 0, list resolved, position 2, node 0: original [12, 13, 11], port [13, 13, 11]", NOT_MEASURED),
    ("j1_b4_journal", "status after step 10, partition 0, list resolved, position 2, node 0: original 10, port 11", NOT_MEASURED),
    ("j1_b4_journal", "underdefined after step 10, partition 0, list resolved, position 2, node 0: original Some(0), port Some(-1)", NOT_MEASURED),
    ("j3_c8_drag_journal", "s_status after step 12, partition 0, list system_dimensions, position 0, node 0: original [11, 11, 11], port [11, 1, 1]", SYSTEM_STATUSES),
    ("k2c_between_fixed", "s_status after step 4, partition 3, list system_dimensions, position 0, node 0: original [11, 11, 11], port [1, 1, 1]", PASSIVE_BONDS),
    ("k2c_between_fixed", "status after step 4, partition 3, list system_dimensions, position 0, node 0: original 11, port 3", PASSIVE_BONDS),
    ("k2c_between_fixed_before", "s_status after step 5, partition 3, list system_dimensions, position 0, node 0: original [11, 11, 11], port [1, 1, 1]", PASSIVE_BONDS),
    ("k2c_between_fixed_before", "status after step 5, partition 3, list system_dimensions, position 0, node 0: original 11, port 3", PASSIVE_BONDS),
    ("k3b_centre_order", "s_status after step 4, partition 0, list system_dimensions, position 0, node 0: original [11, 11, 11], port [11, 1, 1]", SYSTEM_STATUSES),
    ("k3b_point_at_fixed_centre", "s_status after step 3, partition 0, list system_dimensions, position 0, node 0: original [11, 11, 11], port [11, 1, 1]", SYSTEM_STATUSES),
    ("k3b_point_on_fixed_circle", "s_status after step 3, partition 0, list system_dimensions, position 0, node 0: original [11, 11, 11], port [1, 1, 1]", PASSIVE_BONDS),
    ("k3b_point_on_fixed_circle", "status after step 3, partition 0, list system_dimensions, position 0, node 0: original 11, port 3", PASSIVE_BONDS),
    ("k3b_tangent_circles", "s_status after step 3, partition 0, list system_dimensions, position 0, node 0: original [11, 11, 11], port [1, 1, 1]", PASSIVE_BONDS),
    ("k3b_tangent_circles", "status after step 3, partition 0, list system_dimensions, position 0, node 0: original 11, port 3", PASSIVE_BONDS),
    ("k3c_between_fixed_line", "s_status after step 4, partition 3, list system_dimensions, position 0, node 0: original [11, 11, 11], port [1, 1, 1]", PASSIVE_BONDS),
    ("k3c_between_fixed_line", "status after step 4, partition 3, list system_dimensions, position 0, node 0: original 11, port 3", PASSIVE_BONDS),
    ("k5_drag_line", "s_status after step 6, partition 0, list system_dimensions, position 0, node 0: original [11, 11, 11], port [11, 1, 1]", SYSTEM_STATUSES),
    ("k5_drag_line_comsol", "s_status after step 10, partition 0, list system_dimensions, position 0, node 0: original [11, 11, 11], port [11, 1, 1]", SYSTEM_STATUSES),
    ("k6_chain_four", "creation_number after step 8, partition 0, list resolved, position 2, node 0: original 5, port 0", NOT_MEASURED),
    ("k6_chain_four", "geometry_counter after step 8: original 5, port 4", NOT_MEASURED),
    ("k6_chain_four", "s_status after step 8, partition 0, list resolved, position 2, node 0: original [13, 11, 11], port [11, 11, 11]", NOT_MEASURED),
    ("k6_chain_four", "status after step 8, partition 0, list resolved, position 2, node 0: original 11, port 10", NOT_MEASURED),
    ("k6_square", "creation_number after step 8, partition 0, list resolved, position 2, node 0: original 6, port 0", NOT_MEASURED),
    ("k6_square", "geometry_counter after step 8: original 6, port 4", NOT_MEASURED),
    ("k6_square", "s_status after step 8, partition 0, list resolved, position 2, node 0: original [13, 11, 11], port [11, 11, 11]", NOT_MEASURED),
    ("k6_square", "status after step 8, partition 0, list resolved, position 2, node 0: original 11, port 10", NOT_MEASURED),
    ("l6_comsol_position", "node_counter after step 38: original 7, port 6", IMPLIED_COINCIDENCES),
    ("l6_oracle_position", "node_counter after step 23: original 7, port 6", IMPLIED_COINCIDENCES),
    ("l6_two_adds", "node_counter after step 37: original 8, port 7", IMPLIED_COINCIDENCES),
    ("lk_lock_direction_point", "s_status after step 13, partition 0, list system_dimensions, position 0, node 0: original [11, 11, 11], port [11, 1, 1]", SYSTEM_STATUSES),
    ("lk_lock_direction_sweep", "s_status after step 13, partition 0, list system_dimensions, position 0, node 0: original [11, 11, 11], port [11, 1, 1]", SYSTEM_STATUSES),
    ("lk_vertical", "s_status after step 13, partition 0, list system_dimensions, position 0, node 0: original [11, 11, 11], port [11, 1, 1]", SYSTEM_STATUSES),
    ("o4_angle_lines", "s_status after step 3, partition 0, list system_dimensions, position 0, node 0: original [11, 11, 11], port [1, 1, 1]", PASSIVE_BONDS),
    ("o4_angle_lines", "status after step 3, partition 0, list system_dimensions, position 0, node 0: original 11, port 3", PASSIVE_BONDS),
    ("o4_twelve_geometries", "s_status after step 3, partition 0, list system_dimensions, position 0, node 0: original [11, 11, 11], port [1, 1, 1]", PASSIVE_BONDS),
    ("o4_twelve_geometries", "status after step 3, partition 0, list system_dimensions, position 0, node 0: original 11, port 3", PASSIVE_BONDS),
    ("p4_circular_pattern", "s_status after step 14, partition 0, list system_dimensions, position 0, node 0: original [11, 11, 11], port [11, 1, 1]", SYSTEM_STATUSES),
    ("p4_linear_pattern", "data_flags after step 14, partition 0, list system_dimensions, position 4, node 0: original 0x228000d0, port 0x220000d0", NOT_MEASURED),
    ("p4_linear_pattern", "s_status after step 14, partition 0, list system_dimensions, position 0, node 0: original [11, 11, 11], port [1, 1, 1]", PASSIVE_BONDS),
    ("p4_linear_pattern", "status after step 14, partition 0, list system_dimensions, position 0, node 0: original 11, port 3", PASSIVE_BONDS),
    ("p4_linear_pattern_numeric", "data_flags after step 14, partition 0, list system_dimensions, position 4, node 0: original 0x228000d0, port 0x220000d0", NOT_MEASURED),
    ("p4_linear_pattern_numeric", "s_status after step 14, partition 0, list system_dimensions, position 1, node 0: original [11, 11, 11], port [11, 11, 1]", SYSTEM_STATUSES),
    ("p4_pattern_2d", "s_status after step 17, partition 0, list system_dimensions, position 0, node 0: original [11, 11, 11], port [11, 1, 1]", SYSTEM_STATUSES),
    ("r5b_point_defined", "s_status after step 3, partition 0, list system_dimensions, position 0, node 0: original [11, 11, 11], port [1, 1, 1]", PASSIVE_BONDS),
    ("r5b_point_defined", "status after step 3, partition 0, list system_dimensions, position 0, node 0: original 11, port 3", PASSIVE_BONDS),
    ("s5_add_d3_stub", "s_status after step 5, partition 0, list system_dimensions, position 0, node 0: original [11, 11, 11], port [11, 1, 1]", SYSTEM_STATUSES),
    ("vt_rectangle_sides", "s_status after step 40, partition 0, list system_dimensions, position 0, node 0: original [11, 11, 11], port [11, 1, 1]", SYSTEM_STATUSES),
    ("x1_accessors_equations", "creation_number after step 4, partition 0, list unknown, position 0, node 2: original 3, port 0", VARIABLE_NUMBER),
    ("x1_accessors_equations", "geometry_counter after step 4: original 3, port 2", VARIABLE_NUMBER),
    ("x1_satisfied_equations", "creation_number after step 5, partition 0, list unknown, position 0, node 2: original 4, port 0", VARIABLE_NUMBER),
    ("x1_satisfied_equations", "geometry_counter after step 5: original 4, port 3", VARIABLE_NUMBER),
    ("x1_walks_equations", "creation_number after step 5, partition 0, list unknown, position 0, node 2: original 4, port 0", VARIABLE_NUMBER),
    ("x1_walks_equations", "geometry_counter after step 5: original 4, port 3", VARIABLE_NUMBER),
    ("x1_walks_midpoint", "s_status after step 9, partition 0, list system_dimensions, position 0, node 0: original [11, 11, 11], port [11, 1, 1]", SYSTEM_STATUSES),
    ("x2_comsol_erase", "s_status after step 45, partition 1, list system_dimensions, position 0, node 0: original [11, 11, 11], port [11, 1, 1]", SYSTEM_STATUSES),
    ("x2_comsol_fillet", "creation_number after step 245, partition 2, list radii, position 0, node 36: original 20, port 18", IMPLIED_COINCIDENCES),
    ("x2_comsol_fillet", "node_counter after step 173: original 19, port 17", IMPLIED_COINCIDENCES),
    ("x2_comsol_fillet", "s_status after step 273, partition 1, list system_dimensions, position 0, node 0: original [11, 11, 11], port [11, 1, 1]", SYSTEM_STATUSES),
    ("x2_comsol_fillet", "status after step 273, partition 1, list system_dimensions, position 1, node 0: original 11, port 3", PASSIVE_BONDS),
    ("x2_comsol_model1", "creation_number after step 246, partition 3, list radii, position 0, node 27: original 14, port 13", IMPLIED_COINCIDENCES),
    ("x2_comsol_model1", "node_counter after step 127: original 13, port 12", IMPLIED_COINCIDENCES),
    ("x2_comsol_model1", "s_status after step 267, partition 2, list system_dimensions, position 0, node 0: original [11, 11, 11], port [11, 1, 1]", SYSTEM_STATUSES),
    ("x2_comsol_model1", "status after step 267, partition 2, list system_dimensions, position 1, node 0: original 11, port 3", PASSIVE_BONDS),
    ("x2_comsol_model2", "creation_number after step 120, partition 2, list radii, position 0, node 14: original 7, port 6", IMPLIED_COINCIDENCES),
    ("x2_comsol_model2", "node_counter after step 61: original 6, port 5", IMPLIED_COINCIDENCES),
    ("x2_comsol_model2", "s_status after step 135, partition 1, list system_dimensions, position 0, node 0: original [11, 11, 11], port [11, 1, 1]", SYSTEM_STATUSES),
    ("x2_comsol_model2", "status after step 135, partition 1, list system_dimensions, position 1, node 0: original 11, port 3", PASSIVE_BONDS),
    ("x2_comsol_model3", "creation_number after step 57, partition 0, list system_dimensions, position 0, node 0: original 15, port 14", IMPLIED_COINCIDENCES),
    ("x2_comsol_model3", "node_counter after step 57: original 15, port 14", IMPLIED_COINCIDENCES),
    ("x2_comsol_model3", "s_status after step 57, partition 0, list system_dimensions, position 0, node 0: original [11, 11, 11], port [11, 1, 1]", SYSTEM_STATUSES),
    ("x2_comsol_polygon", "creation_number after step 175, partition 1, list radii, position 0, node 26: original 15, port 13", IMPLIED_COINCIDENCES),
    ("x2_comsol_polygon", "node_counter after step 123: original 14, port 12", IMPLIED_COINCIDENCES),
    ("x2_comsol_polygon", "s_status after step 203, partition 0, list system_dimensions, position 0, node 0: original [11, 11, 11], port [11, 1, 1]", SYSTEM_STATUSES),
    ("x2_comsol_polygon", "status after step 203, partition 0, list system_dimensions, position 1, node 0: original 11, port 3", PASSIVE_BONDS),
];

/// Return the text and the cause of each known state difference of a scenario variant: the rows with the name of the
/// variant, and the rows with the name of its scenario file. O(n) in the length of the list.
pub fn known_states(variant: &str) -> impl Iterator<Item = (&'static str, &'static str)> + '_ {
    let base = variant.strip_suffix(QUERIES_SUFFIX).unwrap_or(variant);
    KNOWN_STATE
        .iter()
        .filter(move |(name, ..)| *name == variant || *name == base)
        .map(|&(_, text, cause)| (text, cause))
}

#[cfg(test)]
mod tests {
    use super::{KNOWN_STATE, NOT_MEASURED, known_states};

    #[test]
    fn each_row_is_unique_and_has_a_cause() {
        for (i, a) in KNOWN_STATE.iter().enumerate() {
            assert!(!a.2.is_empty(), "the row {a:?} has no cause");
            assert!(!KNOWN_STATE[i + 1..].contains(a), "the row {a:?} is not unique");
        }
        assert_eq!(known_states("a scenario with no row").count(), 0);
    }

    #[test]
    fn a_row_of_a_scenario_file_is_for_its_two_variants() {
        let plain: Vec<_> = known_states("b4_comsol").collect();
        let queries: Vec<_> = known_states("b4_comsol_with_queries").collect();
        assert_eq!(plain, queries);
        assert_eq!(plain.len(), 3);
        assert!(plain.contains(&(
            "status after step 9, partition 0, list resolved, position 2, node 0: original 10, port 11",
            NOT_MEASURED
        )));
    }
}
