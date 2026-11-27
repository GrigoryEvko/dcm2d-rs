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
//! | `NOT_NEGATIVE` | 105 (removed) |
//! | `SYSTEM_STATUSES` | 31 (removed) |
//! | `PASSIVE_BONDS` | 24, then 28 (removed) |
//! | `VARIABLE_NUMBER` | 14 (removed) |
//! | `IMPLIED_COINCIDENCES` | 13, then 21 (removed) |
//! | `SYSTEM_RADII` | 2 (removed) |
//! | [`NOT_MEASURED`] | 24, then 20, then 22, then 24, then 25 |
//!
//! The merge of the zero triangle rule of `strip_zero_triangles` (0xa288e0, task B.5, part x) removed the 8 rows of
//! the second COINCIDENT in `x2_comsol_model1`, `model2`, `polygon`, and `fillet`: the type 6 (the port had 4) and the
//! order of the system dimension list.
//!
//! The merge of the COMSOL parameter dimensions (task K.6, part d) removed the 14 rows of `VARIABLE_NUMBER`: the
//! port of `set_creation_number` (0x5e46c0) gives a number to a variable g node (`System::set_variable_creation_number`).
//! It also removed the 4 rows of the creation number and the g counter of `k6_chain_four` and `k6_square`, which had no
//! measured cause: the chain node of these scenarios is a variable g node too.
//!
//! The port of the help vectors of `DCM2_dm_update_help_points` (0x395280, task G.7, part h) added 14 rows of
//! `x2_comsol_circles`, `mirror`, `pattern`, and `points`, because these scenarios go farther: 8 of
//! `IMPLIED_COINCIDENCES` (measured), and 4 of `SYSTEM_STATUSES` and 2 of `PASSIVE_BONDS`. The merge with the fixes of
//! task X.6, part b removed the 6 rows of the two fixed causes. Then 4 rows of the root lock bit 0x00800000 on a
//! system d node show in `x2_comsol_circles`, `mirror`, `pattern`, and `points` (original 0x228000d0, port
//! 0x220000d0), the same kind as the rows of `p4_linear_pattern`. The cause is not measured.
//!
//! The sign bit 0x20000000 of the constructor of the dimension data (0x383d00, task X.6, part b) removed the 105 rows
//! of `NOT_NEGATIVE`. Then the first data flags difference of `p4_linear_pattern` and `p4_linear_pattern_numeric` is
//! the root lock bit 0x00800000 of a system d node.
//!
//! The walk of the system radius list (+152) in step 4 of `process_statuses` (0x6480f0, the decompiled lines 215 to
//! 240) removed the 2 rows of `SYSTEM_RADII`: the status of the r node of a radius drag in `c8_radius_drag` and
//! `comsol_drag_failed`.
//!
//! The walk of the system dimension list (+144) and of the equation list (+184) in `end_of_resolve` (0x637e30, the
//! decompiled lines 29 and 34) removed the 31 rows of `SYSTEM_STATUSES`. Then 6 rows show, which the first s status
//! difference of each scenario hid: the COINCIDENT of `PASSIVE_BONDS` at the position 1 of the system dimension list
//! of `x2_comsol_fillet`, `model1`, `model2`, and `polygon`, and a g node of the unknown list after step 25 of
//! `p4_linear_pattern_numeric` and `p4_pattern_2d`.
//!
//! The walk of each bond of the list +168 (active or passive) in the plain path of `DCM2_g_node::resolve` (0x90f230,
//! the loop 0x90f514 to 0x90f55f) removed the 28 rows of `PASSIVE_BONDS`: the s statuses [1, 1, 1] and the status 3 of
//! a d node between two fixed geometries. Then the same g node of the unknown list shows in `p4_linear_pattern`.
//!
//! The port of `DCM2_add_implied_line_point_coincidences` (0x9f2340, task X.6, part c, the module
//! `graph_rules::implied_coincidences` of `dcm-core`) removed the 21 rows of `IMPLIED_COINCIDENCES`: the creation
//! counter of the v nodes (manager +40) and each creation number after it, because the rule makes and erases a d node
//! in each hit. No new row showed.

/// The suffix of the name of the variant with the query callbacks.
const QUERIES_SUFFIX: &str = "_with_queries";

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
    ("b4e_comsol_equal_lengths", "s_status after step 9, partition 0, list resolved, position 3, node 0: original [12, 13, 11], port [13, 13, 11]", NOT_MEASURED),
    ("b4e_comsol_equal_lengths", "status after step 9, partition 0, list resolved, position 3, node 0: original 10, port 11", NOT_MEASURED),
    ("b4e_comsol_equal_lengths", "underdefined after step 9, partition 0, list resolved, position 3, node 0: original Some(0), port Some(-1)", NOT_MEASURED),
    ("b4e_comsol_shared_end", "s_status after step 8, partition 1, list resolved, position 2, node 0: original [12, 13, 11], port [13, 13, 11]", NOT_MEASURED),
    ("b4e_comsol_shared_end", "status after step 8, partition 1, list resolved, position 2, node 0: original 10, port 11", NOT_MEASURED),
    ("b4e_comsol_shared_end", "underdefined after step 8, partition 1, list resolved, position 2, node 0: original Some(0), port Some(-1)", NOT_MEASURED),
    ("c8_over_defined_rectangle", "order after step 62, partition 0, list unresolved, position 2, node 0: original 0, port 1", NOT_MEASURED),
    ("j1_b4_journal", "s_status after step 10, partition 0, list resolved, position 2, node 0: original [12, 13, 11], port [13, 13, 11]", NOT_MEASURED),
    ("j1_b4_journal", "status after step 10, partition 0, list resolved, position 2, node 0: original 10, port 11", NOT_MEASURED),
    ("j1_b4_journal", "underdefined after step 10, partition 0, list resolved, position 2, node 0: original Some(0), port Some(-1)", NOT_MEASURED),
    ("k6_chain_four", "s_status after step 8, partition 0, list resolved, position 2, node 0: original [13, 11, 11], port [11, 11, 11]", NOT_MEASURED),
    ("k6_chain_four", "status after step 8, partition 0, list resolved, position 2, node 0: original 11, port 10", NOT_MEASURED),
    ("k6_square", "s_status after step 8, partition 0, list resolved, position 2, node 0: original [13, 11, 11], port [11, 11, 11]", NOT_MEASURED),
    ("k6_square", "status after step 8, partition 0, list resolved, position 2, node 0: original 11, port 10", NOT_MEASURED),
    ("p4_linear_pattern", "data_flags after step 14, partition 0, list system_dimensions, position 4, node 0: original 0x228000d0, port 0x220000d0", NOT_MEASURED),
    ("p4_linear_pattern", "s_status after step 25, partition 0, list unknown, position 0, node 3: original [13, 13, 13], port [12, 13, 11]", NOT_MEASURED),
    ("p4_linear_pattern_numeric", "data_flags after step 14, partition 0, list system_dimensions, position 4, node 0: original 0x228000d0, port 0x220000d0", NOT_MEASURED),
    ("p4_linear_pattern_numeric", "s_status after step 25, partition 0, list unknown, position 0, node 3: original [13, 13, 13], port [12, 13, 11]", NOT_MEASURED),
    ("p4_pattern_2d", "s_status after step 25, partition 0, list unknown, position 0, node 4: original [13, 13, 13], port [12, 13, 11]", NOT_MEASURED),
    ("x2_comsol_circles", "data_flags after step 215, partition 2, list system_dimensions, position 2, node 0: original 0x228000d0, port 0x220000d0", NOT_MEASURED),
    ("x2_comsol_mirror", "data_flags after step 93, partition 1, list system_dimensions, position 2, node 0: original 0x228000d0, port 0x220000d0", NOT_MEASURED),
    ("x2_comsol_pattern", "data_flags after step 114, partition 1, list system_dimensions, position 2, node 0: original 0x228000d0, port 0x220000d0", NOT_MEASURED),
    ("x2_comsol_points", "data_flags after step 120, partition 5, list system_dimensions, position 2, node 0: original 0x228000d0, port 0x220000d0", NOT_MEASURED),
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
