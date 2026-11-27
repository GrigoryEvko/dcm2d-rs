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
//! | `EQUAL_SCALAR_STATUS` | 15 (removed) |
//! | `UNIFY_STATUSES` | 3 (removed) |
//! | `SPLIT_CHILD_STATUS` | 1 (removed) |
//! | [`PP_ALIGNMENT_FREE_STAGE`] | 6 |
//! | [`CHAIN_VARIABLE_SOLVED_STATUS`] | 4 |
//! | [`NOT_MEASURED`] | 24, then 20, then 22, then 24, then 25, then 29, then 14, then 5, then 0 |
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
//!
//! The slot 102 of an equal size (`DCM2_equal_scalar::set_solved_status`, 0xb4be10, task X.6, part d) removed the 15
//! rows of the equal size g node of `b4_comsol`, `b4_equal_distance`, `b4e_comsol_equal_lengths`,
//! `b4e_comsol_shared_end`, and `j1_b4_journal`: the s status 12 (the port had 13), the status 10, and the
//! under-defined bits 0. The port had only the slot 102 of a geometry (0xb4b960), which does not change a node that is
//! not a geometry. The equal size compares the value of its scalar freedom in the present state and in the jiggled
//! state, thus the port keeps the five transforms of that scalar freedom (`dcm_core::model::scalar_freedom`). No new
//! row showed.
//!
//! The port of `unify_statuses_after_preprocessing` (0x6336a0, decompiled line 2290 of `prune_overconstrained`, task
//! X.6, part d) removed the 3 rows of a g node of the unknown list after the constraint balance (step 25) of
//! `p4_linear_pattern`, `p4_linear_pattern_numeric`, and `p4_pattern_2d`. The original gives each s node of ten lists
//! the s status of the higher rank of its slots 0 and 1 in its three slots. A solve writes the s statuses again, thus
//! only a constraint balance shows the difference. No new row showed.
//!
//! The 6 rows of the root lock bit 0x00800000 have the measured cause [`PP_ALIGNMENT_FREE_STAGE`], and the 4 rows of
//! the chain variable of `k6_chain_four` and `k6_square` have the measured cause [`CHAIN_VARIABLE_SOLVED_STATUS`].
//!
//! The split child of `make_split_child` (0x9c06d0, task X.6, part d) removed the row of the order of the unresolved
//! list after step 62 of `c8_over_defined_rectangle`. The node at the position 2 is the split child of the fixed point
//! 1 (the creation number 9). The reader of the port gave it the scenario id of its application pointer, and the
//! original gives no id to a node that the scenario did not add: `port_g_id` gives no id to that split child also.
//! Then the status of the child shows (the original 0, the port 3): `DCM2_g_node_data::set_output_status` (0x5de500)
//! of a node with a `DCM2_split_child_data` calls `DCM2_split_child_data::set_output_status` (0x9aef50), which gives
//! the status to the parent. No new row showed.

/// The suffix of the name of the variant with the query callbacks.
const QUERIES_SUFFIX: &str = "_with_queries";

/// The cause of a row that the task X.6 did not measure.
pub const NOT_MEASURED: &str = "the cause is not measured (task X.6)";

/// The cause of the root lock bit 0x00800000 in the data flags of a PARALLEL d node of the system dimension list
/// (task X.6, part d). The port has no `DCM2_pp_alignment_handler`.
///
/// Measured with `gdb` (watchpoints on the flag word +120 of the dimension data, and breakpoints in the handler):
///
/// - The writer is `DCM2_pp_alignment_handler::set_roots` (0x85c890): the branch of a d node with
///   `pp_alignment_type` sets the circle root (`set_circle_root(r, 1, 0)` at 0x85c9ab) from the alignment classes
///   (g node +164) of its two ends, and then the bit 0x800000 (0x85c9b4).
/// - The caller is `free_stage` (0x85de10), which `prune_overconstrained` (0x644410, decompiled line 1610) calls
///   after the type 41 loop. It runs only if the pp counter (global data +172) is not 0. It calls `do_free_bonds`
///   (0x85d6f0) and then `set_roots` on the lists +104, +144, +120, and +128, then `flag_OD_loops` (0x85cea0).
/// - The alignment classes come from `alignment_specified_stage` (0x85cca0, decompiled line 682, with `propagate`,
///   0x85c0c0) and from `do_free_bonds`, which sorts the d nodes (a quick sort with the seed 1234) and calls `add_one`
///   (0x85d390).
///
/// In `p4_linear_pattern`, `set_roots` sets the root 1 of the PARALLEL with the creation number 4 in each solve. In
/// `x2_comsol_mirror`, the first solve gives three hits (one of the type 5 and two of the type 4), and the second
/// solve also pushes two PARALLEL d nodes in `do_free_bonds`. `flag_OD_loops` gives no d node in the two scenarios.
/// The port of the handler is approximately 1000 decompiled lines (task X.6, open).
pub const PP_ALIGNMENT_FREE_STAGE: &str =
    "DCM2_pp_alignment_handler::free_stage (0x85de10) and set_roots (0x85c890) have no port (task X.6)";

/// The cause of the s status and the status of the chain variable g node (task X.6, part d): the port gives no
/// `set_solved_status` to the variable of a chain.
///
/// Measured with `gdb` in `k6_chain_four` (the same in each of the two solves): the variable with no application
/// pointer gets slot 102 of its class (`DCM2_variable_g_node::set_solved_status`, 0xb4bb30) with `at` = 5 (option
/// 17703 is 0). Its value is 4.7434164902525691 (0x4012f9422c23c47e) in the state 4 and 4.7445625392634092
/// (0x4012fa6e9a2fda2c) in the state 5, thus the difference 0.00115 is more than the tolerance 2.22e-12, and the s
/// status of the state 4 becomes 13 (the public status 11). +508 does not change (−1). In `k6_square`, the two values
/// are 3.0413812651491101 and 3.0435991259454154.
///
/// The port calls this slot only for a public variable (`is_public_variable`), and the generic slot 102 (0xb4b960)
/// does not change a node that is not a geometry. A fix needs the five transforms of the scalar freedom of the chain
/// variable (`VariableData` of `system::chain::variable` keeps one value) and the slots 239 (0xb7e220) and 243
/// (0xb7e280) of the chain variable, as the public variable has them (task X.6, open, in the files of the variable
/// task).
pub const CHAIN_VARIABLE_SOLVED_STATUS: &str =
    "the chain variable gets no DCM2_variable_g_node::set_solved_status (0xb4bb30) in the port (task X.6)";

/// The known state differences: the scenario name (with no suffix for the two variants), the text of the difference,
/// and the cause.
#[rustfmt::skip]
pub const KNOWN_STATE: &[(&str, &str, &str)] = &[
    ("k6_chain_four", "s_status after step 8, partition 0, list resolved, position 2, node 0: original [13, 11, 11], port [11, 11, 11]", CHAIN_VARIABLE_SOLVED_STATUS),
    ("k6_chain_four", "status after step 8, partition 0, list resolved, position 2, node 0: original 11, port 10", CHAIN_VARIABLE_SOLVED_STATUS),
    ("k6_square", "s_status after step 8, partition 0, list resolved, position 2, node 0: original [13, 11, 11], port [11, 11, 11]", CHAIN_VARIABLE_SOLVED_STATUS),
    ("k6_square", "status after step 8, partition 0, list resolved, position 2, node 0: original 11, port 10", CHAIN_VARIABLE_SOLVED_STATUS),
    ("p4_linear_pattern", "data_flags after step 14, partition 0, list system_dimensions, position 4, node 0: original 0x228000d0, port 0x220000d0", PP_ALIGNMENT_FREE_STAGE),
    ("p4_linear_pattern_numeric", "data_flags after step 14, partition 0, list system_dimensions, position 4, node 0: original 0x228000d0, port 0x220000d0", PP_ALIGNMENT_FREE_STAGE),
    ("x2_comsol_circles", "data_flags after step 215, partition 2, list system_dimensions, position 2, node 0: original 0x228000d0, port 0x220000d0", PP_ALIGNMENT_FREE_STAGE),
    ("x2_comsol_mirror", "data_flags after step 93, partition 1, list system_dimensions, position 2, node 0: original 0x228000d0, port 0x220000d0", PP_ALIGNMENT_FREE_STAGE),
    ("x2_comsol_pattern", "data_flags after step 114, partition 1, list system_dimensions, position 2, node 0: original 0x228000d0, port 0x220000d0", PP_ALIGNMENT_FREE_STAGE),
    ("x2_comsol_points", "data_flags after step 120, partition 5, list system_dimensions, position 2, node 0: original 0x228000d0, port 0x220000d0", PP_ALIGNMENT_FREE_STAGE),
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
    use super::{KNOWN_STATE, known_states};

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
        let Some(&(name, text, cause)) = KNOWN_STATE.first() else {
            return;
        };
        let plain: Vec<_> = known_states(name).collect();
        let queries: Vec<_> = known_states(&format!("{name}_with_queries")).collect();
        assert_eq!(plain, queries);
        assert_eq!(plain.len(), KNOWN_STATE.iter().filter(|row| row.0 == name).count());
        assert!(plain.contains(&(text, cause)));
    }
}
