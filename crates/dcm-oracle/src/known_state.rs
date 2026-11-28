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
//! | `PP_ALIGNMENT_FREE_STAGE` | 6 (removed) |
//! | `CHAIN_VARIABLE_SOLVED_STATUS` | 4 (removed) |
//! | `IDENTITY_COUNT` | 16 (removed) |
//! | `VARIABLE_ORDER` | 2 (removed) |
//! | `DATA_ROOTS_RESET` | 6 (removed) |
//! | `EQUAL_DISTANCE_START_VALUE` | 8 (removed) |
//! | [`EQUAL_DISTANCE_EFFECTIVE_VALUE`] | 2 (removed) |
//! | [`SPLIT_MARKER_COMPUTE`] | 4 |
//! | [`EQUAL_DISTANCE_MEASURE`] | 2 (from `NOT_MEASURED`) |
//! | [`NOT_MEASURED`] | 24, then 20, then 22, then 24, then 25, then 29, then 14, then 5, then 0, then 6, then 2, then 0 |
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
//! The port of `DCM2_pp_alignment_handler` (task B.5, part v, the module `system::pp_alignment` of `dcm-core`)
//! removed the 6 rows of `PP_ALIGNMENT_FREE_STAGE`: the root lock bit 0x00800000 in the data flags of a PARALLEL d
//! node of the system dimension list of `p4_linear_pattern`, `p4_linear_pattern_numeric`, and `x2_comsol_circles`,
//! `mirror`, `pattern`, and `points` (original 0x228000d0, port 0x220000d0). The writer is `set_roots` (0x85c890,
//! the `or` at 0x85c9b4), which `free_stage` (0x85de10, decompiled line 1610 of `prune_overconstrained`) calls. The
//! alignment classes come from `alignment_specified_stage` (0x85cca0, line 682) and from `do_free_bonds` (0x85d6f0).
//! No new row showed.
//!
//! The scalar freedom of the chain variable (task B.2, part f) removed the 4 rows of `CHAIN_VARIABLE_SOLVED_STATUS`:
//! the s status 13 (the port had 11) and the status 11 (the port had 10) of the variable g node of the chain of
//! `k6_chain_four` and `k6_square`. The port gave the slot 102 of `DCM2_variable_g_node` (0xb4bb30) only to a public
//! variable, and the variable of a chain kept one value. The variable of a chain now keeps the five transforms of
//! its scalar freedom, and it gets the slots 102, 239 (0xb7e220), 243 (0xb7e280), and 244 (0xb7eb30) of its class.
//! Measured with `gdb` in `k6_chain_four`: the value 0x4012f9422c23c47e in the state 4 and 0x4012fa6e9a2fda2c in the
//! state 5 (`at` = 5) give 13, and the jiggle of the variable takes the numerator 2 of the jiggler. No new row showed.
//!
//! With these two merges, the list has no row.
//!
//! The split child of `make_split_child` (0x9c06d0, task X.6, part d) removed the row of the order of the unresolved
//! list after step 62 of `c8_over_defined_rectangle`. The node at the position 2 is the split child of the fixed point
//! 1 (the creation number 9). The reader of the port gave it the scenario id of its application pointer, and the
//! original gives no id to a node that the scenario did not add: `port_g_id` gives no id to that split child also.
//! Then the status of the child shows (the original 0, the port 3): `DCM2_g_node_data::set_output_status` (0x5de500)
//! of a node with a `DCM2_split_child_data` calls `DCM2_split_child_data::set_output_status` (0x9aef50), which gives
//! the status to the parent. No new row showed.
//!
//! The roots (+240, +244) of each d node and the classes (+144, +148, +152) of each g node (task X.6, part e) gave no
//! row of the roots and 18 rows of the classes. 16 rows of `IDENTITY_COUNT` were the identity class of the split child
//! of `split_angular` in `x2_comsol_circles`, `fillet`, `mirror`, `model1`, `model2`, `pattern`, `points`, and
//! `polygon`: the original 11, the port 12 in `x2_comsol_mirror`. The constructor of the child (0x35f1ad thru 0x35f1b6)
//! gives the counter +2508 of the partition after its increment. `prune_overconstrained` (0x644410, the decompiled line
//! 535, the store at 0x64488f) writes the result of its `prune_identity` into +2508, and the port did not. The port
//! writes it, and the 16 rows went away. The 2 rows of `VARIABLE_ORDER` stayed.
//!
//! The variable step of the order criterion (task X.6, part f) removed the 2 rows of `VARIABLE_ORDER`: the identity
//! class of the free variable 5 of `e2_comsol` (the original 4, the port 3). Step 6 of
//! `DCM2_g_node::dcm_order_criterion_calc` (0x5f49b0) puts the variable with the larger value first. Measured with
//! `gdb` in the first `order_dcm` (0x635cc0): the criterion reads the values 2.0 and 5.0 of the two variables (0x5f4bef
//! and 0x5f4c0a). The port gave no value, thus the creation numbers put the variable 5 first. No new row showed.
//!
//! The roots (+100, +104), the value (+48), the offset (+112), and the help objects (the dim ends +32 and +40) of the
//! dimension data of each v node gave 20 rows:
//!
//! - 6 rows of `DATA_ROOTS_RESET`: the roots of the DISTANCE 10 of `c8_over_defined_rectangle`, `c8_polygon`, and
//!   `c8_rectangle` (the original [0, 0], the port [2, 2]). Measured with `gdb` in `c8_rectangle`: a drag writes the
//!   roots 2 (`DCM2_r_p_pl` in the numeric subdiagram), and the `initialise_nodes` of the next `re_evaluate` writes 0
//!   with `DCM2_dimension_data::initialise(g2 byte +138, a1)` (0x384ae0, from `DCM2_v_node::initialise` at 0xb85ccf).
//!   The port did not do that first step in `System::initialise_d_node_with`. The port does it, and the 6 rows went
//!   away. No callback changed.
//! - 8 rows of `EQUAL_DISTANCE_START_VALUE` in `b4_comsol`, `b4e_comsol_equal_lengths`, `b4e_comsol_shared_end`,
//!   and `j1_b4_journal`: the value (+48) of the defining internal distance of an EQUAL_DISTANCE (the original a
//!   length, the port 0.0). Measured with a `gdb` watchpoint on the value in `b4_comsol`: `DCM2_d_node::activate`
//!   (0x414b30, from `initialise` in `make_eqd_and_merge`) measures each d node with a handler (+288) and gives it
//!   the measure with `DCM2_dimension_data::set_value` (0x3849a0). The port does it
//!   (`System::activate_internal_distance_value`), and the 8 rows went away.
//! - 2 rows of [`EQUAL_DISTANCE_EFFECTIVE_VALUE`] in `x2_comsol_polygon` after the step 362. The port of
//!   `DCM2_equal_distance_handler::effective_value` (0x46edb0, task B.4, part r) removed them: the loader of a bond
//!   writes the size into the internal distances (`System::load_into_bond_writes` of `dcm-core`). Then the port goes
//!   through the step 538, and the 4 rows of [`SPLIT_MARKER_COMPUTE`] show (2 for each variant).
//! - 2 rows of the value of `b4_equal_distance`: 4 less one unit in the last place in the original, and 4 in the
//!   port. The cause is measured (task B.4, part w): refer to [`EQUAL_DISTANCE_MEASURE`].
//! - 4 rows of the flag word +36 of the dim end of a help parameter in `b3_ellipse_point_radii` and
//!   `b3_point_ellipse_distance` (the original 3, the port 1). Measured with a `gdb` watchpoint on +36 of the dim end
//!   of the ellipse in `b3_ellipse_point_radii` (task X.6, part f): the `prepare` of the second `DCM_re_evaluate`
//!   calls `DCM2_d_node_list::inter_eq_current` (0x72e010), then `DCM2_v_node::inter_eq_current` (0xb86220) and
//!   `DCM2_dimension_data::inter_eq_current` (0x3861f0). `DCM2_dim_end::inter_eq_current` (0x3897e0) copies bit 0 of
//!   +36 into bit 1, and the word changes from 1 to 3. The port did not do the step of the dimension data. It does it
//!   (`dimension_data_inter_eq_current`), and the 4 rows went away. No new row showed.

/// The suffix of the name of the variant with the query callbacks.
const QUERIES_SUFFIX: &str = "_with_queries";

/// The cause of a row that the task X.6 did not measure.
pub const NOT_MEASURED: &str = "the cause is not measured (task X.6)";

/// The value (+48) of the defining internal distance of the EQUAL_DISTANCE 30 of `x2_comsol_polygon` after the step 362:
/// the original has the mean of the two lengths (the value of the equal size), and the port has the length of its
/// pair. Measured with a `gdb` watchpoint on the value: after `activate` (0x414b30) gives each internal distance its
/// length, `DCM2_equal_distance_handler::effective_value` (0x46edb0, from `DCM2_d_node::load_into_bond`) gives the two
/// the value of the equal size with `DCM2_dimension_data::set_value` (0x3849a0). Then `compute_size` (0x4803e0)
/// writes only the hes node that is not the defining one. The port's `load_into_bond` does not write the dimension
/// data, thus the defining d node keeps the length of `activate`.
///
/// The row of `x2_comsol_mirror` after the step 960 has the same cause (task B.4, part s): with a breakpoint on
/// `set_value`, the two writes of 0x3fe8000000000000 (0.75) come from 0x46eea1 in `effective_value` at the abort
/// count 3787, where the point cn 16 with the code 27 resolves. The port keeps the length 0.76 of `activate`.
pub const EQUAL_DISTANCE_EFFECTIVE_VALUE: &str = "the original gives the value of the equal size to an internal \
    distance in DCM2_equal_distance_handler::effective_value, and the port does not write it (task B.4)";

/// The s status and the under-defined bits of the node at the position 2 of the resolved list of `x2_comsol_polygon`
/// after the step 538. The port computes the split markers as plain nodes (refer to the rows of `x2_comsol_polygon`
/// in `dcm_oracle::known`), thus the compute of the step does not move the members of the split. The node is not
/// measured, thus the cause is probable.
pub const SPLIT_MARKER_COMPUTE: &str = "the port computes a split marker as a plain node: \
    DCM2_split_marker_g_node::compute (0x9b0740) and DCM2_two_point_marker::position_subdiagram (0x9b4000) come with \
    task B.5 (probable)";

/// The value (+48) of the internal distance of the pair (3, 4) of `b4_equal_distance` after the step 3: the original
/// 4 less one unit in the last place, the port 4. Measured with `gdb` (breakpoints on `DCM2_dimension_data::set_value`,
/// 0x3849a0): the step has two `compute_size` (0x4803e0) calls. The first measures 0x4010000000000000 in the two
/// libraries. The second measures the defining pair (1, 2) again, with the point 2 at (3.7943189993629596,
/// 1.2661529651164845) in the port. The original writes 0x400fffffffffffff, and the port writes 0x4010000000000000
/// (`dm_measured_value`). Then `effective_value` (0x46edb0) writes the same value again. The full count V of
/// `count_active` (task B.4, part w) gives the local solve of the point 2, with the same targets and residuals as the
/// original, and the row stays. The point of the original in the second measure is not measured. Thus the cause is
/// the measure (`DCM2_m_1d` through `DCM2_dm_distance`, 0x395570, probable) or one unit in the last place of the
/// point.
pub const EQUAL_DISTANCE_MEASURE: &str = "the second compute_size of the step writes one unit in the last place less \
    in the original: the measure DCM2_m_1d (probable) or the point of the measure (task B.4)";

/// The known state differences: the scenario name (with no suffix for the two variants), the text of the difference,
/// and the cause.
#[rustfmt::skip]
pub const KNOWN_STATE: &[(&str, &str, &str)] = &[
    ("x2_comsol_polygon", "s_status after step 538, partition 0, list resolved, position 2, node 0: original [12, 13, 11], port [13, 13, 11]", SPLIT_MARKER_COMPUTE),
    ("x2_comsol_polygon", "underdefined after step 538, partition 0, list resolved, position 2, node 0: original Some(0), port Some(16)", SPLIT_MARKER_COMPUTE),
    ("b4_equal_distance", "data_value after step 3, partition 0, list system_dimensions, position 0, node 0: original 0x400fffffffffffff, port 0x4010000000000000", EQUAL_DISTANCE_MEASURE),
    ("x2_comsol_mirror", "data_value after step 960, partition 0, list system_dimensions, position 44, node 0: original 0x3fe8000000000000, port 0x3fe851eb851eb852", EQUAL_DISTANCE_EFFECTIVE_VALUE),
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
