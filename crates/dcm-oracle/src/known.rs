//! The known differences between the port and the original, in one list for each test that compares a log with a
//! record.
//!
//! `tests/port.rs` plays the scenarios on the core, and `tests/capi.rs` plays them through `libdcm_capi.so`. The two
//! tests use this list, thus a difference that a fix removes or moves changes one place only. Each index is the index
//! of the first different entry in the log of the core. The log of the C library has the registration entries before
//! that entry: refer to [`capi_index`].
//!
//! The test fails if a difference moves or goes away, thus each fix also changes this list.

/// The known differences: the scenario name (with the suffix of the variant), the index of the first different entry
/// in the log of the core, and the task that removes the difference.
///
/// Task K.7 removed the 16 rows of the abort tests of `DCM_OP_ABORT_ON`: the rules of `prune_overconstrained`
/// (0x644410), `strip_zero_triangles` (0xa288e0), `find_all_diamonds` (0x37cfa0), and the last test of
/// `prepare_for_resolve` (0x64eaf0). The test `tests/abort.rs` compares the abort tests of each step of the first
/// solve.
///
/// Task B.5 removed the two rows of `o4_rectangle`. `DCM2_g_node::perpendicular` (0x48d0d0) of the port gave
/// `false`, but it reads the parallel classes (+148) of `partition_parallels`. The lines 1 and 3 have the classes c and
/// −c. Thus `set_propagation_transform` (0x2f9580) gives the point 5 the propagation transform of the fixed line 1,
/// and the transform of the point is a pure translation.
///
/// Task K.3 part d removed the 10 rows of `k3b_shared_fixed_line`, `r5b_comsol_statuses_mode`, and the three scenarios
/// `k3c_*`, and the 8 rows of the four scenarios `k2c_shared_fixed_line*` and `k2c_between_fixed*`. The geometry of a
/// part child is a plain `DCM2_geometry` with no cache, thus each value read in the solve of its partition calls
/// `line_point` or `line_direction` (`line_base_point` 0x5b71c0, `line_direction` 0x5b99e0).
/// `dcm_core::system::no_cache` sends these callbacks, and `tests/part_reads.rs` gives the call sites.
///
/// Task B.2 part b removed the two rows of `e2_linear_two_variables`. The refresh of `DCM_re_evaluate` reads the
/// equations in the sequence of the e node list. `add_v` and `add_e` put each new node into a new partition
/// (`next_idim_sys`, 0x6ac520). Each `add_v_to_e` merges the partition of the equation and of the variable (0x68fbd0),
/// and the merge into main puts the nodes at the tail of each list of main. Then `partition()` keeps the sequence
/// (`DCM2_e_node_list::move_partitioned`, 0x72f570). Thus the first equation is first.
///
/// Task B.4 part o removed the two rows of `p4_circular_pattern`. After `DCM_erase_r` of the step, the second solve has
/// no r node for the pattern node. The original then finds the value of the pattern from the positions of the points
/// (`DCM2_circular_pattern_node::initialise_value`, slot 373 at 0x7a3fe0, from `initialise_after_constraints`, slot
/// 197). Thus the point does not move, and the pattern node gets `g_status(10, 11)` and the under-defined bit 512.
///
/// The eight rows of `x2_comsol_model1`, `x2_comsol_model2`, `x2_comsol_polygon`, and `x2_comsol_fillet` are the abort
/// tests of `prune_overconstrained` (0x644410) in the first solve after the add of the horizontal line. The port gives
/// fewer `abort_dcm` callbacks than the original before the first `transform` (38 in `x2_comsol_model2`: the entry
/// 1563 of the record and the entry 1525 of the port). Measured with `gdb` in the four scenarios: in the original, the
/// static `strip_zero_triangles` (0xa288e0) of "d_fixed_ne" gives `true` (a rule of the COINCIDENT with no
/// application pointer in that list acts). Then the system dimension list has a second COINCIDENT with no application
/// pointer, and the rules of the prune run again. Thus the first prune of `x2_comsol_model2` has 222 abort tests, and
/// the port, which gives `false` for each rule, has 178. This rule is the primary measured cause: the resolve loop of
/// the solve also gives a different number of abort tests (9 and 8 in the original, 7 and 11 in the port, before and
/// after the first split), which can come from the second COINCIDENT. In `x2_comsol_model3`, the function gives
/// `false` before the first split, and the port does all steps with no difference. The split of the line (task G.7,
/// part c) comes after this prune. Before that task, the port stopped at the split, in the middle of the same
/// `abort_dcm` entries, thus no compare found the difference. The coordinator must confirm the task names of the rows.
///
/// The two rows of `vt_rectangle_sides` are the sequence of the `transform` callbacks of the first solve. The values
/// agree in bits, but the original sends the line 21 before the points 1 and 9. Measured with `gdb` in
/// `empty_unknown_list` (0x640260) before the first resolve: the unknown list of the original is (internal line, 21,
/// 7, 6, 4, 1, 9, internal line, 13, 2), and the list of the port is (internal line, 13, 2, 6, 4, 1, 9, internal line,
/// 21, 7). Thus the original resolves and splits the line 13 first, and the port the line 21. No split occurs before
/// this list. Before task G.7, part c, the port stopped at the first split.
pub const KNOWN_DIFFERENCES: &[(&str, usize, &str)] = &[
    (
        "vt_rectangle_sides",
        504,
        "X.5 (the sequence of the unknown list with two lock directions)",
    ),
    (
        "vt_rectangle_sides_with_queries",
        504,
        "X.5 (the sequence of the unknown list with two lock directions)",
    ),
    (
        "x2_comsol_fillet",
        2074,
        "K.7 (the zero triangle rules of strip_zero_triangles, 0xa288e0)",
    ),
    (
        "x2_comsol_fillet_with_queries",
        2074,
        "K.7 (the zero triangle rules of strip_zero_triangles, 0xa288e0)",
    ),
    (
        "x2_comsol_model1",
        2169,
        "K.7 (the zero triangle rules of strip_zero_triangles, 0xa288e0)",
    ),
    (
        "x2_comsol_model1_with_queries",
        2169,
        "K.7 (the zero triangle rules of strip_zero_triangles, 0xa288e0)",
    ),
    (
        "x2_comsol_model2",
        1525,
        "K.7 (the zero triangle rules of strip_zero_triangles, 0xa288e0)",
    ),
    (
        "x2_comsol_model2_with_queries",
        1525,
        "K.7 (the zero triangle rules of strip_zero_triangles, 0xa288e0)",
    ),
    (
        "x2_comsol_polygon",
        1643,
        "K.7 (the zero triangle rules of strip_zero_triangles, 0xa288e0)",
    ),
    (
        "x2_comsol_polygon_with_queries",
        1643,
        "K.7 (the zero triangle rules of strip_zero_triangles, 0xa288e0)",
    ),
];

/// The number of registration entries in a log of the C library: the call `DCM_register_frustum_functions` and its
/// return. The log of the core does not have them.
pub const REGISTRATION_ENTRIES: usize = 2;

/// The known difference of a scenario, or `None`. O(n) in the length of the list.
#[must_use]
pub fn known_difference(scenario: &str) -> Option<(usize, &'static str)> {
    KNOWN_DIFFERENCES
        .iter()
        .find(|(name, ..)| *name == scenario)
        .map(|&(_, index, task)| (index, task))
}

/// The index of a known difference in the log of the C library: the index in the log of the core, plus the
/// registration entries.
#[must_use]
pub const fn capi_index(index: usize) -> usize {
    index + REGISTRATION_ENTRIES
}

#[cfg(test)]
mod tests {
    use super::{capi_index, known_difference};

    #[test]
    fn a_known_difference_has_its_index_in_the_two_logs() {
        assert_eq!(known_difference("o4_rectangle"), None);
        assert_eq!(capi_index(101), 103);
        assert_eq!(known_difference("two_points"), None);
    }
}
