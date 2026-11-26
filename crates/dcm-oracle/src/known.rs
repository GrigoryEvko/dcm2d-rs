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
/// `k3b_shared_fixed_line`: the partitions and the refresh agree (the part child of the fixed line, task K.3 part c).
/// The geometry of the part child is a plain `DCM2_geometry` with no cache, thus each value read in the solve of its
/// partition calls `line_point` or `line_direction` (`line_base_point` 0x5b71c0, `line_direction` 0x5b99e0). The port
/// reads a copy of the value of the parent, and it sends no callback. `r5b_comsol_statuses_mode` has the same
/// difference: the point 3 on the fixed line 1 and the angle of the line 2 to the line 1 are two groups. The two
/// scenarios `k3c_*` have the model of `k3b_shared_fixed_line`, thus the same first solve.
///
/// `k2c_shared_fixed_line` has the model of `r5b_comsol_statuses_mode`, and `k2c_between_fixed` has the model of
/// `k3c_between_fixed_line`, thus the same first solve. In the two `_before` scenarios, the constraint balance before
/// the first solve prepares the partition of the part child, and its reads give the same difference. The counts of
/// each balance agree with the original.
pub const KNOWN_DIFFERENCES: &[(&str, usize, &str)] = &[
    ("k2c_between_fixed", 64, "K.3"),
    ("k2c_between_fixed_with_queries", 72, "K.3"),
    ("k2c_between_fixed_before", 59, "K.3"),
    ("k2c_between_fixed_before_with_queries", 65, "K.3"),
    ("k2c_shared_fixed_line", 58, "K.3"),
    ("k2c_shared_fixed_line_with_queries", 64, "K.3"),
    ("k2c_shared_fixed_line_before", 55, "K.3"),
    ("k2c_shared_fixed_line_before_with_queries", 60, "K.3"),
    ("k3b_shared_fixed_line", 34, "K.3"),
    ("k3b_shared_fixed_line_with_queries", 42, "K.3"),
    ("r5b_comsol_statuses_mode", 58, "K.3"),
    ("r5b_comsol_statuses_mode_with_queries", 64, "K.3"),
    ("k3c_between_fixed_line", 64, "K.3"),
    ("k3c_between_fixed_line_with_queries", 72, "K.3"),
    ("k3c_erase_shared_group", 34, "K.3"),
    ("k3c_erase_shared_group_with_queries", 42, "K.3"),
    ("k3c_join_shared_line", 34, "K.3"),
    ("k3c_join_shared_line_with_queries", 42, "K.3"),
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
