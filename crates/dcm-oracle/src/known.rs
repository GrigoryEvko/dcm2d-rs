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
/// Task B.2 part a added the two rows of `e2_linear_two_variables`. The refresh of `DCM_re_evaluate` reads the
/// equations in the sequence of the e node list. In the original, `add_v` and `add_e` put each new node into a new
/// partition (`next_idim_sys`, 0x6ac520). Each `add_v_to_e` with the variable of the distance merges the partition of
/// the equation into main (0x68fbd0), and the merge puts the nodes at the tail of the list of main. Then `partition()`
/// keeps the sequence (`DCM2_e_node_list::move_partitioned`, 0x72f570, measured with `gdb`). Thus the first equation
/// is first. The port puts each new e node at the head of the list of main, thus the newest equation is first.
///
/// Task B.4 part m added the two rows of `p4_circular_pattern`. After `DCM_erase_r` of the step, the second solve has
/// no r node for the pattern node. The original then finds the value of the pattern from the positions of the points
/// (`DCM2_circular_pattern_node::initialise_value`, slot 373 at 0x7a3fe0, from `initialise_after_constraints`, slot
/// 197). Thus the point does not move, and the pattern node gets `g_status(10, 11)` and the under-defined bit 512. The
/// port has no `initialise_value`: the value stays 0, and the point moves.
pub const KNOWN_DIFFERENCES: &[(&str, usize, &str)] = &[
    (
        "e2_linear_two_variables",
        50,
        "B.2: the partitions of add_v, add_e, and add_v_to_e, and the e nodes in partition()",
    ),
    (
        "e2_linear_two_variables_with_queries",
        53,
        "B.2: the partitions of add_v, add_e, and add_v_to_e, and the e nodes in partition()",
    ),
    (
        "p4_circular_pattern",
        701,
        "B.4: the initialise_value of a circular pattern node with no step (0x7a3fe0)",
    ),
    (
        "p4_circular_pattern_with_queries",
        703,
        "B.4: the initialise_value of a circular pattern node with no step (0x7a3fe0)",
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
