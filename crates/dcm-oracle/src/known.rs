//! The known differences between the port and the original, in one list for each test that compares a log with a
//! record.
//!
//! `tests/port.rs` plays the scenarios on the core, and `tests/capi.rs` plays them through `libdcm_capi.so`. The two
//! tests use this list, thus a difference that a fix removes or moves changes one place only. Each index is the index
//! of the first different entry in the log of the core. The log of the C library has the registration entries before
//! that entry: refer to [`capi_index`].
//!
//! The test fails if a difference moves or goes away, thus each fix also changes this list.
//!
//! [`ORIGINAL_UB`] is a different list: the generated models in which the original has a proven undefined behaviour.

use crate::generate::GeneratorProfile;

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
/// Task B.5 part x removed the eight rows of `x2_comsol_model1`, `x2_comsol_model2`, `x2_comsol_polygon`, and
/// `x2_comsol_fillet`. In the first solve after the add of the horizontal line, `zero_triangle` (0xa261c0) of
/// "d_fixed_ne" makes a COINCIDENT of two parallel lines and prunes a COINCIDENT of the application. Then the rules of
/// `prune_overconstrained` (0x644410) start again (`dcm_core::system::zero_triangles`). Then `x2_comsol_model2` does
/// all steps. Task B.5 part u completed the types tables of `x2_comsol_model2` (`between_fixed_consistent`, 0xb32ac0,
/// of one fixed class), thus `zero_triangle` reads its classes there. The tables of `x2_comsol_polygon` are complete up
/// to its stop. Task B.5 part t completed the tables of `x2_comsol_model1` and `x2_comsol_fillet` up to their stops
/// (the internal freedoms of the circles, `verify_equal_intf_node` at 0x6613e0, and `merge_point_dependent_classes` at
/// 0x27ff60). Thus `zero_triangle` reads the classes in the solves of the four scenarios.
///
/// Task X.5 part d removed the two rows of `vt_rectangle_sides`. `DCM2_r_node_list::initialise` (0x72e8c0)
/// initialises the lock r nodes after the walk of the list, in the opposite sequence of the list. Thus the radius list
/// (lock of 13, lock of 21) makes the internal line of 21 first, and the unknown list before the first resolve is
/// (internal line, 21, 7, 6, 4, 1, 9, internal line, 13, 2). Measured with `gdb` in `empty_unknown_list` (0x640260).
///
/// Task N.3 part x removed the two rows of `x2_comsol_measure`. In the first resolve, the original gives the two free
/// points the local subdiagram path of `DCM2_g_node::determine_resolve_level` (0x908a00), where
/// `DCM2_local_subdiagram::mark_resolved` (0x683c90) asks `abort_dcm` two times for each point. The cause of the
/// difference was the count V of the resolving util: `check_set_resolvable` (0x900300) writes the count of the active
/// bonds of the members with a variable (v61), and the port wrote 0. With V = 1 (the DISTANCE with its variable),
/// `locally_numerical_resolvable` (0x909090) gives the code 23, as in the original (measured with `gdb`: LABEL_120 of
/// `resolvable`, 0x90a110, then `locally_resolvable`).
///
/// Task G.7 part z removed the two rows of `x2_comsol_circles`. In the solve of step 2897,
/// `DCM2_zero_diamonds::match_triples` (0x36b930) finds one zero diamond, thus `order_stacks` (0x377810) does one
/// abort test (0x377d6b) before the abort test of `find_all_diamonds` (0x37cfa0). The port finds the zero diamonds in
/// `dcm_core::system::graph_rules` (the module `zero_diamonds`), thus it does the same abort tests (the record entries
/// 16626 and 18075).
///
/// Task B.5 part j removed the two rows of `x2_comsol_polygon` (entry 4207, the first transform of the step 538). The
/// port computed a split marker as a plain node. Slot 185 of a `DCM2_split_marker_g_node` (0x9b0740) calls slot 368
/// of the marker: `DCM2_two_point_marker::position_subdiagram` (0x9b4000) or
/// `DCM2_one_point_marker::position_subdiagram` (0x9b3710). These align the split children with their parents and
/// give the transform to the computed nodes of the split side. Measured with `gdb` by the abort count: 0x9b4000 at
/// 2821, 2823, 2827, 2829, and 2831, and 0x9b3710 at 2825. The port does it (`dcm_core::system::split_marker`).
/// `c8_over_defined_rectangle` takes the same path at the abort counts 580 and 591.
///
/// Task C.1fk removed the two rows of `x2_xy_distances` (entry 961, the transform of app#7 in the second
/// `DCM_re_evaluate`). The difference went away with the ports of that task, which include
/// `DCM2_ig_dir_dist_line::update_geometry` (0x661b40) in the incremental prepare. The single cause is not measured.
///
/// Task C.1fp removed the two rows of `x2_comsol_pattern` (entry 7889: one `abort_dcm` more in the port at the end of
/// step 1219). The cause was the s index of a point between the two perpendicular lines of a directed distance
/// (option 17402 of `DCM2_g_node::calculate_s_index`, 0x90fa80): the port gave the point 1.0 in place of the case 4,
/// thus the level-1 heap resolved the nodes in another order.
pub const KNOWN_DIFFERENCES: &[(&str, usize, &str)] = &[];

/// The known differences of the journals that `tests/journal.rs` compares: the scenario variant, the index of the
/// journal file, the line of the first different line in the normal form (from 1), the offset of the line numbers
/// from that line (the number of the record minus the number of the port), and the task that removes the difference.
/// Each line from the known line must have this offset, and the normal forms with no line numbers must agree in full
/// (refer to `tests/journal.rs`).
///
/// Task N.3 part x removed the two rows of `j7_comsol_variable_journal`, the measure system of `x2_comsol_measure` with
/// no `DCM_OP_ABORT_ON`. In the first resolve, `DCM2_local_subdiagram::mark_resolved` (0x683c90) calls
/// `DCM2_subdiagram::resolvable`, whose `DCM2_matrix_rank` calls `DCM2_internal_maths_frustum::form_nr_svd` two times.
/// Each call takes a journal line number (`D3U_journaller::next_line`, 0xb6aff0) and writes no line, because the
/// journal has no `DCM_JOU_OPT_MATHS_FRU_ON` (measured with `gdb`: the numbers 58 and 59). The port takes these
/// numbers in the rank of a subdiagram, and it gives the two points the local subdiagram path (refer to
/// [`KNOWN_DIFFERENCES`]).
pub const KNOWN_JOURNAL_DIFFERENCES: &[(&str, usize, usize, i32, &str)] = &[];

/// The known difference of the journal `k` of a scenario variant: the line, the offset of the line numbers, and the
/// task, or `None`. O(n) in the length of the list.
#[must_use]
pub fn known_journal_difference(scenario: &str, k: usize) -> Option<(usize, i32, &'static str)> {
    journal_difference_in(KNOWN_JOURNAL_DIFFERENCES, scenario, k)
}

/// The row of the journal `k` of a scenario variant in the list `known`, as [`known_journal_difference`] reads it.
/// O(n) in the length of the list.
fn journal_difference_in(
    known: &[(&str, usize, usize, i32, &'static str)],
    scenario: &str,
    k: usize,
) -> Option<(usize, i32, &'static str)> {
    known
        .iter()
        .find(|(name, index, ..)| *name == scenario && *index == k)
        .map(|&(_, _, line, offset, task)| (line, offset, task))
}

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

/// A generated model in which the original has undefined behaviour: it reads memory that its object does not own, and
/// its log depends on that memory. The port gives a defined result at that point. Thus the comparison of such a model
/// has no meaning, and `fuzz --check` gives it the class `original_ub` (refer to
/// [`crate::generate::run::Class::OriginalUb`]).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct OriginalUb {
    /// The profile of the generator
    pub profile: GeneratorProfile,
    /// The seed of the generator
    pub seed: u64,
    /// The function of the original that reads the memory
    pub function: &'static str,
    /// The address of that function
    pub address: u64,
    /// The proof: what the function reads, and the measurement
    pub reason: &'static str,
}

/// The models with a proven undefined behaviour of the original, one row for each model. A row comes only from a
/// measurement with `gdb`. There is no pattern: each row names one (profile, seed) pair.
pub const ORIGINAL_UB: &[OriginalUb] = &[OriginalUb {
    profile: GeneratorProfile::Wide,
    seed: 7804,
    function: "DCM2_geometry::inverted",
    address: 0x6637f0,
    reason: "DCM2_idimension_system::transform_from_initial (0x631de0, the call at 0x631f5f) of DCM_enquire_transform_\
             from_initial2 before a solve gives the inversion bits of the geometry (g node +208) of an application \
             size. That object is a DCM2_scalar_freedom of 136 bytes, and inverted reads its dword +376: heap memory \
             after its end (measured with gdb: 0x64, thus the result 288)",
}];

/// The row of [`ORIGINAL_UB`] of a model, or `None`. O(n) in the length of the list.
#[must_use]
pub fn original_ub(profile: GeneratorProfile, seed: u64) -> Option<&'static OriginalUb> {
    ORIGINAL_UB
        .iter()
        .find(|row| row.profile == profile && row.seed == seed)
}

#[cfg(test)]
mod tests {
    use super::{
        GeneratorProfile, capi_index, journal_difference_in, known_difference, known_journal_difference, original_ub,
    };

    #[test]
    fn an_original_ub_row_is_for_one_profile_and_one_seed() {
        let row = original_ub(GeneratorProfile::Wide, 7804).expect("the row of wide 7804");
        assert_eq!((row.function, row.address), ("DCM2_geometry::inverted", 0x6637f0));
        assert_eq!(original_ub(GeneratorProfile::Cad, 7804), None);
        assert_eq!(original_ub(GeneratorProfile::Wide, 7805), None);
    }

    #[test]
    fn a_known_difference_has_its_index_in_the_two_logs() {
        assert_eq!(known_difference("o4_rectangle"), None);
        assert_eq!(capi_index(101), 103);
        assert_eq!(known_difference("two_points"), None);
    }

    #[test]
    fn a_known_journal_difference_is_for_one_journal_of_a_variant() {
        let known = [("j7_comsol_variable_journal", 0, 128, 2, "a task")];
        assert_eq!(
            journal_difference_in(&known, "j7_comsol_variable_journal", 0).map(|(line, offset, _)| (line, offset)),
            Some((128, 2))
        );
        assert_eq!(journal_difference_in(&known, "j7_comsol_variable_journal", 1), None);
        assert_eq!(journal_difference_in(&known, "j1_b4_journal", 0), None);
        assert_eq!(known_journal_difference("j7_comsol_variable_journal", 0), None);
    }
}
