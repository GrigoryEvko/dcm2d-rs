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

/// The proof of the rows of `DCM_help_parameters` (tasks C.1oa, C.1ol, C.1ox, and C.1pf). The per-seed evidence of
/// `gdb` is in the reports of the tasks.
const HELP_PARAMETERS_REASON: &str = "slot 15 of DCM2_dimension_data (DCM2_dimension_data::help_parameter, 0x37fdf0) \
     returns 0 with no write for an end with no dim end, and DCM2_dim_end::help_parameter (0x389800) for a dim end \
     with no help object. DCM2_dimension_data::dimension_parameter (0x384810) then returns its unset local [rsp+8], \
     which the journal line of dimension_system::help_parameters (0x3a5500) writes. Measured with gdb in each listed \
     seed: slot 15 gives 0, the local is not written (often the stack-protector canary, which changes at each run), \
     and the journal writes its bits. The port gives 0.0";

/// The proof of the rows of `DCM_last_evaluation_type_p` (task C.1oa). The per-seed evidence of `gdb` is in the
/// report of the task.
const LAST_EVALUATION_TYPE_P_REASON: &str = "dimension_system::last_evaluation_type(p_node *) (0x3b7160, the call at \
     0x3b7258) calls the t node method DCM2_idim_sys_manager::last_evaluation_type (0xaf85a0) with the p node, which \
     reads the dwords +488, +496, +500, and +504 of it (DCM2_g_node::not_computed, 0x5f5da0). Measured with gdb in \
     each listed seed: malloc_usable_size of the p node is 264, thus each read lies past the end of its allocation, \
     in the next heap chunk. The port gives the result of the p node method (0x6971d0)";

/// A row of [`ORIGINAL_UB`] for `DCM_help_parameters` in the API model of `seed`.
const fn help_parameters_row(seed: u64) -> OriginalUb {
    OriginalUb {
        profile: GeneratorProfile::Api,
        seed,
        function: "DCM2_dimension_data::dimension_parameter",
        address: 0x384810,
        reason: HELP_PARAMETERS_REASON,
    }
}

/// A row of [`ORIGINAL_UB`] for `DCM_last_evaluation_type_p` in the API model of `seed`.
const fn last_evaluation_type_p_row(seed: u64) -> OriginalUb {
    OriginalUb {
        profile: GeneratorProfile::Api,
        seed,
        function: "DCM2_idim_sys_manager::last_evaluation_type(DCM2_t_node *)",
        address: 0xaf85a0,
        reason: LAST_EVALUATION_TYPE_P_REASON,
    }
}

/// The proof of the rows of `DCM2_r_node::satisfied` of a CURVE_LENGTH r node (task C.1ph). The per-seed evidence of
/// `gdb` is in the report of the task.
const CURVE_LENGTH_SATISFIED_REASON: &str = "DCM2_r_node::satisfied (0x93fc50, the call at 0x93fe85) asks \
     DCM2_r_node::measured_value (0x93e1f0) for the measure m of a CURVE_LENGTH r node (type 25). Its switch has no \
     case 25: the default case returns 1 and does not write m, thus satisfied compares the value with its unset local \
     [rsp+8] (the value of the r node before it). The port compares with the length of the curve (slot 83, \
     total_curve_length, over the parametric limits). Measured with gdb in each listed seed: with that length written \
     into the local at the entry of 0x93e1f0, the full trace of the original equals the trace of the port";

/// A row of [`ORIGINAL_UB`] for the slot 107 of a CURVE_LENGTH r node in the wide model of `seed`.
const fn curve_length_satisfied_row(seed: u64) -> OriginalUb {
    OriginalUb {
        profile: GeneratorProfile::Wide,
        seed,
        function: "DCM2_r_node::satisfied",
        address: 0x93fc50,
        reason: CURVE_LENGTH_SATISFIED_REASON,
    }
}

// Shorter names for the rows of the API models.
use help_parameters_row as ub2;
use last_evaluation_type_p_row as ub5;

/// The models with a proven undefined behaviour of the original, one row for each model. A row comes only from a
/// measurement with `gdb`. There is no pattern: each row names one (profile, seed) pair, and each seed of the API rows
/// has its own measurement (tasks C.1oa, C.1ol, C.1ox, C.1pf and C.1py: 250 seeds of `DCM_help_parameters`, 103 seeds of
/// `DCM_last_evaluation_type_p`; task C.1ph: 3 wide seeds of `DCM2_r_node::satisfied`).
#[rustfmt::skip]
pub const ORIGINAL_UB: &[OriginalUb] = &[
    OriginalUb {
        profile: GeneratorProfile::Wide,
        seed: 7804,
        function: "DCM2_geometry::inverted",
        address: 0x6637f0,
        reason: "DCM2_idimension_system::transform_from_initial (0x631de0, the call at 0x631f5f) of \
                 DCM_enquire_transform_from_initial2 before a solve gives the inversion bits of the geometry (g node \
                 +208) of an application size. That object is a DCM2_scalar_freedom of 136 bytes, and inverted reads \
                 its dword +376: heap memory after its end (measured with gdb: 0x64, thus the result 288)",
    },
    ub2(0), ub2(4), ub2(9), ub2(44), ub2(158), ub2(165), ub2(219), ub2(226), ub2(287), ub2(289),
    ub2(304), ub2(311), ub2(320), ub2(345), ub2(349), ub2(407), ub2(436), ub2(455), ub2(470), ub2(482),
    ub2(495), ub2(503), ub2(510), ub2(535), ub2(541), ub2(546), ub2(570), ub2(598), ub2(608), ub2(635),
    ub2(656), ub2(673), ub2(736), ub2(745), ub2(754), ub2(767), ub2(796), ub2(800), ub2(842), ub2(852),
    ub2(939), ub2(946), ub2(983), ub2(1033), ub2(1051), ub2(1065), ub2(1076), ub2(1079), ub2(1135), ub2(1138),
    ub2(1157), ub2(1178), ub2(1197), ub2(1208), ub2(1237), ub2(1239), ub2(1249), ub2(1293), ub2(1303), ub2(1332),
    ub2(1347), ub2(1352), ub2(1411), ub2(1414), ub2(1467), ub2(1497), ub2(1503), ub2(1555), ub2(1633), ub2(1652),
    ub2(1674), ub2(1686), ub2(1733), ub2(1776), ub2(1807), ub2(1823), ub2(1825), ub2(1830), ub2(1842), ub2(1858),
    ub2(1859), ub2(1865), ub2(1896), ub2(1910), ub2(1971), ub2(1986), ub2(2005), ub2(2010), ub2(2028), ub2(2050),
    ub2(2063), ub2(2064), ub2(2087), ub2(2149), ub2(2172), ub2(2175), ub2(2185), ub2(2194), ub2(2207), ub2(2214),
    ub2(2223), ub2(2235), ub2(2265), ub2(2317), ub2(2321), ub2(2336), ub2(2341), ub2(2344), ub2(2368), ub2(2375),
    ub2(2380), ub2(2393), ub2(2397), ub2(2410), ub2(2518), ub2(2567), ub2(2588), ub2(2596), ub2(2636), ub2(2662),
    ub2(2670), ub2(2676), ub2(2678), ub2(2702), ub2(2707), ub2(2712), ub2(2714), ub2(2717), ub2(2721), ub2(2726),
    ub2(2742), ub2(2766), ub2(2802), ub2(2819), ub2(2843), ub2(2847), ub2(2880), ub2(2894), ub2(2925), ub2(2947),
    ub2(2948), ub2(2952), ub2(3008), ub2(3014), ub2(3062), ub2(3091), ub2(3112), ub2(3284), ub2(3360), ub2(3400),
    ub2(3416), ub2(3445), ub2(3459), ub2(3483), ub2(3524), ub2(3554), ub2(3558), ub2(3564), ub2(3602), ub2(3605),
    ub2(3612), ub2(3613), ub2(3625), ub2(3653), ub2(3666), ub2(3711), ub2(3741), ub2(3799), ub2(3817), ub2(3841),
    ub2(3842), ub2(3845), ub2(3853), ub2(3898), ub2(3905), ub2(3912), ub2(3964), ub2(4090), ub2(4114), ub2(4150),
    ub2(4162), ub2(4192), ub2(4196), ub2(4277), ub2(4284), ub2(4300), ub2(4319), ub2(4350), ub2(4351), ub2(4390),
    ub2(4451), ub2(4503), ub2(4512), ub2(4528), ub2(4541), ub2(4559), ub2(4565), ub2(4588), ub2(4639), ub2(4643),
    ub2(4652), ub2(4658), ub2(4691), ub2(4733), ub2(4766), ub2(4775), ub2(4798), ub2(4804), ub2(4823), ub2(4834),
    ub2(4839), ub2(4841), ub2(4872), ub2(4957), ub2(4959), ub2(4960), ub2(4979), ub2(4985), ub2(4986), ub2(4992),
    // The seeds that reach the path after the merge of main a5fab5be.
    ub2(73), ub2(1391), ub2(2148), ub2(2449), ub2(2673), ub2(3604), ub2(4304), ub2(4869),
    // The seeds that reach the path after the ports of task C.1od (the gdb proofs of task C.1ol).
    ub2(1381), ub2(1611), ub2(2046), ub2(2665), ub2(2989), ub2(3562), ub2(4366),
    // The seed that reaches the path after the merge of task C.1og (the gdb proof of task C.1ol).
    ub2(2585),
    // The seeds that reach the path after the work of task C.1ok (the proof of task C.1ox).
    ub2(373), ub2(1280), ub2(2231), ub2(2545), ub2(2711), ub2(3319), ub2(3745), ub2(4743),
    // The seeds that reach the path after item 2 of task C.1ox (the proof of task C.1ox, approved in task C.1pf).
    ub2(439), ub2(3782), ub2(4216), ub2(4851),
    // The seed that reaches the path after the merge of task C.1ow (the proof of task C.1pf).
    ub2(3754),
    // The seed that reaches the path after the general help points of task C.1py (its proof).
    ub2(83),
    ub5(53), ub5(74), ub5(162), ub5(222), ub5(240), ub5(323), ub5(327), ub5(432), ub5(434), ub5(697),
    ub5(715), ub5(839), ub5(845), ub5(954), ub5(1009), ub5(1101), ub5(1142), ub5(1183), ub5(1200), ub5(1312),
    ub5(1330), ub5(1392), ub5(1486), ub5(1551), ub5(1567), ub5(1620), ub5(1666), ub5(1718), ub5(1793), ub5(1867),
    ub5(1979), ub5(2295), ub5(2359), ub5(2367), ub5(2377), ub5(2383), ub5(2528), ub5(2537), ub5(2541), ub5(2570),
    ub5(2652), ub5(2683), ub5(2686), ub5(2719), ub5(2749), ub5(2783), ub5(2789), ub5(2791), ub5(2797), ub5(2798),
    ub5(2814), ub5(2845), ub5(2855), ub5(2874), ub5(2917), ub5(2940), ub5(3012), ub5(3113), ub5(3176), ub5(3191),
    ub5(3288), ub5(3313), ub5(3365), ub5(3513), ub5(3544), ub5(3709), ub5(3717), ub5(3764), ub5(3793), ub5(3821),
    ub5(3826), ub5(3850), ub5(3902), ub5(3987), ub5(3994), ub5(4004), ub5(4007), ub5(4051), ub5(4076), ub5(4111),
    ub5(4190), ub5(4210), ub5(4256), ub5(4281), ub5(4353), ub5(4399), ub5(4415), ub5(4428), ub5(4433), ub5(4462),
    ub5(4521), ub5(4587), ub5(4662), ub5(4704), ub5(4750), ub5(4757), ub5(4763), ub5(4817), ub5(4876), ub5(4913),
    ub5(4958),
    // The seeds that reach the path after the merge of main a5fab5be.
    ub5(2666), ub5(4629),
    curve_length_satisfied_row(11470), curve_length_satisfied_row(17077), curve_length_satisfied_row(17134),
];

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
        let help = original_ub(GeneratorProfile::Api, 4).expect("the row of api 4");
        assert_eq!(help.address, 0x384810);
        let p = original_ub(GeneratorProfile::Api, 74).expect("the row of api 74");
        assert_eq!(p.address, 0xaf85a0);
        assert_eq!(original_ub(GeneratorProfile::Api, 5), None);
        assert_eq!(original_ub(GeneratorProfile::Ineq, 4), None);
        let length = original_ub(GeneratorProfile::Wide, 17134).expect("the row of wide 17134");
        assert_eq!(length.address, 0x93fc50);
    }

    #[test]
    fn each_original_ub_row_has_its_own_profile_and_seed() {
        let mut keys: Vec<(String, u64)> = super::ORIGINAL_UB
            .iter()
            .map(|row| (format!("{:?}", row.profile), row.seed))
            .collect();
        let count = keys.len();
        keys.sort();
        keys.dedup();
        assert_eq!(keys.len(), count);
        assert_eq!(count, 1 + 250 + 103 + 3);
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
