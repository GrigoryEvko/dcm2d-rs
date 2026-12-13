//! The rule engine of the plan for the slice: `DCM2_idimension_system::prune_overconstrained` (0x644410) with
//! the equivalence classes of `prune_equivalent` (0x62eb20) and the class buckets of `unknown_list` (notes
//! section 31.3).
//!
//! The rule engine calls more than 200 rules. The port has the two steps of the slice that change the plan: the
//! equivalence classes of each node and the move of `unknown_list` into the buckets of the classes and back. The
//! move reverses the order of the classes in `unknown_list`. The test
//! `the_plan_of_the_star_and_of_the_chain_in_the_original` of `dcm-oracle` measures the classes and the resolve
//! order that follows.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::nodes::{Bond, DNode, FixedState, GNode};
use super::partition::BetweenFixed;
use super::passive_in_set::RestoreCounts;
use super::pp_alignment::PpAlignmentHandler;
use super::type_classes::{GComp, TypeClass};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::{NodeList, move_to_list, nodes_of};
use crate::model::status::NodeStatus;

/// The bit of d node +296 for an identity: a COINCIDENT between two geometries of the same type.
const D_IDENTITY: u32 = 1;
/// The bit of d node +296 for a d node between two fixed geometries: `DCM2_between_fixed::make_bond` (0x258c20)
/// sets it.
const D_BETWEEN_FIXED: u32 = 2;
/// The constraint type CONCENTRIC.
const CONCENTRIC: i32 = 2;
/// The constraint type COINCIDENT.
const COINCIDENT: i32 = 6;
/// The constraint type PARALLEL.
const PARALLEL: i32 = 4;
/// The constraint type PERPENDICULAR.
const PERPENDICULAR: i32 = 5;
/// The type EQUAL_MAJOR_RADIUS: the class +156 of an ellipse.
const EQUAL_MAJOR_RADIUS: i32 = 44;
/// The type EQUAL_MINOR_RADIUS: the class +160 of an ellipse.
const EQUAL_MINOR_RADIUS: i32 = 45;
/// The internal type 41: the d node of a symmetry star that `DCM2_symmetric_d_node::make_star` makes.
const SYMMETRY_STAR: i32 = 41;
/// The key of option 1038100 (`FX2D_BEHAVIOUR`)
const X2D_BEHAVIOUR: i32 = 1_038_100;
/// The type bits of the sets (0x4000380)
const SET_BITS: u32 = 0x400_0380;

/// Panic for a path of the original that the slice does not reach.
fn not_in_slice(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) comes with task {task}")
}

/// The flags of the loop of the rules of `prune_overconstrained` (0x644410) that a start of the rules again keeps.
/// The original keeps them in stack slots and in the register r14, and writes them before the loop (0x644790 thru
/// 0x6447bd, read in the disassembly).
///
/// The port does not keep these flags of the original:
///
/// - The count of the passes (`[rbp−0x1AE0]`). Only `DCM2_constraints_implied_by_midstars` (decompiled line 1009)
///   reads it, and that rule acts only with a MIDSTAR_CEN count (+92).
/// - `[rbp−0x1AF8]`. After a start again from `LABEL_335`, it stops `create_lines_between_equal_dist_ends` (line
///   931). The port has no port of this rule (refer to its row in the module `prune_rules`). The port
///   keeps `[rbp−0x1AE8]`, which stops `DCM2_imply_in_parallel_with_dependence` (line 909), in
///   [`RuleFlags::parallel_dependence`].
/// - `[rbp−0x1B42]`, the result of `type_class_snap_shot`, which occurs only with the manager globals byte +19.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct RuleFlags {
    /// The byte `[rbp−0x1AD0]`. If it is set, the pass does not call `add_simple_constraints(d_fixed_ne)` and
    /// `mark_defined_t_nodes` (decompiled line 596). Each start again sets it, and the result of
    /// `DCM2_make_t_node_implications(1)` (line 601, `false` with no t node) replaces it.
    pub(crate) simple_constraints: bool,
    /// The low byte of `[rbp−0x1AC0]`. If it is set, the pass calls `DCM2_tan_tan_par_alignments` (0x267a60, line
    /// 606) and does not call `alignment_specified_stage` (line 681). At 0x644d0a, the slot gets the address of the
    /// `DCM2_align_imply` object, but each start again writes the byte before the next read.
    pub(crate) alignments: bool,
    /// The byte `[rbp−0x1AE4]`. If it is set, the pass does not call `add_equivalents` and
    /// `add_equivalents_to_sets` (line 629). At 0x644bf9, after `DCM2_imply_equal_radii_from_rigid_radii`, the
    /// pass writes the argument `a1` (`false` in the port) into the slot.
    pub(crate) equivalents: bool,
    /// The register r14 (decompiled `lines_between_equal_dist_ends`): the last result of a rule from the loop of slot
    /// 253 (line 709) to the end of the loop. If it is set, the pass does not do the loop of slot 253 and its abort
    /// test (the `jnz` at 0x644db1 goes to 0x644f01).
    pub(crate) last_result: bool,
    /// The byte `[rbp−0x1AE8]`. If it is set, the pass does not call `DCM2_imply_in_parallel_with_dependence` (line
    /// 909). A start again from `DCM2_imply_in_parallel_with_dependence`, from
    /// `DCM2_imply_constraints_to_pseudo_fixed_lines` (line 918, the write of the line 925), or from a rule of the
    /// lines 931 to 1513 (`LABEL_335`, line 1556) sets it. The other start again keeps it.
    pub(crate) parallel_dependence: bool,
    /// `true` in a pass after the abort tests before the line 909: a start again then sets
    /// [`Self::parallel_dependence`]. Each pass starts with `false`.
    pub(crate) late_rules: bool,
}

impl RuleFlags {
    /// The writes of the flags before the jump to the start of the rules (0x6447d0), after a rule that gives `true`
    /// at the decompiled lines 709 to 885 (0x647f90) or at the lines 931 to 1513 (0x646afc, `LABEL_335`). O(1).
    ///
    /// The two sites write the result `true` into r14, `[rbp−0x1AC0]`, `[rbp−0x1AE4]`, and `[rbp−0x1AD0]`. The second
    /// site also writes `[rbp−0x1AE8]` ([`Self::parallel_dependence`], with the write of the line 925) and
    /// `[rbp−0x1AF8]`, which the port does not keep. The other sites (0x646945, 0x64694b, 0x646956, 0x6468df, 0x647faa,
    /// and the `jnz` at 0x644b1a and 0x644ba4) come after rules that have no port.
    pub(crate) fn start_again(&mut self) {
        self.last_result = true;
        self.alignments = true;
        self.equivalents = true;
        self.simple_constraints = true;
        if self.late_rules {
            self.parallel_dependence = true;
        }
        self.late_rules = false;
    }

    /// The writes of the flags before the jump to the start of the rules (0x6447d0) after
    /// `DCM2_prune_identical_equal_distances` (line 684) gives `true`. O(1).
    ///
    /// The call site (0x644cdd) writes the result into `[rbp−0x1AD0]`, and the site 0x646945 writes it into
    /// `[rbp−0x1AC0]` and `[rbp−0x1AE4]`. The register r14 and `[rbp−0x1AE8]` keep their values. The rule comes before
    /// the line 909, thus [`Self::late_rules`] is false.
    pub(crate) fn start_again_after_equal_distances(&mut self) {
        self.simple_constraints = true;
        self.alignments = true;
        self.equivalents = true;
        self.late_rules = false;
    }

    /// The writes of the flags before the jump to the start of the rules (0x6447d0) after
    /// `DCM2_imply_equal_radii_from_rigid_radii` (line 635) gives `true`. O(1).
    ///
    /// The call site (0x644bcc) writes the result into `[rbp−0x1AD0]`, and the site 0x646956 writes it into
    /// `[rbp−0x1AE4]`. The byte `[rbp−0x1AC0]`, the register r14, and `[rbp−0x1AE8]` keep their values. The rule
    /// comes before the line 909, thus [`Self::late_rules`] is false.
    pub(crate) fn start_again_after_equal_radii(&mut self) {
        self.simple_constraints = true;
        self.equivalents = true;
        self.late_rules = false;
    }

    /// The writes of the flags before the jump to the start of the rules (0x6447d0) after
    /// `DCM2_replace_midpoint_with_identities` (line 623) gives `true`. O(1).
    ///
    /// The call site (0x644b9c) writes the result into `[rbp−0x1AD0]` and jumps to 0x6447d0 at 0x644ba4. The bytes
    /// `[rbp−0x1AC0]` and `[rbp−0x1AE4]`, the register r14, and `[rbp−0x1AE8]` keep their values. The rule comes
    /// before the line 909, thus [`Self::late_rules`] is false.
    pub(crate) fn start_again_after_midpoints(&mut self) {
        self.simple_constraints = true;
        self.late_rules = false;
    }
}

/// The stop of one pass of the rules of `prune_overconstrained` (0x644410) before the end of the loop.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum PassStop {
    /// A user abort: the jump to `LABEL_299` (0x646800)
    Abort,
    /// A rule gave `true`: the rules start again at 0x6447d0, after [`RuleFlags::start_again`]
    Again,
    /// `DCM2_prune_identical_equal_distances` (line 684) or `DCM2_process_rigid_inequalities` (line 694) gave `true`
    /// (LABEL_313): the rules start again at 0x6447d0, after [`RuleFlags::start_again_after_equal_distances`]
    AgainAfterEqualDistances,
    /// `DCM2_imply_equal_radii_from_rigid_radii` (line 635) gave `true`: the rules start again at 0x6447d0, after
    /// [`RuleFlags::start_again_after_equal_radii`]
    AgainAfterEqualRadii,
    /// `DCM2_replace_midpoint_with_identities` (line 623) gave `true`: the rules start again at 0x6447d0, after
    /// [`RuleFlags::start_again_after_midpoints`]
    AgainAfterMidpoints,
    /// `DCM2_process_offset_angle_constraints` (line 660) or `DCM2_process_scalable_sets` (line 666) gave `true`: the
    /// call site writes the result into `[rbp−0x1AD0]` (0x644c2d, 0x644c71), and the site 0x64694b writes it into
    /// `[rbp−0x1AE4]`, as after `DCM2_imply_equal_radii_from_rigid_radii`. The byte `[rbp−0x1AC0]` keeps its value,
    /// thus the next pass calls `alignment_specified_stage` again (measured with `gdb` in the matrix model of the seed
    /// 4046). The rules start again at 0x6447d0, after [`RuleFlags::start_again_after_equal_radii`]
    AgainAfterEquivalents,
}

/// The result of a part of one pass of the rules.
pub(crate) type Pass<T = ()> = Result<T, PassStop>;

/// The stop [`PassStop::Again`] if a rule gives `true`. O(1).
pub(crate) fn again(result: bool) -> Pass {
    if result { Err(PassStop::Again) } else { Ok(()) }
}

/// The stop [`PassStop::Abort`] if a function with abort tests gives `true`. O(1).
fn abort_if(aborted: bool) -> Pass {
    if aborted { Err(PassStop::Abort) } else { Ok(()) }
}

/// The result of `prune_equivalent`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct EquivalenceCounts {
    /// The count of the classes of the concentric and the parallel partition: the result of the function
    pub classes: i32,
    /// The sum of the counts that `partition_geometry` writes into its third argument (the first out argument)
    pub sum: i32,
    /// The count of the classes of the distance and the equal radius partition (the second out argument)
    pub radius_classes: i32,
}

impl<F: Application> System<F> {
    /// `DCM2_idimension_system::prune_overconstrained(a1)` (0x644410) with `a1` false, for the slice. The result
    /// is `false` after a user abort. O(n + b) for n nodes and b bonds, plus the rules of the partition functions.
    ///
    /// The steps of the slice, in the order of the original:
    ///
    /// 1. `reset_identity_class` of the unknown list (slot 8 at 0x64447c, `reset_identity_classes`). The
    ///    temporary d node lists "d_fixed_eq" and "d_fixed_ne" (decompiled lines 393 and 394), and a
    ///    `DCM2_between_fixed` object of the partition with the byte +32 equal to 0 (line 423).
    /// 2. `initialise_type_classes(0, d_fixed_eq, d_fixed_ne)` (line 415, [`Self::initialise_type_classes`]) with the
    ///    reads of the part children, then `add_identicals(d_fixed_eq)` (line 424). Then a new
    ///    `DCM2_effectively_fixed` object (lines 434 thru 444, [`Self::new_effectively_fixed`]).
    /// 3. The rules of `prune_rules`, with the abort tests between them (decompiled lines 493 to 2271).
    /// 4. The end (`LABEL_299`, lines 2409 to 2421): the destructors of "d_fixed_ne" and then "d_fixed_eq" erase the
    ///    d nodes that stay in the lists (slot 21, `DCM2_temp_d_node_list` 0x724d60). The lists stay full only after
    ///    an abort or with no class.
    ///
    /// The steps that do nothing for the slice: `mark_defined_t_nodes` (0x25cab0) and `process_bf_ted_constraints`
    /// (0xb148c0) act only on the d nodes with a t node at a bond, and the port makes no t node (refer to the module
    /// `t_nodes`). "d_fixed_ert" stays empty, because
    /// `DCM2_imply_constraints_from_fixed_rt_nodes` (0x94f4b0, decompiled line 445) acts only on a fixed relative
    /// transform node (refer to `Self::imply_constraints_from_fixed_rt_nodes`). The loop of the rules
    /// calls the between-fixed steps only in its first pass (the flags `RuleFlags`).
    ///
    /// The other rules are not read. The measured classes of the star, the chain, the point with two distances, and
    /// the fixed line with the fixed point agree.
    ///
    /// The original returns no value. After an abort, the next abort test of `prepare_for_resolve` gives `true` with
    /// no callback (the sticky flag), thus the result `false` of the port gives the same callbacks.
    ///
    /// # Panics
    ///
    /// For the stops of the between-fixed steps, for example a read of a fixed geometry with no cache (task K.3), and
    /// for the stops of the relative transform passes (task B.4).
    pub fn prune_overconstrained(&mut self, p: Id<Partition>) -> bool {
        // The constructor of `DCM2_satisfied_in_parallel_with_dependence` (0x8bdcc0) writes null into +16.
        self.partitions[p].satisfied_in_parallel = None;
        // The constructor of `DCM2_equal_para_imply` (0x469780, decompiled line 396) makes its two stacks empty.
        self.partitions[p].equal_para_implied.clear();
        // Slot 8 of the unknown list (0x64447c): `DCM2_ds_g_node_list::reset_identity_class`.
        self.reset_identity_classes(p);
        let fixed_eq = BetweenFixed {
            system: p,
            list: self.temporary_d_list(p),
            in_partition: false,
        };
        let fixed_ne = BetweenFixed {
            list: self.temporary_d_list(p),
            ..fixed_eq
        };
        // The decompiled line 402.
        self.apply_prune_move_transforms(p);
        // The decompiled line 403: with a set (global data +104 thru +116), `prune_identity` (into +2508) and
        // `DCM2_move_passive_in_set` (0x79a370, the module `passive_in_set`). Its result selects
        // `DCM2_restore_passive_in_set` (decompiled line 2285) at the end of the rules.
        let data = &self.partitions[p].global_data;
        let mut moved = false;
        if data.sets > 0 || data.scalable_sets > 0 || data.uni_scalable_sets > 0 || data.bi_scalable_sets > 0 {
            self.partitions[p].plan.identity_count = self.prune_identity(p);
            moved = self.move_passive_in_set(p);
        }
        self.initialise_type_classes(p, 0, fixed_eq.list, fixed_ne.list);
        self.add_identicals(fixed_eq);
        // Decompiled lines 434 thru 444: the new `DCM2_effectively_fixed` object of the partition (+2680).
        self.new_effectively_fixed(p);
        self.imply_constraints_from_fixed_rt_nodes(p);
        let done = self.prune_rules(p, fixed_eq, fixed_ne, moved);
        self.erase_d_list(fixed_ne.list);
        self.erase_d_list(fixed_eq.list);
        self.drop_d_list(fixed_eq.list);
        self.drop_d_list(fixed_ne.list);
        done
    }

    /// The loop of the rules of `prune_overconstrained` (0x644410, decompiled lines 493 to 1559, [`Self::rule_pass`])
    /// and the rules after the loop (lines 1560 to 2271). The result is `false` after a user abort (`LABEL_299`). O(k ·
    /// (n + b)) for k passes, n nodes, and b bonds, plus the partition functions.
    ///
    /// The original tests for an abort (option 10040) between the rules: 167 calls of `DCM2_user_abort`. In a pass
    /// with each rule `false`, the tests come in this sequence, with the ported steps between them:
    ///
    /// 1. 8 tests (lines 532 to 594), with [`Self::prune_identity`] after the first test (line 535). Then
    ///    `add_simple_constraints(d_fixed_ne)` and `mark_defined_t_nodes` (lines 598 and 599), and
    ///    [`Self::prune_identical_parameter_equations`] (line 614). 1 test (line 621). The guards of the rules between
    ///    the tests are in the module `prune_rules`.
    /// 2. `add_equivalents(d_fixed_eq, a1)` and `add_equivalents_to_sets(d_fixed_eq)` (lines 631 and 632).
    ///    `prune_equivalent(unknown_list, &c1, &c2, a1)` (line 648). The partition +2512 gets the class count plus c1,
    ///    and +2516 gets c2 (lines 665 and 1581).
    /// 3. 18 tests (lines 679 to 939), [`Self::strip_zero_triangles`] (line 969), and 15 tests (lines 976 to 1106).
    ///    `DCM2_effectively_fixed::process` (line 787, [`Self::effectively_fixed_process`]) with the reads of the
    ///    part children comes after the third test, and the reads of
    ///    `DCM2_imply_constraints_to_pseudo_fixed_lines` (line 918, the module `graph_rules::pseudo_fixed_lines`) after
    ///    the 17th.
    ///    The tests of [`Self::self_symmetry_triangles`] with `a3` true (line 1026) come after the fifth of the 15
    ///    tests.
    /// 4. Only with the manager globals byte +19 (`use_best_code`, lines 1142 to 1187): `DCM2_strip_zero_diamonds(..,
    ///    1)` ([`Self::strip_zero_diamonds`]), 1 test, `DCM2_strip_rigid_distance_diamonds` and
    ///    `DCM2_symmetry_diamonds`, 1 test, `DCM2_add_implied_symmetries`, and 1 test.
    /// 5. `DCM2_strip_zero_diamonds(.., 0)` (line 1189) and 34 tests (lines 1193 to 1583). After the first of the 34
    ///    tests, [`Self::symmetry_diamond_tests`] (line 1199). After the second, [`Self::self_symmetry_triangles`]
    ///    with `a3` false (line 1210). After the tenth, [`Self::simplify_2d_patterns`] (line 1267).
    /// 6. If the class count is 0, the function goes to its end (line 1585, `jz` at 0x646215).
    /// 7. 23 tests (lines 1588 to 1723), then the class buckets of [`Self::class_buckets`] (lines 1728 to 1785).
    /// 8. 34 tests (lines 1787 to 2056), 1 test only without the byte +19 (line 2058, after
    ///    `DCM2_prune_rigid_dimensions`), and 29 tests (lines 2064 to 2191).
    /// 9. [`Self::post_process_bf_bonds`] (line 2246). "d_fixed_eq" goes to `system_dimension_list` (+144) with its
    ///    bonds active. The d nodes of "d_fixed_ne" become passive and go to +144 after them (lines 2248 to 2251).
    ///    `clean_up_nodes` erases them at the next reset of the partition. Then `DCM2_internal_freedom_list::prune`
    ///    (line 2255, [`Self::prune_internal_freedom_list`]).
    /// 10. 1 test (line 2271). Then [`Self::equal_sizes_at_prune_end`] (lines 2276 thru 2308), with
    ///     `DCM2_restore_passive_in_set` (line 2285) if `moved` (the result of `DCM2_move_passive_in_set`): the counts
    ///     of the last `prune_equivalent` and the identity count +2508 go to the restore ([`Self::prune_end_steps`]).
    ///
    /// The state of each rule from the line 1283 (a port, a guard, no change in the measure, or open) is in the
    /// table of the module `prune_rules`.
    ///
    /// Measured with `abort_dcm` (`tests/abort.rs` of `dcm-oracle`): 76 tests in a partition with no class, and 164
    /// tests in a different partition, in the eight COMSOL models and in `k7_lines_and_circle_abort`. To these, the
    /// rules add the tests of each d node of the walks of `strip_zero_triangles`, three tests for each d node of
    /// `system_dimension_list` ([`Self::self_symmetry_triangles`]), and the tests of [`Self::symmetry_diamond_tests`].
    /// The measure of `b4e_comsol_shared_end` (with `tests/abort.rs`) and of `b4_comsol` (209 tests in its main
    /// partition, with `gdb`) agrees. The tests of the byte +19 are not measured, because the COMSOL options do not
    /// set it.
    ///
    /// Not ported:
    ///
    /// - The forced abort of `DCM2_manager_globals::set_force_abort` (0x5a6840). If the manager globals dword +132
    ///   is 6, line 1563 sets the sticky flag. Only that function writes the dword, and nothing in the port calls it.
    /// - The rules of the symmetry stars (the type 41) in `DCM2_constraints_implied_by_symmetry`, and the TANGENT rule
    ///   of `DCM2_symmetry_diamonds` (task B.4). The port does their abort tests, and guards stop where a rule can act.
    ///
    /// A rule that gives `true` stops the pass ([`Pass`]), and the rules start again with the flags of
    /// [`RuleFlags::start_again`]. The abort tests of each pass come again. In a pass after a start again, the loop
    /// of slot 253 and its abort test (step 3) do not occur, and `add_simple_constraints` and `add_equivalents` (steps
    /// 1 and 2) do not occur.
    fn prune_rules(&mut self, p: Id<Partition>, fixed_eq: BetweenFixed, fixed_ne: BetweenFixed, moved: bool) -> bool {
        // The handler of the constructor at 0x644664, which the prune writes into the partition +2544 (0x644670). The
        // handler is on the stack of the prune, thus the port takes it away at the end of the prune.
        self.partitions[p].pp_handler = Some(PpAlignmentHandler::default());
        let result = self.prune_rules_with_handler(p, fixed_eq, fixed_ne, moved);
        self.partitions[p].pp_handler = None;
        result
    }

    /// The steps of [`Self::prune_rules`] while the partition holds the pp alignment handler.
    fn prune_rules_with_handler(
        &mut self,
        p: Id<Partition>,
        fixed_eq: BetweenFixed,
        fixed_ne: BetweenFixed,
        moved: bool,
    ) -> bool {
        let best = self.globals.use_best_code;
        let mut flags = RuleFlags::default();
        let counts = loop {
            match self.rule_pass(p, fixed_eq, fixed_ne, &mut flags) {
                Ok(counts) => break counts,
                Err(PassStop::Abort) => return false,
                Err(PassStop::Again) => flags.start_again(),
                Err(PassStop::AgainAfterEqualDistances) => flags.start_again_after_equal_distances(),
                Err(PassStop::AgainAfterEqualRadii | PassStop::AgainAfterEquivalents) => {
                    flags.start_again_after_equal_radii();
                }
                Err(PassStop::AgainAfterMidpoints) => flags.start_again_after_midpoints(),
            }
        };
        // The reset of the line 1562, the test of the line 1565 after the loop, `erase_empty_classes` (line 1570), the
        // apply of the line 1575, the rules of the lines 1577 to 1579, and the test of the line 1583.
        self.reset_prune_move_transforms(p);
        if self.abort_tests(1) {
            return false;
        }
        self.erase_empty_type_classes(p);
        self.apply_prune_move_transforms(p);
        // `DCM2_prune_identical(unknown_list, true)` (line 1577).
        self.prune_identical(p, true);
        // `DCM2_prune_rigid_radii(unknown_list)` (line 1578).
        self.prune_rigid_radii(p);
        self.guard_occ_circle_radius_distances(p, false);
        if self.abort_tests(1) {
            return false;
        }
        if counts.classes == 0 {
            return true;
        }
        // The test of the line 1588, the loop of the type 41 (lines 1590 to 1609), `free_stage` (line 1610), the rules
        // and the tests of the lines 1612 to 1635 (refer to the weight table of the module `prune_rules`),
        // `DCM2_mark_unresolvable_directed_distances` (line 1637), the tests of the lines 1639 and 1642,
        // `DCM2_mark_unresolvable_relative_transforms` (line 1644), and the tests of the lines 1646 to 1723.
        //
        // The loop of the type 41 gives `prune(14)` (slot 58) to a symmetry star d node of `system_dimension_list`
        // with an active first bond, if slot 12 (`offset_node`) of the node data of its two star geometries (slots 282
        // and 283) is true. The base `DCM2_g_node_data::offset_node` (0x2813e0) gives null for each node of the port,
        // thus the loop prunes nothing.
        if self.abort_tests(1) {
            return false;
        }
        self.with_pp_handler(p, |s, handler| s.free_stage(p, handler));
        if self.abort_tests(4) {
            return false;
        }
        self.circle_tangents_null_list(p);
        self.mark_miscellaneous_unresolvable(p);
        if self.abort_tests(1) {
            return false;
        }
        self.mark_unresolvable_directed_distances(p);
        if self.abort_tests(2) {
            return false;
        }
        self.mark_unresolvable_relative_transforms(p);
        // The test of the line 1646, `DCM2_prune_bonds_between_offsets` (line 1648), the test of the line 1650,
        // `DCM2_mark_unresolvable_splits` (line 1652), the tests of the lines 1654 to 1672,
        // `DCM2_prune_overconstrained_circle_and_ellipse_cases` (line 1676), the test of the line 1680,
        // `DCM2_prune_imply_perpendiculars_from_circles_ellipses` with no system dimension list (line 1683), and the
        // tests of the lines 1689 to 1723. The caller reads no result of the two rules.
        if self.abort_tests(1) {
            return false;
        }
        self.prune_bonds_between_offsets(p);
        if self.abort_tests(1) {
            return false;
        }
        self.mark_unresolvable_splits(p);
        // The tests of the lines 1654 and 1658, `DCM2_prune_symmetric_circles` (line 1656, the module
        // `graph_rules::symmetry_implies_identical`), `DCM2_process_ellipse_cardinal_points` in its prune form (line
        // 1660, the module `graph_rules::ellipse_cardinal`), and the tests of the lines 1662 to 1672. The caller reads
        // no result.
        if self.abort_tests(1) {
            return false;
        }
        self.prune_symmetric_circles(p);
        if self.abort_tests(1) {
            return false;
        }
        let _ = self.process_ellipse_cardinal_points(p, false);
        if self.abort_tests(3) {
            return false;
        }
        // `DCM2_prune_priority_offset_cases` (line 1675, the module `priority_offset_cases`).
        let _ = self.prune_priority_offset_cases(p);
        let _ = self.prune_overconstrained_circle_cases(p);
        if self.abort_tests(1) {
            return false;
        }
        // `DCM2_prune_equal_distance_consistencies` (line 1682, the module `equal_distance_consistencies`).
        let _ = self.prune_equal_distance_consistencies(p);
        let _ = self.prune_imply_perpendiculars(p, false);
        // The test of the line 1688, `DCM2_prune_offset_equal_distances` in its prune form (line 1691), and the tests of
        // the lines 1692 to 1723.
        if self.abort_tests(1) {
            return false;
        }
        let _ = self.prune_offset_equal_distances(p, false);
        if self.abort_tests(6) {
            return false;
        }
        self.class_buckets(p, counts.classes);
        // The tests of the lines 1787 to 1845, `DCM2_rt_spider` (line 1851), the tests of the lines 1858 to 1921,
        // `DCM2_prune_constraints_from_fixed_rt_nodes` (line 1923), and the tests of the lines 1925 and 1929. Then
        // `DCM2_pattern_implies_coincident(unknown_list, null)` (line 1931) after the 17th of the 34 tests, and the tests
        // of the lines 1935 to 2191, with the p node rules after the line 2093 (`p_node_rules_at_prune_end`).
        // `DCM2_imply_spline_control_constraints(unknown_list, system_dimension_list, true)` (line 1801) comes after
        // the second test, and the caller does not read its result.
        if self.abort_tests(1) {
            return false;
        }
        // `DCM2_prune_rigid_spline_teds` (line 1793) and `DCM2_prune_t_values` (line 1794, `DCM2_equal_t_occ::prune`,
        // 0xb0cf70): the caller does not read their results.
        let _ = self.prune_rigid_spline_teds(p);
        let _ = self.prune_t_values(p);
        if self.abort_tests(1) {
            return false;
        }
        let (unknown, system) = (self.partitions[p].unknown, self.partitions[p].system_dimensions);
        let _ = self.imply_spline_control_constraints(unknown, system, true);
        // `DCM2_imply_and_prune_conic_control_constraints(unknown_list, null)` (line 1802, the module
        // `graph_rules::conic_controls`), whose result the caller does not read.
        let _ = self.imply_and_prune_conic_control_constraints(p, None);
        if self.abort_tests(4) {
            return false;
        }
        // `DCM2_prune_symmetry_cases` (line 1839, the module `graph_rules::symmetry_cases`) after the fourth of the
        // five tests of the lines 1806 to 1846.
        self.prune_symmetry_cases(p);
        if self.abort_tests(1) {
            return false;
        }
        self.rt_spider(p);
        // `DCM2_prune_implied_by_pin` (line 1852, the module `graph_rules::pin_prune`) comes before the test of the line
        // 1858, and the caller does not read its result.
        self.prune_implied_by_pin(p, fixed_ne.list);
        // `DCM2_prune_implied_by_symmetry` (line 1863) comes after the first of the eight tests, and
        // `DCM2_prune_part_symmetries` (line 1915) after the seventh.
        if self.abort_tests(1) {
            return false;
        }
        self.prune_implied_by_symmetry(p, fixed_ne.list);
        // `DCM2_prune_symmetry_implied_by_pattern` (line 1876) after the first of the six tests of the lines 1870 to
        // 1912: only its bond restorer has a port.
        if self.abort_tests(1) {
            return false;
        }
        self.symmetry_implied_by_pattern_restorer(p);
        // `DCM2_prune_symmetry_fans` (line 1894, the module `graph_rules::symmetry_fans`) after the second of the
        // five tests of the lines 1880 to 1912.
        if self.abort_tests(2) {
            return false;
        }
        self.prune_symmetry_fans(p);
        if self.abort_tests(3) {
            return false;
        }
        let _ = self.prune_part_symmetries(p);
        if self.abort_tests(1) {
            return false;
        }
        assert!(
            !self.prune_constraints_from_fixed_rt_nodes(p),
            "the start of the rules again after DCM2_prune_constraints_from_fixed_rt_nodes (0x9503f0) comes with task \
             B.4"
        );
        if self.abort_tests(2) {
            return false;
        }
        let _ = self.pattern_implies_coincident(p, false);
        // The test of the line 1935, then `DCM2_prune_part_pins` (line 1937, the module `graph_rules::part_pins`),
        // whose result the caller does not read. Then the 12 tests of the lines 1941 to 2019,
        // `DCM2_prune_constrained_to_fixed` (line 2026): the analysis and the walk after its destructor
        // ([`Self::prune_constrained_to_fixed`]), then the tests of the lines 2028 to 2191.
        if self.abort_tests(1) {
            return false;
        }
        let _ = self.prune_part_pins(p);
        // `DCM2_prune_hotdogs` (line 1957, the module `rigid_hotdogs`) after the third of the 12 tests, and
        // `DCM2_process_scalable_sets(system, false)` (line 2013) after the tenth. The caller reads neither result.
        if self.abort_tests(3) {
            return false;
        }
        self.prune_hotdogs(p);
        if self.abort_tests(7) {
            return false;
        }
        let _ = self.process_scalable_sets(p, false);
        if self.abort_tests(2) {
            return false;
        }
        self.prune_constrained_to_fixed(p, [fixed_eq.list, fixed_ne.list]);
        // The tests of the lines 2028 and 2043, the reset of the line 2049, and the tests of the lines 2051 to 2064.
        // `DCM2_some_preprocessing::prune_between_parametric_bonds` on the dimension list (line 2071) comes after the
        // test of the line 2064, and on the system dimension list (line 2075) after the test of the line 2073.
        if self.abort_tests(2) {
            return false;
        }
        self.prune_set_parallels(p);
        self.reset_prune_move_transforms(p);
        // The test of the line 2051, the guard of `DCM2_prune_sym_fixed_occ` (line 2054), and the tests of the lines
        // 2056 to 2064.
        if self.abort_tests(1) {
            return false;
        }
        self.guard_prune_sym_fixed_occ(p);
        if self.abort_tests(1) {
            return false;
        }
        // Without the byte +19: the third loop of `DCM2_prune_rigid_dimensions` (line 2058), then its abort test.
        if !best {
            self.prune_rigid_dimensions_third_loop(p);
        }
        if self.abort_tests(usize::from(!best) + 1) {
            return false;
        }
        let _ = self.prune_between_parametric_bonds(self.partitions[p].dimensions);
        if self.abort_tests(1) {
            return false;
        }
        let _ = self.prune_between_parametric_bonds(self.partitions[p].system_dimensions);
        if self.abort_tests(5) || self.p_node_rules_at_prune_end(p) {
            return false;
        }
        // `DCM2_prune_offset_t_nodes` (line 2185) acts only through t nodes, which the port does not have. Then
        // `DCM2_mark_not_resolvable_offsets` on the dimension list (line 2226).
        self.mark_not_resolvable_offsets(p);
        self.post_process_bf_bonds(p);
        let system = self.partitions[p].system_dimensions;
        self.bulk_d(fixed_eq.list, system);
        self.make_passive_d_list(fixed_ne.list);
        self.bulk_d(fixed_ne.list, system);
        self.prune_internal_freedom_list(p);
        if self.user_abort(false) {
            return false;
        }
        let restore = moved.then(|| RestoreCounts {
            identities: self.partitions[p].plan.identity_count,
            classes: counts.classes,
            sum: counts.sum,
            radius_classes: counts.radius_classes,
        });
        self.prune_end_steps(p, restore);
        true
    }

    /// One pass of the loop of the rules of `prune_overconstrained` (0x644410), from the start of the rules
    /// (0x6447d0, decompiled line 509) to the end of the loop (line 1515). The result is the counts of
    /// `prune_equivalent` of the pass. O(n + b) for n nodes and b bonds, plus the rules.
    ///
    /// The pass reads and writes `flags` as the original does. A rule that gives `true` stops the pass with
    /// [`PassStop::Again`], and an abort stops it with [`PassStop::Abort`]. The pp alignment handler of the prune
    /// ([`Partition::pp_handler`]), which all passes share, must be in the partition.
    pub(crate) fn rule_pass(
        &mut self,
        p: Id<Partition>,
        fixed_eq: BetweenFixed,
        fixed_ne: BetweenFixed,
        flags: &mut RuleFlags,
    ) -> Pass<EquivalenceCounts> {
        let best = self.globals.use_best_code;
        flags.late_rules = false;
        // The walk of `unknown_list` with slot 375 at the start of the rules (0x6447d0 thru 0x644821), the apply of
        // the line 527, then the test of the line 532, `prune_identity` (line 535), the 6 tests of the lines 540 to
        // 576, the rules of the lines 578 to 589, and the test of the line 594. The guards and the rows with no guard
        // are in the module `prune_rules`.
        self.equal_sizes_at_prune_start(p);
        self.apply_prune_move_transforms(p);
        self.aborts(1)?;
        // The original writes the result into +2508 (0x64488f), and the constructor of a split child reads it.
        self.partitions[p].plan.identity_count = self.prune_identity(p);
        // The rules of the normals (lines 542 to 571), each one after an abort test. The original ignores their
        // results.
        self.aborts(1)?;
        self.prune_identical_normals(p);
        self.aborts(1)?;
        self.prune_circle_normals(p);
        self.aborts(1)?;
        self.prune_circle_normals_2(p);
        self.aborts(1)?;
        self.prune_circle_normals_3(p);
        self.aborts(1)?;
        self.process_normal_constraints(p);
        self.aborts(1)?;
        self.guard_process_zero_distance_rigid(p);
        self.imply_ellipse_cardinal_points(p);
        self.prune_reflexive(p);
        self.aborts(1)?;
        if !flags.simple_constraints {
            self.add_simple_constraints(fixed_ne);
            self.mark_defined_t_nodes(p);
        }
        // `DCM2_make_t_node_implications(1)` (line 601, module `t_nodes`): it gives `false` or stops. After a start
        // again, `DCM2_tan_tan_par_alignments` (line 608) runs: measured, it gives `false` and changes no node. Its
        // guard stops where it can act.
        flags.simple_constraints = self.make_t_node_implications(p, 1);
        if flags.alignments {
            self.guard_tan_tan_par_alignments(p);
        }
        self.prune_identical_parameter_equations(p);
        self.prune_identical(p, false);
        self.aborts(1)?;
        // `DCM2_replace_midpoint_with_identities` (line 623, the module `graph_rules::midpoint_identities`): the
        // result `true` starts the rules again.
        if self.replace_midpoint_with_identities(p) {
            return Err(PassStop::AgainAfterMidpoints);
        }
        if !flags.equivalents {
            self.add_equivalents(fixed_eq);
            self.add_equivalents_to_sets(fixed_eq);
        }
        // `DCM2_imply_equal_radii_from_rigid_radii` (line 635): the result `true` starts the rules again.
        if self.imply_equal_radii_from_rigid_radii(p) {
            return Err(PassStop::AgainAfterEqualRadii);
        }
        flags.equivalents = false;
        let counts = self.prune_equivalent(p, self.partitions[p].autocon_prune);
        // `DCM2_process_offset_angle_constraints` (line 660). With `true`, the original does not write the class counts
        // (line 665) and starts the rules again from 0x64694b.
        if self.process_offset_angle_constraints(p) {
            return Err(PassStop::AgainAfterEquivalents);
        }
        let plan = &mut self.partitions[p].plan;
        plan.class_counts = (counts.classes + counts.sum, counts.radius_classes);
        // `DCM2_process_scalable_sets(system, true)` (line 666) after the write of the class counts. The result `true`
        // also goes to 0x64694b (the `jnz` at 0x644c79).
        if self.process_scalable_sets(p, true) {
            return Err(PassStop::AgainAfterEquivalents);
        }
        // The 18 tests of the lines 679 to 939, with the rules of the lines 682 to 696, and the reads of the part
        // children at the lines 787 and 918. The loop of slot 253 and its test occur only without r14.
        self.aborts(1)?;
        if !flags.alignments {
            self.with_pp_handler(p, |s, handler| s.alignment_specified_stage(p, handler));
        }
        // `DCM2_prune_identical_equal_distances(unknown_list, global data)` (line 684, 0x644cd8). The call site writes
        // the result into `[rbp−0x1AD0]`: the result `false` keeps the value `false` of the line 601.
        if self.prune_identical_equal_distances(p) {
            return Err(PassStop::AgainAfterEqualDistances);
        }
        // `DCM2_align_imply::imply_parallels_from_symmetries` (line 691, the module `graph_rules::align_imply`) and
        // `DCM2_process_rigid_inequalities` (line 694). A result `true` goes to the same label (LABEL_313) as the line
        // 684.
        if self.with_pp_handler(p, |s, handler| s.imply_parallels_from_symmetries(p, handler))
            || self.process_rigid_inequalities(p)
        {
            return Err(PassStop::AgainAfterEqualDistances);
        }
        self.guard_occ_circle_radius_distances(p, true);
        self.prune_identical_pins(p);
        self.aborts(1)?;
        if !flags.last_result {
            again(self.implied_parallels_of_the_prune(p))?;
            self.aborts(1)?;
        }
        // `DCM2_effectively_fixed::process(unknown_list)` (line 787): the caller ignores the result.
        let _ = self.effectively_fixed_process(p);
        // `DCM2_identities_implied_by_equal_distances` (line 789, the module `identities_implied`): the result `true`
        // starts the rules again. The result `false` goes into r14.
        again(self.identities_implied_by_equal_distances(p))?;
        flags.last_result = false;
        // The tests of the lines 795 to 825 with `DCM2_add_implied_line_point_coincidences` (line 804) after the
        // second and `DCM2_prune_implied_identical_circles` (line 819) after the fourth,
        // `DCM2_imply_identical_ellipses` (line 828), and the tests of the lines 831 to 914.
        // `DCM2_tangency_implies_identical` (line 798, the module `graph_rules::tangency_identical`)
        // after the first test, and `DCM2_equivalent_and_symmetric` (line 813, the module
        // `graph_rules::equivalent_symmetric`) after the third.
        self.aborts(1)?;
        again(self.tangency_implies_identical(p))?;
        self.aborts(1)?;
        again(self.add_implied_line_point_coincidences(p))?;
        self.aborts(1)?;
        again(self.equivalent_and_symmetric(p))?;
        self.aborts(1)?;
        again(self.prune_implied_identical_circles(p))?;
        self.aborts(1)?;
        again(self.imply_identical_ellipses(p))?;
        // The abort test of the line 831, `DCM2_equivalent_and_patterned` (line 834, the module
        // `graph_rules::equivalent_patterned`), `DCM2_imply_collapsed_linear_pattern` (line 837, the module
        // `graph_rules::collapsed_linear`, with no abort test before it), the abort test of the line 840,
        // `DCM2_imply_identical_concentric_points` (line 843), and the tests of the lines 846 to 914.
        self.aborts(1)?;
        again(self.equivalent_and_patterned(p))?;
        again(self.imply_collapsed_linear_pattern(p))?;
        self.aborts(1)?;
        again(self.imply_identical_concentric_points(p))?;
        // The abort tests of the lines 846 and 855, `DCM2_symmetry_implies_identical` (line 858, the module
        // `graph_rules::symmetry_implies_identical`), and the tests of the lines 864 to 906.
        self.aborts(2)?;
        again(self.symmetry_implies_identical(p))?;
        // The abort test of the line 864, `DCM2_pin_implies_identical` (line 867, the module
        // `graph_rules::pin_identical`), the test of the line 870, `DCM2_pattern_implies_angle` (line 873, the module `graph_rules::pattern_angle`),
        // the test of the line 876, `DCM2_fixed_constraints_implied_by_midstars` (line 879), and the test of the line
        // 906.
        self.aborts(1)?;
        again(self.pin_implies_identical(p))?;
        self.aborts(1)?;
        again(self.pattern_implies_angle(p))?;
        self.aborts(2)?;
        // A start again from here on writes the result into `[rbp−0x1AE8]` (lines 924 and 1556).
        flags.late_rules = true;
        // `DCM2_satisfied_in_parallel_with_dependence::collect` and `DCM2_imply_in_parallel_with_dependence` (line
        // 909) occur only if `[rbp−0x1AE8]` is clear.
        if !flags.parallel_dependence {
            again(self.imply_in_parallel_with_dependence(p))?;
        }
        self.aborts(1)?;
        again(self.imply_constraints_to_pseudo_fixed_lines(p))?;
        self.aborts(1)?;
        self.reset_roots_of_the_prune(p);
        again(self.strip_zero_triangles(p, fixed_ne.list))?;
        // The tests of the lines 976 to 1020 with `DCM2_prune_imply_perpendiculars_from_circles_ellipses` (line 983)
        // after the first and `DCM2_equal_para_imply::imply` (line 1003) after the third,
        // `DCM2_constraints_implied_by_symmetry(.., true)` (line 1026), the test of the line 1033,
        // `DCM2_constraints_implied_by_pin` (line 1038), and the tests of the lines 1047 to 1106.
        // `DCM2_equal_para_imply::imply` gives only `false`.
        self.aborts(1)?;
        again(self.prune_imply_perpendiculars(p, true))?;
        // The test of the line 991, `DCM2_imply_prune_circle_tan_from_rigid_dist` (line 994, no port: refer to the
        // module `prune_rules`), and `DCM2_process_ellipse_cardinal_points` in its imply form (line 997).
        self.aborts(1)?;
        again(self.process_ellipse_cardinal_points(p, true))?;
        self.aborts(1)?;
        again(self.equal_para_imply(p))?;
        self.aborts(2)?;
        self.constraints_implied_by_symmetry(p)?;
        self.aborts(1)?;
        // `DCM2_imply_alignments_from_symmetry_q_classes` (line 1035, the module `graph_rules::symmetry_q_classes`).
        again(self.imply_alignments_from_symmetry_q_classes(p))?;
        again(self.constraints_implied_by_pin(p, fixed_ne.list))?;
        // `DCM2_imply_spline_control_constraints(unknown_list, system_dimension_list, false)` (line 1061) comes after
        // the third of the nine tests.
        // `DCM2_imply_pattern_misc` (line 1049, the module `graph_rules::imply_pattern_misc`) after the first test,
        // and `DCM2_add_implied_parallels` (line 1055, no change in the measure) after the second.
        self.aborts(1)?;
        again(self.imply_pattern_misc(p))?;
        self.aborts(2)?;
        let (unknown, system) = (self.partitions[p].unknown, self.partitions[p].system_dimensions);
        again(self.imply_spline_control_constraints(unknown, system, false))?;
        // The six tests of the lines 1063 thru 1106. The tests of the lines 1063 and 1070, `DCM2_imply_conic_coi`
        // (line 1073, a guard), the test of the line 1076, `DCM2_make_t_node_implications(2)` (line 1079, module
        // `t_nodes`), the test of the line 1082, `DCM2_rewrite_singular_cases_p1` (line 1085, the module
        // `graph_rules::singular_rewrite`), and the two tests of the lines 1097 and 1106 with the rules between them
        // (refer to the table of the module `prune_rules`).
        self.aborts(2)?;
        self.guard_imply_conic_coi(p);
        self.aborts(1)?;
        again(self.make_t_node_implications(p, 2))?;
        self.aborts(1)?;
        again(self.rewrite_singular_cases_p1(p))?;
        // `DCM2_rewrite_singular_cases_2` (line 1102) between the tests of the lines 1097 and 1106.
        self.aborts(1)?;
        again(self.rewrite_singular_cases_2(p))?;
        self.aborts(1)?;
        // Decompiled lines 1107 thru 1131: with the object +3280 (null in the port) or option 1038100,
        // `process_defined_classes(0, null)` (0x4bb430) inside `DCM2_temp_all_move_transforms(system,
        // "BEFORE_STRIPPING", false)`. The flag `v338` that the byte +12 of the types tables clears after the call is
        // read only for the object +3280.
        if self.globals.options.flag(X2D_BEHAVIOUR) {
            let applied = self.temp_apply_move_transforms(p);
            self.process_defined_classes(p, 0, None);
            self.end_temp_move_transforms(p, applied);
        }
        // The apply of the line 1139.
        self.apply_prune_move_transforms(p);
        if best {
            again(self.strip_zero_diamonds(p, true))?;
            self.aborts(1)?;
            self.aborts(2)?;
        }
        again(self.strip_zero_diamonds(p, false))?;
        // The test of the line 1193, the reset of the line 1197, `DCM2_symmetry_diamonds` (line 1199), the test of the
        // line 1208, `DCM2_constraints_implied_by_symmetry(.., false)` (line 1210), and the tests of the lines 1217 to
        // 1265.
        self.aborts(1)?;
        self.reset_prune_move_transforms(p);
        self.symmetry_diamond_tests(p)?;
        self.aborts(1)?;
        self.self_symmetry_triangles(p, false)?;
        self.aborts(1)?;
        // The pattern rules of the lines 1219 to 1261, each after its abort test.
        assert!(
            !self.pattern_diamonds(p),
            "the restart of prune_overconstrained after DCM2_pattern_diamonds (0x7e2030) comes with task B.4"
        );
        self.aborts(1)?;
        assert!(
            !self.identical_pattern_diamonds(p),
            "the restart of prune_overconstrained after DCM2_identical_pattern_diamonds (0x7dfe80) comes with task B.4"
        );
        // `DCM2_prune_implied_circle_on_curve(unknown_list, system_dimension_list)` (line 1232) after the first of the
        // four tests, then the test of the line 1240, `DCM2_replace_midpoints_with_symmetry` (line 1243, the module
        // `midpoint_symmetry`), and the tests of the lines 1246 and 1252.
        self.aborts(1)?;
        again(self.prune_implied_circle_on_curve(p, true))?;
        self.aborts(1)?;
        again(self.replace_midpoints_with_symmetry(p))?;
        self.aborts(1)?;
        // `DCM2_imply_from_midpoint_polygon` (line 1249, the module `graph_rules::midpoint_polygon`) gives `false`.
        self.imply_from_midpoint_polygon(p);
        self.aborts(1)?;
        again(self.pattern_implies_coincident(p, true))?;
        self.aborts(1)?;
        again(self.imply_identical_patterns(p))?;
        self.aborts(1)?;
        // `DCM2_simplify_2d_patterns` (line 1267), then the tests of the lines 1275 to 1496, with
        // `DCM2_symmetry_implies_pattern` (line 1277) and `DCM2_imply_equal_radius_pattern_diamonds` (line 1425).
        again(self.simplify_2d_patterns(p))?;
        self.aborts(1)?;
        again(self.symmetry_implies_pattern(p))?;
        // The test of the line 1281, `DCM2_constraints_implied_by_equal_distances` (line 1283, the module
        // `equal_distance_implied`), and 13 tests.
        self.aborts(1)?;
        again(self.constraints_implied_by_equal_distances(p))?;
        // The test of the line 1289, `DCM2_imply_redundant_tangents_to_profile` and
        // `DCM2_constraints_implied_by_equal_radii` (line 1295, the case 3 and the guard of the case 2), the tests of the lines 1302 and 1311,
        // `DCM2_constraints_implied_by_offsets` (line 1314), the tests of the lines 1322 and 1328,
        // `DCM2_prune_offset_equal_distances` (line 1331), the tests of the lines 1337 and 1342,
        // `DCM2_constraints_implied_by_zero_radius_circles` (line 1348), and the 6 tests of the lines 1353 to 1419.
        self.aborts(1)?;
        again(self.constraints_implied_by_equal_radii(p))?;
        self.aborts(2)?;
        again(self.constraints_implied_by_offsets(p, false))?;
        self.aborts(2)?;
        again(self.prune_offset_equal_distances(p, true))?;
        self.aborts(2)?;
        again(self.constraints_implied_by_zero_radius_circles(p))?;
        // The test of the line 1353, `DCM2_equal_distances_from_rigid_dimensions(.., 0, ..)` (line 1361, no change in
        // the measure) without the byte +19, `DCM2_merge_equal_distance(system, false)` (line 1368, the module
        // `equal_merge`), and the five tests of the lines 1371 to 1419.
        self.aborts(1)?;
        again(self.merge_equal_distance(p, false))?;
        self.aborts(5)?;
        again(self.imply_equal_radius_pattern_diamonds(p))?;
        // The test of the line 1428, `DCM2_imply_and_prune_conic_control_constraints(unknown_list,
        // system_dimension_list)` (line 1434, the module `graph_rules::conic_controls`), and the tests of the lines 1439
        // to 1496 with `DCM2_add_offset_equal_parameters` (line 1477) after the fourth. The original calls it there only
        // if `use_t_nodes` is true. `DCM2_imply_more_from_t_nodes` (line 1467, module `t_nodes`) comes after the
        // third test.
        self.aborts(1)?;
        let system = self.partitions[p].system_dimensions;
        again(self.imply_and_prune_conic_control_constraints(p, Some(system)))?;
        self.aborts(3)?;
        again(self.imply_more_from_t_nodes(p))?;
        self.aborts(1)?;
        if self.use_t_nodes(p) {
            again(self.add_offset_equal_parameters(p))?;
        }
        // `DCM2_imply_zero_radii` (line 1488) after the sixth test, and `DCM2_imply_half_hotdogs` (line 1498) after the
        // seventh.
        self.aborts(1)?;
        again(self.imply_zero_radii(p))?;
        self.aborts(1)?;
        again(self.imply_half_hotdogs(p))?;
        // `DCM2_merge_equal_distance(system, true)` (line 1501, the module `equal_merge`).
        again(self.merge_equal_distance(p, true))?;
        // The apply of the line 1508, before `DCM2_separate_rigid_splines` (line 1513).
        self.apply_prune_move_transforms(p);
        Ok(counts)
    }

    /// `apply_move_transforms(null)` ([`Self::apply_move_transforms`]) if the last command of `p` is 4 or 7 and the
    /// byte +2537 is clear: the decompiled lines 402, 527, 1139, 1508, and 1575 of `prune_overconstrained` (0x644410).
    /// O(n·m) in the moves and the circular pattern nodes.
    fn apply_prune_move_transforms(&mut self, p: Id<Partition>) {
        let q = &self.partitions[p];
        if matches!(q.last_command, 4 | 7) && !q.move_transforms_applied {
            self.apply_move_transforms(p);
        }
    }

    /// The constructor of `DCM2_temp_all_move_transforms(system, name, false)` (0x702660): it keeps the byte +2537
    /// and, if the byte is clear, calls `apply_move_transforms(null)` ([`Self::apply_move_transforms`], which acts only
    /// for the last commands 4 and 7). The result is the kept byte. O(n·m) in the moves.
    pub(crate) fn temp_apply_move_transforms(&mut self, p: Id<Partition>) -> bool {
        let applied = self.partitions[p].move_transforms_applied;
        if !applied {
            self.apply_move_transforms(p);
        }
        applied
    }

    /// The destructor of `DCM2_temp_all_move_transforms` (0x7026b0) with the byte `applied` of its constructor: a
    /// kept byte with the byte +2537 clear calls `apply_move_transforms(null)`, and a clear kept byte with the byte
    /// +2537 set calls `reset_move_transforms(null)`. O(n·m) in the moves.
    pub(crate) fn end_temp_move_transforms(&mut self, p: Id<Partition>, applied: bool) {
        let now = self.partitions[p].move_transforms_applied;
        if applied && !now {
            self.apply_move_transforms(p);
        } else if !applied && now {
            self.reset_move_transforms(p);
        }
    }

    /// `reset_move_transforms(null)` ([`Self::reset_move_transforms`]) if the last command of `p` is 4 or 7 and the
    /// byte +2537 is set: the decompiled lines 1197, 1562, and 2049 of `prune_overconstrained` (0x644410). The result
    /// is `true` if the reset occurs. O(n·m) in the moves and the circular pattern nodes.
    fn reset_prune_move_transforms(&mut self, p: Id<Partition>) -> bool {
        let q = &self.partitions[p];
        matches!(q.last_command, 4 | 7) && q.move_transforms_applied && self.reset_move_transforms(p)
    }

    /// The decompiled lines 941 to 962 of `prune_overconstrained` (0x644410), before `DCM2_strip_zero_triangles`. If
    /// the last command of `p` is 4 or 7 and the byte +2537 is set: `reset_move_transforms(null)`, then for each d
    /// node of `system_dimension_list` from the head, slot 60 (`set_root_number(1)`, [`Self::set_root_number_ref`])
    /// and `set_circle_root()` ([`Self::set_circle_root`]). The two functions read the fixed geometries with no cache.
    /// O(d) in the d nodes of the list, plus the root functions.
    ///
    /// Measured with `gdb` in the CAD seed 11625 (size 30): in `DCM_move_and_evaluate`, the reset comes from 0x647f4b,
    /// and the calls of the loop from 0x647f70 and 0x647f78. The PARALLEL and COINCIDENT d nodes of a fixed line read
    /// its direction and its base point there.
    fn reset_roots_of_the_prune(&mut self, p: Id<Partition>) {
        if !self.reset_prune_move_transforms(p) {
            return;
        }
        for d in nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].system_dimensions) {
            self.set_root_number_ref(d, 1);
            self.set_circle_root(d);
        }
    }

    /// Do `n` abort tests ([`Self::abort_tests`]) in a pass of the rules: the stop [`PassStop::Abort`] at the first
    /// abort. O(n).
    fn aborts(&mut self, n: usize) -> Pass {
        abort_if(self.abort_tests(n))
    }

    /// Do `n` abort tests ([`Self::user_abort`]) one after the other, as the chain of the rules of
    /// `prune_overconstrained` does when each rule gives `false`. The result is `true` at the first abort, and the
    /// tests after it do not occur. O(n).
    fn abort_tests(&mut self, n: usize) -> bool {
        (0..n).any(|_| self.user_abort(false))
    }

    /// `DCM2_constraints_implied_by_symmetry(system, list, true)` (0xa7ca30, decompiled line 1026 of
    /// `prune_overconstrained`): the rules before `self_symmetry_triangles`, [`Self::self_symmetry_triangles`], and the
    /// rules after it (the module `graph_rules::implied_by_symmetry`). The result is [`PassStop::Again`] if a rule
    /// made a d node, and [`PassStop::Abort`] at an abort. O(d·b²) plus the rules.
    ///
    /// # Panics
    ///
    /// As the rules and their guards.
    fn constraints_implied_by_symmetry(&mut self, p: Id<Partition>) -> Pass {
        again(self.implied_by_symmetry_before_triangles(p))?;
        self.self_symmetry_triangles(p, true)?;
        again(self.implied_by_symmetry_after_triangles(p))
    }

    /// `self_symmetry_triangles(system_dimension_list, system_dimension_list, a3)` (0xa7c860) with its abort tests.
    /// The result is [`PassStop::Abort`] at an abort. O(d) in the d nodes of `system_dimension_list`, plus the rules.
    ///
    /// `DCM2_constraints_implied_by_symmetry(system, list, a3)` (0xa7ca30) calls it, at the decompiled line 1026 of
    /// `prune_overconstrained` with `a3` true and at the line 1210 with `a3` false. With `a3`, the function first walks
    /// the list, and then walks it again. Without `a3`, only the second walk occurs. Each walk does one abort test
    /// before each d node, also before a passive one, and an abort stops the function. With `a3`, the caller first
    /// does the rules of the symmetry stars (lines 291 to 713), which have no abort test.
    ///
    /// After the abort test of a d node of the type 41 (a symmetry star) with an active first bond, the first walk
    /// runs [`Self::parallel_geometry_symmetry_of`], and the second walk runs [`Self::self_symmetry_triangle`], with
    /// `system_dimension_list` as the list of the new d nodes. The original adds the results of the two walks, and gives `true` (a start again of the rules,
    /// [`PassStop::Again`]) if the sum is more than 0. The measure of `b4_comsol` with `gdb` sees 8, 8, and 8 tests for
    /// the 8 d nodes of its list, and no change of the rules in the prune.
    ///
    /// The new d nodes go to the head of the list. Each walk stops when it gets to the head again, thus a walk does
    /// not visit its own new d nodes. The second walk starts at the head after the first walk, thus it visits the new
    /// d nodes of the first walk (and does an abort test for each one).
    ///
    /// # Panics
    ///
    /// As the two rules.
    fn self_symmetry_triangles(&mut self, p: Id<Partition>, a3: bool) -> Pass {
        let system = self.partitions[p].system_dimensions;
        let star =
            |s: &Self, d: Id<DNode>| s.d_nodes[d].kind.0 == SYMMETRY_STAR && !s.bonds[s.d_nodes[d].bonds[0]].passive;
        let mut made = 0;
        if a3 {
            for d in nodes_of(&self.d_nodes, &self.d_lists, system) {
                self.aborts(1)?;
                if star(self, d) {
                    made += self.parallel_geometry_symmetry_of(d, system);
                }
            }
        }
        for d in nodes_of(&self.d_nodes, &self.d_lists, system) {
            self.aborts(1)?;
            if star(self, d) {
                made += self.self_symmetry_triangle(d, a3, system);
            }
        }
        again(made > 0)
    }

    /// The abort tests of `DCM2_symmetry_diamonds(unknown_list, dimension_list, system_dimension_list, global data)`
    /// (0xa79340, decompiled line 1199 of `prune_overconstrained`). O(n + d), plus the rules.
    ///
    /// The function returns at once if the count of the SYMMETRIC constraints (global data +52) is 0, or if
    /// `unknown_list` is empty. Else it puts each d node of the type 41 with an active first bond (+120, +52 is not 1)
    /// of `system_dimension_list` onto a stack, and does one abort test before each d node of the stack.
    ///
    /// The stack gives the d nodes from its top, thus in the opposite sequence of the list. After each test, a d node
    /// with an active first bond gets its rules ([`Self::symmetry_diamond_rules`]): the guard of the TANGENT rule and
    /// the diamond rule. The third star d node of each new SYMMETRIC goes onto the top of the stack, thus it is the
    /// next d node. The original returns `true` if the rules made a d node: the prune starts again (`LABEL_335`). An
    /// abort stops the walk: with no new d node, the abort test that follows the call in `prune_overconstrained` also
    /// aborts.
    fn symmetry_diamond_tests(&mut self, p: Id<Partition>) -> Pass {
        let q = &self.partitions[p];
        if q.global_data.symmetric == 0 || self.g_lists[q.unknown].is_empty() {
            return Ok(());
        }
        let mut stack: Vec<Id<DNode>> = nodes_of(&self.d_nodes, &self.d_lists, q.system_dimensions)
            .into_iter()
            .filter(|&d| self.d_nodes[d].kind.0 == SYMMETRY_STAR && !self.bonds[self.d_nodes[d].bonds[0]].passive)
            .collect();
        let mut made = 0;
        while let Some(d) = stack.pop() {
            if self.user_abort(false) {
                return if made > 0 {
                    Err(PassStop::Again)
                } else {
                    Err(PassStop::Abort)
                };
            }
            if self.bonds[self.d_nodes[d].bonds[0]].passive {
                continue;
            }
            made += self.symmetry_diamond_rules(p, d, &mut stack).0;
        }
        again(made > 0)
    }

    /// The abort tests of `DCM2_strip_zero_triangles(dimension_list, system_dimension_list, d_fixed_ne)` (0xa3dc60,
    /// decompiled line 969 of `prune_overconstrained`). O(d).
    ///
    /// The function calls the static `strip_zero_triangles(list, system_dimension_list)` (0xa288e0) on "d_fixed_ne",
    /// on `dimension_list`, and on `system_dimension_list`, in this order. That function tests for an abort before
    /// each d node of the list, also before a passive one, and an abort stops the list. Then
    /// `strip_zero_circle_line_point_triangle` runs with no abort test.
    ///
    /// The rules of the d nodes are in the module `zero_triangles` ([`Self::strip_all_zero_triangles`]). The result is
    /// `true` if a rule acts: the rules start again (`LABEL_335`).
    fn strip_zero_triangles(&mut self, p: Id<Partition>, fixed_ne: Id<NodeList<DNode>>) -> bool {
        self.strip_all_zero_triangles(p, fixed_ne)
    }

    /// The search and the abort tests of `DCM2_strip_zero_diamonds(unknown_list, system_dimension_list, a3)` (0x37d230)
    /// for the slice. O(n·b² + d), plus the search.
    ///
    /// If `unknown_list` is not empty, the function calls `DCM2_zero_diamonds::find_all_diamonds` (0x37cfa0,
    /// decompiled lines 31 to 113). That function counts the lines (type 1), the points (type 0), and the circles
    /// (type 2) of `unknown_list`. The type 12 is not counted: the block at 0x37d210 compares it with 2 again, and
    /// goes to the next node. It returns with no abort test if the list has no line, or no point and no circle. If
    /// the list has points and no circle, it also returns if `DCM2_any_po_li_coincidents_between_unfixed::any_found`
    /// (0x419490) is false. Else the search of the module `graph_rules/zero_diamonds.rs`
    /// ([`Self::find_all_diamonds`]) finds the zero diamonds, `order_stacks` (0x377810) does one abort test for each
    /// zero diamond, and the function does one abort test at its end.
    ///
    /// Interpretation: `any_found` is true if a COINCIDENT d node of `dimension_list` or `system_dimension_list`
    /// connects a point and a line. Its search `do_search` (0x419030) uses the type classes, which the port does not
    /// have. Measured with `abort_dcm`: the models with points, lines, no circle, and such a d node
    /// (`k6_point_line_distance` and `k6_point_on_line`) get the test. A model with a fixed line and two points with
    /// three distances, and no COINCIDENT, does not get it. A model with a line, a fixed circle, a point, and no
    /// COINCIDENT gets it (the circle branch). The last two models were temporary probes, not scenario files.
    ///
    /// A node with a sub-list (slot 26, a set) adds the counts of its members (`count_middles_and_ends`, 0x37eb00,
    /// [`Self::count_middles_and_ends`]). The early returns of the counts are in `find_all_diamonds`, thus the circle
    /// loop after the search ([`Self::zero_diamond_circles`]) also runs after them. The result is `true` if the impose
    /// of the search and the circle loop make a new constraint (the sum `all_diamonds` + the acts of the loop is more
    /// than 0, decompiled line 781): the caller then starts the rules again (`LABEL_335`).
    ///
    /// Before the search (decompiled lines 176 thru 267), without option 1038100 and with the system +3280 null (always
    /// in the port), each fixed node (+140 is 0) that is not a set (the type bits 0x4000380) goes from the head of
    /// `unknown_list` to a temporary list, and the list goes back to the head of `unknown_list`
    /// (`DCM2_node_list::move_to_list`): thus the fixed nodes come first, in their sequence. Refer to
    /// [`Self::zero_diamonds_fixed_nodes_first`]. Measured with `gdb` in the wide seed 6539: the fixed point goes in
    /// front of the internal rigid set, and the unresolved list keeps that sequence.
    ///
    /// Measured with `gdb` in `x2_comsol_circles`: in the solves at the aborts 8825 and 9620, the search finds one zero
    /// diamond of two lines tangent to two circles, `order_stacks` does its abort test, and
    /// `impose_coincidents_from_stacks` (0x37bbf0) gives 0 with no new d node. In that scenario, the circle loop after
    /// the search (0x37d673) sees four COINCIDENT bonds of a circle at each of approximately 30 calls, and its third
    /// `store_all_active` (0x37d8a3) occurs in the solves at the aborts 4113, 4790, 5625, 6398, 7180, 7955, 8827, and
    /// 9622. No `make_constraint` (0x5f0ff0, 0x5f12d0, 0x6003f0) occurs in these solves between the search and the
    /// end of the function.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::find_all_diamonds`].
    fn strip_zero_diamonds(&mut self, p: Id<Partition>, a3: bool) -> bool {
        let unknown = self.partitions[p].unknown;
        if self.g_lists[unknown].head().is_none() {
            return false;
        }
        if !self.globals.options.flag(X2D_BEHAVIOUR) {
            self.zero_diamonds_fixed_nodes_first(unknown);
        }
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, unknown);
        let mut counts = [0_usize; 3];
        for &g in &nodes {
            self.count_middles_and_ends(g, &mut counts);
        }
        let [lines, points, circles] = counts;
        let search = lines > 0 && points + circles > 0 && (circles > 0 || self.point_line_coincident(p));
        let found = if search {
            self.find_all_diamonds(p, &nodes, a3)
        } else {
            0
        };
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, unknown);
        found + self.zero_diamond_circles(p, &nodes) > 0
    }

    /// The fixed list of `DCM2_strip_zero_diamonds` (0x37d230, decompiled lines 180 thru 267): each fixed node (+140 is
    /// 0) of `unknown` that is not a set (the type bits 0x4000380), from the head, goes to the head of the list
    /// "strip_zero_diamonds::fixed_g_list" (slot 20). Then `DCM2_node_list::move_to_list` moves the head of that list to
    /// the head of `unknown` until it is empty. Thus the fixed nodes come first in `unknown`, in their sequence. O(n).
    ///
    /// Between the two moves, with option 10510 not more than 0 (and the manager globals byte +16 and option 1038100
    /// both 0), a fixed line with active bonds gets an ANGLE d node (`make_constraint` of the type 1) to each later
    /// fixed line that is not parallel and not perpendicular to it.
    ///
    /// # Panics
    ///
    /// For that ANGLE step with two fixed lines (task C.1gk).
    fn zero_diamonds_fixed_nodes_first(&mut self, unknown: Id<NodeList<GNode>>) {
        let fixed: Vec<Id<GNode>> = nodes_of(&self.g_nodes, &self.g_lists, unknown)
            .into_iter()
            .filter(|&g| self.g_nodes[g].fixed == FixedState::FIXED && self.geometry(g).type_bit & SET_BITS == 0)
            .collect();
        let lines = fixed
            .iter()
            .filter(|&&g| self.geometry(g).kind == GeometryKind::LINE)
            .count();
        assert!(
            self.use_type_classes() || lines < 2,
            "the ANGLE d nodes between fixed lines of DCM2_strip_zero_diamonds (0x37d230) come with task C.1gk"
        );
        // The temporary list holds the nodes in the opposite sequence, and the moves back give the sequence again.
        let temp = self.g_lists.insert(NodeList::new());
        for &g in &fixed {
            move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(temp), None);
        }
        while let Some(g) = self.g_lists[temp].head() {
            move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(unknown), None);
        }
        self.g_lists.remove(temp);
    }

    /// The counts of `DCM2_zero_diamonds::find_all_diamonds` (0x37cfa0) and of
    /// `DCM2_zero_diamond_optimiser::count_middles_and_ends` (0x37eb00) for the node `g`: the lines, the points, and the
    /// circles (the types 1, 0, and 2). A node with a sub-list (slot 26, a set) adds the counts of its members, in any
    /// depth. The type 12 does not count. O(m) in the members.
    fn count_middles_and_ends(&self, g: Id<GNode>, counts: &mut [usize; 3]) {
        if let Some(members) = self.g_nodes[g].app_set.as_deref().map(|data| data.members) {
            for m in nodes_of(&self.g_nodes, &self.g_lists, members) {
                self.count_middles_and_ends(m, counts);
            }
            return;
        }
        match self.geometry(g).kind {
            GeometryKind::LINE => counts[0] += 1,
            GeometryKind::POINT => counts[1] += 1,
            GeometryKind::CIRCLE => counts[2] += 1,
            _ => {}
        }
    }

    /// `DCM2_any_po_li_coincidents_between_unfixed::any_found(unknown_list)` (0x419490) of the partition `p`: the
    /// search `do_search` (0x419030), because each caller makes a new object with an empty cache. O(n + i) for n nodes
    /// and i bond items of their classes.
    ///
    /// 1. An empty `unknown_list` gives `true`.
    /// 2. Without `use_type_classes` (the manager globals byte +16, option 1038100, or option 10510 more than 0), the
    ///    result is `true` with no search.
    /// 3. `cache_type_classes` (0x418ee0) collects four sets of classes of the active types tables, each class one
    ///    time: the position classes (512) of the points (the type 0) with no fixed member, the position classes with a
    ///    fixed member, and the same two sets of the line classes (1025) of the lines (the type 1). A node with a
    ///    member list (slot 26, a set) gives the classes of its members. A fixed member is a member with the global
    ///    fixed state 0 (`DCM2_type_class::has_fixed_member`, 0xb33d90).
    /// 4. With no free point class and no free line class, the result is `false`. Else the result is `true` if a bond
    ///    item of a free point class has an active COINCIDENT d node (the first bond +120 is not passive) whose other
    ///    item is in a free line class or in a fixed line class, or if a bond item of a fixed point class has such a d
    ///    node to a free line class.
    ///
    /// Measured with the abort tests of the COMSOL session 24062: the unknown list has points and lines, a COINCIDENT
    /// joins two fixed geometries, and the original does no search of `find_all_diamonds` and no abort test in it.
    ///
    /// With types tables that are not complete (a mark of the make), the port cannot read the classes. It then gives
    /// the earlier approximation: a COINCIDENT d node of `dimension_list` or `system_dimension_list` connects a point
    /// and a line.
    pub(in crate::system) fn point_line_coincident(&self, p: Id<Partition>) -> bool {
        let q = &self.partitions[p];
        let unknown = nodes_of(&self.g_nodes, &self.g_lists, q.unknown);
        if unknown.is_empty() || !self.use_type_classes() {
            return true;
        }
        let tt = self.active_tt(p);
        if !self.type_classes.marks(p, tt).is_empty() {
            return [q.dimensions, q.system_dimensions].into_iter().any(|list| {
                nodes_of(&self.d_nodes, &self.d_lists, list).into_iter().any(|d| {
                    let node = &self.d_nodes[d];
                    let mut kinds = node.bonds.map(|h| self.geometry(self.bonds[h].g_node).kind);
                    kinds.sort_by_key(|kind| kind.0);
                    node.kind.0 == COINCIDENT && kinds == [GeometryKind::POINT, GeometryKind::LINE]
                })
            });
        }
        let classes = |kind: GeometryKind, comp: GComp, fixed: bool| {
            let mut out: Vec<Id<TypeClass>> = Vec::new();
            self.po_li_cache_type_classes(&unknown, kind, comp, fixed, tt, &mut out);
            out
        };
        let free_points = classes(GeometryKind::POINT, GComp::POSITION, false);
        let fixed_points = classes(GeometryKind::POINT, GComp::POSITION, true);
        let free_lines = classes(GeometryKind::LINE, GComp::LINE, false);
        let fixed_lines = classes(GeometryKind::LINE, GComp::LINE, true);
        if free_lines.is_empty() && free_points.is_empty() {
            return false;
        }
        self.po_li_any_coincidents(&free_points, &free_lines)
            || self.po_li_any_coincidents(&free_points, &fixed_lines)
            || self.po_li_any_coincidents(&fixed_points, &free_lines)
    }

    /// `DCM2_any_po_li_coincidents_between_unfixed::cache_type_classes(set, list, type, comp, fixed)` (0x418ee0): the
    /// classes of the component `comp` of the nodes of the type `kind` in `nodes`, from the head, with a fixed member
    /// if `fixed`, else with no fixed member. Each class goes one time into `out`, in the order of the first push. A
    /// node with a member list (slot 26) gives the classes of its members. O(n·m) for n nodes and m members of a class.
    fn po_li_cache_type_classes(
        &self,
        nodes: &[Id<GNode>],
        kind: GeometryKind,
        comp: GComp,
        fixed: bool,
        tt: u8,
        out: &mut Vec<Id<TypeClass>>,
    ) {
        for &g in nodes {
            if let Some(members) = self.g_nodes[g].app_set.as_deref().map(|data| data.members) {
                let members = nodes_of(&self.g_nodes, &self.g_lists, members);
                self.po_li_cache_type_classes(&members, kind, comp, fixed, tt, out);
                continue;
            }
            if self.geometry(g).kind != kind {
                continue;
            }
            let Some(c) = self.type_classes.type_class(g, comp, tt) else {
                continue;
            };
            let has_fixed = (self.type_classes.class(c).members.iter()).any(|&m| self.global_fixed_state(m) == 0);
            if has_fixed == fixed && !out.contains(&c) {
                out.push(c);
            }
        }
    }

    /// `DCM2_any_po_li_coincidents_between_unfixed::any_coincidents(a, b)` (0x419400) and the same loops of
    /// `do_search`: `true` if a bond item of a class of `from` has an active COINCIDENT d node (the first bond is not
    /// passive) whose other item is in a class of `to`. O(c·i) for c classes with i items.
    fn po_li_any_coincidents(&self, from: &[Id<TypeClass>], to: &[Id<TypeClass>]) -> bool {
        from.iter().any(|&c| {
            self.type_classes.class(c).items.iter().any(|&t| {
                let Some(item) = self.type_classes.item(t) else {
                    return false;
                };
                let d = self.bonds[item.bond].d_node;
                let node = &self.d_nodes[d];
                let other = item.partner.and_then(|o| self.type_classes.item(o)).map(|o| o.class);
                !self.bonds[node.bonds[0]].passive
                    && node.kind.0 == COINCIDENT
                    && other.is_some_and(|o| to.contains(&o))
            })
        })
    }

    /// `DCM2_idimension_system::prune_equivalent(list, &a2, &a3, a4)` (0x632f70 and its part 0x62eb20) on
    /// `unknown_list`. O(n) calls of `partition_geometry`.
    ///
    /// The classes of each node become 0. If the global data counts a fixed (+0) or a frozen (+4) node, a first
    /// pass runs `partition_geometry(n, c, &r, &s, true, a4)` on each fixed or frozen node (+140 ≤ 1) from the
    /// head, and the classes become 0 again. This pass reads only the between-fixed d nodes (bit 2 of +296), and it
    /// makes a redundant one passive (a stop of the port). Then the second pass runs `partition_geometry(n, c, &r, &s,
    /// false, a4)` on each node from the head, with c and r from 1, and adds s to the sum. The result is c − 1 and
    /// r − 1. `DCM2_baddata::zero` on global data +224 empties the conflicting parallel classes after the reset of the
    /// classes.
    pub fn prune_equivalent(&mut self, p: Id<Partition>, a4: bool) -> EquivalenceCounts {
        let unknown = self.partitions[p].unknown;
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, unknown);
        if nodes.is_empty() {
            return EquivalenceCounts::default();
        }
        self.reset_equivalence_classes(&nodes);
        self.partitions[p].conflicting_par_nos.clear();
        let data = &self.partitions[p].global_data;
        if data.fixed > 0 || data.frozen > 0 {
            let (mut class, mut radius, mut out) = (1, 1, 0);
            for &g in &nodes {
                // The unsigned test +140 <= 1: fixed (0) or frozen (1).
                if (0..=1).contains(&self.g_nodes[g].fixed.0) {
                    class = self.partition_geometry(g, class, &mut radius, &mut out, true, a4);
                }
            }
            self.reset_equivalence_classes(&nodes);
        }
        let (mut class, mut radius, mut sum) = (1, 1, 0);
        for &g in &nodes {
            let mut out = 0;
            class = self.partition_geometry(g, class, &mut radius, &mut out, false, a4);
            sum += out;
        }
        EquivalenceCounts {
            classes: class - 1,
            sum,
            radius_classes: radius - 1,
        }
    }

    /// `DCM2_g_node_list::reset_equivalence_classes()` (0x727750): `DCM2_g_node::reset_equivalence_classes`
    /// (0x5e82e0) writes 0 into the 16 bytes +148 to +163 of each node. Then the member list of a set g node (slot 26,
    /// `glist`) gets the same function, before the next node. O(n) in the nodes and the members of their sets.
    ///
    /// Measured with `gdb` in the generated wide model of seed 4811 (the solve before the evaluate of step 4578):
    /// `partition_set_geometry` of the internal rigid set of a spline gives the classes 3 thru 6 to its members,
    /// thus the classes of the members of the solve before do not stay.
    pub(crate) fn reset_equivalence_classes(&mut self, nodes: &[Id<GNode>]) {
        for &g in nodes {
            self.g_nodes[g].classes = [0; 4];
            if let Some(members) = self.g_nodes[g].app_set.as_ref().map(|data| data.members) {
                let members = nodes_of(&self.g_nodes, &self.g_lists, members);
                self.reset_equivalence_classes(&members);
            }
        }
    }

    /// `DCM2_g_node::partition_geometry(a1, &a2, &a3, a4, a5)` (0x493ac0): the classes of one node. The result is
    /// the next free class. `a2` is the next free class of the distances and the equal radii. `a3` gets the count
    /// of the parallel partition (0 for the other types). O(b) for b bonds, plus the recursion.
    ///
    /// | Type | Work |
    /// |---|---|
    /// | 0 (point), 17 | `a1 + partition_concentrics(a1, a4)` |
    /// | 1 (line) | `a1 + partition_parallels(a1, &a3, a4)`, then `a2 += partition_distances(a2)` |
    /// | 2 (circle), 12 | `a1 + partition_concentrics(a1, a4)`, then `a2 += partition_equal_radii(a2, a4)` |
    /// | 4 thru 6, 16 | `a1 + partition_parallels(a1, &a3, a4)` |
    /// | 7 thru 10 (the sets) | [`Self::partition_set_geometry`] |
    /// | other | `a1` |
    ///
    /// # Panics
    ///
    /// For the type 4 (the parametric curve): tasks B.3 to B.5. The types 5 (a spline), 6 (a conic), and 16 (a linear
    /// pattern) go to `partition_parallels`.
    pub(super) fn partition_geometry(
        &mut self,
        g: Id<GNode>,
        a1: i32,
        a2: &mut i32,
        a3: &mut i32,
        a4: bool,
        a5: bool,
    ) -> i32 {
        *a3 = 0;
        match self.geometry(g).kind.0 {
            0 | 17 => a1 + i32::from(self.partition_concentrics(g, a1, a4, None)),
            1 => {
                let class = a1 + i32::from(self.partition_parallels(g, a1, a3, a4, None));
                *a2 += self.partition_distances(g, *a2, None);
                class
            }
            2 | 12 => {
                let class = a1 + i32::from(self.partition_concentrics(g, a1, a4, None));
                *a2 += self.partition_equal_radii(g, *a2, a4);
                class
            }
            // The parametric curve (4), the spline (5), the conic (6), and the linear pattern (16) share one case.
            4..=6 | 16 => a1 + i32::from(self.partition_parallels(g, a1, a3, a4, None)),
            3 => {
                let parallel = a1 + i32::from(self.partition_parallels(g, a1, a3, a4, None));
                let class = parallel + i32::from(self.partition_concentrics(g, parallel, a4, None));
                *a2 += self.partition_equal_ell_rad(g, EQUAL_MAJOR_RADIUS, *a2, a4, None);
                *a2 += self.partition_equal_ell_rad(g, EQUAL_MINOR_RADIUS, *a2, a4, None);
                class
            }
            7..=10 => self.partition_set_geometry(g, a1, a2, a3, a4, a5),
            _ => a1,
        }
    }

    /// The case of the sets (the types 7 thru 10) of `partition_geometry` (0x493ac0). O(m) in the members, plus the
    /// recursion.
    ///
    /// The parallel class (+148) of the set gets a1, and the concentric class (+152) gets a1 + 1. Then each member,
    /// from the head of the member list, with an active bond (the count +16 of +168), or that is fixed (+140 is 0), or
    /// with `a5`, gets `partition_geometry(next, a2, a3, a4, false)` with the next free class from a1 + 2. a3 gets the
    /// sum of the counts of the members.
    ///
    /// Measured with `gdb` in the generated wide model of seed 4811: the internal rigid set of a spline has the
    /// members 6, 5, 9, 8, 7, and 4. The free points 6 and 5 have no active bond, thus only the fixed spline 9 and the
    /// points 8, 7, and 4 get classes (3 thru 6).
    fn partition_set_geometry(&mut self, g: Id<GNode>, a1: i32, a2: &mut i32, a3: &mut i32, a4: bool, a5: bool) -> i32 {
        self.g_nodes[g].classes[0] = a1;
        self.g_nodes[g].classes[1] = a1 + 1;
        let mut next = a1 + 2;
        let mut sum = 0;
        for m in self.set_members(g) {
            let member = &self.g_nodes[m];
            if member.bond_counts.0[0] != 0 || member.fixed == FixedState::FIXED || a5 {
                next = self.partition_geometry(m, next, a2, a3, a4, false);
                sum += *a3;
            }
        }
        *a3 = sum;
        next
    }

    /// `DCM2_g_node::partition_concentrics(a1, a2, from)` (0x48de50): the concentric class (+152) of a node and of
    /// the nodes that an identity or a CONCENTRIC joins to it. The result is `false` if the node has a class
    /// already. O(b) for b bonds, plus the recursion.
    ///
    /// In the second pass (`a2` false), a node with no class gets the mark a1 + 1, and
    /// `concentric_unbreakable_class(partner, mark)` runs for each unbreakable bond of its active bonds (decompiled
    /// lines 55 to 83, refer to [`Self::concentric_unbreakable`]). A node with the mark continues with no flood, and
    /// a node with a different class stops. Then the node gets a1. A fixed or frozen node (+140 ≤ 1), or a member of
    /// a set (`my_set(false)`, 0x48e0e8), then runs [`Self::fixed_identities`] (lines 84 to 108). Measured with `gdb`
    /// in the wide model 10549 (the evaluate after `DCM_add_r(app#87)`): the point 4 of a set with the status 2 goes
    /// through the identity to the point 16 before its CONCENTRIC to the point 11, thus that CONCENTRIC is redundant.
    ///
    /// Then the loop over the active bonds ([`Self::concentric_bonds`]). The first pass (`a2` true) reads only the
    /// between-fixed d nodes (bit 2 of +296): a between-fixed CONCENTRIC gives its class to the partner.
    ///
    /// # Panics
    ///
    /// As [`Self::concentric_bonds`].
    pub(super) fn partition_concentrics(&mut self, g: Id<GNode>, a1: i32, a2: bool, from: Option<Id<DNode>>) -> bool {
        let class = self.g_nodes[g].classes[1];
        let mark = a1 + 1;
        if a2 {
            if class != 0 {
                return false;
            }
        } else {
            if class != 0 {
                if class != mark {
                    return false;
                }
            } else if a1 != -1 {
                self.g_nodes[g].classes[1] = mark;
                for h in self.active_bonds(g) {
                    if self.concentric_unbreakable(self.bonds[h].d_node) {
                        let other = self.other_node(h);
                        self.concentric_unbreakable_class(other, mark);
                    }
                }
            }
            self.g_nodes[g].classes[1] = a1;
            if (0..=1).contains(&self.g_nodes[g].fixed.0) || self.my_set(g).is_some() {
                self.fixed_identities(g, a1, mark);
            }
        }
        self.g_nodes[g].classes[1] = a1;
        self.concentric_bonds(g, a1, a2, from);
        true
    }

    /// The loop of `partition_concentrics` (0x48de50, decompiled lines 115 to 185) over the active bonds of `g` from
    /// the head, without the bond of `from`, for the d nodes with the bit 2 of +296 equal to `a2`. O(b) for b bonds,
    /// plus the recursion.
    ///
    /// A CONCENTRIC to a node of the class a1 or of the mark a1 + 1 is redundant, and a CONCENTRIC to a different node
    /// and an identity recurse. A CONCENTRIC between two points is an identity of the type 6 (`just_constructed`).
    ///
    /// The loop counts the visited bonds against the active count (+16), which it reads again after each recursion and
    /// each prune. A recursion can prune a bond of `g` (measured in `x2_comsol_circles`: the walk from the point F goes
    /// through the new IDENTICAL of `DCM2_imply_identical_concentric_points` and back to the circle of F, which prunes
    /// the CONCENTRIC of F), thus the loop follows the cursor of the original. For a redundant CONCENTRIC, the loop
    /// keeps the next bond, calls slot 58 (`DCM2_d_node::prune(14)`, 0x4145f0, measured), and continues from the
    /// bond before the kept one: the passive bond goes to the tail of the list. The count increases only if the prune
    /// gives `false`. In the first pass (`a2` true), `DCM2_d_node::make_passive` (0x4077b0) replaces the prune, and
    /// the count does not increase (measured with `gdb` at 0x48e113 in the CAD model of the seed 5859).
    ///
    /// # Panics
    ///
    /// As [`Self::prune_redundant_concentric`]: task L.3.
    fn concentric_bonds(&mut self, g: Id<GNode>, a1: i32, a2: bool, from: Option<Id<DNode>>) {
        let mark = a1 + 1;
        let list = self.g_nodes[g].bonds;
        let mut active = self.g_nodes[g].bond_counts.0[0];
        let mut visited = 0;
        let mut cursor = self.bond_lists[list].head();
        while let Some(h) = cursor.filter(|_| active > 0) {
            let d = self.bonds[h].d_node;
            let mut h = h;
            if Some(d) == from || a2 != (self.d_nodes[d].flags & D_BETWEEN_FIXED != 0) {
                visited += 1;
            } else {
                let other = self.other_node(h);
                let other_class = self.g_nodes[other].classes[1];
                let concentric = self.d_nodes[d].kind.0 == CONCENTRIC;
                if concentric && (other_class == a1 || other_class == mark) {
                    let next = self.next_bond(h);
                    if a2 {
                        self.make_passive(d);
                    } else {
                        visited += i32::from(!self.prune_redundant_concentric(d));
                    }
                    h = self.bonds[next]
                        .links
                        .prev()
                        .expect("a bond of a circular list has a previous bond");
                } else {
                    visited += 1;
                    if concentric || self.d_nodes[d].flags & D_IDENTITY != 0 {
                        self.partition_concentrics(other, a1, a2, Some(d));
                    }
                }
                active = self.g_nodes[g].bond_counts.0[0];
            }
            cursor = (visited < active).then(|| self.next_bond(h));
        }
    }

    /// The next bond of `h` in the circular bond list (h +16). O(1).
    pub(crate) fn next_bond(&self, h: Id<Bond>) -> Id<Bond> {
        self.bonds[h]
            .links
            .next()
            .expect("a bond of a circular list has a next bond")
    }

    /// Slot 58 of a redundant CONCENTRIC of `partition_concentrics` (0x48e0c0): `DCM2_d_node::prune(14)` (0x4145f0).
    /// The result is the result of `prune_without_t_nodes(14)` (0x4144f0). O(1).
    ///
    /// Measured in the seven prunes of `x2_comsol_circles`: the slot is 0x4145f0, the helper object (+288) is null, and
    /// the result is `true`. The port has no t node at the bonds (+80), thus `in_parallel_with_dependence` and the t
    /// node steps do not occur.
    ///
    /// # Panics
    ///
    /// For a helper object (+288, slot 13 of the helper) and for the result `false`: task L.3.
    fn prune_redundant_concentric(&mut self, d: Id<DNode>) -> bool {
        assert!(
            self.d_nodes[d].equal.is_none(),
            "DCM2_d_node::prune (0x4145f0) of a redundant CONCENTRIC with a helper object (+288) in \
             partition_concentrics (0x48de50) comes with task L.3"
        );
        let pruned = self.prune_without_t_nodes(d, NodeStatus::Pruned);
        assert!(
            pruned,
            "a prune of a redundant CONCENTRIC with the result false in partition_concentrics (0x48de50) comes with \
             task L.3"
        );
        pruned
    }

    /// The loop of a fixed or frozen node of `partition_concentrics` (decompiled lines 88 to 106): a do-while over
    /// the bond list from the head. It takes the head, also a passive head, and then each next bond while the bond
    /// is active and is not the head. It reads the head again after each recursion. The partner of an identity, and
    /// the partner with the class `mark` of a between-fixed CONCENTRIC (line 98), get `partition_concentrics(partner,
    /// a1, false, d)`. O(b) for b bonds, plus the recursion.
    fn fixed_identities(&mut self, g: Id<GNode>, a1: i32, mark: i32) {
        let list = self.g_nodes[g].bonds;
        let Some(mut h) = self.bond_lists[list].head() else {
            return;
        };
        loop {
            let d = self.bonds[h].d_node;
            let other = self.other_node(h);
            let identity = self.d_nodes[d].flags & D_IDENTITY != 0;
            if identity || (self.concentric_unbreakable(d) && self.g_nodes[other].classes[1] == mark) {
                self.partition_concentrics(other, a1, false, Some(d));
            }
            let next = self.bonds[h]
                .links
                .next()
                .expect("a bond of a circular list has a next bond");
            if self.bonds[next].passive || Some(next) == self.bond_lists[list].head() {
                return;
            }
            h = next;
        }
    }

    /// Return `true` for an unbreakable concentric bond of `partition_concentrics` and of
    /// `concentric_unbreakable_class` (decompiled lines 76 to 80 of 0x48de50): an identity (bit 0 of +296), or a
    /// between-fixed d node (bit 2 of +296) with bit 1 of the property bits (+284 of `just_constructed`, a CONCENTRIC).
    /// O(1).
    fn concentric_unbreakable(&self, d: Id<DNode>) -> bool {
        let node = &self.d_nodes[d];
        node.flags & D_IDENTITY != 0 || (node.flags & D_BETWEEN_FIXED != 0 && node.properties & 2 != 0)
    }

    /// `DCM2_g_node::concentric_unbreakable_class(c)` (0x48d930): a flood of the class c (+152) over the active
    /// unbreakable bonds ([`Self::concentric_unbreakable`]). A node of the class c stops. The flood does not skip a
    /// bond and writes over a different class. O(b) for b bonds of the flood.
    fn concentric_unbreakable_class(&mut self, g: Id<GNode>, c: i32) {
        if self.g_nodes[g].classes[1] == c {
            return;
        }
        self.g_nodes[g].classes[1] = c;
        for h in self.active_bonds(g) {
            if self.concentric_unbreakable(self.bonds[h].d_node) {
                let other = self.other_node(h);
                self.concentric_unbreakable_class(other, c);
            }
        }
    }

    /// `DCM2_g_node::partition_parallels(cls, &perpendicular, first_pass, from)` (0x490130): the parallel class
    /// (+148) of a line and of the lines that a PARALLEL (the same class) or a PERPENDICULAR (the negated class)
    /// joins to it. The result is `false` if the line has a class already. O(b) for b bonds, plus the recursion.
    ///
    /// The mark is cls + 1 for a positive class, else cls − 1 (0x490132 thru 0x490157). In the second pass, a line
    /// with no class first gets the mark in the inline walk of `parallel_unbreakable_class` (decompiled lines 520
    /// to 2684), and a line with the mark continues. Then +148 = cls (0x49017f). The loop goes over the active
    /// bonds from the head, without the bond of `from`, for the d nodes with the bit 2 of +296 equal to
    /// `first_pass`. Each PERPENDICULAR writes 1 into `perpendicular` before its class test, also in a nested
    /// call. A PARALLEL or a PERPENDICULAR to a line with no class recurses. ANGLE, DISTANCE, and the identities
    /// have no effect, because the identity test (0x4902db) acts only for a node that is not a line.
    ///
    /// Then the nodes of an offset tree get the class ([`Self::offset_tree_parallels`], decompiled lines 548 to 605).
    /// In the second pass, a fixed or frozen line then runs [`Self::fixed_parallels`] (decompiled lines 701 to 747).
    /// The slice has no set. Refer to [`Self::parallel_bonds`] for the loop over the bonds and for a redundant bond.
    ///
    /// # Panics
    ///
    /// For a node that is not a line, an ellipse, a spline, a linear pattern, or an offset curve (task L.3), and where
    /// [`Self::parallel_bonds`] panics.
    pub(super) fn partition_parallels(
        &mut self,
        g: Id<GNode>,
        cls: i32,
        perpendicular: &mut i32,
        first_pass: bool,
        from: Option<Id<DNode>>,
    ) -> bool {
        let mark = if cls > 0 { cls + 1 } else { cls - 1 };
        let old = self.g_nodes[g].classes[0];
        if first_pass {
            if old != 0 {
                return false;
            }
        } else if old != 0 {
            if old != mark {
                return false;
            }
        } else {
            // `partition_geometry` gives the lines, the ellipses (3), the parametric curves (4), the splines (5), the
            // conics (6), the linear patterns (16), and the offsets (18 to 21) to this function. The 27 type tests of
            // the original are tests for a line (1). Slot 12 of the node data of a spline (vtable 0xE17478), of a
            // conic (vtable 0xDA7A88), and of a parametric curve (the base node data) is the base
            // `DCM2_g_node_data::offset_node` (0x2813e0), which gives null.
            if !matches!(self.geometry(g).kind.0, 1 | 3..=6 | 16 | 18..=21) {
                not_in_slice("partition_parallels of a node that is not a line", 0x49_0130, "L.3");
            }
            self.parallel_unbreakable_class(g, mark, &mut HashSet::new());
        }
        self.g_nodes[g].classes[0] = cls;
        self.offset_tree_parallels(g, cls, mark, perpendicular, first_pass);
        if !first_pass && (0..=1).contains(&self.g_nodes[g].fixed.0) {
            self.fixed_parallels(g, cls, perpendicular);
        }
        self.parallel_bonds(g, cls, mark, perpendicular, first_pass, from);
        true
    }

    /// The offset steps of `partition_parallels` (0x490130, decompiled lines 548 thru 605), after the write of the
    /// class `cls` to `g`. An offset tree keeps one parallel class. O(t) for the t nodes of the tree, plus the
    /// recursion.
    ///
    /// 1. An offset node (slot 12 of the node data): `partition_parallels(base, cls, perpendicular, first_pass, null)`
    ///    of the root of its tree (slot 13, `offset_base`).
    /// 2. Each offset of `g`, from the head of the list +192 (the reverse sequence of the adds): in the second pass,
    ///    `partition_parallels(offset, cls, perpendicular, false, null)`. In the first pass, only if `g` and the
    ///    offset are fixed (+140 is 0), and the class of the offset is the mark (then `cls`) or the negated mark (then
    ///    −`cls`), with the second pass (`false`).
    fn offset_tree_parallels(&mut self, g: Id<GNode>, cls: i32, mark: i32, perpendicular: &mut i32, first_pass: bool) {
        if self.g_nodes[g].offset_parent.is_some() {
            let base = self.offset_root(g);
            self.partition_parallels(base, cls, perpendicular, first_pass, None);
        }
        let offsets: Vec<Id<GNode>> = self.g_nodes[g].offsets.iter().rev().copied().collect();
        for o in offsets {
            if !first_pass {
                self.partition_parallels(o, cls, perpendicular, false, None);
                continue;
            }
            if self.g_nodes[g].fixed != FixedState::FIXED || self.g_nodes[o].fixed != FixedState::FIXED {
                continue;
            }
            let class = self.g_nodes[o].classes[0];
            if class != 0 && class == mark {
                self.partition_parallels(o, cls, perpendicular, false, None);
            } else if class != 0 && class == -mark {
                self.partition_parallels(o, -cls, perpendicular, false, None);
            }
        }
    }

    /// The loop of `partition_parallels` (0x490130, decompiled lines 609 thru 699) over the active bonds of `g` from
    /// the head. O(b) for b bonds, plus the recursion.
    ///
    /// The loop counts the visited bonds against the active count (+16), which it reads again after each recursion
    /// and each redundant bond, as [`Self::concentric_bonds`] does. For a redundant PARALLEL or PERPENDICULAR (the
    /// partner has the class or the mark already), `do_constraint_loop` (0x490000) runs, and the loop keeps the next
    /// bond. Then the first pass makes the d node passive (`DCM2_d_node::make_passive`, 0x4077b0), and the second pass
    /// calls slot 58 (`DCM2_d_node::prune(14)`). The count increases only if the prune gives `false`. Then the loop
    /// continues from the bond before the kept one: the passive bond goes to the tail of the list.
    ///
    /// A partner of a different class that is not 0 is a conflict: `g` gets the status 2 (slot 29), and the pair of
    /// classes goes to the bad data ([`Partition::conflicting_par_nos`]). Measured with `gdb` in `cad_27006_30`.
    ///
    /// # Panics
    ///
    /// For the constraint loop of `do_constraint_loop` (`collect_pp_loop`, 0x48fa30, task K.2).
    fn parallel_bonds(
        &mut self,
        g: Id<GNode>,
        cls: i32,
        mark: i32,
        perpendicular: &mut i32,
        first_pass: bool,
        from: Option<Id<DNode>>,
    ) {
        let list = self.g_nodes[g].bonds;
        let mut active = self.g_nodes[g].bond_counts.0[0];
        let mut visited = 0;
        let mut cursor = self.bond_lists[list].head();
        while let Some(mut h) = cursor.filter(|_| active > 0) {
            let d = self.bonds[h].d_node;
            let class = match self.d_nodes[d].kind.0 {
                _ if Some(d) == from || first_pass != (self.d_nodes[d].flags & D_BETWEEN_FIXED != 0) => None,
                PARALLEL => Some(cls),
                PERPENDICULAR => {
                    *perpendicular = 1;
                    Some(-cls)
                }
                // The identity test (0x4902db): an identity of a node that is not a line recurses with no test of
                // the class of the partner.
                _ => {
                    if self.d_nodes[d].flags & D_IDENTITY != 0 && self.geometry(g).kind.0 != 1 {
                        let other = self.other_node(h);
                        self.partition_parallels(other, cls, perpendicular, first_pass, Some(d));
                        active = self.g_nodes[g].bond_counts.0[0];
                    }
                    None
                }
            };
            match class {
                None => visited += 1,
                Some(class) => {
                    let other = self.other_node(h);
                    let other_class = self.g_nodes[other].classes[0];
                    let redundant = if class == cls {
                        other_class == cls || other_class == mark
                    } else {
                        other_class == -cls || other_class + mark == 0
                    };
                    if redundant {
                        self.do_constraint_loop(d);
                        let next = self.next_bond(h);
                        if first_pass {
                            self.make_passive(d);
                        } else {
                            visited += i32::from(!self.prune_redundant_parallel(d));
                        }
                        h = self.bonds[next]
                            .links
                            .prev()
                            .expect("a bond of a circular list has a previous bond");
                    } else {
                        visited += 1;
                        if other_class != 0 {
                            // The conflict of two classes (0x490390 and 0x4904b0): slot 29 of `g` with the status 2,
                            // and `set_conflicting_par_nos(class, other_class)` (0x2b3830). No recursion.
                            self.set_g_status(g, 2);
                            let partition = self.partition_of(g);
                            let list = &mut self.partitions[partition].conflicting_par_nos;
                            if !list.contains(&(class, other_class)) && list.len() < 0x7FFF {
                                list.push((class, other_class));
                            }
                        } else {
                            self.partition_parallels(other, class, perpendicular, first_pass, Some(d));
                        }
                    }
                    active = self.g_nodes[g].bond_counts.0[0];
                }
            }
            cursor = (visited < active).then(|| self.next_bond(h));
        }
    }

    /// `do_constraint_loop(h)` (0x490000) of the redundant d node `d` of `partition_parallels`: only with
    /// `collect_constraint_loops(2)` does it make a `DCM2_constraint_loop` ("partition_parallels"). O(1).
    ///
    /// # Panics
    ///
    /// If `collect_constraint_loops(2)` is true: `collect_pp_loop` (0x48fa30) comes with task K.2.
    fn do_constraint_loop(&self, d: Id<DNode>) {
        let p = self.partition_of_d(d);
        assert!(
            !self.collect_constraint_loops(p, 2),
            "collect_pp_loop (0x48fa30) of do_constraint_loop (0x490000) in partition_parallels comes with task K.2"
        );
    }

    /// Slot 58 (`DCM2_d_node::prune(14)`, 0x4145f0) of a redundant PARALLEL or PERPENDICULAR in the second pass of
    /// `partition_parallels`. The result is the result of `prune_without_t_nodes(14)` (0x4144f0): `false` for a d
    /// node between fixed geometries or with a passive first bond. O(1).
    ///
    /// # Panics
    ///
    /// For a helper object (+288, slot 13 of the helper): task L.3.
    fn prune_redundant_parallel(&mut self, d: Id<DNode>) -> bool {
        assert!(
            self.d_nodes[d].equal.is_none(),
            "DCM2_d_node::prune (0x4145f0) of a redundant PARALLEL with a helper object (+288) in partition_parallels \
             (0x490130) comes with task L.3"
        );
        self.prune_without_t_nodes(d, NodeStatus::Pruned)
    }

    /// `DCM2_g_node::parallel_unbreakable_class(c, flag)` (0x48c890, and its inline copy in `partition_parallels`,
    /// decompiled lines 520 to 2684): a flood of the parallel class c (+148). O(b) for b bonds of the flood.
    ///
    /// The node gets the flag and the class c. Then, for each active bond from the head: the partner of an identity
    /// gets c if the node is not a line. The partner of a between-fixed PARALLEL gets c, and the partner of a
    /// between-fixed PERPENDICULAR gets −c. A partner with the class or with the flag does not change. At
    /// the end the node loses the flag, thus the flag marks only the nodes of the path. The caller makes sure that
    /// the node has no flag and not the class c.
    fn parallel_unbreakable_class(&mut self, g: Id<GNode>, c: i32, flagged: &mut HashSet<Id<GNode>>) {
        flagged.insert(g);
        self.g_nodes[g].classes[0] = c;
        let line = self.geometry(g).kind.0 == 1;
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            let other = self.other_node(h);
            let (flags, kind) = (self.d_nodes[d].flags, self.d_nodes[d].kind.0);
            let free = |s: &Self, f: &HashSet<Id<GNode>>, class: i32| {
                s.g_nodes[other].classes[0] != class && !f.contains(&other)
            };
            if flags & D_IDENTITY != 0 && !line && free(self, flagged, c) {
                self.parallel_unbreakable_class(other, c, flagged);
            }
            if flags & D_BETWEEN_FIXED != 0 {
                if kind == PARALLEL && free(self, flagged, c) {
                    self.parallel_unbreakable_class(other, c, flagged);
                } else if kind == PERPENDICULAR && free(self, flagged, -c) {
                    self.parallel_unbreakable_class(other, -c, flagged);
                }
            }
        }
        flagged.remove(&g);
    }

    /// The loop of a fixed or frozen node of `partition_parallels` in the second pass (decompiled lines 701 to
    /// 747): a walk of the bond list from the head that stops at a passive bond or at the head again. O(b) for b
    /// bonds, plus the recursion.
    ///
    /// An identity of a node that is not a line, and a between-fixed PARALLEL or PERPENDICULAR, act on the partner.
    /// A partner with the mark m of the class (cls + 1, or cls − 1 for a class that is not positive) gets
    /// `partition_parallels(partner, cls, perpendicular, false, null)`. A partner with −m gets the class −cls. The
    /// walk reads the head again after each call.
    fn fixed_parallels(&mut self, g: Id<GNode>, cls: i32, perpendicular: &mut i32) {
        let mark = if cls > 0 { cls + 1 } else { cls - 1 };
        let list = self.g_nodes[g].bonds;
        let line = self.geometry(g).kind.0 == 1;
        let Some(mut h) = self.bond_lists[list].head() else {
            return;
        };
        loop {
            let d = self.bonds[h].d_node;
            let (flags, kind) = (self.d_nodes[d].flags, self.d_nodes[d].kind.0);
            let acts = (flags & D_IDENTITY != 0 && !line)
                || (flags & D_BETWEEN_FIXED != 0 && (kind == PARALLEL || kind == PERPENDICULAR));
            if acts {
                let other = self.other_node(h);
                let class = self.g_nodes[other].classes[0];
                if class != 0 && class == mark {
                    self.partition_parallels(other, cls, perpendicular, false, None);
                } else if class != 0 && class == -mark {
                    self.partition_parallels(other, -cls, perpendicular, false, None);
                }
            }
            let next = self.bonds[h]
                .links
                .next()
                .expect("a bond of a circular list has a next bond");
            if self.bonds[next].passive || Some(next) == self.bond_lists[list].head() {
                return;
            }
            h = next;
        }
    }

    /// `DCM2_g_node::partition_distances(dcls, from)` (0x48f070): the distance class (+160) of a line and of the
    /// lines that a line-line distance joins to it. The result is 1 if the line gets the class, else 0. O(b) for b
    /// bonds, plus the recursion.
    ///
    /// With `from`, a line of the class `dcls` stops, and a line of a different class gets `dcls`. Without `from`,
    /// a line with a class stops. The loop goes over the active bonds from the head and recurses into the partner
    /// line of each bond that is not the bond of `from`, if `line_line_distance` (0x405f50) is true and the d node
    /// has no variable (+128), or if the d node is a PARALLEL with the bit 2 of +296. `line_line_distance` is true
    /// for the effective type DISTANCE (slot 155) between two lines: DISTANCE, COINCIDENT, and TANGENT in the slice.
    /// The slice has no variable dimension.
    fn partition_distances(&mut self, g: Id<GNode>, dcls: i32, from: Option<Id<DNode>>) -> i32 {
        let old = self.g_nodes[g].classes[3];
        if (from.is_some() && old == dcls) || (from.is_none() && old != 0) {
            return 0;
        }
        self.g_nodes[g].classes[3] = dcls;
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            let other = self.other_node(h);
            if Some(d) == from || self.geometry(other).kind.0 != 1 {
                continue;
            }
            let node = &self.d_nodes[d];
            let line_line_distance = matches!(node.kind.0, 0 | 6 | 7);
            let rigid_parallel = node.flags & D_BETWEEN_FIXED != 0 && node.kind.0 == PARALLEL;
            if line_line_distance || rigid_parallel {
                self.partition_distances(other, dcls, Some(d));
            }
        }
        1
    }

    /// The class buckets of `prune_overconstrained` (decompiled lines 1728 to 1785). O(n + c) for n nodes and c
    /// classes.
    ///
    /// The code makes 2c + 1 lists for c classes. Each node goes from the head of `unknown_list` to the head of
    /// the list of its parallel class (+148), or of its concentric class (+152) if the parallel class is 0. A
    /// negative class k goes to the list 2c + 1 + k. Then `DCM2_prune_parallel_profiles` runs on the lists, and the
    /// nodes of the lists 0 to 2c go back to the head of `unknown_list`, each list from its head. Thus a list keeps
    /// its order, and `unknown_list` gets the lists in the opposite order.
    fn class_buckets(&mut self, p: Id<Partition>, classes: i32) {
        let count = 2 * classes + 1;
        let buckets: Vec<Id<NodeList<GNode>>> = (0..count).map(|_| self.g_lists.insert(NodeList::new())).collect();
        let unknown = self.partitions[p].unknown;
        while let Some(g) = self.g_lists[unknown].head() {
            let [parallel, concentric, ..] = self.g_nodes[g].classes;
            let mut class = if parallel == 0 { concentric } else { parallel };
            if class < 0 {
                class += count;
            }
            let bucket = buckets[usize::try_from(class).expect("a class of the partition is not negative")];
            move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(bucket), None);
        }
        self.prune_parallel_profiles(p, &buckets);
        for bucket in buckets {
            while let Some(g) = self.g_lists[bucket].head() {
                move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(unknown), None);
            }
            self.g_lists.remove(bucket);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::equal_distance::tests::{B4, model};
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    /// A system with the fixed geometries `shapes` (application pointers 1, 2, …) and the between-fixed d nodes of
    /// `add_equivalents` in `system_dimension_list` of main. Return the system and the g nodes.
    fn between_fixed(shapes: &[Shape]) -> (System<TestApp>, Vec<Id<GNode>>) {
        let mut app = TestApp::default();
        for (a, &shape) in (1..).zip(shapes) {
            app.shapes.insert(a, shape);
        }
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<_> = (1..=shapes.len())
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        for &x in &g {
            s.fix(x);
        }
        let b = BetweenFixed {
            system: s.main,
            list: s.partitions[s.main].system_dimensions,
            in_partition: true,
        };
        s.add_equivalents(b);
        (s, g)
    }

    /// An internal rigid set with the members 1 (free, with no bond), 2 (fixed, with no bond), and 3 (free, with a
    /// COINCIDENT to the point 4). Return the system, the set, and the four points.
    fn set_of_three_points() -> (System<TestApp>, Id<GNode>, Vec<Id<GNode>>) {
        let mut app = TestApp::default();
        for (a, x) in (1..=4).zip([0.0, 1.0, 2.0, 2.0]) {
            app.shapes.insert(a, Shape::Point([x, 0.0]));
        }
        app.dimensions.insert(10, (DType::Coincident, 0.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<_> = (1..=4)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a point"))
            .collect();
        s.add_d(AppPtr::from_addr(10), g[2], g[3]).expect("a coincident");
        s.fix(g[1]);
        let unknown = s.partitions[s.main].unknown;
        let set = s.new_internal_set(unknown);
        for &m in g[..3].iter().rev() {
            s.add_to_set(m, set);
        }
        assert_eq!(s.set_members(set), g[..3]);
        (s, set, g)
    }

    /// `partition_geometry` of a set visits a member with an active bond or a fixed member: the free point with no
    /// bond gets no class.
    #[test]
    fn a_set_gives_classes_to_its_fixed_members_and_to_its_members_with_a_bond() {
        let (mut s, set, g) = set_of_three_points();
        let (mut radius, mut count) = (1, 0);
        let next = s.partition_geometry(set, 1, &mut radius, &mut count, false, false);
        assert_eq!(s.g_nodes[set].classes[..2], [1, 2]);
        assert_eq!(s.g_nodes[g[0]].classes, [0; 4]);
        assert_eq!(s.g_nodes[g[1]].classes[1], 3);
        assert_eq!(s.g_nodes[g[2]].classes[1], 4);
        assert_eq!(next, 5);
    }

    /// Slot 186 of a set g node gives the status 13 to the set and to each member with the status 11. A member with a
    /// different status does not change.
    #[test]
    fn restore_graph_of_a_set_gives_the_resolved_members_the_status_13() {
        let (mut s, set, g) = set_of_three_points();
        let resolved = crate::system::resolve::RESOLVED;
        for &x in [set, g[0], g[1]].iter() {
            s.set_node_status(x, resolved);
        }
        s.set_node_status(g[2], 1);
        s.restore_graph(set);
        let statuses: Vec<i32> = [set, g[0], g[1], g[2]].iter().map(|&x| s.g_status(x)).collect();
        assert_eq!(statuses, [13, 13, 13, 1]);
    }

    /// `reset_equivalence_classes` of a list with a set also resets the members of the set.
    #[test]
    fn the_reset_of_the_classes_goes_into_the_member_list_of_a_set() {
        let (mut s, set, g) = set_of_three_points();
        for &x in g.iter().chain([&set]) {
            s.g_nodes[x].classes = [7, 8, 9, 10];
        }
        s.reset_equivalence_classes(&[set]);
        assert!(g[..3].iter().chain([&set]).all(|&x| s.g_nodes[x].classes == [0; 4]));
        assert_eq!(s.g_nodes[g[3]].classes, [7, 8, 9, 10]);
    }

    /// The free points 1 and 2 with the DISTANCE 10 between them, in their partition, after the steps of
    /// `prune_overconstrained` before the rules, with the abort test on and an empty log. Return the system, the
    /// partition, "d_fixed_eq", and "d_fixed_ne".
    fn before_the_rules() -> (System<TestApp>, Id<Partition>, BetweenFixed, BetweenFixed) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Point([1.0, 0.0]));
        app.dimensions.insert(10, (DType::Distance, 1.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = [1, 2].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a point"));
        s.add_d(AppPtr::from_addr(10), g[0], g[1]).expect("a distance");
        s.partition();
        let p = s.partition_list[0];
        let fixed_eq = BetweenFixed {
            system: p,
            list: s.temporary_d_list(p),
            in_partition: false,
        };
        let fixed_ne = BetweenFixed {
            list: s.temporary_d_list(p),
            ..fixed_eq
        };
        s.initialise_type_classes(p, 0, fixed_eq.list, fixed_ne.list);
        s.add_identicals(fixed_eq);
        s.new_effectively_fixed(p);
        s.globals.options.set_key(crate::options::keys::CALL_ABORT, 1, || false);
        s.app.take_log();
        (s, p, fixed_eq, fixed_ne)
    }

    /// The count of the abort tests in the log of `s`, and an empty log. O(l) in the log.
    fn abort_count(s: &mut System<TestApp>) -> usize {
        s.app.take_log().iter().filter(|e| e.starts_with("abort_dcm")).count()
    }

    #[test]
    fn a_pass_after_a_start_again_has_no_test_of_the_loop_of_slot_253() {
        let (mut s, p, eq, ne) = before_the_rules();
        let mut flags = RuleFlags::default();
        s.partitions[p].pp_handler = Some(PpAlignmentHandler::default());
        assert!(s.rule_pass(p, eq, ne, &mut flags).is_ok());
        let first = abort_count(&mut s);
        let late = RuleFlags {
            late_rules: true,
            ..RuleFlags::default()
        };
        assert_eq!(flags, late, "the first pass writes false into r14");
        // The first pass does `alignment_specified_stage`. With no pp alignment, it writes only the stage byte.
        let staged = PpAlignmentHandler {
            specified_stage: true,
            counter: 0,
            flagged: Vec::new(),
        };
        assert_eq!(s.partitions[p].pp_handler, Some(staged));
        flags.start_again();
        // A start again after the abort tests before the line 909 also sets `[rbp−0x1AE8]`.
        let all = RuleFlags {
            simple_constraints: true,
            alignments: true,
            equivalents: true,
            last_result: true,
            parallel_dependence: true,
            late_rules: false,
        };
        assert_eq!(flags, all);
        s.partitions[p].pp_handler = Some(PpAlignmentHandler::default());
        assert!(s.rule_pass(p, eq, ne, &mut flags).is_ok());
        assert_eq!(
            s.partitions[p].pp_handler,
            Some(PpAlignmentHandler::default()),
            "a pass after a start again has no stage"
        );
        assert_eq!(abort_count(&mut s), first - 1);
        // The pass writes the result of `DCM2_make_t_node_implications`, the argument `a1`, and the result of
        // `DCM2_identities_implied_by_equal_distances`. The byte of the alignments stays.
        let after = RuleFlags {
            alignments: true,
            parallel_dependence: true,
            late_rules: true,
            ..RuleFlags::default()
        };
        assert_eq!(flags, after);
        s.app.abort_answer = true;
        assert_eq!(s.rule_pass(p, eq, ne, &mut flags), Err(PassStop::Abort));
        assert_eq!(abort_count(&mut s), 1, "an abort stops the pass at its first test");
    }

    #[test]
    fn a_rule_with_the_result_true_stops_the_pass_for_a_start_again() {
        assert_eq!(again(true), Err(PassStop::Again));
        assert_eq!(again(false), Ok(()));
        assert_eq!(abort_if(true), Err(PassStop::Abort));
    }

    #[test]
    fn an_ellipse_gets_the_classes_of_its_two_radii_once() {
        let (mut s, g) = between_fixed(&[Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 3.0, 2.0)]);
        let e = g[0];
        // The first pass writes the class 5 into +156 and +160 and gives 1 for each new class.
        assert_eq!(s.partition_equal_ell_rad(e, EQUAL_MAJOR_RADIUS, 5, true, None), 1);
        assert_eq!(s.partition_equal_ell_rad(e, EQUAL_MINOR_RADIUS, 6, true, None), 1);
        assert_eq!(s.g_nodes[e].classes[2..], [5, 6]);
        // A second call finds the class and gives 0. The second pass of the fixed node also gives 0.
        assert_eq!(s.partition_equal_ell_rad(e, EQUAL_MAJOR_RADIUS, 7, true, None), 0);
        assert_eq!(s.partition_equal_ell_rad(e, EQUAL_MAJOR_RADIUS, 7, false, None), 0);
        // The partition of the ellipse: the parallel class, the concentric class, and the two radius classes.
        s.g_nodes[e].classes = [0; 4];
        let (mut radius, mut parallel) = (1, 0);
        let class = s.partition_geometry(e, 1, &mut radius, &mut parallel, true, false);
        assert_eq!((class, radius, s.g_nodes[e].classes), (3, 3, [1, 2, 1, 2]));
    }

    #[test]
    fn the_symmetry_rules_test_for_an_abort_before_each_system_d_node() {
        let (mut s, _, _, _) = model(B4, &[0, 2]);
        let main = s.main;
        s.process_equal_distance_constraints(main);
        s.globals.options.set_key(crate::options::keys::CALL_ABORT, 1, || false);
        s.app.take_log();
        // The two internal distances of the equal distance are in `system_dimension_list`.
        assert_eq!(s.self_symmetry_triangles(main, true), Ok(()));
        assert_eq!(s.app.take_log().len(), 4);
        assert_eq!(s.self_symmetry_triangles(main, false), Ok(()));
        assert_eq!(s.app.take_log().len(), 2);
        // With no SYMMETRIC, `DCM2_symmetry_diamonds` returns at once.
        assert_eq!(s.symmetry_diamond_tests(main), Ok(()));
        assert!(s.app.take_log().is_empty());
        s.app.abort_answer = true;
        assert_eq!(s.self_symmetry_triangles(main, true), Err(PassStop::Abort));
        assert_eq!(s.app.take_log(), ["abort_dcm(0)"], "an abort stops the walk");
    }

    #[test]
    fn the_symmetry_diamonds_test_before_each_active_symmetry_star() {
        // The guards of the rules (`symmetry_rules.rs`) need a real star d node of the type 41: the points 1 and 2
        // symmetric about the line 3, with the activate of the SYMMETRIC (slot 89).
        let mut app = TestApp::default();
        let shapes = [
            Shape::Point([0.5, 1.0]),
            Shape::Point([1.0, -1.5]),
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
        ];
        for (a, shape) in (1..).zip(shapes) {
            app.shapes.insert(a, shape);
        }
        app.dimensions.insert(10, (DType::Symmetric, 0.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<_> = (1..=3)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        let d = s.add_d3(AppPtr::from_addr(10), g[0], g[1], g[2]).expect("a SYMMETRIC");
        s.activate(d);
        let main = s.main;
        s.globals.options.set_key(crate::options::keys::CALL_ABORT, 1, || false);
        assert_eq!(s.partitions[main].global_data.symmetric, 1);
        let star = s.star_d_nodes(s.d_nodes[d].star.expect("the star"))[2];
        assert_eq!(s.d_nodes[star].kind.0, SYMMETRY_STAR);
        s.app.take_log();
        assert_eq!(s.symmetry_diamond_tests(main), Ok(()));
        assert_eq!(s.app.take_log().len(), 1);
        let first = s.d_nodes[star].bonds[0];
        s.bonds[first].passive = true;
        assert_eq!(s.symmetry_diamond_tests(main), Ok(()));
        assert!(s.app.take_log().is_empty(), "a passive first bond gives no test");
    }

    #[test]
    fn a_spline_gets_a_parallel_class_in_the_second_pass() {
        use crate::system::spline::SplineInput;
        use crate::system::spline::bits::{CP_VECTORS, KNOT_VECTOR};
        // The quadratic spline of `b3_spline_point` in the vector form: no control g node and no bond.
        let knots = [0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0];
        let vectors = [[0.0, 0.0], [1.0, 2.0], [3.0, 2.0], [4.0, 0.0]];
        let data = SplineInput {
            mask: 0x5c7,
            given: KNOT_VECTOR | CP_VECTORS,
            degree: 2,
            cp_n: 4,
            knots: &knots,
            cp_vectors: &vectors,
            ..SplineInput::default()
        };
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        let g = s.add_spline_g(AppPtr::from_addr(9), &data).node.expect("a spline");
        // The second pass gives the class 1 and one new class. A spline has no distance class.
        let (mut radius, mut parallel) = (1, 0);
        let class = s.partition_geometry(g, 1, &mut radius, &mut parallel, false, false);
        assert_eq!((class, radius, parallel, s.g_nodes[g].classes[0]), (2, 1, 0, 1));
        // The class 1 is not the mark 3 of the class 2, thus a second call gives no new class.
        assert_eq!(s.partition_geometry(g, 2, &mut radius, &mut parallel, false, false), 2);
        assert_eq!(s.g_nodes[g].classes[0], 1);
    }

    #[test]
    fn the_parallel_flood_gives_the_negated_class_through_a_between_fixed_perpendicular() {
        let (mut s, g) = between_fixed(&[Shape::Line([0.0, 0.0], [1.0, 0.0]), Shape::Line([0.0, 0.0], [0.0, 1.0])]);
        let mut flagged = HashSet::new();
        s.parallel_unbreakable_class(g[0], 5, &mut flagged);
        assert_eq!((s.g_nodes[g[0]].classes[0], s.g_nodes[g[1]].classes[0]), (5, -5));
        // The flag marks only the path, thus it is empty at the end.
        assert!(flagged.is_empty());
    }

    #[test]
    fn the_fixed_loop_gives_the_class_to_a_partner_with_the_negated_mark() {
        let (mut s, g) = between_fixed(&[Shape::Line([0.0, 0.0], [1.0, 0.0]), Shape::Line([0.0, 0.0], [0.0, 1.0])]);
        // The class 4 has the mark 5. The partner has the mark −5 of the flood, thus it gets the class −4.
        s.g_nodes[g[1]].classes[0] = -5;
        let mut perpendicular = 0;
        s.fixed_parallels(g[0], 4, &mut perpendicular);
        assert_eq!(s.g_nodes[g[1]].classes[0], -4);
        // A partner with a different class does not change.
        s.g_nodes[g[1]].classes[0] = 7;
        s.fixed_parallels(g[0], 4, &mut perpendicular);
        assert_eq!(s.g_nodes[g[1]].classes[0], 7);
    }

    #[test]
    fn a_between_fixed_concentric_is_unbreakable_and_a_distance_is_not() {
        let (mut s, g) = between_fixed(&[Shape::Circle([1.0, 1.0], 2.0), Shape::Point([1.0, 1.0])]);
        let concentric = nodes_of(&s.d_nodes, &s.d_lists, s.partitions[s.main].system_dimensions)[0];
        assert!(s.concentric_unbreakable(concentric));
        s.app.dimensions.insert(10, (DType::Distance, 1.0));
        let distance = s.add_d(AppPtr::from_addr(10), g[0], g[1]).expect("a distance");
        assert!(!s.concentric_unbreakable(distance));
        // The flood of the mark goes through the concentric.
        s.concentric_unbreakable_class(g[0], 3);
        assert_eq!(s.g_nodes[g[1]].classes[1], 3);
    }

    /// The cycle of `x2_comsol_circles` after `DCM2_imply_identical_concentric_points`: a circle C, the free points F
    /// and q with a CONCENTRIC to C each, and an IDENTICAL of F and q at the head of the bond list of F. Return the
    /// system, the nodes [C, F, q], and the d nodes [C–F, C–q, F–q].
    fn concentric_cycle() -> (System<TestApp>, [Id<GNode>; 3], [Id<DNode>; 3]) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Circle([0.0, 0.0], 1.0));
        app.shapes.insert(2, Shape::Point([0.0, 0.0]));
        app.shapes.insert(3, Shape::Point([0.0, 0.0]));
        app.dimensions.insert(10, (DType::Concentric, 0.0));
        app.dimensions.insert(11, (DType::Concentric, 0.0));
        app.dimensions.insert(12, (DType::Coincident, 0.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let [c, f, q] = [1, 2, 3].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"));
        let d = [(10, c, f), (11, c, q), (12, f, q)]
            .map(|(a, g1, g2)| s.add_d(AppPtr::from_addr(a), g1, g2).expect("a d node"));
        let main = s.main;
        s.initialise_nodes(main, false);
        (s, [c, f, q], d)
    }

    #[test]
    fn a_walk_back_to_the_start_prunes_the_redundant_concentric_once() {
        let (mut s, [c, f, q], [cf, cq, fq]) = concentric_cycle();
        let head = s.bond_lists[s.g_nodes[f].bonds].head().expect("a bond");
        assert_eq!(
            s.bonds[head].d_node, fq,
            "the IDENTICAL is at the head of the bonds of F"
        );
        assert!(s.partition_concentrics(f, 17, false, None));
        // F, q, and C get the class 17. The walk goes from F through the IDENTICAL to q, then to C, where the
        // CONCENTRIC to F is redundant: it gets the status 14, and its two bonds become passive. The loop of F then
        // stops, because its active count decreased: a second prune of the same d node does not occur.
        assert_eq!([c, f, q].map(|g| s.g_nodes[g].classes[1]), [17; 3]);
        assert_eq!(s.d_status(cf), NodeStatus::Pruned as i32);
        assert!(s.d_nodes[cf].bonds.iter().all(|&h| s.bonds[h].passive));
        assert!(
            [cq, fq]
                .iter()
                .all(|&d| s.d_nodes[d].bonds.iter().all(|&h| !s.bonds[h].passive))
        );
        assert_eq!([c, f, q].map(|g| s.g_nodes[g].bond_counts.0[0]), [1, 1, 2]);
    }

    /// The cycle of [`concentric_cycle`] with the IDENTICAL of F and q added first: the CONCENTRIC of C and F is at
    /// the head of the bonds of F. Return the system, the nodes [C, F, q], and the d nodes [C–F, C–q, F–q].
    fn concentric_cycle_concentric_first() -> (System<TestApp>, [Id<GNode>; 3], [Id<DNode>; 3]) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Circle([0.0, 0.0], 1.0));
        app.shapes.insert(2, Shape::Point([0.0, 0.0]));
        app.shapes.insert(3, Shape::Point([0.0, 0.0]));
        app.dimensions.insert(10, (DType::Concentric, 0.0));
        app.dimensions.insert(11, (DType::Concentric, 0.0));
        app.dimensions.insert(12, (DType::Coincident, 0.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let [c, f, q] = [1, 2, 3].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"));
        let fq = s.add_d(AppPtr::from_addr(12), f, q).expect("a d node");
        let [cf, cq] = [(10, f), (11, q)].map(|(a, g)| s.add_d(AppPtr::from_addr(a), c, g).expect("a d node"));
        let main = s.main;
        s.initialise_nodes(main, false);
        (s, [c, f, q], [cf, cq, fq])
    }

    /// A free node that is not in a set goes through its bonds from the head: the CONCENTRIC to C first. At C, the
    /// CONCENTRIC to q (q has the mark of the flood through the IDENTICAL) is redundant.
    #[test]
    fn a_free_node_walks_its_concentric_first() {
        let (mut s, [c, f, _], [cf, cq, fq]) = concentric_cycle_concentric_first();
        let head = s.bond_lists[s.g_nodes[f].bonds].head().expect("a bond");
        assert_eq!(
            s.bonds[head].d_node, cf,
            "the CONCENTRIC is at the head of the bonds of F"
        );
        assert!(s.partition_concentrics(f, 17, false, None));
        assert_eq!(s.d_status(cq), NodeStatus::Pruned as i32);
        assert!([cf, fq].iter().all(|&d| s.d_status(d) != NodeStatus::Pruned as i32));
        assert_eq!(s.g_nodes[c].classes[1], 17);
    }

    /// A member of a set (`my_set`, 0x48e0e8) first goes through its identities, as a fixed node does: F goes
    /// through the IDENTICAL to q, q to C, and at C the CONCENTRIC to F is redundant (the wide model 10549).
    #[test]
    fn a_set_member_walks_its_identities_first() {
        let (mut s, [c, f, _], [cf, cq, fq]) = concentric_cycle_concentric_first();
        s.app.shapes.insert(4, Shape::Point([2.0, 0.0]));
        let set = s.add_g(AppPtr::from_addr(4)).expect("a geometry");
        let members = s.g_lists.insert(crate::model::list::NodeList::new());
        s.set_lists.insert(members, set);
        crate::model::list::move_to_list(&mut s.g_nodes, &mut s.g_lists, f, Some(members), None);
        assert_eq!(s.my_set(f), Some(set));
        assert!(s.partition_concentrics(f, 17, false, None));
        assert_eq!(s.d_status(cf), NodeStatus::Pruned as i32);
        assert!([cq, fq].iter().all(|&d| s.d_status(d) != NodeStatus::Pruned as i32));
        assert_eq!(s.g_nodes[c].classes[1], 17);
    }

    /// The first pass reads the between-fixed d nodes. The redundant CONCENTRIC of C and F becomes passive with
    /// `make_passive`, and it keeps its status: the first pass does not prune.
    #[test]
    fn a_redundant_concentric_of_the_first_pass_becomes_passive() {
        let (mut s, [c, f, q], [cf, cq, fq]) = concentric_cycle();
        for x in [cf, cq, fq] {
            s.d_nodes[x].flags |= D_BETWEEN_FIXED;
        }
        let status = s.d_status(cf);
        assert!(s.partition_concentrics(f, 17, true, None));
        assert_eq!([c, f, q].map(|g| s.g_nodes[g].classes[1]), [17; 3]);
        assert!(s.d_nodes[cf].bonds.iter().all(|&h| s.bonds[h].passive));
        assert_eq!(s.d_status(cf), status);
        assert!(
            [cq, fq]
                .iter()
                .all(|&d| s.d_nodes[d].bonds.iter().all(|&h| !s.bonds[h].passive))
        );
    }
}
