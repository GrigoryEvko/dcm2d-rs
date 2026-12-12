//! `DCM2_idimension_system::subdiagram_decomposition(a1, &abort, flag)` (0x649990, notes section 36.1): the step of
//! `resolve_more` (0x64a0a0, decompiled line 347) when no level list has a node and `unresolved_list` is not empty
//! (task N.3).
//!
//! # The path of the scenarios (measured with `gdb`)
//!
//! `o4_tangent_circles`, `k5_drag_line`, and `k5_drag_line_comsol` use the mode 1 and the manager globals byte +239
//! set. Each call gives `false` and makes no plan node:
//!
//! 1. `DCM2_scalable` (0x95b740) does one scalable search and one affine search, and each search gets to all nodes of
//!    `unresolved_list`. `progress` gives `false`, and the affine search does not call `possible`. In
//!    `o4_tangent_circles` ([1, 2, 4]) and in the first call of each drag ([1, 2]), the head of `unresolved_list` is a
//!    fixed node. Thus the two searches become not valid at their first g node. In the second call of each drag ([2,
//!    partner, 1]), the head is the free dragged line. Its bonds are [PARALLEL, COINCIDENT, DISTANCE, COINCIDENT
//!    (passive)]. The scalable search counts the DISTANCE (2.5) and stays valid until the fixed partner. The affine
//!    search records the DISTANCE and also becomes not valid at the partner.
//! 2. No set node: the slots 257 and 258 do not run.
//! 3. `DCM2_split_reducible` (0x9c2ea0). In the first call of each drag, `unresolved_list` has only fixed nodes, and
//!    the entry test gives `false`. In `o4_tangent_circles` and in the second call of each drag, the free node starts
//!    the split with three `DCM2_split` objects (`create_tree`, `order_adjacency_vectors`, and `split_the_tree`), and
//!    the result is `false`. `system/split.rs` ports these objects.
//! 4. The numeric step: `seek_numerical` of the single subdiagram, then the global subdiagram. In `o4_tangent_circles`
//!    the path goes through `seek_numerical(…, a4, a5)` with `a5` set, and each `resolvable` gives 0. In the first call
//!    of each drag, `seek_numerical` gives each seed back.
//!
//! `c8_arc` uses the mode 0 (`DCM_MINIMUM_MOVE_SOLVE`). The drag of step 47 makes the only call of `DCM2_scalable` in
//! the scenario, after the split. The scalable search from the circle 2 counts the radius 11 with `r_hit`, and the
//! fixed centre point 1 then makes the search not valid. Thus `progress` gives `false`.
//!
//! # The searches
//!
//! The two searches of `DCM2_scalable` use the walk of `DCM2_g_node_util::large_all_connected` (0x60cde0), as
//! `failure/connected.rs` does. The walk of this file is a separate copy, because the hits of the two searches have
//! state that the walk of the failure statuses does not have. TODO(N.3): merge the two walks into one walk with a
//! trait for the hits.
//!
//! The g hitter of the two searches is a `DCM2_null_g_hitter` (vtable 0xd8ab50): `register_ghit` (0x270ca0) and
//! `on_exit` (0x270cb0) do nothing, and `hit_invalid_piece_of_graph` (0x270c90) gives `false`. Thus
//! `exit_function` changes nothing. The flag of `resolve_more` marks a node only in the singular mode (the manager
//! globals byte +251, `resolve_level` 0x637bb0): a hit of a marked node makes the search not valid.

pub mod affine_node;
mod affine_transform;
mod possible;
pub mod scalable_node;
mod walk;

use std::collections::BTreeSet;

use dcm_frustum::app::Application;

use self::walk::WalkFlags;
use super::nodes::{Bond, DNode, FixedState, GNode, RNode, VNode};
use super::type_classes::GComp;
use super::{Partition, System};
use crate::branch::jbe;
use crate::construct::geometry::BondGeometry;
use crate::measure::residual::r_node_an_angle;
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, move_to_list, nodes_of};
use crate::numeric::cache::a_dimension;
use crate::numeric::params::SubResolvabilityParameters;

/// The type bits of the set geometries (`DCM2_set_g_node`): the slots 257 and 258 act on these nodes.
const SET_TYPE_BITS: u32 = 0x0400_0380;
/// The type bits that `DCM2_scalable` (0x95b740) does not use as the start of a search.
const SEARCH_SKIP_BITS: u32 = 0x0E70_3B80;
/// The type bits that the entry test of `DCM2_split_reducible` (0x9c2ea0) does not use.
const SPLIT_SKIP_BITS: u32 = 0x0A70_3800;
/// The type bits of the nodes that are not geometry (a set or a different node).
const NOT_GEOMETRY_BITS: u32 = 0x0A70_3800;
/// The geometry type 22: a local subdiagram. `subdiagram_decomposition` gives `false` if `unresolved_list` has one.
const LOCAL_SUBDIAGRAM: GeometryKind = GeometryKind(22);
/// The constraint type 42 (a pattern): `DCM2_scalable_search::d_hit` (0x26c070) reads its pattern node.
const PATTERN: i32 = 42;
/// The constraint type 25 (`CURVE_LENGTH`): `all_con_hn` reads the solve object of such a d node on one node.
const CURVE_LENGTH: i32 = 25;
/// The constraint type 6 (COINCIDENT): `conflict` (0x3ff180) reads it.
const COINCIDENT: i32 = 6;
/// The constraint type 43: an unresolved system dimension of this type stops `DCM2_split_reducible`.
const TYPE_43: i32 = 43;
/// The key of option 1000510 (`FNUMERICAL_RESOLVE_METHOD`). The default is 2.
const NUMERICAL_RESOLVE_METHOD: i32 = 1_000_510;
/// The key of option 1038100 (`FX2D_BEHAVIOUR`).
const X2D_BEHAVIOUR: i32 = 1_038_100;
/// Option 1038300 (`DCM2_localised_solving_improvements`).
const LOCALISED_IMPROVEMENTS: i32 = 1_038_300;
/// `CSWTCH_172_0` (0xb97c40): the geometry types 0 thru 27 of `valid_scalable_subdiagram` (0x591530).
const SCALABLE_TYPES: [bool; 28] = [
    true, true, true, true, false, false, false, true, false, false, false, true, false, true, true, true, true, true,
    false, true, false, false, false, true, false, false, false, false,
];
/// The geometry types 0 thru 23 of `valid_affine_subdiagram` (0x5915f0): bit t of 0x836803.
const AFFINE_TYPES: u32 = 0x0083_6803;
/// The constraint types 34 thru 81 of `scale_blocking` (0x408350): bit t − 34 of 0x80A204009001.
const SCALE_BLOCKING_TYPES: u64 = 0x80A2_0400_9001;

/// Panic for a branch that the scenarios of task N.3 do not take.
fn not_in_slice(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) comes with task {task}")
}

/// The fields of `DCM2_depth_manager` (+2608) that `DCM2_depth_manager::reset` (0x35be80) and
/// `subdiagram_decomposition` write. The depths themselves come with the localised modes (task K.5).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct DepthManager {
    /// The array at +8: `reset` deletes it
    pub depths: Vec<i32>,
    /// The dword +20: `reset` writes 0
    pub count: i32,
    /// The byte +24 (partition +2632): `reset` writes 0
    pub byte_24: bool,
    /// The byte +25 (partition +2633): `subdiagram_decomposition` writes 1 before its numeric step
    pub byte_25: bool,
}

impl DepthManager {
    /// `DCM2_depth_manager::reset()` (0x35be80): delete the array, and write 0 into the dword +20 and the byte +24.
    /// The byte +25 does not change. O(1).
    pub fn reset(&mut self) {
        self.depths = Vec::new();
        self.count = 0;
        self.byte_24 = false;
    }
}

/// The two searches of `DCM2_scalable` (0x95b740).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum SearchKind {
    /// `DCM2_scalable_search` (constructor 0x26eb70)
    Scalable,
    /// `DCM2_affine_search` (constructor 0x26ed20)
    Affine,
}

/// The state of one search. Each field gives its offset in the scalable search, then in the affine search.
#[derive(Debug)]
struct Search {
    /// The kind of the search
    kind: SearchKind,
    /// The byte +88 (+80): the search is valid. The constructor writes 1.
    valid: bool,
    /// The byte +40 (+32): count the freedoms and the constraints. `DCM2_scalable` gives the localised mode test to
    /// the scalable search and `false` to the affine search.
    count: bool,
    /// The dword +112: the number of d nodes that are not scale invariant
    d_count: i32,
    /// The dword +116: the number of constraints of the r nodes that are not scale invariant
    r_count: i32,
    /// The dwords +128, +132, and +136 of the affine search: the two counts of the recorded d nodes and the class
    affine_counts: [i32; 3],
    /// The qword +96 of the scalable search: the last d node that the search counted
    last_d: Option<Id<DNode>>,
    /// The qwords +88, +96, and +104 of the affine search: the first three d nodes that are not angles
    affine_records: [Option<Id<DNode>>; 3],
    /// The qwords +112 and +120 of the affine search: the first two angle d nodes
    affine_angles: [Option<Id<DNode>>; 2],
    /// The qword +104 of the scalable search: the last r node with rows that the search counted
    last_r: Option<Id<RNode>>,
    /// The flagged nodes (+1104) of the g hitter (+80) of `DCM2_scale_or_affine` (0x95a4d0, a
    /// `DCM2_invalid_graph_g_hitter`): a hit of one of them makes the search not valid. `DCM2_scalable` gives the null
    /// g hitter, thus no node.
    invalid: BTreeSet<Id<GNode>>,
    /// The nodes that `register_ghit` (0x26ac50) of the g hitter keeps (its flagged nodes +8). `on_exit` (0x26acb0)
    /// moves them into [`Self::invalid`] at each exit of a search that is not valid.
    registered: Vec<Id<GNode>>,
    /// The byte +89 (+81): the search has a `DCM2_invalid_graph_g_hitter`, thus `abort` (slot 21) gives `true` when
    /// the search is not valid. `DCM2_scale_or_affine` gives such a g hitter to each search, and `DCM2_scalable` gives
    /// none.
    abort: bool,
    /// The nodes with the bit of the flag (+128 of the scalable search, +144 of the affine search) that
    /// `DCM2_scalable` gives: the flag of `resolve_more`. A hit of one of them makes the search not valid (0x26e16a
    /// and 0x26e25a). Only `resolve_level` in the singular mode sets the flag.
    flagged: BTreeSet<Id<GNode>>,
}

impl Search {
    /// A new search of `kind`. O(1).
    const fn new(kind: SearchKind, count: bool) -> Self {
        Self {
            kind,
            valid: true,
            count,
            d_count: 0,
            r_count: 0,
            affine_counts: [0; 3],
            last_d: None,
            affine_records: [None; 3],
            affine_angles: [None; 2],
            last_r: None,
            invalid: BTreeSet::new(),
            registered: Vec::new(),
            abort: false,
            flagged: BTreeSet::new(),
        }
    }

    /// `abort()` (slot 21, 0x269f80 and 0x26a020): the byte +89 (+81) is set and the search is not valid. O(1).
    const fn aborted(&self) -> bool {
        self.abort && !self.valid
    }

    /// The test of `DCM2_scalable` (decompiled lines 243 to 255) after the walk of an affine search: the search is
    /// valid, and its counts permit `DCM2_affine_search::possible`. O(1).
    const fn affine_candidate(&self) -> bool {
        let [lines, angles, class] = self.affine_counts;
        let counts =
            (lines <= 2 && angles <= 1 && (class == 0) as i32 + lines + angles - 1 > 0) || (lines == 0 && angles == 2);
        self.valid && counts && (lines > 1 || angles != 0)
    }
}

impl<F: Application> System<F> {
    /// `DCM2_idimension_system::subdiagram_decomposition(a1, &abort, flag)` (0x649990, notes section 36.1). The
    /// result is the result of the function and the abort output (`*a2`). O(n²) in the nodes.
    ///
    /// 1. `DCM2_heap::kill_remains` on the level-1 heap (+224) and its hash table (+2832). The undesirable heap (+232)
    ///    does not change.
    /// 2. The result is `false` if `unresolved_list` is empty or holds a node of the geometry type 22.
    /// 3. In the mode 2, or with the manager globals byte +239 clear: slot 257 on each set node, then the numeric step.
    /// 4. Else, in a mode that is not 0, 4, or 5: [`Self::scalable`]. A success gives `remove_depth` (0x35c000) and the
    ///    result `true`. Then slot 257 and slot 258 (`split_out_fixed`) on each set node. Then, if no system dimension
    ///    of the type 43 is unresolved, [`Self::split_reducible`].
    /// 5. In the modes 0, 4, and 5: `DCM2_scalable` after the split (0x649f43), with the same success path. Then the
    ///    numeric step ([`Self::decomposition_numeric_step`]).
    ///
    /// # Panics
    ///
    /// For a set node (task B.5), for `remove_depth` with the byte +24 of the depth manager (task K.5), and where
    /// [`Self::scalable`] and [`Self::split_reducible`] panic.
    pub fn subdiagram_decomposition(&mut self, p: Id<Partition>, a1: bool) -> (bool, bool) {
        let plan = &mut self.partitions[p].plan;
        let removed = plan.level_1_heap.clear(&mut plan.level_1_items);
        for item in removed {
            plan.level_1_items.remove(item);
        }
        plan.level_1_table.clear();
        let unresolved = self.partitions[p].unresolved;
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, unresolved);
        if nodes.is_empty() || nodes.iter().any(|&g| self.geometry(g).kind == LOCAL_SUBDIAGRAM) {
            return (false, false);
        }
        let mode = self.partitions[p].mode;
        if mode == 2 || !self.globals.decompose_before_numeric {
            self.prepare_set_nodes(p);
            return self.decomposition_numeric_step(p, a1);
        }
        // The decompiled lines 158 thru 176: the modes 0, 4, and 5 give slot 257 a null flag and do `DCM2_scalable`
        // after the split (line 263), with the byte +239 as the result of a success.
        let late_scalable = matches!(mode, 0 | 4 | 5);
        if !late_scalable && self.scalable(p) {
            // LABEL_65 (the decompiled lines 164 to 166): `remove_depth`, and the result is the byte +239, which is
            // set on this path. The abort output does not change.
            self.remove_depth(p);
            return (true, false);
        }
        self.prepare_set_nodes(p);
        self.split_out_fixed(p);
        let dimensions = nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].system_dimensions);
        let type_43 = dimensions
            .iter()
            .any(|&d| !(6..=15).contains(&self.d_status(d)) && self.d_nodes[d].kind.0 == TYPE_43);
        if !type_43 {
            self.split_reducible_calls += 1;
            // The success path (decompiled lines 252 to 260): the dword +2824 counts the successes, and only the
            // partial resolve reads it (`move_disconnected_nodes`, 0x79a070), thus the port does not keep it.
            // `collection_of_partial_resolving_allowed` (0x798520) gives `false`: the depth manager does not get
            // `re_initialise` (0x35bdc0, measured in `c8_over_defined_rectangle`: no call). The result is `true` with
            // no abort.
            if self.split_reducible(p, a1) {
                return (true, false);
            }
        }
        // The decompiled line 263: the late `DCM2_scalable` (0x649f43) with the byte +239 set (`v62`), and its success
        // goes to LABEL_65 as above.
        if late_scalable && self.scalable(p) {
            self.remove_depth(p);
            return (true, false);
        }
        self.decomposition_numeric_step(p, a1)
    }

    /// `DCM2_idimension_system::remove_depth()` (0x35c000): `DCM2_depth_manager::seed_now_resolved` (+2608), and the
    /// dword +2656 becomes 2 for a result `true`. `seed_now_resolved` gives `false` at once when the byte +24 of the
    /// depth manager is clear. O(1).
    ///
    /// # Panics
    ///
    /// For the byte +24 set: the depths come with the localised modes (task K.5).
    fn remove_depth(&self, p: Id<Partition>) {
        assert!(
            !self.partitions[p].plan.depth_manager.byte_24,
            "DCM2_depth_manager::seed_now_resolved (remove_depth, 0x35c000) with the byte +24 comes with task K.5"
        );
    }

    /// Slot 257 of each node of `unresolved_list` with a set type bit (0x4000380), from the head. O(n + m·b) in the
    /// nodes, the members, and their bonds.
    ///
    /// For a set g node, slot 257 is `DCM2_set_g_node::unsplit_directed_distances` (0x95f260): for each member from
    /// the head, the first of its active bonds (the active count +16) whose d node gives `true` in slot 251
    /// (`unresolvable_renormalised_bond`) stops the walk. With no such bond, the slot changes nothing.
    ///
    /// # Panics
    ///
    /// For a set node with no member list (task B.5), and for a member with an unresolvable renormalised bond: slot
    /// 161 of the d node and `unsplit_translation_only` come with task C.1gm.
    fn prepare_set_nodes(&self, p: Id<Partition>) {
        for g in self.unresolved_set_nodes(p, "slot 257 of a set node in subdiagram_decomposition (0x649990)") {
            for m in self.set_members(g) {
                let renormalised = self
                    .active_bonds(m)
                    .into_iter()
                    .any(|h| self.unresolvable_renormalised_bond(self.bonds[h].d_node));
                assert!(
                    !renormalised,
                    "slot 161 of an unresolvable renormalised bond in DCM2_set_g_node::unsplit_directed_distances \
                     (0x95f260) comes with task C.1gm"
                );
            }
        }
    }

    /// Slot 258 (`split_out_fixed`, 0x95e7b0 for a set) of each set node of `unresolved_list`. A success gives the
    /// result `true` to `subdiagram_decomposition`. O(n).
    ///
    /// `DCM2_set_g_node::split_out_fixed` gives `false` for a fixed set (+140 is 0), for a set with the unmovable
    /// status 1 (+528, slot 94 `unmovable`), and for a set with no fixed member (+568, slot 87 `contains_fixed`). The
    /// unmovable status 2 goes to the test of the fixed members.
    ///
    /// # Panics
    ///
    /// For a set node with no member list (task B.5). For the unmovable status 0 (`calculate_unmoveable_status` and
    /// `analyse_fixed_dofs`), and for a set with fixed members (the `DCM2_rigid_freedoms` of the members and
    /// `split_fixed`): task C.1gm.
    fn split_out_fixed(&self, p: Id<Partition>) {
        for g in self.unresolved_set_nodes(p, "DCM2_set_g_node::split_out_fixed (0x95e7b0)") {
            if self.g_nodes[g].fixed == FixedState::FIXED {
                continue;
            }
            let data = self.app_set_data(g);
            assert!(
                data.unmovable != 0,
                "calculate_unmoveable_status of DCM2_set_g_node::split_out_fixed (0x95e7b0) comes with task C.1gm"
            );
            assert!(
                data.unmovable == 1 || data.fixed_members <= 0,
                "DCM2_set_g_node::split_out_fixed (0x95e7b0) of a set with fixed members comes with task C.1gm"
            );
        }
    }

    /// The nodes of `unresolved_list` with a set type bit (0x4000380), from the head. O(n).
    ///
    /// # Panics
    ///
    /// With `what` for a set node with no member list (a relative transform node, task B.5).
    fn unresolved_set_nodes(&self, p: Id<Partition>, what: &str) -> Vec<Id<GNode>> {
        let unresolved = self.partitions[p].unresolved;
        let sets: Vec<Id<GNode>> = nodes_of(&self.g_nodes, &self.g_lists, unresolved)
            .into_iter()
            .filter(|&g| self.geometry(g).type_bit & SET_TYPE_BITS != 0)
            .collect();
        assert!(
            sets.iter().all(|&g| self.is_app_set(g)),
            "{what} of a set node with no member list comes with task B.5"
        );
        sets
    }

    /// LABEL_36 of `subdiagram_decomposition` (0x649990): the numeric step. The result is the result of the function
    /// and the abort output. O(n) calls of `resolvable`.
    ///
    /// 1. The abort test. Then `DCM2_depth_manager::reset` (+2608) and the byte +2633 = 1.
    /// 2. `seek_numerical(single, true, a1, false, false)`. A plan node gives `true`.
    /// 3. The abort test. Then g = `a1` and (the last command is not 8 or 9). With option 1000510 at 1, g is the
    ///    manager globals byte +19 ("use best code").
    /// 4. With option 1038100, an object at +3280 (none in the port), or the byte +19: if g, `seek_numerical(global(a1,
    ///    true, false), false, false, true, false)`. Else, if g: `seek_numerical(global(a1, true, true), false, false,
    ///    true, true)`. A plan node gives `true`. The slots 21 and 22 of the manager are `configuring_state` and
    ///    `configured` of the base class, thus the step goes on.
    /// 5. The result of `seek_numerical(global(a1, false, true), false, a1, false, false)`.
    pub fn decomposition_numeric_step(&mut self, p: Id<Partition>, a1: bool) -> (bool, bool) {
        if self.user_abort(false) {
            return (false, true);
        }
        let depths = &mut self.partitions[p].plan.depth_manager;
        depths.reset();
        depths.byte_25 = true;
        if self.seek_numerical(p, SubResolvabilityParameters::single(), true, a1, false, false) {
            return (true, false);
        }
        if self.user_abort(false) {
            return (false, true);
        }
        let mut global = a1 && !matches!(self.partitions[p].last_command, 8 | 9);
        if self.globals.options.get(NUMERICAL_RESOLVE_METHOD) == 1 {
            global = self.globals.use_best_code;
        }
        let x2d = self.globals.options.flag(X2D_BEHAVIOUR) || self.globals.use_best_code;
        if global {
            let params = SubResolvabilityParameters::global(a1, true, !x2d);
            if self.seek_numerical(p, params, false, false, true, !x2d) {
                return (true, false);
            }
        }
        let params = SubResolvabilityParameters::global(a1, false, true);
        (self.seek_numerical(p, params, false, a1, false, false), false)
    }

    /// The localised test of `DCM2_scalable` (0x95b740) and `DCM2_scale_or_affine` (0x95a4d0) for the system of `g`:
    /// `a_localised_solving_mode` (the modes 4 and 5) with option 1038300 (`LocalisedSolvingImprovements`) at 1 or
    /// 15. `DCM2_scalable` gives the result to the byte +40 of its scalable searches, and the two functions then run
    /// no affine search. O(1).
    fn localised_search_count(&self, g: Id<GNode>) -> bool {
        matches!(self.partitions[self.partition_of(g)].mode, 4 | 5)
            && matches!(self.globals.options.get(LOCALISED_IMPROVEMENTS), 1 | 15)
    }

    /// `DCM2_scalable(system, flag)` (0x95b740). The result is `true` if a search changes the plan. O(n²) in the
    /// nodes and the bonds.
    ///
    /// 1. For each node of `unresolved_list` from the head, with no flag of the searches and no type bit of
    ///    0xE703B80: a scalable search walks from the node. If `progress` gives `true`, `perform` runs
    ///    (`scalable_searches`).
    /// 2. After a `perform`, the ends of the scale d nodes go back to the lists (`scalable_release_ds_list`), and the
    ///    result is `true` with no affine search.
    /// 3. Else the flags go. Without the localised test (`localised_search_count`), the same loop with an affine
    ///    search. Its test of the counts gives `possible` and `perform`.
    ///
    /// The localised test also sets the byte +40 of each scalable search: the hits then count the freedoms and the
    /// rows (task K.5).
    ///
    /// Measured with `gdb` in `gen_14581_30` (step 53): `perform` makes a `DCM2_d_scalable_g_node`, and
    /// `subdiagram_decomposition` calls `remove_depth()`. The compute of the plan calls `DCM2_scalable_g_node::compute`,
    /// which scales 7 geometries (`DCM2_gm_scale`).
    ///
    /// # Panics
    ///
    /// For the counts of the byte +40 (task K.5), for the `perform` of an affine search (the constructor of
    /// `DCM2_affine_g_node`, task N.3), and where the hits, `possible`, and `perform` panic.
    pub fn scalable(&mut self, p: Id<Partition>) -> bool {
        let unresolved = self.partitions[p].unresolved;
        let Some(head) = self.g_lists[unresolved].head() else {
            return false;
        };
        // Decompiled lines 90 thru 106: `a_localised_solving_mode` with option 1038300 at 1 or 15 gives the byte +40
        // of each scalable search, and no affine search runs.
        let count = self.localised_search_count(head);
        let ds = self.g_lists.insert(NodeList::new());
        let performed = self.scalable_searches(p, head, ds, count);
        if performed {
            self.scalable_release_ds_list(p, ds);
        }
        self.g_lists.remove(ds);
        if performed || count {
            return performed;
        }
        let Some(head) = self.g_lists[unresolved].head() else {
            return false;
        };
        let ds = self.g_lists.insert(NodeList::new());
        let performed = self.affine_searches(p, head, ds);
        self.scalable_release_ds_list(p, ds);
        self.g_lists.remove(ds);
        performed
    }

    /// The loop of the affine searches of `DCM2_scalable` (0x95b740, decompiled lines 205 to 258), from `head`. The
    /// result is `true` if a `perform` gives `true`. O(n²) in the nodes and the bonds.
    ///
    /// The loop is the loop of [`Self::scalable_searches`] with an affine search: a search whose counts permit
    /// `possible` ([`Search::affine_candidate`]) and whose `possible` is not −1 gives `perform`
    /// ([`Self::affine_perform`]). Then the loop starts again at the node after the head of `unresolved_list`. The
    /// ends of the resolved d nodes go into the list `ds`.
    ///
    /// # Panics
    ///
    /// Where the searches and `perform` panic.
    fn affine_searches(&mut self, p: Id<Partition>, head: Id<GNode>, ds: Id<NodeList<GNode>>) -> bool {
        let unresolved = self.partitions[p].unresolved;
        let mut flags = WalkFlags::default();
        let mut performed = false;
        let mut g = head;
        loop {
            let next = self.g_nodes[g].links.next().expect("a node of a list has a next node");
            if !flags.g.contains(&g) && self.geometry(g).type_bit & SEARCH_SKIP_BITS == 0 {
                let mut search = Search::new(SearchKind::Affine, false);
                search.flagged.clone_from(&self.partitions[p].plan.resolve_flag);
                self.search_walk(g, &mut search, &mut flags);
                if search.affine_candidate() && self.affine_possible(&search) {
                    performed |= self.affine_perform(p, &mut search, ds);
                    let Some(head) = self.g_lists[unresolved].head() else {
                        return performed;
                    };
                    g = self.g_nodes[head]
                        .links
                        .next()
                        .expect("a node of a list has a next node");
                    if g == head {
                        return performed;
                    }
                    continue;
                }
            }
            let head = self.g_lists[unresolved].head().expect("the list has a node");
            if next == head {
                return performed;
            }
            g = next;
        }
    }

    /// The loop of the scalable searches of `DCM2_scalable` (0x95b740, decompiled lines 105 to 147), from `head`.
    /// The result is `true` if a search gives `perform`. O(n²) in the nodes and the bonds.
    ///
    /// The loop reads the next node of a node before its search. After a `perform`
    /// ([`Self::scalable_perform`]), the loop starts again at the node after the head of `unresolved_list`, because
    /// the code reads the head again and then its next node. In each pass, the loop stops when the next node is the
    /// head. The flags of the searches stay for the full loop. The ends of each scale d node go into the list `ds`.
    ///
    /// # Panics
    ///
    /// Where the searches and `perform` panic.
    fn scalable_searches(&mut self, p: Id<Partition>, head: Id<GNode>, ds: Id<NodeList<GNode>>, count: bool) -> bool {
        let unresolved = self.partitions[p].unresolved;
        let mut flags = WalkFlags::default();
        let mut performed = false;
        let mut g = head;
        loop {
            let next = self.g_nodes[g].links.next().expect("a node of a list has a next node");
            if !flags.g.contains(&g) && self.geometry(g).type_bit & SEARCH_SKIP_BITS == 0 {
                let mut search = Search::new(SearchKind::Scalable, count);
                search.flagged.clone_from(&self.partitions[p].plan.resolve_flag);
                self.search_walk(g, &mut search, &mut flags);
                if self.search_progress(&search) {
                    performed |= self.scalable_perform(p, &search, g, ds);
                    let Some(head) = self.g_lists[unresolved].head() else {
                        return performed;
                    };
                    g = self.g_nodes[head]
                        .links
                        .next()
                        .expect("a node of a list has a next node");
                    if g == head {
                        return performed;
                    }
                    continue;
                }
            }
            let head = self.g_lists[unresolved].head().expect("the list has a node");
            if next == head {
                return performed;
            }
            g = next;
        }
    }

    /// The end of `DCM2_scalable` (0x95b740, decompiled lines 168 to 180) after a `perform`: each node of the list
    /// `ds`, from the head, gets slot 177 (`move_now_resolvable_to_unknown_list(U)`, with the unknown list U). If the
    /// result is not the node, the node goes to the head of `unresolved_list` (slot 20). The loop ends when `ds` is
    /// empty. O(n) calls of `resolvable`.
    fn scalable_release_ds_list(&mut self, p: Id<Partition>, ds: Id<NodeList<GNode>>) {
        let (unknown, unresolved) = (self.partitions[p].unknown, self.partitions[p].unresolved);
        while let Some(g) = self.g_lists[ds].head() {
            if self.move_now_resolvable_to_unknown_list(p, g, unknown) != Some(g) {
                move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(unresolved), None);
            }
        }
    }

    /// The searches of `DCM2_scale_or_affine(a1, a2, a3, a4, a5, a6)` (0x95a4d0), which `verify` of a split marker
    /// calls (`system/split_off.rs`). `sets` holds a5 and a6, or nothing. The result is `true` if a search finds a
    /// scalable or affine subdiagram. O(n²) in the nodes and the bonds.
    ///
    /// 1. A scalable search (with the byte +40 clear) walks from each start node that no scalable search of this call
    ///    found. A node of a5 makes a search not valid (the flag g hitter). `progress` decides.
    /// 2. The flags go. With a5, each node of the four walks that is not a system node (slot 5 `a_g_node`, slot 55
    ///    `system(false)`) goes into a5.
    /// 3. The same with an affine search and a6. The counts of [`Search::affine_candidate`] and `possible` decide.
    ///
    /// A success stops the searches, and the result is `true` with no other change (the decompiled lines 231 and
    /// 485). Measured with `gdb` in `gen_1334_30` (step 53): the scalable search from the first start of the fifth
    /// call (a5 null) gives `progress` 1.
    ///
    /// # Panics
    ///
    /// Where the hits and `possible` panic. In a localised mode with option 1038300 at 1 or 15, the affine phase
    /// does not run (`LABEL_65`).
    pub(crate) fn scale_or_affine_searches(
        &self,
        starts: &[Id<GNode>],
        mut sets: Option<[&mut Vec<Id<GNode>>; 2]>,
    ) -> bool {
        for (k, kind) in [SearchKind::Scalable, SearchKind::Affine].into_iter().enumerate() {
            // `LABEL_65` (decompiled lines 317 thru 334): in a localised mode of the system of a1 with option 1038300 at
            // 1 or 15, the affine phase walks no node, and a6 does not change.
            if kind == SearchKind::Affine && starts.first().is_some_and(|&g| self.localised_search_count(g)) {
                continue;
            }
            // The local flagged nodes v112 of the phase: a copy of a5 (a6). The g hitter of each search adds the nodes
            // that it registers when the search is not valid.
            let mut invalid: BTreeSet<Id<GNode>> = sets
                .as_ref()
                .map(|s| s[k].iter().copied().collect())
                .unwrap_or_default();
            let mut flags = WalkFlags::default();
            for &g in starts {
                if flags.g.contains(&g) {
                    continue;
                }
                let mut search = Search::new(kind, false);
                search.invalid = std::mem::take(&mut invalid);
                search.abort = true;
                self.search_walk(g, &mut search, &mut flags);
                invalid = std::mem::take(&mut search.invalid);
                let found = match kind {
                    SearchKind::Scalable => self.search_progress(&search),
                    SearchKind::Affine => search.affine_candidate() && self.affine_possible(&search),
                };
                // `LABEL_99` and `LABEL_100`: a success releases the flags and gives 1. The sets do not change.
                if found {
                    return true;
                }
            }
            // The visit list of each walk goes onto the stack from its last visit, and the loop reads the stack from
            // its top: the last walk first, and each walk from its first visit.
            if let Some(sets) = sets.as_mut() {
                for g in flags.visits.into_iter().rev().flatten() {
                    if !self.system_node(g) && !sets[k].contains(&g) {
                        sets[k].push(g);
                    }
                }
            }
        }
        false
    }

    /// `g_hit` of the two searches: `DCM2_scalable_search::g_hit` (0x26e130) and `DCM2_affine_search::g_hit`
    /// (0x26e220). The result is always `true`. O(1).
    ///
    /// 1. `register_ghit` (slot 3) and `hit_invalid_piece_of_graph` (slot 2) of the g hitter: a node of a5 (a6) of
    ///    `DCM2_scale_or_affine` makes the search not valid.
    /// 2. A node that is not valid for the search makes the search not valid. A valid node of a valid search adds
    ///    its freedoms only with the byte +40 (+32), which is clear in the slice.
    ///
    /// Measured with `gdb` in `gen_9703_30`: the affine search of `DCM2_scale_or_affine` from a node of a6 records no
    /// d node, thus the test of the g hitter comes before the bonds of the node.
    ///
    /// # Panics
    ///
    /// For a valid node of a valid search with the byte +40 (the localised modes, task K.5).
    fn search_g_hit(&self, g: Id<GNode>, search: &mut Search) {
        if search.invalid.contains(&g) || search.flagged.contains(&g) {
            search.valid = false;
        }
        let valid = match search.kind {
            SearchKind::Scalable => self.valid_scalable_subdiagram(g),
            SearchKind::Affine => self.valid_affine_subdiagram(g),
        };
        if !valid {
            search.valid = false;
            return;
        }
        assert!(
            !(search.valid && search.count),
            "the freedom count of the g_hit of DCM2_scalable (0x26e130) comes with task K.5"
        );
    }

    /// `DCM2_g_node::valid_scalable_subdiagram()` (0x591530). O(1).
    ///
    /// The node is free (+140 is 2), its status is not 2, it has no set, it is not a rim node of a PGM loop
    /// (`a_pgm_loop_rim_node`, 0x5f56f0, [`Self::a_pgm_loop_rim_node`]), and its geometry type is in
    /// [`SCALABLE_TYPES`]. `DCM2_g_node::scale_invariant()` (0x591590) has the same test.
    pub(crate) fn valid_scalable_subdiagram(&self, g: Id<GNode>) -> bool {
        self.valid_subdiagram_node(g)
            && !self.a_pgm_loop_rim_node(g)
            && usize::try_from(self.geometry(g).kind.0)
                .ok()
                .and_then(|t| SCALABLE_TYPES.get(t))
                .copied()
                .unwrap_or(false)
    }

    /// `DCM2_g_node::valid_affine_subdiagram()` (0x5915f0): as [`Self::valid_scalable_subdiagram`], with no rim test
    /// and the types of [`AFFINE_TYPES`]. O(1).
    fn valid_affine_subdiagram(&self, g: Id<GNode>) -> bool {
        let kind = self.geometry(g).kind.0;
        self.valid_subdiagram_node(g) && (0..=23).contains(&kind) && (AFFINE_TYPES >> kind) & 1 != 0
    }

    /// The first three tests of the two validity tests: the node is free (+140 as an unsigned value is more than 1),
    /// its status is not 2, and `my_set` gives no set. O(1).
    fn valid_subdiagram_node(&self, g: Id<GNode>) -> bool {
        u32::from_ne_bytes(self.g_nodes[g].fixed.0.to_ne_bytes()) > 1
            && self.s_status(g) != 2
            && self.my_set(g).is_none()
    }

    /// `d_hit` of the two searches: `DCM2_scalable_search::d_hit` (0x26c070) and `DCM2_affine_search::d_hit`
    /// (0x26ae90). The result `true` lets the walk go to the partner. O(1).
    ///
    /// The scalable search first reads the pattern node of a d node of the type 42
    /// ([`Self::scalable_pattern_hit`]). A passive bond gives `false`. The scalable search also gives `false` for a d
    /// node that blocks a scale (`scale_blocking`, 0x408350). A bond of a search that is not valid gives `true`. Refer
    /// to [`Self::scalable_d_hit`] and [`Self::affine_d_hit`] for a valid search.
    ///
    /// # Panics
    ///
    /// Where [`Self::scalable_pattern_hit`] and the two hits of a valid search panic.
    fn search_d_hit(&self, h: Id<super::nodes::Bond>, search: &mut Search) -> bool {
        let d = self.bonds[h].d_node;
        if search.kind == SearchKind::Scalable {
            if self.d_nodes[d].kind.0 == PATTERN {
                self.scalable_pattern_hit(d);
            }
            if self.bonds[h].passive || self.scale_blocking(d) {
                return false;
            }
            if search.valid {
                self.scalable_d_hit(d, search);
            }
            return true;
        }
        if self.bonds[h].passive {
            return false;
        }
        if !search.valid || self.affine_invariant(d) {
            return true;
        }
        self.affine_d_hit(d, search);
        true
    }

    /// The block of the type 42 of `DCM2_scalable_search::d_hit` (0x26c070, the decompiled lines 31 to 49) for the
    /// star d node `d` of a pattern star. O(1).
    ///
    /// P is the pattern node of the star: the g node of the first bond of the third star d node (+544) of the pattern
    /// star (slot 291, `pattern_star`, 0x7bd8e0). Slot 137 of P is the base `DCM2_g_node::linear_pattern_node`
    /// (0x270bc0) for each node other than a linear pattern node, and then the block does nothing. For a linear
    /// pattern node, a 2D pattern node at P +544 goes into the search +120. Only `perform` (0x95b360) reads +120, for
    /// its `DCM2_d_scalable_g_node`. A d node of the type 42 is not a dimension (`a_dimension`), thus it is scale
    /// invariant (slot 108, 0x401b60), and the rest of `d_hit` reads only its status.
    ///
    /// # Panics
    ///
    /// For a linear pattern node with a 2D pattern node (+544 is not null): no function of the port writes +544 of
    /// a linear pattern node (task B.4).
    fn scalable_pattern_hit(&self, d: Id<DNode>) {
        let star = self
            .pattern_star_of_d(d)
            .expect("DCM2_scalable_search::d_hit (0x26c070): a d node of the type 42 has a pattern star (slot 291)");
        let pattern = self.star_third_node(star);
        if self.geometry(pattern).kind != GeometryKind::LINEAR_PATTERN {
            return;
        }
        let object = self.g_nodes[pattern].pattern.as_ref().map_or(0, |data| data.word_544);
        assert!(
            object == 0,
            "the 2D pattern node (+544) of a linear pattern node in DCM2_scalable_search::d_hit (0x26c070) comes with \
             task B.4"
        );
    }

    /// The part of `DCM2_scalable_search::d_hit` (0x26c070) for a valid search and a d node that does not block a
    /// scale. The result of `d_hit` is then always `true`. O(1).
    ///
    /// 1. A d node that is not scale invariant ([`Self::d_scale_invariant`]) and is not the last counted d node (+96)
    ///    adds 1 to the count +112 and becomes the last d node. Its measured value v (slot 92,
    ///    [`Self::d_hit_measured_value`]) with L (manager globals +88) > |v| makes the search not valid.
    /// 2. With the manager globals byte +16, option 1038100, or option 10510 above 0, the type class step
    ///    ([`Self::zero_size_class_item`]) can make the search not valid. The step reads only the zero mark (+548) of
    ///    an equal size, thus with no equal size that has the mark, the port does not read the type classes.
    /// 3. A valid search with the byte +40 adds the rows of the d node to the dword +76.
    /// 4. A d node with the status 2 makes a valid search not valid.
    ///
    /// The byte +16 of the manager globals is 0 (measured in `k5_drag_line`), and the port does not keep it.
    ///
    /// # Panics
    ///
    /// For the byte +40 (the localised modes, task K.5), and where [`Self::d_hit_measured_value`] panics.
    fn scalable_d_hit(&self, d: Id<DNode>, search: &mut Search) {
        if !self.d_scale_invariant(d) && search.last_d != Some(d) {
            search.d_count += 1;
            search.last_d = Some(d);
            // `comisd` of L and |v| with `jbe` (0x26c127): a NaN keeps the search valid.
            if let Some(v) = self.d_hit_measured_value(d)
                && !jbe(self.globals.resolutions.linear, v.abs())
            {
                search.valid = false;
                return;
            }
            if self.zero_valued_equal_size() && self.use_type_classes() && self.zero_size_class_item(d) {
                search.valid = false;
                return;
            }
            assert!(
                !search.count,
                "the rows of DCM2_scalable_search::d_hit (0x26c070) in a localised mode come with task K.5"
            );
        }
        if self.d_status(d) == 2 {
            search.valid = false;
        }
    }

    /// The part of `DCM2_affine_search::d_hit` (0x26ae90) for a valid search and a d node that is not affine invariant.
    /// The result of `d_hit` is then always `true`. O(1).
    ///
    /// A d node that is not an angle (slot 204): if it is not one of the first three records (+88 thru +104), it goes
    /// into the next free record, and the count +128 increases by 1. From the fourth such d node, only the count
    /// increases.
    ///
    /// An angle: if the first angle record (+112) is the node, nothing changes. Two PERPENDICULARs with the same
    /// absolute parallel class (+148) of their first ends write that class into +136. A different class in +136
    /// makes the search not valid. With two angles already, a third angle makes the search not valid, except a
    /// PERPENDICULAR with the class of the two. Else the angle goes into the next record (+112, +120), and the count
    /// +132 increases by 1.
    fn affine_d_hit(&self, d: Id<DNode>, search: &mut Search) {
        if !self.d_angle(d) {
            let n = search.affine_counts[0];
            let records = &mut search.affine_records;
            if records
                .iter()
                .take(usize::try_from(n).unwrap_or(0))
                .any(|&r| r == Some(d))
            {
                return;
            }
            if let Some(slot) = usize::try_from(n).ok().and_then(|i| records.get_mut(i)) {
                *slot = Some(d);
            }
            search.affine_counts[0] = n + 1;
            return;
        }
        let class = |x: Id<DNode>| {
            let g = self.bonds[self.d_nodes[x].bonds[0]].g_node;
            self.g_nodes[g].classes[0].wrapping_abs()
        };
        let perpendicular = |x: Id<DNode>| self.d_nodes[x].kind.0 == 5;
        let n = search.affine_counts[1];
        if n > 0 {
            let first = search.affine_angles[0].expect("the first angle record of the affine search");
            if first == d {
                return;
            }
            if perpendicular(first) && perpendicular(d) && class(d) == class(first) {
                let known = search.affine_counts[2];
                if class(d) != known && known != 0 {
                    search.valid = false;
                } else {
                    search.affine_counts[2] = class(d);
                }
                return;
            }
            if n > 1 {
                let second = search.affine_angles[1].expect("the second angle record of the affine search");
                if second == d {
                    return;
                }
                let known = search.affine_counts[2];
                if !perpendicular(second)
                    || !perpendicular(d)
                    || class(d) != class(second)
                    || (class(d) != known && known != 0)
                {
                    search.valid = false;
                    return;
                }
                if perpendicular(first) {
                    search.affine_angles = [Some(second), Some(first)];
                }
                search.affine_counts[2] = class(d);
                return;
            }
        }
        if let Some(slot) = usize::try_from(n).ok().and_then(|i| search.affine_angles.get_mut(i)) {
            *slot = Some(d);
        }
        search.affine_counts[1] = n + 1;
    }

    /// `DCM2_scalable_search::progress()` (0x9594c0). O(b) in the bonds of the ends of the counted node and of their
    /// identical nodes.
    ///
    /// 1. A search that is not valid (+88), or whose counts +112 and +116 do not add to 1, gives `false`.
    /// 2. With the byte +40 and the dwords +72 and +76 not equal: `false`. The port has no such search.
    /// 3. One counted d node (+96): [`Self::d_scalable`] and not slot 249 ([`Self::conflicting_bonds`]).
    /// 4. One row of an r node (+104): `is_r_node_scalable` ([`Self::r_node_scalable`]).
    ///
    /// Measured in `c8_rectangle` (step 85): the scalable search from a split child of a two-point marker counts only
    /// the renormalised d node of the type 43. Measured with `gdb`: in `gen_13980_30` (the verify of the marker cn
    /// 17/18, the search from cn 5) and in `gen_13404_30`, a valid search counts one d node that is not scale
    /// invariant, and `progress` gives 1 on the original. Measured with `gdb` in `cad_10035_30` and `cad_10432_30`:
    /// the walk goes through the variable of a d node and its cf list to an e node that is not scale invariant, and
    /// `e_hit` (0x26c370) makes the search not valid.
    ///
    /// # Panics
    ///
    /// For the byte +40 (the freedom count of the localised modes, task K.5), and where the callees panic.
    fn search_progress(&self, search: &Search) -> bool {
        if !search.valid || search.d_count + search.r_count != 1 {
            return false;
        }
        assert!(
            !search.count,
            "the freedom count of DCM2_scalable_search::progress (0x9594c0) comes with task K.5"
        );
        if search.d_count == 1 {
            let d = search.last_d.expect("a counted d node is the last d node (+96)");
            self.d_scalable(d) && !self.conflicting_bonds(d)
        } else if search.r_count == 1 {
            let r = search.last_r.expect("a counted r node is the last r node (+104)");
            self.r_node_scalable(r)
        } else {
            true
        }
    }

    /// `DCM2_d_node::scalable()` (0x4083c0). O(1).
    ///
    /// 1. A d node that is scale invariant (slot 108, [`Self::d_scale_invariant`]) or of the type 43 is not
    ///    scalable.
    /// 2. With the identity class (+144) of the first end 0 or less, or a different class of the second end: `true`.
    /// 3. Two ends of one identity class: `false`, but for a first end of the type 2 or 12,
    ///    `DCM2_dm_between_opposite_sides` of the dimension data (slot 40) decides.
    ///
    /// # Panics
    ///
    /// For `DCM2_dm_between_opposite_sides` (0x38d2a0): the help vectors of the dimension data come with task N.3.
    fn d_scalable(&self, d: Id<DNode>) -> bool {
        if self.d_scale_invariant(d) || self.d_nodes[d].kind.0 == TYPE_43 {
            return false;
        }
        let [g1, g2] = self.first_bond_ends(d);
        let class = self.g_nodes[g1].identity_class;
        if class <= 0 || self.g_nodes[g2].identity_class != class {
            return true;
        }
        if matches!(self.geometry(g1).kind.0, 2 | 12) {
            not_in_slice(
                "DCM2_dm_between_opposite_sides of DCM2_d_node::scalable",
                0x38_d2a0,
                "N.3",
            );
        }
        false
    }

    /// `DCM2_d_node::conflicting_bonds()` (slot 249, 0x3ff3c0). O(b) in the bonds of the two ends and of their
    /// identical nodes.
    ///
    /// With `lines` for two ends of the type 1: if the identity class (+144) of the first end is 0 or less, the first
    /// end is a circle (the type 2 or 12), or the second end has a different class, the result is
    /// `conflict(g1, g2)`, then `conflict(g2, g1)` ([`Self::conflict`]). Else the result is `true`.
    ///
    /// The slot of a `DCM2_renormalise_d_node` (0x403080) makes the same tests, and then, if they give `false`, the
    /// base function (a direct call) of its partner (+312).
    ///
    /// # Panics
    ///
    /// Where [`Self::conflict`] panics.
    fn conflicting_bonds(&self, d: Id<DNode>) -> bool {
        let partner = self.split_nodes.renormalised.get(&d).map(|r| r.partner);
        self.base_conflicting_bonds(d) || partner.is_some_and(|e| self.base_conflicting_bonds(e))
    }

    /// The base slot 249 `DCM2_d_node::conflicting_bonds()` (0x3ff3c0) of [`Self::conflicting_bonds`]. O(b) in the
    /// bonds of the two ends and of their identical nodes.
    fn base_conflicting_bonds(&self, d: Id<DNode>) -> bool {
        let [g1, g2] = self.first_bond_ends(d);
        let (t1, t2) = (self.geometry(g1).kind, self.geometry(g2).kind);
        let lines = t1 == GeometryKind::LINE && t2 == GeometryKind::LINE;
        let class = self.g_nodes[g1].identity_class;
        let separate = class <= 0 || matches!(t1.0, 2 | 12) || self.g_nodes[g2].identity_class != class;
        !separate || self.conflict(g1, g2, d, lines) || self.conflict(g2, g1, d, lines)
    }

    /// `conflict(a1, a2, d, lines)` (0x3ff180): `true` if a different d node joins `a1` to the identity class of
    /// `a2` in a form that conflicts with `d`. O(b) in the bonds of `a1` and of its identical nodes.
    ///
    /// 1. With `lines` and a line class of `a1` (`line_class`, 0xb373e0): slot 47 of that class
    ///    (`mutual_coincident(line class of a2, 512, null, true)`) gives `true` if a point class is COINCIDENT to the
    ///    two line classes.
    /// 2. `store_all_bonds(a1, stack, null)` (0x5ecab0, [`Self::store_all_bonds_of_node`]). From the top of the
    ///    stack, a bond whose other end has an identity class more than 0 that is the class of `a2`, with a d node
    ///    that is not `d`, gives `true` if its d node is a COINCIDENT (type 6). With `lines`, an angle (slot 204) that
    ///    is not a PARALLEL (type 4) also gives `true`, and an angle that is a PARALLEL does not.
    ///
    /// # Panics
    ///
    /// For a line class of `a1` with no line class of `a2`, and where `mutual_coincident_classes` and the class
    /// readers panic.
    fn conflict(&self, a1: Id<GNode>, a2: Id<GNode>, d: Id<DNode>, lines: bool) -> bool {
        if lines && let Some(c1) = self.node_class(a1, GComp::LINE) {
            let c2 = self.node_class(a2, GComp::LINE).expect(
                "conflict (0x3ff180) of two lines with a line class for the first line only is not in the slice",
            );
            if !self.mutual_coincident_classes(c1, c2, GComp::POSITION, true).is_empty() {
                return true;
            }
        }
        let mut stack = Vec::new();
        self.store_all_bonds_of_node(a1, None, &mut stack);
        let class = self.g_nodes[a2].identity_class;
        stack.iter().rev().any(|&h| {
            let other = self.partner(h);
            let e = self.bonds[h].d_node;
            let joined = self.g_nodes[other].identity_class;
            if joined <= 0 || joined != class || e == d {
                return false;
            }
            let kind = self.d_nodes[e].kind.0;
            if lines && self.d_angle(e) {
                kind != 4
            } else {
                kind == COINCIDENT
            }
        })
    }

    /// The g nodes of the first bond (+120) of `d` and of its pair (+64). O(1).
    fn first_bond_ends(&self, d: Id<DNode>) -> [Id<GNode>; 2] {
        let first = self.d_nodes[d].bonds[0];
        [self.bonds[first].g_node, self.partner(first)]
    }

    /// `DCM2_g_node::store_all_bonds(stack, skip)` (0x5ecab0): push each bond of `g` onto `stack`. O(b) in the bonds
    /// of `g` and of its identical nodes.
    ///
    /// For each bond h of `g` from the head, passive bonds also, with a d node that is not `skip` and that `ignore`
    /// ([`Self::d_ignore`]) does not accept: an identity (bit 0 of +296) with one active bond of the two recurses
    /// into the other node of h, with the d node of h as `skip`. Else h goes onto the stack if the identity class of
    /// `g` (+144) is 0 or less or is not the class of the other node of h. The original reads the stack from the
    /// top, thus the caller reads `stack` from its end.
    ///
    /// This is `store_all_bonds_of_kind` (0x5ecc80) with no test of the type.
    pub(crate) fn store_all_bonds_of_node(&self, g: Id<GNode>, skip: Option<Id<DNode>>, stack: &mut Vec<Id<Bond>>) {
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let d = self.bonds[h].d_node;
            if skip == Some(d) || self.d_ignore(d) {
                continue;
            }
            let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
            let other = self.bonds[pair].g_node;
            if self.d_nodes[d].flags & 1 != 0 && !(self.bonds[h].passive && self.bonds[pair].passive) {
                self.store_all_bonds_of_node(other, Some(d), stack);
                continue;
            }
            let class = self.g_nodes[g].identity_class;
            if class <= 0 || self.g_nodes[other].identity_class != class {
                stack.push(h);
            }
        }
    }

    /// `is_r_node_scalable(r)` (0x959030). O(b) in the bonds of the concentric point and of its identical nodes.
    ///
    /// 1. For a circle (the type 2 or 12) with a concentric point (`concentric_point(g, false)`): an active COINCIDENT
    ///    of that point (`store_all_active(6)`, from the top of the stack) whose other end is a line that is TANGENT
    ///    to the circle (`tangent_to`) gives `false`.
    /// 2. An r node that is not rigid (bit 0 of +232) gives `true`.
    /// 3. A rigid r node with a variable (+128) gives `true`. With no variable, it gives L ≤ |v| (`comisd` with
    ///    `setbe`: a NaN gives `true`), with v the solved value (slot 95, `r_solved_value`).
    fn r_node_scalable(&self, r: Id<RNode>) -> bool {
        // The g node of the list of the radius bond (`*(*(r +120) +8) +24`), not the geometry node +240.
        let g = self.radius_bond_owner(r);
        if matches!(self.geometry(g).kind.0, 2 | 12)
            && let Some(point) = self.concentric_point(g, false)
        {
            let mut stack = Vec::new();
            self.store_active_bonds_of_kind(point, ConstraintKind::COINCIDENT, None, &mut stack);
            let tangent_line = stack.iter().rev().any(|&h| {
                let other = self.partner(h);
                self.geometry(other).kind == GeometryKind::LINE && self.tangent_to(other, g)
            });
            if tangent_line {
                return false;
            }
        }
        if !self.r_nodes[r].rigid || self.r_nodes[r].variable.is_some() {
            return true;
        }
        jbe(self.globals.resolutions.linear, self.r_solved_value(r).abs())
    }

    /// `true` if an equal size has the byte +548 (`zero_value`, [`super::equal_distance::EqualSize::zero`]). O(n) in
    /// the g nodes.
    fn zero_valued_equal_size(&self) -> bool {
        self.g_nodes
            .iter()
            .any(|(_, node)| node.equal_size.as_ref().is_some_and(|size| size.zero == Some(true)))
    }

    /// The type class step of `DCM2_scalable_search::d_hit` (0x26c070, the decompiled lines 70 thru 97) for the d node
    /// `d`: `true` if the search becomes not valid. O(b) in the items of the class of the first bond.
    ///
    /// T1 and T2 are the type classes of the first bond (+120) of `d` and of its pair (`DCM2_h_node::type_class`,
    /// 0x61ef70, [`Self::bond_type_class`]). With the two classes, each item of T1 from the head (also the passive
    /// items) whose other end has the class T2: its d node D must be a dimension (`DCM2_v_node::a_dimension`) with no
    /// variable (+128), and the equal size of D (slot 77) must have the zero mark (+548). Then the result is `true`.
    ///
    /// Measured with `gdb` in the CAD models of the seeds 38259 and 38612 (size 30): `analyse_equal_dist` gives the
    /// size 0 to an equal size, and the zero mark of that size then stops the scalable search.
    ///
    /// # Panics
    ///
    /// For the reads of the type classes of a make that stopped (`TypeClasses::type_class`).
    fn zero_size_class_item(&self, d: Id<DNode>) -> bool {
        let tt = self.active_tt(self.partition_of_d(d));
        let [h1, h2] = self.d_nodes[d].bonds;
        let (Some(t1), Some(t2)) = (self.bond_type_class(h1, tt), self.bond_type_class(h2, tt)) else {
            return false;
        };
        self.type_classes.classes[t1].items.iter().any(|&t| {
            if self.other_end_class(t) != Some(t2) {
                return false;
            }
            let item = self.bonds[self.type_classes.items[t].bond].d_node;
            a_dimension(self.d_nodes[item].kind)
                && !self.dimension_has_variable(item)
                && self
                    .equal_size_of_d(item)
                    .is_some_and(|size| self.equal_size(size).zero == Some(true))
        })
    }

    /// `DCM2_d_node::affine_invariant()` (0x4083b0): the types 4 and 6. O(1).
    #[must_use]
    pub fn affine_invariant(&self, d: Id<DNode>) -> bool {
        (self.d_nodes[d].kind.0 & !2) == 4
    }

    /// `DCM2_d_node::scale_invariant()` (slot 108, 0x401b60) for each d node type.
    ///
    /// A d node with a variable (the cf node at +128), a d node that is not a dimension (`a_dimension`, 0xb86360), the
    /// type 73, an angle (slot 204), and a d node with an equal handler (+288, an internal distance of an
    /// EQUAL_DISTANCE: [`Self::an_internal_equal_dimension`]) are scale invariant. Else a d node with no rows is scale
    /// invariant. Only the variable g node of a chain gives a d node a variable. O(n) in the g nodes: the port finds
    /// the variable g node of the d node.
    ///
    /// Measured with `gdb` in `gen_13980_30`: in the verify of the marker cn 17/18, the scalable search of
    /// `DCM2_scale_or_affine` (0x95a4d0) from the parent cn 5 (a2) walks cn 5, 3, 19, and 20. It does not count the
    /// two internal distances of an EQUAL_DISTANCE, thus it counts one d node and `progress` gives 1.
    #[must_use]
    pub fn d_scale_invariant(&self, d: Id<DNode>) -> bool {
        let kind = self.d_nodes[d].kind;
        let variable = self.dimension_has_variable(d);
        variable
            || !a_dimension(kind)
            || kind.0 == 73
            || self.d_angle(d)
            || self.an_internal_equal_dimension(d)
            || self.d_rows(d) == 0
    }

    /// The measured value v of `DCM2_d_node::measured_value(&v, null, null)` (slot 92) that the scalable search
    /// compares with L, or `None` if slot 92 gives `false`. O(1).
    ///
    /// The base class is [`Self::d_measured_value_in_present_state`] (0x409f90). A renormalised d node of the type 43
    /// has the base slot 92 ([`Self::measured_kind`] stops for its circles). Measured in `c8_polygon` (step 87): a
    /// DISTANCE between two lines with the circle root 1 gives the value 2 (the path of `DCM2_m_1d`).
    ///
    /// `DCM2_arc_length_d_node::measured_value` (type 31, 0x284ab0) is [`Self::arc_length_measured_value`], which
    /// always succeeds.
    ///
    /// # Panics
    ///
    /// For the classes with their own slot 92: `DCM2_normal_d_node::measured_value` (type 18, 0x7405a0) and
    /// `DCM2_curve_length_d_node::measured_value` (type 25, 0x2f4150). Also where [`Self::measured_kind`] and the
    /// base slot 92 panic.
    fn d_hit_measured_value(&self, d: Id<DNode>) -> Option<f64> {
        match self.d_nodes[d].kind.0 {
            18 => not_in_slice("DCM2_normal_d_node::measured_value in d_hit", 0x74_05a0, "N.3"),
            CURVE_LENGTH => not_in_slice("DCM2_curve_length_d_node::measured_value in d_hit", 0x2f_4150, "B.3"),
            31 => return Some(self.arc_length_measured_value(d)),
            _ => {}
        }
        let _ = self.measured_kind(d);
        let (measured, v) = self.d_measured_value_in_present_state(d);
        measured.then_some(v)
    }

    /// The value of a point, a line, or a circle in the present view: slot 169, for a line slot 51 and slot 52 with
    /// `(true, true)`, and for a circle slot 54 (`circle_radius(true)`). O(1).
    ///
    /// `DCM2_dm_measured_value` (0x38aaa0) reads the alias (slot 3) of each end: a circle has the alias 0 of a point.
    /// Thus it reads only slot 169 of a circle, which gives the centre in the present view. The radius of the result
    /// is for the other callers.
    ///
    /// # Panics
    ///
    /// For a geometry that is not a point, a line, or a circle (task N.3).
    pub(crate) fn view_value(&self, g: Id<GNode>) -> GeometryValue {
        self.bond_value_in_view(&self.bond_geometry(g))
    }

    /// [`Self::view_value`] with no read log: a part child with no cache records no read. The caller records the reads
    /// in the sequence of the original. O(1).
    ///
    /// # Panics
    ///
    /// As [`Self::view_value`].
    pub(crate) fn quiet_view_value(&self, g: Id<GNode>) -> GeometryValue {
        let geometry = BondGeometry {
            frustum: None,
            ..self.bond_geometry(g)
        };
        self.bond_value_in_view(&geometry)
    }

    /// The value of `geometry` in the present view, as [`Self::view_value`]. O(1).
    fn bond_value_in_view(&self, geometry: &BondGeometry<'_>) -> GeometryValue {
        let view = self.bond_globals().view;
        match geometry.kind {
            GeometryKind::POINT => GeometryValue::Point {
                position: geometry.value(&view),
            },
            GeometryKind::LINE => GeometryValue::Line {
                point: geometry.line_base_point(&view),
                direction: geometry.line_direction(&view, true, true),
            },
            GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE => GeometryValue::Circle {
                centre: geometry.value(&view),
                radius: geometry.radius(&view),
            },
            kind => not_in_slice(
                &format!(
                    "the measured value of the geometry type {} in DCM2_scalable_search::d_hit",
                    kind.0
                ),
                0x26_c070,
                "N.3",
            ),
        }
    }

    /// `DCM2_d_node::scale_blocking()` (0x408350): the virtual `angle(false)` (slot 204, `slot_204_angle`),
    /// else the types 1, 4, and 5, and the types 34 thru 81 of the bit set 0x80A204009001 (bit t − 34). O(1).
    ///
    /// The call of slot 204 is virtual (vtable +1632). Thus a star d node of a rigid star
    /// (`DCM2_rigid_star_d_node::angle`, 0x9cb970) blocks a scale when its first g node is angular and its star has
    /// only the angle component. The base function (0x3fe120) gives the types 1, 4, 5, and 63. Measured with `gdb` in
    /// the generated model `cad_2582_30`: the scalable search from a point does not go through the SYMMETRIC (40) star
    /// d node of a line, and the walk of the port read the measured distances of the far side of the star.
    #[must_use]
    pub fn scale_blocking(&self, d: Id<DNode>) -> bool {
        if self.slot_204_angle(d) {
            return true;
        }
        let kind = self.d_nodes[d].kind.0;
        matches!(kind, 1 | 4 | 5) || ((34..=81).contains(&kind) && (SCALE_BLOCKING_TYPES >> (kind - 34)) & 1 != 0)
    }
    /// `r_hit` of the two searches for the radius bond of the r node `r`: `DCM2_scalable_search::r_hit` (0x26be10),
    /// and the base `DCM2_all_connected_data::r_hit` (0x269af0) of the affine search. The result `true` lets the walk
    /// go to the variable (+128) of the r node, which a plain r node does not have. O(1).
    ///
    /// The port keeps no passive state of a radius bond (+52): a bond at a position that is not less than the
    /// active count (+16) is passive. The base function gives `true` for an active bond. The scalable search:
    ///
    /// 1. A passive bond gives `false`. A search that is not valid gives `true`.
    /// 2. An r node that is scale invariant (slot 108, [`Self::r_scale_invariant`]) gives `true`.
    /// 3. The count +116 increases by the rows of the r node (slot 64, [`Self::r_n_constraints`]). An r node with
    ///    rows becomes the last r node (+104).
    /// 4. The measured value v (slot 92, `DCM2_r_node::measured_value`). The resolution is A (manager globals +96)
    ///    for an angle (slot 105), else L (+88). A resolution more than |v| (`comisd` with `ja` at 0x26beef) makes
    ///    the search not valid, and the count stays.
    /// 5. A valid search with rows and the byte +40 adds the rows to the dword +76. The result is `true`.
    ///
    /// Measured in `c8_arc` (the drag of step 47): the scalable search from the circle 2 counts its radius 11 (2.5).
    /// The search stays valid, and the fixed centre point 1 then makes it not valid.
    ///
    /// # Panics
    ///
    /// For the byte +40 with rows (the localised modes, task K.5), and where
    /// [`Self::r_n_constraints`] and [`Self::r_hit_measured_value`] panic.
    fn search_r_hit(&self, r: Id<RNode>, passive: bool, search: &mut Search) -> bool {
        if passive {
            return false;
        }
        if search.kind == SearchKind::Affine || !search.valid || self.r_scale_invariant(r) {
            return true;
        }
        let rows = self.r_n_constraints(r);
        search.r_count += rows;
        if rows > 0 {
            search.last_r = Some(r);
        }
        if let Some(v) = self.r_hit_measured_value(r) {
            let resolutions = &self.globals.resolutions;
            let resolution = if self.r_an_angle(r) {
                resolutions.angular
            } else {
                resolutions.linear
            };
            if resolution > v.abs() {
                search.valid = false;
                return true;
            }
        }
        assert!(
            !(rows > 0 && search.valid && search.count),
            "the rows of DCM2_scalable_search::r_hit (0x26be10) in a localised mode come with task K.5"
        );
        true
    }

    /// The measured value v of `DCM2_r_node::measured_value(&v, null, null)` (slot 92, 0x93e1f0) that
    /// `DCM2_scalable_search::r_hit` compares with its resolution. O(1).
    ///
    /// The type 27 (PATTERN_VALUE) gives `pattern_sense · pattern_value(true)` of the pattern node (slot 135 of the g
    /// node of the r node, which is the node itself): slot 96 (the integer +424 of a circular pattern, 1 for a linear
    /// pattern) as a double, times slot 86. The type 61 gives 1.0. Each other type goes to
    /// [`Self::removed_measured_value`], which measures the radius of a circle.
    ///
    /// A CURVE_LENGTH r node (the type 25) is a named stop. The original does not write its value (refer to
    /// [`Self::curve_length_r_measure`]), and the port measures the length of the curve, which fails the compare for
    /// each curve longer than the resolution. But the sessions that go on from this point differ from the original for
    /// other causes (task C.1ph, measured with `gdb` in profile matrix; the original with a defined value written into
    /// the local gives its own trace again):
    ///
    /// - Seed 4144: in the first decomposition, `resolve_level` gives the code 23 (a local subdiagram) for two points.
    ///   The original gives it for one point, and makes three local subdiagrams where the port makes six.
    /// - Seed 887: the second Newton step of the first numeric subdiagram differs, and `check_step` of the original
    ///   reads no minimum of the circle radius.
    /// - Seed 4497: the jiggle of `unfix_and_resolve` starts with another subdiagram (the circle 3 against 21).
    ///
    /// # Panics
    ///
    /// For a CURVE_LENGTH r node (refer above), and where [`Self::removed_measured_value`] panics: the types other
    /// than 3, 27, and 61.
    fn r_hit_measured_value(&self, r: Id<RNode>) -> Option<f64> {
        let node = &self.r_nodes[r];
        assert!(
            node.kind.0 != 25,
            "DCM2_scalable_search::r_hit (0x26be10) of a CURVE_LENGTH r node: the decompositions after it differ \
             (task C.1ph)"
        );
        match node.kind.0 {
            27 => {
                let g = self.radius_bond_owner(r);
                let sense = if self.geometry(g).kind == GeometryKind::CIRCULAR_PATTERN {
                    self.circular_sense(g)
                } else {
                    1
                };
                Some(f64::from(sense) * self.pattern_value(g, true))
            }
            61 => Some(1.0),
            _ => self.removed_measured_value(VNode::R(r)),
        }
    }

    /// `DCM2_r_node::an_angle()` (slot 105, 0x93e9f0): the types 34 and 73, and the type 27 on a geometry of the type
    /// 17. Refer to [`r_node_an_angle`]. O(1).
    #[must_use]
    pub fn r_an_angle(&self, r: Id<RNode>) -> bool {
        let node = &self.r_nodes[r];
        r_node_an_angle(node.kind, self.geometry(node.g_node).kind.0 == 17)
    }

    /// `DCM2_r_node::scale_invariant()` (slot 108, 0x93f610): an r node with a variable (+128) or an angle (slot 105,
    /// [`Self::r_an_angle`]). O(1).
    #[must_use]
    pub fn r_scale_invariant(&self, r: Id<RNode>) -> bool {
        self.r_nodes[r].variable.is_some() || self.r_an_angle(r)
    }

    /// The rows of an r node: `DCM2_r_node::n_constraints()` (slot 64, 0x93dd30) gives 1. A renormalise r node has its
    /// own slot 64 ([`Self::renormalise_n_constraints`]). O(r).
    ///
    /// A lock r node has its own slot 64 (`DCM2_lock_r_node::n_constraints`, 0x93eb00): 2 for `DCM_LOCK_CENTRE`, 1
    /// for `DCM_LOCK_DIRECTION`, and the freedoms (+136) of the geometry of the radius bond for `DCM_LOCK_WHOLE`.
    #[must_use]
    pub fn r_n_constraints(&self, r: Id<RNode>) -> i32 {
        if let Some(rows) = self.renormalise_n_constraints(r) {
            return rows;
        }
        let node = &self.r_nodes[r];
        if node.lock.is_some() {
            return match node.kind {
                ConstraintKind::LOCK_CENTRE => 2,
                ConstraintKind::LOCK_DIRECTION => 1,
                ConstraintKind::LOCK_WHOLE => {
                    let g = self.radius_bonds[node.bond].g_node;
                    i32::try_from(self.g_nodes[g].freedoms).unwrap_or(i32::MAX)
                }
                _ => 0,
            };
        }
        1
    }

    /// `DCM2_split_reducible(D, R, unresolved, unknown, resolved, unresolvable, a1, globals)` (0x9c2ea0, notes section
    /// 36.2). The result is `true` if the split changes the plan. O(n) for the entry test, and O(n·(n + e)) for the
    /// split.
    ///
    /// The entry test (decompiled lines 387 to 420): the split starts at the first node of `unresolved_list` with no
    /// type bit of 0xA703800 that is movable (+140 is not 1 and slot 94 gives `false`), or that has the type 27, or
    /// the type 13 with slot 335 at 2 or 3. With no such node, the result is `false`. Else the result is the result
    /// of [`Self::split_reducible_run`].
    ///
    /// # Panics
    ///
    /// For a node of the type 13 (task B.4), and where [`Self::split_reducible_run`] panics.
    pub fn split_reducible(&mut self, p: Id<Partition>, _a1: bool) -> bool {
        let unresolved = self.partitions[p].unresolved;
        for g in nodes_of(&self.g_nodes, &self.g_lists, unresolved) {
            if self.geometry(g).type_bit & SPLIT_SKIP_BITS != 0 {
                continue;
            }
            let start = (self.g_nodes[g].fixed != FixedState::FROZEN && !self.unmovable(g))
                || match self.geometry(g).kind.0 {
                    13 => not_in_slice("slot 335 of the type 13 in DCM2_split_reducible", 0x9c_2ea0, "B.4"),
                    27 => true,
                    _ => false,
                };
            if start {
                return self.split_reducible_run(p);
            }
        }
        false
    }
}

#[cfg(test)]
mod tests {
    use super::{DepthManager, Search, SearchKind, WalkFlags};
    use crate::model::arena::Id;
    use crate::model::geometry::GeometryValue;
    use crate::model::list::{move_to_list, nodes_of};
    use crate::system::System;
    use crate::system::nodes::{DNode, GNode, RNode};
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    /// The model of `o4_angle_lines` after the preparation of `evaluate`: the lines 1 and 2, and the points 3 and 4.
    /// The line 1 and the point 4 are fixed. `unresolved_list` gets `nodes` in this order.
    fn angle_lines(nodes: &[usize]) -> (System<TestApp>, [Id<GNode>; 4]) {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Line([0.0, 0.0], [1.0, 0.0])),
            (2, Shape::Line([1.0, 1.0], [0.8, 0.6])),
            (3, Shape::Point([1.0, 1.0])),
            (4, Shape::Point([0.0, 0.0])),
        ]);
        let dims = [
            (10, DType::Angle, 0.5, 1, 2),
            (11, DType::Coincident, 0.0, 3, 2),
            (12, DType::Distance, 2.0, 3, 1),
            (14, DType::Distance, 3.0, 4, 3),
        ];
        app.dimensions.extend(dims.iter().map(|&(a, t, v, _, _)| (a, (t, v))));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<Id<GNode>> = (1..=4)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        for &(a, _, _, g1, g2) in &dims {
            s.add_d(AppPtr::from_addr(a), g[g1 - 1], g[g2 - 1])
                .expect("a dimension");
        }
        s.fix(g[0]);
        s.fix(g[3]);
        let main = s.main;
        assert!(s.evaluate_prepare(main, 1, &[]));
        let unresolved = s.partitions[main].unresolved;
        for &i in nodes.iter().rev() {
            move_to_list(&mut s.g_nodes, &mut s.g_lists, g[i - 1], Some(unresolved), None);
        }
        (s, [g[0], g[1], g[2], g[3]])
    }

    #[test]
    fn the_reset_of_the_depth_manager_keeps_the_byte_25() {
        let mut depths = DepthManager {
            depths: vec![1, 2],
            count: 2,
            byte_24: true,
            byte_25: true,
        };
        depths.reset();
        assert_eq!(
            depths,
            DepthManager {
                byte_25: true,
                ..DepthManager::default()
            }
        );
    }

    #[test]
    fn a_search_that_is_not_valid_gives_no_progress_and_no_affine_candidate() {
        let (s, _) = angle_lines(&[2, 1, 3, 4]);
        let mut search = Search::new(SearchKind::Scalable, false);
        assert!(!s.search_progress(&search));
        search.valid = false;
        search.d_count = 1;
        assert!(!s.search_progress(&search));
        let mut affine = Search::new(SearchKind::Affine, false);
        assert!(!affine.affine_candidate());
        affine.affine_counts = [2, 0, 0];
        assert!(affine.affine_candidate());
        affine.valid = false;
        assert!(!affine.affine_candidate());
    }

    #[test]
    fn the_distances_measure_with_dm_m_1d_in_the_search() {
        let (s, _) = angle_lines(&[2, 1, 3, 4]);
        let ids = d_ids(&s, &[12, 14]);
        // The DISTANCE 12 of the point (1, 1) and the line 1 on the x axis, and the DISTANCE 14 of two points.
        let values: Vec<Option<f64>> = ids.iter().map(|&d| s.d_hit_measured_value(d)).collect();
        assert_eq!(values[0].map(f64::abs), Some(1.0));
        assert_eq!(values[1], Some(d3u::geom::Vec2::new(1.0, 1.0).length()));
    }

    #[test]
    fn one_counted_d_node_of_the_type_43_gives_no_progress() {
        let (mut s, _) = angle_lines(&[2, 1, 3, 4]);
        let distance = d_ids(&s, &[12])[0];
        let mut search = Search::new(SearchKind::Scalable, false);
        (search.d_count, search.last_d) = (1, Some(distance));
        // The two ends of the DISTANCE have no identity class, thus the d node is scalable, and no other d node of
        // an end conflicts with it.
        assert!(s.search_progress(&search));
        let mut affine = Search::new(SearchKind::Affine, false);
        (affine.affine_counts, affine.affine_records) = ([2, 1, 0], [Some(distance), Some(distance), None]);
        assert!(affine.affine_candidate());
        // The first angle record is null, thus the key is 1 + 4·1 = 5 (two records of a point and a line). The line
        // 1 of the two records has no parallel class: `possible` gives the key.
        assert!(s.affine_possible(&affine));
        // The type 43 is not scalable: the progress is false, and `possible` gives -1.
        s.d_nodes[distance].kind.0 = super::TYPE_43;
        assert!(!s.search_progress(&search));
        assert!(!s.affine_possible(&affine));
    }

    #[test]
    fn the_searches_stop_at_a_fixed_head_and_scalable_gives_false() {
        let (mut s, _) = angle_lines(&[1, 2, 3, 4]);
        let main = s.main;
        assert!(!s.scalable(main));
        // A free head keeps the two searches valid until the first fixed node.
        let (mut s, _) = angle_lines(&[2, 1, 3, 4]);
        assert!(!s.scalable(main));
    }

    /// The ids of the d nodes of `angle_lines` with the application pointers `addresses`.
    fn d_ids(s: &System<TestApp>, addresses: &[usize]) -> Vec<Id<DNode>> {
        addresses
            .iter()
            .map(|&a| {
                s.d_nodes
                    .iter()
                    .find(|(_, n)| n.app == AppPtr::from_addr(a))
                    .map(|(d, _)| d)
                    .expect("a d node of the model")
            })
            .collect()
    }

    #[test]
    fn the_walks_from_a_free_line_count_and_record_the_distances() {
        let (s, [_, l2, _, _]) = angle_lines(&[2, 1, 3, 4]);
        let ids = d_ids(&s, &[10, 12, 14]);
        let (angle, distance_3_1, distance_4_3) = (ids[0], ids[1], ids[2]);
        // The scalable search: the ANGLE blocks a scale, the COINCIDENT is scale invariant, and point 3 counts the two
        // DISTANCEs. The fixed point 4 makes the search not valid.
        let mut search = Search::new(SearchKind::Scalable, false);
        s.search_walk(l2, &mut search, &mut WalkFlags::default());
        assert_eq!(
            (search.valid, search.d_count, search.last_d),
            (false, 2, Some(distance_3_1))
        );
        // The affine search from line 2 records the ANGLE, and then goes to the fixed line 1 first.
        let mut search = Search::new(SearchKind::Affine, false);
        s.search_walk(l2, &mut search, &mut WalkFlags::default());
        assert!(!search.valid);
        assert_eq!(search.affine_counts, [0, 1, 0]);
        assert_eq!(search.affine_angles, [Some(angle), None]);
        // From point 3, the affine search records the two DISTANCEs in the order of the bonds of point 3.
        let p3 = s.bonds[s.d_nodes[distance_3_1].bonds[0]].g_node;
        let distances: Vec<Option<Id<DNode>>> = nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[p3].bonds)
            .into_iter()
            .map(|h| s.bonds[h].d_node)
            .filter(|&d| d == distance_3_1 || d == distance_4_3)
            .map(Some)
            .collect();
        let mut search = Search::new(SearchKind::Affine, false);
        s.search_walk(p3, &mut search, &mut WalkFlags::default());
        assert!(!search.valid);
        assert_eq!(search.affine_counts, [2, 0, 0]);
        assert_eq!(search.affine_records[..2], distances[..]);
    }

    #[test]
    fn two_perpendiculars_with_one_parallel_class_write_the_class() {
        use crate::model::kinds::ConstraintKind;
        let (mut s, [l1, _, p3, _]) = angle_lines(&[]);
        let ids = d_ids(&s, &[10, 12, 14]);
        for &d in &ids {
            s.d_nodes[d].kind = ConstraintKind::PERPENDICULAR;
        }
        // The first ends: line 1 for 10, point 3 for 12, and point 4 for 14.
        s.g_nodes[l1].classes[0] = 7;
        s.g_nodes[p3].classes[0] = -7;
        let mut search = Search::new(SearchKind::Affine, false);
        s.affine_d_hit(ids[0], &mut search);
        assert_eq!(
            (search.affine_counts, search.affine_angles),
            ([0, 1, 0], [Some(ids[0]), None])
        );
        s.affine_d_hit(ids[1], &mut search);
        assert_eq!(search.affine_counts, [0, 1, 7]);
        assert!(search.valid);
        // A PERPENDICULAR with a different class goes into the second record. A third angle then stops the search.
        s.affine_d_hit(ids[2], &mut search);
        assert_eq!(search.affine_angles, [Some(ids[0]), Some(ids[2])]);
        s.d_nodes[ids[1]].kind = ConstraintKind::PARALLEL;
        s.affine_d_hit(ids[1], &mut search);
        assert!(!search.valid);
    }

    #[test]
    fn a_distance_near_zero_makes_the_scalable_search_not_valid() {
        let (mut s, [_, l2, p3, _]) = angle_lines(&[2, 1, 3, 4]);
        let ids = d_ids(&s, &[12]);
        // Point 3 on line 1 (y = 0): the measured value of the DISTANCE 12 is 0.
        s.geometry_mut(p3).cached = Some(GeometryValue::Point {
            position: d3u::geom::Vec2::new(1.0, 0.0),
        });
        assert!(!s.d_scale_invariant(ids[0]) && !s.affine_invariant(ids[0]));
        let mut search = Search::new(SearchKind::Scalable, false);
        s.search_walk(l2, &mut search, &mut WalkFlags::default());
        assert!(!search.valid);
        assert_eq!(search.d_count, 2);
    }

    /// The model of `c8_arc` after the preparation of `evaluate`: the fixed centre point 1, the circle 2 concentric to
    /// it with the radius 11 (2.5), and the points 3 and 4 on the circle with the distance 14. The result has the
    /// system, the centre, the circle, and the radius.
    fn arc() -> (System<TestApp>, Id<GNode>, Id<GNode>, Id<RNode>) {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Point([0.0, 0.0])),
            (2, Shape::Circle([0.0, 0.0], 2.5)),
            (3, Shape::Point([2.5, 0.0])),
            (4, Shape::Point([0.0, 2.5])),
        ]);
        let dims = [
            (10, DType::Concentric, 0.0, 1, 2),
            (12, DType::Coincident, 0.0, 3, 2),
            (13, DType::Coincident, 0.0, 4, 2),
            (14, DType::Distance, 3.0, 3, 4),
        ];
        app.dimensions.extend(dims.iter().map(|&(a, t, v, _, _)| (a, (t, v))));
        app.dimensions.insert(11, (DType::Radius, 2.5));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<Id<GNode>> = (1..=4)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        for &(a, _, _, g1, g2) in &dims {
            s.add_d(AppPtr::from_addr(a), g[g1 - 1], g[g2 - 1])
                .expect("a dimension");
        }
        let r = s.add_r(AppPtr::from_addr(11), g[1]).expect("a radius");
        s.fix(g[0]);
        let main = s.main;
        assert!(s.evaluate_prepare(main, 1, &[]));
        (s, g[0], g[1], r)
    }

    #[test]
    fn the_scalable_search_counts_an_active_radius_and_records_it() {
        let (mut s, _, circle, r) = arc();
        assert!(!s.r_scale_invariant(r));
        assert_eq!(s.r_n_constraints(r), 1);
        let mut search = Search::new(SearchKind::Scalable, false);
        assert!(s.search_r_hit(r, false, &mut search));
        assert_eq!((search.valid, search.r_count, search.last_r), (true, 1, Some(r)));
        // A passive radius bond gives false and changes nothing.
        let mut search = Search::new(SearchKind::Scalable, false);
        assert!(!s.search_r_hit(r, true, &mut search));
        assert_eq!((search.valid, search.r_count, search.last_r), (true, 0, None));
        // A search that is not valid and the affine search do not change.
        search.valid = false;
        assert!(s.search_r_hit(r, false, &mut search));
        assert_eq!((search.r_count, search.last_r), (0, None));
        let mut affine = Search::new(SearchKind::Affine, false);
        assert!(s.search_r_hit(r, false, &mut affine));
        assert_eq!((affine.valid, affine.r_count, affine.last_r), (true, 0, None));
        // A radius less than L makes the search not valid, and the count stays.
        s.geometry_mut(circle).cached = Some(GeometryValue::Circle {
            centre: d3u::geom::Vec2::new(0.0, 0.0),
            radius: 1.0e-9,
        });
        let mut search = Search::new(SearchKind::Scalable, false);
        assert!(s.search_r_hit(r, false, &mut search));
        assert_eq!((search.valid, search.r_count, search.last_r), (false, 1, Some(r)));
    }

    #[test]
    fn the_walk_from_the_circle_counts_the_radius_and_stops_at_the_fixed_centre() {
        let (s, centre, circle, r) = arc();
        let mut search = Search::new(SearchKind::Scalable, false);
        let mut flags = WalkFlags::default();
        s.search_walk(circle, &mut search, &mut flags);
        // The measured search of `c8_arc`: the radius 11 counts, and the fixed centre 1 makes the search not valid.
        assert_eq!((search.valid, search.r_count, search.last_r), (false, 1, Some(r)));
        assert!(flags.g.contains(&centre));
        assert!(!s.search_progress(&search));
        // A valid search with the one radius: the radius of the free circle is not rigid, thus it is scalable.
        search.valid = true;
        assert!(!s.r_nodes[r].rigid);
        assert!(s.search_progress(&search));
    }

    /// The free points 1 and 2 with the DISTANCE 3 (5.0), the variable 4 of the distance, and the equation 5 with the
    /// variable as its term. The result has the system, the first point, the variable, and the e node.
    fn distance_equation() -> (System<TestApp>, Id<GNode>, Id<GNode>, Id<crate::system::e_node::ENode>) {
        let mut app = TestApp::default();
        app.shapes
            .extend([(1, Shape::Point([0.0, 0.0])), (2, Shape::Point([3.0, 4.0]))]);
        app.dimensions.insert(3, (DType::Distance, 5.0));
        app.equations.insert(5, (0, 1.0));
        app.coefficients.insert(6, 1.0);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let d = s.add_d(AppPtr::from_addr(3), g1, g2).expect("a distance");
        let v = s.add_vd(AppPtr::from_addr(4), d);
        let e = s.add_e(AppPtr::from_addr(5)).expect("an equation");
        s.add_v_to_e(AppPtr::from_addr(6), e, v);
        (s, g1, v, e)
    }

    #[test]
    fn the_walk_goes_through_the_variable_to_the_e_node_and_e_hit_decides() {
        let (mut s, g1, v, e) = distance_equation();
        // The constant of the equation comes from the callback: the e node is not scale invariant.
        assert!(!s.e_scale_invariant(e));
        let mut search = Search::new(SearchKind::Scalable, false);
        let mut flags = WalkFlags::default();
        s.search_walk(g1, &mut search, &mut flags);
        assert!(flags.g.contains(&v) && flags.visits[0].contains(&v));
        assert_eq!(flags.visits[0].len(), 3);
        assert!(!search.valid);
        // A fixed constant of 0 is scale invariant, and the d node with the variable counts nothing.
        s.e_nodes[e].equation.flags |= 1;
        s.e_nodes[e].equation.constant = 0.0;
        assert!(s.e_scale_invariant(e));
        let mut search = Search::new(SearchKind::Scalable, false);
        s.search_walk(g1, &mut search, &mut WalkFlags::default());
        assert!(search.valid && search.d_count == 0);
        // The affine search becomes not valid at each e node.
        let mut affine = Search::new(SearchKind::Affine, false);
        s.search_walk(g1, &mut affine, &mut WalkFlags::default());
        assert!(!affine.valid);
        // An abort search that is not valid flags no g node.
        let mut search = Search::new(SearchKind::Scalable, false);
        (search.abort, search.valid) = (true, false);
        let mut flags = WalkFlags::default();
        s.search_walk(g1, &mut search, &mut flags);
        assert!(flags.g.is_empty() && flags.visits[0] == [g1]);
    }

    #[test]
    fn a_scale_invariant_radius_counts_nothing() {
        let (mut s, _, _, r) = arc();
        s.r_nodes[r].kind = crate::model::kinds::ConstraintKind(73);
        assert!(s.r_an_angle(r) && s.r_scale_invariant(r));
        let mut search = Search::new(SearchKind::Scalable, false);
        assert!(s.search_r_hit(r, false, &mut search));
        assert_eq!((search.valid, search.r_count, search.last_r), (true, 0, None));
    }

    /// The fixed line 1, the points 2 and 3, a linear pattern of the line, and a PATTERNED d node of the two points
    /// and the pattern, after `prepare_for_resolve`: the three star d nodes of the type 42 and the pattern node.
    fn pattern_star_d_nodes() -> (System<TestApp>, Vec<Id<DNode>>, Id<GNode>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        s.app.shapes.insert(2, Shape::Point([0.0, 0.0]));
        s.app.shapes.insert(3, Shape::Point([3.25, 0.5]));
        s.app.dimensions.insert(20, (DType::Patterned, 0.0));
        s.app.multipliers.insert(20, 2);
        let g: Vec<_> = (1..=3)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        let pattern = s.add_pattern(AppPtr::from_addr(10), g[0]).expect("a linear pattern");
        let d = s
            .add_d3(AppPtr::from_addr(20), g[1], g[2], pattern)
            .expect("a patterned dimension");
        s.prepare_patterned_for_resolve(d, true);
        let star = s.d_nodes[d].star.expect("the PATTERNED d node has its star");
        let ds = s.star_d_nodes(star).to_vec();
        (s, ds, pattern)
    }

    #[test]
    fn a_pattern_star_d_node_is_scale_invariant_and_keeps_the_search_valid() {
        let (s, ds, _) = pattern_star_d_nodes();
        for &d in &ds {
            assert_eq!(s.d_nodes[d].kind.0, super::PATTERN);
            s.scalable_pattern_hit(d);
            assert!(s.d_scale_invariant(d) && !s.scale_blocking(d));
            let mut search = Search::new(SearchKind::Scalable, false);
            s.scalable_d_hit(d, &mut search);
            assert_eq!((search.valid, search.d_count), (true, 0));
        }
    }

    #[test]
    fn the_pattern_value_of_a_linear_pattern_is_its_value_with_the_sense_1() {
        let (mut s, _, pattern) = pattern_star_d_nodes();
        s.app.dimensions.insert(30, (DType::PatternValue, 2.5));
        let r = s.add_r(AppPtr::from_addr(30), pattern).expect("a pattern value");
        s.geometry_mut(pattern)
            .pattern
            .as_mut()
            .expect("a pattern geometry")
            .value = 2.5;
        assert!(!s.r_scale_invariant(r));
        assert_eq!(s.r_hit_measured_value(r), Some(2.5));
    }

    #[test]
    #[should_panic(expected = "the 2D pattern node (+544) of a linear pattern node in DCM2_scalable_search::d_hit")]
    fn a_linear_pattern_with_a_2d_pattern_node_stops() {
        let (mut s, ds, pattern) = pattern_star_d_nodes();
        s.g_nodes[pattern].pattern.as_mut().expect("a pattern node").word_544 = 1;
        s.scalable_pattern_hit(ds[0]);
    }

    #[test]
    fn the_rows_of_a_lock_r_node_depend_on_its_type() {
        let (mut s, _, _, r) = arc();
        let g = s.radius_bonds[s.r_nodes[r].bond].g_node;
        let freedoms = i32::try_from(s.g_nodes[g].freedoms).expect("a small count");
        s.r_nodes[r].lock = Some(crate::system::nodes::LockData::default());
        let rows = |s: &mut System<TestApp>, kind| {
            s.r_nodes[r].kind = kind;
            s.r_n_constraints(r)
        };
        use crate::model::kinds::ConstraintKind as K;
        assert_eq!(rows(&mut s, K::LOCK_WHOLE), freedoms);
        assert_eq!(rows(&mut s, K::LOCK_CENTRE), 2);
        assert_eq!(rows(&mut s, K::LOCK_DIRECTION), 1);
    }

    #[test]
    #[should_panic(expected = "DCM2_scalable_search::r_hit (0x26be10) in a localised mode come with task K.5")]
    fn the_rows_of_a_radius_in_a_localised_mode_stop() {
        let (s, _, _, r) = arc();
        let mut search = Search::new(SearchKind::Scalable, true);
        s.search_r_hit(r, false, &mut search);
    }

    #[test]
    fn an_angle_blocks_a_scale_and_a_distance_does_not() {
        let (s, _) = angle_lines(&[]);
        let kinds: Vec<(i32, bool)> = s
            .d_nodes
            .iter()
            .map(|(d, node)| (node.kind.0, s.scale_blocking(d)))
            .collect();
        // The angle 10 (type 1) blocks a scale. The coincident 11 and the distances 12 and 14 do not.
        assert!(kinds.contains(&(1, true)), "{kinds:?}");
        assert!(
            kinds.iter().filter(|&&(kind, _)| kind != 1).all(|&(_, blocks)| !blocks),
            "{kinds:?}"
        );
    }

    #[test]
    fn the_split_starts_only_at_a_movable_node() {
        let (mut s, _) = angle_lines(&[1, 4]);
        let main = s.main;
        assert!(!s.split_reducible(main, true));
        // The movable point 3 starts the split. The pair of the angle lines has a bond component (the split-off type
        // 0), thus `direct_type` of `virtual_bond_type` gives the type of the renormalised bonds. The test moves the
        // nodes into the unresolved list by hand, thus the original cannot play this model: the result and the three
        // markers that stay are the results of the port.
        let (mut s, _) = angle_lines(&[1, 3, 4]);
        assert!(s.split_reducible(main, true));
        assert_eq!(s.split_nodes.markers.len(), 3);
    }

    #[test]
    fn the_decomposition_of_fixed_nodes_gives_false_and_keeps_the_order() {
        let (mut s, [l1, _, _, p4]) = angle_lines(&[1, 4]);
        let main = s.main;
        assert_eq!(s.subdiagram_decomposition(main, true), (false, false));
        assert_eq!(s.split_reducible_calls, 1);
        assert!(s.partitions[main].plan.depth_manager.byte_25);
        let unresolved = s.partitions[main].unresolved;
        assert_eq!(nodes_of(&s.g_nodes, &s.g_lists, unresolved), [l1, p4]);
        assert_eq!(s.subdiagram_decomposition(main, false), (false, false));
        assert_eq!(s.split_reducible_calls, 2);
        assert_eq!(nodes_of(&s.g_nodes, &s.g_lists, unresolved), [l1, p4]);
    }

    #[test]
    fn an_empty_list_gives_false_with_no_split() {
        let (mut s, _) = angle_lines(&[]);
        let main = s.main;
        assert_eq!(s.subdiagram_decomposition(main, true), (false, false));
        assert_eq!(s.split_reducible_calls, 0);
        assert!(!s.partitions[main].plan.depth_manager.byte_25);
    }
}
