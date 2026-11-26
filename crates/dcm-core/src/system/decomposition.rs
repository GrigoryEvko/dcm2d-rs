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
//!    fixed node. Thus the two searches become not valid at their first g node, and the port does them. In the second
//!    call of each drag ([2, partner, 1]), the head is the free dragged line. Thus the scalable search stays valid
//!    at its first bond, and `d_hit` (0x26c070) stops the port (`scale_invariant` and `measured_value`).
//! 2. No set node: the slots 257 and 258 do not run.
//! 3. `DCM2_split_reducible` (0x9c2ea0). In the first call of each drag, `unresolved_list` has only fixed nodes, and
//!    the entry test gives `false`. In `o4_tangent_circles` and in the second call of each drag, the free node starts
//!    the split with three `DCM2_split` objects (`create_tree`, `order_adjacency_vectors`, and `split_the_tree`), and
//!    the result is `false`. `system/split.rs` ports these objects.
//! 4. The numeric step: `seek_numerical` of the single subdiagram, then the global subdiagram. In `o4_tangent_circles`
//!    the path goes through `seek_numerical(…, a4, a5)` with `a5` set, and each `resolvable` gives 0. In the first call
//!    of each drag, `seek_numerical` gives each seed back.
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
//! `exit_function` changes nothing. The flag of `resolve_more` marks a node only with the manager globals byte +251
//! (`resolve_level`, 0x637bb0), which is 0. Thus the flag test of `g_hit` does not change the search.

use std::collections::BTreeSet;

use dcm_frustum::app::Application;

use super::nodes::{DNode, FixedState, GNode};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::nodes_of;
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
/// The constraint type 43: an unresolved system dimension of this type stops `DCM2_split_reducible`.
const TYPE_43: i32 = 43;
/// The key of option 1000510 (`FNUMERICAL_RESOLVE_METHOD`). The default is 2.
const NUMERICAL_RESOLVE_METHOD: i32 = 1_000_510;
/// The key of option 1038100 (`FX2D_BEHAVIOUR`).
const X2D_BEHAVIOUR: i32 = 1_038_100;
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
        }
    }

    /// `DCM2_scalable_search::progress()` (0x9594c0). O(1).
    ///
    /// # Panics
    ///
    /// For a valid search with one d node or one r node: `DCM2_d_node::scalable` and `is_r_node_scalable` (0x959030)
    /// come with task N.3.
    fn progress(&self) -> bool {
        if !self.valid {
            return false;
        }
        if self.d_count + self.r_count != 1 {
            return false;
        }
        assert!(
            !self.count,
            "the freedom count of DCM2_scalable_search::progress (0x9594c0) comes with task K.5"
        );
        not_in_slice(
            "DCM2_scalable_search::progress with one scalable d node or r node",
            0x95_94c0,
            "N.3",
        )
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
    /// 1. `DCM2_heap::kill_remains` on the level-1 heap (+224) and its hash table (+2832). The port has no undesirable
    ///    heap (+232): `add_to_level_undesirable` stops the port (task K.5).
    /// 2. The result is `false` if `unresolved_list` is empty or holds a node of the geometry type 22.
    /// 3. In the mode 2, or with the manager globals byte +239 clear: slot 257 on each set node, then the numeric step.
    /// 4. Else, in a mode that is not 0, 4, or 5: [`Self::scalable`]. Then slot 257 and slot 258 (`split_out_fixed`)
    ///    on each set node. Then, if no system dimension of the type 43 is unresolved, [`Self::split_reducible`].
    /// 5. In the modes 0, 4, and 5: `DCM2_scalable` after the split. Then the numeric step
    ///    ([`Self::decomposition_numeric_step`]).
    ///
    /// # Panics
    ///
    /// For a set node (task B.5), for the modes 0, 4, and 5 (task K.5), and where [`Self::scalable`] and
    /// [`Self::split_reducible`] panic.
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
        assert!(
            !matches!(mode, 0 | 4 | 5),
            "subdiagram_decomposition (0x649990) in the modes 0, 4, and 5 comes with task K.5"
        );
        if self.scalable(p) {
            not_in_slice(
                "remove_depth after DCM2_scalable in subdiagram_decomposition",
                0x64_9f53,
                "N.3",
            );
        }
        self.prepare_set_nodes(p);
        self.split_out_fixed(p);
        let dimensions = nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].system_dimensions);
        let type_43 = dimensions
            .iter()
            .any(|&d| !(6..=15).contains(&self.d_status(d)) && self.d_nodes[d].kind.0 == TYPE_43);
        if !type_43 {
            self.split_reducible_calls += 1;
            if self.split_reducible(p, a1) {
                not_in_slice(
                    "the success path of DCM2_split_reducible in subdiagram_decomposition",
                    0x64_9bb3,
                    "N.3",
                );
            }
        }
        self.decomposition_numeric_step(p, a1)
    }

    /// Slot 257 of each node of `unresolved_list` with a set type bit (0x4000380), from the head. O(n).
    ///
    /// # Panics
    ///
    /// For a set node (task B.5).
    fn prepare_set_nodes(&self, p: Id<Partition>) {
        self.assert_no_set_node(p, "slot 257 of a set node in subdiagram_decomposition (0x649990)");
    }

    /// Slot 258 (`split_out_fixed`, 0x95e7b0 for a set) of each set node of `unresolved_list`. A success gives the
    /// result `true` to `subdiagram_decomposition`. O(n).
    ///
    /// # Panics
    ///
    /// For a set node (task B.5).
    fn split_out_fixed(&self, p: Id<Partition>) {
        self.assert_no_set_node(p, "DCM2_set_g_node::split_out_fixed (0x95e7b0)");
    }

    /// Panic with `what` if `unresolved_list` has a node with a set type bit. O(n).
    fn assert_no_set_node(&self, p: Id<Partition>, what: &str) {
        let unresolved = self.partitions[p].unresolved;
        let set = nodes_of(&self.g_nodes, &self.g_lists, unresolved)
            .into_iter()
            .any(|g| self.geometry(g).type_bit & SET_TYPE_BITS != 0);
        assert!(!set, "{what} comes with task B.5");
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

    /// `DCM2_scalable(system, flag)` (0x95b740). The result is `true` if a search changes the plan. O(n²) in the
    /// nodes and the bonds.
    ///
    /// 1. For each node of `unresolved_list` from the head, with no flag of the searches and no type bit of
    ///    0xE703B80: a scalable search walks from the node. If `progress` gives `true`, `perform` runs.
    /// 2. The flags go. In a mode that is not localised, the same loop with an affine search. Its test of the counts
    ///    gives `possible` and `perform`.
    ///
    /// # Panics
    ///
    /// In the localised modes 4 and 5 (task K.5), for `perform` and `possible` (task N.3), and where the hits panic.
    pub fn scalable(&mut self, p: Id<Partition>) -> bool {
        let unresolved = self.partitions[p].unresolved;
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, unresolved);
        if nodes.is_empty() {
            return false;
        }
        // `a_localised_solving_mode`, and option 1038300 in the localised modes.
        assert!(
            !matches!(self.partitions[p].mode, 4 | 5),
            "DCM2_scalable (0x95b740) in a localised mode comes with task K.5"
        );
        for kind in [SearchKind::Scalable, SearchKind::Affine] {
            let mut marked = BTreeSet::new();
            for &g in &nodes {
                if marked.contains(&g) || self.geometry(g).type_bit & SEARCH_SKIP_BITS != 0 {
                    continue;
                }
                let mut search = Search::new(kind, false);
                self.search_walk(g, &mut search, &mut marked);
                let perform = match kind {
                    SearchKind::Scalable => search.progress(),
                    SearchKind::Affine => search.affine_candidate(),
                };
                if perform {
                    not_in_slice(
                        "possible and perform of the searches of DCM2_scalable",
                        0x95_b740,
                        "N.3",
                    );
                }
            }
        }
        false
    }

    /// The walk of `large_all_connected(start, search, stack, false, null)` (0x60cde0) with a search of
    /// `DCM2_scalable`. The g nodes of the walk go into `marked`. O((n + b) log n) in the nodes and the bonds.
    ///
    /// A node with the flag gives nothing. A node with no flag gets the flag and `g_hit`, which always gives `true`.
    /// Then each bond of the node other than the caller bond gets `d_hit`, and a hit puts the partner on the stack
    /// with the other bond as its caller bond. Then each radius bond of the node gets `r_hit`. The partners go on the
    /// stack in the opposite sequence, thus the walk takes the first partner first.
    ///
    /// # Panics
    ///
    /// For a node that is not a geometry or a set (task B.5), and for a curve length d node with its two ends on one
    /// node (task B.3). An other d node with its two ends on one node gives no next node.
    fn search_walk(&self, start: Id<GNode>, search: &mut Search, marked: &mut BTreeSet<Id<GNode>>) {
        let mut stack = vec![(start, None)];
        while let Some((g, caller)) = stack.pop() {
            if !marked.insert(g) {
                continue;
            }
            assert!(
                self.geometry(g).type_bit & (NOT_GEOMETRY_BITS | SET_TYPE_BITS) == 0,
                "DCM2_g_node_data::all_connected (0x5df9b0) of a set or a node that is not a geometry comes with task \
                 B.5"
            );
            self.search_g_hit(g, search);
            let mut next = Vec::new();
            for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
                if Some(h) == caller || !self.search_d_hit(h, search) {
                    continue;
                }
                let pair = self.bonds[h]
                    .pair
                    .expect("a bond of a d node has the other bond of the d node (+64)");
                let partner = self.bonds[pair].g_node;
                if partner != g {
                    next.push((partner, Some(pair)));
                } else {
                    assert!(
                        self.d_nodes[self.bonds[h].d_node].kind.0 != CURVE_LENGTH,
                        "DCM2_g_node_data::all_con_hn (0x5df770) of a curve length on one node comes with task B.3"
                    );
                }
            }
            if let Some(list) = self.g_nodes[g].radius_bonds {
                let active = usize::try_from(self.g_nodes[g].radius_bond_counts.0[0]).unwrap_or(0);
                for (i, _) in nodes_of(&self.radius_bonds, &self.radius_bond_lists, list)
                    .into_iter()
                    .enumerate()
                {
                    Self::search_r_hit(i >= active, search);
                }
            }
            stack.extend(next.into_iter().rev());
        }
    }

    /// `g_hit` of the two searches: `DCM2_scalable_search::g_hit` (0x26e130) and `DCM2_affine_search::g_hit`
    /// (0x26e220). The result is always `true`. O(1).
    ///
    /// A node that is not valid for the search makes the search not valid. A valid node of a valid search adds its
    /// freedoms only with the byte +40 (+32), which is clear in the slice.
    ///
    /// # Panics
    ///
    /// For a valid node of a valid search with the byte +40 (the localised modes, task K.5).
    fn search_g_hit(&self, g: Id<GNode>, search: &mut Search) {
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
    /// The node is free (+140 is 2), its status is not 2, it has no set, it is not a rim node of a PGM loop, and its
    /// geometry type is in [`SCALABLE_TYPES`]. `a_pgm_loop_rim_node` (0x5f56f0) gives `false`, because the count +120
    /// of the global data (the PGM loop hubs) is 0 in the port.
    fn valid_scalable_subdiagram(&self, g: Id<GNode>) -> bool {
        self.valid_subdiagram_node(g)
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
    /// A passive bond gives `false`. The scalable search also gives `false` for a d node that blocks a scale
    /// (`scale_blocking`, 0x408350). An other bond of a search that is not valid gives `true`.
    ///
    /// # Panics
    ///
    /// For a d node of the type 42 in the scalable search (task B.4). For a bond of a valid search: the measured value
    /// of `d_hit` and the records of the affine search come with task N.3.
    fn search_d_hit(&self, h: Id<super::nodes::Bond>, search: &Search) -> bool {
        let d = self.bonds[h].d_node;
        if search.kind == SearchKind::Scalable {
            assert!(
                self.d_nodes[d].kind.0 != PATTERN,
                "the pattern d node of DCM2_scalable_search::d_hit (0x26c070) comes with task B.4"
            );
            if self.bonds[h].passive || self.scale_blocking(d) {
                return false;
            }
        } else if self.bonds[h].passive {
            return false;
        }
        if search.valid {
            not_in_slice("d_hit of a valid search of DCM2_scalable", 0x26_c070, "N.3");
        }
        true
    }

    /// `DCM2_d_node::scale_blocking()` (0x408350): `angle(false)` (slot 204, 0x3fe120) gives the types 1, 4, 5, and
    /// 63. The types 1, 4, and 5, and the types 34 thru 81 of the bit set 0x80A204009001 (bit t − 34), also block a
    /// scale. O(1).
    #[must_use]
    pub fn scale_blocking(&self, d: Id<DNode>) -> bool {
        let kind = self.d_nodes[d].kind.0;
        matches!(kind, 1 | 4 | 5 | 63) || ((34..=81).contains(&kind) && (SCALE_BLOCKING_TYPES >> (kind - 34)) & 1 != 0)
    }

    /// `DCM2_scalable_search::r_hit` (0x26be10) for a radius bond. The affine search has the base `r_hit`
    /// (0x269af0), which only reads. An r node gives no next node. O(1).
    ///
    /// The port keeps no passive state of a radius bond (+52): a bond at a position that is not less than the
    /// active count (+16) is passive.
    ///
    /// # Panics
    ///
    /// For an active radius bond of a valid scalable search: the scale invariance and the measured value of the r
    /// node come with task N.3.
    fn search_r_hit(passive: bool, search: &Search) {
        if search.kind == SearchKind::Scalable && !passive && search.valid {
            not_in_slice("r_hit of a valid DCM2_scalable_search", 0x26_be10, "N.3");
        }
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
    use super::{DepthManager, Search, SearchKind};
    use crate::model::arena::Id;
    use crate::model::list::{move_to_list, nodes_of};
    use crate::system::System;
    use crate::system::nodes::GNode;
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

    /// The message of the panic of `f`.
    fn panic_text(f: impl FnOnce()) -> String {
        let stop = std::panic::catch_unwind(std::panic::AssertUnwindSafe(f)).expect_err("a panic");
        stop.downcast_ref::<String>()
            .cloned()
            .or_else(|| stop.downcast_ref::<&str>().map(ToString::to_string))
            .unwrap_or_default()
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
        let mut search = Search::new(SearchKind::Scalable, false);
        assert!(!search.progress());
        search.valid = false;
        search.d_count = 1;
        assert!(!search.progress());
        let mut affine = Search::new(SearchKind::Affine, false);
        assert!(!affine.affine_candidate());
        affine.affine_counts = [2, 0, 0];
        assert!(affine.affine_candidate());
        affine.valid = false;
        assert!(!affine.affine_candidate());
    }

    #[test]
    fn the_searches_stop_at_a_fixed_head_and_scalable_gives_false() {
        let (mut s, _) = angle_lines(&[1, 2, 3, 4]);
        let main = s.main;
        assert!(!s.scalable(main));
        // A free head makes the search valid at its first bond: the measured value comes with task N.3.
        let (mut s, _) = angle_lines(&[2, 1, 3, 4]);
        let text = panic_text(|| {
            s.scalable(main);
        });
        assert!(text.contains("0x26c070"), "{text}");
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
        // The movable point 3 starts the split. The separation pair of the angle lines comes with task B.5.
        let (mut s, _) = angle_lines(&[1, 3, 4]);
        let text = panic_text(|| {
            s.split_reducible(main, true);
        });
        assert!(text.contains("of DCM2_split comes with task B.5"), "{text}");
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
