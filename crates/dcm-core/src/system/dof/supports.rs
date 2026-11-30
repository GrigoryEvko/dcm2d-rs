//! The supports of a geometry that can move: `DCM2_dof_find_supports(g, out, type, equiv)` (0x420e20).
//!
//! A support is a geometry that cannot move and that the free geometry reaches through other free geometries. The
//! three types of search are:
//!
//! - 0, `DCM2_dof_single_search` (vtable 0xd8ed28): a walk (`large_all_connected`) through all the constraints. Each
//!   free geometry goes into the group, and each fixed geometry is a support where the walk stops.
//! - 1, `DCM2_dof_pairwise_full_search` (0xd8ed60), and 2, `DCM2_dof_pairwise_angle_search` (0xd8edb8): the
//!   pairwise search (`search_level` with the level 1). A recursive walk (`all_connected`) goes only through the
//!   CONCENTRIC and PARALLEL constraints and the identity bonds. It gives a group, its supports, and its adjacent
//!   geometries. The search adds the supports of each adjacent group. The full search takes the fixed geometries as
//!   supports. The angle search also takes a free geometry with one angular freedom and no bit 3 in its under-defined
//!   bits (+508).
//!
//! The function removes the equivalent supports (`DCM2_slist_gn_remove_equiv`), sorts them by the creation number,
//! and keeps the result in the support caches of the partition (module `cache`).

use dcm_frustum::app::Application;

use super::cache::CacheSlot;
use crate::model::arena::{Arena, Id};
use crate::model::heap::{Heap, HeapItem};
use crate::model::kinds::GeometryKind;
use crate::model::list::nodes_of;
use crate::system::System;
use crate::system::nodes::{Bond, GNode};

/// The type bits of the geometries that `store_adjacent` (0x421e90) keeps (0xF047F).
pub(super) const DOF_GEOMETRY_TYPES: u32 = 0x000F_047F;

/// The internal status 13 of `DCM2_dof_single_support_finder::g_hit` (0x420c00).
const STATUS_13: i32 = 13;

/// The type 15 (`DCM2_star_node`) of a partner in `DCM2_dof_pairwise_support_finder::d_hit` (0x4205c0).
const STAR_NODE: i32 = 15;

/// The constraint type 25 (`CURVE_LENGTH`): a d node with its two ends on one g node has a solve object.
const CURVE_LENGTH: i32 = 25;

/// The allowed pattern types 1 of `collect_patterned_set` (0x7c0db0): the linear patterns only.
const LINEAR_PATTERNS: i32 = 1;

/// `DCM2_dof_support_type`: the search of [`System::dof_find_supports`].
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum SupportType {
    /// 0: `DCM2_dof_single_search`
    Single,
    /// 1: `DCM2_dof_pairwise_full_search`
    PairwiseFull,
    /// 2: `DCM2_dof_pairwise_angle_search`
    PairwiseAngle,
}

impl SupportType {
    /// The support cache of the slot of the full search, or of the angle search (5 more). The single search has
    /// only the slots 0 and 1. O(1).
    const fn slot(self, full: CacheSlot) -> CacheSlot {
        match self {
            Self::PairwiseAngle => CacheSlot(full.0 + 5),
            Self::Single | Self::PairwiseFull => full,
        }
    }

    /// Slot 0 (`main_cache`) of the search. O(1).
    const fn main(self) -> CacheSlot {
        match self {
            Self::Single => CacheSlot::SINGLE_MAIN,
            Self::PairwiseFull | Self::PairwiseAngle => self.slot(CacheSlot::FULL_MAIN),
        }
    }

    /// Slot 1 (`equiv_cache`) of the search. O(1).
    const fn equiv(self) -> CacheSlot {
        match self {
            Self::Single => CacheSlot::SINGLE_EQUIV,
            Self::PairwiseFull | Self::PairwiseAngle => self.slot(CacheSlot::FULL_EQUIV),
        }
    }
}

/// The four lists of a `DCM2_dof_pairwise_support_finder` (+32, +40, +48, +56).
#[derive(Debug, Default)]
struct PairwiseLists {
    /// The group (+32)
    group: Vec<Id<GNode>>,
    /// The supports of the group (+40)
    supports: Vec<Id<GNode>>,
    /// The adjacent geometries (+48)
    adjacent: Vec<Id<GNode>>,
    /// The adjacent supports (+56)
    adjacent_supports: Vec<Id<GNode>>,
}

/// A `DCM2_g_heap_object` of the sort: a support and its heap index.
#[derive(Debug)]
struct SupportItem {
    /// The creation number of the support (slot 22)
    key: i32,
    /// The support (+16)
    node: Id<GNode>,
    /// The heap index
    index: i32,
}

impl HeapItem for SupportItem {
    fn heap_index(&self) -> i32 {
        self.index
    }

    fn set_heap_index(&mut self, index: i32) {
        self.index = index;
    }
}

impl<F: Application> System<F> {
    /// The creation number (slot 22) of `g`, the key of the dof caches. O(1).
    ///
    /// # Panics
    ///
    /// For a node that is not a plain geometry (refer to [`Self::creation_number`]).
    pub(super) fn dof_key(&self, g: Id<GNode>) -> i32 {
        self.creation_number(g)
            .unwrap_or_else(|e| panic!("the dof cache key of a node that is not a geometry: {e}"))
    }

    /// The support cache `slot` of the partition of `g` (slot 28, `idim_sys`, then +3120 + 8 × slot). O(1).
    fn dof_cache_lookup(&self, g: Id<GNode>, slot: CacheSlot, out: &mut Vec<Id<GNode>>) -> bool {
        let p = self.partition_of(g);
        self.partitions[p].dof_caches[slot.0].lookup(self.dof_key(g), out)
    }

    /// `DCM2_dof_cache::add(keys, values)` on the support cache `slot` of the partition of `g`. O(k + v).
    fn dof_cache_add(&mut self, g: Id<GNode>, slot: CacheSlot, keys: &[Id<GNode>], values: &[Id<GNode>]) {
        let keys: Vec<i32> = keys.iter().map(|&k| self.dof_key(k)).collect();
        let p = self.partition_of(g);
        self.partitions[p].dof_caches[slot.0].add(&keys, values);
    }

    /// `DCM2_dof_find_supports(g, out, kind, equiv)` (0x420e20): the supports of `g`, sorted by the creation number.
    /// O((n + b) log n) for the walk, or O(s) for a cache hit.
    ///
    /// 1. The main cache of the search (slot 0) gives the result of an earlier search of the group of `g`. With
    ///    `equiv`, the single search also needs the group from its second cache (slot 1). The pairwise searches
    ///    search again with `equiv`.
    /// 2. Else slot 2 (`do_search`) gives the group and the supports. The group nodes that are not system nodes
    ///    (slot 55, `system(false)`) go into `equiv`. The supports go through `DCM2_slist_gn_remove_equiv` and a
    ///    `DCM2_heap` with `compare_by_creation_number` (0x41ff80, `>`): thus the smallest number comes first.
    /// 3. The main cache gets the result for each geometry of `equiv`, and the single search also puts `equiv` into
    ///    its second cache.
    ///
    /// The original clears `out` at the start, but does not clear it before the search of step 2. Thus a hit of
    /// step 1 that searches again gives the cached list two times.
    ///
    /// # Panics
    ///
    /// For the panics of the walks and of [`Self::slist_remove_equiv`].
    pub fn dof_find_supports(
        &mut self,
        g: Id<GNode>,
        kind: SupportType,
        mut equiv: Option<&mut Vec<Id<GNode>>>,
    ) -> Vec<Id<GNode>> {
        let mut out = Vec::new();
        if self.dof_cache_lookup(g, kind.main(), &mut out) {
            let Some(e) = equiv.as_deref_mut() else {
                return out;
            };
            if kind == SupportType::Single && self.dof_cache_lookup(g, kind.equiv(), e) {
                return out;
            }
        }
        let (group, supports) = self.dof_do_search(g, kind);
        let mut local = Vec::new();
        let equiv = equiv.unwrap_or(&mut local);
        equiv.extend(group.into_iter().filter(|&n| !self.system_node(n)));
        let unique = self.slist_remove_equiv(&supports);
        out.extend(self.sort_by_creation_number(&unique));
        let equiv = equiv.clone();
        self.dof_cache_add(g, kind.main(), &equiv, &out);
        if kind == SupportType::Single {
            self.dof_cache_add(g, kind.equiv(), &equiv, &equiv);
        }
        out
    }

    /// The `DCM2_heap` of [`Self::dof_find_supports`]: insert each node in the sequence of the list, then remove the
    /// root until the heap is empty. `compare_by_creation_number(a, b)` is `cn(a) > cn(b)`. O(n log n).
    fn sort_by_creation_number(&self, nodes: &[Id<GNode>]) -> Vec<Id<GNode>> {
        let mut items = Arena::new();
        let mut heap = Heap::new();
        let greater = |a: &SupportItem, b: &SupportItem| a.key > b.key;
        for &node in nodes {
            let id = items.insert(SupportItem {
                key: self.dof_key(node),
                node,
                index: -1,
            });
            heap.insert(&mut items, id, greater);
        }
        let mut sorted = Vec::with_capacity(nodes.len());
        while let Some(id) = heap.remove_root(&mut items, greater) {
            sorted.push(items[id].node);
        }
        sorted
    }

    /// Slot 2 (`do_search(g, group, supports)`) of the search: the group of `g` and its supports. O((n + b) log n).
    ///
    /// - `DCM2_dof_single_search::do_search` (0x41ffc0): [`Self::single_support_walk`].
    /// - `DCM2_dof_pairwise_search::do_search` (0x421db0): `search_level(g, supports, 1, 0)`, then the group from the
    ///   equiv cache (slot 1).
    fn dof_do_search(&mut self, g: Id<GNode>, kind: SupportType) -> (Vec<Id<GNode>>, Vec<Id<GNode>>) {
        if kind == SupportType::Single {
            return self.single_support_walk(g);
        }
        let mut supports = Vec::new();
        self.search_level(kind, g, &mut supports, 1, 0);
        let mut group = Vec::new();
        self.dof_cache_lookup(g, kind.equiv(), &mut group);
        (group, supports)
    }

    /// The walk of `DCM2_dof_single_search::do_search` (0x41ffc0): `DCM2_g_node_util::large_all_connected(g, data,
    /// null, true, null)` (0x60cde0) with a `DCM2_dof_single_support_finder` (vtable 0xdbd478). The result is the
    /// group (+32) and the supports (+40). O((n + b) log n).
    ///
    /// The walk keeps a stack. It removes the node at the top and calls its slot 36. A node with the flag of the data
    /// gives nothing. Else the node gets the flag and `g_hit` (0x420c00):
    ///
    /// - A geometry that can move goes into the group, and the walk goes on.
    /// - Else, for its original o (slot 62): if o can move and the internal statuses of the two nodes are 13,
    ///   `a_regenerated_parametric(o, false)` runs, o goes into the group, and the walk goes on. Else o goes into
    ///   the supports, and the walk stops there.
    ///
    /// `d_hit` (0x269ae0) and `set_hit` (0x41fdf0) give `true`, and `r_hit` (0x269af0) only reads. Thus the walk
    /// goes through each bond that is not the caller bond, also a passive bond. The next nodes go on the stack in the
    /// opposite sequence, thus the first bond comes first. `release` removes the flag at the end.
    fn single_support_walk(&mut self, g: Id<GNode>) -> (Vec<Id<GNode>>, Vec<Id<GNode>>) {
        let mut group = Vec::new();
        let mut supports = Vec::new();
        let mut marked = std::collections::BTreeSet::new();
        let mut stack: Vec<(Id<GNode>, Option<Id<Bond>>)> = vec![(g, None)];
        while let Some((n, caller)) = stack.pop() {
            if !marked.insert(n) {
                continue;
            }
            self.guard_dof_walk_node(n, "DCM2_dof_single_support_finder");
            let hit = if self.geometry_can_move(n) {
                group.push(n);
                true
            } else {
                let o = self.split_original(n);
                let regenerated =
                    self.geometry_can_move(o) && self.s_status(n) == STATUS_13 && self.s_status(o) == STATUS_13;
                if regenerated {
                    let _ = self.a_regenerated_parametric(o, false);
                    group.push(o);
                } else {
                    supports.push(o);
                }
                regenerated
            };
            if !hit {
                continue;
            }
            let bonds = self.dof_walk_bonds(n);
            let next: Vec<_> = bonds
                .into_iter()
                .filter(|&h| Some(h) != caller)
                .filter_map(|h| self.dof_bond_partner(n, h))
                .collect();
            stack.extend(next.into_iter().rev());
        }
        (group, supports)
    }

    /// The bond list (+168) of `n` for `all_con_hn` (0x5df770) of a dof walk: all the bonds, also the passive bonds.
    /// O(b).
    fn dof_walk_bonds(&self, n: Id<GNode>) -> Vec<Id<Bond>> {
        nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[n].bonds)
    }

    /// The partner of the bond `h` of `n` in `all_con_hn` (0x5df770) of a dof walk, after `d_hit` accepts the bond:
    /// the g node of the other bond of the d node, with that bond as the caller bond. A d node with its two ends on
    /// `n` gives `None`. O(1).
    ///
    /// The test of the original before `d_hit` (`internal_to_set`, slot 262) is a guard here. A d node with a variable
    /// (+128) does not get that test. After the partner, `all_con_hn` gives the cf node of the variable to slot 7
    /// (`variable_v_hit`) of the finder. Slot 7 of the four finders (the single finder and the three pairwise finders)
    /// is 0x269b00, which gives `false` (measured in the relocations of their vtables). Thus the variable gives no next
    /// node.
    ///
    /// # Panics
    ///
    /// For a d node in a set with no variable (task B.5), and a curve length on one node (task B.3).
    fn dof_bond_partner(&self, n: Id<GNode>, h: Id<Bond>) -> Option<(Id<GNode>, Option<Id<Bond>>)> {
        let d = self.bonds[h].d_node;
        assert!(
            self.v_variable_g(crate::system::nodes::VNode::D(d)).is_some() || !self.internal_to_set(d),
            "DCM2_d_node::internal_to_set (0x404ad0) of a d node in a set in a dof walk comes with task B.5"
        );
        let [h1, h2] = self.d_nodes[d].bonds;
        let pair = if h == h1 { h2 } else { h1 };
        let partner = self.bonds[pair].g_node;
        if partner == n {
            assert!(
                self.d_nodes[d].kind.0 != CURVE_LENGTH,
                "DCM2_g_node_data::all_con_hn (0x5df770) of a curve length on one node in a dof walk comes with task \
                 B.3"
            );
            return None;
        }
        Some((partner, Some(pair)))
    }

    /// `DCM2_dof_pairwise_support_finder::d_hit(h)` (0x4205c0) with `store_adjacent` (0x421e90). O(1).
    ///
    /// 1. A d node with two passive bonds gives `false`.
    /// 2. A CONCENTRIC (2), a PARALLEL (4), and an identity bond (bit 0 of +296) give `true`.
    /// 3. Else the result is `false`. Let p be the g node of the pair of `h`. If p has a type bit of 0xF047F, p goes to
    ///    `store_adjacent`. Else, if p is a star (the type 15): let n be the g node of `h`. The end of the first star d
    ///    node (`gact_node`, +528), the end of the second star d node (`goth_node`, +536), and the end of the third
    ///    star d node (+544) go to `store_adjacent`, in that sequence, if each is not n and has a type bit of
    ///    0xF047F.
    ///
    /// `store_adjacent` (the clone 0x420530) puts a node into the adjacent supports if slot 24 (`is_support`) gives
    /// `true`, else into the adjacent geometries.
    ///
    /// Measured with `gdb` in the generated CAD seed 10809: the four calls of `d_hit` for a bond of a star d node (the
    /// type 42) to a pattern star give the calls of `store_adjacent` for the nodes 0xdc00010, 0xdc00050, and 0xdc00030,
    /// then 0xdc00080, then the same again, as in the port.
    fn pairwise_d_hit(&self, search: SupportType, h: Id<Bond>, lists: &mut PairwiseLists) -> bool {
        let d = self.bonds[h].d_node;
        let [h1, h2] = self.d_nodes[d].bonds;
        if self.bonds[h1].passive && self.bonds[h2].passive {
            return false;
        }
        let node = &self.d_nodes[d];
        if matches!(node.kind.0, 2 | 4) || node.flags & 1 != 0 {
            return true;
        }
        let pair = if h == h1 { h2 } else { h1 };
        let partner = self.bonds[pair].g_node;
        let mut store_adjacent = |g: Id<GNode>| {
            if self.geometry(g).type_bit & DOF_GEOMETRY_TYPES == 0 {
                return;
            }
            if self.pairwise_is_support(search, g) {
                lists.adjacent_supports.push(g);
            } else {
                lists.adjacent.push(g);
            }
        };
        if self.geometry(partner).type_bit & DOF_GEOMETRY_TYPES != 0 {
            store_adjacent(partner);
        } else if self.geometry(partner).kind.0 == STAR_NODE {
            let n = self.bonds[h].g_node;
            for end in [
                self.gact_node(partner),
                self.goth_node(partner),
                self.star_third_node(partner),
            ] {
                if end != n {
                    store_adjacent(end);
                }
            }
        }
        false
    }

    /// The guards of a node in a dof walk: a node that is not a geometry (a set, a star, a pattern), and a geometry
    /// with an e node term (the cf list +344 takes the walk to the e node). O(e·t).
    ///
    /// The walk of a `DCM2_dof_single_support_finder` (vtable 0xdbd468) accepts a pattern star, a midpoint star, and
    /// a symmetry star. These stars have the base slots 36, 48, 59, and 62 (measured in the relocations of the
    /// vtables 0xdffb90, 0xdd8da0, and 0xe1e4d8). Thus their slot 36 is `DCM2_g_node_data::all_connected`
    /// (0x5df9b0), and a star has no split data and no offset list. Of the other steps of that function, the slots of
    /// the finder give no next node: slot 8 (`v_hit`, the cf list), slot 13 (the position-only partner), and slot 14
    /// (`computing_object_hit`) are 0x269b00 (`false`), and slot 5 (`r_hit`, 0x269af0) only reads. Thus the walk
    /// goes through the bonds of the star only, as through the bonds of a geometry.
    ///
    /// # Panics
    ///
    /// For such a node (tasks B.5 and B.2).
    fn guard_dof_walk_node(&self, n: Id<GNode>, data: &str) {
        use crate::system::star::StarKind;
        let walk_star = data == "DCM2_dof_single_support_finder"
            && self.g_nodes[n]
                .star
                .as_ref()
                .is_some_and(|s| matches!(s.kind, StarKind::Pattern | StarKind::Midpoint | StarKind::Symmetry));
        assert!(
            !self.geometry(n).is_not_geometry() || walk_star,
            "DCM2_g_node_data::all_connected (0x5df9b0) of a node that is not a geometry with a {data} comes with \
             task B.5"
        );
        assert!(
            !self
                .e_nodes
                .iter()
                .any(|(_, e)| e.terms.iter().any(|t| t.variable == n)),
            "the cf list of a geometry with an e node term in the walk of a {data} (DCM2_e_node::all_connected, \
             0x458b10) comes with task B.2"
        );
    }

    /// `DCM2_dof_pairwise_search::search_level(g, out, level, kind)` (0x421c70). O(n + b) for each group that the
    /// caches do not have.
    ///
    /// 1. Until the equiv supports cache (slot 5) has `g` (and, for `kind` 0, also the adjacent supports cache, slot
    ///    7), `populate_caches(g)`. Each lookup appends to `out`.
    /// 2. With `level` more than 0 and `kind` not 1: `search_level(a, out, level − 1, 0)` for each adjacent geometry
    ///    a of the adjacent cache (slot 6).
    fn search_level(&mut self, search: SupportType, g: Id<GNode>, out: &mut Vec<Id<GNode>>, level: i32, kind: i32) {
        loop {
            if self.dof_cache_lookup(g, search.slot(CacheSlot::FULL_EQUIV_SUPPORTS), out)
                && (kind != 0 || self.dof_cache_lookup(g, search.slot(CacheSlot::FULL_ADJ_SUPPORTS), out))
            {
                break;
            }
            self.populate_caches(search, g);
        }
        if level != 0 && kind != 1 {
            let mut adjacent = Vec::new();
            self.dof_cache_lookup(g, search.slot(CacheSlot::FULL_ADJ), &mut adjacent);
            for a in adjacent {
                self.search_level(search, a, out, level - 1, 0);
            }
        }
    }

    /// `DCM2_dof_pairwise_search::populate_caches(g)` (0x421620). O((n + b) log n).
    ///
    /// 1. Slot 8 (`make_finder`) makes a `DCM2_dof_pairwise_full_support_finder` (vtable 0xdbd678) or a
    ///    `DCM2_dof_pairwise_angle_support_finder` (0xdbd750). If `g` is a support (slot 24, `is_support`), it goes
    ///    into the group and the supports. Else the recursive walk [`Self::pairwise_support_walk`] fills the four
    ///    lists.
    /// 2. The supports and the adjacent supports go through `DCM2_slist_gn_remove_equiv`, then through
    ///    `DCM2_slist_gn_remove_lin_patt_lines`. The adjacent geometries lose the geometries of the group.
    /// 3. The four caches get the lists for each geometry of the group: the group (slot 1), the supports (slot 5),
    ///    the adjacent geometries (slot 6), and the adjacent supports (slot 7).
    fn populate_caches(&mut self, search: SupportType, g: Id<GNode>) {
        let mut lists = PairwiseLists::default();
        if self.pairwise_is_support(search, g) {
            lists.group.push(g);
            lists.supports.push(g);
        } else {
            let mut marked = std::collections::BTreeSet::new();
            self.pairwise_support_walk(search, g, None, &mut marked, &mut lists);
        }
        let adjacent_supports = self.slist_remove_equiv(&lists.adjacent_supports);
        let supports = self.slist_remove_equiv(&lists.supports);
        let adjacent_supports = self.slist_remove_lin_patt_lines(&adjacent_supports);
        let supports = self.slist_remove_lin_patt_lines(&supports);
        let adjacent: Vec<Id<GNode>> = lists
            .adjacent
            .iter()
            .copied()
            .filter(|a| !lists.group.contains(a))
            .collect();
        let group = lists.group;
        self.dof_cache_add(g, search.equiv(), &group, &group);
        self.dof_cache_add(g, search.slot(CacheSlot::FULL_EQUIV_SUPPORTS), &group, &supports);
        self.dof_cache_add(g, search.slot(CacheSlot::FULL_ADJ), &group, &adjacent);
        self.dof_cache_add(g, search.slot(CacheSlot::FULL_ADJ_SUPPORTS), &group, &adjacent_supports);
    }

    /// Slot 24 (`is_support`) of the finder. O(1).
    ///
    /// - `DCM2_dof_pairwise_full_support_finder::is_support` (0x420180): `g` cannot move.
    /// - `DCM2_dof_pairwise_angle_support_finder::is_support` (0x4201a0): `g` cannot move, or slot 83
    ///   (`angular_freedoms`) gives 1 and bit 3 of the under-defined bits (+508) is clear.
    fn pairwise_is_support(&self, search: SupportType, g: Id<GNode>) -> bool {
        if !self.geometry_can_move(g) {
            return true;
        }
        search == SupportType::PairwiseAngle
            && crate::numeric::angular_freedoms(self.geometry(g).kind.0) == 1
            && (self.g_nodes[g].underdefined >> 3) & 1 == 0
    }

    /// The walk of `DCM2_g_node_util::all_connected(g, finder, null, true, true)` (0x60cc00) with a
    /// `DCM2_dof_pairwise_support_finder`: a depth-first recursive search. Each next node of slot 36 goes at once
    /// into its own slot 36. O(n + b).
    ///
    /// - `g_hit` (0x420440): a support (slot 24) goes into the supports, and the walk stops there. Else the node goes
    ///   into the group, and the walk goes on.
    /// - `d_hit` (0x4205c0): a d node with two passive bonds (slot 106, `passive`) stops the walk. A CONCENTRIC (2), a
    ///   PARALLEL (4), and an identity bond (bit 0 of +296) let the walk go on. Else the partner goes to
    ///   `store_adjacent` (0x421e90) if its type bits have a bit of 0xF047F: a support goes into the adjacent
    ///   supports, and the other geometries into the adjacent geometries. The walk stops there.
    ///
    /// # Panics
    ///
    /// For a partner that is a star node (type 15, task B.4), and for the panics of the dof walk.
    fn pairwise_support_walk(
        &mut self,
        search: SupportType,
        n: Id<GNode>,
        caller: Option<Id<Bond>>,
        marked: &mut std::collections::BTreeSet<Id<GNode>>,
        lists: &mut PairwiseLists,
    ) {
        if !marked.insert(n) {
            return;
        }
        self.guard_dof_walk_node(n, "DCM2_dof_pairwise_support_finder");
        if self.pairwise_is_support(search, n) {
            lists.supports.push(n);
            return;
        }
        lists.group.push(n);
        for h in self.dof_walk_bonds(n) {
            if Some(h) == caller {
                continue;
            }
            let partner = self.dof_bond_partner(n, h);
            if !self.pairwise_d_hit(search, h, lists) {
                continue;
            }
            if let Some((partner, pair)) = partner {
                self.pairwise_support_walk(search, partner, pair, marked, lists);
            }
        }
    }

    /// `DCM2_slist_gn_remove_equiv(list, out)` (0x420750): the originals of the list with no equivalent geometry
    /// twice. O(n²).
    ///
    /// For each node n: o is its original (slot 62). If the original of o is a system node (slot 55), n is skipped,
    /// unless slot 3 (`ig_dir_dist_line`) of its object +336 is not null: a line of a directed distance. An o with the
    /// flag of the function is skipped. Else o goes into the result and gets the flag. Before that, the
    /// equivalent geometries of o get the flag: the points concentric with a point, a circle, or an ellipse o
    /// (`DCM2_centre_concentric_finder`), and the lines parallel to a line o (`DCM2_parallel_finder`). The other
    /// types flag nothing.
    ///
    /// # Panics
    ///
    /// For a point or a line o with an equivalent candidate in the list (`equivalent_support_candidate`): the
    /// equivalence finders (`DCM2_equivalence_finder::stack_equivalent`, 0x48b320) come with task T.4.
    pub fn slist_remove_equiv(&self, list: &[Id<GNode>]) -> Vec<Id<GNode>> {
        // Measured with `gdb` in the CAD session 14544: `DCM2_equivalence_finder::initialise` (0x48adf0, then `filter`),
        // and `stack_equivalent` read the direction of each line of the list (`DCM2_parallel_finder::
        // equivalence_measure`, 0x48a510), which is a `line_direction` callback for a geometry with no cache.
        assert!(
            list.iter().all(|&n| !self.geometry(n).frustum_reads),
            "the reads of the equivalence finders of DCM2_slist_gn_remove_equiv (0x420750) for a geometry with no \
             cache come with task T.4"
        );
        let mut out: Vec<Id<GNode>> = Vec::new();
        for &n in list {
            let o = self.split_original(n);
            let oo = self.split_original(o);
            // Slot 3 of the object +336 (`ig_dir_dist_line`) is not null only for a `DCM2_ig_dir_dist_line`. The base
            // `DCM2_int_geometry_base` (0x663530) and a null object skip the system node.
            if self.system_node(oo) && self.g_nodes[oo].dir_dist_line.is_none() {
                continue;
            }
            if out.contains(&o) {
                continue;
            }
            assert!(
                !self.equivalent_support_candidate(list, n, o),
                "the equivalence finder of two equivalent supports of the type {} in DCM2_slist_gn_remove_equiv \
                 (0x420750, stack_equivalent 0x48b320) comes with task T.4",
                self.geometry(o).kind.0
            );
            out.push(o);
        }
        out
    }

    /// `true` if the equivalence finder of `DCM2_slist_gn_remove_equiv` can flag a different node of `list` for the
    /// support `o` (the original of `n`). O(n).
    ///
    /// - A point o: `stack_concentric` gives the nodes of the list that are not o, and the function flags a point m
    ///   among them only if `DCM2_geometries_concentric(o, m, 10·A, …)` (0x5c0580, A the linear accuracy of the g2
    ///   globals) is true. With no such point, the finder flags nothing.
    /// - A line o: `stack_parallel` gives the parallel lines, and the function flags each. The guard takes a line m
    ///   with `|u × w| < 1e-6` for the unit directions u and w (more than the tolerance of `DCM2_parallel_finder`).
    /// - The types 4 thru 11 flag nothing (their concentric candidates are not points), and the other types do not
    ///   use a finder.
    fn equivalent_support_candidate(&self, list: &[Id<GNode>], n: Id<GNode>, o: Id<GNode>) -> bool {
        const PARALLEL_GUARD: f64 = 1.0e-6;
        let view = self.bond_globals().view;
        let others = list.iter().copied().filter(|&m| m != n);
        match self.geometry(o).kind {
            GeometryKind::POINT => {
                let linear = 10.0 * self.globals.linear_accuracy;
                let a = self.bond_geometry(o);
                others
                    .filter(|&m| self.geometry(m).kind == GeometryKind::POINT)
                    .any(|m| {
                        crate::system::failure::rig::geometries_concentric(&a, &self.bond_geometry(m), linear, &view)
                    })
            }
            GeometryKind::LINE => {
                let u = self.bond_geometry(o).line_direction(&view, true, true).normalised();
                others
                    .filter(|&m| self.geometry(m).kind == GeometryKind::LINE)
                    .any(|m| {
                        let w = self.bond_geometry(m).line_direction(&view, true, true).normalised();
                        u.cross(w).abs() < PARALLEL_GUARD
                    })
            }
            _ => false,
        }
    }

    /// `DCM2_slist_gn_remove_lin_patt_lines(list, out, globals)` (0x4201f0): the list with one line of each linear
    /// pattern, in the sequence of the list. A line with no flag goes into the result, and
    /// `collect_patterned_set(line, stack, null, flag, 1, 0, null)` (0x7c0db0) gives the flag to its patterned set:
    /// the line, its identicals, and the star partners of the linear patterns. A line with the flag does not go into
    /// the result. The other types go into the result. O(n + b) for the n nodes and the b bonds of the sets.
    ///
    /// Measured with `gdb` in the CAD seed 13804: 4 calls of `collect_patterned_set`.
    fn slist_remove_lin_patt_lines(&self, list: &[Id<GNode>]) -> Vec<Id<GNode>> {
        let mut flagged = std::collections::HashSet::new();
        let mut out = Vec::with_capacity(list.len());
        for &n in list {
            if self.geometry(n).kind != GeometryKind::LINE {
                out.push(n);
            } else if !flagged.contains(&n) {
                out.push(n);
                let mut set = Vec::new();
                self.collect_patterned_set(n, (None, LINEAR_PATTERNS), None, &mut flagged, &mut set);
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use dcm_frustum::app::AppPtr;
    use dcm_types::enums::DType;

    use super::*;
    use crate::system::nodes::FixedState;
    use crate::system::test_app::{Shape, TestApp};

    /// Four points: the fixed points 1 and 2, the free point 3 with a distance to each, and the free point 4 with a
    /// CONCENTRIC to point 3 and a distance to point 1. The d nodes are 10 (3 to 1), 11 (3 to 2), 12 (4 to 3, the
    /// CONCENTRIC), and 13 (4 to 1).
    fn model() -> (System<TestApp>, [Id<GNode>; 4]) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        let g: Vec<Id<GNode>> = [[0.0, 0.0], [3.0, 4.0], [1.0, 1.0], [1.0, 1.0]]
            .into_iter()
            .zip(1..)
            .map(|(p, app)| {
                s.app.shapes.insert(app, Shape::Point(p));
                s.add_g(AppPtr::from_addr(app)).expect("add_g gives a node")
            })
            .collect();
        for (app, kind, a, b) in [
            (10, DType::Distance, 2, 0),
            (11, DType::Distance, 2, 1),
            (12, DType::Concentric, 3, 2),
            (13, DType::Distance, 3, 0),
        ] {
            s.app.dimensions.insert(app, (kind, 1.0));
            s.add_d(AppPtr::from_addr(app), g[a], g[b]).expect("add_d gives a node");
        }
        s.g_nodes[g[0]].fixed = FixedState::FIXED;
        s.g_nodes[g[1]].fixed = FixedState::FIXED;
        (s, [g[0], g[1], g[2], g[3]])
    }

    #[test]
    fn the_single_search_gives_the_fixed_points_by_the_creation_number_and_caches_the_group() {
        let (mut s, g) = model();
        let mut equiv = Vec::new();
        let supports = s.dof_find_supports(g[3], SupportType::Single, Some(&mut equiv));
        assert_eq!(supports, [g[0], g[1]]);
        assert_eq!(equiv, [g[3], g[2]]);
        // The cache gives the same supports to each node of the group, with no walk.
        assert_eq!(s.dof_find_supports(g[2], SupportType::Single, None), [g[0], g[1]]);
    }

    #[test]
    fn the_pairwise_search_goes_through_the_concentric_and_adds_the_adjacent_supports() {
        let (mut s, g) = model();
        let mut equiv = Vec::new();
        let supports = s.dof_find_supports(g[2], SupportType::PairwiseFull, Some(&mut equiv));
        // The group of point 3 is {3, 4} (the CONCENTRIC). The distances make the fixed points adjacent supports.
        assert_eq!(equiv, [g[2], g[3]]);
        assert_eq!(supports, [g[0], g[1]]);
    }

    #[test]
    fn remove_equiv_keeps_one_of_each_original_and_two_distinct_points() {
        let (s, g) = model();
        assert_eq!(s.slist_remove_equiv(&[g[0]]), [g[0]]);
        assert_eq!(s.slist_remove_equiv(&[g[0], g[0], g[1]]), [g[0], g[1]]);
        assert!(s.slist_remove_equiv(&[]).is_empty());
    }
}
