//! The resolve of a hub g node: the edge data of `store_hub_gnode_data` (0x839a90), the computing g nodes of
//! `determine_computing_gnodes` (0x83f2a0), and the slots 165, 174, 177, 178, 185, and 260 of
//! `DCM2_pgm_loop_hub_g_node` and `DCM2_pgm_centroid_hub_g_node`.
//!
//! # The original
//!
//! Before the resolve and before the compute of a partition (`resolve_geometries` 0x64f210, `compute_resolved`
//! 0x64c890), `DCM2_idimension_system::store_hub_gnode_data` (0x81eae0) gives each hub of the unknown, the level-1,
//! the resolved, and the unresolved lists two copies of the edges of its loop: the internal edges (+560) with the
//! graph replacement of each rim g node (a split child, a drag partner, or an identical that is a rim node), and the
//! external edges (+568) with the copies of the dependee solver (+368).
//!
//! The resolvable test of a hub (slot 165) puts each rim g node of the internal edges into the computing stack
//! (+648), if the hub can move it (`resolvable_as_rim_gnode` 0x901890), else into the supporting stack (+656). The d
//! nodes between the computing nodes and the rim go into the stack +664 (`determine_computing_dnodes` 0x83deb0).
//! Then the case +640 selects the compute (slot 185): 1 gives the status 13 and moves nothing, 2 scales the rim about
//! a centre (`isotropic_compute`), 3 scales an edge chain along a direction (`anisotropic_compute`), 4 is the
//! numeric resolve, and 5 translates the rim of a centroid (`translation_compute`).
//!
//! # The port
//!
//! The stacks are vectors in the sequence of the pushes. The functions read them from the top where the original
//! does. The tests that need a dependee solve of the computing g nodes (`DCM2_dependee_solver::initialise(stack,
//! stack)`, 0x35a270), the isotropic and the anisotropic tests, and the computes of the cases 2, 3, and 5 stop with
//! their addresses.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::loops::Edge;
use super::not_ported;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, nodes_of};
use crate::system::System;
use crate::system::nodes::{DNode, FixedState, GNode};

/// The internal status 13 (`UNDER_DEF`) of slot 29.
const UNDER_DEF: i32 = 13;

/// The position of a rim g node on its edge (`DCM2_pgm_edge_position`).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum EdgePosition {
    /// The curve (+32): 0
    Curve,
    /// The start point (+16): 1
    Start,
    /// The end point (+24): 2
    End,
}

impl<F: Application> System<F> {
    /// `DCM2_idimension_system::store_hub_gnode_data()` (0x81eae0) of the partition `p`: slot 0x839a90 of each hub of
    /// the unknown list, the level-1 list, the resolved list, and the unresolved list, from the head of each. O(h·e·b)
    /// in the hubs, their edges, and the bonds.
    pub(crate) fn store_hub_gnode_data_of(&mut self, p: crate::model::arena::Id<crate::system::Partition>) {
        let q = &self.partitions[p];
        let lists = [
            Some(q.unknown),
            q.plan.level_1_list,
            Some(q.resolved),
            Some(q.unresolved),
        ];
        for list in lists.into_iter().flatten() {
            for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
                if self.geometry(g).kind == GeometryKind::PGM_LOOP_HUB_NODE {
                    self.store_hub_gnode_data(g);
                }
            }
        }
    }

    /// `DCM2_pgm_loop_hub_g_node::store_hub_gnode_data()` (0x839a90) of the hub `hub`. O(e·b) in the edges and the
    /// bonds.
    ///
    /// 1. +553 = 0, and the two edge arrays are empty.
    /// 2. The rim g nodes (the other g node of each spoke of the hub) get a flag F.
    /// 3. For each edge of the loop: the internal edge has the sense of the edge and the graph replacements
    ///    ([`Self::graph_replacement`]) of the curve, the start, and the end, with the active COINCIDENT from the curve
    ///    to the start and to the end (`find_active_coincidence_between`). The external edge has the same nodes after
    ///    `find_substitute` of the dependee solver (+368), if the hub has one, and its own coincidences.
    /// 4. The links of the two arrays: each edge to the next one, and the last edge to the first one for a closed
    ///    loop (+392). The port reads the links from the index ([`Self::hub_edge_next`]).
    /// 5. +553 = 1. Each internal edge with a regenerated parametric curve (not a spline) gets +72 from
    ///    `scales_anisotropically`.
    ///
    /// # Panics
    ///
    /// For an edge with a regenerated parametric curve that is not a spline: `scales_anisotropically` (0x8305b0) has
    /// no port.
    pub(crate) fn store_hub_gnode_data(&mut self, hub: Id<GNode>) {
        let data = self.hub_data(hub);
        let loop_node = data.loop_node;
        let solver = self.g_nodes[hub].dependee_solver;
        let rim = self.graph_rim_gnodes(hub);
        let edges = self.pgm.nodes[loop_node].edges.clone();
        let mut internal = Vec::with_capacity(edges.len());
        let mut external = Vec::with_capacity(edges.len());
        for edge in &edges {
            let curve = self.graph_replacement(edge.curve, &rim);
            let start = self.graph_replacement(edge.start, &rim);
            let end = self.graph_replacement(edge.end, &rim);
            internal.push(self.edge_with(edge.sense, curve, start, end));
            let substitute = |s: &Self, g: Option<Id<GNode>>| match (solver, g) {
                (Some(id), Some(g)) => Some(s.ds_find_substitute(id, g)),
                _ => g,
            };
            let (curve, start, end) = (substitute(self, curve), substitute(self, start), substitute(self, end));
            external.push(self.edge_with(edge.sense, curve, start, end));
        }
        for edge in &internal {
            if let Some(c) = edge.curve
                && self.a_regenerated_parametric(c, false)
                && self.geometry(c).kind != GeometryKind::SPLINE
            {
                not_ported(
                    "DCM2_pgm_loop_hub_g_node::scales_anisotropically of a regenerated parametric edge in \
                     store_hub_gnode_data",
                    0x83_05b0,
                );
            }
        }
        let data = self.hub_data_mut(hub);
        data.internal_edges = internal;
        data.external_edges = external;
        data.edges_stored = true;
    }

    /// An edge of `store_hub_gnode_data` (0x839a90): the nodes and the two active COINCIDENT d nodes from the curve.
    /// O(b).
    ///
    /// # Panics
    ///
    /// For an edge with no curve: the original reads the bonds of a null g node.
    fn edge_with(
        &self,
        sense: bool,
        curve: Option<Id<GNode>>,
        start: Option<Id<GNode>>,
        end: Option<Id<GNode>>,
    ) -> Edge {
        let Some(c) = curve else {
            not_ported(
                "find_active_coincidence_between of an edge with no graph replacement of its curve in \
                 store_hub_gnode_data",
                0x83_9a90,
            );
        };
        Edge {
            sense,
            start,
            end,
            curve,
            start_coincidence: self.find_active_coincidence_between(Some(c), start),
            end_coincidence: self.find_active_coincidence_between(Some(c), end),
        }
    }

    /// `DCM2_pgm_loop_hub_g_node::set_flag_on_graph_rim_gnodes(F, true)` (0x839780): the other g node of each bond of
    /// the hub whose d node is a spoke (slot 79). O(b).
    fn graph_rim_gnodes(&self, hub: Id<GNode>) -> HashSet<Id<GNode>> {
        nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[hub].bonds)
            .into_iter()
            .filter(|&h| self.is_pgm_spoke(self.bonds[h].d_node))
            .map(|h| self.other_node(h))
            .collect()
    }

    /// `DCM2_pgm_loop_hub_g_node::get_graph_replacement_gnode(g, F)` (0x839850): `g` itself if it is null or a rim
    /// node. Else the first split child with F, the drag partner with F, then the first identical with F
    /// (`stack_all_identicals`, from the top), then the identicals of the split children with F. `None` with no such
    /// node. O(i) in the identicals.
    ///
    /// The port has no `DCM2_clone_g_node`, thus the clones add nothing.
    fn graph_replacement(&self, g: Option<Id<GNode>>, rim: &HashSet<Id<GNode>>) -> Option<Id<GNode>> {
        let g = g?;
        if rim.contains(&g) {
            return Some(g);
        }
        let children = self.split_nodes.children.get(&g).cloned().unwrap_or_default();
        if let Some(&c) = children.iter().find(|c| rim.contains(c)) {
            return Some(c);
        }
        if let Some(partner) = self.drag_partner(g).filter(|p| rim.contains(p)) {
            return Some(partner);
        }
        if let Some(x) = self.stack_all_identicals(g).into_iter().rev().find(|x| rim.contains(x)) {
            return Some(x);
        }
        let mut stack = Vec::new();
        for &c in &children {
            stack.extend(self.stack_all_identicals(c));
        }
        stack.into_iter().rev().find(|x| rim.contains(x))
    }

    /// The next edge of the edge `i` of the hub: the link +56 of `store_hub_gnode_data`. O(1).
    fn hub_edge_next(&self, hub: Id<GNode>, i: usize) -> Option<usize> {
        let data = self.hub_data(hub);
        let n = data.internal_edges.len();
        if i + 1 < n {
            Some(i + 1)
        } else {
            self.pgm.nodes[data.loop_node].closed.then_some(0)
        }
    }

    /// The edge before the edge `i` of the hub: the link +64 of `store_hub_gnode_data`. O(1).
    fn hub_edge_prev(&self, hub: Id<GNode>, i: usize) -> Option<usize> {
        let data = self.hub_data(hub);
        let n = data.internal_edges.len();
        if i > 0 {
            Some(i - 1)
        } else {
            self.pgm.nodes[data.loop_node]
                .closed
                .then(|| n.checked_sub(1))
                .flatten()
        }
    }

    /// The data of the hub `hub`. O(1).
    fn hub_data(&self, hub: Id<GNode>) -> &super::hub::HubData {
        self.g_nodes[hub].pgm_hub.as_deref().expect("a hub g node has its data")
    }

    /// The data of the hub `hub`, to change it. O(1).
    fn hub_data_mut(&mut self, hub: Id<GNode>) -> &mut super::hub::HubData {
        self.g_nodes[hub]
            .pgm_hub
            .as_deref_mut()
            .expect("a hub g node has its data")
    }

    /// `DCM2_pgm_loop_hub_g_node::get_internal_edge_of_gnode(g, &position)` (0x82e1b0): the first internal edge whose
    /// start, curve, or end (in this order of the tests) is `g`. O(e).
    fn internal_edge_of(&self, hub: Id<GNode>, g: Id<GNode>) -> Option<(usize, EdgePosition)> {
        self.hub_data(hub).internal_edges.iter().enumerate().find_map(|(i, e)| {
            if e.start == Some(g) {
                Some((i, EdgePosition::Start))
            } else if e.curve == Some(g) {
                Some((i, EdgePosition::Curve))
            } else if e.end == Some(g) {
                Some((i, EdgePosition::End))
            } else {
                None
            }
        })
    }

    /// `DCM2_g_node::stack_pgm_hub_gnodes(stack, active)` (0x5f57b0) of `g`: the hub of each spoke of `g` (the
    /// active bonds only with `active`), from the head. Empty with no hubs in the partition of `g`, and for a hub.
    /// O(b).
    fn pgm_hub_gnodes(&self, g: Id<GNode>, active: bool) -> Vec<Id<GNode>> {
        if self.partitions[self.partition_of(g)].global_data.loop_hubs == 0
            || self.geometry(g).kind == GeometryKind::PGM_LOOP_HUB_NODE
        {
            return Vec::new();
        }
        nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds)
            .into_iter()
            .filter(|&h| !active || !self.bonds[h].passive)
            .filter(|&h| self.is_pgm_spoke(self.bonds[h].d_node))
            .map(|h| self.other_node(h))
            .filter(|&o| self.geometry(o).kind == GeometryKind::PGM_LOOP_HUB_NODE)
            .collect()
    }

    /// The dependees that `set_flag_on_dependees(F, false)` (slot 128, the node data part 0x795ff0) flags for `g`:
    /// for the types 4 thru 6, the second g node of each dependence d node (the types 15 and 24) whose first g node is
    /// `g`, from the head. Nothing for the other types. O(b).
    fn flagged_dependees(&self, g: Id<GNode>, flag: &mut HashSet<Id<GNode>>) {
        if !matches!(self.geometry(g).kind.0, 4..=6) {
            return;
        }
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let d = self.bonds[h].d_node;
            if !matches!(self.d_nodes[d].kind.0, 15 | 24) {
                continue;
            }
            let [h1, h2] = self.d_nodes[d].bonds;
            if self.bonds[h1].g_node == g {
                flag.insert(self.bonds[h2].g_node);
            }
        }
    }

    /// `DCM2_g_node::resolvable_as_rim_gnode()` (0x901890) of the rim node `g`: `true` if the hub can move `g`. O(b)
    /// in the bonds.
    ///
    /// 1. More than one hub on an active spoke, a fixed or frozen node (+140 ≤ 1), a member of a set, or an offset
    ///    curve gives `false`. The hub of the centroid point of a centroid gives `false`.
    /// 2. The two neighbours on the internal edge: for the start, the curve of the edge before and of the edge (and
    ///    the end of the edge before, if it is not `g`); for the end, the curve of the edge and of the edge after (and
    ///    the start of the edge after); for the curve, its start and its end. For a point, the dependees of the two
    ///    neighbour curves get a flag ([`Self::flagged_dependees`]).
    /// 3. Each active bond: a spoke (60, 81) passes. A COINCIDENT (6), an IDENTICAL (8), and the type 46 pass only to
    ///    a neighbour or to a flagged node. A dependence (15) whose dependee is `g` fails, another one marks the node.
    ///    Each other type fails.
    /// 4. An r bond (+176) gives `false`.
    ///
    /// # Panics
    ///
    /// For a node with no hub and with no internal edge (the original reads a null pointer), and for a marked
    /// dependence: the `stack_all_dependees` test (0x901890, decompiled lines 249 thru 316) has no port.
    fn resolvable_as_rim_gnode(&self, g: Id<GNode>) -> bool {
        let hubs = self.pgm_hub_gnodes(g, true);
        // The test of +140 is unsigned: the states 0 (fixed) and 1 (frozen).
        if hubs.len() > 1 || matches!(self.g_nodes[g].fixed.0, 0 | 1) {
            return false;
        }
        if self.my_set(g).is_some() || matches!(self.geometry(g).kind.0, 18..=21) {
            return false;
        }
        let Some(&hub) = hubs.first() else {
            not_ported("resolvable_as_rim_gnode of a rim node with no active spoke", 0x90_1890);
        };
        if let super::loops::LoopKind::Centroid(point) = self.pgm.nodes[self.hub_data(hub).loop_node].kind
            && self.hub_data(hub).centroid
            && point == g
        {
            return false;
        }
        let Some((i, position)) = self.internal_edge_of(hub, g) else {
            not_ported("resolvable_as_rim_gnode of a rim node with no internal edge", 0x90_1890);
        };
        let edges = &self.hub_data(hub).internal_edges;
        let edge = edges[i];
        let (mut other, first, second) = (None, None::<Id<GNode>>, None::<Id<GNode>>);
        let (first, second) = match position {
            EdgePosition::Start => match self.hub_edge_prev(hub, i) {
                Some(j) => {
                    let before = edges[j];
                    if before.end != Some(g) {
                        other = before.end;
                    }
                    (before.curve, edge.curve)
                }
                None => (first, edge.curve),
            },
            EdgePosition::End => match self.hub_edge_next(hub, i) {
                Some(j) => {
                    let after = edges[j];
                    if after.start != Some(g) {
                        other = after.start;
                    }
                    (edge.curve, after.curve)
                }
                None => (edge.curve, second),
            },
            EdgePosition::Curve => (edge.start, edge.end),
        };
        let mut flag = HashSet::new();
        if position != EdgePosition::Curve {
            for x in [first, second].into_iter().flatten() {
                self.flagged_dependees(x, &mut flag);
            }
        }
        let mut dependence = false;
        for h in self.active_bonds(g) {
            if self.bonds[h].passive {
                continue;
            }
            let d = self.bonds[h].d_node;
            match self.d_nodes[d].kind.0 {
                15 => {
                    if self.d_dependee(d) == Some(g) {
                        return false;
                    }
                    dependence = true;
                }
                60 | 81 => {}
                6 | 8 | 46 => {
                    let o = Some(self.other_node(h));
                    if o != first && o != second && o != other && !o.is_some_and(|o| flag.contains(&o)) {
                        return false;
                    }
                }
                _ => return false,
            }
        }
        let radius = self.g_nodes[g]
            .radius_bonds
            .is_some_and(|list| !self.radius_bond_lists[list].is_empty());
        if radius {
            return false;
        }
        if dependence {
            not_ported(
                "the stack_all_dependees test of resolvable_as_rim_gnode with a dependence d node",
                0x90_1890,
            );
        }
        true
    }

    /// `DCM2_pgm_loop_hub_g_node::determine_computing_gnodes()` (0x83f2a0) of the hub `hub`. O(e·b).
    ///
    /// The three stacks become empty. Each start, end, and curve of the internal edges (in this order), the first
    /// time that the walk finds it, goes to the computing stack (+648) if [`Self::resolvable_as_rim_gnode`] gives
    /// `true`, else to the supporting stack (+656). Then `determine_computing_dnodes` (0x83deb0): for each computing
    /// node, then each supporting node (each stack from the top), each bond from the head that is not passive with a
    /// passive pair, and whose other g node is a computing node, puts its d node into the stack +664 one time.
    ///
    /// # Panics
    ///
    /// For a regenerated parametric curve: its `stack_all_dependees` has no port.
    pub(crate) fn determine_computing_gnodes(&mut self, hub: Id<GNode>) {
        let edges = self.hub_data(hub).internal_edges.clone();
        let mut seen: HashSet<Id<GNode>> = HashSet::new();
        let (mut computing, mut supporting) = (Vec::new(), Vec::new());
        for edge in &edges {
            for (x, curve) in [(edge.start, false), (edge.end, false), (edge.curve, true)] {
                let Some(x) = x else {
                    continue;
                };
                if !seen.insert(x) {
                    continue;
                }
                if self.resolvable_as_rim_gnode(x) {
                    computing.push(x);
                } else {
                    supporting.push(x);
                }
                if curve && self.a_regenerated_parametric(x, false) {
                    not_ported(
                        "stack_all_dependees of a regenerated parametric curve in determine_computing_gnodes",
                        0x83_f2a0,
                    );
                }
            }
        }
        let computing_set: HashSet<Id<GNode>> = computing.iter().copied().collect();
        let mut flagged: HashSet<Id<DNode>> = HashSet::new();
        let mut computing_d = Vec::new();
        for &g in computing.iter().rev().chain(supporting.iter().rev()) {
            for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
                let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
                if self.bonds[h].passive && self.bonds[pair].passive {
                    continue;
                }
                let d = self.bonds[h].d_node;
                if computing_set.contains(&self.bonds[pair].g_node) && flagged.insert(d) {
                    computing_d.push(d);
                }
            }
        }
        let data = self.hub_data_mut(hub);
        data.computing = computing;
        data.supporting = supporting;
        data.computing_d = computing_d;
    }

    /// The three stacks become empty and the case is `case`. O(1).
    fn clear_hub_stacks(&mut self, hub: Id<GNode>, case: i32) {
        let data = self.hub_data_mut(hub);
        data.computing.clear();
        data.supporting.clear();
        data.computing_d.clear();
        data.case = case;
    }

    /// Slot 165 (`resolvable`) of a hub: `DCM2_pgm_loop_hub_g_node::resolvable` (0x83fe10) or
    /// `DCM2_pgm_centroid_hub_g_node::resolvable` (0x840080). The result is the code. O(e·b).
    ///
    /// A centroid counts its active spokes of the type 81. None: the stacks become empty, the case is 1, and the code
    /// is 4. One: [`Self::determine_computing_gnodes`] and `translation_resolvable` (0x83cd90); a `true` needs the
    /// dependee solve of the computing g nodes. More than one gives 0.
    ///
    /// A loop hub with a passive r bond at the head of its r bond list (+176, a variable) has the case 1 and the code
    /// 4. Else [`Self::determine_computing_gnodes`], then the isotropic test.
    ///
    /// # Panics
    ///
    /// At `DCM2_dependee_solver::initialise(stack, stack)` (0x35a270) of a centroid, and at
    /// `isotropically_resolvable` (0x834000) of a loop hub.
    pub(crate) fn hub_resolvable(&mut self, hub: Id<GNode>) -> i32 {
        if self.hub_data(hub).centroid {
            let spokes = self
                .active_bonds(hub)
                .into_iter()
                .filter(|&h| self.d_nodes[self.bonds[h].d_node].kind == ConstraintKind::PGM_CENTROID_SPOKE)
                .count();
            return match spokes {
                0 => {
                    self.clear_hub_stacks(hub, 1);
                    4
                }
                1 => {
                    self.determine_computing_gnodes(hub);
                    if !self.translation_resolvable(hub) {
                        return 0;
                    }
                    not_ported(
                        "DCM2_dependee_solver::initialise(stack, stack) of the computing g nodes of a centroid hub \
                         (DCM2_pgm_centroid_hub_g_node::resolvable 0x840080)",
                        0x35_a270,
                    );
                }
                _ => 0,
            };
        }
        let passive_radius = self.g_nodes[hub]
            .radius_bonds
            .and_then(|list| self.radius_bond_lists[list].head())
            .is_some_and(|h| self.radius_bonds[h].passive);
        if passive_radius {
            self.clear_hub_stacks(hub, 1);
            return 4;
        }
        self.determine_computing_gnodes(hub);
        not_ported(
            "DCM2_pgm_loop_hub_g_node::isotropically_resolvable (DCM2_pgm_loop_hub_g_node::resolvable 0x83fe10)",
            0x83_4000,
        );
    }

    /// The PGM hub step of `resolve_more` (0x64a0a0, decompiled lines 299 thru 342): with hubs in the global data of
    /// `p` (+120), each hub of the unresolved list, from the head, whose slot 165 gives 4 gets
    /// `calculate_and_set_s_index` (0x8368c0). The result is the first hub whose s index is more than the best s
    /// index before it plus the angular resolution (the start is −9e99). O(h·e·b).
    pub(crate) fn best_resolvable_pgm_hub(
        &mut self,
        p: crate::model::arena::Id<crate::system::Partition>,
    ) -> Option<Id<GNode>> {
        if self.partitions[p].global_data.loop_hubs == 0 {
            return None;
        }
        let tol = self.globals.resolutions.angular;
        let mut best: Option<Id<GNode>> = None;
        let mut best_s = -9.0e99;
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unresolved) {
            if self.geometry(g).kind != GeometryKind::PGM_LOOP_HUB_NODE || self.hub_resolvable(g) != 4 {
                continue;
            }
            self.calculate_and_set_s_index(g);
            let s = self.g_nodes[g].s_index;
            // `cmpge` of (best + E) and s, then `blendv`: the best changes only for s > best + E.
            if s > best_s + tol {
                best = Some(g);
                best_s = s;
            }
        }
        best
    }

    /// `DCM2_pgm_loop_hub_g_node::calculate_and_set_s_index()` (0x8368c0): with no computing and no supporting g
    /// node, `set_s_index_by_value(9e99)`. O(1).
    ///
    /// # Panics
    ///
    /// With computing or supporting g nodes: `stack_unique_rim_gnodes` (0x836160) has no port.
    fn calculate_and_set_s_index(&mut self, hub: Id<GNode>) {
        let data = self.hub_data(hub);
        if !data.computing.is_empty() || !data.supporting.is_empty() {
            not_ported(
                "DCM2_pgm_loop_hub_g_node::stack_unique_rim_gnodes in calculate_and_set_s_index (0x8368c0)",
                0x83_6160,
            );
        }
        self.set_s_index_by_value(hub, 9.0e99);
    }

    /// `DCM2_pgm_centroid_hub_g_node::translation_resolvable()` (0x83cd90) of the hub `hub`. O(s·b) in the
    /// supporting nodes and their bonds.
    ///
    /// The start, the end, and the curve of each internal edge get a flag. Then each supporting node from the top of
    /// the stack: a fixed node (+140 is 0) or a member of a set gives `false`. Each active bond from the head: a spoke
    /// of the type 60 to the hub passes; the types 0, 2, 6, 7, 15, and 46 pass to a flagged node; the types 1, 4, 5,
    /// and 12 pass; each other bond gives `false`.
    fn translation_resolvable(&self, hub: Id<GNode>) -> bool {
        let data = self.hub_data(hub);
        let rim: HashSet<Id<GNode>> = data
            .internal_edges
            .iter()
            .flat_map(|e| [e.start, e.end, e.curve])
            .flatten()
            .collect();
        for &g in data.supporting.iter().rev() {
            if self.g_nodes[g].fixed == FixedState::FIXED || self.my_set(g).is_some() {
                return false;
            }
            for h in self.active_bonds(g) {
                let other = self.other_node(h);
                let kind = self.d_nodes[self.bonds[h].d_node].kind.0;
                if other == hub && kind == ConstraintKind::PGM_LOOP_SPOKE.0 {
                    continue;
                }
                match kind {
                    0 | 2 | 6 | 7 | 15 | 46 => {
                        if !rim.contains(&other) {
                            return false;
                        }
                    }
                    1 | 4 | 5 | 12 => {}
                    _ => return false,
                }
            }
        }
        true
    }

    /// Slot 174 (`resolve`) of a hub: `DCM2_pgm_loop_hub_g_node::resolve(R, U, D)` (0x83cc20). +576 = 1 during the
    /// call. Each computing g node gets its own slot 174, then the root −1 and slot 75; then the base
    /// `DCM2_g_node::resolve` of the hub ([`Self::resolve_node`], which reads +576). O(n) in the bonds.
    ///
    /// # Panics
    ///
    /// For a computing g node: the resolve of the computing g nodes has no port.
    pub(crate) fn hub_resolve(
        &mut self,
        p: crate::model::arena::Id<crate::system::Partition>,
        hub: Id<GNode>,
        unknown: Id<NodeList<GNode>>,
    ) -> bool {
        self.hub_data_mut(hub).resolved = true;
        if !self.hub_data(hub).computing.is_empty() {
            not_ported(
                "the resolve of the computing g nodes in DCM2_pgm_loop_hub_g_node::resolve",
                0x83_cc20,
            );
        }
        let result = self.resolve_node(p, hub, unknown);
        self.hub_data_mut(hub).resolved = false;
        result
    }

    /// Slot 185 (`compute`) of a hub: `DCM2_pgm_loop_hub_g_node::compute(args)` (0x840fb0). The case 1 gives the
    /// status 13 (slot 29) and `true`, and the case 4 gives `true`. O(1).
    ///
    /// # Panics
    ///
    /// For the cases 2 (`isotropic_compute` 0x83e800), 3 (`anisotropic_compute` 0x8409b0), and 5
    /// (`translation_compute` 0x83eed0), and for another case (the worst t status 0).
    pub(crate) fn hub_compute(&mut self, hub: Id<GNode>) -> bool {
        match self.hub_data(hub).case {
            1 => {
                self.set_g_status(hub, UNDER_DEF);
                true
            }
            4 => true,
            2 => not_ported("DCM2_pgm_loop_hub_g_node::isotropic_compute", 0x83_e800),
            3 => not_ported("DCM2_pgm_loop_hub_g_node::anisotropic_compute", 0x84_09b0),
            5 => not_ported("DCM2_pgm_centroid_hub_g_node::translation_compute", 0x83_eed0),
            _ => not_ported(
                "DCM2_pgm_loop_hub_g_node::compute of a case with no compute (the worst t status 0)",
                0x84_0fb0,
            ),
        }
    }
}
