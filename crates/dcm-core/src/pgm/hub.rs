//! The hub g node and the spoke d nodes of a PGM loop dimension: `DCM2_pgm_loop_hub_g_node` (0x2a8 bytes, vtable
//! 0xe09ad0), its subclass `DCM2_pgm_centroid_hub_g_node` (vtable 0xe0a680), and `DCM2_pgm_loop_spoke_d_node` (0x138
//! bytes, vtable 0xe0b248).
//!
//! # The original
//!
//! `DCM2_pgm_loop_d_node::construct` (0x82b230) makes one hub for each loop dimension in the pre-process of each
//! solve (`process_pgm_loop_dimensions`, 0x82b960). The hub is a g node of the type 24 (`PGM_LOOP_HUB_NODE`) with a
//! `DCM2_geometry_base` and no freedoms, at the head of the unknown list. A spoke is a d node of the type 60
//! (`PGM_LOOP_SPOKE`) or 81 (`PGM_CENTROID_SPOKE`) in the system dimension list, with its first bond on the hub and its
//! second bond on one g node of the loop: a "rim" g node (the start point, the curve, and the end point of each edge),
//! or the point of a centroid. Thus the hub is a star of the rim, and the resolve sees one g node that constrains all
//! the rim g nodes with one row (two rows for a centroid: `n_rows`, slot 369).
//!
//! The hub overrides these slots of `DCM2_g_node`, and the solve reaches them through the plain node dispatch:
//!
//! | Slot | Function | Address |
//! |---|---|---|
//! | 21 | `erase` | 0x83a160 |
//! | 71 | `set_uncomputed_statuses` | 0x83cb50 |
//! | 165 | `resolvable` (centroid 0x840080) | 0x83fe10 |
//! | 174 | `resolve` | 0x83cc20 |
//! | 177, 178 | `move_now_resolvable_to_unknown_list`, `mark_resolved` | 0x82bb70, 0x82bb60 |
//! | 185 | `compute` | 0x840fb0 |
//! | 219 | `lc_stack_immediate_supports` (centroid 0x82c070) | 0x82bf20 |
//! | 223 | `last_chance_allowed` | 0x83cb90 |
//! | 260 | `resolve_numerically` | 0x83cd80 |
//! | 367 thru 371 | `translation_compute`, `calculate_current_value`, `n_rows`, `is_centroid`, `get_centroid_point` | 0x841320 thru 0x841360 |
//!
//! The resolve of a hub (`resolvable`) asks two tests of its rim: `isotropically_resolvable` (0x834000), which
//! scales the rim about one centre, and `anisotropically_resolvable` (0x835320), which scales one edge chain along one
//! direction. Their computes (`isotropic_compute` 0x83e800, `anisotropic_compute` 0x8409b0) solve the value of the
//! loop dimension in one variable with `calculate_current_value` (0x838a20, for each edge
//! `calculate_current_value_for_edge` 0x8373e0), which integrates along the edges (the line integrals of
//! `DCM2_line_integral_computer`, one function for each edge kind: refer to [`super::integrals`]). A rim with no such test goes into a subdiagram: the Newton loop has one
//! `DCM2_pgm_loop_dimension_row` (constructor 0x6ddd20) for the hub, with `write_residual` (0x71e720) and
//! `write_derivative` (0x718620). The status of the loop dimension goes to the application with slot 50 of the profile
//! manager (`pgm.50`) before its `d_status`.
//!
//! Each hub also has a `DCM2_dependee_solver` (g node +368, `initialise_dependee_solver` 0x35a660): a copy of the rim
//! curves and of their coincident end points in the second partition of `DCM2_ds_data` (partition +3256). It finds
//! how the end points move when a curve moves. `copy_graph` (0x3591a0) gives `false` when no rim curve has two
//! coincident rim points, and then the hub has no solver.
//!
//! # The port
//!
//! - The hub is a [`GNode`] with [`HubData`] in [`GNode::pgm_hub`], as the other g node subclasses of the port. Its
//!   geometry is an internal [`Geometry`] of the type 24. The loop node keeps the hub in
//!   [`super::loops::HighLevelD::hub`].
//! - A spoke is a plain [`crate::system::nodes::DNode`] of the kind 60 or 81: the class adds only `satisfied`,
//!   `scale_invariant`, and `a_pgm_loop_spoke_d_node` ([`System::is_pgm_spoke`]).
//! - The slots of the table above get their ports in the dispatch of the resolve and of the compute. A slot with no
//!   port stops with [`super::not_ported`] and its address.
//! - The dependee solver of the hub (+368) is a [`crate::system::dependee_solver::DependeeSolver`]: refer to that
//!   module.

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::loops::{Edge, HighLevelD, LoopKind};
use super::not_ported;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, move_to_list, nodes_of};
use crate::system::System;
use crate::system::nodes::{DNode, GNode, Geometry};

/// The data of a hub g node: the fields of `DCM2_pgm_loop_hub_g_node` after its `DCM2_g_node` part.
///
/// The constructor (0x82caa0) also makes two edge arrays of 7 edges (+560, +568), three edge chain vectors (+608,
/// +616, +624), three stacks (+648, +656, +664), and the array of the anisotropic dependee solvers (+632). They
/// get their content in the resolve, thus the port keeps them with the ports of their writers.
#[derive(Clone, Debug)]
pub struct HubData {
    /// The loop dimension (+528)
    pub loop_node: Id<HighLevelD>,
    /// `true` for a `DCM2_pgm_centroid_hub_g_node` (the vtable 0xe0a680 of `DCM2_pgm_loop_centroid_d_node::
    /// construct_hub`, 0x828ac0)
    pub centroid: bool,
    /// The byte +576: the hub is resolved. The constructor writes 0, and `resolve` (0x83cc20) writes it. A rim node
    /// with an active spoke to a hub that is not resolved is not resolvable (refer to
    /// [`System::actively_constrained_by_hub_node`])
    pub resolved: bool,
    /// The internal edges (+560): the edges of the loop with the graph replacement nodes. `store_hub_gnode_data`
    /// (0x839a90) writes them. Refer to [`super::hub_resolve`]
    pub internal_edges: Vec<Edge>,
    /// The external edges (+568): the edges of the loop with the copies of the dependee solver (+368)
    pub external_edges: Vec<Edge>,
    /// The byte +553: `store_hub_gnode_data` writes 0 at its start and 1 at its end
    pub edges_stored: bool,
    /// The computing g nodes (the stack +648), in the sequence of the pushes
    pub computing: Vec<Id<GNode>>,
    /// The other rim g nodes (the stack +656), in the sequence of the pushes
    pub supporting: Vec<Id<GNode>>,
    /// The d nodes between the computing g nodes and the rim (the stack +664), in the sequence of the pushes
    pub computing_d: Vec<Id<crate::system::nodes::DNode>>,
    /// The compute case (+640): 1 nothing to compute, 2 isotropic, 3 anisotropic, 4 numeric, 5 translation
    pub case: i32,
    /// The dependee solver of the computing g nodes (+672): `resolvable` (0x83fe10) makes it
    pub solver: Option<Id<crate::system::dependee_solver::DependeeSolver>>,
    /// The fixed point at the centre of the isotropic scale (+584): `isotropically_resolvable` (0x834000) writes it
    pub centre_point: Option<Id<GNode>>,
    /// The fixed lines through the centre of the isotropic scale (+592, +600): one line, or two lines whose
    /// intersection is the centre
    pub centre_lines: [Option<Id<GNode>>; 2],
    /// The edge chains of the anisotropic compute (+608): (first, last) indices of the internal edges.
    /// `anisotropically_resolvable` (0x835320) writes the three chain vectors
    pub compute_chains: Vec<(usize, usize)>,
    /// The edge chains that can scale along one direction (+616)
    pub scale_chains: Vec<(usize, usize)>,
    /// The edge chains at the two ends of an open loop (+624)
    pub end_chains: Vec<(usize, usize)>,
    /// The dependee solvers of the compute chains (+632), in the sequence of the appends
    pub chain_solvers: Vec<Id<crate::system::dependee_solver::DependeeSolver>>,
    /// The average position of the rim (+536): `calculate_current_value` (0x838a20) of an area writes it, and the
    /// area of each edge is about it
    pub average: d3u::geom::Vec2,
}

impl<F: Application> System<F> {
    /// `DCM2_pgm_loop_d_node::construct(unknown_list, system_dimension_list, system_radius_list)` (0x82b230) of the
    /// loop node `h` in the main partition. O(e²) in the rim g nodes (the flag test of the port is a search).
    ///
    /// 1. Slot 334 (`construct_hub`, 0x828b10, or 0x828ac0 for a centroid): [`Self::construct_hub`]. +384 = the hub.
    /// 2. Slot 194 of the hub (`DCM2_g_node::initialise`, 0x5fa9b0), then the count +120 of the global data
    ///    ([`crate::system::prepare::GlobalData::loop_hubs`]) increases by 1. The initialise counts the type 24 in the
    ///    same counter, thus each hub adds 2.
    /// 3. Slot 337 (`stack_non_rim_spokes`): nothing for a length and an area (0x82ba40). A centroid (0x82b1b0) makes the
    ///    spoke of the type 81 on its point (+408).
    /// 4. For each edge from the first: a spoke of the type 60 on the start point (+16) if it is not null, on the
    ///    curve (+32), and on the end point (+24) if it is not null. A `DCM2_flag` gives each g node one spoke only.
    ///    The centroid point is not flagged, thus a centroid point on the rim gets a second spoke.
    /// 5. With a variable (+400): an r node of the variable. The port has no variable (refer to
    ///    [`HighLevelD::variable`]).
    /// 6. If the hub has no dependee solver (+368): [`Self::initialise_dependee_solver`].
    ///
    /// # Panics
    ///
    /// For an edge with no curve (the original reads the g node of a null pointer), for a variable, and for the stop of
    /// [`Self::initialise_dependee_solver`].
    pub(crate) fn construct_loop(&mut self, h: Id<HighLevelD>) {
        let p = self.main;
        let hub = self.construct_hub(h);
        self.pgm.nodes[h].hub = Some(hub);
        self.initialise_g_node(p, hub);
        self.partitions[p].global_data.loop_hubs += 1;
        let list = self.partitions[p].system_dimensions;
        let node = &self.pgm.nodes[h];
        let (kind, edges) = (node.kind, node.edges.clone());
        if let LoopKind::Centroid(point) = kind {
            self.new_spoke(list, hub, point, true);
        }
        let mut flagged: Vec<Id<GNode>> = Vec::new();
        for edge in edges {
            let Some(curve) = edge.curve else {
                not_ported(
                    "DCM2_pgm_loop_d_node::construct with an edge with no curve (the original reads +32 of a null g \
                     node)",
                    0x82_b230,
                );
            };
            for g in [edge.start, Some(curve), edge.end].into_iter().flatten() {
                if !flagged.contains(&g) {
                    flagged.push(g);
                    self.new_spoke(list, hub, g, false);
                }
            }
        }
        if self.pgm.nodes[h].variable.is_some() {
            not_ported(
                "the r node of the variable of a loop dimension in DCM2_pgm_loop_d_node::construct",
                0x82_b230,
            );
        }
        self.initialise_dependee_solver(hub);
    }

    /// `DCM2_pgm_loop_d_node::construct_hub(unknown_list)` (slot 334, 0x828b10) and the constructor
    /// `DCM2_pgm_loop_hub_g_node(loop, unknown_list, global data, globals)` (0x82caa0) for the loop node `h`. O(1).
    ///
    /// The g node constructor (0x5e4ee0) with no application pointer and the type 24 puts the node at the head of the
    /// unknown list of the main partition. `make_geometry_data` (0x5e4750) gives the types 23 and 24 a
    /// `DCM2_geometry_base` (0x5b3850), which is internal. +528 = the loop node. The centroid (0x828ac0) has the same
    /// constructor and the vtable 0xe0a680.
    fn construct_hub(&mut self, h: Id<HighLevelD>) -> Id<GNode> {
        let mut geometry = Geometry::new(GeometryKind::PGM_LOOP_HUB_NODE, AppPtr::NULL, false);
        geometry.internal = true;
        let bonds = self.bond_lists.insert(NodeList::new());
        let hub = self.insert_g_node(geometry, bonds);
        let unknown = self.partitions[self.main].unknown;
        move_to_list(&mut self.g_nodes, &mut self.g_lists, hub, Some(unknown), None);
        self.g_nodes[hub].pgm_hub = Some(Box::new(HubData {
            loop_node: h,
            centroid: matches!(self.pgm.nodes[h].kind, LoopKind::Centroid(_)),
            resolved: false,
            internal_edges: Vec::new(),
            external_edges: Vec::new(),
            edges_stored: false,
            computing: Vec::new(),
            supporting: Vec::new(),
            computing_d: Vec::new(),
            case: 0,
            solver: None,
            centre_point: None,
            centre_lines: [None, None],
            compute_chains: Vec::new(),
            scale_chains: Vec::new(),
            end_chains: Vec::new(),
            chain_solvers: Vec::new(),
            average: d3u::geom::Vec2::ZERO,
        }));
        hub
    }

    /// `DCM2_pgm_loop_spoke_d_node(hub, g, list, centroid)` (0x841670) and slot 39 (`just_constructed`, 0x412f50).
    /// O(1).
    ///
    /// The d node constructor (0x405980) with no application pointer and no dimension: the type 60 (`PGM_LOOP_SPOKE`),
    /// or 81 (`PGM_CENTROID_SPOKE`) for `centroid`. The first bond goes to the head of the bond list of the hub, the
    /// second bond to the head of the bond list of `g`, and the d node to the head of `list`. Then `make_internal`
    /// (0x3848f0) of the dimension data, and +248 (the rows) = 0. The constructor of the port for this d node is
    /// `new_star_d_node`, which is the plain constructor with no application pointer.
    fn new_spoke(&mut self, list: Id<NodeList<DNode>>, hub: Id<GNode>, g: Id<GNode>, centroid: bool) -> Id<DNode> {
        let kind = if centroid {
            ConstraintKind::PGM_CENTROID_SPOKE
        } else {
            ConstraintKind::PGM_LOOP_SPOKE
        };
        let d = self.new_star_d_node(list, kind, hub, g);
        self.d_nodes[d].data.make_internal();
        self.d_nodes[d].rows = 0;
        self.just_constructed(d);
        d
    }

    /// Slot 79 of a d node (`a_pgm_loop_spoke_d_node`): `true` for a spoke (0x841740), `false` for each other d node
    /// (0x2874a0). In the port, only a spoke has the kind 60 or 81. O(1).
    #[must_use]
    pub fn is_pgm_spoke(&self, d: Id<DNode>) -> bool {
        matches!(
            self.d_nodes[d].kind,
            ConstraintKind::PGM_LOOP_SPOKE | ConstraintKind::PGM_CENTROID_SPOKE
        )
    }

    /// `set_flag_on_dependees(g, flag, stack)` (0x351730) from the hub `hub`: the dependees in the sequence of their
    /// pushes (the index 0 is the bottom of the stack). O(r·b) in the rim g nodes and their bonds.
    ///
    /// For the hub (the type 24), the walk goes over each bond from the head. For a spoke (slot 79 of the d node), the
    /// g node of the other bond is pushed if it is a geometry (no bit of 0xA703800) and not flagged, and a parametric,
    /// a spline, or a conic (the types 4 thru 6) gets the same walk. Then the root of its offset tree (slot 13 of the
    /// node data, [`Self::offset_root`]) is pushed if it is not flagged. A node of the types 4 thru 6 walks its
    /// dependence d nodes (`DCM2_d_node::dependee`, the types 15, 24, 43, and 66) where it is the dependent, in the same
    /// way. Each other node has no dependees.
    pub(crate) fn stack_dependees(&self, hub: Id<GNode>) -> Vec<Id<GNode>> {
        let mut stack = Vec::new();
        self.push_dependees(hub, &mut stack);
        stack
    }

    /// One call of `set_flag_on_dependees` (0x351730) on `g`: refer to [`Self::stack_dependees`]. The stack is also
    /// the flag. O(r·b).
    pub(crate) fn push_dependees(&self, g: Id<GNode>, stack: &mut Vec<Id<GNode>>) {
        let kind = self.geometry(g).kind.0;
        let parametric = |s: &Self, x: Id<GNode>| matches!(s.geometry(x).kind.0, 4..=6);
        let others: Vec<Id<GNode>> = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds)
            .into_iter()
            .filter_map(|h| {
                let d = self.bonds[h].d_node;
                let other = self.bonds[self.bonds[h].pair?].g_node;
                let take = if kind == GeometryKind::PGM_LOOP_HUB_NODE.0 {
                    self.is_pgm_spoke(d)
                } else {
                    matches!(kind, 4..=6) && self.d_dependent(d) == Some(g)
                };
                take.then_some(other)
            })
            .collect();
        for other in others {
            if self.geometry(other).is_not_geometry() || stack.contains(&other) {
                continue;
            }
            stack.push(other);
            if parametric(self, other) {
                self.push_dependees(other, stack);
            }
            let root = self.offset_root(other);
            if !stack.contains(&root) {
                stack.push(root);
                if parametric(self, root) {
                    self.push_dependees(root, stack);
                }
            }
        }
    }

    /// `DCM2_g_node::a_pgm_loop_rim_node()` (0x5f56f0): `true` if a bond of `g` has a spoke d node. O(b) in the bonds.
    ///
    /// The result is `false` at once if the count +120 of the global data of the partition of `g`
    /// ([`crate::system::prepare::GlobalData::loop_hubs`]) is 0, and for a hub. Else each bond from the head: a spoke gives
    /// `true`. With no spoke, the walk goes on with the first offset node of `g` (the head of the list +192, which is
    /// the last add: [`GNode::offsets`]), if the global data of that node has hubs. O(k·b) for k nodes of the walk.
    #[must_use]
    pub fn a_pgm_loop_rim_node(&self, g: Id<GNode>) -> bool {
        let has_hubs = |s: &Self, x: Id<GNode>| s.has_loop_hubs(x);
        if !has_hubs(self, g) {
            return false;
        }
        let mut node = g;
        loop {
            if self.geometry(node).kind == GeometryKind::PGM_LOOP_HUB_NODE {
                return false;
            }
            let spoke = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[node].bonds)
                .into_iter()
                .any(|h| self.is_pgm_spoke(self.bonds[h].d_node));
            if spoke {
                return true;
            }
            match self.g_nodes[node].offsets.last() {
                Some(&next) if has_hubs(self, next) => node = next,
                _ => return false,
            }
        }
    }

    /// The test of the count +120 of the global data of `g` (node +56): `true` if the partition of `g` counts hubs
    /// ([`crate::system::prepare::GlobalData::loop_hubs`]). The port has no link from a node to its global data:
    /// with no hub in each partition the result is `false` before the search of the partition, thus also for a
    /// temporary node in no list of a partition. O(p) in the partitions.
    fn has_loop_hubs(&self, g: Id<GNode>) -> bool {
        self.partitions.iter().any(|(_, q)| q.global_data.loop_hubs != 0)
            && self.partitions[self.partition_of(g)].global_data.loop_hubs != 0
    }

    /// `DCM2_g_node_util::actively_constrained_by_hub_but_not_centroid(g, &centroid)` (0x60ae60): the pair (result,
    /// centroid). O(b) in the bonds.
    ///
    /// With no hubs in the global data of the partition of `g`, the pair is (`false`, `false`). Else the walk goes over
    /// the bonds from the head, and it passes the passive bonds (+52). A spoke of the type 81 sets `centroid`. A spoke
    /// of another type whose hub (slot 147, `cast_pgm_loop_hub_g_node`) is not resolved (the byte +576) gives the
    /// result `true` at once.
    #[must_use]
    pub fn actively_constrained_by_hub_but_not_centroid(&self, g: Id<GNode>) -> (bool, bool) {
        if !self.has_loop_hubs(g) {
            return (false, false);
        }
        let mut centroid = false;
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let bond = &self.bonds[h];
            if bond.passive {
                continue;
            }
            let d = bond.d_node;
            if self.d_nodes[d].kind == ConstraintKind::PGM_CENTROID_SPOKE {
                centroid = true;
                continue;
            }
            if self.is_pgm_spoke(d) && self.spoke_hub_unresolved(h) {
                return (true, centroid);
            }
        }
        (false, centroid)
    }

    /// `DCM2_g_node_util::actively_constrained_by_hub_node(g)` (0x60adb0): `true` if an active spoke (of each type) on
    /// `g` has a hub that is not resolved (the byte +576). `false` with no hubs in the global data of the partition of
    /// `g`. O(b) in the bonds.
    #[must_use]
    pub fn actively_constrained_by_hub_node(&self, g: Id<GNode>) -> bool {
        if !self.has_loop_hubs(g) {
            return false;
        }
        nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds)
            .into_iter()
            .any(|h| {
                let bond = &self.bonds[h];
                !bond.passive && self.is_pgm_spoke(bond.d_node) && self.spoke_hub_unresolved(h)
            })
    }

    /// The test of the two functions above for the spoke bond `h` on a rim node: the g node of the other bond (+64) is
    /// a hub (slot 147 is not null) with the byte +576 clear. O(1).
    fn spoke_hub_unresolved(&self, h: Id<crate::system::nodes::Bond>) -> bool {
        self.bonds[h]
            .pair
            .and_then(|pair| self.g_nodes[self.bonds[pair].g_node].pgm_hub.as_deref())
            .is_some_and(|data| !data.resolved)
    }

    /// `DCM2_d_node::dependent()` (0x795270): the g node of the first bond for the types of
    /// [`Self::d_dependee`], else `None`. O(1).
    #[must_use]
    pub fn d_dependent(&self, d: Id<DNode>) -> Option<Id<GNode>> {
        self.d_dependee(d).map(|_| self.bonds[self.d_nodes[d].bonds[0]].g_node)
    }

    /// `found_dependence_loop(g, flag)` (0x60d910) with the flag of `DCM2_g_node_util::found_dependence_loop`
    /// (0x60da30): `true` if a walk from `g` along the dependence d nodes (dependent to dependee) gets to a node of the
    /// walk again. The walk reads the active bonds only (the count +16), and it removes the flag of a node when it
    /// returns from it. O(n·b) in the nodes of the walk.
    pub(crate) fn found_dependence_loop(&self, g: Id<GNode>, path: &mut Vec<Id<GNode>>) -> bool {
        if path.contains(&g) {
            return true;
        }
        path.push(g);
        let active = usize::try_from(self.g_nodes[g].bond_counts.0[0]).unwrap_or(0);
        let found = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds)
            .into_iter()
            .take(active)
            .any(|h| {
                let d = self.bonds[h].d_node;
                self.d_dependent(d) == Some(g)
                    && self
                        .d_dependee(d)
                        .is_some_and(|dependee| self.found_dependence_loop(dependee, path))
            });
        path.pop();
        found
    }

    /// `DCM2_pgm_loop_hub_g_node::erase()` (slot 21, 0x83a160) in the clean up of the nodes. O(1).
    ///
    /// The edge arrays, the edge chain vectors, the stacks, and the dependee solvers (+672 and the array +632) go, and
    /// +384 of the loop node becomes null. Then `DCM2_g_node::erase` (0x5fb5b0): step 2 of `clean_up_nodes` erased the
    /// spokes first, thus the bond list is empty. The geometry is internal, thus no `erased_node` callback occurs.
    ///
    /// # Panics
    ///
    /// If the hub has a bond.
    pub(crate) fn erase_hub_g_node(&mut self, g: Id<GNode>) {
        let list = self.g_nodes[g].bonds;
        assert!(
            self.bond_lists[list].is_empty(),
            "the erase of a PGM loop hub with a bond (0x83a160) has no port (task {})",
            super::TASK
        );
        if let Some(data) = self.g_nodes[g].pgm_hub.as_deref()
            && let Some(node) = self.pgm.nodes.get_mut(data.loop_node)
        {
            node.hub = None;
        }
        // The hub deletes its solver +672 first, and `DCM2_g_node::erase` deletes the dependee solver (+368) after the
        // geometry.
        if let Some(solver) = self.g_nodes[g]
            .pgm_hub
            .as_deref_mut()
            .and_then(|data| data.solver.take())
        {
            self.drop_dependee_solver(solver);
        }
        let chain_solvers = self.g_nodes[g]
            .pgm_hub
            .as_deref_mut()
            .map(|data| std::mem::take(&mut data.chain_solvers))
            .unwrap_or_default();
        for solver in chain_solvers {
            self.drop_dependee_solver(solver);
        }
        if let Some(solver) = self.g_nodes[g].dependee_solver.take() {
            self.drop_dependee_solver(solver);
        }
        move_to_list(&mut self.g_nodes, &mut self.g_lists, g, None, None);
        let node = self.g_nodes.remove(g).expect("the hub is in the arena");
        self.bond_lists.remove(list);
        self.geometries.remove(node.geometry);
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use std::rc::Rc;

    use dcm_types::enums::DType;

    use super::*;
    use crate::pgm::loops::EdgeInput;
    use crate::pgm::{Interface, ProfileManager};
    use crate::system::test_app::{Shape, TestApp};

    /// A profile manager that is not active and gives the application pointer as the frustum pointer.
    struct Inactive;

    impl ProfileManager for Inactive {
        fn evaluate(&self, _: &mut dyn Interface, _: &[Id<GNode>], _: i32) -> i32 {
            unreachable!("the PGM of the test is not active")
        }
        fn re_evaluate(&self, _: &mut dyn Interface, _: &[Id<GNode>], _: i32, _: i32) -> i32 {
            unreachable!("the PGM of the test is not active")
        }
        fn undo_evaluation(&self, _: &mut dyn Interface, _: i32) {
            unreachable!("the PGM of the test is not active")
        }
        fn dynamic_evaluate(
            &self,
            _: &mut dyn Interface,
            _: &[crate::system::drag::Drag],
            _: i32,
            _: i32,
        ) -> (i32, i32) {
            unreachable!("the PGM of the test is not active")
        }
        fn move_and_evaluate(&self, _: &mut dyn Interface, _: &[crate::system::manager::Move], _: i32) -> i32 {
            unreachable!("the PGM of the test is not active")
        }
        fn is_active(&self) -> bool {
            false
        }
        fn d_status(&self, _: i32, _: i32, _: AppPtr) {}
        fn model_satisfied(&self, _: bool, _: bool, _: f64, _: f64) -> (bool, i32) {
            (false, 3)
        }
        fn high_level_satisfied(&self, _: Id<crate::pgm::loops::HighLevelD>, _: f64, _: f64) -> (bool, i32) {
            (true, 3)
        }
        fn frustum_pointer(&self, app: AppPtr) -> AppPtr {
            app
        }
        fn iteration_query(&self) -> i32 {
            0
        }
        fn query(&self, _: usize) -> i32 {
            0
        }
        fn positions_placed(&self, _: bool) {}
        fn current_positions_placed(&self) {}
        fn xmit_pgm_list(&self, _: u32, _: [i32; 4]) -> (bool, [i32; 4]) {
            (true, [-1; 4])
        }
        fn start_pgm_xmit(&self, _: &mut dyn Interface) {}
        fn pgm_version_text(&self, _: i32) -> Option<String> {
            None
        }
        fn end_pgm_xmit(&self) {}
        fn trimmed_loop_value(&self, _: AppPtr, _: i32) -> f64 {
            unreachable!("the loops of the test do not constrain an offset")
        }
        fn journal_options_changed(&self) {}
        fn journal_opened(&self, _: bool, _: bool) {}
        fn journal_started(&self) {}
        fn journal_closing(&self) {}
        fn writes_journal_by_name(&self) -> bool {
            false
        }
        fn writes_journal_by_ptr(&self) -> bool {
            false
        }
        fn manager_deleted(&self) {}
    }

    impl crate::pgm::PgmFrustum for Inactive {
        fn pgm_g_identify(&self, _: AppPtr) -> i32 {
            unreachable!("the test adds no node through the interface")
        }
        fn pgm_point_point(&self, _: AppPtr) -> [f64; 2] {
            unreachable!("the test adds no node through the interface")
        }
        fn pgm_line_point(&self, _: AppPtr) -> [f64; 2] {
            unreachable!("the test adds no node through the interface")
        }
        fn pgm_line_direction(&self, _: AppPtr) -> [f64; 2] {
            unreachable!("the test adds no node through the interface")
        }
        fn pgm_circle_centre(&self, _: AppPtr) -> [f64; 2] {
            unreachable!("the test adds no node through the interface")
        }
        fn pgm_circle_radius(&self, _: AppPtr) -> f64 {
            unreachable!("the test adds no node through the interface")
        }
        fn pgm_transform(&self, _: &[[f64; 3]; 3], _: AppPtr) {
            unreachable!("the test adds no node through the interface")
        }
        fn pgm_g_transform_bias(&self, _: AppPtr) -> i32 {
            unreachable!("the test adds no node through the interface")
        }
        fn pgm_erased_node(&self, _: i32, _: dcm_types::handles::AnyNode, _: AppPtr) {
            unreachable!("the test adds no node through the interface")
        }
        fn pgm_dimension_type(&self, _: AppPtr) -> i32 {
            unreachable!("the test adds no node through the interface")
        }
        fn pgm_dimension_value(&self, _: AppPtr) -> (i32, f64) {
            unreachable!("the test adds no node through the interface")
        }
        fn pgm_dimension_rigid(&self, _: AppPtr) -> Option<i32> {
            unreachable!("the test adds no node through the interface")
        }
        fn pgm_tangent_alignment(&self, _: AppPtr) -> i32 {
            unreachable!("the test adds no node through the interface")
        }
        fn pgm_dimension_alignment(&self, _: usize, _: AppPtr) -> i32 {
            unreachable!("the test adds no node through the interface")
        }
        fn pgm_dimension_half_space(&self, _: usize, _: AppPtr, _: AppPtr, _: AppPtr) -> (Option<i32>, Option<i32>) {
            unreachable!("the test adds no node through the interface")
        }
    }

    /// A system with the geometries `shapes`, the coincidents `pairs` (indices into `shapes`), and a loop length of
    /// one edge from `edge` (the start, the curve, and the end as indices). Return the system, the g nodes, and the
    /// loop node.
    pub(crate) fn loop_system(
        shapes: &[Shape],
        pairs: &[(usize, usize)],
        edge: (Option<usize>, usize, Option<usize>),
    ) -> (System<TestApp>, Vec<Id<GNode>>, Id<HighLevelD>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        for (i, shape) in shapes.iter().enumerate() {
            s.app.shapes.insert(i + 1, *shape);
        }
        let g: Vec<_> = (1..=shapes.len())
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        for (k, &(a, b)) in pairs.iter().enumerate() {
            s.app.dimensions.insert(100 + k, (DType::Coincident, 0.0));
            s.add_d(AppPtr::from_addr(100 + k), g[a], g[b]).expect("a coincident");
        }
        s.app.dimensions.insert(200, (DType::Distance, 10.0));
        s.pgm.register(Rc::new(Inactive));
        let h = s.add_pgm_loop_d(AppPtr::from_addr(200), LoopKind::Length);
        let pick = |i: Option<usize>| i.map(|i| g[i]);
        let input = EdgeInput {
            senses: &[true],
            starts: &[pick(edge.0)],
            ends: &[pick(edge.2)],
            curves: &[Some(g[edge.1])],
            coedges: &[AppPtr::from_addr(300)],
        };
        assert!(s.update_loop_d_gnodes(h, [true, false, false], &input));
        (s, g, h)
    }

    /// The loop node takes the next s node handle after the geometry (measured in the `pgm` seed 1779 through the
    /// NODE_HANDLE of a later node), and slot 130 gives 1 for a node with no coincident on a parametric, 0 for null.
    #[test]
    fn a_loop_node_takes_a_handle() {
        let (mut s, g, h) = loop_system(&[Shape::Circle([0.0, 0.0], 2.0)], &[], (None, 0, None));
        let circle = s.node_handles[&crate::system::delete::g_handle(g[0])];
        assert_eq!(s.node_handles[&crate::system::delete::l_handle(h)], circle + 1);
        assert_eq!(s.globals.handle_counter, circle + 2);
        assert_eq!(s.pgm_update_edge_help_points(Some(g[0])), 1);
        assert_eq!(s.pgm_update_edge_help_points(None), 0);
    }

    #[test]
    fn construct_makes_the_hub_and_one_spoke_for_each_rim_node() {
        let (mut s, g, h) = loop_system(&[Shape::Circle([0.0, 0.0], 2.0)], &[], (None, 0, None));
        s.process_pgm_loop_dimensions();
        let hub = s.pgm.nodes[h].hub.expect("the loop has its hub");
        let p = s.main;
        assert_eq!(s.g_lists[s.partitions[p].unknown].head(), Some(hub));
        assert_eq!(s.geometry(hub).kind, GeometryKind::PGM_LOOP_HUB_NODE);
        assert!(s.geometry(hub).is_not_geometry());
        // The initialise counts the type 24, and `construct` adds 1 again.
        assert_eq!(s.partitions[p].global_data.loop_hubs, 2);
        let spokes = nodes_of(&s.d_nodes, &s.d_lists, s.partitions[p].system_dimensions);
        assert_eq!(spokes.len(), 1);
        let ends = s.d_nodes[spokes[0]].bonds.map(|b| s.bonds[b].g_node);
        assert_eq!(ends, [hub, g[0]]);
        assert!(s.is_pgm_spoke(spokes[0]) && s.d_node_satisfied(spokes[0]));
        assert!(s.a_pgm_loop_rim_node(g[0]) && !s.a_pgm_loop_rim_node(hub));
        assert_eq!(s.actively_constrained_by_hub_but_not_centroid(g[0]), (true, false));
        // A second walk makes no second hub.
        s.process_pgm_loop_dimensions();
        assert_eq!(s.pgm.nodes[h].hub, Some(hub));
        s.clean_up_nodes(p);
        assert_eq!(s.pgm.nodes[h].hub, None);
        assert!(s.g_nodes.get(hub).is_none());
        assert!(nodes_of(&s.d_nodes, &s.d_lists, s.partitions[p].system_dimensions).is_empty());
    }

    /// `DCM2_set_g_node::resolvable` (0x95f4e0) gives 0 for a member on the spoke of a hub that is not resolved
    /// (`actively_constrained_by_hub_but_not_centroid`, 0x60ae60). `gdb` measured the internal rigid set of the spline
    /// of the PGM model of the seed 114: each call gives 0 until the hub resolves.
    #[test]
    fn a_rigid_set_with_a_rim_member_of_an_unresolved_hub_is_not_resolvable() {
        let (mut s, g, _) = loop_system(&[Shape::Circle([0.0, 0.0], 2.0)], &[], (None, 0, None));
        let unknown = s.partitions[s.main].unknown;
        let set = s.new_internal_set(unknown);
        s.add_to_set(g[0], set);
        assert_ne!(s.rigid_set_resolvable(set), 0, "no hub: the free member with no bond");
        s.process_pgm_loop_dimensions();
        assert!(s.actively_constrained_by_hub_node(g[0]));
        assert_eq!(s.rigid_set_resolvable(set), 0);
    }

    /// `check_dl` (0x6f9200) walks the high-level list after the d nodes: slot 51 of the test manager answers `true`
    /// with `DCM_SS_SATISFIED`, which goes onto no stack of the port and keeps the check satisfied.
    #[test]
    fn the_model_check_asks_slot_51_for_a_loop_after_the_d_nodes() {
        use crate::system::model_satisfied::{ModelSatisfiedData, SS_SATISFIED};
        let shapes = [
            Shape::Point([0.0, 0.0]),
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Point([3.0, 0.0]),
        ];
        let (mut s, _, h) = loop_system(&shapes, &[(0, 1), (1, 2)], (Some(0), 1, Some(2)));
        assert_eq!(s.pgm.order, vec![h]);
        let p = s.main;
        let mut data = ModelSatisfiedData::default();
        s.check_model(p, true, 1.0e-8, 1000.0, &mut data);
        assert_eq!(data.satisfied.len(), 2, "the two coincident d nodes");
        assert_eq!(data.result(), SS_SATISFIED);
        assert_eq!(s.model_satisfied(true, 1.0e-8, 1000.0), SS_SATISFIED);
    }

    /// The pgm seed 3628 (`gdb` on `DCM2_io_handled::DCM2_io_handled`, 0x663950): slot 194 of the hub
    /// (`DCM2_g_node::initialise`, 0x5fa9b0) deletes the solver of the construct, and `initialise_dependee_solvers`
    /// (0x727000) of `prepare_for_resolve` makes it again, with new copies and COINCIDENT d nodes that take handles.
    #[test]
    fn the_initialise_deletes_the_dependee_solver_and_the_prepare_makes_it_again() {
        let shapes = [
            Shape::Point([0.0, 0.0]),
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Point([3.0, 0.0]),
        ];
        let (mut s, _, h) = loop_system(&shapes, &[(0, 1), (1, 2)], (Some(0), 1, Some(2)));
        s.process_pgm_loop_dimensions();
        let hub = s.pgm.nodes[h].hub.expect("the loop has its hub");
        let p = s.main;
        s.initialise_g_node(p, hub);
        assert!(s.g_nodes[hub].dependee_solver.is_none());
        let before = s.globals.handle_counter;
        let unknown = s.partitions[p].unknown;
        s.initialise_dependee_solvers(unknown);
        let id = s.g_nodes[hub].dependee_solver.expect("a new dependee solver");
        let copies = nodes_of(&s.g_nodes, &s.g_lists, s.dependee_solvers[id].nodes).len();
        let d_nodes = nodes_of(&s.d_nodes, &s.d_lists, s.dependee_solvers[id].d_nodes).len();
        assert_eq!((copies, d_nodes), (3, 2));
        assert_eq!(s.globals.handle_counter, before.wrapping_add(5));
    }

    #[test]
    fn a_line_with_two_coincident_rim_points_gets_a_dependee_solver() {
        let shapes = [
            Shape::Point([0.0, 0.0]),
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Point([3.0, 0.0]),
        ];
        let (mut s, g, h) = loop_system(&shapes, &[(0, 1), (1, 2)], (Some(0), 1, Some(2)));
        s.process_pgm_loop_dimensions();
        let hub = s.pgm.nodes[h].hub.expect("the loop has its hub");
        let id = s.g_nodes[hub].dependee_solver.expect("the hub has a dependee solver");
        let solver = &s.dependee_solvers[id];
        let masters: Vec<_> = nodes_of(&s.g_nodes, &s.g_lists, solver.nodes)
            .into_iter()
            .map(|c| s.g_nodes[c].ds_master.expect("a copy has its original"))
            .collect();
        // The line resolves first (the index 10). Its two points then have no active bond (the index 0). The list of
        // the solver holds the last resolved node first.
        assert_eq!(masters.len(), 3);
        assert_eq!(masters[2], g[1]);
        assert!(masters[..2].contains(&g[0]) && masters[..2].contains(&g[2]));
        let d_nodes = nodes_of(&s.d_nodes, &s.d_lists, solver.d_nodes);
        assert_eq!(d_nodes.len(), 2);
        assert!(d_nodes.iter().all(|&d| s.d_nodes[d].kind == ConstraintKind::COINCIDENT));
        let p = s.main;
        let ds = s.partitions[p].ds.system.expect("the ds system of the solver");
        assert!(!s.partition_list.contains(&ds));
        assert_eq!(s.partitions[p].ds.copies, 3);
        // The internal edge has the original nodes, and the external edge the copies of the solver.
        s.store_hub_gnode_data(hub);
        let data = s.g_nodes[hub].pgm_hub.as_deref().expect("the hub data");
        let internal = data.internal_edges[0];
        assert_eq!(
            (internal.start, internal.curve, internal.end),
            (Some(g[0]), Some(g[1]), Some(g[2]))
        );
        assert!(internal.start_coincidence.is_some() && internal.end_coincidence.is_some());
        let external = data.external_edges[0];
        let master = |x: Option<Id<GNode>>| x.and_then(|c| s.g_nodes[c].ds_master);
        assert_eq!(master(external.curve), Some(g[1]));
        assert_eq!((master(external.start), master(external.end)), (Some(g[0]), Some(g[2])));
        assert!(data.edges_stored);
        // Each rim node has only its spoke and the coincidences of the edge: the hub can move each one.
        s.determine_computing_gnodes(hub);
        let data = s.g_nodes[hub].pgm_hub.as_deref().expect("the hub data");
        assert_eq!(data.computing, [g[0], g[2], g[1]]);
        assert!(data.supporting.is_empty());
        assert_eq!(data.computing_d.len(), 2);
        // The clean up erases the hub, its solver, and the ds system.
        s.clean_up_nodes(p);
        assert!(s.dependee_solvers.get(id).is_none());
        assert!(s.partitions[p].ds.system.is_none() && s.partitions.get(ds).is_none());
        assert_eq!(s.partitions[p].ds.copies, 0);
    }

    #[test]
    fn a_line_with_one_coincident_rim_point_has_no_dependee_solver() {
        let shapes = [
            Shape::Point([0.0, 0.0]),
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Point([3.0, 0.0]),
        ];
        let (mut s, _, h) = loop_system(&shapes, &[(0, 1)], (Some(0), 1, Some(2)));
        s.process_pgm_loop_dimensions();
        let hub = s.pgm.nodes[h].hub.expect("the loop has its hub");
        let spokes = nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[hub].bonds);
        assert_eq!(spokes.len(), 3);
        // `copy_graph` finds no curve with two coincident points: the solver and the ds system go again.
        assert!(s.g_nodes[hub].dependee_solver.is_none());
        assert!(s.partitions[s.main].ds.system.is_none());
        assert!(s.dependee_solvers.is_empty());
    }
}
