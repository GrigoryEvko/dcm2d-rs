//! The scalable g node of `DCM2_scalable` (0x95b740): `DCM2_d_scalable_g_node` (0x238 bytes, vtable 0xdb1c98, the
//! constructor 0x360940) and the `perform` of a scalable search (`DCM2_scalable_search::perform`, 0x95b360).
//!
//! # The node
//!
//! A scalable search finds a subdiagram of free nodes that has exactly one dimension that is not scale invariant: the
//! scale d node. The subdiagram is the walk from the start node of the search. `perform` makes a g node of the type 23
//! (`NOT_GEOMETRY`) for it, at the head of the resolved list, with the next sequence number of the plan. The resolve of
//! the scale d node (`DCM2_d_node::resolve`, d node slot 250) makes its two bonds passive. Thus the resolve of the
//! subdiagram continues with no scale dimension, and the members of the subdiagram go into the plan before the node.
//!
//! The compute of the plan computes the members first, at the scale of their present positions. Then the compute of
//! the node (`DCM2_scalable_g_node::compute`, 0x360a60) scales each member about an origin, so that the measured value
//! of the scale d node becomes its solved value.
//!
//! # The fields
//!
//! The byte +536 and the node +528 come from the byte +40 and the qword +48 of the search. The searches of the port
//! have the byte +40 clear, and no function of the port writes +48, thus the two are false and null. The 2D pattern
//! node +560 comes from +120 of the search, which `d_hit` writes only for a linear pattern node with a 2D pattern node
//! (a stop of the port). Thus `scaling` always takes the midpoint of the two ends of the scale d node as the origin,
//! and the port keeps only the start node (+544) and the scale d node (+552).
//!
//! # The walks
//!
//! The constructor and the compute use `DCM2_g_node_util::all_connected(start, data, null, true, true)` (0x60cc00):
//! the recursive walk of `DCM2_depth_first_recursive_search::next` (0x26b490) with `DCM2_g_node_data::all_connected`
//! (0x5df9b0). The constructor gives a `DCM2_scalable_set_computing_object` (vtable 0xd8b650), and the compute gives a
//! `DCM2_scale_data` (vtable 0xd8b478).

use std::collections::HashSet;

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::Search;
use crate::compute::ComputeArgs;
use crate::construct::circle_centre::then_offset_1;
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::{NodeList, move_to_list, nodes_of};
use crate::model::transform::Transform2d;
use crate::system::nodes::{Bond, DNode, GNode, Geometry};
use crate::system::{Partition, System};

/// The internal status 11 (`RESOLVED`).
const RESOLVED: i32 = 11;
/// The internal status 13 (`UNDER_DEF`) that `restore_graph` gives to a node with the status 11.
const UNDER_DEF: i32 = 13;
/// The type bits of the nodes that are not geometry (`DCM2_scale_data::g_hit` does not scale them).
const NOT_GEOMETRY_BITS: u32 = 0x0A70_3800;
/// The bit of +296 of a d node for the fixed parameter bonds (`prune_fixed_parameter_bonds`).
const D_FIXED_PARAMETER: u32 = 0x20;
/// The bit of +296 of a d node for the equal parameter bonds (`prune_equal_parameter_bonds`, 0x4078c0).
const D_EQUAL_PARAMETER: u32 = 0x40;

/// Panic for a branch of the scalable g node that the port does not have.
fn not_ported(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) comes with task {task}")
}

/// The data of a `DCM2_d_scalable_g_node`.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct ScalableData {
    /// The start node of the search (+544): the walks of the node start at it
    pub start: Id<GNode>,
    /// The scale d node (+552): `scalable_bond` (slot 371, 0x35c950) gives it
    pub d_node: Id<DNode>,
}

impl<F: Application> System<F> {
    /// `DCM2_scalable_search::perform(start, R, U, ds)` (0x95b360) after a `progress` of 1. O(n + b) in the nodes and
    /// the bonds of the walk from `start`.
    ///
    /// With one counted d node (+112 is 1), the d branch:
    ///
    /// 1. The constructor of the node ([`Self::make_d_scalable_node`]) at the head of the resolved list R (+72).
    /// 2. The node gets the next sequence number of the plan (+2524) at +320.
    /// 3. `DCM2_d_node::resolve(U)` (d node slot 250, [`Self::d_node_resolve`]) of the scale d node, with the unknown
    ///    list U (+56).
    /// 4. The g node of the first bond (+120) and then the g node of its pair go to the head of the list `ds` (slot
    ///    20, `move_to_list(ds, null)`). Thus the second end is at the head.
    ///
    /// The result is always `true`.
    ///
    /// # Panics
    ///
    /// For a search with an r node (`DCM2_r_scalable_g_node`, 0x360760, task N.3), and where the steps panic.
    pub(super) fn scalable_perform(
        &mut self,
        p: Id<Partition>,
        search: &Search,
        start: Id<GNode>,
        ds: Id<NodeList<GNode>>,
    ) -> bool {
        let (true, Some(d)) = (search.d_count == 1, search.last_d) else {
            not_ported(
                "the constructor of DCM2_r_scalable_g_node in DCM2_scalable_search::perform",
                0x36_0760,
                "N.3",
            );
        };
        let node = self.make_d_scalable_node(p, d, start);
        let partition = &mut self.partitions[p];
        self.g_nodes[node].sequence = partition.plan_counter;
        partition.plan_counter += 1;
        let unknown = self.partitions[p].unknown;
        self.d_node_resolve(p, d, unknown);
        for h in self.d_nodes[d].bonds {
            let end = self.bonds[h].g_node;
            move_to_list(&mut self.g_nodes, &mut self.g_lists, end, Some(ds), None);
        }
        true
    }

    /// The constructor `DCM2_d_scalable_g_node(R, d, start, null, false, null)` (0x360940) of the scale d node `d`.
    /// O(n + b) in the nodes and the bonds of the walk from `start`.
    ///
    /// 1. The base g node constructor (0x5e4ee0) with no application pointer, the type 23 (`NOT_GEOMETRY`), and the
    ///    resolved list R: the node goes to the head of R.
    /// 2. The walk of a `DCM2_scalable_set_computing_object` from `start` ([`Self::scalable_walk`]) gives the node as
    ///    the computing object (+304) to each node of the subdiagram.
    /// 3. The status 11 (`RESOLVED`, slot 29).
    /// 4. `DCM2_g_g_root(d +120, false, null)` (0x613cd0, [`Self::g_g_root`]) writes the roots of the first bond.
    pub(super) fn make_d_scalable_node(&mut self, p: Id<Partition>, d: Id<DNode>, start: Id<GNode>) -> Id<GNode> {
        let mut geometry = Geometry::new(GeometryKind::NOT_GEOMETRY, AppPtr::NULL, false);
        geometry.internal = true;
        let bonds = self.bond_lists.insert(NodeList::new());
        let node = self.insert_g_node(geometry, bonds);
        let resolved = self.partitions[p].resolved;
        move_to_list(&mut self.g_nodes, &mut self.g_lists, node, Some(resolved), None);
        self.g_nodes[node].scalable = Some(ScalableData { start, d_node: d });
        let mut walk = ScalableWalk::new(WalkData::ComputingObject(node));
        self.scalable_walk(&mut walk, start, WalkCaller::None);
        self.set_node_status(node, RESOLVED);
        let h = self.d_nodes[d].bonds[0];
        self.g_g_root(h);
        node
    }

    /// The erase of a scalable g node in `DCM2_g_node::clean_up` (0x5fb440): `system(true)` (slot 55, 0x35c7b0) gives
    /// 1, thus slot 21 (the base `DCM2_g_node::erase`, 0x5fb5b0) erases the node. The node has no bond and an internal
    /// geometry, thus no `erasing` notice and no `erased_node` callback occur. The node leaves its list, and the erase
    /// frees the bond list, the geometry, and the node. The destructor (0x35ccb0) is the base destructor. The computing
    /// object (+304) of each member does not change here: `clean_up` of the member writes null into it. O(1).
    ///
    /// # Panics
    ///
    /// If the node is not a scalable g node, or if it has a bond.
    pub(crate) fn erase_scalable_node(&mut self, g: Id<GNode>) {
        let _ = self.scalable_data(g);
        let list = self.g_nodes[g].bonds;
        assert!(
            self.bond_lists[list].is_empty(),
            "the erase of a scalable g node with a bond (0x5fb5b0) is not in the slice"
        );
        move_to_list(&mut self.g_nodes, &mut self.g_lists, g, None, None);
        let node = self.g_nodes.remove(g).expect("the node is in the arena");
        self.bond_lists.remove(list);
        self.geometries.remove(node.geometry);
    }

    /// Panic if `g` is a scalable g node: the port of its own slot `slot` (`function` at `address`) comes with task
    /// N.3. The callers of the slots that the port has not ported call this function first. O(1).
    ///
    /// # Panics
    ///
    /// If `g` is a scalable g node.
    pub(crate) fn stop_at_scalable_slot(&self, g: Id<GNode>, slot: u32, function: &str, address: u32) {
        if self.g_nodes[g].scalable.is_some() {
            not_ported(
                &format!("slot {slot} of a scalable g node (DCM2_d_scalable_g_node::{function})"),
                address,
                "N.3",
            );
        }
    }

    /// The data of the scalable g node `g`.
    ///
    /// # Panics
    ///
    /// If `g` is not a scalable g node.
    fn scalable_data(&self, g: Id<GNode>) -> ScalableData {
        self.g_nodes[g]
            .scalable
            .expect("a scalable g node has its scalable data")
    }

    /// `DCM2_d_node::resolve(U)` (d node slot 250, 0x414450) of a plain d node. O(b) for the moves of the dependents.
    ///
    /// 1. The first bond (+120) and then its pair become passive (`DCM2_h_node::passify`).
    /// 2. The status 11 (slot 29, `DCM2_d_node::set_status`).
    /// 3. With the bit 0x20 of +296: `prune_fixed_parameter_bonds`. Then `prune_equal_parameter_bonds`, which does
    ///    nothing with the bit 0x40 of +296 clear.
    /// 4. Slot 61 (`free_subgraph`) and slot 63 (`move_dependent(U)`).
    ///
    /// # Panics
    ///
    /// For a d node with the bit 0x40 of +296 (`prune_equal_parameter_bonds`, task B.4).
    fn d_node_resolve(&mut self, p: Id<Partition>, d: Id<DNode>, unknown: Id<NodeList<GNode>>) {
        let h1 = self.d_nodes[d].bonds[0];
        self.passify_bond(h1);
        let h2 = self.bonds[h1].pair.expect("a bond of a d node has a pair (+64)");
        self.passify_bond(h2);
        self.set_d_status(d, RESOLVED);
        if self.d_nodes[d].flags & D_FIXED_PARAMETER != 0 {
            self.prune_fixed_parameter_bonds(d);
        }
        if self.d_nodes[d].flags & D_EQUAL_PARAMETER != 0 {
            not_ported(
                "DCM2_d_node::prune_equal_parameter_bonds in DCM2_d_node::resolve",
                0x40_78c0,
                "B.4",
            );
        }
        self.d_free_subgraph(d);
        self.d_move_dependent(p, d, unknown);
    }

    /// The walk of the constructor and of the compute: `DCM2_depth_first_recursive_search::next(g, caller)` (0x26b490).
    /// O(n + b + h) in the nodes, the bonds, and the hes nodes of the walk.
    ///
    /// A geometry has the node data walk `DCM2_g_node_data::all_connected` (0x5df9b0). A node with the flag of the
    /// data stops the walk. Else the node gets the flag and `g_hit` ([`Self::scalable_walk_g_hit`]). With `true`,
    /// `all_con_hn` (0x5df770, [`Self::scalable_walk_bonds`]) goes through the bonds of the node. Then the split
    /// children (slot 11 of the data) and the split parent (slot 10): the scale data goes to a child that is
    /// positioned, and to the parent if the present node is positioned (`DCM2_scale_base::parent_hit`, 0x26c520, slot
    /// 254 `positioned`). Measured with `gdb` in `gen_4737_30`: the walk goes from a split child of a line to its
    /// parent. The computing object data does not go to them. The position-only partner, the computing object, and
    /// the set give no next node for the two data classes. A radius bond goes only to the variable of its r node,
    /// which the port does not make.
    ///
    /// An equal size has `DCM2_equal_size::all_connected` (0x269950):
    ///
    /// 1. `second_visit` (0x269860): an equal size with the flag gives nothing (slot 22, `flag_equal_size`, is the
    ///    base function). Else it gets the flag. With a hes node as the caller, slot 16 (`hes_hit`) decides, and else
    ///    `g_hit`. With `false`, the equal size gives nothing.
    /// 2. For each hes node of the list +528 from the head that slot 17 accepts, the g nodes of the bond +120 of its d
    ///    node and of its pair, in this order.
    /// 3. `all_con_hn` of the node data of the equal size, with the caller. The radius bonds give nothing.
    ///
    /// # Panics
    ///
    /// For a node that is not a geometry or an equal size, for a node with a cf list (an e node or a variable of a
    /// dimension), for a d node with a variable (task N.3), for a bond of a node to itself, and where the hits panic.
    fn scalable_walk(&mut self, walk: &mut ScalableWalk, g: Id<GNode>, caller: WalkCaller) {
        if !walk.flagged.insert(g) {
            return;
        }
        if self.g_nodes[g].equal_size.is_some() {
            let hit = match caller {
                WalkCaller::Hes(d) => self.scalable_walk_hes_hit(walk, g, d),
                _ => self.scalable_walk_g_hit(walk, g),
            };
            if !hit {
                return;
            }
            let size = self.equal_size(g);
            let accepted: Vec<Id<DNode>> = size
                .hes
                .iter()
                .enumerate()
                .filter(|&(i, &d)| match walk.data {
                    // `DCM2_subdiagram_data::variable_v_hit` (0x269c90): an active hes node (+52 is 0).
                    WalkData::ComputingObject(_) => i < size.active,
                    // `DCM2_scale_data::leaving_equal_size` (0x269f20): the sequence number of the data (+48) is
                    // less than the +68 of the hes node, which is −1 until the first passify.
                    WalkData::Scale(ref scale) => {
                        let sequence = size
                            .hes_sequence
                            .iter()
                            .rev()
                            .find(|&&(x, _)| x == d)
                            .map_or(-1, |&(_, s)| s);
                        scale.sequence < sequence
                    }
                })
                .map(|(_, &d)| d)
                .collect();
            for d in accepted {
                for h in self.d_nodes[d].bonds {
                    self.scalable_walk(walk, self.bonds[h].g_node, WalkCaller::None);
                }
            }
            self.scalable_walk_bonds(walk, g, caller);
            return;
        }
        // The first test of `DCM2_scale_data::g_hit` (0x26a9f0) gives `false` before the class of the node counts.
        if matches!(walk.data, WalkData::Scale(_)) && (self.s_status(g) == RESOLVED || self.unmovable(g)) {
            return;
        }
        let node = &self.g_nodes[g];
        if self.is_variable_g(g)
            || node.star.is_some()
            || node.scalable.is_some()
            || self.geometry(g).type_bit & NOT_GEOMETRY_BITS != 0
            || !self.cf_list(g).is_empty()
        {
            not_ported(
                &format!(
                    "the walk of {} through a node that is not a plain geometry",
                    walk.name()
                ),
                walk.address(),
                "N.3",
            );
        }
        if !self.scalable_walk_g_hit(walk, g) {
            return;
        }
        self.scalable_walk_bonds(walk, g, caller);
        if let WalkData::Scale(_) = walk.data {
            // The split children (`DCM2_g_node::child`) with slot 11, and the split parent (slot 48) with slot 10, of
            // the data: `DCM2_scale_base::parent_hit` (0x26c520) is slot 254 (`positioned`) of the child, and for the
            // parent of the present node. The computing object data has 0x269b00 (`false`) in the two slots.
            let children = self.split_nodes.children.get(&g).cloned().unwrap_or_default();
            for child in children {
                if self.split_nodes.positioned.contains(&child) {
                    self.scalable_walk(walk, child, WalkCaller::None);
                }
            }
            if let Some(parent) = self.split_parent(g)
                && self.split_nodes.positioned.contains(&g)
            {
                self.scalable_walk(walk, parent, WalkCaller::None);
            }
        }
    }

    /// `DCM2_g_node_data::all_con_hn(search, caller)` (0x5df770) in the walks of this module: each bond of the list
    /// +168 of `g` from the head, also a passive bond, but not the caller bond. O(b) in the bonds of `g`, plus the walks
    /// that start at them.
    ///
    /// 1. `d_hit` ([`Self::scalable_walk_d_hit`]). With `false`, the bond gives nothing.
    /// 2. The walk goes to the partner, with the pair of the bond as its caller. A d node with its two ends on `g`
    ///    gives no partner.
    /// 3. An internal dimension of an equal size: the walk goes to the equal size (slot 77), with the hes node of the
    ///    d node (slot 76) as its caller.
    ///
    /// `in_scalable_set` and `internal_to_set` (slot 262) give `false`: the port has no set list.
    ///
    /// # Panics
    ///
    /// For a d node with a variable (+128, task N.3), and for a bond of a node to itself.
    fn scalable_walk_bonds(&mut self, walk: &mut ScalableWalk, g: Id<GNode>, caller: WalkCaller) {
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            if caller == WalkCaller::Bond(h) {
                continue;
            }
            let d = self.bonds[h].d_node;
            if !self.scalable_walk_d_hit(walk, h) {
                continue;
            }
            if self.v_variable_g(crate::system::nodes::VNode::D(d)).is_some() {
                not_ported(
                    &format!("the walk of {} through a d node with a variable", walk.name()),
                    walk.address(),
                    "N.3",
                );
            }
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair (+64)");
            let partner = self.bonds[pair].g_node;
            assert!(
                partner != g,
                "a bond of a node to itself in the walk of a scalable g node (all_con_hn, 0x5df770) is not in the slice"
            );
            self.scalable_walk(walk, partner, WalkCaller::Bond(pair));
            if self.an_internal_equal_dimension(d) {
                let size = self
                    .equal_size_of_d(d)
                    .expect("an internal dimension of an equal size has its equal size (slot 77)");
                self.scalable_walk(walk, size, WalkCaller::Hes(d));
            }
        }
    }

    /// `g_hit` of the data of the walk. O(1).
    ///
    /// - `DCM2_scalable_set_computing_object::g_hit` (0x26ade0): the node of the data becomes the computing object
    ///   (+304) of `g`, and the result is `true`.
    /// - `DCM2_scale_data::g_hit` (0x26a9f0): [`Self::scale_data_g_hit`].
    fn scalable_walk_g_hit(&mut self, walk: &ScalableWalk, g: Id<GNode>) -> bool {
        match walk.data {
            WalkData::ComputingObject(node) => {
                self.g_nodes[g].computing_object = Some(node);
                true
            }
            WalkData::Scale(ref scale) => self.scale_data_g_hit(scale, g),
        }
    }

    /// `hes_hit` (slot 16) of the data of the walk for the equal size `g`, which the walk reaches from the internal
    /// dimension `d`. O(1).
    ///
    /// - `DCM2_scalable_set_computing_object` (0x269ae0): `true`. The equal size does not get the computing object.
    /// - `DCM2_scale_data::hes_hit` (0x26a6f0): the equal size of the owner of the hes node (slot 268) with the status
    ///   11 gives `false`. Else `g_hit` (slot 3) of the equal size.
    fn scalable_walk_hes_hit(&mut self, walk: &ScalableWalk, g: Id<GNode>, d: Id<DNode>) -> bool {
        let _ = d;
        match walk.data {
            WalkData::ComputingObject(_) => true,
            WalkData::Scale(ref scale) => self.s_status(g) != RESOLVED && self.scale_data_g_hit(scale, g),
        }
    }

    /// `d_hit` of the data of the walk for the bond `h`. O(1).
    ///
    /// - `DCM2_scalable_set_computing_object::d_hit` (0x269fa0): `false` for a passive bond (+52 is 1) and for an
    ///   angle (slot 204, `angle(false)`).
    /// - `DCM2_scale_base::d_hit` (0x26a9b0): `false` for a d node with two passive bonds that is not the scale d node
    ///   (+32 of the data). Else `true` if the d node does not block a scale (`scale_blocking`, 0x408350).
    fn scalable_walk_d_hit(&self, walk: &ScalableWalk, h: Id<Bond>) -> bool {
        let d = self.bonds[h].d_node;
        match walk.data {
            WalkData::ComputingObject(_) => !self.bonds[h].passive && !self.d_angle(d),
            WalkData::Scale(ref scale) => {
                let pair = self.bonds[h].pair.expect("a bond of a d node has a pair (+64)");
                let other_passive = self.bonds[h].passive && self.bonds[pair].passive && d != scale.d_node;
                !other_passive && !self.scale_blocking(d)
            }
        }
    }

    /// `DCM2_scalable_g_node::compute(args)` (slot 185, 0x360a60). The result is `true` for a success. O(n + b) in the
    /// nodes and the bonds of the walk.
    ///
    /// 1. A node that is not `RESOLVED`: `restore_graph` ([`Self::scalable_restore_graph`]), and the result is `true`.
    /// 2. s = `scalable_status(normal)` (slot 369, 0x35d0e0), then `restore_graph`.
    /// 3. s = 0: in the normal pass, `set_non_algebraic` (slot 372: the status 0 of the d node). The result is
    ///    `true`. s from 6 thru 10: in the normal pass, `set_not_changed(true)` (slot 69). The result is `true`. s =
    ///    11: `false`.
    /// 4. Else the scale transform S = (1.0, (0.0, 0.0)) and `scaling(&S, propagation)` (slot 367, 0x35e890). A
    ///    `false` gives `false`. `non_application_node` (slot 370, 0x35c7c0) gives 1.
    /// 5. If S is the identity to E (manager globals +104, `am_i_identity`, 0xb26ea0: E > |s − 1|), the result is
    ///    `true`.
    /// 6. An incremental compute marks the node (`mark_incremental`).
    /// 7. The walk of a `DCM2_scale_data` with S, the scale d node, and the sequence number (+320) from the start node
    ///    (`DCM2_g_node_util::all_connected`, 0x60cc00). The result is `true`.
    ///
    /// # Panics
    ///
    /// Where the steps panic.
    pub fn scalable_compute(&mut self, g: Id<GNode>, args: &ComputeArgs) -> bool {
        if self.s_status(g) != RESOLVED {
            self.scalable_restore_graph(g);
            return true;
        }
        let status = self.scalable_status(g, args.normal_pass);
        self.scalable_restore_graph(g);
        match status {
            0 => {
                // `DCM2_d_scalable_g_node::set_non_algebraic` (slot 372, 0x35c960): slot 29 of the scale d node with 0.
                if args.normal_pass {
                    let d = self.scalable_data(g).d_node;
                    self.set_d_status(d, 0);
                }
                return true;
            }
            6..=10 => {
                if args.normal_pass {
                    self.set_not_changed(g, true);
                }
                return true;
            }
            RESOLVED => return false,
            _ => {}
        }
        let Some((scale, origin)) = self.scalable_scaling(g, args.transform_propagation) else {
            return false;
        };
        // `DCM2_scale_transform::am_i_identity(E)` (0xb26ea0): E > |s − 1|.
        if self.globals.resolutions.relative > (scale - 1.0).abs() {
            return true;
        }
        if args.incremental {
            self.mark_incremental(g);
        }
        let data = self.scalable_data(g);
        let mut walk = ScalableWalk::new(WalkData::Scale(ScaleData {
            scale,
            origin,
            d_node: data.d_node,
            sequence: self.g_nodes[g].sequence,
        }));
        self.scalable_walk(&mut walk, data.start, WalkCaller::None);
        true
    }

    /// `DCM2_scalable_g_node::restore_graph()` (slot 186, 0x35cde0) of the scalable g node `g`. O(h + b) in the hes
    /// nodes and the bonds of the equal sizes of the scale d node.
    ///
    /// 1. `activate_transient_bonds` (slot 214, 0x35c980): slot 53 (`make_active`) and slot 272
    ///    (`activate_transient_bonds`) of the scale d node.
    /// 2. `restore_subgraphs` (slot 187, 0x35c910): slot 62 (`restore_subgraph`) of the scale d node.
    /// 3. A node with the status 11 gets the status 13 (slot 29).
    pub fn scalable_restore_graph(&mut self, g: Id<GNode>) {
        self.scalable_activate_transient_bonds(g);
        self.scalable_restore_subgraphs(g);
        if self.s_status(g) == RESOLVED {
            self.set_node_status(g, UNDER_DEF);
        }
    }

    /// `DCM2_d_scalable_g_node::activate_transient_bonds()` (slot 214, 0x35c980): slot 53 (`make_active`) and slot
    /// 272 (`activate_transient_bonds`) of the scale d node. O(h + b).
    pub fn scalable_activate_transient_bonds(&mut self, g: Id<GNode>) {
        let d = self.scalable_data(g).d_node;
        self.make_active_internal(d);
        self.d_activate_transient_bonds(d);
    }

    /// `DCM2_d_scalable_g_node::passify_transient_bonds()` (slot 213, 0x35d5d0): `make_passive` (0x4077b0) and slot
    /// 271 (`passify_transient_bonds`) of the scale d node. O(1).
    pub fn scalable_passify_transient_bonds(&mut self, g: Id<GNode>) {
        let d = self.scalable_data(g).d_node;
        self.make_passive(d);
        self.d_passify_transient_bonds(d);
    }

    /// `DCM2_d_scalable_g_node::restore_subgraphs()` (slot 187, 0x35c910): slot 62 (`restore_subgraph`) of the scale
    /// d node. O(h + b).
    pub fn scalable_restore_subgraphs(&mut self, g: Id<GNode>) {
        let d = self.scalable_data(g).d_node;
        self.restore_subgraph(d);
    }

    /// `DCM2_d_scalable_g_node::scalable_status(a1)` (slot 369, 0x35d0e0). The result is the smaller status of the two
    /// ends of the scale d node (the g node of the bond +120, then of its pair). O(1).
    ///
    /// If that status is 10 or less and `a1` is set: a status that is 10 or not consistent (`DCM2_not_consistent`,
    /// 0x7310c0: 6 thru 9) becomes 10, and the d node gets the status 10 (slot 29). Then the two ends get that status
    /// (slot 29 of a g node), the first end first.
    fn scalable_status(&mut self, g: Id<GNode>, a1: bool) -> i32 {
        let d = self.scalable_data(g).d_node;
        let [h1, h2] = self.d_nodes[d].bonds;
        let (e1, e2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let status = self.s_status(e1).min(self.s_status(e2));
        if status <= 10 && a1 {
            let mut written = status;
            if status == 10 || (6..=9).contains(&status) {
                written = 10;
                self.set_d_status(d, 10);
            }
            self.set_node_status(e1, written);
            self.set_node_status(e2, written);
        }
        status
    }

    /// `DCM2_d_scalable_g_node::scaling(&S, a2)` (slot 367, 0x35e890): the scale and the origin of the scale transform
    /// S, or `None` for the result `false`. O(1).
    ///
    /// 1. m = the measured value of the scale d node (slot 92 with two null geometries,
    ///    [`Self::d_measured_value_in_present_state`]). A measure that fails gives `None`.
    /// 2. v = the solved value (slot 95, [`Self::solved_value`]). With L the manager globals +88: L > |v|, L > |m|, or
    ///    m·v < 0.0 gives `None`.
    /// 3. The scale is v / m. The byte +536 is clear and the 2D pattern node +560 is null, thus
    ///    `patt2d_master_origin` (0x4f8f30) gives `false`. The origin is the midpoint of the two ends: slot 169
    ///    (`value(true)`) of the geometry of the second end, then of the first end, and (first + second)·0.5.
    ///
    /// The argument `a2` is not read on this path.
    fn scalable_scaling(&mut self, g: Id<GNode>, a2: bool) -> Option<(f64, Vec2)> {
        let _ = a2;
        let d = self.scalable_data(g).d_node;
        let [h1, h2] = self.d_nodes[d].bonds;
        let (e1, e2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let (measured, m) = self.d_measured_value_in_present_state(d);
        if !measured {
            return None;
        }
        let v = self.solved_value(d);
        let l = self.globals.resolutions.linear;
        if l > v.abs() || l > m.abs() || m * v < 0.0 {
            return None;
        }
        let scale = v / m;
        let view = self.bond_globals().view;
        let second = self.bond_geometry(e2).value(&view);
        let first = self.bond_geometry(e1).value(&view);
        let sum = Vec2::new(first.x + second.x, first.y + second.y);
        Some((scale, Vec2::new(sum.x * 0.5, sum.y * 0.5)))
    }

    /// `DCM2_scale_data::g_hit(g)` (0x26a9f0). The result `true` lets the walk go through the bonds of `g`. O(1).
    ///
    /// 1. The status 11 or `unmovable` (slot 94 with `false`) gives `false`.
    /// 2. A variable (slot 310) gets `DCM2_variable_g_node::scale_value(s)`.
    /// 3. A geometry of the type 12 does not change. An equal size (slot 268) gets `DCM2_equal_scalar::set_size(z·s)`
    ///    (0x47fe40), with z its size (slot 377, [`Self::equal_scalar_size`]): the scalar freedom gets z·s in the
    ///    present state, and +552 gets z·s. A node with a type bit of 0xA703800 does not change.
    /// 4. Else `DCM2_gm_scale(S, geometry, true)` ([`Self::gm_scale`]). The read of `DCM2_geometry::transform` with
    ///    an identity that follows writes only into a local, thus the port does not do it.
    ///
    /// # Panics
    ///
    /// For a variable (`scale_value`, task N.3), and where [`Self::equal_scalar_size`] and [`Self::gm_scale`] panic.
    fn scale_data_g_hit(&mut self, scale: &ScaleData, g: Id<GNode>) -> bool {
        if self.s_status(g) == RESOLVED || self.unmovable(g) {
            return false;
        }
        if self.is_variable_g(g) {
            not_ported(
                "DCM2_variable_g_node::scale_value in DCM2_scale_data::g_hit",
                0x26_a9f0,
                "N.3",
            );
        }
        if self.geometry(g).kind == GeometryKind::FIXED_RADIUS_CIRCLE {
            return true;
        }
        if self.g_nodes[g].equal_size.is_some() {
            let z = self.equal_scalar_size(g) * scale.scale;
            let state = self.globals.apply_state;
            if let Some(size) = self.g_nodes[g].equal_size.as_deref_mut() {
                size.set_value_in(state, z);
                size.size = z;
            }
            return true;
        }
        if self.geometry(g).type_bit & NOT_GEOMETRY_BITS == 0 {
            self.gm_scale(scale, g);
        }
        true
    }

    /// `DCM2_gm_scale(S, geometry, true)` (0x5bf690). O(1).
    ///
    /// For a point, a line, and a circular pattern (the types 0, 1, and 17): q = slot 169 (`value(true)`), and the
    /// geometry moves by `S.apply(q) − q` (`DCM2_geometry::then_translate(v, true)`, 0x5ba830). `apply` (0xb26ec0) is
    /// `(q − o)·s + o`. A circle (the type 2) moves in the same way, and then its offset 1 changes by `r·s − r`, with r
    /// = slot 54 (`circle_radius(true)`) after the move (`DCM2_geometry::then_offset_1(delta, true)`, 0x5bad50). Each
    /// other type that is not an ellipse (3), a linear pattern (16), or the type 19 does not change.
    ///
    /// # Panics
    ///
    /// For the types 3, 16, and 19 (task N.3).
    fn gm_scale(&mut self, walk: &ScaleData, g: Id<GNode>) {
        let kind = self.geometry(g).kind;
        match kind.0 {
            0 | 1 | 2 | 17 => {}
            3 | 16 | 19 => not_ported(
                &format!("DCM2_gm_scale of the geometry type {}", kind.0),
                0x5b_f690,
                "N.3",
            ),
            _ => return,
        }
        let view = self.bond_globals().view;
        let q = self.bond_geometry(g).value(&view);
        let (s, o) = (walk.scale, walk.origin);
        let applied = Vec2::new((q.x - o.x) * s + o.x, (q.y - o.y) * s + o.y);
        self.geometry_then_translate(g, Vec2::new(applied.x - q.x, applied.y - q.y));
        if kind == GeometryKind::CIRCLE {
            let view = self.bond_globals().view;
            let r = self.bond_geometry(g).radius(&view);
            self.geometry_then_offset_1(g, r * s - r);
        }
    }

    /// The transforms that `DCM2_geometry::then_translate(v, true)` (0x5ba830) and `then_offset_1(delta, true)`
    /// (0x5bad50) change, in this order: in the state 4, first the rigid concatenation (+336), which the functions
    /// make at the first use as an identity. Then, in each state, the slot of the state (the code after the block of
    /// the state 4 goes on to the slot). O(1).
    fn rigid_and_state_transforms(&mut self, g: Id<GNode>, change: impl Fn(&mut Transform2d)) {
        let state = self.globals.apply_state;
        let slots = &mut self.geometry_mut(g).slots;
        if state.0 == 4 {
            change(slots.rigid.get_or_insert(Transform2d::IDENTITY));
        }
        change(&mut slots.slots[state.slot()]);
    }

    /// `DCM2_geometry::then_translate(v, true)` (0x5ba830): `DCM2_transform_2d::then_translate` (0xb18630) of the
    /// transforms of [`Self::rigid_and_state_transforms`]. O(1).
    fn geometry_then_translate(&mut self, g: Id<GNode>, v: Vec2) {
        self.rigid_and_state_transforms(g, |t| t.then_translate(v));
    }

    /// `DCM2_geometry::then_offset_1(delta, true)` (0x5bad50): `DCM2_transform_2d::then_offset_1(delta, E)` (0xb18ac0)
    /// of the transforms of [`Self::rigid_and_state_transforms`]. O(1).
    ///
    /// # Panics
    ///
    /// For a transform with a scale of kind 1 or 2 (task B.5).
    fn geometry_then_offset_1(&mut self, g: Id<GNode>, delta: f64) {
        self.rigid_and_state_transforms(g, |t| then_offset_1(t, delta));
    }
}

/// The fields of a `DCM2_scale_data` (0x38 bytes, vtable 0xd8b478).
#[derive(Clone, Copy, Debug)]
struct ScaleData {
    /// The scale of the scale transform (+40, its +0)
    scale: f64,
    /// The origin of the scale transform (+40, its +8)
    origin: Vec2,
    /// The scale d node (+32, a `DCM2_v_node`)
    d_node: Id<DNode>,
    /// The sequence number of the scalable g node (+48): `leaving_equal_size` compares it with the hes nodes
    sequence: i32,
}

/// The data of a walk of this module.
#[derive(Clone, Copy, Debug)]
enum WalkData {
    /// A `DCM2_scalable_set_computing_object` (vtable 0xd8b650) with its scalable g node (+40)
    ComputingObject(Id<GNode>),
    /// A `DCM2_scale_data`
    Scale(ScaleData),
}

/// The caller node (`DCM2_ap_node`) of a node of a walk.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum WalkCaller {
    /// No caller node: the start of the walk, and the ends of the d nodes of the hes nodes of an equal size
    None,
    /// The bond of the node: the other bond of the d node that the walk came through
    Bond(Id<Bond>),
    /// The hes node of the internal dimension (given as its d node) that the walk came through to an equal size
    Hes(Id<DNode>),
}

/// A walk of this module: the data and its flag on the g nodes.
#[derive(Debug)]
struct ScalableWalk {
    /// The data of the walk
    data: WalkData,
    /// The g nodes with the flag of the data
    flagged: HashSet<Id<GNode>>,
}

impl ScalableWalk {
    /// A new walk with `data` and no flag. O(1).
    fn new(data: WalkData) -> Self {
        Self {
            data,
            flagged: HashSet::new(),
        }
    }

    /// The name of the class of the data, for the texts of the stops. O(1).
    const fn name(&self) -> &'static str {
        match self.data {
            WalkData::ComputingObject(_) => "DCM2_scalable_set_computing_object",
            WalkData::Scale(_) => "DCM2_scale_data",
        }
    }

    /// The address of `g_hit` of the data, for the texts of the stops. O(1).
    const fn address(&self) -> u32 {
        match self.data {
            WalkData::ComputingObject(_) => 0x26_ade0,
            WalkData::Scale(_) => 0x26_a9f0,
        }
    }
}
