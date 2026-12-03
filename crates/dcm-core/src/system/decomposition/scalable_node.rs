//! The scalable g nodes of `DCM2_scalable` (0x95b740): `DCM2_d_scalable_g_node` (0x238 bytes, vtable 0xdb1c98, the
//! constructor 0x360940), `DCM2_r_scalable_g_node` (0x230 bytes, vtable 0xdb2850, the constructor 0x360760), and the
//! `perform` of a scalable search (`DCM2_scalable_search::perform`, 0x95b360).
//!
//! # The node
//!
//! A scalable search finds a subdiagram of free nodes that has exactly one dimension that is not scale invariant: the
//! scale node, a d node or an r node. The subdiagram is the walk from the start node of the search. `perform` makes a
//! g node of the type 23 (`NOT_GEOMETRY`) for it, at the head of the resolved list, with the next sequence number of
//! the plan. The resolve of a scale d node (`DCM2_d_node::resolve`, d node slot 250) makes its two bonds passive. The
//! resolve of a scale r node (`resolve_alone`, r node slot 156) makes its radius bond passive. Thus the resolve of the
//! subdiagram continues with no scale dimension, and the members of the subdiagram go into the plan before the node.
//!
//! The compute of the plan computes the members first, at the scale of their present positions. Then the compute of
//! the node (`DCM2_scalable_g_node::compute`, 0x360a60) scales each member about an origin, so that the measured value
//! of the scale node becomes its solved value.
//!
//! # The fields
//!
//! The byte +536 and the node +528 come from the byte +40 and the qword +48 of the search. The searches of the port
//! have the byte +40 clear, and no function of the port writes +48, thus the two are false and null. The 2D pattern
//! node +560 of a d node class comes from +120 of the search, which `d_hit` writes only for a linear pattern node
//! with a 2D pattern node (a stop of the port). Thus `scaling` of a d node class always takes the midpoint of the two
//! ends of the scale d node as the origin, and the port keeps only the start node (+544) and the scale node (+552).
//! The r node class has no +560.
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
use super::affine_transform::AffineTransform;
use crate::branch::jbe;
use crate::compute::ComputeArgs;
use crate::construct::circle_centre::{then_offset_1, valid_radius};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, move_to_list, nodes_of};
use crate::model::transform::Transform2d;
use crate::system::nodes::{Bond, DNode, GNode, Geometry, RNode};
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

/// The scale node (+552) of a scalable g node: `scalable_bond` (slot 371, 0x35c950 and 0x35ca70) gives it.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ScaleNode {
    /// The scale d node of a `DCM2_d_scalable_g_node`
    D(Id<DNode>),
    /// The scale r node of a `DCM2_r_scalable_g_node`
    R(Id<RNode>),
}

/// The data of a `DCM2_d_scalable_g_node` or a `DCM2_r_scalable_g_node`.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct ScalableData {
    /// The start node of the search (+544): the walks of the node start at it
    pub start: Id<GNode>,
    /// The scale node (+552), which also gives the class of the node
    pub scale: ScaleNode,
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
    /// Else the r branch, with the last r node (+104):
    ///
    /// 1. The constructor of the node ([`Self::make_r_scalable_node`]) at the head of R.
    /// 2. The node gets the next sequence number of the plan at +320.
    /// 3. `resolve_alone` (r node slot 156, [`Self::r_resolve_alone`]) and `move_dependent(U)` (r node slot 63,
    ///    [`Self::r_move_dependent`]) of the scale r node.
    /// 4. The g node of the list of the radius bond of the r node goes to the head of `ds`.
    ///
    /// The result is always `true`.
    ///
    /// # Panics
    ///
    /// Where the steps panic.
    pub(super) fn scalable_perform(
        &mut self,
        p: Id<Partition>,
        search: &Search,
        start: Id<GNode>,
        ds: Id<NodeList<GNode>>,
    ) -> bool {
        let unknown = self.partitions[p].unknown;
        let (true, Some(d)) = (search.d_count == 1, search.last_d) else {
            let r = search
                .last_r
                .expect("a search with one row of an r node has its last r node (+104)");
            let end = self.radius_bond_owner(r);
            let node = self.make_r_scalable_node(p, r, start);
            let partition = &mut self.partitions[p];
            self.g_nodes[node].sequence = partition.plan_counter;
            partition.plan_counter += 1;
            self.r_resolve_alone(r);
            self.r_move_dependent(p, r, unknown);
            move_to_list(&mut self.g_nodes, &mut self.g_lists, end, Some(ds), None);
            return true;
        };
        let node = self.make_d_scalable_node(p, d, start);
        let partition = &mut self.partitions[p];
        self.g_nodes[node].sequence = partition.plan_counter;
        partition.plan_counter += 1;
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
        let node = self.make_scalable_node(p, start, ScaleNode::D(d));
        let h = self.d_nodes[d].bonds[0];
        self.g_g_root(h);
        node
    }

    /// The constructor `DCM2_r_scalable_g_node(R, r, start, false, null)` (0x360760) of the scale r node `r`: the
    /// steps 1 to 3 of [`Self::make_d_scalable_node`]. The r node goes into +552 after the walk. No root changes.
    /// O(n + b) in the nodes and the bonds of the walk from `start`.
    pub(super) fn make_r_scalable_node(&mut self, p: Id<Partition>, r: Id<RNode>, start: Id<GNode>) -> Id<GNode> {
        self.make_scalable_node(p, start, ScaleNode::R(r))
    }

    /// The common part of the two constructors: the base g node at the head of the resolved list R, the walk of the
    /// computing object, and the status 11. The walk does not read +552, thus the port writes it first. O(n + b).
    fn make_scalable_node(&mut self, p: Id<Partition>, start: Id<GNode>, scale: ScaleNode) -> Id<GNode> {
        let mut geometry = Geometry::new(GeometryKind::NOT_GEOMETRY, AppPtr::NULL, false);
        geometry.internal = true;
        let bonds = self.bond_lists.insert(NodeList::new());
        let node = self.insert_g_node(geometry, bonds);
        let resolved = self.partitions[p].resolved;
        move_to_list(&mut self.g_nodes, &mut self.g_lists, node, Some(resolved), None);
        self.g_nodes[node].scalable = Some(ScalableData { start, scale });
        let mut walk = ScalableWalk::new(WalkData::ComputingObject(node));
        self.scalable_walk(&mut walk, start, WalkCaller::None);
        self.set_node_status(node, RESOLVED);
        node
    }

    /// Slot 156 of an r node (`resolve_alone`). O(r) in the hren list.
    ///
    /// - `DCM2_r_node::resolve_alone` (0x942a90, also of the lock and the directed r nodes): the status 11 (slot 29,
    ///   `DCM2_s_node::set_status`), then `DCM2_hr_node::passify` of the radius bond (+120).
    /// - `DCM2_renormalise_r_node::resolve_alone` (0x943320): first `DCM2_ap_node::passify` of its hren node (+256),
    ///   then the same steps.
    pub(crate) fn r_resolve_alone(&mut self, r: Id<RNode>) {
        if self.r_renormalised(r) {
            self.passify_hren(r);
        }
        let k = crate::system::edit::status_slot(self.globals.apply_state.0);
        self.r_nodes[r].s_status[k] = RESOLVED;
        let bond = self.r_nodes[r].bond;
        self.passify_radius_bond(bond);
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

    /// Panic if `g` is a `DCM2_d_scalable_g_node`: the port of its own slot `slot` (`function` at `address`) comes
    /// with task N.3. The callers of the slots that the port has not ported call this function first. O(1).
    ///
    /// # Panics
    ///
    /// If `g` is a `DCM2_d_scalable_g_node`.
    pub(crate) fn stop_at_scalable_slot(&self, g: Id<GNode>, slot: u32, function: &str, address: u32) {
        if let Some(ScalableData {
            scale: ScaleNode::D(_), ..
        }) = self.g_nodes[g].scalable
        {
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
    pub(super) fn d_node_resolve(&mut self, p: Id<Partition>, d: Id<DNode>, unknown: Id<NodeList<GNode>>) {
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
    /// For a node that is not a geometry, a star node, or an equal size, for a node with a cf list (an e node or a variable of a
    /// dimension), for a d node with a variable (task N.3), for a bond of a node to itself, and where the hits panic.
    pub(super) fn scalable_walk(&mut self, walk: &mut ScalableWalk, g: Id<GNode>, caller: WalkCaller) {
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
                    // Slot 17 of the five affine data classes is 0x269b00 (`false`).
                    _ => false,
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
        // The first test of `DCM2_scale_data::g_hit` (0x26a9f0) and of the affine hits gives `false` before the class
        // of the node counts.
        if self.walk_status_rejects(walk, g) {
            return;
        }
        if self.is_app_set(g) {
            // `DCM2_set_g_node::all_connected` (slot 36, 0x269640): `g_hit` of the set, then slot 19 of the data with
            // the member list, which is 0x269ae0 (`true`) for the six data classes of this walk. Thus each member
            // from the head goes to the walk with no caller node. The walk does not read the bonds of the set.
            if !self.scalable_walk_g_hit(walk, g) {
                return;
            }
            for m in self.set_members(g) {
                self.scalable_walk(walk, m, WalkCaller::None);
            }
            self.scalable_walk_split_nodes(walk, g);
            return;
        }
        let node = &self.g_nodes[g];
        // A star node (the type 15) has the base node data walk (`DCM2_g_node_data::all_connected`, 0x5df9b0): `g_hit`
        // of the computing object data (0x26ade0) gives it the computing object, `g_hit` of the scale data (0x26a9f0)
        // does not change it (the type bit 0x2000), and the walk goes through its star bonds. Measured with `gdb` in
        // the CAD models 989, 3068, 4407, 7463, 7913, 26668, 32415, and 39857: the hits of 0x26ade0 are points, lines,
        // star nodes, and one linear pattern.
        let star = node.star.is_some();
        if self.is_variable_g(g)
            || node.scalable.is_some()
            || node.affine.is_some()
            || (self.geometry(g).type_bit & NOT_GEOMETRY_BITS != 0 && !star)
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
        self.scalable_walk_split_nodes(walk, g);
    }

    /// The end of the node data walks of [`Self::scalable_walk`]: the split children of `g` with slot 11 of the data,
    /// and the split parent with slot 10. O(c) in the children.
    fn scalable_walk_split_nodes(&mut self, walk: &mut ScalableWalk, g: Id<GNode>) {
        if !matches!(
            walk.data,
            WalkData::ComputingObject(_) | WalkData::AffineComputingObject(_)
        ) {
            // The split children (`DCM2_g_node::child`) with slot 11, and the split parent (slot 48) with slot 10, of
            // the data: `DCM2_scale_base::parent_hit` (0x26c520) is slot 254 (`positioned`) of the child, and for the
            // parent of the present node. The scale data and the four `DCM2_affine_base` classes have this function,
            // and the two computing object classes have 0x269b00 (`false`) in the two slots.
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
    fn scalable_walk_g_hit(&mut self, walk: &mut ScalableWalk, g: Id<GNode>) -> bool {
        match walk.data {
            WalkData::ComputingObject(node) => {
                self.g_nodes[g].computing_object = Some(node);
                true
            }
            WalkData::Scale(ref scale) => self.scale_data_g_hit(scale, g),
            WalkData::AffineComputingObject(node) => {
                // `DCM2_affine_set_computing_object::g_hit` (0x26ae00): only a node with the status 1 or less.
                if self.s_status(g) > 1 {
                    return false;
                }
                self.g_nodes[g].computing_object = Some(node);
                true
            }
            WalkData::AffineFailed(_) => self.affine_failed_g_hit(g),
            WalkData::AffineData(_, ref t) => self.affine_data_g_hit(t, g),
            WalkData::AffineNotChanged(_, flag) => {
                let hit = self.affine_not_changed_g_hit(g, flag);
                if hit && flag {
                    walk.flag_inserts.push(g);
                }
                hit
            }
        }
    }

    /// The first test of `g_hit` of the data of the walk, which gives `false` before the walk reads the class of
    /// `g`. O(1).
    ///
    /// - `DCM2_scale_data::g_hit` (0x26a9f0): the status 11, or `unmovable` (slot 94 with `false`).
    /// - `DCM2_affine_set_computing_object::g_hit` (0x26ae00): a status more than 1.
    /// - `g_hit` of `DCM2_affine_failed` (0x26a680), `DCM2_affine_data` (0x26dc10), and `DCM2_affine_not_changed`
    ///   (0x26ce50): the status 11.
    /// - `DCM2_scalable_set_computing_object::g_hit` (0x26ade0): no test.
    fn walk_status_rejects(&self, walk: &ScalableWalk, g: Id<GNode>) -> bool {
        match walk.data {
            WalkData::ComputingObject(_) => false,
            WalkData::Scale(_) => self.s_status(g) == RESOLVED || self.unmovable(g),
            WalkData::AffineComputingObject(_) => self.s_status(g) > 1,
            WalkData::AffineFailed(_) | WalkData::AffineData(..) | WalkData::AffineNotChanged(..) => {
                self.s_status(g) == RESOLVED
            }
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
            // Slot 16 of the five affine data classes is 0x269b00 (`false`).
            _ => false,
        }
    }

    /// `d_hit` of the data of the walk for the bond `h`. O(1).
    ///
    /// - `DCM2_scalable_set_computing_object::d_hit` (0x269fa0): `false` for a passive bond (+52 is 1) and for an
    ///   angle (slot 204, `angle(false)`).
    /// - `DCM2_scale_base::d_hit` (0x26a9b0): `false` for a d node with two passive bonds that is not the scale d node
    ///   (+32 of the data, which is an r node for the r class). Else `true` if the d node does not block a scale (`scale_blocking`, 0x408350).
    fn scalable_walk_d_hit(&mut self, walk: &ScalableWalk, h: Id<Bond>) -> bool {
        let d = self.bonds[h].d_node;
        match walk.data {
            WalkData::ComputingObject(_) => !self.bonds[h].passive && !self.d_angle(d),
            WalkData::Scale(ref scale) => {
                let pair = self.bonds[h].pair.expect("a bond of a d node has a pair (+64)");
                let other_passive = self.bonds[h].passive && self.bonds[pair].passive && ScaleNode::D(d) != scale.node;
                !other_passive && !self.scale_blocking(d)
            }
            // `DCM2_affine_set_computing_object::d_hit` is 0x269c90: an active bond (+52 is 0).
            WalkData::AffineComputingObject(_) => !self.bonds[h].passive,
            WalkData::AffineData(nodes, _) => self.affine_base_d_hit(nodes, h),
            WalkData::AffineFailed(nodes) => self.affine_status_d_hit(nodes, h, 1),
            WalkData::AffineNotChanged(nodes, _) => self.affine_status_d_hit(nodes, h, 10),
        }
    }

    /// `DCM2_scalable_g_node::compute(args)` (slot 185, 0x360a60). The result is `true` for a success. O(n + b) in the
    /// nodes and the bonds of the walk.
    ///
    /// 1. A node that is not `RESOLVED`: `restore_graph` ([`Self::scalable_restore_graph`]), and the result is `true`.
    /// 2. s = `scalable_status(normal)` (slot 369, `Self::scalable_status`), then `restore_graph`.
    /// 3. s = 0: in the normal pass, `set_non_algebraic` (slot 372: the status 0 of the scale node). The result is
    ///    `true`. s from 6 thru 10: in the normal pass, `set_not_changed(true)` (slot 69). The result is `true`. s =
    ///    11: `false`.
    /// 4. Else the scale transform S = (1.0, (0.0, 0.0)) and `scaling(&S, propagation)` (slot 367,
    ///    `Self::scalable_scaling`). A `false` gives `false`. `non_application_node` (slot 370, 0x35c7c0) gives 1.
    /// 5. If S is the identity to E (manager globals +104, `am_i_identity`, 0xb26ea0: E > |s − 1|), the result is
    ///    `true`.
    /// 6. An incremental compute marks the node (`mark_incremental`).
    /// 7. The walk of a `DCM2_scale_data` with S, the scale node (slot 371), and the sequence number (+320) from the
    ///    start node (`DCM2_g_node_util::all_connected`, 0x60cc00). The result is `true`.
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
                // `set_non_algebraic` (slot 372, 0x35c960 and 0x35ca80): slot 29 of the scale node with 0.
                if args.normal_pass {
                    match self.scalable_data(g).scale {
                        ScaleNode::D(d) => self.set_d_status(d, 0),
                        ScaleNode::R(r) => self.set_r_status(r, 0),
                    }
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
            node: data.scale,
            sequence: self.g_nodes[g].sequence,
        }));
        self.scalable_walk(&mut walk, data.start, WalkCaller::None);
        true
    }

    /// `DCM2_scalable_g_node::restore_graph()` (slot 186, 0x35cde0) of the scalable g node `g`. O(h + b) in the hes
    /// nodes and the bonds of the equal sizes of the scale d node.
    ///
    /// 1. `activate_transient_bonds` (slot 214, [`Self::scalable_activate_transient_bonds`]).
    /// 2. `restore_subgraphs` (slot 187, [`Self::scalable_restore_subgraphs`]).
    /// 3. A node with the status 11 gets the status 13 (slot 29).
    pub fn scalable_restore_graph(&mut self, g: Id<GNode>) {
        self.scalable_activate_transient_bonds(g);
        self.scalable_restore_subgraphs(g);
        if self.s_status(g) == RESOLVED {
            self.set_node_status(g, UNDER_DEF);
        }
    }

    /// `activate_transient_bonds()` (slot 214) of a scalable g node. O(h + b).
    ///
    /// - `DCM2_d_scalable_g_node` (0x35c980): slot 53 (`make_active`) and slot 272 (`activate_transient_bonds`) of the
    ///   scale d node.
    /// - `DCM2_r_scalable_g_node` (0x35caa0): slot 53 of the scale r node (`DCM2_r_node::make_active`, 0x93e060), which
    ///   is `DCM2_ap_node::activate` of its radius bond (+120).
    pub fn scalable_activate_transient_bonds(&mut self, g: Id<GNode>) {
        match self.scalable_data(g).scale {
            ScaleNode::D(d) => {
                self.make_active_internal(d);
                self.d_activate_transient_bonds(d);
            }
            ScaleNode::R(r) => self.activate_radius_bond(self.r_nodes[r].bond),
        }
    }

    /// `passify_transient_bonds()` (slot 213) of a scalable g node. O(1).
    ///
    /// - `DCM2_d_scalable_g_node` (0x35d5d0): `make_passive` (0x4077b0) and slot 271 (`passify_transient_bonds`) of the
    ///   scale d node.
    /// - `DCM2_r_scalable_g_node` (0x35d640): `DCM2_r_node::make_passive` (0x940460), which is `DCM2_hr_node::passify`
    ///   of the radius bond (+120) of the scale r node.
    pub fn scalable_passify_transient_bonds(&mut self, g: Id<GNode>) {
        match self.scalable_data(g).scale {
            ScaleNode::D(d) => {
                self.make_passive(d);
                self.d_passify_transient_bonds(d);
            }
            ScaleNode::R(r) => self.passify_radius_bond(self.r_nodes[r].bond),
        }
    }

    /// `restore_subgraphs()` (slot 187) of a scalable g node. O(h + b).
    ///
    /// - `DCM2_d_scalable_g_node` (0x35c910): slot 62 (`restore_subgraph`) of the scale d node.
    /// - `DCM2_r_scalable_g_node`: the base `DCM2_g_node::restore_subgraphs` (0x8fc7c0) goes through the bond list
    ///   (+168) of the node, which is empty. Thus nothing changes.
    pub fn scalable_restore_subgraphs(&mut self, g: Id<GNode>) {
        if let ScaleNode::D(d) = self.scalable_data(g).scale {
            self.restore_subgraph(d);
        }
    }

    /// The g node of the list of the radius bond (+120) of the scale r node of the `DCM2_r_scalable_g_node` `g`, or
    /// `None` for a `DCM2_d_scalable_g_node`. The slots 72 to 74, 69, 224, and 369 of the r class read it. O(1).
    pub(crate) fn r_scalable_end(&self, g: Id<GNode>) -> Option<(Id<RNode>, Id<GNode>)> {
        match self.g_nodes[g].scalable?.scale {
            ScaleNode::R(r) => Some((r, self.radius_bond_owner(r))),
            ScaleNode::D(_) => None,
        }
    }

    /// The scale d node of the `DCM2_d_scalable_g_node` `g`, or `None` for a different node. O(1).
    pub(crate) fn d_scalable_node(&self, g: Id<GNode>) -> Option<Id<DNode>> {
        match self.g_nodes[g].scalable?.scale {
            ScaleNode::D(d) => Some(d),
            ScaleNode::R(_) => None,
        }
    }

    /// `scalable_status(a1)` (slot 369) of a scalable g node. O(1).
    ///
    /// `DCM2_d_scalable_g_node` (0x35d0e0): the result is the smaller status of the two ends of the scale d node (the
    /// g node of the bond +120, then of its pair). If that status is 10 or less and `a1` is set: a status that is 10
    /// or not consistent (`DCM2_not_consistent`, 0x7310c0: 6 thru 9) becomes 10, and the d node gets the status 10
    /// (slot 29). Then the two ends get that status (slot 29 of a g node), the first end first.
    ///
    /// `DCM2_r_scalable_g_node` (0x35d1b0): the result is the status of the g node of the radius bond of the scale r
    /// node. If that status is 6 thru 10 and `a1` is set, the r node gets the status 10 (slot 29 with 10 for a status
    /// that is not consistent, else with the status, which is then 10).
    fn scalable_status(&mut self, g: Id<GNode>, a1: bool) -> i32 {
        if let Some((r, end)) = self.r_scalable_end(g) {
            let status = self.s_status(end);
            if (6..=10).contains(&status) && a1 {
                self.set_r_status(r, 10);
            }
            return status;
        }
        let d = self.d_scalable_node(g).expect("a scalable g node has a scale node");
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
    /// The argument `a2` is not read on this path. For a `DCM2_r_scalable_g_node`, refer to
    /// [`Self::r_scalable_scaling`].
    fn scalable_scaling(&mut self, g: Id<GNode>, a2: bool) -> Option<(f64, Vec2)> {
        let _ = a2;
        let d = match self.scalable_data(g).scale {
            ScaleNode::D(d) => d,
            ScaleNode::R(r) => return self.r_scalable_scaling(r),
        };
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

    /// `DCM2_r_scalable_g_node::scaling(&S, a2)` (slot 367, 0x35f880) of the scale r node `r`: the scale and the
    /// origin of S, or `None` for the result `false`. O(r) in the hren list of a renormalise r node.
    ///
    /// Let G be the geometry of the g node of the radius bond of `r`, and L the linear resolution (manager globals
    /// +88).
    ///
    /// 1. The type t and the value v of slot 158 (`effective_value`, [`Self::r_effective_type_value`]).
    /// 2. m = `DCM2_dm_measured_radius(t, &m, G)` (0x38a9a0), or slot 86 of G (`pattern_value(true)`) if that gives
    ///    `false` ([`Self::r_scalable_measure`]).
    /// 3. If L > |m|: L > |v| is necessary (`comisd` with `ja` at 0x35f917, thus a NaN gives `None`). Then
    ///    `DCM2_g_misc::valid_radius(G, v)` gives S = (1.0, origin), else `None`.
    /// 4. An ellipse (the type 3) needs L ≤ |m| and L ≤ |v| (`jbe` at 0x35fa00). A circle (the type 2) needs L ≤ |m|
    ///    and `valid_radius(G, v)`. Each other type goes on.
    /// 5. The scale is v / m. The byte +536 is clear, thus `set_origin` ([`Self::r_scalable_origin`]) gives the
    ///    origin.
    fn r_scalable_scaling(&mut self, r: Id<RNode>) -> Option<(f64, Vec2)> {
        let (kind, v) = self.r_effective_type_value(r);
        let end = self.radius_bond_owner(r);
        let m = self.r_scalable_measure(kind, end);
        let l = self.globals.resolutions.linear;
        if l > m.abs() {
            if jbe(l, v.abs()) || !valid_radius(v, l) {
                return None;
            }
            return Some((1.0, self.r_scalable_origin(end)));
        }
        match self.geometry(end).kind {
            GeometryKind::ELLIPSE if !jbe(l, v.abs()) => return None,
            GeometryKind::CIRCLE if !valid_radius(v, l) => return None,
            _ => {}
        }
        Some((v / m, self.r_scalable_origin(end)))
    }

    /// Slot 158 of the r node `r` (`effective_value(&t, &v)`): the type t and the value v. O(r) in the hren list.
    ///
    /// - `DCM2_r_node::effective_value` (0x93e070, also of the lock r node): the type (+8) and the value of the
    ///   dimension data (slot 40).
    /// - `DCM2_directed_r_node::effective_value` (0x93ec10): the type and the value of the data of the original d node
    ///   (+256). The value is negated if the bit 0x20 of the byte +123 of that data is clear
    ///   ([`Self::r_effective_value`]).
    /// - `DCM2_renormalise_r_node::effective_value` (0x93f750): the type of the r node (+236), and the value of
    ///   [`Self::renormalise_effective_value`].
    pub(crate) fn r_effective_type_value(&self, r: Id<RNode>) -> (ConstraintKind, f64) {
        let node = &self.r_nodes[r];
        if let Some(v) = self.renormalise_effective_value(r) {
            return (node.kind, v);
        }
        let kind = node.directed.map_or(node.data.kind, |d| self.d_nodes[d].data.kind);
        (kind, self.r_effective_value(r))
    }

    /// The measure m of [`Self::r_scalable_scaling`] on the geometry of `g`: `DCM2_dm_measured_radius(t, &m, G)`
    /// (0x38a9a0). The types 3, 10, and 11 give the slots 54, 57, and 58 with `true` ([`Self::dm_measured_radius`]),
    /// and the type 27 gives slot 86 (`pattern_value(true)`). The types 0 thru 2, and each other type that is not 35
    /// or `SET_SCALE_FACTOR`, give `false`, and then the caller reads slot 86 of G. O(1).
    ///
    /// # Panics
    ///
    /// For the types 35 (slot 156 of G) and `SET_SCALE_FACTOR` (`DCM2_scalable_set_scale_factor`), for the types 10
    /// and 11 on a geometry that is not an ellipse, and for slot 86 of a geometry that is not a pattern (task N.3).
    fn r_scalable_measure(&self, kind: ConstraintKind, g: Id<GNode>) -> f64 {
        match kind.0 {
            3 | 10 | 11 => self.dm_measured_radius(kind, g).unwrap_or_else(|| {
                not_ported(
                    &format!(
                        "DCM2_dm_measured_radius of the type {} on the geometry type {}",
                        kind.0,
                        self.geometry(g).kind.0
                    ),
                    0x38_a9a0,
                    "N.3",
                )
            }),
            27 => self.pattern_value(g, true),
            k if k >= 35 => not_ported(
                &format!("DCM2_dm_measured_radius of the type {k} in DCM2_r_scalable_g_node::scaling"),
                0x38_a9a0,
                "N.3",
            ),
            _ if matches!(
                self.geometry(g).kind,
                GeometryKind::CIRCULAR_PATTERN | GeometryKind::LINEAR_PATTERN
            ) =>
            {
                self.pattern_value(g, true)
            }
            k => not_ported(
                &format!(
                    "slot 86 of the geometry type {} for the r node type {k} in DCM2_r_scalable_g_node::scaling",
                    self.geometry(g).kind.0
                ),
                0x35_f880,
                "N.3",
            ),
        }
    }

    /// `DCM2_r_scalable_g_node::set_origin(G, &S)` (0x35f760): the origin of the scale transform for the geometry of
    /// `g`. Slot 171 of an r node (`int_patt_val_r_node`) gives null for each r node class of the port
    /// (0x287b60): the port makes no `DCM2_int_patt_val_r_node`. Thus a geometry with a type bit of 0xF847F gives slot
    /// 169 (`value(true)`), and each other geometry gives (0.0, 0.0). O(1).
    fn r_scalable_origin(&self, g: Id<GNode>) -> Vec2 {
        if self.geometry(g).type_bit & 0xF_847F == 0 {
            return Vec2::new(0.0, 0.0);
        }
        let view = self.bond_globals().view;
        self.bond_geometry(g).value(&view)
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
    /// = slot 54 (`circle_radius(true)`) after the move (`DCM2_geometry::then_offset_1(delta, true)`, 0x5bad50). An
    /// ellipse (the type 3) moves in the same way. Then its offset 1 changes by `s·a − a`, with a = slot 57
    /// (`ellipse_major_radius(true)`), and then its offset 2 by `b·s − b`, with b = slot 58 (`ellipse_minor_radius(true)`)
    /// after that change. A linear pattern (the type 16) does not move: its offset 1 changes by `v·s − v`, with v =
    /// slot 86 (`pattern_value(true)`). Each other type that is not the type 19 does not change.
    ///
    /// Measured with `gdb` in the wide model of the seed 29 (size 30): the compute of a `DCM2_r_scalable_g_node` calls
    /// `DCM2_gm_scale` on two ellipses.
    ///
    /// # Panics
    ///
    /// For the type 19 (slot 129 of the geometry, task N.3), and for a transform with a scale that is not of kind 0
    /// (task B.5).
    fn gm_scale(&mut self, walk: &ScaleData, g: Id<GNode>) {
        let kind = self.geometry(g).kind;
        let s = walk.scale;
        match kind.0 {
            0 | 1 | 2 | 3 | 17 => {}
            16 => {
                // Slot 86 (`pattern_value(true)`) and `then_offset_1(v·s − v, true)`, with no translation.
                let v = self.pattern_value(g, true);
                self.geometry_then_offset_1(g, v * s - v);
                return;
            }
            19 => not_ported("DCM2_gm_scale of the geometry type 19", 0x5b_f690, "N.3"),
            _ => return,
        }
        let view = self.bond_globals().view;
        let q = self.bond_geometry(g).value(&view);
        let o = walk.origin;
        let applied = Vec2::new((q.x - o.x) * s + o.x, (q.y - o.y) * s + o.y);
        self.geometry_then_translate(g, Vec2::new(applied.x - q.x, applied.y - q.y));
        if kind == GeometryKind::CIRCLE {
            let view = self.bond_globals().view;
            let r = self.bond_geometry(g).radius(&view);
            self.geometry_then_offset_1(g, r * s - r);
        } else if kind == GeometryKind::ELLIPSE {
            let major = self.ellipse_major_radius(g, true);
            self.geometry_then_offset_1(g, s * major - major);
            let minor = self.ellipse_minor_radius(g, true);
            self.geometry_then_offset_2(g, minor * s - minor);
        }
    }

    /// The transforms that `DCM2_geometry::then_translate(v, true)` (0x5ba830) and `then_offset_1(delta, true)`
    /// (0x5bad50) change, in this order: in the state 4, first the rigid concatenation (+336), which the functions
    /// make at the first use as an identity. Then, in each state, the slot of the state (the code after the block of
    /// the state 4 goes on to the slot). O(1).
    pub(super) fn rigid_and_state_transforms(&mut self, g: Id<GNode>, change: impl Fn(&mut Transform2d)) {
        let state = self.globals.apply_state;
        let slots = &mut self.geometry_mut(g).slots;
        if state.0 == 4 {
            change(slots.rigid.get_or_insert(Transform2d::IDENTITY));
        }
        change(&mut slots.slots[state.slot()]);
    }

    /// `DCM2_geometry::then_translate(v, true)` (0x5ba830): `DCM2_transform_2d::then_translate` (0xb18630) of the
    /// transforms of [`Self::rigid_and_state_transforms`]. O(1).
    pub(super) fn geometry_then_translate(&mut self, g: Id<GNode>, v: Vec2) {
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

    /// The offset 2 step of the ellipse case of `DCM2_gm_scale` (0x5bf690, inline): in the state 4,
    /// `DCM2_geometry::rigid_offset_2(delta)` (0x5b6940) on the rigid concatenation, then
    /// `DCM2_transform_2d::then_offset_2(delta, E)` (0xb18b70) on the slot of the state, as for
    /// [`Self::rigid_and_state_transforms`]. O(1).
    ///
    /// # Panics
    ///
    /// For a transform with a scale that is not of kind 0 (task B.5).
    fn geometry_then_offset_2(&mut self, g: Id<GNode>, delta: f64) {
        self.rigid_and_state_transforms(g, |t| crate::numeric::identity::then_offset_2(t, delta));
    }
}

/// The fields of a `DCM2_scale_data` (0x38 bytes, vtable 0xd8b478).
#[derive(Clone, Copy, Debug)]
pub(super) struct ScaleData {
    /// The scale of the scale transform (+40, its +0)
    scale: f64,
    /// The origin of the scale transform (+40, its +8)
    origin: Vec2,
    /// The scale node (+32, a `DCM2_v_node`: slot 371 of the scalable g node)
    node: ScaleNode,
    /// The sequence number of the scalable g node (+48): `leaving_equal_size` compares it with the hes nodes
    sequence: i32,
}

/// The data of a walk of this module and of [`super::affine_node`].
#[derive(Clone, Copy, Debug)]
pub(super) enum WalkData {
    /// A `DCM2_scalable_set_computing_object` (vtable 0xd8b650) with its scalable g node (+40)
    ComputingObject(Id<GNode>),
    /// A `DCM2_scale_data`
    Scale(ScaleData),
    /// A `DCM2_affine_set_computing_object` (vtable 0xd8b8c0) with its affine g node (+32)
    AffineComputingObject(Id<GNode>),
    /// A `DCM2_affine_failed` (vtable 0xd8ba60) with the three d nodes of its affine g node (+32 thru +48)
    AffineFailed([Option<Id<DNode>>; 3]),
    /// A `DCM2_affine_data` (vtable 0xd8b990) with the three d nodes and the transform (+56)
    AffineData([Option<Id<DNode>>; 3], AffineTransform),
    /// A `DCM2_affine_not_changed` (vtable 0xd8bb30) with the three d nodes, and `true` if it has a flag (+56)
    AffineNotChanged([Option<Id<DNode>>; 3], bool),
}

/// The caller node (`DCM2_ap_node`) of a node of a walk.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(super) enum WalkCaller {
    /// No caller node: the start of the walk, and the ends of the d nodes of the hes nodes of an equal size
    None,
    /// The bond of the node: the other bond of the d node that the walk came through
    Bond(Id<Bond>),
    /// The hes node of the internal dimension (given as its d node) that the walk came through to an equal size
    Hes(Id<DNode>),
}

/// A walk of this module: the data and its flag on the g nodes.
#[derive(Debug)]
pub(super) struct ScalableWalk {
    /// The data of the walk
    data: WalkData,
    /// The g nodes with the flag of the data
    flagged: HashSet<Id<GNode>>,
    /// The g nodes that `DCM2_affine_not_changed::g_hit` puts into its flag (+56), in the sequence of the walk
    pub(super) flag_inserts: Vec<Id<GNode>>,
}

impl ScalableWalk {
    /// A new walk with `data` and no flag. O(1).
    pub(super) fn new(data: WalkData) -> Self {
        Self {
            data,
            flagged: HashSet::new(),
            flag_inserts: Vec::new(),
        }
    }

    /// The name of the class of the data, for the texts of the stops. O(1).
    const fn name(&self) -> &'static str {
        match self.data {
            WalkData::ComputingObject(_) => "DCM2_scalable_set_computing_object",
            WalkData::Scale(_) => "DCM2_scale_data",
            WalkData::AffineComputingObject(_) => "DCM2_affine_set_computing_object",
            WalkData::AffineFailed(_) => "DCM2_affine_failed",
            WalkData::AffineData(..) => "DCM2_affine_data",
            WalkData::AffineNotChanged(..) => "DCM2_affine_not_changed",
        }
    }

    /// The address of `g_hit` of the data, for the texts of the stops. O(1).
    const fn address(&self) -> u32 {
        match self.data {
            WalkData::ComputingObject(_) => 0x26_ade0,
            WalkData::Scale(_) => 0x26_a9f0,
            WalkData::AffineComputingObject(_) => 0x26_ae00,
            WalkData::AffineFailed(_) => 0x26_a680,
            WalkData::AffineData(..) => 0x26_dc10,
            WalkData::AffineNotChanged(..) => 0x26_ce50,
        }
    }
}
