//! The affine g node of `DCM2_scalable` (0x95b740): `DCM2_affine_g_node` (0x240 bytes, vtable 0xdb3408, the
//! constructor 0x35ff20), and the `perform` of an affine search (`DCM2_affine_search::perform`, 0x95b510).
//!
//! # The node
//!
//! An affine search finds a subdiagram of free points and lines that has at most two dimensions that an affine
//! transform changes, and at most two angles (refer to `possible.rs` for the key of the cases). `perform` makes a
//! g node of the type 23 (`NOT_GEOMETRY`) for it, at the head of the resolved list, with the next sequence number of
//! the plan. The resolve of the recorded d nodes makes their bonds passive, thus the resolve of the subdiagram
//! continues with no such dimension, and the members of the subdiagram go into the plan before the node.
//!
//! The compute of the plan computes the members first. Then the compute of the node
//! (`DCM2_affine_g_node::compute`, 0x360d00) finds an affine transform (the module `affine_transform`) that gives the
//! dimensions their values, and applies it to each member (`DCM2_gm_affine`, 0x5bfc60).
//!
//! # The fields
//!
//! - +528, +536, +544: the three d nodes of the node, or null. +528 is the first angle, but only if the byte +564 is
//!   clear and the key is not 64. +536 is the second angle, or the first non-angle record. +544 is the second
//!   non-angle record.
//! - +552: the root of `DCM2_affine_transform::root` (0xb26f40), which is always 0.
//! - +556 and +560: the key and the output of `possible`.
//! - +564: the class (+136) of the search is not 0.
//! - +568: the first angle. `set_root` and `compute_transform` put it into +528 for their reads when +528 is null
//!   because of +564 or the key 64, and write null again after the reads.
//!
//! # The walks
//!
//! The constructor, the compute, `cannot_compute`, `not_changed`, and `reset_not_changed_transforms` use
//! `DCM2_g_node_util::all_connected` (0x60cc00) or `large_all_connected` (0x60cde0) with a data class of
//! `WalkData` of `scalable_node.rs`. The walk starts at the g node of the first bond of a d node of the node.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::Search;
use super::affine_transform::{self, AffineGeometries, AffineInput, AffineRecord, AffineTransform};
use super::scalable_node::{ScalableWalk, WalkCaller, WalkData};
use crate::compute::ComputeArgs;
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::{NodeList, move_to_list};
use crate::numeric::cache::a_dimension;
use crate::numeric::last_chance::LastChance;
use crate::system::failure::FlaggedNodes;
use crate::system::nodes::{Bond, DNode, GNode, Geometry};
use crate::system::{Partition, System};
use dcm_types::AppPtr;

/// The internal status 11 (`RESOLVED`).
const RESOLVED: i32 = 11;
/// The internal status 13 (`UNDER_DEF`) that `restore_graph` gives to a node with the status 11.
const UNDER_DEF: i32 = 13;
/// The internal status 10 (`NOT_CHANGED`).
const NOT_CHANGED: i32 = 10;
/// The type bits of the nodes that are not geometry (`DCM2_affine_data::g_hit` does not transform them).
const NOT_GEOMETRY_BITS: u32 = 0x0A70_3800;
/// The constraint type PERPENDICULAR (5): `perform` keeps the angle records of two perpendiculars in their order.
const PERPENDICULAR: i32 = 5;
/// The key 64 of `possible`: two angle records and no other record.
const KEY_TWO_ANGLES: i32 = 64;

/// The data of a `DCM2_affine_g_node`.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct AffineData {
    /// The d nodes +528, +536, and +544
    pub d: [Option<Id<DNode>>; 3],
    /// The root (+552)
    pub root: i32,
    /// The key of `possible` (+556)
    pub key: i32,
    /// The output of `possible` (+560)
    pub out: i32,
    /// The byte +564: the class (+136) of the search is not 0
    pub class: bool,
    /// The first angle (+568)
    pub first_angle: Option<Id<DNode>>,
}

/// The geometry reads of the computes of the transform: the slots of the geometries of the g nodes in the present
/// view.
struct NodeGeometries<'a, F: Application> {
    /// The system
    s: &'a System<F>,
}

impl<F: Application> AffineGeometries for NodeGeometries<'_, F> {
    type G = Id<GNode>;

    fn is_line(&self, g: Id<GNode>) -> bool {
        self.s.geometry(g).kind == GeometryKind::LINE
    }

    fn value(&self, g: Id<GNode>) -> Vec2 {
        let view = self.s.bond_globals().view;
        self.s.bond_geometry(g).value(&view)
    }

    fn direction(&self, g: Id<GNode>) -> Vec2 {
        let view = self.s.bond_globals().view;
        self.s.bond_geometry(g).line_direction(&view, true, true)
    }

    fn base_point(&self, g: Id<GNode>) -> Vec2 {
        let view = self.s.bond_globals().view;
        self.s.bond_geometry(g).line_base_point(&view)
    }
}

impl<F: Application> System<F> {
    /// `DCM2_affine_search::perform(R, U, ds, gd, mg)` (0x95b510) after a `possible` that is not −1. The result is
    /// `true` if the node is made. O(n + b) in the nodes and the bonds of the walk of the constructor.
    ///
    /// 1. `possible` again gives the key and the output. A result of −1 gives `false`.
    /// 2. With two angle records, the two records change places if the first is not a PERPENDICULAR.
    /// 3. The constructor ([`Self::make_affine_node`]) with the two first records (+88, +96), the two angle records
    ///    (+112, +120), the key, the output, and the class (+136). The node gets the next sequence number of the plan
    ///    (+2524) at +320.
    /// 4. Each record that is not an angle (the count +128) gets `DCM2_d_node::resolve(U)` (d node slot 250), and the
    ///    g node of its first bond and then the g node of the pair go to the head of the list `ds` (slot 20).
    /// 5. The same for the angle records (the count +132), but with two angles only the second, and with one angle
    ///    and a class that is not 0 none: then the result is `true` at once.
    ///
    /// # Panics
    ///
    /// Where `possible`, the constructor, and the resolve panic.
    pub(super) fn affine_perform(&mut self, p: Id<Partition>, search: &mut Search, ds: Id<NodeList<GNode>>) -> bool {
        let Some((key, out)) = self.affine_possible_key(search) else {
            return false;
        };
        let angles = search.affine_counts[1];
        if angles == 2 {
            let first = search.affine_angles[0].expect("the first angle record of the affine search");
            if self.d_nodes[first].kind.0 != PERPENDICULAR {
                search.affine_angles.swap(0, 1);
            }
        }
        let class = search.affine_counts[2] != 0;
        let [r0, r1, _] = search.affine_records;
        let [a0, a1] = search.affine_angles;
        let node = self.make_affine_node(p, [r0, r1, a0, a1], key, out, class);
        let partition = &mut self.partitions[p];
        self.g_nodes[node].sequence = partition.plan_counter;
        partition.plan_counter += 1;
        let unknown = self.partitions[p].unknown;
        let records = usize::try_from(search.affine_counts[0]).unwrap_or(0);
        for i in 0..records {
            let d = search.affine_records[i].expect("a recorded d node of the affine search");
            self.affine_resolve_record(p, d, unknown, ds);
        }
        for i in 0..usize::try_from(angles).unwrap_or(0) {
            let Some(d) = search.affine_angles[i] else {
                continue;
            };
            if angles == 2 && i % 2 == 0 {
                continue;
            }
            if angles == 1 && class {
                return true;
            }
            self.affine_resolve_record(p, d, unknown, ds);
        }
        true
    }

    /// The resolve of one record in `perform` (0x95b510): `DCM2_d_node::resolve(U)` (d node slot 250), then the g node
    /// of the first bond and the g node of its pair to the head of `ds`. O(b) for the moves of the dependents.
    fn affine_resolve_record(
        &mut self,
        p: Id<Partition>,
        d: Id<DNode>,
        unknown: Id<NodeList<GNode>>,
        ds: Id<NodeList<GNode>>,
    ) {
        self.d_node_resolve(p, d, unknown);
        for h in self.d_nodes[d].bonds {
            let end = self.bonds[h].g_node;
            move_to_list(&mut self.g_nodes, &mut self.g_lists, end, Some(ds), None);
        }
    }

    /// The constructor `DCM2_affine_g_node(R, d1, d2, a1, a2, key, out, class, gd, mg)` (0x35ff20) with the records
    /// `[d1, d2, a1, a2]` (two non-angle records and two angle records). O(n + b) in the nodes and the bonds of the
    /// walk.
    ///
    /// 1. The base g node constructor (0x5e4ee0) with no application pointer, the type 23 (`NOT_GEOMETRY`), and the
    ///    resolved list R: the node goes to the head of R.
    /// 2. `initialise_from_d_nodes(d1, d2, a1, a2)` (0x35fe00): +528 is a1 if the class is clear and the key is not
    ///    64, +536 is a2 or else d1, +544 is d2, and +568 is a1. `set_root` (0x35fcb0) writes the root
    ///    `DCM2_affine_transform::root` (0xb26f40), which is always 0, and reads only the d nodes.
    /// 3. The walk of a `DCM2_affine_set_computing_object` from the g node of the first bond of the last d node that is
    ///    not null (+544, then +536, then +528): each node with the status 1 or less gets the node as its computing
    ///    object (+304).
    /// 4. The status 11 (`RESOLVED`, slot 29).
    pub(super) fn make_affine_node(
        &mut self,
        p: Id<Partition>,
        records: [Option<Id<DNode>>; 4],
        key: i32,
        out: i32,
        class: bool,
    ) -> Id<GNode> {
        let [d1, d2, a1, a2] = records;
        let mut geometry = Geometry::new(GeometryKind::NOT_GEOMETRY, AppPtr::NULL, false);
        geometry.internal = true;
        let bonds = self.bond_lists.insert(NodeList::new());
        let node = self.insert_g_node(geometry, bonds);
        let resolved = self.partitions[p].resolved;
        move_to_list(&mut self.g_nodes, &mut self.g_lists, node, Some(resolved), None);
        let first = if !class && key != KEY_TWO_ANGLES { a1 } else { None };
        let data = AffineData {
            d: [first, a2.or(d1), d2],
            root: 0,
            key,
            out,
            class,
            first_angle: a1,
        };
        self.g_nodes[node].affine = Some(data);
        let start = data
            .d
            .iter()
            .rev()
            .flatten()
            .next()
            .map(|&d| self.d_first_end(d))
            .expect("the walk of initialise_from_d_nodes (0x35fe00) starts at a d node of the affine g node");
        let mut walk = ScalableWalk::new(WalkData::AffineComputingObject(node));
        self.scalable_walk(&mut walk, start, WalkCaller::None);
        self.set_node_status(node, RESOLVED);
        node
    }

    /// The data of the affine g node `g`.
    ///
    /// # Panics
    ///
    /// If `g` is not an affine g node.
    fn affine_data(&self, g: Id<GNode>) -> AffineData {
        self.g_nodes[g].affine.expect("an affine g node has its affine data")
    }

    /// The d nodes +528, +536, and +544 of the affine g node `g` that are not null, in this sequence. O(1).
    fn affine_d_nodes(&self, g: Id<GNode>) -> impl Iterator<Item = Id<DNode>> + use<F> {
        self.affine_data(g).d.into_iter().flatten()
    }

    /// The g node of the first bond (+120) of `d`. O(1).
    fn d_first_end(&self, d: Id<DNode>) -> Id<GNode> {
        self.bonds[self.d_nodes[d].bonds[0]].g_node
    }

    /// The g node of the pair of the first bond of `d`. O(1).
    fn d_second_end(&self, d: Id<DNode>) -> Id<GNode> {
        self.bonds[self.d_nodes[d].bonds[1]].g_node
    }

    /// `DCM2_affine_g_node::propagate_from()` (0x35fb40) of the affine g node `g`: the g node of the first bond of the
    /// first d node that is not null (+528, then +536, then +528), or `None`. O(1).
    pub(crate) fn affine_propagate_from(&self, g: Id<GNode>) -> Option<Id<GNode>> {
        self.affine_d_nodes(g).next().map(|d| self.d_first_end(d))
    }

    /// The start of the walks of the compute, `cannot_compute`, and `not_changed`: [`Self::affine_propagate_from`].
    ///
    /// # Panics
    ///
    /// For a node with no d node: the original walks from null.
    fn affine_walk_start(&self, g: Id<GNode>) -> Id<GNode> {
        self.affine_propagate_from(g)
            .expect("the walk of an affine g node starts at the g node of a d node (a call on null)")
    }

    /// `DCM2_affine_g_node::compute(args)` (slot 185, 0x360d00). The result is `true` for a success. O(n + b) in the
    /// nodes and the bonds of the walk.
    ///
    /// 1. A node that is not `RESOLVED`: `restore_graph` ([`Self::affine_restore_graph`]), and the result is `true`.
    /// 2. s = the smallest status of the ends of the d nodes (16 with no d node). Then `restore_graph`.
    /// 3. s = 0: in the normal pass, each d node gets the status 0 (slot 29). The result is `true`.
    /// 4. s from 1 thru 5: in the normal pass, the walk of a `DCM2_affine_failed` from `propagate_from`. The result is
    ///    `true`.
    /// 5. s from 6 thru 10: slot 69 (`set_not_changed(true)`). The result is `true`.
    /// 6. s = 11: `false`.
    /// 7. Else `compute_transform` (0x35ffd0). A result of −1 or 0 gives `false`. A
    ///    transform that is not the identity (+64 clear) marks an incremental compute (`mark_incremental`), and then
    ///    the walk of a `DCM2_affine_data` with the transform from `propagate_from` moves each member. The result is
    ///    `true`.
    ///
    /// # Panics
    ///
    /// Where the steps panic.
    pub fn affine_compute(&mut self, g: Id<GNode>, args: &ComputeArgs) -> bool {
        if self.s_status(g) != RESOLVED {
            self.affine_restore_graph(g);
            return true;
        }
        let nodes: Vec<Id<DNode>> = self.affine_d_nodes(g).collect();
        let status = nodes
            .iter()
            .flat_map(|&d| [self.d_first_end(d), self.d_second_end(d)])
            .map(|e| self.s_status(e))
            .fold(16, i32::min);
        self.affine_restore_graph(g);
        match status {
            0 => {
                if args.normal_pass {
                    for d in nodes {
                        self.set_d_status(d, 0);
                    }
                }
                true
            }
            1..=5 => {
                if args.normal_pass {
                    self.affine_cannot_compute(g);
                }
                true
            }
            6..=10 => {
                self.set_not_changed(g, true);
                true
            }
            RESOLVED => false,
            _ => {
                let mut t = AffineTransform::default();
                if matches!(self.affine_compute_transform(g, &mut t), -1 | 0) {
                    return false;
                }
                if !t.identity {
                    if args.incremental {
                        self.mark_incremental(g);
                    }
                    let start = self.affine_walk_start(g);
                    let data = WalkData::AffineData(self.affine_data(g).d, t);
                    self.scalable_walk(&mut ScalableWalk::new(data), start, WalkCaller::None);
                }
                true
            }
        }
    }

    /// `DCM2_affine_g_node::compute_transform(T)` (0x35ffd0) of the affine g node `g` into `t`. The result is the
    /// result of `DCM2_affine_transform::compute` (0xb28a40, [`affine_transform::compute`]), or 0 if slot 156 of a d
    /// node fails. O(1).
    ///
    /// With the byte +564 or the key 64, +528 is +568 for the reads, and null again after them. For each d node, slot
    /// 156 (`effective_value`) gives its value. A failure gives 0 at once, and then +528 keeps +568, as in the
    /// original. The data (slot 40) gives the root of the chirality 1, and the tolerances are the manager globals
    /// +88, +96, and +104.
    ///
    /// # Panics
    ///
    /// Where slot 156 and the compute panic.
    fn affine_compute_transform(&mut self, g: Id<GNode>, t: &mut AffineTransform) -> i32 {
        let mut data = self.affine_data(g);
        let swap = data.class || data.key == KEY_TWO_ANGLES;
        if swap {
            data.d[0] = data.first_angle;
            self.g_nodes[g].affine = Some(data);
        }
        let mut records = [None; 3];
        for (i, d) in data.d.into_iter().enumerate() {
            let Some(d) = d else {
                continue;
            };
            let (valid, value) = self.d_effective_value_writes(d);
            if !valid {
                return 0;
            }
            records[i] = Some(AffineRecord {
                ends: [self.d_first_end(d), self.d_second_end(d)],
                value,
                root: self.d_nodes[d].data.root(1),
            });
        }
        if swap {
            data.d[0] = None;
            self.g_nodes[g].affine = Some(data);
        }
        let r = self.globals.resolutions;
        let input = AffineInput {
            records,
            key: data.key,
            out: data.out,
            tolerances: [r.linear, r.angular, r.relative],
        };
        affine_transform::compute(&NodeGeometries { s: self }, &input, t)
    }

    /// `DCM2_affine_g_node::restore_graph()` (slot 186, 0x35e220) of the affine g node `g`. O(h + b) in the hes nodes
    /// and the bonds of the equal sizes of the d nodes.
    ///
    /// 1. `activate_transient_bonds` (slot 214, [`Self::affine_activate_transient_bonds`]).
    /// 2. `restore_subgraphs` (slot 187, [`Self::affine_restore_subgraphs`]).
    /// 3. A node with the status 11 gets the status 13 (slot 29).
    pub fn affine_restore_graph(&mut self, g: Id<GNode>) {
        self.affine_activate_transient_bonds(g);
        self.affine_restore_subgraphs(g);
        if self.s_status(g) == RESOLVED {
            self.set_node_status(g, UNDER_DEF);
        }
    }

    /// `DCM2_affine_g_node::activate_transient_bonds()` (slot 214, 0x35caf0): slot 53 (`make_active`) and slot 272
    /// (`activate_transient_bonds`) of each d node. O(h + b).
    pub fn affine_activate_transient_bonds(&mut self, g: Id<GNode>) {
        for d in self.affine_d_nodes(g).collect::<Vec<_>>() {
            self.make_active_internal(d);
            self.d_activate_transient_bonds(d);
        }
    }

    /// `DCM2_affine_g_node::passify_transient_bonds()` (slot 213, 0x35d600): `DCM2_d_node::make_passive` (0x4077b0)
    /// and slot 271 (`passify_transient_bonds`) of each d node. O(h + b).
    pub fn affine_passify_transient_bonds(&mut self, g: Id<GNode>) {
        for d in self.affine_d_nodes(g).collect::<Vec<_>>() {
            self.make_passive(d);
            self.d_passify_transient_bonds(d);
        }
    }

    /// `DCM2_affine_g_node::restore_subgraphs()` (slot 187, 0x35cab0): slot 62 (`restore_subgraph`) of each d node.
    /// O(h + b).
    pub fn affine_restore_subgraphs(&mut self, g: Id<GNode>) {
        for d in self.affine_d_nodes(g).collect::<Vec<_>>() {
            self.restore_subgraph(d);
        }
    }

    /// The part of `DCM2_affine_g_node::set_not_changed(reset)` (slot 69, 0x35d080) before the base function: each d
    /// node gets `DCM2_v_node::set_not_changed` (slot 30 with 10). O(1).
    pub(crate) fn affine_set_d_not_changed(&mut self, g: Id<GNode>) {
        for d in self.affine_d_nodes(g).collect::<Vec<_>>() {
            self.set_worse_d_status(d, NOT_CHANGED);
        }
    }

    /// `DCM2_affine_g_node::cannot_compute()` (0x35fc10): the walk of a `DCM2_affine_failed` from `propagate_from`.
    /// Each node of the walk with a status that is not 11 gets the status 1 (slot 30) and slot 241
    /// (`reset_geometry_transform(true)`), and each d node of the walk gets the status 1. O(n + b).
    fn affine_cannot_compute(&mut self, g: Id<GNode>) {
        let start = self.affine_walk_start(g);
        let data = WalkData::AffineFailed(self.affine_data(g).d);
        self.scalable_walk(&mut ScalableWalk::new(data), start, WalkCaller::None);
    }

    /// `DCM2_affine_g_node::not_changed(a1, other, a3, flag)` (slot 72, 0x361040): the walk of a
    /// `DCM2_affine_not_changed` with `flag` from `propagate_from`. The other arguments are not read. O(n + b).
    ///
    /// Each node of the walk with a status that is not 11 gets slot 69 (`set_not_changed`): with `flag`, with `true`,
    /// and the node goes into `flag`. Without `flag`, with `false`. Each d node of the walk gets the status 10.
    pub(crate) fn affine_not_changed(&mut self, g: Id<GNode>, flag: Option<&mut FlaggedNodes>) {
        let start = self.affine_walk_start(g);
        let data = WalkData::AffineNotChanged(self.affine_data(g).d, flag.is_some());
        let mut walk = ScalableWalk::new(data);
        self.scalable_walk(&mut walk, start, WalkCaller::None);
        if let Some(flag) = flag {
            flag.extend(walk.flag_inserts);
        }
    }

    /// `DCM2_affine_g_node::not_consistent(s)` (slot 74, 0x35d3d0). O(k (n + b) log n) for k directed d nodes. For
    /// each d node:
    ///
    /// - A directed d node (slot 82, `directed`): slot 72 (`not_changed(false, null, false, null)`) of the g node of
    ///   its first bond, then `not_consistent_between` with the two ends and `s`.
    /// - Else slot 30 (`set_worse_status`) with `s` of the d node, then of its first end, then of its second end.
    pub(crate) fn affine_not_consistent(&mut self, g: Id<GNode>, s: i32) {
        for d in self.affine_d_nodes(g).collect::<Vec<_>>() {
            let (e1, e2) = (self.d_first_end(d), self.d_second_end(d));
            if self.d_directed(d) {
                self.not_changed(e1, false, None, false, None);
                self.not_consistent_between_ends(e1, e2, s);
            } else {
                self.set_worse_d_status(d, s);
                self.set_worse_g_status(e1, s);
                self.set_worse_g_status(e2, s);
            }
        }
    }

    /// `DCM2_affine_g_node::enter_lc_subdiag(flag, stack, seed)` (slot 221, 0x670a70). O(1) plus the slots of the
    /// ends.
    ///
    /// A null +528 gives `false`. Else the g node of the first bond of +528 becomes the seed (the third argument).
    /// Then, for each d node from +528 until the first null: slot 221 of its first end and then of its second end,
    /// with no seed. The first `false` gives `false`.
    pub(crate) fn affine_enter_lc_subdiag(&mut self, g: Id<GNode>, lc: &mut LastChance) -> bool {
        let data = self.affine_data(g);
        let Some(first) = data.d[0] else {
            return false;
        };
        lc.sub.seed = self.d_first_end(first);
        for d in data.d.into_iter().map_while(|d| d) {
            let (e1, e2) = (self.d_first_end(d), self.d_second_end(d));
            if !self.enter_lc_subdiag(e1, lc, false) || !self.enter_lc_subdiag(e2, lc, false) {
                return false;
            }
        }
        true
    }

    /// The erase of an affine g node in `DCM2_g_node::clean_up` (0x5fb440): `system(true)` (slot 55, 0x35c7b0) gives
    /// 1, thus slot 21 (the base `DCM2_g_node::erase`, 0x5fb5b0) erases the node, as for a scalable g node. The
    /// destructor (0x35cd20) is the base destructor. O(1).
    ///
    /// # Panics
    ///
    /// If the node is not an affine g node, or if it has a bond.
    pub(crate) fn erase_affine_node(&mut self, g: Id<GNode>) {
        let _ = self.affine_data(g);
        let list = self.g_nodes[g].bonds;
        assert!(
            self.bond_lists[list].is_empty(),
            "the erase of an affine g node with a bond (0x5fb5b0) is not in the slice"
        );
        move_to_list(&mut self.g_nodes, &mut self.g_lists, g, None, None);
        let node = self.g_nodes.remove(g).expect("the node is in the arena");
        self.bond_lists.remove(list);
        self.geometries.remove(node.geometry);
    }

    /// `DCM2_affine_failed::g_hit(g)` (0x26a680): a status that is not 11 gives slot 30 (`set_worse_status`) with 1,
    /// slot 241 (`reset_geometry_transform(true)`), and `true`. O(1).
    pub(super) fn affine_failed_g_hit(&mut self, g: Id<GNode>) -> bool {
        if self.s_status(g) == RESOLVED {
            return false;
        }
        self.set_worse_g_status(g, 1);
        self.reset_geometry_transform(g);
        true
    }

    /// `DCM2_affine_not_changed::g_hit(g)` (0x26ce50) with or without the flag (+56): a status that is not 11 gives
    /// slot 69 (`set_not_changed`) with `flag`, and `true`. The caller puts the node into the flag. O(r) in the radius
    /// bonds.
    pub(super) fn affine_not_changed_g_hit(&mut self, g: Id<GNode>, flag: bool) -> bool {
        if self.s_status(g) == RESOLVED {
            return false;
        }
        self.set_not_changed(g, flag);
        true
    }

    /// `DCM2_affine_data::g_hit(g)` (0x26dc10): the status 11 gives `false`. A transform that is not the identity
    /// (+64 clear) moves a node with no type bit of 0xA703800 (`DCM2_gm_affine(T, geometry, true)`,
    /// [`Self::gm_affine`]). The read of `DCM2_geometry::transform` with an identity that follows writes only into a
    /// local, thus the port does not do it. The result is `true`. O(1).
    pub(super) fn affine_data_g_hit(&mut self, t: &AffineTransform, g: Id<GNode>) -> bool {
        if self.s_status(g) == RESOLVED {
            return false;
        }
        if !t.identity && self.geometry(g).type_bit & NOT_GEOMETRY_BITS == 0 {
            self.gm_affine(t, g);
        }
        true
    }

    /// `DCM2_affine_base::d_hit(h)` (0x26ad00) of `DCM2_affine_data` with the d nodes `nodes` of the data: `true` for a
    /// d node of the data. Else a dimension (`DCM2_v_node::a_dimension`, 0xb86360) gives `false`, and a passive bond
    /// with a passive pair also gives `false`. O(1).
    pub(super) fn affine_base_d_hit(&self, nodes: [Option<Id<DNode>>; 3], h: Id<Bond>) -> bool {
        let d = self.bonds[h].d_node;
        if nodes.contains(&Some(d)) {
            return true;
        }
        let pair = self.bonds[h].pair.expect("a bond of a d node has a pair (+64)");
        if self.bonds[h].passive && self.bonds[pair].passive {
            return false;
        }
        !a_dimension(self.d_nodes[d].kind)
    }

    /// `d_hit(h)` of `DCM2_affine_failed` (0x26d150, `status` 1) and of `DCM2_affine_not_changed` (0x26cfa0, `status`
    /// 10). O(1).
    ///
    /// `false` if the partner (the g node of the pair) has the status 11, or if the d node is not a d node of the data
    /// and its two bonds are passive or it is a dimension. Else slot 30 (`set_worse_status`) of the d node with
    /// `status`, and `true`.
    pub(super) fn affine_status_d_hit(&mut self, nodes: [Option<Id<DNode>>; 3], h: Id<Bond>, status: i32) -> bool {
        let d = self.bonds[h].d_node;
        let pair = self.bonds[h].pair.expect("a bond of a d node has a pair (+64)");
        let blocked = !nodes.contains(&Some(d))
            && ((self.bonds[h].passive && self.bonds[pair].passive) || a_dimension(self.d_nodes[d].kind));
        if blocked || self.s_status(self.bonds[pair].g_node) == RESOLVED {
            return false;
        }
        self.set_worse_d_status(d, status);
        true
    }

    /// `DCM2_gm_affine(T, geometry, true)` (0x5bfc60). O(1).
    ///
    /// - A point (the type 0): q = slot 169 (`value(true)`), and the geometry moves by `T.apply(q) − q`
    ///   (`DCM2_geometry::then_translate(v, true)`, 0x5ba830).
    /// - A line (the type 1): b = slot 51 (`line_base_point(true)`) and d = slot 52 (`line_direction(true, true)`).
    ///   The images p = T.apply(b) and r = T.apply(b + d) give the new direction n = `D3U_normalise(r − p)`. The
    ///   geometry turns about b (`DCM2_geometry::then_rotate(b, n × d, n · d, true)`, 0x5ba9b0, with the resolutions
    ///   of the manager globals), and then moves by p − b.
    /// - Each other type does not change.
    fn gm_affine(&mut self, t: &AffineTransform, g: Id<GNode>) {
        let view = self.bond_globals().view;
        match self.geometry(g).kind {
            GeometryKind::POINT => {
                let q = self.bond_geometry(g).value(&view);
                let image = t.apply(q);
                self.geometry_then_translate(g, Vec2::new(image.x - q.x, image.y - q.y));
            }
            GeometryKind::LINE => {
                let geometry = self.bond_geometry(g);
                let b = geometry.line_base_point(&view);
                let d = geometry.line_direction(&view, true, true);
                let tip = Vec2::new(b.x + d.x, b.y + d.y);
                let p = t.apply(b);
                let r = t.apply(tip);
                let n = Vec2::new(r.x - p.x, r.y - p.y).normalised();
                let dot = n.dot(d);
                let cross = n.cross(d);
                let res = self.globals.resolutions;
                self.rigid_and_state_transforms(g, |x| {
                    x.then_rotate_composed(b, cross, dot, res.linear, res.angular, res.relative);
                });
                self.geometry_then_translate(g, Vec2::new(p.x - b.x, p.y - b.y));
            }
            _ => {}
        }
    }
}
