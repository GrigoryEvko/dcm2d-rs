//! The walks over the connected nodes of the failure statuses: `DCM2_g_node_util::large_all_connected` (0x60cde0)
//! with the data `DCM2_not_changed_data`, `DCM2_reset_transforms_data`, and `DCM2_not_consistent_data`, and the walks
//! of `jiggle_unresolved_list` (0x648b70) with `DCM2_seek_fixed_data` and `DCM2_transform_unresolved_data`.
//!
//! # The walk
//!
//! `large_all_connected(start, data, stack, release, null)` keeps a stack of nodes and a stack of caller bonds (the
//! `DCM2_ap_node` of each node). It removes the node at the top of the stack and puts it on its visit list the first
//! time. Then it calls slot 36 (`all_connected`) of the node with a `DCM2_next_depth_search`. Slot 36 gives the next
//! nodes with `next(g, bond)`. `collect_nodes` (0x2708e0) pushes them in the opposite sequence. Thus the walk removes
//! the first next node first.
//!
//! - The slot 36 of a g node (0x2834a0) calls `DCM2_g_node_data::all_connected` (0x5df9b0). A node with the flag of
//!   the data stops there. If the node has no flag, it gets the flag and slot 3 (`g_hit`) of the data. If `g_hit`
//!   gives `true`, `all_con_hn` (0x5df770) does the bonds of the node. Then the split children (slot 11 of the data),
//!   the split parent (slot 10), and the position-only partner (slot 13) can go into the walk. Then `all_con_hr`
//!   (0x5df600) does the radius bonds, and a bond of a renormalised d node gets slot 12 (`renormalised_bond_hit`).
//!   Last, the cf list (+344) can give its e nodes and the d node of a variable (slot 8, `v_hit`). The computing
//!   object (+304) gets slot 14 (`computing_object_hit`) before `all_con_hr`.
//! - The slot 36 of a resolved set (0x2695d0) gives the members of its supports.
//! - A d node with a variable (+128) can give the variable g node (slot 7, `variable_v_hit`) in `all_con_hn`.
//! - The slot 36 of a d node (0x3fe1c0) gives the g nodes of its two bonds, with the caller bond of the d node.
//! - The slot 36 of an e node (0x458b10) gives the g nodes of its terms after slot 6 (`e_hit`).
//!
//! # The fields that are null in the port
//!
//! A member of a set g node gives its set (`my_set`, slot 9 of the data) before `all_con_hr`, and the slot 36 of a set
//! g node (0x269640) gives its members. The offset list (+192) gives the offsets of a node, and an offset node also gives
//! the root of its offset tree (`DCM2_offset_g_node_data::all_connected`, 0x769c90).
//! An r node has no variable (+128), and a d node has no equal size (+288). Slot 82 of a plain d node
//! (`prune_angle_component`, 0x3fe240) and slot 159 of a plain r node (`renormalise_r_node`, 0x287ae0) give 0. The
//! split data (+112) of a node gives its split children and its split parent ([`crate::system::split_off::SplitNodes`]).
//! Thus the walk of the port has only the steps above. A g node with a type bit of 0xA703800 (a node that is not a
//! geometry) goes through the same steps if its class has the base slots of the walk: the pattern, midpoint,
//! symmetry, and equal relative transform stars, the linear pattern node, the chain, and the variable g node. A resolved set and an equal size have
//! their own slot 36. The other nodes that are not a geometry stop the port.
//!
//! A numeric node (`DCM2_numerical_g_node`) has its own slots 72, 73, and 74. The module `numerical` holds them. Slots
//! 72 and 73 give the call to a member, thus the walks start at a member.
//!
//! # The sequence of the visits
//!
//! The port keeps the two stacks of the original. Thus the visits and the writes occur in the sequence of the
//! original. The results do not depend on that sequence. Each write is `set_worse_status` with a constant value, the
//! value 0, a node that goes into a flag, or a transform that gets a value from the slots of its own node. And each
//! hit makes its decision from data that no hit writes: the fixed state, the passive states, the types, and the flag
//! of `not_changed`.

use std::collections::BTreeSet;

use dcm_frustum::app::Application;

use super::{FIND_STATUS, FlaggedNodes, NOT_CONSISTENT_DIMENSIONS};
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::nodes_of;
use crate::model::transform::Transform2d;
use crate::system::System;
use crate::system::decomposition::scalable_node::{ScalableData, ScaleNode};
use crate::system::e_node::{CfOwner, ENode};
use crate::system::nodes::{Bond, DNode, FixedState, GNode, VNode};

/// The internal status `NOT_CHANGED` (10).
const NOT_CHANGED: i32 = 10;
/// The constraint types that `d_hit` of `DCM2_not_changed_data` and of `DCM2_reset_transforms_data` always accepts:
/// 72 (`EQUAL_T`), 13 (`EQUAL_DISTANCE`), and 17 (`EQUAL_PARAMETER`).
const ALWAYS_HIT_TYPES: [i32; 3] = [72, 13, 17];
/// Bit 13 of the d node flag word +296 (the byte +297, bit 5): `d_hit` always accepts the d node.
const ALWAYS_HIT_FLAG: u32 = 0x2000;
/// Bit 0 of the d node flag word +296: a bond of the resolvable set type 1 (`resolvable_set_bond`, 0x406ac0).
const RESOLVABLE_SET_BOND: u32 = 1;
/// The type bits of the sets (types 7 thru 10) in `DCM2_d_node::internal_to_set` (0x404ad0).
const SET_TYPE_BITS: u32 = 0x0400_0380;
/// The constraint type 25 (`CURVE_LENGTH`): a d node of this type with its two ends on one g node has a solve object.
const CURVE_LENGTH: i32 = 25;
/// The constraint type 46 (`PARAMETER_VALUE`): `internal_to_set` (0x404ad0) also asks the d nodes of its p nodes.
const PARAMETER_VALUE: i32 = 46;

/// A node on the stack of `large_all_connected`: a `DCM2_s_node` of the slice.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Debug)]
enum WalkNode {
    /// A geometry node
    G(Id<GNode>),
    /// A dimension node: the partner of a bond, or the d node of the cf list of its variable (`next(v_node)`)
    D(Id<DNode>),
    /// An equation node of the cf list of a term (`next(v_node)`)
    E(Id<ENode>),
}

/// The hits of the subclass of `DCM2_all_connected_data`: slot 3 (`g_hit`), slot 4 (`d_hit`), and slot 5 (`r_hit`).
#[derive(Debug)]
enum Hits<'a> {
    /// `DCM2_not_changed_data` (constructor 0x26e3f0)
    NotChanged {
        /// The byte +32: write 0 into each under-defined bit set (+508) that is not −1
        underdefined: bool,
        /// The byte +33: accept each d node
        all_dimensions: bool,
        /// The flag +40, or `None` for null
        flag: Option<&'a mut FlaggedNodes>,
    },
    /// `DCM2_reset_transforms_data` (vtable 0xd8ad28), with the flag of `not_changed` at +32
    ResetTransforms(&'a FlaggedNodes),
    /// `DCM2_not_consistent_data` (constructor 0x26e510), with the status at +32
    NotConsistent(i32),
    /// `DCM2_seek_fixed_data` (constructor 0x26e550, vtable 0xd8aec8)
    SeekFixed {
        /// The count of the unmovable nodes (+32)
        count: i32,
        /// The last unmovable node (+40)
        last: Option<Id<GNode>>,
    },
    /// `DCM2_transform_unresolved_data` (constructor 0x26f460, vtable 0xd8bf40), with the transform at +32
    TransformUnresolved(Transform2d),
    /// `DCM2_soft_reference_data` (constructor 0x26e6e0, vtable 0xd8b138)
    SoftReference {
        /// The number of the walk (+32)
        number: i32,
        /// The byte +36: the second call of `process_soft_reference`. An angle d node stops the walk.
        second: bool,
        /// The body freedom (+40)
        freedom: crate::system::soft_reference::BodyFreedom,
    },
    /// `DCM2_reset_int_data` (constructor 0x26e750, vtable 0xd8b208)
    ResetInt,
    /// `DCM2_transform_all_data(T, rotate)` (constructor 0x26e780, vtable 0xd8b2d8), with the transform at +40 and
    /// the byte +32 (`!rotate`: an angle d node stops the walk)
    TransformAll(Transform2d, bool),
    /// `DCM2_collect_bonds_on_set(stack, 0, flags)` (constructor 0x26f300, vtable 0xd8bda0), with the bond stack
    /// (+32) in the sequence of the pushes. The bond type (+40) is 0.
    CollectBondsOnSet(Vec<Id<Bond>>),
}

/// The state of a `DCM2_seek_fixed_data` (constructor 0x26e550) through its walks: the flag of the data (+8), the
/// count of the unmovable nodes (+32), and the last unmovable node (+40).
///
/// `jiggle_unresolved_list` (0x648b70) keeps one data for all its walks. Thus the flag and the count do not go back
/// to their start values between two walks.
#[derive(Debug, Default)]
pub struct SeekFixed {
    /// The g nodes with the flag of the data (+8)
    pub marked: FlaggedNodes,
    /// The count of the unmovable nodes (+32). The constructor writes 0.
    pub count: i32,
    /// The last unmovable node (+40). The constructor writes null.
    pub last: Option<Id<GNode>>,
}

/// The data of one walk: the hits and the flag of the data.
#[derive(Debug)]
struct Walk<'a> {
    /// The hits
    hits: Hits<'a>,
    /// The g nodes with the flag of the data (+8). `DCM2_g_node_data::all_connected` stops at such a node.
    marked: FlaggedNodes,
    /// The e nodes with the flag of the data. `DCM2_e_node::all_connected` (0x458b10) stops at such a node.
    marked_e: BTreeSet<Id<ENode>>,
}

impl Walk<'_> {
    /// Remove the flag of the data from each g node and each e node of a visit list. O(v log n).
    fn unmark(&mut self, visits: &[WalkNode]) {
        for v in visits {
            match v {
                WalkNode::G(g) => {
                    self.marked.remove(g);
                }
                WalkNode::E(e) => {
                    self.marked_e.remove(e);
                }
                WalkNode::D(_) => {}
            }
        }
    }
}

/// The caller node (`DCM2_ap_node`) of a node on the stack of `large_all_connected`.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Caller {
    /// A bond: the other bond of the d node of the walk
    Bond(Id<Bond>),
    /// The hes node of an internal equal dimension (slot 76 of the d node), here its d node: the caller of its equal
    /// size (slot 77)
    Hes(Id<DNode>),
}

impl Caller {
    /// The bond of the caller node, or `None` for a hes node. O(1).
    const fn bond(caller: Option<Self>) -> Option<Id<Bond>> {
        match caller {
            Some(Self::Bond(h)) => Some(h),
            Some(Self::Hes(_)) | None => None,
        }
    }
}

/// The next nodes of one call of slot 36, in the sequence of the `next` calls, each with its caller node.
type NextNodes = Vec<(WalkNode, Option<Caller>)>;

impl<F: Application> System<F> {
    /// `DCM2_g_node::not_changed(a1, other, a3, flag)` (slot 72, 0x931530). O((n + b) log n) in the nodes and the
    /// bonds that the walk goes to.
    ///
    /// The function makes a `DCM2_not_changed_data` with `a1` (+32), `a3` (+33), and `flag` (+40). Then it calls
    /// `large_all_connected` from `g`, and from `other` if it is not null, with the same data. The flag of the data
    /// stays on the nodes between the two walks. Thus the second walk does not give `g_hit` to a node again. Last, the
    /// function removes the flag of the data from each node of the two visit lists.
    ///
    /// - Each g node of the walk gets slot 69 (`set_not_changed`). The node gets the status 10 (`NOT_CHANGED`) if its
    ///   status is more than 10. The r nodes of its active radius bonds get the same status. Without `flag`, a movable
    ///   node also gets slot 241 (`reset_geometry_transform`). With `flag`, the node goes into `flag`.
    /// - With `a1`, the under-defined bit set (+508) of each g node of the walk becomes 0, unless it is −1.
    /// - The walk goes through the free g nodes only (+140 is 2). A fixed or a frozen node gets `g_hit`, but the walk
    ///   stops there.
    /// - A d node gets the status 10 and takes the walk to its partner if one of its two bonds is active. The byte
    ///   +33, the types 72, 13, and 17, and bit 13 of the flag word +296 give the same result.
    ///
    /// # Panics
    ///
    /// For a node that is not a geometry, or a d node in a set (task B.5). For slot 241 on a transform with a scale
    /// that is not the identity (task B.5).
    ///
    /// Slot 72 of a resolved set (0x911690) calls this function on the member of its first support
    /// ([`Self::set_first_member`]). Slot 72 of a numeric node (0x35d940) calls it on the first member that is not an
    /// equal size (`numerical_first_member`). Slot 72 of a symmetric pair (0xae25b0) marks the two ends of its star
    /// and the star, and calls it on `gact` of the star. Slot 72 of a scalable g node (0x35c920) calls slot 72 of the
    /// first end of its scale d node (the bond +120), with the second end as `other`. Slot 72 of a ladder resolved set
    /// (0xae4df0) is [`Self::ladder_set_not_changed`].
    pub fn not_changed(
        &mut self,
        g: Id<GNode>,
        a1: bool,
        other: Option<Id<GNode>>,
        a3: bool,
        flag: Option<&mut FlaggedNodes>,
    ) {
        if let Some((_, end)) = self.r_scalable_end(g) {
            // `DCM2_r_scalable_g_node::not_changed` (0x35c9d0): slot 72 of the g node of the radius bond of its scale r
            // node, with the same arguments.
            self.not_changed(end, a1, other, a3, flag);
            return;
        }
        if let Some(d) = self.d_scalable_node(g) {
            let [h1, h2] = self.d_nodes[d].bonds;
            let (first, second) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
            self.not_changed(first, a1, Some(second), a3, flag);
            return;
        }
        if self.g_nodes[g].affine.is_some() {
            self.affine_not_changed(g, flag);
            return;
        }
        if let Some(member) = self.numerical_first_member(g) {
            // `DCM2_numerical_g_node::not_changed` (slot 72, 0x35d940): slot 72 of the member with the same arguments.
            if let Some(member) = member {
                self.not_changed(member, a1, other, a3, flag);
            }
            return;
        }
        if let Some(targets) = self.marker_targets(g) {
            let mut flag = flag;
            for x in targets {
                self.not_changed(x, a1, other, a3, flag.as_deref_mut());
            }
            return;
        }
        if let Some(pair) = self.g_nodes[g].symmetric_pair.as_deref() {
            // `DCM2_symmetric_pair::not_changed` (slot 72, 0xae25b0): slot 69 (`set_not_changed`) of `gact` and then
            // of `goth` of the star (+544), with `reset` if no flag object is given. Then slot 30
            // (`set_worse_status`) of the star with 10, and slot 72 of `gact` with the same arguments. The symmetry
            // star has the base slots 30, 69, and 72 (read in the vtable 0xe1e4e8).
            let star = pair.star;
            let reset = flag.is_none();
            let (gact, goth) = (self.gact_node(star), self.goth_node(star));
            self.set_not_changed(gact, reset);
            self.set_not_changed(goth, reset);
            self.set_worse_g_status(star, NOT_CHANGED);
            let gact = self.gact_node(star);
            self.not_changed(gact, a1, other, a3, flag);
            return;
        }
        if self.g_nodes[g].ladder_set.is_some() {
            self.ladder_set_not_changed(g, a1, other, a3, flag);
            return;
        }
        self.stop_at_pair_slot(g, 72);
        let g = if self.g_nodes[g].set.is_some() {
            self.set_first_member(g)
        } else {
            g
        };
        let mut walk = Walk {
            hits: Hits::NotChanged {
                underdefined: a1,
                all_dimensions: a3,
                flag,
            },
            marked: FlaggedNodes::new(),
            marked_e: BTreeSet::new(),
        };
        let mut visits = self.large_all_connected(WalkNode::G(g), &mut walk);
        if let Some(other) = other {
            visits.extend(self.large_all_connected(WalkNode::G(other), &mut walk));
        }
        walk.unmark(&visits);
    }

    /// `DCM2_g_node::reset_not_changed_transforms(flag)` (slot 73, 0x930db0). O((n + b) log n) in the nodes and the
    /// bonds that the walk goes to.
    ///
    /// The function calls `large_all_connected` from `g` with a `DCM2_reset_transforms_data` and `release`. The walk
    /// goes through the free g nodes and the d nodes with an active bond, as the walk of `not_changed` does. Each node
    /// of the walk that is in `flag` gets slot 241 (`reset_geometry_transform(true)`, 0x591810), if slot 94
    /// (`unmovable`) gives `false`.
    ///
    /// Slot 241 puts the transform of the state back to its value before the compute. In the state 4, slot 0 becomes
    /// the inverse of slot 1. Thus the read of the state (slot 0 ∘ slot 1) is the identity, and the output gives no
    /// `transform` callback for the node. In the other states, the slot of the state becomes the identity, or the
    /// inverse of slot 1 for the states 5, 8, and 13.
    ///
    /// The original also removes each node of slot 241 from `flag`. Each node gets `g_hit` one time, and the caller
    /// does not read `flag` again. Thus the port does not change `flag`.
    ///
    /// # Panics
    ///
    /// For a node that is not a geometry, or a d node in a set (task B.5). For a transform with a scale that is not
    /// the identity, and for the identity of the types 8 and 9 (task B.5).
    ///
    /// Slot 73 of a resolved set (0x9116c0) calls this function on the member of its first support
    /// ([`Self::set_first_member`]). Slot 73 of a numeric node (0x35d8a0) calls it on the first member that is not an
    /// equal size (`numerical_first_member`). Slot 73 of a scalable g node with a scale d node (0x35d230) walks from
    /// the g node of the first bond of its scale d node.
    pub fn reset_not_changed_transforms(&mut self, g: Id<GNode>, flag: &FlaggedNodes) {
        if let Some((_, end)) = self.r_scalable_end(g) {
            // `DCM2_r_scalable_g_node::reset_not_changed_transforms` (0x35ca00): slot 73 of the g node of the radius
            // bond of its scale r node.
            self.reset_not_changed_transforms(end, flag);
            return;
        }
        if let Some(ScalableData {
            scale: ScaleNode::D(scale),
            ..
        }) = self.g_nodes[g].scalable
        {
            // `DCM2_d_scalable_g_node::reset_not_changed_transforms` (0x35d230): `large_all_connected` with a
            // `DCM2_reset_transforms_data` from the g node of the first bond (+120) of the scale d node (+552).
            let start = self.bonds[self.d_nodes[scale].bonds[0]].g_node;
            self.reset_transforms_walk(start, flag);
            return;
        }
        if self.g_nodes[g].affine.is_some() {
            // `DCM2_affine_g_node::reset_not_changed_transforms` (0x35d2c0): `large_all_connected` with a
            // `DCM2_reset_transforms_data` from `propagate_from`, with no slot of that node.
            let start = self
                .affine_propagate_from(g)
                .expect("the walk of an affine g node starts at the g node of a d node (a call on null)");
            self.reset_transforms_walk(start, flag);
            return;
        }
        if let Some(member) = self.numerical_first_member(g) {
            // `DCM2_numerical_g_node::reset_not_changed_transforms` (slot 73, 0x35d8a0): slot 73 of the member.
            if let Some(member) = member {
                self.reset_not_changed_transforms(member, flag);
            }
            return;
        }
        if let Some(targets) = self.marker_targets(g) {
            for x in targets {
                self.reset_not_changed_transforms(x, flag);
            }
            return;
        }
        if let Some(pair) = self.g_nodes[g].symmetric_pair.as_deref() {
            // `DCM2_symmetric_pair::reset_not_changed_transforms` (slot 73, 0xae2580): slot 73 of `gact` of the star.
            let gact = self.gact_node(pair.star);
            self.reset_not_changed_transforms(gact, flag);
            return;
        }
        self.stop_at_pair_slot(g, 73);
        let g = if self.g_nodes[g].set.is_some() {
            self.set_first_member(g)
        } else if self.g_nodes[g].ladder_set.is_some() {
            self.ladder_set_first_member(g)
        } else {
            g
        };
        self.reset_transforms_walk(g, flag);
    }

    /// The walk of [`Self::reset_not_changed_transforms`] from `g`: `large_all_connected` with a
    /// `DCM2_reset_transforms_data` and `release`. O((n + b) log n).
    fn reset_transforms_walk(&mut self, g: Id<GNode>, flag: &FlaggedNodes) {
        let mut walk = Walk {
            hits: Hits::ResetTransforms(flag),
            marked: FlaggedNodes::new(),
            marked_e: BTreeSet::new(),
        };
        let visits = self.large_all_connected(WalkNode::G(g), &mut walk);
        walk.unmark(&visits);
    }

    /// `DCM2_g_node::not_consistent_between(a, b, s)` (0x5fd6b0) with the two ends of a d node, for slot 74 of an
    /// affine g node ([`Self::affine_not_consistent`]). O((n + b) log n).
    pub(crate) fn not_consistent_between_ends(&mut self, a: Id<GNode>, b: Id<GNode>, s: i32) {
        self.not_consistent_between(a, Some(b), s);
    }

    /// `DCM2_g_node::not_consistent(s)` (slot 74, 0x9301f0). O(k (n + b) log n), with k the active bonds of `g`, and
    /// n and b the nodes and the bonds that one walk goes to, plus the tests of the chain ends.
    ///
    /// If the active count n (+16 of the bond list +168) is not 0, the function pushes the first n bonds of the list
    /// on a stack and calls `not_consistent_propagation` (0x5fcce0) with the status `s`. Refer to that function for
    /// the steps. Each d node with an active bond on a node of the walk gets the status `s` (slot 30,
    /// `set_worse_status`). The walk does not go through the ends of a rigid support.
    ///
    /// # Panics
    ///
    /// For a node that is not a geometry, or a d node in a set (task B.5). For the partner of one active bond, the
    /// panics of [`Self::set_not_consistent`].
    ///
    /// Slot 74 of a resolved set is [`Self::set_not_consistent_supports`] (0x911c40). Slot 74 of a numeric node is
    /// `numerical_not_consistent` (0x35dde0). Slot 74 of a symmetric pair (0xae3090) propagates from its supports and
    /// marks the two ends of its star and the star. Slot 74 of a scalable g node (0x35d380) gives the status `s` to its
    /// scale d node (slot 30, `set_worse_status`), then calls `not_consistent_between` with the two ends of that d
    /// node. Slot 74 of a ladder resolved set (0xae5c80) is [`Self::ladder_set_not_consistent`].
    pub fn not_consistent(&mut self, g: Id<GNode>, s: i32) {
        if let Some((r, end)) = self.r_scalable_end(g) {
            // `DCM2_r_scalable_g_node::not_consistent` (0x35ca20): slot 30 (`set_worse_status`) of its scale r node
            // with `s`, then slot 74 of the g node of the radius bond of that r node.
            self.set_worse_r_status(r, s);
            self.not_consistent(end, s);
            return;
        }
        if let Some(d) = self.d_scalable_node(g) {
            self.set_worse_d_status(d, s);
            let [h1, h2] = self.d_nodes[d].bonds;
            let (a, b) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
            self.not_consistent_between(a, Some(b), s);
            return;
        }
        if self.g_nodes[g].affine.is_some() {
            self.affine_not_consistent(g, s);
            return;
        }
        if self.g_nodes[g].subdiagram.is_some() {
            self.numerical_not_consistent(g, s);
            return;
        }
        if let Some(m) = self.split_nodes.markers.get(&g) {
            // `DCM2_two_point_marker::not_consistent` (0x9b1070): R2, or its partner R1 if R2 is not `defining`
            // (slot 164, the byte +320).
            let r2 = m.split;
            let r = &self.split_nodes.renormalised[&r2];
            let d = if r.active { r2 } else { r.partner };
            let [h1, h2] = self.d_nodes[d].bonds;
            let (a, b) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
            self.not_consistent_between(a, Some(b), s);
            return;
        }
        if let Some(targets) = self.marker_targets(g) {
            for x in targets {
                self.not_consistent(x, s);
            }
            return;
        }
        if self.is_variable_g(g) {
            // `DCM2_variable_g_node::not_consistent(s)` (slot 74, 0xb7fb00): one walk from the variable with a
            // `DCM2_not_consistent_data(s)` and `release`.
            let mut walk = Walk {
                hits: Hits::NotConsistent(s),
                marked: FlaggedNodes::new(),
                marked_e: BTreeSet::new(),
            };
            let visits = self.large_all_connected(WalkNode::G(g), &mut walk);
            walk.unmark(&visits);
            return;
        }
        if let Some(pair) = self.g_nodes[g].symmetric_pair.as_deref() {
            // `DCM2_symmetric_pair::not_consistent(s)` (slot 74, 0xae3090): the supports (+528, the count +536) go on
            // a stack from the index 0, thus the top holds the last support. Then `not_consistent_propagation(stack,
            // s)` with the pair as `this`, slot 70 (`set_not_consistent(s)`) of `gact` and then of `goth` of the star
            // (+544), and slot 29 (`DCM2_g_node::set_status(s, false)`, 0x930f20) of the star.
            let star = pair.star;
            let stack: Vec<Id<Bond>> = pair.supports.iter().rev().copied().collect();
            self.not_consistent_propagation(&stack, s);
            let gact = self.gact_node(star);
            self.set_not_consistent(gact, s);
            let goth = self.goth_node(star);
            self.set_not_consistent(goth, s);
            self.set_node_status(star, s);
            return;
        }
        if self.g_nodes[g].ladder_set.is_some() {
            self.ladder_set_not_consistent(g, s);
            return;
        }
        self.stop_at_pair_slot(g, 74);
        if self.g_nodes[g].set.is_some() {
            self.set_not_consistent_supports(g, s);
            return;
        }
        let n = usize::try_from(self.g_nodes[g].bond_counts.0[0]).unwrap_or(0);
        if n == 0 {
            return;
        }
        let mut stack = self.active_bonds(g);
        stack.truncate(n);
        // The stack from the top: the last push first.
        stack.reverse();
        self.not_consistent_propagation(&stack, s);
    }

    /// `DCM2_g_node::not_consistent_propagation(stack, s)` (0x5fcce0). `stack` holds the bonds from the top. O(k (n +
    /// b) log n) with k the bonds of the stack.
    ///
    /// The function makes a `DCM2_not_consistent_data` with `s`. Then, for the count k of the stack:
    ///
    /// - 1: the partner of the bond gets slot 70 (`set_not_consistent(s)`).
    /// - 2: `chain_ends` of the top bond and the second bond gives e1 and e2. If `rigid_support(e1, e2)` gives `true`,
    ///   e1 and e2 get the flag of the data. If the support has a d node, that d node gets the status `s` (slot 30),
    ///   and a walk starts from it. Last, e1 and e2 go on the blocked stack.
    /// - 3: the bonds h0, h1, and h2 from the top give `chain_ends(h2, h0)`, `chain_ends(h1, h2)`, and `chain_ends(h0,
    ///   h1)`. The last call gives a and b, and the second call gives c. Then `rigid_support` must give `true` for (a,
    ///   b), (b, c), and (c, a). If it does, each of the three d nodes gets the step of the count 2. Before each step,
    ///   a, b, and c get the flag of the data. Last, a, b, and c go on the blocked stack.
    /// - 4 or more: no step.
    ///
    /// Then, for each bond of the stack, the blocked nodes get the flag of the data, and a walk starts from the g node
    /// of the bond. After each walk, the function removes the flag of the data from each visit. In `not_consistent` of
    /// a g node, each bond of the stack is on that node, thus the k walks are equal. The stack of a ladder resolved set
    /// ([`Self::ladder_set_not_consistent`]) holds bonds on different nodes.
    ///
    /// In each walk, a g node gets slot 310 (0x60e5f0), which gives a null value for a plain node. Thus
    /// the walk writes no status into a g node. The walk goes through each g node, also a fixed one. An active bond
    /// gives its d node the status `s` and takes the walk to the partner. An active radius bond gives its r node the
    /// status `s`.
    ///
    /// # Panics
    ///
    /// For a node that is not a geometry, or a d node in a set (task B.5).
    pub(crate) fn not_consistent_propagation(&mut self, stack: &[Id<Bond>], s: i32) {
        let Some(&top) = stack.first() else {
            return;
        };
        let mut walk = Walk {
            hits: Hits::NotConsistent(s),
            marked: FlaggedNodes::new(),
            marked_e: BTreeSet::new(),
        };
        let mut blocked: Vec<Id<GNode>> = Vec::new();
        match *stack {
            [_] => {
                let partner = self.bond_partner(top);
                self.set_not_consistent(partner, s);
            }
            [h0, h1] => {
                let (e1, e2) = self.chain_ends(h0, h1);
                let (rigid, d) = self.rigid_support(e1, e2);
                if rigid {
                    walk.marked.extend([e1, e2]);
                    if let Some(d) = d {
                        self.not_consistent_from(d, s, &mut walk);
                    }
                    blocked.extend([e1, e2]);
                }
            }
            [h0, h1, h2] => {
                // The first call gives c and a, but the two calls after it write over them.
                let _ = self.chain_ends(h2, h0);
                let (_, c) = self.chain_ends(h1, h2);
                let (a, b) = self.chain_ends(h0, h1);
                let (rigid_ab, d_ab) = self.rigid_support(a, b);
                if rigid_ab {
                    let (rigid_bc, d_bc) = self.rigid_support(b, c);
                    if rigid_bc {
                        let (rigid_ca, d_ca) = self.rigid_support(c, a);
                        if rigid_ca {
                            for d in [d_ab, d_bc, d_ca] {
                                walk.marked.extend([a, b, c]);
                                if let Some(d) = d {
                                    self.not_consistent_from(d, s, &mut walk);
                                }
                            }
                            blocked.extend([a, b, c]);
                        }
                    }
                }
            }
            _ => {}
        }
        for &h in stack {
            walk.marked.extend(blocked.iter().copied());
            let start = self.bonds[h].g_node;
            let visits = self.large_all_connected(WalkNode::G(start), &mut walk);
            walk.unmark(&visits);
        }
    }

    /// The nodes to which slot 72 (`not_changed`), slot 73 (`reset_not_changed_transforms`), and slot 74
    /// (`not_consistent`, only the one-point marker) of a split marker `g` give the call, in the sequence of the
    /// calls. `None` for a node that is not a marker. O(log n).
    ///
    /// - `DCM2_two_point_marker` (0x9b0d10 and 0x9b0ef0): the ends c1 and c2 of the first and the second bond of R2
    ///   (`split_d_node`, slot 377, +544), then the ends p1 and p2 of its partner R1 (slot 162,
    ///   `renormalise_partner`, +312): p1 if it is not c1, and p2 if it is not c2.
    /// - `DCM2_one_point_marker` (0x9b1d50, 0x9b1c10, and 0x9b1ba0): the child (+544), then the parent of the child
    ///   (slot 48). The flag of slot 72 stays in r8 for the first call (0x9b1d78), thus the two calls get it.
    ///
    /// The marker itself gets no walk. The two classes have the base slot 71 (`set_uncomputed_statuses`, 0x931150),
    /// which calls the three slots.
    ///
    /// Measured with `gdb` in the generated seed 13663 (CAD): the original gives slot 36 (`all_connected`) to no
    /// marker, and the port stopped at the walk of a two-point marker before this function.
    ///
    /// # Panics
    ///
    /// If the data of the marker, of its renormalised d nodes, or of the parent of its child is missing.
    fn marker_targets(&self, g: Id<GNode>) -> Option<Vec<Id<GNode>>> {
        if let Some(m) = self.split_nodes.markers.get(&g) {
            let r2 = m.split;
            let r1 = self.split_nodes.renormalised[&r2].partner;
            let ends = |d: Id<DNode>| self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node);
            let ([c1, c2], [p1, p2]) = (ends(r2), ends(r1));
            let mut targets = vec![c1, c2];
            if p1 != c1 {
                targets.push(p1);
            }
            if p2 != c2 {
                targets.push(p2);
            }
            return Some(targets);
        }
        let child = self.split_nodes.one_point_markers.get(&g)?.child;
        let parent = *self
            .split_nodes
            .parent
            .get(&child)
            .expect("the child of a one-point marker has its parent (slot 48)");
        Some(vec![child, parent])
    }

    /// `DCM2_g_node::not_consistent_between(a, b, s)` (0x5fd6b0). O((n + b) log n) for each of the two walks.
    ///
    /// Slot 70 (`set_not_consistent(s)`, [`Self::set_not_consistent`]) of `a`, then a walk from `a` with a
    /// `DCM2_not_consistent_data` (refer to [`Self::not_consistent_propagation`] for its hits). The visits lose the
    /// flag of the data. Then, with `b`, slot 70 of `b` and a walk from `b` with the same data and `release`.
    ///
    /// # Panics
    ///
    /// For a node that is not a geometry, or a d node in a set (task B.5).
    fn not_consistent_between(&mut self, a: Id<GNode>, b: Option<Id<GNode>>, s: i32) {
        let mut walk = Walk {
            hits: Hits::NotConsistent(s),
            marked: FlaggedNodes::new(),
            marked_e: BTreeSet::new(),
        };
        for g in std::iter::once(a).chain(b) {
            self.set_not_consistent(g, s);
            let visits = self.large_all_connected(WalkNode::G(g), &mut walk);
            walk.unmark(&visits);
        }
    }

    /// `DCM2_g_node_util::large_all_connected(g, seek, stack, false, null)` (0x60cde0) with a `DCM2_seek_fixed_data`,
    /// as `jiggle_unresolved_list` (0x648b70) calls it. The result is the visit list, which the original pushes on the
    /// stack of the caller. O((n + b) log n) in the nodes and the bonds that the walk goes to.
    ///
    /// The flag of the data stays on the nodes after the walk (`release` is `false`).
    ///
    /// - `g_hit` (0x269d60): if slot 94 (`unmovable(null)`) gives `true`, the count (+32) increases and the node goes
    ///   into +40. The result is always `true`, thus the walk also goes through a fixed node.
    /// - `d_hit` (0x269da0): `true` if the d node has no bit 1 of the flag word +296 and the bond of the present node
    ///   is active (+52 is 0).
    /// - `r_hit` is the base function `DCM2_all_connected_data::r_hit` (0x269af0), which only reads.
    ///
    /// # Panics
    ///
    /// For a node that is not a geometry, or a d node in a set (task B.5).
    pub fn seek_fixed(&mut self, g: Id<GNode>, seek: &mut SeekFixed) -> Vec<Id<GNode>> {
        let mut walk = Walk {
            hits: Hits::SeekFixed {
                count: seek.count,
                last: seek.last,
            },
            marked: std::mem::take(&mut seek.marked),
            marked_e: BTreeSet::new(),
        };
        let visits = self.large_all_connected(WalkNode::G(g), &mut walk);
        let Hits::SeekFixed { count, last } = walk.hits else {
            unreachable!("the walk keeps its hits")
        };
        (seek.count, seek.last, seek.marked) = (count, last, walk.marked);
        visits
            .into_iter()
            .filter_map(|v| match v {
                WalkNode::G(g) => Some(g),
                WalkNode::D(_) | WalkNode::E(_) => None,
            })
            .collect()
    }

    /// `DCM2_g_node_util::large_all_connected(g, data, stack, false, null)` (0x60cde0) with a
    /// `DCM2_transform_unresolved_data(T, flag)` (0x26f460), as `jiggle_unresolved_list` (0x648b70) calls it. The
    /// result is the visit list of the g nodes. O((n + b) log n) in the nodes and the bonds that the walk goes to.
    ///
    /// `marked` is the flag of the data: the jiggle flag of `jiggle_unresolved_list`, which stays on the nodes after
    /// the walk.
    ///
    /// - `g_hit` (0x26b630): a node that slot 94 (`unmovable(null)`) does not give, with the internal status 3 or
    ///   less or 10, and with no set (`my_set`), gets slot 236 (`transform_geometry(T, false)`). The result is always
    ///   `true`, thus the walk also goes through a fixed node.
    /// - `d_hit` (0x269c90): `true` if the bond of the present node is active (+52 is 0).
    /// - `r_hit` is the base function `DCM2_all_connected_data::r_hit` (0x269af0), which only reads.
    ///
    /// # Panics
    ///
    /// For a node that is not a geometry, or a d node in a set (task B.5).
    pub fn transform_unresolved(&mut self, g: Id<GNode>, t: Transform2d, marked: &mut FlaggedNodes) -> Vec<Id<GNode>> {
        let mut walk = Walk {
            hits: Hits::TransformUnresolved(t),
            marked: std::mem::take(marked),
            marked_e: BTreeSet::new(),
        };
        let visits = self.large_all_connected(WalkNode::G(g), &mut walk);
        *marked = walk.marked;
        visits
            .into_iter()
            .filter_map(|v| match v {
                WalkNode::G(g) => Some(g),
                WalkNode::D(_) | WalkNode::E(_) => None,
            })
            .collect()
    }

    /// `DCM2_g_node_util::large_all_connected(g, data, stack, false, null)` (0x60cde0) with a
    /// `DCM2_soft_reference_data(a1, number, flag)` (0x26e6e0), as `process_soft_reference` (0x9800c0) calls it. The
    /// flag of the data is `marked`, which stays on the nodes after the walk. The constraints of the walk go into
    /// `freedom`. O((n + b) log n) in the nodes and the bonds that the walk goes to.
    ///
    /// - `g_hit` (0x26d300): a plain geometry (no type bit of 0xA703800) gets the number in +48. Slot 279 (`t_node`)
    ///   and slot 287 (`t_value_g_node`) give null in the port. An unmovable plain geometry is a constraint, and the
    ///   walk stops there. Slot 53 of the node data (`a_locally_solved_spline`) gives `false` for a node that is not a
    ///   spline.
    /// - `d_hit` (0x26d9c0): `false` for a non-rigid bond, for the type 66 with no "use best code" (the manager
    ///   globals byte +19), and in the second call for an angle d node (slot 204). Then the graph node of the other
    ///   bond (`DCM2_h_node::graph_node`: the set of a member, else the node), and then the node of the other bond, is a
    ///   constraint and stops the walk if it is an unmovable plain geometry. Slot 140 (`interp_var_g`) gives null, thus
    ///   a shaping constraint makes the node of the other bond a constraint and stops the walk, and each other d node
    ///   gives `true`.
    ///
    /// # Panics
    ///
    /// For a spline (slot 53 of its node data, task B.3), and for a node that is not a geometry or a d node in a set
    /// (task B.5).
    pub fn soft_reference_walk(
        &mut self,
        g: Id<GNode>,
        number: i32,
        second: bool,
        freedom: &mut crate::system::soft_reference::BodyFreedom,
        marked: &mut FlaggedNodes,
    ) {
        let mut walk = Walk {
            hits: Hits::SoftReference {
                number,
                second,
                freedom: *freedom,
            },
            marked: std::mem::take(marked),
            marked_e: BTreeSet::new(),
        };
        self.large_all_connected(WalkNode::G(g), &mut walk);
        let Hits::SoftReference { freedom: f, .. } = walk.hits else {
            unreachable!("the walk keeps its hits")
        };
        *freedom = f;
        *marked = walk.marked;
    }

    /// `large_all_connected(g, data, stack, false, null)` with a `DCM2_reset_int_data` (0x26e750), as
    /// `process_soft_reference` (0x9800c0) calls it after its walks: `g_hit` (0x269e90) writes 0 into +48 and gives
    /// `true`, and `d_hit` (0x269ae0) gives `true`. The flag of the data goes after the walk. O((n + b) log n).
    ///
    /// # Panics
    ///
    /// For a node that is not a geometry, or a d node in a set (task B.5).
    pub fn reset_int_walk(&mut self, g: Id<GNode>) {
        let mut walk = Walk {
            hits: Hits::ResetInt,
            marked: FlaggedNodes::default(),
            marked_e: BTreeSet::new(),
        };
        self.large_all_connected(WalkNode::G(g), &mut walk);
    }

    /// `large_all_connected(g, data, null, true, null)` with a `DCM2_transform_all_data(T, rotate)` (0x26e780), as
    /// `DCM2_soft_reference::position` (0x980780) calls it. `no_angles` is the byte +32. O((n + b) log n).
    ///
    /// - `g_hit` (0x26bd80): an unmovable node gives `false`. Else a plain geometry with no set gets slot 236
    ///   (`transform_geometry(T, true)`), and the result is `true`.
    /// - `d_hit` (0x26bc40): `false` for a non-rigid bond, for the type 66 with no "use best code", and with the byte
    ///   +32 for an angle d node. Else `true` if the graph node of the other bond can move.
    ///
    /// # Panics
    ///
    /// For a node that is not a geometry, or a d node in a set (task B.5).
    pub fn transform_all_walk(&mut self, g: Id<GNode>, t: Transform2d, no_angles: bool) {
        let mut walk = Walk {
            hits: Hits::TransformAll(t, no_angles),
            marked: FlaggedNodes::default(),
            marked_e: BTreeSet::new(),
        };
        self.large_all_connected(WalkNode::G(g), &mut walk);
    }

    /// `DCM2_g_node_util::all_connected(g, data, null, true, true)` (0x60cc00) with a
    /// `DCM2_collect_bonds_on_set(stack, 0, flags)` (0x26f300), as `DCM2_g_node::directed_line_through` (0x5fd880)
    /// calls it. The result is the bond stack of the data, in the sequence of the pushes. The flag of the data goes
    /// after the walk. O((n + b) log n) in the nodes and the bonds that the walk goes to.
    ///
    /// The slots of the vtable 0xd8bda0 (read in the relocations of the library):
    ///
    /// - `g_hit` (slot 3, 0x269ae0) and `e_hit` (slot 6) give `true` and write nothing.
    /// - `d_hit` (slot 4, 0x26d1c0): a passive bond (+52 of the bond or of its pair is 1) gives `false`. Else the
    ///   result is bit 0 of the property bits (+284) of the d node, and a d node with no such bit pushes the bond onto
    ///   the stack. Thus the walk goes through the d nodes with bit 0, and collects the active bonds of the others.
    /// - `r_hit` (slot 5) is the base function `DCM2_all_connected_data::r_hit` (0x269af0), which only reads.
    /// - Slot 7 (`variable_v_hit`), slot 8 (the cf list), and the slots 9 thru 17 (the set, the split parent and
    ///   children, the renormalised bonds and radii, the position-only partner, the computing object, and the equal
    ///   sizes) give `false` or null.
    ///
    /// The original uses the recursive walk 0x60cc00, and the port uses the walk of `large_all_connected`. The hits
    /// of this data do not change the model, thus the two walks visit the same nodes and push the same bonds. Only
    /// the sequence of the pushes can be different, and the caller only looks for one bond in the stack.
    ///
    /// # Panics
    ///
    /// For a node that is not a geometry, or a d node in a set (task B.5).
    pub fn collect_bonds_on_set(&mut self, g: Id<GNode>) -> Vec<Id<Bond>> {
        let mut walk = Walk {
            hits: Hits::CollectBondsOnSet(Vec::new()),
            marked: FlaggedNodes::default(),
            marked_e: BTreeSet::new(),
        };
        self.large_all_connected(WalkNode::G(g), &mut walk);
        let Hits::CollectBondsOnSet(stack) = walk.hits else {
            unreachable!("the walk keeps its hits")
        };
        stack
    }

    /// The graph node of a g node (`DCM2_h_node::graph_node`, 0x61db60, which calls `DCM2_g_node::graph_node`,
    /// 0x5e5330): the owner of the list of the node, thus the set of a member ([`Self::graph_node`]), else the node.
    /// O(1).
    ///
    /// A split child is in a list of the system (`DCM2_ds_g_node_list`), whose slot 10 gives `false`: its graph node
    /// is the child, not its split parent. Measured with `gdb` in the CAD model of the seed 23548 (size 30): the walk
    /// of the soft reference goes from the point 11 through a DISTANCE to the split child of the line 5, and only
    /// `parent_hit` (0x26b7f0) adds the unmovable line 5 as a constraint.
    fn walk_graph_node(&self, g: Id<GNode>) -> Id<GNode> {
        self.graph_node(g)
    }

    /// The first tests of `d_hit` of `DCM2_soft_reference_data` and of `DCM2_transform_all_data`: `false` for a
    /// non-rigid bond, for the type 66 with no "use best code", and with `angles_stop` for an angle d node. O(1).
    ///
    /// A d node with a variable (+128) gives no more steps in the walks of the soft reference, of
    /// `DCM2_reset_int_data`, and of `DCM2_transform_all_data`. After `d_hit`, `all_con_hn` (0x5df770) calls slot 7
    /// (`variable_v_hit`, 0x269e60) of the data with the cf node of the variable. That slot gives `true` only if slot
    /// 309 (`variable_g`) of the owner of the cf node is null. The owner is the `DCM2_variable_g_node`, whose slot 309
    /// (0x287b90) gives the node itself. Measured with `gdb` in the generated CAD model 855: the walk goes from the d
    /// node only to its partner.
    fn soft_d_hit_gate(&self, d: Id<DNode>, angles_stop: bool) -> bool {
        !(self.non_rigid_bond(d)
            || (!self.globals.use_best_code && self.d_nodes[d].kind.0 == 66)
            || (angles_stop && self.d_angle(d)))
    }

    /// `true` for an unmovable plain geometry, or for a node whose node data gives slot 53 (`a_locally_solved_spline`):
    /// the constraint test of `DCM2_soft_reference_data::g_hit` (0x26d300). The spline node data gives the solving
    /// mode (+44) 1 (`DCM2_spline_g_node_data::a_locally_solved_spline`, 0x987ee0), and the other node data give
    /// `false`. O(1).
    fn soft_constraint(&self, g: Id<GNode>) -> bool {
        (self.unmovable(g) && !self.geometry(g).is_not_geometry())
            || (self.geometry(g).kind.0 == 5 && self.spline(g).solving_mode == 1)
    }

    /// One step of `not_consistent_propagation` for the d node of a rigid support: slot 30 (`set_worse_status`) with
    /// the status `s`, a walk from the d node, and the removal of the flag of the data from each visit. O((n + b) log
    /// n).
    fn not_consistent_from(&mut self, d: Id<DNode>, s: i32, walk: &mut Walk<'_>) {
        self.set_worse_d_status(d, s);
        let visits = self.large_all_connected(WalkNode::D(d), walk);
        walk.unmark(&visits);
    }

    /// `DCM2_g_node_util::large_all_connected(start, data, stack, release, null)` (0x60cde0). The result is the visit
    /// list: each node the first time that the walk removes it from the stack, in that sequence. O((n + b) log n) in
    /// the nodes and the bonds that the walk goes to.
    ///
    /// The original keeps a local flag for the visit list. A node with that flag goes into the list one time. But slot
    /// 36 of the node runs each time that the walk removes the node from the stack. At the end, the original pushes
    /// the visit list on `stack`, from the last visit to the first. With `release`, it removes the flag of the data.
    /// The callers of the port do these steps on the result.
    fn large_all_connected(&mut self, start: WalkNode, walk: &mut Walk<'_>) -> Vec<WalkNode> {
        let mut stack: NextNodes = vec![(start, None)];
        let mut seen = BTreeSet::new();
        let mut visits = Vec::new();
        while let Some((node, caller)) = stack.pop() {
            if seen.insert(node) {
                visits.push(node);
            }
            let mut next = NextNodes::new();
            match node {
                WalkNode::G(g) => self.g_all_connected(g, caller, walk, &mut next),
                // `DCM2_renormalise_d_node::all_connected` (slot 36, 0x3fe3f0) of a renormalised d node: for each other
                // d node of the ring (+312, from the partner), the g node of its first bond with the first bond of
                // `d` as the caller, then the g node of its second bond with the second bond of `d`. The ends of `d`
                // get no call. Measured with `gdb` in the CAD model of the seed 26077: the walk of
                // `not_consistent_propagation` from the rigid support R1 goes to the split children of R2.
                WalkNode::D(d) if self.split_nodes.renormalised.contains_key(&d) => {
                    let [b1, b2] = self.d_nodes[d].bonds;
                    let mut i = self.split_nodes.renormalised[&d].partner;
                    while i != d {
                        let [h1, h2] = self.d_nodes[i].bonds;
                        next.push((WalkNode::G(self.bonds[h1].g_node), Some(Caller::Bond(b1))));
                        next.push((WalkNode::G(self.bonds[h2].g_node), Some(Caller::Bond(b2))));
                        i = self.split_nodes.renormalised[&i].partner;
                    }
                }
                // `DCM2_d_node::all_connected` (slot 36, 0x3fe1c0): the g nodes of the two bonds, with the caller
                // bond of the d node.
                WalkNode::D(d) => {
                    for h in self.d_nodes[d].bonds {
                        next.push((WalkNode::G(self.bonds[h].g_node), caller));
                    }
                }
                WalkNode::E(e) => self.e_all_connected(e, caller, walk, &mut next),
            }
            // `collect_nodes` moves the stack of the search onto the stack, top first. Thus the first next node goes on
            // the top.
            stack.extend(next.into_iter().rev());
        }
        visits
    }

    /// `DCM2_g_node::all_connected(search, caller)` (slot 36, 0x2834a0) and `DCM2_g_node_data::all_connected`
    /// (0x5df9b0). The next nodes go into `next`. O(b + r) in the bonds and the radius bonds of `g`.
    ///
    /// Slot 21 (`abort`) gives `false`, and slot 20 (`exit_function`) is empty. Thus a node with the flag of the data
    /// gives nothing. A node with no flag gets the flag and `g_hit`. If `g_hit` gives `false`, slot 2
    /// (`extraordinary_propagation`) runs, which is the empty base function of the three data classes. If `g_hit`
    /// gives `true`, `all_con_hn`, the split children, the split parent, the position-only partner, the computing
    /// object, `all_con_hr`, the renormalised bonds, the offset list, and the cf list run, in that sequence. An offset
    /// node then gives its offsets again and the root of its offset tree. The other steps of the
    /// original read fields that the walk of the port does not read (refer to the module documentation). A resolved
    /// set has its own slot 36 ([`Self::set_all_connected`]).
    ///
    /// # Panics
    ///
    /// For a node with a type bit of 0xA703800 that is not a resolved set, an equal size, or a node of
    /// [`Self::plain_walk_node`] or [`Self::is_variable_g`] (task B.5): the port has no node data of such a node and
    /// no set list.
    fn g_all_connected(&mut self, g: Id<GNode>, caller: Option<Caller>, walk: &mut Walk<'_>, next: &mut NextNodes) {
        self.g_data_all_connected(g, caller, walk, next);
        // `DCM2_offset_g_node_data::all_connected` (0x769c90) of an offset node: after the base function, also for a
        // node with the flag of the data, each offset of the list +192 from its head with slot 18 of the data
        // (0x269ae0, `true` in the nine data classes), then the root of the offset tree (slot 13 of the node data of
        // the parent, `offset_base`) with the caller node.
        if self.g_nodes[g].offset_parent.is_some() {
            for &o in self.g_nodes[g].offsets.iter().rev() {
                next.push((WalkNode::G(o), None));
            }
            next.push((WalkNode::G(self.offset_root(g)), caller));
        }
    }

    /// The base `DCM2_g_node_data::all_connected` (0x5df9b0) and the slot 36 functions of the other node classes for
    /// [`Self::g_all_connected`]. O(b + r) in the bonds and the radius bonds of `g`.
    fn g_data_all_connected(
        &mut self,
        g: Id<GNode>,
        caller: Option<Caller>,
        walk: &mut Walk<'_>,
        next: &mut NextNodes,
    ) {
        if walk.marked.contains(&g) {
            return;
        }
        if self.g_nodes[g].set.is_some() {
            self.set_all_connected(g, walk, next);
            return;
        }
        if self.is_app_set(g) {
            self.set_g_all_connected(g, walk, next);
            return;
        }
        if self.g_nodes[g].equal_size.is_some() {
            self.size_all_connected(g, caller, walk, next);
            return;
        }
        if let Some(d) = self.curve_length_solve_d_node(g) {
            // `DCM2_curve_length_solve_object::all_connected` (0x2694e0): the flag of the walk, then the curve (the g
            // node of the first bond of the d node) goes to slot 2 of the search with the caller of the solve object.
            walk.marked.insert(g);
            let curve = self.bonds[self.d_nodes[d].bonds[0]].g_node;
            next.push((WalkNode::G(curve), caller));
            return;
        }
        assert!(
            !self.geometry(g).is_not_geometry() || self.plain_walk_node(g) || self.is_variable_g(g),
            "DCM2_g_node_data::all_connected (0x5df9b0) of a node that is not a geometry comes with task B.5"
        );
        walk.marked.insert(g);
        if !self.walk_g_hit(g, walk) {
            return;
        }
        self.all_con_hn(g, caller, walk, next);
        // `DCM2_g_node::child(g, i)` for i = 0, 1, ... until null, each with slot 11 (`child_hit`) of the data.
        let children = self.split_nodes.children.get(&g).cloned().unwrap_or_default();
        for child in children {
            if Self::walk_child_hit(walk) {
                next.push((WalkNode::G(child), None));
            }
        }
        // Slot 48 (the split parent) with slot 10 (`parent_hit`) of the data, which gets `g`.
        if let Some(parent) = self.split_parent(g)
            && self.walk_parent_hit(g, parent, walk)
        {
            next.push((WalkNode::G(parent), None));
        }
        // Slot 59 (`position_only_partner`) with slot 13 of the data.
        if let Some(partner) = self.position_only_partner(g)
            && Self::walk_partner_hit(walk)
        {
            next.push((WalkNode::G(partner), None));
        }
        // The computing object (+304) with slot 14 (`computing_object_hit`) of the data.
        if let Some(object) = self.g_nodes[g].computing_object
            && self.walk_computing_object_hit(object, walk)
        {
            next.push((WalkNode::G(object), None));
        }
        // The set of a member (`my_set`) with slot 9 (`set_hit`) of the data.
        if let Some(set) = self.my_set(g)
            && Self::walk_set_hit(walk)
        {
            next.push((WalkNode::G(set), None));
        }
        self.all_con_hr(g, walk, next);
        // The bonds of the list (+168) from the head, also the passive bonds: a renormalised d node (slot 82) gets
        // slot 12 (`renormalised_bond_hit`) of the data, which can give a g node.
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            if self.d_directed(self.bonds[h].d_node)
                && let Some(x) = self.walk_renormalised_bond_hit(h, walk)
            {
                next.push((WalkNode::G(x), None));
            }
        }
        self.walk_renormalised_radii(g, walk, next);
        // The offset list (+192) from the head, each offset with slot 18 of the data (0x269ae0, `true` in the nine
        // data classes, measured with `gdb` in the vtables).
        for &o in self.g_nodes[g].offsets.iter().rev() {
            next.push((WalkNode::G(o), None));
        }
        // The cf list (+344) from the head: slot 8 (`v_hit`) of the data with the cf node, then `next(v_node)` of the
        // owner (+56) of the cf node, with no caller node.
        for (owner, passive) in self.cf_list(g) {
            if self.walk_v_hit(g, passive, walk) {
                // `DCM2_r_node::all_connected` (0x93ddc0) gives only its geometry to slot 2 of the search, with the
                // caller node of the r node (null).
                let node = match owner {
                    CfOwner::E(e) => WalkNode::E(e),
                    CfOwner::D(d) => WalkNode::D(d),
                    CfOwner::R(r) => WalkNode::G(self.radius_bond_owner(r)),
                };
                next.push((node, None));
            }
        }
    }

    /// `DCM2_resolved_set::all_connected(search, caller)` (slot 36, 0x2695d0) of the resolved set `set`, which has no
    /// flag of the data. O(k) in the supports.
    ///
    /// `DCM2_g_node::second_visit` (0x269380) gives the set the flag of the data and slot 3 (`g_hit`). If `g_hit`
    /// gives `true`, the g node of each support (the array +528, from the index 0) goes into `next` with no caller
    /// bond. The walk comes to a set only through `computing_object_hit` of `DCM2_not_consistent_data`, whose `g_hit`
    /// gives `true` and writes nothing (slot 310 of a resolved set is the base 0x60e5f0).
    ///
    /// Measured with `gdb` in the generated CAD model 8466 (step 42): the walk of `set_failing_statuses_post_evaluate`
    /// goes from the circle app#1 to its resolved set, and from the set to its support on the point app#6.
    fn set_all_connected(&mut self, set: Id<GNode>, walk: &mut Walk<'_>, next: &mut NextNodes) {
        walk.marked.insert(set);
        if !self.walk_g_hit(set, walk) {
            return;
        }
        let supports = &self.set_data(set).supports;
        next.extend(supports.iter().map(|&h| (WalkNode::G(self.bonds[h].g_node), None)));
    }

    /// `DCM2_set_g_node::all_connected(search, caller)` (slot 36, 0x269640) of the set g node `set`, which has no flag
    /// of the data. O(m) in the members.
    ///
    /// 1. `DCM2_g_node::second_visit` (0x269380): the set gets the flag of the data and slot 3 (`g_hit`). With
    ///    `false`, the set gives nothing.
    /// 2. Slot 19 of the data with the member list (slot 26): 0x269ae0 (`true`) in the eight data classes of the
    ///    port. Thus each member, from the head of the member list, goes into `next` with no caller node.
    /// 3. The split children with slot 11 (`child_hit`), and the split parent (slot 48) with slot 10 (`parent_hit`).
    ///
    /// The function does not read the bonds of the set (`all_con_hn`), its radius bonds, or its cf list, and it does
    /// not call `exit_function`.
    ///
    /// Measured with `gdb` in the wide seed 11029 (the `re_evaluate` after the add of app#37): the walks of
    /// `not_changed` and `reset_not_changed_transforms` from `set_uncomputed_statuses`, and of `seek_fixed` in
    /// `jiggle_unresolved_list`, go through the internal set of a locked spline. Thus the circle app#11 and the point
    /// app#10, which a distance to a control point connects to the set, get the status 10.
    fn set_g_all_connected(&mut self, set: Id<GNode>, walk: &mut Walk<'_>, next: &mut NextNodes) {
        walk.marked.insert(set);
        if !self.walk_g_hit(set, walk) {
            return;
        }
        next.extend(self.set_members(set).into_iter().map(|m| (WalkNode::G(m), None)));
        let children = self.split_nodes.children.get(&set).cloned().unwrap_or_default();
        for child in children {
            if Self::walk_child_hit(walk) {
                next.push((WalkNode::G(child), None));
            }
        }
        if let Some(parent) = self.split_parent(set)
            && self.walk_parent_hit(set, parent, walk)
        {
            next.push((WalkNode::G(parent), None));
        }
    }

    /// Slot 9 (`set_hit(set)`) of the data for the set (`my_set`) of a member: `true` lets the walk go from the member
    /// to its set. O(1).
    ///
    /// `DCM2_not_consistent_data` and `DCM2_collect_bonds_on_set` have 0x269b00 (`false`). The other six data classes
    /// of the port have 0x269ae0 (`true`). The vtables are read in the relocations.
    fn walk_set_hit(walk: &Walk<'_>) -> bool {
        !matches!(walk.hits, Hits::NotConsistent(_) | Hits::CollectBondsOnSet(_))
    }

    /// `DCM2_equal_size::all_connected(search, caller)` (slot 36, 0x269950) of the equal size `size`, which has no flag
    /// of the data. O(h (h + b) + b + r) in the hes nodes, the bonds, and the radius bonds of `size`.
    ///
    /// 1. `DCM2_equal_size::second_visit` (0x269860): slot 22 (`flag_equal_size`) of the eight data classes is the
    ///    base function, thus a node with the flag gives nothing. The node gets the flag. With a hes node as the
    ///    caller node, slot 16 (`hes_hit`, [`Self::walk_hes_hit`]) decides, and else slot 3 (`g_hit`). With `false`,
    ///    the equal size gives nothing.
    /// 2. For each hes node of the list (+528) from the head, also the passive ones, that slot 17
    ///    (`leaving_equal_size`, [`Self::walk_leaving_equal_size`]) accepts: the g nodes of the first bond (+120) and
    ///    of its pair of the d node of the hes node go into `next` with no caller node.
    /// 3. `all_con_hn` and `all_con_hr` of the node data (+120) of the equal size, with the same caller node.
    ///
    /// The function does not call `exit_function`. Slot 241 of an equal size is
    /// `DCM2_equal_scalar::reset_geometry_transform` (0x47f860, refer to [`Self::reset_geometry_transform`]). Its
    /// slots 69, 70, 94, and 310 are the base functions (measured in the relocations of the vtable 0xdc6680).
    ///
    /// Measured with `gdb` in the generated CAD model 335 (the first evaluate): the walk of `not_consistent` goes from
    /// an internal distance of an EQUAL_DISTANCE to its equal size, which gets the status 7 from `hes_hit`
    /// (0x26a750). The EQUAL_DISTANCE app#54 gives that status in its output (0x465970).
    fn size_all_connected(
        &mut self,
        size: Id<GNode>,
        caller: Option<Caller>,
        walk: &mut Walk<'_>,
        next: &mut NextNodes,
    ) {
        walk.marked.insert(size);
        let hit = match caller {
            Some(Caller::Hes(hes)) => self.walk_hes_hit(size, hes, walk),
            _ => self.walk_g_hit(size, walk),
        };
        if !hit {
            return;
        }
        for hes in self.equal_size(size).hes.clone() {
            if self.walk_leaving_equal_size(size, hes, walk) {
                let [h1, h2] = self.d_nodes[hes].bonds;
                next.push((WalkNode::G(self.bonds[h1].g_node), None));
                next.push((WalkNode::G(self.bonds[h2].g_node), None));
            }
        }
        self.all_con_hn(size, caller, walk, next);
        self.all_con_hr(size, walk, next);
    }

    /// Slot 16 (`hes_hit(hes)`) of the data for the hes node of the d node `hes` of the equal size `size`. The result
    /// `true` lets the walk go through `size`. O(h + b) in the hes nodes and the bonds of `size`.
    ///
    /// - `DCM2_not_changed_data` (0x269b80): slot 30 (`set_worse_status`) of `size` with 10, and the result is `true`
    ///   if slot 94 (`unmovable(null)`) gives `false`.
    /// - `DCM2_reset_transforms_data` (0x269ae0): `true`.
    /// - `DCM2_not_consistent_data` (0x26a750): `true` if `size` has a defining hes node
    ///   ([`Self::equal_size_defining`]) that is not `hes`. Then slot 30 of `size` with the status of the data.
    /// - The other five data classes (0x269b00): `false`.
    fn walk_hes_hit(&mut self, size: Id<GNode>, hes: Id<DNode>, walk: &Walk<'_>) -> bool {
        match walk.hits {
            Hits::NotChanged { .. } => {
                self.set_worse_g_status(size, NOT_CHANGED);
                !self.unmovable(size)
            }
            Hits::ResetTransforms(_) => true,
            Hits::NotConsistent(s) => {
                let hit = self.equal_size_defining(size).is_some_and(|d| d != hes);
                if hit {
                    self.set_worse_g_status(size, s);
                }
                hit
            }
            _ => false,
        }
    }

    /// Slot 17 (`leaving_equal_size(hes)`) of the data for the hes node of the d node `hes` of the equal size `size`.
    /// The result `true` lets the walk go to the two ends of `hes`. O(h + b) in the hes nodes and the bonds of `size`.
    ///
    /// - `DCM2_not_changed_data` and `DCM2_reset_transforms_data` (0x269ae0): `true`.
    /// - `DCM2_not_consistent_data` (0x26a7a0): `DCM2_hes_node::is_defining` (0x488420), the hes node is the defining
    ///   hes node of `size`.
    /// - The other five data classes (0x269b00): `false`.
    fn walk_leaving_equal_size(&self, size: Id<GNode>, hes: Id<DNode>, walk: &Walk<'_>) -> bool {
        match walk.hits {
            Hits::NotChanged { .. } | Hits::ResetTransforms(_) => true,
            Hits::NotConsistent(_) => self.equal_size_defining(size) == Some(hes),
            _ => false,
        }
    }

    /// Slot 14 (`computing_object_hit(g)`) of the data for the computing object `object` (+304) of the present g node.
    /// The result `true` lets the walk go to `object`. O(1), plus the radius bonds of `object`.
    ///
    /// Let t be slot 58 (`computing_object_type`) of `object`: 3 for a numeric node, 5 for a resolved set, 6 for a
    /// symmetric pair, 7 for a ladder resolved set, and 10 for a chain. Slots 69, 70, 94, and 241 of these classes are
    /// the base functions, except slot 70 of a resolved set (0x930f50). The vtables are measured in the relocations.
    ///
    /// - `DCM2_not_consistent_data` (0x269d00): for t = 5, slot 70 (`set_not_consistent`) with the status of the data,
    ///   and `true`. Else `false`.
    /// - `DCM2_not_changed_data` (0x26d730): for t = 1, 2, or 5 thru 9, or for t = 3 with an internal status more than
    ///   10, slot 69 (`set_not_changed`). With the flag (+40), the argument is `false` and `object` goes into the flag.
    ///   Else the argument is `true`. The result is always `false`.
    /// - `DCM2_reset_transforms_data` (0x26c470): for t = 1 thru 3 or 5 thru 9, and `object` in the flag of
    ///   `not_changed`, slot 241 (`reset_geometry_transform(true)`) if slot 94 (`unmovable(null)`) gives `false`. The
    ///   original also removes `object` from the flag. A second slot 241 gives the same transform, thus the port does
    ///   not change the flag. The result is always `false`.
    /// - The other data classes (0x269b00): `false`.
    fn walk_computing_object_hit(&mut self, object: Id<GNode>, walk: &mut Walk<'_>) -> bool {
        let t = self.lc_computing_object_type(object);
        match &mut walk.hits {
            Hits::NotConsistent(s) => {
                if t != 5 {
                    return false;
                }
                let s = *s;
                self.set_not_consistent(object, s);
                true
            }
            Hits::NotChanged { flag, .. } => {
                let hit = match t {
                    3 => self.s_status(object) > NOT_CHANGED,
                    1 | 2 | 5..=9 => true,
                    _ => false,
                };
                if hit {
                    match flag {
                        Some(flag) => {
                            self.set_not_changed(object, false);
                            flag.insert(object);
                        }
                        None => self.set_not_changed(object, true),
                    }
                }
                false
            }
            Hits::ResetTransforms(flag) => {
                if matches!(t, 1..=3 | 5..=9) && flag.contains(&object) && !self.unmovable(object) {
                    self.reset_geometry_transform(object);
                }
                false
            }
            _ => false,
        }
    }

    /// `DCM2_e_node::all_connected(search, caller)` (0x458b10). O(t) in the terms of `e`.
    ///
    /// An e node with the flag of the data gives nothing. Else it gets the flag and slot 6 (`e_hit`) of the data. If
    /// `e_hit` gives `true`, the g node of each term of the stack (+240), from the index 0, goes into `next` with the
    /// caller node of `e`: slot 309 (`variable_g`) of a variable gives the variable, and a geometry term (slot 309
    /// gives null) gives its geometry.
    ///
    /// - `DCM2_not_changed_data::e_hit` (0x269b40): slot 30 (`set_worse_status`) with 10 (`NOT_CHANGED`), and `true`.
    /// - `DCM2_not_consistent_data::e_hit` (0x269c50): slot 30 with the status of the data, and `true`.
    /// - The other six data classes have 0x269ae0 (`true`), which writes nothing.
    ///
    /// Measured with `gdb` in the generated CAD model 7072 (refer to [`Self::walk_v_hit`]).
    fn e_all_connected(&mut self, e: Id<ENode>, caller: Option<Caller>, walk: &mut Walk<'_>, next: &mut NextNodes) {
        if !walk.marked_e.insert(e) {
            return;
        }
        match walk.hits {
            Hits::NotChanged { .. } => {
                self.set_worse_e_status(e, NOT_CHANGED);
            }
            Hits::NotConsistent(s) => {
                self.set_worse_e_status(e, s);
            }
            _ => {}
        }
        next.extend(self.e_nodes[e].terms.iter().map(|t| (WalkNode::G(t.variable), caller)));
    }

    /// Slot 8 (`v_hit(cf)`) of the data for a cf node of the cf list of `g`, with `passive` the passive state of the
    /// cf node (+52). The result `true` lets the walk go to the owner of the cf node. O(1).
    ///
    /// - `DCM2_not_changed_data` and `DCM2_reset_transforms_data` (0x269ae0): `true`.
    /// - `DCM2_not_consistent_data` (0x269c90): `true` for an active cf node (+52 is 0).
    /// - `DCM2_seek_fixed_data` and `DCM2_transform_unresolved_data` (0x269b00): `false`.
    /// - The soft reference, `DCM2_reset_int_data`, and `DCM2_transform_all_data` (0x269e60): `true` if slot 309
    ///   (`variable_g`) of the g node of the cf node (cf +8, then +24) is null. That g node is `g`, thus the result is
    ///   `true` for a geometry, and `false` for a variable g node, whose slot 309 (0x287b90) gives the node itself.
    ///
    /// Measured with `gdb` in the generated CAD model 7072: the walk of `not_changed` goes from a DISTANCE with a
    /// dimension variable to the variable, then through the e node of a linear equation to the second variable and
    /// to its DISTANCE (`e_hit`, 0x269b40, and `DCM2_variable_g_node::set_not_changed`, 0xb7d660).
    fn walk_v_hit(&self, g: Id<GNode>, passive: bool, walk: &Walk<'_>) -> bool {
        match walk.hits {
            Hits::NotChanged { .. } | Hits::ResetTransforms(_) => true,
            Hits::NotConsistent(_) => !passive,
            Hits::SeekFixed { .. } | Hits::TransformUnresolved(_) | Hits::CollectBondsOnSet(_) => false,
            Hits::SoftReference { .. } | Hits::ResetInt | Hits::TransformAll(..) => !self.is_variable_g(g),
        }
    }

    /// Slot 7 (`variable_v_hit(cf)`) of the data for the cf node (+128) of a d node with the variable `v`. The result
    /// `true` lets the walk go to `v`. O(1).
    ///
    /// - `DCM2_not_changed_data` and `DCM2_reset_transforms_data` (0x269ae0): `true`.
    /// - `DCM2_not_consistent_data` (0x269c80): `true` for a passive cf node (+52 is 1). The cf node of a dimension
    ///   variable, and of the variable of a chain, is passive after `DCM2_d_node::free_subgraph` (0x400cc0).
    /// - `DCM2_seek_fixed_data` and `DCM2_transform_unresolved_data` (0x269b00): `false`.
    /// - The soft reference, `DCM2_reset_int_data`, and `DCM2_transform_all_data` (0x269e60): slot 309 of `v` gives
    ///   `v`, thus `false`.
    fn walk_variable_v_hit(&self, v: Id<GNode>, walk: &Walk<'_>) -> bool {
        match walk.hits {
            Hits::NotChanged { .. } | Hits::ResetTransforms(_) => true,
            Hits::NotConsistent(_) => self.dimension_cf_passive(v),
            Hits::SeekFixed { .. }
            | Hits::TransformUnresolved(_)
            | Hits::SoftReference { .. }
            | Hits::ResetInt
            | Hits::TransformAll(..)
            | Hits::CollectBondsOnSet(_) => false,
        }
    }

    /// `true` for a node that is not a geometry, but whose walk has only the steps of a plain node: a
    /// `DCM2_pattern_star`, a `DCM2_midpt_star`, a `DCM2_symmetry_star`, and a `DCM2_equal_relative_transform_star`
    /// (type 15), and a `DCM2_linear_pattern_node` (type 16). O(1).
    ///
    /// Measured with `gdb` in the generated seed 3343 (`jiggle_unresolved_list`, `transform_unresolved`): the pattern
    /// star and the linear pattern node use `DCM2_g_node_data::all_connected` (0x5df9b0). Their computing object
    /// (+304), offset list (+192), and list +344 are null, and the slots 48 and 59 are the base functions. The linear
    /// pattern node has one radius bond (+176), the value of the pattern. `transform_geometry` (0x591660) does not
    /// transform a geometry with a type bit of 0xA703800, thus `g_hit` writes nothing into the nodes.
    ///
    /// The midpoint star and the symmetry star have the base slots 36, 48, 59, 69, 70, 94, 241, and 310 (measured in
    /// the relocations of the vtables 0xdd8da0 and 0xe1e4d8). Their star d nodes have the base slots 36, 30, 82, 164,
    /// and 262. Measured with `gdb` in the generated CAD seed 11360: the walk of `not_changed` visits the midpoint
    /// star with a `DCM2_g_node_data`, and the star gives the partners of its two bonds, in the sequence of its bond
    /// list.
    ///
    /// The star of an equal relative transform (`DCM2_equal_relative_transform_star`, vtable 0xe13f70) has the base
    /// slots 36 (`DCM2_g_node::all_connected`), 48 (`parent`), 59 (`position_only_partner`), 69, 70, 94 (`unmovable`),
    /// 241, and 310 (`variable_g`), and its star d nodes (vtable 0xe14b38) have the base slot 36
    /// (`DCM2_d_node::all_connected`) and the base slot 262 (`internal_to_set`). Measured with `gdb` in the loaded
    /// library (the API model of seed 4190). The 2D pattern star (`DCM2_patt2d_star`) is not measured and stops the
    /// walk.
    ///
    /// The hub of a PGM loop dimension (`DCM2_pgm_loop_hub_g_node`, type 24, vtable 0xe09ad0, and the centroid hub,
    /// vtable 0xe0a680) has the base slots 36 (0x2834a0, which calls slot 2 of its `DCM2_g_node_data`), 48, 59, 69, 70,
    /// 94, 241, and 310 (read in the two vtables of the loaded library with `gdb`).
    ///
    /// A `DCM2_chain_g_node` (vtable 0xda3ed8) also has the base slots of the walk. Measured with `gdb` in the
    /// generated COMSOL seed 11955 (step 407): `set_uncomputed_statuses` of a chain gives a walk of `not_changed` and a
    /// walk of `reset_not_changed_transforms` from the chain. Each walk visits the chain with a `DCM2_g_node_data`
    /// and gives no next node.
    ///
    /// The plan node of a partly over-defined subdiagram (`DCM2_part_od_sub_g_node`, vtable 0xdb4b18) has the base
    /// slots of the walk too (refer to the module `numeric::part_od`). Slot 120 of the PGM interface
    /// (`propagate_not_changed_for_everything`) gives it slot 72 in the generated PGM model of the seed 10.
    fn plain_walk_node(&self, g: Id<GNode>) -> bool {
        use crate::system::star::StarKind;
        let node = &self.g_nodes[g];
        match self.geometry(g).kind {
            GeometryKind::STAR_NODE => node.star.as_ref().is_some_and(|s| {
                matches!(
                    s.kind,
                    StarKind::Pattern | StarKind::Midpoint | StarKind::Symmetry | StarKind::EqualRelativeTransform
                )
            }),
            GeometryKind::LINEAR_PATTERN => node.pattern.is_some(),
            GeometryKind::PGM_LOOP_HUB_NODE => node.pgm_hub.is_some(),
            GeometryKind::NOT_GEOMETRY if node.part_od.is_some() => true,
            _ => node.chain.is_some(),
        }
    }

    /// `DCM2_g_node_data::all_con_hn(search, caller)` (0x5df770): the bonds of `g`. O(b).
    ///
    /// The loop goes through all the bonds of the list (+168), also the passive bonds, and skips the caller bond and
    /// the bonds of [`Self::all_con_hn_skips`]. Then `d_hit` makes the decision. With `true`, the partner goes into
    /// `next` with the other bond of the d node as its caller bond. A d node with its two ends on `g` gives no
    /// partner, but a curve length (the type 25, with no t nodes) gives its solve object with no caller. Then the
    /// variable, or else the equal size of an internal equal dimension, goes into `next`.
    fn all_con_hn(&mut self, g: Id<GNode>, caller: Option<Caller>, walk: &mut Walk<'_>, next: &mut NextNodes) {
        let caller = Caller::bond(caller);
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            if Some(h) == caller {
                continue;
            }
            let d = self.bonds[h].d_node;
            let variable = self.v_variable_g(VNode::D(d));
            if self.all_con_hn_skips(g, d, variable.is_some()) {
                continue;
            }
            if !self.walk_d_hit(h, walk) {
                continue;
            }
            let pair = self.other_bond(h);
            let partner = self.bonds[pair].g_node;
            if partner != g {
                next.push((WalkNode::G(partner), Some(Caller::Bond(pair))));
            } else if self.d_nodes[d].kind.0 == CURVE_LENGTH && !self.use_t_nodes(self.partition_of(g)) {
                // Slot 305 (`solve_object`) of the curve length d node goes to slot 2 of the search with no caller.
                next.push((WalkNode::G(self.curve_length_solve_object(d)), None));
            }
            // The cf node (+128) of a d node with a variable: slot 7 (`variable_v_hit`) of the data, then the
            // variable g node (slot 309 of the g node of the cf node) with no caller node. Else an internal equal
            // dimension (+288) gives its equal size (slot 77) with its hes node (slot 76) as the caller node.
            if let Some(v) = variable {
                if self.walk_variable_v_hit(v, walk) {
                    next.push((WalkNode::G(v), None));
                }
            } else if self.an_internal_equal_dimension(d) {
                let size = self
                    .equal_size_of_d(d)
                    .expect("an internal equal dimension has its equal size (slot 77)");
                next.push((WalkNode::G(size), Some(Caller::Hes(d))));
            }
        }
    }

    /// `DCM2_d_node::internal_to_set()` (slot 262, 0x404ad0): the graph nodes (`DCM2_h_node::graph_node`, the set of a
    /// member, else the node) of the two bonds of `d` are one node with a type bit of 0x4000380 (a set). O(1), and O(p)
    /// in the p nodes for the type 46.
    ///
    /// A PARAMETER_VALUE (46) then goes to `internal_to_set.part.0` (0x404970): the p node (`parameter_node(h)`) of
    /// each of the two bonds that has one gives the d node of its bond (+112), and slot 262 of that d node must also
    /// give `true`. A CURVE_LENGTH d node (the type 25) has its own slot 262 ([`Self::curve_length_internal_to_set`]).
    ///
    /// Measured with `gdb` in the wide model 15823 (the last chance subdiagram at the call 277 of `d_node_row`): the
    /// DEPENDENCE, PARAMETER_VALUE, and COINCIDENT d nodes of the point 13 to the members of a set of the type 10 give
    /// no `d_hit` in `all_con_hn` (0x5df770).
    pub(crate) fn internal_to_set(&self, d: Id<DNode>) -> bool {
        if self.d_nodes[d].kind.0 == CURVE_LENGTH {
            return self.curve_length_internal_to_set(d);
        }
        let [h1, h2] = self.d_nodes[d].bonds;
        let graph = self.graph_node(self.bonds[h1].g_node);
        if self.geometry(graph).type_bit & SET_TYPE_BITS == 0 || graph != self.graph_node(self.bonds[h2].g_node) {
            return false;
        }
        if self.d_nodes[d].kind.0 != PARAMETER_VALUE {
            return true;
        }
        let parameter_d = |h: Id<Bond>| {
            self.parameter_node_of_bond(self.bonds[h].g_node, h)
                .map(|p| self.bonds[self.p_nodes.nodes[p].bond].d_node)
        };
        let first = parameter_d(h1).is_none_or(|x| self.internal_to_set(x));
        let second = parameter_d(h2).is_none_or(|x| self.internal_to_set(x));
        first && second
    }

    /// `DCM2_g_node::in_scalable_set()` (0x5f3d60): `g` is a member of a set (`my_set(false)`) whose type is not 10.
    /// O(1).
    #[must_use]
    pub(crate) fn in_scalable_set(&self, g: Id<GNode>) -> bool {
        self.my_set(g).is_some_and(|set| self.geometry(set).kind.0 != 10)
    }

    /// The first test of each bond of `DCM2_g_node_data::all_con_hn` (0x5df770) on the node `g`: `true` if the walk
    /// skips the bond of the d node `d` with no `d_hit`. The walk skips a d node internal to a set ([`Self::internal_to_set`])
    /// that has no variable (`variable`, the cf node +128) and is not an internal equal dimension, if `g` is not in a
    /// scalable set ([`Self::in_scalable_set`]). A PARAMETER_VALUE (46) is not skipped if
    /// [`Self::internal_parameter_value_walks`] gives `true`. O(p) in the p nodes.
    #[must_use]
    pub(crate) fn all_con_hn_skips(&self, g: Id<GNode>, d: Id<DNode>, variable: bool) -> bool {
        !self.in_scalable_set(g)
            && !variable
            && !self.an_internal_equal_dimension(d)
            && self.internal_to_set(d)
            && (self.d_nodes[d].kind.0 != PARAMETER_VALUE || !self.internal_parameter_value_walks(d))
    }

    /// The test of a PARAMETER_VALUE (46) `d` internal to a set in `DCM2_g_node_data::all_con_hn` (0x5df770): the walk
    /// asks `d_hit` only if the d node of the bond (+112) of the p node `parameter_node(g1, d)` (0x854dc0, g1 the node of
    /// the first bond) is an internal equal dimension. O(p) in the p nodes.
    ///
    /// # Panics
    ///
    /// If `d` has no p node: the original reads the bond of a null p node.
    pub(crate) fn internal_parameter_value_walks(&self, d: Id<DNode>) -> bool {
        let h = self.d_nodes[d].bonds[0];
        let p = self
            .parameter_node_of_bond(self.bonds[h].g_node, h)
            .expect("a PARAMETER_VALUE internal to a set in all_con_hn (0x5df770) has its p node");
        self.an_internal_equal_dimension(self.bonds[self.p_nodes.nodes[p].bond].d_node)
    }

    /// `DCM2_curve_length_d_node::internal_to_set()` (slot 262, 0x2f4a60) with `within_set` (0x2f3ae0): the two p
    /// nodes of the first bond h (`parameter_node(h)` and `parameter_node(pair of h)`, each of the g node of h) are
    /// fixed (+248 is 0), and the graph node of h is a set. O(p) in the p nodes.
    fn curve_length_internal_to_set(&self, d: Id<DNode>) -> bool {
        let h = self.d_nodes[d].bonds[0];
        let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
        let g = self.bonds[h].g_node;
        let fixed = |b: Id<Bond>| {
            self.parameter_node_of_bond(g, b)
                .map(|p| self.p_nodes.nodes[p].fixed == FixedState::FIXED)
        };
        let first = fixed(h) == Some(true);
        fixed(pair) == Some(true) && self.geometry(self.graph_node(g)).type_bit & SET_TYPE_BITS != 0 && first
    }

    /// `DCM2_g_node_data::all_con_hr(search)` (0x5df600): the radius bonds of `g`. O(r).
    ///
    /// The loop goes through all the radius bonds of the list (+176), and slot 5 (`r_hit`) of the data gets the r
    /// node of each. Slot 5 of each data class gives `true` only for an active radius bond (+52 is 0):
    ///
    /// - `DCM2_all_connected_data::r_hit` (0x269af0), the `r_hit` of each class other than the next one, only reads.
    /// - `DCM2_not_consistent_data::r_hit` (0x269c10): an active radius bond gives its r node the status of the data
    ///   (slot 30).
    ///
    /// After `true`, an r node with a variable (+128, `DCM_add_vr`) calls slot 7 (`variable_v_hit`,
    /// [`Self::walk_variable_v_hit`]) with the cf node of the variable (`cf_of_variable_v`, +528), and the variable
    /// goes into `next` with no caller node. Slot 77 (`equal_size`) of a plain r node is the base function.
    ///
    /// The port keeps no passive state of a radius bond (+52). `DCM2_hr_node::passify` (0x61e0d0) moves the bond to
    /// the tail and decreases the active count (+16). Thus a radius bond is passive if its position in the list is
    /// not less than the active count.
    fn all_con_hr(&mut self, g: Id<GNode>, walk: &Walk<'_>, next: &mut NextNodes) {
        let Some(list) = self.g_nodes[g].radius_bonds else {
            return;
        };
        let active = usize::try_from(self.g_nodes[g].radius_bond_counts.0[0]).unwrap_or(0);
        let radius_bonds = nodes_of(&self.radius_bonds, &self.radius_bond_lists, list);
        for h in radius_bonds.into_iter().take(active) {
            let r = self.radius_bonds[h].r_node;
            if let Hits::NotConsistent(s) = walk.hits {
                self.set_worse_r_status(r, s);
            }
            if let Some(v) = self.r_nodes[r].variable
                && self.walk_variable_v_hit(v, walk)
            {
                next.push((WalkNode::G(v), None));
            }
        }
    }

    /// Slot 3 (`g_hit`) of the data. The result `true` lets the walk go through the bonds of `g`. O(r) in the
    /// radius bonds of `g`.
    ///
    /// - `DCM2_not_changed_data::g_hit` (0x26cda0): without a flag, slot 69 (`set_not_changed(true)`). With a flag,
    ///   `set_not_changed(false)`, and the node goes into the flag. With the byte +32, an under-defined bit set (+508)
    ///   that is not −1 becomes 0. The result is `true` for a free node: +140 as an unsigned value is more than 1.
    /// - `DCM2_reset_transforms_data::g_hit` (0x26c3f0): a node in the flag of `not_changed` gets slot 241
    ///   (`reset_geometry_transform(true)`) if slot 94 (`unmovable(null)`) gives `false`. The result is the same as
    ///   above.
    /// - `DCM2_not_consistent_data::g_hit` (0x269bd0): slot 310 (`variable_g`, 0x60e5f0) gives a null value for a
    ///   plain node. Thus the function writes nothing into the node. Slot 310 of a variable g node (0x287ba0) gives
    ///   the node, which then gets slot 70 ([`Self::variable_g_set_not_consistent`]). The result is always `true`.
    ///
    /// A variable g node has its own slot 69 (`DCM2_variable_g_node::set_not_changed`, 0xb7d660) and slot 241
    /// (`DCM2_variable_g_node::reset_geometry_transform`, 0xb7bdc0).
    fn walk_g_hit(&mut self, g: Id<GNode>, walk: &mut Walk<'_>) -> bool {
        match &mut walk.hits {
            Hits::NotChanged { underdefined, flag, .. } => {
                match flag {
                    Some(flag) => {
                        self.set_not_changed(g, false);
                        flag.insert(g);
                    }
                    None => self.set_not_changed(g, true),
                }
                let node = &mut self.g_nodes[g];
                if *underdefined && node.underdefined != -1 {
                    node.underdefined = 0;
                }
            }
            Hits::ResetTransforms(flag) => {
                if flag.contains(&g) && !self.unmovable(g) {
                    if self.is_variable_g(g) {
                        self.variable_g_reset_geometry_transform(g);
                    } else {
                        self.reset_geometry_transform(g);
                    }
                }
            }
            Hits::NotConsistent(s) => {
                if self.is_variable_g(g) {
                    self.variable_g_set_not_consistent(g, *s);
                }
                return true;
            }
            Hits::SeekFixed { count, last } => {
                if self.unmovable(g) {
                    *count += 1;
                    *last = Some(g);
                }
                return true;
            }
            Hits::TransformUnresolved(t) => {
                let status = self.s_status(g);
                if !self.unmovable(g) && (status <= 3 || status == NOT_CHANGED) && self.my_set(g).is_none() {
                    let t = *t;
                    self.transform_geometry(g, &t);
                }
                return true;
            }
            Hits::SoftReference { number, freedom, .. } => {
                if !self.geometry(g).is_not_geometry() {
                    self.g_nodes[g].number = *number;
                }
                if self.soft_constraint(g) {
                    let mut bf = *freedom;
                    self.add_body_constraint(&mut bf, g, None);
                    *freedom = bf;
                    return false;
                }
                return true;
            }
            Hits::ResetInt => {
                self.g_nodes[g].number = 0;
                return true;
            }
            Hits::CollectBondsOnSet(_) => return true,
            Hits::TransformAll(t, _) => {
                if self.unmovable(g) {
                    return false;
                }
                if self.my_set(g).is_none() && !self.geometry(g).is_not_geometry() {
                    let t = *t;
                    self.transform_geometry_rigid(g, &t);
                }
                return true;
            }
        }
        !matches!(self.g_nodes[g].fixed, FixedState::FIXED | FixedState::FROZEN)
    }

    /// Slot 4 (`d_hit`) of the data, with the bond `h` of the present g node. The result `true` lets the walk go to
    /// the partner. O(1).
    ///
    /// - `DCM2_not_changed_data::d_hit` (0x26bf40): with the byte +33, or for a d node that `always_hit` accepts, or
    ///   if one of the two bonds is active (+52 is 0), `DCM2_v_node::set_not_changed` (0xb86470: slot 30 with 10) and
    ///   `true`. With two passive bonds, the same result if slot 201 (`a_transient_bond(d)`) of the computing object
    ///   (+304) of the g node of `h`, or else of the g node of the pair, gives `true`
    ///   ([`Self::transient_bond_of_computing_objects`]).
    /// - `DCM2_reset_transforms_data::d_hit` (0x26e310): the same tests without the byte +33, and with no status.
    /// - `DCM2_not_consistent_data::d_hit` (0x26b8c0): for an active `h`, slot 30 (`set_worse_status`) with the
    ///   status of the data and `true`. For a passive `h`, the result is slot 82 and then slot 164 of the d node, with
    ///   no status. Slot 82 of a plain d node gives 0, thus `false`. A `DCM2_renormalise_d_node` of a split has slot
    ///   82 `renormalised` (0x3fe3a0, 1) and slot 164 `defining` (0x3fe4e0, the byte +320). Thus the walk goes
    ///   through the passive renormalised d node of a split child while it is defining (measured with `gdb` in the
    ///   CAD seed 16063: the walk goes from the split child of a point on an ellipse to the other split child, and a
    ///   concentric d node of the ellipse gets the status 8).
    fn walk_d_hit(&mut self, h: Id<Bond>, walk: &mut Walk<'_>) -> bool {
        let d = self.bonds[h].d_node;
        let one_active = !self.bonds[h].passive || !self.bonds[self.other_bond(h)].passive;
        match &mut walk.hits {
            Hits::SoftReference { second, freedom, .. } => {
                if !self.soft_d_hit_gate(d, *second) {
                    return false;
                }
                let other = self.bond_partner(h);
                let mut bf = *freedom;
                let graph = self.walk_graph_node(other);
                let result = if self.soft_constraint(graph) {
                    self.add_body_constraint(&mut bf, graph, None);
                    false
                } else if self.soft_constraint(other)
                    || crate::system::System::<F>::shaping_constraint(self.d_nodes[d].kind.0)
                {
                    self.add_body_constraint(&mut bf, other, None);
                    false
                } else {
                    true
                };
                *freedom = bf;
                return result;
            }
            Hits::ResetInt => return true,
            Hits::CollectBondsOnSet(stack) => {
                if self.bonds[h].passive || self.bonds[self.other_bond(h)].passive {
                    return false;
                }
                let through = self.d_nodes[d].properties & 1 != 0;
                if !through {
                    stack.push(h);
                }
                return through;
            }
            Hits::TransformAll(_, no_angles) => {
                if !self.soft_d_hit_gate(d, *no_angles) {
                    return false;
                }
                let graph = self.walk_graph_node(self.bond_partner(h));
                return !self.unmovable(graph);
            }
            _ => {}
        }
        match walk.hits {
            Hits::NotChanged { all_dimensions, .. } => {
                let hit =
                    all_dimensions || self.always_hit(d) || one_active || self.transient_bond_of_computing_objects(h);
                if hit {
                    self.set_worse_d_status(d, NOT_CHANGED);
                }
                hit
            }
            Hits::ResetTransforms(_) => self.always_hit(d) || one_active || self.transient_bond_of_computing_objects(h),
            Hits::NotConsistent(s) => {
                if self.bonds[h].passive {
                    return self.split_nodes.renormalised.get(&d).is_some_and(|r| r.active);
                }
                self.set_worse_d_status(d, s);
                true
            }
            Hits::SeekFixed { .. } => self.d_nodes[d].flags & 2 == 0 && !self.bonds[h].passive,
            Hits::TransformUnresolved(_) => !self.bonds[h].passive,
            Hits::SoftReference { .. } | Hits::ResetInt | Hits::TransformAll(..) | Hits::CollectBondsOnSet(_) => {
                unreachable!("the first match gives the result of these hits")
            }
        }
    }

    /// Slot 11 (`child_hit`) of the data: `true` lets the walk go to a split child. O(1).
    ///
    /// `DCM2_reset_transforms_data::variable_v_hit` (0x269ae0, `true`) is slot 11 of the data of `not_changed`, of
    /// `reset_not_changed_transforms`, of the soft reference, of `DCM2_reset_int_data`, and of
    /// `DCM2_transform_all_data`. The other three data classes have 0x269b00 (`false`).
    fn walk_child_hit(walk: &Walk<'_>) -> bool {
        !matches!(
            walk.hits,
            Hits::NotConsistent(_) | Hits::SeekFixed { .. } | Hits::TransformUnresolved(_) | Hits::CollectBondsOnSet(_)
        )
    }

    /// Slot 10 (`parent_hit(child)`) of the data: `true` lets the walk go from the split child `child` to its parent
    /// (slot 48). O(1).
    ///
    /// - `DCM2_not_changed_data` and `DCM2_reset_transforms_data` (0x26c520): slot 254 (`positioned`) of `child`,
    ///   which is slot 7 of its split data (`DCM2_split_child_data::positioned`, 0x9b06a0, the byte +32).
    /// - `DCM2_soft_reference_data` (0x26b7f0): if slot 94 (`unmovable(null)`) of the parent gives `true`, the parent
    ///   goes into the body freedom (`add_constraint(freedom, parent, null)`), and the result is `false`. Else `true`.
    /// - `DCM2_reset_int_data` (0x269ae0): `true`.
    /// - `DCM2_transform_all_data` (0x269eb0): slot 94 (`unmovable(null)`) of the parent gives `false`.
    /// - The not consistent, seek fixed, and transform unresolved data (0x269b00): `false`.
    fn walk_parent_hit(&mut self, child: Id<GNode>, parent: Id<GNode>, walk: &mut Walk<'_>) -> bool {
        match &mut walk.hits {
            Hits::NotChanged { .. } | Hits::ResetTransforms(_) => self.split_nodes.positioned.contains(&child),
            Hits::SoftReference { freedom, .. } => {
                if !self.unmovable(parent) {
                    return true;
                }
                let mut bf = *freedom;
                self.add_body_constraint(&mut bf, parent, None);
                *freedom = bf;
                false
            }
            Hits::ResetInt => true,
            Hits::TransformAll(..) => !self.unmovable(parent),
            Hits::NotConsistent(_)
            | Hits::SeekFixed { .. }
            | Hits::TransformUnresolved(_)
            | Hits::CollectBondsOnSet(_) => false,
        }
    }

    /// Slot 13 of the data for the position-only partner (slot 59) of a node: `true` lets the walk go to the partner.
    /// O(1).
    ///
    /// The soft reference, `DCM2_reset_int_data`, and `DCM2_transform_all_data` have 0x269ae0 (`true`). The other
    /// five data classes have 0x269b00 (`false`).
    fn walk_partner_hit(walk: &Walk<'_>) -> bool {
        matches!(
            walk.hits,
            Hits::SoftReference { .. } | Hits::ResetInt | Hits::TransformAll(..)
        )
    }

    /// The renormalised radii of `g` in `DCM2_g_node_data::all_connected` (0x5df9b0, after the renormalised bonds):
    /// for each of the first n radius bonds from the head (n the active count +16, read again after each bond), slot
    /// 159 of the r node (`renormalise_r_node`, 0x944710, else null) and slot 15 (`renormalised_radius_hit`) of the
    /// data. With `true`, [`Self::renormalised_radius_next`] goes into `next` with no caller node. O(r·h) in the radius
    /// bonds and the hren nodes.
    ///
    /// Slot 15 of `DCM2_not_changed_data` and `DCM2_reset_transforms_data` is 0x269b60: `true` if the r node is not
    /// `defining` (slot 160, [`Self::r_defining`]). The other data classes of the walk have 0x269b00, which gives
    /// `false` (measured with `gdb` in the vtables of the eight data classes).
    fn walk_renormalised_radii(&self, g: Id<GNode>, walk: &Walk<'_>, next: &mut NextNodes) {
        if !matches!(walk.hits, Hits::NotChanged { .. } | Hits::ResetTransforms(_)) {
            return;
        }
        let Some(list) = self.g_nodes[g].radius_bonds else {
            return;
        };
        let mut h = self.radius_bond_lists[list].head();
        let mut i = 0;
        while i < self.g_nodes[g].radius_bond_counts.0[0] {
            let Some(cur) = h else { break };
            h = self.radius_bonds[cur].links.next();
            let r = self.radius_bonds[cur].r_node;
            if let Some(x) = self.renormalised_radius_next(r)
                && !self.r_defining(r)
            {
                next.push((WalkNode::G(x), None));
            }
            i += 1;
        }
    }

    /// Slot 12 (`renormalised_bond_hit(h)`) of the data, for a bond `h` whose d node is a renormalised d node. The
    /// result is the next g node, or `None` for null. O(1).
    ///
    /// - `DCM2_not_consistent_data` (0x269ca0): null if the d node is `defining` (slot 164, the byte +320). Else the
    ///   partner of the ring (slot 162, `renormalise_partner`) must be `defining`, and the result is the g node of its
    ///   first bond.
    /// - `DCM2_not_changed_data` and `DCM2_reset_transforms_data` (0x26a5b0): the g node of the first bond of the
    ///   partner if `DCM2_d_node::renormalised_in_set` (0x408710) of the partner gives `true`. That test needs
    ///   `my_set` of the two ends, which is null in the port. Thus null.
    /// - The other data classes (0x269b10): null.
    fn walk_renormalised_bond_hit(&self, h: Id<Bond>, walk: &Walk<'_>) -> Option<Id<GNode>> {
        let Hits::NotConsistent(_) = walk.hits else {
            return None;
        };
        let d = self.bonds[h].d_node;
        let r = &self.split_nodes.renormalised[&d];
        if r.active || !self.split_nodes.renormalised[&r.partner].active {
            return None;
        }
        Some(self.bonds[self.d_nodes[r.partner].bonds[0]].g_node)
    }

    /// The test of two passive bonds in `d_hit` of `DCM2_not_changed_data` (0x26bf40) and of
    /// `DCM2_reset_transforms_data` (0x26e310): slot 201 (`a_transient_bond(d)`) of the computing object (+304) of the
    /// g node of `h`, and then of the g node of its pair. O(s) in the supports of the two objects.
    ///
    /// Slot 201 of a `DCM2_resolved_set` (0x9116e0) is `true` if `d` is the d node of a support (the array +528). The
    /// first part of slot 201 of a `DCM2_ladder_resolved_set` (0xae56e0) reads its external bonds (the array +544) in
    /// the same way. Then, for each support object (the array +552), the star node (slot 279) of the d node of its
    /// ladder bond gives `true` if `d` is one of its three star d nodes (+528, +536, +544). Slot 201 of the other
    /// computing objects of the port (a numeric node, a partly over-defined node,
    /// a symmetric pair, and a chain) is the base `DCM2_g_node::a_transient_bond` (0x5e8030), which gives `false`.
    ///
    /// Measured with `gdb` in the CAD model of the seed 6290 (the evaluate of step 245): after the failure of a numeric
    /// node, the walk of `not_changed` goes through the passive TANGENT of app#9 and app#14, because app#14 is a member
    /// of a resolved set with that TANGENT as a support. Thus app#14 and app#13 get the status 10.
    ///
    /// # Panics
    ///
    /// If the d node of a ladder support object is not a star d node (the original calls `BUG()`).
    fn transient_bond_of_computing_objects(&self, h: Id<Bond>) -> bool {
        let d = self.bonds[h].d_node;
        [h, self.other_bond(h)].iter().any(|&b| {
            let Some(c) = self.g_nodes[self.bonds[b].g_node].computing_object else {
                return false;
            };
            let Some(node) = self.g_nodes.get(c) else {
                return false;
            };
            let supports = |list: &[Id<Bond>]| list.iter().any(|&s| self.bonds[s].d_node == d);
            if let Some(set) = &node.set {
                return supports(&set.supports);
            }
            if let Some(ladder) = &node.ladder_set {
                return supports(&ladder.supports)
                    || ladder.links.iter().flatten().any(|link| {
                        let star = self
                            .star_of_d(self.bonds[link.h].d_node)
                            .expect("the d node of a ladder support object is a star d node (slot 279)");
                        let data = self.g_nodes[star]
                            .star
                            .as_ref()
                            .expect("a star g node has its star data");
                        data.d_nodes.contains(&Some(d))
                    });
            }
            false
        })
    }

    /// The d nodes that `d_hit` of `DCM2_not_changed_data` and of `DCM2_reset_transforms_data` always accepts: an
    /// internal equal dimension (`an_internal_equal_dimension`, 0x40b6e0: the equal handler +288 is not null), the
    /// types 72, 13, and 17, and the d nodes with bit 13 of the flag word +296. O(1).
    ///
    /// Measured with `gdb` in the CAD model of the seed 27138: the walk of `not_changed` after the failure of a
    /// compute goes from the line app#25 through the passive internal distance cn 119 of an `EQUAL_DISTANCE` to the
    /// point app#29, which gets the status 10.
    fn always_hit(&self, d: Id<DNode>) -> bool {
        let node = &self.d_nodes[d];
        self.an_internal_equal_dimension(d)
            || ALWAYS_HIT_TYPES.contains(&node.kind.0)
            || node.flags & ALWAYS_HIT_FLAG != 0
    }

    /// `DCM2_g_node::set_not_changed(reset)` (slot 69, 0x5e6fa0). O(r) in the active radius bonds.
    ///
    /// 1. With `reset`: slot 241 (`reset_geometry_transform(true)`) if slot 94 (`unmovable(null)`) gives `false`.
    /// 2. Slot 30 (`set_worse_status`) with 10 (`NOT_CHANGED`).
    /// 3. `DCM2_v_node::set_not_changed` (0xb86470: slot 30 with 10) on the r node of each of the first n radius
    ///    bonds (+176), with n the active count (+16).
    ///
    /// A variable g node has its own slot 69 ([`Self::variable_g_set_not_changed`]). Slot 69 of a scalable g node
    /// (0x35d550) first gives its scale d node `DCM2_v_node::set_not_changed` (0xb86470: slot 30 with 10), then runs
    /// this function. The node is not a geometry, thus slot 241 does not change it, and it has no radius bond.
    pub(crate) fn set_not_changed(&mut self, g: Id<GNode>, reset: bool) {
        if let Some((r, end)) = self.r_scalable_end(g) {
            // `DCM2_r_scalable_g_node::set_not_changed` (0x35d580): slot 69 of the g node of the radius bond of its
            // scale r node with `true`, then `DCM2_v_node::set_not_changed` of the r node.
            self.set_not_changed(end, true);
            self.set_worse_r_status(r, NOT_CHANGED);
        }
        if let Some(d) = self.d_scalable_node(g) {
            self.set_worse_d_status(d, NOT_CHANGED);
        }
        if self.g_nodes[g].affine.is_some() {
            // `DCM2_affine_g_node::set_not_changed` (0x35d080): each d node gets the status 10 first.
            self.affine_set_d_not_changed(g);
        }
        if self.is_variable_g(g) {
            self.variable_g_set_not_changed(g, reset);
            return;
        }
        if reset && !self.unmovable(g) {
            self.reset_geometry_transform(g);
        }
        self.set_worse_g_status(g, NOT_CHANGED);
        let node = &self.g_nodes[g];
        let Some(list) = node.radius_bonds else {
            return;
        };
        let count = usize::try_from(node.radius_bond_counts.0[0]).unwrap_or(0);
        for h in nodes_of(&self.radius_bonds, &self.radius_bond_lists, list)
            .into_iter()
            .take(count)
        {
            let r = self.radius_bonds[h].r_node;
            self.set_worse_r_status(r, NOT_CHANGED);
        }
    }

    /// The v node of the variable g node `v` (`variable_v`, the owner of the cf node +528): a d node, or the r node of
    /// a variable from `DCM_add_vr`, with the passive state of that cf node (+52). `None` for a free variable. O(1).
    pub(crate) fn variable_g_v_node(&self, v: Id<GNode>) -> Option<(VNode, bool)> {
        let node = &self.g_nodes[v];
        if let Some(public) = node.public_variable.as_ref() {
            return public.dimension.map(|owner| (owner, public.dimension_passive));
        }
        node.variable
            .as_ref()
            .map(|chain| (VNode::D(chain.d_node), chain.cf_passive))
    }

    /// Slot 30 (`set_worse_status(status)`) of the v node `v`: a d node or an r node. O(1).
    fn set_worse_v_status(&mut self, v: VNode, status: i32) {
        let _ = match v {
            VNode::D(d) => self.set_worse_d_status(d, status),
            VNode::R(r) => self.set_worse_r_status(r, status),
        };
    }

    /// `DCM2_variable_g_node::set_not_changed(reset)` (slot 69, 0xb7d660). O(1).
    ///
    /// 1. Slot 30 (`set_worse_status`) with 10 (`NOT_CHANGED`).
    /// 2. With a v node (+528): slot 30 of the v node with 10.
    /// 3. With `reset`: slot 241 ([`Self::variable_g_reset_geometry_transform`]). The function does not read slot 94
    ///    (`unmovable`).
    fn variable_g_set_not_changed(&mut self, v: Id<GNode>, reset: bool) {
        self.set_worse_g_status(v, NOT_CHANGED);
        if let Some((owner, _)) = self.variable_g_v_node(v) {
            self.set_worse_v_status(owner, NOT_CHANGED);
        }
        if reset {
            self.variable_g_reset_geometry_transform(v);
        }
    }

    /// `DCM2_variable_g_node::reset_geometry_transform(true)` (slot 241, 0xb7bdc0). O(1).
    ///
    /// Slot 27 of the scalar freedom (+208), `DCM2_scalar_freedom::reset_transform(true)` (0x599a60, refer to
    /// [`crate::model::scalar_freedom::reset_transform`]). Then slot 369 (`set_value(value(1), false, true)`) with the
    /// value of the present state. The argument a3 is `true`: the PARAMETER_VALUE d node of the variable of the terms
    /// of a p node then does not write the help parameter of the bond of the p node
    /// ([`Self::public_variable_set_value_with`]). `gdb` measured the `api` session of the seed 111: after
    /// `restore_variable_dimensions` writes the solved value 1.2936, `set_failing_statuses_post_evaluate` resets the
    /// variable, and the output then sends `dimension_parameter_update(1.2936)`.
    fn variable_g_reset_geometry_transform(&mut self, v: Id<GNode>) {
        let (state, undone) = (self.globals.apply_state, self.globals.prepare_undone);
        let epsilon = self.globals.resolutions.relative;
        let (transforms, undo_for_dynamic) = self.variable_g_transforms_mut(v);
        crate::model::scalar_freedom::reset_transform(transforms, state, true, undo_for_dynamic, undone, epsilon);
        let value = self.variable_g_value_in(v, state);
        self.variable_g_set_value_with(v, value, true);
    }

    /// `DCM2_variable_g_node::set_not_consistent(s)` (slot 70, 0x9306a0). The result is the status v that the
    /// function writes. O(1).
    ///
    /// 1. v is 6 (`cmovz` at 0x9306b5) for `s` = 16, else `s`.
    /// 2. Slot 30 (`set_worse_status(v)`) on the node.
    /// 3. With a v node (+528) whose cf node is active (+52 is 0): slot 30 of the v node with v.
    pub(super) fn variable_g_set_not_consistent(&mut self, v: Id<GNode>, s: i32) -> i32 {
        let status = if s == FIND_STATUS { NOT_CONSISTENT_DIMENSIONS } else { s };
        self.set_worse_g_status(v, status);
        if let Some((owner, false)) = self.variable_g_v_node(v) {
            self.set_worse_v_status(owner, status);
        }
        status
    }

    /// `DCM2_g_node::reset_geometry_transform(true)` (slot 241, 0x591810) and `DCM2_geometry::reset_transform(true)`
    /// (slot 27, 0x5b3300). O(1).
    ///
    /// A node with a type bit of 0xA703800 does not change. For a different node, v is the slot S(state) of the
    /// apply-transforms state. In the states 4, 5, 8, and 13 (the bit set 0x2130), if the g2 byte +136 is 0, slot v
    /// becomes the inverse of slot 1 (`set_inverse` with E, 0xb17a40, [`Transform2d::set_inverse`]). In each other
    /// case, slot v becomes the identity, and for the types 8 and 9 the directed identity of the scale direction
    /// (slot 77 or 78 with (false, true)). With the argument `true`, the original does not read bit 0 of the geometry
    /// byte +372.
    ///
    /// An equal size has its own slot 241 (`DCM2_equal_scalar::reset_geometry_transform`, 0x47f860): it calls slot 27
    /// of its scalar freedom (+208), `DCM2_scalar_freedom::reset_transform(true)` (0x599a60). Refer to
    /// [`crate::model::scalar_freedom::reset_transform`].
    ///
    /// A public variable has its own slot 241 (`DCM2_variable_g_node::reset_geometry_transform`, 0xb7bdc0): the reset
    /// of the transform of its scalar freedom, then `set_value(value(true), false, true)` (slot 369). Measured with
    /// `gdb` in the wide model 18369: after a failed Newton pass, the winding angle of an arc length keeps the value
    /// of the start of the pass (3.2504375294909464), and the next last-chance compute starts from it.
    ///
    /// A set g node has its own slot 241 (`DCM2_set_g_node::reset_geometry_transform`, 0x964110): slot 241 of each
    /// member, from the head of the member list, then the base function on the set. Thus a set with m members takes
    /// O(m).
    pub(crate) fn reset_geometry_transform(&mut self, g: Id<GNode>) {
        if self.is_app_set(g) {
            for m in self.set_members(g) {
                self.reset_geometry_transform(m);
            }
        }
        let state = self.globals.apply_state;
        let epsilon = self.globals.resolutions.relative;
        let undone = self.globals.prepare_undone;
        if let Some(size) = self.g_nodes[g].equal_size.as_deref_mut() {
            let undo_for_dynamic = size.undo_for_dynamic;
            crate::model::scalar_freedom::reset_transform(
                &mut size.transforms,
                state,
                true,
                undo_for_dynamic,
                undone,
                epsilon,
            );
            return;
        }
        // `DCM2_variable_g_node::reset_geometry_transform(true)` (0xb7bdc0): slot 27 of its variable (+208,
        // `DCM2_scalar_freedom::reset_transform(true)`), then slot 369 (`set_value(value(true), false, true)`).
        if let Some(variable) = self.g_nodes[g].public_variable.as_deref_mut() {
            let undo_for_dynamic = variable.undo_for_dynamic;
            crate::model::scalar_freedom::reset_transform(
                &mut variable.transforms,
                state,
                true,
                undo_for_dynamic,
                undone,
                epsilon,
            );
            let value = variable.value_in(state);
            self.public_variable_set_value_with(g, value, true);
            return;
        }
        let geometry = self.geometry_mut(g);
        if geometry.is_not_geometry() {
            return;
        }
        let v = state.slot();
        if state.composes_with_slot_1() && !undone {
            let slots = &mut geometry.slots.slots;
            let slot_1 = slots[1];
            slots[v].set_inverse(&slot_1, epsilon);
        } else if matches!(geometry.kind.0, 8 | 9) {
            let e = self.aniso_set_direction(g, true);
            self.geometry_mut(g).slots.slots[v].set_directed_identity(e);
        } else {
            geometry.slots.slots[v].set_identity();
        }
    }

    /// The other bond of the d node of `h` (+64). O(1).
    fn other_bond(&self, h: Id<Bond>) -> Id<Bond> {
        self.bonds[h]
            .pair
            .expect("a bond of a d node has the other bond of the d node (+64)")
    }

    /// The g node at the other end of `h`: h +64, then +8, then +24. O(1).
    fn bond_partner(&self, h: Id<Bond>) -> Id<GNode> {
        self.bonds[self.other_bond(h)].g_node
    }

    /// The partner of the first bond of the list of `g`: one step along a chain in `chain_ends` (g +168, then +8,
    /// +64, +8, and +24). O(1).
    fn chain_next(&self, g: Id<GNode>) -> Id<GNode> {
        let head = self.bond_lists[self.g_nodes[g].bonds]
            .head()
            .expect("a node of a chain has a bond");
        self.bond_partner(head)
    }

    /// `DCM2_h_node::resolved_chain_end()` (0x61e5c0): the bond at the far end of the chain of `h`. O(c log c) in
    /// the length of the chain.
    ///
    /// The search starts at the other bond of `h`. At each bond, f is the first bond of the same list. The search goes
    /// to the other bond of f if these three conditions are true:
    ///
    /// - The g node of the list has one active bond (+16 is 1).
    /// - The other bond of f is passive (+52 is 1).
    /// - The g node is not fixed (+140 is not 0).
    ///
    /// A `DCM2_flagged_nodes` of the bonds stops the search at a bond that it found before.
    fn resolved_chain_end(&self, h: Id<Bond>) -> Id<Bond> {
        let mut end = self.other_bond(h);
        let mut found = BTreeSet::from([end]);
        loop {
            let node = &self.g_nodes[self.bonds[end].g_node];
            if node.bond_counts.0[0] != 1 {
                break;
            }
            let head = self.bond_lists[node.bonds]
                .head()
                .expect("a list with one active bond has a head");
            let far = self.other_bond(head);
            if !self.bonds[far].passive || node.fixed == FixedState::FIXED {
                break;
            }
            end = far;
            if !found.insert(far) {
                break;
            }
        }
        end
    }

    /// `DCM2_g_node::chain_ends(h1, h2, &e1, &e2)` (0x5e8310): the two ends of the chains of the bonds `h1` and `h2`.
    /// O(c (n + b)) in the length of the chains and the resolvable sets of `constrained_to`.
    ///
    /// e1 and e2 start as the g nodes of `resolved_chain_end` of `h1` and `h2`. p1 and p2 are the partners of `h1`
    /// and `h2`. A step goes from a node to the partner of the first bond of its list.
    ///
    /// - If e1 = e2 (one closed chain) and p1 is not e1: refer to `closed_chain_ends`.
    /// - If e1 and e2 are different, and p1 is not e1: the steps go from p1 until e1. The first node that
    ///   `constrained_to(node, e2)` gives a d node for becomes e1, and the function stops.
    /// - Then, if p2 is not e2: the steps go from p2 until e2. The first node that `constrained_to(node, e1)` gives
    ///   a d node for becomes e2.
    fn chain_ends(&self, h1: Id<Bond>, h2: Id<Bond>) -> (Id<GNode>, Id<GNode>) {
        let e1 = self.bonds[self.resolved_chain_end(h1)].g_node;
        let mut e2 = self.bonds[self.resolved_chain_end(h2)].g_node;
        let (p1, p2) = (self.bond_partner(h1), self.bond_partner(h2));
        if e1 == e2 {
            if e1 != p1 {
                return self.closed_chain_ends(e1, p1, p2);
            }
            return (e1, e2);
        }
        if e1 != p1 {
            let mut node = p1;
            loop {
                if self.constrained_to(node, e2).is_some() {
                    return (node, e2);
                }
                node = self.chain_next(node);
                if node == e1 {
                    break;
                }
            }
        }
        if p2 != e2 {
            let mut node = p2;
            loop {
                if self.constrained_to(node, e1).is_some() {
                    e2 = node;
                    break;
                }
                node = self.chain_next(node);
                if node == e2 {
                    break;
                }
            }
        }
        (e1, e2)
    }

    /// The case of `chain_ends` with one end e of the two chains (0x5e8343 thru 0x5e83d6). p1 and p2 are the partners
    /// of the two bonds. O(c²) in the length of the chain.
    ///
    /// A cursor starts at p1. If p2 is e, the cursor moves one step at a time until it is at e, and the result is (e,
    /// e). If p2 is not e, a second cursor moves from p2 until it is at the node of the first cursor. Then the result
    /// is that node two times. If the second cursor is at e first, the first cursor moves one step, and the search
    /// starts again. If the first cursor is at e, the result is (e, e).
    fn closed_chain_ends(&self, e: Id<GNode>, p1: Id<GNode>, p2: Id<GNode>) -> (Id<GNode>, Id<GNode>) {
        let mut cursor = p1;
        'search: loop {
            if p2 != e {
                let mut second = p2;
                loop {
                    if second == cursor {
                        return (second, second);
                    }
                    second = self.chain_next(second);
                    if second == e {
                        break;
                    }
                }
            }
            cursor = self.chain_next(cursor);
            if cursor == e {
                break 'search;
            }
        }
        (e, e)
    }

    /// `DCM2_g_node::get_possibly_resolvable_set(stack, flag, 1, false, 0, null)` (0x8ffb10 and 0x8ff560) for a node
    /// of the slice. The result is the stack in the push sequence. O((n + b) log n) in the set.
    ///
    /// The node goes on the stack with the flag. Then the search goes through the first n bonds (n is the active
    /// count +16). A d node that is not the d node of the caller, with bit 0 of +296 (`resolvable_set_bond(1)`), takes
    /// the search to its partner. A node with the flag stops the search with `true`. A member of a set (`my_set`)
    /// gives `false` at once, with no flag and no push, and a `false` from a partner stops the search of each caller.
    /// Thus the stack holds the nodes up to that point. Slot 12 of the node data (`offset_node`, 0x2813e0) gives a
    /// null value for a node of the slice. The callers (`constrained_to` and the circles) read the stack, not the
    /// result.
    pub(crate) fn resolvable_set(&self, g: Id<GNode>) -> Vec<Id<GNode>> {
        let mut set = Vec::new();
        let mut flagged = FlaggedNodes::new();
        self.resolvable_set_from(g, None, &mut flagged, &mut set);
        set
    }

    /// The recursion of `resolvable_set`, with `caller` the argument a8. The result is the result of the original:
    /// `false` stops the search.
    fn resolvable_set_from(
        &self,
        g: Id<GNode>,
        caller: Option<Id<DNode>>,
        flagged: &mut FlaggedNodes,
        set: &mut Vec<Id<GNode>>,
    ) -> bool {
        if flagged.contains(&g) {
            return true;
        }
        if self.my_set(g).is_some() {
            return false;
        }
        flagged.insert(g);
        set.push(g);
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if Some(d) != caller
                && self.d_nodes[d].flags & RESOLVABLE_SET_BOND != 0
                && !self.resolvable_set_from(self.bond_partner(h), Some(d), flagged, set)
            {
                return false;
            }
        }
        true
    }

    /// `DCM2_g_node::constrained_to(other, true)` (0x5e7860): a d node of an active bond between the resolvable sets
    /// of `a` and `b`, or `None`. O((n + b) log n) in the two sets.
    ///
    /// The search goes through the set of `a` from the top of its stack, and through the first n bonds of each node
    /// (n is the active count +16). The first bond with its partner in the set of `b` gives its d node. If no bond
    /// agrees, the search goes through the set of `b` in the same sequence, with the set of `a` as the target.
    pub(crate) fn constrained_to(&self, a: Id<GNode>, b: Id<GNode>) -> Option<Id<DNode>> {
        let set_a = self.resolvable_set(a);
        let set_b = self.resolvable_set(b);
        let in_a: FlaggedNodes = set_a.iter().copied().collect();
        let in_b: FlaggedNodes = set_b.iter().copied().collect();
        self.bond_into(&set_a, &in_b).or_else(|| self.bond_into(&set_b, &in_a))
    }

    /// The scan of `constrained_to`: the d node of the first active bond from a node of `from` (from the top) to a
    /// node of `target`. O(b log n).
    pub(crate) fn bond_into(&self, from: &[Id<GNode>], target: &FlaggedNodes) -> Option<Id<DNode>> {
        from.iter().rev().find_map(|&g| {
            self.active_bonds(g)
                .into_iter()
                .find(|&h| target.contains(&self.bond_partner(h)))
                .map(|h| self.bonds[h].d_node)
        })
    }

    /// `DCM2_g_node::rigid_support(&d, a, b)` (0x5e8040): `true` if the chain ends `a` and `b` are a rigid support,
    /// and the d node between them. O((n + b) log n) in the two resolvable sets.
    ///
    /// 1. If `a` is `b`: `true`, with no d node.
    /// 2. d = `constrained_to(a, b, true)`. With a d node: `true` if `a_variable_circle` gives `false` for `a` and for
    ///    `b`. The original has the test of `a` in the function, with the steps of `a_variable_circle`.
    /// 3. With no d node: `true` if slot 94 (`unmovable`) gives `true` for `a` and for `b`.
    fn rigid_support(&self, a: Id<GNode>, b: Id<GNode>) -> (bool, Option<Id<DNode>>) {
        if a == b {
            return (true, None);
        }
        match self.constrained_to(a, b) {
            Some(d) => (!self.a_variable_circle(a) && !self.a_variable_circle(b), Some(d)),
            None => (self.unmovable(a) && self.unmovable(b), None),
        }
    }
}

#[cfg(test)]
mod tests {
    use d3u::geom::Vec2;
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::*;
    use crate::model::transform::Transform2d;
    use crate::model::view::ApplyState;
    use crate::system::nodes::UNMOVABLE_IF_FIXED;
    use crate::system::test_app::{Shape, TestApp};

    /// Two free variables v2 and v3 and the linear equation v2 − 2·v3 = 0. The result is the system, the two
    /// variables, and the e node. The three nodes have the status 11.
    fn equation_model() -> (System<TestApp>, [Id<GNode>; 2], Id<ENode>) {
        let mut app = TestApp::default();
        app.variables.borrow_mut().extend([(2, 1.0), (3, 5.0)]);
        app.equations.insert(4, (0, 0.0));
        app.coefficients.extend([(5, 1.0), (6, -2.0)]);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let v2 = s.add_free_variable(AppPtr::from_addr(2));
        let v3 = s.add_free_variable(AppPtr::from_addr(3));
        let e = s.add_equation(AppPtr::from_addr(4)).expect("a linear equation");
        assert_eq!(s.add_term(AppPtr::from_addr(5), e, v2), 1);
        assert_eq!(s.add_term(AppPtr::from_addr(6), e, v3), 1);
        for v in [v2, v3] {
            s.g_nodes[v].s_status = [11; 3];
            s.g_nodes[v].fixed = FixedState::FREE;
        }
        s.e_nodes[e].s_status = [11; 3];
        (s, [v2, v3], e)
    }

    #[test]
    fn the_not_changed_walk_goes_through_the_e_node_to_the_other_variable() {
        let (mut s, [v2, v3], e) = equation_model();
        let mut flag = FlaggedNodes::new();
        s.not_changed(v2, false, None, false, Some(&mut flag));
        assert_eq!(s.e_nodes[e].s_status[0], NOT_CHANGED);
        assert_eq!(s.s_status(v3), NOT_CHANGED);
        assert_eq!(flag, FlaggedNodes::from([v2, v3]));
    }

    #[test]
    fn the_not_consistent_walk_stops_at_a_passive_cf_node() {
        let (mut s, [v2, v3], e) = equation_model();
        s.not_consistent_between(v2, None, 8);
        assert_eq!(s.e_nodes[e].s_status[0], 8);
        assert_eq!(s.s_status(v3), 8);
        // A passive cf node of v2 stops the walk at v2 (slot 8 of the data, 0x269c90).
        let (mut s, [v2, v3], e) = equation_model();
        for t in &mut s.e_nodes[e].terms {
            t.passive = t.variable == v2;
        }
        s.not_consistent_between(v2, None, 8);
        assert_eq!(s.s_status(v2), 8);
        assert_eq!(s.e_nodes[e].s_status[0], 11);
        assert_eq!(s.s_status(v3), 11);
    }

    /// The model of `k2_not_consistent` in the state 4: the fixed points 1 (0, 0) and 2 (3, 4), the free point 3 with a
    /// distance to each (d nodes 10 and 11), and the free point 4 with a distance to point 1 (d node 12). Each bond is
    /// active. The g statuses are 16, 16, 6, and 13, and the d statuses are 16. The result is the system, the four g
    /// nodes, and the three d nodes.
    fn model() -> (System<TestApp>, [Id<GNode>; 4], [Id<DNode>; 3]) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.globals.apply_state = ApplyState(4);
        let add = |s: &mut System<TestApp>, app: usize, p: [f64; 2]| {
            s.app.shapes.insert(app, Shape::Point(p));
            s.add_g(AppPtr::from_addr(app)).expect("add_g gives a node")
        };
        let g = [
            add(&mut s, 1, [0.0, 0.0]),
            add(&mut s, 2, [3.0, 4.0]),
            add(&mut s, 3, [1.0, 1.0]),
            add(&mut s, 4, [1.0, 0.0]),
        ];
        let mut d = Vec::new();
        for (app, a, b, value) in [(10, g[0], g[2], 2.0), (11, g[1], g[2], 2.0), (12, g[0], g[3], 1.5)] {
            s.app.dimensions.insert(app, (DType::Distance, value));
            d.push(s.add_d(AppPtr::from_addr(app), a, b).expect("add_d gives a node"));
        }
        for (&n, status) in g.iter().zip([16, 16, 6, 13]) {
            s.g_nodes[n].s_status = [status; 3];
        }
        unknown_statuses(&mut s);
        s.g_nodes[g[0]].fixed = FixedState::FIXED;
        s.g_nodes[g[1]].fixed = FixedState::FIXED;
        (s, g, [d[0], d[1], d[2]])
    }

    /// Write the status 16 (`UNKNOWN`) into each d node and each r node. `add_d` writes 1 (`UNRESOLVED`).
    fn unknown_statuses(s: &mut System<TestApp>) {
        let d: Vec<Id<DNode>> = s.d_nodes.iter().map(|(id, _)| id).collect();
        for n in d {
            s.d_nodes[n].s_status = [16; 3];
        }
        let r: Vec<Id<crate::system::nodes::RNode>> = s.r_nodes.iter().map(|(id, _)| id).collect();
        for n in r {
            s.r_nodes[n].s_status = [16; 3];
        }
    }

    /// The internal statuses of the d nodes in the state of the system.
    fn d_statuses(s: &System<TestApp>, d: &[Id<DNode>]) -> Vec<i32> {
        d.iter().map(|&n| s.d_nodes[n].s_status[0]).collect()
    }

    /// The bond of the d node `d` on the g node `g`.
    fn bond_of(s: &System<TestApp>, d: Id<DNode>, g: Id<GNode>) -> Id<Bond> {
        *s.d_nodes[d]
            .bonds
            .iter()
            .find(|&&h| s.bonds[h].g_node == g)
            .expect("the d node has a bond on the g node")
    }

    /// A transform with a translation and the identity scale.
    fn translation(x: f64, y: f64) -> Transform2d {
        let mut t = Transform2d::IDENTITY;
        t.set_translation(Vec2::new(x, y));
        t
    }

    #[test]
    fn the_model_has_the_bonds_of_the_scenario() {
        let (s, [p1, p2, p3, p4], _) = model();
        let counts: Vec<i32> = [p1, p2, p3, p4]
            .iter()
            .map(|&g| s.g_nodes[g].bond_counts.0[0])
            .collect();
        assert_eq!(counts, vec![2, 1, 2, 1]);
    }

    /// The model of [`model`] with a rigid set (app 20) whose members are the point 4 and a free point 5 (app 5) with
    /// no bond. The result is the system, the set, and the points 4 and 5.
    fn set_model() -> (System<TestApp>, Id<GNode>, [Id<GNode>; 2]) {
        let (mut s, [_, _, _, p4], _) = model();
        s.app.shapes.insert(5, Shape::Point([2.0, 2.0]));
        let p5 = s.add_g(AppPtr::from_addr(5)).expect("add_g gives a node");
        s.app.shapes.insert(20, Shape::Set(dcm_types::enums::GType::Set));
        let set = s.add_g(AppPtr::from_addr(20)).expect("add_g gives a set");
        s.add_to_set(p4, set);
        s.add_to_set(p5, set);
        for g in [set, p5] {
            s.g_nodes[g].fixed = FixedState::FREE;
            s.g_nodes[g].s_status = [13; 3];
        }
        (s, set, [p4, p5])
    }

    /// `internal_to_set` (0x404ad0) compares the graph nodes of the two bonds: a d node between two members of one set
    /// is internal to the set, and `all_con_hn` skips it for a member of a set of the type 10.
    #[test]
    fn a_d_node_between_two_members_of_a_set_is_internal_to_the_set() {
        let (mut s, set, [p4, p5]) = set_model();
        s.app.dimensions.insert(30, (DType::Distance, 1.0));
        let inner = s.add_d(AppPtr::from_addr(30), p4, p5).expect("a d node");
        assert!(s.internal_to_set(inner));
        assert_eq!(s.in_scalable_set(p4), s.geometry(set).kind.0 != 10);
        assert_eq!(s.all_con_hn_skips(p4, inner, false), !s.in_scalable_set(p4));
        assert!(
            !s.all_con_hn_skips(p4, inner, true),
            "a d node with a variable is not skipped"
        );
        let d12 = s
            .d_nodes
            .iter()
            .find(|(_, n)| n.app == AppPtr::from_addr(12))
            .map(|(id, _)| id)
            .expect("the d node 12");
        assert!(
            !s.internal_to_set(d12),
            "a d node to a node out of the set is not internal"
        );
    }

    #[test]
    fn the_not_changed_walk_goes_from_a_member_through_its_set_to_the_other_members() {
        let (mut s, set, [p4, p5]) = set_model();
        let mut flag = FlaggedNodes::new();
        s.not_changed(p4, false, None, false, Some(&mut flag));
        assert!(flag.contains(&set) && flag.contains(&p5));
        assert_eq!(s.s_status(set), NOT_CHANGED);
        assert_eq!(s.s_status(p5), NOT_CHANGED);
    }

    #[test]
    fn the_resolvable_set_of_a_member_is_empty_and_a_member_partner_stops_the_search() {
        let (mut s, _, [p4, _]) = set_model();
        assert!(s.resolvable_set(p4).is_empty());
        // The d node 12 joins the point 1 to the member p4. With bit 0 of +296, the search from the point 1 stops at
        // p4 and keeps the point 1 on its stack.
        let d12 = s
            .d_nodes
            .iter()
            .find(|(_, n)| n.app == AppPtr::from_addr(12))
            .map(|(id, _)| id)
            .expect("the d node 12");
        s.d_nodes[d12].flags |= RESOLVABLE_SET_BOND;
        let p1 = s.bonds[s.d_nodes[d12].bonds[0]].g_node;
        assert_eq!(s.resolvable_set(p1), vec![p1]);
    }

    #[test]
    fn the_not_consistent_walk_does_not_go_to_the_set_of_a_member() {
        let (mut s, set, [p4, p5]) = set_model();
        s.not_consistent_between(p4, None, 8);
        assert_eq!(s.s_status(set), 13);
        assert_eq!(s.s_status(p5), 13);
    }

    #[test]
    fn the_transform_of_a_set_moves_its_members_and_then_the_set() {
        let (mut s, set, [p4, p5]) = set_model();
        s.globals.apply_state = ApplyState(0);
        let t = translation(1.0, 2.0);
        s.transform_geometry(set, &t);
        for g in [set, p4, p5] {
            assert_eq!(s.geometry(g).slots.slots[0].translation(), Vec2::new(1.0, 2.0));
        }
        s.reset_geometry_transform(set);
        for g in [set, p4, p5] {
            assert_eq!(s.geometry(g).slots.slots[0], Transform2d::IDENTITY);
        }
    }

    #[test]
    fn the_walk_pops_the_first_next_node_first() {
        let (mut s, [p1, p2, p3, _], _) = model();
        // The list of point 3 holds the bond of d node 11 first: a new bond goes to the head.
        let first = s.bond_lists[s.g_nodes[p3].bonds].head().expect("a head");
        assert_eq!(s.bond_partner(first), p2);
        let mut flag = FlaggedNodes::new();
        let mut walk = Walk {
            hits: Hits::NotChanged {
                underdefined: false,
                all_dimensions: false,
                flag: Some(&mut flag),
            },
            marked: FlaggedNodes::new(),
            marked_e: BTreeSet::new(),
        };
        let visits = s.large_all_connected(WalkNode::G(p3), &mut walk);
        assert_eq!(visits, vec![WalkNode::G(p3), WalkNode::G(p2), WalkNode::G(p1)]);
        // A walk from a d node visits the d node, then the g nodes of its two bonds.
        let (mut s, [p1, _, p3, _], [d10, ..]) = model();
        let mut walk = Walk {
            hits: Hits::NotConsistent(6),
            marked: FlaggedNodes::from([p1, p3]),
            marked_e: BTreeSet::new(),
        };
        let visits = s.large_all_connected(WalkNode::D(d10), &mut walk);
        let [h1, h2] = s.d_nodes[d10].bonds;
        let ends = [s.bonds[h1].g_node, s.bonds[h2].g_node];
        assert_eq!(
            visits,
            vec![WalkNode::D(d10), WalkNode::G(ends[0]), WalkNode::G(ends[1])]
        );
        walk.unmark(&visits);
        assert!(walk.marked.is_empty());
    }

    #[test]
    fn not_changed_marks_the_free_group_and_stops_at_the_fixed_nodes() {
        let (mut s, [p1, p2, p3, p4], d) = model();
        s.g_nodes[p3].underdefined = 5;
        let mut flag = FlaggedNodes::new();
        s.not_changed(p3, true, None, false, Some(&mut flag));
        assert_eq!(flag, FlaggedNodes::from([p1, p2, p3]));
        // The status 10 replaces only a status that is more than 10.
        assert_eq!([p1, p2, p3, p4].map(|g| s.s_status(g)), [10, 10, 6, 13]);
        // The fixed point 1 stops the walk: d node 12 and point 4 do not change.
        assert_eq!(d_statuses(&s, &d), vec![10, 10, 16]);
        assert_eq!(s.g_nodes[p3].underdefined, 0);
        assert_eq!(s.g_nodes[p1].underdefined, -1);
        // The walk from the second start goes to point 4 and d node 12.
        let (mut s, [p1, p2, p3, p4], d) = model();
        let mut flag = FlaggedNodes::new();
        s.not_changed(p3, false, Some(p4), false, Some(&mut flag));
        assert_eq!(flag, FlaggedNodes::from([p1, p2, p3, p4]));
        assert_eq!(s.s_status(p4), 10);
        assert_eq!(d_statuses(&s, &d), vec![10, 10, 10]);
    }

    #[test]
    fn the_seek_of_the_fixed_data_counts_the_unmovable_nodes_and_keeps_its_flag() {
        let (mut s, [p1, p2, p3, p4], _) = model();
        let mut seek = SeekFixed::default();
        let visits = s.seek_fixed(p1, &mut seek);
        assert_eq!(visits.len(), 4);
        assert_eq!(seek.marked, FlaggedNodes::from([p1, p2, p3, p4]));
        // The walk goes through the fixed point 2 also. The count does not go back to 0 for a second walk.
        assert_eq!((seek.count, seek.last), (2, Some(p2)));
        // A start with the flag of the data goes into the visit list, but it gets no g_hit.
        assert_eq!(s.seek_fixed(p2, &mut seek), vec![p2]);
        assert_eq!(seek.count, 2);
        // A passive bond of the present node and bit 1 of +296 stop the walk.
        let (mut s, [p1, p2, p3, p4], [_, d11, d12]) = model();
        let h = bond_of(&s, d11, p3);
        s.passify_bond(h);
        s.d_nodes[d12].flags |= 2;
        let mut seek = SeekFixed::default();
        assert_eq!(s.seek_fixed(p1, &mut seek), vec![p1, p3]);
        assert_eq!((seek.count, seek.last), (1, Some(p1)));
        // The bond of point 2 is active, thus a walk from point 2 goes to point 3 and stops at its flag.
        assert_eq!(s.seek_fixed(p2, &mut seek), vec![p2, p3]);
        assert_eq!((seek.count, seek.last), (2, Some(p2)));
        assert!(!seek.marked.contains(&p4));
    }

    #[test]
    fn not_changed_does_not_go_through_two_passive_bonds() {
        let (mut s, [p1, p2, p3, _], [d10, d11, d12]) = model();
        for g in [p1, p3] {
            let h = bond_of(&s, d10, g);
            s.passify_bond(h);
        }
        let mut flag = FlaggedNodes::new();
        s.not_changed(p3, false, None, false, Some(&mut flag));
        assert_eq!(flag, FlaggedNodes::from([p2, p3]));
        assert_eq!(d_statuses(&s, &[d10, d11, d12]), vec![16, 10, 16]);
        // With a3, each d node of the walk gets the status 10.
        let (mut s, [p1, p2, p3, _], [d10, d11, d12]) = model();
        for g in [p1, p3] {
            let h = bond_of(&s, d10, g);
            s.passify_bond(h);
        }
        let mut flag = FlaggedNodes::new();
        s.not_changed(p3, false, None, true, Some(&mut flag));
        assert_eq!(flag, FlaggedNodes::from([p1, p2, p3]));
        assert_eq!(d_statuses(&s, &[d10, d11, d12]), vec![10, 10, 16]);
        // Bit 13 of the flag word +296 makes `always_hit` accept the d node.
        assert!(!s.always_hit(d10));
        s.d_nodes[d10].flags |= ALWAYS_HIT_FLAG;
        assert!(s.always_hit(d10));
    }

    #[test]
    fn set_not_changed_writes_the_radius_nodes_and_resets_a_movable_node() {
        let (mut s, [_, _, p3, _], _) = model();
        s.app.shapes.insert(5, Shape::Circle([5.0, 5.0], 1.0));
        let c = s.add_g(AppPtr::from_addr(5)).expect("a circle");
        s.app.dimensions.insert(20, (DType::Radius, 1.0));
        let r = s.add_r(AppPtr::from_addr(20), c).expect("a radius");
        unknown_statuses(&mut s);
        s.geometry_mut(c).slots.slots[0] = translation(1.0, 1.0);
        s.set_not_changed(c, true);
        assert_eq!((s.s_status(c), s.r_nodes[r].s_status[0]), (10, 10));
        // The state 4 with an identity slot 1: slot 0 becomes the inverse of the identity.
        assert_eq!(s.geometry(c).slots.slots[0], Transform2d::IDENTITY);
        // Without `reset`, the transform does not change.
        s.geometry_mut(p3).slots.slots[0] = translation(1.0, 1.0);
        s.set_not_changed(p3, false);
        assert_eq!(s.geometry(p3).slots.slots[0], translation(1.0, 1.0));
    }

    #[test]
    fn unmovable_reads_the_fixed_state_and_bit_3_of_the_flag_word_492() {
        let (mut s, [p1, _, p3, _], _) = model();
        assert!(s.unmovable(p1));
        assert!(!s.unmovable(p3));
        s.g_nodes[p3].fixed = FixedState::FROZEN;
        assert!(s.unmovable(p3));
        s.g_nodes[p3].flags_492 |= UNMOVABLE_IF_FIXED;
        assert!(!s.unmovable(p3));
        s.g_nodes[p1].flags_492 |= UNMOVABLE_IF_FIXED;
        assert!(s.unmovable(p1));
    }

    #[test]
    fn the_reset_of_a_transform_inverts_slot_1_or_writes_the_identity() {
        let (mut s, [_, _, p3, _], _) = model();
        let e = s.globals.resolutions.relative;
        let (a, b) = (translation(1.0, 2.0), translation(7.0, 7.0));
        for (state, slot) in [(4, 0), (5, 2), (8, 3), (13, 2)] {
            s.globals.apply_state = ApplyState(state);
            s.geometry_mut(p3).slots.slots = [b, a, b, b, b];
            s.reset_geometry_transform(p3);
            let slots = s.geometry_mut(p3).slots.slots;
            assert_eq!(slots[slot], a.inverse(e), "state {state}");
            assert_eq!(slots[slot].translation(), Vec2::new(-1.0, -2.0), "state {state}");
        }
        for (state, slot) in [(0, 0), (1, 0), (2, 2), (3, 1), (7, 3), (10, 3), (11, 4), (14, 0)] {
            s.globals.apply_state = ApplyState(state);
            s.geometry_mut(p3).slots.slots = [b, a, b, b, b];
            s.reset_geometry_transform(p3);
            assert_eq!(s.geometry(p3).slots.slots[slot], Transform2d::IDENTITY, "state {state}");
        }
        // The g2 byte +136 gives the identity also in the state 4.
        s.globals.apply_state = ApplyState(4);
        s.globals.prepare_undone = true;
        s.geometry_mut(p3).slots.slots = [b, a, b, b, b];
        s.reset_geometry_transform(p3);
        assert_eq!(s.geometry(p3).slots.slots[0], Transform2d::IDENTITY);
    }

    #[test]
    fn reset_not_changed_transforms_resets_the_flagged_movable_nodes() {
        let (mut s, [p1, p2, p3, p4], _) = model();
        s.g_nodes[p2].fixed = FixedState::FREE;
        let (a, b) = (translation(1.0, 2.0), translation(7.0, 7.0));
        for g in [p1, p2, p3, p4] {
            s.geometry_mut(g).slots.slots = [b, a, b, b, b];
        }
        s.g_nodes[p4].fixed = FixedState::FREE;
        let flag = FlaggedNodes::from([p1, p3, p4]);
        s.reset_not_changed_transforms(p3, &flag);
        let e = s.globals.resolutions.relative;
        let slot_0 = |s: &System<TestApp>, g: Id<GNode>| s.geometry(g).slots.slots[0];
        // Point 3: in the flag and movable.
        assert_eq!(slot_0(&s, p3), a.inverse(e));
        // Point 1: in the flag, but fixed. Point 2: in the walk, but not in the flag. Point 4: in the flag, but the
        // fixed point 1 stops the walk before it.
        assert_eq!([p1, p2, p4].map(|g| slot_0(&s, g)), [b, b, b]);
        // The read of the state 4 (slot 0 ∘ slot 1) of point 3 is the identity.
        let read = s
            .geometry(p3)
            .slots
            .read(ApplyState(4), s.globals.resolutions.angular, e);
        assert_eq!(read.translation(), Vec2::new(0.0, 0.0));
    }

    #[test]
    fn the_chain_end_of_a_direct_bond_is_the_partner() {
        let (s, [p1, p2, p3, _], [d10, d11, _]) = model();
        let (h10, h11) = (bond_of(&s, d10, p3), bond_of(&s, d11, p3));
        assert_eq!(s.resolved_chain_end(h10), bond_of(&s, d10, p1));
        assert_eq!(s.chain_ends(h11, h10), (p2, p1));
    }

    #[test]
    fn the_chain_end_goes_through_a_node_with_one_active_bond() {
        let (mut s, [p1, p2, p3, p4], [_, d11, d12]) = model();
        // d node 13 between point 3 and point 4. Point 4 keeps only the bond of d node 12 active, and the far bond of
        // d node 12 on point 1 is passive. Thus point 4 is a node of the chain from point 3 to point 1.
        s.app.dimensions.insert(13, (DType::Distance, 1.0));
        let d13 = s.add_d(AppPtr::from_addr(13), p3, p4).expect("a d node");
        let h = bond_of(&s, d13, p4);
        s.passify_bond(h);
        let h = bond_of(&s, d12, p1);
        s.passify_bond(h);
        let h13 = bond_of(&s, d13, p3);
        assert_eq!(s.resolved_chain_end(h13), bond_of(&s, d12, p1));
        // For no node of the chain, `constrained_to` gives a d node to point 2. Thus the ends do not change.
        let h11 = bond_of(&s, d11, p3);
        assert_eq!(s.chain_ends(h13, h11), (p1, p2));
        // d node 14 has an active bond on point 2 and a passive bond on point 4. Thus `constrained_to(point 4, point
        // 2)` gives d node 14, and point 4 becomes the first end.
        s.app.dimensions.insert(14, (DType::Distance, 1.0));
        let d14 = s.add_d(AppPtr::from_addr(14), p2, p4).expect("a d node");
        let h = bond_of(&s, d14, p4);
        s.passify_bond(h);
        assert_eq!(s.constrained_to(p4, p2), Some(d14));
        assert_eq!(s.chain_ends(h13, h11), (p4, p2));
    }

    /// Add `n` free points at (0, 0) with the application pointers from `first`.
    fn points(s: &mut System<TestApp>, first: usize, n: usize) -> Vec<Id<GNode>> {
        (first..first + n)
            .map(|app| {
                s.app.shapes.insert(app, Shape::Point([0.0, 0.0]));
                s.add_g(AppPtr::from_addr(app)).expect("a node")
            })
            .collect()
    }

    /// Add a distance between `from` and `to` with the application pointer `app`, and make its bond on `to`
    /// passive. The result is the d node.
    fn passive_at(s: &mut System<TestApp>, app: usize, from: Id<GNode>, to: Id<GNode>) -> Id<DNode> {
        s.app.dimensions.insert(app, (DType::Distance, 1.0));
        let d = s.add_d(AppPtr::from_addr(app), from, to).expect("a d node");
        let h = bond_of(s, d, to);
        s.passify_bond(h);
        d
    }

    #[test]
    fn the_chain_search_stops_at_a_bond_that_it_found_before() {
        // A ring of four free points a, b, c, and e. Each has one active bond, to the next point. The steps go a, b,
        // c, e, a. The point x has a bond to a and a bond to c, and their bonds on a and c are passive.
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        let g = points(&mut s, 1, 5);
        let ring = [g[0], g[1], g[2], g[3]];
        for (i, app) in (10..14).enumerate() {
            passive_at(&mut s, app, ring[i], ring[(i + 1) % 4]);
        }
        let da = passive_at(&mut s, 20, g[4], g[0]);
        let dc = passive_at(&mut s, 21, g[4], g[2]);
        assert_eq!(ring.map(|n| s.chain_next(n)), [g[1], g[2], g[3], g[0]]);
        // From a, the search goes around the ring, and stops when it finds the bond on b again.
        let (ha, hc) = (bond_of(&s, da, g[4]), bond_of(&s, dc, g[4]));
        let end_a = s.bonds[s.resolved_chain_end(ha)].g_node;
        let end_c = s.bonds[s.resolved_chain_end(hc)].g_node;
        assert_eq!((end_a, end_c), (g[1], g[3]));
        // e1 = e and e2 = b. From p1 = c, the first node that `constrained_to` gives a d node to b for is c (the d
        // node from b to c).
        assert_eq!(s.chain_ends(hc, ha), (g[2], g[1]));
        // The closed case, directly. p1 = c and p2 = c: the second cursor is at the first cursor immediately.
        assert_eq!(s.closed_chain_ends(g[0], g[2], g[2]), (g[2], g[2]));
        // p1 = b and p2 = c: the second cursor moves to c, e, and a = e. Then the first cursor moves to c, and the
        // second cursor is at c immediately.
        assert_eq!(s.closed_chain_ends(g[0], g[1], g[2]), (g[2], g[2]));
        // p2 = e: the first cursor moves until it is at e.
        assert_eq!(s.closed_chain_ends(g[0], g[1], g[0]), (g[0], g[0]));
    }

    #[test]
    fn two_chains_to_one_end_give_that_end() {
        // The fixed point e, the free points a and c with one active bond each to e, and the point x with a bond to a
        // and a bond to c. Each bond on e, a, and c that is not the active one is passive.
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        let [e, a, c, x] = <[Id<GNode>; 4]>::try_from(points(&mut s, 1, 4)).expect("four points");
        s.g_nodes[e].fixed = FixedState::FIXED;
        passive_at(&mut s, 10, a, e);
        passive_at(&mut s, 11, c, e);
        let da = passive_at(&mut s, 12, x, a);
        let dc = passive_at(&mut s, 13, x, c);
        let (ha, hc) = (bond_of(&s, da, x), bond_of(&s, dc, x));
        assert_eq!(s.bonds[s.resolved_chain_end(ha)].g_node, e);
        // e1 = e2 = e, p1 = a, and p2 = c. The second cursor moves from c to e. Then the first cursor moves from a to
        // e.
        assert_eq!(s.chain_ends(ha, hc), (e, e));
        // Two bonds to a: the two cursors start at a.
        assert_eq!(s.closed_chain_ends(e, a, a), (a, a));
    }

    #[test]
    fn the_resolvable_set_follows_the_bonds_with_bit_0() {
        let (mut s, [p1, p2, p3, p4], [d10, d11, d12]) = model();
        assert_eq!(s.resolvable_set(p1), vec![p1]);
        s.d_nodes[d12].flags |= RESOLVABLE_SET_BOND;
        assert_eq!(s.resolvable_set(p1), vec![p1, p4]);
        assert_eq!(s.resolvable_set(p4), vec![p4, p1]);
        assert_eq!(s.constrained_to(p2, p4), None);
        // A bond with bit 0 from point 1 to point 3 puts point 3 into the set of point 4. Thus `constrained_to` gives
        // d node 11 for point 2 and point 4.
        s.d_nodes[d10].flags |= RESOLVABLE_SET_BOND;
        assert_eq!(s.resolvable_set(p4), vec![p4, p1, p3]);
        assert_eq!(s.constrained_to(p2, p4), Some(d11));
    }

    #[test]
    fn the_rigid_support_of_two_nodes() {
        let (mut s, [p1, p2, p3, _], _) = model();
        assert_eq!(s.rigid_support(p3, p3), (true, None));
        // Two fixed nodes with no d node between them.
        assert_eq!(s.constrained_to(p1, p2), None);
        assert_eq!(s.rigid_support(p1, p2), (true, None));
        assert_eq!(s.rigid_support(p1, p3), (true, s.constrained_to(p1, p3)));
        s.g_nodes[p2].fixed = FixedState::FREE;
        assert_eq!(s.rigid_support(p1, p2), (false, None));
        // A d node between a fixed node and a variable circle.
        s.app.shapes.insert(5, Shape::Circle([5.0, 5.0], 1.0));
        let c = s.add_g(AppPtr::from_addr(5)).expect("a circle");
        s.app.dimensions.insert(20, (DType::Distance, 1.0));
        let d = s.add_d(AppPtr::from_addr(20), p1, c).expect("a d node");
        assert!(s.a_variable_circle(c));
        assert_eq!(s.rigid_support(p1, c), (false, Some(d)));
        assert_eq!(s.rigid_support(c, p1), (false, Some(d)));
    }

    #[test]
    fn not_consistent_stops_at_the_ends_of_the_rigid_support() {
        let (mut s, [p1, p2, p3, p4], d) = model();
        s.not_consistent(p3, 6);
        // The statuses of the scenario: d nodes 10 and 11 get 6, and d node 12 keeps its status.
        assert_eq!(d_statuses(&s, &d), vec![6, 6, 16]);
        // The walk writes no status into a g node.
        assert_eq!([p1, p2, p3, p4].map(|g| s.s_status(g)), [16, 16, 6, 13]);
        // With a free point 2, the support is not rigid: the walk goes through point 1 to d node 12.
        let (mut s, [_, p2, p3, _], d) = model();
        s.g_nodes[p2].fixed = FixedState::FREE;
        s.not_consistent(p3, 7);
        assert_eq!(d_statuses(&s, &d), vec![7, 7, 7]);
    }

    #[test]
    fn not_consistent_with_one_active_bond_writes_the_partner() {
        let (mut s, [p1, p2, p3, _], [d10, d11, d12]) = model();
        let h = bond_of(&s, d11, p3);
        s.passify_bond(h);
        s.not_consistent(p3, 7);
        // `set_not_consistent(7)` on point 1, the partner of the active bond.
        assert_eq!((s.s_status(p1), s.s_status(p2)), (7, 16));
        // No block: the walk goes through point 1 to d node 12. The passive bond of d node 11 stops the walk.
        assert_eq!(d_statuses(&s, &[d10, d11, d12]), vec![7, 16, 7]);
        // With no active bond, the function writes no status.
        let (mut s, [_, _, p3, _], d) = model();
        s.g_nodes[p3].bond_counts.0[0] = 0;
        s.not_consistent(p3, 7);
        assert_eq!(d_statuses(&s, &d), vec![16, 16, 16]);
    }

    #[test]
    fn not_consistent_with_three_rigid_ends_writes_only_their_d_nodes() {
        let (mut s, [_, _, p3, p4], [d10, d11, d12]) = model();
        // The fixed point 5 with a distance to point 3 (d node 13) and to point 4 (d node 14).
        s.app.shapes.insert(5, Shape::Point([0.0, 4.0]));
        let p5 = s.add_g(AppPtr::from_addr(5)).expect("a node");
        s.g_nodes[p5].fixed = FixedState::FIXED;
        s.g_nodes[p5].s_status = [16; 3];
        let mut d = vec![d10, d11, d12];
        for (app, other) in [(13, p3), (14, p4)] {
            s.app.dimensions.insert(app, (DType::Distance, 2.0));
            d.push(s.add_d(AppPtr::from_addr(app), p5, other).expect("a d node"));
        }
        assert_eq!(s.g_nodes[p3].bond_counts.0[0], 3);
        unknown_statuses(&mut s);
        s.not_consistent(p3, 6);
        assert_eq!(d_statuses(&s, &d), vec![6, 6, 16, 6, 16]);
        // An r node on a circle of the walk gets the status through its active radius bond.
        let (mut s, [p1, ..], _) = model();
        s.app.shapes.insert(5, Shape::Circle([5.0, 5.0], 1.0));
        let c = s.add_g(AppPtr::from_addr(5)).expect("a circle");
        s.app.dimensions.insert(20, (DType::Radius, 1.0));
        let r = s.add_r(AppPtr::from_addr(20), c).expect("a radius");
        s.app.dimensions.insert(21, (DType::Distance, 1.0));
        let dc = s.add_d(AppPtr::from_addr(21), p1, c).expect("a d node");
        unknown_statuses(&mut s);
        s.not_consistent(c, 8);
        assert_eq!((s.d_nodes[dc].s_status[0], s.r_nodes[r].s_status[0]), (8, 8));
    }
}
