//! The set path of the node resolve (task B.5): the set bond tests, `resolvable_as_set_member` (0x8fefd0),
//! `get_possibly_resolvable_set` (0x8ff560), `check_set_resolvable` (0x900300), and `resolvable_within_set`
//! (0x9014c0).
//!
//! # The set search
//!
//! A set bond of the kind k (`DCM2_resolvable_set_bond_type`) connects two geometries that the resolve can treat as
//! one rigid body: for the kind 0, a CONCENTRIC or a bond with the bit 0 of d +296. The search starts at a node and
//! follows the set bonds (`get_possibly_resolvable_set`). The members go on a g node stack in the order of the walk.
//! The search fails if a member has more constraint rows to the outside than its freedoms.
//!
//! `check_set_resolvable` then examines each member in the order of the walk. Each bond of a member to a node that is
//! not a member is a support of the set: it goes on a bond stack, and its rows count. A fixed or frozen member stops
//! the test with no set. The result is the first member with a support (the head of the set), or no node.
//!
//! The kinds: 0 concentric geometries, 1 identical geometries (bit 0 of d +296), 2 the kind 0 and the type 43, 3
//! parallel lines at a distance, 4 the offsets (bit 2 of d +296), and 5 none.

mod external_bonds;
pub mod ladder;
pub mod ladder_level;
pub mod ladder_set;
pub mod resolved;
mod variable_radius;

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::System;
use super::nodes::{Bond, DNode, GNode};
use super::resolve::ResolvingUtil;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};

/// The type bits of a geometry that `applies_to_resolvable_set` (0x407040) and `internal_to_resolvable_set`
/// (0x406e50) reject at an end of a bond.
const NOT_SET_GEOMETRY: u32 = 0x0400_0380;
/// The type bits of a geometry that is not a geometry (`DCM2_geometry` +28).
const NOT_GEOMETRY: u32 = 0x0A70_3800;
/// The bit of d +296 for the set kind 1 (an identity bond).
const D_IDENTITY: u32 = 1;
/// The bit of d +296 for the set kind 4 (an offset bond).
const D_OFFSET: u32 = 4;
/// The constraint types that make `get_possibly_resolvable_set` fail: the bits of 0x30001008000 (15, 24, 40, and 41).
const NOT_SET_TYPES: u64 = 0x0300_0100_8000;

/// Panic for a path of the original that the slice does not reach.
fn not_in_slice(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) comes with task {task}")
}

/// Return `true` for a circle: the types 2 and 12.
const fn is_circle(kind: GeometryKind) -> bool {
    kind.0 == 2 || kind.0 == 12
}

/// The set search of `check_set_resolvable`: the members in the order of the walk, and the flag of the walk.
#[derive(Default, Debug)]
struct SetWalk {
    /// The g node stack of the members: the bottom is the item 0 (the first member)
    members: Vec<Id<GNode>>,
    /// The members with the flag of the walk (`DCM2_flag` on +32)
    flagged: HashSet<Id<GNode>>,
    /// `true` if the walk found a set bond that `required_resolvable_set_bond` accepts
    required: bool,
}

impl<F: Application> System<F> {
    /// The g nodes of the two ends of a d node: `graph_node(d +120)` and `graph_node(+120 +64)`.
    fn set_bond_ends(&self, d: Id<DNode>) -> (Id<GNode>, Id<GNode>) {
        let [a, b] = self.d_nodes[d].bonds;
        (self.bonds[a].g_node, self.bonds[b].g_node)
    }

    /// `true` if an end of the d node has a type bit of [`NOT_SET_GEOMETRY`].
    fn d_rejects_set(&self, d: Id<DNode>) -> bool {
        let (a, b) = self.set_bond_ends(d);
        (self.geometry(a).type_bit | self.geometry(b).type_bit) & NOT_SET_GEOMETRY != 0
    }

    /// `DCM2_g_node::equivalent_by_bond_type(a, b, kind)` (0x48ce60): the kinds 0 and 2 compare the concentric class
    /// (+152), the kind 1 the identity class (+144), and the kind 3 the distance class (+160). A class of 0 (or less
    /// for +144) gives `false`. The kind 4 gives `true` for the same identity class (more than 0), or for two nodes of
    /// one offset tree ([`Self::shares_offset_tree`]). O(k) in the depth of the offset trees.
    #[must_use]
    pub fn equivalent_by_bond_type(&self, a: Id<GNode>, b: Id<GNode>, kind: i32) -> bool {
        let (x, y) = (&self.g_nodes[a], &self.g_nodes[b]);
        match kind {
            0 | 2 => x.classes[1] != 0 && y.classes[1] == x.classes[1],
            1 => x.identity_class > 0 && y.identity_class == x.identity_class,
            3 => x.classes[3] != 0 && y.classes[3] == x.classes[3],
            4 => (x.identity_class > 0 && y.identity_class == x.identity_class) || self.shares_offset_tree(a, b),
            _ => false,
        }
    }
    /// `DCM2_g_node::a_centre_defined_ellipse(one)` (0x8ff510): `true` if each of the first (active count) bonds of
    /// the bond list (+168), from the head, has a CONCENTRIC d node (+236 = 2). With `one`, a node with exactly one
    /// active bond gives `true` at once. A node with no active bond gives `true`. O(n) in the active bonds.
    #[must_use]
    pub fn a_centre_defined_ellipse(&self, g: Id<GNode>, one: bool) -> bool {
        if one && self.g_nodes[g].bond_counts.0[0] == 1 {
            return true;
        }
        self.active_bonds(g)
            .iter()
            .all(|&h| self.d_nodes[self.bonds[h].d_node].kind.0 == 2)
    }

    /// `DCM2_d_node::resolvable_set_bond(kind, any)` (0x406ac0): `true` if the d node is a set bond of the kind.
    ///
    /// - 0: a CONCENTRIC, or a bond with the bit 0 of +296 and no ellipse at an end. A CONCENTRIC needs
    ///   [`Self::a_centre_defined_ellipse`] with `one` for each end that is an ellipse, the first end first.
    /// - 1: the bit 0 of +296.
    /// - 2: a CONCENTRIC, the type 43, or the bit 0 of +296, and no ellipse at an end.
    /// - 3: the effective type 0 (DISTANCE) between two lines, and `any` or no variable (d +128).
    /// - 4: the bit 2 of +296, and `any` or no variable.
    ///
    /// The variable at d +128 is a public variable or the variable g node of a chain ([`Self::v_variable_g`]).
    #[must_use]
    pub fn resolvable_set_bond(&self, d: Id<DNode>, kind: i32, any: bool) -> bool {
        let node = &self.d_nodes[d];
        let (a, b) = self.set_bond_ends(d);
        let (ta, tb) = (self.geometry(a).kind.0, self.geometry(b).kind.0);
        // `any`, or no variable at d +128.
        let no_variable = any || self.v_variable_g(super::nodes::VNode::D(d)).is_none();
        match kind {
            0 if node.kind.0 == 2 => {
                (ta != 3 || self.a_centre_defined_ellipse(a, true))
                    && (tb != 3 || self.a_centre_defined_ellipse(b, true))
            }
            0 => node.flags & D_IDENTITY != 0 && ta != 3 && tb != 3,
            1 => node.flags & D_IDENTITY != 0,
            2 => (matches!(node.kind.0, 2 | 43) || node.flags & D_IDENTITY != 0) && ta != 3 && tb != 3,
            3 => self.d_effective_type(d) == ConstraintKind::DISTANCE && ta == 1 && tb == 1 && no_variable,
            4 => node.flags & D_OFFSET != 0 && no_variable,
            _ => false,
        }
    }

    /// `DCM2_d_node::required_resolvable_set_bond(kind)` (0x406d50): a set bond that makes a set possible.
    ///
    /// - 0: a CONCENTRIC, or the bit 0 of +296 with a point at the first end.
    /// - 1: the bit 0 of +296.
    /// - 2: the type 43.
    /// - 3: the effective type 0 between two lines.
    /// - 4: the bit 2 of +296.
    #[must_use]
    pub fn required_resolvable_set_bond(&self, d: Id<DNode>, kind: i32) -> bool {
        let node = &self.d_nodes[d];
        let (a, b) = self.set_bond_ends(d);
        match kind {
            0 => node.kind.0 == 2 || (node.flags & D_IDENTITY != 0 && self.geometry(a).kind == GeometryKind::POINT),
            1 => node.flags & D_IDENTITY != 0,
            2 => node.kind.0 == 43,
            3 => {
                self.d_effective_type(d) == ConstraintKind::DISTANCE
                    && self.geometry(a).kind == GeometryKind::LINE
                    && self.geometry(b).kind == GeometryKind::LINE
            }
            4 => node.flags & D_OFFSET != 0,
            _ => false,
        }
    }

    /// `DCM2_d_node::applies_to_resolvable_set(kind)` (0x407040): `false` if an end has a type bit of
    /// 0x4000380. Else the kinds 0 and 2 reject the type 12 (`EQUAL_RADIUS`), and the kind 5 rejects all.
    #[must_use]
    pub fn applies_to_resolvable_set(&self, d: Id<DNode>, kind: i32) -> bool {
        if self.d_rejects_set(d) {
            return false;
        }
        match kind {
            0 | 2 => self.d_nodes[d].kind.0 != 12,
            5 => false,
            _ => true,
        }
    }

    /// `DCM2_d_node::internal_to_resolvable_set(kind)` (0x406e50): 1 if the bond is inside a set of the kind, else 0.
    /// The kind 2 gives 2 for two ends that are not concentric.
    ///
    /// - 0: the two ends are concentric (`DCM2_g_node::concentric`, 0x48d0f0: the same concentric class +152, not 0),
    ///   and each end that is an ellipse is [`Self::a_centre_defined_ellipse`] without `one`, the first end first.
    /// - 1: the two ends have the same identity class (+144), which is more than 0.
    /// - 2: the two ends are concentric and no end is an ellipse (1), or they are not concentric (2).
    /// - 3: `DCM2_g_node::distanced` (0x48d2f0): the same distance class (+160), not 0.
    /// - 4: the bit 2 of +296.
    #[must_use]
    pub fn internal_to_resolvable_set(&self, d: Id<DNode>, kind: i32) -> i32 {
        if self.d_rejects_set(d) {
            return 0;
        }
        let (a, b) = self.set_bond_ends(d);
        let (ta, tb) = (self.geometry(a).kind.0, self.geometry(b).kind.0);
        match kind {
            0 => {
                if !self.concentric(a, b) {
                    return 0;
                }
                let defined = (ta != 3 || self.a_centre_defined_ellipse(a, false))
                    && (tb != 3 || self.a_centre_defined_ellipse(b, false));
                i32::from(defined)
            }
            1 => {
                let class = self.g_nodes[a].identity_class;
                i32::from(class > 0 && self.g_nodes[b].identity_class == class)
            }
            2 if self.concentric(a, b) => i32::from(ta != 3 && tb != 3),
            2 => 2,
            // `DCM2_g_node::distanced(a, b)` (0x48d2f0): the distance class (+160) of `a` is not 0, and `b` has it.
            3 => i32::from(self.equivalent_by_bond_type(a, b, 3)),
            4 => i32::from(self.d_nodes[d].flags & D_OFFSET != 0),
            _ => 0,
        }
    }

    /// `DCM2_g_node::my_set(false)` (0x5f3c90): the set of the list of the node (slots 10 and 7 of the list). Only the
    /// member list of a `DCM2_set_g_node` has a set ([`System::set_lists`]). O(1).
    #[must_use]
    pub fn my_set(&self, g: Id<GNode>) -> Option<Id<GNode>> {
        let list = self.g_nodes[g].links.list_field()?;
        self.set_lists.get(&list).copied()
    }

    /// `DCM2_g_node::my_set(true)` (0x5f3c90): the set of [`Self::my_set`] if its geometry type (+208 → +24) is 10 (a
    /// rigid set), else `None`. A member of a scalable set has no set for this call. O(1).
    #[must_use]
    pub fn my_rigid_set(&self, g: Id<GNode>) -> Option<Id<GNode>> {
        self.my_set(g).filter(|&s| self.geometry(s).kind.0 == 10)
    }

    /// `DCM2_g_node::graph_node()` (0x5e52e0): the owner of the list of the node (the slots 10 and 7 of the list), else
    /// the node. The owner is the set of a member ([`Self::my_set`]). O(1).
    #[must_use]
    pub fn graph_node(&self, g: Id<GNode>) -> Id<GNode> {
        self.my_set(g).unwrap_or(g)
    }

    /// `DCM2_g_node::resolvable_as_set_member(kind, null)` (0x901050 and its part 0x8fefd0): `true` if the node can be
    /// a member of a set of the kind. O(n) in the active bonds.
    ///
    /// Let L be the freedoms (+136) minus `n_internal_constraints`. Each active bond, from the head, is a set bond of
    /// the kind (`resolvable_set_bond(kind, false)`), or a bond to a partner that is not equivalent by the kind. The
    /// result is `false` if a partner is on a spoke of a hub that is not resolved (`actively_constrained_by_hub_node`,
    /// 0x60adb0), if the second set bond comes to a node that is not a circle or an alias parametric (not in a
    /// localised mode), or if the count of the other bonds becomes more than L. A circle also needs one other bond or
    /// more. A node with no active bond gives `true`, except a circle.
    ///
    /// In the localised modes 4 and 5, the result at the end is `true` only with a set bond.
    #[must_use]
    pub fn resolvable_as_set_member(&self, g: Id<GNode>, kind: i32) -> bool {
        let node = &self.g_nodes[g];
        let freedoms = i32::try_from(node.freedoms).unwrap_or(-1);
        let limit = freedoms - self.n_internal_constraints(g);
        let circle = is_circle(self.geometry(g).kind);
        let localised = matches!(self.partitions[self.partition_of(g)].mode, 4 | 5);
        let bonds = self.active_bonds(g);
        let mut set_bonds = 0;
        if bonds.is_empty() && circle {
            return false;
        }
        let mut others = 0;
        for &h in &bonds {
            let partner = self.other_node(h);
            if self.actively_constrained_by_hub_node(partner) {
                return false;
            }
            let d = self.bonds[h].d_node;
            if self.resolvable_set_bond(d, kind, false) {
                set_bonds += 1;
                if !localised && set_bonds != 1 && !circle && !self.an_alias_parametric(g) {
                    return false;
                }
            } else if !self.equivalent_by_bond_type(g, partner, kind) {
                others += 1;
                if limit < others {
                    return false;
                }
            }
        }
        if !bonds.is_empty() && circle && others == 0 {
            return false;
        }
        if localised { set_bonds > 0 } else { true }
    }

    /// `DCM2_g_node::get_possibly_resolvable_set(stack, flag, kind, count, &required, rows, null, from)` (0x8ff560)
    /// with the arguments of `check_set_resolvable`: a walk along the set bonds of the kind from `g`. The result is
    /// `false` if the walk finds an obstacle. O(n·b) in the members and their bonds.
    ///
    /// A node that has the flag gives `true` at once. With `count`, the rows of each active bond that is not inside
    /// the set (`internal_to_resolvable_set` gives 0) add to `rows`. The walk fails if the sum becomes more than the
    /// freedoms of the node (3 for a point, else +136), if a d node has the status 2, or if a d node has a type of
    /// [`NOT_SET_TYPES`]. Then the node gets the flag and goes on the stack. Each active set bond that is not the bond
    /// `from` continues the walk with the sum of this node.
    ///
    /// The kind 4 (the offset trees) adds three steps:
    ///
    /// 1. Before the test of a node, the walk goes to each offset of the node (the list +192 from its head, thus in the
    ///    reverse sequence of the adds), with the sum at the entry and no `from`. A failure gives `false`.
    /// 2. An offset node (slot 12 of the node data) with the internal status 11 gives `true`, as a node with the flag.
    ///    The freedoms of an offset node are the freedoms of the root of its tree (slot 13, `offset_base`).
    /// 3. After the set bonds of an offset node, the walk sets the required flag and goes on at the root of its tree,
    ///    with the sum of this node and no `from` (a loop in the original).
    ///
    /// # Panics
    ///
    /// For the type 66 (`DCM2_d_node::dependent`, task K.5), and for a d node of the type 25 in the kind 4 with t nodes
    /// (`DCM2_idimension_system::use_t_nodes` and `currently_regenerating` of the root, task C.1fb).
    fn get_possibly_resolvable_set(
        &self,
        g: Id<GNode>,
        walk: &mut SetWalk,
        kind: i32,
        count: bool,
        rows: i32,
        from: Option<Id<DNode>>,
    ) -> bool {
        let (mut g, mut rows, mut from) = (g, rows, from);
        loop {
            if walk.flagged.contains(&g) {
                return true;
            }
            if self.my_set(g).is_some() {
                return false;
            }
            if kind == 4 {
                for &o in self.g_nodes[g].offsets.iter().rev() {
                    if !self.get_possibly_resolvable_set(o, walk, 4, count, rows, None) {
                        return false;
                    }
                }
            }
            let offset_node = self.g_nodes[g].offset_parent.is_some();
            if walk.flagged.contains(&g) || (offset_node && self.s_status(g) == 11) {
                return true;
            }
            let Some(sum) = self.possibly_resolvable_member(g, walk, kind, count, rows, from) else {
                return false;
            };
            if kind != 4 || !offset_node {
                return true;
            }
            walk.required = true;
            (g, rows, from) = (self.offset_root(g), sum, None);
        }
    }

    /// The body of [`Self::get_possibly_resolvable_set`] for one node `g` that is not in the walk: the count of the
    /// rows, the flag and the push of the node, and the walk along its set bonds. The result is the sum of the rows of
    /// this node, or `None` for a failure. O(n·b) in the members and their bonds.
    fn possibly_resolvable_member(
        &self,
        g: Id<GNode>,
        walk: &mut SetWalk,
        kind: i32,
        count: bool,
        rows: i32,
        from: Option<Id<DNode>>,
    ) -> Option<i32> {
        let mut rows = rows;
        if count {
            let freedoms = if self.geometry(g).kind == GeometryKind::POINT {
                3
            } else if self.g_nodes[g].offset_parent.is_some() {
                i32::try_from(self.g_nodes[self.offset_root(g)].freedoms).unwrap_or(-1)
            } else {
                i32::try_from(self.g_nodes[g].freedoms).unwrap_or(-1)
            };
            for h in self.active_bonds(g) {
                let d = self.bonds[h].d_node;
                if self.d_status(d) == 2 {
                    return None;
                }
                let t = self.d_nodes[d].kind.0;
                if t == 66 {
                    not_in_slice(
                        "DCM2_d_node::dependent of get_possibly_resolvable_set",
                        0x8f_f560,
                        "K.5",
                    );
                }
                if u32::try_from(t).is_ok_and(|t| t <= 41 && NOT_SET_TYPES >> t & 1 != 0) {
                    return None;
                }
                if !self.applies_to_resolvable_set(d, kind) {
                    continue;
                }
                if kind == 4 && t == 25 && self.use_t_nodes(self.partition_of(g)) {
                    not_in_slice(
                        "currently_regenerating of the root in get_possibly_resolvable_set of the kind 4",
                        0x8f_f560,
                        "C.1fb",
                    );
                }
                // A d node with a variable (d +128) or an internal equal dimension (d +288, the port has it only for a
                // DISTANCE) adds no rows (0x8ff560, the decompiled lines 131 and 132).
                if self.v_variable_g(super::nodes::VNode::D(d)).is_none()
                    && !self.an_internal_equal_distance(d)
                    && self.internal_to_resolvable_set(d, kind) == 0
                {
                    rows += self.d_rows(d);
                    if freedoms < rows {
                        return None;
                    }
                }
            }
        }
        walk.flagged.insert(g);
        walk.members.push(g);
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if Some(d) == from || !self.resolvable_set_bond(d, kind, false) {
                continue;
            }
            if !walk.required {
                walk.required = self.required_resolvable_set_bond(d, kind);
            }
            if !self.get_possibly_resolvable_set(self.other_node(h), walk, kind, count, rows, Some(d)) {
                return None;
            }
        }
        Some(rows)
    }

    /// The members of the walk of `get_possibly_resolvable_set(stack, flag, kind, false, &required, 0, null, null)`
    /// (0x8ff560) from `g`, in the push order: the call of the code 6 in `get_what_will_be_resolved` and in
    /// `stack_resolving_components`. The result of the walk has no effect. O(n·b) in the members and their bonds.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::get_possibly_resolvable_set`].
    pub(crate) fn possibly_resolvable_set_members(&self, g: Id<GNode>, kind: i32) -> Vec<Id<GNode>> {
        let mut walk = SetWalk::default();
        let _ = self.get_possibly_resolvable_set(g, &mut walk, kind, false, 0, None);
        walk.members
    }

    /// `DCM2_g_node::get_what_will_be_resolved(stack)` (slot 172, 0x8ffe10): the nodes that the resolve of `g` resolves,
    /// in the push order. The result depends on the resolvable code (+288). O(n·b) in the members of a set and their
    /// bonds, else O(b) in the bonds of `g`.
    ///
    /// - The code 0 gives no node.
    /// - The code 6 gives the members of the walk of `get_possibly_resolvable_set(stack, flag, +292, false, ...)`
    ///   ([`Self::get_possibly_resolvable_set`] with no row count). The result of the walk has no effect.
    /// - The code 8 gives `g`, then the star partner (`DCM2_h_node::star_partner`, 0x61dd70) of the first bond of the
    ///   bond list (+168, from the head) whose d node has the type 40.
    /// - The other codes give `g`.
    ///
    /// A chain g node (slot 172 is `DCM2_chain_g_node::get_what_will_be_resolved`, 0x2d70c0) gives `g` for the code 4,
    /// else no node. `worst_depth` (0x62d7d0) reads the depths of these nodes. `gdb` measured the code 6 in the
    /// `DCM_move_and_evaluate` of the CAD seed 16991: the circle 33 with its concentric centre point 32 at the depth 33
    /// gives the worst depth 33.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::get_possibly_resolvable_set`] (the kind 4 and the type 66), and for a star bond of
    /// the code 8 with no symmetry star.
    pub(crate) fn get_what_will_be_resolved(&self, g: Id<GNode>) -> Vec<Id<GNode>> {
        let node = &self.g_nodes[g];
        let code = node.resolvable_type;
        if node.chain.is_some() {
            return if code == 4 { vec![g] } else { Vec::new() };
        }
        match code {
            0 => Vec::new(),
            6 => self.possibly_resolvable_set_members(g, node.set_bond_type),
            8 => {
                let star_bond = crate::model::list::nodes_of(&self.bonds, &self.bond_lists, node.bonds)
                    .into_iter()
                    .find(|&h| self.d_nodes[self.bonds[h].d_node].kind.0 == 40);
                std::iter::once(g)
                    .chain(star_bond.map(|h| self.star_partner(h)))
                    .collect()
            }
            _ => vec![g],
        }
    }

    /// `DCM2_g_node::check_set_resolvable(kind, u, write_v)` (0x900300): the head of a set of the kind that contains
    /// `g`, or `None`. O(n·b) in the members and their bonds.
    ///
    /// If the walk (`get_possibly_resolvable_set`, 0x8ff560) succeeds with a required set bond, the util loses its
    /// bonds and gets the supports of the set (`load_bonds`), also when the member test fails. With `write_v`, V of the
    /// util gets v61 (decompiled line 496): the sum, for each member up to the end of the loop, of its active bonds with
    /// a variable (`DCM2_v_node::variable_g`) or an internal equal dimension. A fixed member ends the loop before its
    /// bonds count. In `x2_comsol_measure` the original gives each free point the code 23 of
    /// `locally_numerical_resolvable` (0x909090, measured with `gdb`), and V = 1 from the DISTANCE with a variable gives
    /// the same code in the port. The value of V in the original is from reading only.
    ///
    /// Each member, in the order of the walk: a fixed or frozen member stops the test with no set. Each active bond to
    /// a node that is not a member is a support: its rows count, and it goes on the bond stack. A type 12 bond, and
    /// a type 75 bond of a circle, are not supports: they only clear the variable circle state. The head is the first
    /// member with a support. A member with more than two support rows in sum, or with more than one angle support,
    /// needs a variable radius member ([`Self::variable_radius_set`]). The first such member is v75. A second one
    /// with no identity class, or with a class different from v75, sets v84.
    ///
    /// # Panics
    ///
    /// For the panics of `get_possibly_resolvable_set` (the type 66), for a split marker partner (slot 112, `a_midstar_node`), for the panics of `two_equal_d_plus_one_set_resolvable` (two supports with an
    /// internal equal distance and three support rows in a set of the kind 0), and for the panics of
    /// [`Self::variable_radius_set`].
    pub fn check_set_resolvable(
        &self,
        g: Id<GNode>,
        kind: i32,
        u: &mut ResolvingUtil,
        write_v: bool,
    ) -> Option<Id<GNode>> {
        let mut walk = SetWalk::default();
        if !self.get_possibly_resolvable_set(g, &mut walk, kind, true, 0, None) || !walk.required {
            return None;
        }
        let t = self.geometry(g).kind;
        // v57: the freedoms of g, 3 for a point.
        let limit = if t == GeometryKind::POINT {
            3
        } else {
            i32::try_from(self.g_nodes[g].freedoms).unwrap_or(-1)
        };
        // v82, v84, and v55 of the original.
        let (offset_kind, mut variable_ok, equal_distances) = match kind {
            0 => (false, false, true),
            1 => (false, !is_circle(t), false),
            2 | 3 => (false, true, false),
            4 => (true, true, false),
            5 => return None,
            _ => (false, false, false),
        };
        u.bonds.clear();
        let mut supports: Vec<Id<Bond>> = Vec::new();
        let mut head: Option<Id<GNode>> = None;
        let mut variable: Option<Id<GNode>> = None;
        // The sums of the original: the support rows v78, the angle supports v65, the internal bonds that are not set
        // bonds v58, the concentric COINCIDENT bonds v59, the support rows of a variable circle that do not go to its
        // centre v67, the bonds of the types 46 and 71 v63, the supports with an internal equal distance v60, the
        // partners that are not geometries v64, and the internal bonds with a star partner v66.
        let (mut rows, mut angles, mut internal, mut coincident) = (0, 0, 0, 0);
        let (mut radial_rows, mut parametric, mut equal_supports) = (0, 0, 0);
        let (mut not_geometry, mut star_partners) = (0, 0);
        // v61: the sum of v89 of each member, the active bonds with a variable or an internal equal dimension.
        let mut variable_bonds = 0;
        for &m in &walk.members {
            // A fixed or frozen member, a member with an active cf node (`n_active_cf`, 0x60e660: a g node term of an
            // equation), and for the kind 0 a member with an unresolved offset (`unresolved_offsets`, 0x76a510), end the
            // test with no set (`LABEL_86`). Measured with `gdb` in the API seed 2454 (the drag of
            // `DCM_old_transform_and_evaluate_mode`): the point cn 129 and the circle cn 40 with a g node term give no
            // set, thus `resolvable_within_set` gives 0 and the point is not resolved before the circle.
            if u32::try_from(self.g_nodes[m].fixed.0).is_ok_and(|f| f <= 1)
                || self.n_active_cf(m) > 0
                || (kind == 0 && self.unresolved_offsets(m))
            {
                variable = None;
                head = None;
                break;
            }
            let mut circle_variable = self.a_variable_circle(m);
            let mut own_rows = 0;
            let mut own_radial_rows = 0;
            let mut own_variable_bonds = 0;
            for h in self.active_bonds(m) {
                let d = self.bonds[h].d_node;
                let dt = self.d_nodes[d].kind.0;
                // v89 (decompiled lines 241 and 242): `DCM2_v_node::variable_g` or `an_internal_equal_dimension`.
                if self.v_variable_g(super::nodes::VNode::D(d)).is_some() || self.an_internal_equal_distance(d) {
                    own_variable_bonds += 1;
                }
                if dt == 46 || dt == 71 {
                    parametric += 1;
                }
                if dt == 66 {
                    continue;
                }
                let partner = self.other_node(h);
                if dt == 6 && self.geometry(m).kind == GeometryKind::POINT && is_circle(self.geometry(partner).kind) {
                    coincident += i32::from(self.concentric(m, partner));
                }
                // v80 (decompiled lines 257 to 280): the star partner of the bond, for a star d node that is not the
                // third star d node (+544). A star partner in the set makes the bond internal.
                let star_partner = self.set_star_partner(h);
                if walk.flagged.contains(&partner) || star_partner.is_some_and(|x| walk.flagged.contains(&x)) {
                    if !self.resolvable_set_bond(d, kind, false) {
                        internal += 1;
                        star_partners += i32::from(star_partner.is_some());
                    }
                    continue;
                }
                if dt != 71 {
                    // v68 (decompiled lines 286 to 291): a partner that is not a geometry and not a midpoint star.
                    if self.geometry(partner).type_bit & NOT_GEOMETRY != 0 {
                        not_geometry += i32::from(!self.a_midstar_node(partner));
                    }
                    if dt == 12 || (dt == 75 && is_circle(self.geometry(m).kind)) {
                        circle_variable = false;
                        continue;
                    }
                }
                // v73 (decompiled line 301): a support with an internal equal distance. Its rows count as the rows
                // of each other support. The sum v60 goes only to `LABEL_77`.
                equal_supports += i32::from(self.an_internal_equal_distance(d));
                supports.push(h);
                let r = self.d_rows(d);
                own_rows += r;
                if circle_variable && !self.to_circle_centre(h) {
                    own_radial_rows += r;
                }
                angles += i32::from(self.d_angle(d));
            }
            rows += own_rows;
            radial_rows += own_radial_rows;
            variable_bonds += own_variable_bonds;
            if kind == 3 && own_rows == 0 && self.resolving_bias_kind(m) == 2 {
                variable = None;
                head = None;
                break;
            }
            if head.is_none() && own_rows > 0 {
                head = Some(m);
            }
            // v75 and v84 (0x900ef9 thru 0x900f2a): the first variable radius member, and a second member that is
            // not in the identity class of the first.
            if own_radial_rows > 0 && circle_variable && self.variable_radius_set(m, kind) {
                match variable {
                    Some(v) => {
                        let class = self.g_nodes[m].identity_class;
                        if class <= 0 || class != self.g_nodes[v].identity_class {
                            variable_ok = true;
                        }
                    }
                    None => variable = Some(m),
                }
            }
            // v38 (decompiled lines 406 to 452): a star partner gives `false`, and more than two support rows with a
            // partner that is not a geometry give `kind != 0`. Else v38 is true before the third test.
            let checked = if star_partners != 0 {
                Some(false)
            } else if rows > 2 && not_geometry != 0 {
                Some(kind != 0)
            } else if rows > 2 || angles > 1 || (offset_kind && rows - angles == 2) {
                Some(true)
            } else if !circle_variable && coincident != 0 {
                Some(rows <= 2 && angles <= 1)
            } else {
                None
            };
            let Some(ok) = checked else { continue };
            // `LABEL_77` (0x900b5b): a util from the bond stack (constructor 0x9227f0, which copies the stack from its
            // top, thus the first support is the top of the util) goes to `two_equal_d_plus_one_set_resolvable`
            // (0x9246e0) for v60 = 2, v78 = 3, and v55. If it is true, the walk goes on to the next member
            // (`LABEL_138`), and the head stays.
            if equal_supports == 2 && rows == 3 && equal_distances {
                let stacked = ResolvingUtil {
                    bonds: supports.iter().rev().copied().collect(),
                    ..ResolvingUtil::default()
                };
                if self.two_equal_d_plus_one_set_resolvable(&stacked) {
                    continue;
                }
            }
            if variable_ok || variable.is_none() {
                variable = None;
                head = None;
                break;
            }
            if internal == 0 && limit >= rows && ok {
                head = None;
                continue;
            }
            variable_ok = false;
            variable = None;
            head = None;
            break;
        }
        // `load_bonds`: each support from the top of the bond stack goes on the util stack.
        u.bonds.extend(supports.iter().rev());
        if radial_rows == 3 && rows == 3 && parametric != 0 {
            variable = None;
        }
        if variable.is_some() && variable_ok {
            head = None;
        } else if head.is_none() && !variable_ok {
            head = variable;
        }
        // Decompiled lines 495 and 496: with `write_v`, V (+1108) gets v61. Measured with `gdb` in the step 362 of
        // `x2_comsol_polygon`: the set of the points 20 and 2 gives V = 1 (the internal distance of the point 2), and
        // `locally_numerical_resolvable` gives 0.
        if write_v {
            u.v = variable_bonds;
        }
        head
    }

    /// `DCM2_g_node::resolvable_within_set(alt, stack, u)` (0x9014c0, notes section 115.9): 6 if `g` resolves as a
    /// member of a set, else 0. O(n·b), as [`Self::check_set_resolvable`].
    ///
    /// The type of `g` selects the set kinds, in this sequence:
    ///
    /// - A point: 0, then 2 (with no write of V).
    /// - A line: 3.
    /// - A circle (2 or 12): 0, then 1, then 2 (with no write of V).
    /// - The curves with the types 3 to 6 and the offset curves (18 to 21): 4 (the offset trees).
    /// - The types 11 and 13: 0 at once, with no write of the set bond type (+292).
    ///
    /// With no alt ([`ResolvingUtil::alt`]), each kind needs `resolvable_as_set_member` first, and the head of the set
    /// must be `g`. With alt, the head goes into the alt. For the code 6, the head and `g` get the kind at +292. Else
    /// `g` gets +292 = 5. The caller makes the stack from the bonds of the util (`enquire_bonds`).
    ///
    /// A util with coupled constraints (two or more internal equal distances of one equal size) gives 0, unless it
    /// has three bonds and `two_equal_d_plus_one_set_resolvable` is `true`. Measured with `gdb` in the COMSOL model
    /// of the seed 3281 (size 30): after the s index of three bonds, a node with two internal equal distances gets 0
    /// here, then the code 23 from `locally_numerical_resolvable` (V = 2).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::check_set_resolvable`], [`Self::variable_radius_set`], and
    /// [`Self::equivalent_support_pair`].
    pub(super) fn resolvable_within_set(&mut self, g: Id<GNode>, u: &mut ResolvingUtil, with_stack: bool) -> i32 {
        let alt = u.alt.is_some();
        let t = self.geometry(g).kind.0;
        let member = |s: &Self, kind: i32| alt || s.resolvable_as_set_member(g, kind);
        let found = match t {
            0 | 2 | 12 => {
                let mut found = None;
                if member(self, 0) {
                    found = self.check_set_resolvable(g, 0, u, true).map(|s| (0, s));
                }
                if found.is_none() && t != 0 && member(self, 1) {
                    found = self.check_set_resolvable(g, 1, u, true).map(|s| (1, s));
                }
                if found.is_none() {
                    if !member(self, 2) {
                        self.g_nodes[g].set_bond_type = 5;
                        return 0;
                    }
                    found = self.check_set_resolvable(g, 2, u, false).map(|s| (2, s));
                }
                found
            }
            1 => {
                if !member(self, 3) {
                    self.g_nodes[g].set_bond_type = 5;
                    return 0;
                }
                self.check_set_resolvable(g, 3, u, true).map(|s| (3, s))
            }
            3..=6 | 18..=21 => {
                if !member(self, 4) {
                    self.g_nodes[g].set_bond_type = 5;
                    return 0;
                }
                self.check_set_resolvable(g, 4, u, true).map(|s| (4, s))
            }
            11 | 13 => return 0,
            _ => None,
        };
        self.g_nodes[g].set_bond_type = 5;
        let Some((kind, set)) = found else { return 0 };
        // `equivalent_supports(u, 6, kind)` (0x924960) needs two bonds in the util. For the kinds 0 and 1, a variable
        // radius set of the g node of the util gives `false` before the common part (the decompiled lines 54 to 57).
        if with_stack
            && u.bonds.len() == 2
            && !(kind <= 1 && self.variable_radius_set(g, kind))
            && self.equivalent_support_pair(u)
        {
            return 0;
        }
        // Decompiled lines 117 to 127: with a stack, a bond of the util after `check_set_resolvable` whose v node
        // depends on an inequality (`DCM2_resolving_util::any_inequalities`, 0x923b50) gives 0, unless the manager
        // globals byte +252 and option 10420 permit the analytical resolve of the linear inequalities. Measured with
        // `gdb` in the ineq session 1474: the original resolves no set, and the DISTANCE of the inequality variable
        // stays in the numeric subdiagram of the variable.
        if with_stack && self.util_any_inequalities(u) && !self.linear_inequalities_analytical() {
            return 0;
        }
        // `a_minimum` (0x923b90): slot 122 of the d node of a bond of the util. The head of the set is not a point.
        if self.util_a_minimum(u) && self.geometry(set).kind != GeometryKind::POINT {
            return 0;
        }
        // Decompiled lines 133 to 146: the head itself, or a different head with an alt. Coupled constraints
        // (`coupled_constraints`, 0x9237e0: two or more internal equal distances of one equal size) then need three
        // bonds in the util (the count +1048) and `two_equal_d_plus_one_set_resolvable` (0x9246e0).
        if set != g && !alt {
            return 0;
        }
        if self.coupled_constraints(u) && !(u.bonds.len() == 3 && self.two_equal_d_plus_one_set_resolvable(u)) {
            return 0;
        }
        if alt {
            u.alt = Some(set);
        }
        self.g_nodes[set].set_bond_type = kind;
        self.g_nodes[g].set_bond_type = kind;
        6
    }

    /// `DCM2_resolving_util::a_minimum()` (0x923b90): `true` if slot 122 (`is_a_minimum`) of the d node of a bond of
    /// the util stack gives `true`. O(b) in the bonds of the util.
    #[must_use]
    pub(super) fn util_a_minimum(&self, u: &ResolvingUtil) -> bool {
        u.bonds.iter().any(|&h| self.is_a_minimum(self.bonds[h].d_node))
    }

    /// The star partner of the bond `h` in `check_set_resolvable` (decompiled lines 257 to 270): `None` if the d node
    /// is not a star d node (slot 324, `star_d_node`, is null) or if it is the third star d node of its star (+544).
    /// Else `DCM2_h_node::star_partner` (0x61dd70): the other end of the star (`DCM2_star_node::partner`). O(1).
    ///
    /// # Panics
    ///
    /// If the g node of `h` is not an end of the star: the original reads the flag of a null partner.
    fn set_star_partner(&self, h: Id<Bond>) -> Option<Id<GNode>> {
        let d = self.bonds[h].d_node;
        let star = self.star_of_d(d)?;
        let data = self.g_nodes[star]
            .star
            .as_ref()
            .expect("the star of a star d node has star data");
        if data.d_nodes[2] == Some(d) {
            return None;
        }
        let partner = self
            .star_partner_of(star, self.bonds[h].g_node)
            .expect("the end of a star d node that is not the third star d node is an end of its star");
        Some(partner)
    }

    /// Slot 112 of a g node (`DCM2_g_node::a_midstar_node`, 0x5e4600, gives `false`): `true` for the star of a
    /// midpoint (`DCM2_midpt_star::a_midstar_node`, 0x5991f0). O(1).
    ///
    /// # Panics
    ///
    /// For a split marker: `DCM2_split_marker_g_node::marker` (0x9b0700) gives `true` and has the same base function,
    /// but the slot of the override is not measured.
    pub(crate) fn a_midstar_node(&self, g: Id<GNode>) -> bool {
        if self.split_nodes.markers.contains_key(&g) || self.split_nodes.one_point_markers.contains_key(&g) {
            not_in_slice("slot 112 of a split marker in check_set_resolvable", 0x9b_0700, "B.4");
        }
        self.g_nodes[g]
            .star
            .as_ref()
            .is_some_and(|data| data.kind == super::star::StarKind::Midpoint)
    }
}

#[cfg(test)]
mod tests {
    use std::collections::HashMap;

    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::arena::Id;
    use crate::system::System;
    use crate::system::nodes::{Bond, GNode};
    use crate::system::test_app::{Shape, TestApp};

    /// A model with its g nodes and d nodes by application id.
    pub(super) struct Model {
        /// The system
        pub s: System<TestApp>,
        /// The g node of each application id
        pub g: HashMap<usize, Id<GNode>>,
        /// The bond of each application id of a d node at its g node of the given id
        pub h: HashMap<(usize, usize), Id<Bond>>,
    }

    /// Add the geometry, the d nodes (id, type, value, end, end), and the radii (id, value, circle). Fix the fixed
    /// ids, then run `prepare(6)` and `prepare_for_resolve`, as `the_util_counts_of_the_circles` of `dcm-oracle`.
    pub(super) fn model(
        geometry: &[(usize, Shape)],
        dims: &[(usize, DType, f64, usize, usize)],
        radii: &[(usize, f64, usize)],
        fixed: &[usize],
    ) -> Model {
        let mut app = TestApp::default();
        app.shapes.extend(geometry.iter().copied());
        app.dimensions.extend(dims.iter().map(|&(a, t, v, _, _)| (a, (t, v))));
        app.dimensions
            .extend(radii.iter().map(|&(a, v, _)| (a, (DType::Radius, v))));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: HashMap<usize, Id<GNode>> = geometry
            .iter()
            .map(|&(a, _)| (a, s.add_g(AppPtr::from_addr(a)).expect("a geometry")))
            .collect();
        let mut h = HashMap::new();
        for &(a, _, _, g1, g2) in dims {
            let d = s.add_d(AppPtr::from_addr(a), g[&g1], g[&g2]).expect("a dimension");
            for b in s.d_nodes[d].bonds {
                let own = s.bonds[b].g_node;
                let id = *g.iter().find(|&(_, &n)| n == own).expect("an end").0;
                h.insert((a, id), b);
            }
        }
        for &(a, _, c) in radii {
            s.add_r(AppPtr::from_addr(a), g[&c]).expect("a radius");
        }
        for f in fixed {
            s.fix(g[f]);
        }
        let main = s.main;
        assert!(s.prepare(main, 6, false));
        assert!(s.prepare_for_resolve(main, &[]));
        Model { s, g, h }
    }

    /// `o4_concentric_radius`: the circles 1 and 2 (CONCENTRIC 10, radii 11 and 12), and the fixed point 3 at the
    /// distance 13 from the circle 2.
    pub(super) fn concentric_radius() -> Model {
        model(
            &[
                (1, Shape::Circle([0.0, 0.0], 2.0)),
                (2, Shape::Circle([0.3, 0.2], 3.5)),
                (3, Shape::Point([6.0, 0.0])),
            ],
            &[(10, DType::Concentric, 0.0, 1, 2), (13, DType::Distance, 1.0, 3, 2)],
            &[(11, 2.5, 1), (12, 4.0, 2)],
            &[3],
        )
    }

    /// `o4_tangent_circles`: the fixed line 1, the circles 2 and 3 with radii, and the fixed point 4 concentric with
    /// the circle 2. TANGENT 10 (2, 1), 12 (3, 1), and 13 (2, 3).
    fn tangent_circles() -> Model {
        model(
            &[
                (1, Shape::Line([0.0, 0.0], [1.0, 0.0])),
                (2, Shape::Circle([0.0, 1.2], 1.0)),
                (3, Shape::Circle([3.0, 2.5], 2.0)),
                (4, Shape::Point([0.0, 1.0])),
            ],
            &[
                (10, DType::Tangent, 0.0, 2, 1),
                (12, DType::Tangent, 0.0, 3, 1),
                (13, DType::Tangent, 0.0, 2, 3),
                (15, DType::Concentric, 0.0, 4, 2),
            ],
            &[(11, 1.0, 2), (14, 2.0, 3)],
            &[1, 4],
        )
    }

    /// `find_external_bonds` (0x8ffb40) reads the members from the top of the walk stack. The coincident points 1 and 2
    /// make an identity set (the kind 1). The distance 11 goes from 1 to the fixed point 3, and the distance 12 from 2
    /// to the point 4. The walk from 1 gives the members [1, 2], thus the bond of 2 comes first.
    #[test]
    fn the_external_bonds_of_a_set_come_from_the_top_of_the_walk() {
        let m = model(
            &[
                (1, Shape::Point([0.0, 0.0])),
                (2, Shape::Point([0.0, 0.1])),
                (3, Shape::Point([3.0, 0.0])),
                (4, Shape::Point([0.0, 4.0])),
            ],
            &[
                (10, DType::Coincident, 0.0, 1, 2),
                (11, DType::Distance, 3.0, 1, 3),
                (12, DType::Distance, 4.0, 2, 4),
            ],
            &[],
            &[3],
        );
        let s = &m.s;
        let coincident = s.bonds[m.h[&(10, 1)]].d_node;
        assert!(s.resolvable_set_bond(coincident, 1, false));
        assert_eq!(s.find_external_bonds(m.g[&1], 1), [m.h[&(12, 2)], m.h[&(11, 1)]]);
        assert_eq!(s.find_external_bonds(m.g[&2], 1), [m.h[&(11, 1)], m.h[&(12, 2)]]);
    }

    /// The set bond tests of a CONCENTRIC and of a DISTANCE.
    #[test]
    fn a_concentric_is_a_required_set_bond_of_the_kinds_0_and_2() {
        let m = concentric_radius();
        let s = &m.s;
        let concentric = s.bonds[m.h[&(10, 2)]].d_node;
        let distance = s.bonds[m.h[&(13, 2)]].d_node;
        let kinds = |d| [0, 1, 2, 3, 4].map(|k| s.resolvable_set_bond(d, k, false));
        assert_eq!(kinds(concentric), [true, false, true, false, false]);
        assert_eq!(kinds(distance), [false; 5]);
        let required = |d| [0, 1, 2, 3, 4].map(|k| s.required_resolvable_set_bond(d, k));
        assert_eq!(required(concentric), [true, false, false, false, false]);
        assert_eq!(required(distance), [false; 5]);
        assert!(s.applies_to_resolvable_set(distance, 0));
        assert!(!s.applies_to_resolvable_set(distance, 5));
        // `prune_overconstrained` gives the two circles one concentric class.
        assert_eq!(s.internal_to_resolvable_set(concentric, 0), 1);
        assert_eq!(s.internal_to_resolvable_set(distance, 0), 0);
        assert_eq!(s.internal_to_resolvable_set(distance, 2), 2);
        assert!(s.equivalent_by_bond_type(m.g[&1], m.g[&2], 0));
        assert!(!s.equivalent_by_bond_type(m.g[&2], m.g[&3], 0));
    }

    /// Slot 172 (`get_what_will_be_resolved`, 0x8ffe10) of the code 6 gives the members of the set walk, the code 0
    /// gives no node, and the other codes give the node itself. Thus the worst depth of a set member is the depth of
    /// the deepest member.
    #[test]
    fn the_code_6_resolves_the_members_of_the_set_walk() {
        let mut m = concentric_radius();
        let (c1, c2, p3) = (m.g[&1], m.g[&2], m.g[&3]);
        let s = &mut m.s;
        s.g_nodes[c1].resolvable_type = 6;
        s.g_nodes[c1].set_bond_type = 0;
        assert_eq!(s.get_what_will_be_resolved(c1), [c1, c2]);
        s.g_nodes[c1].resolvable_type = 0;
        assert!(s.get_what_will_be_resolved(c1).is_empty());
        s.g_nodes[p3].resolvable_type = 4;
        assert_eq!(s.get_what_will_be_resolved(p3), [p3]);
        s.g_nodes[c1].depth = 1;
        s.g_nodes[c2].depth = 33;
        s.g_nodes[c1].resolvable_type = 6;
        let worst = crate::resolve::level1::worst_depth(
            s.g_nodes[c1].depth,
            s.get_what_will_be_resolved(c1).into_iter().map(|g| s.g_nodes[g].depth),
        );
        assert_eq!(worst, 33);
    }

    /// The kind 3 reads the distance class (+160): `DCM2_g_node::distanced` (0x48d2f0).
    #[test]
    fn the_kind_3_reads_the_distance_class() {
        let mut m = concentric_radius();
        let distance = m.s.bonds[m.h[&(13, 2)]].d_node;
        m.s.g_nodes[m.g[&2]].classes[3] = 0;
        assert_eq!(m.s.internal_to_resolvable_set(distance, 3), 0);
        m.s.g_nodes[m.g[&2]].classes[3] = 7;
        m.s.g_nodes[m.g[&3]].classes[3] = 7;
        assert_eq!(m.s.internal_to_resolvable_set(distance, 3), 1);
        assert!(m.s.equivalent_by_bond_type(m.g[&3], m.g[&2], 3));
    }

    /// `resolvable_as_set_member` agrees with the values that `the_util_counts_of_the_circles` of `dcm-oracle`
    /// measured on the original.
    #[test]
    fn the_gate_agrees_with_the_oracle() {
        let all = [true; 4];
        let m = concentric_radius();
        let members = |m: &Model, id| [0, 1, 2, 3].map(|k| m.s.resolvable_as_set_member(m.g[&id], k));
        assert_eq!(members(&m, 1), [false, true, false, true]);
        assert_eq!(members(&m, 2), all);
        assert_eq!(members(&m, 3), all);
        let m = tangent_circles();
        assert_eq!(members(&m, 2), [true, false, true, false]);
        assert_eq!(members(&m, 3), all);
        assert_eq!(members(&m, 4), all);
    }

    /// The set of the circle 2 of `o4_concentric_radius` is {2, 1}, with the head 2 and the one support 13. R(2)
    /// gives the code 6 with the set bond type 0, and the stack of the resolve holds the support.
    #[test]
    fn the_concentric_circles_are_a_set_with_one_support() {
        let mut m = concentric_radius();
        let c2 = m.g[&2];
        let mut u = m.s.resolving_util(c2);
        assert_eq!(m.s.check_set_resolvable(c2, 0, &mut u, true), Some(c2));
        assert_eq!(u.bonds, [m.h[&(13, 2)]]);
        assert_eq!(m.s.check_set_resolvable(m.g[&1], 0, &mut u, true), Some(c2));
        assert_eq!(m.s.resolvable_code(c2), 6);
        assert_eq!(m.s.g_nodes[c2].set_bond_type, 0);
        let (code, stack) = m.s.resolvable(c2, true, true);
        assert_eq!((code, stack), (6, vec![m.h[&(13, 2)]]));
        // The circle 1 is not the head. With an alt, the head goes into the alt.
        assert_eq!(m.s.resolvable_code(m.g[&1]), 4);
        let (code, _, alt) = m.s.resolvable_with(m.g[&1], true, false, true);
        assert_eq!((code, alt), (4, m.g[&1]));
    }

    /// With `write_v`, V of the util is the count of the active bonds of the members with a variable (v61): 0 for the
    /// set {2, 1}, and 1 after the support 13 gets a dimension variable. Without `write_v`, V stays.
    #[test]
    fn the_set_writes_the_bonds_with_a_variable_into_v() {
        let mut m = concentric_radius();
        let c2 = m.g[&2];
        let mut u = m.s.resolving_util(c2);
        u.v = 7;
        let _ = m.s.check_set_resolvable(c2, 0, &mut u, true);
        assert_eq!(u.v, 0);
        let support = m.s.bonds[m.h[&(13, 2)]].d_node;
        let _ = m.s.add_dimension_variable(dcm_types::AppPtr::from_addr(99), support);
        let mut u = m.s.resolving_util(c2);
        assert_eq!(u.v, 1);
        u.v = 7;
        let _ = m.s.check_set_resolvable(c2, 0, &mut u, true);
        assert_eq!(u.v, 1);
        u.v = 7;
        let _ = m.s.check_set_resolvable(c2, 2, &mut u, false);
        assert_eq!(u.v, 7);
    }

    /// `a_minimum` (0x923b90) of `resolvable_within_set` (0x9014c0): a minimum support of a set with a circle head
    /// gives the code 0.
    #[test]
    fn a_minimum_support_stops_the_set_of_a_circle() {
        let mut m = concentric_radius();
        let c2 = m.g[&2];
        let support = m.s.bonds[m.h[&(13, 2)]].d_node;
        let mut u = m.s.resolving_util(c2);
        assert_eq!(m.s.check_set_resolvable(c2, 0, &mut u, true), Some(c2));
        assert!(!m.s.util_a_minimum(&u));
        let mut fresh = m.s.resolving_util(c2);
        assert_eq!(m.s.resolvable_within_set(c2, &mut fresh, true), 6);
        m.s.minimum_d_nodes.insert(support);
        assert!(m.s.util_a_minimum(&u));
        let mut u = m.s.resolving_util(c2);
        assert_eq!(m.s.resolvable_within_set(c2, &mut u, true), 0);
        assert_eq!(m.s.g_nodes[c2].set_bond_type, 5);
    }

    /// The node resolve of the circle 2 of `o4_concentric_radius` makes a resolved set at the head of R, as the oracle
    /// measured (`the_resolve_of_the_concentric_circle` of `dcm-oracle`). The support 13 becomes passive at the two
    /// ends, its d node gets the status 11, and the circle 2 gets the set as its computing object. U does not change.
    #[test]
    fn the_resolve_of_the_circle_2_makes_a_rigid_set() {
        let mut m = concentric_radius();
        let (c2, main) = (m.g[&2], m.s.main);
        let unknown = m.s.partitions[main].unknown;
        let before = crate::model::list::nodes_of(&m.s.g_nodes, &m.s.g_lists, unknown);
        let counter = m.s.partitions[main].plan_counter;
        assert!(m.s.resolve_node(main, c2, unknown));
        let set = m.s.g_lists[m.s.partitions[main].resolved].head().expect("the set");
        let data = m.s.set_data(set);
        assert_eq!((data.set_type, data.kind, data.kind_2), (1, 0, false));
        assert_eq!(data.supports, [m.h[&(13, 2)]]);
        assert_eq!(m.s.geometry(set).kind, crate::model::kinds::GeometryKind::NOT_GEOMETRY);
        assert_eq!(m.s.g_nodes[set].sequence, counter);
        assert_eq!(m.s.partitions[main].plan_counter, counter + 1);
        assert_eq!(m.s.g_status(set), crate::system::resolve::RESOLVED);
        assert!(m.s.bonds[m.h[&(13, 2)]].passive && m.s.bonds[m.h[&(13, 3)]].passive);
        assert!(!m.s.bonds[m.h[&(10, 2)]].passive);
        let d13 = m.s.bonds[m.h[&(13, 2)]].d_node;
        assert_eq!(m.s.d_status(d13), crate::system::resolve::RESOLVED);
        assert_eq!(m.s.g_nodes[c2].computing_object, Some(set));
        assert_eq!(m.s.g_nodes[m.g[&1]].computing_object, None);
        assert_eq!(
            crate::model::list::nodes_of(&m.s.g_nodes, &m.s.g_lists, unknown),
            before
        );
    }

    /// The supports of the set without the types 46 and 71 give the root of `DCM2_rigid_set_g_root`. The compute of
    /// the set moves the two circles by one rigid transform, and the fixed point does not move. After the compute,
    /// the set has the status 13, and the support of the circle 2 is active again. The bond of the point stays
    /// passive.
    #[test]
    fn the_compute_of_a_set_moves_its_members_by_one_transform() {
        let mut m = concentric_radius();
        let (c1, c2, p3, main) = (m.g[&1], m.g[&2], m.g[&3], m.s.main);
        let unknown = m.s.partitions[main].unknown;
        assert!(m.s.resolve_node(main, c2, unknown));
        let set = m.s.g_lists[m.s.partitions[main].resolved].head().expect("the set");
        assert_eq!(m.s.set_support_h_nodes(set), [m.h[&(13, 2)]]);
        let supports = m.s.set_support_h_nodes(set);
        let root = m.s.set_find_root_number(set, &supports);
        assert_eq!(root, m.s.g_nodes[set].root_number);
        assert!(m.s.set_find_root_number(set, &[]) < 0);
        // The construction of the circle support does not clear the flag of the caller.
        let mut keep = true;
        assert_eq!(m.s.set_find_root_number_keep(set, &supports, Some(&mut keep)), root);
        assert!(keep);
        assert!(m.s.set_calculate_roots(set, &mut keep) && keep);
        let args = crate::compute::ComputeArgs {
            normal_pass: true,
            transform_propagation: true,
            incremental: false,
            status_only: false,
        };
        let before = m.s.geometry(p3).slots.slots;
        assert!(m.s.resolved_set_compute(set, &args));
        let (s1, s2) = (m.s.geometry(c1).slots.slots, m.s.geometry(c2).slots.slots);
        assert_eq!(s1, s2);
        assert_ne!(s1, before);
        assert_eq!(m.s.geometry(p3).slots.slots, before);
        assert_eq!(m.s.g_status(set), 13);
        assert!(!m.s.bonds[m.h[&(13, 2)]].passive && m.s.bonds[m.h[&(13, 3)]].passive);
        // A set with a status that is not `RESOLVED` does not compute.
        assert!(m.s.resolved_set_compute(set, &args));
        assert_eq!(m.s.geometry(c1).slots.slots, s1);
    }

    /// The transient bonds of a set are its supports: the list function makes them passive, and slot 214 and
    /// `restore_graph` make them active again. The incremental mark goes to a member with a set bond to a partner
    /// with no bit 0 of +372. Slot 80 of the set updates the d node of each support.
    #[test]
    fn the_supports_of_a_set_are_its_transient_bonds() {
        let make = || {
            let mut m = concentric_radius();
            let (c2, main) = (m.g[&2], m.s.main);
            let unknown = m.s.partitions[main].unknown;
            assert!(m.s.resolve_node(main, c2, unknown));
            let set = m.s.g_lists[m.s.partitions[main].resolved].head().expect("the set");
            (m, set)
        };
        let (mut m, set) = make();
        let (c1, c2, h) = (m.g[&1], m.g[&2], m.h[&(13, 2)]);
        let resolved = m.s.partitions[m.s.main].resolved;
        m.s.set_activate_transient_bonds(set);
        assert!(!m.s.bonds[h].passive);
        m.s.passify_transient_bonds_of_list(resolved);
        assert!(m.s.bonds[h].passive);
        m.s.set_restore_graph(set);
        assert!(!m.s.bonds[h].passive);
        assert_eq!(m.s.g_status(set), 13);
        // The CONCENTRIC 10 is a set bond of the kind 0. Circle 1 gets no bit 0 of +372.
        let incremental = crate::system::drag_compute::G_INCREMENTAL;
        m.s.set_mark_internal_incremental(set);
        assert_eq!(m.s.g_nodes[c2].flags & incremental, 0);
        m.s.geometry_mut(c1).flags_372 = 0;
        m.s.set_mark_internal_incremental(set);
        assert_eq!(m.s.g_nodes[c2].flags & incremental, incremental);
        // Slot 80 of the set does the same work as the update of the d node of its support.
        let (mut a, set_a) = make();
        let (mut b, _) = make();
        let d = a.s.bonds[a.h[&(13, 2)]].d_node;
        for s in [&mut a.s, &mut b.s] {
            s.globals.root_writes = true;
            s.d_nodes[d].circle_roots = [5, 0];
            s.d_nodes[d].data.flags |= 0x1_0000;
        }
        a.s.g_dynamic_root_update(set_a);
        b.s.d_dynamic_root_update(d);
        assert_eq!(a.s.d_nodes[d].circle_roots, b.s.d_nodes[d].circle_roots);
        assert_eq!(a.s.d_nodes[d].data.flags, b.s.d_nodes[d].data.flags);
        assert_eq!(a.s.d_nodes[d].data.flags & 0x1_0000, 0);
    }

    /// The circles 1 and 2 of `o4_concentric_radius` with the two supports 13 and 14 on the circle 2: the distances to
    /// the fixed points 3 and 4.
    fn two_supports() -> Model {
        model(
            &[
                (1, Shape::Circle([0.0, 0.0], 2.0)),
                (2, Shape::Circle([0.3, 0.2], 3.5)),
                (3, Shape::Point([6.0, 0.0])),
                (4, Shape::Point([0.0, 6.0])),
            ],
            &[
                (10, DType::Concentric, 0.0, 1, 2),
                (13, DType::Distance, 1.0, 3, 2),
                (14, DType::Distance, 1.0, 4, 2),
            ],
            &[(11, 2.5, 1), (12, 4.0, 2)],
            &[3, 4],
        )
    }

    /// `equivalent_supports` (0x924960) of `resolvable_within_set` with two supports whose partners are equivalent:
    /// the fixed points 3 and 4 get one concentric class. With the radius 12, the circle 2 is not a variable circle.
    /// Thus the supports are equivalent, and the code is 0. Without the radius, the circle 2 is a variable radius
    /// set of the kind 0, thus `equivalent_supports` gives `false`, and the set gives the code 6.
    #[test]
    fn a_variable_radius_set_has_no_equivalent_supports() {
        let with_radius = |radius: bool| {
            let mut m = model(
                &[
                    (1, Shape::Circle([0.0, 0.0], 2.0)),
                    (2, Shape::Circle([0.3, 0.2], 3.5)),
                    (3, Shape::Point([6.0, 0.0])),
                    (4, Shape::Point([0.0, 6.0])),
                ],
                &[
                    (10, DType::Concentric, 0.0, 1, 2),
                    (13, DType::Distance, 1.0, 3, 2),
                    (14, DType::Distance, 1.0, 4, 2),
                ],
                if radius {
                    &[(11, 2.5, 1), (12, 4.0, 2)]
                } else {
                    &[(11, 2.5, 1)]
                },
                &[3, 4],
            );
            for p in [3, 4] {
                m.s.g_nodes[m.g[&p]].classes[1] = 9;
            }
            m
        };
        let mut m = with_radius(true);
        let c2 = m.g[&2];
        assert!(!m.s.a_variable_circle(c2));
        let mut u = m.s.resolving_util(c2);
        assert_eq!(m.s.resolvable_within_set(c2, &mut u, true), 0);
        let mut m = with_radius(false);
        assert!(m.s.a_variable_circle(c2) && m.s.variable_radius_set(c2, 0));
        let mut u = m.s.resolving_util(c2);
        assert_eq!(m.s.resolvable_within_set(c2, &mut u, true), 6);
        assert_eq!(u.bonds.len(), 2);
        assert!(m.s.equivalent_support_pair(&u));
    }

    /// A set with two supports and a head that is not the start of the walk. The walk starts at the circle 1, which
    /// has no support, thus the head is the circle 2. The order of the two supports is from reading only:
    /// `load_bonds` gives them in the opposite sequence of the bond list of the head, and the set copies the stack
    /// from its top. The root comes from `DCM2_set_g_g_root`, and the compute from `DCM2_set_g_g_compute`. The two
    /// circles move by one transform, and the centre gets the distance 4.5 (the radius 3.5 plus 1) to the two fixed
    /// points.
    #[test]
    fn a_set_with_two_supports_and_a_head_that_is_not_the_start() {
        use crate::model::geometry::GeometryValue;
        let mut m = two_supports();
        let (c1, c2, main) = (m.g[&1], m.g[&2], m.s.main);
        let mut u = m.s.resolving_util(c1);
        assert_eq!(m.s.check_set_resolvable(c1, 0, &mut u, true), Some(c2));
        let list = crate::model::list::nodes_of(&m.s.bonds, &m.s.bond_lists, m.s.g_nodes[c2].bonds);
        let walk: Vec<Id<Bond>> = list.into_iter().filter(|&h| h != m.h[&(10, 2)]).collect();
        let reversed: Vec<Id<Bond>> = walk.iter().rev().copied().collect();
        assert_eq!(u.bonds, reversed);
        let (code, stack) = m.s.resolvable(c2, true, true);
        assert_eq!((code, stack.len()), (6, 2));
        // The level of a node with the code 6 and two bonds stops in `resolve_level` (0x914d58). Thus the test calls
        // the node function of the code 6 directly.
        let unknown = m.s.partitions[main].unknown;
        assert!(m.s.resolve_set(main, c2, &stack, unknown));
        let set = m.s.g_lists[m.s.partitions[main].resolved].head().expect("the set");
        let supports: Vec<Id<Bond>> = stack.iter().rev().copied().collect();
        assert_eq!(m.s.set_data(set).supports, supports);
        assert_eq!(m.s.set_data(set).set_type, 1);
        assert!(m.s.g_nodes[set].root_number >= 0);
        let args = crate::compute::ComputeArgs {
            normal_pass: true,
            transform_propagation: false,
            incremental: false,
            status_only: false,
        };
        assert!(m.s.resolved_set_compute(set, &args));
        assert_eq!(m.s.geometry(c1).slots.slots, m.s.geometry(c2).slots.slots);
        let GeometryValue::Circle { centre, .. } = m.s.value_in_view(c2) else {
            panic!("the circle 2 has a circle value");
        };
        let r = m.s.globals.resolutions;
        let t =
            m.s.geometry(c2)
                .slots
                .read(m.s.globals.apply_state, r.angular, r.relative);
        let moved = t.apply_with_tolerance(centre, r.relative);
        for point in [[6.0, 0.0], [0.0, 6.0]] {
            let d = (moved - d3u::geom::Vec2::new(point[0], point[1])).length();
            assert!((d - 4.5).abs() < 1.0e-9, "the distance of the centre is {d}");
        }
    }

    /// A compute with the incremental argument marks the set, because T is not the identity. A stack of four bonds
    /// gives the set type 0: the resolve of the set fails, and `resolve_set` erases the set.
    #[test]
    fn the_incremental_compute_marks_the_set_and_a_failed_resolve_erases_it() {
        let incremental = crate::system::drag_compute::G_INCREMENTAL;
        let mut m = concentric_radius();
        let (c2, main) = (m.g[&2], m.s.main);
        let unknown = m.s.partitions[main].unknown;
        assert!(m.s.resolve_node(main, c2, unknown));
        let resolved = m.s.partitions[main].resolved;
        let set = m.s.g_lists[resolved].head().expect("the set");
        let args = crate::compute::ComputeArgs {
            normal_pass: true,
            transform_propagation: false,
            incremental: true,
            status_only: false,
        };
        assert!(m.s.resolved_set_compute(set, &args));
        assert_eq!(m.s.g_nodes[set].flags & incremental, incremental);
        let mut m = concentric_radius();
        let before = crate::model::list::nodes_of(&m.s.g_nodes, &m.s.g_lists, resolved);
        let count = m.s.g_nodes.iter().count();
        let stack = [m.h[&(13, 2)], m.h[&(10, 2)], m.h[&(10, 1)], m.h[&(13, 3)]];
        assert!(!m.s.resolve_set(main, c2, &stack, unknown));
        assert_eq!(
            crate::model::list::nodes_of(&m.s.g_nodes, &m.s.g_lists, resolved),
            before
        );
        assert_eq!(m.s.g_nodes.iter().count(), count);
    }

    /// The failure statuses of a set: slot 70 with a status that is not 16 does not change the set. Slot 71 with the
    /// last pass writes 8 into the set (no bit 2 of +488). Slot 74 gives the member of the support slot 70 with 8, but
    /// `set_worse_status` does not write 8 over the status 1 of the member.
    #[test]
    fn the_uncomputed_statuses_of_a_set_go_to_its_member() {
        let mut m = concentric_radius();
        let (c2, main) = (m.g[&2], m.s.main);
        let unknown = m.s.partitions[main].unknown;
        assert!(m.s.resolve_node(main, c2, unknown));
        let set = m.s.g_lists[m.s.partitions[main].resolved].head().expect("the set");
        assert_eq!(m.s.set_first_member(set), c2);
        assert_eq!(m.s.set_not_consistent(set, 6), 6);
        assert_eq!(m.s.g_status(set), crate::system::resolve::RESOLVED);
        let d13 = m.s.bonds[m.h[&(13, 2)]].d_node;
        m.s.set_uncomputed_statuses(set, true);
        assert_eq!(m.s.g_status(set), 8);
        assert_eq!(m.s.g_status(c2), 1);
        // The passive support is a transient bond of the set, the computing object of c2 (slot 201, 0x9116e0): the
        // walk of `not_changed` gives it the status 10.
        assert_eq!(m.s.d_status(d13), 10);
        let k = crate::system::edit::status_slot(m.s.globals.apply_state.0);
        m.s.g_nodes[c2].s_status[k] = 13;
        m.s.not_consistent(set, 7);
        assert_eq!(m.s.g_status(c2), 7);
        // `d_hit` of `DCM2_not_consistent_data` does not go through a passive bond.
        assert_eq!(m.s.d_status(d13), 10);
    }

    /// `computing_object_hit` of `DCM2_not_changed_data` (0x26d730): the walk of `not_changed` from the circle 1 goes
    /// to the circle 2, whose computing object is the set. The set (the type 5) gets slot 69, thus the status 10, and
    /// goes into the flag. The walk does not go into the set.
    #[test]
    fn the_walk_of_not_changed_gives_the_status_10_to_the_computing_object() {
        let mut m = concentric_radius();
        let (c1, c2, main) = (m.g[&1], m.g[&2], m.s.main);
        let unknown = m.s.partitions[main].unknown;
        assert!(m.s.resolve_node(main, c2, unknown));
        let set = m.s.g_lists[m.s.partitions[main].resolved].head().expect("the set");
        assert_eq!(m.s.g_nodes[c2].computing_object, Some(set));
        assert!(m.s.g_status(set) > 10);
        let mut flag = crate::system::failure::FlaggedNodes::new();
        m.s.not_changed(c1, false, None, false, Some(&mut flag));
        assert_eq!(m.s.g_status(set), 10);
        assert!(flag.contains(&set) && flag.contains(&c2));
    }

    /// `stack_d_nodes_on_path` (0x5f3900) through the active bonds with the bond type 1: the path from the circle 2 to
    /// the circle 1 has the CONCENTRIC 10. A second search with the same flag gives `false`, because the start node is
    /// in the flag.
    #[test]
    fn the_path_of_the_active_bonds_gives_the_d_nodes_of_the_bond_type() {
        let m = concentric_radius();
        let (c1, c2, p3) = (m.g[&1], m.g[&2], m.g[&3]);
        let d10 = m.s.bonds[m.h[&(10, 1)]].d_node;
        let d13 = m.s.bonds[m.h[&(13, 3)]].d_node;
        let mut stack = Vec::new();
        let mut flagged = std::collections::HashSet::new();
        assert!(m.s.stack_d_nodes_on_path_active(c2, c1, 1, &mut stack, &mut flagged, None));
        assert_eq!(stack, [d10]);
        let mut stack = Vec::new();
        assert!(!m.s.stack_d_nodes_on_path_active(c2, c1, 1, &mut stack, &mut flagged, None));
        // The DISTANCE 13 has no bit 1 in its property bits, thus no path goes to the point 3.
        let mut flagged = std::collections::HashSet::new();
        assert!(!m.s.stack_d_nodes_on_path_active(c1, p3, 1, &mut stack, &mut flagged, None));
        assert_eq!(m.s.d_nodes[d13].properties & 2, 0);
        assert!(stack.is_empty());
    }

    /// The clean-up of the partition erases the set, and the members lose their computing object. The erase alone
    /// removes the set from the resolved list and from the arena.
    #[test]
    fn the_clean_up_erases_the_set() {
        let mut m = concentric_radius();
        let (c2, main) = (m.g[&2], m.s.main);
        let unknown = m.s.partitions[main].unknown;
        assert!(m.s.resolve_node(main, c2, unknown));
        let resolved = m.s.partitions[main].resolved;
        let set = m.s.g_lists[resolved].head().expect("the set");
        let count = m.s.g_nodes.iter().count();
        m.s.reset_with(main, false, true, false, false);
        assert!(m.s.g_nodes.get(set).is_none());
        assert_eq!(m.s.g_nodes.iter().count(), count - 1);
        assert_eq!(m.s.g_nodes[c2].computing_object, None);
        let mut m = concentric_radius();
        assert!(m.s.resolve_node(main, c2, unknown));
        let set = m.s.g_lists[resolved].head().expect("the set");
        m.s.erase_resolved_set(set);
        assert!(m.s.g_nodes.get(set).is_none());
        assert!(!crate::model::list::nodes_of(&m.s.g_nodes, &m.s.g_lists, resolved).contains(&set));
    }

    /// The walk of the set compute stops at a node with the status `RESOLVED` and goes only through a set bond of the
    /// kind. A set with no support gives the status 2, and a set of the type 3 with one support gives 0.
    #[test]
    fn the_walk_of_a_set_stops_at_a_resolved_member() {
        let mut m = concentric_radius();
        let (c1, c2, main) = (m.g[&1], m.g[&2], m.s.main);
        let unknown = m.s.partitions[main].unknown;
        assert!(m.s.resolve_node(main, c2, unknown));
        let set = m.s.g_lists[m.s.partitions[main].resolved].head().expect("the set");
        let k = crate::system::edit::status_slot(m.s.globals.apply_state.0);
        m.s.g_nodes[c1].s_status[k] = crate::system::resolve::RESOLVED;
        let before = m.s.geometry(c1).slots.slots;
        let args = crate::compute::ComputeArgs {
            normal_pass: true,
            transform_propagation: false,
            incremental: false,
            status_only: false,
        };
        assert!(m.s.resolved_set_compute(set, &args));
        assert_eq!(m.s.geometry(c1).slots.slots, before);
        assert_ne!(m.s.geometry(c2).slots.slots, before);
        let mut t = crate::model::transform::Transform2d::IDENTITY;
        assert_eq!(
            m.s.do_resolved_set_compute_root(set, false, &mut t, &[]),
            crate::model::status::TStatus::Exact
        );
        m.s.g_nodes[set].set.as_deref_mut().expect("the set data").set_type = 3;
        let h = m.h[&(13, 2)];
        assert_eq!(
            m.s.do_resolved_set_compute_root(set, false, &mut t, &[h]),
            crate::model::status::TStatus::Failed
        );
    }

    /// The set of the circle 2 of `o4_tangent_circles` holds the fixed point 4, thus no set. The util gets the two
    /// supports 10 and 13 in the reverse order of the walk (`load_bonds`).
    #[test]
    fn a_fixed_member_gives_no_set() {
        let mut m = tangent_circles();
        let c2 = m.g[&2];
        let mut u = m.s.resolving_util(c2);
        assert_eq!(m.s.check_set_resolvable(c2, 0, &mut u, true), None);
        assert_eq!(u.bonds, [m.h[&(13, 2)], m.h[&(10, 2)]]);
        assert_eq!(m.s.check_set_resolvable(c2, 2, &mut u, false), None);
        assert_eq!(m.s.resolvable_code(c2), 0);
        assert_eq!(m.s.g_nodes[c2].set_bond_type, 5);
    }
}
