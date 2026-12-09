//! The identity branch and the angle query of `DCM2_subdiagram::remove_equivalence_with` (0xac0da0), with
//! `DCM2_gm_make_identical` (0x5c6c10) and `make_geometries_parallel` (0xac03b0) (task K.5, part d, with task N.3).
//!
//! # The measurement of `k5_drag_line` (with `gdb`)
//!
//! The subdiagram of the dragged line has the member line and the fixed neighbours point 1 (record 0) and drag
//! partner (record 1). `process_for_resolve` gets `anti_coi` = 1, +374 = 0, and +184 = null in each of its four calls
//! (two calls in each drag).
//!
//! 1. The queries (`remove_equivalence_with(fixed, 0, &a3, &a4)`): the point gives a4 = 0 and a3 = 0.0. The partner
//!    gives a4 = 1 and a3 = 0.0, the cross product of two parallel directions. Thus the sorter does not sort, and
//!    `ordered_index` gives 0, then 1.
//! 2. `remove_fixed_equivalence_with` runs for the records 0 and 1 and changes nothing.
//! 3. `remove_equivalence_with(partner, 0, null, null)`: `can_make_identical` gives 1, and `equivalence_path_between`
//!    with the bond type 2 gives 1. In `make_geometries_parallel`, `relative_alignment` gives 0,
//!    `alignment_path_between` gives 1, the alignment root is 1 (`DCM2_t_make_parallel`, 0xb1ed50), and
//!    `am_i_identity` of the rotation gives 1. The two components of the line go to the record of the partner, +80
//!    of the line gets that record, and +178 becomes 1.
//! 4. `set_anti_coi` of the line reads the owner of the component 0, which has +64 = −2. Thus the body does not run.
//!    `find_dof` of the components 0 and 1 gives the line the columns −3 and −4 and the fixed type 1 of the partner.
//! 5. `d_node_diag_row` gives a row to the DISTANCE only: `allocate_equivalence_bond` gives null for the COINCIDENT
//!    (bit 0 of +296), and `make_angle_constraint_row` gives `false` for the PARALLEL. Thus n = 0 and m = 1.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::children::{Record, index_record};
use super::subdiagram::{NumericG, Subdiagram};
use crate::branch::jbe;
use crate::construct::circle_centre::then_offset_1;
use crate::construct::geometry::BondGeometry;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::model::transform::Transform2d;
use crate::model::view::TransformSlots;
use crate::system::System;
use crate::system::compute::ln_projected_point;
use crate::system::failure::rig::{geometries_parallel, geometries_perpendicular};
use crate::system::nodes::{Bond, DNode, GNode};

/// The type bits of the geometries with a position (0xF847F, `value(true)`, slot 169).
const POSITION_TYPE_BITS: u32 = 0x000F_847F;

/// `alignment_root_for_quarter_turn_count` (0xb9a0d0), the table of `DCM2_g_node_util::alignment_root` (0x6094b0).
const ALIGNMENT_ROOT_FOR_QUARTER_TURN_COUNT: [i32; 4] = [1, 1, 2, 3];

/// The bond type 2 of `equivalence_path_between`: an identity.
const IDENTITY_BOND: i32 = 2;

/// The bond type 3 of `equivalence_path_between`: a direction.
const DIRECTION_BOND: i32 = 3;

/// The variant of `DCM2_t_make_parallel` that turns the first geometry.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ParallelMode {
    /// `DCM2_t_make_parallel(a, b, T)` (0xb1ead0): the direction of `b` changes its sign if its dot product with the
    /// direction of `a` is negative
    Nearest,
    /// `DCM2_t_make_parallel(a, b, root, T)` (0xb1ed50): the direction of `b` changes its sign if bit 0 of the root
    /// is clear
    Root(i32),
    /// `DCM2_t_make_parallel(anti, a, b, T)` (0xb1ec10): the direction of `b` changes its sign if `anti` is `true`.
    /// The reads and the rotation are those of the root variant.
    Aligned(bool),
}

/// The `DCM_alignment` value ALIGN (2) of `DCM2_g_node::relative_alignment` (0x3b9700).
const ALIGN: i32 = 2;
/// The `DCM_alignment` value ANTI_ALIGN (3).
const ANTI_ALIGN: i32 = 3;
/// The `DCM_alignment` value 4: a quarter turn, which makes `DCM2_t_make_perpendicular` change the sign.
const QUARTER_TURN: i32 = 4;
/// The `DCM_alignment` value 5: the other quarter turn.
const OTHER_QUARTER_TURN: i32 = 5;

/// `DCM2_transform_2d::then_offset_2(&delta, &E)` (0xb18b70): with a scale of kind 0, offset 2 becomes
/// `o2 + delta`. O(1).
///
/// # Panics
///
/// For a scale of another kind (the division by the scale, task B.5).
pub(crate) fn then_offset_2(t: &mut Transform2d, delta: f64) {
    assert!(
        t.scale.kind() == 0,
        "then_offset_2 of a scaled transform (0xb18b70) comes with task B.5"
    );
    t.offset_2 += delta;
}

impl<F: Application> System<F> {
    /// `DCM2_subdiagram::can_make_identical(a, b)` (0xaadd20). Without "use best code" (manager globals +19): `false`
    /// only for a circle and a fixed-radius circle (the types 2 and 12). O(1), and O(k·d) with "use best code" in the
    /// components and the depth of the parents.
    ///
    /// With "use best code", the records A and B of `a` and `b` (+296): each component c (the count +48 of A) that A
    /// does not own (`ng_comp(A, c)`) must have the same owner in the two records, else the result is `false`. The
    /// owner of a record with a parent (+60) is the owner of c of the last record of the walk through the owners of
    /// c, to the first owner with no parent.
    #[must_use]
    pub fn can_make_identical(&self, s: &Subdiagram, a: Id<GNode>, b: Id<GNode>) -> bool {
        if self.globals.use_best_code {
            let ra = s.record(self.numeric_geom_record(s, a));
            let rb = s.record(self.numeric_geom_record(s, b));
            let owner = |r: &NumericG, c: usize| -> i32 {
                let mut r = r;
                if r.children != 0 {
                    loop {
                        r = s.record(index_record(r.owners[c]));
                        if r.children == 0 {
                            break;
                        }
                    }
                }
                r.owners[c]
            };
            return (0..ra.owners.len()).all(|c| ra.owned[c] || owner(ra, c) == owner(rb, c));
        }
        match self.geometry(a).kind.0 {
            2 => self.geometry(b).kind.0 != 12,
            12 => self.geometry(b).kind.0 != 2,
            _ => true,
        }
    }

    /// The test of the identity branch of `remove_equivalence_with` (0xac0da0, decompiled lines 175 to 204) for the
    /// record `a` and the member `i`. O(b) in the bonds of `a`.
    ///
    /// The identity class (+144) of `a` is more than 0, and the member has it. `can_make_identical(member, a)` and
    /// `equivalence_path_between(a, member, 2)` give `true`. The flag of the path is new, thus `a` does not have it.
    /// Last, the subdiagram has one member, or `a` is not an alias point ([`Self::a_alias_point`]), or
    /// [`Self::concentric_set_solved`] of `a` is true.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::concentric_set_solved`].
    #[must_use]
    pub fn identity_test(&self, s: &mut Subdiagram, a: Record, i: usize) -> bool {
        let (a_node, member) = (s.record(a).node, s.g[i].node);
        let class = self.g_nodes[a_node].identity_class;
        if class <= 0 || self.g_nodes[member].identity_class != class || !self.can_make_identical(s, member, a_node) {
            return false;
        }
        if !self.equivalence_path_between(s, a_node, member, IDENTITY_BOND) {
            return false;
        }
        s.g.len() == 1 || !self.a_alias_point(a_node) || self.concentric_set_solved(s, a)
    }

    /// The identity branch of `remove_equivalence_with` (0xac0da0, decompiled lines 205 to 247): the member `i`
    /// becomes identical to the record `a`. O(k + b) in the components and the bonds of `a`.
    ///
    /// 1. An angular member gets `make_geometries_parallel(member, a)`.
    /// 2. `update_coincident_points(member, a)`, then `DCM2_gm_make_identical` of the two geometries
    ///    ([`Self::equivalence_geometry`]).
    /// 3. +178 becomes 1. Each component `c` below the smaller of the two counts (+48) gets the owner of the component
    ///    `c` of `a`. For a line, the component 1 moves only if `equivalence_path_between(a, member, 3)` gives
    ///    `true`.
    /// 4. +80 of the member gets `a` (its index +64).
    pub fn identity_branch(&mut self, s: &mut Subdiagram, a: Record, i: usize) {
        let (a_node, member) = (s.record(a).node, s.g[i].node);
        if self.an_angular_geometry(member) {
            self.make_geometries_parallel(s, member, a_node);
        }
        self.update_coincident_points(s, member, a_node);
        let (to, moved) = (
            self.equivalence_geometry(s, a),
            self.equivalence_geometry(s, Record::Member(i)),
        );
        self.gm_make_identical(moved, to);
        s.modified = true;
        let n = s.g[i].owned.len().min(s.record(a).owned.len());
        for c in 0..n {
            if self.geometry(member).kind == GeometryKind::LINE
                && c == 1
                && !self.equivalence_path_between(s, a_node, member, DIRECTION_BOND)
            {
                continue;
            }
            let owner = s.record(a).owners[c];
            s.set_owner(Record::Member(i), c, owner);
        }
        s.g[i].identical = s.record(a).index;
    }

    /// The angle step of `remove_equivalence_with` (0xac0da0, decompiled lines 262 to 352) for the record `a` and the
    /// member `i`: the cross product (parallel) or the dot product (perpendicular) of the directions, or `None`. O(1).
    ///
    /// The two geometries are angular, the member owns its angle component, and the two nodes are different (slot
    /// 104 of the base g node data gives the node itself). The member is parallel or perpendicular to `a` (the
    /// classes +148), and `sufficient_path(a, member, 3, a, c)` gives `true`, with `c` the angle component of `a`. The
    /// directions are slot 172 of `a` (a2), then of the member (a1). The value is `a1 × a2` or `a1 · a2`.
    #[must_use]
    pub fn angle_equivalence(&self, s: &Subdiagram, a: Record, i: usize) -> Option<f64> {
        let (a_node, member) = (s.record(a).node, s.g[i].node);
        let c = self.subdiagram_angle_component(s, member);
        let owned = usize::try_from(c).is_ok_and(|c| s.g[i].owned.get(c).copied().unwrap_or(false));
        if !(self.an_angular_geometry(member) && self.an_angular_geometry(a_node) && owned) || a_node == member {
            return None;
        }
        let parallel = self.same_parallel_class(member, a_node);
        if !parallel && !self.perpendicular_classes(member, a_node) {
            return None;
        }
        let a_angle = usize::try_from(self.subdiagram_angle_component(s, a_node)).ok()?;
        if !self.sufficient_path(s, a_node, member, DIRECTION_BOND, a, a_angle) {
            return None;
        }
        let view = self.bond_globals().view;
        let a2 = self.bond_geometry(a_node).direction(&view);
        let a1 = self.bond_geometry(member).direction(&view);
        Some(if parallel { a1.cross(a2) } else { a1.dot(a2) })
    }

    /// The update of the query of `remove_equivalence_with` (LABEL_70): the flag becomes `true`, and the value
    /// becomes `v` if |v| > |value| (`comisd` with `jbe`). O(1).
    pub fn add_to_query(query: &mut (bool, f64), v: f64) {
        query.0 = true;
        if !jbe(v.abs(), query.1.abs()) {
            query.1 = v;
        }
    }

    /// `DCM2_subdiagram::make_geometries_parallel(a1, a2)` (0xac03b0): `transform_for_make_parallel` gives T, and
    /// slot 38 (`apply_transform(T, false)`) moves the geometry of `a1`. O(b) in the bonds of the walk.
    pub fn make_geometries_parallel(&mut self, s: &mut Subdiagram, a1: Id<GNode>, a2: Id<GNode>) {
        let t = self.transform_for_make_parallel(s, a1, a2);
        self.gm_transform(a1, &t);
    }

    /// `DCM2_subdiagram::transform_for_make_parallel(a1, a2, T)` (0xac01e0) with T the identity: the rotation that
    /// makes `a1` parallel to `a2`. O(b) in the bonds of the walk.
    ///
    /// `DCM2_g_node::relative_alignment(a1, a2)` ([`Self::subdiagram_relative_alignment`]) ALIGN or ANTI_ALIGN selects
    /// the variant 0xb1ec10 with `anti` for ANTI_ALIGN. Else `alignment_root` decides the variant of
    /// `DCM2_t_make_parallel`. If +178 is clear, it becomes 1 if the rotation is not the identity (`am_i_identity(10ε,
    /// Lg)`). The result is the rotation composed onto T.
    ///
    /// Measured with `gdb` in the CAD model of seed 9259 (the two last chances of the evaluate after the step 3600):
    /// the linear pattern and its parallel line have the same alignment class, `relative_alignment` gives ALIGN, and
    /// the variant 0xb1ec10 gives the pattern the direction of the line.
    ///
    /// # Panics
    ///
    /// As [`Self::subdiagram_relative_alignment`].
    pub(super) fn transform_for_make_parallel(&self, s: &mut Subdiagram, a1: Id<GNode>, a2: Id<GNode>) -> Transform2d {
        let mut rotation = Transform2d::IDENTITY;
        let alignment = self.subdiagram_relative_alignment(a1, a2);
        let mode = if matches!(alignment, ALIGN | ANTI_ALIGN) {
            ParallelMode::Aligned(alignment == ANTI_ALIGN)
        } else {
            self.alignment_root(s, a1, a2)
                .map_or(ParallelMode::Nearest, ParallelMode::Root)
        };
        self.t_make_parallel(a1, a2, mode, &mut rotation);
        let r = self.globals.resolutions;
        if !s.modified {
            s.modified = !rotation.am_i_identity(r.relative, self.globals.linear_accuracy);
        }
        let mut t = Transform2d::IDENTITY;
        rotation.compose_onto(&mut t, r.angular, r.relative, false);
        t
    }

    /// `DCM2_g_node::relative_alignment(a2)` (0x3b9700) of `a1` in the active types table of the partition of `a1`
    /// (the g node data +216): a `DCM_alignment`, 0 if the two nodes have no common alignment class. O(1).
    ///
    /// The `DCM_alignment` values 4 and 5 are the quarter turns of `transform_for_make_perpendicular`.
    ///
    /// # Panics
    ///
    /// For an alignment table with a case that the port does not have (refer to `System::relative_alignment`).
    pub(super) fn subdiagram_relative_alignment(&self, a1: Id<GNode>, a2: Id<GNode>) -> i32 {
        let p = self.partition_of(a1);
        let tt = self.active_tt(p);
        self.relative_alignment(p, tt, a1, a2)
            .unwrap_or_else(|e| panic!("the alignment of a subdiagram equivalence stops at {e}"))
    }

    /// `true` for the two quarter turns (4 and 5) of `relative_alignment`, which select the variant 0xb1f0f0 of
    /// `DCM2_t_make_perpendicular`. O(1).
    pub(super) fn quarter_turn(alignment: i32) -> bool {
        matches!(alignment, QUARTER_TURN | OTHER_QUARTER_TURN)
    }

    /// The root of `DCM2_t_make_perpendicular(a, b, root, true, T)` (0xb1efc0) that gives the sign of the variant
    /// `DCM2_t_make_perpendicular(a, b, alignment == 4, T)` (0xb1f0f0): the two variants read and turn the same way,
    /// and the direction of `b` changes its sign for the root 3 (bit 1 of `root − 1`), not for the root 1. O(1).
    pub(super) fn quarter_turn_root(alignment: i32) -> i32 {
        if alignment == QUARTER_TURN { 3 } else { 1 }
    }

    /// `DCM2_subdiagram::alignment_root(a1, a2, &root)` (0xac0090): the root of the alignment walk from `a2` to
    /// `a1`, or `None` if no walk exists. The offset base (slot 104) of each node is the node itself. O(b) in the
    /// bonds of the walk.
    pub(super) fn alignment_root(&self, s: &Subdiagram, a1: Id<GNode>, a2: Id<GNode>) -> Option<i32> {
        if a1 == a2 {
            return Some(1);
        }
        let mut flagged = Vec::new();
        let mut stack = Vec::new();
        self.alignment_path_between(s, a2, a1, &mut flagged, &mut stack)
            .then(|| self.alignment_root_of(&stack))
    }

    /// `DCM2_subdiagram::alignment_path_between(from, to, flag, stack)` (0xaa48d0): a walk from `from` to `to`. The
    /// node gets the flag first. O(b) in the bonds of the walk.
    ///
    /// 1. Each bond from the head whose d node has bit 3 of the property bits (+284): the other node is `to`, or it has
    ///    no flag and the walk from it finds `to`. Then the bond goes onto the stack (thus the last bond of the walk
    ///    is the first), and the result is `true`.
    /// 2. Each split child (`DCM2_g_node::child(i)`, from the index 0) with a record (+296) whose index +64 is not 0
    ///    (a member or a fixed neighbour of the subdiagram): the child is `to`, or it has no flag and the walk from it
    ///    finds `to`. These steps push no bond.
    /// 3. The split parent (slot 48) with such a record: the parent is `to` (the result is `true`), or with no flag the
    ///    walk continues from the parent. Else the result is `false`.
    ///
    /// Measured with `gdb` in the `wide` session 3453 (evaluate 10): the walk from the line 9 to an internal line goes
    /// from the line 4 to its split child, which then has the bonds of the rest of the walk. The root of the walk is 2,
    /// and `transform_for_make_parallel` turns the internal line by π.
    fn alignment_path_between(
        &self,
        s: &Subdiagram,
        from: Id<GNode>,
        to: Id<GNode>,
        flagged: &mut Vec<Id<GNode>>,
        stack: &mut Vec<Id<Bond>>,
    ) -> bool {
        let in_subdiagram = |g: Id<GNode>| s.g.iter().chain(&s.fixed).any(|r| r.node == g);
        let mut from = from;
        loop {
            flagged.push(from);
            for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[from].bonds) {
                if (self.d_nodes[self.bonds[h].d_node].properties >> 3) & 1 == 0 {
                    continue;
                }
                let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
                let other = self.bonds[pair].g_node;
                if other == to
                    || (!flagged.contains(&other) && self.alignment_path_between(s, other, to, flagged, stack))
                {
                    stack.push(h);
                    return true;
                }
            }
            let children = self.split_nodes.children.get(&from).cloned().unwrap_or_default();
            for child in children {
                if in_subdiagram(child)
                    && (child == to
                        || (!flagged.contains(&child) && self.alignment_path_between(s, child, to, flagged, stack)))
                {
                    return true;
                }
            }
            match self.split_parent(from) {
                Some(parent) if in_subdiagram(parent) => {
                    if parent == to {
                        return true;
                    }
                    if flagged.contains(&parent) {
                        return false;
                    }
                    from = parent;
                }
                _ => return false,
            }
        }
    }

    /// `DCM2_g_node_util::alignment_root(stack)` (0x6094b0): the root of the quarter turns of the bonds, from the
    /// top of the stack. O(k) in the bonds.
    ///
    /// A parallel bond (the same parallel class, or a PARALLEL) adds 2 if bit 0 of `circle_root(1) − 1` is set.
    /// Each other bond adds or subtracts 1 by bit 1 of `circle_root(1) − 1` and by the first bond (+120) of its d
    /// node.
    pub(crate) fn alignment_root_of(&self, stack: &[Id<Bond>]) -> i32 {
        let mut turns = 0_i32;
        for &h in stack.iter().rev() {
            let node = &self.d_nodes[self.bonds[h].d_node];
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
            let (v6, v7) = (self.bonds[h].g_node, self.bonds[pair].g_node);
            let v9 = node.circle_roots[1].wrapping_sub(1);
            if self.same_parallel_class(v6, v7) || node.kind == ConstraintKind::PARALLEL {
                if v9 & 1 != 0 {
                    turns += 2;
                }
            } else {
                let first = i32::from(h == node.bonds[0]);
                if v9 & 2 != 0 {
                    turns += 2 * first - 1;
                } else {
                    turns -= 2 * first - 1;
                }
            }
        }
        ALIGNMENT_ROOT_FOR_QUARTER_TURN_COUNT[usize::try_from(turns.rem_euclid(4)).unwrap_or(0)]
    }

    /// `DCM2_t_make_parallel` (0xb1ead0 and 0xb1ed50): turn T after it so that the direction of `a` becomes parallel
    /// to the direction of `b`. O(1).
    ///
    /// d2 is the direction of `b` and d1 the direction of `a` (slot 172 with `(true, true)`, in this order). The
    /// mode can change the sign of d2. The centre is the position of `a` (slot 169) for the type bits 0xF847F, else
    /// the origin. Then `then_rotate(centre, d2 × d1, d2 · d1, L, A, E)` (0xb199c0) with the resolutions of the
    /// manager (the geometry +16).
    pub fn t_make_parallel(&self, a: Id<GNode>, b: Id<GNode>, mode: ParallelMode, t: &mut Transform2d) {
        self.t_make_parallel_to(a, &self.bond_geometry(b), mode, t);
    }

    /// [`Self::t_make_parallel`] with the geometry `gb` of `b` in the present view. The geometry can be a
    /// `DCM2_copy_geometry` that no g node has, for example the copy of `solve_geometry` (0x9eabd0). O(1).
    pub fn t_make_parallel_to(&self, a: Id<GNode>, gb: &BondGeometry<'_>, mode: ParallelMode, t: &mut Transform2d) {
        let type_bit = self.geometry(a).type_bit;
        self.parallel_rotation(&self.bond_geometry(a), type_bit, gb, mode, t);
    }

    /// [`Self::t_make_parallel`] with the geometries `ga` and `gb` in the present view, for a caller with no node of
    /// `a`: `DCM2_gm_align` (0x5c7260) of a split child. The type bit of `a` is the type bit of its type. O(1).
    pub fn t_make_parallel_geometries(
        &self,
        ga: &BondGeometry<'_>,
        gb: &BondGeometry<'_>,
        mode: ParallelMode,
        t: &mut Transform2d,
    ) {
        self.parallel_rotation(ga, ga.type_bit(), gb, mode, t);
    }

    /// The body of [`Self::t_make_parallel_to`] and [`Self::t_make_parallel_geometries`], with `type_bit` the type bit
    /// of `a` (+28). O(1).
    fn parallel_rotation(
        &self,
        ga: &BondGeometry<'_>,
        type_bit: u32,
        gb: &BondGeometry<'_>,
        mode: ParallelMode,
        t: &mut Transform2d,
    ) {
        let view = self.bond_globals().view;
        let mut d2 = gb.direction(&view);
        let d1 = ga.direction(&view);
        let reverse = match mode {
            // `comisd 0.0, dot` with `ja`: a NaN does not change the sign.
            ParallelMode::Nearest => d2.dot(d1) < 0.0,
            ParallelMode::Root(root) => root & 1 == 0,
            ParallelMode::Aligned(anti) => anti,
        };
        if reverse {
            d2 = -d2;
        }
        let centre = if type_bit & POSITION_TYPE_BITS != 0 {
            ga.value(&view)
        } else {
            Vec2::ZERO
        };
        let v = d2.dot(d1);
        let u = d2.cross(d1);
        let r = self.globals.resolutions;
        t.then_rotate_composed(centre, u, v, r.linear, r.angular, r.relative);
    }

    /// `DCM2_subdiagram::update_coincident_points(a1, a2)` (0xab49b0): before the circle `a1` becomes identical to
    /// `a2`, the member points that are COINCIDENT with `a1` move to the same relative position on `a2`. Only a
    /// circle or a fixed-radius circle `a1` (the types 2 and 12) does something. O(b·n) in the bonds of `a1` and the
    /// member records.
    ///
    /// 1. T is `DCM2_t_make_identical(a1, a2, T, centre_only(a1))` (0xb20bb0) from the identity. If T is the
    ///    identity (`am_i_identity(L, A, E, Lg, false)`, 0xb1a010, which compares with the angular resolution A and
    ///    the linear resolution L and ignores the offsets), nothing moves. The offset 1 of T thus has no effect.
    /// 2. c1 and c2 are the centres (slot 53) and r1 and r2 the radii (slot 54) of `a1` and `a2`, before a move.
    /// 3. Each bond of `a1` (+168) whose d node is a COINCIDENT (type 6, +236) and whose other end is a point (type
    ///    0) that is a member of the subdiagram (the node of the record, or `my_set(false)` of the point) gives the
    ///    point p (slot 50). Then v = p − c1, and v becomes v · (r2 / r1) if r1 > Lg (`comisd` with `jbe`). The
    ///    move is m = (c2 + v) − p.
    /// 4. If r2 · 0.5 ≤ |m| (`comisd` with `ja` to the end, thus a NaN moves the point),
    ///    [`Self::update_components`] of the point with the translation m (`set_translation`, 0xb17e00).
    pub fn update_coincident_points(&mut self, s: &mut Subdiagram, a1: Id<GNode>, a2: Id<GNode>) {
        if !matches!(self.geometry(a1).kind.0, 2 | 12) {
            return;
        }
        let view = self.bond_globals().view;
        let r = self.globals.resolutions;
        let lg = self.globals.linear_accuracy;
        // `centre_only(a1)` (slot 115) only removes the offset 1 of T, and `am_i_identity` ignores the offsets.
        let t = {
            let gb = self.bond_geometry(a2);
            self.t_make_identical_to(a1, &gb)
        };
        if t.am_i_identity(r.angular, r.linear) {
            return;
        }
        let (g1, g2) = (self.bond_geometry(a1), self.bond_geometry(a2));
        let (c1, c2) = (g1.value(&view), g2.value(&view));
        let (r1, r2) = (g1.radius(&view), g2.radius(&view));
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[a1].bonds) {
            if self.d_nodes[self.bonds[h].d_node].kind != ConstraintKind::COINCIDENT {
                continue;
            }
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
            let point = self.bonds[pair].g_node;
            if self.geometry(point).kind != GeometryKind::POINT {
                continue;
            }
            let set = self.my_set(point);
            let Some(i) = s.g.iter().position(|m| m.node == point || Some(m.node) == set) else {
                continue;
            };
            let p = self.bond_geometry(point).value(&view);
            let mut v = p - c1;
            if !jbe(r1, lg) {
                v = v * (r2 / r1);
            }
            let m = (c2 + v) - p;
            if jbe(r2 * 0.5, m.length()) {
                let mut move_point = Transform2d::IDENTITY;
                move_point.set_translation(m);
                self.update_components(s, Record::Member(i), &move_point);
            }
        }
    }

    /// `DCM2_gm_make_identical(a, b)` (0x5c6c10): `DCM2_t_make_identical(a, b, T, false)` (0xb20bb0) from the
    /// identity, then slot 38 (`apply_transform(T, false)`) of `a`. O(1).
    ///
    /// - A point (the cases 0 and 12): T translates by `value(b) − value(a)` (slot 169).
    /// - A line (the case 1): `DCM2_t_make_parallel(a, b, T)` (0xb1ead0). Then T translates by `q − p`, with p the
    ///   base point of `a` (slot 51, read two times) and q the projection of p onto `b` (`DCM2_gm_projected_point`,
    ///   which calls `DCM2_ln_projected_point`, 0x5c2d40).
    /// - A circle (the case 2, with the last argument `false`): T translates by `c(b) − c(a)` (slot 169), and then
    ///   `then_offset_1(r(b) − r(a))` with the radii of slot 54 (`b` first).
    ///
    /// The reads are in the present view, before T moves `a`.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::t_make_identical_to`].
    pub fn gm_make_identical(&mut self, a: Id<GNode>, b: Id<GNode>) {
        let t = {
            let gb = self.bond_geometry(b);
            self.t_make_identical_to(a, &gb)
        };
        self.gm_transform(a, &t);
    }

    /// `DCM2_t_make_identical(a, b, T, false)` (0xb20bb0) from the identity with the geometry `gb` of `b`: T moves `a`
    /// onto `gb`, refer to [`Self::gm_make_identical`]. `gb` can be a `DCM2_copy_geometry` that no g node has, for
    /// example a copy of a state cache. O(1).
    ///
    /// An ellipse (the case 3): `DCM2_t_make_parallel(a, b, T)` (0xb1ead0), the translation `c(b) − c(a)` (slot 169),
    /// then `then_offset_1(a(b) − a(a))` and `then_offset_2(b(b) − b(a))` with the major radii (slot 57) and the minor
    /// radii (slot 58) with `true`, `b` first each time.
    ///
    /// A spline (the case 5): `DCM2_t_make_parallel(a, b, 1, T)` (0xb1ed50, the direction of `b` keeps its sign), then
    /// the translation `value(b) − value(a)` (slot 169: the point at the lower limit).
    ///
    /// # Panics
    ///
    /// For the types other than a point, a line, a circle, an ellipse, and a spline (the types 0, 1, 2, 3, 5, and 12),
    /// for a scaled transform (`then_offset_1` and `then_offset_2`), and for the panics of the spline direction.
    #[must_use]
    pub fn t_make_identical_to(&self, a: Id<GNode>, gb: &BondGeometry<'_>) -> Transform2d {
        let view = self.bond_globals().view;
        let mut t = Transform2d::IDENTITY;
        let ga = self.bond_geometry(a);
        match self.geometry(a).kind.0 {
            0 | 12 => {
                let p = ga.value(&view);
                t.then_translate(gb.value(&view) - p);
            }
            1 => {
                self.t_make_parallel_to(a, gb, ParallelMode::Nearest, &mut t);
                let p = ga.line_base_point(&view);
                let base = ga.line_base_point(&view);
                let q = ln_projected_point(base, gb, &view);
                t.then_translate(q - p);
            }
            2 => {
                let p = ga.value(&view);
                t.then_translate(gb.value(&view) - p);
                let rb = gb.radius(&view);
                then_offset_1(&mut t, rb - ga.radius(&view));
            }
            3 => {
                self.t_make_parallel_to(a, gb, ParallelMode::Nearest, &mut t);
                let p = ga.value(&view);
                t.then_translate(gb.value(&view) - p);
                let major = gb.ellipse_major_radius(&view, true);
                then_offset_1(&mut t, major - ga.ellipse_major_radius(&view, true));
                let minor = gb.ellipse_minor_radius(&view, true);
                then_offset_2(&mut t, minor - ga.ellipse_minor_radius(&view, true));
            }
            5 => {
                // `DCM2_t_make_parallel(a, b, 1, T)` (0xb1ed50), then `LABEL_6`: the translation `value(b) − value(a)`.
                self.t_make_parallel_to(a, gb, ParallelMode::Root(1), &mut t);
                let p = ga.value(&view);
                t.then_translate(gb.value(&view) - p);
            }
            kind => panic!("DCM2_t_make_identical (0xb20bb0) of the type {kind} is not in the slice"),
        }
        t
    }

    /// `DCM2_t_make_identical(a, b, T, false)` (0xb20bb0) from the identity for a set `a` (the types 7 to 10), with
    /// `b` the transform slots of the other geometry (for example a copy of a state cache). A set has no cached value,
    /// thus only the transforms count. O(1).
    ///
    /// - The types 8 and 9: `gm_aligner_wrapper::uni_scalable_sets` (0xb20990): T is
    ///   `DCM2_transform_generator::aniso_trf_to_equalise(Ta, Tb, A, E)` (0xb29f90), that is `Tb ∘ inverse(Ta, E)`
    ///   (`apply` with A and E), with Ta and Tb the transforms of the present state.
    /// - The type 10: `any_sets(T, a, b, true)` (0xb20930, `gm_align_sets` of the module `split_marker`).
    ///
    /// # Panics
    ///
    /// For a scalable set (the type 7): `DCM2_t_make_scale_equal` comes before `any_sets` (task B.5).
    #[must_use]
    pub fn t_make_identical_set(&self, a: Id<GNode>, b: &TransformSlots) -> Transform2d {
        let view = self.bond_globals().view;
        let r = self.globals.resolutions;
        let kind = self.geometry(a).kind;
        let slots = self.geometry(a).slots;
        match kind.0 {
            8 | 9 => {
                let ta = slots.read(view.state, view.angular, view.epsilon);
                let tb = b.read(view.state, view.angular, view.epsilon);
                let mut t = ta.inverse(r.relative);
                tb.compose_onto(&mut t, r.angular, r.relative, false);
                t
            }
            10 => self.gm_align_sets(kind, &slots, b, true),
            _ => panic!(
                "DCM2_t_make_scale_equal of the type {} in DCM2_t_make_identical (0xb20bb0) comes with task B.5",
                kind.0
            ),
        }
    }

    /// `DCM2_subdiagram::make_angle_constraint_row(d, true)` (0xab38b0) for two points or lines: `true` if the d node
    /// needs a row. Then `d_node_diag_row` goes to LABEL_4. O(1).
    ///
    /// The geometries are aligned if they are parallel (`DCM2_geometries_parallel`, 0x5c00e0) for a PARALLEL (type
    /// 4), or perpendicular (`DCM2_geometries_perpendicular`, 0x5c0160) for a PERPENDICULAR (type 5). The other types
    /// are not aligned. A record with no angle component gives `true`. Two angle components with different columns
    /// give `true` if one has the fixed type 0 or the geometries are not aligned. Else (LABEL_6) the result is `true`
    /// only if the geometries are not aligned, and `false` with the g2 globals byte +104 (`solving_for_foa`). Thus the
    /// other types give `true` without it. A point or a line is not an anisotropically scalable set (slot 936). The
    /// geometries are the ends of the first bond (+120) and of its pair.
    #[must_use]
    pub fn make_angle_constraint_row(&self, s: &Subdiagram, d: Id<DNode>) -> bool {
        let kind = self.d_nodes[d].kind;
        let [first, second] = self.d_ends(d);
        let (x, y) = (
            s.record(self.use_numericg(s, first)),
            s.record(self.use_numericg(s, second)),
        );
        let (a, b) = (
            self.subdiagram_angle_component(s, x.node),
            self.subdiagram_angle_component(s, y.node),
        );
        let (Ok(a), Ok(b)) = (usize::try_from(a), usize::try_from(b)) else {
            return true;
        };
        let view = self.bond_globals().view;
        let angular = self.globals.resolutions.angular;
        let aligned = || {
            let (g1, g2) = (self.bond_geometry(first), self.bond_geometry(second));
            match kind {
                ConstraintKind::PARALLEL => geometries_parallel(&g1, &g2, angular, &view),
                ConstraintKind::PERPENDICULAR => geometries_perpendicular(&g1, &g2, angular, &view),
                _ => false,
            }
        };
        if x.columns[a] != y.columns[b] && (x.fixed[a] == 0 || y.fixed[b] == 0 || !aligned()) {
            return true;
        }
        // LABEL_6: the g2 globals byte +104 (`solving_for_foa`) of the subdiagram (+16) gives `false`.
        if x.columns[a] == y.columns[b] && self.subdiagram_solving_for_foa(s) {
            return false;
        }
        !aligned()
    }

    /// The step of `process_for_resolve` (0xac7e40, decompiled lines 324 to 339) with `anti_coi` for the component
    /// `c` of the member `i` with a different owner: `find_dof`, then the angle scale. O(1).
    ///
    /// If `c` is the angle component and its fixed type after `find_dof` is 0, the angle array at the column of `c`
    /// gets the angle scale of the member if that scale is larger (`comisd` with `jbe`).
    pub fn find_dof_with_angle_scale(&self, s: &mut Subdiagram, i: usize, c: usize, angle_scales: &mut [f64]) {
        self.find_dof(s, i, c);
        let r = &s.g[i];
        if usize::try_from(self.subdiagram_angle_component(s, r.node)) == Ok(c) && r.fixed[c] == 0 {
            let column = usize::try_from(r.columns[c]).expect("a component with the fixed type 0 has an unknown");
            if !jbe(r.angle_scale, angle_scales[column]) {
                angle_scales[column] = r.angle_scale;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::numeric::subdiagram::tests::{free_angle_lines, tangent_circles};
    use crate::system::test_app::TestApp;

    /// The system, the subdiagram of the line 2 after `init_numerics`, and the nodes l1, l2, p3, and p4.
    type Model = (System<TestApp>, Subdiagram, [Id<GNode>; 4], Vec<Id<DNode>>);

    /// The subdiagram of the line 2 of `free_angle_lines`: the members l2 and p3, and the fixed neighbours l1 and p4.
    fn model() -> Model {
        let (s, g, d) = free_angle_lines();
        let mut sub = Subdiagram::new(g[1], false);
        s.collect_members(&mut sub);
        s.estimate_size(&mut sub);
        s.init_numerics(&mut sub);
        (s, sub, g, d)
    }

    /// The direction (slot 172) and the base point (slot 51) of a line in the present view.
    fn line(s: &System<TestApp>, g: Id<GNode>) -> (Vec2, Vec2) {
        let view = s.bond_globals().view;
        let geometry = s.bond_geometry(g);
        (geometry.direction(&view), geometry.line_base_point(&view))
    }

    /// The fixed circle 1 (centre (0, 0), radius 1), the circle 2 (centre (3, 0), radius 2), and the point 3 at (5, 0).
    /// The point is COINCIDENT with the circle 2, and the circle 2 is CONCENTRIC with the circle 1. The subdiagram of
    /// the circle 2 after `init_numerics`.
    fn circle_with_a_point() -> (System<TestApp>, Subdiagram, [Id<GNode>; 3]) {
        use crate::system::test_app::Shape;
        use dcm_types::AppPtr;
        use dcm_types::enums::DType;
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Circle([0.0, 0.0], 1.0)),
            (2, Shape::Circle([3.0, 0.0], 2.0)),
            (3, Shape::Point([5.0, 0.0])),
        ]);
        let dims = [(10, DType::Concentric, 2, 1), (11, DType::Coincident, 3, 2)];
        app.dimensions.extend(dims.iter().map(|&(a, t, _, _)| (a, (t, 0.0))));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<Id<GNode>> = (1..=3)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        for &(a, _, g1, g2) in &dims {
            s.add_d(AppPtr::from_addr(a), g[g1 - 1], g[g2 - 1])
                .expect("a dimension");
        }
        s.fix(g[0]);
        let main = s.main;
        assert!(s.evaluate_prepare(main, 1, &[]));
        let mut sub = Subdiagram::new(g[1], false);
        s.collect_members(&mut sub);
        s.estimate_size(&mut sub);
        s.init_numerics(&mut sub);
        (s, sub, [g[0], g[1], g[2]])
    }

    #[test]
    fn update_coincident_points_moves_the_point_to_the_same_relative_position_on_the_other_circle() {
        let (mut s, mut sub, [c1, c2, p3]) = circle_with_a_point();
        assert!(matches!(sub.record_of(p3), Some(Record::Member(_))));
        let view = s.bond_globals().view;
        // A point is not a circle: nothing moves.
        s.update_coincident_points(&mut sub, p3, c1);
        assert_eq!(s.bond_geometry(p3).value(&view), Vec2::new(5.0, 0.0));
        // v = (5, 0) − (3, 0) = (2, 0) becomes (1, 0) with r1 / r2 = 1 / 2. The move (1, 0) − (5, 0) has the length 4,
        // which is not less than 0.5 · 1.
        s.update_coincident_points(&mut sub, c2, c1);
        assert_eq!(s.bond_geometry(p3).value(&view), Vec2::new(1.0, 0.0));
        assert!(sub.modified);
        // T of a circle and itself is the identity: nothing moves.
        sub.modified = false;
        s.update_coincident_points(&mut sub, c2, c2);
        assert_eq!(s.bond_geometry(p3).value(&view), Vec2::new(1.0, 0.0));
        assert!(!sub.modified);
    }

    #[test]
    fn only_a_circle_and_a_fixed_radius_circle_cannot_become_identical() {
        let (mut s, [l1, c2, c3, p4], ..) = tangent_circles();
        let sub = Subdiagram::new(l1, false);
        assert!(s.can_make_identical(&sub, l1, p4) && s.can_make_identical(&sub, c2, c3));
        s.geometry_mut(c3).kind = GeometryKind(12);
        assert!(!s.can_make_identical(&sub, c2, c3) && !s.can_make_identical(&sub, c3, c2));
    }

    /// With "use best code", a component that the first record does not own needs the same owner in the second
    /// record. The type test of the two circles is not made.
    #[test]
    fn with_use_best_code_the_owners_of_the_components_decide() {
        let (mut s, [l1, c2, c3, _], ..) = tangent_circles();
        s.globals.use_best_code = true;
        s.geometry_mut(c3).kind = GeometryKind(12);
        let mut sub = Subdiagram::new(l1, false);
        for (i, g) in [l1, c2, c3].into_iter().enumerate() {
            let mut r = NumericG::new(g);
            r.index = i32::try_from(i + 1).expect("a small index");
            r.owners = vec![r.index; 3];
            r.owned = vec![true; 3];
            sub.g.push(r);
        }
        assert!(s.can_make_identical(&sub, c2, c3));
        // The radius of c2 has the owner l1: c3 must have the same owner.
        sub.g[1].owners[2] = 1;
        sub.g[1].owned[2] = false;
        assert!(!s.can_make_identical(&sub, c2, c3));
        sub.g[2].owners[2] = 1;
        assert!(s.can_make_identical(&sub, c2, c3));
    }

    #[test]
    fn the_quarter_turns_of_an_empty_walk_give_the_root_1() {
        let (s, ..) = model();
        assert_eq!(s.alignment_root_of(&[]), 1);
        assert_eq!(ALIGNMENT_ROOT_FOR_QUARTER_TURN_COUNT, [1, 1, 2, 3]);
    }

    #[test]
    fn the_query_keeps_the_value_with_the_largest_absolute_value() {
        let mut query = (false, 0.0);
        System::<TestApp>::add_to_query(&mut query, 0.5);
        assert_eq!(query, (true, 0.5));
        System::<TestApp>::add_to_query(&mut query, -0.25);
        assert_eq!(query, (true, 0.5));
        System::<TestApp>::add_to_query(&mut query, -1.0);
        assert_eq!(query, (true, -1.0));
    }

    #[test]
    fn t_make_parallel_and_gm_make_identical_move_the_line_onto_the_other_line() {
        let (mut s, _, [l1, l2, ..], _) = model();
        let mut t = Transform2d::IDENTITY;
        s.t_make_parallel(l2, l1, ParallelMode::Nearest, &mut t);
        assert!(!t.am_i_identity(1.0e-15, 1.0e-8));
        s.gm_make_identical(l2, l1);
        let ((d1, b1), (d2, b2)) = (line(&s, l1), line(&s, l2));
        assert!(d1.cross(d2).abs() < 1.0e-12);
        assert!((b2 - b1).cross(d1).abs() < 1.0e-12);
    }

    #[test]
    fn the_angle_step_needs_the_parallel_class_and_gives_the_cross_product() {
        let (mut s, sub, [l1, l2, ..], _) = model();
        let (Some(Record::Fixed(j)), Some(Record::Member(i))) = (sub.record_of(l1), sub.record_of(l2)) else {
            panic!("l1 is a fixed neighbour and l2 is a member")
        };
        assert_eq!(s.angle_equivalence(&sub, Record::Fixed(j), i), None);
        s.g_nodes[l1].classes[0] = 5;
        s.g_nodes[l2].classes[0] = 5;
        let ((d1, _), (d2, _)) = (line(&s, l1), line(&s, l2));
        let value = s.angle_equivalence(&sub, Record::Fixed(j), i);
        assert_eq!(value.map(f64::to_bits), Some(d2.cross(d1).to_bits()));
        let mut sub = sub;
        let (flag, measured) = s.remove_equivalence_with(&mut sub, Record::Fixed(j), 0, true);
        assert!(flag);
        assert_eq!(measured.to_bits(), d2.cross(d1).to_bits());
    }

    #[test]
    fn the_identity_branch_gives_the_point_the_owners_of_the_fixed_point() {
        let (mut s, mut sub, [_, _, p3, p4], _) = model();
        let (Some(Record::Fixed(j)), Some(Record::Member(i))) = (sub.record_of(p4), sub.record_of(p3)) else {
            panic!("p4 is a fixed neighbour and p3 is a member")
        };
        assert!(!s.identity_test(&mut sub, Record::Fixed(j), i));
        s.identity_branch(&mut sub, Record::Fixed(j), i);
        let index = sub.fixed[j].index;
        assert_eq!(sub.g[i].owners, [index, index]);
        assert_eq!(sub.g[i].owned, [false, false]);
        assert_eq!(sub.g[i].identical, index);
        assert!(sub.modified);
        let view = s.bond_globals().view;
        assert_eq!(s.bond_geometry(p3).value(&view), s.bond_geometry(p4).value(&view));
    }

    #[test]
    fn find_dof_gives_the_line_the_angle_column_and_the_larger_angle_scale() {
        let (s, mut sub, [l1, l2, ..], _) = model();
        let (Some(Record::Fixed(j)), Some(Record::Member(i))) = (sub.record_of(l1), sub.record_of(l2)) else {
            panic!("l1 is a fixed neighbour and l2 is a member")
        };
        let owner = sub.fixed[j].index;
        sub.set_owner(Record::Member(i), 1, owner);
        sub.fixed[j].columns[1] = 4;
        sub.fixed[j].fixed[1] = 0;
        sub.g[i].angle_scale = 2.0;
        let mut angle_scales = vec![1.0; 6];
        s.find_dof_with_angle_scale(&mut sub, i, 1, &mut angle_scales);
        assert_eq!((sub.g[i].columns[1], sub.g[i].fixed[1]), (4, 0));
        assert_eq!(angle_scales[4], 2.0);
        sub.g[i].angle_scale = 0.5;
        s.find_dof_with_angle_scale(&mut sub, i, 1, &mut angle_scales);
        assert_eq!(angle_scales[4], 2.0);
    }

    #[test]
    fn a_parallel_of_two_records_with_one_angle_column_has_no_row_if_the_lines_are_parallel() {
        let (mut s, mut sub, [l1, l2, ..], d) = model();
        let parallel = d
            .iter()
            .copied()
            .find(|&x| {
                let [a, b] = s.d_ends(x);
                [a, b] == [l1, l2] || [a, b] == [l2, l1]
            })
            .expect("a d node between the two lines");
        s.d_nodes[parallel].kind = ConstraintKind::PARALLEL;
        // Two different columns with the fixed type 0 of the member: a row.
        assert!(s.make_angle_constraint_row(&sub, parallel));
        // One column: a row only if the lines are not parallel.
        let (Some(Record::Fixed(j)), Some(Record::Member(i))) = (sub.record_of(l1), sub.record_of(l2)) else {
            panic!("l1 is a fixed neighbour and l2 is a member")
        };
        sub.g[i].columns[1] = sub.fixed[j].columns[1];
        assert!(s.make_angle_constraint_row(&sub, parallel));
        s.gm_make_identical(l2, l1);
        assert!(!s.make_angle_constraint_row(&sub, parallel));
        // A PERPENDICULAR of two parallel lines needs a row. After `make_geometries_perpendicular`, it needs none.
        s.d_nodes[parallel].kind = ConstraintKind::PERPENDICULAR;
        assert!(s.make_angle_constraint_row(&sub, parallel));
        s.make_geometries_perpendicular(&mut sub, l2, l1);
        assert!(!s.make_angle_constraint_row(&sub, parallel));
        // A different angle type is never aligned.
        s.d_nodes[parallel].kind = ConstraintKind::ANGLE;
        assert!(s.make_angle_constraint_row(&sub, parallel));
    }
}
