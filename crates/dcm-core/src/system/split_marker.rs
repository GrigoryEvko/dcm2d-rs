//! The compute of a split marker: `DCM2_split_marker_g_node::compute` (slot 185, 0x9b0740) and slot 368
//! (`position_subdiagram`) of `DCM2_two_point_marker` (0x9b4000) and of `DCM2_one_point_marker` (0x9b3710).
//!
//! # The path of the original
//!
//! Slot 185 of a marker calls slot 368 with the byte 1 (propagation) and the byte 2 (incremental) of the compute
//! arguments and no transform. Slot 368 aligns the split children with their parents (`DCM2_gm_align`, 0x5c7260).
//! Then a walk (`DCM2_g_node_util::all_connected`, 0x60cc00) from the children gives the transform T of the alignment
//! to each node of the split side that the pass computed before. The two-point marker walks only if T is not the
//! identity, the one-point marker always walks. Then `check_splitting_equivalents` (0x9b2a50) gives the result, and
//! slot 186 of the marker sets the positioned byte of its children and changes the status 11 of the marker to 13.
//!
//! Measured with `gdb` by the abort count. In `x2_comsol_polygon` (step 538) the two-point form runs at 2821, 2823,
//! 2827, 2829, and 2831, and the one-point form (a line child) at 2825: the transforms, the walks, the statuses, and
//! the results. The next pass (2906 to 2916) and the later steps call the same forms with the same marker fields (the
//! transforms and the walks of these calls are not measured). In `c8_over_defined_rectangle` the one-point form (a
//! point child) runs at 580 with a translation (tx 0xbf49a49fb20ba7a6, ty 0xbf5645d840728b3a) and at 591 with the
//! identity. Thus no test tells a plain marker compute from this path: the original takes this path for each marker.
//! Why the plain compute of the port agreed with the record of `c8_over_defined_rectangle` is not measured.
//!
//! # The positioned children
//!
//! The byte +32 of a `DCM2_split_child_data` is the positioned byte. Slot 186 of a marker sets it on its children
//! (`DCM2_split_child_data::set_positioned`, 0x9b0680), and `reset_positioned` (0x9b0690) of `reset_for_compute`
//! clears it. The walk goes from a node to a child or to the parent only through a positioned child, and slot 165 of
//! a renormalised d node (`DCM2_renormalise_d_node::positioned`, 0x3fe4d0) stops the walk at a d node whose marker is
//! positioned. Thus a later marker of the pass moves the subdiagrams of the markers before it.

use std::collections::BTreeSet;

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::System;
use super::compute::NOT_GEOMETRY_BITS;
use super::nodes::{Bond, DNode, GNode, VNode};
use super::resolve::RESOLVED;
use crate::branch::jbe;
use crate::compute::ComputeArgs;
use crate::construct::geometry::BondGeometry;
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::nodes_of;
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;
use crate::model::view::TransformSlots;

/// The internal status `UNDER_DEF` (13) that slot 186 of a marker writes over the status 11.
const UNDER_DEF: i32 = 13;
/// The type bits of the sets (types 7 thru 10) in `check_splitting_equivalents` (0x9b2a50): a member of a set is not
/// compared.
const SET_TYPE_BITS: u32 = 0x0400_0380;
/// The d node type 25 (`CURVE_LENGTH`).
const CURVE_LENGTH: i32 = 25;
/// The d node type 63, which the one-point form looks for on a parent line (a bond to a 2D pattern).
const PATTERN_BOND: i32 = 63;

/// Panic for a branch of the marker compute that no scenario takes.
fn not_ported(function: &str, address: u32) -> ! {
    panic!("{function} ({address:#x}) of the marker compute comes with task B.5")
}

/// The data of a walk: `DCM2_two_point_data` (constructor 0x26e640) or `DCM2_one_point_data` (constructor 0x26e590).
/// The two classes have the same hits with the fields at different offsets.
///
/// The constructors also take the byte +33 and the vector +40: with the propagation clear (the argument `!a1`),
/// `DCM2_transform_2d::am_i_translation_only(E, &v)` (0xb1a480) of T with the relative resolution E (manager globals
/// +104) gives the byte, and v is the translation of T. Else the byte and v are 0.
#[derive(Clone, Copy, Debug)]
struct PointData {
    /// The transform (+72 of the two-point data, +56 of the one-point data)
    t: Transform2d,
    /// The node of the equivalence test of `g_hit` (+56 of the two-point data, +64 of the one-point data): a node
    /// that is equivalent to it stops the walk. The one-point marker gives null, and the two-point marker gives the
    /// node of a side that is not split.
    node: Option<Id<GNode>>,
    /// The byte +32: the byte +528 of the marker. With it, `propagate_along` (0x9b81d0) does not go through an angle.
    angles: bool,
    /// The t status (+64 of the two-point data, +72 of the one-point data) that `g_hit` gives to each node
    status: TStatus,
    /// The translation v (+40) if the byte +33 is set: `d_hit` then does not go through a d node that is
    /// translation invariant for v
    translation: Option<Vec2>,
}

/// The byte +33 and the vector +40 of the constructors of the point data (0x26e590 and 0x26e640): with `test` (the
/// propagation clear), `am_i_translation_only(E, &v)` of T. O(1).
fn translation_only(t: &Transform2d, test: bool, relative: f64) -> Option<Vec2> {
    (test && t.am_i_translation_only(relative)).then(|| Vec2::new(t.tx, t.ty))
}

impl<F: Application> System<F> {
    /// `true` if `g` is a split marker: a `DCM2_two_point_marker` or a `DCM2_one_point_marker`. O(log n).
    #[must_use]
    pub fn is_split_marker(&self, g: Id<GNode>) -> bool {
        self.split_nodes.markers.contains_key(&g) || self.split_nodes.one_point_markers.contains_key(&g)
    }

    /// `DCM2_split_marker_g_node::compute(args)` (slot 185, 0x9b0740): slot 368 (`position_subdiagram`) with the
    /// byte 1 (propagation) and the byte 2 (incremental) of the arguments, and no transform. The result is the result
    /// of slot 368. O(n + b) in the nodes and the bonds of the walk.
    ///
    /// # Panics
    ///
    /// Where [`Self::two_point_position_subdiagram`] or [`Self::one_point_position_subdiagram`] panics.
    pub fn split_marker_compute(&mut self, m: Id<GNode>, args: &ComputeArgs) -> bool {
        if self.split_nodes.one_point_markers.contains_key(&m) {
            return self.one_point_position_subdiagram(m, args.transform_propagation, args.incremental);
        }
        self.two_point_position_subdiagram(m, args.transform_propagation, args.incremental)
    }

    /// `DCM2_two_point_marker::position_subdiagram(a1, a2, null)` (slot 368, 0x9b4000), with `a1` the propagation and
    /// `a2` the incremental byte. O(n + b) in the nodes and the bonds of the walk.
    ///
    /// 1. The two sides. A split side (+568 for a, +569 for b) gives its child (+552 or +560) and the parent of the
    ///    child (slot 48). A side that is not split gives the end of the split d node (+544, the first bond for a and
    ///    the second bond for b) as the child and as the parent.
    /// 2. The status: the worse t status of the child a and its parent (the status 2 for a side a that is not split),
    ///    then of the child b, then of the parent b (only for a split side b).
    /// 3. `DCM2_gm_align(T, a, pa, b, pb, +528 != 1)` ([`Self::gm_align`]).
    /// 4. If T is not the identity (`am_i_identity` with E and Lg): a `DCM2_two_point_data(T, +528, node, !a1,
    ///    status)` walks from the child a if a is split, then from the child b if b is split, with one flag
    ///    (`point_walk`). The node of the data is the child b if b is not split, else the child a if a is not split,
    ///    else null.
    ///    After the walks, with `a2` and T not the identity to E and the incremental accuracy (the g2 globals +96), the
    ///    marker gets [`Self::mark_incremental`].
    /// 5. The s statuses of the split d node (+544) and of its partner (slot 162) are both 0 or both not 0. Else a
    ///    `DCM2_non_algebraic_data` walks.
    /// 6. The result: the alignment of the second pair, and `check_splitting_equivalents` of a and then of b.
    /// 7. Slot 186 ([`Self::marker_restore_graph`]).
    ///
    /// Measured with `gdb` in `x2_comsol_polygon` (step 538): each marker has two split children, T is not the
    /// identity, the two statuses are 11, and the result is 1. Measured with `gdb` in `gen_2915_30`, `gen_9454_30`,
    /// and `gen_8213_30` (a side b that is not split), and in `gen_11295_30`, `gen_11367_30`, and `gen_18588_30` (a
    /// side a that is not split): the transforms, the walk hits, and the results agree to the bit. The equivalence
    /// test of the data stops the walk at the node of the side that is not split.
    ///
    /// # Panics
    ///
    /// For two sides that are not split (no scenario measures it), the
    /// non-algebraic walks, and where [`Self::gm_align`] and the walk panic (task B.5).
    pub fn two_point_position_subdiagram(&mut self, m: Id<GNode>, a1: bool, a2: bool) -> bool {
        let marker = self.split_nodes.markers[&m];
        if !marker.split_a && !marker.split_b {
            not_ported(
                "a two-point marker with two sides that are not split in position_subdiagram",
                0x9b_4000,
            );
        }
        let parent = |s: &Self, c: Id<GNode>| {
            s.split_parent(c)
                .expect("a split child of a marker has its parent (slot 48)")
        };
        let (end_a, end_b) = self.split_d_ends(marker.split);
        let (a, pa, status) = if marker.split_a {
            let (a, pa) = (marker.a, parent(self, marker.a));
            (a, pa, self.t_status(a).worse(self.t_status(pa)))
        } else {
            (end_a, end_a, self.t_status(end_a).worse(TStatus::Exact))
        };
        let (b, pb, status) = if marker.split_b {
            let (b, pb) = (marker.b, parent(self, marker.b));
            (b, pb, self.t_status(pb).worse(self.t_status(b).worse(status)))
        } else {
            (end_b, end_b, self.t_status(end_b).worse(status))
        };
        let node = if !marker.split_b {
            Some(b)
        } else if !marker.split_a {
            Some(a)
        } else {
            None
        };
        let angles = self.marker_byte_528(marker.kind);
        let (t, aligned) = self.gm_align(a, pa, Some((b, pb)), !angles);
        let (relative, accuracy) = (self.globals.resolutions.relative, self.globals.linear_accuracy);
        if aligned && !t.am_i_identity(relative, accuracy) {
            let data = PointData {
                t,
                node,
                angles,
                status,
                translation: translation_only(&t, !a1, relative),
            };
            let mut walked = BTreeSet::new();
            if marker.split_a {
                self.point_walk(&data, a, None, &mut walked);
            }
            if marker.split_b {
                self.point_walk(&data, b, None, &mut walked);
            }
            if a2 && !t.am_i_identity(relative, self.globals.incremental_accuracy) {
                self.mark_incremental(m);
            }
        }
        let partner = self.split_nodes.renormalised[&marker.split].partner;
        let (split, other) = (self.d_status(marker.split), self.d_status(partner));
        if (split == 0) != (other == 0) {
            not_ported(
                "DCM2_non_algebraic_data in DCM2_two_point_marker::position_subdiagram",
                0x26_f2c0,
            );
        }
        let result = aligned && self.check_splitting_equivalents(a, pa) && self.check_splitting_equivalents(b, pb);
        self.marker_restore_graph(m);
        result
    }

    /// `DCM2_one_point_marker::position_subdiagram(a1, a2, null)` (slot 368, 0x9b3710), with `a1` the propagation and
    /// `a2` the incremental byte. O(n + b) in the nodes and the bonds of the walk.
    ///
    /// 1. The status: the worse t status of the child (+544) and its parent.
    /// 2. A parent line with a bond of the type 63 looks for the master of a 2D pattern. Else
    ///    `DCM2_gm_align(T, child, parent, null, null, true)` ([`Self::gm_align`]).
    /// 3. Two lines of which one gives `angle_only` (slot 113) move the base point of a copy of the child
    ///    (`one_point_line_base_shift`).
    /// 4. A `DCM2_one_point_data(T, +528, null, !a1, status)` walks from the child (`point_walk`), also for the
    ///    identity.
    /// 5. With `a2` and T not the identity to E and the incremental accuracy, the marker gets
    ///    [`Self::mark_incremental`].
    /// 6. The result: `check_splitting_equivalents` of the child. Then slot 186 ([`Self::marker_restore_graph`]).
    ///
    /// Measured with `gdb`: a line child in `x2_comsol_polygon` (step 538, the abort count 2825) and a point child in
    /// `c8_over_defined_rectangle` (580 and 591).
    ///
    /// # Panics
    ///
    /// For the pattern path, and where [`Self::gm_align`] and the walk panic
    /// (task B.5).
    pub fn one_point_position_subdiagram(&mut self, m: Id<GNode>, a1: bool, a2: bool) -> bool {
        let marker = self.split_nodes.one_point_markers[&m];
        let child = marker.child;
        let parent = self
            .split_parent(child)
            .expect("the child of a one-point marker has its parent (slot 48)");
        let status = self.t_status(child).worse(self.t_status(parent));
        if self.geometry(parent).kind == GeometryKind::LINE
            && nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[parent].bonds)
                .into_iter()
                .any(|h| self.d_nodes[self.bonds[h].d_node].kind.0 == PATTERN_BOND)
        {
            not_ported(
                "the 2D pattern master of DCM2_one_point_marker::position_subdiagram",
                0x9b_3990,
            );
        }
        let (mut t, _) = self.gm_align(child, parent, None, true);
        let lines = self.geometry(child).kind == GeometryKind::LINE && self.geometry(parent).kind == GeometryKind::LINE;
        if lines && (self.angle_only(child) || self.angle_only(parent)) {
            self.one_point_line_base_shift(child, &mut t);
        }
        let (relative, accuracy) = (self.globals.resolutions.relative, self.globals.incremental_accuracy);
        let identity = t.am_i_identity(relative, accuracy);
        let angles = self.marker_byte_528(marker.kind);
        let data = PointData {
            t,
            node: None,
            angles,
            status,
            translation: translation_only(&t, !a1, relative),
        };
        self.point_walk(&data, child, None, &mut BTreeSet::new());
        if !identity && a2 {
            self.mark_incremental(m);
        }
        let result = self.check_splitting_equivalents(child, parent);
        self.marker_restore_graph(m);
        result
    }

    /// The line base point step of `DCM2_one_point_marker::position_subdiagram` (0x9b3710, decompiled lines 104 thru
    /// 126) for two lines of which one is `angle_only` (slot 113). O(1).
    ///
    /// 1. The translation of T becomes zero: the original writes 16 zero bytes at T +40 (tx and ty) before the copy
    ///    (`movups [rbp+var_288], xmm0` at 0x9b3886, with T at var_2B0). Only the rotation of `DCM2_gm_align` stays.
    /// 2. A `DCM2_copy_geometry` C of the geometry of the child (a temporary node of the port with
    ///    [`Geometry::copy_of`]).
    /// 3. b1 is `DCM2_copy_geometry::line_base_point(true)` of C (the base point of the original with the transform of
    ///    the state), moved by T (`apply` with the relative resolution of the parent).
    /// 4. `DCM2_geometry::reset_transform(false)` of C ([`Self::reset_transform`]). In a state with the status slot
    ///    1 or 2 (`CSWTCH_267` gives 1 for the states 2, 5, 6, 12, and 13, and the states 7 thru 9),
    ///    `DCM2_gm_jiggle(C, 1.0, 1.0, true, false)` ([`Self::gm_jiggle`]).
    /// 5. b2 is the base point of C again. T gets the translation b2 − b1, and C goes.
    ///
    /// Measured with `gdb` in `gen_1714_30` (COMSOL profile, the second marker walk): T has tx = 0 and ty = 0 at the
    /// `apply` of step 3, and the result tx is 0.00035831244247508387, the bits of b2.x − b1.x with no gm_align
    /// translation.
    ///
    /// [`Geometry::copy_of`]: super::nodes::Geometry::copy_of
    fn one_point_line_base_shift(&mut self, child: Id<GNode>, t: &mut Transform2d) {
        let view = self.bond_globals().view;
        let relative = self.globals.resolutions.relative;
        t.tx = 0.0;
        t.ty = 0.0;
        let id = self.g_nodes[child].geometry;
        let copy = super::nodes::Geometry::copy_of(&self.geometries[id], id);
        let bonds = self.bond_lists.insert(crate::model::list::NodeList::new());
        // The copy geometry has no s node, thus it takes no handle.
        let c = self.insert_temporary_g_node(copy, bonds);
        let before = t.apply_with_tolerance(self.bond_geometry(c).line_base_point(&view), relative);
        self.reset_transform(c, false);
        if super::edit::status_slot(self.globals.apply_state.0) != 0 {
            self.gm_jiggle(c, 1.0, 1.0, true, false);
        }
        let view = self.bond_globals().view;
        let after = self.bond_geometry(c).line_base_point(&view);
        t.then_translate(after - before);
        self.erase_plain_g_node(c);
    }

    /// The byte +528 of a marker: the constructor of `DCM2_marker_g_node` (0x6af890) writes the `bool` argument, and
    /// the constructor of the marker writes the same argument into the dword +532. After the constructor, the line
    /// set object writes 2 into the dword +532 (`split_off_two_point`, 0x9c1cf0, decompiled line 218). The argument is
    /// `translation_only` (slot 2) of the object, which is `true` for the line set object. Thus the dword 2 gives the
    /// byte 1. O(1).
    ///
    /// # Panics
    ///
    /// For a dword +532 that is not 0, 1, or 2.
    fn marker_byte_528(&self, kind: i32) -> bool {
        let _ = self;
        match kind {
            0 => false,
            1 | 2 => true,
            _ => not_ported("a marker with the dword +532 that is not 0, 1, or 2", 0x6a_f890),
        }
    }

    /// `DCM2_g_node::angle_only()` (slot 113): `true` for an angular child (0x35c7c0 gives 1), and for a split child
    /// whose parent has a position-only partner. O(d) in the depth of the split.
    ///
    /// The base function (0x5f59d0) gives 0 if g +112 is null. Else it asks the split child data of +112, and
    /// `DCM2_split_child_data::angle_only` (0x9aeed0) gives slot 59 (`position_only_partner`, +472) of the parent, not
    /// null. [`Self::position_only_partner`] of a split child is that of its parent, thus one call gives the two cases.
    /// A position child has the base slot 113 and no split child data, thus it gives `false`, although its slot 59 is
    /// its parent.
    pub(crate) fn angle_only(&self, g: Id<GNode>) -> bool {
        self.g_nodes[g].position.is_none() && self.position_only_partner(g).is_some()
    }

    /// `DCM2_gm_align(T, a, pa, b, pb, rotate)` (0x5c7260) from the identity: the transform T that moves `a` onto
    /// `pa`, and `b` onto `pb` if `other` is given. The second result is `true` if T moves `b` onto `pb` to the
    /// linear resolution, and `true` with no second pair. The tolerances are the resolutions of the manager globals
    /// (+88, +96, +104). O(1).
    ///
    /// - Two pairs of points (`two_pairs_points`, 0xb20190, and `two_pairs_of_points`, 0xb1f670): with `rotate` and
    ///   the two distances more than the linear resolution, a rotation about `a` (`then_rotate`, 0xb199c0) by the
    ///   angle from `a − b` to `pa − pb`. Then the translation `pa − a`.
    /// - A pair of lines and a pair of points (`lines_and_points`, 0xb207c0 and 0xb1fde0): with `rotate`, a rotation
    ///   about `b` by the angle from the direction of `a` to the direction of `pa`. Then the translation of the base
    ///   point of `a` onto the line `pa` along its normal, and of `b` along the direction of `pa`.
    /// - A pair of points and a pair of lines (`points_and_lines`, 0xb20290, which does not call 0xb1f830): with
    ///   `rotate`, a rotation about `a` by the angle from the direction of `b` to the direction of `pb`. Then the
    ///   translation `pa − a`. The test: T moves the base point of `b` to a distance from the line `pb` (the absolute
    ///   cross product with the direction of `pb`) that is less than the linear resolution. Measured with `gdb` (the
    ///   transforms of all calls agree to the bit) in `gen_1961_30`, `cad_17654_30`, and `cad_3348_30`, each time with
    ///   `rotate`. With no rotation, only the translation: measured with `gdb` in `gen_2915_30`, `gen_9454_30`, and
    ///   `gen_8213_30` (the markers with the dword +532 = 1 and a side b that is not split).
    /// - One pair of points (`one_pair_points`, 0xb20110): the translation `pa − a`.
    /// - One pair of lines (`one_pair_lines`, 0xb204b0 and 0xb1f900): with `rotate`, a rotation about the base point of
    ///   `a`. Then the translation of that base point onto the line `pa` along its normal.
    /// - An ellipse, a spline, or a conic `a` (the cases 3, 5, and 6): the parallel, the concentric, and the equal
    ///   radii of an ellipse (`align_curves`).
    ///
    /// # Panics
    ///
    /// For the types 4, 7 to 10, and 18 to 21 (the parametric curves, the sets, and the copies, task B.5).
    #[must_use]
    pub fn gm_align(
        &self,
        a: Id<GNode>,
        pa: Id<GNode>,
        other: Option<(Id<GNode>, Id<GNode>)>,
        rotate: bool,
    ) -> (Transform2d, bool) {
        // The sets (the types 7 to 10) have no cached value: `any_sets` reads only their transforms. The result of
        // `DCM2_gm_align` is 1 for a set, whatever `any_sets` gives.
        let kind = self.geometry(a).kind;
        if matches!(kind.0, 7..=10) {
            let slots = |g: Id<GNode>| self.geometry(g).slots;
            return (self.gm_align_sets(kind, &slots(a), &slots(pa), rotate), true);
        }
        let (ga, gpa) = (self.bond_geometry(a), self.bond_geometry(pa));
        let pair = other.map(|(b, pb)| (self.bond_geometry(b), self.bond_geometry(pb)));
        self.gm_align_geometries(&ga, &gpa, pair.as_ref().map(|(b, pb)| (b, pb)), rotate)
    }

    /// `gm_aligner_wrapper::any_sets(T, a, pa, rotate)` (0xb20930) from the identity for a set `a` (the types 7 to 10):
    /// `DCM2_transform_helpers::calc_rigid_delta(T, rotate, offset, E, A, L, a, pa)` (0xb2b210), with the offset flag
    /// set only for the type 7, and E, A, and L the tolerances +104, +96, and +88 of the globals of `a`. O(1).
    ///
    /// 1. Ta and Tp are the transforms of `a` and `pa` in the present state (`DCM2_geometry::transform`, 0x5b4480).
    /// 2. The angle is `rotation(Tp, E) − rotation(Ta, E)` (`rotation`, 0xb1a6d0: 0.0 if E is more than |c| and
    ///    |s|, else `atan2(s, c)`). With the offset flag, the offset change is the offset 1 of Tp minus that of Ta.
    /// 3. With no `rotate`, an angle or an offset change whose absolute value is more than A gives T with no change.
    /// 4. Else `then_rotate(angle, L, A, E)` (0xb19bc0), and with the offset flag `then_offset_1(change, E)`
    ///    (0xb18ac0).
    /// 5. A copy of `a` (`DCM2_copy_geometry`) gets T (`DCM2_gm_transform`, slot 38). T then gets the translation of
    ///    Tp minus the translation of the transform of the copy.
    ///
    /// Measured with `gdb` in the wide model 6973: T agrees to the bit, and the walk goes from the set g node into its
    /// member list (`DCM2_set_g_node::all_connected`, refer to [`Self::point_walk`]). The order of the lists after
    /// the next reset (the wide model 5349) comes from `restore_set_members` (refer to
    /// [`Self::restore_members_of_set`]).
    ///
    /// `kind` is the type of `a`, and `a` and `pa` are the transform slots of the two geometries: the copy of a body
    /// freedom (`DCM2_body_freedom::align`, 0x53fb70) has no node.
    pub(crate) fn gm_align_sets(
        &self,
        kind: GeometryKind,
        a: &TransformSlots,
        pa: &TransformSlots,
        rotate: bool,
    ) -> Transform2d {
        let view = self.bond_globals().view;
        let r = self.globals.resolutions;
        let read = |slots: &TransformSlots| slots.read(view.state, view.angular, view.epsilon);
        let rotation = |t: &Transform2d| {
            if r.relative > t.s.abs() && r.relative > t.c.abs() {
                0.0
            } else {
                d3u::maths::atan2(t.s, t.c)
            }
        };
        let (ta, tp) = (read(a), read(pa));
        let offset = kind.0 == 7;
        let angle = rotation(&tp) - rotation(&ta);
        let change = tp.offset_1 - ta.offset_1;
        let mut t = Transform2d::IDENTITY;
        if !rotate && (angle.abs() > r.angular || (offset && change.abs() > r.angular)) {
            return t;
        }
        t.then_rotate_angle(angle, r.linear, r.angular, r.relative);
        if offset {
            crate::construct::circle_centre::then_offset_1(&mut t, change);
        }
        let mut copy = *a;
        copy.apply(view.state, &t, false, view.angular, view.epsilon, view.renorm);
        let moved = copy.read(view.state, view.angular, view.epsilon);
        t.then_translate(tp.translation() - moved.translation());
        t
    }

    /// [`Self::gm_align`] with the geometries: `DCM2_gm_align(T, a, pa, b, pb, rotate)` (0x5c7260) from the identity.
    /// The callers with a copy geometry (`DCM2_body_freedom::align`, 0x53fb70) give the copies here. O(1).
    ///
    /// # Panics
    ///
    /// As [`Self::gm_align`].
    #[must_use]
    pub fn gm_align_geometries(
        &self,
        ga: &BondGeometry,
        gpa: &BondGeometry,
        other: Option<(&BondGeometry, &BondGeometry)>,
        rotate: bool,
    ) -> (Transform2d, bool) {
        let view = self.bond_globals().view;
        let r = self.globals.resolutions;
        let mut t = Transform2d::IDENTITY;
        let pair_kind = other.map(|(b, _)| b.kind.class_alias());
        // The switch on the type of `a` (+24): the types 0, 2, and 12 take the point helpers with the value (slot 169,
        // the centre of a circle). Slot 3 of `b` selects the helper of the pair: for a point `a`, a type that is not 0
        // takes `points_and_lines`, and for a line `a`, a type that is not 1 takes `lines_and_points`.
        let family = match ga.kind.0 {
            0 | 2 | 12 => GeometryKind::POINT,
            1 => GeometryKind::LINE,
            3 | 5 | 6 => return self.align_curves(ga, gpa, rotate),
            4 | 7..=10 | 18..=21 => not_ported(
                &format!(
                    "DCM2_gm_align of the type {} (the concentric, parallel, and set helpers)",
                    ga.kind
                ),
                0x5c_7260,
            ),
            _ => return (t, true),
        };
        let pair_kind = pair_kind.map(|k| match (family, k) {
            (GeometryKind::POINT, GeometryKind::POINT) => GeometryKind::POINT,
            (GeometryKind::POINT, _) => GeometryKind::LINE,
            (_, GeometryKind::LINE) => GeometryKind::LINE,
            _ => GeometryKind::POINT,
        });
        match (family, pair_kind) {
            (GeometryKind::LINE, Some(GeometryKind::LINE)) => {
                let (gb, gpb) = other.expect("the second pair");
                let (t, aligned) = self.two_pairs_lines(ga, gpa, gb, gpb, rotate);
                (t, aligned)
            }
            (GeometryKind::POINT, None) => {
                let p = ga.value(&view);
                let q = gpa.value(&view);
                t.then_translate(q - p);
                (t, true)
            }
            (GeometryKind::POINT, Some(GeometryKind::POINT)) => {
                let (gb, gpb) = other.expect("the second pair");
                let p1 = ga.value(&view);
                let q1 = gpa.value(&view);
                let p2 = gb.value(&view);
                let q2 = gpb.value(&view);
                let (u, v) = (p1 - p2, q1 - q2);
                if rotate && u.length() > r.linear && !jbe(v.length(), r.linear) {
                    let (u, v) = (u.normalised(), v.normalised());
                    let dot = v.dot(u);
                    let cross = v.cross(u);
                    t.then_rotate_composed(p1, cross, dot, r.linear, r.angular, r.relative);
                }
                t.then_translate(q1 - p1);
                let moved = t.apply_with_tolerance(p2, r.relative);
                (t, r.linear > (moved - q2).length())
            }
            (GeometryKind::POINT, Some(GeometryKind::LINE)) => {
                let (gb, gpb) = other.expect("the second pair");
                let p = ga.value(&view);
                let q = gpa.value(&view);
                let db = gb.line_direction(&view, true, true);
                let dpb = gpb.line_direction(&view, true, true);
                if rotate {
                    let dot = dpb.dot(db);
                    let cross = dpb.cross(db);
                    t.then_rotate_composed(p, cross, dot, r.linear, r.angular, r.relative);
                }
                t.then_translate(q - p);
                let base = t.apply_with_tolerance(gb.line_base_point(&view), r.relative);
                let offset = (base - gpb.line_base_point(&view)).cross(dpb);
                (t, r.linear > offset.abs())
            }
            (GeometryKind::LINE, None) => {
                let gp = gpa;
                let da = ga.line_direction(&view, true, true);
                let p = ga.line_base_point(&view);
                let dp = gp.line_direction(&view, true, true);
                let q = gp.line_base_point(&view);
                if rotate {
                    let dot = dp.dot(da);
                    let cross = dp.cross(da);
                    t.then_rotate_composed(p, cross, dot, r.linear, r.angular, r.relative);
                }
                let normal = Vec2::new(dp.y, -dp.x);
                let k = (q - p).dot(normal);
                t.then_translate(normal * k);
                (t, true)
            }
            (GeometryKind::LINE, Some(GeometryKind::POINT)) => {
                let (gb, gpb) = other.expect("the second pair");
                let gp = gpa;
                let da = ga.line_direction(&view, true, true);
                let mut p = ga.line_base_point(&view);
                let dp = gp.line_direction(&view, true, true);
                let q = gp.line_base_point(&view);
                let p2 = gb.value(&view);
                let q2 = gpb.value(&view);
                if rotate {
                    let dot = dp.dot(da);
                    let cross = dp.cross(da);
                    t.then_rotate_composed(p2, cross, dot, r.linear, r.angular, r.relative);
                    p = t.apply_with_tolerance(p, r.relative);
                }
                let normal = Vec2::new(dp.y, -dp.x);
                let k = (q - p).cross(dp);
                let mut shift = normal * k;
                let k2 = (q2 - p2).dot(dp);
                shift = shift + dp * k2;
                t.then_translate(shift);
                let moved = t.apply_with_tolerance(p2, r.relative);
                (t, r.linear > (moved - q2).length())
            }
            _ => unreachable!("the family of a and of the pair is a point or a line"),
        }
    }

    /// The cases 3 thru 6 of `DCM2_gm_align(T, a, pa, b, pb, rotate)` (0x5c7260, the label 4) for an ellipse, a spline,
    /// or a conic `a`, from the identity. The second pair has no effect. O(1).
    ///
    /// 1. With `rotate`: `DCM2_t_make_parallel(a, pa, 1, T)` (0xb1ed50), and the result is `true`. Else the result is
    ///    A > |da × dpa| (`comisd` with `setnbe`), with dpa the direction of `pa` (slot 172 with `(true, true)`, read
    ///    first) and da the direction of `a`.
    /// 2. `DCM2_t_make_concentric(a, pa, T)` (0xb1f370): the translation `value(pa) − value(a)` (slot 169 with
    ///    `true`, `a` first).
    /// 3. Only for an ellipse `a` (the type 3): `DCM2_equal_radii(a, pa, L)` (0x5c0600) false gives the result
    ///    `false`: `false` if L ≤ |Ma − Mpa| (`comisd` with `jbe`, thus a NaN gives `false`), with M the major radius
    ///    (slot 57 with `true`). Else L > |ma − mpa| (`setnbe`) with m the minor radius (slot 58).
    ///
    /// # Panics
    ///
    /// For the panics of the slots of `pa`.
    fn align_curves(&self, ga: &BondGeometry, gpa: &BondGeometry, rotate: bool) -> (Transform2d, bool) {
        let view = self.bond_globals().view;
        let r = self.globals.resolutions;
        let mut t = Transform2d::IDENTITY;
        let mut aligned = true;
        if rotate {
            self.t_make_parallel_geometries(ga, gpa, crate::numeric::identity::ParallelMode::Root(1), &mut t);
        } else {
            let dpa = gpa.direction(&view);
            let da = ga.direction(&view);
            aligned = r.angular > da.cross(dpa).abs();
        }
        let p = ga.value(&view);
        let q = gpa.value(&view);
        t.then_translate(q - p);
        if ga.kind != GeometryKind::ELLIPSE {
            return (t, aligned);
        }
        let (major, other_major) = (
            ga.ellipse_major_radius(&view, true),
            gpa.ellipse_major_radius(&view, true),
        );
        let equal = !jbe(r.linear, (major - other_major).abs()) && {
            let (minor, other_minor) = (
                ga.ellipse_minor_radius(&view, true),
                gpa.ellipse_minor_radius(&view, true),
            );
            r.linear > (minor - other_minor).abs()
        };
        (t, aligned && equal)
    }

    /// `two_pairs_lines(T, a, pa, b, pb, tolerances, rotate)` of `DCM2_gm_align` (the wrapper 0xb20580 and the aligner
    /// 0xb1fa20) from the identity, for two pairs of lines. The second result is the test of the wrapper. O(1).
    ///
    /// Each line gives its direction (slot 52 with `(true, true)`) and its base point (slot 51 with `true`). Let k1
    /// be `da × db` and k2 be `dpa × dpb` (`D3U_vec2::operator*`).
    ///
    /// 1. With |k1| and |k2| more than the angular resolution A: x is the intersection of `a` and `b`, and y the
    ///    intersection of `pa` and `pb` (x = ba + da·(((bb − ba) × db) / k1)). With `rotate`, a rotation about x by
    ///    the angle from `da` to `dpa` (`then_rotate` with `dpa × da` and `dpa · da`). Then the translation y − x.
    /// 2. Else with `rotate` and |da × dpa| more than A: a rotation about the intersection of `a` and `pa`.
    /// 3. Else the translation of the base point of `a` onto `pa` along the normal (dpa.y, −dpa.x) of `pa`.
    ///
    /// The wrapper ignores the result of the aligner. T moves the base point of `b` (`apply` with the relative
    /// resolution) and turns its direction (the packed product of 0xb20680: (s·y) + (c·x) and (c·y) + (−(s·x))). The
    /// result is `true` if the turned direction × dpb is less than A, and (the moved base − bpb) × the turned
    /// direction is less than the linear resolution L.
    fn two_pairs_lines(
        &self,
        a: &BondGeometry,
        pa: &BondGeometry,
        b: &BondGeometry,
        pb: &BondGeometry,
        rotate: bool,
    ) -> (Transform2d, bool) {
        let view = self.bond_globals().view;
        let r = self.globals.resolutions;
        let mut t = Transform2d::IDENTITY;
        let line = |geometry: &BondGeometry| {
            (
                geometry.line_direction(&view, true, true),
                geometry.line_base_point(&view),
            )
        };
        let ((da, ba), (dpa, bpa), (db, bb), (dpb, bpb)) = (line(a), line(pa), line(b), line(pb));
        let k1 = da.cross(db);
        let k2 = dpa.cross(dpb);
        if k1.abs() > r.angular && k2.abs() > r.angular {
            let x = ba + da * ((bb - ba).cross(db) / k1);
            let y = bpa + dpa * ((bpb - bpa).cross(dpb) / k2);
            if rotate {
                t.then_rotate_composed(x, dpa.cross(da), dpa.dot(da), r.linear, r.angular, r.relative);
            }
            t.then_translate(y - x);
        } else {
            let k = da.cross(dpa);
            if rotate && k.abs() > r.angular {
                let x = ba + da * ((bpa - ba).cross(dpa) / k);
                t.then_rotate_composed(x, dpa.cross(da), dpa.dot(da), r.linear, r.angular, r.relative);
            } else {
                let normal = Vec2::new(dpa.y, -dpa.x);
                t.then_translate(normal * (bpa - ba).cross(dpa));
            }
        }
        let moved = t.apply_with_tolerance(bb, r.relative);
        let turned = Vec2::new((t.s * db.y) + (t.c * db.x), (t.c * db.y) + (-(t.s * db.x)));
        let aligned = r.angular > turned.cross(dpb).abs() && r.linear > (moved - bpb).cross(turned).abs();
        (t, aligned)
    }

    /// `DCM2_g_node_util::all_connected(g, data, …)` (0x60cc00) with a point data: the walk of
    /// `DCM2_depth_first_recursive_search::next(g, arriving)` (0x26b490) and `DCM2_g_node_data::all_connected`
    /// (0x5df9b0). The set `walked` holds the nodes with the flag of the data. O(n + b) in the nodes and the bonds of
    /// the walk.
    ///
    /// A node with the flag stops the walk. Else the node gets the flag and `g_hit` ([`Self::point_g_hit`]). With
    /// `true`, the walk continues:
    ///
    /// 1. `all_con_hn` (0x5df770): each bond from the head, except the arriving bond, with `d_hit`
    ///    ([`Self::point_d_hit`]) to the node of the other bond.
    /// 2. Each child (`child(i)` from the index 0) that is positioned (`child_hit`, the slot 11 of the data, gives
    ///    slot 254 of the child).
    /// 3. The parent, if the node is positioned (`parent_hit`, slot 10).
    /// 4. `all_con_hr` (0x5df600): `r_hit` (0x269af0) only reads. The renormalised bonds (`renormalised_bond_hit`,
    ///    0x269b10), the renormalise r nodes (`renormalised_radius_hit`, 0x269b00), the position-only partner (slot
    ///    13), and the computing object (slot 14) give 0.
    ///
    /// A node that is not a geometry (a star g node, the type 15) takes the same steps: its slots 36 (0x2834a0), 94,
    /// and 236 are the base functions, and slot 236 does not transform it (the type bits 0xA703800).
    ///
    /// # Panics
    ///
    /// For an internal equal dimension and a curve length on one node (task B.5). A d node internal to a set gives no
    /// `d_hit` ([`Self::all_con_hn_skips`]).
    fn point_walk(
        &mut self,
        data: &PointData,
        g: Id<GNode>,
        arriving: Option<Id<Bond>>,
        walked: &mut BTreeSet<Id<GNode>>,
    ) {
        if !walked.insert(g) {
            return;
        }
        if !self.point_g_hit(data, g) {
            return;
        }
        // `DCM2_set_g_node::all_connected` (slot 36, 0x269640) of a set g node: slot 19 of the point data (0x269ae0)
        // gives `true` for the member list, thus each member from the head goes to the walk with no caller node. The
        // walk does not read the bonds of the set. Then the split children and the split parent, as below. Measured
        // with `gdb` in the wide model 6973: the hits of `DCM2_one_point_data::g_hit` go from the set g node to its
        // members with no `d_hit` between them.
        let members = if self.is_app_set(g) {
            Some(self.set_members(g))
        } else {
            None
        };
        for &m in members.iter().flatten() {
            self.point_walk(data, m, None, walked);
        }
        let bonds = if members.is_some() {
            Vec::new()
        } else {
            nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds)
        };
        for h in bonds {
            if Some(h) == arriving {
                continue;
            }
            let d = self.bonds[h].d_node;
            // The original tests slot 262 (`internal_to_set`) only for a d node with no cf node (+128): the walk goes
            // to the other members through the set (`my_set`, below).
            let variable = self.v_variable_g(VNode::D(d)).is_some();
            if self.all_con_hn_skips(g, d, variable) {
                continue;
            }
            if !self.point_d_hit(data, h) {
                continue;
            }
            let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
            let partner = self.bonds[pair].g_node;
            if partner != g {
                self.point_walk(data, partner, Some(pair), walked);
            } else if self.d_nodes[d].kind.0 == CURVE_LENGTH {
                not_ported("all_con_hn of a curve length on one node", 0x5d_f770);
            }
            // The cf node (+128) of a d node with a variable: `v_hit` of a point data (0x269dd0, 0x269e20) needs slot
            // 309 (`variable_g`) of the node of the cf node to be null. That node is a variable g node, and its slot
            // 309 (0x287b90) gives the node itself. Thus `v_hit` gives `false`, and the walk does not go to it. The
            // original then skips the equal dimension step below, which has no effect in the port.
            //
            // An internal equal dimension takes the walk to its equal size (slot 77) with its hes node (slot 76).
            // `DCM2_equal_size::all_connected` (0x269950) then stops in `second_visit` (0x269860): a flagged equal
            // size stops, and else `hes_hit` gives 0, because `DCM2_equal_size::equal_derivative` (slot 374,
            // 0x489cf0) gives 0. The port makes an equal size only for an EQUAL_DISTANCE, thus the step has no
            // effect. Measured with `gdb` in `x2_comsol_polygon` (step 538, the abort counts 2821 to 2831).
        }
        let children = self.split_nodes.children.get(&g).cloned().unwrap_or_default();
        for c in children {
            if self.split_nodes.positioned.contains(&c) {
                self.point_walk(data, c, None, walked);
            }
        }
        if let Some(parent) = self.split_parent(g)
            && self.split_nodes.positioned.contains(&g)
        {
            self.point_walk(data, parent, None, walked);
        }
        // The set of a member (`my_set`): slot 9 of the one-point and of the two-point data (0x269ae0) gives `true`.
        // Measured with `gdb` in the wide model of the seed 16416: the walk from the split child of a member of a rigid
        // set goes to the set, and then to the other members.
        if let Some(set) = self.my_set(g) {
            self.point_walk(data, set, None, walked);
        }
        // `all_con_hr` (0x5df600) of an r node with a variable (+128): `v_hit` of a point data (0x269dd0, 0x269e20)
        // with the cf node of the variable (`cf_of_variable_v`) needs slot 309 (`variable_g`) of the owner of the cf
        // list to be null. That owner is the variable g node, and its slot 309 gives the node itself, thus `v_hit`
        // gives `false`. Slot 77 (`equal_size`) of each r node class is the base `DCM2_v_node::equal_size`
        // (0x287490, the vtables 0xe0fa80, 0xe0fff8, 0xe11670, and 0xe110f8), thus no equal size follows. The step
        // has no effect.
    }

    /// `DCM2_two_point_data::g_hit(g)` (0x26b750) and `DCM2_one_point_data::g_hit(g)` (0x26b6b0). The result is `true`
    /// if the walk continues through the node. O(1).
    ///
    /// A node with the status 11 (the pass did not compute it), an unmovable node (slot 94), and a node that is
    /// equivalent to the node of the data (`DCM2_g_node::equivalent`, [`Self::equivalent`]) give `false`. Else the
    /// node gets T (slot 236, `transform_geometry(T, true)`) and the worse t status of the data, if it is not in a
    /// set.
    fn point_g_hit(&mut self, data: &PointData, g: Id<GNode>) -> bool {
        if self.s_status(g) == RESOLVED || self.unmovable(g) {
            return false;
        }
        if data.node.is_some_and(|n| self.equivalent(g, n)) {
            return false;
        }

        if self.my_set(g).is_none() {
            self.transform_geometry_rigid(g, &data.t);
            self.set_worst_t_status(g, data.status);
        }
        true
    }

    /// `DCM2_g_node::transform_geometry(T, true)` (slot 236, 0x591660): geometry slot 38 (`apply_transform(T, true)`)
    /// if the type bit has no bit of 0xA703800. In the state 4 the rigid concatenation also gets T. O(1), or O(m) for a
    /// set with m members.
    ///
    /// A set g node has its own slot 236 (`DCM2_set_g_node::transform_geometry`, 0x963590): slot 236 of each member
    /// with the same argument, from the head of the member list, then the base function on the set.
    pub(crate) fn transform_geometry_rigid(&mut self, g: Id<GNode>, t: &Transform2d) {
        if self.is_app_set(g) {
            for m in self.set_members(g) {
                self.transform_geometry_rigid(m, t);
            }
        }
        if self.geometry(g).type_bit & NOT_GEOMETRY_BITS != 0 {
            return;
        }
        self.stop_at_relative_transform_geometry_slot(g, 38);
        let view = self.bond_globals().view;
        self.geometry_mut(g)
            .slots
            .apply(view.state, t, true, view.angular, view.epsilon, view.renorm);
    }

    /// `DCM2_two_point_data::d_hit(h)` (0x26a8b0) and `DCM2_one_point_data::d_hit(h)` (0x26a7b0). The result is `true`
    /// if the walk goes to the node of the other bond. O(1).
    ///
    /// 1. Two passive bonds (+52) give `false`.
    /// 2. With no t node: the types 46 and 66 and a non-rigid bond (0x40b3b0) give `false`.
    /// 3. `propagate_along(d, +32)` ([`Self::split_propagate_along`]) must be `true`, and slot 165 of the d node
    ///    ([`Self::d_positioned`]) must be `false`.
    /// 4. With the byte +33 (translation only), the manager globals byte +19 clear, and the solving mode (+2432) 0,
    ///    the result is `true` only if the d node is not translation invariant for v
    ///    ([`Self::d_translation_invariant`]). Else the result is `true`.
    ///
    /// Measured with `gdb` in `x2_comsol_polygon` (step 538): an EQUAL_DISTANCE with two passive bonds gives 0, an
    /// angle with the byte +32 gives 0, and a renormalised d node of a positioned marker gives 0.
    ///
    /// # Panics
    ///
    /// For the t nodes and the manager globals byte +19 (task B.5).
    fn point_d_hit(&self, data: &PointData, h: Id<Bond>) -> bool {
        let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
        if self.bonds[h].passive && self.bonds[pair].passive {
            return false;
        }
        let d = self.bonds[h].d_node;
        if self.use_t_nodes(self.partition_of(self.bonds[h].g_node)) {
            not_ported("d_hit of a point data with t nodes", 0x26_a8b0);
        }
        if self.globals.use_best_code {
            not_ported("non_rigid_bond in d_hit with the manager globals byte +19", 0x40_b3b0);
        }
        if matches!(self.d_nodes[d].kind.0, 46 | 66) || self.non_rigid_bond(d) {
            return false;
        }
        if !self.split_propagate_along(d, data.angles) || self.d_positioned(d) {
            return false;
        }
        // The byte +19 is clear here (the test above).
        match data.translation {
            Some(v) if self.partitions[self.partition_of(self.bonds[h].g_node)].mode == 0 => {
                !self.d_translation_invariant(d, v)
            }
            _ => true,
        }
    }

    /// `DCM2_d_node::translation_invariant(v)` (0x408550): `true` if a translation by v does not change the
    /// constraint `d`. O(1).
    ///
    /// Only a d node with a line at an end (the g node of the first bond +120, or of its pair) can be invariant. An
    /// angle (slot 204, `angle(false)`) is invariant. Else d is the direction (slot 52, `line_direction(true, true)`)
    /// of the line of the second end (or of the first end if the second end is not a line), and the result is
    /// A > |d × n| (`D3U_vec2::operator*`, the cross product), with n the unit vector of v (`D3U_vec2::normalised`,
    /// which has the arithmetic of `D3U_normalise`) and A the angular resolution of the d node (+64, +96).
    ///
    /// Measured with `gdb` in the CAD models of the seeds 18784, 4218, 4105, 5232, 6269, 11397, and 11234: 81 calls
    /// for d nodes of the types 0, 2, and 6, and the sequence and the results agree with the port. Each result
    /// is 0, thus the path of an invariant d node is from reading only.
    fn d_translation_invariant(&self, d: Id<DNode>, v: Vec2) -> bool {
        let first = self.d_nodes[d].bonds[0];
        let pair = self.bonds[first]
            .pair
            .expect("a bond of a d node has the other bond (+64)");
        let (a, b) = (self.bonds[first].g_node, self.bonds[pair].g_node);
        let line = |g: Id<GNode>| self.geometry(g).kind == GeometryKind::LINE;
        if !line(a) && !line(b) {
            return false;
        }
        if self.slot_204_angle(d) {
            return true;
        }
        let g = if line(b) { b } else { a };
        let view = self.bond_globals().view;
        let direction = self.bond_geometry(g).line_direction(&view, true, true);
        self.globals.resolutions.angular > direction.cross(v.normalised()).abs()
    }

    /// Slot 165 (+1320) of a d node. `DCM2_renormalise_d_node::positioned` (0x3fe4d0) gives slot 254 of its marker
    /// (+328). Each other d node class has the shared function 0x3fe240, which gives 0. A `DCM2_directed_d_node`
    /// overrides only slot 166 (`directed`, 0x3fe3a0), not slot 165: `gdb` read the vtables of a directed d node, a
    /// directed support d node, and a plain d node in the `wide` model of the seed 17101, and slot 165 is 0x3fe240 in
    /// each. Thus the walk of a split marker goes through the distance of a directed distance. O(log n).
    fn d_positioned(&self, d: Id<DNode>) -> bool {
        self.split_nodes.renormalised.get(&d).is_some_and(|r| {
            let m = r
                .marker
                .expect("a renormalised d node of the walk has its marker (+328)");
            self.marker_positioned(m)
        })
    }

    /// Slot 254 (`positioned`) of a marker. `DCM2_two_point_marker::positioned` (0x9b0ae0) reads the child a if a is
    /// split, else the child b if b is split, else gives 0. `DCM2_one_point_marker::positioned` (0x9b0770) reads the
    /// child. The positioned byte of a child is the byte +32 of its split child data. O(log n).
    #[must_use]
    pub fn marker_positioned(&self, m: Id<GNode>) -> bool {
        let positioned = |g: Id<GNode>| self.split_nodes.positioned.contains(&g);
        if let Some(marker) = self.split_nodes.one_point_markers.get(&m) {
            return positioned(marker.child);
        }
        let marker = self.split_nodes.markers[&m];
        if marker.split_a {
            positioned(marker.a)
        } else {
            marker.split_b && positioned(marker.b)
        }
    }

    /// Slot 186 (`restore_graph`) of a marker: `DCM2_two_point_marker::restore_graph` (0x9b1b00) and
    /// `DCM2_one_point_marker::restore_graph` (0x9b19a0). Each split child of the marker gets `set_positioned`
    /// (slot 52, `DCM2_split_child_data::set_positioned`, 0x9b0680). Then a marker with the status 11 gets the status 13
    /// (slot 29). O(log n).
    pub fn marker_restore_graph(&mut self, m: Id<GNode>) {
        let children: Vec<Id<GNode>> = if let Some(marker) = self.split_nodes.one_point_markers.get(&m) {
            vec![marker.child]
        } else {
            let marker = self.split_nodes.markers[&m];
            [(marker.split_a, marker.a), (marker.split_b, marker.b)]
                .into_iter()
                .filter_map(|(split, c)| split.then_some(c))
                .collect()
        };
        self.split_nodes.positioned.extend(children);
        if self.s_status(m) == RESOLVED {
            self.set_g_status(m, UNDER_DEF);
        }
    }

    /// `reset_positioned` (slot 245) of a g node: `DCM2_split_child_data::reset_positioned` (0x9b0690) clears the
    /// positioned byte of a split child. A node with no split child data does not change. O(log n).
    pub fn reset_positioned(&mut self, g: Id<GNode>) {
        self.split_nodes.positioned.remove(&g);
    }

    /// `reset_positioned_splits` (slot 54) of a g node: [`Self::reset_positioned`] of the split nodes of a marker. The
    /// base function (0x277190) of the other g nodes has no body. O(log n).
    ///
    /// - `DCM2_one_point_marker::reset_positioned_splits` (0x9b4af0): slot 53 of the child (+544).
    /// - `DCM2_two_point_marker::reset_positioned_splits` (0x9b1a10): slot 53 of the node of the first bond of the split
    ///   d node (slot 377, +544), then of the node of its other bond (+64). A node that is not split has no positioned
    ///   byte, thus the slot does not change it.
    ///
    /// Without this step, a child keeps the positioned byte of an earlier compute. Then the walk of its marker in
    /// `lc_compute_flagged` (0x671790) goes on into the parent (`parent_hit`, 0x26c520) and moves the nodes of the
    /// parent with the noise of T.
    pub fn reset_positioned_splits(&mut self, g: Id<GNode>) {
        if let Some(marker) = self.split_nodes.one_point_markers.get(&g) {
            let child = marker.child;
            self.reset_positioned(child);
            return;
        }
        let Some(marker) = self.split_nodes.markers.get(&g) else {
            return;
        };
        let h1 = self.d_nodes[marker.split].bonds[0];
        let h2 = self.bonds[h1]
            .pair
            .expect("a bond of the split d node has the other bond (+64)");
        let (a, b) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        self.reset_positioned(a);
        self.reset_positioned(b);
    }

    /// `DCM2_g_node::check_splitting_equivalents(a1, marker)` (0x9b2a50) of the child `g` and its parent `a1`. The
    /// result is `false` if a node of the splitting equivalence class of `g` is not equivalent to the node of the class
    /// of `a1` with the same original (slot 62). O(n²) in the size of the classes.
    ///
    /// A node in a set gives `true`. `collect_splitting_equivalent` (0x9b2800) gives the two classes. The loop takes
    /// the node x from the top of the class of `g` and the node y from the top of the class of `a1`. If the originals
    /// are not the same, y goes back onto the top, and y becomes the first node from the top with the original of x,
    /// else the last node. If x and y have the same original, no status 11, and x is not a set member, they must be
    /// equivalent (`DCM2_geometries_equivalent`, [`Self::geometries_equivalent`]). The loop stops when a class is
    /// empty. The sequence of the marker (+320) is 0 in the measured paths, thus the walk takes each class member.
    #[must_use]
    pub fn check_splitting_equivalents(&self, g: Id<GNode>, a1: Id<GNode>) -> bool {
        if self.my_set(g).is_some() || self.my_set(a1).is_some() {
            return true;
        }
        let first = self.collect_splitting_equivalent(g);
        let mut second = std::collections::VecDeque::from(self.collect_splitting_equivalent(a1));
        for x in first {
            let Some(mut y) = second.pop_front() else {
                break;
            };
            let original = self.split_original(x);
            if self.split_original(y) != original {
                second.push_front(y);
                for (j, &z) in second.iter().enumerate() {
                    y = z;
                    if self.split_original(z) == original || j + 1 >= second.len() {
                        break;
                    }
                }
            }
            let compared = self.s_status(x) != RESOLVED
                && self.s_status(y) != RESOLVED
                && self.split_original(y) == original
                && self.geometry(x).type_bit & SET_TYPE_BITS == 0;
            if compared && !self.geometries_equivalent(x, y) {
                return false;
            }
        }
        true
    }

    /// `DCM2_geometries_equivalent(a, b)` (0x5c4240): the two geometries have the same class alias (slot 3) and are at
    /// the same place. Two points (alias 0): `L > |value(a) − value(b)|` (slot 169). Two lines (alias 1): `A >
    /// |direction(a) × direction(b)|` (slot 172 with `(true, true)`). L and A are the linear and the angular resolution
    /// of the manager globals (+88, +96). The alias 3 (an ellipse or a curve): `DCM2_geometry::identical(a, b, L, A,
    /// false)` (0x5c35e0). The other aliases give `false`. O(1).
    ///
    /// # Panics
    ///
    /// Where `DCM2_geometry::identical` panics: the curves of the alias 3 (task B.3).
    #[must_use]
    pub fn geometries_equivalent(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let alias = self.geometry(a).kind.class_alias();
        if self.geometry(b).kind.class_alias() != alias {
            return false;
        }
        let view = self.bond_globals().view;
        let r = self.globals.resolutions;
        match alias {
            GeometryKind::POINT => {
                let q = self.bond_geometry(b).value(&view);
                let p = self.bond_geometry(a).value(&view);
                r.linear > (p - q).length()
            }
            GeometryKind::LINE => {
                let e = self.bond_geometry(b).line_direction(&view, true, true);
                let d = self.bond_geometry(a).line_direction(&view, true, true);
                r.angular > d.cross(e).abs()
            }
            GeometryKind::ELLIPSE => crate::construct::identical::identical(
                &self.bond_geometry(a),
                &self.bond_geometry(b),
                r.linear,
                r.angular,
                false,
                &view,
            ),
            _ => false,
        }
    }
}

#[cfg(test)]
mod tests {
    use d3u::geom::Vec2;
    use dcm_types::AppPtr;

    use crate::compute::ComputeArgs;
    use crate::model::arena::Id;
    use crate::model::kinds::ConstraintKind;
    use crate::model::transform::Transform2d;
    use crate::system::System;
    use crate::system::nodes::GNode;
    use crate::system::split::{SplitFlags, SplitKind};
    use crate::system::split_off::tests::{split_square, square};
    use crate::system::split_one_point::tests::{bowtie, bowtie_split};
    use crate::system::test_app::{Shape, TestApp};

    /// The arguments of a normal compute with propagation.
    const ARGS: ComputeArgs = ComputeArgs {
        normal_pass: true,
        transform_propagation: true,
        incremental: false,
        status_only: false,
    };

    /// The position of a point in the present view.
    fn position(s: &System<TestApp>, g: Id<GNode>) -> Vec2 {
        let view = s.bond_globals().view;
        s.bond_geometry(g).value(&view)
    }

    /// A translation by (x, y).
    fn translation(x: f64, y: f64) -> Transform2d {
        let mut t = Transform2d::IDENTITY;
        t.then_translate(Vec2::new(x, y));
        t
    }

    /// A system with the shapes of `shapes` (the application pointers from 1) and no dimension, after
    /// `prepare_for_resolve`.
    fn free_shapes(shapes: &[Shape]) -> (System<TestApp>, Vec<Id<GNode>>) {
        let mut app = TestApp::default();
        app.shapes
            .extend(shapes.iter().enumerate().map(|(i, &shape)| (i + 1, shape)));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<Id<GNode>> = (1..=shapes.len())
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        let main = s.main;
        assert!(s.prepare(main, 6, false));
        assert!(s.prepare_for_resolve(main, &[]));
        (s, g)
    }

    /// The case 3 of `DCM2_gm_align`: with `rotate`, a rotation about the centre of `a` makes the two directions
    /// parallel, then the translation of the centres. Without `rotate`, only the translation, and the result tests the
    /// directions. Different radii give the result `false`.
    #[test]
    fn an_ellipse_is_turned_and_moved_onto_its_partner() {
        let (s, g) = free_shapes(&[
            Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 3.0, 1.0),
            Shape::Ellipse([2.0, 1.0], [0.0, 1.0], 3.0, 1.0),
            Shape::Ellipse([2.0, 1.0], [1.0, 0.0], 3.0, 2.0),
        ]);
        let (t, aligned) = s.gm_align(g[0], g[1], None, true);
        assert!(aligned);
        let moved = t.apply_with_tolerance(Vec2::new(1.0, 0.0), 0.0);
        assert!((moved - Vec2::new(2.0, 2.0)).length() < 1.0e-12, "{moved:?}");
        let (t, aligned) = s.gm_align(g[0], g[1], None, false);
        assert!(!aligned, "the directions are not parallel");
        assert_eq!(t, translation(2.0, 1.0));
        let (t, aligned) = s.gm_align(g[0], g[2], None, false);
        assert!(!aligned, "the minor radii are different");
        assert_eq!(t, translation(2.0, 1.0));
    }

    #[test]
    fn one_pair_of_lines_moves_the_base_point_onto_the_line_along_its_normal() {
        let (s, g) = free_shapes(&[Shape::Line([0.0, 0.0], [1.0, 0.0]), Shape::Line([5.0, 2.0], [1.0, 0.0])]);
        let (t, aligned) = s.gm_align(g[0], g[1], None, true);
        assert!(aligned);
        assert_eq!((t.c, t.s, t.tx, t.ty), (1.0, 0.0, 0.0, 2.0));
    }

    #[test]
    fn lines_and_points_turn_about_the_point_and_test_the_point_pair() {
        let shapes = [
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Line([0.0, 2.0], [0.0, 1.0]),
            Shape::Point([1.0, 0.0]),
            Shape::Point([0.0, 3.0]),
        ];
        let (s, g) = free_shapes(&shapes);
        let (t, aligned) = s.gm_align(g[0], g[1], Some((g[2], g[3])), false);
        // With no rotation, the line can not get onto the vertical line, and the point gets the shift along it.
        assert_eq!((t.c, t.s, t.tx, t.ty), (1.0, 0.0, 0.0, 3.0));
        assert!(!aligned);
        let (t, aligned) = s.gm_align(g[0], g[1], Some((g[2], g[3])), true);
        assert!(aligned, "{t:?}");
        assert!((t.apply(Vec2::new(1.0, 0.0)) - Vec2::new(0.0, 3.0)).length() < 1.0e-12);
        assert!(
            (t.c.abs() < 1.0e-12) && (t.s.abs() - 1.0).abs() < 1.0e-12,
            "a quarter turn: {t:?}"
        );
    }

    #[test]
    fn two_pairs_of_lines_move_the_intersection_and_test_the_second_pair() {
        // The lines a (y = 0) and b (x = 1) meet at (1, 0). The lines pa (x = 3) and pb (y = 2) meet at (3, 2).
        let shapes = [
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Line([3.0, 0.0], [0.0, 1.0]),
            Shape::Line([1.0, 0.0], [0.0, 1.0]),
            Shape::Line([0.0, 2.0], [1.0, 0.0]),
        ];
        let (s, g) = free_shapes(&shapes);
        let (t, aligned) = s.gm_align(g[0], g[1], Some((g[2], g[3])), true);
        assert!(aligned, "{t:?}");
        assert!(
            (t.apply(Vec2::new(1.0, 0.0)) - Vec2::new(3.0, 2.0)).length() < 1.0e-12,
            "{t:?}"
        );
        // With no rotation, the translation of the intersection does not put b onto pb.
        let (t, aligned) = s.gm_align(g[0], g[1], Some((g[2], g[3])), false);
        assert_eq!((t.c, t.s, t.tx, t.ty), (1.0, 0.0, 2.0, 2.0));
        assert!(!aligned);
        // Two parallel lines a and b: no intersection, and the rotation about the intersection of a and pa.
        let shapes = [
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Line([3.0, 0.0], [0.0, 1.0]),
            Shape::Line([0.0, 1.0], [1.0, 0.0]),
            Shape::Line([4.0, 0.0], [0.0, 1.0]),
        ];
        let (s, g) = free_shapes(&shapes);
        let (t, aligned) = s.gm_align(g[0], g[1], Some((g[2], g[3])), true);
        assert!(
            (t.apply(Vec2::new(3.0, 0.0)) - Vec2::new(3.0, 0.0)).length() < 1.0e-12,
            "{t:?}"
        );
        assert!((t.s.abs() - 1.0).abs() < 1.0e-12, "a quarter turn: {t:?}");
        // The line b (y = 1) turns onto x = 2, not onto pb (x = 4).
        assert!(!aligned);
    }

    #[test]
    fn a_circle_takes_the_point_helpers_with_its_centre() {
        let (s, g) = free_shapes(&[Shape::Circle([1.0, 2.0], 0.5), Shape::Circle([4.0, 6.0], 0.5)]);
        let (t, aligned) = s.gm_align(g[0], g[1], None, true);
        assert!(aligned);
        assert_eq!((t.c, t.s, t.tx, t.ty), (1.0, 0.0, 3.0, 4.0));
    }

    #[test]
    fn points_and_lines_turn_about_the_point_and_test_the_line_pair() {
        let shapes = [
            Shape::Point([1.0, 0.0]),
            Shape::Point([0.0, 3.0]),
            Shape::Line([1.0, 1.0], [1.0, 0.0]),
            Shape::Line([-1.0, 3.0], [0.0, 1.0]),
        ];
        let (s, g) = free_shapes(&shapes);
        // A quarter turn about the point (1, 0) and the move onto (0, 3) put the line y = 1 onto the line x = -1.
        let (t, aligned) = s.gm_align(g[0], g[1], Some((g[2], g[3])), true);
        assert!(aligned, "{t:?}");
        assert!((t.apply(Vec2::new(1.0, 0.0)) - Vec2::new(0.0, 3.0)).length() < 1.0e-12);
        assert!((t.c.abs() < 1.0e-12) && (t.s.abs() - 1.0).abs() < 1.0e-12, "{t:?}");
        // A line pair at a different distance from the points gives no alignment.
        let shapes = [
            Shape::Point([1.0, 0.0]),
            Shape::Point([0.0, 3.0]),
            Shape::Line([1.0, 2.0], [1.0, 0.0]),
            Shape::Line([-1.0, 3.0], [0.0, 1.0]),
        ];
        let (s, g) = free_shapes(&shapes);
        assert!(!s.gm_align(g[0], g[1], Some((g[2], g[3])), true).1);
    }

    #[test]
    fn a_fixed_direction_comes_from_a_parallel_or_a_perpendicular_fixed_line() {
        let shapes = [
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Line([0.0, 1.0], [0.6, 0.8]),
            Shape::Line([0.0, 2.0], [0.0, 1.0]),
            Shape::Line([0.0, 3.0], [1.0, 0.0]),
        ];
        let (mut s, g) = free_shapes(&shapes);
        let list = s.partitions[s.main].system_dimensions;
        s.g_nodes[g[1]].fixed = crate::system::nodes::FixedState::FIXED;
        s.make_unpruned_constraint(g[0], g[1], crate::model::kinds::ConstraintKind::PARALLEL, list);
        s.make_unpruned_constraint(g[2], g[1], crate::model::kinds::ConstraintKind::PERPENDICULAR, list);
        for (node, class) in [(g[0], 7), (g[1], 7), (g[2], -7)] {
            s.g_nodes[node].classes[0] = class;
        }
        // The parallel line gets the direction of the fixed line, the perpendicular line gets it turned by −90°.
        assert_eq!(s.g_fixed_direction(g[0]), Some(Vec2::new(0.6, 0.8)));
        assert_eq!(s.g_fixed_direction(g[2]), Some(Vec2::new(0.8, -0.6)));
        // A line with no angular chain to a fixed node has no fixed direction.
        assert_eq!(s.g_fixed_direction(g[3]), None);
        // The two lines have fixed directions with |u × v| = 1, thus `splittable_with` goes to `LABEL_13`.
        assert!(s.split_splittable_with(g[0], g[2], false, true));
    }

    #[test]
    fn points_and_lines_with_no_rotation_translate_the_point() {
        let shapes = [
            Shape::Point([1.0, 0.0]),
            Shape::Point([0.0, 3.0]),
            Shape::Line([1.0, 1.0], [1.0, 0.0]),
            Shape::Line([5.0, 4.0], [1.0, 0.0]),
        ];
        let (s, g) = free_shapes(&shapes);
        // The translation (−1, 3) puts the line y = 1 onto the line y = 4.
        let (t, aligned) = s.gm_align(g[0], g[1], Some((g[2], g[3])), false);
        assert!(aligned, "{t:?}");
        assert_eq!((t.c, t.s, t.tx, t.ty), (1.0, 0.0, -1.0, 3.0));
        // The line y = 5 is not at the distance of the translation.
        let shapes = [
            Shape::Point([1.0, 0.0]),
            Shape::Point([0.0, 3.0]),
            Shape::Line([1.0, 1.0], [1.0, 0.0]),
            Shape::Line([5.0, 5.0], [1.0, 0.0]),
        ];
        let (s, g) = free_shapes(&shapes);
        assert!(!s.gm_align(g[0], g[1], Some((g[2], g[3])), false).1);
    }

    #[test]
    fn propagate_along_refuses_the_angles_with_the_byte_528() {
        let (mut s, p) = square();
        let h = crate::model::list::nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[p[1]].bonds)[0];
        let d = s.bonds[h].d_node;
        assert!(s.split_propagate_along(d, true) && s.split_propagate_along(d, false));
        s.d_nodes[d].kind = ConstraintKind::PARALLEL;
        assert!(!s.split_propagate_along(d, true));
        assert!(s.split_propagate_along(d, false));
        s.d_nodes[d].kind = ConstraintKind(12);
        assert!(!s.split_propagate_along(d, false));
    }

    #[test]
    fn the_clean_up_of_a_two_point_marker_erases_it_after_its_renormalised_d_nodes() {
        let (mut s, p) = square();
        let (_, marker) = split_square(&mut s, p, SplitKind::WithAngles);
        let main = s.main;
        // Slot 50 (`split_marker`) of the last chance sees the marker.
        assert!(s.lc_split_marker(marker) && !s.lc_split_marker(p[1]));
        s.erase_system_dimensions(main);
        assert!(s.clean_up_split_node(marker));
        assert!(!s.g_nodes.contains(marker));
        assert!(s.split_nodes.markers.is_empty() && s.split_nodes.renormalised.is_empty());
    }

    #[test]
    fn the_compute_of_a_one_point_marker_moves_the_tail_back_onto_the_cut_vertex() {
        let (mut s, p) = bowtie();
        let mut split = bowtie_split(&mut s, p);
        s.split_off_components(&mut split, &mut SplitFlags::default());
        let &marker = split.markers.last().expect("a marker");
        assert!(s.is_split_marker(marker));
        let child = s.split_child(p[0]).expect("a split child");
        let tail = [child, p[3], p[4]];
        let before: Vec<Vec2> = tail.iter().map(|&g| position(&s, g)).collect();
        for g in tail {
            s.set_g_status(g, super::UNDER_DEF);
            s.gm_transform(g, &translation(0.25, 0.5));
        }
        // The head did not compute: the walk does not get to it.
        s.set_g_status(p[1], super::RESOLVED);
        let head = position(&s, p[1]);
        assert!(s.split_marker_compute(marker, &ARGS));
        let after: Vec<Vec2> = tail.iter().map(|&g| position(&s, g)).collect();
        for (a, b) in after.iter().zip(&before) {
            assert!((*a - *b).length() < 1.0e-12, "{a:?} {b:?}");
        }
        assert_eq!(position(&s, p[1]), head);
        assert!(s.marker_positioned(marker));
    }

    #[test]
    fn two_pairs_of_points_give_the_translation_of_the_first_pair_and_test_the_second_pair() {
        let (mut s, p) = square();
        let (_, marker) = split_square(&mut s, p, SplitKind::WithAngles);
        let m = s.split_nodes.markers[&marker];
        let (a, b) = (m.a, m.b);
        let (pa, pb) = (
            s.split_parent(a).expect("a parent"),
            s.split_parent(b).expect("a parent"),
        );
        s.gm_transform(a, &translation(0.5, -0.25));
        let (t, aligned) = s.gm_align(a, pa, Some((b, pb)), false);
        assert_eq!((t.tx, t.ty, t.c, t.s), (-0.5, 0.25, 1.0, 0.0));
        assert!(!aligned, "the child b is not at 0.5 from its parent");
        s.gm_transform(b, &translation(0.5, -0.25));
        let (t, aligned) = s.gm_align(a, pa, Some((b, pb)), true);
        assert!(aligned);
        assert_eq!(
            (t.tx.to_bits(), t.ty.to_bits()),
            ((-0.5f64).to_bits(), 0.25f64.to_bits())
        );
        assert_eq!(t.c, 1.0);
    }

    #[test]
    fn a_rotated_pair_of_points_gives_a_rotation_about_the_first_child() {
        let (mut s, p) = square();
        let (_, marker) = split_square(&mut s, p, SplitKind::WithAngles);
        let m = s.split_nodes.markers[&marker];
        let (a, b) = (m.a, m.b);
        let (pa, pb) = (
            s.split_parent(a).expect("a parent"),
            s.split_parent(b).expect("a parent"),
        );
        // The child b moves to (1, -1): the pair turns by 90 degrees about the child a at (0, 0).
        s.gm_transform(b, &translation(0.0, -2.0));
        let (t, aligned) = s.gm_align(a, pa, Some((b, pb)), true);
        assert!(aligned);
        let moved = t.apply(position(&s, b));
        assert!((moved - position(&s, pb)).length() < 1.0e-12, "{moved:?}");
        assert!(t.s.abs() > 0.5, "a rotation: {t:?}");
    }

    #[test]
    fn the_compute_of_a_two_point_marker_moves_the_computed_side_and_positions_the_children() {
        let (mut s, p) = square();
        let (_, marker) = split_square(&mut s, p, SplitKind::WithAngles);
        let m = s.split_nodes.markers[&marker];
        let (a, b) = (m.a, m.b);
        let pa = s.split_parent(a).expect("a parent");
        let free = [p[1], p[2]];
        for g in [a, b, free[0], free[1]] {
            s.set_g_status(g, super::UNDER_DEF);
            s.gm_transform(g, &translation(0.5, 0.0));
        }
        s.set_g_status(marker, super::RESOLVED);
        let before: Vec<Vec2> = free.iter().map(|&g| position(&s, g)).collect();
        let args = crate::compute::ComputeArgs {
            normal_pass: true,
            transform_propagation: true,
            incremental: false,
            status_only: false,
        };
        assert!(s.split_marker_compute(marker, &args));
        assert_eq!(position(&s, a), position(&s, pa));
        // The walk gives T to the nodes that the children reach through the walkable bonds.
        let moved: Vec<bool> = free.iter().zip(&before).map(|(&g, &v)| position(&s, g) != v).collect();
        assert!(moved.iter().any(|&x| x), "{moved:?}");
        assert!(s.marker_positioned(marker));
        assert_eq!(s.s_status(marker), super::UNDER_DEF);
        s.reset_positioned(a);
        s.reset_positioned(b);
        assert!(!s.marker_positioned(marker));
    }

    #[test]
    fn the_splitting_equivalents_of_a_child_and_its_parent_at_one_place_are_equivalent() {
        let (mut s, p) = square();
        let (_, marker) = split_square(&mut s, p, SplitKind::WithAngles);
        let a = s.split_nodes.markers[&marker].a;
        let pa = s.split_parent(a).expect("a parent");
        s.set_g_status(a, super::UNDER_DEF);
        s.set_g_status(pa, super::UNDER_DEF);
        assert!(s.check_splitting_equivalents(a, pa));
        assert!(s.geometries_equivalent(a, pa));
        s.gm_transform(a, &translation(0.5, 0.0));
        assert!(!s.geometries_equivalent(a, pa));
        assert!(!s.check_splitting_equivalents(a, pa));
    }
}
