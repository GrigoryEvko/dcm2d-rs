//! `DCM2_subdiagram::remove_children()` (0xac7520) and `find_overdefined_angle_loops()` (0xac7170) for the slice
//! (task B.5, part d, with task K.5).
//!
//! # What `remove_children` does
//!
//! 1. With the byte +368 clear: each fixed neighbour and each member with the same original (g node slot 512,
//!    `split_original`, which calls slot 496, `original`, 0x5eef90) go to `collapse_children` (0xabffc0). Then each
//!    pair of members with the same original. A collapse makes the member a child of the other record
//!    (`DCM2_t_make_identical`, `add_child`, and +60 of the child).
//! 2. Each v record with a d node (slot 520) gets the duplicate test of the d nodes. Then each v record with an r node
//!    (slot 536) gets the duplicate test of the radii.
//! 3. `find_overdefined_angle_loops`.
//!
//! A split child and its parent (or two split children of one parent) in one subdiagram have the same original. The
//! collapse makes one record the parent (+60) of the other, and `use_numericg` (0xab0670) then gives the parent. The
//! port panics where the steps 2 and 3 mark a duplicate (`DCM2_numeric_v::set_duplicate(true, i)`, 0x74e490).
//!
//! # The measurement of `k5_drag_line`
//!
//! The subdiagram of the dragged line has one member (the line), two fixed neighbours (the point 1 and the drag
//! partner), and three v records (the DISTANCE, the PARALLEL, and the COINCIDENT). `remove_children` calls no
//! `collapse_children` and no `set_duplicate(true, i)`. The three calls `set_duplicate(false, −1)` before it come from
//! the start of `process_for_resolve`.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::identity::{ParallelMode, then_offset_2};
use super::subdiagram::Subdiagram;
use crate::construct::circle_centre::then_offset_1 as offset_1;
use crate::construct::pattern_star::make_identical_root;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::model::transform::Transform2d;
use crate::system::System;
use crate::system::compute::ln_projected_point;
use crate::system::failure::rig::{geometries_parallel, geometries_perpendicular};
use crate::system::nodes::{DNode, FixedState, GNode, VNode};

/// The type bits that are not a geometry (0xA703800): `remove_children` does not collapse such a member.
const NOT_GEOMETRY_BITS: u32 = 0x0A70_3800;

/// The data of a d node that the duplicate test of `remove_children` reads: the type (+236), the flag word (+296),
/// and the two ends.
type DuplicateKey = (ConstraintKind, u32, [Id<GNode>; 2]);

/// A record of a subdiagram: a member (+56), a fixed neighbour (+88), or the record of a set member at an end
/// ([`Subdiagram::set_members`]), with its index.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Record {
    /// The member with the index
    Member(usize),
    /// The fixed neighbour with the index
    Fixed(usize),
    /// The record of a set member at an end with the index. Its index +64 is 0, thus no index gives it.
    SetMember(usize),
}

/// The record of an index +64 that is not 0: `i + 1` gives the member `i`, and `!j` gives the fixed neighbour `j`.
/// O(1).
///
/// # Panics
///
/// For the index 0.
#[must_use]
pub fn index_record(index: i32) -> Record {
    assert!(index != 0, "the index 0 gives no record");
    match usize::try_from(index) {
        Ok(i) => Record::Member(i - 1),
        Err(_) => Record::Fixed(usize::try_from(!index).expect("a negative index gives a fixed neighbour")),
    }
}

impl<F: Application> System<F> {
    /// `DCM2_subdiagram::use_numericg(g)` (0xab0670) in the slice: the record of `g` (g node +296), or the record of
    /// its parent (+60) if it has one. The record of a set member at an end ([`Subdiagram::set_members`]) has the
    /// index 0, thus a member in a set (`my_set`) gives the record of its set (the set g node +296). O(n) in the
    /// records.
    ///
    /// # Panics
    ///
    /// If `g` has no record in the subdiagram: the original then reads the record of a different subdiagram at g node
    /// +296.
    #[must_use]
    pub fn use_numericg(&self, s: &Subdiagram, g: Id<GNode>) -> Record {
        self.try_use_numericg(s, g)
            .expect("use_numericg (0xab0670) of a node with no record of the subdiagram is not in the slice")
    }

    /// [`Self::use_numericg`] for a node that can have no record: `None` if `g` has no record of the subdiagram (the
    /// pointer +296 is null). O(n) in the records.
    #[must_use]
    pub fn try_use_numericg(&self, s: &Subdiagram, g: Id<GNode>) -> Option<Record> {
        let member = s.g.iter().position(|r| r.node == g).map(Record::Member);
        let fixed = || s.fixed.iter().position(|r| r.node == g).map(Record::Fixed);
        let set = || {
            s.set_members
                .iter()
                .any(|r| r.node == g)
                .then(|| self.my_set(g))
                .flatten()
                .and_then(|set| s.record_of(set))
        };
        let record = member.or_else(fixed).or_else(set)?;
        Some(match s.record(record).children {
            0 => record,
            p => index_record(p),
        })
    }

    /// The record of `DCM2_subdiagram::numeric_geom(g)` (0xab3640): the record at g node +296. A set member at an end
    /// has its own record ([`Subdiagram::set_members`]), not the record of its set as in [`Self::use_numericg`]. Each
    /// other node gives the record of `use_numericg`, which is the record of the parent for a child. O(n) in the
    /// records.
    ///
    /// # Panics
    ///
    /// As [`Self::use_numericg`].
    #[must_use]
    pub fn numeric_geom_record(&self, s: &Subdiagram, g: Id<GNode>) -> Record {
        let own = s.g.iter().chain(&s.fixed).any(|r| r.node == g);
        match s.set_members.iter().position(|r| r.node == g) {
            Some(k) if !own => Record::SetMember(k),
            _ => self.use_numericg(s, g),
        }
    }

    /// `DCM2_subdiagram::use_gnode(g)` (0xab0460): `g` itself if it is unmovable (slot 94 with 0) or in a set
    /// (`my_set`), else the node of the parent record (+60) of the record of `g` (g node +296), or `g` if the record
    /// has no parent. O(n) in the records.
    ///
    /// # Panics
    ///
    /// If `g` has no record in the subdiagram: the original then reads the record of a different subdiagram at g node
    /// +296.
    #[must_use]
    pub fn use_gnode(&self, s: &Subdiagram, g: Id<GNode>) -> Id<GNode> {
        if self.unmovable(g) || self.my_set(g).is_some() {
            return g;
        }
        let record =
            s.g.iter()
                .chain(&s.fixed)
                .find(|r| r.node == g)
                .expect("use_gnode (0xab0460) of a node with no record of the subdiagram is not in the slice");
        match record.children {
            0 => g,
            p => s.record(index_record(p)).node,
        }
    }

    /// The steps 2 and 3 of `DCM2_subdiagram::remove_children()` (0xac7520) for the slice. O(m²) in the v records.
    ///
    /// The duplicate test of the d nodes: a d node `a` with no duplicate mark, of the type 2 or 4 or with the bit 0 of
    /// +296, is a duplicate if its two ends have one record. A later d node `b` of the same type (+236) is a duplicate
    /// of `a` if `b` joins the same two records as `a`, in the same or the opposite sequence, through two different
    /// graph nodes. Without children, one record has one graph node, thus only the first test can find a duplicate.
    ///
    /// The duplicate test of the radii: for an r node (slot 536) that is renormalised (slot 82 at +656,
    /// [`Self::r_renormalised`]) on a circle (the types 2 and 12), a later renormalised r node whose node has the same
    /// record (`use_numericg`) is a duplicate. `gdb` on the generated CAD model 13417 measured slot 82 of a plain r
    /// node (`DCM2_r_node::renormalised`): 0, thus no test.
    ///
    /// The two tests run only with two or more v records, and the outer loop stops before the last record.
    ///
    /// # Panics
    ///
    /// Where the original marks a duplicate (`set_duplicate`, 0x74e490). Also where
    /// [`Self::find_overdefined_angle_loops`] panics.
    pub fn remove_children(&mut self, s: &mut Subdiagram) {
        self.collapse_records(s);
        // The two duplicate tests run with two or more v records (+64), and the outer loops stop before the last
        // record (`while (n - 1 > i)`). Each test reads the duplicate mark (+48) of a record when it gets to the
        // record, thus a mark of an earlier step counts.
        let outer = s.v.len().saturating_sub(1);
        let ends: Vec<Option<DuplicateKey>> =
            s.v.iter()
                .map(|r| match r.node {
                    VNode::D(d) => Some((self.d_nodes[d].kind, self.d_nodes[d].flags, self.d_ends(d))),
                    VNode::R(_) => None,
                })
                .collect();
        for i in 0..outer {
            let Some((kind, flags, [g1, g2])) = ends[i] else {
                continue;
            };
            if s.v[i].duplicate || (!matches!(kind.0, 2 | 4) && flags & 1 == 0) {
                continue;
            }
            let [r1, r2] = [g1, g2].map(|g| self.use_numericg(s, g));
            // The original calls `set_duplicate(1, −1)` two times (decompiled lines 271 and 272).
            if r1 == r2 {
                s.v[i].set_duplicate(true, -1);
            }
            let [n1, n2] = [g1, g2].map(|g| self.graph_node(g));
            let of = i32::try_from(i).unwrap_or(i32::MAX);
            for (k, b) in ends.iter().enumerate().skip(i + 1) {
                let Some((other, _, [h1, h2])) = *b else { continue };
                if s.v[k].duplicate || other != kind {
                    continue;
                }
                let [q1, q2] = [h1, h2].map(|g| self.use_numericg(s, g));
                let [m1, m2] = [h1, h2].map(|g| self.graph_node(g));
                let same = r1 == q1 && r2 == q2 && m1 != n1 && m2 != n2;
                let opposite = r2 == q1 && r1 == q2 && m1 != n2 && m2 != n1;
                if same || opposite {
                    s.v[k].set_duplicate(true, of);
                }
            }
        }
        // Slot 536 (the r node) of each v record, if the r node is renormalised (slot 82, 0x93dec0): the g node of the
        // list of its radius bond (`*(*(r +120) +8) +24`).
        let radii: Vec<Option<Id<GNode>>> =
            s.v.iter()
                .map(|r| match r.node {
                    VNode::R(n) if self.r_renormalised(n) => Some(self.radius_bond_owner(n)),
                    _ => None,
                })
                .collect();
        for i in 0..outer {
            let Some(g) = radii[i] else { continue };
            if s.v[i].duplicate || !matches!(self.geometry(g).kind.0, 2 | 12) {
                continue;
            }
            let of = i32::try_from(i).unwrap_or(i32::MAX);
            for (k, b) in radii.iter().enumerate().skip(i + 1) {
                let Some(h) = *b else { continue };
                if !s.v[k].duplicate && self.use_numericg(s, g) == self.use_numericg(s, h) {
                    s.v[k].set_duplicate(true, of);
                }
            }
        }
        self.find_overdefined_angle_loops(s);
    }

    /// The step 1 of `remove_children` (0xac7520): the child records. O(n·(n + f)) in the members and the fixed
    /// neighbours.
    ///
    /// 1. For each fixed neighbour j, then for each member i with none of the type bits 0xA703800 (the code does not
    ///    read +60 of the member here): if slot 64 (`split_original`) of the two nodes is the same and
    ///    [`Self::collapse_children`] gives `true`, the member becomes a child of the fixed neighbour.
    /// 2. For each member i with +60 = 0 and none of the type bits, then for each later member k with +60 = 0 and none
    ///    of the type bits: the same test makes k a child of i.
    ///
    /// A collapse: `DCM2_t_make_identical(child, parent, 1, T, flag)` from the identity ([`Self::collapse_transform`],
    /// the flag is slot 115 `centre_only` of a member child and `false` for a fixed parent), slot 236
    /// (`transform_geometry(T, false)`) of the child, +60 of the child gets the index of the parent (+64), the byte
    /// +362 of the subdiagram becomes 1, and the components of the child (for a member parent, only the components
    /// that the parent also has) get the parent as their owner (`ng_comp`). Then `add_child` (0x74da50) puts the child
    /// into the list +32 of the parent, which no step of the port reads.
    ///
    /// Measured with `gdb` in `x2_comsol_polygon` (step 633, the last chances): the split children 68, 84, and 64
    /// become children of the fixed point 12, and the record 85 a child of the record 66, thus n is 20 and not 40. In
    /// `g1_zero_triangle_class_test` (the first `jiggle_and_restart`): the internal line in the members has the parent
    /// −2 (the fixed internal line), and the line 6 has the parent 4 (its split child).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::collapse_children`] and [`Self::collapse_transform`].
    fn collapse_records(&mut self, s: &mut Subdiagram) {
        let geometry = |this: &Self, g: Id<GNode>| this.geometry(g).type_bit & NOT_GEOMETRY_BITS == 0;
        for j in 0..s.fixed.len() {
            let parent = s.fixed[j].node;
            for i in 0..s.g.len() {
                let child = s.g[i].node;
                if !geometry(self, child)
                    || self.split_original(parent) != self.split_original(child)
                    || !self.collapse_children(parent, child)
                {
                    continue;
                }
                let t = self.collapse_transform(child, parent, false);
                self.transform_geometry(child, &t);
                let index = s.fixed[j].index;
                Self::make_child(s, Record::Member(i), index, s.g[i].columns.len());
            }
        }
        for i in 0..s.g.len() {
            let parent = s.g[i].node;
            if s.g[i].children != 0 || !geometry(self, parent) {
                continue;
            }
            for k in i + 1..s.g.len() {
                let child = s.g[k].node;
                if s.g[k].children != 0
                    || !geometry(self, child)
                    || self.split_original(parent) != self.split_original(child)
                    || !self.collapse_children(parent, child)
                {
                    continue;
                }
                let centre_only = self.centre_only(child);
                let t = self.collapse_transform(child, parent, centre_only);
                self.transform_geometry(child, &t);
                let shared = s.g[k].columns.len().min(s.g[i].columns.len());
                let index = s.g[i].index;
                Self::make_child(s, Record::Member(k), index, shared);
            }
        }
    }

    /// The record changes of a collapse in `remove_children` (0xac7520): +60 of the child gets `parent` (the index
    /// +64 of the parent record), the byte +362 becomes 1, and the first `k` components of the child get the parent
    /// as their owner. O(k).
    fn make_child(s: &mut Subdiagram, child: Record, parent: i32, k: usize) {
        s.children_collapsed = true;
        s.record_mut(child).children = parent;
        for c in 0..k {
            s.set_owner(child, c, parent);
        }
    }

    /// `DCM2_subdiagram::align_children()` (0xaae6e0): each member with a parent (+60) becomes identical to its
    /// parent. O(n) in the members.
    ///
    /// The target is the node of the parent record, but the member itself if it is unmovable (slot 94) or in a set
    /// (`my_set`). Then `DCM2_gm_make_identical(member, target, 1, centre_only)` (0x5c75b0) with slot 115 of the
    /// member (`align_child`).
    ///
    /// # Panics
    ///
    /// For a child record that is not a point, a line, or a circle, and for a line onto a geometry that is not a line.
    pub fn align_children(&mut self, s: &Subdiagram) {
        for r in &s.g {
            if r.children == 0 {
                continue;
            }
            let centre_only = self.centre_only(r.node);
            let target = if !self.unmovable(r.node) && self.my_set(r.node).is_none() {
                s.record(index_record(r.children)).node
            } else {
                r.node
            };
            self.align_child(r.node, target, centre_only);
        }
    }

    /// `DCM2_gm_make_identical(a, b, 1, centre_only)` (0x5c75b0): move the geometry of `a` onto `b` in the slot of the
    /// present state. Each read comes after the step before. O(1).
    ///
    /// - A point (the types 0 and 12): `then_translate(value(b) − value(a))` (slot 169, `a` first).
    /// - A line (1): `DCM2_gm_make_parallel(a, b, 1)` (0x5c6800: `DCM2_t_make_parallel` with the root 1 from the
    ///   identity, then slot 38 of `a`). Then `then_translate(proj(p) − p)` with p the base point of `a` (slot 51, read
    ///   two times) and proj the projection onto `b`.
    /// - A circle (2): the translation of the centres (slot 169, `a` first). Without `centre_only`, `then_offset_1(r(b)
    ///   − r(a))` (slot 54, `b` first) with the tolerance E.
    /// - An ellipse (3): `DCM2_gm_make_parallel(a, b, 1)` as for a line, the translation of the centres as for a
    ///   circle, then `then_offset_1(a(b) − a(a))` and `then_offset_2(b(b) − b(a))` (slots 57 and 58, `b` first).
    /// - A parametric curve or a spline (4, 5, the label 19): `DCM2_gm_make_parallel(a, b, 1)` as for a line, then the
    ///   translation of the values (slot 169, `a` first) as for a point.
    /// - A set (7 thru 10): `DCM2_gm_align(T, a, b, null, null, 1)` (0x5c7260, [`Self::gm_align`]) from the identity,
    ///   then slot 38 of `a` (`apply_transform(T, false)`).
    ///
    /// # Panics
    ///
    /// For the other types, and for a line onto a geometry that is not a line.
    fn align_child(&mut self, a: Id<GNode>, b: Id<GNode>, centre_only: bool) {
        let view = self.bond_globals().view;
        let slot = self.globals.apply_state.slot();
        match self.geometry(a).kind.0 {
            0 | 12 => {
                let p = self.bond_geometry(a).value(&view);
                let q = self.bond_geometry(b).value(&view);
                self.geometry_mut(a).slots.slots[slot].then_translate(q - p);
            }
            1 => {
                let mut t = Transform2d::IDENTITY;
                self.t_make_parallel(a, b, ParallelMode::Root(1), &mut t);
                self.gm_transform(a, &t);
                let view = self.bond_globals().view;
                let (ga, gb) = (self.bond_geometry(a), self.bond_geometry(b));
                let p = ga.line_base_point(&view);
                let base = ga.line_base_point(&view);
                assert!(
                    gb.kind == GeometryKind::LINE,
                    "DCM2_gm_projected_point (0x5c4bb0) onto the type {} in DCM2_gm_make_identical (0x5c75b0) comes \
                     with task N.6 (part b)",
                    gb.kind.0
                );
                let q = ln_projected_point(base, &gb, &view);
                self.geometry_mut(a).slots.slots[slot].then_translate(q - p);
            }
            2 => {
                let p = self.bond_geometry(a).value(&view);
                let q = self.bond_geometry(b).value(&view);
                self.geometry_mut(a).slots.slots[slot].then_translate(q - p);
                if !centre_only {
                    let view = self.bond_globals().view;
                    let rb = self.bond_geometry(b).radius(&view);
                    let delta = rb - self.bond_geometry(a).radius(&view);
                    self.then_offset_1(a, delta);
                }
            }
            3 => {
                let mut t = Transform2d::IDENTITY;
                self.t_make_parallel(a, b, ParallelMode::Root(1), &mut t);
                self.gm_transform(a, &t);
                let view = self.bond_globals().view;
                let p = self.bond_geometry(a).value(&view);
                let q = self.bond_geometry(b).value(&view);
                self.geometry_mut(a).slots.slots[slot].then_translate(q - p);
                let view = self.bond_globals().view;
                let major = self.bond_geometry(b).ellipse_major_radius(&view, true);
                let delta = major - self.bond_geometry(a).ellipse_major_radius(&view, true);
                self.then_offset_1(a, delta);
                let minor = self.bond_geometry(b).ellipse_minor_radius(&view, true);
                let delta = minor - self.bond_geometry(a).ellipse_minor_radius(&view, true);
                self.then_offset_2(a, delta);
            }
            4 | 5 => {
                let mut t = Transform2d::IDENTITY;
                self.t_make_parallel(a, b, ParallelMode::Root(1), &mut t);
                self.gm_transform(a, &t);
                let view = self.bond_globals().view;
                let p = self.bond_geometry(a).value(&view);
                let q = self.bond_geometry(b).value(&view);
                self.geometry_mut(a).slots.slots[slot].then_translate(q - p);
            }
            7..=10 => {
                let (t, _) = self.gm_align(a, b, None, true);
                self.gm_transform(a, &t);
            }
            kind => panic!(
                "DCM2_gm_make_identical (0x5c75b0) of a child record of the type {kind} in align_children (0xaae6e0) \
                 comes with task N.6 (part b)"
            ),
        }
    }

    /// `DCM2_subdiagram::collapse_children(a, b)` (0xabffc0 and its part 0xabfef0) after the test of slot 64: `false`
    /// if `a` is centre only (slot 115) and `b` is not, or, with "use best code" (the manager globals byte +19), if `a`
    /// is radius only (slot 114) and `b` is not and `path_enforcing_equivalence(a, b, 4)` is true. Else `true`: the
    /// calls of slot 113 (`angle_only`) on `a` and then on `b` change nothing, and the two paths give `true`. O(d) in
    /// the depth of the split children.
    ///
    /// # Panics
    ///
    /// For the radius-only pair with "use best code": `path_enforcing_equivalence` (0xab3040) is not in the port.
    fn collapse_children(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        if self.centre_only(a) && !self.centre_only(b) {
            return false;
        }
        assert!(
            !(self.radius_only(a) && !self.radius_only(b) && self.globals.use_best_code),
            "path_enforcing_equivalence (0xab3040) of collapse_children (0xabfef0) with \"use best code\" comes with \
             task N.6 (part b)"
        );
        true
    }

    /// `DCM2_t_make_identical(child, parent, 1, T, centre_only)` (0xb21190) from the identity transform: T moves the
    /// child onto the parent. The reads are in the present view, before T moves the child. O(1).
    ///
    /// - A point (the types 0 and 12) and a line (1): refer to [`make_identical_root`].
    /// - A circle (2): T gets the translation `value(parent) − value(child)` (slot 169, the child first). Without
    ///   `centre_only`, `then_offset_1(r(parent) − r(child))` (slot 54, the parent first).
    /// - An ellipse (3): `DCM2_t_make_parallel(child, parent, 1, T)` (0xb1ed50), the translation of the centres as for
    ///   a circle, then `then_offset_1(a(parent) − a(child))` and `then_offset_2(b(parent) − b(child))` (slots 57 and
    ///   58 with `true`, the parent first). `centre_only` has no effect.
    /// - A parametric curve, a spline, or a conic (4, 5, 6): `DCM2_t_make_parallel(child, parent, 1, T)`, then the
    ///   translation of the values (slot 169, the child first), as for a circle.
    /// - A set of the type 10: `gm_aligner_wrapper::any_sets(T, child, parent, true)` (0xb20930), that is
    ///   `calc_rigid_delta` (0xb2b210) with no offset ([`Self::gm_align_sets`]): the reads are the transforms of the
    ///   two sets.
    ///
    /// # Panics
    ///
    /// For the other types (the sets of the types 7 thru 9 and the patterns).
    fn collapse_transform(&self, child: Id<GNode>, parent: Id<GNode>, centre_only: bool) -> Transform2d {
        let globals = self.bond_globals();
        let view = globals.view;
        let kind = self.geometry(child).kind.0;
        assert!(
            matches!(kind, 0..=6 | 10 | 12),
            "DCM2_t_make_identical (0xb21190) of a child record of the type {kind} in remove_children (0xac7520) comes \
             with task N.6 (part b)"
        );
        if kind == 10 {
            let slots = |g: Id<GNode>| self.geometry(g).slots;
            return self.gm_align_sets(GeometryKind(10), &slots(child), &slots(parent), true);
        }
        let (a, b) = (self.bond_geometry(child), self.bond_geometry(parent));
        let mut t = Transform2d::IDENTITY;
        match kind {
            0 | 1 | 12 => make_identical_root(&a, &b, 1, &mut t, &globals),
            2 => {
                let p = a.value(&view);
                t.then_translate(b.value(&view) - p);
                if !centre_only {
                    let rb = b.radius(&view);
                    offset_1(&mut t, rb - a.radius(&view));
                }
            }
            3 => {
                self.t_make_parallel(child, parent, ParallelMode::Root(1), &mut t);
                let p = a.value(&view);
                t.then_translate(b.value(&view) - p);
                let major = b.ellipse_major_radius(&view, true);
                offset_1(&mut t, major - a.ellipse_major_radius(&view, true));
                let minor = b.ellipse_minor_radius(&view, true);
                then_offset_2(&mut t, minor - a.ellipse_minor_radius(&view, true));
            }
            4..=6 => {
                self.t_make_parallel(child, parent, ParallelMode::Root(1), &mut t);
                let p = a.value(&view);
                t.then_translate(b.value(&view) - p);
            }
            kind => panic!(
                "DCM2_t_make_identical (0xb21190) of a child record of the type {kind} in remove_children (0xac7520) \
                 comes with task N.6 (part b)"
            ),
        }
        t
    }

    /// `DCM2_subdiagram::find_overdefined_angle_loops()` (0xac7170). O(f·(n + b + m²)) in the fixed neighbours, the
    /// nodes and bonds of the walks, and the v records.
    ///
    /// The flag F1 goes on the node of each v record. For each fixed neighbour that is a line and is not frozen (+140
    /// is not 1), a new flag F2 and an empty stack go to `path_to_fixed` (0xaa86b0). If it finds a loop and the stack has
    /// two d nodes or more, a flag F3 goes on the d nodes of the stack. Then the first v record `a` of a d node with
    /// F3 and no duplicate mark, for which a later v record `b` has the same type, a d node with F3, and no duplicate
    /// mark, makes `b` a duplicate of `a` (`set_duplicate(true, a)`), and the same fixed neighbour goes through the
    /// walk again. Else the loop goes to the next fixed neighbour. The outer loop of `a` stops before the last record.
    /// Each new walk has new flags F2 and F3, and the walk takes no d node with a duplicate mark, thus the loop
    /// stops.
    pub fn find_overdefined_angle_loops(&self, s: &mut Subdiagram) {
        let f1: HashSet<VNode> = s.v.iter().map(|r| r.node).collect();
        let mut j = 0;
        while j < s.fixed.len() {
            let line = s.fixed[j].node;
            if self.geometry(line).kind != GeometryKind::LINE || self.g_nodes[line].fixed == FixedState::FROZEN {
                j += 1;
                continue;
            }
            let mut f2 = AngleLoopFlags::default();
            let mut stack = Vec::new();
            if !self.path_to_fixed(s, line, &mut stack, &mut f2, &f1) || stack.len() <= 1 {
                j += 1;
                continue;
            }
            // The flag F3 on the d nodes of the stack.
            let f3 = |v: &super::subdiagram::NumericV| match v.node {
                VNode::D(d) if !v.duplicate && stack.contains(&d) => Some(d),
                _ => None,
            };
            let pair = (0..s.v.len().saturating_sub(1)).find_map(|a| {
                let da = f3(&s.v[a])?;
                let kind = self.d_nodes[da].kind;
                (a + 1..s.v.len())
                    .find(|&b| f3(&s.v[b]).is_some_and(|db| self.d_nodes[db].kind == kind))
                    .map(|b| (a, b))
            });
            match pair {
                Some((a, b)) => s.v[b].set_duplicate(true, i32::try_from(a).unwrap_or(i32::MAX)),
                None => j += 1,
            }
        }
    }

    /// `DCM2_subdiagram::path_to_fixed(g, stack, F2, F1)` (0xaa86b0 and its part 0xaa5540): a walk from the line `g`
    /// through the PARALLEL and PERPENDICULAR d nodes with the flag F1. The result is `true` if the walk gets back to
    /// a node with the flag F2. Then the stack holds the d nodes of the loop, from the last d node of the walk. O(n + b)
    /// in the nodes and the bonds of the walk.
    ///
    /// 1. `g` gets F2. For each bond of `g` from the head: the bond and its pair are not both passive (+52), the d node
    ///    has the type 4 or 5, F1, and no F2. The d node gets F2. Then `DCM2_geometries_parallel` (type 4) or
    ///    `DCM2_geometries_perpendicular` (type 5) of the two ends, with the angular resolution, must be true, and the
    ///    d node must have a v record (slot 103) with no duplicate mark. If the other end has F2, the d node goes onto
    ///    the stack and the result is `true`. Else, for a line that is not frozen, the walk continues from it, and a
    ///    `true` puts the d node onto the stack.
    /// 2. After the bonds, the record of `g` (+296): with no record, `false`. A record with no parent (+60) walks each
    ///    member from its index (+64) that has no F2, has that record as its parent, and is a line that is not frozen.
    ///    A record with a parent continues from the node of the parent, if it has no F2 and is a line that is not
    ///    frozen. Else the result is `false`.
    ///
    /// The wrapper 0xaa86b0 gives `false` at once if `g` is not a line or is frozen.
    fn path_to_fixed(
        &self,
        s: &Subdiagram,
        g: Id<GNode>,
        stack: &mut Vec<Id<DNode>>,
        f2: &mut AngleLoopFlags,
        f1: &HashSet<VNode>,
    ) -> bool {
        let line = |this: &Self, g: Id<GNode>| {
            this.geometry(g).kind == GeometryKind::LINE && this.g_nodes[g].fixed != FixedState::FROZEN
        };
        if !line(self, g) {
            return false;
        }
        let mut g = g;
        loop {
            f2.g.insert(g);
            for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
                let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
                if self.bonds[h].passive && self.bonds[pair].passive {
                    continue;
                }
                let d = self.bonds[h].d_node;
                let kind = self.d_nodes[d].kind;
                if !matches!(kind, ConstraintKind::PARALLEL | ConstraintKind::PERPENDICULAR)
                    || !f1.contains(&VNode::D(d))
                    || !f2.d.insert(d)
                {
                    continue;
                }
                let [e1, e2] = self.d_ends(d);
                let view = self.bond_globals().view;
                let (g1, g2) = (self.bond_geometry(e1), self.bond_geometry(e2));
                let angular = self.globals.resolutions.angular;
                let aligned = if kind == ConstraintKind::PARALLEL {
                    geometries_parallel(&g1, &g2, angular, &view)
                } else {
                    geometries_perpendicular(&g1, &g2, angular, &view)
                };
                if !aligned || !s.v.iter().any(|r| r.node == VNode::D(d) && !r.duplicate) {
                    continue;
                }
                let other = self.bonds[pair].g_node;
                if f2.g.contains(&other) {
                    stack.push(d);
                    return true;
                }
                if line(self, other) && self.path_to_fixed(s, other, stack, f2, f1) {
                    stack.push(d);
                    return true;
                }
            }
            let Some(record) = s.record_of(g) else {
                return false;
            };
            let own = s.record(record);
            if own.children == 0 {
                if own.index == 0 {
                    return false;
                }
                let start = usize::try_from(own.index.max(0)).unwrap_or(0);
                for k in start..s.g.len() {
                    let child = s.g[k].node;
                    if !f2.g.contains(&child)
                        && s.g[k].children == own.index
                        && line(self, child)
                        && self.path_to_fixed(s, child, stack, f2, f1)
                    {
                        return true;
                    }
                }
                return false;
            }
            let parent = s.record(index_record(own.children)).node;
            if f2.g.contains(&parent) || !line(self, parent) {
                return false;
            }
            g = parent;
        }
    }
}

/// The flag F2 of `path_to_fixed` (0xaa5540) on the g nodes and the d nodes of the walk
#[derive(Default)]
struct AngleLoopFlags {
    /// The g nodes with the flag
    g: HashSet<Id<GNode>>,
    /// The d nodes with the flag
    d: HashSet<Id<DNode>>,
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::kinds::ConstraintKind;
    use crate::numeric::subdiagram::tests::free_angle_lines;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    /// The system, the subdiagram, the four geometry nodes, and the d nodes of a test.
    type Model = (System<TestApp>, Subdiagram, [Id<GNode>; 4], Vec<Id<DNode>>);

    /// The model of `free_angle_lines` and the subdiagram of the line 2 with its members and fixed neighbours.
    fn subdiagram() -> Model {
        let (s, g, d) = free_angle_lines();
        let mut sub = Subdiagram::new(g[1], false);
        s.collect_members(&mut sub);
        (s, sub, g, d)
    }

    #[test]
    fn use_numericg_gives_the_record_of_the_node_itself() {
        let (s, sub, [l1, l2, p3, p4], _) = subdiagram();
        for g in [l2, p3] {
            let Record::Member(i) = s.use_numericg(&sub, g) else {
                panic!("the node is a member")
            };
            assert_eq!(sub.g[i].node, g);
        }
        for g in [l1, p4] {
            let Record::Fixed(j) = s.use_numericg(&sub, g) else {
                panic!("the node is a fixed neighbour")
            };
            assert_eq!(sub.fixed[j].node, g);
        }
    }

    /// A child record (+60) gives the record of its parent: `i + 1` is the member `i`, and `!j` the fixed neighbour j.
    #[test]
    fn use_numericg_follows_the_parent_of_a_child_record() {
        let (s, mut sub, [l1, _, p3, _], _) = subdiagram();
        s.estimate_size(&mut sub);
        s.init_numerics(&mut sub);
        let i = sub.g.iter().position(|r| r.node == p3).expect("the point 3");
        let j = sub.fixed.iter().position(|r| r.node == l1).expect("the line 1");
        sub.g[i].children = sub.fixed[j].index;
        assert_eq!(s.use_numericg(&sub, p3), Record::Fixed(j));
        assert_eq!(index_record(1), Record::Member(0));
        assert_eq!(index_record(!2), Record::Fixed(2));
    }

    /// `numeric_geom` (0xab3640) of a set member at an end is its own record. A member keeps the record of
    /// `use_numericg`.
    #[test]
    fn numeric_geom_record_gives_the_own_record_of_a_set_member_at_an_end() {
        let (s, mut sub, [_, l2, _, p4], _) = subdiagram();
        let j = sub.fixed.iter().position(|r| r.node == p4).expect("the point 4");
        let record = sub.fixed.remove(j);
        sub.set_members.push(record);
        assert_eq!(s.numeric_geom_record(&sub, p4), Record::SetMember(0));
        assert_eq!(sub.record(Record::SetMember(0)).node, p4);
        let Record::Member(i) = s.numeric_geom_record(&sub, l2) else {
            panic!("the line 2 is a member")
        };
        assert_eq!(sub.g[i].node, l2);
    }

    #[test]
    fn two_d_nodes_of_one_type_on_one_pair_are_not_duplicates_without_children() {
        let (mut s, mut sub, [l1, l2, ..], d) = subdiagram();
        // The coincident 11 moves to the line 1 and the line 2, and gets the type 2 of the test, as the angle 10. The
        // two d nodes join the same two records through the same graph nodes.
        for &x in &d[..2] {
            s.d_nodes[x].kind = ConstraintKind(2);
        }
        let [first, second] = s.d_nodes[d[1]].bonds;
        s.bonds[first].g_node = l1;
        s.bonds[second].g_node = l2;
        s.remove_children(&mut sub);
        assert!(sub.v.iter().all(|r| !r.duplicate));
    }

    /// The marks of the v records of `sub`: the index of each duplicate record and the dword +52.
    fn duplicates(sub: &Subdiagram) -> Vec<(usize, i32)> {
        sub.v
            .iter()
            .enumerate()
            .filter(|(_, r)| r.duplicate)
            .map(|(i, r)| (i, r.duplicate_of))
            .collect()
    }

    /// Two d nodes of one type join the same two records: the d node of the first v record moves to the line 2 and
    /// the point 3, and the d node of a later record to the same two nodes in the opposite sequence. The later record
    /// is a duplicate of the first only if the graph nodes are different.
    #[test]
    fn two_d_nodes_on_one_pair_of_records_through_different_nodes_are_duplicates() {
        let (mut s, mut sub, [_, l2, p3, _], _) = subdiagram();
        let VNode::D(first) = sub.v[0].node else {
            panic!("the first v record has a d node")
        };
        let (k, second) = sub
            .v
            .iter()
            .enumerate()
            .skip(1)
            .find_map(|(k, r)| match r.node {
                VNode::D(d) => Some((k, d)),
                VNode::R(_) => None,
            })
            .expect("a second d node record");
        for (d, ends) in [(first, [l2, p3]), (second, [p3, l2])] {
            let [b1, b2] = s.d_nodes[d].bonds;
            s.bonds[b1].g_node = ends[0];
            s.bonds[b2].g_node = ends[1];
            s.d_nodes[d].kind = ConstraintKind(2);
        }
        // The same records through the same graph nodes: no duplicate.
        s.estimate_size(&mut sub);
        s.init_numerics(&mut sub);
        s.remove_children(&mut sub);
        assert!(duplicates(&sub).is_empty());
        // The point 3 becomes a child of the line 2: the first d node has its two ends in one record, and the
        // second d node joins the same pair of records through the opposite graph nodes.
        let parent = sub.g.iter().find(|r| r.node == l2).expect("the line 2").index;
        let child = sub.g.iter().position(|r| r.node == p3).expect("the point 3");
        sub.g[child].children = parent;
        s.remove_children(&mut sub);
        assert_eq!(duplicates(&sub), [(0, -1), (k, 0)]);
    }

    #[test]
    fn a_d_node_with_its_two_ends_in_one_record_is_a_duplicate() {
        let (mut s, mut sub, [_, l2, ..], _) = subdiagram();
        // The outer loop stops before the last v record, thus the test takes the d node of the first v record.
        assert!(sub.v.len() > 1);
        let VNode::D(d) = sub.v[0].node else {
            panic!("the first v record has a d node")
        };
        let [first, second] = s.d_nodes[d].bonds;
        s.bonds[first].g_node = l2;
        s.bonds[second].g_node = l2;
        s.d_nodes[d].kind = ConstraintKind::PARALLEL;
        s.remove_children(&mut sub);
        assert_eq!(duplicates(&sub), [(0, -1)]);
        s.estimate_size(&mut sub);
        s.init_numerics(&mut sub);
        assert!(duplicates(&sub).is_empty());
    }

    #[test]
    fn one_parallel_record_with_a_fixed_line_gives_no_loop() {
        let (mut s, mut sub, _, d) = subdiagram();
        s.d_nodes[d[0]].kind = ConstraintKind::PARALLEL;
        s.find_overdefined_angle_loops(&mut sub);
        assert!(duplicates(&sub).is_empty());
    }

    /// The fixed line 1 on the x axis, the line 2 at y = 1, and the line 3 through (0, 2) with the unit direction
    /// `direction`, with one PARALLEL for each pair of `pairs`. The result is the system, the subdiagram of the line 2,
    /// and the fixed line 1.
    fn three_lines(pairs: &[(usize, usize)], direction: [f64; 2]) -> (System<TestApp>, Subdiagram, Id<GNode>) {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Line([0.0, 0.0], [1.0, 0.0])),
            (2, Shape::Line([0.0, 1.0], [1.0, 0.0])),
            (3, Shape::Line([0.0, 2.0], direction)),
        ]);
        let addresses: Vec<usize> = (10..10 + pairs.len()).collect();
        app.dimensions
            .extend(addresses.iter().map(|&a| (a, (DType::Parallel, 0.0))));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<Id<GNode>> = (1..=3)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a line"))
            .collect();
        for (&address, &(a, b)) in addresses.iter().zip(pairs) {
            s.add_d(AppPtr::from_addr(address), g[a - 1], g[b - 1])
                .expect("a PARALLEL");
        }
        s.fix(g[0]);
        let main = s.main;
        assert!(s.evaluate_prepare(main, 1, &[]));
        let mut sub = Subdiagram::new(g[1], false);
        s.collect_members(&mut sub);
        (s, sub, g[0])
    }

    /// The walk of [`System::path_to_fixed`] from `line` with the flag F1 of the v records of `sub`: the result and the
    /// stack.
    fn walk(s: &System<TestApp>, sub: &Subdiagram, line: Id<GNode>) -> (bool, Vec<Id<DNode>>) {
        let f1: HashSet<VNode> = sub.v.iter().map(|r| r.node).collect();
        let mut stack = Vec::new();
        let found = s.path_to_fixed(sub, line, &mut stack, &mut AngleLoopFlags::default(), &f1);
        (found, stack)
    }

    #[test]
    fn two_parallels_from_one_fixed_line_give_no_loop() {
        let (s, mut sub, line) = three_lines(&[(1, 2), (1, 3)], [1.0, 0.0]);
        let (found, stack) = walk(&s, &sub, line);
        assert!(!found);
        assert!(stack.is_empty());
        s.find_overdefined_angle_loops(&mut sub);
        assert!(duplicates(&sub).is_empty());
    }

    /// A loop of three PARALLELs: the first two records of the loop make the second a duplicate of the first. The
    /// next walk takes no d node with a duplicate mark, thus it finds no loop, and the loop goes to the next fixed
    /// neighbour.
    #[test]
    fn a_loop_of_three_parallels_makes_one_duplicate() {
        let (s, mut sub, line) = three_lines(&[(1, 2), (2, 3), (1, 3)], [1.0, 0.0]);
        let (found, stack) = walk(&s, &sub, line);
        assert!(found);
        assert_eq!(stack.len(), 3);
        s.find_overdefined_angle_loops(&mut sub);
        assert_eq!(duplicates(&sub), [(1, 0)]);
        assert!(!walk(&s, &sub, line).0);
    }

    /// The line 3 is not parallel to the lines 1 and 2, thus the two PARALLELs of the line 3 do not count, and the walk
    /// finds no loop.
    #[test]
    fn a_loop_that_is_not_numerically_parallel_is_not_a_loop() {
        let (s, mut sub, _) = three_lines(&[(1, 2), (2, 3), (1, 3)], [0.6, 0.8]);
        s.find_overdefined_angle_loops(&mut sub);
        assert!(duplicates(&sub).is_empty());
    }

    /// The walk of `path_to_fixed` from the fixed line 1 goes through the two PARALLELs to the line 2 and the point 3,
    /// and gets back to no node with the flag: no loop, thus no duplicate.
    #[test]
    fn two_parallel_records_with_no_loop_give_no_duplicate() {
        let (mut s, mut sub, [l1, ..], d) = subdiagram();
        for &x in &d[..2] {
            s.d_nodes[x].kind = ConstraintKind::PARALLEL;
        }
        let f1: HashSet<VNode> = sub.v.iter().map(|r| r.node).collect();
        let mut stack = Vec::new();
        assert!(!s.path_to_fixed(&sub, l1, &mut stack, &mut AngleLoopFlags::default(), &f1));
        assert!(stack.is_empty());
        s.find_overdefined_angle_loops(&mut sub);
        assert!(duplicates(&sub).is_empty());
    }

    /// A loop of two PARALLELs between the fixed line 1 and the line 2 puts the two d nodes onto the stack. The two
    /// have the same type, thus the later v record is a duplicate of the earlier one.
    #[test]
    fn a_loop_of_two_parallels_makes_a_duplicate() {
        let (mut s, mut sub, [l1, l2, ..], d) = subdiagram();
        for &x in &d[..2] {
            s.d_nodes[x].kind = ConstraintKind::PARALLEL;
            let [first, second] = s.d_nodes[x].bonds;
            s.bonds[first].g_node = l1;
            s.bonds[second].g_node = l2;
        }
        let k = s.globals.apply_state.slot();
        let line_1 = s.geometry(l1).slots.slots[k];
        s.geometry_mut(l2).slots.slots[k] = line_1;
        s.geometry_mut(l2).cached = s.geometry(l1).cached;
        s.find_overdefined_angle_loops(&mut sub);
        let [a, b] = [d[0], d[1]].map(|x| sub.v.iter().position(|r| r.node == VNode::D(x)).expect("a record"));
        let (first, second) = (a.min(b), a.max(b));
        assert_eq!(
            duplicates(&sub),
            [(second, i32::try_from(first).expect("a small index"))]
        );
    }

    #[test]
    fn a_frozen_fixed_line_gives_no_walk() {
        let (mut s, mut sub, line) = three_lines(&[(1, 2), (2, 3), (1, 3)], [1.0, 0.0]);
        s.g_nodes[line].fixed = FixedState::FROZEN;
        s.find_overdefined_angle_loops(&mut sub);
        assert!(duplicates(&sub).is_empty());
    }
}
