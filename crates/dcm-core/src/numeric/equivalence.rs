//! The equivalences of a subdiagram (`DCM2_subdiagram::remove_equivalences`, 0xac21a0): a component of a record that
//! a concentric constraint makes equal to a component of a different record gets that record as its owner
//! (`ng_comp`, +24).
//!
//! # The measured path of `o4_tangent_circles` (task N.3, with `gdb`)
//!
//! In each of the three calls of `process_for_resolve`, the original does these calls in this sequence:
//!
//! 1. `remove_equivalence_with(line 1, 0, a3, a4)` and `remove_equivalence_with(point 4, 0, a3, a4)`, each one with
//!    `DCM2_equivalences_sorter::add(j, false, 0.0)`. `sort` does not sort.
//! 2. `remove_fixed_equivalence_with(line 1, 1)`: `a_concentric_geometry(point 4)` and `concentric(point 4, line 1)`.
//!    Then `remove_fixed_equivalence_with(point 4, 2)`.
//! 3. `remove_equivalence_with(line 1, 0, null, null)`: `a_concentric_geometry(circle 2)` and `concentric(circle 2,
//!    line 1)`.
//! 4. `remove_equivalence_with(point 4, 0, null, null)`: `concentric(circle 2, point 4)` is true, then
//!    `equivalence_path_between(point 4, circle 2, 1)` and `DCM2_gm_make_concentric(circle 2, point 4)`.
//!
//! `can_make_identical` and `concentric_set_solved` do not run.

use d3u::geom::Vec2;
use d3u::maths;
use dcm_frustum::app::Application;

use super::children::{Record, index_record};
use super::components::owner_component;
use super::subdiagram::{NumericG, Subdiagram};
use crate::branch;
use crate::measure::roots::lines_relation;
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::list::nodes_of;
use crate::model::transform::Transform2d;
use crate::system::System;
use crate::system::failure::rig::geometries_parallel;
use crate::system::nodes::{FixedState, GNode};

/// The type bits that are not a geometry (0xA703800).
const NOT_GEOMETRY_BITS: u32 = 0x0A70_3800;

/// The type bits of a set (0x4000380).
const SET_TYPE_BITS: u32 = 0x0400_0380;

/// The types of `DCM2_g_node::a_concentric_geometry` (0x5913b0): the bits of 0x2100D, that is 0, 2, 3, 12, and 17.
const CONCENTRIC_TYPES: u32 = 0x2_100D;

/// The bond type 1 of `equivalence_path_between`: a concentric bond.
const CONCENTRIC_BOND: i32 = 1;

/// The factor of the tolerance of `concentric_set_solved` (0xaadad0): the double at 0xba80f0.
const CONCENTRIC_SET_FACTOR: f64 = 2.25;

/// The state 1 of the record +56 (`concentric_set_solved`, 0xaadad0): the concentric set is solved.
const CONCENTRIC_SET_SOLVED: i32 = 1;

/// The state 2 of the record +56 (`concentric_set_solved`, 0xaadad0): the concentric set is not solved.
const CONCENTRIC_SET_NOT_SOLVED: i32 = 2;

impl Record {
    /// The record with the index +64 of a record: `i + 1` for the member `i`, and `!j` for the fixed neighbour `j`.
    /// `None` for 0. O(1).
    #[must_use]
    pub fn of_index(index: i32) -> Option<Self> {
        match index {
            0 => None,
            i if i > 0 => usize::try_from(i - 1).ok().map(Self::Member),
            i => usize::try_from(!i).ok().map(Self::Fixed),
        }
    }
}

impl Subdiagram {
    /// The record of a reference. O(1).
    ///
    /// # Panics
    ///
    /// If the index is not in its array.
    #[must_use]
    pub fn record(&self, r: Record) -> &NumericG {
        match r {
            Record::Member(i) => &self.g[i],
            Record::Fixed(j) => &self.fixed[j],
        }
    }

    /// The record of a reference, to change. O(1).
    ///
    /// # Panics
    ///
    /// If the index is not in its array.
    pub fn record_mut(&mut self, r: Record) -> &mut NumericG {
        match r {
            Record::Member(i) => &mut self.g[i],
            Record::Fixed(j) => &mut self.fixed[j],
        }
    }

    /// The record of a g node: the g node +296, which `init_numeric_g` (0xab7f00) writes. `None` for a node that is
    /// not a member and not a fixed neighbour. O(n) in the records.
    #[must_use]
    pub fn record_of(&self, g: Id<GNode>) -> Option<Record> {
        if let Some(i) = self.g.iter().position(|r| r.node == g) {
            return Some(Record::Member(i));
        }
        self.fixed.iter().position(|r| r.node == g).map(Record::Fixed)
    }

    /// `*ng_comp(r, c) = owner`: the component `c` of the record `r` gets the owner with the index `owner` (+64).
    /// O(1).
    pub fn set_owner(&mut self, r: Record, c: usize, owner: i32) {
        let record = self.record_mut(r);
        record.owners[c] = owner;
        record.owned[c] = owner == record.index;
    }
}

/// `DCM2_g_node::a_concentric_geometry()` (0x5913b0) for a type: the types 0, 2, 3, 12, and 17. O(1).
#[must_use]
pub fn a_concentric_type(kind: i32) -> bool {
    u32::try_from(kind).is_ok_and(|t| t <= 17 && (CONCENTRIC_TYPES >> t) & 1 != 0)
}

impl<F: Application> System<F> {
    /// `DCM2_g_node::concentric(other)` (0x48d0f0): the concentric class (+152) of `a` is not 0, and `b` has the same
    /// class. O(1).
    pub(super) fn concentric_classes(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let class = self.g_nodes[a].classes[1];
        class != 0 && self.g_nodes[b].classes[1] == class
    }

    /// `DCM2_g_node::perpendicular(other)` (0x48d0d0): the parallel class (+148) of `a` is not 0, and the sum of the
    /// two classes is 0. O(1).
    pub(crate) fn perpendicular_classes(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let class = self.g_nodes[a].classes[0];
        class != 0 && self.g_nodes[b].classes[0].wrapping_add(class) == 0
    }

    /// `DCM2_g_node::equal_radius(other, false)` (0x48d110): two circle types (2 or 12, or the same type), and the
    /// equal radius class (+156) of `a` is not 0 and equal to the class of `b`. O(1).
    pub(crate) fn equal_radius_classes(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let (ta, tb) = (self.geometry(a).kind.0, self.geometry(b).kind.0);
        let circle = |t: i32| matches!(t, 2 | 12);
        if !(ta == tb || (circle(ta) && circle(tb))) {
            return false;
        }
        let class = self.g_nodes[a].classes[2];
        class != 0 && self.g_nodes[b].classes[2] == class
    }

    /// The point or the centre of a geometry: geometry slot 169 (`value(true)`). O(1).
    ///
    /// # Panics
    ///
    /// For a line, and for the panics of [`Self::numeric_geometry`].
    fn centre_value(&self, g: Id<GNode>) -> Vec2 {
        match self.numeric_geometry(&NumericG::new(g)).value {
            GeometryValue::Point { position } => position,
            GeometryValue::Circle { centre, .. } => centre,
            // Slot 169 of an ellipse (`DCM2_ellipse::value`, 0x43eb00) is `ellipse_centre(true)` (0x43ea70).
            GeometryValue::Ellipse { centre, .. } => centre,
            value => panic!("value(true) of {value:?} (DCM2_t_make_concentric, 0xb1f370) is not in the slice"),
        }
    }

    /// `DCM2_subdiagram::concentric_set_solved(a)` (0xaadad0): `true` if each record of the concentric class of the
    /// record `a` has its centre near the centre of `a`. O(n) in the records.
    ///
    /// The tolerance is `sqrt(Lg · L / E) · 2.25`, with Lg the linear accuracy (g2 globals +88), L the linear
    /// resolution (manager globals +88), and E the relative tolerance (+104). The loop goes from the last fixed
    /// neighbour to the first, then through the members. A record is in the set if `DCM2_g_node::concentric(record,
    /// a)` is true. The record `a` is in its own set.
    ///
    /// 1. The first record of the set gives the result of an earlier call (+56): 1 gives `true`, and 2 gives `false`.
    /// 2. For each record of the set: if the length of the difference of the two centres (slot 169, `value(true)`) is
    ///    more than the tolerance (`ja`), the first record gets 2, and the result is `false`.
    /// 3. Else the first record gets 1, and the result is `true`. With no record in the set, the result is also
    ///    `true`.
    ///
    /// # Panics
    ///
    /// For a record of the set that is not a point and not a circle (slot 169 of a line).
    pub fn concentric_set_solved(&self, s: &mut Subdiagram, a: Record) -> bool {
        let res = &self.globals.resolutions;
        let tolerance = maths::sqrt(self.globals.linear_accuracy * res.linear / res.relative) * CONCENTRIC_SET_FACTOR;
        let a_node = s.record(a).node;
        let centre = self.centre_value(a_node);
        let order: Vec<Record> = (0..s.fixed.len())
            .rev()
            .map(Record::Fixed)
            .chain((0..s.g.len()).map(Record::Member))
            .collect();
        let mut first = None;
        for r in order {
            let node = s.record(r).node;
            if !self.concentric_classes(node, a_node) {
                continue;
            }
            let first_record = match first {
                Some(f) => f,
                None => match s.record(r).concentric_set {
                    CONCENTRIC_SET_SOLVED => return true,
                    CONCENTRIC_SET_NOT_SOLVED => return false,
                    _ => *first.insert(r),
                },
            };
            if (self.centre_value(node) - centre).length() > tolerance {
                s.record_mut(first_record).concentric_set = CONCENTRIC_SET_NOT_SOLVED;
                return false;
            }
        }
        if let Some(f) = first {
            s.record_mut(f).concentric_set = CONCENTRIC_SET_SOLVED;
        }
        true
    }

    /// `DCM2_gm_make_concentric(a1, a2)` (0x5c6d10) with `DCM2_t_make_concentric` (0xb1f370): `g` moves by
    /// `c2 − c1`, with c1 and c2 the centres (slot 169) of `g` and `to`. Geometry slot 38 applies the transform. O(1).
    pub fn make_concentric(&mut self, g: Id<GNode>, to: Id<GNode>) {
        let c1 = self.centre_value(g);
        let c2 = self.centre_value(to);
        let mut t = Transform2d::IDENTITY;
        t.then_translate(c2 - c1);
        self.gm_transform(g, &t);
    }

    /// The sort of the equivalences in `process_for_resolve` (0xac7e40), before `remove_equivalences`. O(n²) in the
    /// records.
    ///
    /// `DCM2_equivalences_sorter::re_initialise` (0x493eb0). For each fixed neighbour `j`,
    /// `remove_equivalence_with(j, 0, a3, a4)` gives a flag and a value, and `add` (0x493ef0) stores them. A value
    /// with an absolute value above manager globals +104 makes `sort` (0x493f40) sort the records. Without a sort,
    /// `ordered_index` (0x493f70) gives the order of the array.
    ///
    /// # Panics
    ///
    /// For a value that makes the sorter sort (`D3U_heapsort`), and for the panics of
    /// [`Self::remove_equivalence_with`].
    pub fn sort_equivalences(&mut self, s: &mut Subdiagram) {
        let relative = self.globals.resolutions.relative;
        for j in 0..s.fixed.len() {
            let (_, value) = self.remove_equivalence_with(s, Record::Fixed(j), 0, true);
            assert!(
                value.abs() <= relative,
                "the sort of DCM2_equivalences_sorter (0x493f40) is not in the slice"
            );
        }
    }

    /// `DCM2_subdiagram::remove_equivalences()` (0xac21a0). O(n² + n·b) in the records and the bonds.
    ///
    /// 1. `remove_fixed_equivalence_with(j, j + 1)` for each fixed neighbour.
    /// 2. `remove_equivalence_with(j, 0, null, null)` for each fixed neighbour, in the order of the sorter
    ///    ([`Self::sort_equivalences`]).
    /// 3. With two members or more: `remove_equivalence_with(i, i + 1, null, null)` for each member `i` (except the
    ///    last) with no active dependees and with freedoms.
    /// 4. `process_fixed_radius_circles` runs only with "use best code" (manager globals +19).
    /// 5. Each bond of each member gets `DCM2_dynamic_root_update` (0x439b20, through `DCM2_h_node_list::apply`).
    ///
    /// # Panics
    ///
    /// For "use best code", and for the panics of the steps.
    pub fn remove_equivalences(&mut self, s: &mut Subdiagram) {
        for j in 0..s.fixed.len() {
            self.remove_fixed_equivalence_with(s, j, j + 1);
        }
        for j in 0..s.fixed.len() {
            let _ = self.remove_equivalence_with(s, Record::Fixed(j), 0, false);
        }
        if s.g.len() > 1 {
            for i in 0..s.g.len() - 1 {
                // `g_has_active_dependees` is false in the slice.
                if self.n_freedoms(s.g[i].node) != 0 {
                    let _ = self.remove_equivalence_with(s, Record::Member(i), i + 1, false);
                }
            }
        }
        assert!(
            !self.globals.use_best_code,
            "process_fixed_radius_circles (remove_equivalences, 0xac21a0) is not in the slice"
        );
        let members: Vec<Id<GNode>> = s.g.iter().map(|r| r.node).collect();
        for g in members {
            for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
                self.d_dynamic_root_update(self.bonds[h].d_node);
            }
        }
    }

    /// `DCM2_subdiagram::set_anti_coi(record)` (0xaae7f0) for the member `i`. O(1).
    ///
    /// The function acts only for a line (type 1) whose component 0 has a member record (+64 ≥ 0) as its owner. Then
    /// `DCM2_dm_lines_root(line, owner)` (0x38cb40, [`lines_relation`] of the directions, slot 172 with `(true, true)`,
    /// with the angular resolution A) gives the byte +120 of the numeric geometry: the byte of the owner record, or
    /// its opposite for the root 2 (anti-aligned). A child record of a line gets its parent as the owner of its
    /// component 0 (`remove_children`, 0xac7520).
    ///
    /// # Panics
    ///
    /// With "use best code": `relative_alignment` (0x3b9700) is not in the port.
    pub fn set_anti_coi(&self, s: &mut Subdiagram, i: usize) {
        let r = &s.g[i];
        if self.geometry(r.node).kind.0 != 1 || r.owned[0] || r.owners[0] < 0 {
            return;
        }
        assert!(
            !self.globals.use_best_code,
            "relative_alignment (0x3b9700) of set_anti_coi (0xaae7f0) with \"use best code\" comes with task N.6 (part b)"
        );
        let owner = s.record(index_record(r.owners[0]));
        let view = self.bond_globals().view;
        let d1 = self.bond_geometry(r.node).direction(&view);
        let d2 = self.bond_geometry(owner.node).direction(&view);
        let root = lines_relation(d1, d2, self.globals.resolutions.angular);
        let reversed = owner.reversed != (root == 2);
        s.g[i].reversed = reversed;
    }

    /// `DCM2_subdiagram::find_dof(record, c)` (0xaa3b90): a component with a different owner gets the column (+16) and
    /// the fixed type (+40) of the related component of the owner. O(1).
    ///
    /// [`owner_component`] gives the related component: the angle, scale, and offset components of the owner for
    /// those components of the record, else the same number. `comp` (0x74d390) of a number that is not a component
    /// gives the component 0, and `fixed_type` (0x74d3d0) gives 0. In `p4_linear_pattern_numeric` (measured with
    /// `gdb`), the angle component 1 of the linear pattern gets the column −4 and the fixed type 1 of its line.
    ///
    /// # Panics
    ///
    /// For the panics of [`owner_component`].
    pub fn find_dof(&self, s: &mut Subdiagram, i: usize, c: usize) {
        self.find_dof_of(s, Record::Member(i), c);
    }

    /// `find_dof(record, c)` (0xaa3b90) for a member or a fixed neighbour: refer to [`Self::find_dof`]. The fixed
    /// loop of `process_for_resolve` (0xac7e40) calls it for a component of a fixed neighbour that has a different
    /// owner. O(1).
    ///
    /// # Panics
    ///
    /// As [`Self::find_dof`].
    pub fn find_dof_of(&self, s: &mut Subdiagram, record: Record, c: usize) {
        let r = s.record(record);
        if r.owned[c] {
            return;
        }
        let owner = Record::of_index(r.owners[c]).expect("an owner is a record");
        let (node, owner_node) = (r.node, s.record(owner).node);
        let (kind, other) = (self.geometry(node).kind, self.geometry(owner_node).kind);
        let angles = (
            self.subdiagram_angle_component(s, node),
            self.subdiagram_angle_component(s, owner_node),
        );
        let (v, angle_reversed) = owner_component(kind, other, i32::try_from(c).unwrap_or(i32::MAX), angles);
        if angle_reversed {
            // The byte +52 of the record and of each record of its list +32 (the records with the record as their
            // parent, +60: `add_child`, 0x74da50).
            let index = s.record(record).index;
            s.record_mut(record).angle_reversed = true;
            for child in s.g.iter_mut().chain(s.fixed.iter_mut()) {
                if index != 0 && child.children == index {
                    child.angle_reversed = true;
                }
            }
        }
        let o = s.record(owner);
        assert!(
            !o.columns.is_empty(),
            "find_dof (0xaa3b90) with an owner that has no component reads the array +16 of the owner"
        );
        let k = usize::try_from(v).ok().filter(|&k| k < o.columns.len());
        let (column, fixed) = (o.columns[k.unwrap_or(0)], k.map_or(0, |k| o.fixed[k]));
        let r = s.record_mut(record);
        r.columns[c] = column;
        r.fixed[c] = fixed;
    }

    /// `DCM2_subdiagram::between_fixed_path_ok(a, b, bond_type)` (0xaae270): `true` if the equivalence of two fixed
    /// neighbours can use their fixed positions. O(b) in the active bonds of `a`.
    ///
    /// Outside the diagnostic mode (+177), or if no node is frozen (+140 = 1), the result is `true`. Else an active
    /// bond of `a` (the active count +16 of the list +168, from the head) must join `a` to `b` with a d node that is
    /// not a system d node (slot 129, `system(false)`) and that has the bit `bond_type` in its property bits (+284).
    pub fn between_fixed_path_ok(&self, s: &Subdiagram, a: Id<GNode>, b: Id<GNode>, bond_type: i32) -> bool {
        let frozen = |g: Id<GNode>| self.g_nodes[g].fixed == FixedState::FROZEN;
        if !s.diagnostic || !(frozen(a) || frozen(b)) {
            return true;
        }
        let active = usize::try_from(self.g_nodes[a].bond_counts.0[0]).unwrap_or(0);
        nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[a].bonds)
            .into_iter()
            .take(active)
            .any(|h| {
                let d = self.bonds[h].d_node;
                let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
                !self.d_system(d) && (self.d_nodes[d].properties >> bond_type) & 1 != 0 && self.bonds[pair].g_node == b
            })
    }

    /// `DCM2_subdiagram::check_accuracy(a, b, type)` (0xaade90) for the types 4 (parallel) and 5 (perpendicular).
    /// O(1).
    ///
    /// The test runs only if the two nodes are fixed (+140 = 0). Two geometries that are parallel
    /// (`DCM2_geometries_parallel`, 0x5c00e0) or perpendicular (`DCM2_geometries_perpendicular`, 0x5c0160: E > |d1 ·
    /// d2|) with the linear accuracy and E (10ε) give nothing more. The directions are slot 172 with `(true, true)`.
    ///
    /// # Panics
    ///
    /// For two fixed geometries that are not parallel or not perpendicular: the tail (`store_all_active` and the
    /// byte +360) is not in the slice.
    pub fn check_accuracy(&self, a: Id<GNode>, b: Id<GNode>, kind: i32) {
        if self.g_nodes[a].fixed != FixedState::FIXED || self.g_nodes[b].fixed != FixedState::FIXED {
            return;
        }
        let view = self.bond_globals().view;
        let (ga, gb) = (self.bond_geometry(a), self.bond_geometry(b));
        let relative = self.globals.resolutions.relative;
        let ok = match kind {
            4 => geometries_parallel(&ga, &gb, relative, &view),
            5 => {
                let (db, da) = (gb.direction(&view), ga.direction(&view));
                !branch::jbe(relative, da.dot(db).abs())
            }
            _ => return,
        };
        assert!(
            ok,
            "the tail of check_accuracy (0xaade90) for two fixed geometries is not in the slice"
        );
    }

    /// `DCM2_subdiagram::remove_fixed_equivalence_with(record, start)` (0xabf460) for the slice: the fixed neighbour
    /// `j` against each fixed neighbour from `start`. O(n) in the fixed neighbours.
    ///
    /// A fixed neighbour `k` with no owned component, or that is not a geometry, gives nothing. For the others, `b`
    /// is the node of `k` and `a` the node of `j`:
    ///
    /// 1. The identity: the identity class (+144) of `a` is more than 0, `b` has it, and
    ///    [`Self::between_fixed_path_ok`] of (a, b, 2). Each component of `b` below the count of `a` gets the owner of
    ///    the component of `a`. Then the next `k`.
    /// 2. The angle: `b` is angular (`an_angular_geometry(true)`) and owns its angle component. If `b` is parallel to
    ///    `a` (+148) and `between_fixed_path_ok(b, a, 3)`, [`Self::check_accuracy`] with 4. Else if the two are
    ///    perpendicular and `between_fixed_path_ok(b, a, 3)`, `check_accuracy` with 5. Then the angle component of `b`
    ///    gets the owner of the angle component of `a`.
    /// 3. The centre: a concentric geometry `b` that owns the component 0, with the concentric class of `a` and
    ///    `between_fixed_path_ok(b, a, 1)`: the components 0 and 1 of `b` get the owners of `a`.
    /// 4. The radius: two circles (type 2) with one equal radius class, the component 2 owned, and
    ///    `between_fixed_path_ok(b, a, 4)`: the component 2 of `b` gets the owner of `a`.
    ///
    /// The offset data (slot 96) of each node of the slice is the base, which gives `false`.
    ///
    /// # Panics
    ///
    /// For a set or a geometry that is not a geometry at `j`, an angular parametric `b` (`a_regenerated_parametric`),
    /// an ellipse, a set `b`, and the panics of [`Self::check_accuracy`].
    pub fn remove_fixed_equivalence_with(&mut self, s: &mut Subdiagram, j: usize, start: usize) {
        let a = s.fixed[j].node;
        let bits = self.geometry(a).type_bit;
        assert!(
            bits & (NOT_GEOMETRY_BITS | SET_TYPE_BITS) == 0,
            "remove_fixed_equivalence_with (0xabf460) of a set or a geometry that is not a geometry is not in the slice"
        );
        let a_angle = self.subdiagram_angle_component(s, a);
        for k in start..s.fixed.len() {
            let b = s.fixed[k].node;
            if self.geometry(b).type_bit & NOT_GEOMETRY_BITS != 0 || !s.fixed[k].owned.iter().any(|&o| o) {
                continue;
            }
            let class = self.g_nodes[a].identity_class;
            if class > 0 && self.g_nodes[b].identity_class == class && self.between_fixed_path_ok(s, a, b, 2) {
                let n = s.fixed[j].owners.len().min(s.fixed[k].owners.len());
                for c in 0..n {
                    let owner = s.fixed[j].owners[c];
                    s.set_owner(Record::Fixed(k), c, owner);
                }
                continue;
            }
            let (ta, tb) = (self.geometry(a).kind.0, self.geometry(b).kind.0);
            assert!(
                !(4..=6).contains(&tb),
                "an_angular_geometry(true) of a parametric (remove_fixed_equivalence_with, 0xabf460) is not in the slice"
            );
            let b_angle = usize::try_from(self.subdiagram_angle_component(s, b)).ok();
            if let Some(c) = b_angle.filter(|&c| c < s.fixed[k].owned.len() && s.fixed[k].owned[c])
                && self.an_angular_geometry(b)
            {
                let kind = if self.same_parallel_class(b, a) && self.between_fixed_path_ok(s, b, a, 3) {
                    Some(4)
                } else if self.perpendicular_classes(b, a) && self.between_fixed_path_ok(s, b, a, 3) {
                    Some(5)
                } else {
                    None
                };
                if let Some(kind) = kind {
                    self.check_accuracy(b, a, kind);
                    let owner = s.fixed[j].owners[usize::try_from(a_angle).expect("a has an angle component")];
                    s.set_owner(Record::Fixed(k), c, owner);
                }
            }
            if a_concentric_type(tb)
                && s.fixed[k].owned[0]
                && self.concentric_classes(b, a)
                && self.between_fixed_path_ok(s, b, a, 1)
            {
                let owners = [s.fixed[j].owners[0], s.fixed[j].owners[1]];
                s.set_owner(Record::Fixed(k), 0, owners[0]);
                s.set_owner(Record::Fixed(k), 1, owners[1]);
            }
            if ta == 2
                && tb == 2
                && self.equal_radius_classes(a, b)
                && s.fixed[k].owned[2]
                && self.between_fixed_path_ok(s, b, a, 4)
            {
                let owner = s.fixed[j].owners[2];
                s.set_owner(Record::Fixed(k), 2, owner);
            }
            assert!(
                ta != 3 && self.geometry(b).type_bit & SET_TYPE_BITS == 0,
                "remove_fixed_equivalence_with (0xabf460) of an ellipse or a set is not in the slice"
            );
        }
    }

    /// `DCM2_subdiagram::remove_equivalence_with(record, start, a3, a4)` (0xac0da0) for the slice: the record `a`
    /// against each member from `start`. With `measure` (a3 and a4 not null), the result is the pair (a4, a3), and
    /// nothing changes. O(n) in the members, plus the path search.
    ///
    /// For each member `i` that is a geometry and has an owned component:
    ///
    /// 1. Without `measure`, the identity branch ([`Self::identity_test`] and [`Self::identity_branch`]) makes the
    ///    member identical to `a`.
    /// 2. Two angular geometries with the angle component of the member owned ask the parallel and the
    ///    perpendicular classes ([`Self::angle_equivalence`]). With `measure`, a4 becomes `true`, and a3 gets the
    ///    value with the largest absolute value. Without `measure`, [`Self::angle_branch`] runs.
    /// 3. With `measure`, nothing more. Else (LABEL_73): a concentric geometry with the component 0 owned and the
    ///    same concentric class (+152) asks `equivalence_path_between(a, member, 1)`. With one member or with
    ///    [`Self::concentric_set_solved`], a path makes the member concentric ([`Self::make_concentric`]), sets +178,
    ///    and gives the components 0 and 1 the owners of `a`. The member record +88 gets `a`.
    /// 4. LABEL_74: two circles with the same equal radius class ask `path_enforcing_equivalence`. Ellipses and sets
    ///    have their own steps.
    ///
    /// The g node +120 is the base `DCM2_g_node_data`: slot 96 (`offset_node`) gives false, and slot 104 gives the g
    /// node (+8 of the data). The byte +368 is clear. The geometry functions of the steps (`DCM2_gm_make_identical`,
    /// `DCM2_gm_make_concentric`, and the radii) take the geometry of [`Self::equivalence_geometry`] of the two
    /// records. A child record owns no component, thus the loop skips it as a member.
    ///
    /// # Panics
    ///
    /// For each step that asks a function that the port does not have: `remove_no_geometry_equivalence_with`,
    /// `remove_set_equivalence_with`, `path_enforcing_equivalence` of the equal radius step, the ellipses, the sets,
    /// and "use best code".
    pub fn remove_equivalence_with(
        &mut self,
        s: &mut Subdiagram,
        a: Record,
        start: usize,
        measure: bool,
    ) -> (bool, f64) {
        let a_node = s.record(a).node;
        let bits = self.geometry(a_node).type_bit;
        if bits & NOT_GEOMETRY_BITS != 0 {
            // `remove_no_geometry_equivalence_with` (0xabfc60) of a public variable: slot 269 (`equal_scalar`,
            // 0x277520) and slot 279 (`t_node`, 0x2775c0) of the vtable 0xde12c8 are the base functions, which give
            // null (read with `gdb`). Thus nothing changes. Slot 269 of an equal size (`DCM2_equal_dist`, vtable
            // 0xdc6670) is `DCM2_equal_scalar::equal_scalar` (0x489d20), which gives the node.
            if !measure && self.g_nodes[a_node].equal_size.is_some() {
                self.remove_equal_scalar_equivalence_with(s, a, start);
                return (false, 0.0);
            }
            assert!(
                measure || self.is_public_variable(a_node),
                "remove_no_geometry_equivalence_with (remove_equivalence_with, 0xac0da0) is not in the slice"
            );
            return (false, 0.0);
        }
        assert!(
            bits & SET_TYPE_BITS == 0,
            "remove_set_equivalence_with (remove_equivalence_with, 0xac0da0) is not in the slice"
        );
        let mut query = (false, 0.0);
        for i in start..s.g.len() {
            let member = s.g[i].node;
            if self.geometry(member).type_bit & NOT_GEOMETRY_BITS != 0 || !s.g[i].owned.iter().any(|&o| o) {
                continue;
            }
            if !measure && self.identity_test(s, a, i) {
                self.identity_branch(s, a, i);
                continue;
            }
            if self.angle_branch(s, a, i, measure, &mut query) {
                continue;
            }
            if measure {
                continue;
            }
            self.concentric_step(s, a, i);
            self.equal_radius_step(s, a, i);
        }
        query
    }

    /// The geometry of a record for the geometry functions of `remove_equivalence_with` (0xac0da0, decompiled lines
    /// 93 to 112 and 144 to 163): the node of the parent record (+60), if the record has a parent and its node is
    /// not unmovable (slot 94 with null) and not in a set (`my_set`). Else the node of the record. O(1).
    #[must_use]
    pub fn equivalence_geometry(&self, s: &Subdiagram, r: Record) -> Id<GNode> {
        let record = s.record(r);
        if record.children == 0 || self.unmovable(record.node) || self.my_set(record.node).is_some() {
            return record.node;
        }
        s.record(index_record(record.children)).node
    }

    /// `DCM2_subdiagram::remove_equal_scalar_equivalence_with(record, start)` (0xabfb20) of the equal size of the
    /// record `a`. O(n) in the members.
    ///
    /// With the component 0 of `a` owned, each member from `start` whose slot 268 (`equal_scalar`) is not null (an
    /// equal size) and whose component 0 is owned goes to `equal_equal_scalar` with `a`. Only a `true` changes the
    /// member: its component 0 gets the owner of `a`, its size becomes `sign · size(a)`, its record +80 gets `a`, and
    /// the byte +120 of its numeric geometry gets `sign == −1`.
    ///
    /// # Panics
    ///
    /// Where [`Self::equal_equal_scalar`] panics.
    fn remove_equal_scalar_equivalence_with(&self, s: &Subdiagram, a: Record, start: usize) {
        let ra = s.record(a);
        if !ra.owned.first().copied().unwrap_or(false) {
            return;
        }
        for i in start..s.g.len() {
            let member = s.g[i].node;
            if self.g_nodes[member].equal_size.is_none() || !s.g[i].owned.first().copied().unwrap_or(false) {
                continue;
            }
            self.equal_equal_scalar(ra.node, member);
        }
    }

    /// `DCM2_subdiagram::equal_equal_scalar(a, b, &sign)` (0xabee50): `false` if the identity class (+144) of `a` is
    /// 0 or less, or is not the class of `b`. O(1).
    ///
    /// In the last chance of `x2_comsol_polygon` (step 633), the two equal sizes of the records have the identity
    /// classes 4 and 3 in the port, thus the result is `false`.
    ///
    /// # Panics
    ///
    /// For two equal sizes of one identity class: the walk `equivalence_path_between(a, b, 2, flag, stack, false,
    /// false)` (0xab3560) with a stack of the d nodes, and the sign from the roots of their dimension data, come with
    /// task N.3.
    fn equal_equal_scalar(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let class = self.g_nodes[a].identity_class;
        if class <= 0 || class != self.g_nodes[b].identity_class {
            return false;
        }
        panic!("the path of two equal sizes of one identity class in equal_equal_scalar (0xabee50) comes with task N.3")
    }

    /// LABEL_73 of `remove_equivalence_with` (0xac0da0): the member `i` gets the centre of the record `a`. O(b) in
    /// the bonds of `a`.
    fn concentric_step(&mut self, s: &mut Subdiagram, a: Record, i: usize) {
        let (a_node, member) = (s.record(a).node, s.g[i].node);
        if !(a_concentric_type(self.geometry(member).kind.0)
            && s.g[i].owned[0]
            && self.concentric_classes(member, a_node))
        {
            return;
        }
        let (ta, tm) = (self.geometry(a_node).kind.0, self.geometry(member).kind.0);
        assert!(
            !self.globals.use_best_code,
            "the concentric step of remove_equivalence_with (0xac0da0) with \"use best code\" is not in the slice"
        );
        if (ta == 2 && tm == 12) || (ta == 12 && tm == 2) {
            return;
        }
        if !self.equivalence_path_between(s, a_node, member, CONCENTRIC_BOND) {
            return;
        }
        if s.g.len() != 1 && !self.concentric_set_solved(s, a) {
            return;
        }
        let (to, moved) = (
            self.equivalence_geometry(s, a),
            self.equivalence_geometry(s, Record::Member(i)),
        );
        self.make_concentric(moved, to);
        s.modified = true;
        let owners = [s.record(a).owners[0], s.record(a).owners[1]];
        s.set_owner(Record::Member(i), 0, owners[0]);
        s.set_owner(Record::Member(i), 1, owners[1]);
        s.g[i].concentric_to = s.record(a).index;
    }

    /// LABEL_74 of `remove_equivalence_with` (0xac0da0): two circles with the same equal radius class. O(1).
    fn equal_radius_step(&self, s: &Subdiagram, a: Record, i: usize) {
        let (a_node, member) = (s.record(a).node, s.g[i].node);
        let (ta, tm) = (self.geometry(a_node).kind.0, self.geometry(member).kind.0);
        assert!(
            !(ta == 2 && tm == 2 && s.g[i].owned[2] && self.equal_radius_classes(a_node, member)),
            "path_enforcing_equivalence (remove_equivalence_with, 0xac0da0) is not in the slice"
        );
        assert!(
            ta != 3 && self.geometry(member).type_bit & SET_TYPE_BITS == 0,
            "the ellipse and set steps of remove_equivalence_with (0xac0da0) are not in the slice"
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::numeric::subdiagram::tests::{free_angle_lines, tangent_circles};
    use crate::system::nodes::VNode;

    #[test]
    fn a_record_index_gives_the_member_or_the_fixed_neighbour() {
        assert_eq!(Record::of_index(0), None);
        assert_eq!(Record::of_index(1), Some(Record::Member(0)));
        assert_eq!(Record::of_index(3), Some(Record::Member(2)));
        assert_eq!(Record::of_index(-1), Some(Record::Fixed(0)));
        assert_eq!(Record::of_index(-2), Some(Record::Fixed(1)));
    }

    #[test]
    fn the_concentric_types_are_the_point_the_circles_the_ellipse_and_17() {
        let types: Vec<i32> = (-1..30).filter(|&t| a_concentric_type(t)).collect();
        assert_eq!(types, [0, 2, 3, 12, 17]);
    }

    /// The subdiagram of the circle 2 alone, with the fixed line 1 and the fixed point 4, as in `seek_numerical` of
    /// `o4_tangent_circles`: the concentric 15 moves the circle 2 onto the point 4, and the centre components of the
    /// circle get the owner of the point 4.
    #[test]
    fn the_concentric_point_gives_the_centre_of_the_circle() {
        let (mut s, [l1, c2, _, p4], d, [r11, _]) = tangent_circles();
        let mut sub = Subdiagram::new(c2, true);
        s.collect_members(&mut sub);
        sub.g.retain(|r| r.node == c2);
        sub.v
            .retain(|r| matches!(r.node, VNode::D(x) if x == d[0] || x == d[3]) || r.node == VNode::R(r11));
        s.estimate_size(&mut sub);
        s.init_numerics(&mut sub);
        assert_eq!(sub.fixed.iter().map(|r| r.node).collect::<Vec<_>>(), [l1, p4]);
        s.geometry_mut(c2).cached = Some(GeometryValue::Circle {
            centre: Vec2::new(0.0, 1.2),
            radius: 1.0,
        });
        assert!(s.equivalence_path_between(&sub, p4, c2, CONCENTRIC_BOND));
        // The fixture has no partition, thus no concentric class: nothing changes.
        let before = sub.clone();
        s.remove_equivalences(&mut sub);
        assert_eq!(sub, before);
        // `prune` gives the circle 2 and the point 4 one concentric class (+152).
        s.g_nodes[c2].classes[1] = 5;
        s.g_nodes[p4].classes[1] = 5;
        s.remove_equivalences(&mut sub);
        assert_eq!(sub.g[0].owners, [-2, -2, 1]);
        assert_eq!(sub.g[0].owned, [false, false, true]);
        assert_eq!(sub.g[0].concentric_to, -2);
        assert!(sub.modified);
        assert_eq!(s.centre_value(c2), Vec2::new(0.0, 1.0));
        assert!(sub.fixed.iter().all(|r| r.owned.iter().all(|&o| o)));
    }

    /// The concentric set of the circle 2 and the point 4: the tolerance is `sqrt(Lg · L / E) · 2.25`. The first
    /// record of the set in the order of the loop is the last fixed neighbour, the point 4. It keeps the result.
    #[test]
    fn concentric_set_solved_compares_the_centres_and_keeps_the_result() {
        let (mut s, [l1, c2, _, p4], d, [r11, _]) = tangent_circles();
        let mut sub = Subdiagram::new(c2, true);
        s.collect_members(&mut sub);
        sub.g.retain(|r| r.node == c2);
        sub.v
            .retain(|r| matches!(r.node, VNode::D(x) if x == d[0] || x == d[3]) || r.node == VNode::R(r11));
        s.estimate_size(&mut sub);
        s.init_numerics(&mut sub);
        assert_eq!(sub.fixed.iter().map(|r| r.node).collect::<Vec<_>>(), [l1, p4]);
        // With no concentric class, the set is empty, and the result is `true` with no state.
        assert!(s.concentric_set_solved(&mut sub, Record::Member(0)));
        assert!(sub.g.iter().chain(&sub.fixed).all(|r| r.concentric_set == 0));
        s.g_nodes[c2].classes[1] = 5;
        s.g_nodes[p4].classes[1] = 5;
        let res = s.globals.resolutions;
        let tolerance = maths::sqrt(s.globals.linear_accuracy * res.linear / res.relative) * CONCENTRIC_SET_FACTOR;
        let p = s.centre_value(p4);
        let circle = |s: &mut System<_>, y: f64| {
            s.geometry_mut(c2).cached = Some(GeometryValue::Circle {
                centre: Vec2::new(p.x, p.y + y),
                radius: 1.0,
            });
        };
        circle(&mut s, 0.5 * tolerance);
        assert!(s.concentric_set_solved(&mut sub, Record::Member(0)));
        assert_eq!(
            (sub.fixed[1].concentric_set, sub.g[0].concentric_set),
            (CONCENTRIC_SET_SOLVED, 0)
        );
        // The second call gives the state of the point 4 and does not read the centres.
        circle(&mut s, 2.0 * tolerance);
        assert!(s.concentric_set_solved(&mut sub, Record::Member(0)));
        sub.fixed[1].concentric_set = 0;
        assert!(!s.concentric_set_solved(&mut sub, Record::Fixed(1)));
        assert_eq!(sub.fixed[1].concentric_set, CONCENTRIC_SET_NOT_SOLVED);
        assert!(!s.concentric_set_solved(&mut sub, Record::Member(0)));
    }

    /// Without a frozen node, or outside the diagnostic mode, the path is good. With a frozen node, an active bond
    /// of the first node to the second node with the bond type in the property bits makes the path good.
    #[test]
    fn between_fixed_path_ok_needs_a_bond_only_for_a_frozen_node() {
        let (mut s, [l1, l2, _, p4], d) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        assert!(s.between_fixed_path_ok(&sub, l1, p4, 3));
        sub.diagnostic = true;
        assert!(s.between_fixed_path_ok(&sub, l1, p4, 3));
        s.g_nodes[l1].fixed = FixedState::FROZEN;
        let angle = d
            .iter()
            .copied()
            .find(|&x| s.d_nodes[x].kind.0 == 1)
            .expect("the angle 10");
        s.d_nodes[angle].properties = 1 << 3;
        assert!(!s.between_fixed_path_ok(&sub, l1, l2, 2));
        assert!(s.between_fixed_path_ok(&sub, l1, l2, 3));
        assert!(!s.between_fixed_path_ok(&sub, l1, p4, 3));
    }

    /// Two fixed lines that are perpendicular need no more test. Two fixed lines at a different angle stop the port
    /// in the tail of `check_accuracy`. A node that is not fixed gives nothing.
    #[test]
    fn check_accuracy_of_two_fixed_perpendicular_lines() {
        let (mut s, [l1, l2, ..], _) = free_angle_lines();
        s.check_accuracy(l1, l2, 5);
        s.g_nodes[l2].fixed = FixedState::FIXED;
        let stop = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| s.check_accuracy(l1, l2, 5)));
        assert!(stop.is_err());
        s.geometry_mut(l2).cached = Some(GeometryValue::Line {
            point: Vec2::new(1.0, 1.0),
            direction: Vec2::new(0.0, 1.0),
        });
        s.check_accuracy(l1, l2, 5);
        s.check_accuracy(l1, l2, 6);
        let stop = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| s.check_accuracy(l1, l2, 4)));
        assert!(stop.is_err());
    }

    /// A component of a fixed neighbour with a different owner gets the column and the fixed type of the owner.
    #[test]
    fn find_dof_of_a_fixed_neighbour_copies_the_owner() {
        let (s, [_, l2, ..], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        s.collect_members(&mut sub);
        s.estimate_size(&mut sub);
        s.init_numerics(&mut sub);
        let point = sub
            .fixed
            .iter()
            .position(|r| s.geometry(r.node).kind.0 == 0)
            .expect("the fixed point 4");
        let member = sub
            .g
            .iter()
            .position(|r| s.geometry(r.node).kind.0 == 0)
            .expect("the point 3");
        sub.g[member].columns = vec![5, 6];
        sub.g[member].fixed = vec![0, 3];
        let owner = sub.g[member].index;
        sub.set_owner(Record::Fixed(point), 1, owner);
        s.find_dof_of(&mut sub, Record::Fixed(point), 0);
        s.find_dof_of(&mut sub, Record::Fixed(point), 1);
        assert_eq!(sub.fixed[point].columns[1], 6);
        assert_eq!(sub.fixed[point].fixed[1], 3);
        assert_eq!(sub.fixed[point].columns[0], sub.fixed[point].index);
    }

    /// The free angle lines have no equivalence: the records keep their owners.
    #[test]
    fn the_free_angle_lines_keep_their_owners() {
        let (mut s, [_, l2, ..], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        s.collect_members(&mut sub);
        s.estimate_size(&mut sub);
        s.init_numerics(&mut sub);
        let before = sub.clone();
        s.remove_equivalences(&mut sub);
        assert_eq!(sub, before);
    }

    /// The class tests: the perpendicular classes have the sum 0, and the equal radius classes are equal.
    #[test]
    fn the_perpendicular_and_the_equal_radius_classes() {
        let (mut s, [l1, c2, c3, p4], _, _) = tangent_circles();
        assert!(!s.perpendicular_classes(l1, p4) && !s.equal_radius_classes(c2, c3));
        s.g_nodes[l1].classes[0] = 4;
        s.g_nodes[p4].classes[0] = -4;
        s.g_nodes[c2].classes[2] = 6;
        s.g_nodes[c3].classes[2] = 6;
        s.g_nodes[p4].classes[2] = 6;
        assert!(s.perpendicular_classes(l1, p4) && s.equal_radius_classes(c2, c3));
        assert!(!s.equal_radius_classes(c2, p4));
    }

    /// `set_anti_coi` of a line whose component 0 has a member owner copies the byte +120 of the owner, or its opposite
    /// for an anti-aligned owner. `find_dof` copies the column and the fixed type of the owner.
    #[test]
    fn set_anti_coi_of_a_line_and_find_dof() {
        let (sub_s, [_, l2, p3, _], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        sub_s.collect_members(&mut sub);
        sub_s.estimate_size(&mut sub);
        sub_s.init_numerics(&mut sub);
        let line = sub.g.iter().position(|r| r.node == l2).expect("the line 2");
        let point = sub.g.iter().position(|r| r.node == p3).expect("the point 3");
        sub_s.set_anti_coi(&mut sub, line);
        assert!(!sub.g[line].reversed);
        sub.g[point].columns = vec![7, 8];
        sub.g[point].fixed = vec![2, 3];
        let owner = sub.g[point].index;
        let mut copy = sub.clone();
        copy.g.push(copy.g[point].clone());
        let last = copy.g.len() - 1;
        copy.set_owner(Record::Member(last), 1, owner);
        sub_s.find_dof(&mut copy, last, 1);
        assert_eq!((copy.g[last].columns[1], copy.g[last].fixed[1]), (8, 3));
        // The line 2 against itself as the owner: the root 1 keeps the byte of the owner.
        let own = sub.g[line].index;
        sub.set_owner(Record::Member(line), 0, own);
        sub.g[line].owned[0] = false;
        sub.g[line].reversed = true;
        sub_s.set_anti_coi(&mut sub, line);
        assert!(sub.g[line].reversed);
        // The point 3 as the owner: its direction (0, 0) gives the root 1, thus the byte of the point.
        sub.set_owner(Record::Member(line), 0, owner);
        sub_s.set_anti_coi(&mut sub, line);
        assert!(!sub.g[line].reversed);
    }

    /// `make_concentric` moves the circle 3 onto the centre of the circle 2.
    #[test]
    fn make_concentric_moves_the_centre() {
        let (mut s, [_, c2, c3, _], _, _) = tangent_circles();
        s.make_concentric(c3, c2);
        assert_eq!(s.centre_value(c3), s.centre_value(c2));
    }
}
