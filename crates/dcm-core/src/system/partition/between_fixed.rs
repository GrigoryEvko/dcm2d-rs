//! The steps of `DCM2_between_fixed` after `add_identicals` in `partition()` (notes section 120.2, step 8):
//! `add_simple_constraints` (0x263aa0), `add_equivalents` (0x25d930), and `add_equivalents_to_sets` (0x2585d0).
//!
//! These steps make the between-fixed d nodes: a d node in `system_dimension_list` (+144) of main for each relation
//! between two fixed geometries. Each d node has bit 2 at +296, and a bond at the head of the bond list of each of
//! its two g nodes. The d nodes do not go into the origins of a g node, thus they get no partition number. But the
//! flood fill of `partition()` follows their bonds, thus they join the groups of their g nodes.
//!
//! The port does each list operation of the original: `ph` is slot 20 or 160 with no position (an insert at the
//! head), and `bulk` is `DCM2_node_list::move_to_list` (0x730b20, the target becomes reverse(source) ++ target).
//! With no relation, the result is the fixed circles, then the fixed lines, then the fixed points, each group in the
//! order of main, then the other nodes (measured in `k3b_fixed_order`).
//!
//! The slice: points, lines, and circles of the application, no drag, no set, no t node (manager globals byte +16
//! is 0), and the byte +32 of `DCM2_between_fixed` is 1 (`partition()` gives `true`).

use std::collections::HashSet;

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::measures::{lines_intersect, point_on_curve, tangent};
use crate::model::arena::Id;
use crate::model::dimension::DimensionData;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{Links, NodeList, move_all, move_to_list, move_to_tail, nodes_of};
use crate::system::System;
use crate::system::nodes::{DNode, FixedState, GNode};

/// The tangent types (`tangent_type`, the bits of the immediate 0x3C107E at 0x5c15d7): the types 1 to 6, 12, and 18
/// to 21.
const TANGENT_TYPES: u32 = 0x003C_107E;
/// The concentric types (`a_concentric_geometry`, the bits of 0x2100D): the types 0, 2, 3, 12, and 17.
const CONCENTRIC_TYPES: u32 = 0x0002_100D;
/// The flag word bit of a between-fixed d node (d +296 bit 1, the value 2).
const BETWEEN_FIXED: u32 = 2;
/// The flag word bit of an identity d node (d +296 bit 0): `set_identity`.
const IDENTITY: u32 = 1;
/// The point count and the line count from which `add_coincidents` uses the k-d tree (0x25af90).
const LARGE_MODEL: usize = 10_000;

/// Return `true` if the bit of the type `kind` is in `mask`.
fn has_type(mask: u32, kind: GeometryKind) -> bool {
    u32::try_from(kind.0).is_ok_and(|t| t < 32 && (mask >> t) & 1 != 0)
}

impl<F: Application> System<F> {
    /// Slot 20 or slot 160 with no position: put `g` at the head of `list`. O(1).
    fn ph(&mut self, g: Id<GNode>, list: Id<NodeList<GNode>>) {
        move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(list), None);
    }

    /// `DCM2_node_list::move_to_list` (0x730b20): `target` becomes reverse(`source`) ++ `target`. O(n).
    fn bulk(&mut self, source: Id<NodeList<GNode>>, target: Id<NodeList<GNode>>) {
        move_all(
            &mut self.g_nodes,
            &mut self.g_lists,
            source,
            Some(target),
            |n, l, x, t| move_to_list(n, l, x, t, None),
        );
    }

    /// A temporary g node list of the original (a `DCM2_ds_g_node_list` on the stack).
    fn temporary_list(&mut self) -> Id<NodeList<GNode>> {
        self.g_lists.insert(NodeList::new())
    }

    /// The destructor of a temporary list. The original lists are empty at their destructors.
    ///
    /// # Panics
    ///
    /// If the list holds a node.
    fn drop_list(&mut self, list: Id<NodeList<GNode>>) {
        assert!(
            self.g_lists[list].is_empty(),
            "a temporary list of DCM2_between_fixed is not empty"
        );
        self.g_lists.remove(list);
    }

    /// The value of a cached geometry.
    ///
    /// # Panics
    ///
    /// If the geometry has no cached value: the cache refresh reads each geometry before `partition()`.
    fn value(&self, g: Id<GNode>) -> GeometryValue {
        self.g_nodes[g]
            .geometry
            .cached
            .expect("a fixed geometry of partition() has a cached value")
    }

    /// `DCM2_g_node::set_flag_on_identicals` (0x5efc50): flag `g`, and through each identity d node (bit 0 at d +296)
    /// of its bonds, flag the other g node in the same way. The walk goes also through free nodes. O(nodes + bonds).
    fn flag_identicals(&self, g: Id<GNode>, flags: &mut HashSet<Id<GNode>>) {
        let mut stack = vec![g];
        while let Some(x) = stack.pop() {
            if !flags.insert(x) {
                continue;
            }
            for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[x].bonds) {
                if self.d_nodes[self.bonds[h].d_node].flags & IDENTITY == 0 {
                    continue;
                }
                if let Some(pair) = self.bonds[h].pair {
                    stack.push(self.bonds[pair].g_node);
                }
            }
        }
    }

    /// `DCM2_between_fixed::add_simple_constraints()` (0x263370): the coincidents and the tangents between the fixed
    /// geometries. `add_symmetries` (0x25b6e0) returns at once, because the byte +32 is 1. The list moves give
    /// main its order again. O(n) nodes, plus O(f²) pairs of fixed geometries.
    ///
    /// # Panics
    ///
    /// For `add_between_all_fixed` (0x262bc0, manager globals byte +19 "use best code" is set), and for a fixed
    /// geometry that is not a point, a line, or a circle.
    pub(super) fn add_simple_constraints(&mut self) {
        assert!(
            !self.globals.use_best_code,
            "add_between_all_fixed (0x262bc0) of the localised modes is not ported: task K.3"
        );
        let unknown = self.partitions[self.main].unknown;
        if self.g_lists[unknown].is_empty() {
            return;
        }
        let (fixed, temp) = (self.temporary_list(), self.temporary_list());
        while let Some(g) = self.g_lists[unknown].head() {
            let target = if self.g_nodes[g].fixed == FixedState::FIXED {
                fixed
            } else {
                temp
            };
            self.ph(g, target);
        }
        self.bulk(temp, unknown);
        let g_fixed = nodes_of(&self.g_nodes, &self.g_lists, fixed);
        for &g in &g_fixed {
            let kind = self.g_nodes[g].geometry.kind;
            assert!(
                matches!(kind, GeometryKind::POINT | GeometryKind::LINE | GeometryKind::CIRCLE),
                "the between-fixed constraints of a fixed geometry of type {} are not ported: task K.3",
                kind.0
            );
        }
        if g_fixed.len() >= 2 {
            self.add_coincidents(&g_fixed);
            self.add_tangents(&g_fixed);
        }
        self.bulk(fixed, unknown);
        self.drop_list(fixed);
        self.drop_list(temp);
    }

    /// `DCM2_between_fixed::add_coincidents` (0x262540): a coincident (type 6) for each fixed point on a fixed line,
    /// then for each fixed point on a fixed circle. `g_fixed` is the list "g_fixed" from its head. O(p·c).
    ///
    /// # Panics
    ///
    /// For the large model (more than 10000 points and more than 10000 lines, `add_fast_point_line_coincidents`).
    fn add_coincidents(&mut self, g_fixed: &[Id<GNode>]) {
        let of = |kind: GeometryKind| -> Vec<Id<GNode>> {
            g_fixed
                .iter()
                .copied()
                .filter(|&g| self.g_nodes[g].geometry.kind == kind)
                .collect()
        };
        let (points, lines, circles) = (
            of(GeometryKind::POINT),
            of(GeometryKind::LINE),
            of(GeometryKind::CIRCLE),
        );
        if points.is_empty() {
            return;
        }
        assert!(
            points.len() <= LARGE_MODEL || lines.len() <= LARGE_MODEL,
            "add_fast_point_line_coincidents (0x25af90) is not ported: task K.3"
        );
        self.add_point_curve_coincidents(&points, &lines);
        self.add_point_curve_coincidents(&points, &circles);
    }

    /// `DCM2_between_fixed::add_point_curve_coincidents(P, X)` (0x261c70): for each point p, then for each curve c,
    /// in the order of "g_fixed", a coincident (p, c) if p is on c (`DCM2_geometries_coincident`, 0x5c4ab0) and
    /// `valid_intersection_point(p, c)` is true. O(p·c·bonds).
    ///
    /// The flagged sets of the original skip the identicals of each point and of each curve with a coincident. The
    /// port stops for an identity d node at a fixed point, thus each set holds only its own node.
    ///
    /// # Panics
    ///
    /// For a fixed point with an identity d node (`stack_identicals` 0x606310 and `push_identicals` 0x5ef0b0 are
    /// not ported).
    fn add_point_curve_coincidents(&mut self, points: &[Id<GNode>], curves: &[Id<GNode>]) {
        if curves.is_empty() {
            return;
        }
        let linear = self.globals.resolutions.linear;
        for &p in points {
            assert!(
                !self.has_identity_bond(p),
                "the identicals of a fixed point in add_point_curve_coincidents (0x261c70) are not ported: task K.3"
            );
            let GeometryValue::Point { position } = self.value(p) else {
                unreachable!("the list of the points holds a point")
            };
            for &c in curves {
                if point_on_curve(position, self.value(c), linear) && self.valid_intersection_point(p, position, c) {
                    self.make_between_fixed(p, c, ConstraintKind::COINCIDENT);
                }
            }
        }
    }

    /// Return `true` if a bond of `g` has an identity d node (bit 0 at d +296). O(bonds).
    fn has_identity_bond(&self, g: Id<GNode>) -> bool {
        nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds)
            .into_iter()
            .any(|h| self.d_nodes[self.bonds[h].d_node].flags & IDENTITY != 0)
    }

    /// `DCM2_g_node_util::valid_intersection_point(p, c, null)` (0x604500): `true` if c is not a line. For a line,
    /// `false` if a coincident of p (type 6, also a between-fixed one) has a fixed line o that intersects c more than
    /// L from p. Parallel lines do not intersect. O(bonds).
    ///
    /// The original skips a line o in the identity class of c (g +144, which `prune_identity` writes). With no
    /// identity d node between two lines, only o = c is in that class, and the port skips it because a line does not
    /// intersect itself. Interpretation from the decompiled text. The same is true for the class test of
    /// `add_tangents`.
    fn valid_intersection_point(&self, p: Id<GNode>, position: Vec2, c: Id<GNode>) -> bool {
        let GeometryValue::Line { point, direction } = self.value(c) else {
            return true;
        };
        let r = &self.globals.resolutions;
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[p].bonds) {
            let d = &self.d_nodes[self.bonds[h].d_node];
            let Some(pair) = self.bonds[h].pair else {
                continue;
            };
            let o = self.bonds[pair].g_node;
            if d.kind != ConstraintKind::COINCIDENT || self.g_nodes[o].fixed != FixedState::FIXED {
                continue;
            }
            let GeometryValue::Line { point: q, direction: e } = self.value(o) else {
                continue;
            };
            if let Some(x) = lines_intersect(point, direction, q, e, r.angular)
                && (x - position).length() > r.linear
            {
                return false;
            }
        }
        true
    }

    /// `DCM2_g_node::no_really_active(g, false)` (0x5e44b0): `true` if g has no bond, or if each bond has a
    /// between-fixed d node. O(bonds).
    fn no_really_active(&self, g: Id<GNode>) -> bool {
        nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds)
            .into_iter()
            .all(|h| self.d_nodes[self.bonds[h].d_node].flags & BETWEEN_FIXED != 0)
    }

    /// `DCM2_between_fixed::add_tangents` (0x261000): a tangent (type 7) for each pair (i, j) of fixed curves, j after
    /// i in "g_fixed", that `DCM2_geometries_tangent` (0x5cd530) accepts. Two lines are never a pair, and two curves
    /// that have only between-fixed bonds are not a pair (the flag FA). The last node is never i. O(f²).
    fn add_tangents(&mut self, g_fixed: &[Id<GNode>]) {
        let kind = |s: &Self, g: Id<GNode>| s.g_nodes[g].geometry.kind;
        let (mut n, mut lines) = (0, 0);
        let mut run = false;
        for &g in g_fixed {
            if has_type(TANGENT_TYPES, kind(self, g)) {
                n += 1;
                lines += i32::from(kind(self, g) == GeometryKind::LINE);
                if n != 1 && n > lines {
                    run = true;
                    break;
                }
            }
        }
        if !run {
            return;
        }
        // The slice has only the types 1 and 2 in {1, 2, 3, 12}.
        let alone: HashSet<_> = g_fixed
            .iter()
            .copied()
            .filter(|&g| has_type(TANGENT_TYPES, kind(self, g)) && self.no_really_active(g))
            .collect();
        let linear = self.globals.resolutions.linear;
        let mut done = HashSet::new();
        for (index, &i) in g_fixed.iter().enumerate().take(g_fixed.len().saturating_sub(1)) {
            if done.contains(&i) || !has_type(TANGENT_TYPES, kind(self, i)) {
                continue;
            }
            self.flag_identicals(i, &mut done);
            let mut partners = HashSet::new();
            for &j in &g_fixed[index + 1..] {
                let both_curves = has_type(TANGENT_TYPES, kind(self, j))
                    && !(kind(self, i) == GeometryKind::LINE && kind(self, j) == GeometryKind::LINE);
                if partners.contains(&j) || !both_curves || (alone.contains(&i) && alone.contains(&j)) {
                    continue;
                }
                if tangent(self.value(i), self.value(j), linear) {
                    self.make_between_fixed(i, j, ConstraintKind::TANGENT);
                    self.flag_identicals(j, &mut partners);
                }
            }
        }
    }

    /// `DCM2_between_fixed::add_equivalents(main +144, false)` (0x25d930): the concentrics and the parallels between
    /// the fixed geometries, with the list moves that put the fixed circles first, then the lines, then the
    /// points. O(n) nodes, plus O(f²) pairs.
    ///
    /// The nodes of an identity class after the first one ("gfil", the test at 0x25de1a) get no test. They come
    /// after the other fixed nodes.
    pub(super) fn add_equivalents(&mut self) {
        let unknown = self.partitions[self.main].unknown;
        if self.g_lists[unknown].is_empty() {
            return;
        }
        let (fixed, temp, gfil) = (self.temporary_list(), self.temporary_list(), self.temporary_list());
        let mut counter = 1;
        while let Some(g) = self.g_lists[unknown].head() {
            self.g_nodes[g].number = counter;
            counter += 1;
            let target = if self.g_nodes[g].fixed == FixedState::FIXED {
                fixed
            } else {
                temp
            };
            self.ph(g, target);
        }
        self.bulk(temp, unknown);
        let mut flagged = HashSet::new();
        while let Some(g) = self.g_lists[fixed].head() {
            let target = if flagged.contains(&g) { gfil } else { temp };
            self.ph(g, target);
            self.flag_identicals(g, &mut flagged);
        }
        self.bulk(temp, fixed);
        self.add_concentrics(fixed);
        self.add_angular_constraints(fixed);
        self.bulk(gfil, fixed);
        self.bulk(fixed, unknown);
        for g in nodes_of(&self.g_nodes, &self.g_lists, unknown) {
            self.g_nodes[g].number = 0;
        }
        for list in [fixed, temp, gfil] {
            self.drop_list(list);
        }
    }

    /// `DCM2_between_fixed::add_concentrics(L)` (0x25d4a0): the lines go to "g_done", the circles stay in L, and the
    /// points go to "g_points" in the order of L. Then the points with the circles, and the circles with the circles
    /// (0x25ce40). At the end L is [the lines] ++ [the points and the circles with their partners]. O(f²).
    fn add_concentrics(&mut self, list: Id<NodeList<GNode>>) {
        if nodes_of(&self.g_nodes, &self.g_lists, list).len() < 2 {
            return;
        }
        let (done, temp, points) = (self.temporary_list(), self.temporary_list(), self.temporary_list());
        while let Some(g) = self.g_lists[list].head() {
            let kind = self.g_nodes[g].geometry.kind;
            if !has_type(CONCENTRIC_TYPES, kind) {
                self.ph(g, done);
            } else if kind != GeometryKind::POINT {
                self.ph(g, temp);
            } else {
                self.ph(g, points);
                move_to_tail(&mut self.g_nodes, &mut self.g_lists, g);
            }
        }
        self.bulk(temp, list);
        self.pair_concentrics(points, list, done);
        self.pair_concentrics(list, list, done);
        self.bulk(done, list);
        for l in [done, temp, points] {
            self.drop_list(l);
        }
    }

    /// `DCM2_between_fixed::add_concentrics(A1, A2, A3, set)` (0x25ce40): each g of A1 goes to A3, then each h of A2
    /// that is concentric with g (`DCM2_geometries_concentric`, 0x5c0580) gets a concentric (type 2) and goes to A3
    /// just after g. The other nodes of A2 keep their order. O(|A1|·|A2|).
    ///
    /// Two identical fixed geometries stop before this function (see `add_identicals`), thus the identity finder
    /// (`stack_identical`) and the test `identical` (0x5c35e0) find nothing.
    fn pair_concentrics(&mut self, a1: Id<NodeList<GNode>>, a2: Id<NodeList<GNode>>, a3: Id<NodeList<GNode>>) {
        let linear = self.globals.resolutions.linear;
        let tmp = self.temporary_list();
        // `value()` (slot 169): the point, or the centre of a circle.
        let centre = |v: GeometryValue| match v {
            GeometryValue::Point { position } => position,
            GeometryValue::Circle { centre, .. } => centre,
            GeometryValue::Line { .. } => unreachable!("add_concentrics keeps the lines in g_done"),
        };
        while let Some(g) = self.g_lists[a1].head() {
            self.ph(g, a3);
            let c = centre(self.value(g));
            while let Some(h) = self.g_lists[a2].head() {
                if linear > (c - centre(self.value(h))).length() {
                    self.make_between_fixed(g, h, ConstraintKind::CONCENTRIC);
                    self.ph(h, a3);
                } else {
                    self.ph(h, tmp);
                }
            }
            self.bulk(tmp, a2);
        }
        self.drop_list(tmp);
    }

    /// `DCM2_between_fixed::add_angular_constraints(L)` (0x259ec0): the lines stay in L, and the other nodes go to
    /// "g_done". For each line g, a parallel (type 4) with each parallel line h, and a perpendicular (type 5) with
    /// the first perpendicular line h, if g has no perpendicular yet. A parallel partner comes just after g. At the
    /// end L is [the other nodes] ++ [the lines]. O(f²).
    fn add_angular_constraints(&mut self, list: Id<NodeList<GNode>>) {
        if nodes_of(&self.g_nodes, &self.g_lists, list).len() < 2 {
            return;
        }
        let angular = self.globals.resolutions.angular;
        let (done, temp) = (self.temporary_list(), self.temporary_list());
        while let Some(g) = self.g_lists[list].head() {
            let target = if self.g_nodes[g].geometry.kind == GeometryKind::LINE {
                temp
            } else {
                done
            };
            self.ph(g, target);
        }
        self.bulk(temp, list);
        let direction = |s: &Self, g: Id<GNode>| match s.value(g) {
            GeometryValue::Line { direction, .. } => direction.normalised(),
            _ => unreachable!("the list holds only lines"),
        };
        let mut perpendicular_done = HashSet::new();
        while let Some(g) = self.g_lists[list].head() {
            self.ph(g, done);
            let mut ok = !perpendicular_done.contains(&g);
            let u = direction(self, g);
            while let Some(h) = self.g_lists[list].head() {
                let v = direction(self, h);
                if angular > u.cross(v).abs() {
                    self.make_between_fixed(g, h, ConstraintKind::PARALLEL);
                    self.ph(h, done);
                } else if ok && angular > u.dot(v).abs() {
                    self.make_between_fixed(g, h, ConstraintKind::PERPENDICULAR);
                    perpendicular_done.insert(g);
                    perpendicular_done.insert(h);
                    self.ph(h, temp);
                    ok = false;
                } else {
                    self.ph(h, temp);
                }
            }
            self.bulk(temp, list);
        }
        self.bulk(done, list);
        self.drop_list(done);
        self.drop_list(temp);
    }

    /// `DCM2_between_fixed::add_equivalents_to_sets(main +144)` (0x2585d0) for the slice with no set: the list moves
    /// of `add_set_equal_radii` (0x257fa0) put the fixed circles after the other fixed nodes of the reversed list,
    /// thus the circles come first in main. No d node: the equal radii are only for the sets. O(n).
    pub(super) fn add_equivalents_to_sets(&mut self) {
        let unknown = self.partitions[self.main].unknown;
        let (fixed, temp) = (self.temporary_list(), self.temporary_list());
        let mut counter = 1;
        while let Some(g) = self.g_lists[unknown].head() {
            self.g_nodes[g].number = counter;
            counter += 1;
            let target = if self.g_nodes[g].fixed == FixedState::FIXED {
                fixed
            } else {
                temp
            };
            self.ph(g, target);
        }
        self.bulk(temp, unknown);
        self.add_set_equal_radii(fixed);
        while let Some(g) = self.g_lists[fixed].head() {
            self.ph(g, temp);
        }
        self.bulk(temp, fixed);
        self.bulk(fixed, unknown);
        self.drop_list(fixed);
        self.drop_list(temp);
    }

    /// `DCM2_between_fixed::add_set_equal_radii(L)` (0x257fa0) with no set: L becomes [the other nodes] ++ [the
    /// circles]. O(f²) moves.
    fn add_set_equal_radii(&mut self, list: Id<NodeList<GNode>>) {
        if nodes_of(&self.g_nodes, &self.g_lists, list).len() < 2 {
            return;
        }
        let (done, temp) = (self.temporary_list(), self.temporary_list());
        while let Some(g) = self.g_lists[list].head() {
            let target = if self.g_nodes[g].geometry.kind == GeometryKind::CIRCLE {
                temp
            } else {
                done
            };
            self.ph(g, target);
        }
        self.bulk(temp, list);
        while let Some(g) = self.g_lists[list].head() {
            self.ph(g, done);
            // `my_set` of the two circles is null: the pair goes to "g_done" with no test.
            while let Some(h) = self.g_lists[list].head() {
                self.ph(h, done);
            }
            self.bulk(temp, list);
        }
        self.bulk(done, list);
        self.drop_list(done);
        self.drop_list(temp);
    }
}

/// The life of a between-fixed d node.
impl<F: Application> System<F> {
    /// `DCM2_between_fixed::make_bond` (0x258c20) and `DCM2_g_node::make_constraint` (0x5f0ff0, or 0x6003f0 for the
    /// types 4 and 5): a d node of the type `kind` between the fixed geometries `g1` and `g2`. O(1).
    ///
    /// The d node constructor (0x405980) puts the node at the head of `system_dimension_list` (+144) of main, and
    /// takes the next creation number of the counter at manager +40, as an application d node does. Each bond goes to
    /// the head of the bond list of its g node, and adds 1 to the two counters of the list. Then `initialise`
    /// writes +296 = 0, and the caller sets bit 2 (the value 2) of +296.
    ///
    /// No callback occurs: the application pointer is null, thus `DCM2_encode_help_points` asks nothing. The node
    /// does not go into the origins of the g nodes (`add_application_d_node`).
    ///
    /// Not ported, because step 17 of `partition()` erases each between-fixed d node before a reader can see them:
    /// the measured alignment of the types 4 and 5 (dd +72), the bits 0x1 and 0x100 of `initialise`, the rows
    /// (+248), `count_dimension` on the global data of main, and `update_type_classes`.
    fn make_between_fixed(&mut self, g1: Id<GNode>, g2: Id<GNode>, kind: ConstraintKind) -> Id<DNode> {
        let kinds = (self.g_nodes[g1].geometry.kind, self.g_nodes[g2].geometry.kind);
        let data = DimensionData::new(kind, false, 0.0, 0, None, Some(kinds));
        self.globals.node_counter = self.globals.node_counter.wrapping_add(1);
        let creation_number = self.globals.node_counter;
        let d = self.d_nodes.next_id();
        let h1 = self.new_bond(d, g1);
        let h2 = self.new_bond(d, g2);
        self.bonds[h1].pair = Some(h2);
        self.bonds[h2].pair = Some(h1);
        let inserted = self.d_nodes.insert(DNode {
            links: Links::default(),
            app: AppPtr::NULL,
            data,
            bonds: [h1, h2],
            kind,
            rows: 0,
            creation_number,
            s_status: [16; 3],
            help_point_class: 0,
            properties: -1,
            flags: BETWEEN_FIXED,
            rigid: false,
            status: 0,
            previous_status: [0, 0],
            number: 0,
            walk: false,
            circle_roots: [0, 0],
            changed: super::super::changes::NO_CHANGE,
        });
        debug_assert_eq!(inserted, d, "the arena gave the announced id");
        let list = self.partitions[self.main].system_dimensions;
        move_to_list(&mut self.d_nodes, &mut self.d_lists, d, Some(list), None);
        d
    }

    /// `DCM2_d_node::erase` (slot 21, 0x414e70) of a between-fixed d node. O(bonds of the two g nodes).
    ///
    /// The node is a system node, thus no `erased_node` callback occurs. The bond of g2 goes first, then the bond of
    /// g1 (`DCM2_h_node::erase`, 0x61e200): each one subtracts 1 from the two counters of its list (the bonds of the
    /// port are never passive, thus h +52 is 0) and leaves the list. Then the d node leaves its list. The counter of
    /// the creation numbers does not change.
    pub(crate) fn erase_between_fixed(&mut self, d: Id<DNode>) {
        let [h1, h2] = self.d_nodes[d].bonds;
        for h in [h2, h1] {
            let g = self.bonds[h].g_node;
            let counts = &mut self.g_nodes[g].bond_counts.0;
            counts[0] -= 1;
            counts[1] -= 1;
            move_to_list(&mut self.bonds, &mut self.bond_lists, h, None, None);
            self.bonds.remove(h);
        }
        move_to_list(&mut self.d_nodes, &mut self.d_lists, d, None, None);
        self.d_nodes.remove(d);
    }

    /// Slot 21 on the head of `system_dimension_list` of main until the list is empty: the start of
    /// `add_identicals(D)` (0x259530) and of `add_simple_constraints(D)` (0x263aa0), and the erase loop of
    /// `clean_up_nodes` (0x640850) in step 17 of `partition()`. O(d).
    pub(crate) fn erase_system_dimensions(&mut self) {
        let list = self.partitions[self.main].system_dimensions;
        while let Some(d) = self.d_lists[list].head() {
            self.erase_between_fixed(d);
        }
    }

    /// Step 10 of `partition()` (0x6ac5a0, lines 650 thru 779): the between-fixed d nodes outside a bounded line.
    /// The walk tests each d node of +144 from the head, and then erases the found nodes, the last found first.
    /// O(d·bonds).
    ///
    /// - A coincident (type 6) of a point and a line: `outside_bounded_pl` (0x2b8f10) is `false` for a line with no
    ///   bounds.
    /// - A parallel or a perpendicular (types 4 and 5) of two lines: `outside_bounded_ll` (0x2b8c00). If the lines
    ///   intersect (`|d1 × d2| >= A`), the result is `outside_bounded_pl` at the intersection, thus `false` for
    ///   lines with no bounds. Else, if `|(o2 − o1) × d1| > L`, the result is `true` with no bounds test. Thus a
    ///   parallel between two different fixed lines always goes.
    ///
    /// # Panics
    ///
    /// For a bounded line (0x2b85a0: the line has coincidents of the application with two different fixed points):
    /// the bounds test is not ported. Also for two collinear lines, which `add_identicals` stops before.
    pub(super) fn erase_outside_bounded_lines(&mut self) {
        let list = self.partitions[self.main].system_dimensions;
        let r = self.globals.resolutions;
        let mut found = Vec::new();
        for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
            let node = &self.d_nodes[d];
            let [g1, g2] = node.bonds.map(|h| self.bonds[h].g_node);
            let lines = [g1, g2].map(|g| self.g_nodes[g].geometry.kind == GeometryKind::LINE);
            let tested = match node.kind {
                ConstraintKind::COINCIDENT => lines[0] != lines[1],
                ConstraintKind::PARALLEL | ConstraintKind::PERPENDICULAR => lines[0] && lines[1],
                _ => false,
            };
            if !tested {
                continue;
            }
            for (g, line) in [(g1, lines[0]), (g2, lines[1])] {
                assert!(
                    !line || !self.is_bounded_line(g),
                    "the between-fixed test of a bounded line (0x2b85a0) is not ported: task K.3"
                );
            }
            if node.kind == ConstraintKind::COINCIDENT {
                continue;
            }
            let (
                GeometryValue::Line {
                    point: o1,
                    direction: d1,
                },
                GeometryValue::Line {
                    point: o2,
                    direction: d2,
                },
            ) = (self.value(g1), self.value(g2))
            else {
                unreachable!("the two g nodes are lines")
            };
            // Interpretation: the checker uses the unit directions of the lines.
            let (d1, d2) = (d1.normalised(), d2.normalised());
            if d1.cross(d2).abs() >= r.angular {
                continue;
            }
            assert!(
                (o2 - o1).cross(d1).abs() > r.linear,
                "two collinear fixed lines in step 10 of partition() are not ported: task K.3"
            );
            found.push(d);
        }
        while let Some(d) = found.pop() {
            self.erase_between_fixed(d);
        }
    }

    /// `DCM2_bounded_lines_checker` (0x2b85a0): `true` if the bond list of the line has coincidents (type 6) of the
    /// application with two different fixed points. O(bonds).
    fn is_bounded_line(&self, line: Id<GNode>) -> bool {
        let mut points = HashSet::new();
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[line].bonds) {
            let d = &self.d_nodes[self.bonds[h].d_node];
            if d.kind != ConstraintKind::COINCIDENT || d.flags & BETWEEN_FIXED != 0 {
                continue;
            }
            let Some(pair) = self.bonds[h].pair else {
                continue;
            };
            let o = self.bonds[pair].g_node;
            let node = &self.g_nodes[o];
            if node.fixed == FixedState::FIXED && node.geometry.kind == GeometryKind::POINT {
                points.insert(o);
            }
        }
        points.len() >= 2
    }
}
