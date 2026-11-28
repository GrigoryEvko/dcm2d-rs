//! The steps of `DCM2_between_fixed` after `add_identicals`: `add_simple_constraints` (0x263aa0), `add_equivalents`
//! (0x25d930), and `add_equivalents_to_sets` (0x2585d0). Two callers use them, each with its own object
//! ([`BetweenFixed`]):
//!
//! - `partition()` (notes section 120.2, step 8) on main, with the target list `system_dimension_list` (+144) of
//!   main and the byte +32 equal to 1.
//! - `prune_overconstrained` (0x644410) on the solved partition, with the temporary lists "d_fixed_eq" and
//!   "d_fixed_ne" and the byte +32 equal to 0.
//!
//! These steps make the between-fixed d nodes: a d node in the target list for each relation between two fixed
//! geometries. Each d node has bit 2 at +296, and a bond at the head of the bond list of each of its two g nodes. The
//! d nodes do not go into the origins of a g node, thus they get no partition number. But the flood fill of
//! `partition()` follows their bonds, thus their two g nodes go into one group.
//!
//! The port does each list operation of the original: `ph` is slot 20 or 160 with no position (an insert at the
//! head), and `bulk` is `DCM2_node_list::move_to_list` (0x730b20, the target becomes reverse(source) ++ target).
//! With no relation, the result is the fixed circles, then the fixed lines, then the fixed points, each group in the
//! order of main, then the other nodes (measured in `k3b_fixed_order`). A fixed ellipse or spline goes with the lines,
//! because `add_angular_constraints` keeps each angular geometry (measured in `cb_splines`).
//!
//! The slice: points, lines, and circles of the application, no drag, no set, and no t node (manager globals byte
//! +16 is 0). With the byte +32 equal to 0, the original also reads the sets and the t nodes, and
//! `add_point_curve_coincidents` and `add_symmetries` have more tests.

use std::collections::HashSet;

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::measures::{lines_intersect, point_on_curve, tangent};
use crate::branch::jbe;
use crate::model::arena::Id;
use crate::model::dimension::DimensionData;
use crate::model::dimension::flags::{ALIGNMENT_LOCKED, ALIGNMENT_SPECIFIED};
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{Links, NodeList, move_all, move_to_list, move_to_tail, nodes_of};
use crate::system::nodes::{DNode, FixedState, GNode};
use crate::system::{Partition, System};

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

/// `DCM2_vec_2d::measured_alignment(globals, other)` (0xb80060) on `this`: the `DCM_alignment` of two directions.
/// `angular` is the angular resolution A (manager globals +96). O(1).
///
/// - If A > |`this` × `other`| (`comisd` with `jbe`): 2 (`ALIGN`), or 3 (`ANTI_ALIGN`) if `this` · `other` <= 0.0.
/// - Else, if A > |`this` · `other`|: 5 (`ANTICLOCKWISE`) if `this` × `other` >= 0.0, else 4 (`CLOCKWISE`).
/// - Else 0 (`NOT_SPECIFIED`).
///
/// The two signs come from `ucomisd` with `setbe`, thus a NaN gives 3 or 5.
pub(crate) fn measured_alignment(this: Vec2, angular: f64, other: Vec2) -> i32 {
    if !jbe(angular, this.cross(other).abs()) {
        return 2 + i32::from(jbe(this.dot(other), 0.0));
    }
    if jbe(angular, this.dot(other).abs()) {
        return 0;
    }
    4 + i32::from(jbe(0.0, this.cross(other)))
}

/// The fields of a `DCM2_between_fixed` object (constructor 0x257570) that the slice reads.
///
/// The byte +33 (the second argument of `add_equivalents`) acts only on a node that is not fixed, in
/// `add_concentrics`, `add_angular_constraints`, and `add_set_equal_radii`. Each list of these functions holds only
/// fixed nodes, thus the port has no field for it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct BetweenFixed {
    /// The dimension system (+24): main in `partition()`, the solved partition in `prune_overconstrained`
    pub(crate) system: Id<Partition>,
    /// The d node list (+40) of the new d nodes. Each add function writes it from its argument
    pub(crate) list: Id<NodeList<DNode>>,
    /// The byte +32: the second argument of the constructor. `partition()` gives 1, and `prune_overconstrained`
    /// gives 0
    pub(crate) in_partition: bool,
}

impl<F: Application> System<F> {
    /// Slot 20 or slot 160 with no position: put `g` at the head of `list`. O(1).
    pub(super) fn ph(&mut self, g: Id<GNode>, list: Id<NodeList<GNode>>) {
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
    pub(super) fn temporary_list(&mut self) -> Id<NodeList<GNode>> {
        self.g_lists.insert(NodeList::new())
    }

    /// The destructor of a temporary list. The original lists are empty at their destructors.
    ///
    /// # Panics
    ///
    /// If the list holds a node.
    pub(super) fn drop_list(&mut self, list: Id<NodeList<GNode>>) {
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
    /// If the geometry has no cached value: the cache refresh reads each geometry before `partition()`. A part child
    /// has no cache, and its reads call the application (0x5b4110): they are not ported here (task K.3).
    fn value(&self, g: Id<GNode>) -> GeometryValue {
        self.cached_value(g).unwrap_or_else(|| {
            panic!("a read of a fixed geometry with no cache (0x5b4110) in the between-fixed steps of partition(): task K.3")
        })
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

    /// `DCM2_between_fixed::add_simple_constraints(D)` (0x263aa0) and `add_simple_constraints()` (0x263370): slot 21
    /// (erase) on the head of D until D is empty, then the coincidents and the tangents between the fixed geometries
    /// of the system. The list moves give the unknown list its order again. O(n) nodes, plus O(f²) pairs of fixed
    /// geometries.
    ///
    /// `add_symmetries` (0x25b6e0) returns at once if the byte +32 is 1, if the list has 1 node or less, if the
    /// count of the SYMMETRIC constraints (global data +52) is 0, or if the manager globals byte +19 ("use best
    /// code", `cmp byte ptr [rax+13h], 0` at 0x25b731) is 0. The port requires that the byte +19 is 0, thus the
    /// function adds no symmetry. With the byte +32 equal to 0, the loop of the sets (decompiled lines 207 to 225)
    /// finds no set.
    ///
    /// # Panics
    ///
    /// For `add_between_all_fixed` (0x262bc0, manager globals byte +19 "use best code" is set), and for a fixed
    /// geometry that is not a point, a line, or a circle.
    pub(crate) fn add_simple_constraints(&mut self, b: BetweenFixed) {
        self.erase_d_list(b.list);
        assert!(
            !self.globals.use_best_code,
            "add_between_all_fixed (0x262bc0) of the localised modes is not ported: task K.3"
        );
        let unknown = self.partitions[b.system].unknown;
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
        if g_fixed.len() >= 2 {
            // One fixed geometry gives no pair, thus its type has no effect (for example a fixed ellipse).
            for &g in &g_fixed {
                let kind = self.geometry(g).kind;
                assert!(
                    matches!(
                        kind,
                        GeometryKind::POINT | GeometryKind::LINE | GeometryKind::CIRCLE | GeometryKind::SPLINE
                    ),
                    "the between-fixed constraints of a fixed geometry of type {} are not ported: task K.3",
                    kind.0
                );
            }
            self.add_coincidents(b, &g_fixed);
            self.add_tangents(b, &g_fixed);
            // `add_symmetries` (0x25b6e0, the `cmp byte ptr [rax+13h], 0` at 0x25b731) returns at once without the
            // manager globals byte +19, which the assert above requires.
        }
        self.bulk(fixed, unknown);
        self.drop_list(fixed);
        self.drop_list(temp);
    }

    /// `DCM2_between_fixed::add_coincidents` (0x262540): a coincident (type 6) for each fixed point on a fixed line,
    /// then on a fixed geometry of the types 2, 3, or 12 (decompiled line 169), then on a fixed geometry of the types 4
    /// thru 6 (line 211, a spline is 5). The other types go into no group. `g_fixed` is the list "g_fixed" from its
    /// head. O(p·c).
    ///
    /// # Panics
    ///
    /// For the large model (more than 10000 points and more than 10000 lines, `add_fast_point_line_coincidents`).
    fn add_coincidents(&mut self, b: BetweenFixed, g_fixed: &[Id<GNode>]) {
        let of = |kinds: &[i32]| -> Vec<Id<GNode>> {
            g_fixed
                .iter()
                .copied()
                .filter(|&g| kinds.contains(&self.geometry(g).kind.0))
                .collect()
        };
        let (points, lines, circles, others) = (of(&[0]), of(&[1]), of(&[2, 3, 12]), of(&[4, 5, 6]));
        if points.is_empty() {
            return;
        }
        assert!(
            points.len() <= LARGE_MODEL || lines.len() <= LARGE_MODEL,
            "add_fast_point_line_coincidents (0x25af90) is not ported: task K.3"
        );
        self.add_point_curve_coincidents(b, &points, &lines);
        self.add_point_curve_coincidents(b, &points, &circles);
        self.add_point_curve_coincidents(b, &points, &others);
    }

    /// `DCM2_between_fixed::add_point_curve_coincidents(P, X)` (0x261c70): for each point p, then for each curve c,
    /// in the order of "g_fixed", a coincident (p, c) if p is on c (`DCM2_geometries_coincident`, 0x5c4ab0) and
    /// `valid_intersection_point(p, c)` is true. O(p·c·bonds).
    ///
    /// The flagged sets of the original (decompiled lines 107 thru 142 and line 300) skip the identicals of each
    /// point and of each curve with a coincident:
    ///
    /// - The flag of the points: `push(p)` gives `false` for a point that is an identical of an earlier point, and
    ///   the original skips it. Else `DCM2_g_node::stack_identicals(stack, null, 0)` (0x5fc540, then
    ///   `DCM2_g_node_util::stack_identicals` 0x606310 with a5 to a8 false) puts p and each node that active identity
    ///   bonds (bit 0 at d +296) connect to p into the stack, and each node of the stack into the flag.
    /// - The flag of the curves, new for each point: after a coincident, `push_identicals` (0x5ef0b0) of the curve
    ///   flags the curve and its identicals through the active bonds. A flagged curve gets no test.
    ///
    /// Only the membership of the two flags changes the result, thus the port uses
    /// [`Self::flag_active_identicals`] for the two walks.
    ///
    /// The gate of decompiled lines 132 to 147 and 261 to 277: with the byte +32 equal to 1, each pair gets the
    /// test. Else the gate is open if a node of the stack of p has a bond that is not between fixed
    /// (`no_really_active`), and a closed gate skips each curve with only between-fixed bonds. A coincident opens
    /// the gate for the next curves of p (line 301).
    fn add_point_curve_coincidents(&mut self, b: BetweenFixed, points: &[Id<GNode>], curves: &[Id<GNode>]) {
        if curves.is_empty() {
            return;
        }
        let linear = self.globals.resolutions.linear;
        let mut flagged_points = HashSet::new();
        for &p in points {
            if flagged_points.contains(&p) {
                continue;
            }
            let mut identicals = HashSet::new();
            self.flag_active_identicals(p, &mut identicals);
            let GeometryValue::Point { position } = self.value(p) else {
                unreachable!("the list of the points holds a point")
            };
            let mut open = b.in_partition || identicals.iter().any(|&x| !self.no_really_active(x));
            flagged_points.extend(identicals);
            let mut flagged_curves = HashSet::new();
            for &c in curves {
                if flagged_curves.contains(&c) || (!open && self.no_really_active(c)) {
                    continue;
                }
                if point_on_curve(position, self.value(c), linear) && self.valid_intersection_point(p, position, c) {
                    self.make_between_fixed(b, p, c, ConstraintKind::COINCIDENT);
                    self.flag_active_identicals(c, &mut flagged_curves);
                    open = true;
                }
            }
        }
    }

    /// `DCM2_g_node_util::valid_intersection_point(p, c, null)` (0x604500): `true` if c is not a line. For a line,
    /// `false` if a coincident of p (type 6, also a between-fixed one) has a fixed line o that intersects c more than
    /// L from p. Parallel lines do not intersect. O(bonds).
    ///
    /// The original skips a line o in the identity class of c (g +144, which `prune_identity` writes). In that class
    /// are c and the lines of an IDENTICAL of `add_identicals` (`make_fixed_identical`). `identical` requires A > |d1 ×
    /// d2| of the unit directions, thus `lines_intersect` gives `None` for them, and the port skips them with no class
    /// test. Interpretation from the decompiled text. The same is true for the class test of `add_tangents`.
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

    /// `DCM2_g_node::no_really_active(g, false)` (0x5e44b0): `true` if g has no active bond, or if each active bond
    /// has a between-fixed d node. The function reads only the first c bonds from the head, with c the active count
    /// (+16 of the bond list, decompiled lines 16 to 19 and 36 to 43). Thus a passive bond has no effect. O(bonds).
    fn no_really_active(&self, g: Id<GNode>) -> bool {
        self.active_bonds(g)
            .into_iter()
            .all(|h| self.d_nodes[self.bonds[h].d_node].flags & BETWEEN_FIXED != 0)
    }

    /// `DCM2_between_fixed::add_tangents` (0x261000): a tangent (type 7) for each pair (i, j) of fixed curves, j after
    /// i in "g_fixed", that `DCM2_geometries_tangent` (0x5cd530) accepts. Two lines are never a pair, and two curves
    /// that have only between-fixed bonds are not a pair (the flag FA). The last node is never i. O(f²).
    ///
    /// The byte +32 (decompiled line 209) acts only on a pair that `DCM2_can_be_simple_tangent` refuses, and the
    /// lines and the circles of the slice are simple tangents.
    ///
    /// # Panics
    ///
    /// For a pair with a spline (a tangent type, mask 0x3C107E of `DCM2_tangent_geometry_type`, 0x5c15d0): task B.3.
    fn add_tangents(&mut self, b: BetweenFixed, g_fixed: &[Id<GNode>]) {
        let kind = |s: &Self, g: Id<GNode>| s.geometry(g).kind;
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
                assert!(
                    kind(self, i) != GeometryKind::SPLINE && kind(self, j) != GeometryKind::SPLINE,
                    "DCM2_can_be_tangent and DCM2_geometries_tangent (0x5cd530) of a spline in \
                     DCM2_between_fixed::add_tangents (0x261000) come with task B.3"
                );
                if tangent(self.value(i), self.value(j), linear) {
                    self.make_between_fixed(b, i, j, ConstraintKind::TANGENT);
                    self.flag_identicals(j, &mut partners);
                }
            }
        }
    }

    /// `DCM2_between_fixed::add_equivalents(D, a2)` (0x25d930): the concentrics and the parallels between the fixed
    /// geometries of the system, with the list moves that put the fixed circles first, then the lines, then the
    /// points. The new d nodes go into D. O(n) nodes, plus O(f²) pairs.
    ///
    /// The nodes of an identity class after the first one ("gfil", the test at 0x25de1a) get no test. They come
    /// after the other fixed nodes. `a2` goes into the byte +33, which acts only on nodes that are not fixed: refer
    /// to [`BetweenFixed`].
    pub(crate) fn add_equivalents(&mut self, b: BetweenFixed) {
        let unknown = self.partitions[b.system].unknown;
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
        self.add_concentrics(b, fixed);
        self.add_angular_constraints(b, fixed);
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
    ///
    /// The first test of the loop (decompiled lines 29 to 36) moves a node that is not fixed and has no active bond
    /// to "g_done". L holds only fixed nodes, thus the test is always false.
    fn add_concentrics(&mut self, b: BetweenFixed, list: Id<NodeList<GNode>>) {
        if nodes_of(&self.g_nodes, &self.g_lists, list).len() < 2 {
            return;
        }
        let (done, temp, points) = (self.temporary_list(), self.temporary_list(), self.temporary_list());
        while let Some(g) = self.g_lists[list].head() {
            let kind = self.geometry(g).kind;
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
        self.pair_concentrics(b, points, list, done);
        self.pair_concentrics(b, list, list, done);
        self.bulk(done, list);
        for l in [done, temp, points] {
            self.drop_list(l);
        }
    }

    /// `DCM2_between_fixed::add_concentrics(A1, A2, A3, set)` (0x25ce40): each g of A1 goes to A3, then each h of A2
    /// that is concentric with g (`DCM2_geometries_concentric`, 0x5c0580) gets a concentric (type 2) and goes to A3
    /// just after g. The other nodes of A2 keep their order. O(|A1|·|A2|).
    ///
    /// Two identical fixed points or circles stop before this function (`make_fixed_identical` permits only two
    /// lines), thus the identity finder (`stack_identical`) and the test `identical` (0x5c35e0) find nothing.
    fn pair_concentrics(
        &mut self,
        b: BetweenFixed,
        a1: Id<NodeList<GNode>>,
        a2: Id<NodeList<GNode>>,
        a3: Id<NodeList<GNode>>,
    ) {
        let linear = self.globals.resolutions.linear;
        let tmp = self.temporary_list();
        // `value()` (slot 169): the point, or the centre of a circle.
        let centre = |v: GeometryValue| match v {
            GeometryValue::Point { position } => position,
            GeometryValue::Circle { centre, .. } => centre,
            GeometryValue::Line { .. } => unreachable!("add_concentrics keeps the lines in g_done"),
            GeometryValue::Pattern { .. } | GeometryValue::Pattern2d { .. } => {
                unreachable!("a cached pattern value (task B.4)")
            }
            GeometryValue::Ellipse { .. } => panic!("the centre of an ellipse in add_concentrics comes with task B.3"),
            GeometryValue::Spline => panic!("the centre of a spline in add_concentrics comes with task B.3"),
            GeometryValue::RelativeTransform { .. } => {
                panic!("the centre of a relative transform in add_concentrics comes with task B.4")
            }
        };
        while let Some(g) = self.g_lists[a1].head() {
            self.ph(g, a3);
            let c = centre(self.value(g));
            while let Some(h) = self.g_lists[a2].head() {
                if linear > (c - centre(self.value(h))).length() {
                    self.make_between_fixed(b, g, h, ConstraintKind::CONCENTRIC);
                    self.ph(h, a3);
                } else {
                    self.ph(h, tmp);
                }
            }
            self.bulk(tmp, a2);
        }
        self.drop_list(tmp);
    }

    /// `DCM2_between_fixed::add_angular_constraints(L)` (0x259ec0): the angular geometries stay in L, and the other
    /// nodes go to "g_done". For each angular geometry g, a parallel (type 4) with each parallel h, and a
    /// perpendicular (type 5) with the first perpendicular h, if g has no perpendicular yet. A parallel partner comes
    /// just after g. At the end L is [the other nodes] ++ [the angular geometries]. O(f²).
    ///
    /// The test of the angular geometries is `DCM2_g_node::an_angular_geometry(false)` (0x5913e0, the call at
    /// 0x25a2c5): a line, and also an ellipse or a spline ([`Self::an_angular_geometry`]). Measured in `cb_splines`
    /// with gdb: L is [the spline, the point] at the call, and the unknown list of main is [the spline, the point, the
    /// free point] at the next step (`add_equivalents_to_sets`). Thus the refresh reads the spline first.
    ///
    /// The tests that the port does not do, because L holds only fixed nodes and no set: the move of a node that is
    /// not fixed and has no active bond (decompiled lines 128 to 158), the frozen state of `global_fixed_state`, and
    /// the tests of `my_set` (lines 168 to 189 and 205 to 210).
    ///
    /// # Panics
    ///
    /// For a pair of angular geometries with one that is not a line: slot 172 (`direction(true, true)`) of an
    /// ellipse or a spline in `DCM2_geometries_parallel` (0x5c00e0) comes with task B.3.
    fn add_angular_constraints(&mut self, b: BetweenFixed, list: Id<NodeList<GNode>>) {
        if nodes_of(&self.g_nodes, &self.g_lists, list).len() < 2 {
            return;
        }
        let angular = self.globals.resolutions.angular;
        let (done, temp) = (self.temporary_list(), self.temporary_list());
        while let Some(g) = self.g_lists[list].head() {
            let target = if self.an_angular_geometry(g) { temp } else { done };
            self.ph(g, target);
        }
        self.bulk(temp, list);
        // The original reads the directions only in `DCM2_geometries_parallel` (0x5c00e0) of a pair, thus a single
        // ellipse or spline in the list needs no direction.
        let direction = |s: &Self, g: Id<GNode>| match s.value(g) {
            GeometryValue::Line { direction, .. } => direction.normalised(),
            _ => panic!(
                "slot 172 (direction) of a fixed geometry of type {} in DCM2_geometries_parallel (0x5c00e0) of \
                 add_angular_constraints (0x259ec0) comes with task B.3",
                s.geometry(g).kind.0
            ),
        };
        let mut perpendicular_done = HashSet::new();
        while let Some(g) = self.g_lists[list].head() {
            self.ph(g, done);
            let mut ok = !perpendicular_done.contains(&g);
            let mut u = None;
            while let Some(h) = self.g_lists[list].head() {
                let v = direction(self, h);
                let u = *u.get_or_insert_with(|| direction(self, g));
                if angular > u.cross(v).abs() {
                    self.make_between_fixed(b, g, h, ConstraintKind::PARALLEL);
                    self.ph(h, done);
                } else if ok && angular > u.dot(v).abs() {
                    self.make_between_fixed(b, g, h, ConstraintKind::PERPENDICULAR);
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

    /// `DCM2_between_fixed::add_equivalents_to_sets(D)` (0x2585d0) for the slice with no set: the list moves of
    /// `add_set_equal_radii` (0x257fa0) put the fixed circles after the other fixed nodes of the reversed list, thus
    /// the circles come first in the unknown list of the system. No d node: the equal radii are only for the sets.
    /// O(n).
    pub(crate) fn add_equivalents_to_sets(&mut self, b: BetweenFixed) {
        let unknown = self.partitions[b.system].unknown;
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
        // `DCM2_g_node_list::reset_int` of the unknown list before `release_ints` (the decompiled line 286).
        for g in nodes_of(&self.g_nodes, &self.g_lists, unknown) {
            self.g_nodes[g].number = 0;
        }
    }

    /// `DCM2_between_fixed::add_set_equal_radii(L)` (0x257fa0) with no set: L becomes [the other nodes] ++ [the
    /// circles]. O(f²) moves.
    fn add_set_equal_radii(&mut self, list: Id<NodeList<GNode>>) {
        if nodes_of(&self.g_nodes, &self.g_lists, list).len() < 2 {
            return;
        }
        let (done, temp) = (self.temporary_list(), self.temporary_list());
        while let Some(g) = self.g_lists[list].head() {
            let target = if self.geometry(g).kind == GeometryKind::CIRCLE {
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
    /// The d node constructor (0x405980) puts the node at the head of the list D (+40 of the object), and takes the
    /// next creation number of the counter at manager +40, as an application d node does. Each bond goes to the head
    /// of the bond list of its g node, and adds 1 to the two counters of the list.
    ///
    /// `make_constraint` then calls slot 39 (`just_constructed`, 0x412f50), which writes the property bits (+284).
    /// With bit 1 of them (a CONCENTRIC), the two g nodes get one concentric class in `prune_equivalent`.
    ///
    /// Then `initialise(0, true, false)` (slot 51, 0x414740). The flag word +296 starts at 0. It gets the bits 0x1
    /// and 0x100 of `set_identity` and of the types 0, 2, and 43. Slot 52 (`activate`) writes the rows (+248) and
    /// the status `UNRESOLVED`. It also calls `count_dimension` on the global data of the partition of D. Then the
    /// caller sets bit 2 (the value 2) of +296. Slot 258 (`set_alignment`) acts only on the types 4, 5, 7, and 9,
    /// and a tangent with no application pointer does not change.
    ///
    /// No callback occurs: the application pointer is null, thus `DCM2_encode_help_points` asks nothing. The node
    /// does not go into the origins of the g nodes (`add_application_d_node`).
    ///
    /// For the types 4 and 5 (PARALLEL and PERPENDICULAR), `make_bond` first reads slot 172 (`direction(true,
    /// true)`) of g2 and then of g1. [`measured_alignment`] of the direction of g1 with the direction of g2 goes into
    /// dd +72 ([`Self::make_aligned_constraint`]). Then slot 258 writes the alignment logicals of dd +72.
    ///
    /// `initialise` calls slot 210 (`update_type_classes(true, true)`, [`Self::update_type_classes_of_new_d`]). In
    /// `prune_overconstrained`, `modify_type_classes` is true (measured in `c8_fillet`: the PERPENDICULAR of the two
    /// fixed lines gets two bond items and the perpendicular links). The port calls it after the make of the d node:
    /// the steps between them do not change what slot 210 reads.
    pub(super) fn make_between_fixed(
        &mut self,
        b: BetweenFixed,
        g1: Id<GNode>,
        g2: Id<GNode>,
        kind: ConstraintKind,
    ) -> Id<DNode> {
        let d = if matches!(kind, ConstraintKind::PARALLEL | ConstraintKind::PERPENDICULAR) {
            let view = self.bond_globals().view;
            let v9 = self.bond_geometry(g2).direction(&view);
            let v8 = self.bond_geometry(g1).direction(&view);
            let alignment = measured_alignment(v8, self.globals.resolutions.angular, v9);
            self.make_aligned_constraint(g1, g2, kind, b.list, alignment)
        } else {
            self.make_constraint(g1, g2, kind, b.list)
        };
        self.update_type_classes_of_new_d(b.system, d);
        self.d_nodes[d].flags |= BETWEEN_FIXED;
        d
    }

    /// `DCM2_g_node::make_constraint(g2, kind, D, null, a5, null, true, NOT_SPECIFIED, a9, false)` (0x5f0ff0) on
    /// `g1` for a plain d node with no application pointer: the d node of the type `kind` between `g1` and `g2`, at
    /// the head of the list `list`. Refer to [`Self::make_between_fixed`] for the steps. O(1).
    ///
    /// The flag word +296 gets the bits of `initialise` (0x414740). `shares_offset_tree` (0x76a180) is false,
    /// because slot 12 of the plain node data (`offset_node`, 0x2813e0) gives null for the two nodes, thus bit 2 (the
    /// value 4) stays clear. a5 is set, thus [`Self::prune_new_identity`] follows.
    ///
    /// # Panics
    ///
    /// As [`Self::prune_new_identity`] (task K.3).
    pub(crate) fn make_constraint(
        &mut self,
        g1: Id<GNode>,
        g2: Id<GNode>,
        kind: ConstraintKind,
        list: Id<NodeList<DNode>>,
    ) -> Id<DNode> {
        let d = self.make_unpruned_constraint(g1, g2, kind, list);
        self.prune_new_identity(g1, g2, d);
        d
    }

    /// `DCM2_g_node::make_constraint` (0x5f0ff0) with a5 false, as `make_drag_partner` (0x432c20) calls it: the steps
    /// of [`Self::make_constraint`] without `prune_identity_class`. O(1).
    pub(crate) fn make_unpruned_constraint(
        &mut self,
        g1: Id<GNode>,
        g2: Id<GNode>,
        kind: ConstraintKind,
        list: Id<NodeList<DNode>>,
    ) -> Id<DNode> {
        let d = self.construct_plain_d_node(g1, g2, kind, list);
        self.just_constructed(d);
        self.initialise_new_d_node(d);
        d
    }

    /// The step of `make_constraint` (0x5f0ff0) after slot 51 with a5 set: `prune_identity_class(g1, class of g2,
    /// false, d)` (0x48d470) if bit 0 of d +296 is set. O(1).
    ///
    /// Only a COINCIDENT between two geometries of one class sets bit 0 (`set_identity`). A CONCENTRIC between two
    /// points is such a d node, because `just_constructed` changes it to a COINCIDENT. With a d node (a3), the
    /// function returns at its start if the class of g2 (+144) is the class of g1. Refer to
    /// [`Self::prune_identity_class_of_new`] for the other steps.
    ///
    /// # Panics
    ///
    /// As [`Self::prune_identity_class_of_new`] (task K.3).
    fn prune_new_identity(&mut self, g1: Id<GNode>, g2: Id<GNode>, d: Id<DNode>) {
        if self.d_nodes[d].flags & IDENTITY == 0 {
            return;
        }
        let class = self.g_nodes[g2].identity_class;
        self.prune_identity_class_of_new(g1, class, d);
    }

    /// `DCM2_g_node::make_constraint(g2, kind, D, alignment, a5)` (0x6003f0) on `g1` with a5 true: the d node of the
    /// type `kind` between `g1` and `g2` with the `DCM_alignment` `alignment`, at the head of the list `list`. O(1).
    ///
    /// The steps: the d node constructor (0x405980), then dd +72 gets the alignment, then slot 39
    /// (`just_constructed`) and slot 51 (`initialise(0, a5, 0)`). Slot 258 of the initialise
    /// ([`Self::set_alignment`]) writes the logicals of the alignment for the types 4 and 5. The pp counter (global
    /// data +172) does not change between two fixed geometries, because slot 276 gives 1 or 3.
    ///
    /// The function has no call of `DCM2_pp_alignment_handler::add_constraint`, as 0x5f0ff0 has. The initialise calls
    /// `process_new_constraint` (0x85d640) if the partition +2544 holds a handler. That function does nothing while
    /// the byte +0 of the handler is 0: `prune_overconstrained` sets it in `alignment_specified_stage` (0x85cca0),
    /// after the between-fixed steps (measured in `c8_fillet`).
    pub(crate) fn make_aligned_constraint(
        &mut self,
        g1: Id<GNode>,
        g2: Id<GNode>,
        kind: ConstraintKind,
        list: Id<NodeList<DNode>>,
        alignment: i32,
    ) -> Id<DNode> {
        let d = self.construct_plain_d_node(g1, g2, kind, list);
        self.d_nodes[d].data.alignments[0] = alignment;
        self.just_constructed(d);
        self.initialise_new_d_node(d);
        self.set_alignment(d);
        d
    }

    /// The flag word +296 and slot 52 (`activate`) of `DCM2_d_node::initialise(0, true, false)` (0x414740) for a new
    /// d node with no application pointer. O(1).
    pub(crate) fn initialise_new_d_node(&mut self, d: Id<DNode>) {
        let [h1, h2] = self.d_nodes[d].bonds;
        let kinds = (
            self.geometry(self.bonds[h1].g_node).kind,
            self.geometry(self.bonds[h2].g_node).kind,
        );
        let class = |kind: GeometryKind| if kind.0 == 12 { 2 } else { kind.0 };
        let lines = kinds.0 == GeometryKind::LINE && kinds.1 == GeometryKind::LINE;
        self.d_nodes[d].flags = match self.d_nodes[d].kind.0 {
            6 if class(kinds.0) == class(kinds.1) => 0x101,
            2 | 43 => 0x100,
            0 if lines => 0x100,
            _ => 0,
        };
        self.activate(d);
    }

    /// The d node constructor (0x405980) with no dimension and no application pointer: the d node of the type `kind`
    /// between `g1` and `g2`, with its two bonds, at the head of the list `list`. O(1).
    pub(crate) fn construct_plain_d_node(
        &mut self,
        g1: Id<GNode>,
        g2: Id<GNode>,
        kind: ConstraintKind,
        list: Id<NodeList<DNode>>,
    ) -> Id<DNode> {
        let kinds = (self.geometry(g1).kind, self.geometry(g2).kind);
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
            flags: 0,
            rigid: false,
            status: 0,
            previous_status: [0, 0],
            number: 0,
            walk: false,
            circle_roots: [0, 0],
            changed: super::super::changes::NO_CHANGE,
            unusable: false,
            stored_status: [16; 2],
            no_status: false,
            extra: [None, None],
            internal: None,
            star: None,
            equal: None,
            directed_class: None,
        });
        debug_assert_eq!(inserted, d, "the arena gave the announced id");
        move_to_list(&mut self.d_nodes, &mut self.d_lists, d, Some(list), None);
        d
    }

    /// `DCM2_d_node::erase` (slot 21, 0x414e70) of a between-fixed d node. O(bonds of the two g nodes).
    ///
    /// The node is a system node, thus no `erased_node` callback occurs. A PARAMETER_VALUE d node first releases its
    /// p node (`release_parameter_value_p_node`, `system/p_node.rs`). The bond of g2 goes first, then the bond of
    /// g1 (`DCM2_h_node::erase`, 0x61e200): the p node of the bond (+88) gets slot 21 (`erase_p_node`), the t node
    /// (+80) has no port, and each bond subtracts 1 from the count of all bonds (+20) of its list, and
    /// an active bond (h +52 = 0, 0x61e253) also from the active count (+16). Then the bond leaves the list, and the
    /// d node leaves its list. The counter of the creation numbers does not change.
    pub(crate) fn erase_between_fixed(&mut self, d: Id<DNode>) {
        let _ = self.release_parameter_value_p_node(d);
        let [h1, h2] = self.d_nodes[d].bonds;
        for h in [h2, h1] {
            // Slot 21 of the p node of the bond (h +88). Measured with gdb in the reset of b3_comsol_spline: the
            // second bond of each implied COINCIDENT of a clamped spline end erases its p node.
            if let Some(&p) = self.p_nodes.by_bond.get(&h) {
                self.erase_p_node(p);
            }
            let g = self.bonds[h].g_node;
            let passive = self.bonds[h].passive;
            let counts = &mut self.g_nodes[g].bond_counts.0;
            if !passive {
                counts[0] -= 1;
            }
            counts[1] -= 1;
            move_to_list(&mut self.bonds, &mut self.bond_lists, h, None, None);
            self.bonds.remove(h);
        }
        move_to_list(&mut self.d_nodes, &mut self.d_lists, d, None, None);
        self.d_nodes.remove(d);
    }

    /// Slot 21 on the head of a list of between-fixed d nodes until the list is empty: the start of
    /// `add_identicals(D)` (0x259530) and of `add_simple_constraints(D)` (0x263aa0). O(d).
    pub(crate) fn erase_d_list(&mut self, list: Id<NodeList<DNode>>) {
        while let Some(d) = self.d_lists[list].head() {
            self.erase_between_fixed(d);
        }
    }

    /// [`Self::erase_d_list`] on `system_dimension_list` (+144) of a partition: the erase loop of `clean_up_nodes`
    /// (0x640850, decompiled lines 53 to 61), also in step 17 of `partition()`. O(d).
    pub(crate) fn erase_system_dimensions(&mut self, p: Id<Partition>) {
        self.erase_d_list(self.partitions[p].system_dimensions);
    }

    /// A temporary d node list of a partition (`DCM2_temp_d_node_list`, for example "d_fixed_eq"). The owner of the
    /// list is the partition, thus `count_dimension` of a new d node writes the global data of the partition. O(1).
    pub(crate) fn temporary_d_list(&mut self, p: Id<Partition>) -> Id<NodeList<DNode>> {
        let list = self.d_lists.insert(NodeList::new());
        self.d_owner.insert(list, p);
        list
    }

    /// The destructor of a temporary d node list. The lists of `prune_overconstrained` are empty at their
    /// destructors.
    ///
    /// # Panics
    ///
    /// If the list holds a node.
    pub(crate) fn drop_d_list(&mut self, list: Id<NodeList<DNode>>) {
        assert!(
            self.d_lists[list].is_empty(),
            "a temporary d node list of prune_overconstrained is not empty"
        );
        self.d_owner.remove(&list);
        self.d_lists.remove(list);
    }

    /// `DCM2_node_list::move_to_list(S, T)` (0x730b20) for two d node lists: T becomes reverse(S) ++ T. O(n).
    pub(crate) fn bulk_d(&mut self, source: Id<NodeList<DNode>>, target: Id<NodeList<DNode>>) {
        move_all(
            &mut self.d_nodes,
            &mut self.d_lists,
            source,
            Some(target),
            |n, l, x, t| move_to_list(n, l, x, t, None),
        );
    }

    /// `DCM2_d_node_list::make_passive()` (0x72e150): `DCM2_d_node::make_passive` (0x4077b0) on each d node from the
    /// head, which passifies the bond +120 and then its pair bond (+64). O(d).
    pub(crate) fn make_passive_d_list(&mut self, list: Id<NodeList<DNode>>) {
        for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
            let h1 = self.d_nodes[d].bonds[0];
            let h2 = self.bonds[h1]
                .pair
                .expect("a bond of a between-fixed d node has a pair");
            self.passify_bond(h1);
            self.passify_bond(h2);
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
            let lines = [g1, g2].map(|g| self.geometry(g).kind == GeometryKind::LINE);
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
            if node.fixed == FixedState::FIXED && self.geometries[node.geometry].kind == GeometryKind::POINT {
                points.insert(o);
            }
        }
        points.len() >= 2
    }

    /// `DCM2_g_node::rearrange_between_fixed()` (0x904700): `passify_all_active` (0x904990) calls it for a fixed or
    /// frozen node `g` with more than one active bond. O(b) in the active bonds of `g`.
    ///
    /// The first active bond from the head with an identity d node (bit 0 of +296) gives the target: the node at the
    /// other end of that bond, and the root r (`circle_root(1)`, +244) of that d node. Then each active bond from the
    /// head (the active count of the start) whose d node has none of the bits 0xE0 of +296 and whose other end is not
    /// the target does these steps:
    ///
    /// 1. The dimension data of the d node (slot 40, +120) loses the bits 0xC0 (`ALIGNMENT_SPECIFIED` and
    ///    `ALIGNMENT_LOCKED`).
    /// 2. The bond moves to the target (`DCM2_h_node::move_to_g_node`, [`Self::move_bond_to_g_node`]): an active bond
    ///    goes to the head of the bond list of the target.
    /// 3. With r = 2, a PARALLEL, a PERPENDICULAR, or an identity d node gets a new root and dd +72. A d node of a
    ///    different type gets `set_circle_root()` (0x407160).
    ///
    /// Measured with `gdb` in `x2_comsol_pattern` (step 801, the abort 2662, and the same at the aborts 3605, 5237,
    /// 7301, 10549, and 12639): the fixed line c45 has the active bonds PERPENDICULAR c138 (to c46), PARALLEL c135 (to
    /// c47), and IDENTICAL c134 (a COINCIDENT with +296 = 0x103 and r = 1, to c47). Only c138 moves, to the head of the
    /// list of c47, and its data +120 goes from 0x220000d0 to 0x22000010.
    ///
    /// # Panics
    ///
    /// For the paths that no scenario measured: no identity bond (`rearrange_bf_equivalences`, 0x903e20), a d node with
    /// a bit of 0xE0, the root 2, and a moved d node of a type that is not PARALLEL or PERPENDICULAR (task K.3).
    pub(crate) fn rearrange_between_fixed(&mut self, g: Id<GNode>) {
        let active = self.active_bonds(g);
        let Some(&identity) = active
            .iter()
            .find(|&&h| self.d_nodes[self.bonds[h].d_node].flags & IDENTITY != 0)
        else {
            panic!("DCM2_g_node::rearrange_bf_equivalences (0x903e20) comes with task K.3");
        };
        let target = self.partner(identity);
        let root = self.d_nodes[self.bonds[identity].d_node].circle_roots[1];
        for h in active {
            let d = self.bonds[h].d_node;
            assert!(
                self.d_nodes[d].flags & 0xE0 == 0,
                "a d node with a bit of 0xE0 at +296 in rearrange_between_fixed (0x904700) comes with task K.3"
            );
            if self.partner(h) == target {
                continue;
            }
            self.d_nodes[d].data.flags &= !(ALIGNMENT_SPECIFIED | ALIGNMENT_LOCKED);
            self.move_bond_to_g_node(h, target);
            let node = &self.d_nodes[d];
            let aligned = matches!(node.kind, ConstraintKind::PARALLEL | ConstraintKind::PERPENDICULAR);
            assert!(
                aligned || node.flags & IDENTITY != 0,
                "set_circle_root (0x407160) of a moved d node of the type {} in rearrange_between_fixed (0x904700) \
                 comes with task K.3",
                node.kind.0
            );
            assert!(
                root != 2,
                "the root 2 of the identity bond in rearrange_between_fixed (0x904700) comes with task K.3"
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::dimension::flags::{ALIGNMENT_LOCKED, ALIGNMENT_SPECIFIED, MEASURED_SIDE};
    use crate::system::test_app::{Shape, TestApp};

    #[test]
    fn measured_alignment_gives_the_side_of_two_directions() {
        let (x, y) = (Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0));
        let a = 1.0e-5;
        assert_eq!(measured_alignment(x, a, x), 2);
        assert_eq!(measured_alignment(x, a, -x), 3);
        assert_eq!(measured_alignment(x, a, y), 5);
        assert_eq!(measured_alignment(y, a, x), 4);
        assert_eq!(measured_alignment(x, a, Vec2::new(0.6, 0.8)), 0);
        // A NaN fails the two `comisd` tests and gives 0. A NaN resolution also gives 0.
        assert_eq!(measured_alignment(x, a, Vec2::new(f64::NAN, 1.0)), 0);
        assert_eq!(measured_alignment(x, f64::NAN, y), 0);
    }

    /// `no_really_active` (0x5e44b0) reads only the active bonds: a passive bond of a d node that is not between fixed
    /// has no effect. The measure of `p4_pattern_2d` with `gdb` sees an empty "d_fixed_ne" for the fixed point and
    /// the two fixed lines, which have only passive bonds after the pre-resolve of the 2D pattern.
    #[test]
    fn no_really_active_reads_only_the_active_bonds() {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let p = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let l = s.add_g(AppPtr::from_addr(2)).expect("a line");
        assert!(s.no_really_active(p), "no bond");
        let list = s.partitions[s.main].system_dimensions;
        let d = s.make_constraint(p, l, ConstraintKind::COINCIDENT, list);
        s.activate(d);
        assert!(!s.no_really_active(p), "an active bond that is not between fixed");
        s.make_passive(d);
        assert!(s.no_really_active(p), "a passive bond has no effect");
        assert!(s.no_really_active(l));
        s.activate(d);
        s.d_nodes[d].flags |= BETWEEN_FIXED;
        let active = s.active_bonds(p).len();
        assert!(
            s.no_really_active(p),
            "an active bond between fixed (active bonds: {active})"
        );
    }

    #[test]
    fn a_between_fixed_perpendicular_of_the_prune_gets_the_measured_alignment() {
        // The lines of `c8_fillet`: the measure gives 5 for the line 1 with the line 2, and 4 in the prune order.
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        app.shapes.insert(2, Shape::Line([4.0, 0.0], [0.0, 1.0]));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<_> = (1..=2)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a line"))
            .collect();
        s.fix(g[0]);
        s.fix(g[1]);
        let b = BetweenFixed {
            system: s.main,
            list: s.temporary_d_list(s.main),
            in_partition: false,
        };
        let d = s.make_between_fixed(b, g[1], g[0], ConstraintKind::PERPENDICULAR);
        let node = &s.d_nodes[d];
        assert_eq!(node.data.pp_alignment(), 4);
        assert_eq!(node.flags, BETWEEN_FIXED);
        let logicals = node.data.flags & (MEASURED_SIDE | ALIGNMENT_SPECIFIED | ALIGNMENT_LOCKED);
        assert_eq!(logicals, ALIGNMENT_SPECIFIED | ALIGNMENT_LOCKED);
        assert_eq!(s.partitions[s.main].global_data.alignments.pp, 0);
        let e = s.make_between_fixed(b, g[0], g[1], ConstraintKind::PERPENDICULAR);
        assert_eq!(s.d_nodes[e].data.pp_alignment(), 5);
        assert_ne!(s.d_nodes[e].data.flags & MEASURED_SIDE, 0);
        s.erase_d_list(b.list);
        s.drop_d_list(b.list);
    }

    #[test]
    fn a_fixed_point_gets_a_coincident_with_a_fixed_line_and_not_with_a_fixed_spline() {
        use crate::system::spline::SplineInput;
        use crate::system::spline::bits::{CP_VECTORS, KNOT_VECTOR};
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let p = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let l = s.add_g(AppPtr::from_addr(2)).expect("a line");
        // The spline of `b3_spline_point` starts at the point, but the original compares L with 999.0 for a spline.
        let knots = [0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0];
        let vectors = [[0.0, 0.0], [1.0, 2.0], [3.0, 2.0], [4.0, 0.0]];
        let data = SplineInput {
            mask: 0x5c7,
            given: KNOT_VECTOR | CP_VECTORS,
            degree: 2,
            cp_n: 4,
            knots: &knots,
            cp_vectors: &vectors,
            ..SplineInput::default()
        };
        let c = s.add_spline_g(AppPtr::from_addr(9), &data).node.expect("a spline");
        for g in [p, l, c] {
            s.fix(g);
        }
        let b = BetweenFixed {
            system: s.main,
            list: s.temporary_d_list(s.main),
            in_partition: true,
        };
        s.add_simple_constraints(b);
        // The line and the spline have only between-fixed bonds after the coincident, thus they get no tangent test.
        let made = nodes_of(&s.d_nodes, &s.d_lists, b.list);
        assert_eq!(made.len(), 1);
        let d = &s.d_nodes[made[0]];
        let ends = [s.bonds[d.bonds[0]].g_node, s.bonds[d.bonds[1]].g_node];
        assert_eq!(
            (d.kind, d.flags & BETWEEN_FIXED),
            (ConstraintKind::COINCIDENT, BETWEEN_FIXED)
        );
        assert!(ends.contains(&p) && ends.contains(&l));
        s.erase_d_list(b.list);
        s.drop_d_list(b.list);
    }

    /// Two points with the identity classes `a` and `b`, and the system dimension list of the main partition.
    fn two_points(a: i32, b: i32) -> (System<TestApp>, [Id<GNode>; 2], Id<NodeList<DNode>>) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Point([0.0, 0.0]));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = [1, 2].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a point"));
        s.g_nodes[g[0]].identity_class = a;
        s.g_nodes[g[1]].identity_class = b;
        let list = s.partitions[s.main].system_dimensions;
        (s, g, list)
    }

    #[test]
    fn a_concentric_of_two_points_in_one_class_needs_no_prune() {
        let (mut s, g, list) = two_points(3, 3);
        let d = s.make_constraint(g[0], g[1], ConstraintKind::CONCENTRIC, list);
        assert_eq!(s.d_nodes[d].kind, ConstraintKind::COINCIDENT);
        assert_eq!(s.d_nodes[d].flags, 0x101);
        assert_eq!(s.g_nodes[g[0]].identity_class, 3);
    }

    #[test]
    fn a_coincident_of_two_classes_gives_the_class_of_g2_to_the_identicals_of_g1() {
        let (mut s, g, list) = two_points(1, 2);
        // A third point 3 of the class 1, identical to the point 1.
        s.app.shapes.insert(3, Shape::Point([0.0, 0.0]));
        let third = s.add_g(AppPtr::from_addr(3)).expect("a point");
        s.g_nodes[third].identity_class = 1;
        let identity = s.make_unpruned_constraint(g[0], third, ConstraintKind::COINCIDENT, list);
        assert_eq!(s.d_nodes[identity].flags, 0x101);
        let d = s.make_constraint(g[0], g[1], ConstraintKind::COINCIDENT, list);
        assert_eq!(s.d_nodes[d].flags, 0x101);
        let classes = [g[0], g[1], third].map(|x| s.g_nodes[x].identity_class);
        assert_eq!(
            classes,
            [2, 2, 2],
            "prune_identity_class (0x48d470) recurses into the identity of the point 3"
        );
    }

    #[test]
    #[should_panic(expected = "the prune of a redundant identity in prune_identity_class (0x48d470)")]
    fn an_identity_to_a_node_of_the_new_class_needs_the_prune() {
        let (mut s, g, list) = two_points(1, 2);
        s.app.shapes.insert(3, Shape::Point([0.0, 0.0]));
        let third = s.add_g(AppPtr::from_addr(3)).expect("a point");
        s.g_nodes[third].identity_class = 2;
        let _ = s.make_unpruned_constraint(g[0], third, ConstraintKind::COINCIDENT, list);
        let _ = s.make_constraint(g[0], g[1], ConstraintKind::COINCIDENT, list);
    }

    #[test]
    fn the_constraint_without_the_prune_keeps_the_two_classes() {
        let (mut s, g, list) = two_points(1, 2);
        let d = s.make_unpruned_constraint(g[0], g[1], ConstraintKind::COINCIDENT, list);
        assert_eq!(s.d_nodes[d].flags, 0x101);
        assert_eq!(s.g_nodes[g[0]].identity_class, 1);
        // A DISTANCE does not set bit 0, thus the prune step does not run.
        let e = s.make_constraint(g[0], g[1], ConstraintKind::DISTANCE, list);
        assert_eq!(s.d_nodes[e].flags & IDENTITY, 0);
    }

    /// The model of the abort 2662 of `x2_comsol_pattern`: the fixed line 1 with a PERPENDICULAR to the line 2, and a
    /// PARALLEL and an identity COINCIDENT (root 1) to the line 3. Return the system, the three lines, and the three d
    /// nodes (the PERPENDICULAR, the PARALLEL, and the identity).
    fn fixed_line_with_an_identical() -> (System<TestApp>, [Id<GNode>; 3], [Id<DNode>; 3]) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        app.shapes.insert(2, Shape::Line([0.0, 0.0], [0.0, 1.0]));
        app.shapes.insert(3, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = [1, 2, 3].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a line"));
        s.fix(g[0]);
        let list = s.partitions[s.main].system_dimensions;
        let identity = s.make_unpruned_constraint(g[0], g[2], ConstraintKind::COINCIDENT, list);
        s.d_nodes[identity].circle_roots = [1, 1];
        let parallel = s.make_unpruned_constraint(g[0], g[2], ConstraintKind::PARALLEL, list);
        let perpendicular = s.make_unpruned_constraint(g[0], g[1], ConstraintKind::PERPENDICULAR, list);
        s.d_nodes[perpendicular].data.flags |= ALIGNMENT_SPECIFIED | ALIGNMENT_LOCKED | MEASURED_SIDE;
        (s, g, [perpendicular, parallel, identity])
    }

    #[test]
    fn only_the_bond_to_a_node_that_is_not_the_identical_moves_to_the_identical() {
        let (mut s, [l1, l2, l3], [perpendicular, parallel, identity]) = fixed_line_with_an_identical();
        assert_eq!(s.g_nodes[l1].bond_counts.0, [3, 3]);
        assert_eq!(s.g_nodes[l3].bond_counts.0, [2, 2]);
        s.rearrange_between_fixed(l1);
        let h = s.d_nodes[perpendicular].bonds[0];
        assert_eq!(s.bonds[h].g_node, l3);
        assert_eq!(s.partner(h), l2);
        assert_eq!(
            nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[l3].bonds)[0],
            h,
            "the head of the list of l3"
        );
        assert_eq!(s.g_nodes[l1].bond_counts.0, [2, 2]);
        assert_eq!(s.g_nodes[l3].bond_counts.0, [3, 3]);
        let flags = s.d_nodes[perpendicular].data.flags;
        assert_eq!(flags & (ALIGNMENT_SPECIFIED | ALIGNMENT_LOCKED), 0);
        assert_eq!(flags & MEASURED_SIDE, MEASURED_SIDE, "the bit 0x10 stays");
        for d in [parallel, identity] {
            assert_eq!(s.bonds[s.d_nodes[d].bonds[0]].g_node, l1, "a bond to l3 stays");
        }
    }

    #[test]
    #[should_panic(expected = "DCM2_g_node::rearrange_bf_equivalences (0x903e20) comes with task K.3")]
    fn a_fixed_line_with_no_identity_bond_stops() {
        let (mut s, [l1, ..], [.., identity]) = fixed_line_with_an_identical();
        s.d_nodes[identity].flags &= !IDENTITY;
        s.rearrange_between_fixed(l1);
    }

    #[test]
    #[should_panic(expected = "the root 2 of the identity bond in rearrange_between_fixed (0x904700)")]
    fn the_root_2_stops() {
        let (mut s, [l1, ..], [.., identity]) = fixed_line_with_an_identical();
        s.d_nodes[identity].circle_roots = [2, 2];
        s.rearrange_between_fixed(l1);
    }
}
