//! The rule `zero_tangent_triangle` (0xa27cf0, static) of `strip_zero_triangles` (0xa288e0): a circle C has a TANGENT
//! to a line L and a TANGENT to a line M that is parallel to L. If the two lines touch C at the same point, they are
//! one line, and the rule makes an IDENTICAL of L and M.
//!
//! The helpers are `DCM2_st_zero_tangent_triangle` (0xa84bc0), `coincident_fixed_point_on_circle` (0xa27bf0),
//! `DCM2_g_node_util::line_coi_to_two_fixed_points` (0x605520), and
//! `DCM2_g_node::identical_or_line_positioned_to_fixed` (0x5ff420, with its part 0x5e0af0).

use std::collections::HashSet;

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::System;
use super::effectively_fixed::geometries_coincident;
use super::nodes::{Bond, DNode, GNode};
use super::type_classes::GComp;
use super::type_classes::merge::IDENTICAL_GEOMETRIES_MARK;
use super::zero_triangles::{D_BETWEEN_FIXED, D_IDENTITY};
use crate::branch::jbe;
use crate::construct::bond::BondData;
use crate::construct::circle_centre::measures_ok;
use crate::construct::ellipse::help_point_available_at;
use crate::measure::dimension_points::gm_near_point_with_globals;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::NodeList;
use crate::model::status::NodeStatus;

/// The constraint type 42 of `store_all_active(42)` in the pattern test of `zero_tangent_triangle` (decompiled line
/// 355).
const PATTERN: ConstraintKind = ConstraintKind(42);

/// The point where the geometry that moves of the bond data `b` touches its partner, for
/// `DCM2_st_zero_tangent_triangle` (0xa84bc0). O(1).
///
/// With `DCM2_bond_data::help_point_available` (0x2be180: the type +140 is not 0, the bond has dimension data, and
/// the end of the geometry that moves has a help point), the point is `vector(true)` (slot 3) of the help object of
/// that end (`enquire_help_point`, 0x2be270). Else it is the near point on the geometry that moves of
/// `DCM2_gm_near_point(&q, partner, geometry that moves, null)` (0x5ccef0), with q set to (0, 0) before the call.
///
/// # Panics
///
/// For a help point that is not a help vector (a help parameter, task B.3), and for the panics of
/// [`gm_near_point_with_globals`].
pub(crate) fn touch_point(b: &BondData) -> Vec2 {
    let moving = b.moving();
    let available = b.moving_kind.0 != 0
        && b.dimension
            .is_some_and(|data| help_point_available_at(&data, b.order, moving.kind));
    if !available {
        return gm_near_point_with_globals(b.fixed(), moving, b.globals.linear, &b.globals).0;
    }
    let data = b.dimension.expect("a help point is available only with dimension data");
    let end = usize::from(!b.order);
    data.vectors[end]
        .as_ref()
        .unwrap_or_else(|| panic!("the help parameter of DCM2_st_zero_tangent_triangle (0xa84bc0) comes with task B.3"))
        .vector(b.view().state, true)
}

/// `DCM2_st_zero_tangent_triangle(a1, a2)` (0xa84bc0): `true` if the two bonds touch the geometry that moves at the
/// same side. The two bonds are bonds of a circle (the geometry that moves) to two lines. O(1).
///
/// 1. d2 and d1 are the directions of the partners (`gm_direction_f`, `a2` first). The result is `false` if the
///    angular resolution A is more than `|d1 · d2|` (`comisd` with `jbe` at 0xa84c1a, thus a NaN continues). `·` is
///    `D3U_vec2::operator%`.
/// 2. h1 and h2 are the touch points of `a1` and of `a2` ([`touch_point`]), in this sequence.
/// 3. c2 and c1 are the centres of the geometries that move (slot 53 with `true`), `a2` first. The result is
///    `(c1 − h1) · (c2 − h2) > L` (`comisd` with `setnbe`, thus a NaN gives `false`). L is the linear resolution.
///
/// # Panics
///
/// For a bond data with no geometry that moves or no partner, and for the panics of [`touch_point`].
pub(crate) fn st_zero_tangent_triangle(a1: &BondData, a2: &BondData) -> bool {
    let (linear, angular) = (a1.globals.linear, a1.globals.angular);
    let d2 = a2.gm_direction_f();
    let d1 = a1.gm_direction_f();
    if !jbe(angular, d1.dot(d2).abs()) {
        return false;
    }
    let h1 = touch_point(a1);
    let h2 = touch_point(a2);
    let v2 = a2.moving().value(a2.view()) - h2;
    let v1 = a1.moving().value(a1.view()) - h1;
    v1.dot(v2) > linear
}

impl<F: Application> System<F> {
    /// `zero_tangent_triangle(h, system_dimension_list)` (0xa27cf0, static): `h` is the bond of the circle C of a
    /// TANGENT to the line L. For each other TANGENT of C to a line M that is parallel to L and that touches C at the
    /// point of L, the two lines are one line. The result is the count of the new COINCIDENT d nodes of L and M.
    /// O(b) for b bonds of C, plus the callees.
    ///
    /// Before the walk, the rule reads `store_all_active(TANGENT)` of C, `fixed_set(C)` (`fixed_set`,
    /// [`Self::fixed_set_node`]), with a fixed set S `coincident_fixed_point_on_circle(L, S)`
    /// ([`Self::coincident_fixed_point_on_circle`]), and `my_set(L)`. Then it walks the stack from the top. Each bond
    /// t that is not `h`, to the node M:
    ///
    /// 1. M is a line, M is parallel to L (the class +148, [`Self::g_parallel`]), and the identity class (+144) of M
    ///    is 0 or less or it is not the class of L.
    /// 2. L or M is free: a line is pinned if it is fixed (+140 is 0) or
    ///    [`Self::line_coi_to_two_fixed_points`] gives `true`. Two pinned lines skip t. Then
    ///    [`Self::allowed_implication`] of L and M is `true`.
    /// 3. The tests of the bond data of `h` and of t: refer to [`Self::zero_tangent_triangle_tests`].
    /// 4. `causes_tc_contradiction(L, M, IDENTICAL)` ([`Self::causes_identical_contradiction`]) is `false`.
    /// 5. `make_constraint(L, IDENTICAL, M, system_dimension_list, null, null, NOT_SPECIFIED, false, true)`
    ///    ([`Self::make_identical`]). If the TANGENT T of t is not between fixed geometries (bit 1 of +296), T gets a
    ///    `DCM2_constraint_loop` ("zero_tangent_triangle", with `collect_constraint_loops(0)`) with T and the new d
    ///    node as the implied d node, then slot 58 (`prune`) with the status 14.
    /// 6. With `collect_constraint_loops(0)`: the loops "make_status_dependences" of the new d node: refer to
    ///    [`Self::zero_tangent_triangle_dependences`].
    ///
    /// The count increases by 1 for each make, and the walk continues with the stack of the start.
    ///
    /// # Panics
    ///
    /// For a set of L, for an act with types tables that are not complete with a mark other than
    /// `DCM2_geo_2d::identical` (task B.5, part u), and for the panics of the callees.
    pub(crate) fn zero_tangent_triangle(&mut self, h: Id<Bond>, system: Id<NodeList<DNode>>) -> i32 {
        let circle = self.bonds[h].g_node;
        let line = self.other_node(h);
        let mut stack = Vec::new();
        self.store_active_bonds_of_kind(circle, ConstraintKind::TANGENT, None, &mut stack);
        let circle_set = self.fixed_set_node(circle, None);
        let fixed_point = circle_set.and_then(|set| self.coincident_fixed_point_on_circle(line, set));
        assert!(
            self.my_set(line).is_none(),
            "the set of the line of zero_tangent_triangle (0xa27cf0) comes with task B.5"
        );
        let p = self.partition_of(circle);
        let tt = self.active_tt(p);
        let mut count = 0;
        for t in stack.into_iter().rev() {
            if t == h {
                continue;
            }
            let other = self.other_node(t);
            if self.geometry(other).kind != GeometryKind::LINE || !self.zero_tangent_triangle_candidate(line, other) {
                continue;
            }
            if !self.zero_tangent_triangle_tests(h, t, circle_set, fixed_point) {
                continue;
            }
            // The types tables of the partition can have a mark of the make (task B.5, part t): the port then cannot
            // read the classes. As in `zero_triangle`, the mark of `DCM2_geo_2d::identical` acts without the test.
            let marks = self.type_classes.marks(p, tt);
            if marks.is_empty() {
                if self.causes_identical_contradiction(line, other, tt) {
                    continue;
                }
            } else {
                assert!(
                    marks.iter().all(|mark| mark == IDENTICAL_GEOMETRIES_MARK),
                    "zero_tangent_triangle (0xa27cf0) with types tables that are not complete ({}): \
                     causes_tc_contradiction comes with task B.5 (part u)",
                    marks.join(", ")
                );
            }
            let new = self.make_identical(p, line, other, system);
            let tangent = self.bonds[t].d_node;
            let between_fixed = |s: &Self, d: Id<DNode>| s.d_nodes[d].flags & D_BETWEEN_FIXED != 0;
            if !between_fixed(self, tangent) {
                if self.collect_constraint_loops(p, 0) {
                    self.partitions[p].plan.zero_triangle_loops.push(vec![tangent, new]);
                }
                self.prune_without_t_nodes(tangent, NodeStatus::Pruned);
            }
            if self.collect_constraint_loops(p, 0) {
                let own = self.bonds[h].d_node;
                let mut members = vec![own, tangent];
                members.extend(self.zero_tangent_triangle_path(circle, tangent));
                let loops: Vec<Vec<Id<DNode>>> = (members.into_iter())
                    .filter(|&d| !between_fixed(self, d))
                    .map(|d| vec![d, new])
                    .collect();
                self.partitions[p].plan.zero_triangle_loops.extend(loops);
            }
            count += 1;
        }
        count
    }

    /// The tests of steps 1 and 2 of [`Self::zero_tangent_triangle`] for the lines L (`line`) and M (`other`)
    /// (decompiled lines 126 to 144 of 0xa27cf0). O(b) for the bonds of the two lines and their identicals.
    fn zero_tangent_triangle_candidate(&self, line: Id<GNode>, other: Id<GNode>) -> bool {
        if !self.g_parallel(other, line) {
            return false;
        }
        let class = self.g_nodes[other].identity_class;
        if class > 0 && self.g_nodes[line].identity_class == class {
            return false;
        }
        let pinned = |g: Id<GNode>| self.g_nodes[g].fixed.0 == 0 || self.line_coi_to_two_fixed_points(g);
        if pinned(line) && pinned(other) {
            return false;
        }
        self.allowed_implication(line, other)
    }

    /// The step 3 of [`Self::zero_tangent_triangle`] for the bond `h` of the circle C to L and the bond `t` of C (or
    /// of an identical of C) to M (decompiled lines 145 to 202 of 0xa27cf0). The result is `false` if the step skips
    /// `t`. `circle_set` is the fixed set of C, and `fixed_point` is the result of `coincident_fixed_point_on_circle`
    /// for L. O(b) for the bonds of the nodes, plus the bond data.
    ///
    /// 1. b1 and b2 are the bond data of `h` and of `t` (`DCM2_collect_bond_data`, 0x61e030: slot 326 with no value).
    ///    [`st_zero_tangent_triangle`] of b1 and b2 must be `true`.
    /// 2. If `constraint_not_of_type(M, L, PARALLEL)` ([`Self::constraint_not_of_type`]) gives a d node, the two
    ///    TANGENT d nodes must have help points (`n_help_points` is more than 0, the d node of `t` first).
    /// 3. `my_set(L)` is null in the port, thus the test of the sets does not occur.
    /// 4. With a fixed point P of L and no help point at the ends of `h` and of `t`
    ///    (`DCM2_d_node::help_point_available`, [`Self::d_help_point_available`], `h` first): Q is
    ///    `coincident_fixed_point_on_circle(M, S)`. With a Q, `DCM2_geometries_coincident(P, Q, L, A)` must be
    ///    `true`.
    /// 5. If `measures_ok(false)` of b1 or of b2 is `false` (b1 first), the pattern test
    ///    [`Self::zero_tangent_triangle_pattern_test`] must be `false`.
    ///
    /// # Panics
    ///
    /// For the panics of the bond data, of [`st_zero_tangent_triangle`], of `measures_ok`, and of the pattern test.
    fn zero_tangent_triangle_tests(
        &self,
        h: Id<Bond>,
        t: Id<Bond>,
        circle_set: Option<Id<GNode>>,
        fixed_point: Option<Id<GNode>>,
    ) -> bool {
        let (line, other) = (self.other_node(h), self.other_node(t));
        let (own, tangent) = (self.bonds[h].d_node, self.bonds[t].d_node);
        let b1 = self.load_into_bond(h, false).0;
        let b2 = self.load_into_bond(t, false).0;
        if !st_zero_tangent_triangle(&b1, &b2) {
            return false;
        }
        if self
            .constraint_not_of_type(other, line, ConstraintKind::PARALLEL)
            .is_some()
            && (self.n_help_points(tangent) == 0 || self.n_help_points(own) == 0)
        {
            return false;
        }
        if let Some(point) = fixed_point
            && !self.d_help_point_available(own, h)
            && !self.d_help_point_available(tangent, t)
        {
            let set = circle_set.expect("a fixed point of the line comes from the fixed set of the circle");
            if let Some(other_point) = self.coincident_fixed_point_on_circle(other, set)
                && !self.nodes_coincident(point, other_point)
            {
                return false;
            }
        }
        if measures_ok(&b1, false) && measures_ok(&b2, false) {
            return true;
        }
        !self.zero_tangent_triangle_pattern_test(h, t)
    }

    /// The pattern test of [`Self::zero_tangent_triangle_tests`] (decompiled lines 185 to 398 of 0xa27cf0): `true` if
    /// the rule skips the bond `t`. O(b²) for the bonds of the lines and the circles.
    ///
    /// The test walks `store_all_active(TANGENT)` of L from the top. For each bond u to a circle D (the types 2 and
    /// 12) whose identity class (+144) is 0 or less or not the class of C, `tangent_to(M, D, &v, null)`
    /// ([`Self::tangent_bond_to`]) must give a bond v. If [`st_zero_tangent_triangle`] of the bond data of the pairs of
    /// u and of v is `false`, the rule reads `store_all_active(42)` of the node of u: an item there can skip `t`.
    ///
    /// # Panics
    ///
    /// For an item of `store_all_active(42)`: the circular pattern test (slot 134, `DCM2_g_node::concentric`, and
    /// `DCM2_g_node::patterned`) comes with task B.4.
    fn zero_tangent_triangle_pattern_test(&self, h: Id<Bond>, t: Id<Bond>) -> bool {
        let circle = self.bonds[h].g_node;
        let (line, other) = (self.other_node(h), self.other_node(t));
        let class = self.g_nodes[circle].identity_class;
        let pair = |b: Id<Bond>| self.bonds[b].pair.expect("a bond of a d node has a pair");
        let mut tangents = Vec::new();
        self.store_active_bonds_of_kind(line, ConstraintKind::TANGENT, None, &mut tangents);
        for u in tangents.into_iter().rev() {
            let d = self.other_node(u);
            let d_class = self.g_nodes[d].identity_class;
            if !matches!(self.geometry(d).kind.0, 2 | 12) || (d_class > 0 && d_class == class) {
                continue;
            }
            let Some(v) = self.tangent_bond_to(other, d) else {
                continue;
            };
            let b3 = self.load_into_bond(pair(u), false).0;
            let b4 = self.load_into_bond(pair(v), false).0;
            if st_zero_tangent_triangle(&b3, &b4) {
                continue;
            }
            let mut patterns = Vec::new();
            self.store_active_bonds_of_kind(self.bonds[u].g_node, PATTERN, None, &mut patterns);
            assert!(
                patterns.is_empty(),
                "the circular pattern test of zero_tangent_triangle (0xa27cf0, decompiled lines 355 to 392) comes with \
                 task B.4"
            );
        }
        false
    }

    /// The d nodes of the `stack_equivalence_path` of step 6 of [`Self::zero_tangent_triangle`] (decompiled lines 251
    /// to 310 of 0xa27cf0): the path of the position (512) from the circle C to the end of the TANGENT `tangent` that
    /// is in the identity class (+144) of C, from the top of the stack. O(n + b) for the walk.
    ///
    /// The class of C must be more than 0. The first end (+120) goes first: if it has the class of C, the path goes to
    /// it unless it is C. Else the second end must be a different node with the class of C. Each other case gives no
    /// d node.
    fn zero_tangent_triangle_path(&self, circle: Id<GNode>, tangent: Id<DNode>) -> Vec<Id<DNode>> {
        let class = self.g_nodes[circle].identity_class;
        if class <= 0 {
            return Vec::new();
        }
        let [first, second] = self.d_nodes[tangent].bonds.map(|b| self.bonds[b].g_node);
        let end = if self.g_nodes[first].identity_class == class {
            first
        } else if self.g_nodes[second].identity_class == class {
            second
        } else {
            return Vec::new();
        };
        if end == circle {
            return Vec::new();
        }
        self.equivalence_path(circle, end, GComp::POSITION)
    }

    /// `coincident_fixed_point_on_circle(line, set)` (0xa27bf0, static): the fixed set of the first point, from the
    /// top of `store_all_active(COINCIDENT)` of `line`, with a fixed set (`fixed_set`, [`Self::fixed_set_node`]) whose
    /// geometry coincides with the geometry of `set` (`DCM2_geometries_coincident(set, fixed set, L, A)`). O(b) for
    /// the bonds of the line and its identicals.
    ///
    /// # Panics
    ///
    /// For the panics of [`geometries_coincident`].
    pub(crate) fn coincident_fixed_point_on_circle(&self, line: Id<GNode>, set: Id<GNode>) -> Option<Id<GNode>> {
        let mut stack = Vec::new();
        self.store_active_bonds_of_kind(line, ConstraintKind::COINCIDENT, None, &mut stack);
        stack.into_iter().rev().find_map(|h| {
            let point = self.other_node(h);
            if self.geometry(point).kind != GeometryKind::POINT {
                return None;
            }
            let fixed = self.fixed_set_node(point, None)?;
            self.nodes_coincident(set, fixed).then_some(fixed)
        })
    }

    /// `DCM2_geometries_coincident(g1, g2, L, A)` (0x5c4ab0) of the geometries of two nodes, with the linear and the
    /// angular resolutions of the manager globals (+88 and +96). O(1).
    ///
    /// # Panics
    ///
    /// For the panics of [`geometries_coincident`].
    pub(crate) fn nodes_coincident(&self, g1: Id<GNode>, g2: Id<GNode>) -> bool {
        let globals = self.bond_globals();
        let r = self.globals.resolutions;
        geometries_coincident(
            &self.bond_geometry(g1),
            &self.bond_geometry(g2),
            r.linear,
            r.angular,
            &globals,
        )
    }

    /// `DCM2_g_node_util::line_coi_to_two_fixed_points(g)` (0x605520): `true` if the line `g` has COINCIDENT bonds to
    /// two points that are fixed or positioned to fixed geometries
    /// ([`Self::identical_or_line_positioned_to_fixed`]) and that are not in one identity class. A node that is not
    /// a line gives `false`. O(b) for the bonds of the line, plus the walks of the points.
    ///
    /// The function walks `store_all_active(COINCIDENT)` of `g` from the top. The first such point goes onto a
    /// stack. Each next such point goes onto the stack if its identity class (+144) is more than 0 and is the class of
    /// each point of the stack. Else the result is `true`.
    pub(crate) fn line_coi_to_two_fixed_points(&self, g: Id<GNode>) -> bool {
        if self.geometry(g).kind != GeometryKind::LINE {
            return false;
        }
        let mut stack = Vec::new();
        self.store_active_bonds_of_kind(g, ConstraintKind::COINCIDENT, None, &mut stack);
        let mut points: Vec<Id<GNode>> = Vec::new();
        for h in stack.into_iter().rev() {
            let point = self.other_node(h);
            if self.geometry(point).kind != GeometryKind::POINT || !self.identical_or_line_positioned_to_fixed(point) {
                continue;
            }
            let class = self.g_nodes[point].identity_class;
            let one_class = class > 0 && points.iter().all(|&q| self.g_nodes[q].identity_class == class);
            if !points.is_empty() && !one_class {
                return true;
            }
            points.push(point);
        }
        false
    }

    /// `DCM2_g_node::identical_or_line_positioned_to_fixed()` (0x5ff420): `true` if `g` is fixed (+140 is 0), or if a
    /// walk from `g` finds a fixed node. O(n + b) for the nodes and the active bonds of the walk.
    ///
    /// The walk (0x5e0af0) follows the active bonds of each node from the head, to a node with no flag of the walk
    /// (`DCM2_auto_reset_flag`). It follows an identity (bit 0 of d +296). From a line to a line, it also follows a
    /// DISTANCE (+236 is 0) that is not an internal equal distance and has no variable (+128). The other node gets the
    /// flag. If it is fixed, or if the walk from it gives `true`, the result is `true`.
    pub(crate) fn identical_or_line_positioned_to_fixed(&self, g: Id<GNode>) -> bool {
        let mut flagged = HashSet::from([g]);
        self.g_nodes[g].fixed.0 == 0 || self.positioned_to_fixed_from(g, &mut flagged)
    }

    /// The walk of [`Self::identical_or_line_positioned_to_fixed`] from the node `g` (0x5e0af0). O(n + b).
    fn positioned_to_fixed_from(&self, g: Id<GNode>, flagged: &mut HashSet<Id<GNode>>) -> bool {
        let line = self.geometry(g).kind == GeometryKind::LINE;
        for h in self.active_bonds(g) {
            let other = self.other_node(h);
            if flagged.contains(&other) {
                continue;
            }
            let d = self.bonds[h].d_node;
            let node = &self.d_nodes[d];
            let follows = node.flags & D_IDENTITY != 0
                || (line
                    && self.geometry(other).kind == GeometryKind::LINE
                    && node.kind == ConstraintKind::DISTANCE
                    && !self.an_internal_equal_distance(d)
                    && !self.dimension_has_variable(d));
            if !follows {
                continue;
            }
            flagged.insert(other);
            if self.g_nodes[other].fixed.0 == 0 || self.positioned_to_fixed_from(other, flagged) {
                return true;
            }
        }
        false
    }
}
