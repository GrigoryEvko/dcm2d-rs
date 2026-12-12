//! `DCM2_imply_pattern_misc(unknown_list, system_dimension_list)` (0x7f8160, decompiled line 1049 of
//! `prune_overconstrained`, 0x644410), with `imply_pattern_misc_case_4` (0x7c72b0), `imply_prune_pattern_misc_case_5`
//! (0x7f43d0), `get_tangent_points` (0x7c5260), and `imply_concentric_hexagons` (0x7cf1b0). Task C.1pc.
//!
//! The entry test: the unknown list is not empty and the PATTERNED count (global data +80) is not 0. Then the rule
//! walks the unknown list from the head:
//!
//! - A circular pattern node P (the type 17) gets its pattern tree T (`DCM2_pattern_tree(P, true, true, false,
//!   null)`) and the steps of [`System::circular_pattern_misc`]: the concentric circles (part A), the circles tangent
//!   to two patterned circles (part B), the equal radii (part C), `imply_pattern_misc_case_4`,
//!   `imply_prune_pattern_misc_case_5`, the COINCIDENT of a symmetry axis and a point of a second pattern with half
//!   the value ("imply_pattern_misc_case_23", part D), and the COINCIDENT of a symmetry axis and the centre of the
//!   pattern ("imply_sym_axes_pat_centre", part E). A pattern with the count 6 (+540) goes onto the stack of the
//!   hexagons.
//! - A linear pattern node (the type 16): the line tangent to two patterned circles
//!   ("imply_tangent_line_to_patterned_circles", [`System::linear_pattern_misc`]).
//!
//! At the end, with two or more hexagons and the type classes ([`System::use_type_classes`]), each pair of hexagons
//! with different centre classes gets `imply_concentric_hexagons` ([`System::concentric_hexagons`]).
//!
//! The stacks of the original (`store_all_active`) grow downward, and each walk of the rule reads its stack from the
//! top: the port reads [`System::active_stack`], which is in that order.
//!
//! Measured with `callgrind` on the 793 `matrix` scenarios of the seeds 0 thru 799 (task C.1lw): the result is `true`
//! in 33 scenarios, and the only `make_constraint` of the rule that runs is the one of part E at 0x7fa85e (32
//! scenarios, with `make_concentric_point` in 3). `imply_pattern_misc_case_4` and `imply_prune_pattern_misc_case_5`
//! run in 260 scenarios.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::super::patterns::{PatternTree, only_circles, points_and_lines};
use crate::branch::jbe;
use crate::model::NodeStatus;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, nodes_of};
use crate::system::nodes::{Bond, DNode, GNode, VNode};
use crate::system::type_classes::{GComp, TypeClass};
use crate::system::{Partition, System};

/// The internal type 40: the star d node of a symmetry star on an end
const SYMMETRY_STAR_D: ConstraintKind = ConstraintKind(40);
/// The internal type 42: the star d node of a pattern star on an end
const PATTERN_STAR_D: ConstraintKind = ConstraintKind(42);
/// The count +540 of a circular pattern that goes onto the stack of the hexagons, and that
/// `imply_pattern_misc_case_4` needs
const HEXAGON_COUNT: i32 = 6;
/// The largest difference of two multipliers of `imply_prune_pattern_misc_case_5` (the signed compare with 10)
const CASE_5_MULT_SPAN: i32 = 10;
/// The component of a rigid star with the centre and the angle (+552)
const CENTRE_AND_ANGLE: i32 = 3;

/// The skewer point of `get_tangent_points` (`DCM2_skewer_point`, 24 bytes): the bond of the circle to the tangent
/// point P, the bond of P to the line L perpendicular to the reference, and the bond of L to the centre point Q.
type SkewerPoint = [Id<Bond>; 3];

/// The label of the flow of a circular pattern in [`System::circular_pattern_misc`] after the parts A and B.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Step {
    /// Line 731: part C (the equal radii)
    EqualRadii,
    /// `LABEL_104`
    AfterEqualRadii,
    /// `LABEL_105`: `imply_pattern_misc_case_4`, then `imply_prune_pattern_misc_case_5` if the first gives `false`
    Cases,
    /// `LABEL_146`: the two case functions, with no read of their results
    BothCases,
    /// `LABEL_147`: `imply_prune_pattern_misc_case_5` with no read of its result
    Case5,
    /// `LABEL_148`
    AfterCases,
    /// `LABEL_150`: part D
    Case23,
    /// `LABEL_155`: part E
    SymmetryAxes,
    /// `LABEL_109`: the end of the pattern
    Done,
}

impl<F: Application> System<F> {
    /// `DCM2_imply_pattern_misc(unknown_list, system_dimension_list)` (0x7f8160) for the partition `p`: refer to the
    /// module doc. The result is `true` if the rule makes a constraint or a line. O(n·w) for the n nodes of the
    /// unknown list and the cost w of the steps of one pattern.
    ///
    /// # Panics
    ///
    /// As [`Self::circular_pattern_misc`], [`Self::linear_pattern_misc`], and [`Self::concentric_hexagons`].
    pub(crate) fn imply_pattern_misc(&mut self, p: Id<Partition>) -> bool {
        let (unknown, list) = (self.partitions[p].unknown, self.partitions[p].system_dimensions);
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, unknown);
        if nodes.is_empty() || self.partitions[p].global_data.patterned == 0 {
            return false;
        }
        let mut result = false;
        // The stack `src` of the hexagons, in the sequence of the pushes.
        let mut hexagons = Vec::new();
        for g in nodes {
            match self.geometry(g).kind {
                GeometryKind::CIRCULAR_PATTERN => {
                    result = self.circular_pattern_misc(p, g, list, result);
                    if self.circular_count(g) == HEXAGON_COUNT {
                        hexagons.push(g);
                    }
                }
                GeometryKind::LINEAR_PATTERN => {
                    if self.linear_pattern_misc(p, g) {
                        result = true;
                    }
                }
                _ => {}
            }
        }
        // `LABEL_54`: a signed compare of the low dword of the count with 1.
        if hexagons.len() <= 1 || !self.use_type_classes() {
            return result;
        }
        hexagons.reverse();
        self.concentric_hexagons_of(&hexagons) || result
    }

    /// The count +540 of a circular pattern node `g`. O(1).
    fn circular_count(&self, g: Id<GNode>) -> i32 {
        self.g_nodes[g].pattern.as_ref().map_or(0, |data| data.int_540)
    }

    /// The steps of one circular pattern node `pattern` (decompiled lines 266 thru 1550) with the result `result` of
    /// the earlier nodes (`v202`). The return value is the new result. O(t²·b³) for the t nodes of the tree and the
    /// b bonds of the walks.
    ///
    /// With the count c of the tree (+32, signed):
    ///
    /// 1. c more than 2: part A ([`Self::misc_concentric_circles`]). The flag `v199` is 1 if it makes a CONCENTRIC,
    ///    else `result` (`LABEL_209`, also for c not more than 2).
    /// 2. A tree that is not empty: the result becomes the result of part B ([`Self::misc_tangent_circles`]).
    /// 3. If the result or `v199` is set: c not more than 3 goes to the two case functions, else `v199` becomes 1.
    ///    Else c not more than 3 goes to `LABEL_105`.
    /// 4. Part C ([`Self::misc_equal_radii`]) needs `value_dimensioned` (slot 370) of the pattern and a tree that is
    ///    not empty. A make goes to the two case functions (`LABEL_146`). Else `v199` set goes there too, and else
    ///    the flow goes to `LABEL_105`.
    /// 5. `LABEL_105`: `imply_pattern_misc_case_4` `true` goes to `LABEL_147`. Else the result is
    ///    `imply_prune_pattern_misc_case_5`: `true` goes to `LABEL_148`, else c not more than 1 is the end.
    /// 6. `LABEL_146` and `LABEL_147`: the case functions, with no read of their results. `LABEL_148`: the result
    ///    becomes `true`, and c not more than 1 is the end.
    /// 7. `LABEL_150`: part D ([`Self::imply_pattern_misc_case_23`]). A make gives the result `true`. Then c not more
    ///    than 1 is the end.
    /// 8. `LABEL_155`: part E ([`Self::imply_sym_axes_pat_centre`]). A make gives the result `true`.
    ///
    /// # Panics
    ///
    /// As the parts and the case functions.
    fn circular_pattern_misc(
        &mut self,
        p: Id<Partition>,
        pattern: Id<GNode>,
        list: Id<NodeList<DNode>>,
        result: bool,
    ) -> bool {
        let tree = self.pattern_tree(pattern);
        let count = i32::try_from(tree.len()).expect("a pattern tree has less than 2³¹ nodes");
        let mut result = result;
        let mut prev = result;
        if count > 2 {
            let reference = self.pattern_reference(pattern);
            if self.misc_concentric_circles(&tree, reference, list) {
                prev = true;
            }
        }
        if !tree.nodes.is_empty() {
            result = self.misc_tangent_circles(&tree, list);
        }
        let mut step = if result || prev {
            if count <= 3 {
                Step::BothCases
            } else {
                prev = true;
                Step::EqualRadii
            }
        } else if count <= 3 {
            Step::Cases
        } else {
            Step::EqualRadii
        };
        loop {
            step = match step {
                Step::EqualRadii => {
                    let made = self.pattern_value_dimensioned(pattern) > 0
                        && !tree.nodes.is_empty()
                        && self.misc_equal_radii(&tree, list);
                    if made { Step::BothCases } else { Step::AfterEqualRadii }
                }
                Step::AfterEqualRadii => {
                    if prev {
                        Step::BothCases
                    } else {
                        Step::Cases
                    }
                }
                Step::Cases => {
                    if self.imply_pattern_misc_case_4(&tree, Some(list)) {
                        Step::Case5
                    } else {
                        result = self.imply_prune_pattern_misc_case_5(&tree, Some(list), false);
                        if result {
                            Step::AfterCases
                        } else if count <= 1 {
                            Step::Done
                        } else {
                            Step::Case23
                        }
                    }
                }
                Step::BothCases => {
                    let _ = self.imply_pattern_misc_case_4(&tree, Some(list));
                    Step::Case5
                }
                Step::Case5 => {
                    let _ = self.imply_prune_pattern_misc_case_5(&tree, Some(list), false);
                    Step::AfterCases
                }
                Step::AfterCases => {
                    result = true;
                    if count > 1 { Step::Case23 } else { Step::Done }
                }
                Step::Case23 => {
                    if self.imply_pattern_misc_case_23(p, &tree) {
                        result = true;
                    }
                    if count <= 1 { Step::Done } else { Step::SymmetryAxes }
                }
                Step::SymmetryAxes => {
                    if self.imply_sym_axes_pat_centre(p, &tree) {
                        result = true;
                    }
                    Step::Done
                }
                Step::Done => break,
            };
        }
        result
    }

    /// Part A (decompiled lines 275 thru 461): the CONCENTRIC of a circle and the reference R of the pattern of
    /// `tree`. The result is `true` if the part makes a CONCENTRIC. O(t·b³) for the t nodes of the tree and the b
    /// bonds of the walks.
    ///
    /// For each point X of the tree from the head, each circle C (the types 2 and 12) of `store_all_active(X,
    /// COINCIDENT)` from the top that is not concentric to R (`DCM2_g_node::concentric`), with
    /// `allowed_implication(C, R)`, and with no `causes_tc_contradiction(C, R, CONCENTRIC)` if the type classes are
    /// in use ([`Self::use_type_classes`]): the COINCIDENT stack S of C must have more than 3 bonds (a signed compare
    /// of the low dword). Y is the first point of S from the top that is not in the identity class of X, with the
    /// multiplier m from the tree node of X to Y (`mult(it, Y)`, 0x7fe2d0) and no `equal_multipliers(m, 0)` (slot
    /// 367). Then the first point Z of S from the top, not in the identity class of X or Y, with the same tests from X
    /// to Z and from Y to Z (`mult(Y, Z)`, 0x7fe1e0) gives `make_constraint(C, CONCENTRIC, R, list, null, null,
    /// NOT_SPECIFIED, false, true)` (0x5f12d0), and the walk goes to the next circle.
    fn misc_concentric_circles(&mut self, tree: &PatternTree, reference: Id<GNode>, list: Id<NodeList<DNode>>) -> bool {
        let pattern = tree.pattern;
        let use_tc = self.use_type_classes();
        let class = |s: &Self, g: Id<GNode>| s.g_nodes[g].identity_class;
        let mut made = false;
        for (it, node) in tree.nodes.iter().enumerate() {
            let x = node.g;
            if self.geometry(x).kind != GeometryKind::POINT {
                continue;
            }
            let cx = class(self, x);
            for h in self.active_stack(x, ConstraintKind::COINCIDENT) {
                let circle = self.other_node(h);
                if !only_circles(self.geometry(circle).kind)
                    || self.concentric(circle, reference)
                    || !self.allowed_implication(circle, reference)
                    || (use_tc && {
                        let tt = self.active_tt(self.partition_of(circle));
                        self.causes_concentric_contradiction(circle, reference, tt)
                    })
                {
                    continue;
                }
                let points: Vec<Id<GNode>> = self
                    .active_stack(circle, ConstraintKind::COINCIDENT)
                    .into_iter()
                    .map(|k| self.other_node(k))
                    .collect();
                if points.len() <= 3 {
                    continue;
                }
                let unequal = |s: &Self, m: Option<i32>| m.is_some_and(|m| !s.equal_multipliers(pattern, m, 0));
                let first = points.iter().copied().find(|&y| {
                    let cy = class(self, y);
                    self.geometry(y).kind == GeometryKind::POINT
                        && !(cy > 0 && cy == cx)
                        && unequal(self, tree.mult_from(it, cx, cy))
                });
                let Some(y) = first else {
                    continue;
                };
                let cy = class(self, y);
                let second = points.iter().any(|&z| {
                    let cz = class(self, z);
                    self.geometry(z).kind == GeometryKind::POINT
                        && (cz <= 0 || (cz != cx && cz != cy))
                        && unequal(self, tree.mult_from(it, cx, cz))
                        && unequal(self, tree.mult(cy, cz))
                });
                if second {
                    let _ = self.make_misc_constraint(circle, ConstraintKind::CONCENTRIC, reference, list);
                    made = true;
                }
            }
        }
        made
    }

    /// Part B (decompiled lines 462 thru 714): the CONCENTRIC of a circle C2 and the centre R of the pattern of
    /// `tree` (slot 369), for a circle C2 tangent to two circles of the tree. The result is `true` if the part makes
    /// a CONCENTRIC (the result `v202` of the original). O(t·b⁴) for the t nodes of the tree and the b bonds of the
    /// walks.
    ///
    /// For each circle C1 of the tree from the head (the types 2 and 12) that is not concentric to R and not
    /// coincident to R (`coincident_to`), and each circle C2 of `store_all_active(C1, TANGENT)` from the top, not in
    /// the identity class of C1, not concentric to R, and with a concentric point O (`concentric_point(false)`):
    ///
    /// 1. C3 is the first circle of `store_all_active(C2, TANGENT)` from the top, not in the identity class of C1 or
    ///    C2, with the multiplier m1 from the tree node of C1 to C3 (`mult(it, C3)`). With no C3, the walk goes to
    ///    the next C2.
    /// 2. For each circle C4 of the TANGENT stack of C1 from the top, not in the identity class of C1, C2, or C3, with
    ///    a tangent point T of C1 and C4 (`DCM2_g_node::tangent_point`, [`Self::misc_tangent_point`]): the pair test
    ///    of [`Self::misc_axis_pair`].
    /// 3. A pair gives `make_constraint(C2, CONCENTRIC, R, list, null, null, NOT_SPECIFIED, false, true)` (0x5f12d0),
    ///    and the walk goes to the next C2.
    fn misc_tangent_circles(&mut self, tree: &PatternTree, list: Id<NodeList<DNode>>) -> bool {
        let centre = self.pattern_reference(tree.pattern);
        let class = |s: &Self, g: Id<GNode>| s.g_nodes[g].identity_class;
        let circle = |s: &Self, g: Id<GNode>| only_circles(s.geometry(g).kind);
        let mut made = false;
        for (it, node) in tree.nodes.iter().enumerate() {
            let c1 = node.g;
            if !circle(self, c1) || self.concentric(c1, centre) || self.coincident_to(c1, centre) {
                continue;
            }
            let k1 = class(self, c1);
            let tangents: Vec<Id<GNode>> = self
                .active_stack(c1, ConstraintKind::TANGENT)
                .into_iter()
                .map(|h| self.other_node(h))
                .collect();
            for &c2 in &tangents {
                let k2 = class(self, c2);
                if !circle(self, c2) || (k2 > 0 && k2 == k1) || self.concentric(c2, centre) {
                    continue;
                }
                let Some(o) = self.concentric_point(c2, false) else {
                    continue;
                };
                let first = self
                    .active_stack(c2, ConstraintKind::TANGENT)
                    .into_iter()
                    .map(|h| self.other_node(h))
                    .find_map(|c3| {
                        let k3 = class(self, c3);
                        if !circle(self, c3) || (k3 > 0 && (k3 == k1 || k3 == k2)) {
                            return None;
                        }
                        tree.mult_from(it, k1, k3).map(|m| (c3, m))
                    });
                let Some((c3, m1)) = first else {
                    continue;
                };
                let k3 = class(self, c3);
                let pair = tangents.iter().any(|&c4| {
                    let k4 = class(self, c4);
                    if !circle(self, c4) || (k4 > 0 && (k4 == k1 || k4 == k2 || k4 == k3)) {
                        return false;
                    }
                    self.misc_tangent_point(c1, c4)
                        .is_some_and(|t| self.misc_axis_pair(tree, [t, c1, c4, o, c2, centre], m1))
                });
                if pair {
                    let _ = self.make_misc_constraint(c2, ConstraintKind::CONCENTRIC, centre, list);
                    made = true;
                }
            }
        }
        made
    }

    /// The pair test of step 2 of [`Self::misc_tangent_circles`] for the tangent point T, the circles C1, C4, and C2,
    /// the concentric point O of C2, the centre R, and the multiplier m1. O(b²) for the b SYMMETRY bonds of T.
    ///
    /// Each pair (h1, h2) of `store_all_active(T, SYMMETRY)` from the top (the second walk starts again at the top for
    /// each h1):
    ///
    /// 1. For h1, the star partner A (`DCM2_h_node::star_partner`) must not be in the identity class of T, must be
    ///    coincident to C4 (`coincident_to(A, C4)`), and must be in the tree. The axis X1 of its d node (slot 287)
    ///    must be a line coincident to O.
    /// 2. For h2, the star partner B must not be in the class of T or A, must be coincident to C1, and must be in the
    ///    tree. The axis X2 must be a line, not in the class of X1, and coincident to O.
    /// 3. The multiplier m2 from A to B (`mult(A, B)`) must give `equal_multipliers(m1, m2)` (slot 367), and R must
    ///    be in the circle C2 (`DCM2_pt_intr_circ`, [`Self::point_in_circle`]).
    fn misc_axis_pair(&self, tree: &PatternTree, nodes: [Id<GNode>; 6], m1: i32) -> bool {
        let [t, c1, c4, o, c2, centre] = nodes;
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        let line = |g: Id<GNode>| self.geometry(g).kind == GeometryKind::LINE;
        let kt = class(t);
        let bonds = self.active_stack(t, SYMMETRY_STAR_D);
        for &h1 in &bonds {
            let a = self.star_partner(h1);
            let ka = class(a);
            if (ka > 0 && ka == kt) || !self.coincident_to(a, c4) || !tree.contains(ka) {
                continue;
            }
            let x1 = self.star_axis(self.bonds[h1].d_node);
            if !line(x1) || !self.coincident_to(x1, o) {
                continue;
            }
            for &h2 in &bonds {
                let b = self.star_partner(h2);
                let kb = class(b);
                if (kb > 0 && (kb == kt || kb == ka)) || !self.coincident_to(b, c1) || !tree.contains(kb) {
                    continue;
                }
                let x2 = self.star_axis(self.bonds[h2].d_node);
                let kx2 = class(x2);
                if !line(x2) || (kx2 > 0 && kx2 == class(x1)) || !self.coincident_to(x2, o) {
                    continue;
                }
                let Some(m2) = tree.mult(ka, kb) else {
                    continue;
                };
                if self.equal_multipliers(tree.pattern, m1, m2) && self.point_in_circle(centre, c2) {
                    return true;
                }
            }
        }
        false
    }

    /// `DCM2_g_node::tangent_point(other, null, null)` (0x5f32d0) of `g`: the first point P of `store_all_active(g,
    /// COINCIDENT)` from the top that `other` is coincident to (`coincident_to(other, P)`), or `None`. A stack of `g`
    /// or of `other` with no bond (the low dword of each count) gives `None`. O(b²) for the COINCIDENT bonds of the
    /// two nodes.
    fn misc_tangent_point(&self, g: Id<GNode>, other: Id<GNode>) -> Option<Id<GNode>> {
        let stack = self.active_stack(g, ConstraintKind::COINCIDENT);
        if stack.is_empty() || self.active_stack(other, ConstraintKind::COINCIDENT).is_empty() {
            return None;
        }
        stack
            .into_iter()
            .map(|h| self.other_node(h))
            .find(|&q| self.geometry(q).kind == GeometryKind::POINT && self.coincident_to(other, q))
    }

    /// `DCM2_pt_intr_circ(a, b)` (0xa894d0): `true` if the position of `a` (slot 50 of a point, else slot 53, the
    /// centre) is in the circle `b`: the radius of `b` (slot 54) is more than the distance to its centre (slot 53,
    /// `comisd` with `seta`). O(1).
    ///
    /// # Panics
    ///
    /// If `b` is not a circle, or if `a` is not a point or a circle (task B.4).
    fn point_in_circle(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let view = self.bond_globals().view;
        let kind = self.geometry(a).kind;
        assert!(
            kind == GeometryKind::POINT || only_circles(kind),
            "slot 53 of DCM2_pt_intr_circ (0xa894d0) of the geometry type {} comes with task B.4",
            kind.0
        );
        let position = self.bond_geometry(a).value(&view);
        let circle = self.bond_geometry(b);
        let centre = circle.value(&view);
        circle.radius(&view) > (position - centre).length()
    }

    /// `make_constraint(g1, kind, g2, list, null, null, NOT_SPECIFIED, false, true)` (0x5f12d0) for a CONCENTRIC, an
    /// EQUAL_RADIUS, or a PERPENDICULAR: [`Self::make_plain_misc_constraint`] (0x5f0ff0 with a5 set), then the class
    /// step. O(n) in the g nodes of the list of `g2`.
    ///
    /// The class step: a CONCENTRIC gives each node of the ring of `g2` with the concentric class (+152) of `g2` the
    /// class of `g1` ([`Self::replace_class_on_ring`]), an EQUAL_RADIUS does the same with the radius class (+156),
    /// and a PERPENDICULAR gives `update_parallel_class(g2, −c)` with the parallel class c of `g1`.
    ///
    /// # Panics
    ///
    /// For another type, and as the callees.
    fn make_misc_constraint(
        &mut self,
        g1: Id<GNode>,
        kind: ConstraintKind,
        g2: Id<GNode>,
        list: Id<NodeList<DNode>>,
    ) -> Id<DNode> {
        let d = self.make_plain_misc_constraint(g1, g2, kind, list);
        match kind {
            ConstraintKind::CONCENTRIC => {
                let class = self.g_nodes[g1].classes[1];
                self.replace_class_on_ring(g2, 1, class);
            }
            ConstraintKind::EQUAL_RADIUS => {
                let class = self.g_nodes[g1].classes[2];
                self.replace_class_on_ring(g2, 2, class);
            }
            ConstraintKind::PERPENDICULAR => {
                let p = self.partition_of(g1);
                let class = self.g_nodes[g1].classes[0];
                self.update_parallel_class(p, g2, class.wrapping_neg());
            }
            _ => panic!("the class step of make_constraint (0x5f12d0) of the type {kind} in imply_pattern_misc"),
        }
        d
    }

    /// `make_constraint(g1, g2, kind, list, null, true, null, true, NOT_SPECIFIED, 3, false)` (0x5f0ff0): the d node
    /// ([`Self::make_constraint`]), its alignment (slot 258) and its type classes (slot 210) of the initialise. O(1)
    /// plus the type classes.
    fn make_plain_misc_constraint(
        &mut self,
        g1: Id<GNode>,
        g2: Id<GNode>,
        kind: ConstraintKind,
        list: Id<NodeList<DNode>>,
    ) -> Id<DNode> {
        let p = self.partition_of(g1);
        let d = self.make_constraint(g1, g2, kind, list);
        self.set_alignment(d);
        self.update_type_classes_of_new_d(p, d);
        d
    }

    /// Part C (decompiled lines 1329 thru 1506): the EQUAL_RADIUS of a fixed circle at a point of the tree and a
    /// circle at the patterned image of its centre. The result is `true` if the part makes an EQUAL_RADIUS. O(t²·b³)
    /// for the t nodes of the tree and the b bonds of the walks.
    ///
    /// For each point X of the tree from the head (the tree node `it`), each bond of `store_all_active(X, COINCIDENT)`
    /// from the top whose other node has a fixed set C (`DCM2_g_node::fixed_set`) that is a circle (the types 2 and
    /// 12) not concentric to the pattern P, and each point Q of `store_all_active(C, COINCIDENT)` from the top, not in
    /// the identity class of X, and in the tree: each node Y of the tree from `it`, not in the class of X or Q, with
    /// the multiplier m from X to Y (`mult(X, Y)`):
    ///
    /// 1. `patterned_to(C, m)` (0x7fe530, [`Self::tree_patterned_to`]) must give null, and `patterned_to(Q, m)` must
    ///    give a node Q2.
    /// 2. For each circle E (the type 2) of `store_all_active(Q2, COINCIDENT, CIRCLE)` (0x5eab30) from the top with no
    ///    equal radius to C (`equal_radius(C, E, false)`, 0x48d110), a concentric point of E, and its fixed set F:
    ///    the centre of C and F must be patterned (`DCM2_geometries_patterned`, [`Self::misc_centres_patterned`]).
    ///    Then `make_constraint(C, EQUAL_RADIUS, E, list, null, null, NOT_SPECIFIED, false, true)` (0x5f12d0), and
    ///    the part ends with `true`.
    ///
    /// # Panics
    ///
    /// As [`Self::misc_centres_patterned`].
    fn misc_equal_radii(&mut self, tree: &PatternTree, list: Id<NodeList<DNode>>) -> bool {
        let pattern = tree.pattern;
        let class = |s: &Self, g: Id<GNode>| s.g_nodes[g].identity_class;
        for (it, node) in tree.nodes.iter().enumerate() {
            let x = node.g;
            if self.geometry(x).kind != GeometryKind::POINT {
                continue;
            }
            let kx = class(self, x);
            for h in self.active_stack(x, ConstraintKind::COINCIDENT) {
                let Some(c) = self.fixed_set_node(self.other_node(h), None) else {
                    continue;
                };
                if !only_circles(self.geometry(c).kind) || self.concentric(c, pattern) {
                    continue;
                }
                for k in self.active_stack(c, ConstraintKind::COINCIDENT) {
                    let q = self.other_node(k);
                    let kq = class(self, q);
                    if self.geometry(q).kind != GeometryKind::POINT || (kq > 0 && kq == kx) || !tree.contains(kq) {
                        continue;
                    }
                    for n in &tree.nodes[it..] {
                        let ky = class(self, n.g);
                        if ky > 0 && (ky == kx || ky == kq) {
                            continue;
                        }
                        let Some(m) = tree.mult(kx, ky) else {
                            continue;
                        };
                        if self.tree_patterned_to(tree, c, m, 0, false).is_some() {
                            continue;
                        }
                        let Some(q2) = self.tree_patterned_to(tree, q, m, 0, false) else {
                            continue;
                        };
                        for b in self.active_stack(q2, ConstraintKind::COINCIDENT) {
                            let e = self.other_node(b);
                            if self.geometry(e).kind != GeometryKind::CIRCLE || self.equal_radius_class(c, e) {
                                continue;
                            }
                            let Some(f) = self
                                .concentric_point(e, false)
                                .and_then(|cp| self.fixed_set_node(cp, None))
                            else {
                                continue;
                            };
                            if self.misc_centres_patterned(c, f, pattern, m) {
                                let _ = self.make_misc_constraint(c, ConstraintKind::EQUAL_RADIUS, e, list);
                                return true;
                            }
                        }
                    }
                }
            }
        }
        false
    }

    /// The test of part C at 0x7f9b17: `DCM2_geometries_patterned(P, F, slot 99 of the pattern, m, L, A, null)`
    /// (0x5c1c20) with the point P of the centre of the circle `c` (slot 169 of its geometry with `true`, a new
    /// `DCM2_point`), the geometry of the fixed set `f`, and the multiplier `m`.
    ///
    /// # Panics
    ///
    /// Always: the test of a new point that is not a g node has no port (task B.4). The walk of part C gets to it only
    /// with a fixed circle at a point of the tree and a fixed concentric point of a circle at the image of its centre.
    fn misc_centres_patterned(&self, c: Id<GNode>, f: Id<GNode>, pattern: Id<GNode>, m: i32) -> bool {
        panic!(
            "DCM2_geometries_patterned (0x5c1c20) of the centre of the circle {c:?} and the fixed set {f:?} with the \
             pattern {pattern:?} and the multiplier {m} in DCM2_imply_pattern_misc (0x7f8160) comes with task B.4"
        )
    }

    /// `DCM2_g_node::equal_radius(b, false)` (0x48d110) of `a`: a circle (the types 2 and 12) and a node of a type
    /// that differs and is not a circle, or two other nodes of different types, give `false`. Else the radius class
    /// (+156) of `a` must not be 0 and must be the class of `b`. O(1).
    fn equal_radius_class(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let (ka, kb) = (self.geometry(a).kind, self.geometry(b).kind);
        let types = if only_circles(ka) {
            only_circles(kb) || ka == kb
        } else {
            ka == kb
        };
        let class = self.g_nodes[a].classes[2];
        types && class != 0 && class == self.g_nodes[b].classes[2]
    }

    /// Part D, "imply_pattern_misc_case_23" (decompiled lines 756 thru 1095), for the pattern P of `tree` in the
    /// partition `p`. The result is `true` if the part makes a COINCIDENT (`concentric_point`, reused as a flag).
    /// O(m + t·i·(i + s)) for the m members of the centre class, the t nodes of the second tree, the i items of the
    /// classes, and the s points of a line class.
    ///
    /// 1. The part needs the type classes ([`Self::use_type_classes`]), a type class of P and a point class K of P
    ///    with no contradiction, and the rigid value v1 of P (`DCM2_pattern_node::rigid_value`, 0x7a06f0) with |v1|
    ///    not less than A (the angular resolution, a `comisd` with `ja`).
    /// 2. Q is the first member of K from the head that is a circular pattern (slot 138) other than P, with a type
    ///    class with no contradiction and a rigid value v2 with A more than |v2 + v2 − v1|. Q gets its tree T2.
    /// 3. For each node G of T2 from the head with a point class K2 that is not K and has no contradiction: slot 48 of
    ///    K2 (`DCM2_pos_type_class::one_mutual_coincident(K, LINE, &L, &h1, &h2)`, 0xb309b0) gives the common line
    ///    class L of the top entry ([`Self::mutual_coincident_classes`]). The stack S gets the bond of each active
    ///    COINCIDENT item of L from the head to a point class (512) whose node is in T2.
    /// 4. With S not empty, for each active SYMMETRY item of K2 from the head, with its star partner B, its star S1
    ///    (slot 280), and the point class of B with no contradiction and a point as its simplest node: S1 must have the
    ///    component 3 (+552), its axis X (the third node) must have a line class LX with no contradiction, and the
    ///    multiplier m from G to B in T must not give `equal_multipliers(m, 0)` (slot 367).
    /// 5. For each bond b of S from the top: Y is `patterned_to(other node of b, m)` in T2. The point class of Y must
    ///    have no contradiction and no active COINCIDENT to LX (slot 32, [`Self::coincident_bond`]), with
    ///    `allowed_implication(Y, X)` and no `causes_tc_contradiction(Y, X, COINCIDENT)`. Then `make_constraint(Y, X,
    ///    COINCIDENT, null, null, true, null, true, NOT_SPECIFIED, 3, false)` (0x5f0ff0) at the head of the system
    ///    dimension list. With `collect_constraint_loops(1)`: the loop "imply_pattern_misc_case_23" with the new d
    ///    node, the star S1, the d nodes of b, h1, and h2, and the stack of `stack_pattern_path(gact, goth, P)` and
    ///    `stack_pattern_path(other node of b, Y, Q)` from its top.
    ///
    /// The port reads the items of K2 from a copy at the start of the walk: a make can add items to the class.
    ///
    /// # Panics
    ///
    /// For a pattern node with no type class or no point class, for a partner or a node Y with no point class, and for
    /// an axis with no line class (the original reads a null class), and as the callees.
    fn imply_pattern_misc_case_23(&mut self, p: Id<Partition>, tree: &PatternTree) -> bool {
        let pattern = tree.pattern;
        if !self.use_type_classes() || self.misc_class_contradicted(self.node_type_class(pattern), "type class") {
            return false;
        }
        let centre = self.point_class(pattern);
        if self.misc_class_contradicted(centre, "point class") {
            return false;
        }
        let centre = centre.expect("the point class of the pattern node has no contradiction");
        let angular = self.globals.resolutions.angular;
        let Some(v1) = self.pattern_rigid_value(pattern) else {
            return false;
        };
        if angular > v1.abs() {
            return false;
        }
        let members = self.type_classes.class(centre).members.clone();
        let half = members.into_iter().find(|&m| {
            m != pattern
                && self.geometry(m).kind == GeometryKind::CIRCULAR_PATTERN
                && !self.misc_class_contradicted(self.node_type_class(m), "type class")
                && self
                    .pattern_rigid_value(m)
                    .is_some_and(|v2| angular > (v2 + v2 - v1).abs())
        });
        let Some(half) = half else {
            return false;
        };
        let tree2 = self.pattern_tree(half);
        let class = |s: &Self, g: Id<GNode>| s.g_nodes[g].identity_class;
        let mut made = false;
        for n2 in tree2.nodes.clone() {
            let g2 = n2.g;
            let Some(k2) = self.point_class(g2) else {
                continue;
            };
            if self.type_classes.class(k2).includes_contradiction() || k2 == centre {
                continue;
            }
            let Some(top) = self
                .mutual_coincident_classes(k2, centre, GComp::LINE, true)
                .first()
                .copied()
            else {
                continue;
            };
            let mut points: Vec<Id<Bond>> = self
                .misc_active_items(top.class)
                .into_iter()
                .filter(|&(bond, other_class)| {
                    self.d_nodes[self.bonds[bond].d_node].kind == ConstraintKind::COINCIDENT
                        && self.type_classes.class(other_class).kind() == GComp::POSITION
                        && tree2.contains(class(self, self.other_node(bond)))
                })
                .map(|(bond, _)| bond)
                .collect();
            points.reverse();
            if points.is_empty() {
                continue;
            }
            for (bond, _) in self.misc_active_items(k2) {
                let d = self.bonds[bond].d_node;
                if self.d_nodes[d].kind != SYMMETRY_STAR_D {
                    continue;
                }
                let partner = self.star_partner(bond);
                let star = self
                    .symmetry_star_of_d(d)
                    .expect("slot 280 of a d node of the type 40 gives its symmetry star");
                let pc = self.point_class(partner);
                if self.misc_class_contradicted(pc, "point class") {
                    continue;
                }
                let simplest = self
                    .simplest_node(pc.expect("a point class with no contradiction"))
                    .expect("DCM2_type_class::simplest_node of a point class in imply_pattern_misc gives a node");
                if self.geometry(simplest).kind != GeometryKind::POINT || self.star_component(star) != CENTRE_AND_ANGLE
                {
                    continue;
                }
                let axis = self.star_third_node(star);
                let lx = self.misc_line_class(axis);
                if self.type_classes.class(lx).includes_contradiction() {
                    continue;
                }
                let Some(m) = tree.mult(class(self, g2), class(self, partner)) else {
                    continue;
                };
                if self.equal_multipliers(pattern, m, 0) {
                    continue;
                }
                for &b in &points {
                    let x = self.other_node(b);
                    let Some(y) = self.tree_patterned_to(&tree2, x, m, 0, false) else {
                        continue;
                    };
                    let py = self.point_class(y);
                    if self.misc_class_contradicted(py, "point class")
                        || self
                            .coincident_bond(py.expect("a point class with no contradiction"), lx, true)
                            .is_some()
                        || !self.allowed_implication(y, axis)
                        || self.causes_coincident_contradiction(y, axis)
                    {
                        continue;
                    }
                    let list = self.partitions[self.partition_of(y)].system_dimensions;
                    let new = self.make_plain_misc_constraint(y, axis, ConstraintKind::COINCIDENT, list);
                    made = true;
                    if self.collect_constraint_loops(p, 1) {
                        let common = |h: Option<Id<Bond>>| {
                            let h = h.expect("one_mutual_coincident (0xb309b0) gives the bonds of its top entry");
                            VNode::D(self.bonds[h].d_node)
                        };
                        let mut members = vec![
                            VNode::D(new),
                            VNode::D(self.star_d_nodes(star)[2]),
                            VNode::D(self.bonds[b].d_node),
                            common(top.this_bond),
                            common(Some(top.other_bond)),
                        ];
                        let (gact, goth) = (self.gact_node(star), self.goth_node(star));
                        members.extend(
                            self.stack_pattern_path(p, gact, goth, pattern, false)
                                .into_iter()
                                .map(VNode::D),
                        );
                        members.extend(self.stack_pattern_path(p, x, y, half, false).into_iter().map(VNode::D));
                        self.partitions[p].plan.pattern_misc_loops.push(members);
                    }
                }
            }
        }
        made
    }

    /// Part E, "imply_sym_axes_pat_centre" (decompiled lines 1106 thru 1327), for the pattern P of `tree` in the
    /// partition `p`: the COINCIDENT of the axis of a symmetry of two patterned points and the centre of P. The
    /// result is `true` if the part makes a COINCIDENT. O(t·i) for the t nodes of the tree and the i items of the
    /// classes, plus the makes.
    ///
    /// 1. The part needs the type classes ([`Self::use_type_classes`]), a type class of P and a point class K of P
    ///    with no contradiction. C is the simplest node of K (`DCM2_type_class::simplest_node`, 0xb351b0).
    /// 2. The value r node V of P (`DCM2_pattern_node::value_dimension(false)`, 0x7a0550) must exist. A rigid V (bit 0
    ///    of +232) needs |slot 95 of V| not less than A (the angular resolution, a `comisd` with `ja`).
    /// 3. The flagged set F1 gets the line class of each active COINCIDENT item of K from the head (the class of the
    ///    other item has the kind 1025).
    /// 4. For each node G of the tree from the head with a point class K2 that is not K and has no contradiction, and
    ///    each active SYMMETRY item of K2 from the head, with the star partner B and the star S (slot 280) new in the
    ///    flagged set F2: the point class of B must have no contradiction, S must have the component 3 (+552), its
    ///    axis X (the third node) must have a line class LX with no contradiction and not in F1, the multiplier m from G
    ///    to B (`mult(G, B)`) must not give `equal_multipliers(m, 0)` (slot 367), `allowed_implication(X, C)` must be
    ///    `true`, and `causes_tc_contradiction(X, C, COINCIDENT)` `false`.
    /// 5. Then a C that is not a point becomes `make_concentric_point(C, D)` (0x5f16b0) with the system dimension list
    ///    D of the partition, and `make_constraint(X, C, COINCIDENT, D, null, true, null, true, NOT_SPECIFIED, 3,
    ///    false)` (0x5f0ff0, the make at 0x7fa85e). LX goes into F1. With `collect_constraint_loops(1)`: the loop
    ///    "imply_sym_axes_pat_centre" with the new d node, the path of C and P (512), the star S, and the stack of
    ///    `stack_pattern_path(gact, goth, P)` from its top.
    ///
    /// The port reads the items of K2 from a copy at the start of the walk: a make can add items to the class.
    ///
    /// # Panics
    ///
    /// For a pattern node with no type class or no point class, for a partner with no point class, for an axis with no
    /// line class, and for a class K with no simplest node at a make (the original reads a null node), and as the
    /// callees.
    fn imply_sym_axes_pat_centre(&mut self, p: Id<Partition>, tree: &PatternTree) -> bool {
        let pattern = tree.pattern;
        if !self.use_type_classes() || self.misc_class_contradicted(self.node_type_class(pattern), "type class") {
            return false;
        }
        let centre = self.point_class(pattern);
        if self.misc_class_contradicted(centre, "point class") {
            return false;
        }
        let centre = centre.expect("the point class of the pattern node has no contradiction");
        let mut point = self.simplest_node(centre);
        let Some(value) = self.pattern_value_dimension(pattern) else {
            return false;
        };
        if self.r_nodes[value].rigid && self.globals.resolutions.angular > self.r_solved_value(value).abs() {
            return false;
        }
        let mut lines: HashSet<Id<TypeClass>> = HashSet::new();
        for (bond, other_class) in self.misc_active_items(centre) {
            if self.d_nodes[self.bonds[bond].d_node].kind == ConstraintKind::COINCIDENT
                && self.type_classes.class(other_class).kind() == GComp::LINE
            {
                lines.insert(other_class);
            }
        }
        let mut stars: HashSet<Id<GNode>> = HashSet::new();
        let list = self.partitions[self.partition_of(pattern)].system_dimensions;
        let class = |s: &Self, g: Id<GNode>| s.g_nodes[g].identity_class;
        let mut made = false;
        for n in tree.nodes.clone() {
            let g = n.g;
            let Some(k2) = self.point_class(g) else {
                continue;
            };
            if k2 == centre || self.type_classes.class(k2).includes_contradiction() {
                continue;
            }
            for (bond, _) in self.misc_active_items(k2) {
                let d = self.bonds[bond].d_node;
                if self.d_nodes[d].kind != SYMMETRY_STAR_D {
                    continue;
                }
                let partner = self.star_partner(bond);
                let star = self
                    .symmetry_star_of_d(d)
                    .expect("slot 280 of a d node of the type 40 gives its symmetry star");
                if !stars.insert(star) {
                    continue;
                }
                if self.misc_class_contradicted(self.point_class(partner), "point class")
                    || self.star_component(star) != CENTRE_AND_ANGLE
                {
                    continue;
                }
                let axis = self.star_third_node(star);
                let lx = self.misc_line_class(axis);
                if self.type_classes.class(lx).includes_contradiction() || lines.contains(&lx) {
                    continue;
                }
                let Some(m) = tree.mult(class(self, g), class(self, partner)) else {
                    continue;
                };
                if self.equal_multipliers(pattern, m, 0) {
                    continue;
                }
                let c = point.expect("DCM2_type_class::simplest_node of the centre class gives a node");
                if !self.allowed_implication(axis, c) || self.causes_coincident_contradiction(axis, c) {
                    continue;
                }
                let c = if self.geometry(c).kind == GeometryKind::POINT {
                    c
                } else {
                    self.make_concentric_point(c, list)
                };
                point = Some(c);
                let new = self.make_plain_misc_constraint(axis, c, ConstraintKind::COINCIDENT, list);
                lines.insert(lx);
                made = true;
                if self.collect_constraint_loops(p, 1) {
                    let mut members = vec![VNode::D(new)];
                    members.extend(
                        self.equivalence_path(c, pattern, GComp::POSITION)
                            .into_iter()
                            .map(VNode::D),
                    );
                    members.push(VNode::D(self.star_d_nodes(star)[2]));
                    let (gact, goth) = (self.gact_node(star), self.goth_node(star));
                    members.extend(
                        self.stack_pattern_path(p, gact, goth, pattern, false)
                            .into_iter()
                            .map(VNode::D),
                    );
                    self.partitions[p].plan.pattern_misc_loops.push(members);
                }
            }
        }
        made
    }

    /// `DCM2_type_class::includes_contradiction()` (0xb32910) of the class `c` of a read of the rule. O(1).
    ///
    /// # Panics
    ///
    /// For no class: the original reads the state of a null class.
    fn misc_class_contradicted(&self, c: Option<Id<TypeClass>>, what: &str) -> bool {
        let c = c.unwrap_or_else(|| {
            panic!("DCM2_imply_pattern_misc (0x7f8160) reads includes_contradiction of a null {what}")
        });
        self.type_classes.class(c).includes_contradiction()
    }

    /// `DCM2_g_node::line_class()` of the line `g`: its class for the mask 1025 in the active tt of its partition.
    /// O(1).
    ///
    /// # Panics
    ///
    /// For no class: the original reads the state of a null class.
    fn misc_line_class(&self, g: Id<GNode>) -> Id<TypeClass> {
        let tt = self.active_tt(self.partition_of(g));
        self.type_classes
            .type_class(g, GComp::LINE, tt)
            .expect("DCM2_imply_pattern_misc (0x7f8160) reads includes_contradiction of a null line class")
    }

    /// The active bond items of the class `c` from the head (the list +104, the items with +52 clear): the bond of
    /// each item (+64) and the class of the item of the other end (+80, then +8 → +24). O(i) for i items.
    ///
    /// # Panics
    ///
    /// For an item with no item of the other end.
    fn misc_active_items(&self, c: Id<TypeClass>) -> Vec<(Id<Bond>, Id<TypeClass>)> {
        let items = self.type_classes.class(c).items.clone();
        items
            .into_iter()
            .filter_map(|t| {
                let item = self
                    .type_classes
                    .item(t)
                    .expect("a bond item of a class is in the arena");
                if item.passive {
                    return None;
                }
                let other = item
                    .partner
                    .and_then(|x| self.type_classes.item(x))
                    .expect("a bond item has the item of the other end (+80)");
                Some((item.bond, other.class))
            })
            .collect()
    }

    /// The component (+552) of the rigid star `star`. O(1).
    ///
    /// # Panics
    ///
    /// If `star` is not a rigid star.
    fn star_component(&self, star: Id<GNode>) -> i32 {
        self.g_nodes[star]
            .rigid_star
            .expect("a symmetry star is a rigid star node (+552)")
            .component
    }

    /// `imply_pattern_misc_case_4(T, D)` (0x7c72b0, static) of the tree `tree`: the PERPENDICULAR of a line of the
    /// tree and the axis of a symmetry of two lines of the tree, for a hexagon. With no list `D` (the prune form), the
    /// prune of the star of the symmetry. The result is `true` after a make or a prune. O(t²·b) for the t nodes of the
    /// tree and the b bonds of the walks.
    ///
    /// The pattern P of the tree must be a circular pattern (slot 138) with the count 6 (+540), and its reference R
    /// (slot 369) a point. Then for each line L1 of the tree from the head that R is not coincident to
    /// (`coincident_to(R, L1)`), and each bond h of `store_all_active(L1, SYMMETRY)` from the top, with the star partner
    /// B and the axis X (slot 287) of its d node S: R must not be coincident to B, the multiplier m from L1 to B must
    /// give `equal_multipliers(m, 2)` (slot 367), and R must be coincident to X. Then for each node L2 of the tree from
    /// the head, while the first bond of S (+120) is active:
    ///
    /// - A passive pair of that bond goes to the next L2.
    /// - L2 must be a line, not in the identity class of L1 or B, R must not be coincident to it, and the multiplier
    ///   from L1 to L2 must give `equal_multipliers(m2, 1)`.
    /// - With `D`: if L2 is not perpendicular to X (`DCM2_g_node::perpendicular`) and `allowed_implication(L2, X)`,
    ///   `make_constraint(L2, X, PERPENDICULAR, D, null, true, null, true, NOT_SPECIFIED, 3, false)` (0x5f0ff0).
    /// - With no `D`: if L2 is perpendicular to X, slot 58 of S (`DCM2_star_d_node::prune(14)`). A `true` result sets
    ///   the result.
    ///
    /// # Panics
    ///
    /// As the makes and the prunes.
    fn imply_pattern_misc_case_4(&mut self, tree: &PatternTree, list: Option<Id<NodeList<DNode>>>) -> bool {
        let pattern = tree.pattern;
        if self.geometry(pattern).kind != GeometryKind::CIRCULAR_PATTERN
            || self.circular_count(pattern) != HEXAGON_COUNT
        {
            return false;
        }
        let r = self.pattern_reference(pattern);
        if self.geometry(r).kind != GeometryKind::POINT {
            return false;
        }
        let class = |s: &Self, g: Id<GNode>| s.g_nodes[g].identity_class;
        let line = |s: &Self, g: Id<GNode>| s.geometry(g).kind == GeometryKind::LINE;
        let mut result = false;
        for n1 in tree.nodes.clone() {
            let l1 = n1.g;
            if !line(self, l1) || self.coincident_to(r, l1) {
                continue;
            }
            for h in self.active_stack(l1, SYMMETRY_STAR_D) {
                let partner = self.star_partner(h);
                if self.coincident_to(r, partner) {
                    continue;
                }
                let Some(m) = tree.mult(class(self, l1), class(self, partner)) else {
                    continue;
                };
                if !self.equal_multipliers(pattern, m, 2) {
                    continue;
                }
                let s = self.bonds[h].d_node;
                let axis = self.star_axis(s);
                if !self.coincident_to(r, axis) {
                    continue;
                }
                for n2 in tree.nodes.clone() {
                    let first = self.d_nodes[s].bonds[0];
                    if self.bonds[first].passive {
                        break;
                    }
                    let pair = self.bonds[first].pair.expect("a bond of a d node has a pair");
                    if self.bonds[pair].passive {
                        continue;
                    }
                    let l2 = n2.g;
                    let c2 = class(self, l2);
                    if !line(self, l2)
                        || (c2 > 0 && (c2 == class(self, l1) || c2 == class(self, partner)))
                        || self.coincident_to(r, l2)
                    {
                        continue;
                    }
                    let Some(m2) = tree.mult(class(self, l1), c2) else {
                        continue;
                    };
                    if !self.equal_multipliers(pattern, m2, 1) {
                        continue;
                    }
                    match list {
                        Some(list) => {
                            if !self.perpendicular(l2, axis) && self.allowed_implication(l2, axis) {
                                let _ = self.make_plain_misc_constraint(l2, axis, ConstraintKind::PERPENDICULAR, list);
                                result = true;
                            }
                        }
                        None => {
                            if self.perpendicular(l2, axis) && self.misc_prune_d(s) {
                                result = true;
                            }
                        }
                    }
                }
            }
        }
        result
    }

    /// `imply_prune_pattern_misc_case_5(T, D, symmetric)` (0x7f43d0, static) of the tree `tree`: the PERPENDICULAR of
    /// a line through two patterned points and a line through the centre, or the prunes of its prune forms. The result
    /// is `true` after a make, or after a prune of the form `symmetric`. O(t²·l·b) for the t nodes of the tree, the l
    /// lines of the stack, and the b bonds of the walks.
    ///
    /// 1. The pattern P of the tree must be a circular pattern (slot 138), and its reference R a point. The stack L
    ///    gets each line of `store_all_active(R, COINCIDENT)` from the top, and each gets the flag F. An empty L gives
    ///    `false`.
    /// 2. For each run of tree nodes with one root that is a line (the list from the head): if a node of the run has
    ///    F, each node of the run with no F, from the last node of the run, goes onto L and gets F.
    /// 3. Each line of `store_all_bonds(R, COINCIDENT)` (also the passive bonds) gets F.
    /// 4. For each run of tree nodes with one root that is a point, with more than 2 nodes: the run is the stack S of
    ///    the nodes with their multipliers (the original writes each multiplier into the g node +48), read from its
    ///    top. For each node A of S, the first line M of L from the top with `coincident_to(A, M, &d)` gives the d node
    ///    d of that COINCIDENT. Then each node B of S from the top, not in the identity class of A, with the multiplier
    ///    difference e = m(A) − m(B) of at most 10 in absolute value, and each node C of S after B, not in the class of
    ///    A or B, with m(C) − m(A) = e:
    ///    - With `D`: the line N through B and C (`line_through_points(B, C)`) with no F, not perpendicular to M, and
    ///      with `allowed_implication(N, M)` gives `make_constraint(N, PERPENDICULAR, M, D, null, null,
    ///      NOT_SPECIFIED, false, true)` (0x5f12d0).
    ///    - With no `D` and `symmetric`: `symmetric_to(B, M, false, &d2)` (0xae0730) in the identity class of C, with
    ///      d2, gives slot 58 of d2 (`prune(14)`).
    ///    - With no `D` and no `symmetric`: the line N through C and B with no F and perpendicular to M gives slot 58
    ///      of d (`prune(14)`), and the walk goes to the next A.
    ///
    /// # Panics
    ///
    /// As the makes and the prunes.
    fn imply_prune_pattern_misc_case_5(
        &mut self,
        tree: &PatternTree,
        list: Option<Id<NodeList<DNode>>>,
        symmetric: bool,
    ) -> bool {
        let pattern = tree.pattern;
        if self.geometry(pattern).kind != GeometryKind::CIRCULAR_PATTERN {
            return false;
        }
        let r = self.pattern_reference(pattern);
        if self.geometry(r).kind != GeometryKind::POINT {
            return false;
        }
        let line = |s: &Self, g: Id<GNode>| s.geometry(g).kind == GeometryKind::LINE;
        let class = |s: &Self, g: Id<GNode>| s.g_nodes[g].identity_class;
        let mut flagged: HashSet<Id<GNode>> = HashSet::new();
        // The stack L in the sequence of the pushes.
        let mut lines: Vec<Id<GNode>> = Vec::new();
        for h in self.active_stack(r, ConstraintKind::COINCIDENT) {
            let l = self.other_node(h);
            if line(self, l) {
                lines.push(l);
                flagged.insert(l);
            }
        }
        if lines.is_empty() {
            return false;
        }
        for run in tree_runs(tree) {
            if !line(self, run[0].1) || !run.iter().any(|(g, _, _)| flagged.contains(g)) {
                continue;
            }
            for &(g, _, _) in run.iter().rev() {
                if flagged.insert(g) {
                    lines.push(g);
                }
            }
        }
        for h in self.all_bonds_stack(r, ConstraintKind::COINCIDENT) {
            let l = self.other_node(h);
            if line(self, l) {
                flagged.insert(l);
            }
        }
        let mut result = false;
        for run in tree_runs(tree) {
            if self.geometry(run[0].1).kind != GeometryKind::POINT || run.len() <= 2 {
                continue;
            }
            // The stack S from its top: the last node of the run first.
            let stack: Vec<(Id<GNode>, i32)> = run.iter().rev().map(|&(g, _, m)| (g, m)).collect();
            for &(a, ma) in &stack {
                let found = lines
                    .iter()
                    .rev()
                    .find_map(|&m| self.coincident_d_node(a, m).map(|d| (m, d)));
                let Some((m, d)) = found else {
                    continue;
                };
                let ca = class(self, a);
                'candidates: for (k, &(b, mb)) in stack.iter().enumerate() {
                    let cb = class(self, b);
                    if cb > 0 && cb == ca {
                        continue;
                    }
                    let e = ma.wrapping_sub(mb);
                    let span = if e > 0 { e } else { e.wrapping_neg() };
                    if span > CASE_5_MULT_SPAN {
                        continue;
                    }
                    for &(c, mc) in &stack[k + 1..] {
                        let cc = class(self, c);
                        if (cc > 0 && (cc == ca || cc == cb)) || e != mc.wrapping_sub(ma) {
                            continue;
                        }
                        match list {
                            Some(list) => {
                                if let Some(n) = self.line_through_points(b, c)
                                    && !flagged.contains(&n)
                                    && !self.perpendicular(n, m)
                                    && self.allowed_implication(n, m)
                                {
                                    let _ = self.make_misc_constraint(n, ConstraintKind::PERPENDICULAR, m, list);
                                    result = true;
                                }
                            }
                            None if symmetric => {
                                if let Some((image, Some(d2))) = self.symmetric_to(b, m)
                                    && class(self, image) > 0
                                    && class(self, image) == cc
                                {
                                    let _ = self.misc_prune_d(d2);
                                    result = true;
                                }
                            }
                            None => {
                                if let Some(n) = self.line_through_points(c, b)
                                    && !flagged.contains(&n)
                                    && self.perpendicular(n, m)
                                {
                                    let _ = self.misc_prune_d(d);
                                    break 'candidates;
                                }
                            }
                        }
                    }
                }
            }
        }
        result
    }

    /// Slot 58 of the d node `d` with the status 14 (`prune(14)`): `DCM2_star_d_node::prune` (0x9caf90, the prune of
    /// the whole star) for a star d node, else `DCM2_d_node::prune` (0x4145f0, [`Self::prune_d_node`]). O(1) plus the
    /// moves of the bonds.
    ///
    /// # Panics
    ///
    /// For a star d node in a partition with t nodes, or with a helper object (+288) (task B.4), and as the callees.
    fn misc_prune_d(&mut self, d: Id<DNode>) -> bool {
        let Some(star) = self.star_of_d(d) else {
            return self.prune_d_node(d, NodeStatus::Pruned);
        };
        let p = self.partition_of_d(d);
        assert!(
            !self.use_t_nodes(p),
            "DCM2_star_node::prune_whole (0x9cd370) with t nodes comes with task B.4"
        );
        assert!(
            self.star_d_nodes(star).iter().all(|&x| self.d_nodes[x].equal.is_none()),
            "DCM2_d_node::prune (0x4145f0) of a star d node with a helper object (+288) comes with task B.4"
        );
        self.prune_star_whole(star, NodeStatus::Pruned)
    }

    /// The linear pattern branch of the rule (decompiled lines 1557 thru 1758), "imply_tangent_line_to_patterned_
    /// circles", for the linear pattern node `pattern` in the partition `p`. The result is `true` if the branch makes
    /// a line. O(s·b³) for the s pattern stars and the b bonds of the walks.
    ///
    /// For each bond of `store_all_active(pattern, 42)` from the top, with the star S of its d node (slot 324, then
    /// slot 291): the gact G1 of S must be a circle (the types 2 and 12). With the reference R of the pattern (slot
    /// 369), `get_tangent_points(G1, R)` and `get_tangent_points(G2, R)` of the goth G2 ([`Self::get_tangent_points`])
    /// must give the two skewer points. The original reads the two entries of each skewer array: the function writes
    /// only the first one. With the tangent points P1 and P2 (the other nodes of the first bonds), if there is no line
    /// through P1 and P2 (`line_through_points(P1, P2, null, null, true)`):
    ///
    /// 1. `DCM2_new_internal_pp_line(P1, P2, depth of P1, unknown list)` (0x662b50,
    ///    [`Self::new_internal_pp_line`]): the line L with the next identity class (+2508) and parallel class (+2512).
    /// 2. `make_constraint(L, X, kind, null, null, true, null, true, NOT_SPECIFIED, 3, false)` (0x5f0ff0) at the head of
    ///    the system dimension list for (P1, COINCIDENT), (P2, COINCIDENT), (R, PARALLEL), (G1, TANGENT), and (G2,
    ///    TANGENT).
    /// 3. With `collect_constraint_loops(0)`: the loop "imply_tangent_line_to_patterned_circles" with the stack of the
    ///    star d node and the d nodes of the two skewer points (`DCM2_skewer_point::stack_bonds`, 0x7e1610) from its
    ///    top, then the five new d nodes.
    fn linear_pattern_misc(&mut self, p: Id<Partition>, pattern: Id<GNode>) -> bool {
        let reference = self.pattern_reference(pattern);
        let mut made = false;
        for h in self.active_stack(pattern, PATTERN_STAR_D) {
            let star_d = self.bonds[h].d_node;
            let star = self
                .pattern_star_of_d(star_d)
                .expect("slot 291 of a d node of the type 42 gives its pattern star");
            let (gact, goth) = (self.gact_node(star), self.goth_node(star));
            if !only_circles(self.geometry(gact).kind) {
                continue;
            }
            let Some(s1) = self.get_tangent_points(gact, reference) else {
                continue;
            };
            let Some(s2) = self.get_tangent_points(goth, reference) else {
                continue;
            };
            let (p1, p2) = (self.other_node(s1[0]), self.other_node(s2[0]));
            if self.line_through_points(p1, p2).is_some() {
                continue;
            }
            let line = self.new_internal_pp_line(p, p1, p2);
            let list = self.partitions[p].system_dimensions;
            let new = [
                (p1, ConstraintKind::COINCIDENT),
                (p2, ConstraintKind::COINCIDENT),
                (reference, ConstraintKind::PARALLEL),
                (gact, ConstraintKind::TANGENT),
                (goth, ConstraintKind::TANGENT),
            ]
            .map(|(g, kind)| self.make_plain_misc_constraint(line, g, kind, list));
            if self.collect_constraint_loops(p, 0) {
                let mut members: Vec<VNode> = s2
                    .iter()
                    .rev()
                    .chain(s1.iter().rev())
                    .map(|&b| VNode::D(self.bonds[b].d_node))
                    .collect();
                members.push(VNode::D(star_d));
                members.extend(new.iter().map(|&d| VNode::D(d)));
                self.partitions[p].plan.pattern_misc_loops.push(members);
            }
            made = true;
        }
        made
    }

    /// `get_tangent_points(C, R, &skewer)` (0x7c5260, static) of the circle `circle` and the reference line
    /// `reference`: the first skewer point, or `None`. O(b³) for the b bonds of the walks.
    ///
    /// For each point P of `store_all_active(C, COINCIDENT)` from the top, each line L of `store_all_active(P,
    /// COINCIDENT)` from the top that is perpendicular to R (`DCM2_g_node::perpendicular`), and each point Q of
    /// `store_all_active(L, COINCIDENT)` from the top with the concentric class (+152) of C: with c the centre of C
    /// (slot 53), w = p − c with the position p of P (slot 50), and u the direction of R (slot 52 with `(true,
    /// true)`), |w| must not be less than L (the linear resolution, `comisd` with `jbe`), |w · u| must not be less than
    /// A (the angular resolution, `ja`), and w · u must be more than 0 (`jbe`). The first such (h1, h2, h3) is the
    /// result: the original writes the entry only if it is empty.
    ///
    /// # Panics
    ///
    /// If C is not a circle, or if R is not a line, at the first test of the positions.
    fn get_tangent_points(&self, circle: Id<GNode>, reference: Id<GNode>) -> Option<SkewerPoint> {
        let view = self.bond_globals().view;
        let r = self.globals.resolutions;
        let class = self.g_nodes[circle].classes[1];
        for h1 in self.active_stack(circle, ConstraintKind::COINCIDENT) {
            let point = self.other_node(h1);
            if self.geometry(point).kind != GeometryKind::POINT {
                continue;
            }
            for h2 in self.active_stack(point, ConstraintKind::COINCIDENT) {
                let l = self.other_node(h2);
                if self.geometry(l).kind != GeometryKind::LINE || !self.perpendicular(l, reference) {
                    continue;
                }
                for h3 in self.active_stack(l, ConstraintKind::COINCIDENT) {
                    let q = self.other_node(h3);
                    if self.geometry(q).kind != GeometryKind::POINT || self.g_nodes[q].classes[1] != class {
                        continue;
                    }
                    assert!(
                        only_circles(self.geometry(circle).kind),
                        "slot 53 of get_tangent_points (0x7c5260) of a geometry of the type {} comes with task B.4",
                        self.geometry(circle).kind.0
                    );
                    let c = self.bond_geometry(circle).value(&view);
                    let pv = self.bond_geometry(point).value(&view);
                    let u = self.bond_geometry(reference).direction(&view);
                    let w = pv - c;
                    if !jbe(r.linear, w.length()) {
                        continue;
                    }
                    let dot = w.dot(u);
                    if r.angular > dot.abs() || jbe(dot, 0.0) {
                        continue;
                    }
                    return Some([h1, h2, h3]);
                }
            }
        }
        None
    }

    /// The pairs of the hexagons at `LABEL_54` (decompiled lines 1786 thru 1853) with the stack `hexagons` from its
    /// top. The result is `true` if a pair acts. O(n²·w) for the n hexagons and the cost w of
    /// [`Self::concentric_hexagons`].
    ///
    /// For each hexagon H1 of the stack but the last one, with a type class with no contradiction, its point class K1,
    /// and its tree T1 (`DCM2_pattern_tree(H1, true, true, false, points_and_lines)`): each later hexagon H2 with a
    /// point class that is not K1 and a type class with no contradiction gets its tree T2, and
    /// `imply_concentric_hexagons(T1, T2)`, then `(T2, T1)`. An act goes to the next H1, and the walk starts again
    /// after the last H1.
    ///
    /// # Panics
    ///
    /// For a hexagon with no type class (the original reads a null class), and as [`Self::concentric_hexagons`].
    fn concentric_hexagons_of(&self, hexagons: &[Id<GNode>]) -> bool {
        let count = hexagons.len();
        let mut result = false;
        loop {
            let mut again = false;
            for i in 0..count - 1 {
                let a = hexagons[i];
                if self.misc_class_contradicted(self.node_type_class(a), "type class") {
                    continue;
                }
                let class_a = self.point_class(a);
                let tree_a = self.pattern_tree_with(a, Some(points_and_lines));
                for &b in &hexagons[i + 1..] {
                    if class_a == self.point_class(b)
                        || self.misc_class_contradicted(self.node_type_class(b), "type class")
                    {
                        continue;
                    }
                    let tree_b = self.pattern_tree_with(b, Some(points_and_lines));
                    if self.concentric_hexagons(&tree_a, &tree_b) || self.concentric_hexagons(&tree_b, &tree_a) {
                        again = true;
                        result = true;
                        break;
                    }
                }
            }
            if !again {
                return result;
            }
        }
    }

    /// `imply_concentric_hexagons(T1, T2)` (0x7cf1b0, static): four points of the hexagon of T1 on four lines of the
    /// hexagon of T2 with the same multipliers. The result is `true` after an act. O(t·i·s) for the t nodes of T1,
    /// the i items of their point classes, and the s members of a line class.
    ///
    /// The walk of the nodes G of T1 from the head keeps the arrays of the points, the lines, and the bonds (with the
    /// count k), and the first node F of the run. A node with no multiplier from F (`mult(F, G)`, 0x7fe1e0) starts a
    /// new run: F becomes G, and k becomes 0. For each G with a point class: the first active COINCIDENT item of the
    /// class from the head to a line class (1025), whose line X is in T2 (else the first member of the line class
    /// from the head that is in T2), gives X and the bond of the item. With k = 0, G, X, and the bond are the first
    /// entry. Else if T2 has the multiplier m2 from the first line to X, and the multiplier m1 from the first point to
    /// G in T1 gives `equal_multipliers(m1, m2)` (slot 367 of the pattern of T1), the entry k follows. The fourth
    /// entry is the act: the equivalence paths of the entries and `replace_by` (slot 374) of the pattern of T2.
    ///
    /// # Panics
    ///
    /// At the act: `DCM2_circular_pattern_node::replace_by` (0x7a53f0) has no port (task B.4). Also if T1 has no
    /// multiplier from the first point to G (the original reads an unset multiplier).
    fn concentric_hexagons(&self, a: &PatternTree, b: &PatternTree) -> bool {
        let Some(head) = a.nodes.first() else {
            return false;
        };
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        let mut first = head.g;
        let mut entries: Vec<(Id<GNode>, Id<GNode>, Id<Bond>)> = Vec::new();
        for (idx, node) in a.nodes.iter().enumerate() {
            let g = node.g;
            if idx > 0 && a.mult(class(first), class(g)).is_none() {
                first = g;
                entries.clear();
            }
            let Some(pc) = self.point_class(g) else {
                continue;
            };
            let found = self.misc_active_items(pc).into_iter().find_map(|(bond, other)| {
                if self.d_nodes[self.bonds[bond].d_node].kind != ConstraintKind::COINCIDENT
                    || self.type_classes.class(other).kind() != GComp::LINE
                {
                    return None;
                }
                let x = self.other_node(bond);
                if b.contains(class(x)) {
                    return Some((x, bond));
                }
                self.type_classes
                    .class(other)
                    .members
                    .iter()
                    .copied()
                    .find(|&m| b.contains(class(m)))
                    .map(|m| (m, bond))
            });
            let Some((x, bond)) = found else {
                continue;
            };
            let Some(&(p0, x0, _)) = entries.first() else {
                entries.push((g, x, bond));
                continue;
            };
            let Some(m2) = b.mult(class(x0), class(x)) else {
                continue;
            };
            let m1 = a
                .mult(class(p0), class(g))
                .expect("imply_concentric_hexagons (0x7cf1b0) reads the multiplier of two nodes of one run");
            if self.equal_multipliers(a.pattern, m1, m2) {
                entries.push((g, x, bond));
                assert!(
                    entries.len() < 4,
                    "DCM2_circular_pattern_node::replace_by (0x7a53f0) of imply_concentric_hexagons (0x7cf1b0) for the \
                     hexagons {:?} and {:?} comes with task B.4",
                    a.pattern,
                    b.pattern
                );
            }
        }
        false
    }
}

/// One node of a run of [`tree_runs`]: the g node, the root, and the multiplier.
type RunNode = (Id<GNode>, Id<GNode>, i32);

/// The runs of the nodes of `tree` with one root, in the sequence of the list from the head: for each node, the g
/// node, the root, and the multiplier. O(t) for the t nodes.
fn tree_runs(tree: &PatternTree) -> Vec<Vec<RunNode>> {
    let mut runs: Vec<Vec<RunNode>> = Vec::new();
    for node in &tree.nodes {
        match runs.last_mut() {
            Some(run) if run[0].1 == node.root => run.push((node.g, node.root, node.mult)),
            _ => runs.push(vec![(node.g, node.root, node.mult)]),
        }
    }
    runs
}
