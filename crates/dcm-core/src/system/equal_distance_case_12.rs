//! `DCM2_prune_equal_distance_case_12(es, flag)` (0x876520) of `DCM2_prune_equal_distance_consistencies` (0x8d0f00)
//! and its static helpers: the prune of an internal distance whose length is the radius or the diameter of a circle
//! of the same equal radius class as the length of an earlier internal distance of the same equal size.
//!
//! Measured with `gdb` in the `matrix` seed 331 (the first `re_evaluate`): the rule prunes the internal distance of
//! the points 6 and 7 (`DCM2_d_node::prune(14)` from 0x876b97). With no body for the rule, the port kept that internal
//! distance active, and the subdiagrams of `seek_numerical` got other members.

use dcm_frustum::app::Application;

use super::System;
use super::nodes::{DNode, GNode};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::status::NodeStatus;

/// The geometry type of a point.
const POINT: i32 = 0;
/// The geometry type of a line.
const LINE: i32 = 1;

/// `true` for a circle or a fixed radius circle (the types 2 and 12).
fn circle_type(kind: GeometryKind) -> bool {
    matches!(kind.0, 2 | 12)
}

impl<F: Application> System<F> {
    /// `DCM2_prune_equal_distance_case_12(es, flag)` (0x876520) of the equal size `size`. The result is the count of
    /// the pruned internal distances. O(h² + h·b²) for h active hes nodes and b bonds of the tests.
    ///
    /// H is the list of the active hes nodes of `DCM2_equal_size_util` (0x486770): the equal sizes of
    /// `stack_all_identicals` in the sequence of the pushes, each from the head of its list +528, as
    /// `get_next_hes` (0x488c80) gives them. With one active hes node or less, the result is 0.
    ///
    /// 1. Each internal distance of H gets two equal radius classes (+156): R, the class of a circle whose radius is
    ///    its length ([`Self::case_12_radius`]), and D, the class of a circle whose diameter is its length
    ///    ([`Self::case_12_diameter`]). The class 0 means no circle.
    /// 2. For each internal distance i with R or D not 0, each later internal distance j of H whose first bond
    ///    (+120) is active goes onto the flagged nodes (once) if R(i) is not 0 and is R(j), or if D(i) is not 0 and
    ///    is D(j).
    /// 3. Each flagged d node, from the last push, gets slot 58 (`prune(14)`).
    ///
    /// The tests of the d node flag (+32) of the argument `flag` are always passed: the caller makes the flag for the
    /// rule (a `DCM2_auto_reset_flag`), and no function sets it on a d node.
    ///
    /// # Panics
    ///
    /// For an identical of `size` that is not an equal size (slot 266 gives null in the original).
    pub(crate) fn ed_case_12(&mut self, size: Id<GNode>) -> i32 {
        let hes: Vec<Id<DNode>> = self
            .stack_all_identicals(size)
            .into_iter()
            .flat_map(|s| {
                let es = self.equal_size(s);
                es.hes[..es.active].to_vec()
            })
            .collect();
        if hes.len() <= 1 {
            return 0;
        }
        let classes: Vec<(i32, i32)> = hes
            .iter()
            .map(|&d| {
                let [g1, g2] = self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node);
                (self.case_12_radius(g1, g2), self.case_12_diameter(g1, g2))
            })
            .collect();
        let mut flagged: Vec<Id<DNode>> = Vec::new();
        for (i, &(radius, diameter)) in classes.iter().enumerate() {
            if radius == 0 && diameter == 0 {
                continue;
            }
            for (j, &e) in hes.iter().enumerate().skip(i + 1) {
                let first_active = !self.bonds[self.d_nodes[e].bonds[0]].passive;
                let same = (radius != 0 && radius == classes[j].0) || (diameter != 0 && diameter == classes[j].1);
                if first_active && same && !flagged.contains(&e) {
                    flagged.push(e);
                }
            }
        }
        let mut count = 0;
        while let Some(e) = flagged.pop() {
            count += 1;
            let _ = self.prune_d_node(e, NodeStatus::Pruned);
        }
        count
    }

    /// The equal radius class (+156) of `g`. O(1).
    fn radius_class(&self, g: Id<GNode>) -> i32 {
        self.g_nodes[g].classes[2]
    }

    /// The circles at the other end of the active bonds of the type `kind` of `g` (`store_all_active`, read from the
    /// top of the stack). O(b) in the bonds of `g` and its identicals.
    fn circles_of_stack(&self, g: Id<GNode>, kind: ConstraintKind) -> Vec<Id<GNode>> {
        self.active_stack(g, kind)
            .into_iter()
            .map(|h| self.other_node(h))
            .filter(|&c| circle_type(self.geometry(c).kind))
            .collect()
    }

    /// `DCM2_g_node::perpendicular_line_to(line, null)` (0x5f1cc0) of `g`: the first line at the other end of an
    /// active COINCIDENT bond of `g` (`store_all_active(6)`, read from the top) that is perpendicular to `line`
    /// (`DCM2_g_node::perpendicular`, 0x48d0d0). O(b).
    pub(crate) fn perpendicular_line_to(&self, g: Id<GNode>, line: Id<GNode>) -> Option<Id<GNode>> {
        self.active_stack(g, ConstraintKind::COINCIDENT)
            .into_iter()
            .map(|h| self.other_node(h))
            .find(|&l| self.geometry(l).kind.0 == LINE && self.perpendicular(l, line))
    }

    /// The static `circle_radius_defined_by_pp(a, b)` (0x871990): the radius class of the first circle at the other
    /// end of an active COINCIDENT bond of the point `a` (read from the top) that is concentric with `b`, or 0. O(b).
    fn circle_radius_defined_by_pp(&self, a: Id<GNode>, b: Id<GNode>) -> i32 {
        self.circles_of_stack(a, ConstraintKind::COINCIDENT)
            .into_iter()
            .find(|&c| self.concentric(b, c))
            .map_or(0, |c| self.radius_class(c))
    }

    /// The static `circle_radius_defined_by_ll(a, b, flag)` (0x871c40): with `a` parallel to `b`
    /// (`DCM2_g_node::parallel`, 0x48d0b0), the radius class of the first circle at the other end of an active
    /// TANGENT bond of `a` (read from the top) whose concentric point (`concentric_point(false)`) is coincident to `b`
    /// (`coincident_to`), or 0. O(b).
    ///
    /// The bond test of the flag (`DCM2_flag` of the caller, the d node +32) is always passed: refer to
    /// [`Self::ed_case_12`].
    fn circle_radius_defined_by_ll(&self, a: Id<GNode>, b: Id<GNode>) -> i32 {
        if !self.g_parallel(a, b) {
            return 0;
        }
        self.circles_of_stack(a, ConstraintKind::TANGENT)
            .into_iter()
            .find(|&c| {
                self.concentric_point(c, false)
                    .is_some_and(|p| self.coincident_to(b, p))
            })
            .map_or(0, |c| self.radius_class(c))
    }

    /// The static `circle_diameter_defined_by_pp_case4(a, b)` (0x871de0) of the points `a` and `b`. O(b²) in the
    /// bonds of the lines and points of the test.
    ///
    /// With `a` and `b` not identical: L is `line_through_points(a, b)`, P1 the line perpendicular to L through `a`
    /// and P2 the line perpendicular to L through `b` ([`Self::perpendicular_line_to`]), and P1 and P2 not
    /// identical. The result is the radius class of the first circle C at the other end of an active TANGENT bond
    /// of P1 (read from the top) with a concentric point Q, an intersection point X of C and P2, and a line through X
    /// perpendicular to P1 that is coincident to Q. Else 0.
    fn circle_diameter_defined_by_pp_case4(&self, a: Id<GNode>, b: Id<GNode>) -> i32 {
        if self.same_identity(a, b) {
            return 0;
        }
        let Some(l) = self.line_through_points(a, b) else {
            return 0;
        };
        let (Some(p1), Some(p2)) = (self.perpendicular_line_to(a, l), self.perpendicular_line_to(b, l)) else {
            return 0;
        };
        if self.same_identity(p1, p2) {
            return 0;
        }
        self.circles_of_stack(p1, ConstraintKind::TANGENT)
            .into_iter()
            .find(|&c| {
                let Some(q) = self.concentric_point(c, false) else {
                    return false;
                };
                let Some((x, _, _)) = self.intersection_point(c, p2) else {
                    return false;
                };
                self.perpendicular_line_to(x, p1)
                    .is_some_and(|m| self.coincident_to(m, q))
            })
            .map_or(0, |c| self.radius_class(c))
    }

    /// The static `circle_diameter_defined_by_pp_case5(a, b)` (0x871fd0) of the points `a` and `b`. O(b²) in the
    /// bonds of the lines and points of the test.
    ///
    /// With `a` and `b` not identical: L is `line_through_points(a, b)` and P the line perpendicular to L through
    /// `a`. The result is the radius class of the first circle C at the other end of an active TANGENT bond of P
    /// (read from the top) with a concentric point Q, a line M through Q parallel to P (`parallel_line_to`), and `a`
    /// symmetric with `b` about M (`symmetric_with`). Else 0.
    fn circle_diameter_defined_by_pp_case5(&self, a: Id<GNode>, b: Id<GNode>) -> i32 {
        if self.same_identity(a, b) {
            return 0;
        }
        let Some(l) = self.line_through_points(a, b) else {
            return 0;
        };
        let Some(p) = self.perpendicular_line_to(a, l) else {
            return 0;
        };
        self.circles_of_stack(p, ConstraintKind::TANGENT)
            .into_iter()
            .find(|&c| {
                self.concentric_point(c, false)
                    .and_then(|q| self.parallel_line_to(q, p))
                    .is_some_and(|(m, _)| self.symmetric_with(a, b, m))
            })
            .map_or(0, |c| self.radius_class(c))
    }

    /// The radius part of `DCM2_prune_equal_distance_case_12` (0x876520, the decompiled lines 128 thru 230) for the
    /// internal distance of `g1` (the first bond) and `g2`: the radius class of a circle whose radius is the length.
    /// O(b²).
    ///
    /// L is the end with the smaller type and H the other end (with two equal types, L is `g1`). Two lines (the
    /// smaller type 1) give `circle_radius_defined_by_ll(L, H)`, else `(H, L)`. A point L and a point H give
    /// `circle_radius_defined_by_pp(L, H)`, else `(H, L)`. A point L and a line H give the radius class of the first
    /// circle at the other end of an active TANGENT bond of H (read from the top) that is concentric with L. Each
    /// other pair gives 0.
    fn case_12_radius(&self, g1: Id<GNode>, g2: Id<GNode>) -> i32 {
        let (t1, t2) = (self.geometry(g1).kind.0, self.geometry(g2).kind.0);
        let (low, high, l, h) = if t1 > t2 { (t2, t1, g2, g1) } else { (t1, t2, g1, g2) };
        match (low, high) {
            (LINE, _) => match self.circle_radius_defined_by_ll(l, h) {
                0 => self.circle_radius_defined_by_ll(h, l),
                c => c,
            },
            (POINT, POINT) => match self.circle_radius_defined_by_pp(l, h) {
                0 => self.circle_radius_defined_by_pp(h, l),
                c => c,
            },
            (POINT, LINE) => self
                .circles_of_stack(h, ConstraintKind::TANGENT)
                .into_iter()
                .find(|&c| self.concentric(l, c))
                .map_or(0, |c| self.radius_class(c)),
            _ => 0,
        }
    }

    /// The diameter part of `DCM2_prune_equal_distance_case_12` (0x876520, the decompiled lines 231 thru 542) for
    /// the internal distance of `g1` (the first bond) and `g2`: the radius class of a circle whose diameter is the
    /// length. O(b²).
    ///
    /// A is the end with the smaller type and B the other end (with two equal types, A is `g1`).
    ///
    /// - Two lines: with A parallel to B, the radius class of the first circle at the other end of an active TANGENT
    ///   bond of A (read from the top) that is tangent to B (`tangent_to`).
    /// - A point A and a line B: the first circle C at the other end of an active TANGENT bond of B (read from the
    ///   top) that is coincident to A, with a concentric point Q, and a line through A perpendicular to B that is
    ///   coincident to Q.
    /// - Two points: refer to [`Self::case_12_point_diameter`].
    /// - Each other pair: 0.
    fn case_12_diameter(&self, g1: Id<GNode>, g2: Id<GNode>) -> i32 {
        let (t1, t2) = (self.geometry(g1).kind.0, self.geometry(g2).kind.0);
        let (ta, tb, a, b) = if t1 > t2 { (t2, t1, g2, g1) } else { (t1, t2, g1, g2) };
        match (ta, tb) {
            (LINE, _) => {
                if !self.g_parallel(a, b) {
                    return 0;
                }
                self.circles_of_stack(a, ConstraintKind::TANGENT)
                    .into_iter()
                    .find(|&c| self.tangent_to(c, b))
                    .map_or(0, |c| self.radius_class(c))
            }
            (POINT, LINE) => self
                .circles_of_stack(b, ConstraintKind::TANGENT)
                .into_iter()
                .find(|&c| {
                    self.coincident_to(c, a)
                        && self.concentric_point(c, false).is_some_and(|q| {
                            self.perpendicular_line_to(a, b)
                                .is_some_and(|m| self.coincident_to(m, q))
                        })
                })
                .map_or(0, |c| self.radius_class(c)),
            (POINT, POINT) => self.case_12_point_diameter(a, b),
            _ => 0,
        }
    }

    /// The diameter part of `DCM2_prune_equal_distance_case_12` (0x876520) for two points `a` and `b` (the decompiled
    /// lines 284 thru 542). O(b²).
    ///
    /// Each step runs only if `a` and `b` are not identical, and the first step that gives a class more than 0 gives
    /// the result:
    ///
    /// 1. With L = `line_through_points(a, b)`: the first circle C at the other end of an active COINCIDENT bond of
    ///    `a` (read from the top) that is coincident to `b`, with a concentric point that is coincident to L.
    /// 2. The first circle C of the same stack that is coincident to `b` and that has a line T at the other end of
    ///    an active COINCIDENT bond of `a` (read from the top of the same stack) tangent to C, a line M through `b`
    ///    parallel to T (`parallel_line_to`), M and T not identical, and M tangent to C. A circle C with no such T
    ///    gives the next circle. A class 0 goes to step 3.
    /// 3. With L = `line_through_points(a, b)`, P1 and P2 the lines perpendicular to L through `a` and `b`, P1 and P2
    ///    not identical: the first circle at the other end of an active TANGENT bond of P1 (read from the top) that is
    ///    tangent to P2.
    /// 4. `circle_diameter_defined_by_pp_case4(a, b)`, `(b, a)`, `circle_diameter_defined_by_pp_case5(a, b)`, and
    ///    `(b, a)`.
    fn case_12_point_diameter(&self, a: Id<GNode>, b: Id<GNode>) -> i32 {
        if self.same_identity(a, b) {
            return self.case_12_pp_cases(a, b);
        }
        if let Some(l) = self.line_through_points(a, b) {
            let found = self
                .circles_of_stack(a, ConstraintKind::COINCIDENT)
                .into_iter()
                .find(|&c| {
                    self.coincident_to(c, b)
                        && self
                            .concentric_point(c, false)
                            .is_some_and(|q| self.coincident_to(q, l))
                });
            if let Some(c) = found
                && self.radius_class(c) != 0
            {
                return self.radius_class(c);
            }
        }
        let partners: Vec<Id<GNode>> = self
            .active_stack(a, ConstraintKind::COINCIDENT)
            .into_iter()
            .map(|h| self.other_node(h))
            .collect();
        let tangent_pair = partners
            .iter()
            .copied()
            .filter(|&c| circle_type(self.geometry(c).kind) && self.coincident_to(c, b))
            .find_map(|c| {
                partners.iter().copied().find_map(|t| {
                    if self.geometry(t).kind.0 != LINE || !self.tangent_to(t, c) {
                        return None;
                    }
                    let (m, _) = self.parallel_line_to(b, t)?;
                    (!self.same_identity(m, t) && self.tangent_to(m, c)).then_some(c)
                })
            });
        if let Some(c) = tangent_pair
            && self.radius_class(c) != 0
        {
            return self.radius_class(c);
        }
        if let Some(l) = self.line_through_points(a, b)
            && let Some(p1) = self.perpendicular_line_to(a, l)
            && let Some(p2) = self.perpendicular_line_to(b, l)
            && !self.same_identity(p1, p2)
            && let Some(c) = self
                .circles_of_stack(p1, ConstraintKind::TANGENT)
                .into_iter()
                .find(|&c| self.tangent_to(c, p2))
            && self.radius_class(c) != 0
        {
            return self.radius_class(c);
        }
        self.case_12_pp_cases(a, b)
    }

    /// The four calls of the label 108 of `DCM2_prune_equal_distance_case_12` (0x876520): the first class that is
    /// not 0. O(b²).
    fn case_12_pp_cases(&self, a: Id<GNode>, b: Id<GNode>) -> i32 {
        let cases: [&dyn Fn() -> i32; 4] = [
            &|| self.circle_diameter_defined_by_pp_case4(a, b),
            &|| self.circle_diameter_defined_by_pp_case4(b, a),
            &|| self.circle_diameter_defined_by_pp_case5(a, b),
            &|| self.circle_diameter_defined_by_pp_case5(b, a),
        ];
        cases.iter().map(|case| case()).find(|&c| c != 0).unwrap_or(0)
    }
}
