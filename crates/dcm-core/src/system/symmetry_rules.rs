//! The rules of the symmetry stars in `prune_overconstrained` (task B.4), and the guards of the rules that the port
//! does not have.
//!
//! `self_symmetry_triangles` (0xa7c860) and `DCM2_symmetry_diamonds` (0xa79340) apply rules to each active star d
//! node of the type 41 (`AXIS_SYMMETRY`). `self_symmetry_triangle` (0xa65070) has a port, with the rules of the
//! points and the lines in the module `graph_rules::self_symmetry_triangle`, and `parallel_geometry_symmetry`
//! (0xa7c090) has a port in the module `graph_rules::parallel_geometry_symmetry`. The port does not have the TANGENT
//! rule of `DCM2_symmetry_diamonds`. Each guard reads the conditions of the decompiled code up to the first test that
//! the port does not have. If the conditions agree, a rule can act, and the guard stops with a named
//! panic. Thus the port never ignores a rule silently. The diamond rule of `DCM2_symmetry_diamonds` has a port in the
//! module `graph_rules::symmetry_diamonds`.
//!
//! A guard can stop also where the original does not act, because it does not do the last tests
//! (`DCM2_g_node::symmetric`, `allowed_implication`, and the geometry tests).

use dcm_frustum::app::Application;

use super::System;
use super::graph_rules::TrianglePair;
use super::nodes::{Bond, DNode, GNode};
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::list::NodeList;

/// The circle types of the TANGENT rule of `DCM2_symmetry_diamonds`: 2 (a circle) and 12.
const CIRCLES: [i32; 2] = [2, 12];

impl<F: Application> System<F> {
    /// The ends and the axis of the symmetry star of a star d node: `star_orig_gact` (slot 282), `star_orig_goth`
    /// (slot 283), and `star_third_node` (slot 281). O(1).
    ///
    /// # Panics
    ///
    /// If `d` is not a star d node of a symmetry star.
    pub(crate) fn symmetry_star_nodes(&self, d: Id<DNode>) -> (Id<GNode>, Id<GNode>, Id<GNode>) {
        let star = self
            .symmetry_star_of_d(d)
            .expect("a type 41 d node is a star d node of a symmetry star");
        (self.gact_node(star), self.goth_node(star), self.star_third_node(star))
    }

    /// The active bonds of `g` (`DCM2_g_node::store_all_active(stack, null)`, 0x5e85d0) with the other node of each
    /// bond, from the top of the stack (the last push first), as the loops of the original read them. O(n + b) in the
    /// identicals of `g`.
    fn active_bonds_with_other(&self, g: Id<GNode>) -> Vec<(Id<Bond>, Id<GNode>)> {
        let mut bonds = Vec::new();
        self.store_active_bonds(g, None, &mut bonds);
        bonds.into_iter().rev().map(|h| (h, self.other_node(h))).collect()
    }

    /// `self_symmetry_triangle(d1, list, a3)` (0xa65070) in the second walk of `self_symmetry_triangles` (0xa7c860)
    /// for the type 41 d node `d` with an active first bond. The new d nodes go into `list`, and the result is their
    /// number. O(b²) in the active bonds of the two ends, plus the rules.
    ///
    /// With A and O the two ends of the star and X its axis (`star_third_node`):
    ///
    /// 1. If A has an identity class (+144) more than 0 and O has the same class, the result is 0.
    /// 2. `store_all_active(stack, null)` of A and of O (0xa65179, 0xa651ac). The two loops read each stack from its
    ///    top. The stacks do not get the new d nodes.
    /// 3. A bond of A of the type 2, 6, or 7 to a node P that is not identical to O (the class of P is 0 or less, or
    ///    not the class of O), and a bond of O of the same type to a node Q of the geometry type of P, make a pair if
    ///    P is not identical to X, and P and Q are identical (the same class, more than 0, not the class of X). The
    ///    tests read the identity classes again for each bond, because a new d node can change them.
    /// 4. For a pair, `DCM2_g_node::self_symmetric(P, X, true, null)` (slot 261, the call of slot 41 of the node data
    ///    at 0xa653a6). A `true` result goes to the next bond of O (0xa654aa).
    /// 5. Else the rule of the geometry type of P ([`Self::self_symmetry_triangle_rule`]). After a new d node, the
    ///    count increases. If A and O have one identity class (more than 0) after it, the result is the count. Else
    ///    the loop goes to the next bond of O.
    ///
    /// Measured with `gdb` in `x2_comsol_mirror` (a breakpoint on the entry, after the call at 0xa653a6, on the type
    /// test at 0xa6546e, and on the return): the solves 5, 10, and 11 call the function 8 times, with `a3` true and
    /// false. Each result is 0. At n = 6938 and 6966 (the solve 10) and at n = 7909 and 7937 (the solve 11), the bond
    /// of A to P is a COINCIDENT, P is a line in the identity class 17, X is in the class 3, and the result of slot 41
    /// is 1 (P is perpendicular to X). The type test of the rules does not occur. Refer to the module
    /// `graph_rules::self_symmetry_triangle` for the measured rules.
    ///
    /// # Panics
    ///
    /// As [`Self::self_symmetric`] and [`Self::self_symmetry_triangle_rule`].
    pub(crate) fn self_symmetry_triangle(&mut self, d: Id<DNode>, a3: bool, list: Id<NodeList<DNode>>) -> u32 {
        let (a, o, axis) = self.symmetry_star_nodes(d);
        let class = |s: &Self, g: Id<GNode>| s.g_nodes[g].identity_class;
        let one_class = |s: &Self| class(s, a) > 0 && class(s, o) == class(s, a);
        if one_class(self) {
            return 0;
        }
        let o_bonds = self.active_bonds_with_other(o);
        let mut count = 0;
        for (h, p) in self.active_bonds_with_other(a) {
            let kind = self.d_nodes[self.bonds[h].d_node].kind;
            if !matches!(kind.0, 2 | 6 | 7) || (class(self, p) > 0 && class(self, o) == class(self, p)) {
                continue;
            }
            for &(k, q) in &o_bonds {
                let (cp, cq, cx) = (class(self, p), class(self, q), class(self, axis));
                let pair = self.d_nodes[self.bonds[k].d_node].kind == kind
                    && self.geometry(q).kind == self.geometry(p).kind
                    && (cp <= 0 || cp != cx)
                    && cq > 0
                    && cx != cq
                    && cp == cq;
                if !pair || self.self_symmetric(p, axis) {
                    continue;
                }
                let pair = TrianglePair { a, o, axis, h, k, p, q };
                if self.self_symmetry_triangle_rule(d, pair, a3, list).is_none() {
                    continue;
                }
                count += 1;
                if one_class(self) {
                    return count;
                }
            }
        }
        count
    }

    /// The TANGENT rule of `DCM2_symmetry_diamonds` (0xa79340, decompiled lines 340 to 561) for the type 41 d node `d`
    /// with an active first bond, up to its act. O(b²·c²) in the active bonds of the two ends and of the circles.
    ///
    /// With A and O the two ends and X the axis (slot 287): the rule acts only if A is a line, a circle, or the type
    /// 12. The bonds of A and of O are `store_all_active` (0x5e85d0), each read from its top. For each TANGENT of A to
    /// a circle P (the type of `graph_node(P)` is 2 or 12), and each TANGENT of O to a circle Q:
    ///
    /// 1. `equal_radius(Q, P, false)` (0x48d110), P symmetric to itself about X, or Q symmetric to itself about X
    ///    (slot 261) gives the next bond of O.
    /// 2. Else each TANGENT of P (from the top of its active bonds) to a node R that `equivalent` (0x48cd40) gives with
    ///    A, and whose identity class (+144) is 0 or less, or not the class of Q, A, or O, goes to each TANGENT of Q
    ///    (from the top) to a node S with the same tests (S equivalent to O, and the classes P, O, and A).
    ///    `DCM2_g_node::symmetric(R, S, X)` (0xade860) `true` ends the two walks with a pair.
    /// 3. A pair with `allowed_implication(P, Q)` goes to the act: `DCM2_sym_top_er_diamond` (0xaea580) of the bond
    ///    data of the four TANGENT bonds, then the EQUAL_RADIUS of P and Q and `prune(14)` of the TANGENT of O.
    ///
    /// Measured with `gdb` in `x2_comsol_mirror` (step 735, the abort 2846): A and O are lines with no TANGENT. The
    /// CAD models of the seeds 4119 and 6241 have the TANGENT bonds of a symmetry ladder, and get no act.
    ///
    /// # Panics
    ///
    /// For the act (step 3): `DCM2_sym_top_er_diamond` and the EQUAL_RADIUS come with task B.4.
    pub(crate) fn guard_symmetry_tangent(&self, d: Id<DNode>) {
        let (gact, goth, axis) = self.symmetry_star_nodes(d);
        if !matches!(self.geometry(gact).kind.0, 1 | 2 | 12) {
            return;
        }
        let top_first = |g: Id<GNode>| {
            let mut out = Vec::new();
            self.store_active_bonds(g, None, &mut out);
            out.reverse();
            out
        };
        let tangent = |h: Id<Bond>| self.d_nodes[self.bonds[h].d_node].kind == ConstraintKind::TANGENT;
        let circle = |g: Id<GNode>| CIRCLES.contains(&self.geometry(self.graph_node(g)).kind.0);
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        let (a_bonds, o_bonds) = (top_first(gact), top_first(goth));
        for &ha in a_bonds.iter().filter(|&&h| tangent(h)) {
            let p = self.other_node(ha);
            if !circle(p) {
                continue;
            }
            for &ho in o_bonds.iter().filter(|&&h| tangent(h)) {
                let q = self.other_node(ho);
                if !circle(q)
                    || self.equal_radius_classes(q, p)
                    || self.self_symmetric(p, axis)
                    || self.self_symmetric(q, axis)
                {
                    continue;
                }
                // The class test of a TANGENT partner `x` of a circle: 0 or less, or none of the three classes.
                let free = |x: Id<GNode>, others: [Id<GNode>; 3]| {
                    class(x) <= 0 || others.iter().all(|&y| class(x) != class(y))
                };
                let q_bonds = top_first(q);
                let pair = top_first(p).into_iter().filter(|&h| tangent(h)).any(|hr| {
                    let r = self.other_node(hr);
                    free(r, [q, gact, goth])
                        && self.equivalent(r, gact)
                        && q_bonds.iter().filter(|&&h| tangent(h)).any(|&hs| {
                            let s = self.other_node(hs);
                            free(s, [p, goth, gact]) && self.equivalent(s, goth) && self.g_symmetric(r, s, axis)
                        })
                });
                assert!(
                    !(pair && self.allowed_implication(p, q)),
                    "DCM2_sym_top_er_diamond (0xaea580) and the EQUAL_RADIUS of the TANGENT rule of DCM2_symmetry_diamonds \
                     (0xa79340) come with task B.4"
                );
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::arena::Id;
    use crate::model::kinds::{ConstraintKind, GeometryKind};
    use crate::model::list::{NodeList, nodes_of};
    use crate::system::System;
    use crate::system::nodes::{DNode, GNode};
    use crate::system::test_app::{Shape, TestApp};

    /// The points 1 and 2 symmetric about the line 3, and the lines 4 and 5 with a COINCIDENT 11 of 1 and 4 and a
    /// COINCIDENT 12 of 2 and 5. A COINCIDENT of a point and a line is not an identity, thus `store_all_active` gives
    /// its bond. The result has the g nodes 1 to 5 and the type 41 star d node.
    fn star_with_coincidents() -> (System<TestApp>, Vec<Id<GNode>>, Id<DNode>) {
        star_of([
            Shape::Point([0.5, 1.0]),
            Shape::Point([0.5, -1.0]),
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Line([0.5, 0.0], [0.0, 1.0]),
            Shape::Line([0.5, 0.0], [0.0, -1.0]),
        ])
    }

    /// The ends 1 and 2 symmetric about the line 3, with a COINCIDENT 11 of 1 and 4 and a COINCIDENT 12 of 2 and 5,
    /// for the five shapes `shapes`. The result is as [`star_with_coincidents`].
    fn star_of(shapes: [Shape; 5]) -> (System<TestApp>, Vec<Id<GNode>>, Id<DNode>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        for (a, shape) in (1..).zip(shapes) {
            s.app.shapes.insert(a, shape);
        }
        s.app.dimensions.insert(10, (DType::Symmetric, 0.0));
        s.app.dimensions.insert(11, (DType::Coincident, 0.0));
        s.app.dimensions.insert(12, (DType::Coincident, 0.0));
        let g: Vec<_> = (1..=5).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let d = s.add_d3(AppPtr::from_addr(10), g[0], g[1], g[2]).expect("a SYMMETRIC");
        for (a, x, y) in [(11, g[0], g[3]), (12, g[1], g[4])] {
            let c = s.add_d(AppPtr::from_addr(a), x, y).expect("a COINCIDENT");
            s.activate(c);
        }
        s.prepare_symmetric_for_resolve(d, true);
        let d3 = s.star_d_nodes(s.d_nodes[d].star.expect("the star"))[2];
        (s, g, d3)
    }

    /// The system dimension list of the main partition of `s`. O(1).
    fn system_list(s: &System<TestApp>) -> Id<NodeList<DNode>> {
        s.partitions[s.main].system_dimensions
    }

    #[test]
    fn the_triangle_needs_two_identical_partners_and_two_different_ends() {
        let (mut s, g, d3) = star_with_coincidents();
        let list = system_list(&s);
        assert_eq!(s.self_symmetry_triangle(d3, true, list), 0);
        s.g_nodes[g[0]].identity_class = 1;
        s.g_nodes[g[1]].identity_class = 1;
        s.g_nodes[g[3]].identity_class = 4;
        s.g_nodes[g[4]].identity_class = 4;
        assert_eq!(s.self_symmetry_triangle(d3, true, list), 0);
    }

    /// The measured path of `x2_comsol_mirror`: the two ends have a COINCIDENT to one line (two identical lines here),
    /// which is perpendicular to the axis. Thus the line is symmetric to itself, and the rules do not occur.
    #[test]
    fn a_partner_perpendicular_to_the_axis_makes_no_constraint() {
        let (mut s, g, d3) = star_with_coincidents();
        let list = system_list(&s);
        s.g_nodes[g[3]].identity_class = 4;
        s.g_nodes[g[4]].identity_class = 4;
        s.g_nodes[g[2]].classes[0] = 2;
        s.g_nodes[g[3]].classes[0] = -2;
        assert_eq!(s.self_symmetry_triangle(d3, true, list), 0);
        assert_eq!(s.self_symmetry_triangle(d3, false, list), 0);
    }

    /// The measured line path of the generated models: a line through the two symmetric points, which is not
    /// perpendicular to the axis yet, gets the PERPENDICULAR to the axis at the head of the list. Without `a3`, the
    /// line rule makes nothing.
    #[test]
    fn a_line_through_two_symmetric_points_gets_the_perpendicular_to_the_axis() {
        let (mut s, g, d3) = star_with_coincidents();
        let list = system_list(&s);
        s.g_nodes[g[3]].identity_class = 4;
        s.g_nodes[g[4]].identity_class = 4;
        assert_eq!(s.self_symmetry_triangle(d3, false, list), 0);
        assert_eq!(s.self_symmetry_triangle(d3, true, list), 1);
        let new = nodes_of(&s.d_nodes, &s.d_lists, list)[0];
        assert_eq!(s.d_nodes[new].kind, ConstraintKind::PERPENDICULAR);
        let ends = s.d_nodes[new].bonds.map(|h| s.bonds[h].g_node);
        assert_eq!(ends, [g[3], g[2]]);
    }

    /// The point rule: two lines A and O symmetric about the x axis, each with a COINCIDENT to one point P (two
    /// identical points). P gets the COINCIDENT to the axis.
    #[test]
    fn a_point_on_two_symmetric_lines_gets_the_coincident_to_the_axis() {
        let (mut s, g, d3) = star_of([
            Shape::Line([0.0, 1.0], [1.0, 1.0]),
            Shape::Line([0.0, -1.0], [1.0, -1.0]),
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Point([1.0, 0.0]),
            Shape::Point([1.0, 0.0]),
        ]);
        let list = system_list(&s);
        for x in [g[3], g[4]] {
            s.g_nodes[x].identity_class = 4;
        }
        assert!(s.sym_top_self_symmetric(g[0], g[1], g[3], g[2]));
        assert_eq!(s.self_symmetry_triangle(d3, true, list), 1);
        let new = nodes_of(&s.d_nodes, &s.d_lists, list)[0];
        assert_eq!(s.d_nodes[new].kind, ConstraintKind::COINCIDENT);
    }

    #[test]
    fn the_tangent_guard_needs_a_line_or_a_circle_with_tangents() {
        let (s, g, d3) = star_with_coincidents();
        // The ends are points with a COINCIDENT each.
        assert_eq!(s.symmetry_star_nodes(d3), (g[0], g[1], g[2]));
        s.guard_symmetry_tangent(d3);
    }

    /// Two lines A and O with the direction `direction`, through (0, 1) and (0, −1), symmetric about the x axis X, in
    /// one parallel class that is not the class of X. The result is as [`star_of`].
    fn parallel_ends(direction: [f64; 2]) -> (System<TestApp>, Vec<Id<GNode>>, Id<DNode>) {
        let (mut s, g, d3) = star_of([
            Shape::Line([0.0, 1.0], direction),
            Shape::Line([0.0, -1.0], direction),
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Point([5.0, 5.0]),
            Shape::Point([5.0, -5.0]),
        ]);
        s.g_nodes[g[0]].classes[0] = 2;
        s.g_nodes[g[1]].classes[0] = 2;
        s.g_nodes[g[2]].classes[0] = 3;
        (s, g, d3)
    }

    #[test]
    fn parallel_ends_near_the_axis_get_the_parallel() {
        let (mut s, g, d3) = parallel_ends([1.0, 0.1]);
        let list = system_list(&s);
        assert_eq!(s.parallel_geometry_symmetry_of(d3, list), 1);
        let new = nodes_of(&s.d_nodes, &s.d_lists, list)[0];
        assert_eq!(s.d_nodes[new].kind, ConstraintKind::PARALLEL);
        assert_eq!(
            s.g_nodes[g[2]].classes[0], 2,
            "the axis goes into the class of the ends"
        );
        // The ends are parallel to the axis now, thus the rule makes nothing more.
        assert_eq!(s.parallel_geometry_symmetry_of(d3, list), 0);
    }

    /// Ends near the normal of the axis get the PERPENDICULAR, then the IDENTICAL of the two ends and the prune of
    /// the star.
    #[test]
    fn parallel_ends_near_the_normal_get_the_perpendicular_and_the_identical() {
        let (mut s, g, d3) = parallel_ends([0.1, 1.0]);
        let list = system_list(&s);
        assert_eq!(s.parallel_geometry_symmetry_of(d3, list), 1);
        let nodes = nodes_of(&s.d_nodes, &s.d_lists, list);
        let kinds: Vec<_> = nodes[..2].iter().map(|&d| s.d_nodes[d].kind).collect();
        assert_eq!(kinds, [ConstraintKind::COINCIDENT, ConstraintKind::PERPENDICULAR]);
        assert_eq!(s.g_nodes[g[2]].classes[0], -2);
        assert!(s.bonds[s.d_nodes[d3].bonds[0]].passive, "the prune of the star");
    }

    /// Ends that are not parallel (no common class) do not start the rule.
    #[test]
    fn ends_with_no_common_parallel_class_make_nothing() {
        let (mut s, g, d3) = parallel_ends([1.0, 0.1]);
        let list = system_list(&s);
        s.g_nodes[g[1]].classes[0] = 4;
        assert_eq!(s.parallel_geometry_symmetry_of(d3, list), 0);
        s.geometry_mut(g[0]).kind = GeometryKind::POINT;
        assert_eq!(s.parallel_geometry_symmetry_of(d3, list), 0);
    }
}
