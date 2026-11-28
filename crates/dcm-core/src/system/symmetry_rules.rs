//! The rules of the symmetry stars in `prune_overconstrained` (task B.4), and the guards of the rules that the port
//! does not have.
//!
//! `self_symmetry_triangles` (0xa7c860) and `DCM2_symmetry_diamonds` (0xa79340) apply rules to each active star d
//! node of the type 41 (`AXIS_SYMMETRY`). `self_symmetry_triangle` (0xa65070) has a port up to its rules for each
//! geometry type, which stop with a named panic. The port does not have `parallel_geometry_symmetry` (0xa7c090) and
//! the TANGENT rule of `DCM2_symmetry_diamonds`. Each guard reads the conditions of the decompiled code up to the
//! first test that the port does not have. If the conditions agree, a rule can act, and the guard stops with a named
//! panic. Thus the port never ignores a rule silently. The diamond rule of `DCM2_symmetry_diamonds` has a port in the
//! module `graph_rules::symmetry_diamonds`.
//!
//! A guard can stop also where the original does not act, because it does not do the last tests
//! (`DCM2_g_node::symmetric`, `allowed_implication`, and the geometry tests).

use dcm_frustum::app::Application;

use super::System;
use super::nodes::{Bond, DNode, GNode};
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;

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

    /// The guard of the first walk of `self_symmetry_triangles` (0xa7c860, `a3` true) for the type 41 d node `d` with
    /// an active first bond. O(1).
    ///
    /// The walk calls `parallel_geometry_symmetry(d1, list)` (0xa7c090) if `an_angular_geometry(gact, true)`
    /// (0x5913e0) and `DCM2_g_node::parallel(gact, goth)` (0x48d0b0). That function returns 0 at once if gact is
    /// parallel or perpendicular to the axis (the parallel class +148). Else it can make a PARALLEL, a
    /// PERPENDICULAR, or a COINCIDENT.
    ///
    /// # Panics
    ///
    /// Where `parallel_geometry_symmetry` can make a constraint: task B.4.
    pub(crate) fn guard_parallel_geometry_symmetry(&self, d: Id<DNode>) {
        let (gact, goth, axis) = self.symmetry_star_nodes(d);
        if !(self.an_angular_geometry(gact) && self.same_parallel_class(gact, goth)) {
            return;
        }
        let class = self.g_nodes[gact].classes[0];
        let perpendicular = class != 0 && self.g_nodes[axis].classes[0].wrapping_add(class) == 0;
        assert!(
            self.same_parallel_class(gact, axis) || perpendicular,
            "the rules of parallel_geometry_symmetry (0xa7c090) in self_symmetry_triangles (0xa7c860) come with task \
             B.4"
        );
    }

    /// `self_symmetry_triangle(d1, list, a3)` (0xa65070) in the second walk of `self_symmetry_triangles` (0xa7c860)
    /// for the type 41 d node `d` with an active first bond. The result is the number of new constraints, which is 0
    /// on each path that the port has. O(b²) in the active bonds of the two ends.
    ///
    /// With A and O the two ends of the star and X its axis (`star_third_node`):
    ///
    /// 1. If A has an identity class (+144) more than 0 and O has the same class, the result is 0.
    /// 2. `store_all_active(stack, null)` of A and of O (0xa65179, 0xa651ac). The two loops read each stack from its
    ///    top.
    /// 3. A bond of A of the type 2, 6, or 7 to a node P that is not identical to O (the class of P is 0 or less, or
    ///    not the class of O), and a bond of O of the same type to a node Q of the geometry type of P, make a pair if
    ///    P is not identical to X, and P and Q are identical (the same class, more than 0, not the class of X).
    /// 4. For a pair, `DCM2_g_node::self_symmetric(P, X, true, null)` (slot 261, the call of slot 41 of the node data
    ///    at 0xa653a6). A `true` result goes to the next bond of O (0xa654aa).
    ///
    /// Measured with `gdb` in `x2_comsol_mirror` (a breakpoint on the entry, after the call at 0xa653a6, on the type
    /// test at 0xa6546e, and on the return): the solves 5, 10, and 11 call the function 8 times, with `a3` true and
    /// false. Each result is 0. At n = 6938 and 6966 (the solve 10) and at n = 7909 and 7937 (the solve 11), the bond
    /// of A to P is a COINCIDENT, P is a line in the identity class 17, X is in the class 3, and the result of slot 41
    /// is 1 (P is perpendicular to X). The type test of the rules does not occur.
    ///
    /// # Panics
    ///
    /// For a pair with the result 0 of slot 261: the rules of the type of P (0xa6546e) can make a constraint, and they
    /// come with task B.4. Also as [`Self::self_symmetric`].
    pub(crate) fn self_symmetry_triangle(&self, d: Id<DNode>, a3: bool) -> u32 {
        let (gact, goth, axis) = self.symmetry_star_nodes(d);
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        if class(gact) > 0 && class(goth) == class(gact) {
            return 0;
        }
        let goth_bonds = self.active_bonds_with_other(goth);
        for (h, p) in self.active_bonds_with_other(gact) {
            let kind = self.d_nodes[self.bonds[h].d_node].kind;
            if !matches!(kind.0, 2 | 6 | 7) || (class(p) > 0 && class(goth) == class(p)) {
                continue;
            }
            for &(k, q) in &goth_bonds {
                let (cp, cq) = (class(p), class(q));
                let pair = self.d_nodes[self.bonds[k].d_node].kind == kind
                    && self.geometry(q).kind == self.geometry(p).kind
                    && (cp <= 0 || cp != class(axis))
                    && cq > 0
                    && class(axis) != cq
                    && cp == cq;
                if !pair || self.self_symmetric(p, axis) {
                    continue;
                }
                panic!(
                    "the rules of self_symmetry_triangle (0xa65070) for a {kind} to a {} that is not self symmetric \
                     (a3 {a3}) come with task B.4",
                    self.geometry(p).kind
                );
            }
        }
        0
    }

    /// The guard of the TANGENT rule of `DCM2_symmetry_diamonds` (0xa79340, decompiled lines 340 to 561) for the type
    /// 41 d node `d` with an active first bond. O(b) in the active bonds of the two ends.
    ///
    /// With A and O the two ends: if A is a line, a circle, or the type 12, the rule looks for an active TANGENT of A
    /// to a circle (the type 2 or 12) and an active TANGENT of O to a circle. Then `equal_radius`, `self_symmetric`,
    /// and `DCM2_sym_top_er_diamond` decide. The diamond rule after it has a port: refer to
    /// `System::symmetry_diamond_rules`.
    ///
    /// Measured with `gdb` in `x2_comsol_mirror` (step 735, the abort 2846): A and O are lines with no TANGENT.
    ///
    /// # Panics
    ///
    /// For such a pair of TANGENT bonds: task B.4.
    pub(crate) fn guard_symmetry_tangent(&self, d: Id<DNode>) {
        let (gact, goth, _) = self.symmetry_star_nodes(d);
        let tangent_to_circle = |g: Id<GNode>| {
            self.active_bonds_with_other(g).into_iter().any(|(h, q)| {
                self.d_nodes[self.bonds[h].d_node].kind == ConstraintKind::TANGENT
                    && CIRCLES.contains(&self.geometry(q).kind.0)
            })
        };
        let line_or_circle = matches!(self.geometry(gact).kind.0, 1 | 2 | 12);
        assert!(
            !(line_or_circle && tangent_to_circle(gact) && tangent_to_circle(goth)),
            "the TANGENT rule of DCM2_symmetry_diamonds (0xa79340) comes with task B.4"
        );
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::arena::Id;
    use crate::model::kinds::GeometryKind;
    use crate::system::System;
    use crate::system::nodes::{DNode, GNode};
    use crate::system::test_app::{Shape, TestApp};

    /// The points 1 and 2 symmetric about the line 3, and the lines 4 and 5 with a COINCIDENT 11 of 1 and 4 and a
    /// COINCIDENT 12 of 2 and 5. A COINCIDENT of a point and a line is not an identity, thus `store_all_active` gives
    /// its bond. The result has the g nodes 1 to 5 and the type 41 star d node.
    fn star_with_coincidents() -> (System<TestApp>, Vec<Id<GNode>>, Id<DNode>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        let shapes = [
            Shape::Point([0.5, 1.0]),
            Shape::Point([0.5, -1.0]),
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Line([0.5, 0.0], [0.0, 1.0]),
            Shape::Line([0.5, 0.0], [0.0, -1.0]),
        ];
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

    #[test]
    fn the_triangle_needs_two_identical_partners_and_two_different_ends() {
        let (mut s, g, d3) = star_with_coincidents();
        assert_eq!(s.self_symmetry_triangle(d3, true), 0);
        s.g_nodes[g[0]].identity_class = 1;
        s.g_nodes[g[1]].identity_class = 1;
        s.g_nodes[g[3]].identity_class = 4;
        s.g_nodes[g[4]].identity_class = 4;
        assert_eq!(s.self_symmetry_triangle(d3, true), 0);
    }

    /// The measured path of `x2_comsol_mirror`: the two ends have a COINCIDENT to one line (two identical lines here),
    /// which is perpendicular to the axis. Thus the line is symmetric to itself, and the rules do not occur.
    #[test]
    fn a_partner_perpendicular_to_the_axis_makes_no_constraint() {
        let (mut s, g, d3) = star_with_coincidents();
        s.g_nodes[g[3]].identity_class = 4;
        s.g_nodes[g[4]].identity_class = 4;
        s.g_nodes[g[2]].classes[0] = 2;
        s.g_nodes[g[3]].classes[0] = -2;
        assert_eq!(s.self_symmetry_triangle(d3, true), 0);
        assert_eq!(s.self_symmetry_triangle(d3, false), 0);
    }

    #[test]
    #[should_panic(
        expected = "the rules of self_symmetry_triangle (0xa65070) for a COINCIDENT to a LINE that is not self symmetric \
                    (a3 true) come with task B.4"
    )]
    fn a_partner_that_is_not_self_symmetric_stops_the_triangle() {
        let (mut s, g, d3) = star_with_coincidents();
        s.g_nodes[g[3]].identity_class = 4;
        s.g_nodes[g[4]].identity_class = 4;
        s.self_symmetry_triangle(d3, true);
    }

    #[test]
    fn the_tangent_guard_needs_a_line_or_a_circle_with_tangents() {
        let (s, g, d3) = star_with_coincidents();
        // The ends are points with a COINCIDENT each.
        assert_eq!(s.symmetry_star_nodes(d3), (g[0], g[1], g[2]));
        s.guard_symmetry_tangent(d3);
    }

    #[test]
    fn the_parallel_guard_acts_only_for_parallel_ends_off_the_axis() {
        let (mut s, g, d3) = star_with_coincidents();
        s.guard_parallel_geometry_symmetry(d3);
        for &x in &g[..2] {
            s.geometry_mut(x).kind = GeometryKind::LINE;
            s.g_nodes[x].classes[0] = 2;
        }
        s.g_nodes[g[2]].classes[0] = 2;
        s.guard_parallel_geometry_symmetry(d3);
        s.g_nodes[g[2]].classes[0] = -2;
        s.guard_parallel_geometry_symmetry(d3);
    }

    #[test]
    #[should_panic(expected = "the rules of parallel_geometry_symmetry (0xa7c090)")]
    fn the_parallel_guard_stops_for_parallel_ends_at_an_angle_to_the_axis() {
        let (mut s, g, d3) = star_with_coincidents();
        for &x in &g[..2] {
            s.geometry_mut(x).kind = GeometryKind::LINE;
            s.g_nodes[x].classes[0] = 2;
        }
        s.guard_parallel_geometry_symmetry(d3);
    }
}
