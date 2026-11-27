//! The guards of the rules of the symmetry stars in `prune_overconstrained` (task B.4).
//!
//! `self_symmetry_triangles` (0xa7c860) and `DCM2_symmetry_diamonds` (0xa79340) apply rules to each active star d
//! node of the type 41 (`AXIS_SYMMETRY`). The port does not have these rules. Each guard reads the conditions of the
//! decompiled code up to the first test that the port does not have. If the conditions agree, a rule can act, and the
//! guard stops with a named panic. Thus the port never ignores a rule silently.
//!
//! A guard can stop also where the original does not act, because it does not do the last tests
//! (`DCM2_g_node::self_symmetric`, `DCM2_g_node::symmetric`, `allowed_implication`, and the geometry tests).

use dcm_frustum::app::Application;

use super::System;
use super::nodes::{Bond, DNode, GNode};
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;

/// The circle types of `DCM2_symmetry_diamonds`: 2 (a circle) and 12.
const CIRCLES: [i32; 2] = [2, 12];

impl<F: Application> System<F> {
    /// The ends and the axis of the symmetry star of a star d node: `star_orig_gact` (slot 282), `star_orig_goth`
    /// (slot 283), and `star_third_node` (slot 281). O(1).
    ///
    /// # Panics
    ///
    /// If `d` is not a star d node of a symmetry star.
    fn symmetry_star_nodes(&self, d: Id<DNode>) -> (Id<GNode>, Id<GNode>, Id<GNode>) {
        let star = self
            .symmetry_star_of_d(d)
            .expect("a type 41 d node is a star d node of a symmetry star");
        (self.gact_node(star), self.goth_node(star), self.star_third_node(star))
    }

    /// The active bonds of `g` (`DCM2_g_node::store_all_active(stack, null)`, 0x5e85d0) with the other node of each
    /// bond. O(n + b) in the identicals of `g`.
    fn active_bonds_with_other(&self, g: Id<GNode>) -> Vec<(Id<Bond>, Id<GNode>)> {
        let mut bonds = Vec::new();
        self.store_active_bonds(g, None, &mut bonds);
        bonds.into_iter().map(|h| (h, self.other_node(h))).collect()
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

    /// The guard of `self_symmetry_triangle(d1, list, a3)` (0xa65070) in the second walk of `self_symmetry_triangles`
    /// (0xa7c860) for the type 41 d node `d` with an active first bond. O(b²) in the active bonds of the two ends.
    ///
    /// With A and O the two ends and X the axis: if A has an identity class (+144) more than 0 and O has the same
    /// class, the result is 0. Else the function looks for an active bond of A of the type 2, 6, or 7 to a node P
    /// that is not identical to O, and an active bond of O of the same type to a node Q of the type of P. P and Q
    /// must be identical (the same class, more than 0), and not identical to X. Then `DCM2_g_node::self_symmetric(P,
    /// X)` (slot 261) decides if the rules can make a constraint.
    ///
    /// # Panics
    ///
    /// For such a pair of bonds: task B.4.
    pub(crate) fn guard_self_symmetry_triangle(&self, d: Id<DNode>) {
        let (gact, goth, axis) = self.symmetry_star_nodes(d);
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        if class(gact) > 0 && class(goth) == class(gact) {
            return;
        }
        let goth_bonds = self.active_bonds_with_other(goth);
        for (h, p) in self.active_bonds_with_other(gact) {
            let kind = self.d_nodes[self.bonds[h].d_node].kind.0;
            if !matches!(kind, 2 | 6 | 7) || (class(p) > 0 && class(goth) == class(p)) {
                continue;
            }
            let pair = goth_bonds.iter().any(|&(k, q)| {
                let (cp, cq) = (class(p), class(q));
                self.d_nodes[self.bonds[k].d_node].kind.0 == kind
                    && self.geometry(q).kind == self.geometry(p).kind
                    && (cp <= 0 || cp != class(axis))
                    && cq > 0
                    && class(axis) != cq
                    && cp == cq
            });
            assert!(
                !pair,
                "DCM2_g_node::self_symmetric (slot 261) and the rules of self_symmetry_triangle (0xa65070) come with \
                 task B.4"
            );
        }
    }

    /// The guard of `DCM2_symmetry_diamonds` (0xa79340) for the type 41 d node `d` with an active first bond. O(b²)
    /// in the active bonds of the two ends.
    ///
    /// With A and O the two ends and X the axis, the function has two rules:
    ///
    /// 1. If A is a line, a circle, or the type 12: an active TANGENT of A to a circle (the type 2 or 12) and an
    ///    active TANGENT of O to a circle. Then `equal_radius`, `self_symmetric`, and `DCM2_sym_top_er_diamond` decide.
    /// 2. An active bond of A of the type 2, 4 to 7, or 0 with a class number (`DCM2_d_node::class_number`, the equal
    ///    distance class of the handler +288) to a node P, and an active bond of O of the same type (and class number)
    ///    to a node Q of the type of P. P and Q must not be identical, and must not be identical to A or to O (the
    ///    identity class +144). Then `DCM2_g_node::symmetric(P, Q, X)` and the other tests decide.
    ///
    /// Measured with `gdb` in `x2_comsol_mirror` (step 735, the first call of the guard): A and O are lines,
    /// and the COINCIDENT of A to a point and each of the two COINCIDENT d nodes of O to a point make two pairs. For
    /// each pair, the original calls `DCM2_g_node::symmetric` (0xa79bb3, result 0), slot 261 of P and of Q,
    /// `sym_diamond_fixed_test` (result 1), `DCM2_gm_degrees_of_freedom`, `equal_radius`,
    /// `an_internal_equal_dimension`, `an_angular_geometry`, and `another_symmetry_pair` (0xa79f8d, result 0). Then
    /// the pair stops, and no constraint occurs. Thus the guard stops where the original does not act. A port of
    /// these tests removes this stop.
    ///
    /// # Panics
    ///
    /// For such a pair of bonds: task B.4.
    pub(crate) fn guard_symmetry_diamond(&self, d: Id<DNode>) {
        let (gact, goth, _) = self.symmetry_star_nodes(d);
        let (gact_bonds, goth_bonds) = (self.active_bonds_with_other(gact), self.active_bonds_with_other(goth));
        let tangent_to_circle = |bonds: &[(Id<Bond>, Id<GNode>)]| {
            bonds.iter().any(|&(h, q)| {
                self.d_nodes[self.bonds[h].d_node].kind == ConstraintKind::TANGENT
                    && CIRCLES.contains(&self.geometry(q).kind.0)
            })
        };
        let line_or_circle = matches!(self.geometry(gact).kind.0, 1 | 2 | 12);
        assert!(
            !(line_or_circle && tangent_to_circle(&gact_bonds) && tangent_to_circle(&goth_bonds)),
            "the TANGENT rule of DCM2_symmetry_diamonds (0xa79340) comes with task B.4"
        );
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        let (ca, co) = (class(gact), class(goth));
        for &(h, p) in &gact_bonds {
            let dp = self.bonds[h].d_node;
            let kind = self.d_nodes[dp].kind.0;
            let numbered = kind == 0 && self.an_internal_equal_distance(dp);
            if !(kind == 2 || (4..=7).contains(&kind) || numbered) {
                continue;
            }
            let pair = goth_bonds.iter().any(|&(k, q)| {
                let dq = self.bonds[k].d_node;
                let same_type = self.d_nodes[dq].kind.0 == kind && (kind != 0 || self.an_internal_equal_distance(dq));
                let (cq, cp) = (class(q), class(p));
                let identical = if cq <= 0 {
                    cp > 0 && (ca == cp || co == cp)
                } else {
                    cq == cp || cq == ca || cq == co || (cp > 0 && (ca == cp || co == cp))
                };
                same_type && self.geometry(q).kind == self.geometry(p).kind && !identical
            });
            assert!(
                !pair,
                "DCM2_g_node::symmetric and the diamond rule of DCM2_symmetry_diamonds (0xa79340) come with task B.4"
            );
        }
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
    fn the_triangle_guard_acts_only_for_two_identical_partners() {
        let (mut s, g, d3) = star_with_coincidents();
        s.guard_self_symmetry_triangle(d3);
        s.g_nodes[g[0]].identity_class = 1;
        s.g_nodes[g[1]].identity_class = 1;
        s.g_nodes[g[3]].identity_class = 4;
        s.g_nodes[g[4]].identity_class = 4;
        s.guard_self_symmetry_triangle(d3);
    }

    #[test]
    #[should_panic(expected = "the rules of self_symmetry_triangle (0xa65070) come with task B.4")]
    fn the_triangle_guard_stops_at_two_coincidents_to_identical_points() {
        let (mut s, g, d3) = star_with_coincidents();
        s.g_nodes[g[3]].identity_class = 4;
        s.g_nodes[g[4]].identity_class = 4;
        s.guard_self_symmetry_triangle(d3);
    }

    #[test]
    fn the_diamond_guard_ignores_partners_that_are_identical() {
        let (mut s, g, d3) = star_with_coincidents();
        s.g_nodes[g[3]].identity_class = 4;
        s.g_nodes[g[4]].identity_class = 4;
        s.guard_symmetry_diamond(d3);
    }

    #[test]
    #[should_panic(expected = "the diamond rule of DCM2_symmetry_diamonds (0xa79340) come with task B.4")]
    fn the_diamond_guard_stops_at_two_coincidents_to_different_points() {
        let (s, _, d3) = star_with_coincidents();
        s.guard_symmetry_diamond(d3);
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
