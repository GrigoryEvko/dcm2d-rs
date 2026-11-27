//! The diamond rule of `DCM2_symmetry_diamonds(unknown_list, dimension_list, system_dimension_list, global data)`
//! (0xa79340, decompiled lines 562 to 1437, from `LABEL_18`) for one star d node of the type 41 (task B.4, part y).
//!
//! With A and O the two ends of the symmetry star and X its axis, the rule looks for a diamond: a bond of A to a node
//! P and a bond of O to a node Q of the same type, with the same constraint type. If P and Q are not symmetric about
//! X yet, and the other tests agree, the rule makes a SYMMETRIC of P and Q about X. The port has the tests of the
//! measured path. Each branch that no recorded scenario reaches stops with a named panic.
//!
//! # The path of `x2_comsol_mirror` (measured with `gdb`)
//!
//! Step 735 calls the function two times (at the aborts 2845 and 3279). In the first call, the stack has one star d
//! node, and its abort test is the abort 2846. A and O are lines, and X is a line (the identity classes 15, 14, and 2).
//! The TANGENT rule finds no TANGENT. A has one COINCIDENT to the point P (class 4), and O has two COINCIDENT bonds to
//! the points Q (the classes 7 and 6, in this sequence). For each of the two pairs:
//!
//! 1. `DCM2_g_node::symmetric(P, Q, X)` at 0xa79bb3 gives 0. The classes are different, and P has no SYMMETRY bond.
//! 2. Slot 261 of P and of Q gives 0: `is_centre_on_line` runs one time for each point.
//! 3. `sym_diamond_fixed_test` gives 1 (A is a line, thus it reads no fixed set).
//! 4. `DCM2_gm_degrees_of_freedom` of P gives 2, the rows of the COINCIDENT are 1, and `equal_radius` gives 0. Thus the
//!    count v167 is 1. `an_internal_equal_dimension` of the COINCIDENT of A gives 0.
//! 5. `concentric_point` gives P and Q, and `symmetric_with(P, Q, X)` gives 0 (`symmetry_bond` runs one time).
//! 6. `an_angular_geometry(P, false)` gives 0. `another_symmetry_pair` at 0xa79f8d gives 0, and the second call at
//!    0xa7ac0f (with the concentric points, the same nodes) gives 0. In each call, the only active bond of P is its
//!    COINCIDENT to A, whose class excludes it. Then the pair stops (`LABEL_199`), and the rule makes no constraint.
//!
//! The second call at the abort 3279 does no abort test for a star d node.

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::system::System;
use crate::system::nodes::{Bond, DNode, GNode};

/// The bit 0x20 of the d node flag word (+296): with the bit on the two d nodes of a pair, the rule compares the
/// parameters of their p nodes (0xa7a6cd).
const PARAMETER_FLAG: u32 = 0x20;

/// The end of the tests of one pair of bonds in the diamond rule.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum DiamondStop {
    /// The constraint type of the second bond is not the type of the first bond, or a DISTANCE has no class number
    Type,
    /// The two class numbers are different
    ClassNumber,
    /// P and Q are geometries of different types
    Geometry,
    /// The identity classes of P and Q exclude the pair
    Identical,
    /// P and Q are symmetric about X (`DCM2_g_node::symmetric`)
    Symmetric,
    /// P or Q is symmetric about X itself (slot 261)
    SelfSymmetric,
    /// `sym_diamond_fixed_test` gives 0
    FixedTest,
    /// `another_symmetry_pair` finds no pair (`LABEL_199`)
    NoOtherPair,
}

/// `true` for a circle (the types 2 and 12).
fn is_circle(kind: GeometryKind) -> bool {
    matches!(kind.0, 2 | 12)
}

impl<F: Application> System<F> {
    /// The rules of `DCM2_symmetry_diamonds` (0xa79340) after the abort test of the type 41 star d node `d` with an
    /// active first bond: the TANGENT rule ([`Self::guard_symmetry_tangent`]), then the diamond rule. The result is
    /// the end of the tests of each pair, in the sequence of the walk. O(b²) in the active bonds of the two ends, plus
    /// the walks of the tests.
    ///
    /// The diamond rule reads the active bonds of A and of O (`store_all_active(stack, null)`, 0x5e85d0) from the
    /// top of each stack. A bond of A goes on if its d node has the type 2, 4 to 7, or 0 with a class number
    /// ([`Self::class_number`]). Its t node (h +80) is null in the port (task B.2), and slot 12 of the node data of P
    /// (`offset_node`, 0x2813e0) gives null. Then each bond of O makes a pair ([`Self::symmetry_diamond`]).
    ///
    /// # Panics
    ///
    /// As [`Self::guard_symmetry_tangent`] and [`Self::symmetry_diamond`].
    pub(crate) fn symmetry_diamond_rules(&self, d: Id<DNode>) -> Vec<DiamondStop> {
        self.guard_symmetry_tangent(d);
        let ends = self.symmetry_star_nodes(d);
        let (mut a_bonds, mut o_bonds) = (Vec::new(), Vec::new());
        self.store_active_bonds(ends.0, None, &mut a_bonds);
        self.store_active_bonds(ends.1, None, &mut o_bonds);
        let mut stops = Vec::new();
        for &ha in a_bonds.iter().rev() {
            if !self.diamond_type(self.bonds[ha].d_node) {
                continue;
            }
            for &ho in o_bonds.iter().rev() {
                stops.push(self.symmetry_diamond(ha, ho, ends));
            }
        }
        stops
    }

    /// `true` for a d node of the types of the diamond rule: 2, 4 to 7, and 0 with a class number. O(1).
    fn diamond_type(&self, d: Id<DNode>) -> bool {
        let kind = self.d_nodes[d].kind.0;
        kind == 2 || (4..=7).contains(&kind) || (kind == 0 && self.class_number(d) != 0)
    }

    /// The tests of the diamond rule of `DCM2_symmetry_diamonds` (0xa79340, decompiled lines 651 to 1437) for the
    /// bond `ha` of A to P and the bond `ho` of O to Q. `ends` is (A, O, X). O(n + b) in the walks of the tests.
    ///
    /// 1. The d node of `ho` must have the type of the d node of `ha` (and a class number for the type 0). If the
    ///    class number of the first d node is not 0, the two class numbers must agree.
    /// 2. The two d nodes must not both have the bit 0x20 of +296.
    /// 3. Slot 12 of the node data of Q (`offset_node`) gives null. P and Q must have the same geometry type.
    /// 4. The identity classes: refer to [`Self::diamond_identical`].
    /// 5. `DCM2_g_node::symmetric(P, Q, X)`, then slot 261 of P and of Q, must give 0, and `sym_diamond_fixed_test`
    ///    must give 1. The t node of `ho` is null, as the t node of `ha`.
    /// 6. The count v167 is the freedoms of P (`DCM2_gm_degrees_of_freedom`, 0x5bf290), minus the rows of the first
    ///    d node (slot 64), minus 1, plus 1 if `equal_radius(P, Q, false)` (0x48d110) gives 0.
    /// 7. If the two d nodes have an internal equal dimension (d +288) and A is a circle, the radii decide (0xa7a9fa).
    /// 8. For a COINCIDENT: if P and Q have a concentric point (`concentric_point(false)`, 0x5ffc30), v176 is `true` if
    ///    the two points are not symmetric about X (`symmetric_with`, 0xade860).
    /// 9. For a PARALLEL, a PERPENDICULAR, or a P that is not angular (`an_angular_geometry(false)`):
    ///    `another_symmetry_pair(P, Q)` (0xa79f8d). If it gives 0 and v176 is `true`, the same function on the
    ///    concentric points of P and Q (0xa7ac0f). If each gives 0, the pair stops.
    ///
    /// # Panics
    ///
    /// At each branch that no recorded scenario reaches (task B.4):
    ///
    /// - The p node test of the step 2 (0xa7a6cd).
    /// - v167 equal to 0 (0xa7b76b): the rule can make a SYMMETRIC.
    /// - The radius test of the step 7.
    /// - An angular P with a type that is not a PARALLEL or a PERPENDICULAR (0xa7ad8a).
    /// - A pair of `another_symmetry_pair` (`LABEL_113`): the rule can make a SYMMETRIC.
    ///
    /// Also as the tests.
    fn symmetry_diamond(
        &self,
        ha: Id<Bond>,
        ho: Id<Bond>,
        (a, o, axis): (Id<GNode>, Id<GNode>, Id<GNode>),
    ) -> DiamondStop {
        let (da, dq) = (self.bonds[ha].d_node, self.bonds[ho].d_node);
        let kind = self.d_nodes[da].kind;
        if self.d_nodes[dq].kind != kind || !self.diamond_type(dq) {
            return DiamondStop::Type;
        }
        let number = self.class_number(da);
        if number != 0 && number != self.class_number(dq) {
            return DiamondStop::ClassNumber;
        }
        assert!(
            self.d_nodes[da].flags & self.d_nodes[dq].flags & PARAMETER_FLAG == 0,
            "the p node test of two d nodes with the bit 0x20 in DCM2_symmetry_diamonds (0xa7a6cd) comes with task B.4"
        );
        let (p, q) = (self.other_node(ha), self.other_node(ho));
        if self.geometry(p).kind != self.geometry(q).kind {
            return DiamondStop::Geometry;
        }
        if self.diamond_identical([a, o, p, q]) {
            return DiamondStop::Identical;
        }
        if self.g_symmetric(p, q, axis).is_some() {
            return DiamondStop::Symmetric;
        }
        if self.self_symmetric(p, axis, true) || self.self_symmetric(q, axis, true) {
            return DiamondStop::SelfSymmetric;
        }
        if !self.sym_diamond_fixed_test(a) {
            return DiamondStop::FixedTest;
        }
        let freedoms = i32::try_from(self.geometry(p).kind.freedoms()).expect("the freedoms of a type are less than 6");
        let left = i32::from(!self.equal_radius_classes(p, q)) + (freedoms - self.d_rows(da)) - 1;
        assert!(
            left != 0,
            "the SYMMETRIC of a diamond with no freedom in DCM2_symmetry_diamonds (0xa7b76b) comes with task B.4"
        );
        assert!(
            !(self.an_internal_equal_distance(da)
                && self.an_internal_equal_distance(dq)
                && is_circle(self.geometry(a).kind)),
            "the radius test of two internal equal dimensions of circles in DCM2_symmetry_diamonds (0xa7a9fa) comes with \
             task B.4"
        );
        let mut concentric = None;
        if kind == ConstraintKind::COINCIDENT
            && let Some(cp) = self.concentric_point(p, false)
            && let Some(cq) = self.concentric_point(q, false)
            && self.symmetry_bond(cp, cq, axis, None).is_none()
        {
            concentric = Some((cp, cq));
        }
        let pairs = matches!(kind.0, 4 | 5);
        assert!(
            pairs || !self.an_angular_geometry(p),
            "the rules of an angular diamond in DCM2_symmetry_diamonds (0xa7ad8a) come with task B.4"
        );
        let a3 = !pairs;
        let others = [Some((p, q)), concentric];
        for (x, y) in others.into_iter().flatten() {
            assert!(
                self.another_symmetry_pair(a3, x, y, axis, a, o).is_none(),
                "the SYMMETRIC of another symmetry pair in DCM2_symmetry_diamonds (LABEL_113) comes with task B.4"
            );
        }
        DiamondStop::NoOtherPair
    }

    /// The identity tests of the diamond rule (0xa79b23 thru 0xa79b96) for the nodes `[A, O, P, Q]`: `true` if the
    /// identity classes (+144) exclude the pair. O(1).
    ///
    /// The pair is excluded if P has a class more than 0 that is the class of A or of O, or if Q has a class more
    /// than 0 that is the class of P, of A, or of O.
    fn diamond_identical(&self, nodes: [Id<GNode>; 4]) -> bool {
        let [ca, co, cp, cq] = nodes.map(|g| self.g_nodes[g].identity_class);
        (cp > 0 && (ca == cp || co == cp)) || (cq > 0 && (cq == cp || cq == ca || cq == co))
    }

    /// The static `sym_diamond_fixed_test(A, O, P, Q)` (0xa6ae80) for the first end `a`. O(1).
    ///
    /// If A is a line (the type 1), the result is 1 before the function reads the other three nodes.
    ///
    /// # Panics
    ///
    /// For an A that is not a line: the fixed sets of the four nodes (`fixed_set`, 0x5e6aa0) and the geometric tests
    /// come with task B.4.
    fn sym_diamond_fixed_test(&self, a: Id<GNode>) -> bool {
        assert!(
            self.geometry(a).kind == GeometryKind::LINE,
            "sym_diamond_fixed_test (0xa6ae80) of an end that is not a line comes with task B.4"
        );
        true
    }

    /// The static `another_symmetry_pair(h1, h2, a3, P, Q, X, A, O, flagged, null, null)` (0xa572a0): a bond of P to
    /// R and a bond of Q to S of the same type, with R and S symmetric about X. The result is the two bonds (the out
    /// arguments h1 and h2). O(b²) in the active bonds of P and Q, plus the walks of [`Self::g_symmetric`].
    ///
    /// 1. The active bonds of P and of Q (`store_all_active`, 0x5e85d0), each read from the top of its stack.
    /// 2. A bond of P goes on if its d node has the type 2, 4 to 7, or 0 with a class number, and if `a3` is `true` or
    ///    the d node is not an angle (slot 204, `angle(false)`). R must not be a spline (the type 5), and an identity
    ///    class of R more than 0 must not be the class of Q, A, or O.
    /// 3. A bond of Q goes on if its d node has the same type (and a class number for the type 0). If the class number
    ///    of the first d node is not 0, the two class numbers must agree. An identity class of S more than 0 must not
    ///    be the class of P, O, or A.
    /// 4. The first pair with `DCM2_g_node::symmetric(R, S, X)` (0xa57696) is the result.
    ///
    /// The callers in the port do not take the last two arguments (null in the two measured calls). With a result,
    /// the original also pushes the two d nodes onto `flagged` and adds the equivalence paths of the pair (0xa576b6
    /// thru 0xa578a2). The port does not have these steps: each caller stops with a named panic at a result.
    pub(crate) fn another_symmetry_pair(
        &self,
        a3: bool,
        p: Id<GNode>,
        q: Id<GNode>,
        axis: Id<GNode>,
        a: Id<GNode>,
        o: Id<GNode>,
    ) -> Option<(Id<Bond>, Id<Bond>)> {
        let (mut p_bonds, mut q_bonds) = (Vec::new(), Vec::new());
        self.store_active_bonds(p, None, &mut p_bonds);
        self.store_active_bonds(q, None, &mut q_bonds);
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        let excluded = |g: Id<GNode>, others: [Id<GNode>; 3]| {
            let c = class(g);
            c > 0 && others.into_iter().any(|x| class(x) == c)
        };
        for &h1 in p_bonds.iter().rev() {
            let d1 = self.bonds[h1].d_node;
            if !self.diamond_type(d1) || (!a3 && self.d_angle(d1)) {
                continue;
            }
            let r = self.other_node(h1);
            if self.geometry(r).kind == GeometryKind::SPLINE || excluded(r, [q, a, o]) {
                continue;
            }
            let number = self.class_number(d1);
            for &h2 in q_bonds.iter().rev() {
                let d2 = self.bonds[h2].d_node;
                if self.d_nodes[d2].kind != self.d_nodes[d1].kind || !self.diamond_type(d2) {
                    continue;
                }
                if number != 0 && number != self.class_number(d2) {
                    continue;
                }
                let s = self.other_node(h2);
                if !excluded(s, [p, o, a]) && self.g_symmetric(r, s, axis).is_some() {
                    return Some((h1, h2));
                }
            }
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::DiamondStop;
    use crate::model::arena::Id;
    use crate::system::System;
    use crate::system::nodes::{DNode, GNode};
    use crate::system::test_app::{Shape, TestApp};

    /// The system, the g nodes, the type 41 star d node, and the COINCIDENT d nodes of [`mirror`].
    type Mirror = (System<TestApp>, Vec<Id<GNode>>, Id<DNode>, Vec<Id<DNode>>);

    /// The shape of `x2_comsol_mirror` at step 735: the lines 1 (A) and 2 (O) symmetric about the line 3 (X), the point
    /// 4 (P) with a COINCIDENT 11 to A, and the points 5 and 6 with the COINCIDENT bonds 12 and 13 to O. Each node gets
    /// its own identity class, from 1. The result has the g nodes 1 to 6, the type 41 star d node, and the three
    /// COINCIDENT d nodes.
    fn mirror() -> Mirror {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        let shapes = [
            Shape::Line([0.0, 1.0], [1.0, 0.0]),
            Shape::Line([0.0, -1.0], [1.0, 0.0]),
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Point([0.5, 1.0]),
            Shape::Point([0.5, -1.0]),
            Shape::Point([1.5, -1.0]),
        ];
        for (a, shape) in (1..).zip(shapes) {
            s.app.shapes.insert(a, shape);
        }
        s.app.dimensions.insert(10, (DType::Symmetric, 0.0));
        let g: Vec<_> = (1..=6).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let d = s.add_d3(AppPtr::from_addr(10), g[0], g[1], g[2]).expect("a SYMMETRIC");
        let mut coincidents = Vec::new();
        for (a, x, y) in [(11, g[3], g[0]), (12, g[4], g[1]), (13, g[5], g[1])] {
            s.app.dimensions.insert(a, (DType::Coincident, 0.0));
            let c = s.add_d(AppPtr::from_addr(a), x, y).expect("a COINCIDENT");
            s.activate(c);
            coincidents.push(c);
        }
        s.prepare_symmetric_for_resolve(d, true);
        for (class, &x) in (1..).zip(&g) {
            s.g_nodes[x].identity_class = class;
        }
        let d3 = s.star_d_nodes(s.d_nodes[d].star.expect("the star"))[2];
        (s, g, d3, coincidents)
    }

    /// The stops of the rule, with the stops of the type in a sequence that does not depend on the bond lists.
    fn sorted_stops(s: &System<TestApp>, d3: Id<DNode>) -> Vec<DiamondStop> {
        let mut stops = s.symmetry_diamond_rules(d3);
        stops.sort_by_key(|&stop| stop != DiamondStop::Type);
        stops
    }

    #[test]
    fn the_two_diamonds_of_the_mirror_find_no_other_symmetry_pair() {
        let (s, g, d3, _) = mirror();
        // The pair of the COINCIDENT of A with the SYMMETRY bond of O has two types.
        assert_eq!(
            sorted_stops(&s, d3),
            [DiamondStop::Type, DiamondStop::NoOtherPair, DiamondStop::NoOtherPair]
        );
        assert_eq!(s.another_symmetry_pair(true, g[3], g[4], g[2], g[0], g[1]), None);
    }

    #[test]
    fn identical_partners_and_identical_ends_stop_the_pair() {
        let (mut s, g, d3, _) = mirror();
        // A partner in the class of O is not in the active bonds of O, thus the second Q gets the class of A.
        s.g_nodes[g[4]].identity_class = s.g_nodes[g[3]].identity_class;
        s.g_nodes[g[5]].identity_class = s.g_nodes[g[0]].identity_class;
        assert_eq!(
            sorted_stops(&s, d3),
            [DiamondStop::Type, DiamondStop::Identical, DiamondStop::Identical]
        );
    }

    #[test]
    fn a_partner_on_the_axis_is_self_symmetric() {
        let (mut s, g, d3, _) = mirror();
        s.app.dimensions.insert(14, (DType::Coincident, 0.0));
        let c = s.add_d(AppPtr::from_addr(14), g[4], g[2]).expect("a COINCIDENT");
        s.activate(c);
        let stops = sorted_stops(&s, d3);
        assert!(stops.contains(&DiamondStop::SelfSymmetric), "{stops:?}");
        assert!(stops.contains(&DiamondStop::NoOtherPair), "{stops:?}");
    }

    #[test]
    #[should_panic(expected = "the SYMMETRIC of a diamond with no freedom")]
    fn a_diamond_with_no_freedom_stops_at_the_new_symmetric() {
        let (mut s, g, d3, _) = mirror();
        for &x in &g[3..] {
            s.g_nodes[x].classes[2] = 5;
        }
        s.symmetry_diamond_rules(d3);
    }

    #[test]
    #[should_panic(expected = "sym_diamond_fixed_test (0xa6ae80) of an end that is not a line")]
    fn an_end_that_is_not_a_line_stops_at_the_fixed_test() {
        let (mut s, g, d3, _) = mirror();
        s.geometry_mut(g[0]).kind = crate::model::kinds::GeometryKind::POINT;
        s.symmetry_diamond_rules(d3);
    }

    #[test]
    #[should_panic(expected = "the p node test of two d nodes with the bit 0x20")]
    fn two_parameter_bonds_stop_at_the_p_node_test() {
        let (mut s, _, d3, c) = mirror();
        for &x in &c {
            s.d_nodes[x].flags |= super::PARAMETER_FLAG;
        }
        s.symmetry_diamond_rules(d3);
    }

    #[test]
    #[should_panic(expected = "the SYMMETRIC of another symmetry pair")]
    fn two_mirror_lines_of_the_partners_stop_at_the_new_symmetric() {
        let (mut s, g, d3, _) = mirror();
        // The lines 7 and 8, symmetric about X, with a COINCIDENT to P and to the first Q. A COINCIDENT of two points is
        // an identity, which `store_all_active` walks through.
        s.app.shapes.insert(7, Shape::Line([0.0, 2.0], [1.0, 0.0]));
        s.app.shapes.insert(8, Shape::Line([0.0, -2.0], [1.0, 0.0]));
        s.app.dimensions.insert(20, (DType::Symmetric, 0.0));
        let r = s.add_g(AppPtr::from_addr(7)).unwrap();
        let t = s.add_g(AppPtr::from_addr(8)).unwrap();
        let d = s.add_d3(AppPtr::from_addr(20), r, t, g[2]).expect("a SYMMETRIC");
        for (a, x, y) in [(21, g[3], r), (22, g[4], t)] {
            s.app.dimensions.insert(a, (DType::Coincident, 0.0));
            let c = s.add_d(AppPtr::from_addr(a), x, y).expect("a COINCIDENT");
            s.activate(c);
        }
        s.prepare_symmetric_for_resolve(d, true);
        s.g_nodes[r].identity_class = 7;
        s.g_nodes[t].identity_class = 8;
        assert!(s.another_symmetry_pair(true, g[3], g[4], g[2], g[0], g[1]).is_some());
        s.symmetry_diamond_rules(d3);
    }
}
