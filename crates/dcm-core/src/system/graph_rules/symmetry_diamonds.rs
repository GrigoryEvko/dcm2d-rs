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
//!
//! In the solves 10 and 11 (the calls at the aborts 6952 and 7923), the star d node has one pair: A (class 14) and O
//! (class 5) each have a COINCIDENT to the line P = Q (class 17), which the symmetry ladder made. The identity test of
//! Q and P (0xa79b47) goes to the next pair (`LABEL_73`), and the slot 261 tests do not occur.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use crate::branch;
use crate::construct::geometry::BondGeometry;
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::system::System;
use crate::system::nodes::{Bond, DNode, GNode};
use crate::system::rigid_star::{geometries_angle_symmetric, geometries_centre_symmetric};

/// The bit 0x20 of the d node flag word (+296): with the bit on the two d nodes of a pair, the rule compares the
/// parameters of their p nodes (0xa7a6cd).
const PARAMETER_FLAG: u32 = 0x20;

/// The end of the tests of one pair of bonds in the diamond rule. The other ends of the original stop the port with a
/// named panic, because no recorded scenario reaches them (refer to [`System::symmetry_diamond`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum DiamondStop {
    /// The constraint type of the second bond is not the type of the first bond, or a DISTANCE has no class number
    Type,
    /// P and Q are identical: Q has an identity class more than 0, and P has the same class (0xa79b47)
    Identical,
    /// P is symmetric to Q about X, or P or Q is symmetric to itself about X (the jumps at 0xa79bba, 0xa79bfe, and
    /// 0xa79c4d to the next pair, 0xa79a53)
    Symmetric,
    /// `sym_diamond_fixed_test` gives 0 (the jump at 0xa79c7c to the next pair)
    FixedTest,
    /// `another_symmetry_pair` finds no pair (`LABEL_199`)
    NoOtherPair,
    /// P and Q have different geometry types (0xa79b1a, `LABEL_73`)
    GeometryType,
    /// P or Q is in the identity class of an end, or Q is in the class of P (0xa79b23 thru 0xa79b96, `LABEL_73`)
    EndClass,
    /// The first d node has a class number that is not 0 and not the class number of the second d node (the jump at
    /// 0xa79a98 to the next pair, 0xa79a53)
    ClassNumber,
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
    ///
    /// `DCM2_pattern_diamonds` (0x7e2030) and `another_pattern_pair` (0x7cc960) have the same test with the table
    /// `CSWTCH_4636` (0xba2b60, the bytes 1 0 1 1 1 1 for the types 2 to 7).
    pub(crate) fn diamond_type(&self, d: Id<DNode>) -> bool {
        let kind = self.d_nodes[d].kind.0;
        kind == 2 || (4..=7).contains(&kind) || (kind == 0 && self.class_number(d) != 0)
    }

    /// The tests of the diamond rule of `DCM2_symmetry_diamonds` (0xa79340, decompiled lines 651 to 1437) for the
    /// bond `ha` of A to P and the bond `ho` of O to Q. `ends` is (A, O, X). O(n + b) in the walks of the tests.
    ///
    /// 1. The d node of `ho` must have the type of the d node of `ha` (and a class number for the type 0). If the
    ///    class number of the first d node is not 0, the two class numbers must agree, else the next pair (task
    ///    C.1gt: an equal distance pair of the MIDPOINT of `imply_midpoints_from_equal_distances`, CAD seed 24218).
    /// 2. The two d nodes must not both have the bit 0x20 of +296.
    /// 3. Slot 12 of the node data of Q (`offset_node`) gives null. P and Q must have the same geometry type, else the
    ///    loop goes to the next bond of O (`LABEL_73`).
    /// 4. The identity classes: if Q has a class more than 0 and P has the same class, the pair stops (`LABEL_73`).
    ///    Else [`Self::diamond_identical`] `true` also goes to the next bond of O.
    /// 5. `DCM2_g_node::symmetric(P, Q, X)`, then slot 261 of P and of Q (`self_symmetric(X, true, null)`): a `true`
    ///    result stops the pair. Then `sym_diamond_fixed_test` must give 1. The t node of `ho` is null, as the t node
    ///    of `ha`.
    /// 6. The count v167 is the freedoms of P (`DCM2_gm_degrees_of_freedom`, 0x5bf290), minus the rows of the first
    ///    d node (slot 64), minus 1, plus 1 if `equal_radius(P, Q, false)` (0x48d110) gives 0.
    /// 7. If the two d nodes have an internal equal dimension (d +288) and A is a circle, the radii decide (0xa7a9fa).
    /// 8. Only for a COINCIDENT (0xa7ab9e): if P and Q have a concentric point (`concentric_point(false)`, 0x5ffc30),
    ///    v176 is `true` if the two points are not symmetric about X (`symmetric_with`, 0xade860).
    /// 9. For an angular P (`an_angular_geometry(false)`) with a type that is not a PARALLEL or a PERPENDICULAR: the
    ///    tests of [`Self::angular_diamond`].
    /// 10. Then `another_symmetry_pair(P, Q)` (0xa79f8d). If it gives 0 and v176 is `true`, the same function on the
    ///     concentric points of P and Q (0xa7ac0f). If each gives 0, the pair stops.
    ///
    /// # Panics
    ///
    /// At each branch that no recorded scenario reaches (task B.4). A probe of each branch in the port (all scenarios
    /// of `tests/port.rs`) sees only the stop at the step 1 and the path of `x2_comsol_mirror` to the stop at the
    /// step 9. Measured with `gdb` in the generated models cad 10832, cad 11838, and comsol 13643: the pairs with two
    /// geometry types and the pairs with a partner in the class of an end go to the next bond of O, and no other test
    /// occurs. In cad 15873, eight pairs get to the step 10, and the two calls of `another_symmetry_pair` give 0 each
    /// time. Thus these branches stop:
    ///
    /// - The p node test of the step 2 (0xa7a6cd).
    /// - v167 equal to 0 (0xa7b76b): the rule can make a SYMMETRIC.
    /// - The radius test of the step 7.
    /// - An angular diamond that goes to the SYMMETRIC test of `LABEL_244` (0xa7afb0): `DCM2_sym_top_diamond` and the
    ///   make of the SYMMETRIC.
    ///
    /// Also as the tests and [`Self::another_symmetry_pair`].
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
            return DiamondStop::GeometryType;
        }
        let (cp, cq) = (self.g_nodes[p].identity_class, self.g_nodes[q].identity_class);
        if cq > 0 && cq == cp {
            return DiamondStop::Identical;
        }
        if self.diamond_identical([a, o, p, q]) {
            return DiamondStop::EndClass;
        }
        if self.g_symmetric(p, q, axis) || self.self_symmetric(p, axis) || self.self_symmetric(q, axis) {
            return DiamondStop::Symmetric;
        }
        if !self.sym_diamond_fixed_test([a, o, p, q]) {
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
            && !self.symmetric_with(cp, cq, axis)
        {
            concentric = Some((cp, cq));
        }
        let pairs = matches!(kind.0, 4 | 5);
        assert!(
            pairs || !self.an_angular_geometry(p) || !self.angular_diamond(p, q, axis),
            "the SYMMETRIC test of an angular diamond (LABEL_244, 0xa7afb0, DCM2_sym_top_diamond) in \
             DCM2_symmetry_diamonds comes with task B.4"
        );
        assert!(
            self.another_symmetry_pair(!pairs, p, q, (axis, a, o)).is_none(),
            "the SYMMETRIC test of another symmetry pair (LABEL_113, 0xa79fa1, DCM2_sym_top_diamond) in \
             DCM2_symmetry_diamonds comes with task B.4"
        );
        if let Some((cp, cq)) = concentric
            && let Some((h1, h2)) = self.another_symmetry_pair(!pairs, cp, cq, (axis, a, o))
        {
            let (r, s) = (self.other_node(h1), self.other_node(h2));
            let line = |g: Id<GNode>| self.geometry(g).kind == GeometryKind::LINE;
            assert!(
                !(self.d_nodes[self.bonds[h1].d_node].kind == ConstraintKind::COINCIDENT
                    && line(r)
                    && line(s)
                    && self.coincident_to(r, a)
                    && self.coincident_to(s, o)),
                "the SYMMETRIC test of the symmetry pair of two concentric points (LABEL_113, 0xa7ac50, \
                 DCM2_sym_top_diamond) in DCM2_symmetry_diamonds comes with task B.4"
            );
        }
        DiamondStop::NoOtherPair
    }

    /// The tests of an angular P with a type that is not a PARALLEL or a PERPENDICULAR (decompiled lines 993 to 1114,
    /// from 0xa7ad8a): `true` if the rule goes to `LABEL_244`, the test of a SYMMETRIC of P and Q about X. Else the
    /// rule goes to `another_symmetry_pair` (`LABEL_111`). O(s) in the SYMMETRY bonds of P and Q.
    ///
    /// 1. P and Q parallel to X (`DCM2_g_node::parallel`, the class +148), or P and Q perpendicular to X, give `true`.
    /// 2. Else each bond of the active SYMMETRY stack of P (`store_all_active(40)`), from the top, with its axis Y
    ///    (slot 287) perpendicular to X and its star partner parallel to Q, gives `true`.
    /// 3. Else the same for the stack of Q, with a star partner parallel to P.
    ///
    /// The original also adds the equivalence paths of the nodes to the flagged d nodes
    /// (`stack_equivalence_path`) if `collect_constraint_loops(2)` of the system is set. The port does not need them
    /// before the stop of `LABEL_244`.
    fn angular_diamond(&self, p: Id<GNode>, q: Id<GNode>, axis: Id<GNode>) -> bool {
        let both = |test: fn(&Self, Id<GNode>, Id<GNode>) -> bool| test(self, p, axis) && test(self, q, axis);
        if both(Self::same_parallel_class) || both(Self::perpendicular) {
            return true;
        }
        let partner_found = |g: Id<GNode>, other: Id<GNode>| {
            let mut stack = Vec::new();
            self.store_active_bonds_of_kind(g, ConstraintKind::SYMMETRY, None, &mut stack);
            stack.iter().rev().any(|&h| {
                let y = self
                    .symmetry_axis(self.bonds[h].d_node)
                    .expect("a SYMMETRY d node has an axis (slot 287)");
                self.perpendicular(y, axis) && self.same_parallel_class(self.star_partner(h), other)
            })
        };
        partner_found(p, q) || partner_found(q, p)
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

    /// The static `sym_diamond_fixed_test(A, O, P, Q)` (0xa6ae80): `false` if the fixed sets of the four nodes show
    /// that P and Q cannot be symmetric about an axis that makes A and O symmetric. The rule goes on only with `true`.
    /// O(n + b) for the four fixed sets.
    ///
    /// 1. If A is a line (the type 1), the result is `true` before the function reads the other three nodes.
    /// 2. The fixed sets (`fixed_set(null, null)`, 0x5e6aa0) of A, O, P, and Q, in this sequence. If one is null, the
    ///    result is `true`.
    /// 3. If P is not a line: with the positions (slot 169) of the fixed sets of O, A, Q, and P (read in this sequence),
    ///    u = A − O, w = P − Q, and their unit vectors n1 and n2 (`D3U_vec2::normalised`). The result is `true` if
    ///    the angular resolution is more than |n1 * n2| (`comisd` with `ja`, the cross product) or the linear
    ///    resolution L is more than |w * n1| (`jbe` to the next test, thus a NaN goes on). Else it is `L > |u * n2|`
    ///    (`setnbe`).
    /// 4. If P is a line: with the positions a of A and o of O, the result is `true` if |a − o| is not more than L
    ///    (`jbe`, also a NaN). Else the axis is the temporary line through (a + o)·0.5 with the direction
    ///    `!D3U_normalise(a − o)`, which is (y, −x). The result is `DCM2_geometries_centre_symmetric(P, Q, axis, L,
    ///    A)` and `DCM2_geometries_angle_symmetric(P, Q, axis, A)` of the fixed sets, each called.
    fn sym_diamond_fixed_test(&self, [a, o, p, q]: [Id<GNode>; 4]) -> bool {
        if self.geometry(a).kind == GeometryKind::LINE {
            return true;
        }
        let sets = [a, o, p, q].map(|g| self.fixed_set_node(g, None));
        let [Some(fa), Some(fo), Some(fp), Some(fq)] = sets else {
            return true;
        };
        let globals = self.bond_globals();
        let view = globals.view;
        let (linear, angular) = (globals.linear, globals.angular);
        let position = |g: Id<GNode>| self.bond_geometry(g).value(&view);
        if self.geometry(p).kind != GeometryKind::LINE {
            let co = position(fo);
            let u = position(fa) - co;
            let cq = position(fq);
            let w = position(fp) - cq;
            let (n1, n2) = (u.normalised(), w.normalised());
            if angular > n1.cross(n2).abs() || linear > w.cross(n1).abs() {
                return true;
            }
            return linear > u.cross(n2).abs();
        }
        let (ca, co) = (position(fa), position(fo));
        let middle = (ca + co) * 0.5;
        if branch::jbe((ca - co).length(), linear) {
            return true;
        }
        let along = (ca - co).normalised();
        let axis = BondGeometry::new(
            GeometryKind::LINE,
            GeometryValue::Line {
                point: middle,
                direction: Vec2::new(along.y, -along.x),
            },
        );
        let (gp, gq) = (self.bond_geometry(fp), self.bond_geometry(fq));
        let centre = geometries_centre_symmetric(&gp, &gq, &axis, linear, &view);
        let angle = geometries_angle_symmetric(&gp, &gq, &axis, angular, globals.accuracy, &view);
        centre && angle
    }

    /// The static `another_symmetry_pair(h1, h2, a3, P, Q, X, A, O, flagged, null, null)` (0xa572a0): the bond h1 of P
    /// to R and the bond h2 of Q to S of the first pair with R and S symmetric about X, or `None`. `ends` is (X, A, O).
    /// O(b²) in the active bonds of P and Q, plus the symmetry tests.
    ///
    /// 1. The active bonds of P and of Q (`store_all_active`, 0x5e85d0). Each bond h1 of P from the top of its stack
    ///    goes on if its d node has the type 2, 4 to 7, or 0 with a class number, and if `a3` is `true` or the d node
    ///    is not an angle (slot 204, `angle(false)`). R must not be a spline (the type 5), and an identity class of R
    ///    more than 0 must not be the class of Q, A, or O.
    /// 2. Each bond h2 of Q from the top of its stack (the loop at 0xa57492): its d node must have the type of the d
    ///    node of h1 (and a class number for the type 0). If the class number of h1 is not 0, the two class numbers
    ///    must agree. An identity class of S more than 0 must not be the class of P, O, or A.
    /// 3. The first pair with `DCM2_g_node::symmetric(R, S, X)` ([`Self::g_symmetric`]) is the result.
    ///
    /// With a pair, the original also pushes the two d nodes onto `flagged` and adds the equivalence paths of the pair
    /// (0xa576b6 thru 0xa578a2). The port does not keep the flagged d nodes, because the caller stops at a pair. The
    /// last two arguments of the original are null in the calls of the port: they exclude two more identity classes.
    ///
    /// The measured path (`x2_comsol_mirror`, the four calls at the abort 2846): `a3` is `true`, and the only active
    /// bond of P goes to A. Thus the loop of the bonds of Q does not occur, and the result is null.
    pub(super) fn another_symmetry_pair(
        &self,
        a3: bool,
        p: Id<GNode>,
        q: Id<GNode>,
        (axis, a, o): (Id<GNode>, Id<GNode>, Id<GNode>),
    ) -> Option<(Id<Bond>, Id<Bond>)> {
        let (mut p_bonds, mut q_bonds) = (Vec::new(), Vec::new());
        self.store_active_bonds(p, None, &mut p_bonds);
        self.store_active_bonds(q, None, &mut q_bonds);
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        let excluded = |g: Id<GNode>, others: [Id<GNode>; 3]| {
            let c = class(g);
            c > 0 && others.into_iter().any(|x| class(x) == c)
        };
        p_bonds.iter().rev().find_map(|&h1| {
            let d1 = self.bonds[h1].d_node;
            if !self.diamond_type(d1) || (!a3 && self.slot_204_angle(d1)) {
                return None;
            }
            let r = self.other_node(h1);
            if self.geometry(r).kind == GeometryKind::SPLINE || excluded(r, [q, a, o]) {
                return None;
            }
            let number = self.class_number(d1);
            let h2 = q_bonds.iter().rev().copied().find(|&h2| {
                let d2 = self.bonds[h2].d_node;
                if self.d_nodes[d2].kind != self.d_nodes[d1].kind || !self.diamond_type(d2) {
                    return false;
                }
                if number != 0 && number != self.class_number(d2) {
                    return false;
                }
                let s = self.other_node(h2);
                !excluded(s, [p, o, a]) && self.g_symmetric(r, s, axis)
            })?;
            Some((h1, h2))
        })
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
        assert_eq!(s.another_symmetry_pair(true, g[3], g[4], (g[2], g[0], g[1])), None);
    }

    #[test]
    fn identical_partners_go_to_the_next_pair() {
        let (mut s, g, d3, _) = mirror();
        s.g_nodes[g[4]].identity_class = s.g_nodes[g[3]].identity_class;
        assert_eq!(
            sorted_stops(&s, d3),
            [DiamondStop::Type, DiamondStop::Identical, DiamondStop::NoOtherPair]
        );
    }

    #[test]
    fn a_partner_in_the_class_of_an_end_goes_to_the_next_pair() {
        let (mut s, g, d3, _) = mirror();
        // P in the class of O. `store_all_active` of an end does not push a bond to a node in the class of that end.
        s.g_nodes[g[3]].identity_class = s.g_nodes[g[1]].identity_class;
        let stops = s.symmetry_diamond_rules(d3);
        assert!(stops.contains(&DiamondStop::EndClass), "{stops:?}");
    }

    #[test]
    fn partners_of_two_geometry_types_go_to_the_next_pair() {
        let (mut s, g, d3, _) = mirror();
        s.geometry_mut(g[4]).kind = crate::model::kinds::GeometryKind::LINE;
        let stops = s.symmetry_diamond_rules(d3);
        assert!(stops.contains(&DiamondStop::GeometryType), "{stops:?}");
    }

    #[test]
    fn a_partner_on_the_axis_goes_to_the_next_pair() {
        let (mut s, g, d3, _) = mirror();
        s.app.dimensions.insert(14, (DType::Coincident, 0.0));
        let c = s.add_d(AppPtr::from_addr(14), g[4], g[2]).expect("a COINCIDENT");
        s.activate(c);
        let stops = s.symmetry_diamond_rules(d3);
        assert!(stops.contains(&DiamondStop::Symmetric), "{stops:?}");
    }

    /// The angular tests read the parallel classes (+148) of P, Q, and X, and the SYMMETRY bonds of P and Q.
    #[test]
    fn an_angular_diamond_goes_to_the_symmetric_test_with_two_parallels_of_the_axis() {
        let (mut s, g, ..) = mirror();
        assert!(!s.angular_diamond(g[3], g[4], g[2]), "no parallel class");
        for (&x, class) in g[2..5].iter().zip([5, 5, 5]) {
            s.g_nodes[x].classes[0] = class;
        }
        assert!(s.angular_diamond(g[3], g[4], g[2]));
        for (&x, class) in g[2..5].iter().zip([5, -5, -5]) {
            s.g_nodes[x].classes[0] = class;
        }
        assert!(s.angular_diamond(g[3], g[4], g[2]), "two perpendiculars of the axis");
        s.g_nodes[g[4]].classes[0] = 6;
        assert!(!s.angular_diamond(g[3], g[4], g[2]));
    }

    /// The lines A and O of `mirror` are symmetric about the line X. For the diamond (O, Q) about a line Z
    /// perpendicular to X, the walk of the SYMMETRY bonds of O finds the star partner A, which is parallel to Q.
    #[test]
    fn an_angular_diamond_finds_a_symmetry_bond_about_a_perpendicular_axis() {
        let (mut s, g, ..) = mirror();
        s.app.shapes.insert(9, Shape::Line([0.0, 0.0], [0.0, 1.0]));
        let z = s.add_g(AppPtr::from_addr(9)).unwrap();
        s.g_nodes[g[0]].classes[0] = 8;
        s.g_nodes[g[4]].classes[0] = 8;
        assert!(!s.angular_diamond(g[1], g[4], z), "Z is not perpendicular to X");
        s.g_nodes[g[2]].classes[0] = 7;
        s.g_nodes[z].classes[0] = -7;
        assert!(s.angular_diamond(g[1], g[4], z));
    }

    /// A COINCIDENT is not an angle (slot 204), thus `a3` false keeps it.
    #[test]
    fn another_symmetry_pair_of_parallels_keeps_a_coincident() {
        let (s, g, ..) = mirror();
        assert_eq!(s.another_symmetry_pair(false, g[3], g[4], (g[2], g[0], g[1])), None);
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

    /// Four fixed points: A = (0, 1), O = (0, −1), P = (1, 1), and Q. A Q at (2, −1) is not symmetric to P about an
    /// axis of A and O, and a Q at (1, −1) is parallel to P.
    #[test]
    fn the_fixed_test_of_four_fixed_points_compares_the_directions() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        let points = [[0.0, 1.0], [0.0, -1.0], [1.0, 1.0], [2.0, -1.0], [1.0, -1.0]];
        for (a, p) in (1..).zip(points) {
            s.app.shapes.insert(a, Shape::Point(p));
        }
        let g: Vec<_> = (1..=5).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        assert!(s.sym_diamond_fixed_test([g[0], g[1], g[2], g[3]]), "no fixed set");
        for &x in &g {
            s.fix(x);
        }
        assert!(!s.sym_diamond_fixed_test([g[0], g[1], g[2], g[3]]));
        assert!(s.sym_diamond_fixed_test([g[0], g[1], g[2], g[4]]));
    }

    /// Two fixed points A = (0, 1) and O = (0, −1), and two fixed lines P and Q: the axis is the x axis. The lines
    /// y = 1 and y = −1 are symmetric about it, and the lines y = 1 and y = −2 are not.
    #[test]
    fn the_fixed_test_of_two_lines_uses_the_axis_between_the_two_ends() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        let shapes = [
            Shape::Point([0.0, 1.0]),
            Shape::Point([0.0, -1.0]),
            Shape::Line([0.0, 1.0], [1.0, 0.0]),
            Shape::Line([0.0, -1.0], [1.0, 0.0]),
            Shape::Line([0.0, -2.0], [1.0, 0.0]),
        ];
        for (a, shape) in (1..).zip(shapes) {
            s.app.shapes.insert(a, shape);
        }
        let g: Vec<_> = (1..=5).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        for &x in &g {
            s.fix(x);
        }
        assert!(s.sym_diamond_fixed_test([g[0], g[1], g[2], g[3]]));
        assert!(!s.sym_diamond_fixed_test([g[0], g[1], g[2], g[4]]));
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
    #[should_panic(expected = "the SYMMETRIC test of another symmetry pair (LABEL_113")]
    fn a_symmetric_pair_of_the_partners_stops_at_the_symmetric_test() {
        let (mut s, g, d3, _) = mirror();
        // The lines 7 and 8, symmetric about X, with a COINCIDENT to P and to the first Q: `another_symmetry_pair`
        // finds the pair (7, 8).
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
        s.symmetry_diamond_rules(d3);
    }
}
