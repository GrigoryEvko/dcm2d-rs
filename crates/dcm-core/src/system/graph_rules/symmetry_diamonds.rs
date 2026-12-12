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

use super::sym_top_diamond::{SixEquivalences, sym_top_diamond, sym_top_diamond_six};
use crate::branch;
use crate::construct::bond::BondData;
use crate::construct::geometry::BondGeometry;
use crate::measure::dimension_points::dm_circle_radius;
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::system::failure::FlaggedNodes;
use crate::system::nodes::{Bond, DNode, FixedState, GNode};
use crate::system::rigid_star::{geometries_angle_symmetric, geometries_centre_symmetric, gm_reflect};
use crate::system::type_classes::GComp;
use crate::system::{Partition, System};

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
    /// The two d nodes have the bit 0x20 of +296, the two p nodes are fixed, and their parameter values are not equal
    /// (0xa7a77f, the jump to the next pair, 0xa79a53)
    Parameter,
    /// Two internal equal dimensions of four circles with radii that do not agree (0xa7ab9d, the jump to the next
    /// pair, 0xa79a53)
    Radius,
    /// `sym_diamond_fixed_test` of the top of the diamond (R, S, P, Q) gives 0 (`LABEL_113`, then `LABEL_199`)
    TopFixedTest,
    /// `DCM2_sym_top_diamond` gives 0, or the radii of two circles R and S do not agree (`LABEL_199`)
    TopDiamond,
    /// The second level finds a pair with more rows than the freedoms that stay (`LABEL_300`): the next bond of A
    FewerRows,
    /// `allowed_implication(P, Q, X, SYMMETRIC)` gives 0 (`LABEL_123` or `LABEL_300`): the next bond of A
    NotAllowed,
    /// The rule made the SYMMETRIC of P and Q about X: the next bond of A
    Made,
}

impl DiamondStop {
    /// `true` if the walk goes to the next bond of A (`LABEL_26`), and `false` for the next bond of O (`LABEL_73`).
    fn next_a_bond(self) -> bool {
        matches!(self, Self::Made | Self::NotAllowed | Self::FewerRows)
    }
}

/// The top of a diamond in `LABEL_113` of `DCM2_symmetry_diamonds`: the nodes R and S (v199 and v177), the freedoms
/// that stay (v168), the PARALLEL or PERPENDICULAR byte of the pair (v162), and the source of the bond data v221 and
/// v222.
#[derive(Clone, Copy, Debug)]
struct DiamondTop {
    /// R, the partner of P (v199), or the axis for an angular diamond
    r: Id<GNode>,
    /// S, the partner of Q (v177), or the axis for an angular diamond
    s: Id<GNode>,
    /// v168: the freedoms v167 minus the rows of the d node of the pair (1 for an angular diamond)
    left: i32,
    /// v162: the d node of the pair is a PARALLEL or a PERPENDICULAR. For an angular diamond, the result of the
    /// first fixed test (1). After the concentric points, the result of the first search (0).
    angle_pair: bool,
    /// The bonds of P to R and of Q to S, or `None` for an angular diamond: then v221 and v222 load the geometries of P
    /// and Q, with the axis as the partner
    bonds: Option<(Id<Bond>, Id<Bond>)>,
}

/// `true` for a circle (the types 2 and 12).
fn is_circle(kind: GeometryKind) -> bool {
    matches!(kind.0, 2 | 12)
}

/// `DCM2_flagged_nodes_base::push`: the d node goes onto the flagged d nodes if it is not there. O(n).
fn push_flagged(flagged: &mut Vec<Id<DNode>>, d: Id<DNode>) {
    if !flagged.contains(&d) {
        flagged.push(d);
    }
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
    /// (`offset_node`, 0x2813e0) gives null. Then each bond of O makes a pair ([`Self::symmetry_diamond`]). After a
    /// pair that ends at `LABEL_26` (a new SYMMETRIC, or a pair that cannot make one), the walk goes to the next bond of
    /// A. The stacks do not get the new d nodes.
    ///
    /// The first result is the number of new SYMMETRIC d nodes (v201). The third star d node (+544) of each new
    /// SYMMETRIC goes onto `stack`, the stack of the star d nodes of [`Self::symmetry_diamond_tests`].
    ///
    /// # Panics
    ///
    /// As [`Self::guard_symmetry_tangent`] and [`Self::symmetry_diamond`].
    pub(crate) fn symmetry_diamond_rules(
        &mut self,
        p: Id<Partition>,
        d: Id<DNode>,
        stack: &mut Vec<Id<DNode>>,
    ) -> (u32, Vec<DiamondStop>) {
        self.guard_symmetry_tangent(d);
        let ends = self.symmetry_star_nodes(d);
        let (mut a_bonds, mut o_bonds) = (Vec::new(), Vec::new());
        self.store_active_bonds(ends.0, None, &mut a_bonds);
        self.store_active_bonds(ends.1, None, &mut o_bonds);
        let mut stops = Vec::new();
        let mut made = 0;
        for &ha in a_bonds.iter().rev() {
            if !self.diamond_type(self.bonds[ha].d_node) {
                continue;
            }
            for &ho in o_bonds.iter().rev() {
                let stop = self.symmetry_diamond(p, d, [ha, ho], ends, stack);
                stops.push(stop);
                made += u32::from(stop == DiamondStop::Made);
                if stop.next_a_bond() {
                    break;
                }
            }
        }
        (made, stops)
    }

    /// `true` for a d node of the types of the diamond rule: 2, 4 to 7, and 0 with a class number. O(1).
    ///
    /// `DCM2_pattern_diamonds` (0x7e2030) and `another_pattern_pair` (0x7cc960) have the same test with the table
    /// `CSWTCH_4636` (0xba2b60, the bytes 1 0 1 1 1 1 for the types 2 to 7).
    pub(crate) fn diamond_type(&self, d: Id<DNode>) -> bool {
        let kind = self.d_nodes[d].kind.0;
        kind == 2 || (4..=7).contains(&kind) || (kind == 0 && self.class_number(d) != 0)
    }

    /// The p node test of `DCM2_symmetry_diamonds` (0xa7a6cd thru 0xa7a77f) for the bond `ha` of A and the bond `ho`
    /// of O, whose d nodes both have the bit 0x20 of +296. `false` sends the walk to the next pair (0xa79a53). O(n) in
    /// the p nodes of the two ends.
    ///
    /// P1 is `DCM2_g_node::parameter_node(ha)` of A and P2 the same of O (`parameter_node_of_bond`). With no P1 or
    /// P2, or with a p node that is not fixed (+248 is not 0), the result is `true`. Else slot 85 of A
    /// (`parameter_values_equal`) of `DCM2_p_node::parameter_value` of P1 and of P2 gives the result.
    ///
    /// # Panics
    ///
    /// As [`Self::parameter_values_equal`] and [`Self::p_node_parameter_value`].
    fn diamond_same_parameter(&self, ha: Id<Bond>, ho: Id<Bond>) -> bool {
        let fixed_p_node = |h: Id<Bond>| {
            self.parameter_node_of_bond(self.bonds[h].g_node, h)
                .filter(|&p| self.p_nodes.nodes[p].fixed == FixedState::FIXED)
        };
        let Some(p1) = fixed_p_node(ha) else {
            return true;
        };
        let Some(p2) = fixed_p_node(ho) else {
            return true;
        };
        let t1 = self.p_node_parameter_value(p1);
        let t2 = self.p_node_parameter_value(p2);
        self.parameter_values_equal(self.bonds[ha].g_node, t1, t2)
    }

    /// The tests of the diamond rule of `DCM2_symmetry_diamonds` (0xa79340, decompiled lines 651 to 1437) for the
    /// bond `ha` of A to P and the bond `ho` of O to Q. `ends` is (A, O, X). O(n + b) in the walks of the tests.
    ///
    /// 1. The d node of `ho` must have the type of the d node of `ha` (and a class number for the type 0). If the
    ///    class number of the first d node is not 0, the two class numbers must agree, else the next pair (task
    ///    C.1gt: an equal distance pair of the MIDPOINT of `imply_midpoints_from_equal_distances`, CAD seed 24218).
    /// 2. If the two d nodes have the bit 0x20 of +296, [`Self::diamond_same_parameter`] must give `true`, else the
    ///    next pair.
    /// 3. Slot 12 of the node data of Q (`offset_node`) gives null. P and Q must have the same geometry type, else the
    ///    loop goes to the next bond of O (`LABEL_73`).
    /// 4. The identity classes: if Q has a class more than 0 and P has the same class, the pair stops (`LABEL_73`).
    ///    Else [`Self::diamond_identical`] `true` also goes to the next bond of O.
    /// 5. `DCM2_g_node::symmetric(P, Q, X)`, then slot 261 of P and of Q (`self_symmetric(X, true, null)`): a `true`
    ///    result stops the pair. Then `sym_diamond_fixed_test` must give 1. The t node of `ho` is null, as the t node
    ///    of `ha`.
    /// 6. The count v167 is the freedoms of P (`DCM2_gm_degrees_of_freedom`, 0x5bf290), minus the rows of the first
    ///    d node (slot 64), minus 1, plus 1 if `equal_radius(P, Q, false)` (0x48d110) gives 0.
    /// 7. If the two d nodes have an internal equal dimension (d +288, `an_internal_equal_dimension`), A, O, P, and Q
    ///    are circles (the type 2 or 12), A is concentric to P, and O to Q (0xa7a9fa): the radius of each d node is
    ///    `DCM2_dm_circle_radius(root(1), order, 0.0, 10.0, 1.0)` (0x38c020), with `order` true if the first bond of
    ///    the d node is the pair of its bond at A or O. If |r1 − r2| is more than L (`comisd` with `jbe` at 0xa7ab97),
    ///    the next pair.
    /// 8. Only for a COINCIDENT (0xa7ab9e): if P and Q have a concentric point (`concentric_point(false)`, 0x5ffc30),
    ///    v176 is `true` if the two points are not symmetric about X (`symmetric_with`, 0xade860).
    /// 9. For an angular P (`an_angular_geometry(false)`) with a type that is not a PARALLEL or a PERPENDICULAR: the
    ///    tests of [`Self::angular_diamond`].
    /// 10. `another_symmetry_pair(P, Q)` (0xa79f8d, [`Self::another_symmetry_pair`]) with the types that are not
    ///     angles for a PARALLEL or a PERPENDICULAR. A pair (h1 of P to R, h2 of Q to S) goes to `LABEL_113` with
    ///     v168 = v167 minus the rows of the d node of h1. With no pair and v176: the same search on the concentric
    ///     points of P and Q (0xa7ac0f). Its pair goes to `LABEL_113` only for two COINCIDENT lines R and S with R
    ///     coincident to A and S coincident to O. Else the pair stops (`LABEL_199`).
    /// 11. `LABEL_244` (an angular diamond, [`Self::angular_diamond`]): v168 = v167 − 1, R and S are the axis, and
    ///     the bond data v221 and v222 load the geometries of P and Q with the axis as the partner.
    /// 12. `LABEL_113`: refer to [`Self::symmetry_diamond_top`].
    ///
    /// With v167 = 0 (0xa7b76b), [`Self::make_diamond_symmetric`] follows step 6 directly. Its constraint loop has the
    /// star d node `d`, the d node of `ha`, and with `collect_constraint_loops(2)` the d node of `ho`.
    ///
    /// The flagged d nodes v214 (a `DCM2_flagged_nodes`) start after step 7 with `d`, the d node of `ha`, and the d node
    /// of `ho`. The searches of steps 10 and 11 add to them ([`Self::pair_flagged`], [`Self::angular_diamond_paths`]),
    /// and the constraint loop of a new SYMMETRIC gets them.
    ///
    /// Measured with `gdb` (the return of each call of the original) in the CAD models 8276, 14072, 15518, 19850, 22430,
    /// 33297, 35136, and 35302: each pair of `another_symmetry_pair` goes to `DCM2_sym_top_diamond` (0xae9cc0) with
    /// v168 = 0, and each true result makes the SYMMETRIC. In 22430, two results are false. In the CAD model 11569, an
    /// angular diamond (`LABEL_244`) gets v168 = 0, and `DCM2_sym_top_diamond` gives 1.
    ///
    /// # Panics
    ///
    /// As the tests, [`Self::diamond_same_parameter`], [`Self::another_symmetry_pair`], and
    /// [`Self::symmetry_diamond_top`].
    fn symmetry_diamond(
        &mut self,
        part: Id<Partition>,
        d: Id<DNode>,
        [ha, ho]: [Id<Bond>; 2],
        (a, o, axis): (Id<GNode>, Id<GNode>, Id<GNode>),
        stack: &mut Vec<Id<DNode>>,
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
        if self.d_nodes[da].flags & self.d_nodes[dq].flags & PARAMETER_FLAG != 0 && !self.diamond_same_parameter(ha, ho)
        {
            return DiamondStop::Parameter;
        }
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
        if left == 0 {
            let mut members = vec![d, da];
            if self.collect_constraint_loops(part, 2) {
                members.push(dq);
            }
            return self.make_diamond_symmetric(part, [p, q, axis], stack, members);
        }
        if self.d_nodes[da].equal.is_some()
            && self.d_nodes[dq].equal.is_some()
            && [a, o, p, q].iter().all(|&g| is_circle(self.geometry(g).kind))
            && self.concentric(a, p)
            && self.concentric(o, q)
        {
            let radius = |x: Id<DNode>, h: Id<Bond>| {
                let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
                let order = self.d_nodes[x].bonds[0] == pair;
                dm_circle_radius(self.d_nodes[x].circle_roots[1], order, 0.0, 10.0, 1.0)
            };
            let (r1, r2) = (radius(da, ha), radius(dq, ho));
            if !branch::jbe((r1 - r2).abs(), self.globals.resolutions.linear) {
                return DiamondStop::Radius;
            }
        }
        let mut concentric = None;
        if kind == ConstraintKind::COINCIDENT
            && let Some(cp) = self.concentric_point(p, false)
            && let Some(cq) = self.concentric_point(q, false)
            && !self.symmetric_with(cp, cq, axis)
        {
            concentric = Some((cp, cq));
        }
        let mut flagged = Vec::new();
        for x in [d, da, dq] {
            push_flagged(&mut flagged, x);
        }
        let pairs = matches!(kind.0, 4 | 5);
        let top = if !pairs && self.an_angular_geometry(p) && self.angular_diamond(p, q, axis) {
            if self.collect_constraint_loops(part, 2) {
                for (from, to, comp) in self.angular_diamond_paths(p, q, axis) {
                    for x in self.equivalence_path(from, to, comp) {
                        push_flagged(&mut flagged, x);
                    }
                }
            }
            DiamondTop {
                r: axis,
                s: axis,
                left: left - 1,
                angle_pair: true,
                bonds: None,
            }
        } else if let Some((h1, h2)) = self.another_symmetry_pair(!pairs, p, q, (axis, a, o), [None, None]) {
            self.pair_flagged(part, [p, q, axis], [h1, h2], &mut flagged);
            let d1 = self.bonds[h1].d_node;
            DiamondTop {
                r: self.other_node(h1),
                s: self.other_node(h2),
                left: left - self.d_rows(d1),
                angle_pair: matches!(self.d_nodes[d1].kind.0, 4 | 5),
                bonds: Some((h1, h2)),
            }
        } else {
            let Some((cp, cq)) = concentric else {
                return DiamondStop::NoOtherPair;
            };
            let Some((h1, h2)) = self.another_symmetry_pair(!pairs, cp, cq, (axis, a, o), [None, None]) else {
                return DiamondStop::NoOtherPair;
            };
            let (r, s) = (self.other_node(h1), self.other_node(h2));
            let d1 = self.bonds[h1].d_node;
            let line = |g: Id<GNode>| self.geometry(g).kind == GeometryKind::LINE;
            if !(self.d_nodes[d1].kind == ConstraintKind::COINCIDENT
                && line(r)
                && line(s)
                && self.coincident_to(r, a)
                && self.coincident_to(s, o))
            {
                return DiamondStop::NoOtherPair;
            }
            // The search on the concentric points pushed the pair, then the two paths with the component 512.
            self.pair_flagged(part, [cp, cq, axis], [h1, h2], &mut flagged);
            let ca = self
                .concentric_point(a, false)
                .expect("the end A of a COINCIDENT line diamond has a concentric point (0xa7ac9d)");
            for (from, to) in [(cp, p), (ca, a)] {
                for x in self.equivalence_path(from, to, GComp::POSITION) {
                    push_flagged(&mut flagged, x);
                }
            }
            DiamondTop {
                r,
                s,
                left: left - self.d_rows(d1),
                angle_pair: false,
                bonds: Some((h1, h2)),
            }
        };
        self.symmetry_diamond_top(part, [ha, ho], [a, o, p, q, axis], top, pairs, stack, flagged)
    }

    /// The pushes of the static `another_symmetry_pair` (0xa572a0, decompiled lines 133 to 186) onto the flagged d nodes
    /// after it finds the pair `[h1, h2]` of P to R and of Q to S. `nodes` is (P, Q, X). O(n + b) in the paths.
    ///
    /// 1. The d nodes of h1 and of h2.
    /// 2. If R is not S and the two have one identity class (more than 0): the path from R to S with the component of
    ///    the pair of h1 (`applies_to`, 0x61eab0, [`Self::equivalence_path`]).
    /// 3. With `collect_constraint_loops(1)`: the paths from P to the node of h1 (`applies_to(h1)`) and from Q to the
    ///    node of h2 (`applies_to(h2)`). Then the SYMMETRY bond v40 that `DCM2_g_node::symmetric(R, S, X)` (0xaded20)
    ///    found: the third star d node (+544) of its star, the path from R to the node of v40, and the path from S to
    ///    the star partner, each with the component of step 2.
    ///
    /// # Panics
    ///
    /// For R and S in one identity class with `collect_constraint_loops(1)`: `DCM2_g_node::self_symmetry_bonds`
    /// (0xadeac0) comes with task B.4.
    fn pair_flagged(
        &self,
        part: Id<Partition>,
        [p, q, axis]: [Id<GNode>; 3],
        [h1, h2]: [Id<Bond>; 2],
        flagged: &mut Vec<Id<DNode>>,
    ) {
        push_flagged(flagged, self.bonds[h1].d_node);
        push_flagged(flagged, self.bonds[h2].d_node);
        let (r, s) = (self.other_node(h1), self.other_node(h2));
        let pair = self.bonds[h1]
            .pair
            .expect("a bond of a d node has the other bond (+64)");
        let comp = self.applies_to(pair);
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        let one_class = class(r) > 0 && class(r) == class(s);
        if r != s && one_class {
            for x in self.equivalence_path(r, s, comp) {
                push_flagged(flagged, x);
            }
        }
        if !self.collect_constraint_loops(part, 1) {
            return;
        }
        for (g, h) in [(p, h1), (q, h2)] {
            for x in self.equivalence_path(g, self.bonds[h].g_node, self.applies_to(h)) {
                push_flagged(flagged, x);
            }
        }
        assert!(
            !one_class,
            "DCM2_g_node::self_symmetry_bonds (0xadeac0) of the pair of a symmetry diamond comes with task B.4"
        );
        let mut stack = Vec::new();
        self.store_all_bonds_of_kind(r, ConstraintKind::SYMMETRY, None, &mut stack);
        let bond = stack.iter().rev().copied().find(|&h| {
            let partner = class(self.star_partner(h));
            let d_axis = self
                .symmetry_axis(self.bonds[h].d_node)
                .expect("a SYMMETRY d node has an axis (slot 287)");
            partner > 0 && partner == class(s) && class(d_axis) > 0 && class(d_axis) == class(axis)
        });
        let bond = bond.expect("DCM2_g_node::symmetric found the pair with a SYMMETRY bond");
        let star = self
            .symmetry_star_of_d(self.bonds[bond].d_node)
            .expect("a SYMMETRY d node is a star d node of a symmetry star");
        push_flagged(flagged, self.star_d_nodes(star)[2]);
        for (from, to) in [(r, self.bonds[bond].g_node), (s, self.star_partner(bond))] {
            for x in self.equivalence_path(from, to, comp) {
                push_flagged(flagged, x);
            }
        }
    }

    /// `LABEL_113` of `DCM2_symmetry_diamonds` (0xa79340, decompiled lines 1123 to 1423) for the diamond of the bonds
    /// `ends` (A to P and O to Q) and its top `top`. `nodes` is (A, O, P, Q, X), and `pairs` tells that the d nodes of
    /// the two ends are PARALLEL or PERPENDICULAR (the byte `i`). O(n + b) in the walks, plus the new d node.
    ///
    /// 1. `sym_diamond_fixed_test(R, S, P, Q)` must give 1.
    /// 2. With v168 = 0: the dimension data of `constrained_to(A, R, false)` or else of `constrained_to(O, S, false)`
    ///    (0x5e7860), and `equivalent(A, R)` or `equivalent(O, S)`, go to `DCM2_sym_top_diamond(b1, b2, b3, b4, X)`
    ///    (0xae9cc0, [`sym_top_diamond`]) with the bond data of the four bonds (`DCM2_collect_bond_data`). Then, for
    ///    two circles A and O and R and S in one identity class (more than 0): an ellipse R stops (task B.3), and a
    ///    circle R needs |reflection(P) − Q| (`DCM2_gm_reflect` in X) to be not more than |A − O| + L. Then
    ///    [`Self::make_diamond_symmetric`].
    /// 3. With v168 more than 0: a second pair (h3 of P to R′, h4 of Q to S′) of `another_symmetry_pair` that also
    ///    excludes the classes of R and S. With the rows of the d node of h3 equal to v168, the test with six bonds
    ///    (0xaea1a0, [`sym_top_diamond_six`]) and then [`Self::make_diamond_symmetric`]. More rows give
    ///    [`DiamondStop::FewerRows`]. Fewer rows go to `implied_symmetric_ellipses` (0xa488c0), which needs an active
    ///    SYMMETRY bond of P or Q to an ellipse.
    ///
    /// # Panics
    ///
    /// For an ellipse R in step 2 and for the ellipses of step 3 (task B.3), and as
    /// [`Self::make_diamond_symmetric`].
    ///
    /// The constraint loop of step 2 has the flagged d nodes, and with `collect_constraint_loops(2)` the paths from A
    /// to the node of `ha` and from O to the node of `ho` (`add_path`, each with the component of its bond). The loop
    /// of step 3 has the flagged d nodes, with the pushes of the second search.
    #[expect(
        clippy::too_many_arguments,
        reason = "the state of LABEL_113 of the original: the two bonds, the five nodes, the top, the flags, the stack, and \
                  the flagged d nodes"
    )]
    fn symmetry_diamond_top(
        &mut self,
        part: Id<Partition>,
        [ha, ho]: [Id<Bond>; 2],
        [a, o, p, q, axis]: [Id<GNode>; 5],
        top: DiamondTop,
        pairs: bool,
        stack: &mut Vec<Id<DNode>>,
        mut flagged: Vec<Id<DNode>>,
    ) -> DiamondStop {
        let (r, s) = (top.r, top.s);
        if !self.sym_diamond_fixed_test([r, s, p, q]) {
            return DiamondStop::TopFixedTest;
        }
        if top.left == 0 {
            let data = self
                .constrained_to_first(a, r)
                .or_else(|| self.constrained_to_first(o, s))
                .map(|d| self.d_nodes[d].data.kind);
            let equivalent = self.equivalent(a, r) || self.equivalent(o, s);
            let agrees = {
                let [b1, b2, b3, b4] = self.diamond_bonds([ha, ho], top.bonds, [p, q, axis]);
                let x = self.bond_geometry(axis);
                sym_top_diamond([&b1, &b2, &b3, &b4], &x, equivalent, data)
            };
            if !agrees || !self.diamond_radii_agree([a, o, p, q, axis], r, s) {
                return DiamondStop::TopDiamond;
            }
            if self.collect_constraint_loops(part, 2) {
                for (g, h) in [(a, ha), (o, ho)] {
                    for x in self.equivalence_path(g, self.bonds[h].g_node, self.applies_to(h)) {
                        push_flagged(&mut flagged, x);
                    }
                }
            }
            return self.make_diamond_symmetric(part, [p, q, axis], stack, flagged);
        }
        let Some((h3, h4)) =
            self.another_symmetry_pair(!(pairs || top.angle_pair), p, q, (axis, a, o), [Some(r), Some(s)])
        else {
            return DiamondStop::NoOtherPair;
        };
        self.pair_flagged(part, [p, q, axis], [h3, h4], &mut flagged);
        let (r2, s2) = (self.other_node(h3), self.other_node(h4));
        let rows = self.d_rows(self.bonds[h3].d_node);
        if top.left == rows {
            let eq = SixEquivalences {
                first_to_second: self.equivalent(r, r2) || self.equivalent(s, s2),
                ends_to_second: self.equivalent(a, r2) || self.equivalent(o, s2),
                ends_to_first: self.equivalent(a, r) || self.equivalent(o, s),
            };
            let agrees = {
                let [b1, b2, b3, b4] = self.diamond_bonds([ha, ho], top.bonds, [p, q, axis]);
                let b5 = self.load_into_bond(h3, false).0;
                let b6 = self.load_into_bond(h4, false).0;
                let x = self.bond_geometry(axis);
                sym_top_diamond_six([&b1, &b2, &b3, &b4, &b5, &b6], &x, eq)
            };
            if !agrees {
                return DiamondStop::TopDiamond;
            }
            return self.make_diamond_symmetric(part, [p, q, axis], stack, flagged);
        }
        if top.left - rows < 0 {
            return DiamondStop::FewerRows;
        }
        let ellipse_symmetry = |g: Id<GNode>| {
            let mut bonds = Vec::new();
            self.store_active_bonds_of_kind(g, ConstraintKind::SYMMETRY, None, &mut bonds);
            bonds
                .iter()
                .any(|&h| self.geometry(self.star_partner(h)).kind == GeometryKind::ELLIPSE)
        };
        assert!(
            !ellipse_symmetry(p) && !ellipse_symmetry(q),
            "implied_symmetric_ellipses (0xa488c0) of a symmetry diamond comes with task B.3"
        );
        DiamondStop::NoOtherPair
    }

    /// The bond data v219 thru v222 of `DCM2_symmetry_diamonds` (0xa79340): `DCM2_collect_bond_data` (0x61e030, slot
    /// 326 with no value) of the pairs (+64) of the bonds of A and O, which are the bonds of P to A and of Q to O.
    /// Then of the two bonds of P and Q of the top. With no bonds of the top (an angular diamond, `LABEL_244`), an
    /// empty bond data loads the geometry of P (or Q) as the geometry that moves (`load_geom(g, false)`, 0x2be640) and
    /// the axis as the partner (`load_geom_f`, 0x2be8d0). `nodes` is (P, Q, X). O(1).
    fn diamond_bonds(
        &self,
        [ha, ho]: [Id<Bond>; 2],
        top: Option<(Id<Bond>, Id<Bond>)>,
        [p, q, axis]: [Id<GNode>; 3],
    ) -> [BondData<'_>; 4] {
        let pair = |h: Id<Bond>| self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
        let b1 = self.load_into_bond(pair(ha), false).0;
        let b2 = self.load_into_bond(pair(ho), false).0;
        let (b3, b4) = match top {
            Some((h1, h2)) => (self.load_into_bond(h1, false).0, self.load_into_bond(h2, false).0),
            None => {
                let globals = self.bond_globals();
                let load = |g: Id<GNode>| {
                    let mut b = BondData::new(None, None, None, false, 0.0, None, globals);
                    b.load_geom(self.bond_geometry(g), false);
                    b.load_geom_f(self.bond_geometry(axis));
                    b
                };
                (load(p), load(q))
            }
        };
        [b1, b2, b3, b4]
    }

    /// The radius test after `DCM2_sym_top_diamond` in `LABEL_113` (decompiled lines 1145 to 1150 and 1274 to 1289):
    /// `true` if the rule goes on to the SYMMETRIC (`LABEL_122`). `nodes` is (A, O, P, Q, X). O(1).
    ///
    /// The test runs only for two circles A and O (the types 2 and 12) with R and S in one identity class (more than
    /// 0). Then a circle R (the types 2 and 12) needs |reflection of P in X − Q| to be not more than |A − O| + L, with the
    /// values of slot 169. An R of another type gives `true`.
    ///
    /// # Panics
    ///
    /// For an ellipse R: `ellipse_parameter` and `DCM2_ellipse_turning_point` come with task B.3.
    fn diamond_radii_agree(&self, [a, o, p, q, axis]: [Id<GNode>; 5], r: Id<GNode>, s: Id<GNode>) -> bool {
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        let circles = is_circle(self.geometry(a).kind) && is_circle(self.geometry(o).kind);
        if !circles || class(s) <= 0 || class(s) != class(r) {
            return true;
        }
        assert!(
            self.geometry(r).kind != GeometryKind::ELLIPSE,
            "the ellipse test of a symmetry diamond (ellipse_parameter, 0xa7b4c6) comes with task B.3"
        );
        if !is_circle(self.geometry(r).kind) {
            return true;
        }
        let globals = self.bond_globals();
        let view = globals.view;
        let value = |g: Id<GNode>| self.bond_geometry(g).value(&view);
        let ends = (value(a) - value(o)).length();
        let reflected = gm_reflect(value(p), &self.bond_geometry(axis), &view);
        (reflected - value(q)).length() <= ends + globals.linear
    }

    /// `DCM2_g_node::constrained_to(other, false)` (0x5e7860) with the flag clear: the d node of the first active bond
    /// from a node of the resolvable set of `a` (from the top of the stack) to a node of the set of `b`, or `None`.
    /// The search through the set of `b` does not occur. O((n + b) log n).
    fn constrained_to_first(&self, a: Id<GNode>, b: Id<GNode>) -> Option<Id<DNode>> {
        let set_a = self.resolvable_set(a);
        let in_b: FlaggedNodes = self.resolvable_set(b).into_iter().collect();
        self.bond_into(&set_a, &in_b)
    }

    /// The SYMMETRIC of P and Q about X (`LABEL_122` of `DCM2_symmetry_diamonds`, and the step at 0xa7b76b): if
    /// `allowed_implication(P, Q, X, SYMMETRIC)` ([`Self::allowed_implication_about`]) gives 1,
    /// `make_constraint(P, Q, SYMMETRIC, system_dimension_list, X, true, null, true, NOT_SPECIFIED, 3, false)`
    /// (0x5f0ff0, [`Self::make_symmetric_constraint`]). The count v201 increases, and the third star d node of the new
    /// star (+544) goes onto `stack`. O(1) plus the new star.
    ///
    /// If `collect_constraint_loops(0)` is true, a `DCM2_constraint_loop` ("symmetry_diamond") gets `members` and then
    /// the new d node (`add_implied`). The port keeps it in
    /// [`super::super::plan::PlanState::symmetry_star_loops`].
    ///
    /// # Panics
    ///
    /// As [`Self::make_symmetric_constraint`].
    fn make_diamond_symmetric(
        &mut self,
        part: Id<Partition>,
        [p, q, axis]: [Id<GNode>; 3],
        stack: &mut Vec<Id<DNode>>,
        mut members: Vec<Id<DNode>>,
    ) -> DiamondStop {
        if !self.allowed_implication_about(p, q, axis, ConstraintKind::SYMMETRIC) {
            return DiamondStop::NotAllowed;
        }
        let list = self.partitions[part].system_dimensions;
        let new = self.make_symmetric_constraint(p, q, axis, list);
        if self.collect_constraint_loops(part, 0) {
            members.push(new);
            self.partitions[part].plan.symmetry_star_loops.push(members);
        }
        let star = self.d_nodes[new]
            .star
            .expect("the activate of a SYMMETRIC d node makes its star");
        stack.push(self.star_d_nodes(star)[2]);
        DiamondStop::Made
    }

    /// The paths of an angular diamond that go onto the flagged d nodes with `collect_constraint_loops(2)` (decompiled
    /// lines 1001 to 1110): the same tests as [`Self::angular_diamond`], with the paths (`stack_equivalence_path`) of
    /// each case, each with the component 1 (a direction). O(s) in the SYMMETRY bonds of P and Q.
    ///
    /// - P and Q parallel to X, or P and Q perpendicular to X: the paths from P to X and from Q to X.
    /// - A SYMMETRY bond h of P with its axis Y perpendicular to X and its star partner T parallel to Q: the paths from
    ///   Y to X, from T to Q, and from P to the node of h. The same for a bond of Q, with P in place of Q.
    fn angular_diamond_paths(&self, p: Id<GNode>, q: Id<GNode>, axis: Id<GNode>) -> Vec<(Id<GNode>, Id<GNode>, GComp)> {
        let direction = GComp::DIRECTION;
        let both = |test: fn(&Self, Id<GNode>, Id<GNode>) -> bool| test(self, p, axis) && test(self, q, axis);
        if both(Self::same_parallel_class) || both(Self::perpendicular) {
            return vec![(p, axis, direction), (q, axis, direction)];
        }
        let partner_paths = |g: Id<GNode>, other: Id<GNode>| {
            let mut stack = Vec::new();
            self.store_active_bonds_of_kind(g, ConstraintKind::SYMMETRY, None, &mut stack);
            stack.iter().rev().find_map(|&h| {
                let y = self
                    .symmetry_axis(self.bonds[h].d_node)
                    .expect("a SYMMETRY d node has an axis (slot 287)");
                let partner = self.star_partner(h);
                (self.perpendicular(y, axis) && self.same_parallel_class(partner, other)).then(|| {
                    vec![
                        (y, axis, direction),
                        (partner, other, direction),
                        (g, self.bonds[h].g_node, direction),
                    ]
                })
            })
        };
        partner_paths(p, q).or_else(|| partner_paths(q, p)).unwrap_or_default()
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
    /// (`stack_equivalence_path`) if `collect_constraint_loops(2)` of the system is set. They only go into the
    /// constraint loop of a new SYMMETRIC, which stops in [`Self::make_diamond_symmetric`].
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
    /// (0xa576b6 thru 0xa578a2). The port does not keep the flagged d nodes: they only go into a constraint loop, and
    /// the callers stop if the system collects the loops. The last two arguments of the original (`extra`, a10 and
    /// a11) exclude two more identity classes from R and from S, if they are not null.
    ///
    /// The measured path (`x2_comsol_mirror`, the four calls at the abort 2846): `a3` is `true`, and the only active
    /// bond of P goes to A. Thus the loop of the bonds of Q does not occur, and the result is null.
    pub(super) fn another_symmetry_pair(
        &self,
        a3: bool,
        p: Id<GNode>,
        q: Id<GNode>,
        (axis, a, o): (Id<GNode>, Id<GNode>, Id<GNode>),
        extra: [Option<Id<GNode>>; 2],
    ) -> Option<(Id<Bond>, Id<Bond>)> {
        let (mut p_bonds, mut q_bonds) = (Vec::new(), Vec::new());
        self.store_active_bonds(p, None, &mut p_bonds);
        self.store_active_bonds(q, None, &mut q_bonds);
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        let excluded = |g: Id<GNode>, others: [Id<GNode>; 3]| {
            let c = class(g);
            c > 0 && (others.into_iter().any(|x| class(x) == c) || extra.into_iter().flatten().any(|x| class(x) == c))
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

    /// The rules of the type 41 star d node `d3` in the main partition: the count of the new d nodes, the stops of
    /// the pairs, and the stack with the new star d nodes.
    fn rules(s: &mut System<TestApp>, d3: Id<DNode>) -> (u32, Vec<DiamondStop>, Vec<Id<DNode>>) {
        let main = s.main;
        let mut stack = Vec::new();
        let (made, stops) = s.symmetry_diamond_rules(main, d3, &mut stack);
        (made, stops, stack)
    }

    /// The stops of the rule, with the stops of the type in a sequence that does not depend on the bond lists.
    fn sorted_stops(s: &mut System<TestApp>, d3: Id<DNode>) -> Vec<DiamondStop> {
        let mut stops = rules(s, d3).1;
        stops.sort_by_key(|&stop| stop != DiamondStop::Type);
        stops
    }

    #[test]
    fn the_two_diamonds_of_the_mirror_find_no_other_symmetry_pair() {
        let (mut s, g, d3, _) = mirror();
        // The pair of the COINCIDENT of A with the SYMMETRY bond of O has two types.
        assert_eq!(
            sorted_stops(&mut s, d3),
            [DiamondStop::Type, DiamondStop::NoOtherPair, DiamondStop::NoOtherPair]
        );
        assert_eq!(
            s.another_symmetry_pair(true, g[3], g[4], (g[2], g[0], g[1]), [None, None]),
            None
        );
    }

    #[test]
    fn identical_partners_go_to_the_next_pair() {
        let (mut s, g, d3, _) = mirror();
        s.g_nodes[g[4]].identity_class = s.g_nodes[g[3]].identity_class;
        assert_eq!(
            sorted_stops(&mut s, d3),
            [DiamondStop::Type, DiamondStop::Identical, DiamondStop::NoOtherPair]
        );
    }

    #[test]
    fn a_partner_in_the_class_of_an_end_goes_to_the_next_pair() {
        let (mut s, g, d3, _) = mirror();
        // P in the class of O. `store_all_active` of an end does not push a bond to a node in the class of that end.
        s.g_nodes[g[3]].identity_class = s.g_nodes[g[1]].identity_class;
        let stops = rules(&mut s, d3).1;
        assert!(stops.contains(&DiamondStop::EndClass), "{stops:?}");
    }

    #[test]
    fn partners_of_two_geometry_types_go_to_the_next_pair() {
        let (mut s, g, d3, _) = mirror();
        s.geometry_mut(g[4]).kind = crate::model::kinds::GeometryKind::LINE;
        let stops = rules(&mut s, d3).1;
        assert!(stops.contains(&DiamondStop::GeometryType), "{stops:?}");
    }

    #[test]
    fn a_partner_on_the_axis_goes_to_the_next_pair() {
        let (mut s, g, d3, _) = mirror();
        s.app.dimensions.insert(14, (DType::Coincident, 0.0));
        let c = s.add_d(AppPtr::from_addr(14), g[4], g[2]).expect("a COINCIDENT");
        s.activate(c);
        let stops = rules(&mut s, d3).1;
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
        assert_eq!(
            s.another_symmetry_pair(false, g[3], g[4], (g[2], g[0], g[1]), [None, None]),
            None
        );
    }

    /// With no freedom that stays (v167 = 0), the rule makes the SYMMETRIC of P and Q about X, and its third star d
    /// node goes onto the stack. Then the walk goes to the next bond of A.
    #[test]
    fn a_diamond_with_no_freedom_makes_the_symmetric() {
        let (mut s, g, d3, _) = mirror();
        for &x in &g[3..] {
            s.g_nodes[x].classes[2] = 5;
        }
        let (made, stops, stack) = rules(&mut s, d3);
        assert_eq!(made, 1, "{stops:?}");
        assert_eq!(stops.last(), Some(&DiamondStop::Made));
        let [new] = stack[..] else {
            panic!("one new star d node: {stack:?}")
        };
        assert_eq!(s.d_nodes[new].kind.0, 41);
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

    /// Two d nodes with the bit 0x20 and no p node pass the p node test: the rule gives the stops of the same model
    /// with no bit.
    #[test]
    fn two_parameter_bonds_with_no_p_node_pass_the_p_node_test() {
        let (mut plain, _, d3, _) = mirror();
        let expected = rules(&mut plain, d3);
        let (mut s, _, d3, c) = mirror();
        for &x in &c {
            s.d_nodes[x].flags |= super::PARAMETER_FLAG;
        }
        let (made, stops, _) = rules(&mut s, d3);
        assert_eq!((made, stops), (expected.0, expected.1));
    }

    /// The lines 7 and 8, symmetric about X, with a COINCIDENT to P and to the first Q: `another_symmetry_pair` finds
    /// the pair (7, 8), and the top goes to `DCM2_sym_top_diamond` with v168 = 0. The point P that moves with the line
    /// partners A and R gives the code 5: A and R are parallel, thus the result is `false`, and the pair stops.
    #[test]
    fn a_symmetric_pair_of_the_partners_goes_to_the_top_test() {
        let (mut s, g, d3, _) = mirror();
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
        let (made, stops, _) = rules(&mut s, d3);
        assert_eq!(made, 0);
        assert!(stops.contains(&DiamondStop::TopDiamond), "{stops:?}");
    }
}
