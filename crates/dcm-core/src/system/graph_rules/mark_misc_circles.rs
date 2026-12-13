//! The circle branch of `DCM2_mark_miscellaneous_unresolvable(unknown_list, global data)` (0x6b3b90, decompiled lines
//! 566 thru 1065): for a circle (the types 2 and 12) of the unknown list, `mark_misc_unresolvable_case_4` (0x6b1ec0),
//! `mark_misc_unresolvable_case_9` (0x6b2630), and four inline parts. Each part looks for a figure whose constraints
//! cannot be resolved, and gives its nodes the status `NOT_RESOLVABLE` (2, slot 29).
//!
//! The parts read only the graph, except `DCM2_st_same_circle_line_tangent_side` (0xa88490) and
//! `DCM2_st_circle_on_curve_case_2` (0xa87d80) of case 9. These read the geometries of the bond data, thus a part
//! child sends its callbacks (`circle_near_point`, 0x5cdca0, reads the line).
//!
//! Measured with `gdb` in the `matrix` seed 3685 (task C.1qc): `DCM2_st_same_circle_line_tangent_side` of case 9
//! reads the part child line 16 two times.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use crate::branch::jbe;
use crate::construct::bond::BondData;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::system::nodes::{Bond, DNode, GNode};
use crate::system::zero_tangent_triangle::touch_point;
use crate::system::{Partition, System};

/// The node status `NOT_RESOLVABLE` (2) of slot 29.
const NOT_RESOLVABLE: i32 = 2;
/// The constraint type 42 of `store_all_active(42)`: a star d node of a pattern star.
const PATTERN_STAR_D: ConstraintKind = ConstraintKind(42);
/// The constraint type 40 of `store_all_active(40)`: a star d node of a symmetry star.
const SYMMETRY_STAR_D: ConstraintKind = ConstraintKind(40);
/// The option "circle half spaces" (1000560) of part D.
const OPTION_CIRCLE_HALF_SPACES: i32 = 1_000_560;

/// `true` for the circle types 2 and 12.
const fn is_circle(kind: GeometryKind) -> bool {
    matches!(kind.0, 2 | 12)
}

/// One node that gets the status `NOT_RESOLVABLE`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Marked {
    /// A g node
    G(Id<GNode>),
    /// A d node
    D(Id<DNode>),
}

/// `DCM2_st_same_circle_line_tangent_side(a1, a2)` (0xa88490): `true` if the two circles that move in `a1` and `a2`
/// touch their common partner line on the same side, as seen along the line through the two centres. O(1).
///
/// 1. c1 and c2 are the values of the geometries that move (`DCM2_bond_data::gm_value`), `a1` first. u is c1 − c2.
///    The result is `false` if L (the globals seed +16 → +88) is more than |u| (`comisd` with `jbe` at 0xa88513, thus
///    a NaN continues).
/// 2. n is `D3U_normalise(u)`. h1 and h2 are the touch points of `a1` and of `a2` ([`touch_point`]: the help point,
///    or the near point of `DCM2_gm_near_point`), in this sequence.
/// 3. x is `normalise(h1 − c1) · n` and y is `normalise(h2 − c2) · n`. The result is `y · x > A` (`comisd` with
///    `setnbe`, thus a NaN gives `false`), with A the angular resolution (+96).
///
/// # Panics
///
/// For the panics of [`touch_point`].
pub(crate) fn st_same_circle_line_tangent_side(a1: &BondData, a2: &BondData) -> bool {
    let (linear, angular) = (a1.globals.linear, a1.globals.angular);
    let c1 = a1.moving().value(a1.view());
    let c2 = a2.moving().value(a2.view());
    let u: Vec2 = c1 - c2;
    if !jbe(linear, u.length()) {
        return false;
    }
    let n = u.normalised();
    let v1 = touch_point(a1) - c1;
    let v2 = touch_point(a2) - c2;
    let x = v1.normalised().dot(n);
    let y = v2.normalised().dot(n);
    y * x > angular
}

impl<F: Application> System<F> {
    /// The circle branch of `DCM2_mark_miscellaneous_unresolvable` (0x6b3b90, decompiled lines 566 thru 1065) for the
    /// circle `g` of the partition `p`. O(b⁶) in the bonds of the walks of case 9, each walk with few bonds.
    ///
    /// The sequence: [`Self::mark_misc_unresolvable_case_4`], [`Self::mark_misc_unresolvable_case_9`], then the parts
    /// A ([`Self::mark_misc_circle_part_a`]), B ([`Self::mark_misc_circle_part_b`]), C
    /// ([`Self::mark_misc_circle_part_c`]), and D ([`Self::mark_misc_circle_part_d`]). Each part runs after the
    /// statuses of the part before it.
    ///
    /// # Panics
    ///
    /// For the panics of the parts.
    pub(crate) fn mark_misc_unresolvable_circle(&mut self, p: Id<Partition>, g: Id<GNode>) {
        if let Some(marked) = self.mark_misc_unresolvable_case_4(g) {
            self.mark_not_resolvable(&marked);
        }
        let marked = self.mark_misc_unresolvable_case_9(p, g);
        self.mark_not_resolvable(&marked);
        let marked = self.mark_misc_circle_part_a(g);
        self.mark_not_resolvable(&marked);
        if self.mark_misc_circle_part_b(g) {
            self.mark_not_resolvable(&[Marked::G(g)]);
        }
        let marked = self.mark_misc_circle_part_c(g);
        self.mark_not_resolvable(&marked);
        let marked = self.mark_misc_circle_part_d(p, g);
        self.mark_not_resolvable(&marked);
    }

    /// Slot 29 (`set_status(2, false)`) of each node of `marked`, in this sequence. O(n).
    fn mark_not_resolvable(&mut self, marked: &[Marked]) {
        for &m in marked {
            match m {
                Marked::G(g) => self.set_node_status(g, NOT_RESOLVABLE),
                Marked::D(d) => self.set_d_status(d, NOT_RESOLVABLE),
            }
        }
    }

    /// The filter of the DISTANCE d nodes in case 4, case 9, and `find_tangent_line` (0x6b0490): `true` for a d node
    /// that is not an internal equal distance, not renormalised (slot 82), not rigid (+232 bit 0), and with no variable
    /// (+128). O(1).
    fn free_distance(&self, d: Id<DNode>) -> bool {
        !self.an_internal_equal_distance(d)
            && !self.d_renormalised(d)
            && !self.d_nodes[d].rigid
            && !self.dimension_has_variable(d)
    }

    /// `mark_misc_unresolvable_case_4(g)` (0x6b1ec0, static) of the circle `g`: the nodes that get the status 2, in
    /// the sequence of the calls, or `None`. O(b⁵) in the bonds of the walks.
    ///
    /// C is `concentric_point(g, false)`. With no C, or with one active COINCIDENT of `g` or less, the result is
    /// `None`. Each stack is a `store_all_active` stack, read from its top:
    ///
    /// 1. For each COINCIDENT of `g` to a point P: each COINCIDENT of P to a line L1.
    /// 2. Each DISTANCE of L1 that passes [`Self::free_distance`] (the d node D1), to a line L2 with
    ///    `coincident_to(L2, C)`, where L2 has more than one active DISTANCE.
    /// 3. Each DISTANCE of L2 with a d node that is not D1 and passes the filter, to a line L3 whose identity class is
    ///    0 or less or not the class of L1.
    /// 4. Each COINCIDENT of L3 to a point Q whose identity class is 0 or less or not the class of P or of C: if
    ///    `coincident_to(Q, g)`, and the line through P and Q (`line_through_points(P, Q)`) exists and is
    ///    perpendicular to L1, the three lines get the status 2 (the stack pops L2, L3, then L1), and the function
    ///    ends.
    fn mark_misc_unresolvable_case_4(&self, g: Id<GNode>) -> Option<[Marked; 3]> {
        let centre = self.concentric_point(g, false)?;
        let first = self.active_stack(g, ConstraintKind::COINCIDENT);
        if first.len() <= 1 {
            return None;
        }
        for &h in &first {
            let point = self.other_node(h);
            if self.geometry(point).kind != GeometryKind::POINT {
                continue;
            }
            for k in self.active_stack(point, ConstraintKind::COINCIDENT) {
                let l1 = self.other_node(k);
                if self.geometry(l1).kind != GeometryKind::LINE {
                    continue;
                }
                for a in self.active_stack(l1, ConstraintKind::DISTANCE) {
                    let d1 = self.bonds[a].d_node;
                    if !self.free_distance(d1) {
                        continue;
                    }
                    let l2 = self.other_node(a);
                    if self.geometry(l2).kind != GeometryKind::LINE || !self.coincident_to(l2, centre) {
                        continue;
                    }
                    let second = self.active_stack(l2, ConstraintKind::DISTANCE);
                    if second.len() <= 1 {
                        continue;
                    }
                    for b in second {
                        let d2 = self.bonds[b].d_node;
                        if d2 == d1 || !self.free_distance(d2) {
                            continue;
                        }
                        let l3 = self.other_node(b);
                        if self.geometry(l3).kind != GeometryKind::LINE || self.same_identity(l3, l1) {
                            continue;
                        }
                        for c in self.active_stack(l3, ConstraintKind::COINCIDENT) {
                            let q = self.other_node(c);
                            if self.geometry(q).kind != GeometryKind::POINT
                                || self.same_identity(q, point)
                                || self.same_identity(q, centre)
                            {
                                continue;
                            }
                            if self.coincident_to(q, g)
                                && self
                                    .line_through_points(point, q)
                                    .is_some_and(|line| self.perpendicular(line, l1))
                            {
                                return Some([Marked::G(l2), Marked::G(l3), Marked::G(l1)]);
                            }
                        }
                    }
                }
            }
        }
        None
    }

    /// `find_tangent_line(circle, stack, &h)` (0x6b0490, static): the first bond of `stack` (from its top) that
    /// passes [`Self::free_distance`] and goes to a line L with `tangent_to(circle, L, &h)`. The result is L and the
    /// TANGENT bond h of `circle`. O(b²).
    fn find_tangent_line(&self, circle: Id<GNode>, stack: &[Id<Bond>]) -> Option<(Id<GNode>, Id<Bond>)> {
        stack.iter().find_map(|&h| {
            if !self.free_distance(self.bonds[h].d_node) {
                return None;
            }
            let line = self.other_node(h);
            if self.geometry(line).kind != GeometryKind::LINE {
                return None;
            }
            self.tangent_bond_to(circle, line).map(|t| (line, t))
        })
    }

    /// `DCM2_st_same_circle_line_tangent_side` of the bond data of `a` and `b` (`DCM2_collect_bond_data`, 0x61e030),
    /// `a` first. O(1).
    fn same_tangent_side(&self, a: Id<Bond>, b: Id<Bond>) -> bool {
        let first = self.load_into_bond(a, false).0;
        let second = self.load_into_bond(b, false).0;
        st_same_circle_line_tangent_side(&first, &second)
    }

    /// `mark_misc_unresolvable_case_9(g)` (0x6b2630, static) of the circle `g`: the nodes that get the status 2, in
    /// the sequence of the calls. O(b⁶) in the bonds of the walks.
    ///
    /// The function acts only with more than 3 circles (the global data +12), more than one active TANGENT of `g`
    /// (the stack S), and more than one node in `stack_concentric(g, true)` (the stack K, [`Self::
    /// stack_concentric_active`]). Each stack is read from its top. A class test below passes if the identity class
    /// (+144) of the node is 0 or less, or not the class of the named nodes.
    ///
    /// 1. Each bond of S to a line L1 with more than one active TANGENT: each TANGENT of L1 to a circle C1 that
    ///    passes the class test against `g`, if the bond of `g` to L1 and the bond of C1 to L1 are on the same side
    ///    ([`st_same_circle_line_tangent_side`]).
    /// 2. Each circle C2 of K that passes the class test against `g`, with more than one active TANGENT: each TANGENT
    ///    of C2 to a line L2 that passes the class test against L1 and is parallel to L1 (`DCM2_g_node::parallel`),
    ///    with more than one active TANGENT.
    /// 3. Each TANGENT of L2 to a circle C3 that passes the class test against `g`, C1, and C2, concentric with C1
    ///    (`DCM2_g_node::concentric`), if the bond of C2 to L2 and the bond of C3 to L2 are on the same side.
    /// 4. Each bond of S to a line L3 perpendicular to L1: each DISTANCE of L3 that passes [`Self::free_distance`]
    ///    to a line L4 with more than 3 active DISTANCE bonds (the stack T).
    /// 5. `find_tangent_line` of C2, C3, and C1 in T ([`Self::find_tangent_line`]) give the lines T2, T3, and T1 with
    ///    the TANGENT bonds t2, t3, and t1. With the three: if `DCM2_st_circle_on_curve_case_2` of (t1, t3) is equal
    ///    to that of (the bond of `g` to L3, t2), the stack of L1, L2, `g`, C1, C3, L3, T2, T3, T1, and L4 pops each
    ///    node from the top for the status 2.
    ///
    /// The walks continue after each act.
    fn mark_misc_unresolvable_case_9(&self, p: Id<Partition>, g: Id<GNode>) -> Vec<Marked> {
        let mut marked = Vec::new();
        if self.partitions[p].global_data.circles <= 3 {
            return marked;
        }
        let tangents = self.active_stack(g, ConstraintKind::TANGENT);
        if tangents.len() <= 1 {
            return marked;
        }
        let mut concentric = self.stack_concentric_active(g);
        if concentric.len() <= 1 {
            return marked;
        }
        concentric.reverse();
        let class_ok = |x: Id<GNode>, others: &[Id<GNode>]| {
            let class = self.g_nodes[x].identity_class;
            class <= 0 || others.iter().all(|&o| self.g_nodes[o].identity_class != class)
        };
        for &h1 in &tangents {
            let l1 = self.other_node(h1);
            if self.geometry(l1).kind != GeometryKind::LINE {
                continue;
            }
            let l1_tangents = self.active_stack(l1, ConstraintKind::TANGENT);
            if l1_tangents.len() <= 1 {
                continue;
            }
            for &k1 in &l1_tangents {
                let c1 = self.other_node(k1);
                if !is_circle(self.geometry(c1).kind) || !class_ok(c1, &[g]) {
                    continue;
                }
                if !self.same_tangent_side(h1, self.pair_of(k1)) {
                    continue;
                }
                for &c2 in &concentric {
                    if !is_circle(self.geometry(c2).kind) || !class_ok(c2, &[g]) {
                        continue;
                    }
                    let c2_tangents = self.active_stack(c2, ConstraintKind::TANGENT);
                    if c2_tangents.len() <= 1 {
                        continue;
                    }
                    for &h2 in &c2_tangents {
                        let l2 = self.other_node(h2);
                        if self.geometry(l2).kind != GeometryKind::LINE
                            || !class_ok(l2, &[l1])
                            || !self.g_parallel(l2, l1)
                        {
                            continue;
                        }
                        let l2_tangents = self.active_stack(l2, ConstraintKind::TANGENT);
                        if l2_tangents.len() <= 1 {
                            continue;
                        }
                        for &k2 in &l2_tangents {
                            let c3 = self.other_node(k2);
                            if !is_circle(self.geometry(c3).kind)
                                || !class_ok(c3, &[g, c1, c2])
                                || !self.concentric(c3, c1)
                            {
                                continue;
                            }
                            if !self.same_tangent_side(h2, self.pair_of(k2)) {
                                continue;
                            }
                            self.case_9_lines(g, [l1, l2, c1, c2, c3], &tangents, &mut marked);
                        }
                    }
                }
            }
        }
        marked
    }

    /// The steps 4 and 5 of [`Self::mark_misc_unresolvable_case_9`] for the nodes `[L1, L2, C1, C2, C3]`. O(b³).
    fn case_9_lines(
        &self,
        g: Id<GNode>,
        [l1, l2, c1, c2, c3]: [Id<GNode>; 5],
        tangents: &[Id<Bond>],
        marked: &mut Vec<Marked>,
    ) {
        for &h3 in tangents {
            let l3 = self.other_node(h3);
            if self.geometry(l3).kind != GeometryKind::LINE || !self.perpendicular(l3, l1) {
                continue;
            }
            for a in self.active_stack(l3, ConstraintKind::DISTANCE) {
                if !self.free_distance(self.bonds[a].d_node) {
                    continue;
                }
                let l4 = self.other_node(a);
                if self.geometry(l4).kind != GeometryKind::LINE {
                    continue;
                }
                let t = self.active_stack(l4, ConstraintKind::DISTANCE);
                if t.len() <= 3 {
                    continue;
                }
                let Some((t2, b2)) = self.find_tangent_line(c2, &t) else {
                    continue;
                };
                let Some((t3, b3)) = self.find_tangent_line(c3, &t) else {
                    continue;
                };
                let Some((t1, b1)) = self.find_tangent_line(c1, &t) else {
                    continue;
                };
                let first = self.circle_on_curve_case_2(b1, b3);
                let second = self.circle_on_curve_case_2(h3, b2);
                if first == second {
                    marked.extend([l4, t1, t3, t2, l3, c3, c1, g, l2, l1].map(Marked::G));
                }
            }
        }
    }

    /// The part A of the circle branch (decompiled lines 570 thru 694) for the circle `g`: the nodes that get the
    /// status 2. O(b³).
    ///
    /// C is `concentric_point(g, false)`, and S the active COINCIDENT bonds of C. With no C or an empty S the part
    /// ends. T is the stack of the active TANGENT bonds of `g`. Each stack is read from its top. For each bond i of T to
    /// a circle C1 whose identity class (+144) is 0 or less or not the class of `g`:
    ///
    /// 1. P1 is `concentric_point(C1, false)`. With no P1 the part ends.
    /// 2. Each later bond j of T (i < j) to a circle C2 whose class is 0 or less or not the class of C1 or `g`, with
    ///    `equal_radius(C1, C2)`, and with P2 = `concentric_point(C2, false)` whose class is 0 or less or not the
    ///    class of P1: L is `line_through_points(P1, P2)`.
    /// 3. With L: each bond of S to a line M perpendicular to L, with `symmetric_with(C1, C2, M)` false: D1 and D2 are
    ///    `distance_to(P1, M)` and `distance_to(P2, M)`, each not a reference distance. With the two, D1, D2, P1, P2,
    ///    and M get the status 2, and the part ends.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::d_reference_distance`].
    fn mark_misc_circle_part_a(&self, g: Id<GNode>) -> Vec<Marked> {
        let Some(centre) = self.concentric_point(g, false) else {
            return Vec::new();
        };
        let lines = self.active_stack(centre, ConstraintKind::COINCIDENT);
        if lines.is_empty() {
            return Vec::new();
        }
        let tangents = self.active_stack(g, ConstraintKind::TANGENT);
        for (i, &hi) in tangents.iter().enumerate() {
            let c1 = self.other_node(hi);
            if !is_circle(self.geometry(c1).kind) || self.same_identity(c1, g) {
                continue;
            }
            let Some(p1) = self.concentric_point(c1, false) else {
                return Vec::new();
            };
            for &hj in &tangents[i + 1..] {
                let c2 = self.other_node(hj);
                if !is_circle(self.geometry(c2).kind) || self.same_identity(c2, c1) || self.same_identity(c2, g) {
                    continue;
                }
                if !self.equal_radius_classes(c1, c2) {
                    continue;
                }
                let Some(p2) = self.concentric_point(c2, false) else {
                    continue;
                };
                if self.same_identity(p2, p1) {
                    continue;
                }
                let Some(line) = self.line_through_points(p1, p2) else {
                    continue;
                };
                for &k in &lines {
                    let m = self.other_node(k);
                    if self.geometry(m).kind != GeometryKind::LINE
                        || !self.perpendicular(m, line)
                        || self.symmetric_with(c1, c2, m)
                    {
                        continue;
                    }
                    let Some(d1) = self.distance_to(p1, m).filter(|&d| !self.d_reference_distance(d)) else {
                        continue;
                    };
                    let Some(d2) = self.distance_to(p2, m).filter(|&d| !self.d_reference_distance(d)) else {
                        continue;
                    };
                    return vec![Marked::D(d1), Marked::D(d2), Marked::G(p1), Marked::G(p2), Marked::G(m)];
                }
            }
        }
        Vec::new()
    }

    /// `DCM2_d_node::reference_distance()` (0x40cf90): a DISTANCE (+236 is 0) with a variable (+128) whose variable g
    /// node (slot 309) has the value +16 of its +344 not more than 1. O(1).
    ///
    /// # Panics
    ///
    /// For a DISTANCE with a variable: the field of the variable g node is not ported (task B.4).
    fn d_reference_distance(&self, d: Id<DNode>) -> bool {
        if self.d_nodes[d].kind != ConstraintKind::DISTANCE || !self.dimension_has_variable(d) {
            return false;
        }
        panic!(
            "DCM2_d_node::reference_distance (0x40cf90) of a DISTANCE with a variable in \
             DCM2_mark_miscellaneous_unresolvable (0x6b3b90) comes with task B.4"
        );
    }

    /// The part B of the circle branch (decompiled lines 709 thru 765) for the circle `g`: `true` if `g` gets the
    /// status 2. O(b²).
    ///
    /// With an active EQUAL_RADIUS of `g` and C = `concentric_point(g, false)`: the first active TANGENT of `g`, from
    /// the top of the stack, to a line L with `coincident_to(L, C)` and `effectively_fixed_radius(g, true)`.
    fn mark_misc_circle_part_b(&self, g: Id<GNode>) -> bool {
        if self.active_stack(g, ConstraintKind::EQUAL_RADIUS).is_empty() {
            return false;
        }
        let Some(centre) = self.concentric_point(g, false) else {
            return false;
        };
        self.active_stack(g, ConstraintKind::TANGENT).into_iter().any(|h| {
            let line = self.other_node(h);
            self.geometry(line).kind == GeometryKind::LINE
                && self.coincident_to(line, centre)
                && self.effectively_fixed_radius(g, true)
        })
    }

    /// The star of the star bond `h` (slot 279) and the star partner of its node (`DCM2_h_node::star_partner`,
    /// 0x61dd70), or `None`. O(log n).
    fn star_with_partner(&self, h: Id<Bond>) -> Option<(Id<GNode>, Id<GNode>)> {
        let star = self.star_of_d(self.bonds[h].d_node)?;
        let partner = self.star_partner_of(star, self.bonds[h].g_node)?;
        Some((star, partner))
    }

    /// The part C of the circle branch (decompiled lines 769 thru 968) for the circle `g`: the nodes that get the
    /// status 2. O(b⁴).
    ///
    /// T is the stack of the active TANGENT bonds of `g`. With an empty T the part ends. Each stack is read from its
    /// top. A class test below passes if the identity class (+144) of the node is 0 or less, or not the class of the
    /// named nodes.
    ///
    /// 1. Each pattern star bond of `g` (`store_all_active(42)`) whose star partner C1 is a circle, with the pattern
    ///    node P1 of the d node (slot 290, `DCM2_pattern_d_node::pattern_node`: the third node of the star) and a
    ///    dimensioned value of P1 (slot 370, `DCM2_pattern_node::value_dimensioned(null)`).
    /// 2. Each SYMMETRY star bond of C1 (`store_all_active(40)`) whose star partner C2 is a circle that passes the class
    ///    test against `g`, with the axis A of the d node (slot 287) parallel to P1 (`DCM2_g_node::parallel(A, P1)`).
    /// 3. Each pattern star bond of C2 whose star partner C3 is a circle. The class of C2 (not C3, at 0x6b5938) must
    ///    pass the class test against `g` and C1. P2 is the pattern node of the d node: P2 must pass the class test
    ///    against P1 (the class of P1 at 0x6b5980), be parallel to P1, and have a dimensioned value.
    /// 4. The first bond of T to a line L whose image I = `symmetric_to(L, A, true, null, false, false)` exists, passes
    ///    the class test against L, and has `tangent_to(I, C3)`: P1, P2, `g`, C1, C2, C3, L, and I get the status 2.
    fn mark_misc_circle_part_c(&self, g: Id<GNode>) -> Vec<Marked> {
        let mut marked = Vec::new();
        let tangents = self.active_stack(g, ConstraintKind::TANGENT);
        if tangents.is_empty() {
            return marked;
        }
        let class_ok = |x: Id<GNode>, others: &[Id<GNode>]| {
            let class = self.g_nodes[x].identity_class;
            class <= 0 || others.iter().all(|&o| self.g_nodes[o].identity_class != class)
        };
        for h in self.active_stack(g, PATTERN_STAR_D) {
            let Some((star, c1)) = self.star_with_partner(h) else {
                continue;
            };
            if !is_circle(self.geometry(c1).kind) {
                continue;
            }
            let p1 = self.star_third_node(star);
            if self.pattern_value_dimensioned(p1) == 0 {
                continue;
            }
            for k in self.active_stack(c1, SYMMETRY_STAR_D) {
                let Some((_, c2)) = self.star_with_partner(k) else {
                    continue;
                };
                if !is_circle(self.geometry(c2).kind) || !class_ok(c2, &[g]) {
                    continue;
                }
                let axis = self
                    .symmetry_axis(self.bonds[k].d_node)
                    .expect("a SYMMETRY star d node has an axis (slot 287)");
                if !self.g_parallel(axis, p1) {
                    continue;
                }
                for m in self.active_stack(c2, PATTERN_STAR_D) {
                    let Some((star2, c3)) = self.star_with_partner(m) else {
                        continue;
                    };
                    if !is_circle(self.geometry(c3).kind) || !class_ok(c2, &[g, c1]) {
                        continue;
                    }
                    let p2 = self.star_third_node(star2);
                    if !class_ok(p1, &[p2]) || !self.g_parallel(p2, p1) || self.pattern_value_dimensioned(p2) == 0 {
                        continue;
                    }
                    let found = tangents.iter().find_map(|&t| {
                        let line = self.other_node(t);
                        if self.geometry(line).kind != GeometryKind::LINE {
                            return None;
                        }
                        let image = self.symmetric_to_through_all(line, axis)?;
                        (class_ok(image, &[line]) && self.tangent_to(image, c3)).then_some((line, image))
                    });
                    if let Some((line, image)) = found {
                        marked.extend([p1, p2, g, c1, c2, c3, line, image].map(Marked::G));
                    }
                }
            }
        }
        marked
    }

    /// The part D of the circle branch (decompiled lines 969 thru 1027) for the circle `g`: the nodes that get the
    /// status 2. O(b).
    ///
    /// The part acts only with an EQUAL_DISTANCE count (the global data +60) more than 0 and the option 1000560. Then
    /// each bond h of `store_all_active_equal_dist(g)`, from the top of the stack, to a circle or a point X that is not
    /// concentric with `g` (`DCM2_g_node::concentric`): with D the d node of h, its dimension data (slot 40) has the
    /// half space +92 that is not 0 and no help point at h (`DCM2_d_node::help_point_available`), or the half space
    /// +96 that is not 0, no help point at the pair of h, and X is not a point. Then `g`, X, and D get the status 2.
    fn mark_misc_circle_part_d(&self, p: Id<Partition>, g: Id<GNode>) -> Vec<Marked> {
        let mut marked = Vec::new();
        if self.partitions[p].global_data.equal_distances == 0 || !self.globals.options.flag(OPTION_CIRCLE_HALF_SPACES)
        {
            return marked;
        }
        let mut stack = Vec::new();
        self.store_all_active_equal_dist(g, None, &mut stack);
        for &h in stack.iter().rev() {
            let pair = self.pair_of(h);
            let x = self.bonds[pair].g_node;
            let kind = self.geometry(x).kind;
            if !(is_circle(kind) || kind == GeometryKind::POINT) || self.concentric(x, g) {
                continue;
            }
            let d = self.bonds[h].d_node;
            let [first, second] = self.d_nodes[d].data.half_spaces;
            if (first != 0 && !self.d_help_point_available(d, h))
                || (second != 0 && !self.d_help_point_available(d, pair) && kind != GeometryKind::POINT)
            {
                marked.extend([Marked::G(g), Marked::G(x), Marked::D(d)]);
            }
        }
        marked
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::*;
    use crate::system::test_app::{Shape, TestApp};

    /// The circle 1 (centre (0, 1), radius 1) and the circle 2 (centre (3, `y2`), radius |`y2`|), each with a TANGENT
    /// to the line 3 (y = 0). Return the system and the bonds of the two circles of the TANGENT d nodes.
    fn two_circles(y2: f64) -> (System<TestApp>, [Id<Bond>; 2]) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Circle([0.0, 1.0], 1.0));
        app.shapes.insert(2, Shape::Circle([3.0, y2], y2.abs()));
        app.shapes.insert(3, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        app.dimensions.insert(20, (DType::Tangent, 0.0));
        app.dimensions.insert(21, (DType::Tangent, 0.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let [c1, c2, line] = [1, 2, 3].map(|id| s.add_g(AppPtr::from_addr(id)).expect("a geometry"));
        let d1 = s.add_d(AppPtr::from_addr(20), c1, line).expect("a tangent");
        let d2 = s.add_d(AppPtr::from_addr(21), c2, line).expect("a tangent");
        let bonds = [d1, d2].map(|d| s.d_nodes[d].bonds[0]);
        (s, bonds)
    }

    #[test]
    fn two_circles_on_the_same_side_of_the_line_touch_it_at_the_same_side() {
        // n = normalise((0, 1) − (3, 2)), and the two touch directions (0, −1) give 0.1 > A.
        let (s, [h1, h2]) = two_circles(2.0);
        assert!(s.same_tangent_side(h1, h2));
        assert!(s.same_tangent_side(h2, h1));
    }

    #[test]
    fn two_circles_on_opposite_sides_of_the_line_do_not_touch_it_at_the_same_side() {
        let (s, [h1, h2]) = two_circles(-2.0);
        assert!(!s.same_tangent_side(h1, h2));
    }

    #[test]
    fn two_centres_at_one_distance_from_the_line_give_false() {
        // The touch directions are perpendicular to the line of the centres: x = y = 0, and 0 > A is false.
        let (s, [h1, h2]) = two_circles(1.0);
        assert!(!s.same_tangent_side(h1, h2));
    }

    #[test]
    fn is_circle_takes_the_types_2_and_12() {
        assert!(is_circle(GeometryKind(2)));
        assert!(is_circle(GeometryKind(12)));
        assert!(!is_circle(GeometryKind::LINE));
        assert!(!is_circle(GeometryKind::POINT));
    }
}
