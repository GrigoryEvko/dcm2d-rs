//! The rules of the static `self_symmetry_triangle(d, list, a3)` (0xa65070, decompiled lines 206 to 658) for one pair
//! of bonds, and the static `DCM2_sym_top_self_symmetric(A, O, P, X)` (0xae92f0) and `fixed_angle` (0xa48b80).
//!
//! With A and O the two ends of a symmetry star and X its axis, a pair is a bond of A to P and a bond of O to Q of
//! one type (2, 6, or 7), with P and Q identical and P not symmetric to itself about X. Then P is on a line or a point
//! that goes through A and O, thus P is symmetric to itself about X, and the rule of the geometry type of P (+24 of
//! its geometry) makes the constraint that shows it.
//!
//! # The measured paths (`gdb` in the generated models cad 17063, cad 6421, and comsol 6455)
//!
//! - A point P (cad 17063): `DCM2_sym_top_self_symmetric` gives 1, `allowed_implication` gives 1, and
//!   `causes_tc_contradiction(P, X, COINCIDENT)` gives 0. The rule makes the COINCIDENT of P and X.
//! - A line P (each model): no ANGLE of P or of its symmetric node to X, and no line through two symmetric COINCIDENT
//!   points of P with an ANGLE to X. `fixed_angle(P)` gives 0 (cad 17063) or `fixed_angle(X)` gives 0 (the other
//!   models). P is not parallel or perpendicular to X, and A is not coincident with X. The rule makes the
//!   PERPENDICULAR of P and X.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use crate::construct::geometry::BondGeometry;
use crate::construct::midstar::lines_intersect;
use crate::measure::geometries::gm_distance_to_point;
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::NodeList;
use crate::system::System;
use crate::system::compute::ln_projected_point;
use crate::system::effectively_fixed::geometries_coincident;
use crate::system::failure::rig::{geometries_parallel, geometries_perpendicular};
use crate::system::nodes::{Bond, DNode, GNode};

/// The nodes of one pair of the rules: the ends A and O and the axis X of the star, the bonds of A to P and of O to Q,
/// and P and Q.
#[derive(Clone, Copy, Debug)]
pub(crate) struct TrianglePair {
    /// A, the first end of the star (`gact_node`)
    pub a: Id<GNode>,
    /// O, the second end of the star (`goth_node`)
    pub o: Id<GNode>,
    /// X, the axis of the star (the first bond of the third star d node)
    pub axis: Id<GNode>,
    /// The bond of A to P (v9)
    pub h: Id<Bond>,
    /// The bond of O to Q (v14)
    pub k: Id<Bond>,
    /// P, the other node of `h`
    pub p: Id<GNode>,
    /// Q, the other node of `k`
    pub q: Id<GNode>,
}

impl<F: Application> System<F> {
    /// The rule of the geometry type of P for the pair `pair` of the type 41 star d node `d` (0xa6546e): the new d
    /// node in `list`, or `None`. O(b²) in the COINCIDENT bonds of P for a line, else O(b) plus the make.
    ///
    /// - A point (0): [`Self::self_symmetric_point`].
    /// - A line (1): [`Self::self_symmetric_line`].
    /// - A circle (2): only with `a3`. A line A that is not perpendicular to X gives
    ///   [`Self::self_symmetric_circle`]. For the other A, refer to the panics.
    /// - An ellipse (3): refer to the panics.
    /// - Each other type: `None`.
    ///
    /// With a new d node, the constraint loop "self_symmetry_triangle" follows if `collect_constraint_loops(0)` is
    /// `true`: the d nodes of `k` and of `h`, the star, and the new d node (`add_implied`).
    ///
    /// # Panics
    ///
    /// - For a circle P and an A that is not a line, or a line A perpendicular to X: the path of
    ///   `another_symmetry_pair` (0xa65983) with the five and six argument forms of `DCM2_sym_top_self_symmetric`
    ///   (0xae9730, 0xae99b0) comes with task B.4.
    /// - For an ellipse P: `centre_on_line` of an ellipse and `DCM2_ell_po_sym_diamond_chooser` (0xa65d88) come with
    ///   task B.4. The port does not get there, because slot 261 of an ellipse stops first.
    /// - As the rules of the point and the line.
    pub(crate) fn self_symmetry_triangle_rule(
        &mut self,
        d: Id<DNode>,
        pair: TrianglePair,
        a3: bool,
        list: Id<NodeList<DNode>>,
    ) -> Option<Id<DNode>> {
        let new = match self.geometry(pair.p).kind.0 {
            0 => self.self_symmetric_point(pair, a3, list),
            1 => self.self_symmetric_line(pair, a3, list),
            2 => {
                if !a3 {
                    return None;
                }
                let line_off_axis =
                    self.geometry(pair.a).kind == GeometryKind::LINE && !self.perpendicular(pair.a, pair.axis);
                if line_off_axis {
                    self.self_symmetric_circle(pair, list)
                } else {
                    self.another_symmetry_pair(false, pair.p, pair.q, (pair.axis, pair.a, pair.o), [None, None])?;
                    panic!(
                        "DCM2_sym_top_self_symmetric (0xae9730, 0xae99b0) and a_concentric_point (0x5ffdc0) of a \
                         circle P in self_symmetry_triangle (0xa65070) come with task B.4"
                    );
                }
            }
            3 => panic!(
                "the ellipse rules of self_symmetry_triangle (0xa654b6, centre_on_line and \
                 DCM2_ell_po_sym_diamond_chooser) come with task B.4"
            ),
            _ => return None,
        }?;
        let p = self.partition_of_d(d);
        if self.collect_constraint_loops(p, 0) {
            let members = vec![self.bonds[pair.k].d_node, self.bonds[pair.h].d_node, d, new];
            self.partitions[p].plan.symmetry_identical_loops.push(members);
        }
        Some(new)
    }

    /// The point rule (decompiled lines 613 to 629): with `a3`, `DCM2_sym_top_self_symmetric(A, O, P, X)`,
    /// `allowed_implication(P, X)`, and no `causes_tc_contradiction(P, X, COINCIDENT)`, the COINCIDENT of P and X.
    /// O(b) plus the make.
    fn self_symmetric_point(&mut self, pair: TrianglePair, a3: bool, list: Id<NodeList<DNode>>) -> Option<Id<DNode>> {
        let TrianglePair { a, o, axis, p, .. } = pair;
        if !a3
            || !self.sym_top_self_symmetric(a, o, p, axis)
            || !self.allowed_implication(p, axis)
            || self.causes_coincident_contradiction(p, axis)
        {
            return None;
        }
        Some(self.make_triangle_constraint(p, axis, ConstraintKind::COINCIDENT, list))
    }

    /// The circle rule of a line A that is not perpendicular to X (decompiled lines 216 to 278, with `a3`): with
    /// `DCM2_sym_top_self_symmetric(A, O, P, X)`, the concentric point Q of P (`a_concentric_point(P, list, false,
    /// stack)`, 0x5ffdc0), `allowed_implication(Q, X)`, and no `causes_tc_contradiction(Q, X, COINCIDENT)`, the
    /// COINCIDENT of Q and X (`make_constraint`, 0x5f12d0). O(b) plus the make.
    ///
    /// # Panics
    ///
    /// For a circle with no concentric point (the new internal point of `a_concentric_point`), for the d nodes of
    /// the stack of `a_concentric_point` in the loop with `collect_constraint_loops(2)`, and as the make: task B.4.
    fn self_symmetric_circle(&mut self, pair: TrianglePair, list: Id<NodeList<DNode>>) -> Option<Id<DNode>> {
        let TrianglePair { a, o, axis, p, .. } = pair;
        if !self.sym_top_self_symmetric(a, o, p, axis) {
            return None;
        }
        let Some(q) = self.concentric_point(p, false) else {
            panic!(
                "the new concentric point of a_concentric_point (0x5ffdc0) in self_symmetry_triangle (0xa65070) comes \
                 with task B.4"
            )
        };
        if !self.allowed_implication(q, axis) || self.causes_coincident_contradiction(q, axis) {
            return None;
        }
        let part = self.partition_of(q);
        assert!(
            !self.collect_constraint_loops(part, 2),
            "the stack of a_concentric_point in the loop of self_symmetry_triangle (0xa65070) comes with task B.4"
        );
        Some(self.make_triangle_constraint(q, axis, ConstraintKind::COINCIDENT, list))
    }

    /// The line rule (decompiled lines 468 to 611). O(b²) in the COINCIDENT bonds of P, plus the make.
    ///
    /// 1. The result is `None` without `a3`, if P has an ANGLE to X (`constrained_directly_to(ANGLE, X, false)`), or
    ///    if the node S of `symmetric_to(P, X, true, null, false, false)` has an ANGLE to X.
    /// 2. The active COINCIDENT bonds of P (`store_all_active(6)`, from the top): for the other node T of a bond and
    ///    its symmetric node T', and the other node U of a bond and its symmetric node U' (classes that are not the
    ///    classes of T and T'), a line L through T' and U' (`line_through_points(T', U', null, null, true)`) that is
    ///    not P and has an ANGLE to X gives `None`.
    /// 3. With the fixed directions of P and of X ([`Self::fixed_angle`]): if P is parallel to X (the class +148), the
    ///    result is `None` for |dP × dX| more than the angular resolution. If P is not perpendicular to X, the same for
    ///    |dP · dX|.
    /// 4. The result is `None` if `DCM2_sym_top_self_symmetric(A, O, P, X)` or `allowed_implication(P, X)` is
    ///    `false`.
    /// 5. A P parallel to X: with no `causes_tc_contradiction(P, X, IDENTICAL)`, the IDENTICAL of P and X.
    /// 6. A P perpendicular to X: `None`.
    /// 7. Else the PERPENDICULAR of P and X, if `causes_tc_contradiction(P, X, PERPENDICULAR)` is `false`. But if A is a
    ///    point, X is a line, A and O are on X (`DCM2_geometries_coincident`), and P is not perpendicular to X in the
    ///    view (`DCM2_geometries_perpendicular`), the result is `None`.
    ///
    /// # Panics
    ///
    /// As [`Self::fixed_angle`] and the make.
    fn self_symmetric_line(&mut self, pair: TrianglePair, a3: bool, list: Id<NodeList<DNode>>) -> Option<Id<DNode>> {
        let TrianglePair { a, o, axis, p, .. } = pair;
        let angle_to_axis = |s: &Self, g: Id<GNode>| s.constrained_directly_to(g, ConstraintKind::ANGLE, axis, false);
        if !a3 || angle_to_axis(self, p).is_some() {
            return None;
        }
        if let Some(s) = self.symmetric_to_by_query(p, axis)
            && angle_to_axis(self, s).is_some()
        {
            return None;
        }
        if self.symmetric_line_with_angle(p, axis) {
            return None;
        }
        let angular = self.globals.resolutions.angular;
        if let Some(dp) = self.fixed_angle(p)
            && let Some(dx) = self.fixed_angle(axis)
        {
            let product = if self.g_parallel(p, axis) {
                Some(dp.cross(dx))
            } else if self.perpendicular(p, axis) {
                None
            } else {
                Some(dp.dot(dx))
            };
            if product.is_some_and(|c| c.abs() > angular) {
                return None;
            }
        }
        if !self.sym_top_self_symmetric(a, o, p, axis) || !self.allowed_implication(p, axis) {
            return None;
        }
        let part = self.partition_of(p);
        if self.g_parallel(p, axis) {
            let tt = self.active_tt(part);
            if self.causes_identical_contradiction(p, axis, tt) {
                return None;
            }
            return Some(self.make_identical(part, p, axis, list));
        }
        if self.perpendicular(p, axis) {
            return None;
        }
        let globals = self.bond_globals();
        let (view, linear) = (globals.view, globals.linear);
        let geometry = |g: Id<GNode>| self.bond_geometry(g);
        let on_axis = self.geometry(a).kind == GeometryKind::POINT
            && self.geometry(axis).kind == GeometryKind::LINE
            && geometries_coincident(&geometry(a), &geometry(axis), linear, angular, &globals)
            && geometries_coincident(&geometry(o), &geometry(axis), linear, angular, &globals)
            && !geometries_perpendicular(&geometry(p), &geometry(axis), angular, &view);
        if on_axis || self.causes_perpendicular_contradiction(p, axis) {
            return None;
        }
        Some(self.make_triangle_constraint(p, axis, ConstraintKind::PERPENDICULAR, list))
    }

    /// Step 2 of [`Self::self_symmetric_line`] (decompiled lines 476 to 529): `true` if a line through the symmetric
    /// nodes of two COINCIDENT partners of the line `p` has an ANGLE to `axis`. O(b²) in the COINCIDENT bonds of `p`.
    fn symmetric_line_with_angle(&self, p: Id<GNode>, axis: Id<GNode>) -> bool {
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        let stack = self.active_stack(p, ConstraintKind::COINCIDENT);
        for &i in &stack {
            let t = self.other_node(i);
            let Some(t2) = self.symmetric_to_by_query(t, axis) else {
                continue;
            };
            for &j in &stack {
                let u = self.other_node(j);
                let cu = class(u);
                if cu > 0 && (class(t) == cu || cu == class(t2)) {
                    continue;
                }
                let Some(u2) = self.symmetric_to_by_query(u, axis) else {
                    continue;
                };
                let c = class(u2);
                if c > 0 && (c == class(t) || c == class(t2)) {
                    continue;
                }
                let Some(line) = self.line_through_points(t2, u2) else {
                    continue;
                };
                let cl = class(line);
                if (cl <= 0 || cl != class(p))
                    && self
                        .constrained_directly_to(line, ConstraintKind::ANGLE, axis, false)
                        .is_some()
                {
                    return true;
                }
            }
        }
        false
    }

    /// `make_constraint(g1, kind, g2, list, null, null, NOT_SPECIFIED, false, true)` (0x5f12d0) for a COINCIDENT, a
    /// PARALLEL, or a PERPENDICULAR: [`Self::make_constraint`] (0x5f0ff0 with a5 set), the alignment (slot 258) and
    /// the type classes (slot 210) of the initialise, then `update_parallel_class(g2, c)` with the class c of `g1` for
    /// a PARALLEL and −c for a PERPENDICULAR. O(n) in the g nodes of the partition.
    pub(super) fn make_triangle_constraint(
        &mut self,
        g1: Id<GNode>,
        g2: Id<GNode>,
        kind: ConstraintKind,
        list: Id<NodeList<DNode>>,
    ) -> Id<DNode> {
        let p = self.partition_of(g1);
        let new = self.make_constraint(g1, g2, kind, list);
        self.set_alignment(new);
        self.update_type_classes_of_new_d(p, new);
        let class = self.g_nodes[g1].classes[0];
        match kind {
            ConstraintKind::PARALLEL => self.update_parallel_class(p, g2, class),
            ConstraintKind::PERPENDICULAR => self.update_parallel_class(p, g2, class.wrapping_neg()),
            _ => {}
        }
        new
    }

    /// The static `fixed_angle(g, out)` (0xa48b80): the direction that the fixed nodes give to `g`, or `None`. O(n +
    /// b) in the walk of `angle_to_fixed`.
    ///
    /// With the fixed node F of `angle_to_fixed(g)` ([`Self::angle_to_fixed`]): the direction of F (slot 172) if F is
    /// parallel to `g` (the class +148), the direction turned by −90° ((y, −x)) if F is perpendicular to `g`, else
    /// `None`. With no F: the direction of the copy that `DCM2_g_node_util::solve_to_fixed` (0x60afb0,
    /// [`Self::solve_line_to_fixed`]) gives, or `None`.
    ///
    /// # Panics
    ///
    /// As [`Self::solve_line_to_fixed`] (a node that is not a line).
    fn fixed_angle(&self, g: Id<GNode>) -> Option<Vec2> {
        let view = self.bond_globals().view;
        let Some(fixed) = self.angle_to_fixed(g) else {
            return self.solve_line_to_fixed(g).map(|copy| copy.direction(&view));
        };
        let u = self.bond_geometry(fixed).direction(&view);
        if self.g_parallel(fixed, g) {
            Some(u)
        } else if self.perpendicular(fixed, g) {
            Some(Vec2::new(u.y, -u.x))
        } else {
            None
        }
    }

    /// `DCM2_sym_top_self_symmetric(A, O, P, X)` (0xae92f0): `true` if the geometry of P can be symmetric to itself
    /// about X when A and O are symmetric about X and each touches P. O(1).
    ///
    /// - A point P: for a line A, `true` unless A and O are parallel (`DCM2_geometries_parallel`) and A is
    ///   perpendicular to X (`DCM2_geometries_perpendicular`). Else `true` only for a circle A.
    /// - A line P: for a circle A, with the centres c1 of A and c2 of O and their projections p1 and p2 onto P, `true`
    ///   if (p1 − c1) · (p2 − c2) is more than 0. Else `true` only for a point A.
    /// - An ellipse P: `CSWTCH_294` (0xba8750, the bytes 1 1 0 0) for the types 0 to 3 of A, else `false`.
    /// - A circle P: `false` if A is not a line. For a line A, c is the centre of P (slot 53 with `true`). If A and O
    ///   intersect at x (`DCM2_lines_intersect`), L is the line through x with the direction of X (slot 52 with
    ///   `(true, true)`), and the result is `true` if the distance (`DCM2_gm_distance_to_point`) of c from A or from O
    ///   is more than its distance from L (`comisd` with `ja` and `setnbe`, thus a NaN gives `false`). Else, with the
    ///   projections pA and pO of c onto A and O (`DCM2_gm_projected_point`), the result is (pA − c) · (pO − c) < 0.
    /// - Each other type: `false`.
    ///
    /// # Panics
    ///
    /// For a line P and an ellipse A (slot 440 of the ellipse): task B.4.
    pub(crate) fn sym_top_self_symmetric(&self, a: Id<GNode>, o: Id<GNode>, p: Id<GNode>, axis: Id<GNode>) -> bool {
        let (tp, ta) = (self.geometry(p).kind.0, self.geometry(a).kind.0);
        let globals = self.bond_globals();
        let view = globals.view;
        match tp {
            0 if ta == 1 => {
                let (ga, go) = (self.bond_geometry(a), self.bond_geometry(o));
                !geometries_parallel(&ga, &go, globals.angular, &view)
                    || !geometries_perpendicular(&ga, &self.bond_geometry(axis), globals.angular, &view)
            }
            0 => ta == 2,
            1 if ta == 2 => {
                let line = self.bond_geometry(p);
                let c1 = self.bond_geometry(a).value(&view);
                let c2 = self.bond_geometry(o).value(&view);
                let p1 = ln_projected_point(c1, &line, &view);
                let p2 = ln_projected_point(c2, &line, &view);
                (p1 - c1).dot(p2 - c2) > 0.0
            }
            1 if ta == 3 => panic!(
                "DCM2_sym_top_self_symmetric (0xae92f0) of a line P and an ellipse A (slot 440) comes with task B.4"
            ),
            1 => ta == 0,
            2 if ta == 1 => {
                let c = self.bond_geometry(p).value(&view);
                let (ga, go) = (self.bond_geometry(a), self.bond_geometry(o));
                if let Some(x) = lines_intersect(&ga, &go, &view) {
                    let direction = self.bond_geometry(axis).line_direction(&view, true, true);
                    let line = BondGeometry::new(GeometryKind::LINE, GeometryValue::Line { point: x, direction });
                    let d1 = gm_distance_to_point(c, &ga, &view);
                    let d2 = gm_distance_to_point(c, &go, &view);
                    let d3 = gm_distance_to_point(c, &line, &view);
                    d1 > d3 || d2 > d3
                } else {
                    let pa = ln_projected_point(c, &ga, &view);
                    let po = ln_projected_point(c, &go, &view);
                    (pa - c).dot(po - c) < 0.0
                }
            }
            3 => matches!(ta, 0 | 1),
            _ => false,
        }
    }
}
