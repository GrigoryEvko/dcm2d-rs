//! The movement test of the auto-constrain: `DCM2_idimension_system::autocon_moved_on_evaluate(mL, mA)` (0x29d2b0).
//!
//! With `DCM_AUTOCON_CHECK_MOVEMENT_LEVEL_1`, the apply loops reject the candidates whose evaluate moved the model. The
//! test compares each geometry of the resolved list (+72) in the apply state 0 (the reads with `transformed` false, or
//! the state 0) with the same geometry in the state of the evaluate. mL and mA are the two tolerances of the movement
//! check, L and A the resolutions of the manager globals (+88 and +96).
//!
//! The call tree of the original:
//!
//! - `list_to_stacks` (0x29caf0): the five stacks of the points, the lines, the circles, the ellipses, and the splines
//!   of the list. A member list of a set (slot 26) gives its nodes in the same way. A point goes onto its stack only
//!   if the group of its coincident points (`JCEC_recurse`, 0x29ca10) has another relation.
//! - `collect_app_coi_points` (0x29c210): the points with an application COINCIDENT to a curve, in the order of the
//!   curve, with one point for each group of points nearer than mL.
//! - `ellipse_max_move_points` (0x29c790): the point of an ellipse where the tangent is parallel to the line through
//!   two coincident points (`DCM2_ellipse_turning_point` with a line, the port of the measure layer), and the point
//!   opposite to it.
//! - The ellipse with no coincident point and with no move of its centre: `DCM2_ellipse_turning_point` of two new
//!   ellipses of the two states (`ellipse_ellipse_tp`, the port of the measure layer).
//! - The splines: the evaluator of the curve at 4n + 1 parameters, before and after `DCM2_spline::set_from_computed`
//!   (or in the state 0 for a rigid spline).
//!
//! The tests run in this order, and the first move gives `true`:
//!
//! 1. L > mL: no test of the points. Then A > mA gives `false`. Else each point (from the top) moves by more than mL
//!    (slot 50), and A > mA skips the lines.
//! 2. The lines: the first line from the top with one coincident point or less (with L > mL, the top line with no
//!    point list). A change of its direction more than mA, or (with no coincident point) a move of its base point
//!    normal to the direction more than mL. Only that one line gets the test.
//! 3. L > mL gives `false` here.
//! 4. The circles from the top: three coincident points or more give no test. Two points give the two points of the
//!    circle on the normal of the line through the two points: a move of each one more than mL. Less than two points
//!    give the test |Δr| + |Δc| > mL, and that circle ends the walk.
//! 5. The ellipses from the top: five coincident points or more give no test. Two to four points give
//!    `ellipse_max_move_points` of each pair in the two states. Less than two points give the move of the centre,
//!    then the turning points of the two ellipses, and that ellipse ends the walk.
//! 6. The splines.

use std::collections::BTreeSet;

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_frustum::automatic::Automatic;

use super::super::System;
use super::super::nodes::{DNode, GNode};
use super::not_ported;
use crate::construct::geometry::{BondGeometry, ViewContext};
use crate::measure::dimension_points::HelpVector;
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::help_parameter::HelpParameter;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, nodes_of};
use crate::model::view::ApplyState;

/// The largest stack that the insertion sort of `d3_stl::sort` takes: 0x118 bytes, 35 pointers.
const INSERTION_LIMIT: usize = 35;

/// The five stacks of `list_to_stacks` (0x29caf0), each from the bottom: the last push is the top.
#[derive(Debug, Default)]
struct MoveStacks {
    /// The points (the type 0) whose group of coincident points has another relation
    points: Vec<Id<GNode>>,
    /// The lines (the type 1)
    lines: Vec<Id<GNode>>,
    /// The circles (the type 2)
    circles: Vec<Id<GNode>>,
    /// The ellipses (the type 3)
    ellipses: Vec<Id<GNode>>,
    /// The splines (the type 5)
    splines: Vec<Id<GNode>>,
}

impl MoveStacks {
    /// `true` if the five stacks are empty. O(1).
    fn is_empty(&self) -> bool {
        self.points.is_empty()
            && self.lines.is_empty()
            && self.circles.is_empty()
            && self.ellipses.is_empty()
            && self.splines.is_empty()
    }
}

/// The order function of `collect_app_coi_points` (0x29c210).
#[derive(Clone, Copy, Debug, PartialEq)]
enum CoiOrder {
    /// `order_fn_x` (0x295dc0): a larger x of the point (slot 50 with `true`) is first
    X,
    /// `order_fn_y` (0x295e20): a larger y is first
    Y,
    /// `order_fn_c` (0x296210): a smaller angle `atan2(y − cy, x − cx)` about the centre c of the curve is first
    Centre(Vec2),
}

/// The same context in the state 0: a read with `transformed` false of a geometry that is not a copy gives the value
/// of the read in the state 0.
const fn untransformed(ctx: &ViewContext) -> ViewContext {
    ViewContext {
        state: ApplyState(0),
        ..*ctx
    }
}

/// `D3U_vec2::operator!` (0xb5f1e0): (y, −x). O(1).
fn perpendicular(v: Vec2) -> Vec2 {
    Vec2::new(v.y, -v.x)
}

impl<F: Application + Automatic> System<F> {
    /// `DCM2_idimension_system::autocon_moved_on_evaluate(mL, mA)` (0x29d2b0). Refer to the module documentation.
    /// `candidates` holds the d nodes with the bit 4 of the v node word +228 (the candidates of the apply loop that
    /// the test is for). The result is `true` if the evaluate moved the model. O(n) in the nodes of the resolved
    /// list, plus O(b²) in the bonds of the curves.
    ///
    /// # Panics
    ///
    /// For more than 35 coincident points of a curve, for a read with `transformed` false of a copy, and for a spline
    /// that is a split child.
    pub(super) fn autocon_moved_on_evaluate(
        &mut self,
        p: Id<super::super::Partition>,
        movement: [f64; 2],
        candidates: &BTreeSet<Id<DNode>>,
    ) -> bool {
        let [ml, ma] = movement;
        self.use_g2(p);
        let mut stacks = MoveStacks::default();
        self.list_to_stacks(self.partitions[p].resolved, &mut stacks, candidates);
        if stacks.is_empty() {
            return false;
        }
        let (linear, angular) = (self.globals.resolutions.linear, self.globals.resolutions.angular);
        let coarse = linear > ml;
        let mut lines = true;
        if coarse {
            if angular > ma {
                return false;
            }
        } else {
            for &g in stacks.points.iter().rev() {
                if (self.move_position(g, true) - self.move_position(g, false)).length() > ml {
                    return true;
                }
            }
            lines = crate::branch::jbe(angular, ma);
        }
        if lines && !stacks.lines.is_empty() && self.autocon_line_moved(&stacks.lines, coarse, movement) {
            return true;
        }
        if coarse {
            return false;
        }
        if self.autocon_circle_moved(&stacks.circles, ml) {
            return true;
        }
        if self.autocon_ellipse_moved(p, &stacks.ellipses, ml) {
            return true;
        }
        self.autocon_spline_moved(p, &stacks.splines, ml)
    }

    /// The test of the splines (the decompiled lines 686 thru 793), from the top. O(k) evaluations for k control
    /// points of each spline.
    ///
    /// 1. n = 4 k for the k control points of the spline (slot 141), and the step (hi − lo) / n of its limits (slot
    ///    66).
    /// 2. A rigid spline (slot 24 of the node data) gets the apply state 0. The points of slot 61 (with `true` and the
    ///    side 2) at lo + i·step for i = 0 thru n. Then a rigid spline gets the state of the start again, and a spline
    ///    that is not rigid gets `DCM2_spline::set_from_computed` (0x5dd3b0): the "computed" copy of the state.
    /// 3. The points again: one point farther than mL from its first value gives `true`. A spline that is not rigid
    ///    gets `DCM2_spline::set_from_previous` (0x5dd310) before the result.
    ///
    /// # Panics
    ///
    /// For a split child (its node data is of the original).
    fn autocon_spline_moved(&mut self, p: Id<super::super::Partition>, splines: &[Id<GNode>], ml: f64) -> bool {
        for &g in splines.iter().rev() {
            assert!(
                self.split_original(g) == g,
                "the spline test of a split child in autocon_moved_on_evaluate (0x29d2b0) comes with task C.1fl"
            );
            let rigid = self.geometry(g).spline.as_deref().is_some_and(|s| s.rigidity == 0);
            let (count, limits) = {
                let geometry = self.bond_geometry(g);
                (geometry.spline_curve().curve.points.len(), geometry.spline_limits())
            };
            let n = i32::try_from(4 * count).unwrap_or(i32::MAX);
            let step = (limits.hi - limits.lo) / f64::from(n);
            let points = |s: &Self| -> Vec<Vec2> {
                let view = s.bond_globals().view;
                let geometry = s.bond_geometry(g);
                (0..=n)
                    .map(|i| {
                        geometry
                            .spline_evaluator(&view, f64::from(i) * step + limits.lo, true, 2)
                            .point
                    })
                    .collect()
            };
            let saved = self.globals.apply_state;
            if rigid {
                self.set_apply_transforms(p, ApplyState(0));
            }
            let before = points(self);
            if rigid {
                self.set_apply_transforms(p, saved);
            } else {
                let index = crate::system::spline_regenerate::computed_index(self.globals.apply_state);
                let spline = self.spline_mut(g);
                spline.curve = spline.computed[index].clone();
                spline.update_limits();
            }
            let view = self.bond_globals().view;
            let moved = {
                let geometry = self.bond_geometry(g);
                before.iter().enumerate().any(|(i, &q)| {
                    let t = f64::from(i32::try_from(i).unwrap_or(i32::MAX)) * step + limits.lo;
                    (geometry.spline_evaluator(&view, t, true, 2).point - q).length() > ml
                })
            };
            if !rigid {
                let spline = self.spline_mut(g);
                spline.curve = spline.previous.clone();
            }
            if moved {
                return true;
            }
        }
        false
    }

    /// `list_to_stacks(list, P, L, C, E, S)` (0x29caf0): the walk of `list` from the head. A node that is not an
    /// application node (slot 57) or that is fixed (+140 is 0) has no effect. A line, a circle, an ellipse, or a
    /// spline goes onto its stack. A node of another type with a member list (slot 26) gives the walk of that list,
    /// with its own flags. A point goes onto its stack if it has the flag A. A point with no flag gets
    /// `JCEC_recurse`: its group gets the flag A if the group has another relation, else the flag B, and the point
    /// goes onto its stack with the flag A. O(n + b) in the nodes and their bonds.
    fn list_to_stacks(&self, list: Id<NodeList<GNode>>, stacks: &mut MoveStacks, candidates: &BTreeSet<Id<DNode>>) {
        let mut flag_a: BTreeSet<Id<GNode>> = BTreeSet::new();
        let mut flag_b: BTreeSet<Id<GNode>> = BTreeSet::new();
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            if self.non_application_node(g) || self.g_nodes[g].fixed.0 == 0 {
                continue;
            }
            match self.geometry(g).kind {
                GeometryKind::POINT => {
                    if flag_b.contains(&g) {
                        continue;
                    }
                    if !flag_a.contains(&g) {
                        let mut group = BTreeSet::new();
                        let mut other = false;
                        self.jcec_recurse(g, &mut group, &mut other, candidates);
                        if other {
                            flag_a.extend(group);
                        } else {
                            flag_b.extend(group);
                            continue;
                        }
                    }
                    stacks.points.push(g);
                }
                GeometryKind::LINE => stacks.lines.push(g),
                GeometryKind::CIRCLE => stacks.circles.push(g),
                GeometryKind::ELLIPSE => stacks.ellipses.push(g),
                GeometryKind::SPLINE => stacks.splines.push(g),
                _ => {
                    if let Some(data) = self.g_nodes[g].app_set.as_deref() {
                        self.list_to_stacks(data.members, stacks, candidates);
                    }
                }
            }
        }
    }

    /// `JCEC_recurse(g, flag, &other)` (0x29ca10): `g` gets the flag, then each bond of `g` from the head whose other
    /// node has no flag: a CONCENTRIC to a circle, an ellipse, or the type 12 has no effect. A d node with the bit 0 of
    /// +296 that is not a candidate gives the recursion into the other node. Each other d node sets `other`. O(n + b)
    /// in the group and its bonds.
    fn jcec_recurse(
        &self,
        g: Id<GNode>,
        group: &mut BTreeSet<Id<GNode>>,
        other: &mut bool,
        candidates: &BTreeSet<Id<DNode>>,
    ) {
        group.insert(g);
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let partner = self.bond_partner_g(h);
            if group.contains(&partner) {
                continue;
            }
            let d = self.bonds[h].d_node;
            let concentric_curve = self.d_nodes[d].kind == ConstraintKind::CONCENTRIC
                && matches!(self.geometry(partner).kind.0, 2 | 3 | 12);
            if concentric_curve {
                continue;
            }
            if self.d_nodes[d].flags & 1 != 0 && !candidates.contains(&d) {
                self.jcec_recurse(partner, group, other, candidates);
            } else {
                *other = true;
            }
        }
    }

    /// The view of a read with `transformed`: the present state, or the state 0. O(1).
    fn move_view(&self, transformed: bool) -> ViewContext {
        let view = self.bond_globals().view;
        if transformed { view } else { untransformed(&view) }
    }

    /// The geometry of `g` for a read with `transformed` false: a copy reads its own transforms, which has no port
    /// here. O(1).
    fn move_geometry(&self, g: Id<GNode>, transformed: bool) -> BondGeometry<'_> {
        let geometry = self.bond_geometry(g);
        assert!(
            transformed || !geometry.copy,
            "a read with transformed false of a copy in autocon_moved_on_evaluate (0x29d2b0) comes with task C.1fl"
        );
        geometry
    }

    /// Slot 50 of a point (`point_position(transformed)`), as the module reads it. O(1).
    fn move_position(&self, g: Id<GNode>, transformed: bool) -> Vec2 {
        let view = self.move_view(transformed);
        self.move_geometry(g, transformed).value(&view)
    }

    /// The test of the lines (the decompiled lines 233 thru 309). O(b²) in the bonds of the lines.
    fn autocon_line_moved(&self, lines: &[Id<GNode>], coarse: bool, movement: [f64; 2]) -> bool {
        let [ml, ma] = movement;
        let chosen = if coarse {
            lines.last().map(|&l| (l, 0))
        } else {
            lines.iter().rev().find_map(|&l| {
                let count = self.collect_app_coi_points(l, ml).len();
                (count <= 1).then_some((l, count))
            })
        };
        let Some((l, count)) = chosen else {
            return false;
        };
        let (view0, view1) = (self.move_view(false), self.move_view(true));
        let (g0, g1) = (self.move_geometry(l, false), self.move_geometry(l, true));
        let d0 = g0.line_direction(&view1, false, true);
        let d1 = g1.line_direction(&view1, true, true);
        if d1.cross(d0).abs() > ma {
            return true;
        }
        if count == 1 {
            return false;
        }
        let d0 = g0.line_direction(&view1, false, true);
        let b0 = g0.line_base_point(&view0);
        let b1 = g1.line_base_point(&view1);
        (b1 - b0).cross(d0).abs() > ml
    }

    /// The test of the circles (the decompiled lines 314 thru 425). O(b²) in the bonds of the circles.
    fn autocon_circle_moved(&self, circles: &[Id<GNode>], ml: f64) -> bool {
        let (view0, view1) = (self.move_view(false), self.move_view(true));
        for &c in circles.iter().rev() {
            let points = self.collect_app_coi_points(c, ml);
            if points.len() > 2 {
                continue;
            }
            let (g0, g1) = (self.move_geometry(c, false), self.move_geometry(c, true));
            if points.len() == 2 {
                // The stack data from index 0: the last push first.
                let (a, b) = (points[1], points[0]);
                let normal = |view: &ViewContext, transformed: bool| {
                    let pa = self.move_geometry(a, transformed).value(view);
                    let pb = self.move_geometry(b, transformed).value(view);
                    perpendicular((pb - pa).normalised())
                };
                let n0 = normal(&view0, false);
                let n1 = normal(&view1, true);
                let (c0, c1) = (g0.value(&view0), g1.value(&view1));
                let (r0, r1) = (g0.radius(&view0), g1.radius(&view1));
                let (q0, q1) = (c0 - n0 * r0, c0 + n0 * r0);
                let (s0, s1) = (c1 - n1 * r1, c1 + n1 * r1);
                let d1 = (s0 - q0).length();
                let d2 = (s1 - q1).length();
                if d1.abs() > ml && d2.abs() > ml {
                    return true;
                }
                continue;
            }
            let (c0, c1) = (g0.value(&view0), g1.value(&view1));
            let distance = (c1 - c0).length();
            let (r1, r0) = (g1.radius(&view1), g0.radius(&view0));
            return (r1 - r0).abs() + distance > ml;
        }
        false
    }

    /// The test of the ellipses (the decompiled lines 427 thru 684). O(b²) in the bonds of the ellipses, plus the
    /// turning points.
    fn autocon_ellipse_moved(&mut self, p: Id<super::super::Partition>, ellipses: &[Id<GNode>], ml: f64) -> bool {
        for &e in ellipses.iter().rev() {
            let points = self.collect_app_coi_points(e, ml);
            if points.len() > 4 {
                continue;
            }
            if points.len() > 1 {
                // The stack data from index 0: the last push first.
                let data: Vec<Id<GNode>> = points.iter().rev().copied().collect();
                for i in 0..data.len() {
                    for &b in &data[i + 1..] {
                        let a = data[i];
                        let saved = self.globals.apply_state;
                        self.set_apply_transforms(p, ApplyState(0));
                        let first = self.ellipse_max_move_points(e, a, b);
                        self.set_apply_transforms(p, saved);
                        let second = self.ellipse_max_move_points(e, a, b);
                        let moved = match (first, second) {
                            (Some((p0, q0)), Some((p1, q1))) => {
                                (p1 - p0).length().abs() > ml && (q1 - q0).length().abs() > ml
                            }
                            (Some(_), None) | (None, Some(_)) => true,
                            (None, None) => false,
                        };
                        if moved {
                            return true;
                        }
                    }
                }
                continue;
            }
            return self.autocon_free_ellipse_moved(e, ml);
        }
        false
    }

    /// The test of an ellipse with less than two coincident points (the decompiled lines 519 thru 684). O(1) plus 16
    /// turning points.
    ///
    /// 1. The centre c, the direction d (normalised), and the radii a and b of the ellipse in each state (slots 55 thru
    ///    58 with `false`, then with `true`). |c1 − c0| > mL gives `true`.
    /// 2. Two new ellipses `DCM2_ellipse(null, c, d, a, b)` of the two states, each with a help point. The four points
    ///    c0 + a0·d0, c0 + b0·(d0.y, −d0.x), c0 − a0·d0, and c0 − b0·(d0.y, −d0.x) of the first ellipse. The points of
    ///    the second ellipse that the original computes are not read: the two loops walk the four points of the first
    ///    ellipse (the pointers at `rbp-27D0h` and `rbp-27C0h` both start at `rbp-2790h`).
    /// 3. For each point pi (the outer loop) and each point pj (the inner loop): the first help point gets
    ///    `new_vector(pi)`, the second `new_vector(pj)`, and `DCM2_ellipse_turning_point` of the two ellipses
    ///    (`ellipse_ellipse_tp`). A turning point with the two unit tangents (slot 61) at the two parameters not in
    ///    opposite directions (0 > n0 · n1 is false) and the two points farther than mL apart gives `true`.
    /// 4. Else `false`.
    fn autocon_free_ellipse_moved(&self, e: Id<GNode>, ml: f64) -> bool {
        let globals = self.bond_globals();
        let view = globals.view;
        let (g0, g1) = (self.move_geometry(e, false), self.move_geometry(e, true));
        let read = |g: &BondGeometry, transformed: bool| {
            (
                g.ellipse_centre(&view, transformed),
                g.ellipse_direction(&view, transformed, true),
                g.ellipse_major_radius(&view, transformed),
                g.ellipse_minor_radius(&view, transformed),
            )
        };
        let (c0, d0, a0, b0) = read(&g0, false);
        let (c1, d1, a1, b1) = read(&g1, true);
        // `comisd` with `ja` at 0x29e4cf: a NaN length goes on to the turning points.
        if (c1 - c0).length() > ml {
            return true;
        }
        let ellipse = |centre: Vec2, direction: Vec2, major_radius: f64, minor_radius: f64| {
            BondGeometry::new(
                GeometryKind::ELLIPSE,
                GeometryValue::Ellipse {
                    centre,
                    direction,
                    major_radius,
                    minor_radius,
                },
            )
        };
        let (e0, e1) = (ellipse(c0, d0, a0, b0), ellipse(c1, d1, a1, b1));
        let normal = perpendicular(d0);
        let points = [c0 + d0 * a0, c0 + normal * b0, c0 - d0 * a0, c0 - normal * b0];
        let state = view.state;
        let new_vector = |g: &BondGeometry, v: Vec2| {
            let mut help = HelpParameter::new(false);
            help.base = crate::construct::ellipse::ellipse_parameter(g, v - g.ellipse_centre(&view, true), &globals);
            help
        };
        for &pi in &points {
            for &pj in &points {
                let (h0, h1) = (new_vector(&e0, pi), new_vector(&e1, pj));
                let (found, t0, t1) = crate::construct::ellipse_near::ellipse_ellipse_tp(
                    &e0,
                    &e1,
                    h0.parameter(state, true),
                    h1.parameter(state, true),
                    &globals,
                );
                if !found {
                    continue;
                }
                let mut h0 = h0;
                let mut h1 = h1;
                let limits = crate::model::help_parameter::ParametricLimits::ELLIPSE;
                h0.new_parameter(t0, limits, globals.epsilon);
                h1.new_parameter(t1, limits, globals.epsilon);
                let q0 = e0.ellipse_evaluator(&view, h0.parameter(state, true), true);
                let q1 = e1.ellipse_evaluator(&view, h1.parameter(state, true), true);
                let (n1, n0) = (q1.first.normalised(), q0.first.normalised());
                if crate::branch::jbe(0.0, n0.dot(n1)) && (q1.point - q0.point).length() > ml {
                    return true;
                }
            }
        }
        false
    }

    /// `ellipse_max_move_points(E, A, B, &p, &q, g2, globals)` (0x29c790) in the present state: the line through the
    /// two points (slot 50 with `true`) with the direction B − A, the help parameter of E with `new_vector(A)`
    /// (`DCM2_ellipse_parameter` of A minus the centre, slot 55 with `true`), and `DCM2_ellipse_turning_point` of E
    /// and the line. The result is the point p of the help parameter (`vector(true)`) and q = p + 2 (c − p), or
    /// `None` if the turning point failed. O(1).
    fn ellipse_max_move_points(&self, e: Id<GNode>, a: Id<GNode>, b: Id<GNode>) -> Option<(Vec2, Vec2)> {
        let globals = self.bond_globals();
        let view = globals.view;
        let pa = self.move_geometry(a, true).value(&view);
        let pb = self.move_geometry(b, true).value(&view);
        let line = BondGeometry::new(
            GeometryKind::LINE,
            GeometryValue::Line {
                point: pa,
                direction: pb - pa,
            },
        );
        let ellipse = self.move_geometry(e, true);
        let mut he = HelpParameter::new(false);
        let centre = ellipse.ellipse_centre(&view, true);
        he.base = crate::construct::ellipse::ellipse_parameter(&ellipse, pa - centre, &globals);
        let start = he;
        let mut hl = HelpVector::default();
        let ok =
            crate::construct::ellipse::ellipse_line_turning_point(&ellipse, &start, &line, &mut he, &mut hl, &globals);
        if !ok {
            return None;
        }
        let p = crate::construct::ellipse::help_parameter_point(&ellipse, &he, &view);
        let c = ellipse.ellipse_centre(&view, true);
        let q = p + (c - p) * 2.0;
        Some((p, q))
    }

    /// `collect_app_coi_points(g, stack, mL)` (0x29c210): the points with an application COINCIDENT to `g`, as the
    /// pushes onto the output stack (the last push is the top). O(b²) in the bonds of `g`.
    ///
    /// 1. Each bond of `g` from the head whose d node is a COINCIDENT that is not a system d node (slot 129 with
    ///    `false`) and whose other node is a point goes onto a local stack.
    /// 2. The local stack (from the top) gets the insertion sort of `d3_stl::sort` with the order of the curve: a line
    ///    with the x of its direction (slot 52 with `true, true`) at 0.1 or more gives [`CoiOrder::X`], else
    ///    [`CoiOrder::Y`]. A circle (the types 2 and 12) or an ellipse gives [`CoiOrder::Centre`] with its centre
    ///    (slot 53 or slot 55 with `true`). Each other type gives [`CoiOrder::X`].
    /// 3. The first point goes onto the output. Each later point that is not nearer than mL to the last output (and,
    ///    for the centre order, not nearer than mL to the first point) goes onto the output.
    ///
    /// # Panics
    ///
    /// For more than 35 points (the introsort with a random pivot).
    fn collect_app_coi_points(&self, g: Id<GNode>, ml: f64) -> Vec<Id<GNode>> {
        let mut local = Vec::new();
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let d = self.bonds[h].d_node;
            if self.d_nodes[d].kind != ConstraintKind::COINCIDENT || self.d_system(d) {
                continue;
            }
            let partner = self.bond_partner_g(h);
            if self.geometry(partner).kind == GeometryKind::POINT {
                local.push(partner);
            }
        }
        let mut data: Vec<Id<GNode>> = local.into_iter().rev().collect();
        let view = self.move_view(true);
        let geometry = self.move_geometry(g, true);
        let order = match geometry.kind.0 {
            1 => {
                let d = geometry.line_direction(&view, true, true);
                if d.x >= 0.1 { CoiOrder::X } else { CoiOrder::Y }
            }
            2 | 12 => CoiOrder::Centre(geometry.value(&view)),
            3 => CoiOrder::Centre(geometry.ellipse_centre(&view, true)),
            _ => CoiOrder::X,
        };
        let position = |n: Id<GNode>| self.move_position(n, true);
        if data.len() > INSERTION_LIMIT {
            not_ported(
                "the introsort of more than 35 coincident points in collect_app_coi_points (d3_stl::sort)",
                0x29_c210,
            );
        }
        let less = |x: Id<GNode>, y: Id<GNode>| -> bool {
            let (px, py) = (position(x), position(y));
            match order {
                CoiOrder::X => px.x > py.x,
                CoiOrder::Y => px.y > py.y,
                CoiOrder::Centre(c) => {
                    let ax = d3u::maths::atan2(px.y - c.y, px.x - c.x);
                    d3u::maths::atan2(py.y - c.y, py.x - c.x) > ax
                }
            }
        };
        for i in 1..data.len() {
            let x = data[i];
            let mut j = i;
            while j > 0 && less(x, data[j - 1]) {
                data[j] = data[j - 1];
                j -= 1;
            }
            data[j] = x;
        }
        let mut out = Vec::new();
        let Some(&first) = data.first() else {
            return out;
        };
        out.push(first);
        let mut last = first;
        let mut i = 1;
        'points: while i < data.len() {
            let mut candidate = data[i];
            i += 1;
            loop {
                if ml > (position(candidate) - position(last)).length() {
                    continue 'points;
                }
                if !matches!(order, CoiOrder::Centre(_)) || ml <= (position(candidate) - position(first)).length() {
                    out.push(candidate);
                    last = candidate;
                    continue 'points;
                }
                if i >= data.len() {
                    break 'points;
                }
                candidate = data[i];
                i += 1;
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::*;
    use crate::system::test_app::{Shape, TestApp};

    /// A line along x and the points of `points`, each with an application COINCIDENT to the line. Return the system,
    /// the line, and the points.
    fn line_with_points(points: &[[f64; 2]]) -> (System<TestApp>, Id<GNode>, Vec<Id<GNode>>) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        for (k, &p) in points.iter().enumerate() {
            app.shapes.insert(k + 2, Shape::Point(p));
            app.dimensions.insert(k + 100, (DType::Coincident, 0.0));
        }
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let line = s.add_g(AppPtr::from_addr(1)).expect("a line");
        let nodes: Vec<Id<GNode>> = (0..points.len())
            .map(|k| s.add_g(AppPtr::from_addr(k + 2)).expect("a point"))
            .collect();
        for (k, &p) in nodes.iter().enumerate() {
            s.add_d(AppPtr::from_addr(k + 100), line, p).expect("a coincident");
        }
        (s, line, nodes)
    }

    #[test]
    fn perpendicular_turns_a_vector_by_minus_a_right_angle() {
        assert_eq!(perpendicular(Vec2::new(1.0, 2.0)), Vec2::new(2.0, -1.0));
    }

    /// The coincident points of a line with a direction x of 0.1 or more come with the larger x first, and a point
    /// nearer than mL to the last output point is not an output.
    #[test]
    fn the_coincident_points_of_a_line_come_by_x_and_the_near_points_merge() {
        let (s, line, p) = line_with_points(&[[1.0, 0.0], [3.0, 0.0], [1.0 + 1.0e-9, 0.0], [-2.0, 0.0]]);
        assert_eq!(s.collect_app_coi_points(line, 1.0e-6), vec![p[1], p[2], p[3]]);
        assert_eq!(
            s.collect_app_coi_points(line, 10.0),
            vec![p[1]],
            "each point is nearer than mL to the first"
        );
    }

    /// A point whose group of coincident points has no other relation does not go onto the point stack: `JCEC_recurse`
    /// walks the COINCIDENT d nodes with the bit 0 of +296 only. A d node with no such bit is another relation.
    #[test]
    fn jcec_recurse_finds_another_relation_at_a_plain_coincident() {
        let (s, line, p) = line_with_points(&[[1.0, 0.0]]);
        let (mut group, mut other) = (BTreeSet::new(), false);
        s.jcec_recurse(p[0], &mut group, &mut other, &BTreeSet::new());
        assert!(group.contains(&p[0]));
        let bond = nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[p[0]].bonds)[0];
        let flagged = s.d_nodes[s.bonds[bond].d_node].flags & 1 != 0;
        assert_eq!(other, !flagged);
        assert_eq!(group.contains(&line), flagged);
    }
}
