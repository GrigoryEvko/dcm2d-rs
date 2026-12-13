//! Slot 89 of a `DCM2_normal_d_node`: `prepare_for_resolve(true, null, null)` (0x743750), which changes the NORMAL
//! into internal nodes before the resolve.
//!
//! For each end of the NORMAL, `construct_half` (0x7426a0) gives a line T through the foot point of the normal: a
//! line end is its own T. A circle end gets a new point P at the help point, a new line T through P along the tangent,
//! and three support d nodes: a COINCIDENT of the circle and P, a TANGENT of the circle and T (each with a
//! `DCM2_help_point_dimension` that holds the help point on the circle), and a COINCIDENT of P and T. Then the two T
//! lines get a PERPENDICULAR, the two foot points (P, or T for a line end) get a COINCIDENT, and the NORMAL gets the
//! status `REDUNDANT` with two passive bonds. The solve sees only the internal nodes.
//!
//! Measured with `gdb` in the wide session of the seed 19711 (a line and a circle, option 10290 at 1):
//! `get_help_points`, `normal_rotation` (1), `relax_normal_parameters` with `DCM2_gm_intersection_point` (1), the two
//! `construct_half`, `find_existing_point`, `find_existing_fixed_point`, `refine_construction_data` (0), then two
//! `DCM2_help_point_dimension` constructors and five `DCM2_normal_support_d_node` constructors.
//!
//! A curve end (an ellipse, a spline, or another parametric curve) has a help parameter: P is the point of the curve
//! at the parameter, T goes along the tangent there, and the p nodes of the COINCIDENT and the TANGENT supports get
//! an EQUAL_PARAMETER d node in place of the COINCIDENT of P and T (refer to [`super::normal_help`]). `gdb` measured
//! the bits of P and of the direction of T in the wide sessions of the seeds 19533 (an ellipse) and 3496 (a spline).

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::nodes::{DNode, GNode, Geometry};
use super::normal::{NormalIg, NormalPart};
use super::normal_help::{EndHelp, curve_limits, line_and_curve};
use super::p_node::{PNode, not_ported};
use super::{Partition, System};
use crate::construct::spline_root::{PN_DEFAULT, parametric_point};
use crate::measure::dimension_points::{
    HelpVector, gm_near_point_with_globals, gm_projected_point, help_point_available,
};
use crate::measure::turning_point::{
    TurningGlobals, TurningPoints, circle_circle_normal_np, gm_normal_tp, gm_turning_point,
};
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::help_parameter::{HelpParameter, ParameterEnd};
use crate::model::help_vector::VectorEnd;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, move_to_list};
use crate::model::status::NodeStatus;

/// The normal alignment `DCM_NORM_ALIGN_FREE` (3).
const NORM_ALIGN_FREE: i32 = 3;
/// The option key 10290: 1 for `DCM_OP_NORMAL_ROTATION`.
const NORMAL_OPTION: i32 = 10_290;

/// Return `true` for a circle (2) or a fixed-radius circle (12).
fn is_circle(kind: GeometryKind) -> bool {
    matches!(kind.0, 2 | 12)
}

/// `DCM2_circ_line_intersection(circle, line, h, out_c, out_l, null)` (0x5c53b0): the intersection of a circle and a
/// line nearest the help point `h` of the circle, or `None` if the line is farther than r + L from the centre. O(1).
///
/// With c the centre (slot 53), r the radius (slot 54), q the base point (slot 51), and d the unit direction (slot 52)
/// of the line, s = (c − q) × d. If |s| > L + r (`jbe` on `|s| <= L + r`), the result is `None`. If |s| > r − L, the
/// line is tangent: the point is c − s·(d.y, −d.x). Else f = c − s·(d.y, −d.x) and k = sqrt(r² − s²) give the two
/// points f + k·d and f − k·d. The point on the side of h along d ((h − c)·d and (p − c)·d of the same sign) is the
/// result: a product less than 0 gives f − k·d.
pub(crate) fn circ_line_intersection(c: Vec2, r: f64, q: Vec2, d: Vec2, h: Vec2, linear: f64) -> Option<Vec2> {
    let s = (c - q).cross(d);
    let m = s.abs();
    if !crate::branch::jbe(m, linear + r) {
        return None;
    }
    let n = Vec2::new(d.y, -d.x);
    if m > r - linear {
        return Some(c - n * s);
    }
    let k = d3u::maths::sqrt(r * r - s * s);
    let foot = c - n * s;
    let (plus, minus) = (foot + d * k, foot - d * k);
    let side = (h - c).dot(d);
    Some(if (plus - c).dot(d) * side < 0.0 { minus } else { plus })
}

/// `DCM2_circ_circ_intersection(c1, c2, h, out1, out2, null)` (0x5c57b0): the intersection of two circles nearest the
/// side of the help point `h`, or `None`. O(1).
///
/// With the centres c1 and c2 (slot 53), the radii r1 and r2 (slot 54), d = |c1 − c2|, and L the linear resolution:
/// the result is `None` if d is more than r1 + r2 + L, or if d is less than |r1 − r2| − L or less than L. Else with
/// a = (d² − (r1 + r2)(r1 − r2)) / d² · 0.5, the point m = a·c1 + (1 − a)·c2. If d is more than r1 + r2 − L, or if
/// |r1 − r2| + L is more than d, the circles touch, and the result is m. Else k = sqrt(0.25·(r1 − r2 + d)·(r1 + r2 − d)
/// ·(r2 + d − r1)·(r1 + d + r2) / d²), and the points are m ± (k / d)·!(c1 − c2), with ! = (y, −x). The result is the
/// point with the minus sign if (h − m) × (c1 − c2) is less than 0, else the point with the plus sign.
pub(crate) fn circ_circ_intersection(
    (c1, r1): (Vec2, f64),
    (c2, r2): (Vec2, f64),
    h: Vec2,
    linear: f64,
) -> Option<Vec2> {
    let d = (c1 - c2).length();
    // The tests of the original are `<=` of C: a NaN distance gives `None`.
    let at_most = |a: f64, b: f64| a <= b;
    if !at_most(d, r1 + r2 + linear) {
        return None;
    }
    let difference = (r1 - r2).abs();
    if !(at_most(difference - linear, d) && at_most(linear, d)) {
        return None;
    }
    let sum = r1 + r2;
    let a = (d * d - sum * (r1 - r2)) / (d * d) * 0.5;
    let m = c1 * a + c2 * (1.0 - a);
    if d > sum - linear || difference + linear > d {
        return Some(m);
    }
    let k = d3u::maths::sqrt(0.25 * (r1 - r2 + d) * (sum - d) * (r2 + d - r1) * (r1 + d + r2) / (d * d));
    let w = c1 - c2;
    let n = Vec2::new(w.y, -w.x) * (k / d);
    let (plus, minus) = (m + n, m - n);
    Some(if (h - m).cross(c1 - c2) < 0.0 { minus } else { plus })
}

/// The point and the line of one half of a normal: the results `a6` and `a7` of `construct_half` (0x7426a0).
struct Half {
    /// The new point P on a curve end, or `None` for a line end
    point: Option<Id<GNode>>,
    /// The line T: the end itself for a line, else the new tangent line
    line: Id<GNode>,
}

impl<F: Application> System<F> {
    /// Return the fields of the normal class of `d` for a change. O(1).
    ///
    /// # Panics
    ///
    /// If `d` is not a normal d node.
    pub(super) fn normal_class_mut(&mut self, d: Id<DNode>) -> &mut super::normal::NormalClass {
        match &mut self.d_nodes[d].normal {
            Some(NormalPart::Normal(class)) => class,
            _ => panic!("the d node {d:?} is not a normal d node"),
        }
    }

    /// `DCM2_normal_d_node::normal_rotation()` (0x73eff0): `true` if option 10290 is 1, the node is not a system node
    /// (slot 129 with false), and the data flag 0x20 (the PGM frustum) is clear. O(1).
    pub(crate) fn normal_rotation(&self, d: Id<DNode>) -> bool {
        if self.globals.options.get(NORMAL_OPTION) != 1 || self.d_is_system(d) {
            return false;
        }
        self.d_nodes[d].data.flags & crate::model::dimension::flags::VALUE_ARGUMENT == 0
    }

    /// Return `true` if the d node is in the system dimension list of its partition: slot 129
    /// (`DCM2_d_node::system(false)`, 0x3fe2b0). O(1).
    fn d_is_system(&self, d: Id<DNode>) -> bool {
        let p = self.partition_of_d(d);
        self.d_nodes[d].links.list_field() == Some(self.partitions[p].system_dimensions)
    }

    /// `DCM2_normal_d_node::get_help_points(h1, h2, nr, relax)` (0x73fa20) of the NORMAL `d`: the help points of the
    /// two ends, in the sequence of the bonds. A line and a circle go to [`Self::normal_help_points`], and a line and
    /// a parametric curve to [`Self::curve_normal_help_points_with_result`]. O(k) in the iterations of a solve.
    ///
    /// # Panics
    ///
    /// For two ends that are not a line and a circle or a parametric curve (tasks B.3 and B.4), and for the panics of
    /// the two functions.
    pub(super) fn normal_get_help_points(&self, d: Id<DNode>, relax: bool) -> [EndHelp; 2] {
        self.normal_get_help_points_with_result(d, relax).0
    }

    /// [`Self::normal_get_help_points`] with the result of `get_help_points` (0x73fa20): the result of
    /// `DCM2_gm_normal_tp` for a line and a circle, and of [`Self::curve_normal_help_points_with_result`] for a line
    /// and a curve. `None` for the paths of `relax` with `normal_rotation`, whose result the port does not have.
    /// O(k) in the iterations of a solve.
    ///
    /// # Panics
    ///
    /// As [`Self::normal_get_help_points`].
    pub(super) fn normal_get_help_points_with_result(&self, d: Id<DNode>, relax: bool) -> ([EndHelp; 2], Option<bool>) {
        let [g1, g2] = self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node);
        let (k1, k2) = (self.geometry(g1).kind, self.geometry(g2).kind);
        if is_circle(k1) && is_circle(k2) {
            let (points, result) = self.circle_circle_normal_help_points(d, relax);
            return (points.map(EndHelp::Vector), result);
        }
        if (k1 == GeometryKind::LINE && is_circle(k2)) || (k2 == GeometryKind::LINE && is_circle(k1)) {
            let (points, result) = self.normal_help_points(d, relax);
            return (points.map(EndHelp::Vector), result);
        }
        assert!(
            line_and_curve(self, d).is_some(),
            "DCM2_normal_d_node::get_help_points (0x73fa20) of the geometry types {} and {} comes with tasks B.3 and \
             B.4",
            k1.0,
            k2.0
        );
        self.curve_normal_help_points_with_result(d, relax)
    }

    /// `DCM2_normal_d_node::get_help_points(h1, h2, nr, relax)` (0x73fa20) for a line and a circle, in each sequence:
    /// the foot points of the normal on the two ends. O(1).
    ///
    /// The help point of the circle end is `DCM2_dim_end::dm_help_point` of its end (the cached help point, projected
    /// onto the circle). The help point of the line end starts at the base point of the line (slot 169), and then
    /// gets the projection of the help point of the circle onto the line (`DCM2_gm_projected_point`). With `relax`
    /// and `normal_rotation`, `relax_normal_parameters` (0x73d850) moves the two help points to the intersection of the
    /// line and the circle nearest the help point of the circle (`DCM2_circ_line_intersection`), or, with no
    /// intersection, to the turning points (`DCM2_gm_turning_point`). Without it, `DCM2_gm_normal_tp` (the p node side
    /// is 2) with the two geometries in the sequence of the bonds gives them. The nr information of a line and a circle
    /// has no discontinuity.
    ///
    /// # Panics
    ///
    /// For a circle end with no help point (task B.4).
    ///
    /// The second result is the result of `DCM2_gm_normal_tp`, or `None` for the path of `relax` with
    /// `normal_rotation` (`relax_normal_parameters`, whose result `prepare_for_resolve` does not read).
    fn normal_help_points(&self, d: Id<DNode>, relax: bool) -> ([Vec2; 2], Option<bool>) {
        let [b1, b2] = self.d_nodes[d].bonds;
        let [g1, g2] = [b1, b2].map(|h| self.bonds[h].g_node);
        let circle_first = is_circle(self.geometry(g1).kind);
        let (circle_bond, line, circle) = if circle_first { (b1, g2, g1) } else { (b2, g1, g2) };
        let Some(hc) = self.circle_end_help_point(circle_bond) else {
            return self.normal_help_points_without_help(d, relax, circle_first, line, circle);
        };
        let globals = self.bond_globals();
        let view = &globals.view;
        let (gl, gc) = (self.bond_geometry(line), self.bond_geometry(circle));
        let base = gl.value(view);
        let (projected, failed) = gm_projected_point(hc, &gl, &globals);
        let hl = if failed { base } else { projected };
        let turning = TurningGlobals {
            view,
            linear: globals.linear,
            flip: globals.circle_help_points,
            bond: Some(&globals),
        };
        if !(relax && self.normal_rotation(d)) {
            // `DCM2_gm_normal_tp(g1, h1, g2, h2, h1, h2, nr)` with the geometries in the sequence of the bonds.
            let (mut h1, mut h2) = (HelpVector::default(), HelpVector::default());
            h1.new_vector(if circle_first { hc } else { hl });
            h2.new_vector(if circle_first { hl } else { hc });
            let (mut o1, mut o2) = (h1, h2);
            let (b1, b2) = if circle_first { (&gc, &gl) } else { (&gl, &gc) };
            let points = TurningPoints {
                h1: &h1,
                h2: &h2,
                out1: &mut o1,
                out2: &mut o2,
            };
            let result = gm_normal_tp(b1, b2, points, turning);
            return ([o1.vector(view.state, true), o2.vector(view.state, true)], Some(result));
        }
        let (c, r) = (gc.value(view), gc.radius(view));
        let (q, dir) = (gl.line_base_point(view), gl.line_direction(view, true, true));
        let (hl, hc) = match circ_line_intersection(c, r, q, dir, hc, globals.linear) {
            Some(x) => (x, x),
            None => {
                let (mut h1, mut h2) = (HelpVector::default(), HelpVector::default());
                h1.new_vector(hl);
                h2.new_vector(hc);
                let (mut o1, mut o2) = (h1, h2);
                let points = TurningPoints {
                    h1: &h1,
                    h2: &h2,
                    out1: &mut o1,
                    out2: &mut o2,
                };
                let _ = gm_turning_point(&gl, &gc, points, turning);
                (o1.vector(view.state, true), o2.vector(view.state, true))
            }
        };
        (if circle_first { [hc, hl] } else { [hl, hc] }, None)
    }

    /// `DCM2_normal_d_node::get_help_points(h1, h2, nr, relax)` (0x73fa20) for two circles C1 and C2. The nr
    /// information of two circles has no discontinuity, and the parameter node of a circle is null. O(k) in the
    /// iterations of the solve.
    ///
    /// - Two ends with help points (`DCM2_dim_end::dm_help_point`): `DCM2_gm_normal_tp(C1, h1, C2, h2, h1, h2, nr)`
    ///   (`LABEL_5`), which goes to the case of two circles of `circle_normal_tp` (0x5cf9d0).
    /// - One end with a help point: the other help point gets the position of its circle (slot 169), then the
    ///   projection of the help point onto its circle (`DCM2_gm_projected_point`) if the projection does not fail.
    ///   Then `DCM2_gm_normal_tp` as above.
    /// - No help point: h1 and h2 get the positions of the two circles (slot 169), then `DCM2_gm_normal_np(C1, C2, h1,
    ///   h2)` (0x5d1650), which goes to the case of two circles of `circle_normal_np` (0x5d0970,
    ///   [`circle_circle_normal_np`]).
    ///
    /// With `relax` and `normal_rotation`, the help points (of a help point or of a projection) go to
    /// `relax_normal_parameters` (0x73d850): the intersection of the two circles ([`circ_circ_intersection`]) nearest
    /// the side of h1, else `DCM2_gm_turning_point` of the two circles. With no help point, the positions go to
    /// `DCM2_gm_intersection_point`, else `DCM2_gm_near_point` (`LABEL_16`).
    ///
    /// # Panics
    ///
    /// For the panics of the turning points and of the near points.
    fn circle_circle_normal_help_points(&self, d: Id<DNode>, relax: bool) -> ([Vec2; 2], Option<bool>) {
        let [b1, b2] = self.d_nodes[d].bonds;
        let globals = self.bond_globals();
        let view = &globals.view;
        let (c1, c2) = (
            self.bond_geometry(self.bonds[b1].g_node),
            self.bond_geometry(self.bonds[b2].g_node),
        );
        // The reads of the original: the help point of the first end, else the position of C1, then the help point of
        // the second end, else the position of C2.
        let e1 = self.circle_end_help_point(b1);
        let base1 = e1.is_none().then(|| c1.value(view));
        let e2 = self.circle_end_help_point(b2);
        let (h1, h2) = match (e1, e2) {
            (Some(h1), Some(h2)) => (h1, h2),
            (Some(h1), None) => {
                let base = c2.value(view);
                let (projected, failed) = gm_projected_point(h1, &c2, &globals);
                (h1, if failed { base } else { projected })
            }
            (None, Some(h2)) => {
                let base = base1.unwrap_or_else(|| c1.value(view));
                let (projected, failed) = gm_projected_point(h2, &c1, &globals);
                (if failed { base } else { projected }, h2)
            }
            (None, None) => {
                let (mut p1, mut p2) = (HelpVector::default(), HelpVector::default());
                let first = base1.unwrap_or_else(|| c1.value(view));
                p1.new_vector(first);
                p2.new_vector(c2.value(view));
                if relax && self.normal_rotation(d) {
                    // `LABEL_16`: `DCM2_gm_intersection_point(C1, h1, C2, h2, h1, h2, null)` with h1 at the centre of
                    // C1, else `DCM2_gm_near_point(&q, C1, C2, null)`: h1 gets the near point on C2, and h2 the near
                    // point q on C1. The result is 1.
                    let (q1, q2) = (c1.value(view), c2.value(view));
                    let (r1, r2) = (c1.radius(view), c2.radius(view));
                    if let Some(x) = circ_circ_intersection((q1, r1), (q2, r2), first, globals.linear) {
                        return ([x, x], Some(true));
                    }
                    let (p, q, _) = gm_near_point_with_globals(&c1, &c2, globals.linear, &globals);
                    return ([p, q], Some(true));
                }
                let result = circle_circle_normal_np(&c1, &c2, &mut p1, &mut p2, &globals);
                return ([p1.vector(view.state, true), p2.vector(view.state, true)], Some(result));
            }
        };
        let turning = TurningGlobals {
            view,
            linear: globals.linear,
            flip: globals.circle_help_points,
            bond: Some(&globals),
        };
        let (mut p1, mut p2) = (HelpVector::default(), HelpVector::default());
        p1.new_vector(h1);
        p2.new_vector(h2);
        let (mut o1, mut o2) = (p1, p2);
        let points = TurningPoints {
            h1: &p1,
            h2: &p2,
            out1: &mut o1,
            out2: &mut o2,
        };
        if relax && self.normal_rotation(d) {
            // `relax_normal_parameters` (0x73d850): `DCM2_gm_intersection_point` gives
            // `DCM2_circ_circ_intersection(C1, C2, h1, h1′, h2′)` (0x5c57b0), else `DCM2_gm_turning_point` of the two
            // circles. A circle has no limits, thus the tests of the nr information give nothing, and the help points
            // get the copies. The caller does not read the result.
            let (q1, q2) = (c1.value(view), c2.value(view));
            let (r1, r2) = (c1.radius(view), c2.radius(view));
            if let Some(x) = circ_circ_intersection((q1, r1), (q2, r2), h1, globals.linear) {
                return ([x, x], None);
            }
            let _ = gm_turning_point(&c1, &c2, points, turning);
            return ([o1.vector(view.state, true), o2.vector(view.state, true)], None);
        }
        let result = gm_normal_tp(&c1, &c2, points, turning);
        ([o1.vector(view.state, true), o2.vector(view.state, true)], Some(result))
    }

    /// The geometric test of `DCM2_normal_d_node::satisfied` (0x741280) for two circles C1 (the bond +120) and C2:
    /// `false` if the NORMAL `d` is not satisfied. O(k) in the iterations of the solve.
    ///
    /// 1. The local help points of `relax_help_points(false, h1, h2)` ([`Self::normal_local_help_points`]), or null
    ///    for an end with no help point (`help_point_available`).
    /// 2. Two new help points of C1 and C2 get `new_vector` of the local help point (`vector(true)`), or of the
    ///    position of the circle (slot 53) for a null help point, C1 first.
    /// 3. `DCM2_gm_intersection_point(C1, h1′, C2, h2′, h1′, h2′, null)` (0x5c5c40): the case of two circles is
    ///    `DCM2_circ_circ_intersection(C1, C2, h1′, h1′, h2′)` ([`circ_circ_intersection`]). No intersection gives
    ///    `false`.
    /// 4. `DCM2_gm_normal_tp(C1, h1′, C2, h2′, h1′, h2′, null)`: a result 0 gives `false`.
    /// 5. With L the linear resolution, the result is L > |h1′ − h2′| (a NaN gives `false`).
    ///
    /// # Panics
    ///
    /// For a help parameter on a circle end, and for the panics of the help points and of the turning points.
    pub(super) fn circle_circle_normal_satisfied(&self, d: Id<DNode>) -> bool {
        let [g1, g2] = self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node);
        let local = self.normal_local_help_points(d);
        let globals = self.bond_globals();
        let view = &globals.view;
        let (c1, c2) = (self.quiet_geometry(g1), self.quiet_geometry(g2));
        let start = |help: Option<EndHelp>, circle: &crate::construct::geometry::BondGeometry| match help {
            Some(EndHelp::Vector(v)) => v,
            None => circle.value(view),
            Some(EndHelp::Parameter(_)) => {
                panic!(
                    "DCM2_normal_d_node::satisfied (0x741280) of a help parameter on a circle end comes with task B.4"
                )
            }
        };
        let h1 = start(local[0], &c1);
        // The intersection replaces h2′, thus only its reads remain.
        start(local[1], &c2);
        let (q1, q2) = (c1.value(view), c2.value(view));
        let (r1, r2) = (c1.radius(view), c2.radius(view));
        let Some(x) = circ_circ_intersection((q1, r1), (q2, r2), h1, globals.linear) else {
            return false;
        };
        let turning = TurningGlobals {
            view,
            linear: globals.linear,
            flip: globals.circle_help_points,
            bond: Some(&globals),
        };
        let (mut p1, mut p2) = (HelpVector::default(), HelpVector::default());
        p1.new_vector(x);
        p2.new_vector(x);
        let (mut o1, mut o2) = (p1, p2);
        let points = TurningPoints {
            h1: &p1,
            h2: &p2,
            out1: &mut o1,
            out2: &mut o2,
        };
        if !gm_normal_tp(&c1, &c2, points, turning) {
            return false;
        }
        let distance = (o1.vector(view.state, true) - o2.vector(view.state, true)).length();
        // `comisd L, m` with `ja` (0x7419e0): a NaN gives `false`.
        globals.linear > distance
    }

    /// [`Self::normal_help_points`] of a line and a circle whose two ends have no help point (no help object at the
    /// dim end +24): the path of `get_help_points` (0x73fa20) to `LABEL_16`. O(1).
    ///
    /// 1. The help point of the first end gets the position (slot 169 with `true`) of its geometry, then the help
    ///    point of the second end the position of its geometry: the centre of the circle and the base point of the
    ///    line.
    /// 2. Without `relax` and `normal_rotation`: `DCM2_gm_normal_np(g1, g2, h1, h2)` (0x5d1650), which calls the
    ///    static `circle_normal_np(circle, line, hc, hl)` (0x5d0970) in each sequence of the bonds. With c the centre
    ///    (slot 53), r the radius (slot 54), and d the direction of the line (slot 52 with `(true, true)`), the help
    ///    point of the circle is p = c + r·d, and the help point of the line is the projection of p onto the line
    ///    (`DCM2_ln_projected_point`). The result is 1.
    /// 3. With `relax` and `normal_rotation`: `DCM2_gm_intersection_point` (0x5c5c40), then with no intersection
    ///    `DCM2_gm_near_point` (0x5ccef0). The result is 1.
    ///
    /// # Panics
    ///
    /// For a help point of the line end with no help point of the circle end: task B.4.
    fn normal_help_points_without_help(
        &self,
        d: Id<DNode>,
        relax: bool,
        circle_first: bool,
        line: Id<GNode>,
        circle: Id<GNode>,
    ) -> ([Vec2; 2], Option<bool>) {
        assert!(
            !self.d_nodes[d].data.help_points.contains(&true),
            "get_help_points (0x73fa20) of a circle end with no help point and a line end with a help point comes \
             with task B.4"
        );
        let globals = self.bond_globals();
        let view = &globals.view;
        let (gl, gc) = (self.bond_geometry(line), self.bond_geometry(circle));
        // The positions of the two ends in the sequence of the bonds. `gm_normal_np` replaces them.
        if circle_first {
            let _ = gc.value(view);
            let _ = gl.value(view);
        } else {
            let _ = gl.value(view);
            let _ = gc.value(view);
        }
        if relax && self.normal_rotation(d) {
            // `DCM2_gm_intersection_point(g1, h1, g2, h2, h1, h2, null)` (0x5c5c40): `DCM2_circ_line_intersection`
            // with the help point of the circle at its centre. With no intersection, `DCM2_gm_near_point(&q, g1, g2,
            // null)` (0x5ccef0): h1 gets the near point on g2, and h2 gets the near point q on g1. The result is 1.
            let c = gc.value(view);
            let r = gc.radius(view);
            let (q, direction) = (gl.line_base_point(view), gl.line_direction(view, true, true));
            if let Some(x) = circ_line_intersection(c, r, q, direction, c, globals.linear) {
                return ([x, x], Some(true));
            }
            let (g1, g2) = if circle_first { (&gc, &gl) } else { (&gl, &gc) };
            let (p, q, _) = gm_near_point_with_globals(g1, g2, globals.linear, &globals);
            return ([p, q], Some(true));
        }
        let c = gc.value(view);
        let r = gc.radius(view);
        let direction = gl.line_direction(view, true, true);
        let p = c + direction * r;
        let projected = super::compute::ln_projected_point(p, &gl, view);
        (if circle_first { [p, projected] } else { [projected, p] }, Some(true))
    }

    /// `DCM2_normal_d_node::prepare_for_resolve(true, null, null)` (slot 89, 0x743750) of the normal d node `d` of a
    /// line and a circle or a parametric curve, or of two circles. O(b) in the bonds of the two ends.
    ///
    /// 1. A new support array of 8 null entries (+312). The help points of [`Self::normal_help_points`] (a circle),
    ///    of [`Self::circle_circle_normal_help_points`] (two circles), or of
    ///    [`Self::curve_normal_help_points_with_result`] (a curve).
    /// 2. `construct_half` of the first end (with `a4` true), then of the second end ([`Self::construct_normal_half`]).
    /// 3. A PERPENDICULAR support d node of the two lines T1 and T2: slot 39, slot 51 (`initialise(0, 1, 0)`). With a
    ///    normal alignment that is not `DCM_NORM_ALIGN_FREE`, the pp alignment (+72) of the PERPENDICULAR is 5 for 1, 1
    ///    for 2, and 4 for 0, then `set_logicals_from_cached_pp_alignment`. It is the support 7.
    /// 4. The foot points F1 (P1, or T1 for a line end) and F2. If they have no identity class in common and F1 is not
    ///    coincident to F2 (`DCM2_g_node::coincident_to`), a COINCIDENT support d node of F1 and F2: slots 39 and 51.
    ///    With the bit 0 of +296 (an identity COINCIDENT), `DCM2_g_node::prune_identity_class(F1, class of F2, false,
    ///    COINCIDENT)` (0x48d470). It is the support 6.
    /// 5. `prune_with_t_nodes(1, REDUNDANT)` of the normal d node. With constraint loops of the kind 2
    ///    (`collect_constraint_loops(2)`), a `DCM2_constraint_loop` of the d stack.
    ///
    /// The new g nodes go to the head of `unknown_list` (+56), and the new d nodes to the head of
    /// `system_dimension_list` (+144).
    ///
    /// # Panics
    ///
    /// For two ends that are not a line and a circle, a line and a curve, or two circles (tasks B.3 and B.4), for two
    /// points P1 and P2 of a curve (`replace_coincident`, 0x742530), and for the constraint loop of the kind 2 (task
    /// B.4). Also for the panics of the called functions.
    pub(crate) fn prepare_normal_for_resolve(&mut self, d: Id<DNode>) {
        let p = self.partition_of_d(d);
        let (unknown, list) = (self.partitions[p].unknown, self.partitions[p].system_dimensions);
        let [g1, g2] = self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node);
        let (k1, k2) = (self.geometry(g1).kind, self.geometry(g2).kind);
        let circle = (k1 == GeometryKind::LINE && is_circle(k2))
            || (k2 == GeometryKind::LINE && is_circle(k1))
            || (is_circle(k1) && is_circle(k2));
        assert!(
            circle || line_and_curve(self, d).is_some(),
            "DCM2_normal_d_node::prepare_for_resolve (0x743750) of the geometry types {} and {} comes with tasks B.3 \
             and B.4",
            k1.0,
            k2.0
        );
        self.normal_class_mut(d).supports = Some([None; 8]);
        let [h1, h2] = self.normal_get_help_points(d, true);
        let alignment = self.d_nodes[d].data.alignments[3];
        let mut stack = Vec::new();
        let first = self.construct_normal_half(d, g1, g2, h1, true, (unknown, list), &mut stack);
        let second = self.construct_normal_half(d, g2, g1, h2, false, (unknown, list), &mut stack);
        let perpendicular =
            self.new_normal_support(d, [first.line, second.line], ConstraintKind::PERPENDICULAR, list, None);
        self.initialise_normal_support(perpendicular);
        if alignment != NORM_ALIGN_FREE {
            let pp = match alignment {
                1 => Some(5),
                2 => Some(1),
                0 => Some(4),
                _ => None,
            };
            if let Some(pp) = pp {
                self.d_nodes[perpendicular].data.alignments[0] = pp;
            }
            self.set_logicals_from_cached_pp_alignment(perpendicular);
        }
        self.set_normal_support(d, 7, perpendicular);
        stack.push(perpendicular);
        let f1 = first.point.unwrap_or(first.line);
        let f2 = second.point.unwrap_or(second.line);
        let class = self.g_nodes[f1].identity_class;
        let same_class = class > 0 && class == self.g_nodes[f2].identity_class;
        if !same_class && !self.coincident_to(f1, f2) {
            let coincident = self.new_normal_support(d, [f1, f2], ConstraintKind::COINCIDENT, list, None);
            self.initialise_normal_support(coincident);
            stack.push(coincident);
            if self.d_nodes[coincident].flags & 1 != 0 {
                let class = self.g_nodes[f2].identity_class;
                self.prune_identity_class(f1, class, false, Some(coincident));
            }
            self.set_normal_support(d, 6, coincident);
        }
        // Two foot points get `replace_coincident` only for an end with a discontinuity in the nr information: a circle
        // has none.
        assert!(
            first.point.is_none() || second.point.is_none() || circle,
            "DCM2_normal_d_node::replace_coincident (0x742530) comes with task B.4"
        );
        self.prune_with_t_nodes(d, NodeStatus::Redundant);
        assert!(
            !self.collect_constraint_loops(p, 2),
            "the constraint loop of normal_d_node::prepare_for_resolve (0x743750) comes with task B.4"
        );
    }

    /// Write the support `i` of the normal d node `d`. O(1).
    fn set_normal_support(&mut self, d: Id<DNode>, i: usize, s: Id<DNode>) {
        if let Some(supports) = self.normal_class_mut(d).supports.as_mut() {
            supports[i] = Some(s);
        }
    }

    /// The `DCM2_normal_support_d_node(dimension, g1, g2, list, kind, normal, null)` constructor (0x40dcd0): the v
    /// node constructor at the head of `list`, the two bonds, and `make_dimension_data`. +312 is the normal d node.
    /// O(1).
    ///
    /// With a help point h (a `DCM2_help_point_dimension` with the help point 1 on the circle or the curve g1), the
    /// data has the help vector of a circle end, or the help parameter of a curve end, whose source is h
    /// (`new_dd_from_hps` and `DCM2_encode_help_points`, which reads slot 20 of the dimension). Else the data has no
    /// help point: the two geometries of the supports are not curves, or the TANGENT and the COINCIDENT of a curve
    /// have the dimension.
    fn new_normal_support(
        &mut self,
        normal: Id<DNode>,
        ends: [Id<GNode>; 2],
        kind: ConstraintKind,
        list: Id<NodeList<DNode>>,
        help: Option<EndHelp>,
    ) -> Id<DNode> {
        let [g1, g2] = ends;
        let s = self.construct_plain_d_node(g1, g2, kind, list);
        self.d_nodes[s].normal = Some(NormalPart::Support { normal });
        match help {
            Some(EndHelp::Vector(h)) => {
                let kind = self.geometry(g1).kind;
                let mut source = VectorEnd::new(kind).expect("a circle has a help vector");
                source.new_vector(h);
                let data = &mut self.d_nodes[s].data;
                data.help_points[0] = true;
                data.vectors[0] = VectorEnd::new(kind);
                data.vector_source[0] = Some(source);
            }
            Some(EndHelp::Parameter(h)) => {
                let mut end = ParameterEnd::new(false);
                end.help = h;
                let data = &mut self.d_nodes[s].data;
                data.help_points[0] = true;
                data.parameters[0] = Some(end);
                data.help_point_source[0] = Some(h);
            }
            None => {}
        }
        s
    }

    /// `DCM2_normal_d_node::construct_half(a1, a2, h, a4, a5, &P, &T, &fixed, U, D, stack)` (0x7426a0) for the end
    /// `a1` with the other end `a2` and the help point `h` of `a1`. O(b) in the bonds of `a1`.
    ///
    /// A line end (the type of its offset base is 1) is its own T, with no P. A circle end (a help vector) goes to
    /// [`Self::construct_circle_half`], and a curve end (a help parameter) to [`Self::construct_curve_half`].
    ///
    /// # Panics
    ///
    /// For the panics of the two functions.
    #[allow(clippy::too_many_arguments)]
    fn construct_normal_half(
        &mut self,
        d: Id<DNode>,
        a1: Id<GNode>,
        a2: Id<GNode>,
        h: EndHelp,
        first: bool,
        lists: (Id<NodeList<GNode>>, Id<NodeList<DNode>>),
        stack: &mut Vec<Id<DNode>>,
    ) -> Half {
        let base = self.offset_base(a1);
        if self.geometry(base).kind == GeometryKind::LINE {
            return Half { point: None, line: a1 };
        }
        match h {
            EndHelp::Vector(h) => self.construct_circle_half(d, a1, a2, h, first, lists, stack),
            EndHelp::Parameter(h) => self.construct_curve_half(d, a1, a2, h, first, lists, stack),
        }
    }

    /// `DCM2_normal_d_node::construct_half` (0x7426a0) for a circle end `a1` with the help vector `h`. O(b) in the
    /// bonds of `a1`.
    ///
    /// With c the centre of the circle and t = `!D3U_normalise(h − c)` = (u.y, −u.x) the tangent (−t if the normal
    /// alignment is not `DCM_NORM_ALIGN_FREE`):
    ///
    /// 1. `find_existing_point` (0x741a20, [`Self::find_existing_normal_point`]). An existing point P is the point of
    ///    the half: its COINCIDENT d node with `a1` is the support 0 (`a4`) or 1, and its COINCIDENT d node with `a2`
    ///    the support 6, and the steps 2 and 3 do not occur. Else `find_existing_fixed_point` (0x73ea70) gives null
    ///    for a circle with no p node, and `refine_construction_data` (0x740c10) gives 0 for a circle.
    /// 2. The new point P at h (`DCM2_point`, the g node constructor with a6 = 1 at the head of `U`, `initialise`, the
    ///    depth +272 of `a1`, the object `DCM2_ig_normal_point` {normal, a4} at +336, and the identity class +2508 + 1).
    /// 3. The COINCIDENT support of `a1` and P with the help point h on `a1`: slots 39 and 51. It is the support 0 (`a4`)
    ///    or 1.
    /// 4. The new line T through h along t, with the object `DCM2_ig_normal_line` and the next identity class. With a
    ///    line `a2`: with `normal_rotation` and a resolving bias of `a2` of the kind 1 or 2 with the weight w, T gets
    ///    the bias {2, w − L} and the biased count (+160) increases by 1. Then in the solving mode 0 and with a bias of
    ///    `a1` of the kind 0 or 1 with the weight w, the count increases by 1 if T has no bias, and T gets {0, L + w}.
    /// 5. The TANGENT support of `a1` and T with the help point h: slots 39 and 51. With a normal alignment that is not
    ///    `DCM_NORM_ALIGN_FREE`, the tangent alignment (+80) becomes 0 and the flag word (+120) gets 0x40, 0x80, and
    ///    0x10, and the tangent alignment count (+176) increases by 1. It is the support 2 or 3, and it goes onto the d
    ///    stack.
    /// 6. A help vector (`am_i_a_vector`) skips the p node path: the COINCIDENT support of P and T, slots 39 and 51,
    ///    the support 4 or 5, and the d stack.
    ///
    /// # Panics
    ///
    /// For an end that is not a circle (tasks B.3 and B.4), for a p node of the end (task B.3), and as
    /// [`Self::find_existing_normal_point`].
    #[allow(clippy::too_many_arguments)]
    fn construct_circle_half(
        &mut self,
        d: Id<DNode>,
        a1: Id<GNode>,
        a2: Id<GNode>,
        h: Vec2,
        first: bool,
        lists: (Id<NodeList<GNode>>, Id<NodeList<DNode>>),
        stack: &mut Vec<Id<DNode>>,
    ) -> Half {
        let (unknown, list) = lists;
        let alignment = self.d_nodes[d].data.alignments[3];
        assert!(
            is_circle(self.geometry(a1).kind),
            "construct_half (0x7426a0) of the type {} comes with tasks B.3 and B.4",
            self.geometry(a1).kind.0
        );
        assert!(
            self.d_nodes[d].flags & 0x10 == 0,
            "the p node of a circle end in construct_half (0x7426a0) comes with task B.3"
        );
        let view = self.bond_globals().view;
        let centre = self.bond_geometry(a1).value(&view);
        let u = (h - centre).normalised();
        let mut tangent = Vec2::new(u.y, -u.x);
        if alignment != NORM_ALIGN_FREE {
            tangent = Vec2::new(-tangent.x, -tangent.y);
        }
        let help = EndHelp::Vector(h);
        let point = match self.find_existing_normal_point(d, a1, a2, h) {
            Some((point, on_end, on_other)) => {
                self.set_normal_support(d, usize::from(!first), on_end);
                self.set_normal_support(d, 6, on_other);
                point
            }
            None => self.new_normal_foot(d, a1, h, first, (unknown, list), help),
        };
        let line = self.new_normal_line(d, a1, tangent, h, first, unknown);
        if self.geometry(a2).kind == GeometryKind::LINE {
            self.normal_line_biases(d, a1, a2, line);
        }
        let tangency = self.new_normal_tangency(d, a1, line, first, list, help);
        stack.push(tangency);
        let through = self.new_normal_support(d, [point, line], ConstraintKind::COINCIDENT, list, None);
        self.initialise_normal_support(through);
        self.set_normal_support(d, 4 + usize::from(!first), through);
        stack.push(through);
        Half {
            point: Some(point),
            line,
        }
    }

    /// `DCM2_normal_d_node::construct_half` (0x7426a0) for a curve end `a1` with the help parameter `h`. O(b) in the
    /// bonds of `a1`, plus the evaluations of the curve.
    ///
    /// `gdb` measured the path in the wide sessions of the seeds 19533 (an ellipse) and 3496 (a spline): `use_t_nodes`
    /// (0), `parameter_node` (null), `find_existing_point`, `find_existing_fixed_point`, and
    /// `refine_construction_data` (each 0), the two supports, `make_parameter_node` of each support, and the
    /// EQUAL_PARAMETER d node of the two p nodes.
    ///
    /// 1. With no t nodes, `DCM2_g_node::parameter_node(this)` of `a1` gives the p node Q (null for a new NORMAL).
    /// 2. The t node of the bond of the normal on `a1` (`find_t_node`, 0xafd0a0, [`Self::find_t_node`]) gives P and
    ///    the direction t of T with `DCM2_t_node::ray` ([`Self::t_ray`]). Else slot 61 of the curve at
    ///    `parameter(true)` of h, with the side of Q (2 with no Q), gives P and P′, and t is `D3U_normalise(P′)`. The
    ///    discontinuity flag `a5` of the `nr_info` is 0 for the curves of the port, thus t stays.
    /// 3. `find_existing_point`, `find_existing_fixed_point`, and `refine_construction_data` give 0 (refer to the
    ///    panics).
    /// 4. The new point P, its COINCIDENT support with a new help parameter (`new_parameter` of `parameter(true)` of
    ///    h in the limits of the curve), the new line T through P along t, and its TANGENT support with a second such
    ///    help parameter: the steps of [`Self::construct_circle_half`], with no resolving biases (they are only for
    ///    a circle).
    /// 5. `help_point_available` of the COINCIDENT support is `true`. With t nodes, the t values of the two supports
    ///    ([`Self::construct_curve_half_t_values`]) end the function. Else `DCM2_g_node::make_parameter_node` of `a1`
    ///    for the COINCIDENT support gives the p node P1, and for the TANGENT support the p node P2, then
    ///    `DCM2_p_node::initialise_before_preprocess` of P2. The function makes no COINCIDENT support of P and T.
    /// 6. A p node that is not fixed (+248 is not 0) gives the EQUAL_PARAMETER d node of P2 and P1
    ///    ([`Self::make_internal_equal_parameter`]). Then `DCM2_p_node::get_discon_side(P2)` of P1
    ///    ([`Self::pair_discon_side`]).
    ///
    /// # Panics
    ///
    /// - For a p node Q (`DCM2_p_node_util::clone`), task B.3.
    /// - For an existing point of `find_existing_point` (task B.4), and for the paths of `find_existing_fixed_point`
    ///   and `refine_construction_data` that walk the bonds (task B.3).
    /// - For two fixed p nodes (slot 85 of the curve), task B.3.
    /// - For the panics of [`Self::make_internal_equal_parameter`] and [`Self::pair_discon_side`].
    #[allow(clippy::too_many_arguments)]
    fn construct_curve_half(
        &mut self,
        d: Id<DNode>,
        a1: Id<GNode>,
        a2: Id<GNode>,
        h: HelpParameter,
        first: bool,
        lists: (Id<NodeList<GNode>>, Id<NodeList<DNode>>),
        stack: &mut Vec<Id<DNode>>,
    ) -> Half {
        let (unknown, list) = lists;
        let p = self.partition_of(a1);
        let t_node = self.find_t_node(a1, d);
        let use_t_nodes = self.use_t_nodes(p);
        let existing = if use_t_nodes { None } else { self.existing_p_node(a1, d) };
        let side = existing.map_or(PN_DEFAULT, |q| self.p_node_discon_side(q));
        let globals = self.bond_globals();
        let ctx = globals.view;
        let (position, direction, help) = {
            let curve = self.bond_geometry(a1);
            let t = h.parameter(ctx.state, true);
            let (position, direction) = match t_node {
                Some(x) => self.t_ray(x),
                None => {
                    let (position, derivative) = parametric_point(&curve, &ctx, t, side);
                    (position, derivative.normalised())
                }
            };
            let mut help = HelpParameter::new(false);
            help.new_parameter(t, curve_limits(&curve), globals.epsilon);
            (position, direction, help)
        };
        self.assert_no_existing_normal_point(a1, a2);
        self.assert_no_existing_fixed_point(d, a2);
        self.assert_no_refined_construction(a1, a2);
        let help = EndHelp::Parameter(help);
        let point = self.new_normal_foot(d, a1, position, first, (unknown, list), help);
        let on_curve = self
            .normal_support(d, 0, first)
            .expect("the COINCIDENT support of the foot point");
        let line = self.new_normal_line(d, a1, direction, position, first, unknown);
        let tangency = self.new_normal_tangency(d, a1, line, first, list, help);
        stack.push(tangency);
        assert!(
            help_point_available(&self.d_nodes[on_curve].data, self.geometry(a1).kind),
            "the COINCIDENT support of a curve end has a help point"
        );
        if use_t_nodes {
            self.construct_curve_half_t_values(a1, on_curve, tangency, t_node, stack);
            return Half {
                point: Some(point),
                line,
            };
        }
        let (p1, _) = self
            .make_parameter_node(a1, on_curve)
            .expect("DCM2_g_node::make_parameter_node of the COINCIDENT support of a curve end gives a p node");
        assert!(
            existing.is_none(),
            "DCM2_p_node_util::clone (0x858bf0) of the p node of a curve end in DCM2_normal_d_node::construct_half \
             (0x7426a0) comes with task B.3"
        );
        let (p2, _) = self
            .make_parameter_node(a1, tangency)
            .expect("DCM2_g_node::make_parameter_node of the TANGENT support of a curve end gives a p node");
        self.p_node_before_preprocess(p2);
        let fixed = |s: &Self, q| s.p_nodes.nodes[q].fixed == super::nodes::FixedState::FIXED;
        if fixed(self, p1) && fixed(self, p2) {
            not_ported(
                "slot 85 of the curve for two fixed p nodes of a curve end in DCM2_normal_d_node::construct_half",
                0x74_26a0,
            );
        }
        self.make_internal_equal_parameter(p2, p1, (unknown, list));
        self.pair_discon_side(p1, p2);
        Half {
            point: Some(point),
            line,
        }
    }

    /// The t node step of `construct_half` (0x7426a0, decompiled lines 464 thru 475) for the curve end `a1` with the
    /// COINCIDENT support `on_curve`, the TANGENT support `tangency`, and the t node `t_node` of the bond of the normal
    /// on `a1` (`find_t_node`). O(m·b) for the merges of the t values.
    ///
    /// 1. A is the first bond (+120) of `on_curve`, or its pair (+64) if the g node of the pair is `a1`. T1 is the t
    ///    node of A (+80), or a new one (`DCM2_h_node::make_t_node`, [`Self::h_make_t_node`]).
    /// 2. T2 is a new t node of the first bond of `tangency`.
    /// 3. `make_equal_t_value(T2, T1, stack)` (0xb04690, [`Self::make_equal_t_value`]), then with a `t_node`
    ///    `make_equal_t_value(T2, t_node, stack)`.
    fn construct_curve_half_t_values(
        &mut self,
        a1: Id<GNode>,
        on_curve: Id<DNode>,
        tangency: Id<DNode>,
        t_node: Option<Id<GNode>>,
        stack: &mut Vec<Id<DNode>>,
    ) {
        let first = self.d_nodes[on_curve].bonds[0];
        let pair = self.bonds[first].pair.expect("a bond of a d node has a pair");
        let a = if self.bonds[pair].g_node == a1 { pair } else { first };
        let t1 = match self.bonds[a].t_node {
            Some(t) => t,
            None => self.h_make_t_node(a),
        };
        let t2 = self.h_make_t_node(self.d_nodes[tangency].bonds[0]);
        let _ = self.make_equal_t_value(t2, t1, Some(stack));
        if let Some(t) = t_node {
            let _ = self.make_equal_t_value(t2, t, Some(stack));
        }
    }

    /// `DCM2_p_node::get_discon_side(q)` (0x856b60) of the p node `p` with the second p node `q`: refer to
    /// [`Self::p_node_get_discon_side`].
    fn pair_discon_side(&mut self, p: Id<PNode>, q: Id<PNode>) {
        self.p_node_get_discon_side(p, Some(q));
    }

    /// The point P of the normal on the end `a1` and its COINCIDENT support: the steps 2 and 3 of
    /// [`Self::construct_circle_half`]. O(1).
    ///
    /// The new point P at `position` (`DCM2_point`, the g node constructor with a6 = 1 at the head of `U`,
    /// `initialise`, the depth +272 of `a1`, the object `DCM2_ig_normal_point` {normal, a4} at +336, and the
    /// identity class +2508 + 1). Then the COINCIDENT support of `a1` and P with the help point `help` on `a1` (a
    /// `DCM2_help_point_dimension` of the type 6): slots 39 and 51. It is the support 0 (`first`) or 1.
    fn new_normal_foot(
        &mut self,
        d: Id<DNode>,
        a1: Id<GNode>,
        position: Vec2,
        first: bool,
        lists: (Id<NodeList<GNode>>, Id<NodeList<DNode>>),
        help: EndHelp,
    ) -> Id<GNode> {
        let (unknown, list) = lists;
        let p = self.partition_of(a1);
        let depth = self.g_nodes[a1].depth;
        let point = self.new_normal_point(position, depth, unknown);
        self.g_nodes[point].normal_ig = Some(NormalIg {
            d_node: d,
            first,
            line: false,
        });
        self.partitions[p].plan.identity_count += 1;
        self.g_nodes[point].identity_class = self.partitions[p].plan.identity_count;
        let on_end = self.new_normal_support(d, [a1, point], ConstraintKind::COINCIDENT, list, Some(help));
        self.initialise_normal_support(on_end);
        self.set_normal_support(d, usize::from(!first), on_end);
        point
    }

    /// The line T of the normal on the end `a1`, through `position` along `direction`: `DCM2_line(position,
    /// direction)`, the g node constructor (a6 = 1) at the head of `U`, `initialise`, the depth +272 of `a1`, the
    /// object `DCM2_ig_normal_line` {normal, a4} at +336, and the next identity class (+2508 + 1). O(1).
    fn new_normal_line(
        &mut self,
        d: Id<DNode>,
        a1: Id<GNode>,
        direction: Vec2,
        position: Vec2,
        first: bool,
        unknown: Id<NodeList<GNode>>,
    ) -> Id<GNode> {
        let p = self.partition_of(a1);
        let depth = self.g_nodes[a1].depth;
        let line = self.new_internal_line(direction, position, depth, unknown);
        self.create_normal_type_classes(p, line);
        self.g_nodes[line].normal_ig = Some(NormalIg {
            d_node: d,
            first,
            line: true,
        });
        self.partitions[p].plan.identity_count += 1;
        self.g_nodes[line].identity_class = self.partitions[p].plan.identity_count;
        line
    }

    /// The TANGENT support of the end `a1` and the line T with the help point `help` on `a1` (a
    /// `DCM2_help_point_dimension` of the type 7): slots 39 and 51. With a normal alignment that is not
    /// `DCM_NORM_ALIGN_FREE`, the tangent alignment (+80) becomes 0, the flag word (+120) gets 0x40, 0x80, and 0x10,
    /// and the tangent alignment count (+176) increases by 1. It is the support 2 (`first`) or 3. O(1).
    fn new_normal_tangency(
        &mut self,
        d: Id<DNode>,
        a1: Id<GNode>,
        line: Id<GNode>,
        first: bool,
        list: Id<NodeList<DNode>>,
        help: EndHelp,
    ) -> Id<DNode> {
        let alignment = self.d_nodes[d].data.alignments[3];
        let tangency = self.new_normal_support(d, [a1, line], ConstraintKind::TANGENT, list, Some(help));
        self.initialise_normal_support(tangency);
        if alignment != NORM_ALIGN_FREE {
            use crate::model::dimension::flags;
            let data = &mut self.d_nodes[tangency].data;
            data.alignments[2] = 0;
            data.flags |= flags::ALIGNMENT_SPECIFIED | flags::ALIGNMENT_LOCKED | flags::MEASURED_SIDE;
            let p = self.partition_of(a1);
            self.partitions[p].global_data.alignments.tangent += 1;
        }
        self.set_normal_support(d, 2 + usize::from(!first), tangency);
        tangency
    }

    /// Return the support 0 (`first`) or 1 of the normal d node `d`, plus `offset`. O(1).
    fn normal_support(&self, d: Id<DNode>, offset: usize, first: bool) -> Option<Id<DNode>> {
        self.normal_class(d)
            .and_then(|c| c.supports)
            .and_then(|s| s[offset + usize::from(!first)])
    }

    /// The guard of `DCM2_normal_d_node::find_existing_fixed_point(a1, a2, ...)` (0x73ea70). O(1).
    ///
    /// The function gives null at once unless `a2` is of the type 4, 5, or 6 and the normal d node `d` has the bit
    /// 0x10 of +296 (a p node).
    ///
    /// # Panics
    ///
    /// For the walk of the fixed COINCIDENT points of the curve `a2` (task B.3).
    fn assert_no_existing_fixed_point(&self, d: Id<DNode>, a2: Id<GNode>) {
        let walk = (4..=6).contains(&self.geometry(a2).kind.0) && self.d_nodes[d].flags & 0x10 != 0;
        assert!(
            !walk,
            "the walk of DCM2_normal_d_node::find_existing_fixed_point (0x73ea70) comes with task B.3"
        );
    }

    /// The guard of `DCM2_normal_d_node::refine_construction_data(a1, a2, h, ...)` (0x740c10). O(b) in the bonds of
    /// `a2`.
    ///
    /// The function gives 0 at once unless `a1` is of the type 4, 5, or 6, `a2` is a line, `a1` is fixed (+140 is 0),
    /// and `a2` has no fixed set (`DCM2_g_node::fixed_set`). Then `store_all_active<DCM2_coincident_fixed_point>`
    /// collects the active COINCIDENT bonds of `a2` to a fixed point, also through the identities of `a2`.
    ///
    /// # Panics
    ///
    /// If that walk can find a bond: `a2` has an active COINCIDENT bond or an active identity bond (task B.3).
    fn assert_no_refined_construction(&self, a1: Id<GNode>, a2: Id<GNode>) {
        let candidate = (4..=6).contains(&self.geometry(a1).kind.0)
            && self.geometry(a2).kind == GeometryKind::LINE
            && self.g_nodes[a1].fixed == super::nodes::FixedState::FIXED
            && self.fixed_set_node(a2, None).is_none()
            && self.active_bonds(a2).into_iter().any(|h| {
                let x = &self.d_nodes[self.bonds[h].d_node];
                x.kind == ConstraintKind::COINCIDENT || x.flags & 1 != 0
            });
        assert!(
            !candidate,
            "the walk of DCM2_normal_d_node::refine_construction_data (0x740c10) comes with task B.3"
        );
    }

    /// The resolving biases of the line T of `construct_half` (0x7426a0, decompiled lines 255 to 275) for a circle
    /// `a1` and a line `a2`. O(1).
    fn normal_line_biases(&mut self, d: Id<DNode>, a1: Id<GNode>, a2: Id<GNode>, line: Id<GNode>) {
        let p = self.partition_of(line);
        let linear = self.globals.resolutions.linear;
        let weight = |s: &Self, g: Id<GNode>| s.g_nodes[g].active_bias.map_or(0.0, |(_, w)| w);
        let kind = self.resolving_bias_kind(a2);
        if self.normal_rotation(d) && matches!(kind, 1 | 2) {
            let w = weight(self, a2) - linear;
            self.change_resolving_bias(line, 2, w);
            self.partitions[p].global_data.biased += 1;
        }
        let kind = self.resolving_bias_kind(a1);
        if self.partitions[p].mode == 0 && (0..=1).contains(&kind) {
            if self.resolving_bias_kind(line) == 1 {
                self.partitions[p].global_data.biased += 1;
            }
            let w = linear + weight(self, a1);
            self.change_resolving_bias(line, 0, w);
        }
    }

    /// `DCM2_g_node::change_resolving_bias(kind, w)` (0x5f6020) with `DCM2_resolving_bias::set` (0x8fc430): the working
    /// record gets {kind, w}. With no record, the kind 1 makes no record. O(1).
    fn change_resolving_bias(&mut self, g: Id<GNode>, kind: i32, w: f64) {
        let node = &mut self.g_nodes[g];
        if node.active_bias.is_some() || kind != 1 {
            node.active_bias = Some((kind, w));
        }
    }

    /// The guard of `DCM2_normal_d_node::find_existing_point(a1, a2, h, ...)` (0x741a20). O(b) in the bonds of `a1`.
    ///
    /// The function walks the active COINCIDENT bonds of `a1` (`store_all_active(6)`) from the top of the stack. A
    /// COINCIDENT d node to a point that is coincident to `a2` (`DCM2_g_node::coincident_to`) gets the tests of the
    /// help points, and can give that point.
    ///
    /// # Panics
    ///
    /// For such a point: the tests of the help points come with task B.4.
    fn assert_no_existing_normal_point(&self, a1: Id<GNode>, a2: Id<GNode>) {
        let mut bonds = Vec::new();
        self.store_active_bonds_of_kind(a1, ConstraintKind::COINCIDENT, None, &mut bonds);
        let candidate = bonds.into_iter().rev().any(|h| {
            let other = self.other_node(h);
            self.geometry(other).kind == GeometryKind::POINT && self.coincident_to(other, a2)
        });
        assert!(
            !candidate,
            "an existing point of DCM2_normal_d_node::find_existing_point (0x741a20) for a curve end comes with task B.4"
        );
    }

    /// `DCM2_normal_d_node::find_existing_point(a1, a2, h, &c1, &c2)` (0x741a20) of the NORMAL `d` for a circle end
    /// `a1` with the help vector `h` and the other end `a2`: the existing point P with its COINCIDENT d node C1 with
    /// `a1` and C2 with `a2`, or `None`. O(b) in the bonds of `a1` and of P, plus the turning points.
    ///
    /// The walk of the active COINCIDENT bonds of `a1` (`store_all_active(6)`, from the top of the stack): the d node
    /// C1 (the type 6) to a point P (the type 0), with C2 = the d node of `DCM2_g_node::coincident_to(P, a2)`
    /// ([`Self::coincident_d_node`]). For each such P:
    ///
    /// 1. h1 is a new help point of `a1`: the help point of the end of C1 on `a1` (slot 16 of the dimension data,
    ///    `enquire_help_point`, [`Self::end_help_vector`]) with `new_value`, or else the near point of
    ///    `DCM2_gm_near_point(P, a1)` on `a1` (`new_vector`). h2 is the same for C2 and `a2`, but its near point is the
    ///    second result (the point on P). A failed near point gives the next bond. `h` is a local help point of
    ///    `get_help_points`, thus not locked, and h1 and h2 are not locked.
    /// 2. With `normal_rotation`: `DCM2_gm_intersection_point(a1, h1, a2, h2, &h1′, &h2′, nr)` (the intersection of
    ///    two circles, or of the circle and a line, nearest h1), else `DCM2_gm_turning_point(a1, h1, a2, h2, &h1′,
    ///    &h2′, nr)`. A circle has no limits, thus the tests of the `nr_info` do nothing. h1 and h2 get h1′ and h2′. A
    ///    failed turning point gives `same_parametric_line_normal` (0x740990), which is 0 for a circle: the next bond.
    /// 3. Without it: `DCM2_gm_normal_tp(a1, h1, a2, h2, h1, h2, null)`. A result 0 gives `same_parametric_line_normal`:
    ///    the next bond.
    /// 4. With L the linear resolution, L ≤ |h1 − h| (`comisd` with `jnb` at 0x741f90) gives the next bond. Else P.
    ///
    /// Measured with `gdb` in the matrix session 211: the third NORMAL (two circles) finds the application point of
    /// the two COINCIDENT d nodes for each half, with two near points and the intersection of the two circles. In the
    /// matrix session 2031, a circle and a line: the original finds the point in the same way (two near points and
    /// the intersection), and so does the port. But the port then differs in the `DCM_re_evaluate` after it (the reads
    /// of two part child lines), before the next call of this function. Thus a point found with a line end stays a
    /// named stop.
    ///
    /// # Panics
    ///
    /// For a help parameter at an end, for an other end that is not a line or a circle with `normal_rotation` (the
    /// intersection and the turning point of a curve, task B.3), for a found point with a line end (task B.4), and for
    /// a part child at an end or at P (task K.3). Also as the turning points.
    fn find_existing_normal_point(
        &self,
        d: Id<DNode>,
        a1: Id<GNode>,
        a2: Id<GNode>,
        h: Vec2,
    ) -> Option<(Id<GNode>, Id<DNode>, Id<DNode>)> {
        let mut bonds = Vec::new();
        self.store_active_bonds_of_kind(a1, ConstraintKind::COINCIDENT, None, &mut bonds);
        let globals = self.bond_globals();
        let view = &globals.view;
        let linear = globals.linear;
        let (g1, g2) = (self.bond_geometry(a1), self.bond_geometry(a2));
        let turning = TurningGlobals {
            view,
            linear,
            flip: globals.circle_help_points,
            bond: Some(&globals),
        };
        for b in bonds.into_iter().rev() {
            let c1 = self.bonds[b].d_node;
            let point = self.other_node(b);
            if self.d_nodes[c1].kind != ConstraintKind::COINCIDENT || self.geometry(point).kind != GeometryKind::POINT {
                continue;
            }
            let Some(c2) = self.coincident_d_node(point, a2) else {
                continue;
            };
            assert!(
                ![a1, a2, point].iter().any(|&g| self.geometry(g).frustum_reads),
                "the reads of a part child in the help points of DCM2_normal_d_node::find_existing_point (0x741a20) are \
                 not measured: task K.3"
            );
            let gp = self.bond_geometry(point);
            let h1 = match self.end_help_vector(c1, a1) {
                Some(v) => v,
                None => {
                    let (p, _, failed) = gm_near_point_with_globals(&gp, &g1, linear, &globals);
                    if failed {
                        continue;
                    }
                    p
                }
            };
            let h2 = match self.end_help_vector(c2, a2) {
                Some(v) => v,
                None => {
                    let (_, q, failed) = gm_near_point_with_globals(&gp, &g2, linear, &globals);
                    if failed {
                        continue;
                    }
                    q
                }
            };
            let (mut p1, mut p2) = (HelpVector::default(), HelpVector::default());
            p1.new_vector(h1);
            p2.new_vector(h2);
            let found = if self.normal_rotation(d) {
                let (q1, r1) = (g1.value(view), g1.radius(view));
                let crossing = match g2.kind.0 {
                    2 | 12 => circ_circ_intersection((q1, r1), (g2.value(view), g2.radius(view)), h1, linear),
                    1 => {
                        let (q, dir) = (g2.line_base_point(view), g2.line_direction(view, true, true));
                        circ_line_intersection(q1, r1, q, dir, h1, linear)
                    }
                    kind => panic!(
                        "DCM2_gm_intersection_point of a circle and the type {kind} in \
                         DCM2_normal_d_node::find_existing_point (0x741a20) comes with task B.3"
                    ),
                };
                if let Some(x) = crossing {
                    Some(x)
                } else {
                    let (mut o1, mut o2) = (p1, p2);
                    let points = TurningPoints {
                        h1: &p1,
                        h2: &p2,
                        out1: &mut o1,
                        out2: &mut o2,
                    };
                    gm_turning_point(&g1, &g2, points, turning).then(|| o1.vector(view.state, true))
                }
            } else {
                let (mut o1, mut o2) = (p1, p2);
                let points = TurningPoints {
                    h1: &p1,
                    h2: &p2,
                    out1: &mut o1,
                    out2: &mut o2,
                };
                gm_normal_tp(&g1, &g2, points, turning).then(|| o1.vector(view.state, true))
            };
            let Some(v) = found else {
                continue;
            };
            if (v - h).length() >= linear {
                continue;
            }
            assert!(
                g2.kind != GeometryKind::LINE,
                "an existing point of DCM2_normal_d_node::find_existing_point (0x741a20) with a line end comes with task \
                 B.4"
            );
            return Some((point, c1, c2));
        }
        None
    }

    /// The help vector of the end of the d node `d` on the geometry `g`: slot 16 of the dimension data
    /// (`DCM2_dimension_data::enquire_help_point`, 0x382d00), then `vector(true)`. `None` for a type out of the mask
    /// 0x3C107C (a point or a line), and for an end with no help object. O(1).
    ///
    /// # Panics
    ///
    /// For an end with a help parameter (task B.3).
    fn end_help_vector(&self, d: Id<DNode>, g: Id<GNode>) -> Option<Vec2> {
        let kind = self.geometry(g).kind.0;
        if !(0..=21).contains(&kind) || (0x3C_107C_u32 >> kind) & 1 == 0 {
            return None;
        }
        let node = &self.d_nodes[d];
        let end = usize::from(self.bonds[node.bonds[0]].g_node != g);
        if !node.data.help_points[end] {
            return None;
        }
        assert!(
            node.data.parameters[end].is_none(),
            "the help parameter of DCM2_normal_d_node::find_existing_point (0x741a20) comes with task B.3"
        );
        node.data.vectors[end].map(|v| v.vector(self.globals.apply_state, true))
    }

    /// The point P of `construct_half` (0x7426a0): `DCM2_point(h)`, the g node constructor (0x5e4ee0, a6 = 1) at the
    /// head of `U`, `DCM2_g_node::initialise`, and the depth (+272). `store_in_cache` has no positions cache in the
    /// port. O(1).
    fn new_normal_point(&mut self, position: Vec2, depth: i32, unknown: Id<NodeList<GNode>>) -> Id<GNode> {
        let mut geometry = Geometry::new(GeometryKind::POINT, AppPtr::NULL, true);
        geometry.internal = true;
        geometry.cached = Some(GeometryValue::Point { position });
        let bonds = self.bond_lists.insert(NodeList::new());
        let point = self.insert_g_node(geometry, bonds);
        move_to_list(&mut self.g_nodes, &mut self.g_lists, point, Some(unknown), None);
        self.set_creation_number(point);
        let p = self.owner[&unknown];
        self.initialise_g_node(p, point);
        self.create_normal_type_classes(p, point);
        self.g_nodes[point].depth = depth;
        point
    }

    /// The type classes of a new point or line of a normal: `DCM2_g_node::initialise` (0x5fa9b0) makes them for the
    /// tt 0 and 1 if the tables of `p` have the status `MODIFY`. O(m) in the members of the new classes.
    fn create_normal_type_classes(&mut self, p: Id<Partition>, g: Id<GNode>) {
        if self.modify_type_classes(p) {
            self.create_new_type_classes_of_node(p, g, 0);
            self.create_new_type_classes_of_node(p, g, 1);
        }
    }

    /// Slot 39 (`just_constructed`) and slot 51 (`initialise(0, 1, 0)`) of a new support d node `s` of a normal. The
    /// initialise ends with slot 210 (`update_type_classes(true, true)`, [`Self::update_type_classes_of_new_d`]), which
    /// acts only if the tables have the status `MODIFY`. O(b·(m + b)) for b items and m members of the classes.
    fn initialise_normal_support(&mut self, s: Id<DNode>) {
        self.just_constructed(s);
        self.initialise_new_d_node(s);
        let p = self.partition_of_d(s);
        self.update_type_classes_of_new_d(p, s);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::list::nodes_of;
    use crate::system::nodes::FixedState;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::enums::DType;

    #[test]
    fn the_normal_of_a_line_and_a_circle_becomes_seven_internal_nodes() {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Line([-3.0, 0.2], [1.0, 0.0])),
            (2, Shape::Circle([0.0, 0.0], 1.0)),
        ]);
        app.dimensions.insert(9, (DType::Normal, 0.0));
        app.dimension_points.borrow_mut().insert((9, 2), [0.9, 0.3]);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let _ = s.globals.options.set_key(NORMAL_OPTION, 1, || false);
        let line = s.add_g(AppPtr::from_addr(1)).expect("a line");
        let circle = s.add_g(AppPtr::from_addr(2)).expect("a circle");
        let d = s.add_d(AppPtr::from_addr(9), line, circle).expect("a NORMAL");
        let p = s.main;
        s.prepare_normal_for_resolve(d);
        let supports = s.normal_class(d).and_then(|c| c.supports).expect("a support array");
        let kinds = supports.map(|x| x.map(|x| s.d_nodes[x].kind.0));
        // A line end has no supports 0, 2, and 4.
        assert_eq!(kinds, [None, Some(6), None, Some(7), None, Some(6), Some(6), Some(5)]);
        assert!(supports.iter().flatten().all(|&x| s.normal_of_support(x) == Some(d)));
        // The NORMAL is REDUNDANT with two passive bonds.
        assert_eq!(s.d_nodes[d].s_status[0], NodeStatus::Redundant as i32);
        assert!(s.d_nodes[d].bonds.iter().all(|&h| s.bonds[h].passive));
        // The point P is at the intersection of the line and the circle on the side of the help point.
        let unknown = nodes_of(&s.g_nodes, &s.g_lists, s.partitions[p].unknown);
        let [t, point] = [unknown[0], unknown[1]];
        let x = d3u::maths::sqrt(1.0 - 0.2 * 0.2);
        assert_eq!(
            s.geometry(point).cached,
            Some(GeometryValue::Point {
                position: Vec2::new(x, 0.2)
            })
        );
        assert_eq!(
            s.g_nodes[t].normal_ig.map(|ig| (ig.line, ig.first)),
            Some((true, false))
        );
        assert_eq!(
            s.d_nodes[supports[1].expect("the COINCIDENT")].data.help_points,
            [true, false]
        );
    }

    /// With no help point at the two ends (`circle_normal_np`, 0x5d0970), the help point of the circle is c + r·d with
    /// d the direction of the line, and the help point of the line is its projection onto the line. Without `relax`,
    /// `normal_rotation` does not apply.
    #[test]
    fn a_circle_and_a_line_with_no_help_point_get_the_normal_points_of_the_line_direction() {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Line([-3.0, 0.5], [1.0, 0.0])),
            (2, Shape::Circle([1.0, 2.0], 2.0)),
        ]);
        app.dimensions.insert(9, (DType::Normal, 0.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let line = s.add_g(AppPtr::from_addr(1)).expect("a line");
        let circle = s.add_g(AppPtr::from_addr(2)).expect("a circle");
        let d = s.add_d(AppPtr::from_addr(9), line, circle).expect("a NORMAL");
        let (points, result) = s.normal_help_points(d, false);
        // c + r·d = (1, 2) + 2·(1, 0), and its projection onto the line y = 0.5.
        assert_eq!(points, [Vec2::new(3.0, 0.5), Vec2::new(3.0, 2.0)]);
        assert_eq!(result, Some(true));
    }

    /// With `relax` and option 10290 at 1, two ends with no help point get the intersection of the line and the circle
    /// (`DCM2_gm_intersection_point`, 0x5c5c40) with the help point of the circle at its centre: the side of the
    /// direction of the line.
    #[test]
    fn a_relaxed_circle_and_line_with_no_help_point_get_their_intersection() {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Line([-3.0, 0.5], [1.0, 0.0])),
            (2, Shape::Circle([1.0, 2.0], 2.0)),
        ]);
        app.dimensions.insert(9, (DType::Normal, 0.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let _ = s.globals.options.set_key(NORMAL_OPTION, 1, || false);
        let line = s.add_g(AppPtr::from_addr(1)).expect("a line");
        let circle = s.add_g(AppPtr::from_addr(2)).expect("a circle");
        let d = s.add_d(AppPtr::from_addr(9), line, circle).expect("a NORMAL");
        let (points, result) = s.normal_help_points(d, true);
        // The foot of the centre is (1, 0.5), at the distance 1.5 from the centre: k = √(4 − 2.25).
        let x = Vec2::new(1.0 + d3u::maths::sqrt(1.75), 0.5);
        assert_eq!(points, [x, x]);
        assert_eq!(result, Some(true));
    }

    #[test]
    fn the_intersection_of_a_circle_and_a_line_is_on_the_side_of_the_help_point() {
        let c = Vec2::new(0.0, 0.0);
        let (q, d) = (Vec2::new(-5.0, 0.0), Vec2::new(1.0, 0.0));
        let near = circ_line_intersection(c, 1.0, q, d, Vec2::new(0.9, 0.1), 1.0e-8);
        assert_eq!(near, Some(Vec2::new(1.0, 0.0)));
        let far = circ_line_intersection(c, 1.0, q, d, Vec2::new(-0.9, 0.1), 1.0e-8);
        assert_eq!(far, Some(Vec2::new(-1.0, 0.0)));
        assert_eq!(circ_line_intersection(c, 1.0, Vec2::new(0.0, 2.0), d, c, 1.0e-8), None);
        // A tangent line gives the foot of the centre.
        let tangent = circ_line_intersection(c, 1.0, Vec2::new(0.0, 1.0), d, c, 1.0e-8);
        assert_eq!(tangent, Some(Vec2::new(0.0, 1.0)));
    }

    /// A NORMAL of the line y = 0.5 and an ellipse with the help parameter 0.3, and option 10290 at 1.
    fn line_and_ellipse() -> (System<TestApp>, Id<DNode>) {
        line_at_and_ellipse(0.5)
    }

    /// A NORMAL of the horizontal line y = `y` and the ellipse with the centre (0, 0), the major radius 2 along x, and
    /// the minor radius 1, with the help parameter 0.3 on the ellipse, and option 10290 at 1.
    fn line_at_and_ellipse(y: f64) -> (System<TestApp>, Id<DNode>) {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Line([-5.0, y], [1.0, 0.0])),
            (2, Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 2.0, 1.0)),
        ]);
        app.dimensions.insert(9, (DType::Normal, 0.0));
        app.help_parameters.borrow_mut().insert((9, 2), 0.3);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let _ = s.globals.options.set_key(NORMAL_OPTION, 1, || false);
        let line = s.add_g(AppPtr::from_addr(1)).expect("a line");
        let ellipse = s.add_g(AppPtr::from_addr(2)).expect("an ellipse");
        let d = s.add_d(AppPtr::from_addr(9), line, ellipse).expect("a NORMAL");
        (s, d)
    }

    /// The help points of a line and an ellipse are the intersection near the help parameter: the parameter π/6 and
    /// the point (√3, 0.5).
    #[test]
    fn the_help_points_of_a_line_and_an_ellipse_are_their_intersection() {
        let (s, d) = line_and_ellipse();
        let [hl, he] = s.curve_normal_help_points_with_result(d, true).0;
        let EndHelp::Vector(p) = hl else {
            panic!("the line has a help vector")
        };
        let EndHelp::Parameter(t) = he else {
            panic!("the ellipse has a help parameter")
        };
        assert!((p - Vec2::new(d3u::maths::sqrt(3.0), 0.5)).length() < 1.0e-12);
        assert!((t.base - core::f64::consts::FRAC_PI_6).abs() < 1.0e-12);
    }

    /// `satisfied` with no supports: `get_help_points(false)` gives the normal turning point of the ellipse near the
    /// help parameter 0.3, the parameter 0 at the point (2, 0), where the tangent is perpendicular to the line. The
    /// NORMAL is satisfied only if that point is on the line.
    #[test]
    fn a_line_through_the_normal_point_of_the_ellipse_satisfies_the_normal() {
        let (s, d) = line_at_and_ellipse(0.0);
        let [_, he] = s.curve_normal_help_points_with_result(d, false).0;
        let EndHelp::Parameter(t) = he else {
            panic!("the ellipse has a help parameter")
        };
        assert!(t.base.abs() < 1.0e-12, "{t:?}");
        assert!(s.d_node_satisfied(d));
        let (s, d) = line_at_and_ellipse(0.5);
        assert!(!s.d_node_satisfied(d));
    }

    /// `relax_help_points(true)` with no supports: the ellipse end gets the help parameter of `get_help_points(false)`,
    /// the normal turning point 0 near the help parameter 0.3, and its help object stays open.
    #[test]
    fn the_update_with_no_support_writes_the_help_points_of_get_help_points() {
        let (mut s, d) = line_at_and_ellipse(0.0);
        s.globals.apply_state = crate::model::view::ApplyState(4);
        let ellipse_end = usize::from(s.d_nodes[d].data.parameters[0].is_none());
        let state = s.globals.apply_state;
        let before = s.d_nodes[d].data.parameters[ellipse_end].expect("a help parameter");
        assert!((before.help.parameter(state, true) - 0.3).abs() < 1.0e-12);
        s.normal_update_help_points(d);
        let after = s.d_nodes[d].data.parameters[ellipse_end].expect("a help parameter");
        assert!(after.help.parameter(state, true).abs() < 1.0e-12, "{after:?}");
        assert_eq!(after.help.dword_32, 0);
    }

    /// `l_pa_normal_satisfied` gives `true` with no help parameter on the curve end, or with a discontinuity side that
    /// is not 2.
    #[test]
    fn the_normal_test_needs_a_help_parameter_and_the_default_side() {
        let (s, d) = line_at_and_ellipse(0.5);
        let [line, ellipse] = s.d_nodes[d].bonds.map(|h| s.bonds[h].g_node);
        let [_, he] = s.curve_normal_help_points_with_result(d, false).0;
        assert!(!s.l_pa_normal_satisfied(line, ellipse, Some(he), PN_DEFAULT));
        assert!(s.l_pa_normal_satisfied(line, ellipse, Some(he), 1));
        assert!(s.l_pa_normal_satisfied(line, ellipse, None, PN_DEFAULT));
    }

    /// The curve end makes the point P, its COINCIDENT and TANGENT supports, their p nodes, and the EQUAL_PARAMETER d
    /// node of the two p nodes: a passive d node with the status 15 and an equal parameter with two hes nodes.
    #[test]
    fn the_normal_of_a_line_and_an_ellipse_makes_an_equal_parameter() {
        let (mut s, d) = line_and_ellipse();
        s.prepare_normal_for_resolve(d);
        let (&equal, fields) = s
            .p_nodes
            .equal_parameters
            .iter()
            .next()
            .expect("an EQUAL_PARAMETER d node");
        let size = fields.size.expect("the equal parameter");
        assert!(s.is_equal_para(size));
        assert_eq!(s.equal_size(size).hes.len(), 2);
        assert!(s.d_nodes[equal].bonds.iter().all(|&h| s.bonds[h].passive));
        let supports = s.normal_class(d).and_then(|c| c.supports).expect("a support array");
        // The second end (the ellipse) has no COINCIDENT of P and T (support 5).
        assert_eq!(supports[5], None);
        assert!(supports[1].is_some() && supports[3].is_some());
    }

    /// With the normal rotation, `fix_p_nodes` fixes the p node of the TANGENT support on the ellipse with a
    /// PARAMETER_VALUE d node, and the unfix makes it free again and prunes that d node with the status 15.
    #[test]
    fn the_p_node_of_the_tangent_support_is_fixed_for_the_solve() {
        let (mut s, d) = line_and_ellipse();
        s.prepare_normal_for_resolve(d);
        let p = s.main;
        let tangent = s
            .normal_class(d)
            .and_then(|c| c.supports)
            .into_iter()
            .flatten()
            .flatten()
            .find(|&x| s.d_nodes[x].kind == ConstraintKind::TANGENT)
            .expect("a TANGENT support");
        let q = s
            .find_pnodes(tangent)
            .into_iter()
            .flatten()
            .next()
            .expect("the p node of the TANGENT");
        assert_ne!(s.p_nodes.nodes[q].fixed, FixedState::FIXED);
        assert!(s.fix_p_nodes(p));
        assert_eq!(s.p_nodes.nodes[q].fixed, FixedState::FIXED);
        assert_eq!(s.partitions[p].plan.artificially_fixed_p_nodes, [q]);
        let parameter = s.p_nodes.nodes[q].parameter_bond.expect("a parameter bond");
        let value = s.bonds[parameter].d_node;
        assert_eq!(s.d_nodes[value].kind.0, 46);
        assert_ne!(s.d_nodes[value].flags & 0x4000, 0);
        assert_ne!(s.d_nodes[tangent].flags & 0x20, 0);
        assert!(s.unfix_artificially_fixed_p_nodes(p));
        assert_ne!(s.p_nodes.nodes[q].fixed, FixedState::FIXED);
        assert_eq!(s.d_status(value), NodeStatus::Redundant as i32);
        assert_eq!(s.d_nodes[tangent].flags & 0x20, 0);
        assert!(s.partitions[p].plan.artificially_fixed_p_nodes.is_empty());
        assert!(!s.unfix_artificially_fixed_p_nodes(p));
    }

    #[test]
    fn two_circles_intersect_on_the_side_of_the_help_point() {
        let linear = 1.0e-8;
        let (c1, c2) = ((Vec2::new(0.0, 0.0), 5.0), (Vec2::new(8.0, 0.0), 5.0));
        // The two points are (4, ±3). The help point selects the side.
        assert_eq!(
            circ_circ_intersection(c1, c2, Vec2::new(4.0, 1.0), linear),
            Some(Vec2::new(4.0, 3.0))
        );
        assert_eq!(
            circ_circ_intersection(c1, c2, Vec2::new(4.0, -1.0), linear),
            Some(Vec2::new(4.0, -3.0))
        );
        // Two circles that touch from outside give the touch point.
        let touch = circ_circ_intersection(
            (Vec2::new(0.0, 0.0), 2.0),
            (Vec2::new(4.0, 0.0), 2.0),
            Vec2::ZERO,
            linear,
        );
        assert_eq!(touch, Some(Vec2::new(2.0, 0.0)));
        // Circles that are too far apart, one inside the other, or concentric give no point.
        let far = circ_circ_intersection(
            (Vec2::new(0.0, 0.0), 1.0),
            (Vec2::new(5.0, 0.0), 1.0),
            Vec2::ZERO,
            linear,
        );
        assert_eq!(far, None);
        let inside = circ_circ_intersection(
            (Vec2::new(0.0, 0.0), 5.0),
            (Vec2::new(1.0, 0.0), 1.0),
            Vec2::ZERO,
            linear,
        );
        assert_eq!(inside, None);
        assert_eq!(circ_circ_intersection(c1, c1, Vec2::ZERO, linear), None);
    }
}
