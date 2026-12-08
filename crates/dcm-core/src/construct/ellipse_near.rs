//! The near points of an ellipse and a circle or a second ellipse: the cases 2 and 3 of
//! `DCM2_ellipse_near_point(e, g, he, hg, null)` (0x446980), task B.3.
//!
//! `DCM2_gm_near_point` (0x5ccef0) calls this function in its case 3 (an ellipse), after the help points of the two
//! geometries (`DCM2_help_point(x, false)`, 0x61c740): a help parameter for an ellipse and a help vector for a
//! circle. `circle_near_point` (0x5cdca0) asks `DCM2_gm_near_point` again with the two geometries in the opposite
//! sequence for an ellipse, thus a circle and an ellipse always come here with the ellipse first.
//!
//! An ellipse of the port has no extension (slots 108 and 109 give null), thus the branches of an extension do not
//! occur. `gdb` measured the two cases in `set_depth` (0x431690) of the CAD seeds 11241, 8063 (a circle), and 7060
//! (two ellipses).

use d3u::geom::Vec2;

use super::bond::BondGlobals;
use super::ellipse::{
    div, ellipse_near_projected_point, ellipse_point, ellipse_projected_point, ellipse_tangent, help_parameter_point,
};
use super::geometry::{BondGeometry, ViewContext};
use crate::measure::dimension_points::{HelpVector, gm_projected_point};
use crate::measure::geometries::gm_distance_to_point;
use crate::model::help_parameter::{HelpParameter, ParametricLimits};
use crate::system::newton_1d::{Nr1Geometry, Nr1Limits};
use crate::system::newton_2d::{Newton2d, Nr2Derivs, Nr2Interface};

/// The step of the grid of `estimate_near_point` (the double 0.4 at 0xb89f30).
const GRID_STEP: f64 = 0.4;
/// The number of the grid values of each ellipse in `estimate_near_point` (`mov [rsp+…], 10h`).
const GRID_COUNT: i32 = 16;
/// The limit of |n1 × n2| of the two unit tangents of a grid pair in `estimate_near_point` (0.7 at 0xb90ce0).
const TANGENT_CROSS_LIMIT: f64 = 0.7;
/// The end n of the starts of the case 2 for the g2 globals byte +137 clear (`sbb`, `and 4`, `add 4`): 8. The byte
/// set gives 4.
const STARTS_END: i32 = 8;

/// The case 2 of `DCM2_ellipse_near_point(e, c, he, hc, null)` (0x446980): the near points of an ellipse with no
/// extension and a circle. The result is 0 for a failed projection, else 1. O(k) in the iterations of the eight
/// projections.
///
/// 1. q is the centre of the circle (slot 53 with `true`). [`ellipse_near_projected_point`] of q gives t and the
///    status. The status 0 gives the result 0, and `he` and `hc` do not change.
/// 2. The best parameter b is t, and the best distance D is `DCM2_gm_distance_to_point(P(t), circle)` with P of
///    [`ellipse_point`].
/// 3. For i of 1 thru 3, the start sᵢ = `fmod(((i·0.5)·π) + t, 2π)`. Then, for i of 4 thru n − 1, sᵢ =
///    `fmod((i·0.5)·π, 2π)`, with no t. n is 8 if the g2 globals byte +137 is 0, else 4. The port keeps no byte +137:
///    it is 0 outside the pass of the old near point of `compute` (0x762f50), and `set_depth` runs before `compute`.
/// 4. For each start: [`ellipse_projected_point`] of q from sᵢ (mapped) gives the parameter u. A failed projection
///    sets the status 0, but the result stays 1. Else, with d = `DCM2_gm_distance_to_point(P(u), circle)`, D > d
///    (`comisd` with `jbe`, thus a NaN does not change b) gives b = u and D = d.
/// 5. `he` gets `new_parameter(b)` (slot 8), and `hc` gets `new_vector` (slot 7) of
///    `DCM2_gm_projected_point(he.vector(true), circle)`.
///
/// `gdb` measured the CAD seed 11241: t = 0x400c60e493e3262c (the status 1), the eight distances, and the best
/// parameter t. The key of `set_depth` was 0x3fedd3fbe023f1cf, the same as the port.
///
/// # Panics
///
/// For the panics of [`ellipse_projected_point`] and of [`help_parameter_point`].
pub fn ellipse_circle_near_point(
    ellipse: &BondGeometry,
    circle: &BondGeometry,
    he: &mut HelpParameter,
    hc: &mut HelpVector,
    globals: &BondGlobals,
) -> i32 {
    use core::f64::consts::{PI, TAU};
    let ctx = &globals.view;
    let q = circle.value(ctx);
    let (t, status) = ellipse_near_projected_point(q, ellipse, globals);
    if status == 0 {
        return 0;
    }
    let mut best = t;
    let mut distance = gm_distance_to_point(ellipse_point(ellipse, t, ctx), circle, ctx);
    let starts = (1..4)
        .map(|i| d3u::maths::fmod(((f64::from(i) * 0.5) * PI) + t, TAU))
        .chain((4..STARTS_END).map(|i| d3u::maths::fmod((f64::from(i) * 0.5) * PI, TAU)));
    for start in starts {
        let (u, failed) = ellipse_projected_point(q, start, ellipse, false, globals);
        if failed {
            continue;
        }
        let d = gm_distance_to_point(ellipse_point(ellipse, u, ctx), circle, ctx);
        if distance > d {
            (best, distance) = (u, d);
        }
    }
    he.new_parameter(best, ParametricLimits::ELLIPSE, globals.epsilon);
    let (p, _) = gm_projected_point(help_parameter_point(ellipse, he, ctx), circle, globals);
    hc.new_vector(p);
    1
}

/// `DCM2_ellipse_near_point(e, g, he, hg, null)` (0x446980) of an ellipse with no extension, for a caller that reads
/// only `he`. The result is the result of the case of the type of `g`: the status of the projection for a point, 1
/// for a line, [`ellipse_circle_near_point`] for a circle, and [`ellipses_near_point`] for an ellipse. Each other type
/// gives 0. O(k) in the iterations of the projections or of the solve.
///
/// - The case 0 (a point): [`ellipse_near_projected_point`] of p = `value(true)` of the point gives
///   t and the status. A status that is not 0 gives `he.new_parameter(t)` (slot 8), and `hg` gets p.
/// - The case 1 (a line): d = `line_direction(true, true)` (slot 52), b = `line_base_point(true)` (slot 51), and
///   `he.new_parameter(ellipse_parameter_line(b, d))`. `hg` gets the projection of `he.vector(true)` onto the line.
///
/// # Panics
///
/// For the type 17 (task B.4), and for the panics of the projections, of [`ellipse_circle_near_point`], and of
/// [`ellipses_near_point`].
pub fn ellipse_near_point(
    ellipse: &BondGeometry,
    g: &BondGeometry,
    he: &mut HelpParameter,
    globals: &BondGlobals,
) -> i32 {
    use crate::model::kinds::GeometryKind;
    let ctx = &globals.view;
    match g.kind {
        GeometryKind::POINT => {
            let (t, status) = ellipse_near_projected_point(g.value(ctx), ellipse, globals);
            if status != 0 {
                he.new_parameter(t, ParametricLimits::ELLIPSE, globals.epsilon);
            }
            status
        }
        GeometryKind::LINE => {
            // The projection for `hg`, which this caller does not keep: the reads of a part child line (the base
            // point, then the direction) are measured with `gdb` in `cad_9205_30` (`DCM2_dm_relax_parameter` of
            // `DCM2_r_pa_l`).
            let _ = ellipse_line_near_point(ellipse, g, he, globals);
            1
        }
        GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE => {
            ellipse_circle_near_point(ellipse, g, he, &mut HelpVector::default(), globals)
        }
        GeometryKind::ELLIPSE => ellipses_near_point(ellipse, g, he, &mut HelpParameter::new(false), globals),
        GeometryKind(17) => panic!("DCM2_ellipse_near_point (0x446980) of the type 17 comes with task B.4"),
        _ => 0,
    }
}

/// `DCM2_dim_end::dm_parametric_dimension_point(&t, curve, other)` (0x395140) of an end with no help object (+24): the
/// value t. O(k) in the iterations of the projection.
///
/// 1. If `other` has a bit of the type bits 0xF0078 (a parametric curve or an offset), the value comes from
///    `dm_get_parameters` (0x394180).
/// 2. Else two help points with `unmapped` of their ends (0 for an end with no help object) go to
///    `DCM2_ellipse_near_point(curve, other, hc, ho, null)` ([`ellipse_near_point`]). A result other than 0 gives
///    `parameter(true)` of hc in the apply state `state`, else the value is 0. A curve that is not an ellipse gives
///    0.0.
///
/// # Panics
///
/// For the step 1 (task N.3), for an offset ellipse `curve` (the type 19, slot 114, task G.7), and for the panics of
/// [`ellipse_near_point`].
#[must_use]
pub fn dimension_point_without_help(
    curve: &BondGeometry,
    other: &BondGeometry,
    globals: &BondGlobals,
    state: crate::model::view::ApplyState,
) -> f64 {
    use crate::model::kinds::GeometryKind;
    assert!(
        other.type_bit() & 0xF_0078 == 0,
        "dm_get_parameters (0x394180) of dm_parametric_dimension_point (0x395140) comes with task N.3"
    );
    if curve.kind != GeometryKind::ELLIPSE {
        assert!(
            curve.kind != GeometryKind::OFFSET_ELLIPSE,
            "dm_parametric_dimension_point (0x395140) of an offset ellipse comes with task G.7"
        );
        return 0.0;
    }
    let mut help = HelpParameter::new(false);
    if ellipse_near_point(curve, other, &mut help, globals) == 0 {
        return 0.0;
    }
    help.parameter(state, true)
}

/// The case 1 (a line `g`) of `DCM2_ellipse_near_point` (0x446980): d = `line_direction(true, true)` (slot 52), b =
/// `line_base_point(true)` (slot 51), and `he.new_parameter(ellipse_parameter_line(b, d))`. The result is the
/// projection of `he.vector(true)` onto the line (`DCM2_gm_projected_point`, with no flag), the point of `hg`. O(1).
fn ellipse_line_near_point(
    ellipse: &BondGeometry,
    g: &BondGeometry,
    he: &mut HelpParameter,
    globals: &BondGlobals,
) -> Vec2 {
    let ctx = &globals.view;
    let d = g.line_direction(ctx, true, true);
    let base = g.line_base_point(ctx);
    let t = super::ellipse::ellipse_parameter_line(base, d, ellipse, ctx);
    he.new_parameter(t, ParametricLimits::ELLIPSE, globals.epsilon);
    gm_projected_point(help_parameter_point(ellipse, he, ctx), g, globals).0
}

/// The case 3 of `DCM2_gm_near_point(&q, g, ellipse, &failed)` (0x5ccef0): the near point on an ellipse with no
/// extension and the near point q on `g`, or `None` for the result 0 of `DCM2_ellipse_near_point(ellipse, g, he, hg,
/// null)` (0x446980). O(k) in the iterations of the projections or of the solve.
///
/// `he` is the help parameter of the ellipse and `hg` the help point of `g` (`DCM2_help_point(x, false)`, 0x61c740:
/// a help vector for a point, a line, or a circle, and a help parameter for an ellipse). The cases of
/// `DCM2_ellipse_near_point` write them:
///
/// - The case 0 (a point): as in [`ellipse_near_point`]. `hg` gets p = `value(true)` (slot 7).
/// - The case 1 (a line): as in [`ellipse_near_point`]. `hg` gets the projection of `he.vector(true)` onto the line
///   (`DCM2_gm_projected_point`, with no flag).
/// - The case 2 (a circle): [`ellipse_circle_near_point`]. The case 3 (an ellipse): [`ellipses_near_point`].
/// - Each other type gives the result 0.
///
/// The result is (`he.vector(true)`, `hg.vector(true)`), with slot 3 of each help point.
///
/// # Panics
///
/// For the type 17 (task B.4), and for the panics of the projections, of [`ellipse_circle_near_point`], and of
/// [`ellipses_near_point`].
pub fn gm_ellipse_near_point(g: &BondGeometry, ellipse: &BondGeometry, globals: &BondGlobals) -> Option<(Vec2, Vec2)> {
    use crate::model::kinds::GeometryKind;
    let ctx = &globals.view;
    let mut he = HelpParameter::new(false);
    let q = match g.kind {
        GeometryKind::POINT => {
            let p = g.value(ctx);
            let (t, status) = ellipse_near_projected_point(p, ellipse, globals);
            if status == 0 {
                return None;
            }
            he.new_parameter(t, ParametricLimits::ELLIPSE, globals.epsilon);
            let mut hg = HelpVector::default();
            hg.new_vector(p);
            hg.vector(ctx.state, true)
        }
        GeometryKind::LINE => {
            let mut hg = HelpVector::default();
            hg.new_vector(ellipse_line_near_point(ellipse, g, &mut he, globals));
            hg.vector(ctx.state, true)
        }
        GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE => {
            let mut hg = HelpVector::default();
            if ellipse_circle_near_point(ellipse, g, &mut he, &mut hg, globals) == 0 {
                return None;
            }
            hg.vector(ctx.state, true)
        }
        GeometryKind::ELLIPSE => {
            let mut hg = HelpParameter::new(false);
            if ellipses_near_point(ellipse, g, &mut he, &mut hg, globals) == 0 {
                return None;
            }
            help_parameter_point(g, &hg, ctx)
        }
        GeometryKind(17) => panic!("DCM2_ellipse_near_point (0x446980) of the type 17 comes with task B.4"),
        _ => return None,
    };
    Some((help_parameter_point(ellipse, &he, ctx), q))
}

/// `estimate_near_point(e1, e2, &t1, &t2)` (0x440000, static): the start parameters of the near points of two
/// ellipses with no extension, from a grid of 16 × 16 parameters. O(1): 256 pairs.
///
/// The parameter t1 of `e1` (the outer loop) and t2 of `e2` (the inner loop) start at 0.0, and each adds 0.4 after
/// each pass (`addsd`, not a product). For each pair: d = |P1(t1) − P2(t2)| ([`ellipse_point`]), and n1 and n2 are
/// the normalised tangents ([`ellipse_tangent`], `D3U_normalise`). A pair with |n1 × n2| > 0.7 (`comisd` with `ja`,
/// thus a NaN continues) is not used. The first pair that is used, and each pair after it with B > d (`comisd` with
/// `jbe`), gives the outputs and B = d. With no pair, the outputs are 0.0.
fn estimate_near_point(e1: &BondGeometry, e2: &BondGeometry, ctx: &ViewContext) -> (f64, f64) {
    let mut outputs = (0.0, 0.0);
    let mut best = 0.0;
    let mut first = true;
    let mut t1 = 0.0;
    for _ in 0..GRID_COUNT {
        let mut t2 = 0.0;
        for _ in 0..GRID_COUNT {
            let p2 = ellipse_point(e2, t2, ctx);
            let p1 = ellipse_point(e1, t1, ctx);
            let d = (p1 - p2).length();
            let n2 = ellipse_tangent(e2, t2, ctx).normalised();
            let n1 = ellipse_tangent(e1, t1, ctx).normalised();
            let parallel_enough = crate::branch::jbe(n1.cross(n2).abs(), TANGENT_CROSS_LIMIT);
            if parallel_enough && (first || best > d) {
                first = false;
                outputs = (t1, t2);
                best = d;
            }
            t2 += GRID_STEP;
        }
        t1 += GRID_STEP;
    }
    outputs
}

/// The data of the turning points of two ellipses: `DCM2_ell_ell_turn_pt_data` (constructor 0x442b40, vtable
/// 0xd8f120), the interface of the 2-D Newton solve of `ellipse_ellipse_tp`. u is the parameter of `e1`, v the
/// parameter of `e2`. The solution has parallel tangents and P1 − P2 on the normal of `e2`.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct EllEllTurnPtData<'a> {
    /// The first ellipse (+8)
    pub e1: BondGeometry<'a>,
    /// The second ellipse (+16)
    pub e2: BondGeometry<'a>,
    /// A1 and B1 of `DCM2_ellipse_vectors` of `e1` (+24, +40)
    pub vectors_1: (Vec2, Vec2),
    /// A2 and B2 of `DCM2_ellipse_vectors` of `e2` (+56, +72)
    pub vectors_2: (Vec2, Vec2),
    /// A1·A1 − B1·B1 (+88)
    pub k1: f64,
    /// A2·A2 − B2·B2 (+96)
    pub k2: f64,
    /// The globals of `e1`: ε₁₀ (manager +104), A (manager +96), L (manager +88), and Lg (g2 +88)
    pub globals: BondGlobals,
}

impl<'a> EllEllTurnPtData<'a> {
    /// `DCM2_ell_ell_turn_pt_data(e1, e2)` (0x442b40). The limit handlers of u (+104) and v (+232) are
    /// `DCM2_ellipse_limits` (vtable 0xd8c938) with the curve limits ±10π and the byte `unmapped` clear. O(1).
    #[must_use]
    pub fn new(e1: BondGeometry<'a>, e2: BondGeometry<'a>, globals: &BondGlobals) -> Self {
        let ctx = &globals.view;
        let vectors_1 = e1.ellipse_vectors(ctx);
        let vectors_2 = e2.ellipse_vectors(ctx);
        let k = |(a, b): (Vec2, Vec2)| a.dot(a) - b.dot(b);
        Self {
            e1,
            e2,
            vectors_1,
            vectors_2,
            k1: k(vectors_1),
            k2: k(vectors_2),
            globals: *globals,
        }
    }

    /// The unit tangent u, its derivative u′, the tangent T, and the length |T| of one ellipse at the parameter with
    /// the sine s and the cosine c: the two blocks of `NR2_data`. O(1).
    ///
    /// T = ((−A)·s) + (B·c). If ε₁₀ is more than |T| (`D3U_vec2::length`), T = (1, 0). Then with q = T·T and
    /// r = √q: u = T/r and u′ = ((r·(((−A)·c) − (B·s))) − (((u·k)·s)·c))/q.
    fn unit_tangent(&self, (a, b): (Vec2, Vec2), k: f64, s: f64, c: f64) -> (Vec2, Vec2, Vec2, f64) {
        let mut t = (-a) * s + b * c;
        if self.globals.epsilon > t.length().abs() {
            t = Vec2::new(1.0, 0.0);
        }
        let q = t.dot(t);
        let r = d3u::maths::sqrt(q);
        let u = div(t, r);
        let curve = ((u * k) * s) * c;
        let du = div((((-a) * c) - (b * s)) * r - curve, q);
        (u, du, t, r)
    }
}

impl Nr2Interface for EllEllTurnPtData<'_> {
    /// `DCM2_ell_ell_turn_pt_data::NR2_data(derivs, u, v)` (0x43cd10). O(1).
    ///
    /// With (s2, c2) = `sincos(v)` first, then (s1, c1) = `sincos(u)`: P1 = (centre1 + A1·c1) + B1·s1 and P2 =
    /// (centre2 + A2·c2) + B2·s2 (slot 55 with `true`), and the unit tangents of `unit_tangent`. With
    /// w = P1 − P2: r1 = u1 × u2, r2 = w·u2, ∂r1/∂u = u1′ × u2, ∂r1/∂v = u1 × u2′, ∂r2/∂u = T1·u2, and ∂r2/∂v =
    /// w·u2′ − |T2|. The result is `true`.
    fn data(&mut self, derivs: &mut Nr2Derivs, u: f64, v: f64) -> bool {
        let ctx = self.globals.view;
        let (s2, c2) = d3u::maths::sincos(v);
        let (s1, c1) = d3u::maths::sincos(u);
        let (a1, b1) = self.vectors_1;
        let (a2, b2) = self.vectors_2;
        let p1 = (self.e1.ellipse_centre(&ctx, true) + a1 * c1) + b1 * s1;
        let p2 = (self.e2.ellipse_centre(&ctx, true) + a2 * c2) + b2 * s2;
        let (u1, du1, t1, _) = self.unit_tangent(self.vectors_1, self.k1, s1, c1);
        let (u2, du2, _, r2) = self.unit_tangent(self.vectors_2, self.k2, s2, c2);
        let w = p1 - p2;
        derivs.r1 = u1.cross(u2);
        derivs.r2 = w.dot(u2);
        derivs.r1_u = du1.cross(u2);
        derivs.r1_v = u1.cross(du2);
        derivs.r2_u = t1.dot(u2);
        derivs.r2_v = w.dot(du2) - r2;
        true
    }

    /// `NR2_solved(r1, r2)` (0x44a1a0): ε₁₀ > |r1| and Lg > |r2|.
    fn solved(&self, r1: f64, r2: f64) -> bool {
        self.globals.epsilon > r1.abs() && self.globals.accuracy > r2.abs()
    }

    /// `NR2_solved_low(r1, r2)` (0x44a1e0): A > |r1| and L > |r2|.
    fn solved_low(&self, r1: f64, r2: f64) -> bool {
        self.globals.angular > r1.abs() && self.globals.linear > r2.abs()
    }

    /// Slot 1 (0x43c340): the `DCM2_ellipse_limits` at +104.
    fn bounds_u(&self) -> Option<Nr1Limits> {
        Some(Nr1Limits::Ellipse { unmapped: false })
    }

    /// Slot 2 (0x43c350): the `DCM2_ellipse_limits` at +232.
    fn bounds_v(&self) -> Option<Nr1Limits> {
        Some(Nr1Limits::Ellipse { unmapped: false })
    }

    /// `u_geom` (0x44a220): `e1`, which does not snap a parameter.
    fn u_geometry(&self) -> Option<Nr1Geometry> {
        Some(Nr1Geometry {
            kind: self.e1.kind,
            accuracy: ParametricLimits::ELLIPSE.accuracy(self.globals.epsilon),
        })
    }

    /// `v_geom` (0x44a230): `e2`.
    fn v_geometry(&self) -> Option<Nr1Geometry> {
        Some(Nr1Geometry {
            kind: self.e2.kind,
            accuracy: ParametricLimits::ELLIPSE.accuracy(self.globals.epsilon),
        })
    }

    /// Slot 61 of `e1` (the variable 0) or `e2` (the variable 1) in `generate_zero_curvature_step` (0x74b1f0): P″ of
    /// `DCM2_ellipse::parametric_evaluator` with the transform and the side `DCM_PN_DEFAULT`. O(1).
    fn geometry_second_derivative(&self, i: usize, t: f64) -> Vec2 {
        let e = if i == 0 { &self.e1 } else { &self.e2 };
        super::spline_root::parametric_derivatives(e, t, super::spline_root::PN_DEFAULT, &self.globals).second
    }

    /// Slot 66 of an ellipse: the limits 0 and 2π with no limit flag. O(1).
    fn geometry_limits(&self, _i: usize) -> ParametricLimits {
        ParametricLimits::ELLIPSE
    }

    /// Slot 199 of an ellipse: the handler +456 is null. O(1).
    fn geometry_bounds_handler(&self, _i: usize) -> Option<Nr1Limits> {
        None
    }
}

/// `ellipse_ellipse_tp(e1, e2, t1, t2, &o1, &o2, null)` (0x446720, static): the 2-D Newton solve of
/// [`EllEllTurnPtData`] from (t1, t2) (`DCM2_newtraph_2D::run_solver` with the manager and g2 globals of `e1`). The
/// result is the success and (o1, o2). O(k) in the iterations of the solve, a maximum of 40.
///
/// A failed solve calls `DCM2_geometry::identical(e1, e2)` (0x5c49f0, with L and A of the manager globals of `e1`).
/// Identical ellipses give o1 = t1, o2 = `DCM2_ellipse_parameter(e2, P1 − c2)` (0x4402e0), and the success. P1 is the
/// point of `e1` at t1 (slot 61 with `true` and the side 2), and c2 is `value(true)` of `e2` (slot 169). Else o1 =
/// t1, o2 = t2, and the result `false`.
///
/// # Panics
///
/// For the panics of [`Newton2d::run_solver`].
pub(crate) fn ellipse_ellipse_tp(
    e1: &BondGeometry,
    e2: &BondGeometry,
    t1: f64,
    t2: f64,
    globals: &BondGlobals,
) -> (bool, f64, f64) {
    let mut si = EllEllTurnPtData::new(*e1, *e2, globals);
    let mut solver = Newton2d::default();
    if let Some([o1, o2]) = solver.run_solver(&mut si, [t1, t2], globals.angular, globals.epsilon) {
        return (true, o1, o2);
    }
    let ctx = &globals.view;
    if !super::identical::identical(e1, e2, globals.linear, globals.angular, false, ctx) {
        return (false, t1, t2);
    }
    let (p1, _) = super::spline_root::parametric_point(e1, ctx, t1, 2);
    let c2 = e2.value(ctx);
    (true, t1, super::ellipse::ellipse_parameter(e2, p1 - c2, globals))
}

/// The data of the normal turning points of two ellipses: `DCM2_ell_ell_ntp_data` (constructor 0x442d60, vtable
/// 0xd8f1b8), the interface of the 2-D Newton solve of [`ellipse_ellipse_ntp`]. u is the parameter of `e1`, v the
/// parameter of `e2`. The solution has perpendicular tangents and P1 − P2 on the normal of `e2`.
///
/// The constructor, the limit handlers, `NR2_solved` (0x44a240), `NR2_solved_low` (0x44a280), `u_geom`, and `v_geom`
/// are the same as those of [`EllEllTurnPtData`], thus the data keeps one. Only `NR2_data` is different.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct EllEllNtpData<'a>(pub EllEllTurnPtData<'a>);

impl Nr2Interface for EllEllNtpData<'_> {
    /// `DCM2_ell_ell_ntp_data::NR2_data(derivs, u, v)` (0x43d370). O(1).
    ///
    /// The points P1 and P2 and the unit tangents are those of `DCM2_ell_ell_turn_pt_data::NR2_data`. With
    /// w = P1 − P2: r1 = u1·u2, r2 = w·u2, ∂r1/∂u = u1′·u2, ∂r1/∂v = u1·u2′, ∂r2/∂u = T1·u2, and ∂r2/∂v = w·u2′ − |T2|
    /// (the scalar products `D3U_vec2::operator%` in place of the cross products of the turning points). The result is
    /// `true`.
    fn data(&mut self, derivs: &mut Nr2Derivs, u: f64, v: f64) -> bool {
        let d = &self.0;
        let ctx = d.globals.view;
        let (s2, c2) = d3u::maths::sincos(v);
        let (s1, c1) = d3u::maths::sincos(u);
        let (a1, b1) = d.vectors_1;
        let (a2, b2) = d.vectors_2;
        let p1 = (d.e1.ellipse_centre(&ctx, true) + a1 * c1) + b1 * s1;
        let p2 = (d.e2.ellipse_centre(&ctx, true) + a2 * c2) + b2 * s2;
        let (u1, du1, t1, _) = d.unit_tangent(d.vectors_1, d.k1, s1, c1);
        let (u2, du2, _, r2) = d.unit_tangent(d.vectors_2, d.k2, s2, c2);
        let w = p1 - p2;
        derivs.r1 = u1.dot(u2);
        derivs.r2 = w.dot(u2);
        derivs.r1_u = du1.dot(u2);
        derivs.r1_v = u1.dot(du2);
        derivs.r2_u = t1.dot(u2);
        derivs.r2_v = w.dot(du2) - r2;
        true
    }

    /// `NR2_solved(r1, r2)` (0x44a240): ε₁₀ > |r1| and Lg > |r2|.
    fn solved(&self, r1: f64, r2: f64) -> bool {
        self.0.solved(r1, r2)
    }

    /// `NR2_solved_low(r1, r2)` (0x44a280): A > |r1| and L > |r2|.
    fn solved_low(&self, r1: f64, r2: f64) -> bool {
        self.0.solved_low(r1, r2)
    }

    /// Slot 1 (0x43c340): the `DCM2_ellipse_limits` at +104.
    fn bounds_u(&self) -> Option<Nr1Limits> {
        self.0.bounds_u()
    }

    /// Slot 2 (0x43c350): the `DCM2_ellipse_limits` at +232.
    fn bounds_v(&self) -> Option<Nr1Limits> {
        self.0.bounds_v()
    }

    /// `u_geom` (0x44a2c0): `e1`.
    fn u_geometry(&self) -> Option<Nr1Geometry> {
        self.0.u_geometry()
    }

    /// `v_geom` (0x44a2d0): `e2`.
    fn v_geometry(&self) -> Option<Nr1Geometry> {
        self.0.v_geometry()
    }

    /// Slot 61 of the ellipse of the variable `i`, as for [`EllEllTurnPtData`]. O(1).
    fn geometry_second_derivative(&self, i: usize, t: f64) -> Vec2 {
        self.0.geometry_second_derivative(i, t)
    }

    /// Slot 66 of an ellipse. O(1).
    fn geometry_limits(&self, i: usize) -> ParametricLimits {
        self.0.geometry_limits(i)
    }

    /// Slot 199 of an ellipse: none. O(1).
    fn geometry_bounds_handler(&self, i: usize) -> Option<Nr1Limits> {
        self.0.geometry_bounds_handler(i)
    }
}

/// `ellipse_ellipse_ntp(e1, e2, t1, t2, &o1, &o2)` (0x4475e0, static): the 2-D Newton solve of [`EllEllNtpData`] from
/// (t1, t2) (`DCM2_newtraph_2D::run_solver` with the manager and g2 globals of `e1`). A failed solve gives o1 = t1 and
/// o2 = t2. The result is the success and (o1, o2). O(k) in the iterations of the solve, a maximum of 40.
///
/// # Panics
///
/// For the panics of [`Newton2d::run_solver`].
#[must_use]
pub fn ellipse_ellipse_ntp(
    e1: &BondGeometry,
    e2: &BondGeometry,
    t1: f64,
    t2: f64,
    globals: &BondGlobals,
) -> (bool, f64, f64) {
    let mut si = EllEllNtpData(EllEllTurnPtData::new(*e1, *e2, globals));
    let mut solver = Newton2d::default();
    match solver.run_solver(&mut si, [t1, t2], globals.angular, globals.epsilon) {
        Some([o1, o2]) => (true, o1, o2),
        None => (false, t1, t2),
    }
}

/// The data of the normal turning points of a parametric curve and an ellipse: `DCM2_pa_ell_ntp_data` (constructor
/// 0x777170, vtable 0xd97f98), the interface of the 2-D Newton solve of [`parametric_ellipse_normal_tp`]. u is the
/// parameter of the curve, v the parameter of the ellipse. The solution has P − Q on the normal of the curve, and the
/// tangent of the ellipse on that normal.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct PaEllNtpData<'a> {
    /// The curve (+48): a spline, a conic, or a parametric curve
    pub curve: BondGeometry<'a>,
    /// The ellipse (+56)
    pub ellipse: BondGeometry<'a>,
    /// A and B of `DCM2_ellipse_vector_a` and `DCM2_ellipse_vector_b` of the ellipse (+8, +24)
    pub vectors: (Vec2, Vec2),
    /// A·A − B·B (+40)
    pub k: f64,
    /// The globals of the curve: ε₁₀ (manager +104), A (manager +96), L (manager +88), and Lg (g2 +88)
    pub globals: BondGlobals,
}

impl<'a> PaEllNtpData<'a> {
    /// `DCM2_pa_ell_ntp_data(curve, ellipse)` (0x777170). The limit handler of v (+64) is a `DCM2_ellipse_limits`
    /// (vtable 0xd8c938) with the curve limits ±10π on the ellipse. O(1).
    #[must_use]
    pub fn new(curve: BondGeometry<'a>, ellipse: BondGeometry<'a>, globals: &BondGlobals) -> Self {
        let vectors = ellipse.ellipse_vectors(&globals.view);
        let (a, b) = vectors;
        Self {
            curve,
            ellipse,
            vectors,
            k: a.dot(a) - b.dot(b),
            globals: *globals,
        }
    }
}

impl Nr2Interface for PaEllNtpData<'_> {
    /// `DCM2_pa_ell_ntp_data::NR2_data(derivs, u, v)` (0x7777e0): `DCM2_curve_data(curve, u, true, DCM_PN_DEFAULT)`
    /// and `get_data` (0x7773a0). O(p²) in the degree of the curve.
    ///
    /// `DCM2_parametric_derivatives` gives P, P′, T, and T′ of the curve at u. With (s, c) = `sincos(v)`: Q = (c₀ +
    /// A·c) + B·s with the centre c₀ (slot 55 with `true`), the tangent Tv = ((−A)·s) + B·c, q = Tv·Tv, r = √q, the
    /// unit tangent n = Tv/r, and n′ = ((r·(((−A)·c) − (B·s))) − (((n·k)·s)·c))/q. With w = Q − P: r1 = w·T, r2 = n·T,
    /// ∂r1/∂u = (w·T′) + ((−P′)·T), ∂r1/∂v = Tv·T, ∂r2/∂u = n·T′, and ∂r2/∂v = n′·T. The result is `true`.
    fn data(&mut self, derivs: &mut Nr2Derivs, u: f64, v: f64) -> bool {
        let ctx = self.globals.view;
        let (s, c) = d3u::maths::sincos(v);
        let d =
            super::spline_root::parametric_derivatives(&self.curve, u, super::spline_root::PN_DEFAULT, &self.globals);
        let (a, b) = self.vectors;
        let q_point = (self.ellipse.ellipse_centre(&ctx, true) + a * c) + b * s;
        let tv = (-a) * s + b * c;
        let q = tv.dot(tv);
        let r = d3u::maths::sqrt(q);
        let n = div(tv, r);
        let curve = ((n * self.k) * s) * c;
        let dn = div((((-a) * c) - (b * s)) * r - curve, q);
        let w = q_point - d.point;
        derivs.r1 = w.dot(d.tangent);
        derivs.r2 = n.dot(d.tangent);
        let minus = (-d.first).dot(d.tangent);
        derivs.r1_u = w.dot(d.tangent_derivative) + minus;
        derivs.r1_v = tv.dot(d.tangent);
        derivs.r2_u = n.dot(d.tangent_derivative);
        derivs.r2_v = dn.dot(d.tangent);
        true
    }

    /// `NR2_solved(r1, r2)` (0x76d9e0): Lg > |r1| and ε₁₀ > |r2|.
    fn solved(&self, r1: f64, r2: f64) -> bool {
        self.globals.accuracy > r1.abs() && self.globals.epsilon > r2.abs()
    }

    /// `NR2_solved_low(r1, r2)` (0x76da20): L > |r1| and A > |r2|.
    fn solved_low(&self, r1: f64, r2: f64) -> bool {
        self.globals.linear > r1.abs() && self.globals.angular > r2.abs()
    }

    /// `NR2_bounds_u` (0x76da60): slot 199 (`bounds_handler`) of the curve.
    fn bounds_u(&self) -> Option<Nr1Limits> {
        Some(self.curve.nr1_curve_limits())
    }

    /// `NR2_bounds_v`: the `DCM2_ellipse_limits` at +64.
    fn bounds_v(&self) -> Option<Nr1Limits> {
        Some(Nr1Limits::Ellipse { unmapped: false })
    }

    /// `u_geom` (0x784c90): the curve.
    fn u_geometry(&self) -> Option<Nr1Geometry> {
        Some(super::points_lines::pp_lpa::curve_geometry(&self.curve, &self.globals))
    }

    /// `v_geom` (0x784ca0): the ellipse.
    fn v_geometry(&self) -> Option<Nr1Geometry> {
        Some(Nr1Geometry {
            kind: self.ellipse.kind,
            accuracy: ParametricLimits::ELLIPSE.accuracy(self.globals.epsilon),
        })
    }

    /// Slot 61 of the curve (the variable 0) or of the ellipse (the variable 1): P″ with the transform and the side
    /// `DCM_PN_DEFAULT`. O(p²) in the degree.
    fn geometry_second_derivative(&self, i: usize, t: f64) -> Vec2 {
        let g = if i == 0 { &self.curve } else { &self.ellipse };
        super::spline_root::parametric_derivatives(g, t, super::spline_root::PN_DEFAULT, &self.globals).second
    }

    /// Slot 66 of the curve (its limits) or of the ellipse (0 and 2π with no limit flag). O(1).
    fn geometry_limits(&self, i: usize) -> ParametricLimits {
        if i == 0 {
            self.curve.spline_limits()
        } else {
            ParametricLimits::ELLIPSE
        }
    }

    /// Slot 199 of the curve, or none for the ellipse. O(1).
    fn geometry_bounds_handler(&self, i: usize) -> Option<Nr1Limits> {
        (i == 0).then(|| self.curve.nr1_curve_limits())
    }
}

/// `ellipse_normal_tp(curve, ellipse, t1, t2, &o1, &o2)` (0x782540, static): the 2-D Newton solve of [`PaEllNtpData`]
/// from (t1, t2) (`DCM2_newtraph_2D::run_solver` with the manager and g2 globals of the curve). A failed solve gives
/// o1 = t1 and o2 = t2. The result is the success and (o1, o2). O(k) in the iterations of the solve, a maximum of 40.
///
/// # Panics
///
/// For the panics of [`Newton2d::run_solver`] and of the evaluator of the curve.
#[must_use]
pub fn parametric_ellipse_normal_tp(
    curve: &BondGeometry,
    ellipse: &BondGeometry,
    t1: f64,
    t2: f64,
    globals: &BondGlobals,
) -> (bool, f64, f64) {
    let mut si = PaEllNtpData::new(*curve, *ellipse, globals);
    let mut solver = Newton2d::default();
    match solver.run_solver(&mut si, [t1, t2], globals.angular, globals.epsilon) {
        Some([o1, o2]) => (true, o1, o2),
        None => (false, t1, t2),
    }
}

/// The circle case (the types 2 and 12) of `DCM2_ellipse_normal_tp(e, he, c, hc, he′, hc′)` (0x4485a0) for an ellipse
/// `e` with no extension. The result is the parameter of `he′` (before `new_parameter`, slot 8) and the vector of
/// `hc′` (slot 7). O(k) in the iterations of the solve.
///
/// 1. t₀ = `he.parameter(true)` (slot 4). The circle becomes a temporary ellipse E with no application: the centre c
///    (slot 53 with `true`), the direction (1, 0), and the two radii r (slot 54 with `true`), with the globals of `e`.
///    E has no extension, thus the search of 101 samples does not run.
/// 2. w = `hc.vector(true)` − c. If Lg (g2 globals +88) is more than |w|, x = 0. Else, with (A, B) of
///    `DCM2_ellipse_vectors` of E, x = `atan2(A × w, (−B) × w)`, plus 2π if x is less than 0.
/// 3. [`ellipse_ellipse_ntp`] of E and `e` from (x, t₀) gives (o1, o2). `he′` gets o2, and `hc′` gets the point of E
///    at o1 (`DCM2_ellipse_point`). The result of the original is the result of the solve, which the callers in
///    `relaxed_hps` (0x6fbcb0) do not read.
///
/// # Panics
///
/// For the panics of [`ellipse_ellipse_ntp`].
#[must_use]
pub fn ellipse_circle_normal_tp(
    ellipse: &BondGeometry,
    he: &HelpParameter,
    circle: &BondGeometry,
    hc: &HelpVector,
    globals: &BondGlobals,
) -> (f64, Vec2) {
    use crate::model::geometry::GeometryValue;
    use crate::model::kinds::GeometryKind;
    let ctx = &globals.view;
    let t0 = he.parameter(ctx.state, true);
    let c = circle.value(ctx);
    let r = circle.radius(ctx);
    let temporary = BondGeometry::new(
        GeometryKind::ELLIPSE,
        GeometryValue::Ellipse {
            centre: c,
            direction: Vec2::new(1.0, 0.0),
            major_radius: r,
            minor_radius: r,
        },
    );
    let w = hc.vector(ctx.state, true) - c;
    let x = if globals.accuracy > w.length() {
        0.0
    } else {
        let (a, b) = temporary.ellipse_vectors(ctx);
        let x = d3u::maths::atan2(a.cross(w), (-b).cross(w));
        if x < 0.0 { x + core::f64::consts::TAU } else { x }
    };
    let (_, o1, o2) = ellipse_ellipse_ntp(&temporary, ellipse, x, t0, globals);
    (o2, super::ellipse::ellipse_point(&temporary, o1, ctx))
}

/// The case 3 of `DCM2_ellipse_near_point(e1, e2, h1, h2, null)` (0x446980): the near points of two ellipses with no
/// extension. The result is 1, or 0 if `ellipse_ellipse_tp` fails. O(k) in the iterations of the solve.
///
/// `estimate_near_point` gives the start (t1, t2), and `ellipse_ellipse_tp` the solution (o1, o2). Then `h1` gets
/// `new_parameter(o1)` and `h2` gets `new_parameter(o2)` (slot 8). A failure does not change `h1` and `h2`.
///
/// `gdb` measured the CAD seed 7060: the start (0x3ff999999999999a, 0x3fd999999999999a), six evaluations, the
/// solution (0x3ff930a758cb3dce, 0xbf5d8df4e36a2f6b), and the key 0x3fea38c584580a98 of `set_depth`, the same as the
/// port.
///
/// # Panics
///
/// For the panics of `ellipse_ellipse_tp`.
pub fn ellipses_near_point(
    e1: &BondGeometry,
    e2: &BondGeometry,
    h1: &mut HelpParameter,
    h2: &mut HelpParameter,
    globals: &BondGlobals,
) -> i32 {
    let (t1, t2) = estimate_near_point(e1, e2, &globals.view);
    let (ok, o1, o2) = ellipse_ellipse_tp(e1, e2, t1, t2, globals);
    if !ok {
        return 0;
    }
    h1.new_parameter(o1, ParametricLimits::ELLIPSE, globals.epsilon);
    h2.new_parameter(o2, ParametricLimits::ELLIPSE, globals.epsilon);
    1
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::construct::bond::tests::globals;
    use crate::model::geometry::GeometryValue;
    use crate::model::kinds::GeometryKind;

    fn ellipse(centre: Vec2, direction: Vec2, a: f64, b: f64) -> BondGeometry<'static> {
        BondGeometry {
            copy: true,
            ..BondGeometry::new(
                GeometryKind::ELLIPSE,
                GeometryValue::Ellipse {
                    centre,
                    direction,
                    major_radius: a,
                    minor_radius: b,
                },
            )
        }
    }

    fn circle(centre: Vec2, radius: f64) -> BondGeometry<'static> {
        BondGeometry {
            copy: true,
            ..BondGeometry::new(GeometryKind::CIRCLE, GeometryValue::Circle { centre, radius })
        }
    }

    /// A circle outside an ellipse: the near point of the ellipse is the minimum of a fine scan of the distance to
    /// the circle, and the point of the circle is on the line from the centre of the circle to that point.
    #[test]
    fn the_near_point_of_a_circle_is_the_minimum_of_the_distance() {
        let g = globals();
        let e = ellipse(Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0), 3.0, 1.0);
        let c = circle(Vec2::new(5.0, 2.0), 0.5);
        let (mut he, mut hc) = (HelpParameter::new(false), HelpVector::default());
        assert_eq!(ellipse_circle_near_point(&e, &c, &mut he, &mut hc, &g), 1);
        let p = help_parameter_point(&e, &he, &g.view);
        let distance = gm_distance_to_point(p, &c, &g.view);
        let scan = (0..10_000)
            .map(|i| gm_distance_to_point(ellipse_point(&e, f64::from(i) * 0.000_628_3, &g.view), &c, &g.view))
            .fold(f64::INFINITY, f64::min);
        assert!(distance <= scan + 1.0e-9, "{distance} {scan}");
        let q = hc.vector(g.view.state, true);
        assert!(((q - Vec2::new(5.0, 2.0)).length() - 0.5).abs() < 1.0e-12);
        assert!((q - Vec2::new(5.0, 2.0)).normalised().cross((p - q).normalised()).abs() < 1.0e-9);
    }

    /// Two ellipses with a gap: the solution has parallel tangents, and the gap vector is on the normal of the second
    /// ellipse.
    #[test]
    fn the_near_points_of_two_ellipses_have_parallel_tangents() {
        let g = globals();
        let e1 = ellipse(Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0), 3.0, 1.0);
        let e2 = ellipse(Vec2::new(1.0, 4.0), Vec2::new(0.6, 0.8), 2.0, 0.5);
        let (t1, t2) = estimate_near_point(&e1, &e2, &g.view);
        assert!(t1 >= 0.0 && t2 >= 0.0 && t1 < 6.5 && t2 < 6.5);
        let (mut h1, mut h2) = (HelpParameter::new(false), HelpParameter::new(false));
        assert_eq!(ellipses_near_point(&e1, &e2, &mut h1, &mut h2, &g), 1);
        let mut si = EllEllTurnPtData::new(e1, e2, &g);
        let mut d = Nr2Derivs::default();
        let state = g.view.state;
        assert!(si.data(&mut d, h1.parameter(state, true), h2.parameter(state, true)));
        assert!(si.solved_low(d.r1, d.r2), "{d:?}");
    }

    /// `DCM2_gm_near_point` of an ellipse and a line, a circle, or a second ellipse in the two sequences: the point
    /// on each geometry is on that geometry, and the order of the circle gives the same pair in the opposite order.
    #[test]
    fn the_near_points_of_gm_near_point_with_an_ellipse() {
        use crate::measure::dimension_points::gm_near_point_with_globals;
        let g = globals();
        let e = ellipse(Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0), 3.0, 1.0);
        let line = BondGeometry {
            copy: true,
            ..BondGeometry::new(
                GeometryKind::LINE,
                GeometryValue::Line {
                    point: Vec2::new(0.0, 2.0),
                    direction: Vec2::new(1.0, 0.0),
                },
            )
        };
        let (on_e, on_line, failed) = gm_near_point_with_globals(&line, &e, g.linear, &g);
        assert!(!failed);
        assert!((on_e - Vec2::new(0.0, 1.0)).length() < 1.0e-12, "{on_e:?}");
        assert!((on_line - Vec2::new(0.0, 2.0)).length() < 1.0e-12, "{on_line:?}");
        let (q, p, failed) = gm_near_point_with_globals(&e, &line, g.linear, &g);
        assert_eq!((p, q, failed), (on_e, on_line, false), "line_near_point asks again");
        let c = circle(Vec2::new(5.0, 2.0), 0.5);
        let (on_e, on_c, _) = gm_near_point_with_globals(&c, &e, g.linear, &g);
        let (q, p, _) = gm_near_point_with_globals(&e, &c, g.linear, &g);
        assert_eq!((p, q), (on_e, on_c), "circle_near_point asks again");
        assert!((((on_c - Vec2::new(5.0, 2.0)).length()) - 0.5).abs() < 1.0e-12);
        let e2 = ellipse(Vec2::new(1.0, 4.0), Vec2::new(0.6, 0.8), 2.0, 0.5);
        let (on_e, on_e2, failed) = gm_near_point_with_globals(&e2, &e, g.linear, &g);
        assert!(!failed && (on_e - on_e2).length() > 0.1);
    }

    /// A geometry with no case in `DCM2_ellipse_near_point` (a spline) gives the result 0: the point (1, 0), q =
    /// (0, 1), and the flag.
    #[test]
    fn a_spline_and_an_ellipse_have_no_near_point() {
        let g = globals();
        let e = ellipse(Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0), 3.0, 1.0);
        let spline = BondGeometry::new(GeometryKind(5), GeometryValue::Spline);
        assert_eq!(gm_ellipse_near_point(&spline, &e, &g), None);
        let near = crate::measure::dimension_points::gm_near_point_with_globals(&spline, &e, g.linear, &g);
        assert_eq!(near, (Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0), true));
    }

    /// The derivatives of `NR2_data` agree with the central differences of the residuals.
    #[test]
    fn the_derivatives_of_the_turning_point_data_agree_with_the_differences() {
        let g = globals();
        let e1 = ellipse(Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0), 3.0, 1.0);
        let e2 = ellipse(Vec2::new(1.0, 4.0), Vec2::new(0.6, 0.8), 2.0, 0.5);
        let mut si = EllEllTurnPtData::new(e1, e2, &g);
        let at = |si: &mut EllEllTurnPtData, u: f64, v: f64| {
            let mut d = Nr2Derivs::default();
            assert!(si.data(&mut d, u, v));
            d
        };
        let (u, v, h) = (0.7, 2.1, 1.0e-6);
        let d = at(&mut si, u, v);
        let (pu, mu) = (at(&mut si, u + h, v), at(&mut si, u - h, v));
        let (pv, mv) = (at(&mut si, u, v + h), at(&mut si, u, v - h));
        let close = |x: f64, y: f64| (x - y).abs() < 1.0e-6;
        assert!(close(d.r1_u, (pu.r1 - mu.r1) / (2.0 * h)));
        assert!(close(d.r1_v, (pv.r1 - mv.r1) / (2.0 * h)));
        assert!(close(d.r2_u, (pu.r2 - mu.r2) / (2.0 * h)));
        // The original gives w·u2′ − |T2|: the exact derivative of w·u2 is w·u2′ − T2·u2, the same value.
        assert!(close(d.r2_v, (pv.r2 - mv.r2) / (2.0 * h)));
    }

    /// The derivatives of the normal turning point data agree with the central differences of the residuals, and the
    /// solve gives perpendicular tangents with the gap vector on the normal of the second ellipse.
    #[test]
    fn the_normal_turning_points_of_two_ellipses_have_perpendicular_tangents() {
        let g = globals();
        let e1 = ellipse(Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0), 3.0, 1.0);
        let e2 = ellipse(Vec2::new(1.0, 4.0), Vec2::new(0.6, 0.8), 2.0, 0.5);
        let mut si = EllEllNtpData(EllEllTurnPtData::new(e1, e2, &g));
        let at = |si: &mut EllEllNtpData, u: f64, v: f64| {
            let mut d = Nr2Derivs::default();
            assert!(si.data(&mut d, u, v));
            d
        };
        let (u, v, h) = (0.7, 2.1, 1.0e-6);
        let d = at(&mut si, u, v);
        let (pu, mu) = (at(&mut si, u + h, v), at(&mut si, u - h, v));
        let (pv, mv) = (at(&mut si, u, v + h), at(&mut si, u, v - h));
        let close = |x: f64, y: f64| (x - y).abs() < 1.0e-6;
        assert!(close(d.r1_u, (pu.r1 - mu.r1) / (2.0 * h)));
        assert!(close(d.r1_v, (pv.r1 - mv.r1) / (2.0 * h)));
        assert!(close(d.r2_u, (pu.r2 - mu.r2) / (2.0 * h)));
        assert!(close(d.r2_v, (pv.r2 - mv.r2) / (2.0 * h)));
        let (ok, o1, o2) = ellipse_ellipse_ntp(&e1, &e2, 1.2, 4.0, &g);
        assert!(ok);
        let d = at(&mut si, o1, o2);
        assert!(si.solved_low(d.r1, d.r2), "{d:?}");
    }

    /// The circle case of `DCM2_ellipse_normal_tp`: the point of the circle is on the circle, the radius of the circle
    /// there is on the tangent of the ellipse, and the gap vector is on the normal of the ellipse.
    #[test]
    fn the_normal_turning_point_of_a_circle_and_an_ellipse() {
        let g = globals();
        let e = BondGeometry::new(
            GeometryKind::ELLIPSE,
            GeometryValue::Ellipse {
                centre: Vec2::new(0.0, 0.0),
                direction: Vec2::new(1.0, 0.0),
                major_radius: 3.0,
                minor_radius: 1.0,
            },
        );
        let centre = Vec2::new(2.0, 3.0);
        let c = BondGeometry::new(GeometryKind::CIRCLE, GeometryValue::Circle { centre, radius: 0.5 });
        let mut he = HelpParameter::new(false);
        he.new_parameter(1.0, ParametricLimits::ELLIPSE, g.epsilon);
        let mut hc = HelpVector::new(GeometryKind::CIRCLE).expect("a circle has a help vector");
        hc.new_vector(Vec2::new(2.5, 3.0));
        let (t, q) = ellipse_circle_normal_tp(&e, &he, &c, &hc, &g);
        assert!(((q - centre).length() - 0.5).abs() < 1.0e-9, "{q:?}");
        let tangent = e.ellipse_evaluator(&g.view, t, true).first.normalised();
        let p = e.ellipse_evaluator(&g.view, t, true).point;
        assert!((q - centre).normalised().cross(tangent).abs() < 1.0e-6, "{t} {q:?}");
        assert!((q - p).dot(tangent).abs() < 1.0e-6, "{t} {q:?} {p:?}");
    }

    /// `ellipse_ellipse_ntp` (0x4475e0) of the temporary ellipse of a unit circle and an ellipse, with the globals of the
    /// auto-constrain (L = A = 0.1). `gdb` measured the inputs and the outputs of three calls in the API model of the
    /// seed 205: the port gives the same bits.
    #[test]
    fn the_normal_of_a_circle_ellipse_and_an_ellipse_agrees_with_the_original() {
        let bits = f64::from_bits;
        let mut g = globals();
        g.linear = bits(0x3FB9_9999_9999_999A);
        g.angular = bits(0x3FB9_9999_9999_999A);
        g.epsilon = bits(0x3CE4_0000_0000_0000);
        g.accuracy = bits(0x3D79_4500_0000_0000);
        g.view.angular = g.angular;
        g.view.epsilon = g.epsilon;
        let e1 = BondGeometry::new(
            GeometryKind::ELLIPSE,
            GeometryValue::Ellipse {
                centre: Vec2::new(bits(0x405F_8000_0000_0000), bits(0x4024_0000_0000_0000)),
                direction: Vec2::new(1.0, 0.0),
                major_radius: 1.0,
                minor_radius: 1.0,
            },
        );
        let e2 = BondGeometry::new(
            GeometryKind::ELLIPSE,
            GeometryValue::Ellipse {
                centre: Vec2::new(bits(0xBFE1_DB3F_00A0_C734), bits(0xBFE3_3333_3333_3336)),
                direction: Vec2::new(bits(0xBFE5_4F57_8208_0DE1), bits(0x3FE7_DF4F_5A26_2BB1)),
                major_radius: bits(0x3FF0_7AE1_47AE_147B),
                minor_radius: bits(0x3FE3_3333_3333_3334),
            },
        );
        let cases: [(u64, u64, u64, u64); 3] = [
            (0, 0, 0x3FFA_8AA2_7E52_8E50, 0x3FE5_38FA_7288_57BC),
            (0, 0x3FE4_1B2F_769C_F0E0, 0xBFF7_F9D6_0B10_556D, 0x3FE4_B77C_E143_C602),
            (
                0x3FE4_1B2F_769C_F0E0,
                0x400E_28C7_31EB_6950,
                0x3FFA_A65C_096D_1F0A,
                0x400E_7E50_1975_A272,
            ),
        ];
        for (t1, t2, o1, o2) in cases {
            let (ok, r1, r2) = ellipse_ellipse_ntp(&e1, &e2, bits(t1), bits(t2), &g);
            assert!(ok);
            assert_eq!((r1.to_bits(), r2.to_bits()), (o1, o2), "{t1:#x} {t2:#x}");
        }
    }
}
