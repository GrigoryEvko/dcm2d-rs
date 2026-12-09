//! The parametric paths of `DCM2_gm_generate_dimensions(G1, G2, h1, h2, n, alternative)` (0x5aca50): a point, a
//! line, or a circle with a parametric curve (`generate_g_pa_non_periodic`, 0x5aa310, and `generate_g_pa_periodic`,
//! 0x5a98f0), and two curves (the walk of the two parameter ranges in 0x5aca50).
//!
//! Each path walks the parameter range of a curve with the steps of `parametric_step` (0x5a7fa0 for a point or a
//! circle, 0x5a9400 for a line). Where the distance to the other geometry has an extremum, a turning point
//! (`DCM2_gm_turning_point`, 0x5cf0e0) gives a pair of help points. A pair near a pair of the list is not added.
//!
//! The curve reads go through the slots of the geometry ([`Curve`]): slot 61 (the evaluator, with `transformed` and
//! the side 2), slot 66 (the limits), slot 71 (the period), slots 73 and 74 (the discontinuities), slot 187 (the
//! parametric accuracy), and slots 225 thru 227 (the maps of the discontinuity map).

use d3u::geom::Vec2;

use super::GeneratedHelp;
use crate::branch::{jb, jbe, minsd};
use crate::construct::bond::BondGlobals;
use crate::construct::ellipse::{
    ellipse_circle_turning_point, ellipse_line_turning_point, ellipse_point_turning_point,
};
use crate::construct::ellipse_near::{ellipse_ellipse_ntp, ellipse_ellipse_tp, parametric_ellipse_normal_tp};
use crate::construct::geometry::BondGeometry;
use crate::construct::parametric::{POINT_AND_TANGENT, POINT_ONLY, Wanted};
use crate::construct::spline_root::{
    CurveDerivatives, PN_DEFAULT, has_linear_section, parametric_line_normal_tp, parametric_projected_line,
    parametric_projected_point,
};
use crate::measure::dimension_points::HelpVector;
use crate::model::help_parameter::{HelpParameter, ParametricLimits};
use crate::model::kinds::GeometryKind;
use crate::system::compute::ln_projected_point;

/// The first and the second derivative of slot 61: the request of `parametric_step`.
const DERIVATIVES: Wanted = [false, true, true];

/// The tangent of slot 61 only: the request of the circle case of `DCM2_parametric_turning_point`.
const TANGENT_ONLY: Wanted = [false, true, false];

/// The four factors of the trial steps of `parametric_step` (0x5a7fa0, the doubles at 0xb98960 thru 0xb98978).
const STEP_FACTORS: [u64; 4] = [
    0x3F9E_E09B_DADD_2E45,
    0x3F7F_1D1C_DFB8_FA28,
    0x3F5F_2C4B_E7EA_5E1E,
    0x3F3F_3018_96E8_2549,
];

/// 5° in radians (the double at 0xb98988): the angle under which `parametric_step` (0x5a9400) takes a line as
/// parallel to the curve.
const PARALLEL_ANGLE: f64 = f64::from_bits(0x3FB6_5718_4AE7_4487);

/// The type bits (+28) of a circle (the type 2) and of the type 10, whose help vector starts on the circle and gets a
/// second pair through the centre.
const CIRCULAR_TYPE_BITS: u32 = 0x404;

/// Stop the process for a part of the parametric paths that the port does not have.
///
/// # Panics
///
/// Always.
fn not_ported(what: &str) -> ! {
    panic!("{what} of DCM2_gm_generate_dimensions (0x5aca50) comes with task C.1fe")
}

/// The curve of a parametric path and its globals: the slots of the geometry that the paths read.
#[derive(Clone, Copy)]
pub(super) struct Curve<'c, 'g> {
    /// The curve
    pub g: &'c BondGeometry<'g>,
    /// The globals of the curve (+8 and +16)
    pub globals: &'c BondGlobals,
}

impl Curve<'_, '_> {
    /// Slot 66, `parametric_limits(&hi, &lo)`. An ellipse and an offset ellipse (the base ellipse,
    /// `DCM2_offset_curve::parametric_limits`, 0x5d7e90) give 2π, 0.0, and `false`. O(1).
    ///
    /// # Panics
    ///
    /// For the offset curves of the types 18, 20, and 21.
    pub fn limits(&self) -> ParametricLimits {
        match self.g.kind {
            GeometryKind::ELLIPSE | GeometryKind::OFFSET_ELLIPSE => ParametricLimits::ELLIPSE,
            GeometryKind::SPLINE | GeometryKind::CONIC | GeometryKind::PARAMETRIC => self.g.spline_limits(),
            other => not_ported(&format!("the limits (slot 66) of the geometry type {}", other.0)),
        }
    }

    /// Slot 71, `parametric_period`: 2π for an ellipse and an offset ellipse (`DCM2_ellipse::parametric_period`,
    /// 0x43c310, through the base), and +432 of a parametric curve of the application (0x770400 with the manager
    /// globals byte +146 at 0). O(1).
    ///
    /// # Panics
    ///
    /// For a periodic spline (the port does not keep +432 of a spline) and for the other types.
    pub fn period(&self) -> f64 {
        match self.g.kind {
            GeometryKind::ELLIPSE | GeometryKind::OFFSET_ELLIPSE => core::f64::consts::TAU,
            GeometryKind::PARAMETRIC => self.g.parametric_curve().curve.period,
            other => not_ported(&format!("the period (slot 71) of the geometry type {}", other.0)),
        }
    }

    /// Slot 187, `parametric_accuracy`: +440 of the curve, `calc_par_acc` of the limits. An offset ellipse gives the
    /// accuracy of its base (0x5d6c90). O(1).
    pub fn accuracy(&self) -> f64 {
        if self.g.kind == GeometryKind::PARAMETRIC {
            return self.g.parametric_curve().curve.accuracy;
        }
        self.limits().accuracy(self.globals.epsilon)
    }

    /// Slot 225, `mapped_parameter(t)`: the discontinuity map of a parametric curve of the application, else `t`.
    /// O(1).
    pub fn mapped(&self, t: f64) -> f64 {
        match self.g.kind {
            GeometryKind::PARAMETRIC => self.g.parametric_curve().curve.discontinuities.mapped_parameter(t),
            _ => t,
        }
    }

    /// Slot 226, `unmapped_parameter(t)`: as [`Self::mapped`]. O(1).
    pub fn unmapped(&self, t: f64) -> f64 {
        match self.g.kind {
            GeometryKind::PARAMETRIC => self.g.parametric_curve().curve.discontinuities.unmapped_parameter(t),
            _ => t,
        }
    }

    /// Slot 227, `snapped_parameter(t)`: as [`Self::mapped`]. O(1).
    pub fn snapped(&self, t: f64) -> f64 {
        match self.g.kind {
            GeometryKind::PARAMETRIC => self.g.parametric_curve().curve.discontinuities.snapped_parameter(t),
            _ => t,
        }
    }

    /// The parameters of the lower sides of the discontinuities 1 thru n: slot 73 (`parametric_n_discons`) and slot
    /// 74 (`parametric_discon_data(i, DCM_DS_LOWER, &t, null, null, null, null, true)`, the parameter only). An
    /// ellipse, a conic, and an offset ellipse have no discontinuity. O(n).
    ///
    /// # Panics
    ///
    /// For a spline with a discontinuity, and for the other types.
    pub fn discontinuities(&self) -> Vec<f64> {
        match self.g.kind {
            GeometryKind::ELLIPSE | GeometryKind::CONIC | GeometryKind::OFFSET_ELLIPSE => Vec::new(),
            GeometryKind::SPLINE => {
                if crate::numeric::parametric_row::spline_discontinuity_count(self.g.spline_curve().curve) != 0 {
                    not_ported("the discontinuities (slot 74) of a spline");
                }
                Vec::new()
            }
            GeometryKind::PARAMETRIC => {
                let curve = self.g.parametric_curve().curve;
                (1..=curve.n_discons())
                    .map(|i| curve.discontinuities.parameter(i, false))
                    .collect()
            }
            other => not_ported(&format!(
                "the discontinuities (slot 73) of the geometry type {}",
                other.0
            )),
        }
    }

    /// Slot 61 with `transformed`, the side 2, and the outputs `wanted`. The outputs that the caller does not want
    /// can have each value. O(p²) in the degree of a spline.
    ///
    /// # Panics
    ///
    /// For the offset curves of the types 18, 20, and 21, and for the panics of the evaluators.
    pub fn evaluate(&self, t: f64, wanted: Wanted) -> CurveDerivatives {
        let ctx = &self.globals.view;
        match self.g.kind {
            GeometryKind::ELLIPSE => {
                let e = if self.g.copy {
                    self.g.copy_ellipse_evaluator(ctx, t, true, self.globals.accuracy)
                } else {
                    self.g.ellipse_evaluator(ctx, t, true)
                };
                CurveDerivatives {
                    point: e.point,
                    first: e.first,
                    second: e.second,
                }
            }
            GeometryKind::SPLINE => self.g.spline_evaluator(ctx, t, true, PN_DEFAULT),
            GeometryKind::CONIC => self.g.conic_evaluator(ctx, t, true),
            GeometryKind::OFFSET_ELLIPSE => self.g.offset_evaluator(ctx, t, true, wanted[2]),
            GeometryKind::PARAMETRIC => self.g.parametric_app_evaluator(ctx, t, true, PN_DEFAULT, wanted),
            other => not_ported(&format!("the evaluator (slot 61) of the geometry type {}", other.0)),
        }
    }

    /// `vector(true)` (slot 3) of a help parameter of the curve: P at its parameter. O(p²) in the degree.
    pub fn help_point(&self, h: &HelpParameter) -> Vec2 {
        GeneratedHelp::Parameter(*h).vector(self.g, &self.globals.view)
    }

    /// `parameter(true)` (slot 4) of a help parameter. O(1).
    pub fn parameter(&self, h: &HelpParameter) -> f64 {
        h.parameter(self.globals.view.state, true)
    }

    /// `new_parameter(t)` (slot 8) of a help parameter of the curve: t goes into the limits of slot 66. O(1).
    pub fn new_parameter(&self, h: &mut HelpParameter, t: f64) {
        h.new_parameter(t, self.limits(), self.globals.epsilon);
    }
}

/// `parametric_step(curve, t, a, b)` (0x5a7fa0): the parameter step from t on the curve for a point or a circle. The
/// step makes the angle of the tangent change by a small amount. O(p²) in the degree.
///
/// With P′ and P″ of slot 61 at t, c = P′ × P″, x = P′·P′, m = (2·P′)·P″, and z = P″·P″:
///
/// 1. If |x|^1.5·L > |c| (`pow`, `comisd` with `ja`), the curve is straight at t: the result is
///    `unmapped(mapped(t) + b) − t`.
/// 2. Else the limit is 0.3·|t| for |t| > 1.0 (`ja`), else 0.3. For each factor k of [`STEP_FACTORS`]: q = −(k·x),
///    A = c² − z·(k·x), B = m·q, and D = B² − (q·x)·(A·4). L² > |A| ends the trials. 0 > D goes to the next factor.
///    Else the root r = (√D − B)·0.5/A, or (−B − √D)·0.5/A if r ≤ 0 (`jbe`). A root more than a (`ja`) and less than
///    the limit becomes a, and ends the trials. Else the next factor.
/// 3. The result is `unmapped(mapped(t) + a) − t`.
pub(super) fn parametric_step_point(c: &Curve, t: f64, a: f64, b: f64) -> f64 {
    let e = c.evaluate(t, DERIVATIVES);
    let (d1, d2) = (e.first, e.second);
    let cross = d1.cross(d2);
    let x = d1.dot(d1);
    let m = (d1 * 2.0).dot(d2);
    let z = d2.dot(d2);
    let linear = c.globals.linear;
    if d3u::maths::pow(x, 1.5) * linear > cross.abs() {
        return c.unmapped(c.mapped(t) + b) - t;
    }
    let limit = if t.abs() > 1.0 { t.abs() * 0.3 } else { 0.3 };
    let l2 = linear * linear;
    let c2 = cross * cross;
    let mut step = a;
    for k in STEP_FACTORS.map(f64::from_bits) {
        let kx = k * x;
        let big_a = c2 - z * kx;
        let q = -kx;
        let big_b = m * q;
        let d = big_b * big_b - (q * x) * (big_a * 4.0);
        if l2 > big_a.abs() {
            break;
        }
        if 0.0 > d {
            continue;
        }
        let s = d3u::maths::sqrt(d);
        let mut r = (s - big_b) * 0.5 / big_a;
        if jbe(r, 0.0) {
            r = (-big_b - s) * 0.5 / big_a;
        }
        if jbe(r, step) {
            continue;
        }
        if limit > r {
            step = r;
            break;
        }
    }
    c.unmapped(c.mapped(t) + step) - t
}

/// `parametric_step(curve, t, a, b, line)` (0x5a9400): the parameter step from t on the curve for a line. O(k) in the
/// evaluations.
///
/// With P′ and P″ of slot 61 at t and d the direction of the line (slot 52 with `(true, true)`): s = |d × n| with n
/// = `D3U_normalise(P′)`. The line is parallel if s ≤ 1.0 (`jbe`) and 5° > asin(s).
///
/// - Not parallel: with u = d·P″, v = d·P′, the limit 0.1·|t| for |t| > 1.0 (else 0.1), and
///   `DCM2_solve_quadratic(P″·P″ − u², 2·(P′·P″ − u·v), P′·P′ − v², E)`. One root gives
///   `unmapped(mapped(t) + a) − t`. Two roots with a < r₂ (`jb`) make the limit `minsd(limit, r₂)`. The result is
///   `unmapped(mapped(t) + limit) − t`.
/// - Parallel, and not straight (|P′·P′|^1.5·L ≤ |P′ × P″|): `unmapped(mapped(t) + a) − t`.
/// - Parallel and straight, with no bound handler: j = 2a. While b > j and the curve is straight at t + j, j doubles.
///   The result is j, with no map.
///
/// # Panics
///
/// For a straight parallel curve with a bound handler (slot 199, `BH_bracket_parameter` of the handler).
pub(super) fn parametric_step_line(c: &Curve, t: f64, a: f64, b: f64, line: &BondGeometry) -> f64 {
    let e = c.evaluate(t, DERIVATIVES);
    let (d1, d2) = (e.first, e.second);
    let d = line.line_direction(&c.globals.view, true, true);
    let s = d.cross(d1.normalised()).abs();
    let parallel = jbe(s, 1.0) && PARALLEL_ANGLE > d3u::maths::asin(s);
    let linear = c.globals.linear;
    let straight = |e: &CurveDerivatives| {
        d3u::maths::pow(e.first.dot(e.first).abs(), 1.5) * linear > e.first.cross(e.second).abs()
    };
    if !parallel {
        let u = d.dot(d2);
        let v = d.dot(d1);
        let w = d1.dot(d1);
        let z = d2.dot(d2);
        let mut limit = if t.abs() > 1.0 { t.abs() * 0.1 } else { 0.1 };
        let half = d1.dot(d2) - u * v;
        let (count, roots) =
            crate::construct::circle_three::solve_quadratic(z - u * u, half + half, w - v * v, c.globals.epsilon);
        match count {
            1 => return c.unmapped(c.mapped(t) + a) - t,
            2 if jb(a, roots[1]) => limit = minsd(limit, roots[1]),
            _ => {}
        }
        return c.unmapped(c.mapped(t) + limit) - t;
    }
    if !straight(&e) {
        return c.unmapped(c.mapped(t) + a) - t;
    }
    if has_bound_handler(c.g) {
        not_ported("the bound handler of a straight curve parallel to a line in parametric_step (0x5a9400)");
    }
    let mut j = a + a;
    while b > j {
        if !straight(&c.evaluate(j + t, DERIVATIVES)) {
            return j;
        }
        j += j;
    }
    j
}

/// Slot 199 (`bounds_handler`) of the curve is not null: a spline and a conic (a `DCM2_para_limits`), and a parametric
/// curve with a handler. An ellipse and an offset ellipse have none. O(1).
fn has_bound_handler(g: &BondGeometry) -> bool {
    match g.kind {
        GeometryKind::SPLINE | GeometryKind::CONIC => true,
        GeometryKind::PARAMETRIC => g.parametric_curve().curve.handler.is_some(),
        _ => false,
    }
}

/// The help vector of the geometry `a` (a point, a line, or a circle) at the start of a path: `DCM2_new_help_point(a,
/// false)`, and for a type of [`CIRCULAR_TYPE_BITS`] `new_vector(c + r·(1, 0))` with the centre c (slot 53) and the
/// radius r (slot 54). The second value is c (0 for the other types). O(1).
fn start_help(a: &BondGeometry, globals: &BondGlobals) -> (HelpVector, Option<Vec2>) {
    let mut hv = HelpVector::default();
    if a.type_bit() & CIRCULAR_TYPE_BITS == 0 {
        return (hv, None);
    }
    let ctx = &globals.view;
    let centre = a.value(ctx);
    let r = a.radius(ctx);
    hv.new_vector(centre + Vec2::new(1.0, 0.0) * r);
    (hv, Some(centre))
}

/// The pairs of a path: the help vector of `a` and the help parameter of the curve.
type Pairs = Vec<(HelpVector, HelpParameter)>;

/// The list state of the add of a pair in the two generators: the help vector of `a` goes into a new help vector,
/// and the parameter of `hp` into a new help parameter (`new_parameter(hp.parameter(true))`). Without `alternative`,
/// a type of [`CIRCULAR_TYPE_BITS`] also gets the pair with the vector 2c − `hv.vector(true)`, if the list is not full
/// after the first pair. O(1).
fn add_pair(
    pairs: &mut Pairs,
    hv: &HelpVector,
    hp: &HelpParameter,
    c: &Curve,
    centre: Option<Vec2>,
    n: usize,
    alternative: bool,
) {
    let state = c.globals.view.state;
    let kind_help = |v: Vec2| {
        let mut h = HelpVector::default();
        h.new_vector(v);
        h
    };
    let mut new_hp = HelpParameter::new(false);
    c.new_parameter(&mut new_hp, c.parameter(hp));
    let v = hv.vector(state, true);
    pairs.push((kind_help(v), new_hp));
    if alternative || pairs.len() == n {
        return;
    }
    if let Some(centre) = centre {
        let mut second = HelpParameter::new(false);
        c.new_parameter(&mut second, c.parameter(hp));
        pairs.push((kind_help(centre * 2.0 - hv.vector(state, true)), second));
    }
}

/// The turning point of the path: `DCM2_gm_turning_point(a, hv, curve, hp, hv, hp, null)` (0x5cf0e0), or with
/// `alternative` `DCM2_gm_normal_tp` (0x5d0780). O(k) in the iterations of the solve.
///
/// `DCM2_gm_normal_tp` of a point is `point_turning_point`, thus the turning point. A line goes to the curve first:
/// `DCM2_parametric_normal_tp(curve, hp, line, hv, hp, hv)` (0x783620, also for the type 19), whose line case is
/// [`parametric_line_normal_tp`] (a failed solve gives 0 and changes nothing).
///
/// # Panics
///
/// For `alternative` with a circle and an offset curve (the types 18 thru 21), and for the panics of
/// [`curve_turning_point`] and of the normals ([`curve_circle_normal_tp`] for a circle and the types 4 thru 6).
fn path_turning_point(
    a: &BondGeometry,
    hv: &mut HelpVector,
    c: &Curve,
    hp: &mut HelpParameter,
    alternative: bool,
) -> bool {
    if !alternative || a.kind == GeometryKind::POINT {
        return curve_turning_point(c, hp, a, hv);
    }
    if matches!(a.kind.0, 2 | 12) && matches!(c.g.kind.0, 4..=6) {
        return curve_circle_normal_tp(c, hp, a, hv);
    }
    if a.kind != GeometryKind::LINE {
        not_ported(&format!(
            "DCM2_parametric_normal_tp (0x783620) of the geometry type {} and the type {}",
            c.g.kind.0, a.kind.0
        ));
    }
    match parametric_line_normal_tp(c.g, hp, a, c.limits(), c.globals, *hp) {
        Some((h, v)) => {
            *hp = h;
            hv.new_vector(v);
            true
        }
        None => false,
    }
}

/// The circle case of `DCM2_parametric_normal_tp(curve, hp, circle, hv, hp, hv, null)` (0x783620) for a spline, a
/// conic, or a parametric curve: `DCM2_gm_normal_tp` of a circle (`circle_normal_tp`, 0x5cf9d0) goes to the curve
/// first with the same help points. O(k) in the iterations of the solves.
///
/// With t₀ = `hp.parameter(true)`, the centre c (slot 53 with `true`), and the radius r (slot 54 with `true`):
///
/// 1. If Lg ≤ r (the g2 globals +88 of the curve, `comisd` with `jb` to step 2): E is the temporary ellipse of the
///    circle (`DCM2_ellipse(null, c, (1, 0), r, r)`), and its parameter t_E of `hv.vector(true)` − c
///    (`DCM2_ellipse_parameter`). [`parametric_ellipse_normal_tp`] of the curve and E from (t₀, t_E) gives (o₁, o₂):
///    `hp` gets `new_parameter(o₁)`, and `hv` the point of E at o₂ (`DCM2_ellipse_point`), also after a failed solve.
/// 2. Else `hv` gets c, and [`parametric_projected_point`] of c from t₀ gives t: `hp` gets `new_parameter(t)`.
/// 3. A failed solve gives `false`. Else the label 20: if L ≤ |`hp.vector(true)` − `hv.vector(true)`| (`comisd` with
///    `jbe`) and `has_linear_section(curve, hp, hv.vector(true))` gives t₂, `hp` gets `set_value(t₂)` (slot 30). A
///    circle has no linear section. The result is `true`.
///
/// # Panics
///
/// For a locked `hp` (+28 or +32 is 1: `DCM2_ellipse_projected_line` of the normal of the curve), and for the panics of
/// the solves and of the evaluators.
fn curve_circle_normal_tp(c: &Curve, hp: &mut HelpParameter, circle: &BondGeometry, hv: &mut HelpVector) -> bool {
    let globals = c.globals;
    let ctx = &globals.view;
    let state = ctx.state;
    let t0 = c.parameter(hp);
    let centre = circle.value(ctx);
    let r = circle.radius(ctx);
    let ok = if jbe(globals.accuracy, r) {
        let ellipse = super::circle_as_ellipse(circle, ctx);
        let w = hv.vector(state, true) - centre;
        let te = crate::construct::ellipse::ellipse_parameter(&ellipse, w, globals);
        if hp.locked() {
            not_ported("the circle case of DCM2_parametric_normal_tp (0x783620) with a locked help parameter");
        }
        let (ok, o1, o2) = parametric_ellipse_normal_tp(c.g, &ellipse, t0, te, globals);
        c.new_parameter(hp, o1);
        hv.new_vector(crate::construct::ellipse::ellipse_point(&ellipse, o2, ctx));
        ok
    } else {
        hv.new_vector(centre);
        let (ok, _, t) = parametric_projected_point(hv.vector(state, true), t0, c.g, globals);
        c.new_parameter(hp, t);
        ok
    };
    if !ok {
        return false;
    }
    let q = hv.vector(state, true);
    if jbe(globals.linear, (c.help_point(hp) - q).length().abs())
        && let Some(t2) = has_linear_section(c.g, hp, q, globals)
    {
        hp.set_value(state, t2);
    }
    true
}

/// `DCM2_gm_turning_point` (0x5cf0e0) of a curve and a point, a line, or a circle `other`, with the help parameter
/// `hp` of the curve and the help vector `hv` of `other` as the inputs and the outputs. The point case, the line case,
/// and the circle case go to the curve first: `DCM2_parametric_turning_point` (0x781de0) for the types 4 thru 6, 18,
/// 20, and 21, and `DCM2_offset_ellipse_turning_point` (0x5dab60) for the type 19. O(k) in the iterations of the
/// solve.
///
/// `DCM2_parametric_turning_point` with t₀ = `hp.parameter(true)`:
///
/// - A point: `hv` gets the point (slot 50), and [`parametric_projected_point`] of `hv.vector(true)` from t₀ gives t.
///   `hp` gets `new_parameter(t)` also for a failed solve (then t is t₀). The result is the success of the solve.
/// - A line: [`parametric_projected_line`] of the base point and the direction (slot 52, then slot 51) from t₀. A
///   failure gives 0 with no change. Else `hp` gets t, and `hv` the projection of `hp.vector(true)` onto the line.
/// - A circle (the types 2 and 12) with the centre c: [`parametric_projected_point`] of c from t₀ gives P and t. A
///   failure gives 0 with no change. Else `hp` gets t. With n = c − P, or (P′.y, −P′.x) at t if L > |n|, u =
///   `D3U_normalise(n)`, s₁ = c + r·u, and s₂ = 2c − s₁: `hv` gets s₂ if |s₁ − h| > |s₂ − h| with h =
///   `hv.vector(true)` before the change, else s₁.
///
/// `DCM2_offset_ellipse_turning_point` with no extension: `DCM2_ellipse_turning_point` (0x446fb0) of the base ellipse
/// with the same help points.
///
/// # Panics
///
/// For the other types, and for the panics of the solves and the evaluators.
pub(super) fn curve_turning_point(
    c: &Curve,
    hp: &mut HelpParameter,
    other: &BondGeometry,
    hv: &mut HelpVector,
) -> bool {
    let globals = c.globals;
    let ctx = &globals.view;
    let state = ctx.state;
    if c.g.kind == GeometryKind::OFFSET_ELLIPSE {
        let base = c.g.offset_base();
        let he = *hp;
        return match other.kind.0 {
            0 => ellipse_point_turning_point(&base, &he, other, hp, hv, globals),
            1 => ellipse_line_turning_point(&base, &he, other, hp, hv, globals),
            2 | 12 => {
                let hc = *hv;
                ellipse_circle_turning_point(&base, &he, other, &hc, hp, hv, globals)
            }
            t => not_ported(&format!(
                "DCM2_ellipse_turning_point of an offset ellipse and the geometry type {t}"
            )),
        };
    }
    if !matches!(c.g.kind.0, 4..=6 | 18 | 20 | 21) {
        not_ported(&format!(
            "DCM2_gm_turning_point of the geometry type {} and the type {}",
            c.g.kind.0, other.kind.0
        ));
    }
    let t0 = c.parameter(hp);
    match other.kind.0 {
        0 => {
            hv.new_vector(other.value(ctx));
            let p = hv.vector(state, true);
            let (ok, _, t) = parametric_projected_point(p, t0, c.g, globals);
            c.new_parameter(hp, t);
            ok
        }
        1 => {
            let d = other.line_direction(ctx, true, true);
            let q = other.line_base_point(ctx);
            let (ok, _, t) = parametric_projected_line(q, d, t0, c.g, globals, 0);
            if !ok {
                return false;
            }
            c.new_parameter(hp, t);
            hv.new_vector(ln_projected_point(c.help_point(hp), other, ctx));
            true
        }
        2 | 12 => {
            let centre = other.value(ctx);
            let (ok, p, t) = parametric_projected_point(centre, t0, c.g, globals);
            if !ok {
                return false;
            }
            c.new_parameter(hp, t);
            let mut n = centre - p;
            if globals.linear > n.length() {
                let tangent = c.evaluate(t, TANGENT_ONLY).first;
                n = Vec2::new(tangent.y, -tangent.x);
            }
            let u = n.normalised();
            let near = centre + u * other.radius(ctx);
            let far = centre * 2.0 - near;
            let h = hv.vector(state, true);
            let to_far = (far - h).length();
            hv.new_vector(if (near - h).length() > to_far { far } else { near });
            true
        }
        t => not_ported(&format!(
            "DCM2_parametric_turning_point of the geometry type {} and the type {t}",
            c.g.kind.0
        )),
    }
}

/// The test of a turning point against the pairs of the list: P and P′ of slot 61 at `hp.parameter(true)` and at the
/// parameter of each help parameter of the list. The index of the first pair with |P − Pᵢ| ≤ L and |P′ − P′ᵢ| ≤ L
/// (each `comisd` with `jbe`, L of the manager globals +88), or `None`. O(n) evaluations.
fn duplicate(pairs: &Pairs, hp: &HelpParameter, c: &Curve) -> Option<usize> {
    let e = c.evaluate(c.parameter(hp), POINT_AND_TANGENT);
    let linear = c.globals.linear;
    pairs.iter().position(|(_, hi)| {
        let ei = c.evaluate(c.parameter(hi), POINT_AND_TANGENT);
        jbe((e.point - ei.point).length(), linear) && jbe((e.first - ei.first).length(), linear)
    })
}

/// `generate_g_pa_non_periodic(a, curve, h1, h2, n, lo, hi, alternative)` (0x5aa310): the pairs of a point, a line,
/// or a circle `a` and a curve with limits, in the order (a, curve). O(k) in the steps, a maximum of n pairs.
///
/// With the step s₀ = (hi − lo)/1000, the accuracy α (slot 187), Lg (g2 globals +88), and the discontinuities dᵢ
/// (slot 74), the walk starts at t = lo with the help vector of [`start_help`] and a new help parameter. Each step:
///
/// 1. The parameter t: the next value if the last t − hi < −α (`jb`), else hi (the last step).
/// 2. The step h: `unmapped(mapped(t) + α) − t` after a step to a discontinuity, else
///    [`parametric_step_line`]`(t, s₀, minsd(hi − t, 100·s₀))` for a line, or [`parametric_step_point`]`(t, s₀,
///    10·s₀)`. h + t − hi ≥ −α makes h = hi − t.
/// 3. The discontinuities: the index moves past each dᵢ with t > dᵢ − α (`ja`). If dᵢ − α > t and h + t > dᵢ, h =
///    dᵢ − t and the next step is a step to the discontinuity.
/// 4. P (slot 61) at t and its distance δ to `a` (`DCM2_gm_distance_to_point`). With δ₁ and δ₀ the last two
///    distances: if (|δ − δ₁| ≥ Lg or |δ₀ − δ₁| ≥ Lg) and (δ − δ₁)·(δ₀ − δ₁) > −Lg², or in the first step, the turning
///    point starts at the last parameter t′. Else a line gets the turning point at t′ only in the last step. A point or
///    a circle with the last point Q, D = Q − P, and |D|² > Lg² gets w = ((c − P)·D)/|D|² with the position c of `a`
///    (slot 169): 0 ≤ w ≤ 1 gives the turning point at (t′ − t)·w + t. Else only the last step gets it, at t′.
/// 5. A turning point ([`path_turning_point`]) that is not a duplicate ([`duplicate`]) gives a pair ([`add_pair`]).
/// 6. The walk stops with n pairs or after the last step.
///
/// # Panics
///
/// For the panics of the steps, the evaluators, and the turning points.
#[allow(clippy::too_many_arguments)]
pub(super) fn generate_g_pa_non_periodic(
    a: &BondGeometry,
    c: &Curve,
    n: usize,
    lo: f64,
    hi: f64,
    alternative: bool,
) -> Pairs {
    let globals = c.globals;
    let ctx = &globals.view;
    let (mut hv, centre) = start_help(a, globals);
    let mut hp = HelpParameter::new(false);
    let step0 = (hi - lo) / 1000.0;
    let step_max = step0 * 100.0;
    let accuracy = c.accuracy();
    let lg = globals.accuracy;
    let lg2 = lg * lg;
    let below = -accuracy;
    let discons = c.discontinuities();
    let line = a.alias().0 != 0;
    let mut pairs = Pairs::new();
    let mut to_discon = false;
    let mut index = 0usize;
    let mut last_distance = 0.0;
    let mut before_last = 0.0;
    let mut first = true;
    let mut prev = lo;
    let mut next = lo;
    let mut last_point = Vec2::ZERO;
    let mut check = lo;
    loop {
        let (more, t) = if jb(check - hi, below) {
            (true, next)
        } else {
            (false, hi)
        };
        let at_end = !more;
        let mut step = if to_discon {
            c.unmapped(c.mapped(t) + accuracy) - t
        } else if line {
            parametric_step_line(c, t, step0, minsd(hi - t, step_max), a)
        } else {
            parametric_step_point(c, t, step0, 10.0 * step0)
        };
        if !jb(step + t - hi, below) {
            step = hi - t;
        }
        if !discons.is_empty() {
            let mut d = discons[index];
            let mut lower = d - accuracy;
            if t > lower && index + 1 < discons.len() {
                let mut k = index + 1;
                loop {
                    d = discons[k];
                    index = k;
                    lower = d - accuracy;
                    if jbe(t, lower) {
                        break;
                    }
                    k += 1;
                    if k == discons.len() {
                        break;
                    }
                }
            }
            to_discon = lower > t && step + t > d;
            if to_discon {
                step = d - t;
            }
        }
        let p = c.evaluate(t, POINT_ONLY).point;
        let distance = crate::measure::geometries::gm_distance_to_point(p, a, ctx);
        let d1 = distance - last_distance;
        let d0 = before_last - last_distance;
        let extremum = (!jb(d1.abs(), lg) || d0.abs() >= lg) && d1 * d0 > -lg2;
        let start = if extremum || first {
            Some(prev)
        } else if line {
            at_end.then_some(prev)
        } else {
            let diff = last_point - p;
            let len2 = diff.length_squared();
            if len2 > lg2 {
                let w = (a.value(ctx) - p).dot(diff) / len2;
                if jb(w, 0.0) || jb(1.0, w) {
                    at_end.then_some(prev)
                } else {
                    Some((prev - t) * w + t)
                }
            } else {
                at_end.then_some(prev)
            }
        };
        last_point = p;
        if let Some(s) = start {
            c.new_parameter(&mut hp, s);
            if path_turning_point(a, &mut hv, c, &mut hp, alternative) && duplicate(&pairs, &hp, c).is_none() {
                add_pair(&mut pairs, &hv, &hp, c, centre, n, alternative);
            }
        }
        next = step + t;
        first = false;
        before_last = last_distance;
        if pairs.len() == n || !more {
            break;
        }
        prev = t;
        check = t;
        last_distance = distance;
    }
    pairs
}

/// The parameter range of a curve in the walk of two curves: (lo, hi, the step, periodic). A curve with limits gives
/// its limits and (hi − lo)/100. An ellipse and an offset ellipse (the type AND NOT 0x10 is 3) give 0, 2π, and 0.2π.
/// Another curve gives lo (the second output of slot 66), the period plus lo, and (period + lo)/100. O(1).
fn walk_range(c: &Curve) -> (f64, f64, f64, bool) {
    let limits = c.limits();
    if limits.limited {
        return (limits.lo, limits.hi, (limits.hi - limits.lo) / 100.0, false);
    }
    if c.g.kind.0 & !0x10 == 3 {
        return (0.0, core::f64::consts::TAU, core::f64::consts::TAU / 10.0, true);
    }
    let hi = c.period() + limits.lo;
    (limits.lo, hi, hi / 100.0, true)
}

/// The walk of two curves of `DCM2_gm_generate_dimensions` (0x5aca50, the switch cases 3 thru 6 and 18 thru 21): the
/// pairs of help parameters of the curve `c1` of the smaller type and the curve `c2`. O(k₁·k₂) in the steps of the two
/// curves, a maximum of n pairs.
///
/// The outer walk takes the parameters u₁ of `c1` from lo₁ in steps of [`parametric_step_point`]`(u₁, s₁, s₁)`, and the
/// last one is hi₁. The inner walk takes the parameters u₂ of `c2` in the same manner. Each inner step sets the two
/// help parameters to u₁ and u₂ (`new_parameter`) and measures the distance δ of their points. In the first inner step
/// of the first and of the last outer step, or where the distances δ have an extremum ((δ − δ₁)·(δ₁ − δ₀) < 0 from
/// the inner step m on, m = 2 for a `c2` whose base curve (slot 114) has limits, else 1 with δ₁ the distance to the
/// point of `c2` near hi₂), the help parameter of `c2` gets the last u₂ and the turning point of the two curves runs.
/// A turning point that is not near a pair of the list (L > |q₁ − pᵢ| and L > |q₂ − qᵢ| for a duplicate) gives a new
/// pair. A duplicate on a periodic curve can make its hi less: the difference d of the parameters with d > the step
/// and hi > d.
///
/// # Panics
///
/// For the turning point or the normal of two curves that are not two ellipses (`DCM2_parametric_turning_point`,
/// 0x781600, and `DCM2_parametric_normal_tp`, 0x783620), and for the panics of the steps and the evaluators.
///
/// The `constprop` form `generate_pa_pa(G1, G2, h1, h2)` (0x5aafd0) of `generate_c_c` and `generate_c_e` is this walk
/// with n = 4 and `DCM2_gm_normal_tp`: its outer step (the four trial factors of the curvature) is
/// [`parametric_step_point`] of `c1`, and its other steps are the steps here.
pub(super) fn generate_pa_pa(
    c1: &Curve,
    c2: &Curve,
    n: usize,
    alternative: bool,
) -> Vec<(HelpParameter, HelpParameter)> {
    let (lo1, mut hi1, s1, periodic1) = walk_range(c1);
    let (lo2, mut hi2, s2, periodic2) = walk_range(c2);
    let linear = c1.globals.linear;
    let mut h1 = HelpParameter::new(false);
    let mut h2 = HelpParameter::new(false);
    let mut pairs: Vec<(HelpParameter, HelpParameter)> = Vec::new();
    let base_limited = if c2.g.kind == GeometryKind::OFFSET_ELLIPSE {
        false
    } else {
        c2.limits().limited
    };
    let mut t1 = lo1;
    let mut outer = 0i32;
    loop {
        let (u1, last1) = if t1 > hi1 {
            outer = -1;
            (hi1, true)
        } else {
            (t1, outer <= 0)
        };
        let step1 = parametric_step_point(c1, u1, s1, s1);
        let (mode, mut d_last) = if base_limited {
            (2, 0.0)
        } else {
            let near_end = c2.evaluate(hi2 - (hi2 - lo2) * 1.0e-8, POINT_ONLY).point;
            (1, (near_end - c1.help_point(&h1)).length())
        };
        let mut inner = 0i32;
        let mut t2 = lo2;
        let mut prev2 = lo2;
        let mut d_before = 0.0;
        loop {
            let (u2, last2) = if t2 <= hi2 {
                (t2, last1 && inner <= 0)
            } else {
                inner = -1;
                (hi2, last1)
            };
            let step2 = parametric_step_point(c2, u2, s2, s2);
            c1.new_parameter(&mut h1, u1);
            c2.new_parameter(&mut h2, u2);
            let p2 = c2.help_point(&h2);
            let d = (c1.help_point(&h1) - p2).length();
            if last2 || (inner >= mode && (d - d_last) * (d_last - d_before) < 0.0) {
                c2.new_parameter(&mut h2, prev2);
                if curves_turning_point(c1, &mut h1, c2, &mut h2, alternative) {
                    let (q1, q2) = (c1.help_point(&h1), c2.help_point(&h2));
                    let found = pairs.iter().position(|(a, b)| {
                        linear > (q1 - c1.help_point(a)).length() && linear > (q2 - c2.help_point(b)).length()
                    });
                    if let Some(i) = found {
                        if periodic1 {
                            let x = (c1.parameter(&h1) - c1.parameter(&pairs[i].0)).abs();
                            if x > step1 && hi1 > x {
                                hi1 = x;
                            }
                        }
                        if periodic2 {
                            let x = (c2.parameter(&h2) - c2.parameter(&pairs[i].1)).abs();
                            if x > step2 && hi2 > x {
                                hi2 = x;
                            }
                        }
                    } else {
                        let (mut n1, mut n2) = (HelpParameter::new(false), HelpParameter::new(false));
                        c1.new_parameter(&mut n1, c1.parameter(&h1));
                        c2.new_parameter(&mut n2, c2.parameter(&h2));
                        pairs.push((n1, n2));
                        if pairs.len() == n {
                            return pairs;
                        }
                    }
                }
            }
            let inner_last = inner == -1;
            inner += 1;
            t2 = step2 + u2;
            d_before = d_last;
            if inner_last {
                break;
            }
            prev2 = u2;
            d_last = d;
        }
        let outer_last = outer == -1;
        outer += 1;
        t1 = u1 + step1;
        if outer_last {
            return pairs;
        }
    }
}

/// The turning point of two curves: `DCM2_gm_turning_point(c1, h1, c2, h2, h1, h2, null)` (0x5cf0e0), or with
/// `alternative` `DCM2_gm_normal_tp` (0x5d0780). O(k) in the iterations of the solve, a maximum of 40.
///
/// Two ellipses with no extension (the slots 108 and 109 are false for the ellipse of the port): the case 3 of
/// `DCM2_ellipse_turning_point` (0x446fb0) with `ellipse_ellipse_tp`, or the case 3 of `DCM2_ellipse_normal_tp`
/// (0x4485a0) with `ellipse_ellipse_ntp`, from (t₁, t₂) = the parameters of h1 and h2 (slot 4 with `true`). The
/// solution (o₁, o₂) goes into h1 and h2 (slot 8, `new_parameter`), also after a failed solve (then o₁ = t₁ and o₂ =
/// t₂). The result is the success of the solve.
///
/// The other pairs of `DCM2_gm_turning_point` go to [`crate::construct::curve_pair::turning_point_of_curves`] from
/// the parameters of h1 and h2: an ellipse with a spline, a conic, a parametric curve, or an offset ellipse, and two
/// curves of the types 4 to 6. The two help parameters get the parameters of the result, also after a failed solve.
///
/// # Panics
///
/// For the other pairs of curves of `DCM2_gm_normal_tp`: `DCM2_parametric_normal_tp` (0x783620) of two curves is not
/// in the port. For the panics of the turning point.
fn curves_turning_point(
    c1: &Curve,
    h1: &mut HelpParameter,
    c2: &Curve,
    h2: &mut HelpParameter,
    alternative: bool,
) -> bool {
    if c1.g.kind == GeometryKind::ELLIPSE && c2.g.kind == GeometryKind::ELLIPSE {
        let (t1, t2) = (c1.parameter(h1), c2.parameter(h2));
        let (ok, o1, o2) = if alternative {
            ellipse_ellipse_ntp(c1.g, c2.g, t1, t2, c1.globals)
        } else {
            ellipse_ellipse_tp(c1.g, c2.g, t1, t2, c1.globals)
        };
        c1.new_parameter(h1, o1);
        c2.new_parameter(h2, o2);
        return ok;
    }
    let offset_with_curve =
        |a: GeometryKind, b: GeometryKind| a == GeometryKind::OFFSET_ELLIPSE && matches!(b.0, 4..=6);
    if offset_with_curve(c1.g.kind, c2.g.kind) || offset_with_curve(c2.g.kind, c1.g.kind) {
        // The case 0x13 of `DCM2_parametric_turning_point` (0x781de0) goes to the 2-D solve of two curves (0x781600)
        // with the offset ellipse as a curve: its bounds handler (+448) and its limits are not in the port. The
        // turning point of the base ellipse of `crate::construct::curve_pair` moved 9 api sessions of the types 4 and
        // 19 to a difference.
        not_ported(&format!(
            "DCM2_parametric_turning_point (0x781600) of the curve types {} and {} with an offset ellipse",
            c1.g.kind.0, c2.g.kind.0
        ));
    }
    if c1.g.kind == GeometryKind::PARAMETRIC || c2.g.kind == GeometryKind::PARAMETRIC {
        // The walk of `generate_pa_pa` after this turning point evaluates a parametric curve of the application at the
        // end of its parameter range: the original asks for P(−1.0) where the port asks for P(1.0) (the api sessions of
        // the seeds 1742, 3910, and 399, with the limits −1 and 1). Each failed 2-D solve of the original
        // (`DCM2_parametric_turning_point`, 0x781de0) starts at the parameter 1.0 of the curve.
        not_ported(&format!(
            "DCM2_gm_turning_point of the curve types {} and {} with a parametric curve of the application in the walk \
             of generate_pa_pa (the help parameter at the end of the range)",
            c1.g.kind.0, c2.g.kind.0
        ));
    }
    if !alternative {
        let (t1, t2) = (c1.parameter(h1), c2.parameter(h2));
        let (ok, [o1, o2]) = crate::construct::curve_pair::turning_point_of_curves(c1.g, c2.g, t1, t2, c1.globals);
        c1.new_parameter(h1, o1);
        c2.new_parameter(h2, o2);
        return ok;
    }
    not_ported(&format!(
        "DCM2_gm_normal_tp of the curve types {} and {}",
        c1.g.kind.0, c2.g.kind.0
    ))
}

/// `generate_g_pa_periodic(a, curve, h1, h2, n, alternative)` (0x5a98f0): the pairs of a point, a line, or a circle
/// `a` and a curve with no limits, in the order (a, curve). O(k) in the steps, a maximum of n pairs.
///
/// With the period T (slot 71), the accuracy α (slot 187), and Lg (g2 globals +88): the walk starts at t =
/// `snapped_parameter(0.15)` (slot 227) and ends at e = t + T. The steps are [`parametric_step_line`]`(t, s,
/// minsd(e − t, maxsd(α, T/10)))` for a line and [`parametric_step_point`]`(t, s, 10·s)` else, with s = maxsd(α,
/// T/1000). A next parameter t + h with t + h − e ≥ −α (not `jb`) becomes t + (e − t).
///
/// At the next parameter, P (slot 61) and its distance δ to `a` give the extremum test of
/// [`generate_g_pa_non_periodic`]. An extremum, or the first step, gives the turning point at t. Else a line gets no
/// turning point, and a point or a circle gets the turning point at (t − t₊)·w + t₊ for 0 ≤ w ≤ 1 (the projection of
/// its position on the last chord, each compare `jb`). A turning point that is a duplicate of the pair i, with d =
/// |t* − tᵢ| > h and e > d, ends the walk if t₊ > d, else e becomes d. Else a new pair goes into the list
/// ([`add_pair`]). The walk stops with n pairs, or when e ≤ t₊ (`jbe`).
///
/// # Panics
///
/// For the panics of the steps, the evaluators, and the turning points.
pub(super) fn generate_g_pa_periodic(a: &BondGeometry, c: &Curve, n: usize, alternative: bool) -> Pairs {
    let globals = c.globals;
    let ctx = &globals.view;
    let mut start = c.snapped(f64::from_bits(0x3FC3_3333_3333_3333));
    let (mut hv, centre) = start_help(a, globals);
    let mut hp = HelpParameter::new(false);
    let period = c.period();
    let accuracy = c.accuracy();
    let wide = crate::branch::maxsd(accuracy, period / 10.0);
    let mut end = start + period;
    let fine = crate::branch::maxsd(accuracy, period / 1000.0);
    let lg = globals.accuracy;
    let lg2 = lg * lg;
    let line = a.alias().0 != 0;
    let mut last_point = c.evaluate(start, POINT_ONLY).point;
    let mut pairs = Pairs::new();
    let mut before_last = crate::measure::geometries::gm_distance_to_point(last_point, a, ctx);
    let mut last_distance = before_last;
    let below = -accuracy;
    let mut first = true;
    loop {
        let mut step = if line {
            parametric_step_line(c, start, fine, minsd(end - start, wide), a)
        } else {
            parametric_step_point(c, start, fine, 10.0 * fine)
        };
        let mut next = step + start;
        if !jb(next - end, below) {
            step = end - start;
            next = start + step;
        }
        let p = c.evaluate(next, POINT_ONLY).point;
        let distance = crate::measure::geometries::gm_distance_to_point(p, a, ctx);
        let d1 = distance - last_distance;
        let d0 = before_last - last_distance;
        let extremum = (!jb(d1.abs(), lg) || d0.abs() >= lg) && d1 * d0 > -lg2;
        let at = if extremum || first {
            Some(start)
        } else if line {
            None
        } else {
            let diff = last_point - p;
            let len2 = diff.length_squared();
            if jbe(len2, lg2) {
                None
            } else {
                let w = (a.value(ctx) - p).dot(diff) / len2;
                if jb(w, 0.0) || jb(1.0, w) {
                    None
                } else {
                    Some((start - next) * w + next)
                }
            }
        };
        last_point = p;
        if let Some(s) = at {
            c.new_parameter(&mut hp, s);
            if path_turning_point(a, &mut hv, c, &mut hp, alternative) {
                match duplicate(&pairs, &hp, c) {
                    Some(i) => {
                        let d = (c.parameter(&hp) - c.parameter(&pairs[i].1)).abs();
                        if d > step && end > d {
                            if next > d {
                                return pairs;
                            }
                            end = d;
                        }
                    }
                    None => add_pair(&mut pairs, &hv, &hp, c, centre, n, alternative),
                }
            }
        }
        if pairs.len() == n {
            return pairs;
        }
        first = false;
        before_last = last_distance;
        if jbe(end, next) {
            return pairs;
        }
        last_distance = distance;
        start = next;
    }
}

#[cfg(test)]
mod tests {
    use std::sync::LazyLock;

    use super::*;
    use crate::construct::bond::tests::{circle, globals, line, point};
    use crate::construct::spline_root::SplineRef;
    use crate::measure::generate_dimensions::gm_generate_dimensions;
    use crate::model::geometry::GeometryValue;
    use crate::model::spline::BsCurve;

    /// The cubic spline of the measured session: the control points (0, 0), (1, 2), (3, 2), and (4, 0), and the
    /// limits [0, 1].
    static CUBIC: LazyLock<BsCurve> = LazyLock::new(|| {
        BsCurve::new(
            3,
            vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
            vec![[0.0, 0.0, 1.0], [1.0, 2.0, 1.0], [3.0, 2.0, 1.0], [4.0, 0.0, 1.0]],
        )
    });

    /// The spline geometry of [`CUBIC`].
    fn spline() -> BondGeometry<'static> {
        let limits = ParametricLimits {
            limited: true,
            hi: 1.0,
            lo: 0.0,
        };
        BondGeometry {
            spline: Some(SplineRef::new(&CUBIC, limits)),
            ..BondGeometry::new(GeometryKind::SPLINE, GeometryValue::Spline)
        }
    }

    /// The steps s₀ = 0.001 and 10·s₀ of the walk on [0, 1].
    const A: f64 = f64::from_bits(0x3F50_624D_D2F1_A9FC);

    // `gdb` measured the values of the original (`parametric_step`, 0x5a7fa0 and 0x5a9400, and the pairs at the return
    // of `generate_g_pa_non_periodic`, 0x5aa310) in the deduce of a session with this spline, the point (2, 1), the
    // circle (2.5, 0.5) with the radius 0.25, and the line through (0, 1.6) with the direction (1, 0.1).

    #[test]
    fn the_step_for_a_point_agrees_with_the_original() {
        let (g, s) = (globals(), spline());
        let c = Curve { g: &s, globals: &g };
        let b = f64::from_bits(0x3F84_7AE1_47AE_147B);
        for (t, step) in [
            (0.0, 0x3FB8_EAC9_E928_1E7D),
            (f64::from_bits(0x3FE1_1DC5_E0F3_D840), 0x3FB1_2AD4_1531_6AC8),
            (1.0, 0x3FC0_4184_755B_4730),
        ] {
            assert_eq!(parametric_step_point(&c, t, A, b).to_bits(), step, "the step at {t}");
        }
    }

    #[test]
    fn the_step_for_a_line_agrees_with_the_original() {
        let (g, s, l) = (globals(), spline(), line((0.0, 1.6), (1.0, 0.1)));
        let c = Curve { g: &s, globals: &g };
        let b = f64::from_bits(0x3FB9_9999_9999_999A);
        for (t, step) in [
            (0.0, 0x3F50_624D_D2F1_A9FC),
            (f64::from_bits(0x3F80_624D_D2F1_A9FC), 0x3F50_624D_D2F1_AA00),
        ] {
            assert_eq!(parametric_step_line(&c, t, A, b, &l).to_bits(), step, "the step at {t}");
        }
    }

    /// The pairs of `gm_generate_dimensions(a, spline, 30, false)`: the help vector of `a` and the base of the help
    /// parameter of the spline, as bits.
    fn pairs(a: &BondGeometry) -> Vec<([u64; 2], u64)> {
        let (g, s) = (globals(), spline());
        gm_generate_dimensions(a, &s, 30, false, &g)
            .into_iter()
            .map(|(ha, hs)| match (ha, hs) {
                (GeneratedHelp::Vector(v), GeneratedHelp::Parameter(p)) => {
                    ([v.base.x.to_bits(), v.base.y.to_bits()], p.base.to_bits())
                }
                other => panic!("a pair of a help vector and a help parameter, not {other:?}"),
            })
            .collect()
    }

    #[test]
    fn a_point_and_a_spline_give_the_pairs_of_the_original() {
        assert_eq!(
            pairs(&point(2.0, 1.0)),
            [([0x4000_0000_0000_0000, 0x3FF0_0000_0000_0000], 0x3FE0_0000_0000_0000)]
        );
    }

    #[test]
    fn a_circle_and_a_spline_give_the_pairs_of_the_original() {
        let t = 0x3FE6_D2DC_7971_28CE;
        assert_eq!(
            pairs(&circle(2.5, 0.5, 0.25)),
            [
                ([0x4005_0923_C7DA_9257, 0x3FE6_D801_0E4E_823A], t),
                ([0x4002_F6DC_3825_6DA9, 0x3FD2_4FFD_E362_FB8C], t)
            ]
        );
    }

    #[test]
    fn a_line_and_a_spline_give_the_pair_of_the_original() {
        assert_eq!(
            pairs(&line((0.0, 1.6), (1.0, 0.1))),
            [([0x3FFC_D846_5FA3_D67F, 0x3FFC_7C07_0990_6240], 0x3FDD_9ABF_6946_D2E8)]
        );
    }
}
