//! The turning bounds of a help parameter on a parametric curve: `DCM2_parametric_turning_bounds` (0x780820), with its
//! static helpers `calculate_turning_bounds` (0x7800b0), `line_turning_bounds` (0x780470), and
//! `find_approx_relaxation_limit` (0x770ab0), the two interfaces of the 1-D Newton solve `DCM2_pa_po_turning_bounds`
//! (vtable 0xd98308) and `DCM2_pa_li_turning_bounds` (vtable 0xd98388), and `DCM2_geometry::overlapping_bounds`
//! (slot 72, 0x76ef60).
//!
//! The turning bounds of a help parameter p on a curve C with a partner are the two parameters, one below p and one
//! above p, where the turning point of the partner on C stops to move continuously: for a point partner, the
//! parameters where the distance to the point has an inflexion, and for a line partner, the parameters where the
//! curvature of C is zero. `DCM2_st_same_point_tangent` (0xa8c130) compares the bounds of a COINCIDENT and of a
//! TANGENT of the same curve.
//!
//! The port has the curves with no extension and no discontinuity: an ellipse and a spline. Slots 225, 226, and 227
//! (`mapped_parameter`, `unmapped_parameter`, `snapped_parameter`) of these curves give their argument, and slots 108
//! and 109 (the extensions) give null.

use d3u::geom::Vec2;

use super::bond::BondGlobals;
use super::direction_point::third_derivative;
use super::geometry::BondGeometry;
use super::parametric_bounds::GenBounds;
use super::points_lines::pp_lpa::{curve_geometry, curve_limits, curve_max_step};
use super::spline_root::{
    PN_DEFAULT, ParaLineData, ParaPointData, improve_curve_solution, parametric_derivatives, parametric_point,
};
use crate::branch::{jbe, maxsd};
use crate::measure::parametric::CurveData;
use crate::measure::parametric::second::tangent_derivatives;
use crate::model::help_parameter::{HelpParameter, ParametricLimits, map_to_period};
use crate::model::kinds::GeometryKind;
use crate::system::jiggle::cvttsd2si;
use crate::system::newton_1d::{Newton1d, Nr1Geometry, Nr1Interface, Nr1Limits};

/// The factor of the parametric accuracy for the start of the search for a bound (the double 1000.0 at 0xb89a70).
const SEARCH_OFFSET: f64 = 1000.0;
/// The factor of the parametric accuracy for the minimum width of the bounds (the double 3000.0 at 0xba2040).
const MINIMUM_WIDTH: f64 = 3000.0;
/// The number of the steps of the march of `find_approx_relaxation_limit` (the double 100.0 at 0xb8a4d0).
const MARCH_STEPS: f64 = 100.0;
/// The type bits of the geometry (+28) that skip the test of a residual extremum in the march: the types 16 thru 19.
const NO_EXTREMUM_TYPES: u32 = 0xF_0000;

/// The limits of slot 66 (`parametric_limits`) of the curve: the limits of a spline, or the period of an ellipse with
/// no extension, which gives `false` with the values 2π and 0.0. O(1).
///
/// # Panics
///
/// For a curve that is not an ellipse or a spline: the extensions and the discontinuities of the other curves come
/// with task B.3.
fn limits_of(curve: &BondGeometry) -> ParametricLimits {
    match curve.kind {
        GeometryKind::ELLIPSE => ParametricLimits::ELLIPSE,
        GeometryKind::SPLINE => curve.spline_limits(),
        kind => panic!(
            "DCM2_parametric_turning_bounds (0x780820) of the geometry type {} (the extensions and the \
             discontinuities of slots 108, 109, and 225 thru 227) comes with task B.3",
            kind.0
        ),
    }
}

/// `DCM2_parametric::parametric_accuracy` (slot 187, 0x76d350) of an ellipse or a spline. O(1).
///
/// # Panics
///
/// As [`limits_of`].
pub(crate) fn parametric_accuracy(curve: &BondGeometry, globals: &BondGlobals) -> f64 {
    limits_of(curve).accuracy(globals.epsilon)
}

/// The curve data of `DCM2_curve_data(curve, x, true, DCM_PN_DEFAULT)` and T, T′, and T″ of
/// `DCM2_parametric_derivatives` (0x77c850) with all eight outputs. P‴ is [`third_derivative`]. O(p²) in the degree
/// of a spline.
fn curve_and_tangents(curve: &BondGeometry, x: f64, globals: &BondGlobals) -> (CurveData, [Vec2; 3]) {
    let e = parametric_derivatives(curve, x, PN_DEFAULT, globals);
    let c = CurveData {
        t: x,
        point: e.point,
        first: e.first,
        second: e.second,
    };
    let tangents = tangent_derivatives(&c, globals.epsilon, third_derivative(curve, x, globals));
    (c, tangents)
}

/// `DCM2_pa_po_turning_bounds` (vtable 0xd98308, a `DCM2_parasolve_NR1D`): the interface of the 1-D Newton solve for
/// the turning bound of a point partner q. The fields give their offsets. The byte +16, which only slot 5 writes,
/// stays 0. The slots 0, 1, 4, 6, 8 thru 12 are the base functions of `DCM2_parasolve_NR1D`, and slots 5 and 7 are
/// the base functions of `DCM2_parasolve_NR1D` (0x76d3c0, which gives `false`) and of `DCM2_SI_newtraph_1D`
/// (0x2e13e0, which writes nothing).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct PaPoTurningBounds<'a> {
    /// The curve (+8)
    pub curve: BondGeometry<'a>,
    /// The point q (+24)
    pub point: Vec2,
    /// The globals of the curve: L (manager +88), Lg (g2 +88), and ε₁₀ (manager +104)
    pub globals: BondGlobals,
}

impl PaPoTurningBounds<'_> {
    /// `DCM2_pa_po_turning_bounds::get_data(&r, &d, c)` (0x77cbb0): with P, P′, P″ of the curve data and T, T′, T″,
    /// r = (q − P)·T′ − P′·T and d = (((q − P)·T″ − P′·T′) − P″·T) − P′·T′. The result is `true`. O(1).
    fn residual(&self, c: &CurveData, t: [Vec2; 3]) -> (f64, f64) {
        let [tangent, turn, turn_derivative] = t;
        let r = (self.point - c.point).dot(turn) - c.first.dot(tangent);
        let d = (((self.point - c.point).dot(turn_derivative) - c.first.dot(turn)) - c.second.dot(tangent))
            - c.first.dot(turn);
        (r, d)
    }
}

impl Nr1Interface for PaPoTurningBounds<'_> {
    /// `DCM2_parasolve_NR1D::NR1_data(r, d, x)` (0x76e870): the residual of `get_data` (0x77cbb0) with the curve data
    /// at x and the side `DCM_PN_DEFAULT`. O(p²) in the degree of a spline.
    fn data(&mut self, r: &mut f64, d: &mut f64, x: f64) -> bool {
        let (c, t) = curve_and_tangents(&self.curve, x, &self.globals);
        (*r, *d) = self.residual(&c, t);
        true
    }

    /// `DCM2_pa_po_turning_bounds::NR1_solved(r)` (0x784d60): Lg > |r|.
    fn solved(&self, r: f64) -> bool {
        self.globals.accuracy > r.abs()
    }

    /// `DCM2_pa_po_turning_bounds::NR1_solved_low(r)` (0x784d80): L > |r|.
    fn solved_low(&self, r: f64) -> bool {
        self.globals.linear > r.abs()
    }

    fn max_step(&self) -> Option<f64> {
        curve_max_step(&self.curve)
    }

    fn limits(&self) -> Nr1Limits {
        curve_limits(&self.curve)
    }

    fn geometry(&self) -> Option<Nr1Geometry> {
        Some(curve_geometry(&self.curve, &self.globals))
    }

    /// `DCM2_newtraph_1D::improve_solution()` (0x747980): [`improve_curve_solution`]. O(p²) in the degree.
    fn improve_solution(&mut self, solver: &mut Newton1d) {
        let (curve, globals) = (self.curve, self.globals);
        improve_curve_solution(self, &curve, &globals, solver);
    }

    fn gen_bounds(&self) -> Option<GenBounds<'_>> {
        GenBounds::of(&self.curve, &self.globals)
    }

    /// `get_data(&r, &d, c)` (0x77cbb0) of the curve data `c`. P‴ comes from the curve at the parameter of `c`.
    /// O(p²) in the degree of a spline.
    fn curve_data_residual(&mut self, c: &CurveData) -> Option<(bool, f64, f64)> {
        let t = tangent_derivatives(
            c,
            self.globals.epsilon,
            third_derivative(&self.curve, c.t, &self.globals),
        );
        let (r, d) = self.residual(c, t);
        Some((true, r, d))
    }
}

/// `DCM2_pa_li_turning_bounds` (vtable 0xd98388, a `DCM2_parasolve_NR1D`): the interface of the 1-D Newton solve for
/// the turning bound of a line partner with the direction D. The fields give their offsets. The point of the line
/// (+24, slot 51 of the line) is not read. The other slots are those of [`PaPoTurningBounds`].
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct PaLiTurningBounds<'a> {
    /// The curve (+8)
    pub curve: BondGeometry<'a>,
    /// The direction D of the line (+40): slot 172 of the line with `(true, true)`
    pub direction: Vec2,
    /// The globals of the curve: L (manager +88), Lg (g2 +88), and ε₁₀ (manager +104)
    pub globals: BondGlobals,
}

impl Nr1Interface for PaLiTurningBounds<'_> {
    /// `DCM2_parasolve_NR1D::NR1_data(r, d, x)` (0x76e870) and `DCM2_pa_li_turning_bounds::get_data` (0x77cd20) with
    /// the curve data at x and the side `DCM_PN_DEFAULT`: r = D × T′ and d = D × T″. The result is `true`. O(p²) in
    /// the degree of a spline.
    fn data(&mut self, r: &mut f64, d: &mut f64, x: f64) -> bool {
        let (_, [_, turn, turn_derivative]) = curve_and_tangents(&self.curve, x, &self.globals);
        *r = self.direction.cross(turn);
        *d = self.direction.cross(turn_derivative);
        true
    }

    /// `DCM2_pa_li_turning_bounds::NR1_solved(r)` (0x784da0): Lg > |r|.
    fn solved(&self, r: f64) -> bool {
        self.globals.accuracy > r.abs()
    }

    /// `DCM2_pa_li_turning_bounds::NR1_solved_low(r)` (0x784dc0): L > |r|.
    fn solved_low(&self, r: f64) -> bool {
        self.globals.linear > r.abs()
    }

    fn max_step(&self) -> Option<f64> {
        curve_max_step(&self.curve)
    }

    fn limits(&self) -> Nr1Limits {
        curve_limits(&self.curve)
    }

    fn geometry(&self) -> Option<Nr1Geometry> {
        Some(curve_geometry(&self.curve, &self.globals))
    }

    /// `DCM2_newtraph_1D::improve_solution()` (0x747980): [`improve_curve_solution`]. O(p²) in the degree.
    fn improve_solution(&mut self, solver: &mut Newton1d) {
        let (curve, globals) = (self.curve, self.globals);
        improve_curve_solution(self, &curve, &globals, solver);
    }

    fn gen_bounds(&self) -> Option<GenBounds<'_>> {
        GenBounds::of(&self.curve, &self.globals)
    }

    /// `get_data(&r, &d, c)` (0x77cd20) of the curve data `c`. P‴ comes from the curve at the parameter of `c`.
    /// O(p²) in the degree of a spline.
    fn curve_data_residual(&mut self, c: &CurveData) -> Option<(bool, f64, f64)> {
        let [_, turn, turn_derivative] = tangent_derivatives(
            c,
            self.globals.epsilon,
            third_derivative(&self.curve, c.t, &self.globals),
        );
        Some((true, self.direction.cross(turn), self.direction.cross(turn_derivative)))
    }
}

/// `find_approx_relaxation_limit(si, curve, t, dir)` (0x770ab0) for a curve with no extension: the parameter from t
/// in the direction `dir` (1 or −1) where the projection `si` stops to move continuously. O(n) in the steps of the
/// march, a maximum of about 101 evaluations of `si`.
///
/// 1. With limits (slot 66): the start s = t and the end e = hi for `dir` = 1, else lo. With no limits: s =
///    `map_to_period(t, ε₁₀, hi, lo)` and e = ((hi − lo)·dir)·0.5 + s.
/// 2. The derivative d₀ of `si` at s.
/// 3. The step h = (e − s)/100. If the parametric accuracy a (slot 187) is more than |h|, h = dir·a. The count n is
///    `cvttsd2si(floor((e − s)/h + 0.5))`.
/// 4. For i = 0 thru n: x = i·h + s, or e if (e − x)·dir < 0. The residual r and the derivative d of `si` at x. If
///    d₀ is 0: a zero d stops the march, else d₀ = d. Else a product d₀·d ≤ 0 stops the march.
/// 5. Unless the type bits (+28) of the curve have one of 0xF0000: with r₀, r₁ the residuals of the two steps before,
///    a residual extremum (r₀ − Lg > r₁ and r − Lg > r₁, or r₁ > r₀ + Lg and r₁ > Lg + r) from the third step stops
///    the march with x − h.
/// 6. The result is the last x (s with no step), or e if (e − x)·dir < 0.
///
/// Each compare is `comisd` with the jump of the original: a NaN product of step 4 continues the march.
fn find_approx_relaxation_limit(
    si: &mut impl Nr1Interface,
    curve: &BondGeometry,
    t: f64,
    dir: i32,
    globals: &BondGlobals,
) -> f64 {
    let limits = limits_of(curve);
    let sign = f64::from(dir);
    let (start, end) = if limits.limited {
        (t, if dir == 1 { limits.hi } else { limits.lo })
    } else {
        let s = map_to_period(t, globals.epsilon, limits.hi, limits.lo);
        (s, ((limits.hi - limits.lo) * sign) * 0.5 + s)
    };
    let (mut r0, mut d0) = (0.0, 0.0);
    si.data(&mut r0, &mut d0, start);
    let accuracy = parametric_accuracy(curve, globals);
    let lg = globals.accuracy;
    let span = end - start;
    let mut step = span / MARCH_STEPS;
    if accuracy > step.abs() {
        step = sign * accuracy;
    }
    let count = cvttsd2si((span / step + 0.5).floor());
    let clamp = |x: f64| if (end - x) * sign < 0.0 { end } else { x };
    let mut x = start;
    let extremum_test = curve.type_bit() & NO_EXTREMUM_TYPES == 0;
    let (mut before, mut last) = (0.0, 0.0);
    // A negative count (also `i32::MIN` for a NaN) gives no step.
    for i in 0..=count {
        let at = clamp(f64::from(i) * step + start);
        let (mut r, mut d) = (0.0, 0.0);
        si.data(&mut r, &mut d, at);
        x = at;
        if d0 == 0.0 {
            if d == 0.0 {
                break;
            }
            d0 = d;
        } else if d0 * d <= 0.0 {
            break;
        }
        if !extremum_test {
            continue;
        }
        match i {
            0 => before = r,
            1 => last = r,
            _ => {
                let minimum = before - lg > last && r - lg > last;
                let maximum = last > before + lg && last > lg + r;
                if minimum || maximum {
                    x = at - step;
                    break;
                }
                before = last;
                last = r;
            }
        }
    }
    clamp(x)
}

/// `calculate_turning_bounds(turning, projection, curve, hp, &lo, &hi)` (0x7800b0), and `line_turning_bounds`
/// (0x780470) with its own two interfaces: the turning bounds of the help parameter p on `curve`. The result is the
/// success, lo, and hi. O(k) in the iterations of the two solves and the two marches.
///
/// With the parametric accuracy a (slot 187), the limits (slot 66, hi and lo), and m = p (slot 225):
///
/// 1. u = a·1000 + m (slot 226), or hi_c − a·1000 if u > hi_c. s = [`find_approx_relaxation_limit`] of `projection`
///    from u with 1. The solve of `turning` from s (option 10120, the mode 0) gives hi. A failed solve, hi > s, or
///    u > hi (`comisd` with `jbe`, thus a NaN hi stays) gives hi = s.
/// 2. v = m − a·1000, or lo_c + a·1000 if lo_c > v. s = the march of `projection` from v with −1. The solve with the
///    same solver from s gives lo. A failed solve, s > lo, or lo > v gives lo = s.
/// 3. For an ellipse (the type 3) with lo > hi: hi becomes the period (slot 71) plus hi.
/// 4. The result is 3000·a ≤ hi − lo (`setbe`, thus `true` for a NaN).
///
/// The two outputs start as NaN: a solve that succeeds and writes no value keeps NaN.
fn calculate_turning_bounds(
    turning: &mut impl Nr1Interface,
    projection: &mut impl Nr1Interface,
    curve: &BondGeometry,
    p: f64,
    globals: &BondGlobals,
) -> (bool, f64, f64) {
    let accuracy = parametric_accuracy(curve, globals);
    let limits = limits_of(curve);
    let mapped = p;
    let offset = accuracy * SEARCH_OFFSET;
    let mut upper_start = offset + mapped;
    if upper_start > limits.hi {
        upper_start = limits.hi - offset;
    }
    let from = find_approx_relaxation_limit(projection, curve, upper_start, 1, globals);
    let mut solver = Newton1d::default();
    let option = globals.minimize_help_parameter_change;
    let (ok, value) = solver.run_solver(turning, from, option, 0, globals.angular, globals.epsilon);
    let mut hi = value.unwrap_or(f64::NAN);
    if !ok || !jbe(hi, from) || !jbe(upper_start, hi) {
        hi = from;
    }
    let mut lower_start = mapped - offset;
    if limits.lo > lower_start {
        lower_start = limits.lo + offset;
    }
    let from = find_approx_relaxation_limit(projection, curve, lower_start, -1, globals);
    let (ok, value) = solver.run_solver(turning, from, option, 0, globals.angular, globals.epsilon);
    let mut lo = value.unwrap_or(f64::NAN);
    if !ok || !jbe(from, lo) || !jbe(lo, lower_start) {
        lo = from;
    }
    if curve.kind == GeometryKind::ELLIPSE && lo > hi {
        hi += core::f64::consts::TAU;
    }
    (jbe(accuracy * MINIMUM_WIDTH, hi - lo), lo, hi)
}

/// `DCM2_parametric_turning_bounds(curve, hp, partner, partner_hp, &lo, &hi)` (0x780820): the turning bounds of the
/// help parameter `help` on `curve` with the partner geometry. `partner_help` is the help parameter of a curve
/// partner. The result is the success, lo, and hi. O(k) in the iterations of the solves.
///
/// 1. A locked `help` (+28 or +32 is 1) gives lo = p − a and hi = p + a with p = `parameter(true)` and a the
///    parametric accuracy. With limits (slot 66): if lo_c > lo, lo = lo_c and hi = 2a + lo_c (or hi_c, if that is
///    more than hi_c). Then if hi > hi_c, lo = `maxsd(lo_c, hi_c − 2a)` and hi = hi_c. The result is `true`.
/// 2. Else by the type of the partner: a curve (the types 3 thru 6 and 18 thru 21) gives q = P of the partner at the
///    parameter of `partner_help` (slot 61 with the side 2), and a point, a circle, or the type 12 gives q = slot 169
///    of the partner. Then `calculate_turning_bounds` (0x7800b0) with a [`PaPoTurningBounds`] and a [`ParaPointData`] of q. A
///    line gives the same with a [`PaLiTurningBounds`] and a [`ParaLineData`] of the direction of the line (slot 172).
///    Other types give `false` and NaN bounds.
/// 3. If lo > hi, hi = lo + ε₁₀.
///
/// # Panics
///
/// For a curve that is not an ellipse or a spline, for a curve partner with no help parameter, and for the panics of
/// the evaluators and the solves.
pub fn parametric_turning_bounds(
    curve: &BondGeometry,
    help: &HelpParameter,
    partner: &BondGeometry,
    partner_help: Option<&HelpParameter>,
    globals: &BondGlobals,
) -> (bool, f64, f64) {
    let ctx = &globals.view;
    let p = help.parameter(ctx.state, true);
    if help.locked() {
        let a = parametric_accuracy(curve, globals);
        let mut lo = p - a;
        let mut hi = p + a;
        let limits = limits_of(curve);
        if !limits.limited {
            return (true, lo, hi);
        }
        if limits.lo > lo {
            lo = limits.lo;
            let x = (a + a) + limits.lo;
            if x > limits.hi {
                return (true, lo, limits.hi);
            }
            hi = x;
        }
        if hi > limits.hi {
            lo = maxsd(limits.lo, limits.hi - (a + a));
            hi = limits.hi;
        }
        return (true, lo, hi);
    }
    let kind = partner.kind.0;
    let (ok, lo, hi) = match kind {
        3..=6 | 18..=21 | 0 | 2 | 12 => {
            let q = if matches!(kind, 0 | 2 | 12) {
                partner.value(ctx)
            } else {
                let t = partner_help
                    .expect("DCM2_parametric_turning_bounds (0x780820) of a curve partner reads its help parameter")
                    .parameter(ctx.state, true);
                parametric_point(partner, ctx, t, PN_DEFAULT).0
            };
            let mut turning = PaPoTurningBounds {
                curve: *curve,
                point: q,
                globals: *globals,
            };
            let mut projection = ParaPointData {
                curve: *curve,
                point: q,
                globals: *globals,
            };
            calculate_turning_bounds(&mut turning, &mut projection, curve, p, globals)
        }
        1 => {
            let direction = partner.line_direction(ctx, true, true);
            let mut turning = PaLiTurningBounds {
                curve: *curve,
                direction,
                globals: *globals,
            };
            let mut projection = ParaLineData {
                curve: *curve,
                direction,
                globals: *globals,
            };
            calculate_turning_bounds(&mut turning, &mut projection, curve, p, globals)
        }
        _ => return (false, f64::NAN, f64::NAN),
    };
    if lo > hi {
        return (ok, lo, lo + globals.epsilon);
    }
    (ok, lo, hi)
}

/// `DCM2_geometry::overlapping_bounds(a1, a2, a3, a4)` (slot 72, 0x76ef60) of an ellipse or a spline: `true` if the
/// parameter ranges [a1, a2] and [a3, a4] overlap. O(k) in the periods between the two ranges.
///
/// 1. The alias of the curve (slot 3) is 3. With the parametric accuracy a: a1 − a > a2 or a3 − a > a4 gives `false`.
/// 2. `true` if a3, a4, (a3 + a4)·0.5 is strictly in (a1, a2), or if (a1 + a2)·0.5 is strictly in (a3, a4).
/// 3. A curve with limits (slot 66) gives `false`.
/// 4. Else with the period T (slot 71): for a1 > a3, k = `cvttsd2si(floor((a1 − a3)/T))`, i = a3 + k·T and j = k·T +
///    a4, then i and j increase by T while a1 > i. `true` if i, j, or (i + j)·0.5 is strictly in (a1, a2). Else for
///    k = `cvttsd2si(floor((a3 − a1)/T))`, i = a3 − k·T and j = a4 − k·T, then i and j decrease by T while i > a1.
///    `true` if j or (i + j)·0.5 is strictly in (a1, a2).
/// 5. Else `true` if (a1 + a2)·0.5 is strictly in (i, j).
///
/// Each compare is `comisd` with `ja` or `jbe`: a NaN compare is `false`.
///
/// # Panics
///
/// For a curve that is not an ellipse or a spline (task B.3).
#[must_use]
pub fn overlapping_bounds(curve: &BondGeometry, globals: &BondGlobals, a1: f64, a2: f64, a3: f64, a4: f64) -> bool {
    let inside = |x: f64| x > a1 && a2 > x;
    let a = parametric_accuracy(curve, globals);
    if a1 - a > a2 || a3 - a > a4 {
        return false;
    }
    if inside(a3) || inside(a4) || inside((a3 + a4) * 0.5) {
        return true;
    }
    let middle = (a1 + a2) * 0.5;
    if middle > a3 && a4 > middle {
        return true;
    }
    let limits = limits_of(curve);
    if limits.limited {
        return false;
    }
    let period = limits.hi - limits.lo;
    let (i, j) = if a1 > a3 {
        let shift = f64::from(cvttsd2si(((a1 - a3) / period).floor())) * period;
        let (mut i, mut j) = (a3 + shift, shift + a4);
        while a1 > i {
            i += period;
            j += period;
        }
        if inside(i) || inside(j) || inside((i + j) * 0.5) {
            return true;
        }
        (i, j)
    } else {
        let shift = f64::from(cvttsd2si(((a3 - a1) / period).floor())) * period;
        let (mut i, mut j) = (a3 - shift, a4 - shift);
        while i > a1 {
            i -= period;
            j -= period;
        }
        if inside(j) || inside((i + j) * 0.5) {
            return true;
        }
        (i, j)
    };
    middle > i && j > middle
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::construct::bond::tests::{globals, line, point};
    use crate::model::geometry::GeometryValue;
    use crate::model::view::ApplyState;

    /// The ellipse of the wide seed 11479 at its two calls of `DCM2_parametric_turning_bounds` (from
    /// `DCM2_st_same_point_tangent`), in the state 1 with the resolutions of that session.
    fn wide_11479() -> (BondGeometry<'static>, BondGlobals) {
        let ellipse = BondGeometry::new(
            GeometryKind::ELLIPSE,
            GeometryValue::Ellipse {
                centre: Vec2::new(-0.4, 2.550_000_000_000_000_3),
                direction: Vec2::new(-0.999_158_156_488_107, 0.041_024_118_799_645_69),
                major_radius: 1.650_000_000_000_000_1,
                minor_radius: 0.850_000_000_000_000_1,
            },
        );
        let mut g = globals();
        g.accuracy = 4.662_936_703_425_657_5e-14;
        g.minimize_help_parameter_change = true;
        g.view.state = ApplyState(1);
        (ellipse, g)
    }

    /// A free help parameter of the ellipse at `t`.
    fn help(t: f64, g: &BondGlobals) -> HelpParameter {
        let mut h = HelpParameter::new(false);
        h.new_parameter(t, ParametricLimits::ELLIPSE, g.epsilon);
        h
    }

    /// `gdb` measured the result 1 and the bounds of the point partner in the original (the first call of the seed).
    #[test]
    fn the_turning_bounds_of_a_point_on_an_ellipse_agree_with_the_original() {
        let (ellipse, g) = wide_11479();
        let q = point(1.159_360_763_175_624_6, 2.383_955_358_919_303_4);
        let (ok, lo, hi) = parametric_turning_bounds(&ellipse, &help(2.998_739_828_514_667_6, &g), &q, None, &g);
        assert!(ok);
        // 0.80340945120726037 and 5.4392608960331614.
        assert_eq!(lo.to_bits(), 0x3FE9_B587_BCC7_7091, "{lo}");
        assert_eq!(hi.to_bits(), 0x4015_C1CD_9BBB_7F10, "{hi}");
    }

    /// `gdb` measured the result 1 and the bounds of the line partner in the original (the second call of the seed).
    #[test]
    fn the_turning_bounds_of_a_line_on_an_ellipse_agree_with_the_original() {
        let (ellipse, g) = wide_11479();
        let l = line((0.0, 0.0), (0.436_799_739_173_993_2, 0.899_558_773_987_298_4));
        let (ok, lo, hi) = parametric_turning_bounds(&ellipse, &help(2.920_739_789_331_226, &g), &l, None, &g);
        assert!(ok);
        // 0.86862310947592081 and 4.0102157630657116.
        assert_eq!(lo.to_bits(), 0x3FEB_CBC2_B0F7_F70D, "{lo}");
        assert_eq!(hi.to_bits(), 0x4010_0A76_0041_156B, "{hi}");
    }

    /// A locked help parameter gives the bounds p ± a, with a the parametric accuracy. A partner that is not a point,
    /// a line, or a curve gives `false` and NaN bounds.
    #[test]
    fn a_locked_help_parameter_gives_the_accuracy_around_it() {
        let (ellipse, g) = wide_11479();
        let locked = HelpParameter {
            dword_28: 1,
            ..help(1.0, &g)
        };
        let a = parametric_accuracy(&ellipse, &g);
        let (ok, lo, hi) = parametric_turning_bounds(&ellipse, &locked, &line((0.0, 0.0), (1.0, 0.0)), None, &g);
        assert!(ok);
        assert_eq!((lo, hi), (1.0 - a, 1.0 + a));
        let pattern = BondGeometry {
            kind: GeometryKind(7),
            ..point(0.0, 0.0)
        };
        let (ok, lo, hi) = parametric_turning_bounds(&ellipse, &help(1.0, &g), &pattern, None, &g);
        assert!(!ok && lo.is_nan() && hi.is_nan());
    }

    #[test]
    fn overlapping_bounds_test_the_ranges_and_the_periods_of_an_ellipse() {
        let (ellipse, g) = wide_11479();
        let overlap = |a1, a2, a3, a4| overlapping_bounds(&ellipse, &g, a1, a2, a3, a4);
        // Inside, partly inside, and around.
        assert!(overlap(1.0, 2.0, 1.5, 3.0));
        assert!(overlap(1.0, 2.0, 0.5, 1.5));
        assert!(overlap(1.0, 2.0, 0.5, 3.0));
        // An empty range.
        assert!(!overlap(2.0, 1.0, 1.5, 3.0));
        // Apart in the range, but the same after one period: [1.2, 1.8] overlaps [1 + 2π, 2 + 2π].
        let tau = core::f64::consts::TAU;
        assert!(overlap(1.0 + tau, 2.0 + tau, 1.2, 1.8));
        // In the other order, the loop of the original decreases i while i > a1, thus [1.2 + 2π, 1.8 + 2π] goes one
        // period below [1, 2], and the result is `false`.
        assert!(!overlap(1.0, 2.0, 1.2 + tau, 1.8 + tau));
        assert!(!overlap(1.0, 2.0, 3.0, 4.0));
        // A NaN compare is `false`.
        assert!(!overlap(1.0, 2.0, f64::NAN, f64::NAN));
    }
}
