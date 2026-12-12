//! `DCM2_curve_length_row` (vtable 0xdf1c80, constructor 0x6dff80): the row of a curve length d node
//! (`DCM2_curve_length_d_node`, CURVE_LENGTH, 25) in a numerical subdiagram, and the length of a curve between two
//! parameters (`DCM2_geometry::total_curve_length`, 0x32d5b0) that its residual reads.
//!
//! The row is a `DCM2_dimension_row` with the d node at +72 and two `DCM2_numeric_parameter` objects: +80 for the end
//! of the first bond of the d node (+120), +88 for the end of its pair. `get_numeric_parameter(h, subdiagram)`
//! (0x6d4c40) makes each one. The port keeps each numeric parameter in a [`SubdiagramParameter`] with the bond, the
//! g node, and the record of its end, thus the readers of the numeric parameters of a row find them. The relocations
//! of the vtable give these slots:
//!
//! | Slot | Function |
//! |---|---|
//! | 208, 224, `numeric_parameter` | 0x6cf990, 0x6cfab0: +80 and +88 |
//! | 216, `n_numeric_parameters` | 0x6cfa10: 2 |
//! | 272, `allocate_variables` | 0x6d99b0: [`System::curve_length_allocate_variables`] |
//! | 280, `write_derivative` | 0x714c90: [`System::curve_length_write_derivative`] |
//! | 288, 296, the second derivatives | 0x704cb0, 0x703940: no entry |
//! | 304, `write_residual` | 0x71e550: [`System::curve_length_write_residual`] |
//! | 352, `update_variables` | 0x6d0b40: [`System::curve_length_update_variables`] |
//! | 376, `correct_jiggle_sign` | 0x6d1060: [`System::curve_length_correct_jiggle_sign`] |
//! | 384, `solved` | 0x6cf4d0: tol1 more than the absolute residual of the row number |
//! | 392, `variables_at_compute_success` | 0x6d3500: [`System::curve_length_variables_at_compute_success`] |
//! | 400, `reset_variables` | 0x6d1d60: [`System::curve_length_reset_variables`] |
//! | 416, `type` | 0x6cf0c0: 49 |
//! | 632, `solve_constraints_row` | 0x6d39d0 |
//! | 648, `set_allow_move_off_dcon` | 0x6d0040: the byte +72 of the two numeric parameters |
//!
//! # The length of a curve
//!
//! `total_curve_length(t1, t2, &l, true, true, true)` (slot 83) with the Gauss-Legendre integration
//! (`DCM2_gl_integral`, 0x65bdc0 and 0x65be00) of the order 6 on the data of the manager globals, and the halves of
//! `recursive_length` (0x32b780) to the linear accuracy Lg. Refer to [`total_curve_length`].

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_matrix::Matrix;

use super::parametric_row::{NumericParameter, PARAMETER_FIXED, PARAMETER_FIXED_DURING_SOLVE, SubdiagramParameter};
use super::process::MatrixRow;
use super::subdiagram::Subdiagram;
use crate::construct::bond::BondGlobals;
use crate::construct::geometry::{BondGeometry, ViewContext};
use crate::measure::derivative::{COMPONENTS, GeometryDerivatives};
use crate::measure::parametric::parameter_range;
use crate::model::arena::Id;
use crate::model::help_parameter::{ParametricLimits, map_to_period};
use crate::model::kinds::GeometryKind;
use crate::pgm::integrals::gl_table;
use crate::system::System;
use crate::system::nodes::{Bond, DNode, FixedState, GNode, RNode};

/// The type of a curve length row: slot 416 (`type`, 0x6cf0c0) gives 49.
pub const CURVE_LENGTH_ROW_TYPE: i32 = 49;

/// The order of the Gauss-Legendre rule of `DCM2_geometry::curve_length` (0x32c050): the constant 6 of its
/// `DCM2_gl_integral`.
const GL_ORDER: usize = 6;

/// The side `DCM_PN_DEFAULT` (2) of the evaluations of the length and of the numeric parameters.
const PN_DEFAULT: i32 = 2;

/// The fields of a `DCM2_curve_length_row` after the base `DCM2_matrix_row`.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct CurveLengthRow {
    /// The curve length d node (+72)
    pub d: Id<DNode>,
    /// The numeric parameters of the two ends (+80, +88), with the bond, the g node, and the record of each end
    pub parameters: [SubdiagramParameter; 2],
}

/// `DCM2_gl_integral::calculate(a, b, &value)` (0x65be00) with the order `order` and the accuracy `accuracy` (+16):
/// the Gauss-Legendre rule on [a, b], or `None`. O(n) in the order.
///
/// If a > b − accuracy (`comisd` with `jbe` on the negation), the result is 0.0 for a ≤ b + accuracy, else `None`.
/// Else, with s = 2 / (b − a) and m = −(b + a) / (b − a), the sum starts at 0.0 and adds f((x − m) / s)·w for each
/// abscissa x and weight w of the rule, and the result is sum / s.
fn gl_calculate(order: usize, accuracy: f64, a: f64, b: f64, f: &mut impl FnMut(f64) -> f64) -> Option<f64> {
    if a > b - accuracy {
        return (a <= accuracy + b).then_some(0.0);
    }
    let n = order.clamp(1, crate::pgm::integrals::MAX_ORDER);
    let scale = 2.0 / (b - a);
    let shift = -(b + a) / (b - a);
    let (x, w) = gl_table().rule(n);
    let mut sum = 0.0;
    for (&x, &w) in x.iter().zip(w) {
        sum += f((x - shift) / scale) * w;
    }
    Some(sum / scale)
}

/// `recursive_length(whole, a, b, integral, tol, &ok)` (0x32b780): the halves of [a, b] until their sum agrees with
/// `whole` to `tol`. O(2^d) in the depth d.
///
/// With `ok` false, the result is `whole`. The two halves at (a + b)·0.5 get [`gl_calculate`]. A failure of a half
/// clears `ok` and gives `whole`. If tol > |left + right − whole| (`comisd` with `jbe` on `tol <= |…|`, thus a NaN
/// ends), the result is right + left. Else each half gets the same function with its own value, and the result is
/// the sum of the two.
fn recursive_length(
    whole: f64,
    (a, b): (f64, f64),
    (order, accuracy): (usize, f64),
    tol: f64,
    f: &mut impl FnMut(f64) -> f64,
    ok: &mut bool,
) -> f64 {
    if !*ok {
        return whole;
    }
    let middle = (a + b) * 0.5;
    let Some(left) = gl_calculate(order, accuracy, a, middle, f) else {
        *ok = false;
        return whole;
    };
    let Some(right) = gl_calculate(order, accuracy, middle, b, f) else {
        *ok = false;
        return whole;
    };
    let sum = right + left;
    if tol <= (right + left - whole).abs() {
        let first = recursive_length(left, (a, middle), (order, accuracy), tol, f, ok);
        let second = recursive_length(right, (middle, b), (order, accuracy), tol, f, ok);
        return first + second;
    }
    sum
}

/// `DCM2_spline::curve_length(a, b, &l, true, transformed)` (slot 82, 0x32df80) of a spline with no extension. O(n +
/// 2^d) in the knots and the depth of the halves.
///
/// 1. The order of the Gauss-Legendre rule is 2·order − 1 of the spline, five times that for a rational spline. The
///    parametric accuracy a is slot 187.
/// 2. Each pair of next knots (k, k′) of the n + order knots gives the span [lo, hi] with lo = k if k ≥ a1 − a, else
///    a1, and hi = k′ if a2 + a ≥ k′, else a2. A span with hi − a > lo counts. With no span, the length is 0.0.
/// 3. A spline of the order 2: the sum of the distances of the points (slot 61 with `true` and the side 2) at the
///    lower end of the first span and at the upper end of each span.
/// 4. Else (option 10410 gives the same sums with the task manager): for each span, the rule on the span with the
///    integrand |P′(t)| of the curve of the spline with no transform (`DCM2_spline_curve_length_integral::integrand`,
///    0x32b920, `DCM2_bs2_curve::evaluate` with one derivative), then [`recursive_length`] with Lg (g2 +88). The length
///    is the sum of the lengths of the spans, from 0.0. The integrand of a periodic spline first maps t into the
///    period (`map_to_period` with E and the knots n − p − 1 and p).
///
/// # Panics
///
/// For a span whose rule fails (the original reads an unset length): task C.1nd.
fn spline_curve_length(b: &BondGeometry<'_>, globals: &BondGlobals, a1: f64, a2: f64) -> f64 {
    let spline = b.spline_curve();
    let curve = spline.curve;
    // The byte +248 of the integral (slot 70 is not 1): the integrand maps t into the period of the knots p and
    // n − p − 1 (the limits of slot 66).
    let period = (!spline.limits.limited).then_some((spline.limits.hi, spline.limits.lo));
    let order = curve.degree + 1;
    let rule = (2 * order - 1) * if curve.rational { 5 } else { 1 };
    let accuracy = parametric_accuracy(b, globals);
    let knots = &curve.knots;
    let spans: Vec<(f64, f64)> = knots
        .windows(2)
        .filter_map(|k| {
            let lo = if k[0] >= a1 - accuracy { k[0] } else { a1 };
            let hi = if a2 + accuracy >= k[1] { k[1] } else { a2 };
            (hi - accuracy > lo).then_some((lo, hi))
        })
        .collect();
    let Some(&(first_lo, _)) = spans.first() else {
        return 0.0;
    };
    let view = globals.view;
    if order == 2 {
        let point = |t: f64| b.spline_evaluator(&view, t, true, PN_DEFAULT).point;
        let mut previous = point(first_lo);
        let mut sum = 0.0;
        for &(_, hi) in &spans {
            let p = point(hi);
            // The original adds the length to the sum: the addition commutes, thus the bits are the same.
            sum += (p - previous).length();
            previous = p;
        }
        return sum;
    }
    let epsilon = globals.epsilon;
    let mut f = |t: f64| {
        let t = period.map_or(t, |(hi, lo)| {
            crate::model::help_parameter::map_to_period(t, epsilon, hi, lo)
        });
        let s = curve.span_index(t, crate::model::spline::Side::Lower);
        let pairs = curve.evaluate(s, t, 1);
        let d = pairs.get(1).copied().unwrap_or([0.0, 0.0]);
        Vec2::new(d[0], d[1]).length()
    };
    let mut sum = 0.0;
    for &(lo, hi) in &spans {
        let whole = gl_calculate(rule, accuracy, lo, hi, &mut f).unwrap_or_else(|| {
            panic!("the unset length of a failed span of DCM2_spline::curve_length (0x32df80) comes with task C.1nd")
        });
        let mut ok = true;
        sum += recursive_length(whole, (lo, hi), (rule, accuracy), globals.accuracy, &mut f, &mut ok);
    }
    sum
}

/// The first derivative P′(t) of slot 61 (`parametric_evaluator(t, null, &P′, null, null, transformed, 2, false)`)
/// of the curve `b`. O(p²) in the degree of a spline.
///
/// # Panics
///
/// For a copy, an offset curve, and the other types (task C.1nd), and for the panics of the evaluators.
pub(super) fn first_derivative(b: &BondGeometry<'_>, view: &ViewContext, t: f64, transformed: bool) -> Vec2 {
    assert!(
        !b.copy,
        "the curve length of a copy geometry (DCM2_copy_geometry::curve_length, 0x32ba10) comes with task C.1nd"
    );
    match b.kind {
        GeometryKind::ELLIPSE => b.ellipse_evaluator(view, t, transformed).first,
        GeometryKind::SPLINE => b.spline_evaluator(view, t, transformed, PN_DEFAULT).first,
        GeometryKind::CONIC => b.conic_evaluator(view, t, transformed).first,
        GeometryKind::PARAMETRIC => {
            b.parametric_app_evaluator(view, t, transformed, PN_DEFAULT, [false, true, false])
                .first
        }
        kind => panic!(
            "slot 61 of the geometry type {} in the curve length (0x32b730) comes with task C.1nd",
            kind.0
        ),
    }
}

/// The point P(t) of slot 61 (`parametric_evaluator(t, &P, null, null, null, transformed, 2, false)`) of the curve
/// `b`. O(p²) in the degree of a spline.
///
/// # Panics
///
/// As [`first_derivative`].
fn curve_point(b: &BondGeometry<'_>, view: &ViewContext, t: f64, transformed: bool) -> Vec2 {
    assert!(
        !b.copy,
        "the curve length of a copy geometry (DCM2_copy_geometry::curve_length, 0x32ba10) comes with task C.1nd"
    );
    match b.kind {
        GeometryKind::ELLIPSE => b.ellipse_evaluator(view, t, transformed).point,
        GeometryKind::SPLINE => b.spline_evaluator(view, t, transformed, PN_DEFAULT).point,
        GeometryKind::CONIC => b.conic_evaluator(view, t, transformed).point,
        GeometryKind::PARAMETRIC => {
            b.parametric_app_evaluator(
                view,
                t,
                transformed,
                PN_DEFAULT,
                crate::construct::parametric::POINT_ONLY,
            )
            .point
        }
        kind => panic!(
            "slot 61 of the geometry type {} in rec_segment_length (0x32bea0) comes with task C.1nd",
            kind.0
        ),
    }
}

/// The length estimate of the three points `p`, `m`, `q` of a segment: with s = |p − m| + |m − q|, the result is
/// (s − |p − q|)/3 + s (the order of the instructions of 0x32bfdc and 0x32bd23). O(1).
fn segment_estimate(p: Vec2, m: Vec2, q: Vec2) -> f64 {
    let s = (p - m).length() + (m - q).length();
    (s - (p - q).length()) / 3.0 + s
}

/// `DCM2_geometry::rec_segment_length(a, b, Lg, &l, transformed)` (0x32bea0) of the curve `b` on `span` = [a, b]: the
/// length from the chords of the points of slot 61, with Lg the linear accuracy (g2 globals +88). O(2^d) in the depth
/// of the halves, three evaluations and two more for each half.
///
/// The points at a, at b, and at m = (b + a)·0.5, in that sequence, give the estimate of [`segment_estimate`], then
/// [`segment_length`] halves the two parts.
fn rec_segment_length(b: &BondGeometry<'_>, globals: &BondGlobals, span: (f64, f64), transformed: bool) -> f64 {
    let (a, z) = span;
    let view = globals.view;
    let pa = curve_point(b, &view, a, transformed);
    let pz = curve_point(b, &view, z, transformed);
    let m = (z + a) * 0.5;
    let pm = curve_point(b, &view, m, transformed);
    let whole = segment_estimate(pa, pm, pz);
    segment_length(b, globals, whole, [a, m, z], [pa, pm, pz], transformed)
}

/// `recursive_length(whole, a, m, b, tol, P(a), P(m), P(b), geometry, transformed)` (0x32bb60): the halves of the
/// chord estimate of [`rec_segment_length`] on the parameters `t` = [a, m, b] with their points `p`. O(2^d) in the
/// depth.
///
/// With the parametric accuracy α (slot 187) and the tolerance Lg: α > m − a, α > b − m, or Lg > `whole` (each
/// `comisd` with `ja`) gives `whole`. Else the points at (a + m)·0.5 and at (m + b)·0.5, in that sequence, give the
/// estimates l of [a, m] and r of [m, b], and s = r + l. If Lg > |s − `whole`|, the result is s. Else the halves of
/// [a, m], then of [m, b], and their sum.
fn segment_length(
    b: &BondGeometry<'_>,
    globals: &BondGlobals,
    whole: f64,
    t: [f64; 3],
    p: [Vec2; 3],
    transformed: bool,
) -> f64 {
    let accuracy = parametric_accuracy(b, globals);
    let tolerance = globals.accuracy;
    let [a, m, z] = t;
    if accuracy > m - a || accuracy > z - m || tolerance > whole {
        return whole;
    }
    let view = globals.view;
    let (m1, m2) = ((a + m) * 0.5, (m + z) * 0.5);
    let q1 = curve_point(b, &view, m1, transformed);
    let q2 = curve_point(b, &view, m2, transformed);
    let left = segment_estimate(p[0], q1, p[1]);
    let right = segment_estimate(p[1], q2, p[2]);
    let sum = right + left;
    if tolerance > (sum - whole).abs() {
        return sum;
    }
    let first = segment_length(b, globals, left, [a, m1, m], [p[0], q1, p[1]], transformed);
    let second = segment_length(b, globals, right, [m, m2, z], [p[1], q2, p[2]], transformed);
    second + first
}

/// Slot 66 (`parametric_limits`) of a curve of the curve length: the period [0, 2π) of an ellipse (`false`), else the
/// limits of [`BondGeometry::spline_limits`]. O(1).
pub(super) fn curve_limits(b: &BondGeometry<'_>) -> ParametricLimits {
    if b.kind == GeometryKind::ELLIPSE {
        ParametricLimits::ELLIPSE
    } else {
        b.spline_limits()
    }
}

/// `DCM2_parametric::parametric_accuracy` (slot 187, 0x76d350): the accuracy +440 of the curve. A parametric curve
/// of the application keeps it, and each other curve has `calc_par_acc` of its limits. O(1).
pub(super) fn parametric_accuracy(b: &BondGeometry<'_>, globals: &BondGlobals) -> f64 {
    if b.kind == GeometryKind::PARAMETRIC && b.copy_parametric.is_none() {
        return b.parametric_curve().curve.accuracy;
    }
    curve_limits(b).accuracy(globals.epsilon)
}

/// `DCM2_parametric::curve_length(a, b, &l, true, transformed)` (slot 82, 0x32c4b0) with no discontinuity, which is
/// `DCM2_geometry::curve_length` (0x32c050) with the Gauss-Legendre integration. O(2^d) in the depth of the halves.
///
/// If the parametric accuracy a is more than b − a, the length is 0.0. Else the integrand is |P′(t)| (slot 61 with
/// the side 2, `DCM2_curve_length_integral::integrand`, 0x32b730), with `transformed` only for the types other than 4
/// thru 6. The rule of the order 6 on [a, b] with the accuracy a gives the whole, and [`recursive_length`] with Lg
/// (g2 globals +88) gives the length. `None` is a failure.
///
/// # Panics
///
/// For a parametric curve of the application with discontinuities (slot 73): task C.1nd. Also for the panics of
/// [`first_derivative`] and of [`spline_curve_length`].
///
/// A spline has its own slot 82 ([`spline_curve_length`]). Its slot 83 keeps a cache of the last lengths
/// (`DCM2_spline::total_curve_length`, 0x32d920): a hit gives the length of the same parameters and the same curve,
/// thus the port computes the length again with the same bits.
///
/// With `integrate` false (the first flag of slot 82), `DCM2_geometry::curve_length` (0x32c050) takes
/// `rec_segment_length` ([`rec_segment_length`]) in place of the integration. `DCM2_spline::curve_length` (0x32df80)
/// does not read the flag.
fn curve_length(
    b: &BondGeometry<'_>,
    globals: &BondGlobals,
    a: f64,
    bb: f64,
    (integrate, transformed): (bool, bool),
) -> Option<f64> {
    if b.kind == GeometryKind::SPLINE {
        return Some(spline_curve_length(b, globals, a, bb));
    }
    if b.kind == GeometryKind::PARAMETRIC {
        assert!(
            b.parametric_curve().curve.n_discons() == 0,
            "the discontinuities (slot 73) of DCM2_parametric::curve_length (0x32c4b0) come with task C.1nd"
        );
    }
    let accuracy = parametric_accuracy(b, globals);
    if accuracy > bb - a {
        return Some(0.0);
    }
    if !integrate {
        return Some(rec_segment_length(b, globals, (a, bb), transformed));
    }
    let transformed = transformed && !matches!(b.kind.0, 4..=6);
    let view = globals.view;
    let mut f = |t: f64| first_derivative(b, &view, t, transformed).length();
    let whole = gl_calculate(GL_ORDER, accuracy, a, bb, &mut f)?;
    let mut ok = true;
    let length = recursive_length(whole, (a, bb), (GL_ORDER, accuracy), globals.accuracy, &mut f, &mut ok);
    ok.then_some(length)
}

/// `DCM2_geometry::periodic_curve_length(t1, t2, &l, integrate, transformed)` (0x32d2d0) of a curve with no limits,
/// with `flags` = (integrate, transformed) for each `curve_length`. O(2^d) in the depth of the halves.
///
/// With x ≤ y the two parameters and the period [lo, hi): the whole periods k = floor((y − x) / (hi − lo)) add k·L of
/// the length L of [lo, hi] (and +0.0). Then the two parameters go into the period (`map_to_period` with E), mx and
/// my. If my < a + mx (a the parametric accuracy): only for mx − a ≥ my, the lengths of [mx, hi] and [lo, my] add
/// ((first + whole) + second). Else the length of [mx, my] adds. The sign is negative for t2 < t1.
fn periodic_curve_length(
    b: &BondGeometry<'_>,
    globals: &BondGlobals,
    t1: f64,
    t2: f64,
    flags: (bool, bool),
) -> Option<f64> {
    let (y, x) = if t1 <= t2 { (t2, t1) } else { (t1, t2) };
    let limits = curve_limits(b);
    let (hi, lo) = (limits.hi, limits.lo);
    let periods = ((y - x) / (hi - lo)).floor();
    let mut sum = 0.0;
    if periods > 0.0 {
        let whole = curve_length(b, globals, lo, hi, flags)?;
        sum = periods * whole + 0.0;
    }
    let my = map_to_period(y, globals.epsilon, hi, lo);
    let mx = map_to_period(x, globals.epsilon, hi, lo);
    let accuracy = parametric_accuracy(b, globals);
    if my < accuracy + mx {
        if mx - accuracy >= my {
            let first = curve_length(b, globals, mx, hi, flags)?;
            let second = curve_length(b, globals, lo, my, flags)?;
            sum = first + sum + second;
        }
    } else {
        sum += curve_length(b, globals, mx, my, flags)?;
    }
    Some(if 0.0 > t2 - t1 { -sum } else { sum })
}

/// `DCM2_geometry::total_curve_length(t1, t2, &l, true, true, true)` (slot 83, 0x32d5b0) of the curve `b`: the
/// signed length from t1 to t2, or `None`. O(2^d) in the depth of the halves.
///
/// 1. If the parametric accuracy a is more than |t2 − t1|, the length is 0.0.
/// 2. A curve with no limits (slot 66 gives `false`) goes to `periodic_curve_length` (0x32d2d0).
/// 3. With x ≤ y the two parameters: lo − a > x or y > a + hi fails. The curves of the port have no extension.
/// 4. `curve_length` (slot 82) of x thru y with the extensions disabled, plus 0.0, and negative for t2 < t1.
///
/// # Panics
///
/// For a parametric curve with an extension, and for the panics of `curve_length` (a spline, a parametric curve
/// with discontinuities, a copy, and an offset curve).
#[must_use]
pub fn total_curve_length(b: &BondGeometry<'_>, globals: &BondGlobals, t1: f64, t2: f64) -> Option<f64> {
    total_curve_length_with(b, globals, t1, t2, true)
}

/// `DCM2_geometry::total_curve_length(t1, t2, &l, integrate, true, false)` (slot 83, 0x32d5b0): [`total_curve_length`]
/// with the first flag `integrate`, which goes to `curve_length` (slot 82) and to `periodic_curve_length`. The last
/// flag (`false`) skips the length cache of a spline (`DCM2_spline::total_curve_length`, 0x32d920), which the port
/// does not keep. O(2^d) in the depth of the halves.
///
/// # Panics
///
/// As [`total_curve_length`].
#[must_use]
pub fn total_curve_length_with(
    b: &BondGeometry<'_>,
    globals: &BondGlobals,
    t1: f64,
    t2: f64,
    integrate: bool,
) -> Option<f64> {
    let accuracy = parametric_accuracy(b, globals);
    if accuracy > (t2 - t1).abs() {
        return Some(0.0);
    }
    let limits = curve_limits(b);
    if !limits.limited {
        return periodic_curve_length(b, globals, t1, t2, (integrate, true));
    }
    let (x, y) = if t1 > t2 { (t2, t1) } else { (t1, t2) };
    if limits.lo - accuracy > x || y > accuracy + limits.hi {
        return None;
    }
    if b.kind == GeometryKind::PARAMETRIC {
        let curve = b.parametric_curve().curve;
        assert!(
            curve.lower.is_none() && curve.upper.is_none(),
            "the extension length (DCM2_gm_extension::extension_length) of total_curve_length (0x32d5b0) comes with \
             task C.1nd"
        );
    }
    let length = 0.0 + curve_length(b, globals, x, y, (integrate, true))?;
    Some(if 0.0 > t2 - t1 { -length } else { length })
}

impl<F: Application> System<F> {
    /// The measured value of a CURVE_LENGTH r node `r` (the type 25), for slot 92 (`DCM2_r_node::measured_value`,
    /// 0x93e1f0) and slot 107 (`DCM2_r_node::satisfied`, 0x93fc50): the length of the whole curve, or `None` if the
    /// measure fails. O(2^d) in the depth of the halves of the length.
    ///
    /// The original has a bug here. `DCM_add_r` (0x650d00) makes a plain `DCM2_r_node` for the type 25, and the
    /// switch of slot 92 on the type (+236) has no case 25: the default case gives 1 and does not write the value.
    /// Thus its callers read a local that an earlier frame left: 0.0, a double of an earlier call, or a heap or stack
    /// pointer (a subnormal near 4.6e-310 or 6.95e-310), which changes from run to run. The callers are
    /// `presolve_without_dimensions` (0x870d70), `DCM2_scalable_search::r_hit` (0x26be10), and slot 107.
    ///
    /// The port does not copy that undefined behaviour. It gives the intended value: the length of the curve now, as
    /// the curve length d node measures it (`DCM2_curve_length_d_node::measured_value`, 0x2f4150, calls slot 83,
    /// `total_curve_length(t1, t2, &l, true, true, true)`, [`total_curve_length`]). An r node has no help points,
    /// thus t1 and t2 are the parametric limits of the curve (slot 66: 0 and 2π for an ellipse, the knot range for a
    /// spline). The sessions where the garbage of the original gives another result are rows of `ORIGINAL_UB` in
    /// `dcm-oracle` (task C.1ph, the proofs with `gdb` write this length into the local of the original).
    ///
    /// # Panics
    ///
    /// For a curve that is not an ellipse, a spline, a conic, a parametric curve, a copy, or an offset curve (the
    /// length of a circle or a line is not in the slice), and for the panics of [`total_curve_length`].
    #[must_use]
    pub fn curve_length_r_measure(&self, r: Id<RNode>) -> Option<f64> {
        let curve = self.radius_bond_owner(r);
        let b = self.bond_geometry(curve);
        let has_curve = b.kind == GeometryKind::ELLIPSE
            || b.spline.is_some()
            || b.conic.is_some()
            || b.parametric.is_some()
            || b.copy_parametric.is_some()
            || crate::construct::spline_root::is_offset_curve(b.kind);
        assert!(
            has_curve,
            "the length of a CURVE_LENGTH r node (DCM2_r_node::measured_value, 0x93e1f0) on the geometry type {} is \
             not in the slice",
            b.kind.0
        );
        let limits = curve_limits(&b);
        total_curve_length(&b, &self.bond_globals(), limits.lo, limits.hi)
    }

    /// The case 25 of `DCM2_d_node::satisfied` (0x40f150, decompiled line 820) for the curve length d node `d`: slot
    /// 192 (`get_help_parameters`, [`Self::curve_length_help_parameters_raw`], its result not read) gives t1 and t2,
    /// then slot 83 of the geometry of the first bond (`total_curve_length(t1, t2, &l, false, true, false)`,
    /// [`total_curve_length_with`] with `integrate` false). A failure gives `false`. Else the result is L > |t − l|
    /// (`comisd` with `seta`), with L the linear resolution (manager globals +88) and t the value of slot 95. O(2^d) in
    /// the depth of the halves of the length.
    #[must_use]
    pub(crate) fn curve_length_satisfied(&self, d: Id<DNode>) -> bool {
        let (_, [t1, t2]) = self.curve_length_help_parameters_raw(d);
        let curve = self.bonds[self.d_nodes[d].bonds[0]].g_node;
        let b = self.bond_geometry(curve);
        let globals = self.bond_globals();
        let Some(length) = total_curve_length_with(&b, &globals, t1, t2, false) else {
            return false;
        };
        self.globals.resolutions.linear > (self.solved_value(d) - length).abs()
    }

    /// `get_numeric_parameter(h, subdiagram)` (0x6d4c40): the numeric parameter of the end of the bond `h`, as a
    /// [`SubdiagramParameter`] with the end `end` (0 for the first bond of the d node). O(b) in the bonds.
    ///
    /// The parameter is not fixed, its side is `DCM_PN_DEFAULT`, and its `unmapped` is `DCM2_dimension_data::unmapped`
    /// of the end. It allows a fix unless: an equal parameter value of the bond (`DCM2_find_equal_d_node`) has an equal
    /// size that is defining or (for an equal parameter) has `any_between_fixed`, the d node has a parameter in an
    /// equation or the bit 0x80 of +296, or the p node of the end is fixed (+248 is 0). The value is the parameter of
    /// the help point of the end (`DCM2_dim_end::parameter_value`, 0x389830).
    fn curve_length_numeric_parameter(&self, s: &Subdiagram, h: Id<Bond>, end: usize) -> SubdiagramParameter {
        let g = self.bonds[h].g_node;
        let d = self.bonds[h].d_node;
        let equal = self.find_equal_d_node(h, Some(s)).and_then(|e| self.equal_size_of_d(e));
        let blocked = equal.is_some_and(|size| {
            self.equal_size_defining(size).is_some()
                || (self.equal_size(size).kind == crate::system::equal_distance::EqualSizeKind::Para
                    && self.any_between_fixed(size))
        });
        let allow_fixed = if blocked || self.parameter_in_equation(d) || self.d_nodes[d].flags & 0x80 != 0 {
            false
        } else {
            self.parameter_node_of_bond(g, h)
                .is_none_or(|p| self.p_nodes.nodes[p].fixed != FixedState::FIXED)
        };
        let help = self.d_nodes[d].data.parameters[end];
        let unmapped = help.is_some_and(|e| e.help.unmapped);
        let mut numeric = NumericParameter::new(false, allow_fixed, unmapped, PN_DEFAULT);
        numeric.value = help.map_or(0.0, |e| e.help.parameter(self.globals.apply_state, true));
        SubdiagramParameter {
            bond: h,
            g,
            record: self.numeric_geom_record(s, g),
            end,
            alias: self.an_alias_parametric(g),
            temporary_t: false,
            numeric,
        }
    }

    /// `DCM2_curve_length_row(first, d, list)` (0x6dff80) after the base `DCM2_matrix_row`: the two numeric
    /// parameters of the ends. The caller does `regenerate_if_necessary` of the two ends first. O(b) in the bonds.
    #[must_use]
    pub fn make_curve_length_row(&self, s: &Subdiagram, d: Id<DNode>) -> CurveLengthRow {
        let [h1, h2] = self.d_nodes[d].bonds;
        CurveLengthRow {
            d,
            parameters: [
                self.curve_length_numeric_parameter(s, h1, 0),
                self.curve_length_numeric_parameter(s, h2, 1),
            ],
        }
    }

    /// `DCM2_curve_length_row::allocate_variables(first, null, null)` (slot 272, 0x6d99b0) without the first-order
    /// analysis and without t nodes: each numeric parameter that is not fixed (+52 is not 1) gets the next column.
    /// The result is the number of new unknowns. O(1).
    pub fn curve_length_allocate_variables(row: &mut CurveLengthRow, first: i32) -> i32 {
        let mut next = first;
        for p in &mut row.parameters {
            if p.numeric.fixed != PARAMETER_FIXED {
                p.numeric.column = next;
                next += 1;
            }
        }
        next - first
    }

    /// The curve and its globals for the length of the row of `d`: the geometry of the first bond. O(1).
    fn curve_length_curve(&self, d: Id<DNode>) -> (BondGeometry<'_>, BondGlobals) {
        let g = self.d_ends(d)[0];
        (self.bond_geometry(g), self.bond_globals())
    }

    /// `DCM2_curve_length_row::write_residual(r)` (slot 304, 0x71e550): the residual of the row number is l − v, with
    /// v the effective value of the d node (slot 156) and l the total curve length (slot 83 with `true`, `true`,
    /// `true`) from the value of the first numeric parameter to the value of the second. A failure of the length
    /// keeps l at 0.0. O(2^d) in the depth of the halves of the integration.
    ///
    /// # Panics
    ///
    /// If the row has no active row number, and for the panics of [`total_curve_length`].
    pub fn curve_length_write_residual(&self, row: &MatrixRow, r: &mut [f64]) {
        let c = row.curve_length.as_deref().expect("a curve length row");
        let (b, globals) = self.curve_length_curve(c.d);
        let data = &self.d_nodes[c.d].data;
        let value = b.value;
        let target = crate::measure::residual::d_node_effective_value(
            data,
            crate::measure::roots::CircleRoot(self.d_nodes[c.d].circle_roots[1]),
            &value,
            &value,
            self.globals.resolutions.linear,
        );
        let [p1, p2] = c.parameters.map(|p| p.numeric.value);
        let length = total_curve_length(&b, &globals, p1, p2).unwrap_or(0.0);
        let number = usize::try_from(row.numbers[0]).expect("the curve length row has an active row number");
        r[number] = length - target.value;
    }

    /// `DCM2_curve_length_row::solved(r, tol1, tol2)` (slot 384, 0x6cf4d0): tol1 > |r| of the first row number
    /// (`comisd` with `seta`, thus a NaN is not solved). O(1).
    ///
    /// # Panics
    ///
    /// If the row has no active row number.
    #[must_use]
    pub fn curve_length_row_solved(row: &MatrixRow, r: &[f64], tol1: f64) -> bool {
        let number = usize::try_from(row.numbers[0]).expect("the curve length row has an active row number");
        tol1 > r[number].abs()
    }

    /// `DCM2_curve_length_row::write_derivative(J, limits)` (slot 280, 0x714c90). O(n) in the records, plus the
    /// lengths.
    ///
    /// 1. The record of the curve gets `zero_derivatives(L, A)`: the derivatives of the curve components stay 0.0.
    ///    An ellipse (the type 3) gets the derivatives of its two radii from finite differences
    ///    ([`Self::ellipse_length_radius_derivatives`]). A curve with a scaling freedom has more steps (task C.1nd).
    /// 2. `write_derivative_terms` of the curve for the row number.
    /// 3. A numeric parameter that is not fixed (+52 is not 1) and not locked (+24): with P′ (slot 61 with
    ///    `transformed` and the side 2) at its value, the column gets −|P′|/S (the first end) or +|P′|/S (the second
    ///    end), with S the parameter scale (+48) of the record. The step limit of the column becomes 0.5·range·S if it
    ///    is more (range is the parameter range, 0x74f5d0). A locked numeric parameter adds 1.0 to its column.
    /// 4. `write_variable_derivative` of the variable of the d node.
    ///
    /// # Panics
    ///
    /// If the row has no active row number or the curve has no record, for a scaling freedom and a record in a
    /// numerical set (task C.1nd), and for the panics of the evaluators.
    pub fn curve_length_write_derivative(
        &mut self,
        s: &Subdiagram,
        row: &MatrixRow,
        j: &mut Matrix,
        limits: &mut [f64],
    ) {
        let c = row.curve_length.as_deref().expect("a curve length row");
        let number = usize::try_from(row.numbers[0]).expect("the curve length row has an active row number");
        let g = self.d_ends(c.d)[0];
        let record = Self::numeric_record(s, g).expect("the curve of a curve length row has a record (numeric_geom)");
        let mut values = [0.0; COMPONENTS];
        if self.geometry(g).kind == GeometryKind::ELLIPSE {
            let ends = c.parameters.map(|p| p.numeric.value);
            let [d3, d4] = self.ellipse_length_radius_derivatives(c.d, g, ends);
            values[3] = d3;
            values[4] = d4;
        } else {
            assert!(
                !self.has_scaling_freedom(s, g),
                "the scaling freedom of DCM2_curve_length_row::write_derivative (0x714c90) comes with task C.1nd"
            );
        }
        let (b, globals) = self.curve_length_curve(c.d);
        assert!(
            !(7..=10).contains(&self.geometry(record.node).kind.0),
            "convert_to_set_derivatives of DCM2_curve_length_row::write_derivative (0x714c90) comes with task C.1nd"
        );
        let res = self.globals.resolutions;
        let limit = res.linear / res.angular;
        let mut step_limits = [limit; COMPONENTS];
        if matches!(b.kind.0, 3 | 5) {
            step_limits[2] = core::f64::consts::FRAC_PI_8 * record.angle_scale;
        }
        let derivatives = GeometryDerivatives { values, step_limits };
        self.write_derivative_terms(s, record, number, &derivatives, j, limits);
        let scale = record.parameter_scale;
        for (i, p) in c.parameters.iter().enumerate() {
            let column = || usize::try_from(p.numeric.column).expect("a free numeric parameter has a column");
            if p.numeric.fixed != PARAMETER_FIXED && !p.numeric.locked {
                let first = first_derivative(&b, &globals.view, p.numeric.value, true);
                let length = first.length();
                let derivative = if i == 0 { -length } else { length };
                let range = parameter_range(b.kind.0, || curve_limits(&b));
                let step = range * 0.5 * scale;
                let c = column();
                let entry = j.get_mut(number, c).expect("the row and the column are in J");
                // The original adds J to the quotient: the addition commutes, thus the bits are the same.
                *entry += derivative / scale;
                if limits[c] > step {
                    limits[c] = step;
                }
            }
            if p.numeric.locked {
                *j.get_mut(number, column()).expect("the row and the column are in J") += 1.0;
            }
        }
        self.write_variable_derivative(s, self.v_variable_g(crate::system::nodes::VNode::D(c.d)), number, j);
    }

    /// The radius derivatives of the curve length of an ellipse in `DCM2_curve_length_row::write_derivative`
    /// (0x714c90, the decompiled lines 99 thru 141): the derivatives of the length L from `ends[0]` to `ends[1]`
    /// (`total_curve_length`, slot 83) by the major radius (the component 3) and by the minor radius (the component 4),
    /// as finite differences with the step of the linear resolution δ (manager globals +88). O(2^d) in the depth of
    /// the halves of the three lengths.
    ///
    /// 1. The radii r1 and r2 (slots 57 and 58 with `true`), then L0.
    /// 2. `then_offset_1((r1 + δ) − r1′)` (0x5bad50, with the radius r1′ read again), then L1, then
    ///    `then_offset_1(r1 − r1″)` with the radius r1″ read again.
    /// 3. The same with `then_offset_2` and the minor radius: L2.
    /// 4. The results (L1 − L0)/δ and (L2 − L0)/δ.
    ///
    /// The offsets change the transform of the apply state of the ellipse. The two steps back do not always give the
    /// bits of the old offsets, and the original keeps the result, as the port does.
    ///
    /// `gdb` measured the `feat` seed 3215: δ = 0x3eb0c6f7a0b5ed8d, and for example L0 = 0x4022b85f65b63385, L1 =
    /// 0x4022b85fd519bf29, and L2 = 0x4022b85fb0d9b5b6.
    ///
    /// # Panics
    ///
    /// If a length fails: the original then reads a local that it did not write.
    pub fn ellipse_length_radius_derivatives(&mut self, d: Id<DNode>, g: Id<GNode>, ends: [f64; 2]) -> [f64; 2] {
        let step = self.globals.resolutions.linear;
        let length = |s: &Self| {
            let (b, globals) = s.curve_length_curve(d);
            total_curve_length(&b, &globals, ends[0], ends[1]).expect(
                "a failed length in the radius derivatives of DCM2_curve_length_row::write_derivative (0x714c90) \
                 reads a local that the original did not write",
            )
        };
        let major = self.ellipse_major_radius(g, true);
        let minor = self.ellipse_minor_radius(g, true);
        let l0 = length(self);
        let up = major + step;
        let delta = up - self.ellipse_major_radius(g, true);
        self.then_offset_1(g, delta);
        let l1 = length(self);
        let delta = major - self.ellipse_major_radius(g, true);
        self.then_offset_1(g, delta);
        let up = minor + step;
        let delta = up - self.ellipse_minor_radius(g, true);
        self.then_offset_2(g, delta);
        let l2 = length(self);
        let delta = minor - self.ellipse_minor_radius(g, true);
        self.then_offset_2(g, delta);
        [(l1 - l0) / step, (l2 - l0) / step]
    }

    /// `DCM2_curve_length_row::update_variables(v)` (slot 352, 0x6d0b40) of the row `index` of `s`. O(1).
    ///
    /// Slot 69 of the curve gives the limits. A numeric parameter that is not fixed (+52 is 0) and not locked adds
    /// `v[c] / S` of its column c. With limits: a parameter fixed during the solve (2) takes the lower limit for +92 = 1
    /// and the upper limit for 2, and a value outside the limits takes the limit. The first end of the dimension data
    /// gets the value of the first parameter, then the second parameter changes in the same way (with no limits,
    /// only the step), and the second end gets its value.
    ///
    /// # Panics
    ///
    /// For the panics of the limits of the curve.
    pub fn curve_length_update_variables(&mut self, s: &mut Subdiagram, index: usize, v: &[f64]) {
        let Some(mut c) = s.rows[index].curve_length.as_deref().copied() else {
            return;
        };
        let g = self.d_ends(c.d)[0];
        let scale = Self::numeric_record(s, g).map_or(1.0, |r| r.parameter_scale);
        let limits = curve_limits(&self.bond_geometry(g));
        for (i, p) in c.parameters.iter_mut().enumerate() {
            let n = &mut p.numeric;
            if !n.fixed_or_fixed_during_solve()
                && !n.locked
                && let Ok(column) = usize::try_from(n.column)
            {
                n.value += v[column] / scale;
            }
            if limits.limited {
                if n.fixed == PARAMETER_FIXED_DURING_SOLVE {
                    match n.limit {
                        1 => n.value = limits.lo,
                        2 => n.value = limits.hi,
                        _ => {}
                    }
                }
                if n.value > limits.hi {
                    n.value = limits.hi;
                } else if limits.lo > n.value {
                    n.value = limits.lo;
                }
            }
            let value = n.value;
            self.dim_end_set_help_parameter(c.d, i, value);
        }
        if let Some(row) = s.rows[index].curve_length.as_deref_mut() {
            *row = c;
        }
    }

    /// `DCM2_curve_length_row::correct_jiggle_sign(v)` (slot 376, 0x6d1060): `pcr_correct_step_value` of the two
    /// numeric parameters with the record of the curve. A parameter that is fixed or fixed during the solve does not
    /// change. Each other parameter takes the step of its column back if the step leaves the limits, or if it goes to
    /// a point of zero curvature (refer to [`Self::parameter_correct_jiggle_sign`]). O(1).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::parameter_correct_jiggle_sign`].
    pub fn curve_length_correct_jiggle_sign(&self, s: &Subdiagram, row: &CurveLengthRow, v: &mut [f64]) {
        for p in &row.parameters {
            if p.numeric.fixed_or_fixed_during_solve() {
                continue;
            }
            self.parameter_correct_jiggle_sign(s, p, v);
        }
    }

    /// `DCM2_curve_length_row::variables_at_compute_success()` (slot 392, 0x6d3500): each numeric parameter with a
    /// column gives its value to its end of the dimension data (`set_help_parameter`). O(1).
    pub fn curve_length_variables_at_compute_success(&mut self, row: &CurveLengthRow) {
        for (i, p) in row.parameters.iter().enumerate() {
            if p.numeric.column != -1 {
                self.dim_end_set_help_parameter(row.d, i, p.numeric.value);
            }
        }
    }

    /// `DCM2_curve_length_row::reset_variables()` (slot 400, 0x6d1d60): the end of each numeric parameter with a
    /// column gets `DCM2_dimension_data::reset_transform(end, true)` (0x387160): a help object that is not locked
    /// (+28 and +32 are not 1) gets `reset_transform(true)`. O(1).
    pub fn curve_length_reset_variables(&mut self, row: &CurveLengthRow) {
        let state = self.globals.apply_state;
        let undone = self.globals.prepare_undone;
        for (i, p) in row.parameters.iter().enumerate() {
            if p.numeric.column == -1 {
                continue;
            }
            if let Some(end) = self.d_nodes[row.d].data.parameters[i].as_mut()
                && end.help.dword_28 != 1
                && end.help.dword_32 != 1
            {
                end.help.reset_transform(state, true, undone);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_rule_integrates_a_polynomial_and_refuses_a_reversed_range() {
        // The rule of the order 6 is exact for a polynomial of the degree 11 or less.
        let mut f = |t: f64| 3.0 * t * t;
        let value = gl_calculate(GL_ORDER, 1.0e-12, 0.0, 2.0, &mut f).expect("a range");
        assert!((value - 8.0).abs() < 1.0e-13);
        assert_eq!(gl_calculate(GL_ORDER, 1.0e-12, 1.0, 1.0, &mut f), Some(0.0));
        assert_eq!(gl_calculate(GL_ORDER, 1.0e-12, 2.0, 1.0, &mut f), None);
    }

    #[test]
    fn the_halves_end_when_they_agree_with_the_whole() {
        let mut f = |_: f64| 2.0;
        let whole = gl_calculate(GL_ORDER, 1.0e-12, 0.0, 1.0, &mut f).expect("a range");
        let mut ok = true;
        let length = recursive_length(whole, (0.0, 1.0), (GL_ORDER, 1.0e-12), 1.0e-9, &mut f, &mut ok);
        assert!(ok);
        assert!((length - 2.0).abs() < 1.0e-14);
        // A failure before the start gives the whole.
        let mut failed = false;
        assert_eq!(
            recursive_length(5.0, (0.0, 1.0), (GL_ORDER, 1.0e-12), 1.0e-9, &mut f, &mut failed),
            5.0
        );
    }
}
