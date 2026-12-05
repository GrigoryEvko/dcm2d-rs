//! The curvature measures of a geometry: `DCM2_geometry::curvature` (0x773870), `DCM2_geometry::radius_of_curvature`
//! (0x773bc0), and `DCM2_geometry::curvature_derivatives` (0x775000). The equal derivatives (the types 20 and 36, and
//! their internal d nodes of the types 51 and 52) read them.

use crate::branch::{jbe, maxsd, minsd};
use crate::construct::bond::BondGlobals;
use crate::construct::geometry::BondGeometry;
use crate::construct::turning_bounds::parametric_accuracy;
use crate::model::help_parameter::{ParametricLimits, map_to_period};
use crate::model::kinds::GeometryKind;
use crate::system::equal_derivative::derivatives;

/// π/2 (the double at 0xb879b0) and 3π/2 (the double at 0xb8fa18): the parameters of the ellipse at the ends of its
/// minor axis.
const HALF_PI: f64 = core::f64::consts::FRAC_PI_2;
/// 3π/2 (the double at 0xb8fa18).
const THREE_HALF_PI: f64 = 4.712_388_980_384_69;

/// The parametric accuracy of an ellipse: slot 187 (`parametric_accuracy`) of the limits 0 thru 2π. O(1).
fn ellipse_accuracy(globals: &BondGlobals) -> f64 {
    ParametricLimits::ELLIPSE.accuracy(globals.epsilon)
}

/// `DCM2_geometry::curvature(t, true, side)` (0x773870). O(p²) in the degree of a spline.
///
/// With Lg the linear accuracy (g2 globals +88), the value 1/Lg is the curvature of a point:
///
/// - An ellipse (the type 3): t′ = `map_to_period(t, E, 2π, 0)`, (s, c) = `sincos(t′)`, a and b the radii (slots 57 and
///   58 with `true`), and w = (c·c)·(b·b) + (a·a)·(s·s). If w ≤ Lg·Lg (`jbe`), 1/Lg. Else, with h the parametric
///   accuracy (slot 187): if Lg > a, 0 if |t′ − π/2| > h and |t′ − 3π/2| > h, else 1/Lg. Else if Lg > b, 0 if |t′| > h
///   and |t′ − π| > h, else 1/Lg. Else a·b / (w·√w).
/// - A geometry whose `alias()` is 3: P′ and P″ of slot 61. With l = |P′|² and x = P′ × P″: if l ≤ Lg·Lg (`jbe`), 0
///   if |x| < Lg·Lg (`cmpltsd`), else 1/Lg. Else x / (l·√l).
/// - A circle (the types 2 and 12): 1/r if r > Lg (`jbe` to 1/Lg), with r the radius of slot 54 with `true`, else
///   1/Lg.
/// - A line: 0. Each other type: 1/Lg.
///
/// The test of the ellipse reads the type +24 of the geometry, which a `DCM2_copy_geometry` of an ellipse also has
/// (3), thus a copy takes the ellipse case too. The same test starts `radius_of_curvature` and
/// `curvature_derivatives`. Measured with `gdb` in the wide session of the seed 13930: `DCM2_equal_cur::compute_size`
/// (0x482e30) calls this function for a `DCM2_copy_geometry` with the type 3, and the result is the bits of the
/// ellipse case.
///
/// # Panics
///
/// For the panics of the evaluators of slot 61.
#[must_use]
pub fn curvature(b: &BondGeometry<'_>, t: f64, side: i32, globals: &BondGlobals) -> f64 {
    let (ctx, lg) = (&globals.view, globals.accuracy);
    let inverse = 1.0 / lg;
    if b.kind == GeometryKind::ELLIPSE {
        let t = map_to_period(t, globals.epsilon, core::f64::consts::TAU, 0.0);
        let (s, c) = d3u::maths::sincos(t);
        let a = b.ellipse_major_radius(ctx, true);
        let r = b.ellipse_minor_radius(ctx, true);
        let w = (c * c) * (r * r) + (a * a) * (s * s);
        if jbe(w, lg * lg) {
            return inverse;
        }
        if lg > a {
            let h = ellipse_accuracy(globals);
            return if (t - HALF_PI).abs() > h && (t - THREE_HALF_PI).abs() > h {
                0.0
            } else {
                inverse
            };
        }
        if lg > r {
            let h = ellipse_accuracy(globals);
            return if t.abs() > h && (t - core::f64::consts::PI).abs() > h {
                0.0
            } else {
                inverse
            };
        }
        return (a * r) / (w * d3u::maths::sqrt(w));
    }
    if b.alias() == GeometryKind::ELLIPSE {
        let (d1, d2) = derivatives(b, ctx, t, side, lg);
        let l = d1.length_squared();
        if jbe(l, lg * lg) {
            return if d1.cross(d2).abs() < lg * lg { 0.0 } else { inverse };
        }
        return d1.cross(d2) / (l * d3u::maths::sqrt(l));
    }
    match b.kind {
        GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE => {
            let r = b.radius(ctx);
            if jbe(r, lg) { inverse } else { 1.0 / r }
        }
        GeometryKind::LINE => 0.0,
        _ => inverse,
    }
}

/// The ellipse branch of `radius_of_curvature` (0x773bc0, 0x773dde thru 0x774133) with a·b ≤ Lg·Lg (`comisd` with
/// `ja`, thus also a NaN a·b), for the parameter t′ in [0, 2π), the radii a and b, and the radius `line` of a line.
/// O(1).
///
/// With p the parametric accuracy (slot 187, [`parametric_accuracy`]), and each test `p > |x|` a `comisd` with
/// `jbe` (false for a NaN):
///
/// - a > Lg: Lg if p > |t′| or p > |t′ − π|, else `line`.
/// - a ≤ Lg (or a NaN a): Lg if b ≤ Lg (or a NaN b). Else Lg if p > |t′ − π/2| or p > |t′ − 3π/2|, else `line`.
fn small_ellipse_radius(b: &BondGeometry<'_>, t: f64, a: f64, r: f64, line: f64, globals: &BondGlobals) -> f64 {
    use core::f64::consts::{FRAC_PI_2, PI};
    let lg = globals.accuracy;
    let near = |p: f64, x: f64| !jbe(p, (t - x).abs());
    if !jbe(a, lg) {
        let p = parametric_accuracy(b, globals);
        return if near(p, 0.0) || near(p, PI) { lg } else { line };
    }
    if jbe(r, lg) {
        return lg;
    }
    let p = parametric_accuracy(b, globals);
    if near(p, FRAC_PI_2) || near(p, 3.0 * FRAC_PI_2) {
        lg
    } else {
        line
    }
}

/// `DCM2_geometry::radius_of_curvature(t, true, side)` (0x773bc0). O(p²) in the degree of a spline.
///
/// - An ellipse (the type 3): t′, a, and b as in [`curvature`]. If a·b > Lg·Lg, the result is w·√w / (a·b) with w =
///   (b·b)·(c·c) + (a·a)·(s·s) and (s, c) = `sincos(t′)`. Else, with p the parametric accuracy (slot 187): for
///   a > Lg, Lg if p > |t′| or p > |t′ − π|; for a ≤ Lg, Lg if b ≤ Lg, or if p > |t′ − π/2| or p > |t′ − 3π/2|;
///   each other case gives the radius of a line below.
/// - A geometry whose `alias()` is 3: P′ and P″ of slot 61, l = |P′|², and x = P′ × P″. If |x| > Lg·Lg, the result is
///   l·√l / x. Else, if not Lg·Lg ≤ l (`jbe`, thus a NaN l goes on), the result is −Lg for x < 0 (`cmpltsd`) and Lg
///   else. Else (a regular point with a small curvature): with [lo, hi] and "limited" of slot 66, d =
///   `maxsd((hi − lo)·A, (1/√l)·L)`, t₁ = t − d and t₂ = t + d, limited by `maxsd(lo, t₁)` and `minsd(hi, t₂)`. If
///   1 − n₁ · n₂ > A (`comisd` with `jbe`) for the unit tangents n₁ and n₂ (`D3U_vec2::normalised` of P′ at t₁ and
///   t₂), the result is ±Lg as above (Lg for a NaN x), else the radius of a line below.
/// - A circle (the types 2 and 12): `maxsd(Lg, r)` with r the radius of slot 54 with `true`.
/// - A line: (L/A)·(L/A) / (8·Lg) + 0.5·Lg, with L and A the linear and the angular resolutions. Each other type: 0.
///
/// # Panics
///
/// For a regular point with a small curvature on a parametric geometry that is not a spline (slot 66): task B.3.
/// Also for the panics of the evaluators of slot 61.
#[must_use]
pub fn radius_of_curvature(b: &BondGeometry<'_>, t: f64, side: i32, globals: &BondGlobals) -> f64 {
    let (ctx, lg) = (&globals.view, globals.accuracy);
    let ratio = globals.linear / globals.angular;
    let line = (ratio * ratio) / (8.0 * lg) + lg * 0.5;
    if b.kind == GeometryKind::ELLIPSE {
        let t = map_to_period(t, globals.epsilon, core::f64::consts::TAU, 0.0);
        let a = b.ellipse_major_radius(ctx, true);
        let r = b.ellipse_minor_radius(ctx, true);
        let ab = a * r;
        if jbe(ab, lg * lg) {
            return small_ellipse_radius(b, t, a, r, line, globals);
        }
        let (s, c) = d3u::maths::sincos(t);
        let w = (r * r) * (c * c) + (a * a) * (s * s);
        return (w * d3u::maths::sqrt(w)) / ab;
    }
    if b.alias() == GeometryKind::ELLIPSE {
        let (d1, d2) = derivatives(b, ctx, t, side, lg);
        let x = d1.cross(d2);
        let l = d1.length_squared();
        if x.abs() > lg * lg {
            return (l * d3u::maths::sqrt(l)) / x;
        }
        if !jbe(lg * lg, l) {
            return if x < 0.0 { -lg } else { lg };
        }
        // A small curvature on a regular point (0x773ef4 thru 0x7740a7): the unit tangents at two parameters around t
        // decide between a corner of radius ±Lg and the radius of a line.
        assert!(
            b.kind == GeometryKind::SPLINE,
            "slot 66 (parametric_limits) of the geometry type {} in DCM2_geometry::radius_of_curvature (0x773bc0) \
             comes with task B.3",
            b.kind.0
        );
        let limits = b.spline_limits();
        let root = d3u::maths::sqrt(l);
        let delta = maxsd((limits.hi - limits.lo) * globals.angular, 1.0 / root * globals.linear);
        let (mut below, mut above) = (t - delta, t + delta);
        if limits.limited {
            below = maxsd(limits.lo, below);
            above = minsd(limits.hi, above);
        }
        let n1 = derivatives(b, ctx, below, side, lg).0.normalised();
        let n2 = derivatives(b, ctx, above, side, lg).0.normalised();
        if jbe(1.0 - n1.dot(n2), globals.angular) {
            return line;
        }
        return if x < 0.0 { -lg } else { lg };
    }
    match b.kind {
        GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE => maxsd(lg, b.radius(ctx)),
        GeometryKind::LINE => line,
        _ => 0.0,
    }
}

/// `DCM2_geometry::curvature_derivative(&k′, t, true, side)` (0x7757e0), that is `curvature_derivatives(&k′, null, t,
/// true, side)` (0x775000). The result is the success and k′. O(p²) in the degree of a spline.
///
/// - An ellipse (the type 3): t′ = `map_to_period(t, E, 2π, 0)` with the limits of slot 66, and a and b the radii
///   (slots 57 and 58 with `true`). If not a > Lg and b ≤ Lg (`comisd` with `ja` and `jbe`), k′ = 0. Else, with
///   Lg ≤ a and Lg ≤ b: w = (c·c)·(b·b) + (s·s)·(a·a) with (s, c) = `sincos(t′)`, and k′ = ((b·b)·(b·a) −
///   (b·a)·(a·a))·sin(t′ + t′)·1.5 / (w·(w·w)) if √w > Lg, else 0. The result is `true`.
/// - A spline (`alias()` is 3, the type 5 is not in the mask 0x240010) with no extension: P′, P″, and P‴ of slot 61.
///   If |P′| > Lg (`ja`), with u = `normalised(P′)`: k′ = (P′ × P‴ − (u × P″)·((u · P″)·3)) / ((P′ · P′)·(P′ · P′)).
///   Else 0. The result is `true`.
/// - Each other geometry that is not in the mask 0x240010 and whose `alias()` is not 3 (a point, a line, a circle):
///   k′ = 0 and `true`.
///
/// # Panics
///
/// For an ellipse with a radius less than Lg (`parametric_accuracy`, slot 187), for the types 4, 18, and 21 (the
/// difference of the curvatures), and for the other parametric geometries (task B.3). Also for the panics of the
/// evaluators.
#[must_use]
pub fn curvature_derivative(b: &BondGeometry<'_>, t: f64, side: i32, globals: &BondGlobals) -> (bool, f64) {
    let (ok, k, _) = curvature_derivatives(b, t, side, globals, false);
    (ok, k)
}

/// `DCM2_geometry::curvature_derivatives(&k′, &k″, t, true, side)` (0x775000) with the two outputs, or only k′ if
/// `second` is `false` (a null k″). The result is the success, k′ (refer to [`curvature_derivative`]), and k″, the
/// derivative of k′ by the arc length. O(p²) in the degree of a spline.
///
/// - An ellipse: k″ = `DCM2_ellipse_d2k_dldt(a, b, Lg, t′)` (0x7746b0, [`ellipse_d2k_dldt`]).
/// - A spline: k″ = `DCM2_parametric_d2k_dldt(t, true, side)` ([`parametric_d2k_dldt`]).
/// - Each other geometry that is not in the mask 0x240010 and whose `alias()` is not 3: k″ = 0.
///
/// # Panics
///
/// As [`curvature_derivative`], and for the panics of [`parametric_d2k_dldt`].
#[must_use]
pub fn curvature_derivatives(
    b: &BondGeometry<'_>,
    t: f64,
    side: i32,
    globals: &BondGlobals,
    second: bool,
) -> (bool, f64, f64) {
    let (ctx, lg) = (&globals.view, globals.accuracy);
    match b.kind {
        GeometryKind::ELLIPSE => {
            let limits = ParametricLimits::ELLIPSE;
            let t = map_to_period(t, globals.epsilon, limits.hi, limits.lo);
            let a = b.ellipse_major_radius(ctx, true);
            let r = b.ellipse_minor_radius(ctx, true);
            if jbe(a, lg) && jbe(r, lg) {
                return (true, 0.0, 0.0);
            }
            assert!(
                jbe(lg, a) && jbe(lg, r),
                "DCM2_geometry::curvature_derivatives (0x775000) of an ellipse with a radius less than Lg comes with \
                 task B.3"
            );
            let (s, c) = d3u::maths::sincos(t);
            let w = (c * c) * (r * r) + (s * s) * (a * a);
            let k = if d3u::maths::sqrt(w) > lg {
                ((r * r) * (r * a) - (r * a) * (a * a)) * d3u::maths::sin(t + t) * 1.5 / (w * (w * w))
            } else {
                0.0
            };
            let k2 = if second { ellipse_d2k_dldt(a, r, lg, t) } else { 0.0 };
            (true, k, k2)
        }
        GeometryKind::SPLINE => {
            let e = b.spline_evaluator(ctx, t, true, side);
            let third = b.spline_third_derivative(ctx, t, true, side);
            let k = if e.first.length() > lg {
                let u = e.first.normalised();
                let square = e.first.dot(e.first);
                let along = u.dot(e.second);
                (e.first.cross(third) - u.cross(e.second) * (along * 3.0)) / (square * square)
            } else {
                0.0
            };
            let k2 = if second {
                parametric_d2k_dldt(b, t, side, globals)
            } else {
                0.0
            };
            (true, k, k2)
        }
        kind if b.alias() != GeometryKind::ELLIPSE && !matches!(kind.0, 4 | 18 | 21) => (true, 0.0, 0.0),
        kind => panic!(
            "DCM2_geometry::curvature_derivatives (0x775000) of the geometry type {} comes with task B.3",
            kind.0
        ),
    }
}

/// `DCM2_ellipse_d2k_dldt(&a, &b, &Lg, &t)` (0x7746b0): the second derivative of the curvature of an ellipse by the
/// arc length at t. O(1).
///
/// With (s, c) = `sincos(t)` and w = (c·c)·(b·b) + (s·s)·(a·a): 0 if √w ≤ Lg (`jbe`). Else, with (s₂, c₂) =
/// `sincos(t + t)` and ab = a·b: ((((b·b)·ab − ab·(a·a))·3.0)/((w·w)·w))·(c₂ − ((((a·a) − (b·b))·3.0)·s₂)·s₂/(w + w)).
#[must_use]
pub fn ellipse_d2k_dldt(a: f64, b: f64, lg: f64, t: f64) -> f64 {
    let (a2, b2) = (a * a, b * b);
    let (s, c) = d3u::maths::sincos(t);
    let w = (c * c) * b2 + (s * s) * a2;
    if jbe(d3u::maths::sqrt(w), lg) {
        return 0.0;
    }
    let ab = a * b;
    let (s2, c2) = d3u::maths::sincos(t + t);
    let first = (b2 * ab - ab * a2) * 3.0 / ((w * w) * w);
    let second = (a2 - b2) * 3.0 * s2 * s2 / (w + w);
    first * (c2 - second)
}

/// `DCM2_parametric_d2k_dldt(g, t, true, side)` of a spline: the second derivative of the curvature by the arc length
/// at t. O(p²) in the degree of the spline.
///
/// P′, P″, and P‴ of slot 61 and l = |P′|. If Lg > l (`ja`), the result is 0. Else, with P⁗ the fourth derivative of
/// slot 64 (`parametric_4th_derivative`, 0x5de090), q = (P′ · P′)·(P′ · P′), u = `normalised(P′)`, α = u · P″, and β =
/// u × P″: ((P′ × P⁗ + P″ × P‴)/q) − (P′ · P‴ + (α·α + P″ · P″))·((3.0/(l·q))·β) − ((7.0/q)·α)·(u × P‴) +
/// (((21.0/(l·q))·α)·α)·β.
///
/// # Panics
///
/// For a spline of an order more than 4 (the fourth derivative of `DCM2_bs2_curve::evaluate`, task C.1fi), and for
/// the panics of the evaluators.
#[must_use]
pub fn parametric_d2k_dldt(b: &BondGeometry<'_>, t: f64, side: i32, globals: &BondGlobals) -> f64 {
    let ctx = &globals.view;
    let e = b.spline_evaluator(ctx, t, true, side);
    let p3 = b.spline_third_derivative(ctx, t, true, side);
    let (p1, p2) = (e.first, e.second);
    let l = p1.length();
    if globals.accuracy > l {
        return 0.0;
    }
    assert!(
        b.spline_curve().curve.degree < 4,
        "DCM2_spline::parametric_4th_derivative (0x5de090) of a spline of an order more than 4 comes with task C.1fi"
    );
    // The order of the spline is 4 or less, thus the fourth derivative is (0, 0).
    let p4 = d3u::geom::Vec2::new(0.0, 0.0);
    let dot = p1.dot(p1);
    let q = dot * dot;
    let base = (p1.cross(p4) + p2.cross(p3)) / q;
    let u = p1.normalised();
    let alpha = u.dot(p2);
    let beta = u.cross(p2);
    let along = p1.dot(p3);
    let sum = along + (alpha * alpha + p2.dot(p2));
    base - sum * (3.0 / (l * q) * beta) - 7.0 / q * alpha * u.cross(p3) + 21.0 / (l * q) * alpha * alpha * beta
}
