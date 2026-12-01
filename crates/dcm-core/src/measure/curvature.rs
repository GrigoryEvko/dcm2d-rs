//! The curvature measures of a geometry: `DCM2_geometry::curvature` (0x773870), `DCM2_geometry::radius_of_curvature`
//! (0x773bc0), and `DCM2_geometry::curvature_derivatives` (0x775000). The equal derivatives (the types 20 and 36, and
//! their internal d nodes of the types 51 and 52) read them.

use crate::branch::{jbe, maxsd};
use crate::construct::bond::BondGlobals;
use crate::construct::geometry::BondGeometry;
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
/// # Panics
///
/// For the panics of the evaluators of slot 61.
#[must_use]
pub fn curvature(b: &BondGeometry<'_>, t: f64, side: i32, globals: &BondGlobals) -> f64 {
    let (ctx, lg) = (&globals.view, globals.accuracy);
    let inverse = 1.0 / lg;
    if b.kind == GeometryKind::ELLIPSE && !b.copy {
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

/// `DCM2_geometry::radius_of_curvature(t, true, side)` (0x773bc0). O(p²) in the degree of a spline.
///
/// - An ellipse (the type 3): t′, a, and b as in [`curvature`]. If a·b > Lg·Lg, the result is w·√w / (a·b) with w =
///   (b·b)·(c·c) + (a·a)·(s·s) and (s, c) = `sincos(t′)`.
/// - A geometry whose `alias()` is 3: P′ and P″ of slot 61, l = |P′|², and x = P′ × P″. If |x| > Lg·Lg, the result is
///   l·√l / x. Else, if l < Lg·Lg, the result is −Lg for x < 0 (`cmpltsd`) and Lg else.
/// - A circle (the types 2 and 12): `maxsd(Lg, r)` with r the radius of slot 54 with `true`.
/// - A line: (L/A)·(L/A) / (8·Lg) + 0.5·Lg, with L and A the linear and the angular resolutions. Each other type: 0.
///
/// # Panics
///
/// For an ellipse with a·b ≤ Lg·Lg, for a parametric geometry with |x| ≤ Lg·Lg ≤ l (the test of the tangents at the
/// limits, slot 66): task B.3. Also for the panics of the evaluators of slot 61.
#[must_use]
pub fn radius_of_curvature(b: &BondGeometry<'_>, t: f64, side: i32, globals: &BondGlobals) -> f64 {
    let (ctx, lg) = (&globals.view, globals.accuracy);
    let ratio = globals.linear / globals.angular;
    let line = (ratio * ratio) / (8.0 * lg) + lg * 0.5;
    if b.kind == GeometryKind::ELLIPSE && !b.copy {
        let t = map_to_period(t, globals.epsilon, core::f64::consts::TAU, 0.0);
        let a = b.ellipse_major_radius(ctx, true);
        let r = b.ellipse_minor_radius(ctx, true);
        let ab = a * r;
        assert!(
            ab > lg * lg || ab.is_nan(),
            "DCM2_geometry::radius_of_curvature (0x773bc0) of an ellipse with a·b ≤ Lg·Lg comes with task B.3"
        );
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
        assert!(
            lg * lg > l || l.is_nan(),
            "DCM2_geometry::radius_of_curvature (0x773bc0) with a small curvature on a regular point comes with task \
             B.3"
        );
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
    let (ctx, lg) = (&globals.view, globals.accuracy);
    match b.kind {
        GeometryKind::ELLIPSE if !b.copy => {
            let limits = ParametricLimits::ELLIPSE;
            let t = map_to_period(t, globals.epsilon, limits.hi, limits.lo);
            let a = b.ellipse_major_radius(ctx, true);
            let r = b.ellipse_minor_radius(ctx, true);
            if jbe(a, lg) && jbe(r, lg) {
                return (true, 0.0);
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
            (true, k)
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
            (true, k)
        }
        kind if b.alias() != GeometryKind::ELLIPSE && !matches!(kind.0, 4 | 18 | 21) => (true, 0.0),
        kind => panic!(
            "DCM2_geometry::curvature_derivatives (0x775000) of the geometry type {} comes with task B.3",
            kind.0
        ),
    }
}
