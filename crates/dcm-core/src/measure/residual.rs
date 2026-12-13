//! The residual of a constraint row for points, lines, and circles (notes sections 37, 40, 42, and 101).
//!
//! A row component has the residual `r = m − t`. The measure `m` comes from [`dm_residual`], and the target
//! `t` comes from [`dm_effective_value`] or from one of the other sources of [`RowTarget`]. An angle row wraps
//! `r` into `[−π, π]` and multiplies it by the angle scale S/(2π) of the subdiagram.
//!
//! # The values of the geometry
//!
//! The functions take [`GeometryValue`] in the form that the measures of the original read:
//!
//! - A point gives its position, and a circle gives its centre: `value(true)` (slot 169).
//! - A line gives `line_base_point(true)` (slot 51) as `point`, and the transformed, normalised direction
//!   `line_direction(true, true)` (slot 52) as `direction`. The caller normalises the direction of the
//!   application before the call. The other functions of `crate::measure` also use a normalised direction.
//! - A circle gives `circle_radius(true)` (slot 54) as `radius`. A circle and a fixed-radius circle give the
//!   same results here.
//!
//! The functions do not read the help points, the curves, or the snap and the FA special cases of the original.
//! The caller gives the measures of those cases.

use core::f64::consts::{FRAC_PI_2, PI, TAU};

use d3u::geom::Vec2;
use d3u::maths;

use crate::branch;
use crate::measure::roots::CircleRoot;
use crate::model::dimension::DimensionData;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::ConstraintKind;

/// The types that have no value, as the bits of the mask 0x81000781004 (notes section 40): CONCENTRIC (2),
/// EQUAL_RADIUS (12), the types 19 to 22, 36, and DIRECTED_DISTANCE (43).
const NO_VALUE_TYPES: u64 = 0x810_0078_1004;

pub use crate::model::dimension::flags::NEGATE_POINT_DISTANCE;

/// The start value of the measure of an r node (`DCM2_r_node::residual`, 0x93ff90).
const R_NODE_START: f64 = -1_000_000.0;

/// The geometry type at offset 24 of a value: 0 for a point, 1 for a line, 2 for a circle, and 3 for an ellipse.
///
/// A fixed-radius circle has the type 12 in the original. Each function of this module gives the same result
/// for the types 2 and 12. An ellipse has no radius capability (the mask 0x404 at +28), thus [`radius`] gives
/// `None` for it.
pub(crate) const fn geometry_type(g: &GeometryValue) -> i32 {
    match g {
        GeometryValue::Point { .. } => 0,
        GeometryValue::Line { .. } => 1,
        GeometryValue::Circle { .. } => 2,
        GeometryValue::Ellipse { .. } => 3,
        GeometryValue::Pattern { .. } | GeometryValue::Pattern2d { .. } => {
            panic!("the residual of a pattern geometry comes with task B.4")
        }
        GeometryValue::Spline => panic!("the residual of a spline comes with task B.3"),
        GeometryValue::Conic => panic!("the residual of a conic comes with task C.1et"),
        GeometryValue::Parametric => panic!("the residual of a parametric curve comes with task CB.P"),
        GeometryValue::RelativeTransform { .. } => panic!("the residual of a relative transform comes with task B.4"),
    }
}

/// The geometry type +24 of a spline.
const SPLINE_TYPE: i32 = 5;

/// The geometry type +24 that `DCM2_dm_effective_value` (0x38b0f0) reads: [`geometry_type`], 5 for a spline, 4 for a
/// parametric curve of the application, and 6 for a conic.
///
/// `gdb` measured the two calls with a spline in the third `re_evaluate` of `x2_comsol_spline` (step 168, from
/// `load_into_bond` of a COINCIDENT of a point and a spline): the types 0 and 5, the root 0, and the target 0.
const fn effective_value_type(g: &GeometryValue) -> i32 {
    match g {
        GeometryValue::Spline => SPLINE_TYPE,
        // A parametric curve has the type 4 and no radius capability (the type bit 0x10 has no bit of 0x404).
        GeometryValue::Parametric => 4,
        // A conic has the type 6 and no radius capability (the type bit 0x40 has no bit of 0x404).
        GeometryValue::Conic => 6,
        _ => geometry_type(g),
    }
}

/// The position of a point or the centre of a circle (slot 169), or `None` for a line.
///
/// # Panics
///
/// For an ellipse: the callers (the measures of [`dm_measured_value`] and the derivatives of a centre) do not have
/// the ellipse cases of the original. [`dm_residual_with_curve`] has its own ellipse cases.
pub(crate) const fn centre(g: &GeometryValue) -> Option<Vec2> {
    match *g {
        GeometryValue::Point { position } => Some(position),
        GeometryValue::Circle { centre, .. } => Some(centre),
        GeometryValue::Line { .. } => None,
        GeometryValue::Pattern { .. } | GeometryValue::Pattern2d { .. } => {
            panic!("the residual of a pattern geometry comes with task B.4")
        }
        GeometryValue::Ellipse { .. } => {
            panic!(
                "a measure of a centre (slot 169) with an ellipse in dm_measured_value or the derivatives comes with task B.3"
            )
        }
        GeometryValue::Spline => panic!("the residual of a spline comes with task B.3"),
        GeometryValue::Conic => panic!("the residual of a conic comes with task C.1et"),
        GeometryValue::Parametric => panic!("the residual of a parametric curve comes with task CB.P"),
        GeometryValue::RelativeTransform { .. } => panic!("the residual of a relative transform comes with task B.4"),
    }
}

/// The position of a geometry: slot 169, `value(true)` (`DCM2_geometry::value`, 0x5b0f50). A point gives its
/// position, a circle its centre, and a line its base point (`line_base_point`, 0x5b7960). An ellipse gives its centre
/// (`DCM2_ellipse::value`, 0x43eb00, which calls `ellipse_centre(true)`, slot 55).
#[must_use]
pub(crate) const fn position(g: &GeometryValue) -> Vec2 {
    match *g {
        GeometryValue::Point { position } => position,
        GeometryValue::Circle { centre, .. } | GeometryValue::Ellipse { centre, .. } => centre,
        GeometryValue::Line { point, .. } => point,
        GeometryValue::Pattern { .. } | GeometryValue::Pattern2d { .. } => {
            panic!("the residual of a pattern geometry comes with task B.4")
        }
        GeometryValue::Spline => panic!("the position (slot 169) of a spline comes with task B.3"),
        GeometryValue::Conic => panic!("the position (slot 169) of a conic in a measure comes with task C.1et"),
        GeometryValue::Parametric => {
            panic!("the position (slot 169) of a parametric curve in a measure comes with task CB.P")
        }
        GeometryValue::RelativeTransform { .. } => {
            panic!("the position (slot 169) of a relative transform comes with task B.4")
        }
    }
}

/// The radius of a circle (slot 54), or `None` for a geometry with no radius capability.
///
/// The original tests the capability bits at +28 with the mask 0x404, which holds the types 2 and 12 (notes
/// section 38). Thus a fixed-radius circle also gives its radius.
pub(crate) const fn radius(g: &GeometryValue) -> Option<f64> {
    match *g {
        GeometryValue::Circle { radius, .. } => Some(radius),
        _ => None,
    }
}

/// The result of `minsd x, y`: `x` if `x < y`, and `y` if not. A NaN in `x` or `y` gives `y`.
fn minsd(x: f64, y: f64) -> f64 {
    if x < y { x } else { y }
}

/// Return the effective type of a constraint: `DCM2_dm_effective_type` (0x38b0c0, and 0x38b090 for a dimension
/// base).
///
/// PARALLEL (4) and PERPENDICULAR (5) give ANGLE (1). COINCIDENT (6), TANGENT (7), and NORMAL (18) give
/// DISTANCE (0). All other types do not change.
#[must_use]
pub const fn effective_type(kind: ConstraintKind) -> ConstraintKind {
    match kind.0 {
        4 | 5 => ConstraintKind::ANGLE,
        6 | 7 | 18 => ConstraintKind::DISTANCE,
        _ => kind,
    }
}

/// The result of [`dm_effective_value`]: the type, the target, and the `bool` return value.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct EffectiveValue {
    /// The type that the function writes through its first argument
    pub kind: ConstraintKind,
    /// The target t
    pub value: f64,
    /// The return value. It is `false` only if a minimum-distance root is not near one of `|v| ± r1 ± r2`.
    pub valid: bool,
}

/// Return the target of a constraint: `DCM2_dm_effective_value(type *et, double *t, int ρ, g1, g2, data)`
/// (0x38b0f0).
///
/// `root` is the circle root of the d node (+244), and `linear` is the linear resolution of the manager globals
/// of g1 (+88). The steps, in sequence:
///
/// 1. The types of `NO_VALUE_TYPES` give `t = 0`.
/// 2. PARALLEL gives 0 for an odd root and π for an even root. PERPENDICULAR and NORMAL give −π/2 if the root,
///    as an unsigned number, is more than 2, and +π/2 if not.
/// 3. All other types start with `t = v`, the value of the data. Two points with [`NEGATE_POINT_DISTANCE`] give
///    `t = −v`. ANGLE, CURVE_LENGTH, a root of 0, a point or a line with a point or a line: no other change.
/// 4. In the other cases, with the radii r1 and r2 (0 for a geometry with no radius) and the signs of the root:
///    `t = ((v − s1·r1) + s2·r2)·s3`.
/// 5. For a minimum-distance root, the result is valid only if `|m3 − v| <= L` or one value is NaN, with m3 the
///    smallest of `|(r1 + a) − r2|`, `|r2 + (r1 + a)|`, `|r2 + (a − r1)|`, and `|(a − r1) − r2|` (`a = |t|`).
///    The decompiled text shows `(r2 + a) − r1` for the third value. The machine code (0x38b300) computes
///    `r2 + (a − r1)`.
///
/// A spline has the type 5 (`effective_value_type`) and no radius capability (no type bit of 0x404), thus its radius
/// in step 4 is 0.
///
/// # Panics
///
/// For the geometries that `geometry_type` does not give.
#[must_use]
pub fn dm_effective_value(
    data: &DimensionData,
    root: CircleRoot,
    g1: &GeometryValue,
    g2: &GeometryValue,
    linear: f64,
) -> EffectiveValue {
    let kind = data.kind;
    let done = |value: f64| EffectiveValue {
        kind,
        value,
        valid: true,
    };
    // An unsigned compare with 43: a negative type is out of the mask.
    if let Some(t) = u32::try_from(kind.0).ok().filter(|&t| t <= 43) {
        if (NO_VALUE_TYPES >> t) & 1 != 0 {
            return done(0.0);
        }
        if t == 4 {
            return done(if root.0 & 1 != 0 { 0.0 } else { PI });
        }
    }
    if kind.0 == 18 || kind.0 == 5 {
        // `ja` on the root: an unsigned compare.
        return done(if root.0 as u32 > 2 { -FRAC_PI_2 } else { FRAC_PI_2 });
    }
    let mut v = data.value();
    let (p1, p2) = (effective_value_type(g1), effective_value_type(g2));
    let no_radius_rule = kind == ConstraintKind::ANGLE || kind == ConstraintKind::CURVE_LENGTH || root.0 == 0;
    if p1 == 0 {
        if p2 == 0 && data.flags & NEGATE_POINT_DISTANCE != 0 {
            v = -v;
        }
        if no_radius_rule || p2 <= 1 {
            return done(v);
        }
    } else if no_radius_rule || (p1 == 1 && p2 <= 1) {
        return done(v);
    }
    let r1 = radius(g1).unwrap_or(0.0);
    let r2 = radius(g2).unwrap_or(0.0);
    let [s1, s2, s3] = root.signs();
    let t = ((v - f64::from(s1) * r1) + f64::from(s2) * r2) * f64::from(s3);
    if !root.is_minimum_distance() {
        return done(t);
    }
    let a = t.abs();
    let m1 = minsd(((r1 + a) - r2).abs(), (r2 + (r1 + a)).abs());
    let m2 = minsd((r2 + (a - r1)).abs(), m1);
    let m3 = minsd(((a - r1) - r2).abs(), m2);
    EffectiveValue {
        kind,
        value: t,
        valid: branch::jbe((m3 - v).abs(), linear),
    }
}

/// Return the target of a d node: `DCM2_d_node::effective_value` (slot 156, 0x403810).
///
/// The base class calls [`dm_effective_value`] with the root at +244, and then writes the effective type of
/// slot 155 ([`effective_type`] in the base class). A d node with a helper object at +288 uses slot 12 of the
/// helper. The caller handles that case.
#[must_use]
pub fn d_node_effective_value(
    data: &DimensionData,
    root: CircleRoot,
    g1: &GeometryValue,
    g2: &GeometryValue,
    linear: f64,
) -> EffectiveValue {
    let value = dm_effective_value(data, root, g1, g2, linear);
    EffectiveValue {
        kind: effective_type(data.kind),
        ..value
    }
}

/// Return the distance `m` from the centre of a circle as a distance from the circle:
/// `DCM2_dm_distance_to_circle(circle, root, first, m, v)` (0x38d390). O(1).
///
/// With r the radius of the circle (slot 54 with `true`) and (s1, s2, s3) the signs of `root`, a circle as the
/// first end gives `(r·s1 + m·s3) − s2·v`, and a circle as the second end gives `s1·v + (s3·m − r·s2)`. The
/// sums are in the order of the machine code (0x38d413 and 0x38d486). The decompiled text shows
/// `(s1·v + s3·m) − r·s2` for the second end.
#[must_use]
pub fn dm_distance_to_circle(radius: f64, root: CircleRoot, first: bool, m: f64, v: f64) -> f64 {
    let [s1, s2, s3] = root.signs().map(f64::from);
    if first {
        (radius * s1 + m * s3) - s2 * v
    } else {
        s1 * v + (s3 * m - radius * s2)
    }
}

/// Put an angle into `[0, 2π)`: `DCM2_mr_util::angle_in_range` (0x71f6a0).
///
/// The function gives `fmod(v, 2π)`, plus 2π if the result is less than 0. `fmod` has no rounding error.
#[must_use]
pub fn angle_in_range(v: f64) -> f64 {
    let r = maths::fmod(v, TAU);
    if r < 0.0 { r + TAU } else { r }
}

/// The angle from `d1` to `d2` in `[0, 2π)`, or 0.0 if the absolute values of the dot product and of the cross
/// product are less than `zero` (0x3d3473 to 0x3d34e2). A NaN goes to `atan2`.
fn angle_measure(d1: Vec2, d2: Vec2, zero: f64) -> f64 {
    let p = d1.dot(d2);
    let q = d1.cross(d2);
    if zero > q.abs() && zero > p.abs() {
        return 0.0;
    }
    let theta = maths::atan2(q, p);
    if 0.0 > theta { theta + TAU } else { theta }
}

/// Return the measure of one row component: `DCM2_derivatives::dm_residual(g1, g2, data, k)` (0x3d3320).
///
/// `kind` is the type of the data (+8), `root` is the root of the data (`root(1)`, +104), `k` is the component,
/// and `zero` is 10ε of the manager globals of g1 (+104). The cases, with `σ = −1` for the root 2:
///
/// | g1 | g2 | Type | Measure |
/// |---|---|---|---|
/// | circle | circle | COINCIDENT | k = 0: Δx, k = 1: Δy, k = 2: r1 − r2, other k: 0.0 |
/// | point or circle | point or circle | 2, 43, or COINCIDENT of two points | k = 0: Δx, other k: Δy |
/// | point or circle | point or circle | EQUAL_RADIUS | r1 − r2 |
/// | point or circle | point or circle | other types | the length of c1 − c2 |
/// | point or circle | line | each type | σ · ((c1 − q2) × d2) |
/// | line | point or circle | each type | σ · ((c2 − q1) × d1) |
/// | line | line | DISTANCE or COINCIDENT | (σ (q2 − q1)) × d1 |
/// | line | line | other types | the angle from d1 to d2 in `[0, 2π)` |
///
/// A point has no radius. If EQUAL_RADIUS reads the radius of a point, this port uses 0.0, but the original
/// calls slot 54 of the point.
///
/// A pair with an ellipse goes to [`dm_residual_with_curve`]. This function gives that function no help parameter, thus
/// an ellipse case that reads a help parameter stops.
#[must_use]
pub fn dm_residual(g1: &GeometryValue, g2: &GeometryValue, kind: ConstraintKind, root: i32, k: i32, zero: f64) -> f64 {
    dm_residual_with_curve(g1, g2, kind, root, k, zero, |first| {
        panic!(
            "the help parameter of the ellipse end {} of dm_residual (0x3d3320) needs the bond of the end",
            if first { 0 } else { 1 }
        )
    })
}

/// The point P(t) and the derivative P′(t) of a curve end at its help parameter t: the outputs P and P′ of slot 61
/// (`parametric_evaluator(t, &P, &P′, null, null, true, 2, false)`).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct CurvePoint {
    /// P(t)
    pub point: Vec2,
    /// P′(t)
    pub first: Vec2,
    /// The help parameter t
    pub parameter: f64,
}

/// Return the measure of one row component: `DCM2_derivatives::dm_residual(g1, g2, data, k)` (0x3d3320), with the
/// help parameter of an ellipse end.
///
/// The pairs with no ellipse give the measures of [`dm_residual`]. `curve(first)` gives the point of the ellipse end
/// at its help parameter: `first` is `true` for the end g1 (the dim end +32 of the data) and `false` for g2 (+40).
/// The original reads t with `DCM2_dim_end::dm_get_parameter(end, &t, curve, other, nr_info)` and then calls slot 61
/// of the curve. An ellipse has no discontinuity, thus the `DCM2_discontinuity_checker` path does not apply. Refer
/// to `ellipse_residual` for the cases.
#[must_use]
pub fn dm_residual_with_curve(
    g1: &GeometryValue,
    g2: &GeometryValue,
    kind: ConstraintKind,
    root: i32,
    k: i32,
    zero: f64,
    curve: impl FnOnce(bool) -> CurvePoint,
) -> f64 {
    let t = kind.0;
    if matches!(g1, GeometryValue::Ellipse { .. }) || matches!(g2, GeometryValue::Ellipse { .. }) {
        return ellipse_residual(g1, g2, t, root, k, zero, curve);
    }
    match (*g1, *g2) {
        (
            GeometryValue::Line {
                point: q1,
                direction: d1,
            },
            GeometryValue::Line {
                point: q2,
                direction: d2,
            },
        ) => {
            if t == 0 || t == 6 {
                let sigma = if root == 2 { -1.0 } else { 1.0 };
                ((q2 - q1) * sigma).cross(d1)
            } else {
                angle_measure(d1, d2, zero)
            }
        }
        (
            _,
            GeometryValue::Line {
                point: q2,
                direction: d2,
            },
        ) => {
            let c1 = centre(g1).unwrap_or_default();
            let m = (c1 - q2).cross(d2);
            if root == 2 { -m } else { m }
        }
        (
            GeometryValue::Line {
                point: q1,
                direction: d1,
            },
            _,
        ) => {
            let c2 = centre(g2).unwrap_or_default();
            let m = (c2 - q1).cross(d1);
            if root == 2 { -m } else { m }
        }
        _ => {
            let (c1, c2) = (centre(g1).unwrap_or_default(), centre(g2).unwrap_or_default());
            let (r1, r2) = (radius(g1).unwrap_or(0.0), radius(g2).unwrap_or(0.0));
            let d = c1 - c2;
            let (p1, p2) = (geometry_type(g1), geometry_type(g2));
            if p1 == 2 && p2 == 2 && t == 6 {
                return match k {
                    0 => d.x,
                    1 => d.y,
                    2 => r1 - r2,
                    _ => 0.0,
                };
            }
            if t == 43 || t == 2 || (t == 6 && p1 == p2) {
                if k != 0 { d.y } else { d.x }
            } else if t == 12 {
                r1 - r2
            } else {
                d.length()
            }
        }
    }
}

/// The types of the dispatch of `dm_residual` that a measure with an ellipse end reads as an angle: ANGLE (1),
/// PARALLEL (4), and PERPENDICULAR (5), the test `(unsigned)(t − 4) <= 1 || t == 1`.
const fn ellipse_angle_type(t: i32) -> bool {
    (t.wrapping_sub(4) as u32) <= 1 || t == 1
}

/// `direction(true, true)` (slot 172) of a line or an ellipse: the transformed, normalised direction of the value.
/// O(1).
///
/// # Panics
///
/// For a geometry that is not a line or an ellipse: the callers give only these two.
fn direction(g: &GeometryValue) -> Vec2 {
    match *g {
        GeometryValue::Line { direction, .. } | GeometryValue::Ellipse { direction, .. } => direction,
        _ => unreachable!("dm_residual (0x3d3320) reads slot 172 only of a line or an ellipse"),
    }
}

/// The ANGLE of `DCM2_dm_measured_value` (0x38aaa0, the decompiled lines 89 to 103) of the two directions `d1` and
/// `d2` of slot 172: `atan2(d1 × d2, d1 · d2)` in `[0, 2π)`, with no zero test. O(1).
#[must_use]
pub fn measured_angle(d1: Vec2, d2: Vec2) -> f64 {
    let theta = maths::atan2(d1.cross(d2), d1.dot(d2));
    if 0.0 > theta { theta + TAU } else { theta }
}

/// `direction(true, true)` (slot 172) of a line or an ellipse, and `None` for each other geometry. O(1).
const fn slot_172_direction(g: &GeometryValue) -> Option<Vec2> {
    match *g {
        GeometryValue::Line { direction, .. } | GeometryValue::Ellipse { direction, .. } => Some(direction),
        _ => None,
    }
}

/// The measure of `dm_residual` (0x3d3320) for a pair with an ellipse end (the type 3). O(1) plus `curve`.
///
/// `curve` gives the point of the ellipse end at its help parameter (refer to [`dm_residual_with_curve`]). The cases of
/// the switch on the type of g1 and on the type of g2:
///
/// | g1 | g2 | Type | Measure |
/// |---|---|---|---|
/// | point or circle | ellipse | CONCENTRIC (2) | k = 0: Δx, other k: Δy of the values of slot 169 (LABEL_75) |
/// | point or circle | ellipse | other types | σ·(c1 − P2) · n2 (LABEL_23), σ = −1 for the root 2 |
/// | ellipse | point or circle | CONCENTRIC (2) | as above (LABEL_76, then LABEL_75) |
/// | ellipse | point or circle | other types | σ·(c2 − P1) · n1 (LABEL_76) |
/// | ellipse | line | not an angle type | (σ′·(P1 − q2)) × d2 (LABEL_42), σ′ = −1 for the root 1 |
/// | line | ellipse | not an angle type | (σ′·(P2 − q1)) × d1 (LABEL_42) |
/// | ellipse | ellipse | CONCENTRIC (2) | as above (LABEL_75) |
/// | line or ellipse | line or ellipse | ANGLE, PARALLEL, PERPENDICULAR | the angle of the directions (LABEL_12) |
///
/// The value of slot 169 of an ellipse is its centre (`DCM2_ellipse::value`, 0x43eb00). n is the unit normal (T.y,
/// −T.x) of the tangent T = P′/|P′|: the division occurs only if |P′| is more than `zero` (10ε of the globals of g1).
///
/// The angle of a line and an ellipse, of an ellipse and a line, or of two ellipses reads `direction(true, true)` (slot
/// 172) of g1, then of g2: the direction of a line, and the direction of an ellipse (`DCM2_ellipse::direction`,
/// 0x43ed80, which is `ellipse_direction(true, true)`, slot 56). Then the angle is the angle of two lines
/// ([`angle_measure`], with the zero test of `zero`).
///
/// # Panics
///
/// For the cases that this port does not have: the type 78 (`DCM2_cc_gm_value`), the other types of two ellipses
/// (44, 45, COINCIDENT, and the distance of `DCM2_dm_get_parameters`), and a spline with an ellipse. Also for the
/// panics of `curve`.
fn ellipse_residual(
    g1: &GeometryValue,
    g2: &GeometryValue,
    t: i32,
    root: i32,
    k: i32,
    zero: f64,
    curve: impl FnOnce(bool) -> CurvePoint,
) -> f64 {
    let (p1, p2) = (geometry_type(g1), geometry_type(g2));
    let centres = || {
        let d = position(g1) - position(g2);
        if k != 0 { d.y } else { d.x }
    };
    let stop = |case: &str| -> ! {
        panic!(
            "dm_residual (0x3d3320) of the types {p1} and {p2} with the dimension type {t} ({case}) comes with task B.3"
        )
    };
    match (p1, p2) {
        (0 | 2, 3) | (3, 0 | 2) | (3, 3) if t == 2 => centres(),
        (0 | 2, 3) | (3, 0 | 2) if t == 78 => stop("DCM2_cc_gm_value"),
        (0 | 2, 3) => point_curve_residual(position(g1), curve(false), root, zero),
        (3, 0 | 2) => point_curve_residual(position(g2), curve(true), root, zero),
        (3, 1) | (1, 3) | (3, 3) if ellipse_angle_type(t) => angle_measure(direction(g1), direction(g2), zero),
        (3, 1) => line_curve_residual(*g2, curve(true), root),
        (1, 3) => line_curve_residual(*g1, curve(false), root),
        _ => stop("two curves"),
    }
}

/// The measure of a centre `c` and the point of a curve end (LABEL_23 and LABEL_76 of `dm_residual`, 0x3d3320).
///
/// With σ = +1, or −1 for the root 2 (`2 * (root != 2) − 1`), T = P′/|P′| if |P′| > `zero` (else T = P′), and n =
/// (T.y, −T.x): the measure is (σ·(c − P)) · n.
fn point_curve_residual(c: Vec2, at: CurvePoint, root: i32, zero: f64) -> f64 {
    let sigma = if root != 2 { 1.0 } else { -1.0 };
    let length = at.first.length();
    let tangent = if length > zero {
        Vec2::new(at.first.x / length, at.first.y / length)
    } else {
        at.first
    };
    let normal = Vec2::new(tangent.y, -tangent.x);
    ((c - at.point) * sigma).dot(normal)
}

/// The measure of a line and the point of a curve end (LABEL_42 of `dm_residual`, 0x3d3320): (σ′·(P − q)) × d, with
/// the base point q (slot 51) and the direction d (slot 52) of the line, and σ′ = +1, or −1 for the root 1
/// (`2 * (root != 1) − 1`).
fn line_curve_residual(line: GeometryValue, at: CurvePoint, root: i32) -> f64 {
    let GeometryValue::Line { point, direction } = line else {
        unreachable!("the caller gives a line")
    };
    let sigma = if root != 1 { 1.0 } else { -1.0 };
    ((at.point - point) * sigma).cross(direction)
}

/// Return the measure of the minimum row of a subdiagram: `DCM2_derivatives::dm_minimum_residual` (0x3ed5b0).
///
/// The measure is `(c1 − c2)·(c1 − c2)` with the positions of slot 169. For a line, slot 169 gives its base
/// point (the oracle measured this).
#[must_use]
pub fn dm_minimum_residual(g1: &GeometryValue, g2: &GeometryValue) -> f64 {
    let d = position(g1) - position(g2);
    d.dot(d)
}

/// Return the measured value of a dimension for the statuses: `DCM2_dm_measured_value(T, double *m, g1, g2)`
/// (0x38aaa0), for points, lines, and circles.
///
/// The original selects the case by the aliases (slot 3): a point and a circle have the alias 0, a line 1.
/// `angular` is the angular resolution of the manager globals of g1 (+96). For two lines, `d1` and `d2` are the
/// directions of slot 172, which for a line is the same as slot 52.
///
/// - Two centres: the length of `c1 − c2`. For two circles this is the centre distance, not the gap.
/// - A centre and a line: the absolute value of the signed distance.
/// - Two lines with ANGLE: the angle in `[0, 2π)`, with no zero test. [`dm_residual`] has a zero test.
/// - Two lines with a different type: `None` if `|d1 × d2| > A` (the original writes 0.0 and returns `false`).
///   If not, `|(q1 − q2) × d1|`.
/// - A line or an ellipse with a line or an ellipse, with ANGLE: the angle of the two directions of slot 172 (the
///   decompiled lines 89 to 103), as for two lines. The alias of an ellipse is 3, thus it takes neither the distance
///   cases of the aliases 0 and 1 nor the aliases 10, 16, and 17.
#[must_use]
pub fn dm_measured_value(kind: ConstraintKind, g1: &GeometryValue, g2: &GeometryValue, angular: f64) -> Option<f64> {
    if kind == ConstraintKind::ANGLE
        && let (Some(d1), Some(d2)) = (slot_172_direction(g1), slot_172_direction(g2))
    {
        return Some(measured_angle(d1, d2));
    }
    match (*g1, *g2) {
        (
            GeometryValue::Line {
                point: q1,
                direction: d1,
            },
            GeometryValue::Line {
                point: q2,
                direction: d2,
            },
        ) => {
            if kind == ConstraintKind::ANGLE {
                let theta = maths::atan2(d1.cross(d2), d1.dot(d2));
                return Some(if 0.0 > theta { theta + TAU } else { theta });
            }
            if d1.cross(d2).abs() > angular {
                return None;
            }
            Some((q1 - q2).cross(d1).abs())
        }
        (
            _,
            GeometryValue::Line {
                point: q2,
                direction: d2,
            },
        ) => Some((centre(g1).unwrap_or_default() - q2).cross(d2).abs()),
        (
            GeometryValue::Line {
                point: q1,
                direction: d1,
            },
            _,
        ) => Some((centre(g2).unwrap_or_default() - q1).cross(d1).abs()),
        _ => Some((centre(g1).unwrap_or_default() - centre(g2).unwrap_or_default()).length()),
    }
}

/// Return `true` if a dimension row uses the target of the node: `useT` of `write_residual` (0x719da0).
///
/// The row uses the node target if the circle root of the d node (+244) is a minimum-distance root, or if byte
/// +377 of the subdiagram is set. If not, the target is `data.value()` ([`RowTarget::DataValue`]), and the
/// measure is the help-point distance (`DCM2_dm_residual_distance`, 0x395e70, or `DCM2_dm_measured_distance`,
/// 0x38fa30), which the caller gives.
#[must_use]
pub const fn uses_node_target(root: CircleRoot, subdiagram_byte_377: bool) -> bool {
    root.is_minimum_distance() || subdiagram_byte_377
}

/// The source of the target of one component of a dimension row in `write_residual` (0x719da0).
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum RowTarget {
    /// The usual case: slot 156 of the d node ([`d_node_effective_value`]). The effective type ANGLE makes an
    /// angle row, and the target goes through [`angle_in_range`].
    Effective(EffectiveValue),
    /// DIRECTED_DISTANCE (43) with slot 82 set and byte +377 of the subdiagram clear: component k of
    /// `directed_vector(true)` (slot 157)
    DirectedVector(f64),
    /// A help-point root ([`uses_node_target`] is `false`): `data.value()`
    DataValue(f64),
    /// An internal equal distance: the result of [`equal_distance_target`]
    EqualDistance(f64),
    /// An internal equal angle: the size of the equal scalar (slot 273, then slot 377). The row is an angle row,
    /// but the target does not go through [`angle_in_range`].
    EqualAngle(f64),
}

impl RowTarget {
    /// Return the target and `true` for an angle row.
    ///
    /// For [`RowTarget::Effective`], the function applies [`effective_type`] to the kind. Thus the raw result of
    /// [`dm_effective_value`] for PARALLEL or PERPENDICULAR also makes an angle row.
    #[must_use]
    pub fn resolve(self) -> (f64, bool) {
        match self {
            Self::Effective(e) if effective_type(e.kind) == ConstraintKind::ANGLE => (angle_in_range(e.value), true),
            Self::Effective(e) => (e.value, false),
            Self::DirectedVector(t) | Self::DataValue(t) | Self::EqualDistance(t) => (t, false),
            Self::EqualAngle(t) => (t, true),
        }
    }
}

/// Return the target of an internal equal distance: the first part of `write_residual` (0x719da0).
///
/// `size` is the size of the equal scalar (slot 274, then slot 377). `negate` is bit 0 of byte 122 of the data
/// ([`NEGATE_POINT_DISTANCE`]) when `DCM2_dm_factorisable_chirality(g1, g2)` is `false`. `radii` is `Some((r1, r2))`
/// when the root is a minimum-distance root, g1 or g2 has a radius, and the g nodes are not concentric
/// (`DCM2_g_node::concentric`). A geometry with no radius gives 0.0 in the pair. Then the radius rule applies:
/// `t = ((t − s1·r1) + s2·r2)·s3`.
#[must_use]
pub fn equal_distance_target(size: f64, negate: bool, root: CircleRoot, radii: Option<(f64, f64)>) -> f64 {
    let t = if negate { -size } else { size };
    match radii {
        Some((r1, r2)) => {
            let [s1, s2, s3] = root.signs();
            ((t - f64::from(s1) * r1) + f64::from(s2) * r2) * f64::from(s3)
        }
        None => t,
    }
}

/// Return the measure of an internal equal distance with concentric g nodes: the block at `LABEL_11` of
/// `write_residual` (0x719da0).
///
/// - A circle and a point: `r1 · s1`.
/// - A point and a circle: `r2 · (−s2)`.
/// - Two circles: `circles` gives `DCM2_dm_measured_distance(ρ, g1, g2, true, data)` (0x38fa30), which this
///   module does not port.
/// - Other pairs: `measure`, the measure of [`dm_residual`] or of [`dm_minimum_residual`].
#[must_use]
pub fn equal_distance_concentric_measure(
    root: CircleRoot,
    g1: &GeometryValue,
    g2: &GeometryValue,
    measure: f64,
    circles: impl FnOnce() -> f64,
) -> f64 {
    let [s1, s2, _] = root.signs();
    match (radius(g1), radius(g2), geometry_type(g1), geometry_type(g2)) {
        (Some(_), Some(_), _, _) => circles(),
        (Some(r1), None, _, 0) => r1 * f64::from(s1),
        (None, Some(r2), 0, _) => r2 * f64::from(-s2),
        _ => measure,
    }
}

/// Wrap an angle residual into `[−π, π]` and multiply it by the angle scale: the end of `write_residual`.
///
/// The code subtracts 2π while `r > π`, and adds 2π while `r < −π`, with strict compares. A NaN stays NaN.
/// `angle_scale` is the double at +400 of the subdiagram, S/(2π). O(|r| / 2π).
#[must_use]
pub fn wrap_angle_residual(mut r: f64, angle_scale: f64) -> f64 {
    while r > PI {
        r -= TAU;
    }
    while -PI > r {
        r += TAU;
    }
    r * angle_scale
}

/// Return the residual of one component of a dimension row: `r = m − t` (`DCM2_dimension_row::write_residual`,
/// 0x719da0). For an angle row, the function also applies [`wrap_angle_residual`].
#[must_use]
pub fn row_residual(measure: f64, target: RowTarget, angle_scale: f64) -> f64 {
    let (t, angle) = target.resolve();
    let r = measure - t;
    if angle { wrap_angle_residual(r, angle_scale) } else { r }
}

/// Return the measure of an r node for a circle: `DCM2_dm_measured_radius(T, double *m, g)` (0x38a9a0).
///
/// RADIUS (3) gives the radius of a circle (slot 54). MAJOR_RADIUS (10) and MINOR_RADIUS (11) give the radii of an
/// ellipse (the slots 57 and 58 with `true`, the radii in the present view). The other types of the original (27, 35,
/// and the scale factor) need a pattern or a conic. This function gives `None` for them and for a point or a line.
#[must_use]
pub fn measured_radius(kind: ConstraintKind, g: &GeometryValue) -> Option<f64> {
    match (kind, g) {
        (ConstraintKind::RADIUS, _) => radius(g),
        (ConstraintKind::MAJOR_RADIUS, GeometryValue::Ellipse { major_radius, .. }) => Some(*major_radius),
        (ConstraintKind::MINOR_RADIUS, GeometryValue::Ellipse { minor_radius, .. }) => Some(*minor_radius),
        _ => None,
    }
}

/// Return `true` if an r node is an angle: `DCM2_r_node::an_angle` (0x93e9f0).
///
/// The types 34 (LOCK_DIRECTION) and 73 are angles, and the type 27 (PATTERN_VALUE) on a circular pattern (17).
#[must_use]
pub const fn r_node_an_angle(kind: ConstraintKind, circular_pattern: bool) -> bool {
    matches!(kind.0, 34 | 73) || (kind.0 == 27 && circular_pattern)
}

/// Return the residual of an r node: `DCM2_r_node::residual(DCM2_subdiagram *)` (0x93ff90).
///
/// - For the types 3, 10, 11, and 35, `measure` is the result of [`measured_radius`]. `None` gives the residual
///   0.0, as in the original.
/// - For the other types, `measure` is the measure of the type, and `None` keeps the start value −1000000.0.
/// - `target` is slot 158, `DCM2_r_node::effective_value` (0x93e070), which gives `data.value()`.
/// - `r = m − t`. An r node has no angle wrap. If `angle` ([`r_node_an_angle`]) is `true`, the function
///   multiplies the result by the angle scale S/(2π).
#[must_use]
pub fn r_node_residual(kind: ConstraintKind, measure: Option<f64>, target: f64, angle: bool, angle_scale: f64) -> f64 {
    let m = match (kind.0, measure) {
        (3 | 10 | 11 | 35, None) => return 0.0,
        (_, Some(m)) => m,
        (_, None) => R_NODE_START,
    };
    let r = m - target;
    if angle { r * angle_scale } else { r }
}

/// Return `true` for an angle d node: `DCM2_d_node::angle(bool)` (0x3fe120).
///
/// The types ANGLE (1), PARALLEL (4), PERPENDICULAR (5), and 63 are angles. With `flag`, the types 49 and 73 are
/// also angles.
#[must_use]
pub const fn d_node_angle(kind: ConstraintKind, flag: bool) -> bool {
    matches!(kind.0, 1 | 4 | 5 | 63) || (flag && matches!(kind.0, 49 | 73))
}

/// Return `true` if no active component has `|r| > tol`: `DCM2_matrix_row::solved` (0x6cf380).
///
/// `columns` holds the column index of each component. A negative index is not active. A NaN residual counts
/// as solved. An active index outside `residuals` counts as not solved. O(number of components).
#[must_use]
pub fn matrix_row_solved(residuals: &[f64], columns: &[i32], tol: f64) -> bool {
    columns
        .iter()
        .filter_map(|&c| usize::try_from(c).ok())
        .all(|c| residuals.get(c).is_some_and(|r| branch::jbe(r.abs(), tol)))
}

/// Return `true` if a dimension row is solved: `DCM2_dimension_row::solved(r, tol1, tol2)` (0x6cf3e0).
///
/// The test of [`matrix_row_solved`] uses `tol2` if `angle` is `true` (`DCM2_d_node::angle(false)`, slot 204),
/// and `tol1` if not.
#[must_use]
pub fn dimension_row_solved(residuals: &[f64], columns: &[i32], tol1: f64, tol2: f64, angle: bool) -> bool {
    matrix_row_solved(residuals, columns, if angle { tol2 } else { tol1 })
}

#[cfg(test)]
mod tests {
    use super::*;

    const E: f64 = 2.220_446_049_250_313e-15;
    const L: f64 = 1e-8;

    fn point(x: f64, y: f64) -> GeometryValue {
        GeometryValue::Point {
            position: Vec2::new(x, y),
        }
    }

    fn line(px: f64, py: f64, dx: f64, dy: f64) -> GeometryValue {
        GeometryValue::Line {
            point: Vec2::new(px, py),
            direction: Vec2::new(dx, dy),
        }
    }

    fn circle(x: f64, y: f64, r: f64) -> GeometryValue {
        GeometryValue::Circle {
            centre: Vec2::new(x, y),
            radius: r,
        }
    }

    fn data(kind: ConstraintKind, value: f64) -> DimensionData {
        DimensionData::new(kind, true, value, 0, None, None)
    }

    #[test]
    fn the_effective_types() {
        use ConstraintKind as C;
        assert_eq!(effective_type(C::PARALLEL), C::ANGLE);
        assert_eq!(effective_type(C::PERPENDICULAR), C::ANGLE);
        assert_eq!(effective_type(C::COINCIDENT), C::DISTANCE);
        assert_eq!(effective_type(C::TANGENT), C::DISTANCE);
        assert_eq!(effective_type(C::NORMAL), C::DISTANCE);
        assert_eq!(effective_type(C::RADIUS), C::RADIUS);
        assert_eq!(effective_type(ConstraintKind(-3)), ConstraintKind(-3));
    }

    #[test]
    fn the_test_vectors_of_section_101() {
        let x = line(0.0, 0.0, 1.0, 0.0);
        let up = line(0.0, 0.0, 0.0, 1.0);
        let down = line(0.0, 0.0, 0.0, -1.0);
        // PERPENDICULAR, root 3: t = −π/2, angle_in_range gives 3π/2, θ = π/2, and r = −π stays.
        let perp = data(ConstraintKind::PERPENDICULAR, 0.0);
        let e = d_node_effective_value(&perp, CircleRoot(3), &x, &up, L);
        assert_eq!(e.value, -FRAC_PI_2);
        assert_eq!(angle_in_range(e.value).to_bits(), 0x4012_D97C_7F33_21D2);
        let theta = dm_residual(&x, &up, perp.kind, 0, 0, E);
        assert_eq!(theta, FRAC_PI_2);
        let r = row_residual(theta, RowTarget::Effective(e), 1.0);
        assert_eq!(r.to_bits(), 0xC009_21FB_5444_2D18);
        // With d2 = (0, −1): θ = 3π/2 and r = 0.
        let theta = dm_residual(&x, &down, perp.kind, 0, 0, E);
        assert_eq!(theta.to_bits(), 0x4012_D97C_7F33_21D2);
        assert_eq!(row_residual(theta, RowTarget::Effective(e), 1.0), 0.0);
        // Root 1 with d2 = (0, 1): t = π/2 and r = 0.
        let e1 = d_node_effective_value(&perp, CircleRoot(1), &x, &up, L);
        assert_eq!(e1.value, FRAC_PI_2);
        assert_eq!(row_residual(FRAC_PI_2, RowTarget::Effective(e1), 1.0), 0.0);
        // DISTANCE between (0, 0) and (3, 4) with v = 5.
        let dist = data(ConstraintKind::DISTANCE, 5.0);
        let (p1, p2) = (point(0.0, 0.0), point(3.0, 4.0));
        let m = dm_residual(&p1, &p2, dist.kind, 0, 0, E);
        let t = dm_effective_value(&dist, CircleRoot(0), &p1, &p2, L);
        assert_eq!((m, t.value), (5.0, 5.0));
        assert_eq!(row_residual(m, RowTarget::Effective(t), 1.0), 0.0);
        // A point and a line: (0, 1) × (1, 0) = −1, and +1 with the root 2.
        let c = point(0.0, 1.0);
        assert_eq!(dm_residual(&c, &x, dist.kind, 1, 0, E), -1.0);
        assert_eq!(dm_residual(&c, &x, dist.kind, 2, 0, E), 1.0);
    }

    #[test]
    fn the_targets_without_a_value_and_of_parallel() {
        let x = line(0.0, 0.0, 1.0, 0.0);
        for kind in [2, 12, 19, 20, 21, 22, 36, 43] {
            let e = dm_effective_value(&data(ConstraintKind(kind), 7.0), CircleRoot(1), &x, &x, L);
            assert_eq!((e.value, e.valid), (0.0, true), "type {kind}");
        }
        let parallel = data(ConstraintKind::PARALLEL, 0.0);
        assert_eq!(dm_effective_value(&parallel, CircleRoot(1), &x, &x, L).value, 0.0);
        assert_eq!(dm_effective_value(&parallel, CircleRoot(2), &x, &x, L).value, PI);
        // A negative root is more than 2 as an unsigned number.
        let normal = data(ConstraintKind::NORMAL, 0.0);
        assert_eq!(dm_effective_value(&normal, CircleRoot(-1), &x, &x, L).value, -FRAC_PI_2);
        assert_eq!(dm_effective_value(&normal, CircleRoot(2), &x, &x, L).value, FRAC_PI_2);
        // The raw type is the result: slot 155 changes it only in the d node form.
        let e = d_node_effective_value(&parallel, CircleRoot(1), &x, &x, L);
        assert_eq!(e.kind, ConstraintKind::ANGLE);
        assert_eq!(
            dm_effective_value(&parallel, CircleRoot(1), &x, &x, L).kind,
            ConstraintKind::PARALLEL
        );
    }

    #[test]
    fn a_coincident_of_a_point_and_a_spline_with_the_root_0_gives_its_value() {
        let coincident = data(ConstraintKind::COINCIDENT, 0.0);
        let p = point(1.0, 0.9);
        let e = dm_effective_value(&coincident, CircleRoot(0), &p, &GeometryValue::Spline, L);
        assert_eq!((e.kind, e.value, e.valid), (ConstraintKind::COINCIDENT, 0.0, true));
        let e = dm_effective_value(&coincident, CircleRoot(0), &GeometryValue::Spline, &p, L);
        assert_eq!(e.value, 0.0);
    }

    #[test]
    fn the_radius_rule_takes_the_radius_0_for_a_spline() {
        let distance = data(ConstraintKind::DISTANCE, 2.0);
        let e = dm_effective_value(&distance, CircleRoot(1), &point(0.0, 0.0), &GeometryValue::Spline, L);
        let [_, _, s3] = CircleRoot(1).signs();
        assert_eq!(e.value, 2.0 * f64::from(s3));
    }

    #[test]
    fn two_points_can_negate_the_value() {
        let mut d = data(ConstraintKind::DISTANCE, 5.0);
        d.flags |= NEGATE_POINT_DISTANCE;
        let (p1, p2) = (point(0.0, 0.0), point(3.0, 4.0));
        assert_eq!(dm_effective_value(&d, CircleRoot(1), &p1, &p2, L).value, -5.0);
        // A circle centre is not a point here: the radius rule applies, with no negation.
        let c = circle(3.0, 4.0, 1.0);
        let e = dm_effective_value(&d, CircleRoot(4), &p1, &c, L);
        assert_eq!(e.value, 5.0 + 1.0);
        assert!(e.valid);
    }

    #[test]
    fn the_radius_rule_and_its_minimum_test() {
        let d = data(ConstraintKind::DISTANCE, 2.0);
        let (c1, c2) = (circle(0.0, 0.0, 1.0), circle(10.0, 0.0, 3.0));
        // Root 1: s = (−1, +1, +1), t = (2 + 1) + 3 = 6, the outside gap.
        let e = dm_effective_value(&d, CircleRoot(1), &c1, &c2, L);
        assert_eq!((e.value, e.valid), (6.0, true));
        // Root 6: s = (−1, −1, −1), t = ((2 + 1) − 3)·(−1) = −0.
        let e = dm_effective_value(&d, CircleRoot(6), &c1, &c2, L);
        assert_eq!(e.value, 0.0);
        assert!(e.valid);
        // A root with the bit 0x40 has no minimum test.
        let e = dm_effective_value(&d, CircleRoot(0x47), &c1, &c2, L);
        assert_eq!(((e.value), e.valid), ((2.0 - 1.0 + 3.0), true));
        // A line with a circle: r1 = 0 for the line.
        let x = line(0.0, 0.0, 1.0, 0.0);
        let e = dm_effective_value(&d, CircleRoot(4), &x, &c2, L);
        assert_eq!(e.value, 2.0 + 3.0);
        // ANGLE, CURVE_LENGTH, and a root of 0 keep v.
        assert_eq!(dm_effective_value(&d, CircleRoot(0), &c1, &c2, L).value, 2.0);
    }

    #[test]
    fn the_minimum_test_rejects_a_target_far_from_each_candidate() {
        // The value is negative: |t| is far from each value |v| ± r1 ± r2.
        let d = DimensionData {
            flags: crate::model::dimension::flags::HAS_VALUE,
            ..data(ConstraintKind::DISTANCE, -50.0)
        };
        let (c1, c2) = (circle(0.0, 0.0, 1.0), circle(10.0, 0.0, 3.0));
        let e = dm_effective_value(&d, CircleRoot(4), &c1, &c2, L);
        assert_eq!(e.value, -50.0 - 1.0 + 3.0);
        assert!(!e.valid);
        // A NaN radius gives a NaN m3: the setbe of the original gives true.
        let nan = circle(10.0, 0.0, f64::NAN);
        assert!(dm_effective_value(&d, CircleRoot(4), &c1, &nan, L).valid);
    }

    #[test]
    fn angle_in_range_and_the_wrap() {
        assert_eq!(angle_in_range(-FRAC_PI_2).to_bits(), 0x4012_D97C_7F33_21D2);
        assert_eq!(angle_in_range(7.0), 7.0 - TAU);
        assert_eq!(angle_in_range(-0.0), -0.0);
        assert_eq!(wrap_angle_residual(PI, 2.0), 2.0 * PI);
        assert_eq!(wrap_angle_residual(-PI, 1.0), -PI);
        assert_eq!(wrap_angle_residual(4.0, 1.0), 4.0 - TAU);
        assert_eq!(wrap_angle_residual(-4.0, 1.0), -4.0 + TAU);
        assert_eq!(wrap_angle_residual(11.0, 1.0), (11.0 - TAU) - TAU);
        assert!(wrap_angle_residual(f64::NAN, 1.0).is_nan());
    }

    #[test]
    fn the_measures_of_points_and_circles() {
        use ConstraintKind as C;
        let (p1, p2) = (point(1.0, 2.0), point(4.0, 6.0));
        assert_eq!(dm_residual(&p1, &p2, C::DISTANCE, 0, 0, E), 5.0);
        // COINCIDENT of two points and CONCENTRIC give components of c1 − c2.
        assert_eq!(dm_residual(&p1, &p2, C::COINCIDENT, 0, 0, E), -3.0);
        assert_eq!(dm_residual(&p1, &p2, C::COINCIDENT, 0, 1, E), -4.0);
        assert_eq!(dm_residual(&p1, &p2, C::CONCENTRIC, 0, 5, E), -4.0);
        let (c1, c2) = (circle(1.0, 2.0, 3.0), circle(4.0, 6.0, 0.5));
        assert_eq!(dm_residual(&c1, &c2, C::COINCIDENT, 0, 2, E), 2.5);
        assert_eq!(dm_residual(&c1, &c2, C::COINCIDENT, 0, 3, E), 0.0);
        assert_eq!(dm_residual(&c1, &c2, C::EQUAL_RADIUS, 0, 0, E), 2.5);
        assert_eq!(dm_residual(&c1, &c2, C::TANGENT, 0, 0, E), 5.0);
        // COINCIDENT of a point and a circle is the centre distance.
        assert_eq!(dm_residual(&p1, &c2, C::COINCIDENT, 0, 1, E), 5.0);
        assert_eq!(dm_residual(&c1, &p2, C::COINCIDENT, 0, 1, E), 5.0);
        assert_eq!(dm_minimum_residual(&p1, &p2), 25.0);
    }

    #[test]
    fn the_measures_of_lines() {
        use ConstraintKind as C;
        let l1 = line(0.0, 0.0, 1.0, 0.0);
        let l2 = line(5.0, 3.0, 1.0, 0.0);
        // (σ (q2 − q1)) × d1 = (5, 3) × (1, 0) = −3.
        assert_eq!(dm_residual(&l1, &l2, C::DISTANCE, 1, 0, E), -3.0);
        assert_eq!(dm_residual(&l1, &l2, C::COINCIDENT, 2, 0, E), 3.0);
        // Equal directions give the angle 0, and almost zero vectors give 0.0.
        assert_eq!(dm_residual(&l1, &l2, C::PARALLEL, 1, 0, E), 0.0);
        let tiny = line(0.0, 0.0, 1e-16, 0.0);
        assert_eq!(dm_residual(&tiny, &tiny, C::ANGLE, 1, 0, E), 0.0);
        let back = line(0.0, 0.0, -1.0, 0.0);
        assert_eq!(dm_residual(&l1, &back, C::ANGLE, 1, 0, E), PI);
        // A line and a centre: (c2 − q1) × d1.
        let c = circle(2.0, -4.0, 1.0);
        assert_eq!(dm_residual(&l1, &c, C::TANGENT, 1, 0, E), 4.0);
        assert_eq!(dm_residual(&l1, &c, C::TANGENT, 2, 0, E), -4.0);
    }

    fn ellipse(x: f64, y: f64) -> GeometryValue {
        GeometryValue::Ellipse {
            centre: Vec2::new(x, y),
            direction: Vec2::new(1.0, 0.0),
            major_radius: 2.0,
            minor_radius: 1.0,
        }
    }

    fn no_curve(first: bool) -> CurvePoint {
        panic!("no help parameter for the end {first}")
    }

    #[test]
    fn a_concentric_with_an_ellipse_gives_the_components_of_the_centres() {
        use ConstraintKind as C;
        let (p, e, c) = (point(1.0, 2.0), ellipse(4.0, 6.5), circle(0.5, 0.25, 3.0));
        assert_eq!(dm_residual(&p, &e, C::CONCENTRIC, 0, 0, E), -3.0);
        assert_eq!(dm_residual(&p, &e, C::CONCENTRIC, 0, 1, E), -4.5);
        assert_eq!(dm_residual(&e, &p, C::CONCENTRIC, 0, 0, E), 3.0);
        assert_eq!(dm_residual(&e, &p, C::CONCENTRIC, 2, 7, E), 4.5);
        assert_eq!(dm_residual(&e, &c, C::CONCENTRIC, 0, 1, E), 6.25);
        assert_eq!(dm_residual(&e, &ellipse(1.0, 1.0), C::CONCENTRIC, 0, 0, E), 3.0);
        assert_eq!(dm_minimum_residual(&p, &e), 9.0 + 20.25);
    }

    #[test]
    fn a_distance_with_an_ellipse_reads_the_point_of_the_help_parameter() {
        use ConstraintKind as C;
        let (p, e) = (point(1.0, 3.0), ellipse(0.0, 0.0));
        // P = (0, 1), P′ = (−2, 0): T = (−1, 0), n = (0, 1), and (p − P)·n = 2.
        let at = CurvePoint {
            point: Vec2::new(0.0, 1.0),
            first: Vec2::new(-2.0, 0.0),
            parameter: FRAC_PI_2,
        };
        let second = |first: bool| {
            assert!(!first, "the curve is g2");
            at
        };
        assert_eq!(dm_residual_with_curve(&p, &e, C::DISTANCE, 1, 0, E, second), 2.0);
        assert_eq!(dm_residual_with_curve(&p, &e, C::TANGENT, 2, 0, E, second), -2.0);
        let first = |first: bool| {
            assert!(first, "the curve is g1");
            at
        };
        assert_eq!(dm_residual_with_curve(&e, &p, C::COINCIDENT, 0, 0, E, first), 2.0);
        // A tangent shorter than 10ε is not divided: n = (0, 1e−16).
        let short = CurvePoint {
            first: Vec2::new(-1e-16, 0.0),
            ..at
        };
        assert_eq!(dm_residual_with_curve(&p, &e, C::DISTANCE, 1, 0, E, |_| short), 2e-16);
        // A line: (σ′·(P − q)) × d with σ′ = −1 for the root 1, thus (0, 1) × (1, 0) = −1 and (0, −1) × (1, 0) = 1.
        let x = line(0.0, 0.0, 1.0, 0.0);
        assert_eq!(dm_residual_with_curve(&e, &x, C::DISTANCE, 2, 0, E, first), -1.0);
        assert_eq!(dm_residual_with_curve(&x, &e, C::DISTANCE, 1, 0, E, second), 1.0);
    }

    /// The angle of a line and an ellipse is the angle of their directions (slot 172), as for two lines: the line
    /// (0, 1) and the ellipse (1, 0) give atan2(−1, 0) + 2π = 3π/2, and the other order π/2. Two parallel directions
    /// give 0.0, and two ellipses take the same path. No end reads its help parameter.
    #[test]
    fn the_angle_of_a_line_and_an_ellipse_reads_the_directions() {
        use ConstraintKind as C;
        let (l, e) = (line(0.0, 0.0, 0.0, 1.0), ellipse(2.0, 1.0));
        let angle =
            |g1: &GeometryValue, g2: &GeometryValue, kind| dm_residual_with_curve(g1, g2, kind, 0, 0, E, no_curve);
        assert_eq!(angle(&l, &e, C::ANGLE).to_bits(), (-FRAC_PI_2 + TAU).to_bits());
        assert_eq!(angle(&e, &l, C::ANGLE).to_bits(), FRAC_PI_2.to_bits());
        assert_eq!(angle(&l, &e, C::PERPENDICULAR).to_bits(), (-FRAC_PI_2 + TAU).to_bits());
        let x = line(0.0, 0.0, 1.0, 0.0);
        assert_eq!(angle(&x, &e, C::PARALLEL).to_bits(), 0.0_f64.to_bits());
        assert_eq!(angle(&e, &ellipse(0.0, 0.0), C::ANGLE).to_bits(), 0.0_f64.to_bits());
    }

    #[test]
    #[should_panic(expected = "the help parameter of the ellipse end 1 of dm_residual (0x3d3320)")]
    fn a_distance_with_an_ellipse_needs_the_help_parameter() {
        let _ = dm_residual(&point(0.0, 0.0), &ellipse(0.0, 0.0), ConstraintKind::DISTANCE, 0, 0, E);
    }

    #[test]
    fn the_measured_values() {
        use ConstraintKind as C;
        let l1 = line(0.0, 0.0, 1.0, 0.0);
        let l2 = line(5.0, 3.0, 1.0, 0.0);
        let p = point(1.0, -2.0);
        assert_eq!(dm_measured_value(C::DISTANCE, &p, &l1, 1e-11), Some(2.0));
        assert_eq!(dm_measured_value(C::DISTANCE, &l1, &p, 1e-11), Some(2.0));
        assert_eq!(dm_measured_value(C::DISTANCE, &l1, &l2, 1e-11), Some(3.0));
        let turned = line(0.0, 0.0, 0.0, 1.0);
        assert_eq!(dm_measured_value(C::DISTANCE, &l1, &turned, 1e-11), None);
        assert_eq!(dm_measured_value(C::ANGLE, &l1, &turned, 1e-11), Some(FRAC_PI_2));
        let (c1, c2) = (circle(0.0, 0.0, 1.0), circle(3.0, 4.0, 1.0));
        assert_eq!(dm_measured_value(C::DISTANCE, &c1, &c2, 1e-11), Some(5.0));
    }

    #[test]
    fn the_row_targets() {
        let e = EffectiveValue {
            kind: ConstraintKind::ANGLE,
            value: -FRAC_PI_2,
            valid: true,
        };
        assert_eq!(RowTarget::Effective(e).resolve(), (angle_in_range(-FRAC_PI_2), true));
        let d = EffectiveValue {
            kind: ConstraintKind::DISTANCE,
            ..e
        };
        assert_eq!(RowTarget::Effective(d).resolve(), (-FRAC_PI_2, false));
        let raw = EffectiveValue {
            kind: ConstraintKind::PERPENDICULAR,
            ..e
        };
        assert_eq!(RowTarget::Effective(raw).resolve(), (angle_in_range(-FRAC_PI_2), true));
        assert_eq!(RowTarget::EqualAngle(-1.0).resolve(), (-1.0, true));
        assert_eq!(RowTarget::DirectedVector(2.0).resolve(), (2.0, false));
        // An angle row multiplies by the angle scale.
        assert_eq!(row_residual(1.0, RowTarget::EqualAngle(0.5), 4.0), 2.0);
        assert_eq!(row_residual(1.0, RowTarget::DataValue(0.5), 4.0), 0.5);
        assert!(uses_node_target(CircleRoot(1), false));
        assert!(!uses_node_target(CircleRoot(0x41), false));
        assert!(uses_node_target(CircleRoot(0x41), true));
    }

    #[test]
    fn the_equal_distance_target_and_measure() {
        assert_eq!(equal_distance_target(4.0, false, CircleRoot(1), None), 4.0);
        assert_eq!(equal_distance_target(4.0, true, CircleRoot(1), None), -4.0);
        // Root 1: ((4 + 1) + 2)·1.
        assert_eq!(equal_distance_target(4.0, false, CircleRoot(1), Some((1.0, 2.0))), 7.0);
        let (c, p) = (circle(0.0, 0.0, 2.0), point(0.0, 0.0));
        // Root 2: s1 = +1, s2 = −1.
        let never = || unreachable!("two circles only");
        assert_eq!(
            equal_distance_concentric_measure(CircleRoot(2), &c, &p, 9.0, never),
            2.0
        );
        assert_eq!(
            equal_distance_concentric_measure(CircleRoot(2), &p, &c, 9.0, never),
            2.0
        );
        assert_eq!(
            equal_distance_concentric_measure(CircleRoot(2), &c, &c, 9.0, || 3.5),
            3.5
        );
        assert_eq!(
            equal_distance_concentric_measure(CircleRoot(2), &p, &p, 9.0, never),
            9.0
        );
    }

    #[test]
    fn the_r_node_residual() {
        use ConstraintKind as C;
        let c = circle(0.0, 0.0, 2.5);
        assert_eq!(measured_radius(C::RADIUS, &c), Some(2.5));
        assert_eq!(measured_radius(C::RADIUS, &point(0.0, 0.0)), None);
        let e = GeometryValue::Ellipse {
            centre: Vec2::new(0.0, 0.0),
            direction: Vec2::new(1.0, 0.0),
            major_radius: 1.5,
            minor_radius: 1.0,
        };
        assert_eq!(measured_radius(C::MAJOR_RADIUS, &e), Some(1.5));
        assert_eq!(measured_radius(C::MINOR_RADIUS, &e), Some(1.0));
        assert_eq!(measured_radius(C::MAJOR_RADIUS, &c), None);
        assert_eq!(r_node_residual(C::RADIUS, Some(2.5), 2.0, false, 9.0), 0.5);
        assert_eq!(r_node_residual(C::RADIUS, None, 2.0, false, 9.0), 0.0);
        // A type with no measure keeps the start value.
        assert_eq!(
            r_node_residual(C::LOCK_DIRECTION, None, 1.0, true, 2.0),
            (-1_000_000.0 - 1.0) * 2.0
        );
        assert!(r_node_an_angle(C::LOCK_DIRECTION, false));
        assert!(r_node_an_angle(C::PATTERN_VALUE, true));
        assert!(!r_node_an_angle(C::PATTERN_VALUE, false));
        // An r node has no wrap.
        assert_eq!(r_node_residual(C::LOCK_DIRECTION, Some(10.0), 0.0, true, 1.0), 10.0);
    }

    #[test]
    fn the_solved_tests() {
        let r = [0.5, -2.0, f64::NAN];
        assert!(matrix_row_solved(&r, &[0, 2], 1.0));
        assert!(!matrix_row_solved(&r, &[0, 1], 1.0));
        assert!(
            matrix_row_solved(&r, &[-1, 0], 0.5),
            "a negative column is not active, and |r| = tol passes"
        );
        assert!(
            !matrix_row_solved(&r, &[3], 1.0),
            "an index outside the residuals is not solved"
        );
        assert!(dimension_row_solved(&r, &[1], 1.0, 3.0, true));
        assert!(!dimension_row_solved(&r, &[1], 1.0, 3.0, false));
        assert!(d_node_angle(ConstraintKind::PARALLEL, false));
        assert!(!d_node_angle(ConstraintKind(49), false));
        assert!(d_node_angle(ConstraintKind(49), true));
        assert!(!d_node_angle(ConstraintKind::DISTANCE, true));
    }

    /// `DCM2_dm_distance_to_circle` (0x38d390) of a circle as the first end, recorded with `gdb` in the api session of
    /// the seed 366 (the residuals of a parametric row with the root 86 and the radius 0x3FDB005252CABAAC): the
    /// signs (−1, 1, 1) give m − r.
    #[test]
    fn the_distance_to_a_circle_of_the_session_366_agrees_with_the_record() {
        let r = f64::from_bits(0x3fdb_0052_52ca_baac);
        let root = CircleRoot(86);
        assert_eq!(root.signs(), [-1, 1, 1]);
        for (m, out) in [
            (0x3fe7_5422_5774_44d4, 0x3fd3_a7f2_5c1d_cefc),
            (0x3fe7_5422_5774_4432, 0x3fd3_a7f2_5c1d_cdb8),
            (0x3fe7_5422_5774_45dc, 0x3fd3_a7f2_5c1d_d10c),
        ] {
            let d = dm_distance_to_circle(r, root, true, f64::from_bits(m), 0.0);
            assert_eq!(d.to_bits(), out);
        }
    }

    /// The circle as the second end gives s1·v + (s3·m − r·s2): with v = 0 and the signs (1, 1, −1) of the root 5,
    /// −m − r. The first end gives (r·s1 + m·s3) − s2·v.
    #[test]
    fn the_distance_to_a_circle_as_the_second_end_uses_the_sum_of_the_machine_code() {
        let root = CircleRoot(5);
        assert_eq!(root.signs(), [1, 1, -1]);
        assert_eq!(dm_distance_to_circle(0.5, root, false, 2.0, 0.0), -2.5);
        assert_eq!(dm_distance_to_circle(0.5, root, true, 2.0, 1.0), -2.5);
        // −0.0 for m = 0, r = 0, and v = −0: s1·v = −0.0 and (s3·m − r·s2) = −0.0 − 0.0 = −0.0.
        let d = dm_distance_to_circle(0.0, root, false, 0.0, -0.0);
        assert_eq!(d.to_bits(), (-0.0f64).to_bits());
    }
}
