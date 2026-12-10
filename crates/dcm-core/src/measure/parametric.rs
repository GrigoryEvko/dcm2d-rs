//! The derivatives and the residuals of a `DCM2_parametric_row` (vtable 0xdeb0a0): the measures of a d node with an
//! end on a parametric geometry, at the points of its two help parameters.
//!
//! - [`dm_parametric_derivatives`] (0x3e3cc0) and [`dm_parametric_residual`] (0x3ec750): the dimension row.
//! - [`parametric_derivative`] (0x777ff0) and [`parametric_residual`] (0x77ab90): the row of a help parameter (the
//!   foot of the perpendicular from the other end).
//!
//! Each function takes the ends as [`ParametricEnd`] (the fields of `DCM2_numeric_geometry` that it reads) and the
//! points of the help parameters as [`CurveData`]. A derivative function writes the derivatives of each end
//! ([`ParametricDerivatives`]): the derivative vector (+88) and the step limits (+104) of the numeric geometry, and
//! the derivative (+24) and the step limit (+32) for its help parameter. `write_parameter_derivative` (0xad0600)
//! reads the last two.
//!
//! The port has the cases of a point or a circle with a parametric geometry, in the two orders. The other pairs stop
//! by name at their case entry.

use core::f64::consts::{FRAC_PI_8, TAU};

use d3u::geom::Vec2;

use crate::measure::derivative::{COMPONENTS, GeometryDerivatives, normalise};
use crate::measure::roots::CircleRoot;
use crate::model::geometry::GeometryValue;
use crate::model::help_parameter::ParametricLimits;

pub mod second;

/// The parametric types of the dispatch of the parametric functions: the mask 0x3C0078 (the types 3 to 6 and 18 to
/// 21).
const PARAMETRIC_TYPES: u64 = 0x3C_0078;
/// The point and circle types of the dispatch: the mask 0x1005 (the types 0, 2, and 12).
const POINT_TYPES: u64 = 0x1005;
/// The types of `parameter_range` (0x74f5d0) with the limits of slot 66: the mask 0x340070.
const LIMITED_TYPES: u64 = 0x34_0070;
/// The types of `parameter_range` with the period 2π: the mask 0x80008 (an ellipse and the type 19).
const PERIODIC_TYPES: u64 = 0x8_0008;
/// The bit of the byte +120 of the dimension data for the fixed-angle measures (`fa_para_derivative`).
const FIXED_ANGLE_FLAG: u32 = 0x40;

/// The class of a numeric geometry type in the dispatch of the parametric functions.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Class {
    /// The types 3 to 6 and 18 to 21
    Parametric,
    /// The types 0, 2, and 12
    Point,
    /// The type 1
    Line,
    /// Each other type, and a type more than 21
    Other,
}

/// The class of the type `kind`: the tests `kind > 0x15`, the masks 0x3C0078 and 0x1005, and `kind == 1`. O(1).
fn class(kind: i32) -> Class {
    let Some(bit) = u32::try_from(kind).ok().filter(|&k| k <= 21).map(|k| 1_u64 << k) else {
        return Class::Other;
    };
    if bit & PARAMETRIC_TYPES != 0 {
        Class::Parametric
    } else if bit & POINT_TYPES != 0 {
        Class::Point
    } else if kind == 1 {
        Class::Line
    } else {
        Class::Other
    }
}

/// Divide each component by `s`: `D3U_vec2::operator/(double)` and `operator/=` (`divpd`).
fn div(v: Vec2, s: f64) -> Vec2 {
    Vec2::new(v.x / s, v.y / s)
}

/// The vector (v.y, −v.x): the constructor `D3U_vec2(v.y, −v.x)` of the original.
const fn perp(v: Vec2) -> Vec2 {
    Vec2::new(v.y, -v.x)
}

/// `maxsd a, b`: `a` if `a > b`, else `b` (thus `b` for a NaN).
fn maxsd(a: f64, b: f64) -> f64 {
    if a > b { a } else { b }
}

/// `DCM2_curve_data` (0x38 bytes): a parameter (+0) and the point (+8), the first derivative (+24), and the second
/// derivative (+40) of the curve at that parameter.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct CurveData {
    /// The parameter t (+0)
    pub t: f64,
    /// P(t) (+8)
    pub point: Vec2,
    /// P′(t) (+24)
    pub first: Vec2,
    /// P″(t) (+40)
    pub second: Vec2,
}

impl CurveData {
    /// The curve data of an end that is not an alias parametric (`DCM2_numeric_parameter::pt_on_curve`, 0x74f770):
    /// the value t and three zero vectors. O(1).
    #[must_use]
    pub const fn of_value(t: f64) -> Self {
        Self {
            t,
            point: Vec2::ZERO,
            first: Vec2::ZERO,
            second: Vec2::ZERO,
        }
    }

    /// The unit tangent T and its derivative T′ of `DCM2_parametric_derivatives(g, curve, &P, …, &T, &T′, null)`
    /// (0x77c850). O(1).
    ///
    /// w = √(P′·P′) (`sqrtsd`). If w < `zero` (`cmpltsd` and `blendvpd`, thus a NaN stays), w becomes 1.0. Then
    /// T = P′/w and T′ = (P″ − (T·P″)·T)/w. `zero` is 10ε of the manager globals of the geometry (+104).
    #[must_use]
    pub fn tangents(&self, zero: f64) -> (Vec2, Vec2) {
        let length = d3u::maths::sqrt(self.first.dot(self.first));
        let w = if length < zero { 1.0 } else { length };
        let tangent = div(self.first, w);
        let k = tangent.dot(self.second);
        (tangent, div(self.second - tangent * k, w))
    }
}

/// `DCM2_geometry_scalability` (vtable 0xd8ecf0): the kind (+8) and the vector (+16) of
/// `DCM2_matrix_row::determine_g_node_scalability` (0x709240).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Scalability {
    /// The kind (+8): 0 for a geometry that is not in a scalable set, 1 to 3 for the kinds of scale
    pub kind: i32,
    /// The scale direction (+16)
    pub vector: Vec2,
}

impl Scalability {
    /// The scalability of a geometry that is not in a scalable set: the kind 0 and the vector (0, 0).
    pub const NONE: Self = Self {
        kind: 0,
        vector: Vec2::ZERO,
    };
}

/// The fields of a `DCM2_numeric_geometry` (or of its `DCM2_geometry`) that the parametric functions read.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct ParametricEnd {
    /// `DCM2_numeric_geometry::type` (0x74ef80): the type of the geometry (+24 of the geometry)
    pub kind: i32,
    /// The values of the geometry in the present view: slot 169 (`value(true)`) of a point and a centre, the slots 51
    /// and 52 of a line, and the slots 55 to 58 of an ellipse
    pub value: GeometryValue,
    /// The values of `copy_base` (slot 121) of the geometry in the present view, as [`Self::value`]: the root geometry
    /// of a `DCM2_copy_geometry`, else the geometry itself. Only [`radii_derivatives`] reads it.
    pub base: GeometryValue,
    /// The reference point (+8)
    pub reference: Vec2,
    /// The angle scale (+40)
    pub angle_scale: f64,
    /// The parameter scale (+48)
    pub parameter_scale: f64,
    /// L_g: the linear accuracy of the g2 globals (+88 of the object at +8 of the geometry)
    pub accuracy: f64,
    /// The geometry has an offset type bit (0xF0000 of slot 121): `offset_derivatives` (0x74efd0) applies
    pub offset: bool,
    /// The byte +120 of the numeric geometry: the derivative of the offset of a line changes its sign
    pub reversed: bool,
    /// The range of [`parameter_range`] (0x74f5d0): 2π for an ellipse, hi − lo of the limits of a spline, and 1.0 for
    /// a geometry that is not parametric
    pub range: f64,
}

/// The state of a `DCM2_numeric_parameter` that the parametric functions read.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct ParameterState {
    /// The byte +24: the parameter is locked at a discontinuity
    pub locked: bool,
    /// The discontinuity side of the end (slot 10 of the dimension data, `pn_discon_side`): 2 for no side
    pub side: i32,
}

/// The derivatives of one end: the vectors +88 and +104 of the numeric geometry, and its fields +24 and +32.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct ParametricDerivatives {
    /// The derivatives (+88) and the step limits (+104) of the components
    pub end: GeometryDerivatives,
    /// The derivative of the residual for the help parameter (+24)
    pub parameter: f64,
    /// The step limit of the help parameter (+32)
    pub parameter_limit: f64,
}

/// The values of the solver that the parametric derivatives read.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct ParametricContext {
    /// L: the linear resolution of the manager globals (+88)
    pub linear: f64,
    /// A: the angular resolution of the manager globals (+96)
    pub angular: f64,
    /// 10ε of the manager globals (+104)
    pub zero: f64,
    /// The angle scale S/(2π) of the derivative scales: offset 8 of the object at `*this` of `DCM2_derivatives`
    pub angle_scale: f64,
}

/// The inputs of one call of a parametric derivative function, for one end.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct EndInput<'a> {
    /// The numeric geometry
    pub end: &'a ParametricEnd,
    /// The point of the help parameter of the end
    pub curve: &'a CurveData,
    /// The help parameter of the end
    pub parameter: ParameterState,
    /// The scalability of the end
    pub scale: Scalability,
}

/// `DCM2_numeric_geometry::zero_derivatives(L, A)` (0x74f260) for each type of the parametric functions. O(1).
///
/// Each derivative becomes 0.0 and each step limit L/A. The angle component (1 for the types 1 and 16, 2 for the
/// types 3 to 10 and 18 to 21) gets the step limit π/8·L_g, with L_g the angle scale (+40). The type 7 also gets it
/// for the component 3. +24 becomes 0.0, and +32 becomes L/A.
///
/// # Panics
///
/// For the types 8 and 9 (`DCM2_geometry::scale_transform1`, task B.4).
#[must_use]
pub fn zero_parametric_derivatives(end: &ParametricEnd, linear: f64, angular: f64) -> ParametricDerivatives {
    let limit = linear / angular;
    let mut step_limits = [limit; COMPONENTS];
    let angle = FRAC_PI_8 * end.angle_scale;
    match end.kind {
        1 | 16 => step_limits[1] = angle,
        3..=10 | 18..=21 => step_limits[2] = angle,
        _ => {}
    }
    if end.kind == 7 {
        step_limits[3] = angle;
    }
    assert!(
        !matches!(end.kind, 8 | 9),
        "DCM2_geometry::scale_transform1 of zero_derivatives (0x74f260) of the type {} comes with task B.4",
        end.kind
    );
    ParametricDerivatives {
        end: GeometryDerivatives {
            values: [0.0; COMPONENTS],
            step_limits,
        },
        parameter: 0.0,
        parameter_limit: limit,
    }
}

/// `DCM2_numeric_geometry::parameter_range()` (0x74f5d0): 2π for an ellipse and the type 19, 1.0 for each type that
/// is not parametric. O(1) plus `limits`.
///
/// The types 4, 5, 6, 18, 20, and 21 (the mask 0x340070) read slot 66 (`parametric_limits(&hi, &lo)`) of the
/// geometry, which `limits` gives. With limits, the range is hi − lo.
///
/// # Panics
///
/// For a curve of the mask 0x340070 with no limits: slot 71 (`parametric_period`) of a periodic curve comes with
/// task B.3.
#[must_use]
pub fn parameter_range(kind: i32, limits: impl FnOnce() -> ParametricLimits) -> f64 {
    let Some(bit) = u32::try_from(kind).ok().filter(|&k| k <= 21).map(|k| 1_u64 << k) else {
        return 1.0;
    };
    if bit & LIMITED_TYPES != 0 {
        let limits = limits();
        assert!(
            limits.limited,
            "parametric_period (slot 71) in parameter_range (0x74f5d0) of a periodic curve of the type {kind} comes \
             with task B.3"
        );
        return limits.hi - limits.lo;
    }
    if bit & PERIODIC_TYPES != 0 { TAU } else { 1.0 }
}

/// The derivatives of the point of an ellipse at t for its two radii: the outputs of
/// `DCM2_ellipse_radii_derivatives(g, t, &dPa, &dTa, &dPb, &dTb)` (0x440ac0).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct RadiiDerivatives {
    /// dP/da (a3)
    pub point_major: Vec2,
    /// The derivative of the unit tangent for a (a4)
    pub tangent_major: Vec2,
    /// dP/db (a5)
    pub point_minor: Vec2,
    /// The derivative of the unit tangent for b (a6)
    pub tangent_minor: Vec2,
}

/// `DCM2_numeric_geometry::radii_derivatives(t, …)` (0x74efc0), that is `DCM2_ellipse_radii_derivatives` (0x440ac0)
/// of the geometry, for a plain ellipse. `None` for the other types. O(1).
///
/// The base geometry (slot 121, `copy_base`, [`ParametricEnd::base`]) must be an ellipse (the type 3 or 19).
/// `copy_transform` (slot 125) of a plain geometry and of a `DCM2_copy_geometry` is the base function 0x5d3ce0, which
/// gives 0, thus no rotation applies. With d the direction of the base (slot 56 with `true`, `true`), e = (−d.y, d.x),
/// a and b the radii of the base (the slots 57 and 58), and (s, c) = `sincos(t)`:
///
/// - dP/da = d·c and dP/db = e·s
/// - x = `maxsd`(L_g², ((a·a)·s)·s + ((b·b)·c)·c) and q = √x, T = ((−a)·d)·s + (b·e)·c
/// - the tangent derivatives ((−d)·s − ((T·a)·s)·s/x)/q and (e·c − ((T·b)·c)·c/x)/q.
///
/// # Panics
///
/// For an offset ellipse (the type 19, which uses slot 129 of the offset).
#[must_use]
pub fn radii_derivatives(end: &ParametricEnd, t: f64) -> Option<RadiiDerivatives> {
    if end.kind & !0x10 != 3 {
        return None;
    }
    assert!(
        end.kind != 19,
        "the offset ellipse of DCM2_ellipse_radii_derivatives (0x440ac0) comes with task N.3"
    );
    let GeometryValue::Ellipse {
        direction: d,
        major_radius: a,
        minor_radius: b,
        ..
    } = end.base
    else {
        panic!("DCM2_ellipse_radii_derivatives (0x440ac0) of a geometry with no ellipse value")
    };
    let (s, c) = d3u::maths::sincos(t);
    let e = -perp(d);
    let point_major = d * c;
    let point_minor = e * s;
    let sum = (((a * a) * s) * s) + (((b * b) * c) * c);
    let minus_d = (-d) * s;
    let e_c = e * c;
    let x = maxsd(end.accuracy * end.accuracy, sum);
    let q = d3u::maths::sqrt(x);
    let tangent = (d * -a) * s + (e * b) * c;
    let tangent_major = div(minus_d - div(((tangent * a) * s) * s, x), q);
    let tangent_minor = div(e_c - div(((tangent * b) * c) * c, x), q);
    Some(RadiiDerivatives {
        point_major,
        tangent_major,
        point_minor,
        tangent_minor,
    })
}

/// `DCM2_numeric_geometry::offset_derivatives` (0x74efd0): the geometry has no offset type bit, thus the result is 0.
///
/// # Panics
///
/// For a geometry with an offset type bit (`copy_and_offset_base` and slot 61 of the base, task N.3).
fn assert_no_offset(end: &ParametricEnd, reader: &str) {
    assert!(
        !end.offset,
        "offset_derivatives (0x74efd0) of an offset geometry in {reader} comes with task N.3"
    );
}

/// The position of a point or the centre of a circle: slot 169 (`value(true)`). O(1).
///
/// # Panics
///
/// For a geometry that is not a point or a circle.
fn point_value(end: &ParametricEnd) -> Vec2 {
    match end.value {
        GeometryValue::Point { position } => position,
        GeometryValue::Circle { centre, .. } => centre,
        other => panic!("slot 169 of a parametric measure reads a point or a circle, not {other:?}"),
    }
}

/// The base point and the direction of a line (slots 51 and 52). O(1).
///
/// # Panics
///
/// For a geometry that is not a line.
fn line_value(end: &ParametricEnd) -> (Vec2, Vec2) {
    match end.value {
        GeometryValue::Line { point, direction } => (point, direction),
        other => panic!("the slots 51 and 52 of a parametric measure read a line, not {other:?}"),
    }
}

/// The unit tangent u and the curvature vector κ of the curve data of a parametric end, with the length of P′. O(1).
///
/// u = P′. If |P′| > `zero` (`D3U_vec2::length`), u = P′/|P′| and κ = (P″ − (u·P″)·u)/|P′|. Else κ = (0, 0) and the
/// length becomes 1.0.
fn unit_tangent(curve: &CurveData, zero: f64) -> (Vec2, Vec2, f64) {
    let length = curve.first.length();
    if length > zero {
        let u = div(curve.first, length);
        let k = u.dot(curve.second);
        (u, div(curve.second - u * k, length), length)
    } else {
        (curve.first, Vec2::ZERO, 1.0)
    }
}

/// The step limit +32 of the help parameter: (range·0.5)·S_p if |P″| ≤ `zero`, else ((|P′|·0.5)/|P″|)·S_p, with
/// S_p the parameter scale (+48). O(1).
fn parameter_limit(end: &ParametricEnd, second: Vec2, length: f64, zero: f64) -> f64 {
    let l = second.length();
    if l <= zero {
        end.range * 0.5 * end.parameter_scale
    } else {
        length * 0.5 / l * end.parameter_scale
    }
}

/// The two terms of a scale component in `dm_parametric_derivatives` for the scale direction `v`: the first is
/// ((v·n)·((ref − P)·v))·σ, the second is ((Q − P) × (v·(v·u) − (u·(v·u))·(v·u)))·σ. The result is their sum. O(1).
fn scale_terms(v: Vec2, reference: Vec2, p: Vec2, q: Vec2, u: Vec2, n: Vec2, sigma: f64) -> f64 {
    let first = v.dot(n) * (reference - p).dot(v) * sigma;
    let w = v * v.dot(u) - (u * v.dot(u)) * v.dot(u);
    let second = (q - p).cross(w) * sigma;
    second + first
}

/// The two terms of a scale component in `parametric_derivative` for the scale direction `v`: (v·u)·((ref − P)·v),
/// then the sum with (Q − P)·(v·(v·u) − (u·(v·u))·(v·u)). O(1).
fn foot_scale_terms(v: Vec2, reference: Vec2, p: Vec2, q: Vec2, u: Vec2) -> f64 {
    let first = v.dot(u) * (reference - p).dot(v);
    let w = v * v.dot(u) - (u * v.dot(u)) * v.dot(u);
    let second = (q - p).dot(w);
    second + first
}

/// `flip_derivatives(a, b, s)` (0x3d28e0): the components 0 and 1 of `a`, the six components of `b`, and +24 of `b`
/// multiply by s. O(1).
fn flip_derivatives(a: &mut ParametricDerivatives, b: &mut ParametricDerivatives, s: i32) {
    let s = f64::from(s);
    a.end.values[0] *= s;
    a.end.values[1] *= s;
    for value in &mut b.end.values {
        *value *= s;
    }
    // The original multiplies s · +24. The product gives the same bits in the two orders.
    b.parameter *= s;
}

/// The divisions at the end of the parametric case of an end: the angle component 2 by the angle scale (+40), then
/// the scale components (the component 4 for the kind 3, the component 3 for the kinds 1 to 3). O(1).
fn divide_by_angle_scale(d: &mut ParametricDerivatives, end: &ParametricEnd, scale: Scalability) {
    d.end.values[2] /= end.angle_scale;
    match scale.kind {
        3 => {
            d.end.values[4] /= end.angle_scale;
            d.end.values[3] /= end.angle_scale;
        }
        1 | 2 => d.end.values[3] /= end.angle_scale,
        _ => {}
    }
}

/// The radius derivative of a circle end in `dm_parametric_derivatives` (the labels 71 and 75), with the circle root
/// `root` and its signs (s1, s2, s3). O(1).
///
/// For the circle `first` of the end 1 (`circle_is_first`), its component 2 becomes s1·s3 for a minimum-distance
/// root, else s1 and then `flip_derivatives(first, other, s3)`. For the end 2, the component 2 becomes s2·(−s3), else
/// −s2 and `flip_derivatives(circle, other, s3)`.
fn circle_radius_derivative(
    circle: &mut ParametricDerivatives,
    other: &mut ParametricDerivatives,
    root: CircleRoot,
    circle_is_first: bool,
) {
    let [s1, s2, s3] = root.signs();
    if root.is_minimum_distance() {
        circle.end.values[2] = f64::from(if circle_is_first { s1 * s3 } else { s2 * -s3 });
    } else {
        circle.end.values[2] = f64::from(if circle_is_first { s1 } else { -s2 });
        flip_derivatives(circle, other, s3);
    }
}

/// `DCM2_derivatives::dm_parametric_derivatives(ng1, ng2, c1, c2, p1, p2, ρ, data, s1, s2)` (0x3e3cc0): the
/// derivatives of the dimension row of a parametric row. `data_root` is the root of the dimension data (`root(1)`,
/// +104), and `root` the circle root of the d node (`circle_root(1)`). O(1).
///
/// The two ends start with [`zero_parametric_derivatives`]. The case of a point or a circle (the types 0, 2, and 12)
/// with a parametric geometry, in the two orders, with Q the point, P, P′, and P″ the curve data of the parametric
/// end, (u, κ) of `unit_tangent`, n = (u.y, −u.x), w = Q − P, σ = 1 for the data root 2 (else −1), and
/// σ′ = −σ:
///
/// 1. If the help parameter of the parametric end is not locked at a discontinuity with the side 2, the point gets
///    σ′·n (σ·n for the order parametric, point), the parametric end gets σ·n (σ′·n), and its angle component
///    (σ·(Q − ref))·u (((ref − Q)·u)·σ′). +24 of the parametric end is (σ′·w) × κ (w·(κ.y, −κ.x)·σ′), and +32
///    its step limit (`parameter_limit`).
/// 2. Else, with m = `normalise(w)`, the point gets m (−m) and the parametric end −m (m), its angle component
///    (Q − ref) × m, and +24 becomes 1.0.
/// 3. Then the radii derivatives ([`radii_derivatives`]) give the components 3 and 4: (w·(t.y, −t.x) − p·n)·σ′ for
///    each radius, and `divide_by_angle_scale`.
/// 4. A circle end gets its radius derivative (`circle_radius_derivative`).
///
/// The scale kinds 1 to 3 add their terms to the components 3 and 4. A line with a parametric geometry, in the two
/// orders, gets the derivatives of the decompiled lines 690 to 1205 (the line first) or 1837 to 2083 (the line second).
/// Two parametric geometries get the derivatives of `two_parametric` (the decompiled lines 2529 to 3323).
///
/// # Panics
///
/// For a line with a geometry that is not parametric, for the types more than 21, and for an offset geometry.
#[must_use]
pub fn dm_parametric_derivatives(
    first: EndInput<'_>,
    second: EndInput<'_>,
    root: CircleRoot,
    data_root: i32,
    ctx: &ParametricContext,
) -> [ParametricDerivatives; 2] {
    let mut d1 = zero_parametric_derivatives(first.end, ctx.linear, ctx.angular);
    let mut d2 = zero_parametric_derivatives(second.end, ctx.linear, ctx.angular);
    match (class(first.end.kind), class(second.end.kind)) {
        (Class::Point, Class::Parametric) => {
            point_and_parametric(first, second, data_root, ctx, [&mut d1, &mut d2]);
            if first.end.kind == 2 {
                circle_radius_derivative(&mut d1, &mut d2, root, true);
            }
        }
        (Class::Parametric, Class::Point) => {
            parametric_and_point(first, second, data_root, ctx, [&mut d1, &mut d2]);
            if second.end.kind == 2 {
                circle_radius_derivative(&mut d2, &mut d1, root, false);
            }
        }
        (Class::Line, Class::Parametric) => line_and_parametric(first, second, data_root, ctx, [&mut d1, &mut d2]),
        (Class::Line, _) => panic!(
            "the case of a line with a geometry that is not parametric of dm_parametric_derivatives (0x3e3cc0) is not \
             in the slice"
        ),
        (Class::Parametric, Class::Line) => parametric_and_line(first, second, data_root, ctx, [&mut d1, &mut d2]),
        (Class::Parametric, Class::Parametric) => {
            two_parametric(first, second, data_root, ctx, [&mut d1, &mut d2]);
        }
        (a, b) => panic!(
            "dm_parametric_derivatives (0x3e3cc0) of the types {} ({a:?}) and {} ({b:?}) is not in the slice",
            first.end.kind, second.end.kind
        ),
    }
    [d1, d2]
}

/// The case of a point or a circle `first` with a parametric `second` of [`dm_parametric_derivatives`] (the decompiled
/// lines 1211 to 1826, then the labels 22, 26, and 70). O(1).
fn point_and_parametric(
    first: EndInput<'_>,
    second: EndInput<'_>,
    data_root: i32,
    ctx: &ParametricContext,
    [d1, d2]: [&mut ParametricDerivatives; 2],
) {
    let e2 = second.end;
    let curve = second.curve;
    let reference = e2.reference;
    let p = curve.point;
    let q = point_value(first.end);
    let sigma = if data_root == 2 { 1.0 } else { -1.0 };
    let sigma_prime = if data_root == 2 { -1.0 } else { 1.0 };
    let (u, kappa, length) = unit_tangent(curve, ctx.zero);
    let n = perp(u);
    let w = q - p;
    if second.parameter.locked && second.parameter.side == 2 {
        let m = normalise(w);
        (d1.end.values[0], d1.end.values[1]) = (m.x, m.y);
        (d2.end.values[0], d2.end.values[1]) = (-m.x, -m.y);
        d2.end.values[2] = (q - reference).cross(m);
        match second.scale.kind {
            1 => d2.end.values[3] = (reference - p).dot(m),
            3 => {
                d2.end.values[3] = 0.0;
                d2.end.values[4] = 0.0;
            }
            2 => d2.end.values[3] = 0.0,
            _ => {}
        }
        d2.parameter = 1.0;
    } else {
        (d1.end.values[0], d1.end.values[1]) = (n.x * sigma_prime, sigma_prime * n.y);
        (d2.end.values[0], d2.end.values[1]) = (n.x * sigma, sigma * n.y);
        d2.end.values[2] = ((q - reference) * sigma).dot(u);
        let v = second.scale.vector;
        match second.scale.kind {
            2 => d2.end.values[3] = scale_terms(v, reference, p, q, u, n, sigma_prime),
            3 => {
                d2.end.values[3] = scale_terms(v, reference, p, q, u, n, sigma_prime);
                d2.end.values[4] = scale_terms(perp(v), reference, p, q, u, n, sigma_prime);
            }
            1 => d2.end.values[3] = ((reference - p) * sigma_prime).cross(u),
            _ => {}
        }
        d2.parameter = (w * sigma_prime).cross(kappa);
        d2.parameter_limit = parameter_limit(e2, curve.second, length, ctx.zero);
    }
    if let Some(r) = radii_derivatives(e2, curve.t) {
        d2.end.values[3] = (w.dot(perp(r.tangent_major)) - r.point_major.dot(n)) * sigma_prime;
        d2.end.values[4] = (w.dot(perp(r.tangent_minor)) - r.point_minor.dot(n)) * sigma_prime;
    }
    assert_no_offset(e2, "dm_parametric_derivatives (0x3e3cc0)");
    divide_by_angle_scale(d2, e2, second.scale);
}

/// The case of a parametric `first` with a point or a circle `second` of [`dm_parametric_derivatives`] (the decompiled
/// lines 2087 to 2527, then the labels 245 and 64). O(1).
fn parametric_and_point(
    first: EndInput<'_>,
    second: EndInput<'_>,
    data_root: i32,
    ctx: &ParametricContext,
    [d1, d2]: [&mut ParametricDerivatives; 2],
) {
    let e1 = first.end;
    let curve = first.curve;
    let reference = e1.reference;
    let p = curve.point;
    let q = point_value(second.end);
    let sigma = if data_root == 2 { 1.0 } else { -1.0 };
    let sigma_prime = if data_root == 2 { -1.0 } else { 1.0 };
    let (u, kappa, length) = unit_tangent(curve, ctx.zero);
    let n = perp(u);
    let w = q - p;
    if first.parameter.locked && first.parameter.side == 2 {
        let m = normalise(w);
        (d1.end.values[0], d1.end.values[1]) = (-m.x, -m.y);
        d1.end.values[2] = (q - reference).cross(m);
        match first.scale.kind {
            1 => d1.end.values[3] = (reference - p).dot(m),
            3 => {
                d1.end.values[4] = 0.0;
                d1.end.values[3] = 0.0;
            }
            2 => d1.end.values[3] = 0.0,
            _ => {}
        }
        d1.parameter = 1.0;
        (d2.end.values[0], d2.end.values[1]) = (m.x, m.y);
    } else {
        (d1.end.values[0], d1.end.values[1]) = (n.x * sigma, sigma * n.y);
        (d2.end.values[0], d2.end.values[1]) = (n.x * sigma_prime, sigma_prime * n.y);
        d1.end.values[2] = (reference - q).dot(u) * sigma_prime;
        let v = first.scale.vector;
        match first.scale.kind {
            2 => d1.end.values[3] = scale_terms(v, reference, p, q, u, n, sigma_prime),
            3 => {
                d1.end.values[3] = scale_terms(v, reference, p, q, u, n, sigma_prime);
                d1.end.values[4] = scale_terms(perp(v), reference, p, q, u, n, sigma_prime);
            }
            1 => d1.end.values[3] = (reference - p).cross(u) * sigma_prime,
            _ => {}
        }
        d1.parameter = w.dot(perp(kappa)) * sigma_prime;
        d1.parameter_limit = parameter_limit(e1, curve.second, length, ctx.zero);
    }
    if let Some(r) = radii_derivatives(e1, curve.t) {
        d1.end.values[3] = (w.dot(perp(r.tangent_major)) - r.point_major.dot(n)) * sigma_prime;
        d1.end.values[4] = (w.dot(perp(r.tangent_minor)) - r.point_minor.dot(n)) * sigma_prime;
    }
    assert_no_offset(e1, "dm_parametric_derivatives (0x3e3cc0)");
    divide_by_angle_scale(d1, e1, first.scale);
}

/// The two terms of a scale component of the first end in [`two_parametric`] for the scale direction `v`: the first
/// is ((v·n)·((P1 − ref1)·v))·σ′, the second is ((P1 − P2) × (v·(v·u) − (u·(v·u))·(v·u)))·σ′. The result is the
/// second plus the first (the decompiled lines 2610 thru 2734). O(1).
#[allow(clippy::too_many_arguments)]
fn two_parametric_scale_terms(v: Vec2, reference: Vec2, p1: Vec2, p2: Vec2, u: Vec2, n: Vec2, sigma_prime: f64) -> f64 {
    let first = v.dot(n) * (p1 - reference).dot(v) * sigma_prime;
    let w = v * v.dot(u) - (u * v.dot(u)) * v.dot(u);
    let second = (p1 - p2).cross(w) * sigma_prime;
    second + first
}

/// The case of two parametric geometries of [`dm_parametric_derivatives`] (the decompiled lines 2529 to 3323, then the
/// labels 134 and 64). O(1).
///
/// With P1, P1′, P1″ and P2, P2′, P2″ the curve data of the two ends, ref1 and ref2 their reference points, (u, κ,
/// l) = `unit_tangent` of the first end, n = (u.y, −u.x), σ = 1 for the data root 2 (else −1), and σ′ = −σ:
///
/// 1. If neither help parameter is locked at a discontinuity with the side 2:
///    - The first end gets σ′·n and the angle component (σ′·(P2 − ref1))·u. Its scale kinds 2 and 3 give
///      [`two_parametric_scale_terms`] for the scale vector v (and (v.y, −v.x)), and the kind 1 gives
///      (σ′·(P1 − ref1)) × u.
///    - The second end gets the negated components 0 and 1 of the first end, and the angle component
///      (σ′·(ref2 − P2))·u. Its scale kind 1 gives (σ′·(ref2 − P2)) × u, the kind 2 gives
///      ((v·n)·((ref2 − P2)·v))·σ′, and the kind 3 gives nothing.
///    - +24 of the first end is (σ′·(P1 − P2))·(κ.y, −κ.x), and +32 is `parameter_limit` with l. +24 of the second
///      end is (σ·P2′)·n, and +32 is `parameter_limit` with |P2′|.
///    - The radii derivatives of the first end give ((dP/da)·n + (P1 − P2)·(t.y, −t.x))·σ′ for each radius, and
///      those of the second end give (σ·dP/da)·n.
/// 2. Else, with m = `normalise(P2 − P1)`:
///    - The first end gets −m and the angle component (P2 − ref1) × m. Its scale kinds 2 and 3 give zero
///      components, and the kind 1 gives (P1 − ref1)·`normalise(P1 − P2)`. +24 of a first end that is not locked
///      is (−m)·P1′.
///    - The second end gets m and the angle component (P1 − ref2) × `normalise(P1 − P2)`. The scale kinds of the
///      second end write the components of the first end, as the original does (the vector +88 of `a1` at
///      0x3e3cc0, decompiled lines 3073 thru 3114): the kinds 2 and 3 give zero components, and the kind 1 gives
///      (ref2 − P2)·`normalise(P1 − P2)` for the component 3. +24 of a second end that is not locked is m·P2′.
///    - The radii derivatives give (−m)·dP/da for the first end and m·dP/da for the second end.
/// 3. `divide_by_angle_scale` of the second end, then of the first end.
///
/// # Panics
///
/// For an offset geometry (`offset_derivatives`, task N.3), and for the panics of [`radii_derivatives`].
fn two_parametric(
    first: EndInput<'_>,
    second: EndInput<'_>,
    data_root: i32,
    ctx: &ParametricContext,
    [d1, d2]: [&mut ParametricDerivatives; 2],
) {
    let (e1, e2) = (first.end, second.end);
    let (c1, c2) = (first.curve, second.curve);
    let (ref1, ref2) = (e1.reference, e2.reference);
    let (p1, p2) = (c1.point, c2.point);
    let (u, kappa, length) = unit_tangent(c1, ctx.zero);
    let n = perp(u);
    let (sigma, sigma_prime) = if data_root == 2 { (1.0, -1.0) } else { (-1.0, 1.0) };
    let locked = |p: ParameterState| p.locked && p.side == 2;
    let (locked1, locked2) = (locked(first.parameter), locked(second.parameter));
    if !locked1 && !locked2 {
        (d1.end.values[0], d1.end.values[1]) = (n.x * sigma_prime, sigma_prime * n.y);
        d1.end.values[2] = ((p2 - ref1) * sigma_prime).dot(u);
        let v = first.scale.vector;
        match first.scale.kind {
            2 => d1.end.values[3] = two_parametric_scale_terms(v, ref1, p1, p2, u, n, sigma_prime),
            3 => {
                d1.end.values[3] = two_parametric_scale_terms(v, ref1, p1, p2, u, n, sigma_prime);
                d1.end.values[4] = two_parametric_scale_terms(perp(v), ref1, p1, p2, u, n, sigma_prime);
            }
            1 => d1.end.values[3] = ((p1 - ref1) * sigma_prime).cross(u),
            _ => {}
        }
        (d2.end.values[0], d2.end.values[1]) = (-d1.end.values[0], -d1.end.values[1]);
        d2.end.values[2] = ((ref2 - p2) * sigma_prime).dot(u);
        let v = second.scale.vector;
        match second.scale.kind {
            1 => d2.end.values[3] = ((ref2 - p2) * sigma_prime).cross(u),
            2 => d2.end.values[3] = v.dot(n) * (ref2 - p2).dot(v) * sigma_prime,
            _ => {}
        }
        d1.parameter = ((p1 - p2) * sigma_prime).dot(perp(kappa));
        d1.parameter_limit = parameter_limit(e1, c1.second, length, ctx.zero);
        d2.parameter = (c2.first * sigma).dot(n);
        d2.parameter_limit = parameter_limit(e2, c2.second, c2.first.length(), ctx.zero);
        if let Some(r) = radii_derivatives(e1, c1.t) {
            d1.end.values[3] = (r.point_major.dot(n) + (p1 - p2).dot(perp(r.tangent_major))) * sigma_prime;
            d1.end.values[4] = (r.point_minor.dot(n) + (p1 - p2).dot(perp(r.tangent_minor))) * sigma_prime;
        }
        if let Some(r) = radii_derivatives(e2, c2.t) {
            d2.end.values[3] = (r.point_major * sigma).dot(n);
            d2.end.values[4] = (r.point_minor * sigma).dot(n);
        }
    } else {
        let m = normalise(p2 - p1);
        (d1.end.values[0], d1.end.values[1]) = (-m.x, -m.y);
        d1.end.values[2] = (p2 - ref1).cross(normalise(p2 - p1));
        match first.scale.kind {
            2 => d1.end.values[3] = 0.0,
            3 => {
                d1.end.values[4] = 0.0;
                d1.end.values[3] = 0.0;
            }
            1 => d1.end.values[3] = (p1 - ref1).dot(normalise(p1 - p2)),
            _ => {}
        }
        if !locked1 {
            d1.parameter = (-m).dot(c1.first);
        }
        (d2.end.values[0], d2.end.values[1]) = (m.x, m.y);
        d2.end.values[2] = (p1 - ref2).cross(normalise(p1 - p2));
        match second.scale.kind {
            2 => d1.end.values[3] = 0.0,
            3 => {
                d1.end.values[4] = 0.0;
                d1.end.values[3] = 0.0;
            }
            1 => d1.end.values[3] = (ref2 - p2).dot(normalise(p1 - p2)),
            _ => {}
        }
        if !locked2 {
            d2.parameter = m.dot(c2.first);
        }
        if let Some(r) = radii_derivatives(e1, c1.t) {
            let k = normalise(p2 - p1);
            d1.end.values[3] = (-k).dot(r.point_major);
            d1.end.values[4] = (-k).dot(r.point_minor);
        }
        if let Some(r) = radii_derivatives(e2, c2.t) {
            let k = normalise(p2 - p1);
            d2.end.values[3] = k.dot(r.point_major);
            d2.end.values[4] = k.dot(r.point_minor);
        }
    }
    assert_no_offset(e1, "dm_parametric_derivatives (0x3e3cc0)");
    assert_no_offset(e2, "dm_parametric_derivatives (0x3e3cc0)");
    divide_by_angle_scale(d2, e2, second.scale);
    divide_by_angle_scale(d1, e1, first.scale);
}

/// The step limit +32 of the help parameter in the two line cases of [`dm_parametric_derivatives`]:
/// (0.5·range)·S_p if |P″| ≤ `zero`, else ((m·0.5)/|P″|)·S_p, with m the length of P′ that the case selects. O(1).
fn line_parameter_limit(end: &ParametricEnd, second: Vec2, m: f64, zero: f64) -> f64 {
    let l = second.length();
    if l <= zero {
        0.5 * end.range * end.parameter_scale
    } else {
        m * 0.5 / l * end.parameter_scale
    }
}

/// The case of a line `first` with a parametric `second` of [`dm_parametric_derivatives`] (the decompiled lines 690
/// to 1205, then the labels 52 and 74). O(1).
///
/// With d the direction of the line (slot 52), P, P′, and P″ the curve data of the parametric end, and σ = −1 for
/// the data root 1 (else 1, and the root becomes −1):
///
/// 1. The line gets σ for its component 0 (−σ with the byte +120) and ((P − ref1)·σ)·d for its angle component.
/// 2. The parametric end gets (σ·d.y, root·d.x) and the angle component (σ·d)·(P − ref2). The scale kinds give the
///    component 3 (and 4): (v × d)·(((P − ref2)·v)·σ) for the scale vector v (and its turn (v.y, −v.x)), or
///    ((P − ref2)·σ) × d for the kind 1.
/// 3. +24 of the parametric end is (σ·P′) × d. With m = 1.0 if |P′| < 10ε (`cmpltsd`), else |P′|, +32 is
///    [`line_parameter_limit`].
/// 4. The radii derivatives give the components 3 and 4: (σ·dP/da) × d and (σ·dP/db) × d.
/// 5. The angle component of the line divides by its angle scale, and the parametric end gets `divide_by_angle_scale`.
fn line_and_parametric(
    first: EndInput<'_>,
    second: EndInput<'_>,
    data_root: i32,
    ctx: &ParametricContext,
    [d1, d2]: [&mut ParametricDerivatives; 2],
) {
    let e1 = first.end;
    let e2 = second.end;
    let (_, d) = line_value(e1);
    let curve = second.curve;
    let p = curve.point;
    let (sigma, root) = if data_root == 1 { (-1.0, 1.0) } else { (1.0, -1.0) };
    d1.end.values[0] = if e1.reversed { -sigma } else { sigma };
    d1.end.values[1] = ((p - e1.reference) * sigma).dot(d);
    d2.end.values[0] = sigma * d.y;
    d2.end.values[1] = root * d.x;
    let w = p - e2.reference;
    d2.end.values[2] = (d * sigma).dot(w);
    let v = second.scale.vector;
    match second.scale.kind {
        2 => d2.end.values[3] = v.cross(d) * (w.dot(v) * sigma),
        3 => {
            d2.end.values[3] = v.cross(d) * (w.dot(v) * sigma);
            let t = perp(v);
            d2.end.values[4] = t.cross(d) * (w.dot(t) * sigma);
        }
        1 => d2.end.values[3] = (w * sigma).cross(d),
        _ => {}
    }
    let l = curve.first.length();
    let m = if l < ctx.zero { 1.0 } else { l };
    d2.parameter = (curve.first * sigma).cross(d);
    d2.parameter_limit = line_parameter_limit(e2, curve.second, m, ctx.zero);
    if let Some(r) = radii_derivatives(e2, curve.t) {
        d2.end.values[3] = (r.point_major * sigma).cross(d);
        d2.end.values[4] = (r.point_minor * sigma).cross(d);
    }
    assert_no_offset(e2, "dm_parametric_derivatives (0x3e3cc0)");
    d1.end.values[1] /= e1.angle_scale;
    divide_by_angle_scale(d2, e2, second.scale);
}

/// The case of a parametric `first` with a line `second` of [`dm_parametric_derivatives`] (the decompiled lines 1837
/// to 2083, then the labels 140 and 64). O(1).
///
/// With d the direction of the line (slot 52), P, P′, and P″ the curve data of the parametric end, and (a, b, σ) =
/// (1, −1, −1) for the data root 1, else (−1, 1, 1):
///
/// 1. The parametric end gets (b·d.y, a·d.x) and the angle component (σ·d)·(P − ref1). The scale kinds give the
///    component 3 (and 4) as in [`line_and_parametric`].
/// 2. The line gets σ for its component 0 (−σ with the byte +120) and ((P − ref2)·d)·σ for its angle component.
/// 3. +24 of the parametric end is (σ·P′) × d. With m = |P′| if |P′| ≥ 10ε (`cmpgesd`, thus a NaN gives 1.0), else
///    1.0, +32 is [`line_parameter_limit`].
/// 4. The radii derivatives give the components 3 and 4: (σ·dP/da) × d and (σ·dP/db) × d.
/// 5. The angle component of the line divides by its angle scale, and the parametric end gets `divide_by_angle_scale`.
fn parametric_and_line(
    first: EndInput<'_>,
    second: EndInput<'_>,
    data_root: i32,
    ctx: &ParametricContext,
    [d1, d2]: [&mut ParametricDerivatives; 2],
) {
    let e1 = first.end;
    let e2 = second.end;
    let (_, d) = line_value(e2);
    let curve = first.curve;
    let p = curve.point;
    let (a, b, sigma) = if data_root == 1 {
        (1.0, -1.0, -1.0)
    } else {
        (-1.0, 1.0, 1.0)
    };
    d1.end.values[0] = b * d.y;
    d1.end.values[1] = a * d.x;
    let w = p - e1.reference;
    d1.end.values[2] = (d * sigma).dot(w);
    let v = first.scale.vector;
    match first.scale.kind {
        2 => d1.end.values[3] = v.cross(d) * (w.dot(v) * sigma),
        3 => {
            d1.end.values[3] = v.cross(d) * (w.dot(v) * sigma);
            let t = perp(v);
            d1.end.values[4] = t.cross(d) * (w.dot(t) * sigma);
        }
        1 => d1.end.values[3] = (w * sigma).cross(d),
        _ => {}
    }
    d2.end.values[0] = if e2.reversed { -sigma } else { sigma };
    d2.end.values[1] = (p - e2.reference).dot(d) * sigma;
    let l = curve.first.length();
    let m = if l >= ctx.zero { l } else { 1.0 };
    d1.parameter = (curve.first * sigma).cross(d);
    d1.parameter_limit = line_parameter_limit(e1, curve.second, m, ctx.zero);
    if let Some(r) = radii_derivatives(e1, curve.t) {
        d1.end.values[3] = (r.point_major * sigma).cross(d);
        d1.end.values[4] = (r.point_minor * sigma).cross(d);
    }
    assert_no_offset(e1, "dm_parametric_derivatives (0x3e3cc0)");
    d2.end.values[1] /= e2.angle_scale;
    divide_by_angle_scale(d1, e1, first.scale);
}

/// The flags of `parametric_derivative` (0x777ff0) and `parametric_residual` (0x77ab90).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct FootFlags {
    /// a5: the row has three rows, or the two ends are alias parametrics
    pub both: bool,
    /// a6: the help parameter of the other end is locked with the side 2
    pub locked_other: bool,
    /// a7: the help parameter of the parametric end is locked with the side 2
    pub locked: bool,
    /// The flag word +120 of the dimension data (the byte +120 with the bit 0x40 for `fa_para_derivative`)
    pub data_flags: u32,
}

/// `DCM2_derivatives::parametric_derivative(ng1, ng2, c1, c2, a5, a6, a7, s1, s2, data)` (0x777ff0): the derivatives
/// of the row of the help parameter of the parametric end `first` (the foot of the perpendicular from `second`). O(1).
///
/// The two ends start with [`zero_parametric_derivatives`]. With P, P′, P″ the curve data of `first`, (u, κ) of
/// `unit_tangent`, n = (u.y, −u.x), and Q the point or the centre of `second`:
///
/// 1. `first` gets −u and `second` gets u. +24 of `first` is (Q − P)·κ − P′·u, and +32 its step limit:
///    (S_p·0.5)·range if |P″| ≤ 10ε, else ((S_p·0.5)·|P′|)/|P″|.
/// 2. The angle component of `first` is (Q − ref)·n. The scale kinds add their terms (`foot_scale_terms`).
/// 3. The radii derivatives give the components 3 and 4: (Q − P)·t − p·u for each radius.
/// 4. The angle component and the scale components divide by the angle scale (+40).
///
/// A line `second` takes `foot_on_line`, and a parametric `second` takes `foot_on_parametric`. The bit 0x40 of the
/// byte +120 of the data gives the fixed-angle derivatives of `fa_para_derivative` (0x4c19d0).
///
/// # Panics
///
/// For a `first` that is not parametric, and for an offset geometry.
#[must_use]
pub fn parametric_derivative(
    first: EndInput<'_>,
    second: EndInput<'_>,
    flags: FootFlags,
    ctx: &ParametricContext,
) -> [ParametricDerivatives; 2] {
    if flags.data_flags & FIXED_ANGLE_FLAG != 0 {
        return fa_para_derivative(first, second, flags, ctx);
    }
    let e1 = first.end;
    assert!(
        class(e1.kind) == Class::Parametric,
        "parametric_derivative (0x777ff0) of the type {} as the first end is not in the slice",
        e1.kind
    );
    let mut d1 = zero_parametric_derivatives(e1, ctx.linear, ctx.angular);
    let mut d2 = zero_parametric_derivatives(second.end, ctx.linear, ctx.angular);
    let curve = first.curve;
    let p = curve.point;
    let (u, kappa, length) = unit_tangent(curve, ctx.zero);
    let n = perp(u);
    let reference = e1.reference;
    match class(second.end.kind) {
        Class::Point => {
            let q = point_value(second.end);
            (d1.end.values[0], d1.end.values[1]) = (-u.x, -u.y);
            (d2.end.values[0], d2.end.values[1]) = (u.x, u.y);
            d1.parameter = (q - p).dot(kappa) - curve.first.dot(u);
            let l = curve.second.length();
            d1.parameter_limit = if l <= ctx.zero {
                e1.parameter_scale * 0.5 * e1.range
            } else {
                e1.parameter_scale * 0.5 * length / l
            };
            d1.end.values[2] = (q - reference).dot(n);
            let v = first.scale.vector;
            match first.scale.kind {
                2 => d1.end.values[3] = foot_scale_terms(v, reference, p, q, u),
                3 => {
                    d1.end.values[3] = foot_scale_terms(v, reference, p, q, u);
                    d1.end.values[4] = foot_scale_terms(perp(v), reference, p, q, u);
                }
                1 => d1.end.values[3] = (reference - p).dot(u),
                _ => {}
            }
            if let Some(r) = radii_derivatives(e1, curve.t) {
                d1.end.values[3] = (q - p).dot(r.tangent_major) - r.point_major.dot(u);
                d1.end.values[4] = (q - p).dot(r.tangent_minor) - r.point_minor.dot(u);
            }
            assert_no_offset(e1, "parametric_derivative (0x777ff0)");
            divide_by_angle_scale(&mut d1, e1, first.scale);
        }
        Class::Line => foot_on_line(first, second, ctx, (u, kappa, length), [&mut d1, &mut d2]),
        Class::Parametric => foot_on_parametric(first, second, flags, ctx, (u, kappa, length), [&mut d1, &mut d2]),
        Class::Other => divide_by_angle_scale(&mut d1, e1, first.scale),
    }
    [d1, d2]
}

/// The angle π + 0.01 (the double at 0xb92ce0) of the fixed-angle residuals.
const FA_UPPER: f64 = f64::from_bits(0x4009_3676_358B_DB2C);
/// The angle −(π − 0.01) (the double at 0xb92ce8) of the fixed-angle residuals.
const FA_LOWER: f64 = f64::from_bits(0xC009_0D80_72FC_7F04);
/// The bit of the byte +120 of the dimension data for the measured side, which the fixed-angle residuals read.
const MEASURED_SIDE_FLAG: u32 = 0x10;

/// The reference angle of a fixed-angle residual: the angle `a` of the other end, plus π (the double at 0xb879c0)
/// if the measured side (bit 0x10 of the byte +120 of the data) is clear, then minus 2π (0xb88090) if that sum is
/// more than π + 0.01 (`comisd` with `jbe`). O(1).
fn fa_reference(a: f64, data_flags: u32) -> f64 {
    if data_flags & MEASURED_SIDE_FLAG != 0 {
        return a;
    }
    let b = a + core::f64::consts::PI;
    if crate::branch::jbe(b, FA_UPPER) { b } else { b - TAU }
}

/// The wrap of a fixed-angle residual `r`: minus 2π if r > π + 0.01 (`comisd` with `ja`), then plus 2π if
/// −(π − 0.01) > r (`comisd` with `jbe`). O(1).
fn fa_wrap(r: f64) -> f64 {
    let r = if crate::branch::jbe(r, FA_UPPER) { r } else { r - TAU };
    if crate::branch::jbe(FA_LOWER, r) { r } else { r + TAU }
}

/// `x` if 10ε < x (`cmpltsd`, or `cmpnltsd` with the operands in the other order, and `blendvpd`), else 1.0. Thus a
/// NaN gives 1.0. O(1).
fn fa_divisor(x: f64, zero: f64) -> f64 {
    if zero < x { x } else { 1.0 }
}

/// The length l = |P′| of the curve data `c` and its square for the fixed-angle derivatives: (l, l²) if l > 10ε
/// (`comisd` with `jbe`), else (1.0, 1.0). O(1).
fn fa_length(c: &CurveData, zero: f64) -> (f64, f64) {
    let l = c.first.length();
    if l > zero { (l, l * l) } else { (1.0, 1.0) }
}

/// `DCM2_derivatives::fa_para_residual(g2, c1, c2, a4, a5, a6, data)` (0x4c1740): the fixed-angle residual of the row
/// of the help parameter of the parametric end `first`, for the bit 0x40 of the byte +120 of the data. O(1).
///
/// With the angles (`D3U_vec2::argument`) of [`fa_reference`] and [`fa_wrap`], and S the angle scale S/(2π) of the
/// derivative scales, by the type of `second`:
///
/// - A line with the direction d (slot 52): `fa_wrap`(arg(P1′) − `fa_reference`(arg(d)))·S.
/// - A circle with the centre C: `fa_wrap`(arg(P1′) − `fa_reference`(arg((C − P1).y, −(C − P1).x)))·S, with
///   `D3U_vec2::operator!`.
/// - A parametric end: 0.0·S with a5 (`locked_other`). Without a4 (`both`), or with a6 (`locked`): w = (P2 − P1)·P1′,
///   divided by |P1′| if |P1′| > 10ε (`comisd` with `jbe`), with no angle scale. Else `fa_wrap`(arg(P2′) −
///   `fa_reference`(arg(P1′)))·S.
/// - Each other type (also a point) gives 0.0·S.
fn fa_para_residual(first: EndInput<'_>, second: EndInput<'_>, flags: FootFlags, ctx: &ParametricContext) -> f64 {
    let c1 = first.curve;
    let s = ctx.angle_scale;
    let reference = |a: f64| fa_reference(a, flags.data_flags);
    match second.end.kind {
        1 => {
            let (_, d) = line_value(second.end);
            fa_wrap(c1.first.argument() - reference(d.argument())) * s
        }
        2 | 12 => {
            let a = c1.first.argument();
            let r = reference(perp(point_value(second.end) - c1.point).argument());
            fa_wrap(a - r) * s
        }
        3..=6 | 18..=21 => {
            if flags.locked_other {
                0.0 * s
            } else if !flags.both || flags.locked {
                let l = c1.first.length();
                let r = (second.curve.point - c1.point).dot(c1.first);
                if l > ctx.zero { r / l } else { r }
            } else {
                let r = reference(c1.first.argument());
                fa_wrap(second.curve.first.argument() - r) * s
            }
        }
        _ => 0.0 * s,
    }
}

/// `DCM2_derivatives::fa_para_derivative(ng1, ng2, c1, c2, a5, a6, a7, s1, s2)` (0x4c19d0): the fixed-angle
/// derivatives of the row of the help parameter of the parametric end `first`, for the bit 0x40 of the byte +120 of
/// the data. O(1).
///
/// The two ends start with [`zero_parametric_derivatives`]. Then, by the type of `second`:
///
/// - A line: [`fa_para_line_derivative`], and the component 1 of the line divides by its angle scale (+40).
/// - A circle: [`fa_para_circ_derivative`].
/// - A parametric end: no derivative with a6 (`locked_other`). Else [`fa_para_para_lock_derivative`] without a5
///   (`both`) or with a7 (`locked`), and [`fa_para_para_derivative`] with a5 and no a7. The component 2 of `second`
///   divides by its angle scale, and also its component 3 for the scale kind 1.
/// - Each other type (also a point): no derivative.
///
/// The component 2 of `first` divides by its angle scale, and also its component 3 for the scale kind 1. Then, except
/// for `fa_para_para_lock_derivative`, +24 and the six components of the two ends multiply by the angle scale S/(2π)
/// of the derivative scales.
///
/// # Panics
///
/// For the panics of the four cases.
fn fa_para_derivative(
    first: EndInput<'_>,
    second: EndInput<'_>,
    flags: FootFlags,
    ctx: &ParametricContext,
) -> [ParametricDerivatives; 2] {
    let (e1, e2) = (first.end, second.end);
    let mut d1 = zero_parametric_derivatives(e1, ctx.linear, ctx.angular);
    let mut d2 = zero_parametric_derivatives(e2, ctx.linear, ctx.angular);
    let scaled = match e2.kind {
        1 => {
            fa_para_line_derivative(first, ctx, [&mut d1, &mut d2]);
            d2.end.values[1] /= e2.angle_scale;
            true
        }
        2 | 12 => {
            fa_para_circ_derivative(first, second, ctx, [&mut d1, &mut d2]);
            true
        }
        3..=6 | 18..=21 => {
            let mut scaled = flags.locked_other;
            if !flags.locked_other {
                if !flags.both || flags.locked {
                    fa_para_para_lock_derivative(first, second, ctx, flags.locked, [&mut d1, &mut d2]);
                } else {
                    scaled = true;
                    fa_para_para_derivative(first, second, ctx, [&mut d1, &mut d2]);
                }
            }
            d2.end.values[2] /= e2.angle_scale;
            if second.scale.kind == 1 {
                d2.end.values[3] /= e2.angle_scale;
            }
            scaled
        }
        _ => true,
    };
    d1.end.values[2] /= e1.angle_scale;
    if first.scale.kind == 1 {
        d1.end.values[3] /= e1.angle_scale;
    }
    if scaled {
        let s = ctx.angle_scale;
        d1.parameter *= s;
        d2.parameter *= s;
        for value in d1.end.values.iter_mut().chain(d2.end.values.iter_mut()) {
            // The original multiplies s · value. The product gives the same bits in the two orders.
            *value *= s;
        }
    }
    [d1, d2]
}

/// `DCM2_derivatives::fa_para_line_derivative(ng1, ng2, c1)` (0x4c0880): with (l, q) of [`fa_length`] and q
/// replaced by 1.0 unless q > 10ε (`comisd` with `ja`): the component 2 of `first` and the component 1 of the line
/// are −1.0, and +24 of `first` is (P′ × P″)/q. The radii derivatives give (P′/l) × dT/da for each radius. O(1).
fn fa_para_line_derivative(first: EndInput<'_>, ctx: &ParametricContext, [d1, d2]: [&mut ParametricDerivatives; 2]) {
    let c = first.curve;
    let (l, q) = fa_length(c, ctx.zero);
    let q = if q > ctx.zero { q } else { 1.0 };
    d1.end.values[2] = -1.0;
    d2.end.values[1] = -1.0;
    d1.parameter = c.first.cross(c.second) / q;
    if let Some(r) = radii_derivatives(first.end, c.t) {
        let u = div(c.first, l);
        d1.end.values[3] = u.cross(r.tangent_major);
        d1.end.values[4] = u.cross(r.tangent_minor);
    }
}

/// `DCM2_derivatives::fa_para_circ_derivative(ng1, ng2, c1, s1)` (0x4c02c0): the fixed-angle derivatives of a
/// parametric end `first` and a circle `second` with the centre C (slot 169). O(1).
///
/// With w = C − P, (l, q) of [`fa_length`], q′ = `fa_divisor`(q), and m = `fa_divisor`(|w|·|w|): the circle gets
/// (w.y/m, (−w.x)/m) and `first` the negation. The angle component of `first` is ((ref − C)·w)/m, and the scale kind
/// 1 gives ((C − ref) × (P − ref))/m. +24 of `first` is (P′ × P″)/q′ − (P′ × w)/m. The radii derivatives give
/// (w × dP/da)/m + (P′/l) × dT/da for each radius.
///
/// # Panics
///
/// For an offset geometry (`offset_derivatives`, task N.3), and for the panics of [`radii_derivatives`].
fn fa_para_circ_derivative(
    first: EndInput<'_>,
    second: EndInput<'_>,
    ctx: &ParametricContext,
    [d1, d2]: [&mut ParametricDerivatives; 2],
) {
    let c = first.curve;
    let (p, reference) = (c.point, first.end.reference);
    let centre = point_value(second.end);
    let w = centre - p;
    let (l, q) = fa_length(c, ctx.zero);
    let q = fa_divisor(q, ctx.zero);
    let m = fa_divisor(w.length() * w.length(), ctx.zero);
    d2.end.values[0] = w.y / m;
    d2.end.values[1] = -w.x / m;
    d1.end.values[0] = -d2.end.values[0];
    d1.end.values[1] = -d2.end.values[1];
    d1.end.values[2] = (reference - centre).dot(w) / m;
    if first.scale.kind == 1 {
        d1.end.values[3] = (centre - reference).cross(p - reference) / m;
    }
    d1.parameter = c.first.cross(c.second) / q - c.first.cross(w) / m;
    if let Some(r) = radii_derivatives(first.end, c.t) {
        let u = div(c.first, l);
        d1.end.values[3] = w.cross(r.point_major) / m + u.cross(r.tangent_major);
        d1.end.values[4] = w.cross(r.point_minor) / m + u.cross(r.tangent_minor);
    }
    assert_no_offset(first.end, "fa_para_circ_derivative (0x4c02c0)");
}

/// `DCM2_derivatives::fa_para_para_derivative(ng1, ng2, c1, c2)` (0x4c0ae0): the fixed-angle derivatives of two
/// parametric ends with no lock. O(1).
///
/// With (l1, q1) and (l2, q2) of [`fa_length`] for the two ends, and q′ = `fa_divisor`(q): the angle components are
/// 1.0 for `first` and −1.0 for `second`. +24 of `first` is (−(P1′ × P1″))/q1′, and +24 of `second` is
/// (P2′ × P2″)/q2′. The radii derivatives give (−P1′/l1) × dT/da for `first` and (P2′/l2) × dT/da for `second`.
fn fa_para_para_derivative(
    first: EndInput<'_>,
    second: EndInput<'_>,
    ctx: &ParametricContext,
    [d1, d2]: [&mut ParametricDerivatives; 2],
) {
    let (c1, c2) = (first.curve, second.curve);
    let (l1, q1) = fa_length(c1, ctx.zero);
    let q1 = fa_divisor(q1, ctx.zero);
    let (l2, q2) = fa_length(c2, ctx.zero);
    let q2 = fa_divisor(q2, ctx.zero);
    d1.end.values[2] = 1.0;
    d2.end.values[2] = -1.0;
    d1.parameter = -c1.first.cross(c1.second) / q1;
    d2.parameter = c2.first.cross(c2.second) / q2;
    if let Some(r) = radii_derivatives(first.end, c1.t) {
        let u = -div(c1.first, l1);
        d1.end.values[3] = u.cross(r.tangent_major);
        d1.end.values[4] = u.cross(r.tangent_minor);
    }
    if let Some(r) = radii_derivatives(second.end, c2.t) {
        let u = div(c2.first, l2);
        d2.end.values[3] = u.cross(r.tangent_major);
        d2.end.values[4] = u.cross(r.tangent_minor);
    }
}

/// `DCM2_derivatives::fa_para_para_lock_derivative(ng1, ng2, c1, c2, s1, s2, a7)` (0x4c0f70): the fixed-angle
/// derivatives of two parametric ends with a lock or with no a5. O(1).
///
/// With w = P2 − P1, l = `fa_divisor`(|P1′|), u = P1′/l, n = (u.y, −u.x), and κ = (P1″ − (u·P1″)·u)/l:
///
/// 1. `first` gets −u and `second` gets u. The angle components are (P2 − ref1)·n and (ref2 − P2)·n. The scale kind
///    1 gives (ref1 − P1)·u for `first` and (P2 − ref2)·n for `second`.
/// 2. +24 of `first` is w·κ − P1′·u. Without `locked` (a7), +24 of `second` is P2′·u.
/// 3. The radii derivatives give w·dT/da − dP/da·u for `first` and dP/da·u for `second`.
///
/// # Panics
///
/// For an offset geometry (`offset_derivatives`, task N.3), and for the panics of [`radii_derivatives`].
fn fa_para_para_lock_derivative(
    first: EndInput<'_>,
    second: EndInput<'_>,
    ctx: &ParametricContext,
    locked: bool,
    [d1, d2]: [&mut ParametricDerivatives; 2],
) {
    let (c1, c2) = (first.curve, second.curve);
    let (ref1, ref2) = (first.end.reference, second.end.reference);
    let w = c2.point - c1.point;
    let l = fa_divisor(c1.first.length(), ctx.zero);
    let u = div(c1.first, l);
    let n = perp(u);
    let kappa = div(c1.second - u * u.dot(c1.second), l);
    d1.end.values[0] = -u.x;
    d1.end.values[1] = -u.y;
    d2.end.values[0] = -d1.end.values[0];
    d2.end.values[1] = -d1.end.values[1];
    d1.end.values[2] = (c2.point - ref1).dot(n);
    d2.end.values[2] = (ref2 - c2.point).dot(n);
    if first.scale.kind == 1 {
        d1.end.values[3] = (ref1 - c1.point).dot(u);
    }
    if second.scale.kind == 1 {
        d2.end.values[3] = (c2.point - ref2).dot(n);
    }
    d1.parameter = w.dot(kappa) - c1.first.dot(u);
    if !locked {
        d2.parameter = c2.first.dot(u);
    }
    if let Some(r) = radii_derivatives(first.end, c1.t) {
        d1.end.values[3] = w.dot(r.tangent_major) - r.point_major.dot(u);
        d1.end.values[4] = w.dot(r.tangent_minor) - r.point_minor.dot(u);
    }
    if let Some(r) = radii_derivatives(second.end, c2.t) {
        d2.end.values[3] = r.point_major.dot(u);
        d2.end.values[4] = r.point_minor.dot(u);
    }
    assert_no_offset(first.end, "fa_para_para_lock_derivative (0x4c0f70)");
    assert_no_offset(second.end, "fa_para_para_lock_derivative (0x4c0f70)");
}

/// The step limit +32 of the help parameter of an end in [`foot_on_parametric`]: (S_p·0.5)·range if |P″| ≤ `zero`,
/// else ((S_p·0.5)·m)/|P″|, with m the length of P′ that the case selects. O(1).
fn foot_parameter_limit(end: &ParametricEnd, second: Vec2, m: f64, zero: f64) -> f64 {
    let l = second.length();
    if l <= zero {
        end.parameter_scale * 0.5 * end.range
    } else {
        end.parameter_scale * 0.5 * m / l
    }
}

/// The case of a parametric `second` of [`parametric_derivative`] (the decompiled lines 290 to 657, then the labels
/// 19, 10, and 14): the derivatives of the row of the help parameter of the parametric end `first` for a second
/// parametric end. `tangent` is (u, κ, l) of `unit_tangent` of `first`, n = (u.y, −u.x). With P1, P1′, P1″ and P2,
/// P2′, P2″ the curve data of the two ends, and ref1 and ref2 their reference points. O(1).
///
/// 1. With `locked_other` (a6): no derivative, only the divisions of step 4.
/// 2. With `both` (a5) and no `locked` (a7), with (u2, κ2, l2) = `unit_tangent` of `second`:
///    - +24 of `first` is κ × u2 with the step limit of l, and +24 of `second` is u × κ2 with the step limit of l2.
///    - The angle component of `first` is n × u2, and that of `second` is its negation.
///    - The scale kinds 2 and 3 of `first` give ((v × u2)·(v·u)) − (v·u)·((u × u2)·(v·u)) for the scale vector v (and
///      (v.y, −v.x)), and those of `second` give ((u × v)·(v·u2)) − (v·u2)·((u × u2)·(v·u2)). The kind 1 gives 0.0.
///    - The radii derivatives give dT/da × u2 for `first`, and u × dT/da for `second`.
///    - After the divisions of step 4, +24 and the six components of the two ends multiply by the angle scale
///      S/(2π) of the derivative scales (`LABEL_14`).
/// 3. Else:
///    - +24 of `first` is (P2 − P1)·κ − P1′·u with the step limit of l. Without `locked`, +24 of `second` is P2′·u with
///      the step limit of |P2′|.
///    - `first` gets −u and the angle component (P2 − ref1)·n, `second` gets u and the angle component (ref2 − P2)·n.
///    - The scale kinds of `first` give `foot_scale_terms`, and the kind 1 gives (ref1 − P1)·u. The scale kinds 2 and
///      3 of `second` give (v·u)·((P2 − ref2)·v), and the kind 1 gives (P2 − ref2)·u.
///    - The radii derivatives give (P2 − P1)·dT/da − dP/da·u for `first`, and dP/da·u for `second`.
/// 4. The angle component of `second` and its scale components divide by its angle scale (+40), then those of
///    `first`.
///
/// # Panics
///
/// For an offset geometry in step 3 (`offset_derivatives`, task N.3), and for the panics of [`radii_derivatives`].
fn foot_on_parametric(
    first: EndInput<'_>,
    second: EndInput<'_>,
    flags: FootFlags,
    ctx: &ParametricContext,
    (u, kappa, length): (Vec2, Vec2, f64),
    [d1, d2]: [&mut ParametricDerivatives; 2],
) {
    let (e1, e2) = (first.end, second.end);
    let (c1, c2) = (first.curve, second.curve);
    let n = perp(u);
    let scaled = !flags.locked_other && flags.both && !flags.locked;
    if scaled {
        let (u2, kappa2, length2) = unit_tangent(c2, ctx.zero);
        d1.parameter = kappa.cross(u2);
        d1.parameter_limit = foot_parameter_limit(e1, c1.second, length, ctx.zero);
        d2.parameter = u.cross(kappa2);
        let l = c2.second.length();
        let half = 0.5 * e2.parameter_scale;
        d2.parameter_limit = if l <= ctx.zero {
            half * e2.range
        } else {
            half * length2 / l
        };
        d1.end.values[2] = n.cross(u2);
        let first_terms = |v: Vec2| (v.cross(u2) * v.dot(u)) - v.dot(u) * (u.cross(u2) * v.dot(u));
        let v = first.scale.vector;
        match first.scale.kind {
            2 => d1.end.values[3] = first_terms(v),
            3 => {
                d1.end.values[3] = first_terms(v);
                d1.end.values[4] = first_terms(perp(v));
            }
            1 => d1.end.values[3] = 0.0,
            _ => {}
        }
        d2.end.values[2] = -d1.end.values[2];
        let second_terms = |v: Vec2| (u.cross(v) * v.dot(u2)) - v.dot(u2) * (u.cross(u2) * v.dot(u2));
        let v = second.scale.vector;
        match second.scale.kind {
            2 => d2.end.values[3] = second_terms(v),
            3 => {
                d2.end.values[3] = second_terms(v);
                d2.end.values[4] = second_terms(perp(v));
            }
            1 => d2.end.values[3] = 0.0,
            _ => {}
        }
        if let Some(r) = radii_derivatives(e1, c1.t) {
            d1.end.values[3] = r.tangent_major.cross(u2);
            d1.end.values[4] = r.tangent_minor.cross(u2);
        }
        if let Some(r) = radii_derivatives(e2, c2.t) {
            d2.end.values[3] = u.cross(r.tangent_major);
            d2.end.values[4] = u.cross(r.tangent_minor);
        }
    } else if !flags.locked_other {
        let (ref1, ref2) = (e1.reference, e2.reference);
        let (p1, p2) = (c1.point, c2.point);
        d1.parameter = (p2 - p1).dot(kappa) - c1.first.dot(u);
        d1.parameter_limit = foot_parameter_limit(e1, c1.second, length, ctx.zero);
        if !flags.locked {
            d2.parameter = c2.first.dot(u);
            let l = c2.second.length();
            let half = 0.5 * e2.parameter_scale;
            d2.parameter_limit = if l <= ctx.zero {
                e2.range * half
            } else {
                half * c2.first.length() / l
            };
        }
        (d1.end.values[0], d1.end.values[1]) = (-u.x, -u.y);
        d1.end.values[2] = (p2 - ref1).dot(n);
        let v = first.scale.vector;
        match first.scale.kind {
            2 => d1.end.values[3] = foot_scale_terms(v, ref1, p1, p2, u),
            3 => {
                d1.end.values[3] = foot_scale_terms(v, ref1, p1, p2, u);
                d1.end.values[4] = foot_scale_terms(perp(v), ref1, p1, p2, u);
            }
            1 => d1.end.values[3] = (ref1 - p1).dot(u),
            _ => {}
        }
        (d2.end.values[0], d2.end.values[1]) = (-d1.end.values[0], -d1.end.values[1]);
        d2.end.values[2] = (ref2 - p2).dot(n);
        let v = second.scale.vector;
        match second.scale.kind {
            2 => d2.end.values[3] = v.dot(u) * (p2 - ref2).dot(v),
            3 => {
                d2.end.values[3] = v.dot(u) * (p2 - ref2).dot(v);
                d2.end.values[4] = perp(v).dot(u) * (p2 - ref2).dot(perp(v));
            }
            1 => d2.end.values[3] = (p2 - ref2).dot(u),
            _ => {}
        }
        if let Some(r) = radii_derivatives(e1, c1.t) {
            d1.end.values[3] = (p2 - p1).dot(r.tangent_major) - r.point_major.dot(u);
            d1.end.values[4] = (p2 - p1).dot(r.tangent_minor) - r.point_minor.dot(u);
        }
        if let Some(r) = radii_derivatives(e2, c2.t) {
            d2.end.values[3] = r.point_major.dot(u);
            d2.end.values[4] = r.point_minor.dot(u);
        }
        assert_no_offset(e1, "parametric_derivative (0x777ff0)");
        assert_no_offset(e2, "parametric_derivative (0x777ff0)");
    }
    divide_by_angle_scale(d2, e2, second.scale);
    divide_by_angle_scale(d1, e1, first.scale);
    if scaled {
        let s = ctx.angle_scale;
        d1.parameter *= s;
        d2.parameter *= s;
        for value in d1.end.values.iter_mut().chain(d2.end.values.iter_mut()) {
            *value *= s;
        }
    }
}

/// The case of a line `second` of [`parametric_derivative`] (the decompiled lines 806 to 937): the derivatives of the
/// row of the help parameter of the parametric end `first` for a line with the direction d (slot 52). `tangent` is
/// (u, κ, l) of `unit_tangent`. O(1).
///
/// 1. +24 of `first` is d × κ, and +32 is (S_p·0.5)·range if |P″| ≤ 10ε, else ((S_p·0.5)·l)/|P″|.
/// 2. The components 0 and 1 of `first` are 0.0, and its angle component is (−d)·u.
/// 3. The scale kinds 2 and 3 give d × (v·(v·u) − (u·(v·u))·(v·u)) for the scale vector v (and its turn
///    (v.y, −v.x)) in the component 3 (and 4). The kind 1 gives 0.0.
/// 4. The line gets 0.0 for its component 0, and the angle component of `first` (before the division) for its
///    component 1.
/// 5. The radii derivatives give d × dTa and d × dTb in the components 3 and 4. The original asks no
///    `offset_derivatives` here.
/// 6. The component 1 of the line divides by its angle scale, and `first` gets `divide_by_angle_scale`.
/// 7. +24 and the six components of the two ends multiply by the angle scale S/(2π) of the derivative scales
///    (LABEL_14).
fn foot_on_line(
    first: EndInput<'_>,
    second: EndInput<'_>,
    ctx: &ParametricContext,
    (u, kappa, length): (Vec2, Vec2, f64),
    [d1, d2]: [&mut ParametricDerivatives; 2],
) {
    let e1 = first.end;
    let (_, d) = line_value(second.end);
    d1.parameter = d.cross(kappa);
    let l = first.curve.second.length();
    d1.parameter_limit = if l <= ctx.zero {
        e1.parameter_scale * 0.5 * e1.range
    } else {
        e1.parameter_scale * 0.5 * length / l
    };
    d1.end.values[1] = 0.0;
    d1.end.values[0] = 0.0;
    d1.end.values[2] = (-d).dot(u);
    let w = |v: Vec2| v * v.dot(u) - (u * v.dot(u)) * v.dot(u);
    let v = first.scale.vector;
    match first.scale.kind {
        2 => d1.end.values[3] = d.cross(w(v)),
        3 => {
            d1.end.values[3] = d.cross(w(v));
            d1.end.values[4] = d.cross(w(perp(v)));
        }
        1 => d1.end.values[3] = 0.0,
        _ => {}
    }
    d2.end.values[0] = 0.0;
    d2.end.values[1] = d1.end.values[2];
    if let Some(r) = radii_derivatives(e1, first.curve.t) {
        d1.end.values[3] = d.cross(r.tangent_major);
        d1.end.values[4] = d.cross(r.tangent_minor);
    }
    d2.end.values[1] /= second.end.angle_scale;
    divide_by_angle_scale(d1, e1, first.scale);
    let s = ctx.angle_scale;
    d1.parameter *= s;
    d2.parameter *= s;
    for value in d1.end.values.iter_mut().chain(d2.end.values.iter_mut()) {
        *value *= s;
    }
}

/// `DCM2_derivatives::dm_parametric_residual(g1, g2, c1, c2, p1, p2, data)` (0x3ec750): the measure of the dimension
/// row of a parametric row. `data_root` is the root of the data (`root(1)`), and `zero` 10ε of the manager globals.
/// O(1).
///
/// With T the unit tangent of the curve data of the parametric end ([`CurveData::tangents`]), and σ = 1 for a data
/// root other than 2 (else −1):
///
/// - A point Q with a parametric end: (σ·(Q − P)) × T. A parametric end with a point: (σ·(Q − P))·(T.y, −T.x).
/// - Two parametric ends: |P1 − P2| if a help parameter is locked with the side 2, else (σ·(P1 − P2))·(T1.y, −T1.x).
/// - A line (base B, direction d) with a parametric end, σ = 1 for a data root other than 1: (σ·(P − B)) × d.
/// - Each other type gives 0.0.
///
/// # Panics
///
/// For a locked help parameter with the side 2 of a point and a parametric end (`DCM2_discontinuity_checker`,
/// task N.3).
#[must_use]
pub fn dm_parametric_residual(first: EndInput<'_>, second: EndInput<'_>, data_root: i32, zero: f64) -> f64 {
    let locked_second = second.parameter.locked && second.parameter.side == 2;
    let locked_first = first.parameter.locked && first.parameter.side == 2;
    let sigma = |root: i32| if data_root != root { 1.0 } else { -1.0 };
    let discontinuity = || -> ! {
        panic!(
            "DCM2_discontinuity_checker::deriv of dm_parametric_residual (0x3ec750) comes with task N.3 (a locked \
             help parameter)"
        )
    };
    match (class(first.end.kind), class(second.end.kind)) {
        (Class::Parametric, Class::Parametric) => {
            let (t, _) = first.curve.tangents(zero);
            let delta = first.curve.point - second.curve.point;
            if locked_second || locked_first {
                delta.length()
            } else {
                (delta * sigma(2)).dot(perp(t))
            }
        }
        (Class::Parametric, Class::Line) => {
            let (base, direction) = line_value(second.end);
            ((first.curve.point - base) * sigma(1)).cross(direction)
        }
        (Class::Parametric, Class::Point) => {
            let q = point_value(second.end);
            if locked_first {
                discontinuity();
            }
            let (t, _) = first.curve.tangents(zero);
            ((q - first.curve.point) * sigma(2)).dot(perp(t))
        }
        (Class::Line, _) => {
            let (base, direction) = line_value(first.end);
            ((second.curve.point - base) * sigma(1)).cross(direction)
        }
        (Class::Point, _) => {
            let q = point_value(first.end);
            if locked_second {
                discontinuity();
            }
            let (t, _) = second.curve.tangents(zero);
            ((q - second.curve.point) * sigma(2)).cross(t)
        }
        _ => 0.0,
    }
}

/// `DCM2_derivatives::parametric_residual(g1, g2, c1, c2, a5, a6, a7, data)` (0x77ab90): the measure of the row of
/// the help parameter of the parametric end `first`. O(1).
///
/// u = P′ of `first`, divided by |P′| if |P′| > 10ε. Then, by the type of `second`:
///
/// - A point or a circle Q: (Q − P)·u.
/// - A line with the direction d: (d × u)·S/(2π).
/// - A parametric end: 0.0 with a6. With a5 and not a7, (u × u2)·S/(2π) with u2 the unit P′ of `second`. Else
///   (P2 − P)·u.
/// - Each other type gives 0.0.
///
/// The bit 0x40 of the byte +120 of the data gives the fixed-angle residual of `fa_para_residual` (0x4c1740).
#[must_use]
pub fn parametric_residual(
    first: EndInput<'_>,
    second: EndInput<'_>,
    flags: FootFlags,
    ctx: &ParametricContext,
) -> f64 {
    if flags.data_flags & FIXED_ANGLE_FLAG != 0 {
        return fa_para_residual(first, second, flags, ctx);
    }
    let unit = |c: &CurveData| {
        let length = c.first.length();
        if length > ctx.zero {
            div(c.first, length)
        } else {
            c.first
        }
    };
    let u = unit(first.curve);
    let p = first.curve.point;
    match class(second.end.kind) {
        Class::Point => (point_value(second.end) - p).dot(u),
        Class::Line => line_value(second.end).1.cross(u) * ctx.angle_scale,
        Class::Parametric => {
            if flags.locked_other {
                0.0
            } else if flags.both && !flags.locked {
                u.cross(unit(second.curve)) * ctx.angle_scale
            } else {
                (second.curve.point - p).dot(u)
            }
        }
        Class::Other => 0.0,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The ellipse with the centre (2, 1), the direction (0.6, 0.8), and the radii 3 and 2.
    fn ellipse() -> ParametricEnd {
        let value = GeometryValue::Ellipse {
            centre: Vec2::new(2.0, 1.0),
            direction: Vec2::new(0.6, 0.8),
            major_radius: 3.0,
            minor_radius: 2.0,
        };
        ParametricEnd {
            kind: 3,
            value,
            base: value,
            reference: Vec2::new(2.0, 1.0),
            angle_scale: 1.5,
            parameter_scale: 2.0,
            accuracy: 1.0e-8,
            offset: false,
            reversed: false,
            range: TAU,
        }
    }

    /// The point (3, 3).
    fn point() -> ParametricEnd {
        let value = GeometryValue::Point {
            position: Vec2::new(3.0, 3.0),
        };
        ParametricEnd {
            kind: 0,
            value,
            base: value,
            reference: Vec2::new(3.0, 3.0),
            angle_scale: 1.5,
            parameter_scale: 1.0,
            accuracy: 1.0e-8,
            offset: false,
            reversed: false,
            range: 1.0,
        }
    }

    /// The curve data of the ellipse at t: P = c + a·d·cos t + b·e·sin t, with its two derivatives.
    fn curve(t: f64) -> CurveData {
        let (s, c) = d3u::maths::sincos(t);
        let d = Vec2::new(0.6, 0.8);
        let a = d * 3.0;
        let b = Vec2::new(d.y, -d.x) * -2.0;
        CurveData {
            t,
            point: (Vec2::new(2.0, 1.0) + a * c) + b * s,
            first: (-a) * s + b * c,
            second: (-a) * c - b * s,
        }
    }

    const CTX: ParametricContext = ParametricContext {
        linear: 1.0e-8,
        angular: 1.0e-10,
        zero: 1.0e-14,
        angle_scale: 1.0,
    };

    fn input<'a>(end: &'a ParametricEnd, curve: &'a CurveData) -> EndInput<'a> {
        EndInput {
            end,
            curve,
            parameter: ParameterState { locked: false, side: 2 },
            scale: Scalability::NONE,
        }
    }

    /// The line through (1, −1) with the direction (0.8, 0.6).
    fn line() -> ParametricEnd {
        let value = GeometryValue::Line {
            point: Vec2::new(1.0, -1.0),
            direction: Vec2::new(0.8, 0.6),
        };
        ParametricEnd {
            kind: 1,
            value,
            base: value,
            reference: Vec2::new(1.0, -1.0),
            angle_scale: 1.5,
            parameter_scale: 1.0,
            accuracy: 1.0e-8,
            offset: false,
            reversed: false,
            range: 1.0,
        }
    }

    /// In the two orders of a line and an ellipse, +24 of the ellipse is the derivative of the measure of
    /// `dm_parametric_residual` for its help parameter (a central difference), and the line gets σ at its component 0.
    #[test]
    fn the_line_cases_give_the_derivative_of_the_measure() {
        let (e, l) = (ellipse(), line());
        let h = 1.0e-6;
        for root in [1, 2] {
            let c = curve(0.7);
            let [dl, de] = dm_parametric_derivatives(input(&l, &c), input(&e, &c), CircleRoot(0), root, &CTX);
            let measure = |t: f64| {
                let ct = curve(t);
                dm_parametric_residual(input(&l, &ct), input(&e, &ct), root, CTX.zero)
            };
            let difference = (measure(0.7 + h) - measure(0.7 - h)) / (2.0 * h);
            assert!(
                (de.parameter - difference).abs() < 1.0e-6,
                "{} {difference}",
                de.parameter
            );
            let sigma = if root == 1 { -1.0 } else { 1.0 };
            assert_eq!(dl.end.values[0], sigma);
            let [ee, ll] = dm_parametric_derivatives(input(&e, &c), input(&l, &c), CircleRoot(0), root, &CTX);
            let measure = |t: f64| {
                let ct = curve(t);
                dm_parametric_residual(input(&e, &ct), input(&l, &ct), root, CTX.zero)
            };
            let difference = (measure(0.7 + h) - measure(0.7 - h)) / (2.0 * h);
            assert!(
                (ee.parameter - difference).abs() < 1.0e-6,
                "{} {difference}",
                ee.parameter
            );
            assert_eq!(ll.end.values[0], sigma);
        }
    }

    /// `parametric_derivative` of an ellipse with a line: +24 is d × κ times the angle scale, the line gets the angle
    /// component of the ellipse (before its division) at its component 1, and the components 0 and 1 of the ellipse
    /// are zero.
    #[test]
    fn the_foot_on_a_line_writes_the_turn_of_the_tangent() {
        let (e, l) = (ellipse(), line());
        let c = curve(0.7);
        let flags = FootFlags {
            both: false,
            locked_other: false,
            locked: false,
            data_flags: 0,
        };
        let ctx = ParametricContext {
            angle_scale: 2.0,
            ..CTX
        };
        let [de, dl] = parametric_derivative(input(&e, &c), input(&l, &c), flags, &ctx);
        let (u, kappa, _) = unit_tangent(&c, CTX.zero);
        let d = Vec2::new(0.8, 0.6);
        assert_eq!(de.parameter, d.cross(kappa) * 2.0);
        assert_eq!(de.end.values[..2], [0.0, 0.0]);
        assert_eq!(dl.end.values[1], (-d).dot(u) / 1.5 * 2.0);
    }

    /// The radii derivatives of an ellipse agree with a central difference of the point and of the unit tangent.
    #[test]
    fn the_radii_derivatives_agree_with_a_difference() {
        let e = ellipse();
        let r = radii_derivatives(&e, 0.7).expect("an ellipse");
        let at = |a: f64, b: f64| {
            let (s, c) = d3u::maths::sincos(0.7);
            let d = Vec2::new(0.6, 0.8);
            let eb = Vec2::new(-d.y, d.x);
            let p = d * (a * c) + eb * (b * s);
            let t = d * (-a * s) + eb * (b * c);
            (p, div(t, t.length()))
        };
        let h = 1.0e-6;
        let (pa, ta) = (at(3.0 + h, 2.0), at(3.0 - h, 2.0));
        let dp = div(pa.0 - ta.0, 2.0 * h);
        let du = div(pa.1 - ta.1, 2.0 * h);
        assert!((dp - r.point_major).length() < 1.0e-8);
        assert!((du - r.tangent_major).length() < 1.0e-6);
        let (pb, tb) = (at(3.0, 2.0 + h), at(3.0, 2.0 - h));
        assert!((div(pb.0 - tb.0, 2.0 * h) - r.point_minor).length() < 1.0e-8);
        assert!((div(pb.1 - tb.1, 2.0 * h) - r.tangent_minor).length() < 1.0e-6);
        assert!(radii_derivatives(&point(), 0.7).is_none());
    }

    /// The derivatives of the dimension row of a point and an ellipse: the point gets σ′·n, the ellipse σ·n, and the
    /// derivative of the help parameter agrees with a difference of the residual.
    #[test]
    fn the_derivatives_of_a_point_on_an_ellipse() {
        let (p, e) = (point(), ellipse());
        let c0 = CurveData::of_value(0.0);
        let c = curve(0.7);
        let [d1, d2] = dm_parametric_derivatives(input(&p, &c0), input(&e, &c), CircleRoot(0), 1, &CTX);
        let n = perp(div(c.first, c.first.length()));
        assert_eq!([d1.end.values[0], d1.end.values[1]], [n.x, n.y]);
        assert_eq!([d2.end.values[0], d2.end.values[1]], [-n.x, -n.y]);
        assert_eq!(d2.end.step_limits[2], FRAC_PI_8 * 1.5);
        let residual = |t: f64| {
            let c = curve(t);
            dm_parametric_residual(input(&p, &c0), input(&e, &c), 1, CTX.zero)
        };
        let h = 1.0e-6;
        let difference = (residual(0.7 + h) - residual(0.7 - h)) / (2.0 * h);
        assert!(
            (difference - d2.parameter).abs() < 1.0e-6,
            "{difference} {}",
            d2.parameter
        );
        // The order of the ends changes only the sides of the signs.
        let [e1, e2] = dm_parametric_derivatives(input(&e, &c), input(&p, &c0), CircleRoot(0), 1, &CTX);
        assert_eq!(e2.end.values[0].to_bits(), d1.end.values[0].to_bits());
        assert_eq!(e1.end.values[3].to_bits(), d2.end.values[3].to_bits());
    }

    /// The row of the help parameter: the residual (Q − P)·u has the derivative +24 for the parameter.
    #[test]
    fn the_foot_derivative_agrees_with_a_difference() {
        let (p, e) = (point(), ellipse());
        let c0 = CurveData::of_value(0.0);
        let flags = FootFlags {
            both: false,
            locked_other: false,
            locked: false,
            data_flags: 0,
        };
        let [d1, d2] = parametric_derivative(input(&e, &curve(0.7)), input(&p, &c0), flags, &CTX);
        let residual = |t: f64| parametric_residual(input(&e, &curve(t)), input(&p, &c0), flags, &CTX);
        let h = 1.0e-6;
        let difference = (residual(0.7 + h) - residual(0.7 - h)) / (2.0 * h);
        assert!(
            (difference - d1.parameter).abs() < 1.0e-6,
            "{difference} {}",
            d1.parameter
        );
        let u = div(curve(0.7).first, curve(0.7).first.length());
        assert_eq!([d2.end.values[0], d2.end.values[1]], [u.x, u.y]);
        let no_limits = || unreachable!("an ellipse does not read its limits");
        assert_eq!(parameter_range(3, no_limits), TAU);
        let limits = || ParametricLimits {
            limited: true,
            hi: 2.5,
            lo: 0.5,
        };
        assert_eq!(parameter_range(5, limits), 2.0);
    }

    /// The two ellipses of the api session 49 (size 30) at the first call of `dm_parametric_derivatives` (0x3e3cc0)
    /// with two parametric ends, and of `parametric_derivative` (0x777ff0) with a parametric second end. The inputs
    /// are those of the port in that call. The session agrees.
    fn api_49_ellipses() -> [(ParametricEnd, CurveData); 2] {
        let e1 = GeometryValue::Ellipse {
            centre: Vec2::new(1.017_207_888_838_202_1, 0.217_692_304_129_632_75),
            direction: Vec2::new(-0.698_425_942_470_090_8, -0.715_682_333_779_984_5),
            major_radius: 1.5,
            minor_radius: 0.5,
        };
        let e2 = GeometryValue::Ellipse {
            centre: Vec2::new(-0.295_391_751_630_392_8, 0.559_228_576_077_582_4),
            direction: Vec2::new(-0.718_689_167_194_999_6, -0.695_331_489_979_102),
            major_radius: 1.566_544_656_346_868_6,
            minor_radius: 0.969_261_882_991_886_1,
        };
        let end = |value: GeometryValue, reference: Vec2, angle_scale: f64| ParametricEnd {
            kind: 3,
            value,
            base: value,
            reference,
            angle_scale,
            parameter_scale: 0.694_329_297_511_502_3,
            accuracy: 4.843_458_568_069_664e-14,
            offset: false,
            reversed: false,
            range: TAU,
        };
        let c1 = CurveData {
            t: 4.992_478_178_945_669,
            point: Vec2::new(0.383_700_772_785_5, 0.256_530_410_002_284_27),
            first: Vec2::new(-0.907_891_143_332_204_7, -1.128_226_044_417_409_7),
            second: Vec2::new(0.633_507_116_052_702_2, -0.038_838_105_872_651_52),
        };
        let c2 = CurveData {
            t: 1.770_071_687_647_729,
            point: Vec2::new(0.588_103_066_176_121_6, 0.092_046_499_384_919_16),
            first: Vec2::new(0.970_162_081_498_588_7, 1.205_609_434_227_518_3),
            second: Vec2::new(-0.883_494_817_806_514_4, 0.467_182_076_692_663_2),
        };
        [
            (end(e1, Vec2::ZERO, 0.477_464_829_275_686), c1),
            (
                end(
                    e2,
                    Vec2::new(-0.295_391_751_630_392_8, 0.559_228_576_077_582_4),
                    0.493_380_323_584_875_6,
                ),
                c2,
            ),
        ]
    }

    /// The context of the solver in the api session 49.
    const API_49_CTX: ParametricContext = ParametricContext {
        linear: 1e-8,
        angular: 1.000_000_000_000_000_1e-11,
        zero: 2.220_446_049_250_313e-15,
        angle_scale: 0.694_329_297_511_502_3,
    };

    /// The bits of +24, +32, and the five components +88 of the two numeric geometries.
    fn bits(d: &ParametricDerivatives) -> [u64; 7] {
        let v = d.end.values;
        [d.parameter, d.parameter_limit, v[0], v[1], v[2], v[3], v[4]].map(f64::to_bits)
    }

    /// `dm_parametric_derivatives` of two ellipses (the case `two_parametric` with no locked parameter): the bits of
    /// the original, measured with `gdb` at the return of 0x3e3cc0 (0x3e3f23) in the api session 49 (task C.1ol).
    #[test]
    fn the_two_parametric_derivatives_have_the_bits_of_the_original() {
        let [(e1, c1), (e2, c2)] = api_49_ellipses();
        let [d1, d2] = dm_parametric_derivatives(input(&e1, &c1), input(&e2, &c2), CircleRoot(0), 1, &API_49_CTX);
        assert_eq!(
            bits(&d1),
            [
                0xbc9c_0000_0000_0000,
                0x3fe9_58f5_f01f_8fe8,
                0xbfe8_ee32_9696_1db0,
                0x3fe4_0fcc_33d2_9223,
                0xbfed_843c_9d71_d587,
                0x3f9b_04b8_4b7b_9fa3,
                0x3fee_9cd2_6fef_5203,
            ]
        );
        assert_eq!(
            bits(&d2),
            [
                0xbcb8_0000_0000_0000,
                0x3fe1_3399_2203_1839,
                0x3fe8_ee32_9696_1db0,
                0xbfe4_0fcc_33d2_9223,
                0x3fd8_a2b4_b365_705f,
                0x3f99_225d_0f5b_4040,
                0x3fef_1feb_34af_f1f2,
            ]
        );
    }

    /// `parametric_derivative` of an ellipse with a second ellipse (`foot_on_parametric`): the bits of the original,
    /// measured with `gdb` at the return of 0x777ff0 (0x778307) in the api session 49 (task C.1ol). The first call has
    /// a5 = 0 (step 3 of `foot_on_parametric`), the second a5 = 1 with the ends in the other order (step 2, the
    /// derivatives scaled by the angle scale).
    #[test]
    fn the_foot_on_a_parametric_end_has_the_bits_of_the_original() {
        let [(e1, c1), (e2, c2)] = api_49_ellipses();
        let flags = |both: bool| FootFlags {
            both,
            locked_other: false,
            locked: false,
            data_flags: 0x3000_0005,
        };
        let [d1, d2] = parametric_derivative(input(&e1, &c1), input(&e2, &c2), flags(false), &API_49_CTX);
        assert_eq!(
            bits(&d1),
            [
                0xbff5_ab54_e20c_8f0c,
                0x3fe9_58f5_f01f_8fe7,
                0x3fe4_0fcc_33d2_9223,
                0x3fe8_ee32_9696_1db0,
                0xbfea_d6fe_5ca9_b20c,
                0xbfd2_accf_80c8_16f6,
                0x3fc2_1f54_011a_7b27,
            ]
        );
        assert_eq!(
            bits(&d2),
            [
                0xbff8_c27f_34f4_d402,
                0x3fe1_3399_2203_1839,
                0xbfe4_0fcc_33d2_9223,
                0xbfe8_ee32_9696_1db0,
                0x3fff_d1d6_34a0_f575,
                0xbfc9_24aa_dca3_18a7,
                0x3fbf_1d11_17cd_b9cc,
            ]
        );
        let [d1, d2] = parametric_derivative(input(&e2, &c2), input(&e1, &c1), flags(true), &API_49_CTX);
        assert_eq!(
            bits(&d1),
            [
                0x3fdc_2d03_2874_1132,
                0x3fe1_3399_2203_1839,
                0,
                0,
                0xbff6_8442_bc55_709a,
                0xbfab_eb92_9349_e667,
                0x3fb6_900a_5806_53a3,
            ]
        );
        assert_eq!(
            bits(&d2),
            [
                0xbfcf_c8a3_9d09_389e,
                0x3fe9_58f5_f01f_8fe7,
                0,
                0,
                0x3ff7_4467_17f1_e34a,
                0x3fa6_8466_7493_6ad7,
                0xbfc0_e34c_d76e_9027,
            ]
        );
    }
}
