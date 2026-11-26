//! The analytic derivatives of a constraint row for points, lines, and circles (notes sections 39 and 61).
//!
//! `DCM2_dimension_row::write_derivative` (0x709c50, slot 35 of `DCM2_matrix_row`) calls
//! `DCM2_derivatives::dm_derivatives` (0x3f48e0) for each row component. That function writes the derivative
//! of the residual for each component of each numeric geometry into the vector at +88 of the
//! `DCM2_numeric_geometry`, and a step limit into the vector at +104. The components (section 39):
//!
//! - A point and a fixed-radius circle: 0 is dx, 1 is dy.
//! - A circle: 0 is dx, 1 is dy, 2 is dr.
//! - A line: 0 is the offset along the left normal, 1 is the rotation. With `n = (d.y, −d.x)`, a change u0
//!   moves the line by `−u0·n` (`DCM2_gm_canonical_modify`, 0x5c5d90). A change u1 turns the line
//!   counterclockwise by u1 / L radians around the reference point, with the angle scale L = S/(2π) (+40).
//!   The original calls `sincos(−u1/L)` and `DCM2_geometry::then_rotate` (0x5ba9b0). The translation of
//!   `DCM2_transform_2d::then_rotate` (0xb199c0) agrees with a clockwise turn for a positive angle.
//!
//! The functions take [`GeometryValue`] as [`crate::measure::residual`] does: the centre of slot 169, the line
//! point of slot 51, the normalised direction of slot 52, and the radius of slot 54.

use core::f64::consts::{FRAC_PI_8, TAU};

use d3u::geom::Vec2;

use crate::branch;
use crate::measure::residual::{centre, position};
use crate::measure::roots::CircleRoot;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::ConstraintKind;

/// The number of entries of each derivative vector: `zero_derivatives` (0x74f260) writes 6.
pub const COMPONENTS: usize = 6;

/// The length below which `D3U_normalise` (0xb5f8e0) gives (1, 0): 1e-20 (0xb88cb0).
const NORMALISE_LIMIT: f64 = 1e-20;

/// A geometry of the numeric solver: the fields of `DCM2_numeric_geometry` that the derivatives read.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct NumericGeometry {
    /// The values of the geometry, in the form of [`crate::measure::residual`]
    pub value: GeometryValue,
    /// `true` for a fixed-radius circle (type 12). Such a circle has no radius unknown.
    pub fixed_radius: bool,
    /// The reference point (+8). A line turns around this point.
    pub reference: Vec2,
    /// The angle scale L (+40): S/(2π), copied from offset 8 of `DCM2_derivative_scales` (0x74dca0)
    pub angle_scale: f64,
    /// The byte at +120. If it is set, the derivative of the line offset changes its sign.
    pub reversed: bool,
}

impl NumericGeometry {
    /// Return the geometry type: 0 for a point, 1 for a line, 2 for a circle, and 12 for a fixed-radius circle.
    #[must_use]
    pub const fn kind(&self) -> i32 {
        match self.value {
            GeometryValue::Point { .. } => 0,
            GeometryValue::Line { .. } => 1,
            GeometryValue::Circle { .. } => {
                if self.fixed_radius {
                    12
                } else {
                    2
                }
            }
            GeometryValue::Pattern { .. } | GeometryValue::Pattern2d { .. } => {
                panic!("a numeric pattern geometry comes with task B.4")
            }
            GeometryValue::Ellipse { .. } => panic!("a numeric ellipse geometry comes with task B.3"),
            GeometryValue::Spline => panic!("a numeric spline geometry comes with task B.3"),
            GeometryValue::RelativeTransform { .. } => {
                panic!("a numeric relative transform geometry (0x3fcbb0) comes with task B.4")
            }
        }
    }
}

/// The derivatives of a row for one numeric geometry: the vectors at +88 and +104 of `DCM2_numeric_geometry`.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct GeometryDerivatives {
    /// The derivative of the residual for each component (+88)
    pub values: [f64; COMPONENTS],
    /// The step limit of each component (+104)
    pub step_limits: [f64; COMPONENTS],
}

/// Clear the derivatives of a geometry: `DCM2_numeric_geometry::zero_derivatives(L, A)` (0x74f260).
///
/// Each derivative becomes 0.0 and each step limit `L / A`. For a line, the step limit of the rotation becomes
/// `π/8 · L_g`, with the angle scale `L_g` of the geometry. `linear` and `angular` are L (+88) and A (+96) of
/// the manager globals of g1. The other fields that the original writes (+24, +32, +121) are not derivatives.
#[must_use]
pub fn zero_derivatives(g: &NumericGeometry, linear: f64, angular: f64) -> GeometryDerivatives {
    let limit = linear / angular;
    let mut step_limits = [limit; COMPONENTS];
    if g.kind() == 1 {
        step_limits[1] = FRAC_PI_8 * g.angle_scale;
    }
    GeometryDerivatives {
        values: [0.0; COMPONENTS],
        step_limits,
    }
}

/// The values of the solver that `dm_derivatives` reads. The geometries and the row are different arguments.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct DerivativeContext {
    /// L: the linear resolution of the manager globals of g1 (+88)
    pub linear: f64,
    /// A: the angular resolution of the manager globals of g1 (+96)
    pub angular: f64,
    /// 10ε of the manager globals of g1 (+104)
    pub zero: f64,
    /// The angle scale S/(2π) of the derivative scales: offset 8 of the object at `*this` of `DCM2_derivatives`
    pub angle_scale: f64,
    /// The byte at +104 of the g2 globals of g1 (geometry +8). The meaning of this byte is unknown. If it is set,
    /// a distance between two centres that almost touch uses the help points. Two lines use a different form.
    pub g2_byte_104: bool,
}

/// The data of one row component that `dm_derivatives` reads.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct DerivativeRow {
    /// The type of the dimension data (+8)
    pub kind: ConstraintKind,
    /// The root of the dimension data, `root(1)` (+104)
    pub data_root: i32,
    /// The circle root of the d node, `circle_root(1)` (+244). The original passes it as `int ρ`.
    pub circle_root: CircleRoot,
    /// The component k of the row
    pub component: i32,
    /// `DCM2_subdiagram::shared_line_angle_freedoms(d node)`
    pub shared_line_angle_freedoms: bool,
    /// `DCM2_g_node::concentric(g1, g2)`
    pub concentric: bool,
    /// `DCM2_d_node::an_internal_equal_distance()`
    pub internal_equal_distance: bool,
}

/// Normalise a vector: `D3U_normalise(D3U_vec2 const&)` (0xb5f8e0).
///
/// The length is the scaled length of [`Vec2::length`]. If the length is more than 1e-20, the result is
/// `(x / l, y / l)`. If not (a NaN included, `comisd` and `jbe`), the result is (1, 0).
#[must_use]
pub fn normalise(v: Vec2) -> Vec2 {
    let length = v.length();
    if branch::jbe(length, NORMALISE_LIMIT) {
        Vec2::new(1.0, 0.0)
    } else {
        Vec2::new(v.x / length, v.y / length)
    }
}

/// The point and the direction of a line, or `None` for a different geometry.
const fn line_of(g: &NumericGeometry) -> Option<(Vec2, Vec2)> {
    match g.value {
        GeometryValue::Line { point, direction } => Some((point, direction)),
        _ => None,
    }
}

/// Return the derivatives of one row component: `DCM2_derivatives::dm_derivatives(ng1, ng2, data, ρ, k, shared,
/// concentric, equal)` (0x3f48e0), for points, lines, and circles.
///
/// `help_points` is the pair of vectors of the help points of g1 and g2 (`DCM2_help_point::vector(true)`) if
/// `DCM2_dm_get_help_points` gives `true`. The function reads it only in one case: two centres with a distance,
/// [`DerivativeContext::g2_byte_104`] set, and a direction shorter than L. With `s = (s1, s2, s3)` the signs of
/// the circle root, `σ0 = 1` for a minimum-distance root and `s3` if not, and `σ = −σ0` for the data root 2:
///
/// - **Two centres, the types 2 and 43, or COINCIDENT with the same type** (a circle and a fixed-radius circle
///   have the same type here): component k gives `e_k` for g1 and `−e_k` for g2.
/// - **Two centres, EQUAL_RADIUS:** dr of g1 is 1, and dr of g2 is −1.
/// - **Two centres, the other types:** `u = σ0 · normalise(c1 − c2)` (no division if the length is not more than
///   10ε). g1 gets `u` and g2 gets `−u`. A circle (type 2) also gets dr: `s3·s1` for g1 and `−s3·s2` for g2, or
///   `s1` and `−s2` for a root with the bit 0x40. Three cases of an internal equal distance of concentric
///   geometries with a minimum-distance root give only dr: (s1, −s2) for two circles, 1 for the circle of a point
///   and a circle, and 1 for the circle of a circle and a point.
/// - **A centre and a line:** with `n = (d.y, −d.x)`, the centre gets `σ·n`, and the line gets `σ` for its offset
///   and `σ·((c − ref)·d) / L_g` for its rotation. A circle (type 2) also gets dr as above.
/// - **Two lines, an angle type:** g1 gets (0, −1/L1) and g2 gets (0, 1/L2), each multiplied by the angle scale
///   S/(2π). The step limits of the two rotations become `2π·L_g`.
/// - **Two lines, DISTANCE or COINCIDENT:** three forms, by the g2 byte and the shared angle freedoms. Refer to
///   the code.
///
/// A reversed geometry ([`NumericGeometry::reversed`]) changes the sign of its line offset derivative.
#[must_use]
pub fn dm_derivatives(
    g1: &NumericGeometry,
    g2: &NumericGeometry,
    row: &DerivativeRow,
    ctx: &DerivativeContext,
    help_points: Option<(Vec2, Vec2)>,
) -> [GeometryDerivatives; 2] {
    let mut d1 = zero_derivatives(g1, ctx.linear, ctx.angular);
    let mut d2 = zero_derivatives(g2, ctx.linear, ctx.angular);
    let signs = row.circle_root.signs();
    let minimum = row.circle_root.is_minimum_distance();
    let sigma0 = if minimum { 1 } else { signs[2] };
    let sigma = if row.data_root == 2 { -sigma0 } else { sigma0 };
    match (line_of(g1), line_of(g2)) {
        (Some(l1), Some(l2)) => line_line(g1, g2, l1, l2, row, ctx, [&mut d1, &mut d2]),
        (None, Some((_, d))) => {
            centre_line(g1, g2, d, f64::from(sigma), [&mut d1, &mut d2]);
            radius_terms(g1, g2, minimum, signs, [&mut d1, &mut d2]);
        }
        (Some((_, d)), None) => {
            line_centre(g1, g2, d, f64::from(sigma), [&mut d1, &mut d2]);
            radius_terms(g1, g2, minimum, signs, [&mut d1, &mut d2]);
        }
        (None, None) => centre_centre(g1, g2, row, ctx, help_points, [&mut d1, &mut d2]),
    }
    [d1, d2]
}

/// The dr terms of the tail of `dm_derivatives` (`LABEL_38` and `LABEL_17`): only for the type 2.
fn radius_terms(
    g1: &NumericGeometry,
    g2: &NumericGeometry,
    minimum: bool,
    [s1, s2, s3]: [i32; 3],
    [d1, d2]: [&mut GeometryDerivatives; 2],
) {
    if g1.kind() == 2 {
        d1.values[2] = f64::from(if minimum { s3 * s1 } else { s1 });
    }
    if g2.kind() == 2 {
        d2.values[2] = f64::from(if minimum { s2 * -s3 } else { -s2 });
    }
}

/// The derivatives for two geometries with a centre (points and circles).
fn centre_centre(
    g1: &NumericGeometry,
    g2: &NumericGeometry,
    row: &DerivativeRow,
    ctx: &DerivativeContext,
    help_points: Option<(Vec2, Vec2)>,
    [d1, d2]: [&mut GeometryDerivatives; 2],
) {
    let t = row.kind.0;
    let (k1, k2) = (g1.kind(), g2.kind());
    let class1 = if k1 == 12 { 2 } else { k1 };
    let same_class = if k2 == 12 { class1 == 2 } else { k2 == class1 };
    if t == 43 || t == 2 || (t == 6 && same_class) {
        for (i, value) in d1.values.iter_mut().take(3).enumerate() {
            *value = if usize::try_from(row.component) == Ok(i) {
                1.0
            } else {
                0.0
            };
        }
        for i in 0..3 {
            d2.values[i] = -d1.values[i];
        }
        return;
    }
    if t == 12 {
        d1.values[2] = 1.0;
        d2.values[2] = -1.0;
        return;
    }
    let [s1, s2, s3] = row.circle_root.signs();
    let minimum = row.circle_root.is_minimum_distance();
    if row.concentric && row.internal_equal_distance && minimum {
        let special = match (k1, k2) {
            (2, 2) => Some((f64::from(s1), f64::from(-s2))),
            (0, 2) => Some((0.0, 1.0)),
            (2, 0) => Some((1.0, 0.0)),
            _ => None,
        };
        if let Some((r1, r2)) = special {
            if k1 == 2 {
                d1.values[2] = r1;
            }
            if k2 == 2 {
                d2.values[2] = r2;
            }
            return;
        }
    }
    let sigma0 = f64::from(if minimum { 1 } else { s3 });
    let mut u = centre(&g1.value).unwrap_or_default() - centre(&g2.value).unwrap_or_default();
    let length = u.length();
    if length > ctx.zero {
        u = Vec2::new(u.x / length, u.y / length);
    }
    let mut u = u * sigma0;
    if ctx.g2_byte_104 && ctx.linear > u.length() {
        if let Some((h1, h2)) = help_points {
            u = normalise(h1 - h2) * sigma0;
        }
    }
    d1.values[0] = u.x;
    d1.values[1] = u.y;
    d2.values[0] = -u.x;
    d2.values[1] = -u.y;
    radius_terms(g1, g2, minimum, [s1, s2, s3], [d1, d2]);
}

/// The derivatives for a centre (g1) and a line (g2) with the line direction `d`.
fn centre_line(
    g1: &NumericGeometry,
    g2: &NumericGeometry,
    d: Vec2,
    sigma: f64,
    [d1, d2]: [&mut GeometryDerivatives; 2],
) {
    let n = Vec2::new(d.y, -d.x);
    let c = centre(&g1.value).unwrap_or_default();
    d1.values[0] = n.x * sigma;
    d1.values[1] = n.y * sigma;
    d2.values[0] = sigma;
    d2.values[1] = sigma * (c - g2.reference).dot(d);
    if g2.reversed {
        d2.values[0] = -d2.values[0];
    }
    d2.values[1] /= g2.angle_scale;
}

/// The derivatives for a line (g1) with the direction `d` and a centre (g2).
fn line_centre(
    g1: &NumericGeometry,
    g2: &NumericGeometry,
    d: Vec2,
    sigma: f64,
    [d1, d2]: [&mut GeometryDerivatives; 2],
) {
    let n = Vec2::new(d.y, -d.x);
    let w = centre(&g2.value).unwrap_or_default() - g1.reference;
    d2.values[0] = n.x * sigma;
    d2.values[1] = n.y * sigma;
    d1.values[0] = sigma;
    d1.values[1] = sigma * w.dot(d);
    if g1.reversed {
        d1.values[0] = -d1.values[0];
    }
    d1.values[1] /= g1.angle_scale;
}

/// The derivatives for two lines.
fn line_line(
    g1: &NumericGeometry,
    g2: &NumericGeometry,
    (q1, n1): (Vec2, Vec2),
    (q2, n2): (Vec2, Vec2),
    row: &DerivativeRow,
    ctx: &DerivativeContext,
    [d1, d2]: [&mut GeometryDerivatives; 2],
) {
    let t = row.kind.0;
    let root = row.data_root;
    let angle = t != 0 && t != 6;
    if angle {
        d1.values[0] = 0.0;
        d1.values[1] = -1.0;
        d2.values[0] = 0.0;
        d2.values[1] = 1.0;
        d1.step_limits[1] = g1.angle_scale * TAU;
        d2.step_limits[1] = TAU * g2.angle_scale;
    } else if ctx.g2_byte_104 {
        let (first, other, second) = if root == 2 { (-1.0, 1, -1) } else { (1.0, -1, 1) };
        let second = if row.circle_root.0 & 1 != 0 { other } else { second };
        d1.values[0] = first;
        d1.values[1] = ((g2.reference - g1.reference) * first).dot(n1);
        d2.values[0] = f64::from(second);
        d2.values[1] = 0.0;
    } else if !row.shared_line_angle_freedoms {
        let a = q1 - g1.reference;
        let b = q2 - g2.reference;
        let a_perp = -Vec2::new(a.y, -a.x);
        let b_perp = -Vec2::new(b.y, -b.x);
        let n1_perp = -Vec2::new(n1.y, -n1.x);
        let n2_perp = -Vec2::new(n2.y, -n2.x);
        let sigma = f64::from(2 * i32::from(root != 2) - 1);
        d1.values[0] = sigma;
        d2.values[0] = (n2_perp * sigma).cross(n1);
        d1.values[1] = ((b - a).cross(n1_perp) - a_perp.cross(n1)) * sigma;
        d2.values[1] = (b_perp * sigma).cross(n1);
    } else {
        let not_two = 2 * i32::from(root != 2) - 1;
        let two = 2 * i32::from(root == 2) - 1;
        let second = if row.circle_root.0 & 1 == 0 { not_two } else { two };
        d1.values[0] = f64::from(not_two);
        d1.values[1] = 0.0;
        d2.values[0] = f64::from(second);
        d2.values[1] = 0.0;
    }
    if g2.reversed {
        d2.values[0] = -d2.values[0];
    }
    d2.values[1] /= g2.angle_scale;
    if g1.reversed {
        d1.values[0] = -d1.values[0];
    }
    d1.values[1] /= g1.angle_scale;
    if angle {
        for value in d1.values.iter_mut().chain(d2.values.iter_mut()) {
            *value *= ctx.angle_scale;
        }
    }
}

/// Return the derivatives of the minimum row: `DCM2_derivatives::dm_minimum_derivatives` (0x3ed200).
///
/// With `d = c1 − c2` and the positions of slot 169 (the base point for a line), g1 gets `(d.x + d.x, d.y +
/// d.y)` and g2 gets `(d.x · −2, −2 · d.y)`. `linear` and `angular` are L and A of the manager globals of g1, for
/// [`zero_derivatives`].
#[must_use]
pub fn dm_minimum_derivatives(
    g1: &NumericGeometry,
    g2: &NumericGeometry,
    linear: f64,
    angular: f64,
) -> [GeometryDerivatives; 2] {
    let mut d1 = zero_derivatives(g1, linear, angular);
    let mut d2 = zero_derivatives(g2, linear, angular);
    let d = position(&g1.value) - position(&g2.value);
    d1.values[0] = d.x + d.x;
    d2.values[0] = d.x * -2.0;
    d1.values[1] = d.y + d.y;
    d2.values[1] = -2.0 * d.y;
    [d1, d2]
}

/// Clear dr of a circle that the dimension attaches at its centre: the step of `write_derivative` (0x709c50)
/// after `dm_derivatives`.
///
/// If the effective type of the d node (slot 155) is not ANGLE, a circle or a fixed-radius circle with
/// `DCM2_h_node::to_circle_centre` set at its end gets dr = 0.0.
pub fn clear_centre_radius(
    derivatives: &mut [GeometryDerivatives; 2],
    effective_kind: ConstraintKind,
    geometry: [&NumericGeometry; 2],
    to_circle_centre: [bool; 2],
) {
    if effective_kind == ConstraintKind::ANGLE {
        return;
    }
    for ((d, g), centre_end) in derivatives.iter_mut().zip(geometry).zip(to_circle_centre) {
        if matches!(g.kind(), 2 | 12) && centre_end {
            d.values[2] = 0.0;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::measure::residual::{RowTarget, d_node_effective_value, dm_residual, row_residual};
    use crate::model::dimension::DimensionData;

    const S: f64 = 360.0;
    const L: f64 = 1e-8;
    const A: f64 = 1e-11;
    const E: f64 = 2.220_446_049_250_313e-15;

    fn scale() -> f64 {
        S * 0.159_154_943_091_895_35
    }

    fn ng(value: GeometryValue) -> NumericGeometry {
        NumericGeometry {
            value,
            fixed_radius: false,
            reference: Vec2::new(0.25, -0.5),
            angle_scale: scale(),
            reversed: false,
        }
    }

    fn point(x: f64, y: f64) -> NumericGeometry {
        ng(GeometryValue::Point {
            position: Vec2::new(x, y),
        })
    }

    fn line(px: f64, py: f64, angle: f64) -> NumericGeometry {
        let (s, c) = d3u::maths::sincos(angle);
        ng(GeometryValue::Line {
            point: Vec2::new(px, py),
            direction: Vec2::new(c, s),
        })
    }

    fn circle(x: f64, y: f64, r: f64) -> NumericGeometry {
        ng(GeometryValue::Circle {
            centre: Vec2::new(x, y),
            radius: r,
        })
    }

    fn ctx() -> DerivativeContext {
        DerivativeContext {
            linear: L,
            angular: A,
            zero: E,
            angle_scale: scale(),
            g2_byte_104: false,
        }
    }

    fn row(kind: ConstraintKind, root: i32) -> DerivativeRow {
        DerivativeRow {
            kind,
            data_root: root,
            circle_root: CircleRoot(root),
            component: 0,
            shared_line_angle_freedoms: false,
            concentric: false,
            internal_equal_distance: false,
        }
    }

    /// Apply a change of component i (section 39). A line turns by −δ/L around its reference point. The transform
    /// of the original turns clockwise for a positive angle (`d3u::geom`), thus this is a counterclockwise turn by
    /// δ/L.
    fn moved(g: &NumericGeometry, i: usize, delta: f64) -> NumericGeometry {
        let mut out = *g;
        out.value = match g.value {
            GeometryValue::Point { position } => GeometryValue::Point {
                position: position
                    + if i == 0 {
                        Vec2::new(delta, 0.0)
                    } else {
                        Vec2::new(0.0, delta)
                    },
            },
            GeometryValue::Circle { centre, radius } => match i {
                0 => GeometryValue::Circle {
                    centre: centre + Vec2::new(delta, 0.0),
                    radius,
                },
                1 => GeometryValue::Circle {
                    centre: centre + Vec2::new(0.0, delta),
                    radius,
                },
                _ => GeometryValue::Circle {
                    centre,
                    radius: radius + delta,
                },
            },
            GeometryValue::Line { point, direction } => {
                if i == 0 {
                    let n = Vec2::new(direction.y, -direction.x);
                    GeometryValue::Line {
                        point: point - n * delta,
                        direction,
                    }
                } else {
                    let (s, c) = d3u::maths::sincos(delta / g.angle_scale);
                    let turn = |v: Vec2| Vec2::new(c * v.x - s * v.y, s * v.x + c * v.y);
                    GeometryValue::Line {
                        point: g.reference + turn(point - g.reference),
                        direction: turn(direction),
                    }
                }
            }
            GeometryValue::Pattern { .. } | GeometryValue::Pattern2d { .. } => {
                panic!("a numeric pattern geometry comes with task B.4")
            }
            GeometryValue::Ellipse { .. } => panic!("a numeric ellipse geometry comes with task B.3"),
            GeometryValue::Spline => panic!("a numeric spline geometry comes with task B.3"),
            GeometryValue::RelativeTransform { .. } => {
                panic!("a numeric relative transform geometry (0x3fcbb0) comes with task B.4")
            }
        };
        out
    }

    /// The residual of a row of `kind` with the value `v` and the root `root`.
    fn residual(g1: &NumericGeometry, g2: &NumericGeometry, kind: ConstraintKind, v: f64, root: i32) -> f64 {
        let mut data = DimensionData::new(kind, true, v, 0, None, None);
        data.roots = [root, root];
        let target = d_node_effective_value(&data, CircleRoot(root), &g1.value, &g2.value, L);
        let m = dm_residual(&g1.value, &g2.value, kind, root, 0, E);
        row_residual(m, RowTarget::Effective(target), scale())
    }

    /// Compare each derivative with a central difference of the residual.
    fn check(g1: &NumericGeometry, g2: &NumericGeometry, kind: ConstraintKind, v: f64, root: i32) {
        let [d1, d2] = dm_derivatives(g1, g2, &row(kind, root), &ctx(), None);
        let h = 1e-6;
        for (which, (g, d)) in [(g1, d1), (g2, d2)].into_iter().enumerate() {
            let n = match g.kind() {
                1 | 0 | 12 => 2,
                _ => 3,
            };
            for i in 0..n {
                let plus = |delta| {
                    let moved = moved(g, i, delta);
                    if which == 0 {
                        residual(&moved, g2, kind, v, root)
                    } else {
                        residual(g1, &moved, kind, v, root)
                    }
                };
                let numeric = (plus(h) - plus(-h)) / (2.0 * h);
                assert!(
                    (numeric - d.values[i]).abs() < 1e-6,
                    "{kind} root {root}: g{} component {i}: analytic {} numeric {numeric}",
                    which + 1,
                    d.values[i]
                );
            }
        }
    }

    #[test]
    fn the_derivatives_agree_with_the_residuals() {
        use ConstraintKind as C;
        let (p1, p2) = (point(1.0, 2.0), point(4.0, -2.0));
        let (c1, c2) = (circle(0.5, 1.0, 2.0), circle(6.0, 3.0, 1.5));
        let (l1, l2) = (line(0.0, 1.0, 0.3), line(2.0, -1.0, 1.1));
        for root in [1, 2] {
            check(&p1, &p2, C::DISTANCE, 5.0, root);
            check(&p1, &l1, C::DISTANCE, 1.0, root);
            check(&l1, &p2, C::DISTANCE, 1.0, root);
            check(&c1, &c2, C::DISTANCE, 1.0, root);
            check(&c1, &l1, C::TANGENT, 0.0, root);
            check(&l1, &c2, C::TANGENT, 0.0, root);
            check(&p1, &c2, C::COINCIDENT, 0.0, root);
            check(&p1, &p2, C::COINCIDENT, 0.0, root);
            check(&c1, &p2, C::CONCENTRIC, 0.0, root);
            check(&c1, &c2, C::EQUAL_RADIUS, 0.0, root);
            check(&l1, &l2, C::ANGLE, 0.7, root);
            check(&l1, &l2, C::PARALLEL, 0.0, root);
        }
        let parallel = line(5.0, 3.0, 0.3);
        for root in [1, 2] {
            check(&l1, &parallel, C::DISTANCE, 2.0, root);
        }
    }

    #[test]
    fn components_and_equal_radius() {
        use ConstraintKind as C;
        let (c1, c2) = (circle(0.0, 0.0, 1.0), circle(1.0, 1.0, 2.0));
        let mut r = row(C::COINCIDENT, 1);
        for k in 0..3 {
            r.component = k;
            let [d1, d2] = dm_derivatives(&c1, &c2, &r, &ctx(), None);
            let mut e = [0.0; 3];
            e[k as usize] = 1.0;
            assert_eq!(d1.values[..3], e);
            for (a, b) in d2.values[..3].iter().zip(e) {
                assert_eq!(a.to_bits(), (-b).to_bits(), "g2 gets −e_k, with −0.0");
            }
        }
        let [d1, d2] = dm_derivatives(&c1, &c2, &row(C::EQUAL_RADIUS, 1), &ctx(), None);
        assert_eq!((d1.values, d2.values[2]), ([0.0, 0.0, 1.0, 0.0, 0.0, 0.0], -1.0));
        // A circle with a fixed-radius circle has the same type for COINCIDENT.
        let fixed = NumericGeometry {
            fixed_radius: true,
            ..c2
        };
        let mut r = row(C::COINCIDENT, 1);
        r.component = 1;
        let [d1, _] = dm_derivatives(&fixed, &c1, &r, &ctx(), None);
        assert_eq!(d1.values[..3], [0.0, 1.0, 0.0]);
        // A point with a circle: a distance row.
        let p = point(3.0, 4.0);
        let [d1, _] = dm_derivatives(&p, &c1, &row(C::COINCIDENT, 1), &ctx(), None);
        assert_eq!(d1.values[..2], [0.6, 0.8]);
    }

    #[test]
    fn the_radius_terms_follow_the_circle_root() {
        use ConstraintKind as C;
        let (c1, c2) = (circle(0.0, 0.0, 1.0), circle(5.0, 0.0, 2.0));
        // Root 2: s = (+1, −1, −1). A minimum-distance root gives s3·s1 = −1 and −s3·s2 = −1.
        let [d1, d2] = dm_derivatives(&c1, &c2, &row(C::DISTANCE, 2), &ctx(), None);
        assert_eq!((d1.values[2], d2.values[2]), (-1.0, -1.0));
        // A root with the bit 0x40: s1 and −s2, and σ0 = s3 for the direction.
        let mut r = row(C::DISTANCE, 1);
        r.circle_root = CircleRoot(0x40 | 0b011);
        let [d1, d2] = dm_derivatives(&c1, &c2, &r, &ctx(), None);
        assert_eq!((d1.values[2], d2.values[2]), (1.0, -1.0));
        assert_eq!(d1.values[0], 1.0, "σ0 = s3 = −1 with c1 − c2 = (−5, 0)");
        // A fixed-radius circle gets no dr.
        let fixed = NumericGeometry {
            fixed_radius: true,
            ..c2
        };
        let [_, d2] = dm_derivatives(&c1, &fixed, &row(C::DISTANCE, 2), &ctx(), None);
        assert_eq!(d2.values[2], 0.0);
    }

    #[test]
    fn the_concentric_equal_distance_cases() {
        use ConstraintKind as C;
        let (c1, c2, p) = (circle(0.0, 0.0, 1.0), circle(0.0, 0.0, 2.0), point(0.0, 0.0));
        let mut r = row(C::DISTANCE, 2);
        r.concentric = true;
        r.internal_equal_distance = true;
        let [d1, d2] = dm_derivatives(&c1, &c2, &r, &ctx(), None);
        assert_eq!(d1.values[..3], [0.0, 0.0, 1.0]);
        assert_eq!(d2.values[..3], [0.0, 0.0, 1.0]);
        let [d1, d2] = dm_derivatives(&p, &c2, &r, &ctx(), None);
        assert_eq!((d1.values[2], d2.values[2]), (0.0, 1.0));
        let [d1, d2] = dm_derivatives(&c1, &p, &r, &ctx(), None);
        assert_eq!((d1.values[2], d2.values[2]), (1.0, 0.0));
    }

    #[test]
    fn help_points_replace_a_short_direction() {
        use ConstraintKind as C;
        let (c1, c2) = (circle(1.0, 1.0, 1.0), circle(1.0, 1.0, 2.0));
        let mut context = ctx();
        context.g2_byte_104 = true;
        let hp = (Vec2::new(0.0, 3.0), Vec2::new(0.0, -1.0));
        let [d1, d2] = dm_derivatives(&c1, &c2, &row(C::DISTANCE, 1), &context, Some(hp));
        assert_eq!(d1.values[..2], [0.0, 1.0]);
        assert_eq!(d2.values[..2], [-0.0, -1.0]);
        // Without the byte, the direction stays zero.
        let [d1, _] = dm_derivatives(&c1, &c2, &row(C::DISTANCE, 1), &ctx(), Some(hp));
        assert_eq!(d1.values[..2], [0.0, 0.0]);
    }

    #[test]
    fn reversed_lines_and_step_limits() {
        use ConstraintKind as C;
        let (l1, p) = (line(0.0, 0.0, 0.0), point(1.0, 2.0));
        let reversed = NumericGeometry { reversed: true, ..l1 };
        let [a, _] = dm_derivatives(&l1, &p, &row(C::DISTANCE, 1), &ctx(), None);
        let [b, _] = dm_derivatives(&reversed, &p, &row(C::DISTANCE, 1), &ctx(), None);
        assert_eq!((a.values[0], b.values[0]), (1.0, -1.0));
        assert_eq!(a.values[1], b.values[1]);
        assert_eq!(a.step_limits, [L / A, FRAC_PI_8 * scale(), L / A, L / A, L / A, L / A]);
        let [a, b] = dm_derivatives(&l1, &l1, &row(C::ANGLE, 1), &ctx(), None);
        assert_eq!((a.step_limits[1], b.step_limits[1]), (scale() * TAU, TAU * scale()));
        assert_eq!(zero_derivatives(&p, L, A).step_limits, [L / A; COMPONENTS]);
    }

    #[test]
    fn the_other_line_distance_forms() {
        use ConstraintKind as C;
        let (l1, l2) = (line(0.0, 1.0, 0.0), line(3.0, 2.0, 0.0));
        let mut context = ctx();
        context.g2_byte_104 = true;
        let [d1, d2] = dm_derivatives(&l1, &l2, &row(C::DISTANCE, 1), &context, None);
        assert_eq!(d1.values[0], 1.0);
        assert_eq!(d2.values[..2], [-1.0, 0.0]);
        // (ref2 − ref1) is zero here, thus the rotation derivative is zero.
        assert_eq!(d1.values[1], 0.0);
        // With ref2 − ref1 = (1, 3): ((1, 3)·σ)·(1, 0) / L1, with σ = 1 for the root 1 and −1 for the root 2.
        let moved = NumericGeometry {
            reference: Vec2::new(1.25, 2.5),
            ..l2
        };
        let [d1, _] = dm_derivatives(&l1, &moved, &row(C::DISTANCE, 1), &context, None);
        assert_eq!(d1.values[1], 1.0 / scale());
        let [d1, d2] = dm_derivatives(&l1, &moved, &row(C::DISTANCE, 2), &context, None);
        assert_eq!((d1.values[0], d1.values[1], d2.values[0]), (-1.0, -1.0 / scale(), -1.0));
        let mut shared = row(C::DISTANCE, 2);
        shared.shared_line_angle_freedoms = true;
        shared.circle_root = CircleRoot(2);
        let [d1, d2] = dm_derivatives(&l1, &l2, &shared, &ctx(), None);
        assert_eq!(d1.values[..2], [-1.0, 0.0]);
        assert_eq!(d2.values[..2], [-1.0, 0.0]);
        shared.circle_root = CircleRoot(1);
        let [_, d2] = dm_derivatives(&l1, &l2, &shared, &ctx(), None);
        assert_eq!(d2.values[0], 1.0);
    }

    #[test]
    fn the_minimum_row_and_the_centre_rule() {
        let (p1, c2) = (point(1.0, 2.0), circle(4.0, 6.0, 1.0));
        let [d1, d2] = dm_minimum_derivatives(&p1, &c2, L, A);
        assert_eq!(d1.values[..2], [-6.0, -8.0]);
        assert_eq!(d2.values[..2], [6.0, 8.0]);
        let mut ds = dm_derivatives(&p1, &c2, &row(ConstraintKind::DISTANCE, 1), &ctx(), None);
        assert_eq!(ds[1].values[2], -1.0);
        clear_centre_radius(&mut ds, ConstraintKind::ANGLE, [&p1, &c2], [false, true]);
        assert_eq!(ds[1].values[2], -1.0);
        clear_centre_radius(&mut ds, ConstraintKind::DISTANCE, [&p1, &c2], [false, true]);
        assert_eq!(ds[1].values[2], 0.0);
    }

    #[test]
    fn normalise_gives_x_for_a_short_vector() {
        assert_eq!(normalise(Vec2::new(3.0, 4.0)), Vec2::new(0.6, 0.8));
        assert_eq!(normalise(Vec2::new(1e-21, 0.0)), Vec2::new(1.0, 0.0));
        assert_eq!(normalise(Vec2::new(f64::NAN, 0.0)), Vec2::new(1.0, 0.0));
        assert_eq!(normalise(Vec2::ZERO), Vec2::new(1.0, 0.0));
    }
}
