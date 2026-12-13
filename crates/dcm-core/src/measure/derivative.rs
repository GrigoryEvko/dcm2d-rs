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
use crate::measure::parametric::RadiiDerivatives;
use crate::measure::residual::{CurvePoint, centre, position};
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
    /// Return the geometry type: 0 for a point, 1 for a line, 2 for a circle, 3 for an ellipse, 5 for a spline, and
    /// 12 for a fixed-radius circle.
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
            GeometryValue::Ellipse { .. } => 3,
            GeometryValue::Pattern { .. } | GeometryValue::Pattern2d { .. } => {
                panic!("a numeric pattern geometry comes with task B.4")
            }
            GeometryValue::Spline => 5,
            GeometryValue::Conic => panic!("a numeric conic geometry comes with task C.1et"),
            GeometryValue::Parametric => panic!("a numeric parametric curve geometry comes with task CB.P"),
            GeometryValue::RelativeTransform { .. } => {
                panic!("a numeric relative transform geometry (0x3fcbb0) comes with task B.4")
            }
        }
    }
}

/// `true` for the curve types of the mask 0x3C0078 of `dm_derivatives` (0x3f48e0) that a [`NumericGeometry`] can
/// have: an ellipse (3) and a spline (5). The mask also has the types 4, 6, and 18 thru 21.
const fn is_curve(kind: i32) -> bool {
    matches!(kind, 3 | 5)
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
/// Each derivative becomes 0.0 and each step limit `L / A`. The step limit of the rotation becomes `π/8 · L_g`,
/// with the angle scale `L_g` of the geometry: the component 1 of a line (the types 1 and 16), and the component 2
/// of the types 3 thru 10 and 18 thru 21 (an ellipse and a spline here).
/// `linear` and `angular` are L (+88) and A (+96) of the manager globals of g1. The other fields that the original
/// writes (+24, +32, +121) are not derivatives.
#[must_use]
pub fn zero_derivatives(g: &NumericGeometry, linear: f64, angular: f64) -> GeometryDerivatives {
    let limit = linear / angular;
    let mut step_limits = [limit; COMPONENTS];
    match g.kind() {
        1 => step_limits[1] = FRAC_PI_8 * g.angle_scale,
        3 | 5 => step_limits[2] = FRAC_PI_8 * g.angle_scale,
        _ => {}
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
///
/// A pair with an ellipse goes to [`dm_derivatives_with_curve`]. This function gives that function no help parameter,
/// thus an ellipse case that reads a help parameter stops.
#[must_use]
pub fn dm_derivatives(
    g1: &NumericGeometry,
    g2: &NumericGeometry,
    row: &DerivativeRow,
    ctx: &DerivativeContext,
    help_points: Option<(Vec2, Vec2)>,
) -> [GeometryDerivatives; 2] {
    dm_derivatives_with_curve(g1, g2, row, ctx, help_points, |first| {
        panic!(
            "the help parameter of the ellipse end {} of dm_derivatives (0x3f48e0) needs the bond of the end",
            if first { 0 } else { 1 }
        )
    })
}

/// The help-parameter data of the ellipse end of `dm_derivatives` (0x3f48e0).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct CurveEnd {
    /// P(t) and P′(t) at the help parameter t of the end (slot 61 with `true` and the side 2)
    pub at: CurvePoint,
    /// `DCM2_numeric_geometry::radii_derivatives(t, …)` (0x74efc0) of the end: `None` if the function gives `false`
    pub radii: Option<RadiiDerivatives>,
}

/// Return the derivatives of one row component: `DCM2_derivatives::dm_derivatives` (0x3f48e0), with the help
/// parameter of an ellipse end.
///
/// The pairs with no ellipse give the derivatives of [`dm_derivatives`]. `curve(first)` gives the data of the ellipse
/// end at its help parameter: `first` is `true` for g1 (the dim end +32 of the data) and `false` for g2 (+40). Refer to
/// `ellipse_derivatives` for the cases.
#[must_use]
pub fn dm_derivatives_with_curve(
    g1: &NumericGeometry,
    g2: &NumericGeometry,
    row: &DerivativeRow,
    ctx: &DerivativeContext,
    help_points: Option<(Vec2, Vec2)>,
    curve: impl FnOnce(bool) -> CurveEnd,
) -> [GeometryDerivatives; 2] {
    if is_curve(g1.kind()) || is_curve(g2.kind()) {
        return ellipse_derivatives(g1, g2, row, ctx, curve);
    }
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

/// The derivatives of `dm_derivatives` (0x3f48e0) for a pair with an ellipse end (the type 3). O(1) plus `curve`.
///
/// The two ends get `zero_derivatives(L, A)` first. With σ = +1, or −1 for the data root 2, k the component, and L_g
/// the angle scale (+40) of the ellipse:
///
/// - **A centre and an ellipse, CONCENTRIC (2) or the type 78** (the decompiled lines 1011 to 1093): the centre gets
///   (k = 0, k = 1) as 1.0 or 0.0 for its components 0 and 1, and the ellipse gets the negative values.
/// - **An ellipse and a centre, CONCENTRIC or the type 78** (`LABEL_324`): the same, with the ellipse as g1.
/// - **A centre c and an ellipse, other types** (the lines 783 to 1010): with P and P′ at the help parameter, T =
///   P′/|P′| if |P′| > 10ε, n = (T.y, −T.x), and w = c − P, the centre gets σ·n. The ellipse gets −σ·n, the rotation
///   ((−σ)·(c − ref)) · T with its reference point ref (+8), and the radii components 3 and 4
///   σ·(w · (dT.y, −dT.x) − dP · n) of `radii_derivatives`.
/// - **An ellipse and a centre c, other types** (the lines 2815 to 3080): the same, with the ellipse as g1 and the
///   help parameter of the dim end +32.
///
/// Then the rotation component 2 of the ellipse is divided by L_g (`LABEL_280` and `LABEL_28`), and a circle end (the
/// type 2) gets its dr term (`LABEL_38` and `LABEL_17`, [`radius_terms`]). An ellipse has no discontinuity, thus the
/// `DCM2_nr_info::discontinuity` path does not apply.
///
/// A line and a curve, and two curves, with a dimension type that reads no help parameter: refer to
/// [`line_curve_derivatives`], [`curve_line_derivatives`], and [`curve_curve_derivatives`].
///
/// # Panics
///
/// For an offset geometry (`offset_derivatives`, which the caller tests), for the pairs that this port does not have
/// (a DISTANCE or a TANGENT of a line and a curve or of two curves, which read the help parameters), and for the
/// panics of `curve`.
fn ellipse_derivatives(
    g1: &NumericGeometry,
    g2: &NumericGeometry,
    row: &DerivativeRow,
    ctx: &DerivativeContext,
    curve: impl FnOnce(bool) -> CurveEnd,
) -> [GeometryDerivatives; 2] {
    let mut d1 = zero_derivatives(g1, ctx.linear, ctx.angular);
    let mut d2 = zero_derivatives(g2, ctx.linear, ctx.angular);
    let signs = row.circle_root.signs();
    let minimum = row.circle_root.is_minimum_distance();
    let concentric = row.kind.0 == 2 || row.kind.0 == 78;
    let sigma = if row.data_root == 2 { -1.0 } else { 1.0 };
    let (k1, k2) = (g1.kind(), g2.kind());
    match (k1, k2) {
        (0 | 2 | 12, 3 | 5) => {
            if concentric {
                unit_derivatives(row.component, [&mut d1, &mut d2]);
            } else {
                let c = centre(&g1.value).unwrap_or_default();
                centre_curve(c, g2, &curve(false), sigma, ctx.zero, [&mut d1, &mut d2]);
            }
            d2.values[2] /= g2.angle_scale;
        }
        (3 | 5, 0 | 2 | 12) => {
            if concentric {
                unit_derivatives(row.component, [&mut d1, &mut d2]);
            } else {
                let c = centre(&g2.value).unwrap_or_default();
                centre_curve(c, g1, &curve(true), sigma, ctx.zero, [&mut d2, &mut d1]);
            }
            d1.values[2] /= g1.angle_scale;
        }
        (1, 3 | 5) if !reads_help_parameter(row.kind) => {
            line_curve_derivatives(g1, g2, ctx, [&mut d1, &mut d2]);
        }
        (3 | 5, 1) if !reads_help_parameter(row.kind) => {
            curve_line_derivatives(g1, g2, ctx, [&mut d1, &mut d2]);
        }
        (3 | 5, 3 | 5) if !reads_help_parameter(row.kind) => {
            if !curve_curve_derivatives(g1, g2, row, ctx, [&mut d1, &mut d2]) {
                return [d1, d2];
            }
        }
        _ => panic!(
            "dm_derivatives (0x3f48e0) of the types {k1} and {k2} with the dimension type {} comes with task B.3",
            row.kind.0
        ),
    }
    radius_terms(g1, g2, minimum, signs, [&mut d1, &mut d2]);
    [d1, d2]
}

/// The components 0 and 1 of a CONCENTRIC with an ellipse:`e_k` for g1 and `−e_k` for g2, for the component k.
fn unit_derivatives(k: i32, [d1, d2]: [&mut GeometryDerivatives; 2]) {
    d1.values[0] = if k == 0 { 1.0 } else { 0.0 };
    d1.values[1] = if k == 1 { 1.0 } else { 0.0 };
    d2.values[0] = -d1.values[0];
    d2.values[1] = -d1.values[1];
}

/// `true` for the dimension types whose derivatives of a curve pair read the help parameters in `dm_derivatives`
/// (0x3f48e0): DISTANCE (0) and TANGENT (7). Each other type takes the angle form (the test `v693 && v693 != 7`). O(1).
const fn reads_help_parameter(kind: ConstraintKind) -> bool {
    kind.0 == 0 || kind.0 == 7
}

/// Multiply the six derivatives of each end by the angle scale S/(2π) of the derivative scales (`LABEL_30` of
/// `dm_derivatives`, 0x3f48e0, with the flag `v663`: the product `S · d`). O(1).
fn scale_angle_derivatives(ctx: &DerivativeContext, [d1, d2]: [&mut GeometryDerivatives; 2]) {
    for (a, b) in d1.values.iter_mut().zip(d2.values.iter_mut()) {
        // The product `S · d` of the original: IEEE multiplication is commutative, thus `d · S` has the same bits.
        *a *= ctx.angle_scale;
        *b *= ctx.angle_scale;
    }
}

/// The derivatives of a line g1 and a curve g2 (an ellipse or a spline) with a dimension type that is not DISTANCE or
/// TANGENT: `dm_derivatives` (0x3f48e0), the decompiled lines 2325 to 2377, `LABEL_147`, and `LABEL_150`. O(1).
///
/// The rotation of the line (the component 1) gets −1 and the rotation of the curve (the component 2) gets −1. The
/// step limits of the two rotations become L₁·2π and 2π·L₂, with L the angle scale (+40) of each end. The rotation of
/// the curve is divided by L₂. A reversed line (+120) negates its offset derivative, and the rotation of the line is
/// divided by L₁. Then each derivative of the two ends is multiplied by the angle scale S/(2π)
/// ([`scale_angle_derivatives`]).
fn line_curve_derivatives(
    g1: &NumericGeometry,
    g2: &NumericGeometry,
    ctx: &DerivativeContext,
    [d1, d2]: [&mut GeometryDerivatives; 2],
) {
    d1.values[1] = -1.0;
    d2.values[2] = -1.0;
    d1.step_limits[1] = g1.angle_scale * TAU;
    d2.step_limits[2] = TAU * g2.angle_scale;
    d2.values[2] /= g2.angle_scale;
    if g1.reversed {
        d1.values[0] = -d1.values[0];
    }
    d1.values[1] /= g1.angle_scale;
    scale_angle_derivatives(ctx, [d1, d2]);
}

/// The derivatives of a curve g1 (an ellipse or a spline) and a line g2 with a dimension type that is not DISTANCE or
/// TANGENT: `dm_derivatives` (0x3f48e0), the decompiled lines 3997 to 4049, `LABEL_74`, and `LABEL_28`. O(1).
///
/// The rotation of the curve (the component 2) gets 1 and the rotation of the line (the component 1) gets 1. The step
/// limits of the two rotations become L₁·2π and 2π·L₂. A reversed line negates its offset derivative, the rotation of
/// the line is divided by L₂, and the rotation of the curve by L₁. Then each derivative is multiplied by S/(2π).
fn curve_line_derivatives(
    g1: &NumericGeometry,
    g2: &NumericGeometry,
    ctx: &DerivativeContext,
    [d1, d2]: [&mut GeometryDerivatives; 2],
) {
    d1.values[2] = 1.0;
    d2.values[1] = 1.0;
    d1.step_limits[2] = g1.angle_scale * TAU;
    d2.step_limits[1] = TAU * g2.angle_scale;
    if g2.reversed {
        d2.values[0] = -d2.values[0];
    }
    d2.values[1] /= g2.angle_scale;
    d1.values[2] /= g1.angle_scale;
    scale_angle_derivatives(ctx, [d1, d2]);
}

/// The derivatives of two curves (ellipses or splines, with no offset type bit) with a dimension type that is not
/// DISTANCE or TANGENT: `dm_derivatives` (0x3f48e0), the decompiled lines 3082 to 3203 and 3650 to 3992. The result is
/// `false` for the early return of the types 44 and 45 (`LABEL_363`), which skips the tail. O(1).
///
/// With k the component of the row (a5), L₁ and L₂ the angle scales (+40), and `e(i)` = 1.0 for i = k, else 0.0:
///
/// - **MAJOR_RADIUS (44) and MINOR_RADIUS (45):** the component 3 (44) or 4 (45) gets 1 for g1 and −1 for g2.
/// - **CONCENTRIC (2):** g1 gets e(0), e(1), and e(2), and g2 their negative values (the sign bit, thus −0.0).
/// - **COINCIDENT (6):** with the same types, the same as CONCENTRIC, and an ellipse also gets e(3) and e(4) with
///   their negative values for g2. Two different types get nothing.
/// - **Each other type** (`LABEL_348`): the rotation (the component 2) gets 1 for g1 and −1 for g2, and the step
///   limits of the two rotations become L₁·2π and 2π·L₂.
///
/// Then the rotation of g2 is divided by L₂ (`LABEL_310`) and the rotation of g1 by L₁ (`LABEL_28`). The type of
/// `LABEL_348` also multiplies each derivative by S/(2π) (`LABEL_30`).
fn curve_curve_derivatives(
    g1: &NumericGeometry,
    g2: &NumericGeometry,
    row: &DerivativeRow,
    ctx: &DerivativeContext,
    [d1, d2]: [&mut GeometryDerivatives; 2],
) -> bool {
    let unit = |i: i32| if row.component == i { 1.0 } else { 0.0 };
    let mut angle = false;
    match row.kind.0 {
        44 | 45 => {
            let i = if row.kind.0 == 44 { 3 } else { 4 };
            d1.values[i] = 1.0;
            d2.values[i] = -1.0;
            return false;
        }
        2 => {
            for i in 0..3 {
                d1.values[i] = unit(i32::try_from(i).unwrap_or(i32::MAX));
                d2.values[i] = -d1.values[i];
            }
        }
        6 => {
            if g1.kind() == g2.kind() {
                let last = if g1.kind() == 3 { 5 } else { 3 };
                for i in 0..last {
                    d1.values[i] = unit(i32::try_from(i).unwrap_or(i32::MAX));
                    d2.values[i] = -d1.values[i];
                }
            }
        }
        _ => {
            d1.values[2] = 1.0;
            d2.values[2] = -1.0;
            d1.step_limits[2] = g1.angle_scale * TAU;
            d2.step_limits[2] = TAU * g2.angle_scale;
            angle = true;
        }
    }
    d2.values[2] /= g2.angle_scale;
    d1.values[2] /= g1.angle_scale;
    if angle {
        scale_angle_derivatives(ctx, [d1, d2]);
    }
    true
}

/// The derivatives of a centre `c` and the point of an ellipse end at its help parameter: `dc` for the centre and
/// `de` for the ellipse `e`. Refer to `ellipse_derivatives`.
fn centre_curve(
    c: Vec2,
    e: &NumericGeometry,
    end: &CurveEnd,
    sigma: f64,
    zero: f64,
    [dc, de]: [&mut GeometryDerivatives; 2],
) {
    let first = end.at.first;
    let length = first.length();
    let tangent = if length > zero {
        Vec2::new(first.x / length, first.y / length)
    } else {
        first
    };
    let n = Vec2::new(tangent.y, -tangent.x);
    let w = c - end.at.point;
    dc.values[0] = n.x * sigma;
    dc.values[1] = sigma * n.y;
    de.values[0] = n.x * -sigma;
    de.values[1] = n.y * -sigma;
    de.values[2] = ((c - e.reference) * -sigma).dot(tangent);
    if let Some(r) = end.radii {
        let normal_of = |v: Vec2| Vec2::new(v.y, -v.x);
        de.values[3] = sigma * (w.dot(normal_of(r.tangent_major)) - r.point_major.dot(n));
        de.values[4] = (w.dot(normal_of(r.tangent_minor)) - r.point_minor.dot(n)) * sigma;
    }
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
            GeometryValue::Conic => panic!("a numeric conic geometry comes with task C.1et"),
            GeometryValue::Parametric => panic!("a numeric parametric curve geometry comes with task CB.P"),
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

    fn ellipse() -> NumericGeometry {
        ng(GeometryValue::Ellipse {
            centre: Vec2::new(0.0, 0.0),
            direction: Vec2::new(1.0, 0.0),
            major_radius: 2.0,
            minor_radius: 1.0,
        })
    }

    fn no_curve(first: bool) -> CurveEnd {
        panic!("no help parameter for the end {first}")
    }

    #[test]
    fn a_concentric_with_an_ellipse_gives_unit_components() {
        let (p, e) = (point(1.0, 2.0), ellipse());
        let mut r = row(ConstraintKind::CONCENTRIC, 0);
        let [d1, d2] = dm_derivatives(&p, &e, &r, &ctx(), None);
        assert_eq!(d1.values, [1.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
        assert_eq!(d2.values[..2], [-1.0, -0.0]);
        assert_eq!(
            d2.values[1].to_bits(),
            0x8000_0000_0000_0000,
            "the original negates the sign bit"
        );
        assert_eq!(
            d2.step_limits[2],
            FRAC_PI_8 * scale(),
            "the rotation of an ellipse is the component 2"
        );
        assert_eq!(d2.step_limits[1], L / A);
        r.component = 1;
        let [d1, d2] = dm_derivatives(&e, &p, &r, &ctx(), None);
        assert_eq!(d1.values[..3], [0.0, 1.0, 0.0]);
        assert_eq!(d2.values[..2], [-0.0, -1.0]);
        // A circle with an ellipse also gets its dr term: s3·s1 for g1 with a minimum-distance root, else s1.
        let c = circle(1.0, 2.0, 0.5);
        let [d1, _] = dm_derivatives(&c, &e, &row(ConstraintKind::CONCENTRIC, 1), &ctx(), None);
        let [s1, _, s3] = CircleRoot(1).signs();
        let dr = if CircleRoot(1).is_minimum_distance() {
            s3 * s1
        } else {
            s1
        };
        assert_eq!(d1.values[2], f64::from(dr));
    }

    #[test]
    fn a_distance_with_an_ellipse_reads_the_help_parameter() {
        let (p, e) = (point(1.0, 3.0), ellipse());
        // P = (0, 1), P′ = (−2, 0): T = (−1, 0) and n = (0, 1). σ = 1 for the root 1.
        let end = CurveEnd {
            at: CurvePoint {
                point: Vec2::new(0.0, 1.0),
                first: Vec2::new(-2.0, 0.0),
                parameter: core::f64::consts::FRAC_PI_2,
            },
            radii: Some(RadiiDerivatives {
                point_major: Vec2::new(0.5, 0.25),
                tangent_major: Vec2::new(1.0, 2.0),
                point_minor: Vec2::new(0.0, 1.0),
                tangent_minor: Vec2::new(-1.0, 0.5),
            }),
        };
        let second = |first: bool| {
            assert!(!first, "the curve is g2");
            end
        };
        let r = row(ConstraintKind::DISTANCE, 1);
        let [d1, d2] = dm_derivatives_with_curve(&p, &e, &r, &ctx(), None, second);
        assert_eq!(d1.values[..2], [0.0, 1.0]);
        assert_eq!(d2.values[..2], [-0.0, -1.0]);
        // ((c − ref)·(−σ))·T = (−0.75, −3.5)·(−1, 0) = 0.75, then the division by L_g.
        assert_eq!(d2.values[2], 0.75 / scale());
        // w = (1, 2): σ·(w·(2, −1) − dPa·n) = 0 − 0.25, and (w·(0.5, 1) − dPb·n)·σ = 2.5 − 1.
        assert_eq!(d2.values[3..5], [-0.25, 1.5]);
        let first = |first: bool| {
            assert!(first, "the curve is g1");
            end
        };
        let [d1, d2] = dm_derivatives_with_curve(&e, &p, &row(ConstraintKind::TANGENT, 2), &ctx(), None, first);
        // The root 2 gives σ = −1.
        assert_eq!(d2.values[..2], [-0.0, -1.0]);
        assert_eq!(d1.values[..2], [0.0, 1.0]);
        assert_eq!(d1.values[2], -0.75 / scale());
        assert_eq!(d1.values[3..5], [0.25, -1.5]);
    }

    #[test]
    #[should_panic(expected = "dm_derivatives (0x3f48e0) of the types 1 and 3 with the dimension type 0")]
    fn a_line_with_an_ellipse_stops() {
        let r = row(ConstraintKind::DISTANCE, 1);
        let _ = dm_derivatives_with_curve(&line(0.0, 0.0, 0.0), &ellipse(), &r, &ctx(), None, no_curve);
    }

    /// An ANGLE, a PARALLEL, and a PERPENDICULAR of a line and an ellipse take the angle form: the two rotations, the
    /// step limits 2π·L, and the product with S/(2π). The help parameter is not read.
    #[test]
    fn an_angle_of_a_line_and_an_ellipse_gives_the_rotations() {
        let (l, e) = (line(0.0, 0.0, 0.3), ellipse());
        let s = scale();
        for kind in [
            ConstraintKind::ANGLE,
            ConstraintKind::PARALLEL,
            ConstraintKind::PERPENDICULAR,
        ] {
            let [d1, d2] = dm_derivatives_with_curve(&l, &e, &row(kind, 1), &ctx(), None, no_curve);
            assert_eq!(d1.values, [0.0, s * (-1.0 / s), 0.0, 0.0, 0.0, 0.0]);
            assert_eq!(d2.values, [0.0, 0.0, s * (-1.0 / s), 0.0, 0.0, 0.0]);
            assert_eq!(d1.step_limits[1], s * TAU);
            assert_eq!(d2.step_limits[2], TAU * s);
            let [d1, d2] = dm_derivatives_with_curve(&e, &l, &row(kind, 2), &ctx(), None, no_curve);
            assert_eq!(d1.values, [0.0, 0.0, s * (1.0 / s), 0.0, 0.0, 0.0]);
            assert_eq!(d2.values, [0.0, s * (1.0 / s), 0.0, 0.0, 0.0, 0.0]);
            assert_eq!((d1.step_limits[2], d2.step_limits[1]), (s * TAU, TAU * s));
        }
        // A reversed line negates its offset derivative: −0.0, then S·(−0.0).
        let reversed = NumericGeometry { reversed: true, ..l };
        let [d1, _] = dm_derivatives_with_curve(&reversed, &e, &row(ConstraintKind::ANGLE, 1), &ctx(), None, no_curve);
        assert_eq!(d1.values[0].to_bits(), 0x8000_0000_0000_0000);
        let [_, d2] = dm_derivatives_with_curve(&e, &reversed, &row(ConstraintKind::ANGLE, 1), &ctx(), None, no_curve);
        assert_eq!(d2.values[0].to_bits(), 0x8000_0000_0000_0000);
    }

    /// The bits of the original (measured with `gdb` in the `matrix` session of the seed 290, size 40): an ANGLE of
    /// an ellipse g1 and a line g2 with the angle scales L₁ = 0x3fdeb2e36c202523 and L₂ = S/(2π) =
    /// 0x3fdee9735b00faec. The rotation of the ellipse gets S·(1/L₁), the rotation of the line S·(1/L₂) = 1.0, and the
    /// two step limits L₁·2π and 2π·L₂. The other step limits are L/A.
    #[test]
    fn the_angle_of_an_ellipse_and_a_line_has_the_bits_of_the_original() {
        let l1 = f64::from_bits(0x3fde_b2e3_6c20_2523);
        let l2 = f64::from_bits(0x3fde_e973_5b00_faec);
        let e = NumericGeometry {
            angle_scale: l1,
            ..ellipse()
        };
        let l = NumericGeometry {
            angle_scale: l2,
            ..line(0.0, 0.0, 0.3)
        };
        let context = DerivativeContext {
            angle_scale: l2,
            ..ctx()
        };
        let [d1, d2] = dm_derivatives_with_curve(&e, &l, &row(ConstraintKind::ANGLE, 1), &context, None, no_curve);
        assert_eq!(d1.values.map(f64::to_bits), [0, 0, 0x3ff0_1c6f_fe43_c3f6, 0, 0, 0]);
        assert_eq!(d2.values.map(f64::to_bits), [0, 0x3ff0_0000_0000_0000, 0, 0, 0, 0]);
        // The other step limits are L/A of the globals (0x408f3fffffffffff in the session), here of this context.
        let limit = (ctx().linear / ctx().angular).to_bits();
        assert_eq!(
            d1.step_limits[..3].iter().map(|v| v.to_bits()).collect::<Vec<_>>(),
            [limit, limit, 0x4008_1c5b_42ff_72a7]
        );
        assert_eq!(
            d2.step_limits[..3].iter().map(|v| v.to_bits()).collect::<Vec<_>>(),
            [limit, 0x4008_4735_a696_194e, limit]
        );
    }

    /// Two ellipses: the angle form, CONCENTRIC and COINCIDENT with the unit components, and the radius types 44 and
    /// 45, which return before the tail.
    #[test]
    fn the_derivatives_of_two_ellipses_follow_the_dimension_type() {
        let e = ellipse();
        let s = scale();
        let [d1, d2] = dm_derivatives_with_curve(&e, &e, &row(ConstraintKind::ANGLE, 1), &ctx(), None, no_curve);
        assert_eq!(d1.values, [0.0, 0.0, s * (1.0 / s), 0.0, 0.0, 0.0]);
        assert_eq!(d2.values, [0.0, 0.0, s * (-1.0 / s), 0.0, 0.0, 0.0]);
        assert_eq!((d1.step_limits[2], d2.step_limits[2]), (s * TAU, TAU * s));
        let mut r = row(ConstraintKind::CONCENTRIC, 1);
        for k in 0..3 {
            r.component = k;
            let [d1, d2] = dm_derivatives_with_curve(&e, &e, &r, &ctx(), None, no_curve);
            let i = usize::try_from(k).expect("a component");
            let expected = if i == 2 { 1.0 / s } else { 1.0 };
            assert_eq!(d1.values[i], expected);
            assert_eq!(d2.values[i], -expected);
            assert_eq!(
                d2.values[(i + 1) % 3].to_bits(),
                0x8000_0000_0000_0000,
                "−0.0 for the other components"
            );
            assert_eq!(d1.values[3..], [0.0; 3]);
            assert_eq!(d2.step_limits[2], FRAC_PI_8 * s, "no angle form");
        }
        r = row(ConstraintKind::COINCIDENT, 1);
        r.component = 4;
        let [d1, d2] = dm_derivatives_with_curve(&e, &e, &r, &ctx(), None, no_curve);
        assert_eq!(d1.values, [0.0, 0.0, 0.0, 0.0, 1.0, 0.0]);
        assert_eq!(d2.values[4], -1.0);
        let [d1, d2] = dm_derivatives_with_curve(&e, &e, &row(ConstraintKind(44), 1), &ctx(), None, no_curve);
        assert_eq!((d1.values[3], d2.values[3]), (1.0, -1.0));
        let [d1, d2] = dm_derivatives_with_curve(&e, &e, &row(ConstraintKind(45), 1), &ctx(), None, no_curve);
        assert_eq!((d1.values[4], d2.values[4]), (1.0, -1.0));
    }

    #[test]
    #[should_panic(expected = "dm_derivatives (0x3f48e0) of the types 3 and 3 with the dimension type 7")]
    fn a_tangent_of_two_ellipses_stops() {
        let r = row(ConstraintKind::TANGENT, 1);
        let _ = dm_derivatives_with_curve(&ellipse(), &ellipse(), &r, &ctx(), None, no_curve);
    }

    #[test]
    #[should_panic(expected = "the help parameter of the ellipse end 1 of dm_derivatives (0x3f48e0)")]
    fn a_distance_with_an_ellipse_needs_the_help_parameter() {
        let _ = dm_derivatives(
            &point(0.0, 0.0),
            &ellipse(),
            &row(ConstraintKind::DISTANCE, 1),
            &ctx(),
            None,
        );
    }

    #[test]
    fn normalise_gives_x_for_a_short_vector() {
        assert_eq!(normalise(Vec2::new(3.0, 4.0)), Vec2::new(0.6, 0.8));
        assert_eq!(normalise(Vec2::new(1e-21, 0.0)), Vec2::new(1.0, 0.0));
        assert_eq!(normalise(Vec2::new(f64::NAN, 0.0)), Vec2::new(1.0, 0.0));
        assert_eq!(normalise(Vec2::ZERO), Vec2::new(1.0, 0.0));
    }
}
