//! The identity test of two geometries: `DCM2_geometry::identical(other, L, A, both)` (0x5c35e0).
//!
//! The test reads the two geometries in one view. L is the linear resolution and A is the angular resolution. The
//! constructions (for example `DCM2_t_1d_1a`, 0xb25c70), the rigid sets (`DCM2_rig::consistency_check`, 0x92f4a0),
//! and the symmetry tests call it.
//!
//! The port has the cases of the points, the lines, the circles, and the types that give `true` with no read. The
//! other cases stop with a panic that gives the task.

use d3u::geom::Vec2;

use crate::branch;
use crate::construct::geometry::{BondGeometry, ViewContext};
use crate::model::kinds::GeometryKind;
use crate::system::failure::rig::{geometries_concentric, geometries_parallel};

/// The type bits of the two circle types (0x404): `CIRCLE` and `FIXED_RADIUS_CIRCLE`. Two geometries of different
/// types are identical only if the two type bits have a bit of this mask.
const CIRCLE_TYPE_BITS: u32 = 0x404;

/// The distance of a point from a line: `DCM2_gm_distance_to_point(p, line)` (0x5c2ec0, case 1). O(1).
///
/// The result is |(p − b) × d|. The direction d (slot 52 with `(true, true)`) comes first, then the base point b
/// (slot 51 with `true`) of the line in the view.
#[must_use]
pub fn distance_to_line(p: Vec2, line: &BondGeometry, ctx: &ViewContext) -> f64 {
    let d = line.line_direction(ctx, true, true);
    let b = line.line_base_point(ctx);
    (p - b).cross(d).abs()
}

/// `DCM2_gm_distance_to_point(p, g)` (0x5c2ec0): the distance of the point `p` from the geometry `g` in the view, or
/// `None` for a type that the port does not have. O(1).
///
/// - A point (0): `sqrt(v · v)` with v = q − p and q the value of `g` (slot 50 with `true`).
/// - A line (1): [`distance_to_line`].
/// - A circle (2 and 12): |length(p − c) − r|, with the centre c (slot 53 with `true`) and the radius r (slot 54 with
///   `true`).
/// - The types 4 thru 18, except 12: 0.
/// - The ellipse (3, `DCM2_ellipse_distance_to_point`) and the types 19 and more: `None`.
#[must_use]
pub fn distance_to_point(p: Vec2, g: &BondGeometry, ctx: &ViewContext) -> Option<f64> {
    match g.kind.0 {
        0 => {
            let v = g.value(ctx) - p;
            Some(d3u::maths::sqrt(v.dot(v)))
        }
        1 => Some(distance_to_line(p, g, ctx)),
        2 | 12 => {
            let length = (p - g.value(ctx)).length();
            Some((length - g.radius(ctx)).abs())
        }
        4..=18 => Some(0.0),
        _ => None,
    }
}

/// `DCM2_equal_radii(g1, g2, L)` (0x5c0600). The type of g1 selects the test. O(1).
///
/// - The two circle types (2 and 12): L > |r1 − r2|, with r the radius of each geometry in the view (slot 54 with
///   `true`, g1 first).
/// - An ellipse (3): L > |a1 − a2| (`jbe` gives `false`), then L > |b1 − b2|, with a the major radius (slot 57 with
///   `true`) and b the minor radius (slot 58 with `true`), g1 first each time.
/// - Each other type: `false`.
///
/// Each compare is `comisd`: a NaN gives `false`.
pub(crate) fn equal_radii(g1: &BondGeometry, g2: &BondGeometry, linear: f64, ctx: &ViewContext) -> bool {
    match g1.kind {
        GeometryKind::ELLIPSE => {
            let (a1, a2) = (g1.ellipse_major_radius(ctx, true), g2.ellipse_major_radius(ctx, true));
            if branch::jbe(linear, (a1 - a2).abs()) {
                return false;
            }
            let (b1, b2) = (g1.ellipse_minor_radius(ctx, true), g2.ellipse_minor_radius(ctx, true));
            !branch::jbe(linear, (b1 - b2).abs())
        }
        GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE => {
            let (r1, r2) = (g1.radius(ctx), g2.radius(ctx));
            !branch::jbe(linear, (r1 - r2).abs())
        }
        _ => false,
    }
}

/// Return `true` if the two lines are identical: case 1 of `DCM2_geometry::identical` (0x5c3ee9). O(1).
///
/// 1. `geometries_parallel(g1, g2, L, A)` gives `false`: `false`. With `both`, the code makes the same test inline
///    (0x5c4168): A > |d1 × d2|, with d2 read first (`jbe`: a NaN gives `false`).
/// 2. L > `distance_to_line(b1, g2)`, with b1 the base point of g1 (slot 51 with `true`), gives `true`.
/// 3. Else, without `both`: `false`. With `both`: L > `distance_to_line(b2, g1)`, with b2 the base point of g2.
///
/// Each compare is `comisd` with `ja` or `setnbe`: a NaN distance does not give `true`.
fn lines_identical(
    g1: &BondGeometry,
    g2: &BondGeometry,
    linear: f64,
    angular: f64,
    both: bool,
    ctx: &ViewContext,
) -> bool {
    if !geometries_parallel(g1, g2, angular, ctx) {
        return false;
    }
    if !branch::jbe(linear, distance_to_line(g1.line_base_point(ctx), g2, ctx)) {
        return true;
    }
    both && !branch::jbe(linear, distance_to_line(g2.line_base_point(ctx), g1, ctx))
}

/// `DCM2_spline::spline_control_point(i, false, true)` (slot 142, 0x5db040) of the spline `g`: (w x, w y)/w of the
/// control point i of the curve if w > 0, else (0, 0). In a state other than 0, the transform of the geometry follows
/// (`apply_transform_to`). A `DCM2_copy_geometry` (0x5dd620) reads the curve of its original and applies its own
/// transform. O(1).
pub(crate) fn spline_control_point(g: &BondGeometry, i: usize, ctx: &ViewContext) -> Vec2 {
    let spline = g
        .spline
        .expect("the geometry of a spline borrows its curve (BondGeometry::spline)");
    let [wx, wy, w] = spline.curve.points[i];
    let p = if w > 0.0 { Vec2::new(wx / w, wy / w) } else { Vec2::ZERO };
    if ctx.state.0 != 0 {
        g.apply_transform_to(p, ctx)
    } else {
        p
    }
}

/// `DCM2_spline::spline_same_attributes(g2, true)` (slot 149, 0x5db1d0) of the spline `g1`: `true` if the two curves
/// have the same order, the same count of control points, the same weights (for a rational curve, |w1 − w2| is not
/// more than the angular resolution A of the manager globals +96), and the same knots
/// (`DCM2_geometry::parameter_values_equal`, slot 85, 0x76dee0). A `DCM2_copy_geometry` (0x5dd700) asks its original.
/// O(n) in the control points and the knots.
///
/// # Panics
///
/// For two knots that are not exactly equal: the tests of `parameter_values_equal` with the curve derivatives come
/// with task B.3.
fn spline_same_attributes(g1: &BondGeometry, g2: &BondGeometry, angular: f64) -> bool {
    let (Some(s1), Some(s2)) = (g1.spline, g2.spline) else {
        panic!("the geometry of a spline borrows its curve (BondGeometry::spline)");
    };
    let (c1, c2) = (s1.curve, s2.curve);
    if c1.degree != c2.degree || c1.points.len() != c2.points.len() {
        return false;
    }
    if (c1.rational || c2.rational)
        && c1
            .points
            .iter()
            .zip(&c2.points)
            .any(|(p1, p2)| (p1[2] - p2[2]).abs() > angular)
    {
        return false;
    }
    let count = c1.degree + 1 + c1.points.len();
    for k in 0..count {
        let (t1, t2) = (c1.knots[k], c2.knots[k]);
        assert!(
            t1 == t2,
            "DCM2_geometry::parameter_values_equal (0x76dee0) of two different knots in DCM2_splines_identical \
             (0x5c1400) comes with task B.3"
        );
    }
    true
}

/// `DCM2_splines_identical(g1, g2, L, A)` (0x5c1400): `true` if the two splines are the same curve in the view. O(n) in
/// the control points.
///
/// 1. With the directions d2 and d1 (slot 172, g2 first), A must be more than |d1 × d2| (`comisd`: a NaN gives
///    `false`).
/// 2. [`spline_same_attributes`] of g1 and g2.
/// 3. With the directions read again, d1 · d2 must be more than 0.0.
/// 4. Each control point i of g1 (slot 141 gives the count of g1) must be not farther than L from the control point i
///    of g2 ([`spline_control_point`], g1 first).
fn splines_identical(g1: &BondGeometry, g2: &BondGeometry, linear: f64, angular: f64, ctx: &ViewContext) -> bool {
    let d2 = g2.direction(ctx);
    let d1 = g1.direction(ctx);
    if branch::jbe(angular, d1.cross(d2).abs()) {
        return false;
    }
    if !spline_same_attributes(g1, g2, ctx.angular) {
        return false;
    }
    let d2 = g2.direction(ctx);
    let d1 = g1.direction(ctx);
    if d1.dot(d2) <= 0.0 || d1.dot(d2).is_nan() {
        return false;
    }
    let n = g1
        .spline
        .expect("the geometry of a spline borrows its curve (BondGeometry::spline)")
        .curve
        .points
        .len();
    (0..n).all(|i| {
        let p1 = spline_control_point(g1, i, ctx);
        let p2 = spline_control_point(g2, i, ctx);
        (p1 - p2).length() <= linear || (p1 - p2).length().is_nan()
    })
}

/// The case of two conics of `DCM2_geometry::identical(g1, g2, L, A, both)` (0x5c39bd thru 0x5c3ad8): `true` if the two
/// conics have the same control points in the view. O(n) in the control points.
///
/// 1. The byte "bezier" (slot 152, [`super::geometry::ConicRef::bezier`]) of g1 and of g2 must be the same.
/// 2. For a Bezier conic: |ρ1 − ρ2| must not be more than A, with ρ the rho of the active cache (slot 156). The
///    compare is `comisd` with `ja`: a NaN does not give `false`.
/// 3. The number of control points (slot 158) of g1 and of g2 must be the same.
/// 4. For each control point i (the count of g1 read again at each step): |p1 − p2| must not be more than L, with p
///    the control point i with the transform of the state (slot 159 with `true`), g2 first.
///
/// # Panics
///
/// If a geometry of the type 6 has no conic curve.
fn conics_identical(g1: &BondGeometry, g2: &BondGeometry, linear: f64, angular: f64, ctx: &ViewContext) -> bool {
    const NO_CURVE: &str = "the geometry of a conic borrows its curve (BondGeometry::conic)";
    let (c1, c2) = (g1.conic.expect(NO_CURVE), g2.conic.expect(NO_CURVE));
    if c1.bezier() != c2.bezier() {
        return false;
    }
    if c1.bezier() && !branch::jbe((c1.curve.rho - c2.curve.rho).abs(), angular) {
        return false;
    }
    let n = c1.curve.points.len();
    if n != c2.curve.points.len() {
        return false;
    }
    let point = |g: &BondGeometry, c: &super::geometry::ConicRef, i: usize| {
        let p = c.curve.conic_control_point(i);
        if ctx.state.0 == 0 {
            p
        } else {
            g.apply_transform_to(p, ctx)
        }
    };
    (0..n).all(|i| {
        let p2 = point(g2, &c2, i);
        let p1 = point(g1, &c1, i);
        branch::jbe((p1 - p2).length(), linear)
    })
}

/// `DCM2_geometry::identical(g1, g2, L, A, both)` (0x5c35e0): `true` if g1 and g2 are the same geometry in the view.
/// O(1).
///
/// 1. Two different types give `false`, unless the two type bits have a bit of 0x404 (two circles). The original
///    compares the types of `copy_base` (slot 121). The base of a copy has the type of the copy.
/// 2. Slot 123 (`a_copy_parametric`) gives `true` only for a `DCM2_copy_parametric` (0x5d3d00). Then the code goes
///    to the parametric case (0x5c3699). The types of a parametric copy stop at step 3, thus the port does not read
///    slot 123.
/// 3. The switch (0x5c3688) on the type of g1:
///    - A point (0): L > |v1 − v2|, with v the value (slot 169) and v2 read first.
///    - A line (1): `geometries_parallel(g1, g2, L, A)` (the same test inline with `both`), then L >
///      `distance_to_line(b1, g2)`, with b1 the base point of g1. Else, only with `both`: L >
///      `distance_to_line(b2, g1)`, with b2 the base point of g2.
///    - A circle (2 and 12): L > |c1 − c2|, as for a point. Then `DCM2_equal_radii(g1, g2, L)` (0x5c0600).
///    - An ellipse (3, 0x5c3f66): L > |c1 − c2| (`jbe` gives `false`), as for a point. Then `DCM2_equal_radii` and
///      `geometries_parallel(g1, g2, L, A)` (0x5c00e0) of the major directions.
///    - A spline (5): `DCM2_splines_identical` (0x5c1400): the directions, the attributes of the curves, and the
///      control points.
///    - A conic (6, 0x5c39bd): `conics_identical`, the byte "bezier", the rho, and the control points.
///    - The types 11, 13, 14, 24, and 27: `true`.
///    - The types 15, 22, 23, and each type that is not in the range 0 thru 27: `false`.
///
/// # Panics
///
/// For the other types: the curves (4 and 18 thru 21, task B.3), the sets (7 thru 10, task B.5), and the
/// patterns and the relative transform (16, 17, 25, and 26, task B.4). Also if a value does not agree with its type.
#[must_use]
pub fn identical(
    g1: &BondGeometry,
    g2: &BondGeometry,
    linear: f64,
    angular: f64,
    both: bool,
    ctx: &ViewContext,
) -> bool {
    let circles = g1.type_bit() & CIRCLE_TYPE_BITS != 0 && g2.type_bit() & CIRCLE_TYPE_BITS != 0;
    if g1.kind != g2.kind && !circles {
        return false;
    }
    let (case, task) = match g1.kind.0 {
        0 => return geometries_concentric(g1, g2, linear, ctx),
        1 => return lines_identical(g1, g2, linear, angular, both, ctx),
        2 | 12 => return geometries_concentric(g1, g2, linear, ctx) && equal_radii(g1, g2, linear, ctx),
        3 => {
            return geometries_concentric(g1, g2, linear, ctx)
                && equal_radii(g1, g2, linear, ctx)
                && geometries_parallel(g1, g2, angular, ctx);
        }
        11 | 13 | 14 | 24 | 27 => return true,
        6 => return conics_identical(g1, g2, linear, angular, ctx),
        4 => (
            "the parametric case (0x5c3699, DCM2_geometry::parametrics_identical)",
            "B.3",
        ),
        5 => return splines_identical(g1, g2, linear, angular, ctx),
        18..=21 => ("the offset curves (0x5c3b20, slots 114 and 129)", "B.3"),
        7..=10 => ("the sets (0x5c3af8, DCM2_geometry::same_transform)", "B.5"),
        16 | 17 => ("the patterns (0x5c3c47 and 0x5c3d00, slot 86)", "B.4"),
        25 => ("the 2D pattern (0x5c4004, slots 91 and 87)", "B.4"),
        26 => (
            "the relative transform (0x5c3db5, DCM2_geometry::relative_transform)",
            "B.4",
        ),
        _ => return false,
    };
    panic!(
        "{case} of DCM2_geometry::identical (0x5c35e0) for the type {} comes with task {task}",
        g1.kind
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::geometry::GeometryValue;
    use crate::model::kinds::GeometryKind;
    use crate::model::view::ApplyState;

    /// The linear resolution of the profile `comsol_batch`, measured with `gdb` at 0xb2600d (approximately 1e-8)
    const L: f64 = f64::from_bits(0x3e45_798e_e230_8c3a);
    /// The angular resolution of the profile `comsol_batch`, measured with `gdb` at 0xb2600d (approximately 1e-11)
    const A: f64 = f64::from_bits(0x3da5_fd7f_e179_6496);

    /// The view of the state 0: the cached values with no transform.
    fn view() -> ViewContext {
        ViewContext {
            state: ApplyState(0),
            angular: A,
            epsilon: 1.0e-13,
            renorm: false,
        }
    }

    fn line(p: [f64; 2], d: [f64; 2]) -> BondGeometry<'static> {
        BondGeometry::new(
            GeometryKind::LINE,
            GeometryValue::Line {
                point: Vec2::new(p[0], p[1]),
                direction: Vec2::new(d[0], d[1]),
            },
        )
    }

    fn point(p: [f64; 2]) -> BondGeometry<'static> {
        BondGeometry::new(
            GeometryKind::POINT,
            GeometryValue::Point {
                position: Vec2::new(p[0], p[1]),
            },
        )
    }

    fn circle(kind: GeometryKind, c: [f64; 2], radius: f64) -> BondGeometry<'static> {
        BondGeometry::new(
            kind,
            GeometryValue::Circle {
                centre: Vec2::new(c[0], c[1]),
                radius,
            },
        )
    }

    /// The result for the two values of the last argument.
    fn both_ways(g1: &BondGeometry, g2: &BondGeometry) -> (bool, bool) {
        (
            identical(g1, g2, L, A, false, &view()),
            identical(g1, g2, L, A, true, &view()),
        )
    }

    #[test]
    fn two_coincident_lines_are_identical() {
        // The lines of lk_vertical: one base point and the direction (0, 1), with a different length and sign.
        let a = line([0.1, -0.05], [0.0, 1.0]);
        let b = line([0.1, 3.0], [0.0, -2.0]);
        assert_eq!(both_ways(&a, &b), (true, true));
        assert_eq!(both_ways(&b, &a), (true, true));
    }

    #[test]
    fn parallel_lines_at_a_distance_and_lines_at_an_angle_are_not_identical() {
        let a = line([0.0, 0.0], [1.0, 0.0]);
        assert_eq!(both_ways(&a, &line([0.0, 1.0e-6], [1.0, 0.0])), (false, false));
        assert_eq!(both_ways(&a, &line([0.0, 0.0], [1.0, 1.0e-9])), (false, false));
    }

    #[test]
    fn the_second_base_point_counts_only_with_the_last_argument() {
        // The cross product of the directions is 1e-12 < A. The base point of g1 is 1e-7 from g2, but the base
        // point of g2 is on g1.
        let g1 = line([1.0e5, 0.0], [1.0, 0.0]);
        let g2 = line([0.0, 0.0], [1.0, 1.0e-12]);
        assert!(distance_to_line(Vec2::new(1.0e5, 0.0), &g2, &view()) > L);
        assert_eq!(both_ways(&g1, &g2), (false, true));
        assert_eq!(both_ways(&g2, &g1), (true, true));
    }

    #[test]
    fn a_nan_base_point_is_not_identical() {
        let a = line([0.0, 0.0], [1.0, 0.0]);
        assert_eq!(both_ways(&a, &line([f64::NAN, 0.0], [1.0, 0.0])), (false, false));
        assert_eq!(both_ways(&line([f64::NAN, 0.0], [1.0, 0.0]), &a), (false, false));
        // `D3U_normalise` (0xb5f8e0) gives (1, 0) for a NaN direction. Thus that line is along the x axis.
        assert_eq!(both_ways(&a, &line([0.0, 0.0], [f64::NAN, 0.0])), (true, true));
        assert_eq!(
            both_ways(&line([0.0, 0.0], [0.0, 1.0]), &line([0.0, 0.0], [f64::NAN, 0.0])),
            (false, false)
        );
    }

    #[test]
    fn points_and_circles_compare_the_value_and_the_radius() {
        assert_eq!(both_ways(&point([1.0, 2.0]), &point([1.0, 2.0 + 1.0e-9])), (true, true));
        assert_eq!(both_ways(&point([1.0, 2.0]), &point([1.0, 2.1])), (false, false));
        let c = circle(GeometryKind::CIRCLE, [0.0, 0.0], 2.0);
        let fixed = circle(GeometryKind::FIXED_RADIUS_CIRCLE, [0.0, 0.0], 2.0);
        assert_eq!(both_ways(&c, &fixed), (true, true));
        assert_eq!(both_ways(&fixed, &c), (true, true));
        let larger = circle(GeometryKind::CIRCLE, [0.0, 0.0], 3.0);
        assert_eq!(both_ways(&c, &larger), (false, false));
        assert_eq!(
            both_ways(&c, &circle(GeometryKind::CIRCLE, [0.0, 1.0], 2.0)),
            (false, false)
        );
    }

    #[test]
    fn different_types_are_not_identical() {
        let l = line([0.0, 0.0], [1.0, 0.0]);
        let p = point([0.0, 0.0]);
        assert_eq!(both_ways(&l, &p), (false, false));
        assert_eq!(both_ways(&p, &l), (false, false));
        assert_eq!(
            both_ways(&p, &circle(GeometryKind::CIRCLE, [0.0, 0.0], 1.0)),
            (false, false)
        );
    }

    #[test]
    fn the_types_with_no_read_give_a_constant() {
        let of_kind = |k: i32| BondGeometry::new(GeometryKind(k), GeometryValue::Point { position: Vec2::ZERO });
        for k in [11, 13, 14, 24, 27] {
            assert_eq!(both_ways(&of_kind(k), &of_kind(k)), (true, true), "the type {k}");
        }
        for k in [15, 22, 23, 28, -1] {
            assert_eq!(both_ways(&of_kind(k), &of_kind(k)), (false, false), "the type {k}");
        }
    }

    fn ellipse(c: [f64; 2], d: [f64; 2], major: f64, minor: f64) -> BondGeometry<'static> {
        BondGeometry::new(
            GeometryKind::ELLIPSE,
            GeometryValue::Ellipse {
                centre: Vec2::new(c[0], c[1]),
                direction: Vec2::new(d[0], d[1]),
                major_radius: major,
                minor_radius: minor,
            },
        )
    }

    #[test]
    fn ellipses_compare_the_centre_the_radii_and_the_direction() {
        let e = ellipse([1.0, 2.0], [1.0, 0.0], 3.0, 2.0);
        assert_eq!(both_ways(&e, &ellipse([1.0, 2.0], [-1.0, 0.0], 3.0, 2.0)), (true, true));
        assert_eq!(
            both_ways(&e, &ellipse([1.0, 2.1], [1.0, 0.0], 3.0, 2.0)),
            (false, false)
        );
        assert_eq!(
            both_ways(&e, &ellipse([1.0, 2.0], [1.0, 0.0], 3.5, 2.0)),
            (false, false)
        );
        assert_eq!(
            both_ways(&e, &ellipse([1.0, 2.0], [1.0, 0.0], 3.0, 2.5)),
            (false, false)
        );
        assert_eq!(
            both_ways(&e, &ellipse([1.0, 2.0], [0.0, 1.0], 3.0, 2.0)),
            (false, false)
        );
        assert!(
            !equal_radii(&point([1.0, 2.0]), &e, L, &view()),
            "a point has no radius"
        );
    }

    #[test]
    #[should_panic(expected = "a read of a spline curve of the geometry type 5 with no curve")]
    fn a_spline_with_no_curve_stops() {
        let s = BondGeometry::new(GeometryKind::SPLINE, GeometryValue::Point { position: Vec2::ZERO });
        let _ = identical(&s, &s, L, A, false, &view());
    }
}
