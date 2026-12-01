//! The geometry tests of `DCM2_between_fixed` for fixed points, lines, and circles (notes section 120.2, step 8).
//!
//! Each test compares a distance with the linear resolution L (manager globals +88), or a cross product with the
//! angular resolution A (+96). All compares are strict, and no compare uses a squared value. A NaN gives `false`.
//! The functions use [`Vec2::length`] and [`Vec2::normalised`], as the original uses `D3U_vec2::length` and
//! `D3U_normalise`.

use d3u::geom::Vec2;

use crate::branch::jbe;
use crate::construct::bond::BondGlobals;
use crate::construct::ellipse::ellipse_projected_point_of;
use crate::construct::geometry::BondGeometry;
use crate::measure::dimension_points::gm_near_point_with_globals;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::GeometryKind;

/// `DCM2_ellipse_coincident_to_point(p, g, L)` (0x445eb0), the case of an ellipse in `DCM2_geometries_coincident`
/// (0x5c4ab0). O(k) in the k iterations of the projection.
///
/// 1. Slots 108 and 109 (the extensions) of an ellipse give null, thus the test with the radii comes first.
/// 2. M is the major radius (slot 57 with `true`, read first) and m the minor radius (slot 58). If m > M
///    (`comisd` with `jbe` not taken), the two change places. r is |p − c|, with c the centre (slot 55).
/// 3. If r − M > L (`ja`), the result is `false`. Else, if not m − r <= L (`jbe` not taken), the result is
///    `false`. Thus a NaN goes to step 4.
/// 4. The point P of the ellipse nearest to p ([`ellipse_projected_point_of`]: `DCM2_ellipse_parameter` of
///    p − c, the static `ellipse_projected_point` with `false`, and `DCM2_ellipse_point`). The result is
///    L > |P − p| (`setnbe`).
///
/// # Panics
///
/// As [`ellipse_projected_point_of`].
#[must_use]
pub fn ellipse_coincident_to_point(p: Vec2, g: &BondGeometry, linear: f64, globals: &BondGlobals) -> bool {
    let ctx = &globals.view;
    let (major, minor) = (g.ellipse_major_radius(ctx, true), g.ellipse_minor_radius(ctx, true));
    let (large, small) = if jbe(minor, major) {
        (major, minor)
    } else {
        (minor, major)
    };
    let r = (p - g.ellipse_centre(ctx, true)).length();
    if !jbe(r - large, linear) || !jbe(small - r, linear) {
        return false;
    }
    let (q, _) = ellipse_projected_point_of(p, g, globals);
    !jbe(linear, (q - p).length())
}

/// `DCM2_geometries_tangent(g1, g2, L)` (0x5cd530) for a pair with an ellipse (the type 3). O(1) for a rejected
/// pair, else the cost of `DCM2_gm_near_point`.
///
/// E is the ellipse (g1 if g1 is an ellipse, else g2), and O is the other geometry. With c the centre of E (slot 55
/// with `true`) and a its major radius (slot 57), K is L + a. The first tests reject a pair that is too far away:
///
/// - O is an ellipse: (c − c2) · (c − c2) > (K + a2)², with a2 the major radius of O (read first) and c2 its centre.
/// - O is a circle (2 or 12): | |c − c2| − r2 | > K, with the centre c2 (slot 53) and the radius r2 (slot 54).
/// - O is a line: |(c − b) × d| > K, with the direction d (slot 52, read first) and the base point b (slot 51).
///
/// Each compare is `comisd` with `ja`. Else `DCM2_gm_near_point(&R, &Q, g2, g1, &failed)` (0x5ccef0) gives the near
/// points, and the result is L > |R − Q| if `failed` is false.
///
/// # Panics
///
/// Where [`gm_near_point_with_globals`] panics.
#[must_use]
pub fn tangent_with_ellipse(g1: &BondGeometry, g2: &BondGeometry, linear: f64, globals: &BondGlobals) -> bool {
    let ctx = &globals.view;
    let (e, o) = if g1.kind == GeometryKind::ELLIPSE {
        (g1, g2)
    } else {
        (g2, g1)
    };
    let c = e.ellipse_centre(ctx, true);
    let k = linear + e.ellipse_major_radius(ctx, true);
    let far = match o.kind {
        GeometryKind::ELLIPSE => {
            let a2 = o.ellipse_major_radius(ctx, true);
            let v = c - o.ellipse_centre(ctx, true);
            !jbe(v.dot(v), (k + a2) * (k + a2))
        }
        GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE => {
            let length = (c - o.value(ctx)).length();
            !jbe((length - o.radius(ctx)).abs(), k)
        }
        GeometryKind::LINE => {
            let d = o.line_direction(ctx, true, true);
            let b = o.line_base_point(ctx);
            !jbe((c - b).cross(d).abs(), k)
        }
        _ => false,
    };
    if far {
        return false;
    }
    let (r, q, failed) = gm_near_point_with_globals(g2, g1, linear, globals);
    !failed && !jbe(linear, (r - q).length())
}

/// `DCM2_gm_distance_to_point(p, g)` (0x5c2ec0) for a line or a circle: `|(p − q) × d̂|` for the line through `q`
/// with the unit direction `d̂` (slot 52 of the geometry), and `| |p − c| − r |` for the circle. `None` for a point.
#[must_use]
pub fn distance_to_point(p: Vec2, g: GeometryValue) -> Option<f64> {
    match g {
        GeometryValue::Line { point, direction } => Some((p - point).cross(direction.normalised()).abs()),
        GeometryValue::Circle { centre, radius } => Some(((p - centre).length() - radius).abs()),
        GeometryValue::Point { .. } => None,
        GeometryValue::Pattern { .. } | GeometryValue::Pattern2d { .. } => {
            panic!("the distance to a pattern geometry comes with task B.4")
        }
        GeometryValue::Ellipse { .. } => {
            panic!("DCM2_gm_distance_to_point (0x5c2ec0) of an ellipse comes with task B.3")
        }
        GeometryValue::Spline => panic!("DCM2_gm_distance_to_point (0x5c2ec0) of a spline comes with task B.3"),
        GeometryValue::Conic => panic!("DCM2_gm_distance_to_point (0x5c2ec0) of a conic comes with task C.1et"),
        GeometryValue::Parametric => {
            panic!("DCM2_gm_distance_to_point (0x5c2ec0) of a parametric curve comes with task CB.P")
        }
        GeometryValue::RelativeTransform { .. } => {
            panic!("DCM2_gm_distance_to_point (0x5c2ec0) of a relative transform comes with task B.4")
        }
    }
}

/// `DCM2_geometries_coincident(point, curve, L, A)` (0x5c4ab0) for a point and a line, a circle, or a spline:
/// `L > distance_to_point` (`comisd` with `setnbe` at 0x5c4b68).
///
/// The types 4 thru 11, 13 thru 18, and more than 19 have no distance function: the distance is the constant 999.0
/// (`dbl_B99A20`, 0x5c4b60). Thus a point and a parametric curve (4), a spline (5), or a conic (6) give `L > 999.0`.
#[must_use]
pub fn point_on_curve(p: Vec2, curve: GeometryValue, linear: f64) -> bool {
    match curve {
        GeometryValue::Spline | GeometryValue::Conic | GeometryValue::Parametric => linear > 999.0,
        _ => distance_to_point(p, curve).is_some_and(|d| linear > d),
    }
}

/// `DCM2_lines_intersect` with `DCM2_ray_2d::intersects` (0x567160): the intersection of the line through `q1` with
/// the direction `d1` and the line through `q2` with the direction `d2`. `None` if `|d1 × d2| <= A` (the lines are
/// parallel). Else `q1 + ((q2 − q1) × (d2 / k))·d1` with `k = d1 × d2`.
///
/// Interpretation: the rays use the unit directions of the lines.
#[must_use]
pub fn lines_intersect(q1: Vec2, d1: Vec2, q2: Vec2, d2: Vec2, angular: f64) -> Option<Vec2> {
    let (d1, d2) = (d1.normalised(), d2.normalised());
    let k = d1.cross(d2);
    if k.abs() <= angular {
        return None;
    }
    let t = (q2 - q1).cross(Vec2::new(d2.x / k, d2.y / k));
    Some(q1 + Vec2::new(d1.x * t, d1.y * t))
}

/// `DCM2_geometries_tangent(g1, g2, L)` (0x5cd530) for a line and a circle, or for two circles. The result is
/// `L > |R − Q|` for the two near points of `DCM2_gm_near_point(&R, &Q, g2, g1, &f)`. Two lines are never tangent.
///
/// - A line and a circle: F is the foot of the centre on the line. If `|F − c| >= L`, `|R − Q|` is
///   `| |F − c| − r |`. Else the line goes through the centre, and the near points are a radius apart.
/// - Two circles, with `D = |c2 − c1|` (0x5cdca0, 0x5cdba0):
///   - If `|D − r1| < L` and `|D − r2| < L`: R is c2 and Q is c1.
///   - Else, if `|D − r1| >= L` and `r2 <= r1`: R is `c1 + r1·unit(c2 − c1)`, and Q is `c2 + r2·unit(R − c2)`.
///   - Else: Q is `c2 + r2·unit(c1 − c2)`, and R is `c1 + r1·unit(Q − c1)`.
///
/// Interpretation: the flag `f` of the near point is false for these cases, and the case of a line through the
/// centre gives the distance `r`.
#[must_use]
pub fn tangent(g1: GeometryValue, g2: GeometryValue, linear: f64) -> bool {
    let along = |p: Vec2, r: f64, towards: Vec2| {
        let u = towards.normalised();
        p + Vec2::new(r * u.x, r * u.y)
    };
    let distance = match (g1, g2) {
        (GeometryValue::Line { point, direction }, GeometryValue::Circle { centre, radius })
        | (GeometryValue::Circle { centre, radius }, GeometryValue::Line { point, direction }) => {
            let d = direction.normalised();
            let s = (centre - point).dot(d);
            let foot = point + Vec2::new(d.x * s, d.y * s);
            let gap = (foot - centre).length();
            if gap >= linear { (gap - radius).abs() } else { radius }
        }
        (GeometryValue::Circle { centre: c1, radius: r1 }, GeometryValue::Circle { centre: c2, radius: r2 }) => {
            let d = (c2 - c1).length();
            let (e1, e2) = ((d - r1).abs(), (d - r2).abs());
            let (r, q) = if e1 < linear && e2 < linear {
                (c2, c1)
            } else if e1 >= linear && r2 <= r1 {
                let r = along(c1, r1, c2 - c1);
                (r, along(c2, r2, r - c2))
            } else {
                let q = along(c2, r2, c1 - c2);
                (along(c1, r1, q - c1), q)
            };
            (r - q).length()
        }
        _ => return false,
    };
    linear > distance
}

#[cfg(test)]
mod tests {
    use super::*;

    const L: f64 = 1.0e-8;

    fn circle(x: f64, y: f64, r: f64) -> GeometryValue {
        GeometryValue::Circle {
            centre: Vec2::new(x, y),
            radius: r,
        }
    }

    fn line(x: f64, y: f64, dx: f64, dy: f64) -> GeometryValue {
        GeometryValue::Line {
            point: Vec2::new(x, y),
            direction: Vec2::new(dx, dy),
        }
    }

    #[test]
    fn a_point_on_a_circle_or_a_line_is_coincident() {
        assert!(point_on_curve(Vec2::new(2.0, 0.0), circle(0.0, 0.0, 2.0), L));
        assert!(!point_on_curve(Vec2::new(1.0, 1.0), circle(1.0, 1.0, 2.0), L));
        assert!(point_on_curve(Vec2::new(3.0, 0.0), line(0.0, 0.0, 2.0, 0.0), L));
        assert!(!point_on_curve(Vec2::new(5.0, 5.0), line(0.0, 0.0, 1.0, 0.0), L));
        assert!(!point_on_curve(Vec2::new(f64::NAN, 0.0), line(0.0, 0.0, 1.0, 0.0), L));
    }

    #[test]
    fn a_point_and_a_spline_compare_l_with_the_constant_999() {
        // The point (1, 0) of `b3_spline_point` is not on the spline, and the original does not measure a distance.
        assert!(!point_on_curve(Vec2::new(1.0, 0.0), GeometryValue::Spline, L));
        assert!(!point_on_curve(Vec2::ZERO, GeometryValue::Spline, 999.0));
        assert!(point_on_curve(Vec2::ZERO, GeometryValue::Spline, 1000.0));
        assert!(!point_on_curve(Vec2::ZERO, GeometryValue::Spline, f64::NAN));
    }

    #[test]
    fn two_lines_intersect_unless_they_are_parallel() {
        let x = lines_intersect(
            Vec2::ZERO,
            Vec2::new(1.0, 0.0),
            Vec2::new(3.0, -1.0),
            Vec2::new(0.0, 2.0),
            1.0e-11,
        );
        assert_eq!(x, Some(Vec2::new(3.0, 0.0)));
        let parallel = lines_intersect(
            Vec2::ZERO,
            Vec2::new(1.0, 0.0),
            Vec2::new(0.0, 1.0),
            Vec2::new(-1.0, 0.0),
            1.0e-11,
        );
        assert_eq!(parallel, None);
    }

    #[test]
    fn the_tangent_tests_of_lines_and_circles() {
        assert!(tangent(line(0.0, 2.0, 1.0, 0.0), circle(5.0, 0.0, 2.0), L));
        assert!(tangent(circle(5.0, 0.0, 2.0), line(0.0, -2.0, 1.0, 0.0), L));
        assert!(!tangent(line(0.0, 3.0, 1.0, 0.0), circle(5.0, 0.0, 2.0), L));
        assert!(!tangent(line(0.0, 0.0, 1.0, 0.0), circle(5.0, 0.0, 2.0), L));
        assert!(tangent(circle(0.0, 0.0, 1.0), circle(3.0, 0.0, 2.0), L));
        assert!(tangent(circle(0.0, 0.0, 3.0), circle(1.0, 0.0, 2.0), L));
        assert!(!tangent(circle(0.0, 0.0, 1.0), circle(10.0, 3.0, 2.5), L));
        assert!(!tangent(line(0.0, 0.0, 1.0, 0.0), line(0.0, 0.0, 0.0, 1.0), L));
    }
}
