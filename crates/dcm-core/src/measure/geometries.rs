//! The geometry tests of the constraints with a third geometry, for slot 107 (task S.3, part c): the distance of a
//! point to a geometry, and the midpoint.

use d3u::geom::Vec2;

use crate::construct::bond::BondGlobals;
use crate::construct::ellipse;
use crate::construct::geometry::{BondGeometry, ViewContext};
use crate::model::kinds::GeometryKind;

/// The distance of a point to a geometry: `DCM2_gm_distance_to_point(p, g)` (0x5c2ec0). O(1).
///
/// - A point q: `sqrt(v·v)` with v = q − p.
/// - A line with the base point q (slot 51) and the direction d (slot 52, transformed and normalised):
///   `|(p − q) × d|`.
/// - A circle with the centre c and the radius r: `||p − c| − r|`.
/// - The types 4 to 18 and the other types: 0.0.
///
/// # Panics
///
/// For an ellipse (3) and an offset ellipse (19): [`gm_distance_to_point_in`] gives the distances of the ellipses.
#[must_use]
pub fn gm_distance_to_point(p: Vec2, g: &BondGeometry, view: &ViewContext) -> f64 {
    match g.kind {
        GeometryKind::POINT => {
            let v = g.value(view) - p;
            d3u::maths::sqrt(v.dot(v))
        }
        GeometryKind::LINE => {
            let d = g.line_direction(view, true, true);
            let q = g.line_base_point(view);
            (p - q).cross(d).abs()
        }
        GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE => {
            let c = g.value(view);
            ((p - c).length() - g.radius(view)).abs()
        }
        GeometryKind(3 | 19) => panic!(
            "DCM2_gm_distance_to_point (0x5c2ec0) of an ellipse needs the resolutions: use gm_distance_to_point_in"
        ),
        _ => 0.0,
    }
}

/// `DCM2_gm_distance_to_point(p, g)` (0x5c2ec0) with the resolutions of `globals`: [`gm_distance_to_point`], and
/// for an ellipse (3) `DCM2_ellipse_distance_to_point(p, g)` (0x445d10). O(k) for an ellipse in the k iterations of
/// the projection, else O(1).
///
/// The ellipse distance is |P − p|, with P the point of the ellipse nearest to p
/// ([`ellipse::ellipse_projected_point_of`]: slot 55 gives the centre c, `DCM2_ellipse_parameter(g, p − c)`, the
/// static `ellipse_projected_point(p, t, g, false, &failed)`, and `DCM2_ellipse_point`). The flag `failed` is not
/// read. `gdb` measured the first call from `re_order_nodes` (0xaa9572) in the CAD seeds 19801, 14418, and 7939: the
/// bits 0x3ff4a73250106215, 0x3fca5334e5db2106, and 0x3fe4e4ffc5212595, the same as the port.
///
/// An offset ellipse (19) gives `DCM2_offset_ellipse_distance_to_point(p, g)` (0x5dab00,
/// [`ellipse::offset_ellipse_distance_to_point`]).
///
/// # Panics
///
/// For the panics of [`ellipse::ellipse_projected_point`].
#[must_use]
pub fn gm_distance_to_point_in(p: Vec2, g: &BondGeometry, globals: &BondGlobals) -> f64 {
    match g.kind {
        GeometryKind::ELLIPSE => {
            let (q, _) = ellipse::ellipse_projected_point_of(p, g, globals);
            (q - p).length()
        }
        GeometryKind::OFFSET_ELLIPSE => ellipse::offset_ellipse_distance_to_point(p, g, globals),
        _ => gm_distance_to_point(p, g, &globals.view),
    }
}

/// Return `true` if g3 is the midpoint of g1 and g2: `DCM2_geometries_midpoint(g1, g2, g3, L)` (0x5c3410). O(1).
///
/// Two ends of different types give `false`. m is the position of g3 (slot 169).
///
/// - Two points p1 and p2: 2L > ||p1 − m| − |p2 − m||. The test does not need m on the line of p1 and p2.
/// - Two lines: L > |dist(m, g1) − dist(m, g2)| ([`gm_distance_to_point`]).
/// - Other types: `false`.
///
/// Each compare is `comisd` with `seta`: a NaN gives `false`.
#[must_use]
pub fn geometries_midpoint(
    g1: &BondGeometry,
    g2: &BondGeometry,
    g3: &BondGeometry,
    linear: f64,
    view: &ViewContext,
) -> bool {
    if g1.kind != g2.kind {
        return false;
    }
    let m = g3.value(view);
    match g1.kind {
        GeometryKind::POINT => {
            let (p1, p2) = (g1.value(view), g2.value(view));
            let a = (p1 - m).length();
            linear + linear > (a - (p2 - m).length()).abs()
        }
        GeometryKind::LINE => {
            let a = gm_distance_to_point(m, g1, view);
            linear > (a - gm_distance_to_point(m, g2, view)).abs()
        }
        _ => false,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::geometry::GeometryValue;
    use crate::model::view::ApplyState;

    const L: f64 = 1.0e-8;

    fn view() -> ViewContext {
        ViewContext {
            state: ApplyState(4),
            angular: 1.0e-11,
            epsilon: 10.0 * f64::EPSILON,
            renorm: false,
        }
    }

    fn point(x: f64, y: f64) -> BondGeometry<'static> {
        BondGeometry::new(
            GeometryKind::POINT,
            GeometryValue::Point {
                position: Vec2::new(x, y),
            },
        )
    }

    fn line(x: f64, y: f64, dx: f64, dy: f64) -> BondGeometry<'static> {
        BondGeometry::new(
            GeometryKind::LINE,
            GeometryValue::Line {
                point: Vec2::new(x, y),
                direction: Vec2::new(dx, dy),
            },
        )
    }

    #[test]
    fn the_distance_to_a_point_a_line_and_a_circle() {
        let p = Vec2::new(3.0, 4.0);
        assert_eq!(gm_distance_to_point(p, &point(0.0, 0.0), &view()), 5.0);
        assert_eq!(gm_distance_to_point(p, &line(0.0, 1.0, 2.0, 0.0), &view()), 3.0);
        let c = BondGeometry::new(
            GeometryKind::CIRCLE,
            GeometryValue::Circle {
                centre: Vec2::ZERO,
                radius: 2.0,
            },
        );
        assert_eq!(gm_distance_to_point(p, &c, &view()), 3.0);
    }

    #[test]
    fn a_midpoint_compares_the_two_distances() {
        let (a, b) = (point(0.0, 0.0), point(4.0, 0.0));
        assert!(geometries_midpoint(&a, &b, &point(2.0, 0.0), L, &view()));
        // The test does not need the midpoint on the line of the two points.
        assert!(geometries_midpoint(&a, &b, &point(2.0, 5.0), L, &view()));
        assert!(!geometries_midpoint(&a, &b, &point(2.1, 0.0), L, &view()));
        // The tolerance of two points is 2L, and of two lines L.
        assert!(geometries_midpoint(&a, &b, &point(2.0 + 0.6 * L, 0.0), L, &view()));
        let (x, y) = (line(0.0, 0.0, 1.0, 0.0), line(0.0, 4.0, -1.0, 0.0));
        assert!(geometries_midpoint(&x, &y, &point(7.0, 2.0), L, &view()));
        assert!(!geometries_midpoint(&x, &y, &point(7.0, 2.0 + 0.6 * L), L, &view()));
        // Two ends of different types.
        assert!(!geometries_midpoint(&a, &x, &point(0.0, 0.0), L, &view()));
    }
}
