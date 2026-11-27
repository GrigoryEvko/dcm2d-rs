//! The axis of a midpoint star: `DCM2_make_midstar_axis` (0x71f9d0, a `.constprop.0` clone), task B.4.
//!
//! `DCM2_bond_data::convert_from_midpoint` (0x2be910) changes a `MIDSTAR_CEN` (48) bond into a COINCIDENT (6) bond
//! of the centre g3 and a new line: the axis of the two ends g1 and g2. The point g3 must be on that axis.

use d3u::geom::Vec2;

use super::geometry::{BondGeometry, ViewContext};
use crate::model::geometry::GeometryValue;
use crate::model::kinds::GeometryKind;

/// The factor of the mean of two points (the double at 0xb89010).
const HALF: f64 = 0.5;

/// `DCM2_make_midstar_axis(a1, a2, root, line)` (0x71f9d0): the axis of the two ends `a1` and `a2`. The result is the
/// new line of `convert_from_midpoint`, which the original makes with the base point (0, 0) and the direction (1, 0)
/// and then changes with `set_fdirection` (0x5bd860) and `set_fbase_point` (0x5bd500). O(1).
///
/// - **Two points** (`a1` +24 is 0): with p1 and p2 from slot 50 `point_value(true)`, the direction is
///   `(n.y, −n.x)` with `n = normalise(p2 − p1)`, and the base point is `0.5·(p1 + p2)`. This is the perpendicular
///   bisector.
/// - **Two lines**: with u1 and u2 from slot 52 `line_direction(true, true)` after `D3U_normalise`, the code tests
///   `A <= |u1 × u2|` (`comisd` with `jbe` at 0x71fb96, thus a NaN also gives this path). Then the direction is
///   `normalise(u2 − u1)` for the root 1 and `normalise(u2 + u1)` for the other roots: the two angle bisectors.
///   Else (parallel lines) the direction is u1. The base point is the intersection of the two lines
///   (`DCM2_lines_intersect`, 0x5caa30). For parallel lines it is `0.5·(q1 + q2)` with the base points of slot 51.
///
/// # Panics
///
/// For a geometry that is not a point or a line.
#[must_use]
pub fn make_midstar_axis(a1: &BondGeometry, a2: &BondGeometry, root: i32, ctx: &ViewContext) -> BondGeometry<'static> {
    let (direction, point) = if a1.kind == GeometryKind::POINT {
        let (p1, p2) = (a1.value(ctx), a2.value(ctx));
        let n = (p2 - p1).normalised();
        let direction = Vec2::new(n.y, -n.x);
        let sum = p1 + p2;
        (direction, Vec2::new(HALF * sum.x, HALF * sum.y))
    } else {
        let u1 = a1.line_direction(ctx, true, true).normalised();
        let u2 = a2.line_direction(ctx, true, true).normalised();
        let direction = if crate::branch::jbe(ctx.angular, u1.cross(u2).abs()) {
            if root == 1 {
                (u2 - u1).normalised()
            } else {
                (u2 + u1).normalised()
            }
        } else {
            u1
        };
        let point = lines_intersect(a1, a2, ctx).unwrap_or_else(|| {
            let sum = a1.line_base_point(ctx) + a2.line_base_point(ctx);
            Vec2::new(HALF * sum.x, HALF * sum.y)
        });
        (direction, point)
    };
    BondGeometry::new(GeometryKind::LINE, GeometryValue::Line { point, direction })
}

/// `DCM2_lines_intersect(a1, a2, &x, &far)` (0x5caa30) with `DCM2_ray_2d::intersects` (0x567160): the intersection
/// of two lines, or `None` for parallel lines. O(1).
///
/// The constructor of each ray (0x567000) reads the point with slot 169 `value(true)` (the base point of a line)
/// and the direction with slot 172 `direction(true, true)` (slot 52, normalised one time). With `k = d1 × d2`, the
/// lines are parallel if `|k| <= A`. Else `x = q1 + ((q2 − q1) × (d2 / k))·d1`. The flag of a far intersection
/// (`k < 0.02` and `|x| > 1000·L/A`) has no reader in `DCM2_make_midstar_axis` and in `lpattern_value` (0x7b8f80).
pub(crate) fn lines_intersect(a1: &BondGeometry, a2: &BondGeometry, ctx: &ViewContext) -> Option<Vec2> {
    let (q1, d1) = (a1.value(ctx), a1.direction(ctx));
    let (q2, d2) = (a2.value(ctx), a2.direction(ctx));
    let k = d1.cross(d2);
    if k.abs() <= ctx.angular {
        return None;
    }
    let t = (q2 - q1).cross(Vec2::new(d2.x / k, d2.y / k));
    Some(q1 + Vec2::new(t * d1.x, t * d1.y))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::view::ApplyState;

    fn ctx() -> ViewContext {
        ViewContext {
            state: ApplyState(0),
            angular: 1.0e-10,
            epsilon: 1.0e-10,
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

    fn line(px: f64, py: f64, dx: f64, dy: f64) -> BondGeometry<'static> {
        BondGeometry::new(
            GeometryKind::LINE,
            GeometryValue::Line {
                point: Vec2::new(px, py),
                direction: Vec2::new(dx, dy),
            },
        )
    }

    #[test]
    fn the_axis_of_two_lines_is_a_bisector_through_the_intersection() {
        let (a, b) = (line(0.0, 0.0, 1.0, 0.0), line(2.0, 2.0, 0.0, 1.0));
        let GeometryValue::Line { point, direction } = make_midstar_axis(&a, &b, 1, &ctx()).value else {
            panic!("the axis is a line");
        };
        assert_eq!(point, Vec2::new(2.0, 0.0));
        assert_eq!(direction, Vec2::new(-1.0, 1.0).normalised());
        let GeometryValue::Line { direction, .. } = make_midstar_axis(&a, &b, 2, &ctx()).value else {
            panic!("the axis is a line");
        };
        assert_eq!(direction, Vec2::new(1.0, 1.0).normalised());
    }

    #[test]
    fn the_axis_of_two_parallel_lines_is_the_mid_line() {
        let (a, b) = (line(0.0, 0.0, 1.0, 0.0), line(4.0, 2.0, 1.0, 0.0));
        let axis = make_midstar_axis(&a, &b, 1, &ctx());
        assert_eq!(
            axis.value,
            GeometryValue::Line {
                point: Vec2::new(2.0, 1.0),
                direction: Vec2::new(1.0, 0.0),
            }
        );
    }

    #[test]
    fn the_axis_of_two_points_is_the_perpendicular_bisector() {
        let axis = make_midstar_axis(&point(0.0, 0.0), &point(4.0, 0.0), 1, &ctx());
        assert_eq!(
            axis.value,
            GeometryValue::Line {
                point: Vec2::new(2.0, 0.0),
                direction: Vec2::new(0.0, -1.0),
            }
        );
        assert_eq!(axis.kind, GeometryKind::LINE);
    }
}
