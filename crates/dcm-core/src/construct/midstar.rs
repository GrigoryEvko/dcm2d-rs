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
/// For two lines: `DCM2_lines_intersect` is not ported for this path (task B.4, part d, the lines step).
#[must_use]
pub fn make_midstar_axis(a1: &BondGeometry, a2: &BondGeometry, root: i32, ctx: &ViewContext) -> BondGeometry {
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
        let _ = direction;
        panic!("DCM2_lines_intersect (0x5caa30) of make_midstar_axis comes with task B.4, part d (the lines step)");
    };
    BondGeometry::new(GeometryKind::LINE, GeometryValue::Line { point, direction })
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

    fn point(x: f64, y: f64) -> BondGeometry {
        BondGeometry::new(
            GeometryKind::POINT,
            GeometryValue::Point {
                position: Vec2::new(x, y),
            },
        )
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
