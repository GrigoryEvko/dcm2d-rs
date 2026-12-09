//! The values of the geometry that the application gives.
//!
//! The library reads these values through the callbacks before each solve (notes section 27.1), and keeps
//! them without a change. A construction writes a transform, not new values (notes section 24). The
//! transform slots and the views are in task P0.2.

use d3u::geom::Vec2;

/// The values of one geometry, as the application gives them.
///
/// This type covers the points, the lines, the circles, the patterns, and the ellipses. The curves and the sets come
/// with tasks B.3 and B.5.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum GeometryValue {
    /// A point: `DCM_point_point`.
    Point {
        /// The position
        position: Vec2,
    },
    /// A line: `DCM_line_point` and `DCM_line_direction`.
    ///
    /// The library keeps the direction of the application without a change (`DCM2_line::set_fdirection`
    /// writes it at line+440). The measures normalise it. Thus the length of the direction has no effect,
    /// but its sign is significant (notes section 38).
    Line {
        /// A point on the line
        point: Vec2,
        /// The direction, with its length and sign from the application
        direction: Vec2,
    },
    /// A circle or a fixed-radius circle: `DCM_circle_center` and `DCM_circle_radius`.
    Circle {
        /// The centre
        centre: Vec2,
        /// The radius
        radius: f64,
    },
    /// A linear pattern (the type 16) or a circular pattern (the type 17): the internal fields of `DCM2_pattern`.
    /// The application gives no value: the start value comes from `pattern_start_value`, and the axis from the
    /// reference.
    Pattern {
        /// The axis (+408): the direction of a linear pattern, or the centre of a circular pattern
        axis: Vec2,
        /// The value of the pattern (+392): the step
        value: f64,
        /// The sense (slot 96, `pattern_sense`): +424 of a circular pattern, and 1 for a linear pattern
        sense: i32,
        /// The application supplies the value (+400): `app_supplies_value` (slot 105, 0x34bf00)
        app_supplies: bool,
    },
    /// An ellipse (`DCM2_ellipse`, type 3): `DCM_ellipse_center`, `DCM_ellipse_direction`,
    /// `DCM_ellipse_major_radius`, and `DCM_ellipse_minor_radius` (notes section 123.2).
    Ellipse {
        /// The centre (+536)
        centre: Vec2,
        /// The major direction (+552), normalised
        direction: Vec2,
        /// The major radius (+568)
        major_radius: f64,
        /// The minor radius (+576)
        minor_radius: f64,
    },
    /// A 2D pattern (the type 25): the internal fields of `DCM2_patt2d`. The application gives no value.
    Pattern2d {
        /// The two values (+392, +400) with no transform
        values: [f64; 2],
        /// The directions of the two references in the present view: slot 172 (`direction(true, true)`) of the
        /// geometries +416 and +424. The original reads them at each call of `patt2d_directions` (slot 91, 0x5b07e0).
        directions: [Vec2; 2],
        /// The reads of the references with no cache that the two directions made, in their sequence. Each call of
        /// `patt2d_directions` puts them into the read log again, because the original asks the application at each
        /// call (refer to `crate::construct::geometry::record_frustum_read`)
        reads: [Option<crate::construct::geometry::FrustumRead>; 4],
    },
    /// A spline (`DCM2_spline`, type 5). The value is only a mark: the curve and the copy of the application data are
    /// in `Geometry::spline` of the system, because they do not have a fixed size. Slot 175 of a spline
    /// (`DCM2_spline::update_cached_value`, 0x5dbde0) calls no callback.
    Spline,
    /// A conic (`DCM2_conic`, type 6). The value is only a mark: the curve and the copy of the application data are in
    /// `Geometry::conic` of the system. Slot 175 of a conic (`DCM2_conic::update_cached_value`, 0x3056a0) has no body.
    Conic,
    /// A parametric curve of the application (`DCM2_parametric`, type 4). The value is only a mark: the frame
    /// direction, the limits, and the caches are in `Geometry::parametric` of the system. The application evaluates the
    /// curve at each read that the evaluation cache does not give.
    Parametric,
    /// A relative transform (`DCM2_relative_transform`, type 26): the transform +392 of the geometry. Slot 175
    /// (`update_cached_value`, 0x94a2b0) writes it from `relative_transform_transform`.
    RelativeTransform {
        /// The transform (+392 thru +447)
        transform: crate::model::transform::Transform2d,
    },
}
