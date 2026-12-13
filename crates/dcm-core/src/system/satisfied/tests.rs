use std::f64::consts::FRAC_PI_2;

use dcm_types::AppPtr;
use dcm_types::enums::DType;

use super::SatisfiedMeasure;
use crate::model::view::ApplyState;
use crate::system::System;
use crate::system::test_app::{Shape, TestApp};

/// Make a system with two geometries (1 and 2) and one constraint (9) of the type and the value. The first geometry
/// is fixed. The result is the system and the d node.
fn model(a: Shape, b: Shape, kind: DType, value: f64) -> (System<TestApp>, super::Id<super::DNode>) {
    let mut app = TestApp::default();
    app.shapes.insert(1, a);
    app.shapes.insert(2, b);
    app.dimensions.insert(9, (kind, value));
    let mut s = System::new(app, 1.0e-8, 1000.0);
    let g1 = s.add_g(AppPtr::from_addr(1)).expect("the first geometry");
    let g2 = s.add_g(AppPtr::from_addr(2)).expect("the second geometry");
    s.fix(g1);
    let d = s.add_d(AppPtr::from_addr(9), g1, g2).expect("a constraint");
    s.globals.apply_state = ApplyState(4);
    s.app.take_log();
    (s, d)
}

/// The result of slot 107 for a model of [`model`].
fn satisfied(a: Shape, b: Shape, kind: DType, value: f64) -> bool {
    let (s, d) = model(a, b, kind, value);
    assert_eq!(s.d_satisfied_measure(d), SatisfiedMeasure::Measured);
    s.d_node_satisfied(d)
}

/// The test of the angle step handler (0x9d4f60): a stepper needs a help object in the partition and an ANGLE whose
/// value is π/4 or more from its measure (`map_into_range` of the measure into the range of the value ± π).
#[test]
fn an_angle_far_from_its_value_needs_the_angle_steps_only_with_a_help_object() {
    let x = Shape::Line([0.0, 0.0], [1.0, 0.0]);
    let (mut s, d) = model(x, Shape::Line([0.0, 0.0], [0.0, 1.0]), DType::Angle, 0.0);
    s.globals.apply_state = ApplyState(0);
    let p = s.partition_of_d(d);
    assert!(s.angle_step_handler(p).is_none(), "no help object");
    s.d_nodes[d].data.vectors[0] = crate::model::help_vector::VectorEnd::new(crate::model::kinds::GeometryKind::LINE);
    assert!(s.d_nodes[d].data.vectors[0].is_some());
    let handler = s.angle_step_handler(p).expect("π/2 from the value 0");
    // ceil((π/2) / (π/4)) = 2 steps.
    assert_eq!(handler.n_steps, 2);
    assert_eq!(handler.steppers.len(), 1);
    let (mut s, d) = model(x, Shape::Line([0.0, 0.0], [1.0, 0.3]), DType::Angle, 0.0);
    s.globals.apply_state = ApplyState(0);
    s.d_nodes[d].data.vectors[0] = crate::model::help_vector::VectorEnd::new(crate::model::kinds::GeometryKind::LINE);
    let p = s.partition_of_d(d);
    assert!(s.angle_step_handler(p).is_none(), "0.29 from the value 0");
}

#[test]
fn a_distance_of_two_points_compares_the_magnitudes_with_l() {
    let (p, q) = (Shape::Point([0.0, 0.0]), Shape::Point([3.0, 4.0]));
    assert!(satisfied(p, q, DType::Distance, 5.0));
    assert!(satisfied(p, q, DType::Distance, -5.0));
    assert!(!satisfied(p, q, DType::Distance, 5.1));
}

/// Near the linear resolution L (1e-8), the measure of `DCM2_m_1d` decides: |m| − |t| is −L/2 or −2L.
#[test]
fn a_distance_near_the_linear_resolution_uses_the_measure_of_m_1d() {
    let (p, q) = (Shape::Point([0.0, 0.0]), Shape::Point([3.0, 4.0]));
    assert!(satisfied(p, q, DType::Distance, 5.0 + 0.5e-8));
    assert!(!satisfied(p, q, DType::Distance, 5.0 + 2.0e-8));
    let line = Shape::Line([0.0, 0.0], [1.0, 0.0]);
    assert!(satisfied(line, Shape::Point([7.0, 3.0]), DType::Distance, 3.0 + 0.5e-8));
    assert!(!satisfied(
        line,
        Shape::Point([7.0, 3.0]),
        DType::Distance,
        3.0 + 2.0e-8
    ));
}

#[test]
fn a_coincident_point_on_a_line_is_satisfied() {
    let line = Shape::Line([0.0, 0.0], [1.0, 0.0]);
    assert!(satisfied(line, Shape::Point([7.0, 0.0]), DType::Coincident, 0.0));
    assert!(!satisfied(line, Shape::Point([7.0, 0.5]), DType::Coincident, 0.0));
}

#[test]
fn a_coincident_identity_of_two_points_uses_the_measure_with_no_help_points() {
    // `initialise_d_node` gives a COINCIDENT of two points the bits 0x101: the identity bit 0 of +296.
    for (q, expected) in [([2.0, 1.0], true), ([2.0, 1.5], false)] {
        let (mut s, d) = model(Shape::Point([2.0, 1.0]), Shape::Point(q), DType::Coincident, 0.0);
        s.d_nodes[d].flags |= 0x101;
        assert_eq!(s.d_node_satisfied(d), expected, "{q:?}");
    }
}

#[test]
fn a_coincident_identity_of_two_circles_uses_the_identical_test() {
    // The IDENTICAL of `make_constraint` gives its COINCIDENT of two circles the bits 0x101.
    let circle = Shape::Circle([2.0, 1.0], 0.5);
    let cases = [
        (circle, true),
        (Shape::Circle([2.0, 1.0], 0.5 + 1.0e-9), true),
        (Shape::Circle([2.0, 1.0], 0.6), false),
        (Shape::Circle([2.0, 1.1], 0.5), false),
    ];
    for (other, expected) in cases {
        let (mut s, d) = model(circle, other, DType::Coincident, 0.0);
        s.d_nodes[d].flags |= 0x101;
        assert_eq!(s.d_node_satisfied(d), expected, "{other:?}");
    }
}

#[test]
#[should_panic(expected = "measure_dimension (0x415ac0) of an identity COINCIDENT with the offset bit")]
fn a_coincident_identity_with_the_offset_bit_stops() {
    let circle = Shape::Circle([2.0, 1.0], 0.5);
    let (mut s, d) = model(circle, circle, DType::Coincident, 0.0);
    s.d_nodes[d].flags |= 0x105;
    let _ = s.d_node_satisfied(d);
}

#[test]
#[should_panic(expected = "parametric_coincident_satisfied (0x40aa70)")]
fn a_coincident_identity_with_a_parametric_end_stops() {
    let (mut s, d) = model(
        Shape::Point([2.0, 1.0]),
        Shape::Point([2.0, 1.0]),
        DType::Coincident,
        0.0,
    );
    s.d_nodes[d].flags |= 0x101;
    let g2 = s.bonds[s.d_nodes[d].bonds[1]].g_node;
    s.geometry_mut(g2).kind = crate::model::kinds::GeometryKind(4);
    let _ = s.d_node_satisfied(d);
}

#[test]
fn an_angle_wraps_the_difference_by_two_pi() {
    let (a, b) = (Shape::Line([0.0, 0.0], [1.0, 0.0]), Shape::Line([0.0, 0.0], [0.0, 1.0]));
    assert!(satisfied(a, b, DType::Angle, FRAC_PI_2));
    assert!(satisfied(a, b, DType::Angle, FRAC_PI_2 + std::f64::consts::TAU));
    assert!(!satisfied(a, b, DType::Angle, 1.0));
}

#[test]
fn parallel_and_perpendicular_compare_with_the_angular_resolution() {
    let x = Shape::Line([0.0, 0.0], [1.0, 0.0]);
    let y = Shape::Line([0.0, 1.0], [0.0, 1.0]);
    let slope = Shape::Line([0.0, 1.0], [0.6, 0.8]);
    assert!(satisfied(x, Shape::Line([0.0, 2.0], [-1.0, 0.0]), DType::Parallel, 0.0));
    assert!(!satisfied(x, slope, DType::Parallel, 0.0));
    assert!(satisfied(x, y, DType::Perpendicular, 0.0));
    assert!(!satisfied(x, slope, DType::Perpendicular, 0.0));
}

#[test]
fn concentric_and_equal_radius_compare_with_the_linear_resolution() {
    let c = Shape::Circle([1.0, 2.0], 2.0);
    assert!(satisfied(Shape::Point([1.0, 2.0]), c, DType::Concentric, 0.0));
    assert!(!satisfied(Shape::Point([1.0, 2.1]), c, DType::Concentric, 0.0));
    assert!(satisfied(c, Shape::Circle([5.0, 5.0], 2.0), DType::EqualRadius, 0.0));
    assert!(!satisfied(c, Shape::Circle([5.0, 5.0], 3.0), DType::EqualRadius, 0.0));
}

#[test]
fn a_distance_of_a_point_and_a_circle_uses_the_dimension_points_of_the_root() {
    for (value, expected) in [(3.0, true), (3.5, false)] {
        let (mut s, d) = model(
            Shape::Point([5.0, 0.0]),
            Shape::Circle([0.0, 0.0], 2.0),
            DType::Distance,
            value,
        );
        s.d_nodes[d].circle_roots[1] = 1;
        assert_eq!(s.d_node_satisfied(d), expected);
    }
}

/// The result of slot 107 for a model of [`model`] with the circle root 1.
fn satisfied_with_root_1(a: Shape, b: Shape, kind: DType, value: f64) -> bool {
    let (mut s, d) = model(a, b, kind, value);
    s.d_nodes[d].circle_roots[1] = 1;
    assert_eq!(s.d_satisfied_measure(d), SatisfiedMeasure::Measured);
    s.d_node_satisfied(d)
}

#[test]
fn a_distance_with_the_circle_first_or_two_circles_is_measured() {
    let c = Shape::Circle([0.0, 0.0], 2.0);
    assert!(satisfied_with_root_1(c, Shape::Point([5.0, 0.0]), DType::Distance, 3.0));
    assert!(!satisfied_with_root_1(
        c,
        Shape::Point([5.0, 0.0]),
        DType::Distance,
        2.0
    ));
    // Two circles: the gap of the minimum distance.
    assert!(satisfied_with_root_1(
        c,
        Shape::Circle([6.0, 0.0], 1.0),
        DType::Distance,
        3.0
    ));
    assert!(!satisfied_with_root_1(
        c,
        Shape::Circle([6.0, 0.0], 1.0),
        DType::Distance,
        2.5
    ));
}

#[test]
fn a_tangent_compares_the_gap_with_l() {
    let line = Shape::Line([0.0, 0.0], [1.0, 0.0]);
    assert!(satisfied_with_root_1(
        line,
        Shape::Circle([0.0, 2.0], 2.0),
        DType::Tangent,
        0.0
    ));
    assert!(!satisfied_with_root_1(
        line,
        Shape::Circle([0.0, 5.0], 2.0),
        DType::Tangent,
        0.0
    ));
    let c = Shape::Circle([0.0, 0.0], 2.0);
    assert!(satisfied_with_root_1(
        c,
        Shape::Circle([3.0, 0.0], 1.0),
        DType::Tangent,
        0.0
    ));
    assert!(!satisfied_with_root_1(
        c,
        Shape::Circle([3.5, 0.0], 1.0),
        DType::Tangent,
        0.0
    ));
}

#[test]
fn a_radius_compares_the_value_with_the_radius() {
    for (value, expected) in [(2.0, true), (2.5, false)] {
        let mut app = TestApp::default();
        app.shapes.insert(2, Shape::Circle([0.0, 0.0], 2.0));
        app.dimensions.insert(10, (DType::Radius, value));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let c = s.add_g(AppPtr::from_addr(2)).expect("a circle");
        let r = s.add_r(AppPtr::from_addr(10), c).expect("a radius");
        s.globals.apply_state = ApplyState(4);
        assert_eq!(s.r_satisfied_measure(r), SatisfiedMeasure::Measured);
        assert_eq!(s.r_node_satisfied(r), expected);
    }
}

/// A CURVE_LENGTH r node compares its value with the length of its curve: the perimeter of the ellipse with the
/// radii 2 and 1 is 9.688448220547675. The result does not depend on the r node before it.
#[test]
fn a_curve_length_compares_the_value_with_the_length_of_the_curve() {
    for value in [9.688_448_220_547_675, 2.0] {
        let mut app = TestApp::default();
        app.shapes.insert(2, Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 2.0, 1.0));
        app.dimensions.insert(10, (DType::MajorRadius, 2.0));
        app.dimensions.insert(11, (DType::CurveLength, value));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let c = s.add_g(AppPtr::from_addr(2)).expect("an ellipse");
        let radius = s.add_r(AppPtr::from_addr(10), c).expect("a major radius");
        let length = s.add_r(AppPtr::from_addr(11), c).expect("a curve length");
        s.globals.apply_state = ApplyState(4);
        let m = s.curve_length_r_measure(length).expect("the length of an ellipse");
        assert!((m - 9.688_448_220_547_675).abs() < 1.0e-6, "the length {m}");
        let expected = s.globals.resolutions.linear > (value - m).abs();
        assert_eq!(s.r_node_satisfied(length), expected);
        assert!(s.r_node_satisfied(radius));
        assert_eq!(s.r_node_satisfied(length), expected);
    }
}

#[test]
fn a_midpoint_compares_the_distances_to_the_third_point() {
    for (third, expected) in [([2.0, 0.5], true), ([2.5, 0.5], false)] {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        s.app.shapes.insert(2, Shape::Point([4.0, 1.0]));
        s.app.shapes.insert(3, Shape::Point(third));
        s.app.dimensions.insert(10, (DType::Midpoint, 0.0));
        let g: Vec<_> = (1..=3)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a point"))
            .collect();
        let d = s.add_d3(AppPtr::from_addr(10), g[0], g[1], g[2]).expect("a midpoint");
        s.globals.apply_state = ApplyState(4);
        assert_eq!(s.d_satisfied_measure(d), SatisfiedMeasure::Measured);
        assert_eq!(s.d_node_satisfied(d), expected);
    }
}

/// The alignment test of a TANGENT of the x axis and the circle of the centre (0, 1) and the radius 1 at the point
/// (0, 0): u1 = (1, 0) and u2 = !(c − v2) = (1, 0). With the measured side bit, u2 stays and the result is `true`.
/// Without it, or with an inverted circle, u2 turns. A circle with its centre at the help point gives `true`.
#[test]
fn the_tangent_alignment_compares_the_line_direction_with_the_circle_side() {
    use crate::construct::geometry::{BondGeometry, ViewContext};
    use crate::model::dimension::DimensionData;
    use crate::model::geometry::GeometryValue;
    use crate::model::kinds::{ConstraintKind, GeometryKind};
    use d3u::geom::Vec2;
    let line = BondGeometry::new(
        GeometryKind::LINE,
        GeometryValue::Line {
            point: Vec2::new(0.0, 0.0),
            direction: Vec2::new(1.0, 0.0),
        },
    );
    let circle = |centre: Vec2| BondGeometry::new(GeometryKind::CIRCLE, GeometryValue::Circle { centre, radius: 1.0 });
    let view = ViewContext {
        state: ApplyState(0),
        angular: 1.0e-11,
        epsilon: 1.0e-10,
        renorm: false,
    };
    let mut data = DimensionData::new(ConstraintKind::TANGENT, false, 0.0, 0, None, None);
    let origin = Vec2::new(0.0, 0.0);
    let test = |data: &DimensionData, c: Vec2, inverted: bool| {
        let curve = [(0.0, 2), (0.0, 2)];
        super::tangent_alignment_satisfied(
            data,
            [&line, &circle(c)],
            [origin, origin],
            curve,
            inverted,
            1.0e-8,
            &view,
        )
    };
    let centre = Vec2::new(0.0, 1.0);
    assert!(!test(&data, centre, false));
    data.flags |= super::MEASURED_SIDE;
    assert!(test(&data, centre, false));
    assert!(!test(&data, centre, true));
    data.flags &= !super::MEASURED_SIDE;
    assert!(test(&data, origin, false));
}

/// The alignment test of a TANGENT of an ellipse end: u1 is P′ of the ellipse at its help parameter. The ellipse of
/// the centre (0, 0), the direction (1, 0), and the radii 2 and 1 has P′(π/2) = (−2, 0), thus u1 = (−1, 0) against
/// the line direction (1, 0). With the measured side bit the result is `false`, and without it `true`.
#[test]
fn the_tangent_alignment_of_an_ellipse_reads_the_tangent_at_the_help_parameter() {
    use crate::construct::geometry::{BondGeometry, ViewContext};
    use crate::model::dimension::DimensionData;
    use crate::model::geometry::GeometryValue;
    use crate::model::kinds::{ConstraintKind, GeometryKind};
    use d3u::geom::Vec2;
    let line = BondGeometry::new(
        GeometryKind::LINE,
        GeometryValue::Line {
            point: Vec2::new(0.0, 3.0),
            direction: Vec2::new(1.0, 0.0),
        },
    );
    let ellipse = BondGeometry::new(
        GeometryKind::ELLIPSE,
        GeometryValue::Ellipse {
            centre: Vec2::new(0.0, 0.0),
            direction: Vec2::new(1.0, 0.0),
            major_radius: 2.0,
            minor_radius: 1.0,
        },
    );
    let view = ViewContext {
        state: ApplyState(0),
        angular: 1.0e-11,
        epsilon: 1.0e-10,
        renorm: false,
    };
    let mut data = DimensionData::new(ConstraintKind::TANGENT, false, 0.0, 0, None, None);
    let origin = Vec2::new(0.0, 0.0);
    let curve = [(core::f64::consts::FRAC_PI_2, 2), (0.0, 2)];
    let test = |data: &DimensionData| {
        super::tangent_alignment_satisfied(data, [&ellipse, &line], [origin, origin], curve, false, 1.0e-8, &view)
    };
    assert!(test(&data));
    data.flags |= super::MEASURED_SIDE;
    assert!(!test(&data));
}
