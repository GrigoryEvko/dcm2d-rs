use dcm_types::AppPtr;
use dcm_types::enums::DType;

use crate::model::arena::Id;
use crate::model::view::ApplyState;
use crate::system::System;
use crate::system::nodes::{DNode, VNode};
use crate::system::test_app::{Shape, TestApp};

/// Make a system with two geometries (1 and 2) and one constraint (9) of the type and the value. The first geometry
/// is fixed. The result is the system and the d node.
fn model(a: Shape, b: Shape, kind: DType, value: f64) -> (System<TestApp>, Id<DNode>) {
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

#[test]
fn a_distance_of_two_points_measures_the_distance_with_m_1d() {
    let (s, d) = model(Shape::Point([0.0, 0.0]), Shape::Point([3.0, 4.0]), DType::Distance, 1.0);
    assert_eq!(s.presolve_measure_dimension(d), Some(5.0));
    // The value of the dimension has no effect on the measure.
    let (s, d) = model(Shape::Point([1.0, 1.0]), Shape::Point([1.0, 1.0]), DType::Distance, 2.0);
    assert_eq!(s.removed_measured_value(VNode::D(d)), Some(0.0));
}

#[test]
fn a_distance_of_a_point_and_a_line_gives_the_magnitude_of_the_signed_distance() {
    let line = Shape::Line([0.0, 0.0], [1.0, 0.0]);
    let (s, d) = model(line, Shape::Point([7.0, -2.0]), DType::Distance, 2.0);
    let m = s.presolve_measure_dimension(d).expect("DCM2_m_l_p gives a value");
    assert_eq!(m.abs(), 2.0);
}

#[test]
fn a_distance_of_two_lines_that_are_not_parallel_has_no_measure() {
    let a = Shape::Line([0.0, 0.0], [1.0, 0.0]);
    let b = Shape::Line([0.0, 1.0], [0.0, 1.0]);
    let (s, d) = model(a, b, DType::Distance, 1.0);
    assert_eq!(s.presolve_measure_dimension(d), None);
}

#[test]
fn an_angle_of_two_lines_is_always_measured() {
    let a = Shape::Line([0.0, 0.0], [1.0, 0.0]);
    let b = Shape::Line([0.0, 0.0], [0.0, 1.0]);
    let (s, d) = model(a, b, DType::Angle, 1.0);
    let m = s.presolve_measure_dimension(d).expect("an ANGLE gives true");
    assert!((m - core::f64::consts::FRAC_PI_2).abs() < 1.0e-15);
}

/// The original does not write the value of a CURVE_LENGTH r node (original UB). The port gives the length of the
/// curve: the perimeter of the ellipse with the radii 2 and 1 is 9.688448220547675.
#[test]
fn a_curve_length_r_node_gives_the_length_of_its_curve() {
    let mut app = TestApp::default();
    app.shapes.insert(2, Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 2.0, 1.0));
    app.dimensions.insert(10, (DType::MajorRadius, 2.0));
    app.dimensions.insert(11, (DType::CurveLength, 2.0));
    let mut s = System::new(app, 1.0e-8, 1000.0);
    let c = s.add_g(AppPtr::from_addr(2)).expect("an ellipse");
    let radius = s.add_r(AppPtr::from_addr(10), c).expect("a major radius");
    let length = s.add_r(AppPtr::from_addr(11), c).expect("a curve length");
    s.globals.apply_state = ApplyState(4);
    assert_eq!(s.removed_measured_value(VNode::R(radius)), Some(2.0));
    let m = s
        .removed_measured_value(VNode::R(length))
        .expect("the length of an ellipse");
    assert!((m - 9.688_448_220_547_675).abs() < 1.0e-9, "the length {m}");
}

#[test]
#[should_panic(expected = "measure_offset_dimension (0x409e80)")]
fn an_offset_distance_stops() {
    let (mut s, d) = model(Shape::Point([0.0, 0.0]), Shape::Point([3.0, 4.0]), DType::Distance, 5.0);
    s.d_nodes[d].flags |= 4;
    let _ = s.presolve_measure_dimension(d);
}
