use super::*;
use crate::model::transform::Transform2d;
use crate::model::view::ApplyState;
use crate::system::test_app::{Shape, TestApp};
use dcm_types::AppPtr;
use dcm_types::enums::DType;

#[test]
fn the_point_the_line_and_the_circles_get_a_help_vector() {
    for kind in [0, 1, 2, 12, 16, 17, 25] {
        assert!(has_help_vector(GeometryKind(kind)), "the type {kind}");
    }
    for kind in [3, 4, 5, 6, 7, 18, 21, 26, -1] {
        assert!(!has_help_vector(GeometryKind(kind)), "the type {kind}");
    }
}

/// The point 1 at (2.4, 0.5), the circle 2 with the centre (1.2, 1.8) and the radius 0.25, and the DISTANCE 10 of
/// `value` between them, with the help point (0, 0) on the circle: the call 69 of `DCM2_dm_update_help_points` in
/// `x2_comsol_mirror`. The circle root +244 is 79.
fn system_with_distance(value: f64) -> (System<TestApp>, Id<DNode>) {
    let mut app = TestApp::default();
    app.shapes.insert(1, Shape::Point([2.4, 0.5]));
    app.shapes.insert(2, Shape::Circle([1.2, 1.8], 0.25));
    app.dimensions.insert(10, (DType::Distance, value));
    app.dimension_points.borrow_mut().insert((10, 2), [0.0, 0.0]);
    let mut s = System::new(app, 1.0e-8, 1000.0);
    let p = s.add_g(AppPtr::from_addr(1)).expect("a point");
    let c = s.add_g(AppPtr::from_addr(2)).expect("a circle");
    let d = s.add_d(AppPtr::from_addr(10), p, c).expect("a distance");
    s.d_nodes[d].circle_roots[1] = 79;
    (s, d)
}

/// The transform of the slot 1 of the two geometries in the call 69 of `x2_comsol_mirror` (measured with `gdb`): the
/// identity with −0.0 in the offsets, s, and ty.
fn slot_1() -> Transform2d {
    Transform2d {
        offset_1: -0.0,
        offset_2: -0.0,
        s: -0.0,
        ty: -0.0,
        ..Transform2d::IDENTITY
    }
}

/// Put the system into the state 4 with the transforms of the call 69 of `x2_comsol_mirror` (measured with `gdb`):
/// slot 0 of the circle moves it by (0x3FE61F0C0B6403DD, 0xBFE7F6F7B701AEDB).
fn measured_state(s: &mut System<TestApp>, d: Id<DNode>) {
    s.globals.apply_state = ApplyState(4);
    let [h1, h2] = s.d_nodes[d].bonds;
    for h in [h1, h2] {
        let g = s.bonds[h].g_node;
        s.geometry_mut(g).slots.slots[1] = slot_1();
    }
    let circle = s.bonds[h2].g_node;
    s.geometry_mut(circle).slots.slots[0] = Transform2d {
        tx: f64::from_bits(0x3FE6_1F0C_0B64_03DD),
        ty: f64::from_bits(0xBFE7_F6F7_B701_AEDB),
        ..Transform2d::IDENTITY
    };
}

#[test]
fn the_update_of_a_point_and_a_circle_gives_the_bits_of_the_original() {
    let (mut s, d) = system_with_distance(0.5);
    let data = s.d_nodes[d].data;
    assert_eq!(data.help_points, [false, true]);
    let before = data.vectors[1].expect("a help vector on the circle");
    assert_eq!((before.help.base, before.reset_state), (Vec2::ZERO, 3));
    measured_state(&mut s, d);
    s.app.take_log();
    s.update_help_data(d, true, 0.5);
    // Measured with gdb at 0x395389: slot 0 of end 1 gets the help point of the circle. The base does not change.
    let end = s.d_nodes[d].data.vectors[1].expect("a help vector on the circle");
    assert_eq!(
        (end.help.slots[0].x.to_bits(), end.help.slots[0].y.to_bits()),
        (0x4000_7CA4_2408_22C7, 0x3FEB_C1C1_41BA_9C80)
    );
    assert_eq!((end.help.base, end.reset_state, end.dword_32), (Vec2::ZERO, 2, 0));
    assert_eq!((end.status, end.mask), (before.status, before.mask));
    assert!(s.d_nodes[d].data.vectors[0].is_none());
    assert!(s.app.take_log().is_empty());
}

#[test]
fn two_tangent_circles_give_the_help_points_of_the_original() {
    // Measured with gdb at 0x395280 and 0x395389 in `x2_comsol_circles` (call 78): the TANGENT 10 of the circles 1 and
    // 2 with the root 70, the help point (1.1, 0.72) at the two ends, and the state 4. Slot 0 of the circle 2 moves it
    // by (0xBFE6DC0825D91EF0, 0xBCA0000000000000). The two circles of `circle_turning_point` (0x5ce3b0) and of the
    // help points of `DCM2_dm_like_minimum_distance` (0x391440) give the result. The assertions below are the result
    // of the original.
    let mut app = TestApp::default();
    app.shapes.insert(1, Shape::Circle([0.3, 0.8], 0.8));
    app.shapes.insert(2, Shape::Circle([2.4, 0.6], 0.6));
    app.dimensions.insert(10, (DType::Tangent, 0.0));
    for g in [1, 2] {
        app.dimension_points.borrow_mut().insert((10, g), [1.1, 0.72]);
    }
    let mut s = System::new(app, 1.0e-8, 1000.0);
    let c1 = s.add_g(AppPtr::from_addr(1)).expect("a circle");
    let c2 = s.add_g(AppPtr::from_addr(2)).expect("a circle");
    let d = s.add_d(AppPtr::from_addr(10), c1, c2).expect("a tangent");
    s.d_nodes[d].circle_roots[1] = 70;
    assert_eq!(s.d_nodes[d].data.help_points, [true, true]);
    s.globals.apply_state = ApplyState(4);
    for g in [c1, c2] {
        s.geometry_mut(g).slots.slots[1] = slot_1();
    }
    s.geometry_mut(c2).slots.slots[0] = Transform2d {
        tx: f64::from_bits(0xBFE6_DC08_25D9_1EF0),
        ty: f64::from_bits(0xBCA0_0000_0000_0000),
        ..Transform2d::IDENTITY
    };
    s.app.take_log();
    s.update_help_data(d, true, 0.0);
    for i in 0..2 {
        let end = s.d_nodes[d].data.vectors[i].expect("a help vector");
        assert_eq!(
            (end.help.slots[0].x.to_bits(), end.help.slots[0].y.to_bits()),
            (0xBF80_CDF6_C73E_EF80, 0xBFA1_8DE5_AB27_7F50),
            "end {i}"
        );
        assert_eq!((end.help.base, end.reset_state), (Vec2::new(1.1, 0.72), 2), "end {i}");
    }
    assert!(s.app.take_log().is_empty());
}

#[test]
fn a_locked_vector_gets_only_the_unlock() {
    let (mut s, d) = system_with_distance(0.5);
    measured_state(&mut s, d);
    let end = s.d_nodes[d].data.vectors[1].as_mut().expect("a help vector");
    (end.dword_28, end.dword_32) = (1, 1);
    let before = *end;
    s.update_help_data(d, true, 0.5);
    let after = s.d_nodes[d].data.vectors[1].expect("a help vector");
    assert_eq!(after, VectorEnd { dword_32: 0, ..before });
    // +32 alone is the lock of the compute: the unlock clears it, and the write follows.
    let end = s.d_nodes[d].data.vectors[1].as_mut().expect("a help vector");
    (end.dword_28, end.dword_32) = (0, 1);
    s.update_help_data(d, true, 0.5);
    let after = s.d_nodes[d].data.vectors[1].expect("a help vector");
    assert_eq!((after.dword_32, after.reset_state), (0, 2));
}

#[test]
#[should_panic(
    expected = "DCM2_get_improved_dimension_points in DCM2_dm_update_help_points (0x395280) of the help \
                           vectors"
)]
fn a_target_that_no_dimension_points_give_stops() {
    let (mut s, d) = system_with_distance(0.5);
    measured_state(&mut s, d);
    s.update_help_data(d, true, 5.0);
}

/// The help points of `failed_dimension_points` (0x38fd90) of a point and a circle with no transform: the dimension
/// points of the geometries at their start positions, which are the present positions.
fn expected_failed_points(s: &System<TestApp>, d: Id<DNode>) -> (i32, [HelpVector; 2]) {
    let [h1, h2] = s.d_nodes[d].bonds;
    let (g1, g2) = (s.bond_geometry(s.bonds[h1].g_node), s.bond_geometry(s.bonds[h2].g_node));
    let globals = s.bond_globals();
    let tol = PointTolerances {
        linear: s.globals.resolutions.linear,
        accuracy: globals.accuracy,
        prepare_undone: s.globals.prepare_undone,
        circle_help_points: globals.circle_help_points,
    };
    let (mut v1, mut v2) = (HelpVector::default(), HelpVector::default());
    let data = s.d_nodes[d].data;
    let root = s.d_nodes[d].circle_roots[1];
    let r = failed_dimension_points(&g1, &g2, &data, root, &mut v1, &mut v2, &globals.view, tol);
    let (mut w1, mut w2) = (HelpVector::default(), HelpVector::default());
    let direct = crate::measure::dimension_points::get_dimension_points_with_tolerances(
        &g1,
        &g2,
        &data,
        root,
        &mut w1,
        &mut w2,
        &globals.view,
        tol,
    );
    // The start positions are the present positions, thus the first dimension points are the same.
    if direct == 3 {
        assert_eq!((r, v1, v2), (3, w1, w2));
    }
    (r, [v1, v2])
}

#[test]
fn a_d_node_that_is_not_solved_gets_the_failed_dimension_points() {
    let (mut s, d) = system_with_distance(0.5);
    s.globals.apply_state = ApplyState(2);
    let (r, [_, v2]) = expected_failed_points(&s, d);
    assert_ne!(r, 0, "a point and a circle have dimension points");
    s.app.take_log();
    s.update_help_data(d, false, 0.0);
    let end = s.d_nodes[d].data.vectors[1].expect("a help vector on the circle");
    assert_eq!(end.help.slots[ApplyState(2).slot()], v2.vector(ApplyState(2), true));
    assert_eq!((end.reset_state, end.dword_32), (2, 0));
    assert!(s.d_nodes[d].data.vectors[0].is_none());
    assert!(s.app.take_log().is_empty());
}

#[test]
fn the_failed_dimension_points_of_a_moved_circle_go_back_with_its_transform() {
    let (mut s, d) = system_with_distance(0.5);
    measured_state(&mut s, d);
    let [_, h2] = s.d_nodes[d].bonds;
    let circle = s.bonds[h2].g_node;
    // Slot 1 is the slot of the state 4: the circle moves by (0.5, −0.25) from its start position.
    let shift = Transform2d {
        tx: 0.5,
        ty: -0.25,
        ..Transform2d::IDENTITY
    };
    s.geometry_mut(circle).slots.slots[ApplyState(4).slot()] = shift;
    let (r, [_, v2]) = expected_failed_points(&s, d);
    assert_ne!(r, 0);
    // The help point of the circle is on the moved circle.
    let c = s.bond_geometry(circle);
    let view = s.bond_globals().view;
    let on_circle = (v2.vector(ApplyState(4), true) - c.value(&view)).length() - c.radius(&view);
    assert!(on_circle.abs() < 1.0e-12, "the distance to the circle is {on_circle}");
}

#[test]
fn the_output_sends_a_help_point_that_moved_and_writes_the_base() {
    let (mut s, d) = system_with_distance(0.5);
    s.globals.apply_state = ApplyState(2);
    let end = s.d_nodes[d].data.vectors[1].as_mut().expect("a help vector");
    end.set_value(ApplyState(2), Vec2::new(1.5, 1.0));
    end.dword_32 = 1;
    s.app.take_log();
    s.output_vector_end(d, 1);
    assert_eq!(
        s.app.take_log(),
        ["dimension_point(10, 2)", "dimension_point_update(10, 2, [1.5, 1.0])"]
    );
    let end = s.d_nodes[d].data.vectors[1].expect("a help vector");
    // new_value(self): the base gets vector(true), and the slot of the state stays.
    assert_eq!(
        (end.help.base, end.help.slots[2], end.dword_32),
        (Vec2::new(1.5, 1.0), Vec2::new(1.5, 1.0), 0)
    );
    // The application has the point at this time: no update. The vector of the state is the base plus the slot.
    s.app.dimension_points.borrow_mut().insert((10, 2), [3.0, 2.0]);
    s.output_vector_end(d, 1);
    assert_eq!(s.app.take_log(), ["dimension_point(10, 2)"]);
    assert_eq!(
        s.d_nodes[d].data.vectors[1].expect("a help vector").help.base,
        Vec2::new(3.0, 2.0)
    );
}

#[test]
fn the_output_in_the_vtk_frustum_mode_reads_no_callback() {
    let (mut s, d) = system_with_distance(0.5);
    let _ = s
        .globals
        .options
        .set_key(crate::options::keys::VTK_FRUSTUM_MODE, 1, || false);
    s.globals.apply_state = ApplyState(2);
    let end = s.d_nodes[d].data.vectors[1].as_mut().expect("a help vector");
    end.set_value(ApplyState(2), Vec2::new(1.5, 1.0));
    s.app.take_log();
    s.output_vector_end(d, 1);
    assert!(s.app.take_log().is_empty());
    assert_eq!(
        s.d_nodes[d].data.vectors[1].expect("a help vector").help.base,
        Vec2::new(1.5, 1.0)
    );
}

#[test]
#[should_panic(expected = "the debug message \"dimension_point should return DCM_TRUE and a position\"")]
fn the_output_stops_if_the_application_gives_no_point() {
    let (mut s, d) = system_with_distance(0.5);
    s.app.dimension_points.borrow_mut().clear();
    s.output_vector_end(d, 1);
}

#[test]
#[should_panic(expected = "DCM2_dim_end::output (0x389650) of an end with no help vector")]
fn the_output_of_an_end_with_no_help_vector_stops() {
    let (mut s, d) = system_with_distance(0.5);
    s.output_vector_end(d, 0);
}
