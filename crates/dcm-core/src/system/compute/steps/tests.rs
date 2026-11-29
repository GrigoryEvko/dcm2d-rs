use std::f64::consts::{FRAC_PI_2, PI};

use dcm_types::AppPtr;
use dcm_types::enums::DType;

use super::{AngleStepHandler, RESOLVED};
use crate::model::arena::Id;
use crate::model::help_vector::VectorEnd;
use crate::model::kinds::GeometryKind;
use crate::model::list::move_to_list;
use crate::model::status::TStatus;
use crate::model::view::ApplyState;
use crate::system::System;
use crate::system::nodes::{DNode, GNode};
use crate::system::test_app::{Shape, TestApp};

/// Two lines with an ANGLE (9) of the value 0.0 and the measure π/2, and a help vector on end 0. The two lines are in
/// the resolved list. The result is the system, the lines, the ANGLE, and its handler (two steps).
fn angle_model() -> (System<TestApp>, [Id<GNode>; 2], Id<DNode>, AngleStepHandler) {
    let mut app = TestApp::default();
    app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
    app.shapes.insert(2, Shape::Line([0.0, 0.0], [0.0, 1.0]));
    app.dimensions.insert(9, (DType::Angle, 0.0));
    let mut s = System::new(app, 1.0e-8, 1000.0);
    let g = [1, 2].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a line"));
    let d = s.add_d(AppPtr::from_addr(9), g[0], g[1]).expect("an angle");
    s.d_nodes[d].data.vectors[0] = VectorEnd::new(GeometryKind::LINE);
    s.globals.apply_state = ApplyState(0);
    let p = s.partition_of_d(d);
    let handler = s.angle_step_handler(p).expect("π/2 from the value 0");
    let resolved = s.partitions[p].resolved;
    for x in g {
        move_to_list(&mut s.g_nodes, &mut s.g_lists, x, Some(resolved), None);
    }
    s.globals.apply_state = ApplyState(4);
    s.app.take_log();
    (s, g, d, handler)
}

#[test]
fn the_initialise_maps_the_measure_into_the_range_of_the_value() {
    let (mut s, _, d, mut handler) = angle_model();
    s.d_nodes[d].data.offset = 2.0 * PI;
    s.angle_handler_initialise_for_compute(&mut handler);
    let stepper = handler.steppers[0];
    // The measure π/2 goes into O + V ± π = 2π ± π.
    assert_eq!(stepper.measured, FRAC_PI_2 + 2.0 * PI);
    assert_eq!((stepper.value, stepper.offset), (0.0, 2.0 * PI));
    assert_eq!(stepper.mode.n_steps, 2);
    assert_eq!(stepper.mode.current, 0);
    assert_eq!(stepper.mode.value_increment, (0.0 - stepper.measured) / 2.0);
    assert_eq!(stepper.mode.offset_increment, PI);
}

#[test]
fn each_increment_moves_the_value_from_the_measure_and_the_tidy_up_restores_it() {
    let (mut s, _, d, mut handler) = angle_model();
    s.d_nodes[d].data.value = 0.25;
    s.angle_handler_initialise_for_compute(&mut handler);
    s.angle_handler_zero(&mut handler);
    assert_eq!((s.d_nodes[d].data.value, s.d_nodes[d].data.offset), (FRAC_PI_2, 0.0));
    let increment = (0.25 - FRAC_PI_2) / 2.0;
    assert!(s.angle_handler_increment(&mut handler));
    assert_eq!(s.d_nodes[d].data.value, increment + FRAC_PI_2);
    assert_eq!(handler.steppers[0].last_step, 0);
    assert!(s.angle_handler_increment(&mut handler));
    assert_eq!(s.d_nodes[d].data.value, 2.0 * increment + FRAC_PI_2);
    // The final step writes the last step (+1108).
    assert_eq!(handler.steppers[0].last_step, 2);
    assert!(!s.angle_handler_increment(&mut handler));
    s.angle_handler_tidy_up(&mut handler);
    assert_eq!(s.d_nodes[d].data.value, 0.25);
    assert_eq!(handler.steppers[0].mode.current, 2);
}

#[test]
fn the_status_cache_gives_back_the_statuses_and_the_bond_states() {
    let (mut s, g, d, _) = angle_model();
    let p = s.partition_of_d(d);
    s.set_g_status(g[0], 3);
    s.g_nodes[g[1]].flags |= 1;
    let h = s.d_nodes[d].bonds[0];
    s.set_d_status(d, 7);
    assert!(s.step_d_nodes(p).contains(&d), "the ANGLE is in the dimension list");
    let cache = s.store_status_cache(p);
    s.set_g_status(g[0], RESOLVED);
    s.g_nodes[g[1]].flags &= !1;
    s.g_nodes[g[1]].t_status[ApplyState(4).slot()] = TStatus::Failed;
    s.set_d_status(d, 1);
    s.passify_bond(h);
    s.read_status_cache(&cache);
    assert_eq!(s.s_status(g[0]), 3);
    assert_eq!(s.g_nodes[g[1]].flags & 1, 1);
    assert_ne!(s.t_status(g[1]), TStatus::Failed);
    assert!(!s.bonds[h].passive);
    assert_eq!(s.d_status(d), 7);
}

#[test]
fn the_reset_during_steps_unlocks_the_help_objects() {
    let (mut s, _, d, _) = angle_model();
    let p = s.partition_of_d(d);
    s.d_nodes[d].data.vectors[0].as_mut().expect("a help vector").dword_32 = 1;
    s.reset_during_steps(p);
    assert_eq!(
        s.d_nodes[d].data.vectors[0].as_ref().expect("a help vector").dword_32,
        0
    );
}
