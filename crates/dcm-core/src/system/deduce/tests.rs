//! The tests of the deduce of constraints.

use super::*;
use crate::system::test_app::{Shape, TestApp};

/// A system with the shapes of the application pointers, and the geometries added in the order of `shapes`.
fn system(shapes: &[(usize, Shape)]) -> (System<TestApp>, Vec<Id<GNode>>) {
    let mut app = TestApp::default();
    app.shapes.extend(shapes.iter().copied());
    let mut s = System::new(app, 1.0e-8, 1000.0);
    let nodes = shapes
        .iter()
        .map(|&(a, _)| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
        .collect();
    (s, nodes)
}

#[test]
fn a_new_deduce_object_is_changed_and_has_no_tolerances() {
    let state = DeduceState::new(1);
    assert!(state.changed && state.level == 1 && state.tolerances == [0.0; 2] && state.done == [false; 4]);
}

#[test]
fn two_points_at_one_position_are_not_coincident_for_the_tables() {
    let (mut s, g) = system(&[(1, Shape::Point([1.0, 2.0])), (2, Shape::Point([1.0, 2.0]))]);
    // COINCIDENT of two points: the pair table refuses two geometries of one type.
    assert_eq!(s.deduce_constraints_on_2(1.0e-3, 1.0e-3, COINCIDENT, g[0], g[1]), 0);
}

#[test]
fn parallel_lines_give_one_class_with_no_output_callback_for_the_count() {
    let (mut s, g) = system(&[
        (1, Shape::Line([0.0, 0.0], [1.0, 0.0])),
        (2, Shape::Line([0.0, 1.0], [1.0, 0.0])),
        (3, Shape::Line([0.0, 2.0], [0.0, 1.0])),
    ]);
    // The newest node is at the head of the unknown list, and the sort by creation keeps that order. The determine
    // of the classes with no output gives 0, and the classes stay in the nodes: the third line has no partner, and
    // the second line leads the class 2.
    let p = s.main;
    s.deduce_start(p, 1.0e-3, 1.0e-3);
    s.deduce_reset(p);
    assert_eq!(s.deduce_main_nodes(p), vec![g[2], g[1], g[0]]);
    assert_eq!(s.deduce_determine_classes(p, PARALLEL, false), 0);
    assert_eq!(s.g_nodes[g[2]].classes[0], 0);
    assert_eq!(s.g_nodes[g[1]].classes[0], -2);
    assert_eq!(s.g_nodes[g[0]].classes[0], 2);
    s.deduce_restore_lists(p);
    assert_eq!(s.deduce_main_nodes(p), vec![g[2], g[1], g[0]]);
}

#[test]
fn identical_nodes_go_to_the_head_of_the_unknown_list_after_the_restore() {
    let (mut s, g) = system(&[
        (1, Shape::Point([0.0, 0.0])),
        (2, Shape::Point([5.0, 0.0])),
        (3, Shape::Point([0.0, 0.0])),
    ]);
    let p = s.main;
    s.deduce_start(p, 1.0e-3, 1.0e-3);
    s.deduce_reset(p);
    s.deduce_determine_classes(p, IDENTICAL, false);
    // The head (the newest node) leads the class.
    assert_eq!(s.g_nodes[g[2]].identity_class, -1);
    assert_eq!(s.g_nodes[g[0]].identity_class, 1);
    // The member of the class is in the identical list during the deduce.
    assert_eq!(s.deduce_main_nodes(p), vec![g[2], g[1]]);
    s.deduce_restore_lists(p);
    assert_eq!(s.deduce_main_nodes(p), vec![g[0], g[2], g[1]]);
}
