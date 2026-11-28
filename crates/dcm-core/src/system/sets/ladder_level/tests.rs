//! The tests of the resolve level of a ladder resolved set, with two points that are symmetric about a fixed line.

use dcm_types::AppPtr;
use dcm_types::enums::DType;

use crate::model::arena::Id;
use crate::system::System;
use crate::system::nodes::{DNode, FixedState, GNode};
use crate::system::test_app::{Shape, TestApp};

/// The points 1 and 2, the fixed line 3, a DISTANCE 10 between the points, and a SYMMETRIC of the points about the
/// line, with its star. The result is the system, the three g nodes, and the DISTANCE d node.
fn symmetric_points() -> (System<TestApp>, Vec<Id<GNode>>, Id<DNode>) {
    let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
    s.app.shapes.insert(1, Shape::Point([0.5, 1.0]));
    s.app.shapes.insert(2, Shape::Point([0.5, -1.0]));
    s.app.shapes.insert(3, Shape::Line([0.0, 0.0], [1.0, 0.0]));
    s.app.dimensions.insert(10, (DType::Distance, 2.0));
    s.app.dimensions.insert(11, (DType::Symmetric, 0.0));
    let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
    let d10 = s.add_d(AppPtr::from_addr(10), g[0], g[1]).expect("a distance");
    let symmetric = s
        .add_d3(AppPtr::from_addr(11), g[0], g[1], g[2])
        .expect("two points and an axis");
    s.fix(g[2]);
    s.prepare_symmetric_for_resolve(symmetric, true);
    (s, g, d10)
}

#[test]
fn the_equivalence_class_of_a_point_is_concentric_and_of_a_line_parallel() {
    let (mut s, g, _) = symmetric_points();
    s.g_nodes[g[0]].classes = [4, 5, 6, 7];
    s.g_nodes[g[2]].classes = [8, 9, 10, 11];
    assert_eq!(s.equivalence_class(g[0]), 5);
    assert_eq!(s.equivalence_class(g[2]), 8);
}

#[test]
fn the_ladder_parallel_class_goes_through_the_two_ends_of_the_axis_star() {
    let (mut s, g, _) = symmetric_points();
    s.g_nodes[g[0]].classes[0] = 5;
    s.g_nodes[g[1]].classes[0] = 7;
    s.g_nodes[g[2]].classes[0] = 3;
    assert_eq!(s.ladder_parallel_class(g[2], 3), 3);
    assert_eq!(s.ladder_parallel_class(g[2], -3), -3);
    let (a, b) = (s.ladder_parallel_class(g[2], 5), s.ladder_parallel_class(g[2], 7));
    assert_eq!((a, b), (7, 5), "the other end of the star gives its class");
    assert_eq!(s.ladder_parallel_class(g[2], -5), -7);
    assert_eq!(s.ladder_parallel_class(g[2], 9), 0);
}

#[test]
fn the_ladder_concentric_class_goes_through_the_two_ends_of_the_axis_star() {
    let (mut s, g, _) = symmetric_points();
    s.g_nodes[g[0]].classes[1] = 5;
    s.g_nodes[g[1]].classes[1] = 7;
    assert_eq!(s.ladder_concentric_class(g[2], 5), 7);
    assert_eq!(s.ladder_concentric_class(g[2], 7), 5);
    assert_eq!(s.ladder_concentric_class(g[2], -5), 0, "a class has no sign");
}

#[test]
fn a_support_of_fixed_needs_an_identity_to_a_fixed_point() {
    let (mut s, g, d10) = symmetric_points();
    assert!(!s.support_of_fixed(g[0], None), "the DISTANCE is not an identity");
    s.d_nodes[d10].flags |= 1;
    assert!(!s.support_of_fixed(g[0], None), "the other point is free");
    s.g_nodes[g[1]].fixed = FixedState::FROZEN;
    assert!(s.support_of_fixed(g[0], None));
    assert!(!s.support_of_fixed(g[0], Some(d10)), "a skipped d node");
}

#[test]
fn no_ladder_bond_keeps_the_node_and_an_unknown_kind_gives_the_level_zero() {
    let (mut s, g, _) = symmetric_points();
    assert_eq!(s.find_ladder_equivalent(g[0], &[]), Some(g[0]));
    s.g_nodes[g[0]].set_bond_type = 2;
    assert_eq!(s.ladder_resolved_set_resolve_level(g[0]), 0);
}

#[test]
fn a_point_is_symmetric_to_its_star_partner_about_the_axis() {
    let (mut s, g, _) = symmetric_points();
    s.g_nodes[g[2]].identity_class = 3;
    assert_eq!(s.symmetric_to_by_query(g[0], g[2]), Some(g[1]));
}
