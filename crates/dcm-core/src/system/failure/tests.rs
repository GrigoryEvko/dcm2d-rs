//! The tests of the failure statuses with hand-made nodes: the model of the scenario `k2_not_consistent`.

use dcm_types::AppPtr;
use dcm_types::enums::DType;

use super::*;
use crate::model::view::ApplyState;
use crate::system::nodes::FixedState;
use crate::system::test_app::{Shape, TestApp};

/// The model of `k2_not_consistent` in the state 4: the fixed points 1 (0, 0) and 2 (3, 4), and the free point 3 with
/// a distance to each. The two bonds of point 3 are active. The result is the system and the three nodes.
fn model() -> (System<TestApp>, [Id<GNode>; 3]) {
    let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
    s.globals.apply_state = ApplyState(4);
    let add = |s: &mut System<TestApp>, app: usize, p: [f64; 2]| {
        s.app.shapes.insert(app, Shape::Point(p));
        s.add_g(AppPtr::from_addr(app)).expect("add_g gives a node")
    };
    let a = add(&mut s, 1, [0.0, 0.0]);
    let b = add(&mut s, 2, [3.0, 4.0]);
    let c = add(&mut s, 3, [1.0, 1.0]);
    for (app, other) in [(10, a), (11, b)] {
        s.app.dimensions.insert(app, (DType::Distance, 2.0));
        s.add_d(AppPtr::from_addr(app), other, c).expect("add_d gives a node");
    }
    for (g, status) in [(a, 1), (b, 1), (c, 11)] {
        s.g_nodes[g].s_status = [status; 3];
    }
    s.g_nodes[a].fixed = FixedState::FIXED;
    s.g_nodes[b].fixed = FixedState::FIXED;
    s.g_nodes[c].bond_counts.0[0] = 2;
    (s, [a, b, c])
}

#[test]
fn set_worse_status_writes_only_a_lower_status() {
    let (mut s, [_, _, c]) = model();
    assert!(s.set_worse_g_status(c, 9));
    assert_eq!(s.s_status(c), 9);
    assert!(!s.set_worse_g_status(c, 10));
    assert_eq!(s.s_status(c), 9);
    // `DCM2_g_node::set_status` does not write the status 5, but the result is `true`.
    assert!(s.set_worse_g_status(c, 5));
    assert_eq!(s.s_status(c), 9);
}

#[test]
fn the_supports_of_the_failed_point_are_the_two_fixed_points() {
    let (s, [_, _, c]) = model();
    let partner = |s: &System<TestApp>, h: Id<Bond>| s.bonds[s.bonds[h].pair.expect("a pair")].g_node;
    // The stacks from the top: the last push first, thus the opposite of the order of the bond list.
    let mut expected: Vec<Id<GNode>> = nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[c].bonds)
        .into_iter()
        .map(|h| partner(&s, h))
        .collect();
    expected.reverse();
    assert_eq!(expected.len(), 2);
    let (supports, bonds) = s.stack_computed_supports(c).expect("the walk gives true");
    assert_eq!(supports, expected);
    let partners: Vec<Id<GNode>> = bonds.iter().map(|&h| partner(&s, h)).collect();
    assert_eq!(partners, expected);
    // A free partner with no success status is not a support: the walk goes through it and finds no other node.
    let (mut s, [a, b, c]) = model();
    s.g_nodes[b].fixed = FixedState::FREE;
    let (supports, _) = s.stack_computed_supports(c).expect("the walk gives true");
    assert_eq!(supports, vec![a]);
    s.g_nodes[b].s_status = [12; 3];
    let (supports, _) = s.stack_computed_supports(c).expect("the walk gives true");
    assert_eq!(supports, expected);
}

#[test]
fn the_status_is_unknown_without_the_bit_of_the_jiggled_compute() {
    let (mut s, [a, b, c]) = model();
    // No bit 2 on the node.
    assert_eq!(s.set_not_consistent(c, 16), NOT_CONSISTENT_UNKNOWN);
    assert_eq!(s.s_status(c), NOT_CONSISTENT_UNKNOWN);
    // The bit on the node, but not on one support.
    let (mut s2, _) = model();
    s2.g_nodes[c].flags |= 4;
    s2.g_nodes[a].flags |= 4;
    assert_eq!(s2.not_consistent_kind(c), NOT_CONSISTENT_UNKNOWN);
    // The jiggled states give 8 also with the bits.
    s2.g_nodes[b].flags |= 4;
    s2.globals.apply_state = ApplyState(13);
    assert_eq!(s2.not_consistent_kind(c), NOT_CONSISTENT_UNKNOWN);
    // A different status than 16 is written as it is.
    let (mut s3, [_, _, c3]) = model();
    assert_eq!(s3.set_not_consistent(c3, 7), 7);
    assert_eq!(s3.s_status(c3), 7);
}
