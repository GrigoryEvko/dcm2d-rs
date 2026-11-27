//! The tests of the stack filter of `determine_resolve_level` (0x908a00), with two circles and an EQUAL_RADIUS.

use dcm_types::AppPtr;
use dcm_types::enums::DType;

use crate::model::arena::Id;
use crate::system::System;
use crate::system::nodes::{Bond, GNode};
use crate::system::test_app::{Shape, TestApp};

#[test]
fn one_variable_bond_is_not_coupled() {
    let u = super::ResolvingUtil {
        v: 1,
        ..super::ResolvingUtil::default()
    };
    assert!(!System::<TestApp>::coupled_constraints(&u));
}

#[test]
#[should_panic(expected = "coupled_constraints of two variable bonds (0x9237e0)")]
fn two_variable_bonds_stop_the_coupled_test() {
    let u = super::ResolvingUtil {
        v: 2,
        ..super::ResolvingUtil::default()
    };
    let _ = System::<TestApp>::coupled_constraints(&u);
}

/// The circles 1 and 2, an EQUAL_RADIUS 10, and a DISTANCE 11 between them. The result is the system and the two
/// g nodes.
fn two_circles() -> (System<TestApp>, [Id<GNode>; 2]) {
    let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
    s.app.shapes.insert(1, Shape::Circle([0.0, 0.0], 1.0));
    s.app.shapes.insert(2, Shape::Circle([5.0, 0.0], 2.0));
    s.app.dimensions.insert(10, (DType::EqualRadius, 0.0));
    s.app.dimensions.insert(11, (DType::Distance, 1.0));
    let [a, b] = [1, 2].map(|i| s.add_g(AppPtr::from_addr(i)).expect("add_g gives a node"));
    s.add_d(AppPtr::from_addr(10), a, b).expect("an equal radius");
    s.add_d(AppPtr::from_addr(11), a, b).expect("a distance");
    (s, [a, b])
}

/// The d node types of the bonds, in the sequence of the bonds.
fn kinds(s: &System<TestApp>, bonds: &[Id<Bond>]) -> Vec<i32> {
    bonds.iter().map(|&h| s.d_nodes[s.bonds[h].d_node].kind.0).collect()
}

#[test]
fn the_stack_filter_removes_only_the_equal_radius_bonds() {
    let (s, [a, b]) = two_circles();
    let mut stack: Vec<_> = s.active_bonds(a).into_iter().chain(s.active_bonds(b)).collect();
    let mut expected = kinds(&s, &stack);
    assert_eq!(
        expected.iter().filter(|&&t| t == 12).count(),
        2,
        "one bond on each circle"
    );
    expected.retain(|&t| t != 12);
    s.process_active_bond_stack(&mut stack);
    assert_eq!(kinds(&s, &stack), expected, "the other bonds keep their sequence");
}

#[test]
fn the_default_case_filters_the_stack_of_the_caller() {
    let (mut s, [_, b]) = two_circles();
    let p = s.main;
    let equal: Vec<_> = s
        .active_bonds(b)
        .into_iter()
        .filter(|&h| s.d_nodes[s.bonds[h].d_node].kind.0 == 12)
        .collect();
    let mut stack = equal.clone();
    s.g_nodes[b].resolvable_type = 3;
    assert_eq!(s.determine_resolve_level(p, b, &mut stack, true), 1);
    assert_eq!(stack, equal, "the code 3 gives 1 with no filter");
    s.g_nodes[b].resolvable_type = 4;
    assert_eq!(
        s.determine_resolve_level(p, b, &mut stack, true),
        1,
        "an empty stack gives the level 1"
    );
    assert!(stack.is_empty(), "the code 4 removes the EQUAL_RADIUS bond (0x908ab3)");
}

/// An ellipse with its two radius nodes is internally resolvable, and `count_active` gives no count for it.
#[test]
fn an_ellipse_with_a_major_and_a_minor_radius_is_internally_resolvable() {
    let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
    s.app.shapes.insert(1, Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 3.0, 2.0));
    s.app.dimensions.insert(10, (DType::MajorRadius, 4.0));
    s.app.dimensions.insert(11, (DType::MinorRadius, 2.5));
    let e = s.add_g(AppPtr::from_addr(1)).expect("an ellipse");
    let mut u = s.resolving_util(e);
    assert_eq!((u.ic, u.er, u.d), (0, 0, 0));
    assert!(s.internally_resolvable(e, &u));
    s.add_r(AppPtr::from_addr(10), e).expect("a major radius");
    s.add_r(AppPtr::from_addr(11), e).expect("a minor radius");
    u.ic = 2;
    assert!(s.internally_resolvable(e, &u));
    u.ic = 1;
    assert!(s.internally_resolvable(e, &u));
    u.ic = 3;
    assert!(!s.internally_resolvable(e, &u));
    u.ic = 0;
    u.er = 1;
    assert!(!s.internally_resolvable(e, &u));
}
