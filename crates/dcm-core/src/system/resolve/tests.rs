//! The tests of the stack filter of `determine_resolve_level` (0x908a00), with two circles and an EQUAL_RADIUS.

use dcm_types::AppPtr;
use dcm_types::enums::DType;

use crate::model::arena::Id;
use crate::system::System;
use crate::system::nodes::{Bond, GNode};
use crate::system::test_app::{Shape, TestApp};

#[test]
fn a_util_with_no_bond_is_not_coupled() {
    let s = System::new(TestApp::default(), 1.0e-8, 1000.0);
    let u = super::ResolvingUtil {
        v: 2,
        ..super::ResolvingUtil::default()
    };
    assert!(!s.coupled_constraints(&u));
}

/// The point 1 with the DISTANCE 4 to the point 2 and the DISTANCE 5 to the point 3, the variables 6 and 7 of the two
/// distances, and the equation 8 with the variable 6 as its term. The result has the system, the two bonds of the
/// point 1 (in the list order), the variable 7, and the e node.
fn two_variable_distances() -> (
    System<TestApp>,
    [Id<Bond>; 2],
    Id<GNode>,
    Id<crate::system::e_node::ENode>,
) {
    let mut app = TestApp::default();
    app.shapes.extend([
        (1, Shape::Point([0.0, 0.0])),
        (2, Shape::Point([3.0, 4.0])),
        (3, Shape::Point([6.0, 0.0])),
    ]);
    app.dimensions
        .extend([(4, (DType::Distance, 5.0)), (5, (DType::Distance, 6.0))]);
    app.equations.insert(8, (0, 1.0));
    app.coefficients.extend([(9, 1.0), (10, 1.0)]);
    let mut s = System::new(app, 1.0e-8, 1000.0);
    let [g1, g2, g3] = [1, 2, 3].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a point"));
    let d1 = s.add_d(AppPtr::from_addr(4), g1, g2).expect("a distance");
    let d2 = s.add_d(AppPtr::from_addr(5), g1, g3).expect("a distance");
    let v1 = s.add_vd(AppPtr::from_addr(6), d1);
    let v2 = s.add_vd(AppPtr::from_addr(7), d2);
    let e = s.add_e(AppPtr::from_addr(8)).expect("an equation");
    s.add_v_to_e(AppPtr::from_addr(9), e, v1);
    let bonds = [d1, d2].map(|d| {
        let [h1, h2] = s.d_nodes[d].bonds;
        if s.bonds[h1].g_node == g1 { h1 } else { h2 }
    });
    (s, bonds, v2, e)
}

#[test]
fn two_variable_bonds_are_coupled_only_through_a_shared_e_node() {
    let (mut s, bonds, v2, e) = two_variable_distances();
    assert_eq!(s.variable_of_dimension(s.bonds[bonds[1]].d_node), Some(v2));
    // One e node of the first variable only: no shared e node.
    assert!(!s.coupled_constraints_of(bonds.iter().copied()));
    assert!(!s.coupled_constraints_of(bonds.iter().rev().copied()));
    // The e node becomes a term of the two variables.
    s.add_v_to_e(AppPtr::from_addr(10), e, v2);
    assert!(s.coupled_constraints_of(bonds.iter().copied()));
    assert!(s.coupled_constraints_of(bonds.iter().rev().copied()));
    // One bond gives no second walk.
    assert!(!s.coupled_constraints_of(bonds[..1].iter().copied()));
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

/// The loop of a line in `count_active` (0x923070) starts at the top of the stack of `stack_active` (0x922ab0), the
/// last active bond of the list, and stops when D is more than 2. With the rows (1, 1, 2) in the sequence of the list,
/// the loop reads 2 and then 1, thus D is 3. A loop from the head gives 4.
#[test]
fn the_loop_of_a_line_starts_at_the_last_active_bond() {
    let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
    s.app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
    for (i, x) in [(2, 0.0), (3, 1.0), (4, 2.0)] {
        s.app.shapes.insert(i, Shape::Point([x, 0.0]));
        s.app.dimensions.insert(i + 10, (DType::Coincident, 0.0));
    }
    let line = s.add_g(AppPtr::from_addr(1)).expect("a line");
    for i in 2..=4 {
        let point = s.add_g(AppPtr::from_addr(i)).expect("a point");
        s.add_d(AppPtr::from_addr(i + 10), point, line).expect("a COINCIDENT");
    }
    let bonds = s.active_bonds(line);
    assert_eq!(bonds.len(), 3, "the three COINCIDENT bonds are active");
    for (i, &h) in bonds.iter().enumerate() {
        let d = s.bonds[h].d_node;
        s.d_nodes[d].rows = if i == 2 { 2 } else { 1 };
    }
    let u = s.resolving_util(line);
    assert_eq!((u.d, u.ac), (3, 0));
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

/// The circle 1 with the CONCENTRIC 4 to the point 2 and the COINCIDENT 5 to the point 3 (the case of the `wide` seed
/// 10342). Only a dragged COINCIDENT point gives the CONCENTRIC and COINCIDENT test of DIV.
#[test]
fn a_dragged_coincident_point_with_a_concentric_point_gives_the_test_of_div() {
    let mut app = TestApp::default();
    app.shapes.extend([
        (1, Shape::Circle([0.0, 0.0], 1.0)),
        (2, Shape::Point([0.0, 0.0])),
        (3, Shape::Point([1.0, 0.0])),
    ]);
    app.dimensions
        .extend([(4, (DType::Concentric, 0.0)), (5, (DType::Coincident, 0.0))]);
    let mut s = System::new(app, 1.0e-8, 1000.0);
    let [circle, centre, on] = [1, 2, 3].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"));
    let concentric = s.add_d(AppPtr::from_addr(4), circle, centre).expect("a CONCENTRIC");
    let coincident = s.add_d(AppPtr::from_addr(5), circle, on).expect("a COINCIDENT");
    let e1 = super::End {
        d: concentric,
        other: centre,
    };
    let e2 = super::End {
        d: coincident,
        other: on,
    };
    assert!(!s.dragged_coincident_with_concentric(circle, e1, e2));
    s.init_drag(on, 0);
    s.set_drag_status(on, 3);
    assert!(s.dragged_coincident_with_concentric(circle, e1, e2));
    assert!(s.dragged_coincident_with_concentric(circle, e2, e1));
    // A dragged CONCENTRIC point does not count, and the circle must be the node.
    assert!(!s.dragged_coincident_with_concentric(circle, e2, e2));
    assert!(!s.dragged_coincident_with_concentric(centre, e1, e2));
}

/// The circle 1 with a TANGENT 11 to the line 2, a DISTANCE 12 to the circle 3, and a DISTANCE 13 to the line 4: the
/// shape of the circle 14 of the `matrix` seed 3284. With no alias parametric partner, `circle_resolvable_type`
/// (0x901340) gives 4. With a parametric partner of the TANGENT (the spline 12 of the seed), it gives 23, as `gdb`
/// measured.
#[test]
fn a_circle_with_a_parametric_partner_of_three_bonds_is_locally_numerical() {
    let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
    s.app.shapes.insert(1, Shape::Circle([0.0, 0.0], 0.5));
    s.app.shapes.insert(2, Shape::Line([0.0, 0.5], [1.0, 0.0]));
    s.app.shapes.insert(3, Shape::Circle([2.0, 0.0], 1.0));
    s.app.shapes.insert(4, Shape::Line([0.0, -2.0], [1.0, 0.0]));
    s.app.dimensions.insert(11, (DType::Tangent, 0.0));
    s.app.dimensions.insert(12, (DType::Distance, 0.5));
    s.app.dimensions.insert(13, (DType::Distance, 1.5));
    let [c, line, other, far] = [1, 2, 3, 4].map(|a| s.add_g(AppPtr::from_addr(a)).expect("add_g gives a node"));
    for (a, g) in [(11, line), (12, other), (13, far)] {
        s.add_d(AppPtr::from_addr(a), c, g).expect("a d node");
    }
    let u = super::ResolvingUtil {
        bonds: s.active_bonds(c),
        ..super::ResolvingUtil::default()
    };
    assert_eq!(u.bonds.len(), 3);
    assert_eq!(s.circle_resolvable_type(c, &u), 4);
    s.geometry_mut(line).kind = crate::model::kinds::GeometryKind(5);
    assert!(s.an_alias_parametric(line));
    assert_eq!(s.circle_resolvable_type(c, &u), 23);
    // Two parametric partners of two bonds also give 23.
    let u2 = super::ResolvingUtil {
        bonds: u.bonds.iter().copied().filter(|&h| s.other_node(h) != far).collect(),
        ..super::ResolvingUtil::default()
    };
    s.geometry_mut(other).kind = crate::model::kinds::GeometryKind(4);
    assert_eq!(s.circle_resolvable_type(c, &u2), 23);
}

/// The ellipse 1 with the offsets 2 and 3 (in the sequence of their adds), and the offset 4 of the offset 2.
/// `move_now_resolvable_tree_to_unknown_list` (0x903850) of the base walks the offset list +192 from its head (the
/// newest offset first) and moves each subtree before its root. Each move puts the node at the head of U, thus U
/// holds, from its head, the base, the offset 2, the offset 4, and the offset 3. A second walk moves nothing.
#[test]
fn the_tree_walk_moves_the_newest_offset_first_and_the_base_last() {
    let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
    s.app.shapes.insert(1, Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 2.0, 1.0));
    let base = s.add_g(AppPtr::from_addr(1)).expect("an ellipse");
    let o2 = s.add_offset_g(AppPtr::from_addr(2), base).expect("an offset ellipse");
    let o3 = s.add_offset_g(AppPtr::from_addr(3), base).expect("an offset ellipse");
    let o4 = s
        .add_offset_g(AppPtr::from_addr(4), o2)
        .expect("an offset of an offset");
    let p = s.partition_of(base);
    let unknown = s.g_lists.insert(crate::model::list::NodeList::new());
    s.move_now_resolvable_tree_to_unknown_list(p, base, unknown);
    let order = crate::model::list::nodes_of(&s.g_nodes, &s.g_lists, unknown);
    assert_eq!(order, vec![base, o2, o4, o3]);
    s.move_now_resolvable_tree_to_unknown_list(p, base, unknown);
    assert_eq!(crate::model::list::nodes_of(&s.g_nodes, &s.g_lists, unknown), order);
}

/// The point 1 with five DISTANCE d nodes to the points 2 thru 6 has more than four support bonds, thus the root
/// −1. The allowed roots 0 keep the old root and give `false`, 2 keep it and give `true`, and 1 write −1 and give
/// `true`.
#[test]
fn the_allowed_roots_1_write_also_a_negative_root() {
    let mut app = TestApp::default();
    app.shapes.insert(1, Shape::Point([0.0, 0.0]));
    for a in 2..=6 {
        app.shapes.insert(
            a,
            Shape::Point([f64::from(u8::try_from(a).expect("a small number")), 1.0]),
        );
        app.dimensions.insert(a + 10, (DType::Distance, 2.0));
    }
    let mut s = System::new(app, 1.0e-8, 1000.0);
    let g = s.add_g(AppPtr::from_addr(1)).expect("a point");
    for a in 2..=6 {
        let other = s.add_g(AppPtr::from_addr(a)).expect("a point");
        s.add_d(AppPtr::from_addr(a + 10), g, other).expect("a distance");
    }
    s.g_nodes[g].root_number = 3;
    assert!(!s.calculate_roots(g, 0));
    assert_eq!(s.g_nodes[g].root_number, 3);
    assert!(s.calculate_roots(g, 2));
    assert_eq!(s.g_nodes[g].root_number, 3);
    assert!(s.calculate_roots(g, 1));
    assert_eq!(s.g_nodes[g].root_number, -1);
}
