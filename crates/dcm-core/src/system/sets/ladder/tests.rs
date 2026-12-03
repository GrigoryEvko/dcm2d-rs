//! The tests of the ladder resolved set, with two points that are symmetric about a fixed line.

use std::collections::HashSet;

use dcm_types::AppPtr;
use dcm_types::enums::DType;

use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::system::System;
use crate::system::nodes::{Bond, DNode, GNode};
use crate::system::test_app::{Shape, TestApp};

/// The points 1 (0.5, 1) and 2 (1, −1.5), the fixed line 3 (the x axis), a DISTANCE 10 between the points, a
/// DISTANCE 13 from the point 2 to the line, and a SYMMETRIC of the points about the line, with its star. The result
/// is the system, the three g nodes, and the two DISTANCE d nodes.
fn ladder_system() -> (System<TestApp>, Vec<Id<GNode>>, [Id<DNode>; 2]) {
    let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
    s.app.shapes.insert(1, Shape::Point([0.5, 1.0]));
    s.app.shapes.insert(2, Shape::Point([1.0, -1.5]));
    s.app.shapes.insert(3, Shape::Line([0.0, 0.0], [1.0, 0.0]));
    s.app.dimensions.insert(10, (DType::Distance, 4.0));
    s.app.dimensions.insert(11, (DType::Symmetric, 0.0));
    s.app.dimensions.insert(13, (DType::Distance, 1.0));
    let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
    let d10 = s.add_d(AppPtr::from_addr(10), g[0], g[1]).expect("a distance");
    let symmetric = s
        .add_d3(AppPtr::from_addr(11), g[0], g[1], g[2])
        .expect("two points and an axis");
    let d13 = s
        .add_d(AppPtr::from_addr(13), g[1], g[2])
        .expect("a distance to the axis");
    s.fix(g[2]);
    s.prepare_symmetric_for_resolve(symmetric, true);
    (s, g, [d10, d13])
}

/// The d node types of the bonds, in the sequence of the bonds.
fn kinds(s: &System<TestApp>, bonds: &[Id<Bond>]) -> Vec<i32> {
    bonds.iter().map(|&h| s.d_nodes[s.bonds[h].d_node].kind.0).collect()
}

/// The d nodes of the bonds, as a set.
fn d_nodes(s: &System<TestApp>, bonds: &[Id<Bond>]) -> HashSet<Id<DNode>> {
    bonds.iter().map(|&h| s.bonds[h].d_node).collect()
}

#[test]
fn only_the_symmetry_bonds_are_ladder_bonds() {
    let (s, g, [d10, _]) = ladder_system();
    let kinds_of = |x: Id<GNode>| {
        s.active_bonds(x)
            .into_iter()
            .map(|h| (s.d_nodes[s.bonds[h].d_node].kind, s.ladder_bond(s.bonds[h].d_node)))
            .collect::<Vec<_>>()
    };
    assert!(kinds_of(g[1]).contains(&(ConstraintKind::SYMMETRY, true)));
    assert!(kinds_of(g[2]).contains(&(ConstraintKind::AXIS_SYMMETRY, false)));
    assert!(!s.ladder_bond(d10));
}

#[test]
fn the_along_walk_stores_the_active_bonds_or_only_the_ladder_bonds() {
    let (s, g, [d10, d13]) = ladder_system();
    let all = s.store_active_along(g[1], 1, false);
    assert_eq!(
        all,
        s.active_bonds(g[1]),
        "no CONCENTRIC bond: the bonds of the node only"
    );
    let ladder = s.store_active_along(g[1], 1, true);
    assert_eq!(kinds(&s, &ladder), [40]);
    assert!(d_nodes(&s, &all).is_superset(&HashSet::from([d10, d13])));
}

#[test]
fn the_along_walk_follows_a_concentric_bond_to_a_fixed_circle() {
    // A CONCENTRIC of two points becomes a COINCIDENT (`just_constructed`), thus the test uses a circle.
    let (mut s, g, [d10, d13]) = ladder_system();
    s.app.shapes.insert(4, Shape::Circle([1.0, -1.5], 0.5));
    s.app.dimensions.insert(14, (DType::Concentric, 0.0));
    s.app.dimensions.insert(15, (DType::Distance, 1.5));
    let g4 = s.add_g(AppPtr::from_addr(4)).unwrap();
    let d14 = s.add_d(AppPtr::from_addr(14), g[1], g4).expect("a concentric");
    let d15 = s
        .add_d(AppPtr::from_addr(15), g4, g[2])
        .expect("a distance to the axis");
    assert_ne!(
        s.d_nodes[d14].properties & 2,
        0,
        "bit 1 of +284: an along bond of the bond type 1"
    );
    let all = s.store_active_along(g[1], 1, false);
    assert!(
        !d_nodes(&s, &all).contains(&d14),
        "the walk does not store the along bond"
    );
    assert!(
        d_nodes(&s, &all).is_superset(&HashSet::from([d10, d13, d15])),
        "the walk stores the bond of the concentric point"
    );
    assert_eq!(s.fixed_set_along(g[1], 1), None, "the point 4 is free");
    assert_eq!(s.get_ladder_resolved_set_nodes(g[1], 2, 1), Some(vec![g[1], g[0]]));
    s.fix(g4);
    assert_eq!(
        s.fixed_set_along(g[1], 1),
        Some(g4),
        "fixed_in_set finds the fixed point"
    );
    assert_eq!(s.get_ladder_resolved_set_nodes(g[1], 2, 1), None, "a fixed set");
}

#[test]
fn the_partial_star_test_needs_the_best_code_and_a_line() {
    let (mut s, g, _) = ladder_system();
    assert_eq!(s.partial_star_resolvable(g[2]), 0);
    s.globals.use_best_code = true;
    assert_eq!(s.partial_star_resolvable(g[1]), 0, "a point");
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| s.partial_star_resolvable(g[2])));
    assert!(result.is_err(), "a line with the best code stops (0x919740)");
}

#[test]
fn the_fixed_set_along_finds_only_a_fixed_node() {
    let (s, g, _) = ladder_system();
    assert_eq!(s.fixed_set_along(g[2], 1), Some(g[2]));
    assert_eq!(
        s.fixed_set_along(g[1], 1),
        None,
        "no CONCENTRIC bond goes to the fixed line"
    );
}

#[test]
fn the_ladder_nodes_are_the_two_symmetric_points() {
    let (s, g, _) = ladder_system();
    assert_eq!(s.get_ladder_resolved_set_nodes(g[1], 2, 1), Some(vec![g[1], g[0]]));
    assert_eq!(
        s.get_ladder_resolved_set_nodes(g[1], 1, 1),
        None,
        "one new star is not less than the maximum 1"
    );
}

#[test]
fn the_flag_of_a_set_goes_once_on_a_movable_node() {
    let (s, g, _) = ladder_system();
    let mut flagged = HashSet::new();
    assert!(s.set_flag_on_res_set(g[1], &mut flagged, 0, None));
    assert!(
        !s.set_flag_on_res_set(g[1], &mut flagged, 0, None),
        "the flag is on the node"
    );
    assert!(
        !s.set_flag_on_res_set(g[2], &mut flagged, 0, None),
        "the fixed line is unmovable"
    );
}

#[test]
fn the_ladder_bonds_count_the_external_bonds_of_the_two_points() {
    let (s, g, [d10, d13]) = ladder_system();
    let (externals, ladders) = s.get_ladder_resolved_set_bonds(g[1], 1, 0);
    assert_eq!(kinds(&s, &ladders), [40], "the star of the point 1 has the flag");
    assert_eq!(
        externals.len(),
        3,
        "the two DISTANCE bonds of the point 2 and the DISTANCE bond of the point 1"
    );
    assert_eq!(d_nodes(&s, &externals), HashSet::from([d10, d13]));
    assert_eq!(
        s.ladder_resolved_set_resolvable(g[1], 0, 1),
        0,
        "three external bonds are not two"
    );
}

/// The system of [`ladder_system`] without the DISTANCE 13: the two points have two external bonds, the two ends of
/// the DISTANCE 10. The result is the system and the three g nodes.
fn two_external_bonds() -> (System<TestApp>, Vec<Id<GNode>>) {
    let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
    s.app.shapes.insert(1, Shape::Point([0.5, 1.0]));
    s.app.shapes.insert(2, Shape::Point([1.0, -1.5]));
    s.app.shapes.insert(3, Shape::Line([0.0, 0.0], [1.0, 0.0]));
    s.app.dimensions.insert(10, (DType::Distance, 4.0));
    s.app.dimensions.insert(11, (DType::Symmetric, 0.0));
    let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
    s.add_d(AppPtr::from_addr(10), g[0], g[1]).expect("a distance");
    let symmetric = s
        .add_d3(AppPtr::from_addr(11), g[0], g[1], g[2])
        .expect("two points and an axis");
    s.fix(g[2]);
    s.prepare_symmetric_for_resolve(symmetric, true);
    (s, g)
}

#[test]
fn two_external_bonds_with_a_partner_that_is_not_equivalent_give_zero() {
    let (s, g) = two_external_bonds();
    let (externals, ladders) = s.get_ladder_resolved_set_bonds(g[1], 1, 0);
    assert_eq!((externals.len(), ladders.len()), (2, 1));
    assert_eq!(
        s.ladder_resolved_set_resolvable(g[1], 0, 1),
        0,
        "the concentric class 0 is not an equivalence"
    );
}

#[test]
fn an_equivalent_star_partner_needs_the_second_equivalence() {
    let (mut s, g) = two_external_bonds();
    s.g_nodes[g[0]].classes[1] = 5;
    // The star partner (the point 1) and the node of the top external bond are equivalent. The node of the bottom
    // ladder bond (the point 2) has the concentric class 0, thus the second equivalence (decompiled line 178) fails.
    let (externals, ladders) = s.get_ladder_resolved_set_bonds(g[1], 1, 0);
    assert_eq!(s.bonds[ladders[0]].g_node, g[1]);
    assert_eq!(s.bonds[externals[0]].d_node, s.bonds[externals[1]].d_node);
    assert_eq!(s.ladder_resolved_set_resolvable(g[1], 0, 1), 0);
}

#[test]
fn the_end_of_the_chain_stops_when_the_count_is_more_than_two() {
    let (s, g, _) = ladder_system();
    let mut count = 1;
    assert_eq!(
        s.find_end_and_update_n_external_bonds(g[1], 1, 0, &mut count),
        (true, None, Vec::new())
    );
    assert_eq!(count, 3);
}

#[test]
fn one_ladder_bond_and_two_external_bonds_make_the_node_the_end_of_the_chain() {
    let (s, g, _) = ladder_system();
    let mut count = 0;
    let (found, end, bonds) = s.find_end_and_update_n_external_bonds(g[1], 1, 0, &mut count);
    assert_eq!((found, end, count), (true, Some(g[1]), 2));
    assert_eq!(kinds(&s, &bonds), [40]);
}

#[test]
fn a_node_with_no_ladder_bond_is_no_end() {
    let (s, g, _) = ladder_system();
    let mut count = 0;
    let (found, end, bonds) = s.find_end_and_update_n_external_bonds(g[2], 0, 3, &mut count);
    assert_eq!((found, end), (false, None));
    assert!(bonds.is_empty());
}

/// The lines 1 and 2, symmetric about the line 3, with the star of the SYMMETRIC 11. The result is the system and the
/// three g nodes.
fn symmetric_lines() -> (System<TestApp>, Vec<Id<GNode>>) {
    let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
    s.app.shapes.insert(1, Shape::Line([0.0, 1.0], [0.6, 0.8]));
    s.app.shapes.insert(2, Shape::Line([0.0, -1.0], [0.6, -0.8]));
    s.app.shapes.insert(3, Shape::Line([0.0, 0.0], [1.0, 0.0]));
    s.app.dimensions.insert(11, (DType::Symmetric, 0.0));
    let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
    let symmetric = s
        .add_d3(AppPtr::from_addr(11), g[0], g[1], g[2])
        .expect("two lines and an axis");
    s.prepare_symmetric_for_resolve(symmetric, true);
    (s, g)
}

#[test]
fn a_line_with_one_ladder_bond_is_the_end_of_the_chain() {
    let (s, g) = symmetric_lines();
    let mut count = 0;
    let (found, end, bonds) = s.find_end_and_update_n_external_bonds(g[1], 0, 3, &mut count);
    assert_eq!(
        (found, end),
        (true, Some(g[1])),
        "one bond gives true for each count of axes"
    );
    assert_eq!(kinds(&s, &bonds), [40]);
}

/// The line 2 of [`symmetric_lines`] with a second SYMMETRIC to the line 4, about the line 5 (or about the axis 3 of
/// the first SYMMETRIC with `same_axis`). The result is the system and the nodes 1 to 3.
fn line_with_two_symmetries(same_axis: bool) -> (System<TestApp>, Vec<Id<GNode>>) {
    let (mut s, g) = symmetric_lines();
    s.app.shapes.insert(4, Shape::Line([0.0, -3.0], [0.6, 0.8]));
    s.app.shapes.insert(5, Shape::Line([0.0, -2.0], [1.0, 0.0]));
    s.app.dimensions.insert(12, (DType::Symmetric, 0.0));
    let g4 = s.add_g(AppPtr::from_addr(4)).unwrap();
    let g5 = s.add_g(AppPtr::from_addr(5)).unwrap();
    let axis = if same_axis { g[2] } else { g5 };
    let second = s
        .add_d3(AppPtr::from_addr(12), g[1], g4, axis)
        .expect("two lines and an axis");
    s.prepare_symmetric_for_resolve(second, true);
    (s, g)
}

#[test]
fn a_line_with_two_ladder_bonds_about_two_axes_is_no_end() {
    let (s, g) = line_with_two_symmetries(false);
    let mut count = 0;
    let (found, end, bonds) = s.find_end_and_update_n_external_bonds(g[1], 0, 3, &mut count);
    assert_eq!((found, end), (false, None), "two different axes");
    assert_eq!(kinds(&s, &bonds), [40, 40]);
}

#[test]
fn a_line_with_two_ladder_bonds_about_one_axis_is_the_end_of_the_chain() {
    let (s, g) = line_with_two_symmetries(true);
    let mut count = 0;
    let (found, end, bonds) = s.find_end_and_update_n_external_bonds(g[1], 0, 3, &mut count);
    assert_eq!((found, end), (true, Some(g[1])), "one axis");
    assert_eq!(kinds(&s, &bonds), [40, 40]);
}

/// The line 1, the points 2 and 3, a linear pattern of the line, and a PATTERNED d node of the points with its pattern
/// star. The result is the system, the nodes 1 to 3 and the pattern node, and the three star d nodes.
fn pattern_system() -> (System<TestApp>, Vec<Id<GNode>>, [Id<DNode>; 3]) {
    let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
    s.app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
    s.app.shapes.insert(2, Shape::Point([0.0, 0.0]));
    s.app.shapes.insert(3, Shape::Point([3.25, 0.5]));
    s.app.dimensions.insert(20, (DType::Patterned, 0.0));
    s.app.multipliers.insert(20, 2);
    let mut g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
    let pattern = s.add_pattern(AppPtr::from_addr(10), g[0]).expect("a linear pattern");
    g.push(pattern);
    let patterned = s
        .add_d3(AppPtr::from_addr(20), g[1], g[2], pattern)
        .expect("a patterned dimension");
    s.prepare_patterned_for_resolve(patterned, true);
    let h = s
        .active_bonds(g[1])
        .into_iter()
        .find(|&h| s.d_nodes[s.bonds[h].d_node].kind.0 == 42)
        .expect("the point 2 has a bond of its pattern star");
    let star = s.pattern_star_of_d(s.bonds[h].d_node).expect("a pattern star");
    let d = s.star_d_nodes(star);
    (s, g, d)
}

#[test]
fn the_end_bonds_of_a_linear_pattern_star_are_ladder_bonds() {
    let (s, _, d) = pattern_system();
    assert!(s.ladder_bond(d[0]));
    assert!(s.ladder_bond(d[1]));
}

#[test]
#[should_panic(expected = "ladder_bond of the type 42 on a pattern node (0x9173ce)")]
fn the_star_d_node_of_the_pattern_node_stops() {
    let (s, _, d) = pattern_system();
    let _ = s.ladder_bond(d[2]);
}

#[test]
#[should_panic(expected = "ladder_bond of the type 42 with a circular pattern (0x9173e4)")]
fn a_bond_of_a_circular_pattern_star_stops() {
    let (mut s, g, d) = pattern_system();
    s.geometry_mut(g[3]).kind = GeometryKind::CIRCULAR_PATTERN;
    let _ = s.ladder_bond(d[0]);
}

#[test]
fn a_linear_pattern_star_implies_the_parallel_of_its_two_ends() {
    // The test reads only the ends of the PARALLEL and the identity classes. The ends of the star are points, thus
    // the d nodes are DISTANCE nodes with the type PARALLEL.
    let (mut s, g, d) = pattern_system();
    s.app.shapes.insert(4, Shape::Point([0.0, 2.0]));
    let g4 = s.add_g(AppPtr::from_addr(4)).unwrap();
    let list = s.partitions[s.main].system_dimensions;
    let parallel = |s: &mut System<TestApp>, a: Id<GNode>, b: Id<GNode>| {
        let x = s.make_constraint(a, b, ConstraintKind::DISTANCE, list);
        s.d_nodes[x].kind = ConstraintKind::PARALLEL;
        x
    };
    let ends = parallel(&mut s, g[1], g[2]);
    let reverse = parallel(&mut s, g[2], g[1]);
    let other = parallel(&mut s, g[1], g4);
    let h = s.d_nodes[d[0]].bonds[0];
    assert!(!s.parallel_implied_by_ladder(ends, &[h]), "no identity class");
    for (class, x) in (1..).zip([g[1], g[2], g4]) {
        s.g_nodes[x].identity_class = class;
    }
    assert!(
        s.parallel_implied_by_ladder(ends, &[h]),
        "c(G1) = c(E) and c(G2) = c(P)"
    );
    assert!(
        s.parallel_implied_by_ladder(reverse, &[h]),
        "c(G1) = c(P) and c(G2) = c(E)"
    );
    assert!(
        !s.parallel_implied_by_ladder(other, &[h]),
        "the point 4 is not an end of the star"
    );
    assert!(!s.parallel_implied_by_ladder(ends, &[]), "no ladder bond");
}

#[test]
fn a_symmetry_star_implies_no_parallel() {
    let (mut s, g, _) = ladder_system();
    let list = s.partitions[s.main].system_dimensions;
    let parallel = s.make_constraint(g[0], g[1], ConstraintKind::DISTANCE, list);
    s.d_nodes[parallel].kind = ConstraintKind::PARALLEL;
    for (class, &x) in (1..).zip(&g) {
        s.g_nodes[x].identity_class = class;
    }
    let ladder = s.store_active_along(g[1], 1, true);
    assert_eq!(kinds(&s, &ladder), [40]);
    assert!(
        !s.parallel_implied_by_ladder(parallel, &ladder),
        "slot 220 of a symmetry star d node is null"
    );
}

#[test]
fn the_rearrangement_needs_the_best_code_and_the_types_follow_the_geometry() {
    let (mut s, g, _) = ladder_system();
    assert_eq!(s.rigid_star_rearrangement_resolvable(g[1]), 0);
    assert_eq!(s.ladder_types(g[1]), (1, 0));
    assert_eq!(s.ladder_types(g[2]), (0, 3));
    s.globals.use_best_code = true;
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        s.rigid_star_rearrangement_resolvable(g[1])
    }));
    assert!(result.is_err(), "the best code stops at the rearrangement (0x91a500)");
}

#[test]
fn the_angle_path_needs_an_angle_on_the_path_to_the_target() {
    let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
    for (a, start) in [(1, [0.0, 0.0]), (2, [0.0, 1.0]), (3, [0.0, 2.0]), (4, [0.0, 3.0])] {
        s.app.shapes.insert(a, Shape::Line(start, [1.0, 0.0]));
    }
    s.app.dimensions.insert(10, (DType::Angle, 0.5));
    s.app.dimensions.insert(11, (DType::Parallel, 0.0));
    s.app.dimensions.insert(12, (DType::Parallel, 0.0));
    let g: Vec<_> = (1..=4).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
    s.add_d(AppPtr::from_addr(10), g[0], g[1]).expect("an angle");
    s.add_d(AppPtr::from_addr(11), g[1], g[2]).expect("a parallel");
    s.add_d(AppPtr::from_addr(12), g[0], g[3]).expect("a parallel");
    // The path 1 to 3 goes through the ANGLE and then the PARALLEL. The path 1 to 4 has only a PARALLEL.
    assert!(s.angle_on_path(g[0], g[2]));
    assert!(s.angle_on_path(g[2], g[0]));
    assert!(!s.angle_on_path(g[0], g[3]));
    assert!(!s.angle_on_path(g[0], g[0]));
}
