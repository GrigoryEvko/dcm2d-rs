//! The tests of the symmetric pair, with the model of the scenario `b4_symmetric_points`.

use d3u::geom::Vec2;
use dcm_types::AppPtr;
use dcm_types::enums::DType;

use super::*;
use crate::compute::ComputeArgs;
use crate::model::geometry::GeometryValue;
use crate::model::list::nodes_of;
use crate::system::test_app::{Shape, TestApp};

/// The points 1 (0.5, 1) and 2 (1, −1.5), the fixed line 3 (the x axis), a DISTANCE 4.0 between the points, and a
/// SYMMETRIC of the points about the line, with its star. The result is the system, the three g nodes, the DISTANCE,
/// and the SYMMETRIC.
fn pair_system() -> (System<TestApp>, Vec<Id<GNode>>, Id<DNode>, Id<DNode>) {
    let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
    s.app.shapes.insert(1, Shape::Point([0.5, 1.0]));
    s.app.shapes.insert(2, Shape::Point([1.0, -1.5]));
    s.app.shapes.insert(3, Shape::Line([0.0, 0.0], [1.0, 0.0]));
    s.app.dimensions.insert(10, (DType::Distance, 4.0));
    s.app.dimensions.insert(11, (DType::Symmetric, 0.0));
    let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
    let distance = s.add_d(AppPtr::from_addr(10), g[0], g[1]).expect("a distance");
    let symmetric = s
        .add_d3(AppPtr::from_addr(11), g[0], g[1], g[2])
        .expect("two points and an axis");
    s.fix(g[2]);
    s.prepare_symmetric_for_resolve(symmetric, true);
    (s, g, distance, symmetric)
}

/// The bond of `d` on the node `g`.
fn bond_on(s: &System<TestApp>, d: Id<DNode>, g: Id<GNode>) -> Id<Bond> {
    let [h1, h2] = s.d_nodes[d].bonds;
    if s.bonds[h1].g_node == g { h1 } else { h2 }
}

/// The position of a point in the present state: slot 169 with the transform of the state.
fn position(s: &System<TestApp>, g: Id<GNode>) -> Vec2 {
    assert!(matches!(s.value_in_view(g), GeometryValue::Point { .. }));
    s.bond_geometry(g).value(&s.bond_globals().view)
}

/// Resolve the pair from the point 2, as the original does. The result is the pair.
fn resolved_pair(s: &mut System<TestApp>, g: &[Id<GNode>], symmetric: Id<DNode>) -> Id<GNode> {
    let p = s.partition_of_d(symmetric);
    let unknown = s.partitions[p].unknown;
    assert!(s.symmetric_pair_resolve(p, g[1], unknown));
    nodes_of(&s.g_nodes, &s.g_lists, s.partitions[p].resolved)
        .into_iter()
        .find(|&x| s.g_nodes[x].symmetric_pair.is_some())
        .expect("the pair is in the resolved list")
}

#[test]
fn the_pair_test_gives_8_for_two_points_with_one_distance() {
    let (mut s, g, _, _) = pair_system();
    assert_eq!(s.symmetric_pair_resolvable(g[1]), 8);
    assert_eq!(s.symmetric_pair_resolvable(g[0]), 8);
    assert_eq!(s.star_set_resolvable(g[1], None), 8);
    let mut alt = g[0];
    assert_eq!(s.star_set_resolvable(g[1], Some(&mut alt)), 8);
    assert_eq!(alt, g[1], "the code of the pair writes the node into the alt");
    assert_eq!(s.symmetric_pair_resolvable(g[2]), 0, "the axis has no type 40 bond");
    assert_eq!(s.star_set_resolvable(g[2], None), 0, "the fixed axis is unmovable");
}

/// The system of [`pair_system`] with a DISTANCE from each point to the axis.
fn three_row_system() -> (System<TestApp>, Vec<Id<GNode>>) {
    let (mut s, g, _, _) = pair_system();
    s.app.dimensions.insert(12, (DType::Distance, 1.0));
    s.app.dimensions.insert(13, (DType::Distance, 1.0));
    s.add_d(AppPtr::from_addr(12), g[0], g[2])
        .expect("a distance to the axis");
    s.add_d(AppPtr::from_addr(13), g[1], g[2])
        .expect("a distance to the axis");
    (s, g)
}

#[test]
fn too_many_rows_give_no_ladder_and_no_rearrangement() {
    let (mut s, g) = three_row_system();
    assert_eq!(
        s.symmetric_pair_resolvable(g[1]),
        0,
        "three rows are more than two freedoms"
    );
    // Four external bonds: the two DISTANCE bonds of each point.
    assert_eq!(s.star_set_resolvable(g[1], None), 0);
}

#[test]
fn the_alt_walk_gives_the_point_as_the_end_of_its_chain() {
    let (mut s, g) = three_row_system();
    let mut alt = g[0];
    // Two external bonds and one ladder bond: the point 2 is the end, and its ladder has four external bonds.
    assert_eq!(s.star_set_resolvable(g[1], Some(&mut alt)), 0);
    assert_eq!(alt, g[1]);
}

#[test]
fn the_pair_bonds_of_the_point_2_are_its_distance_bond() {
    let (s, g, distance, _) = pair_system();
    let (stack, d40) = s.get_symmetric_pair_bonds(g[1], true, true);
    assert_eq!(
        stack,
        [bond_on(&s, distance, g[1])],
        "the bond of the point 1 goes to the point 2"
    );
    let d40 = d40.expect("the type 40 d node");
    assert_eq!(s.bonds[s.d_nodes[d40].bonds[0]].g_node, g[1]);
    assert!(!s.pair_coupled_angles(&stack, d40));
    assert!(s.symmetry_axis(d40).is_some(), "the axis of the star");
}

/// The points 1 and 2 on the parallel fixed lines 3 and 4 (two COINCIDENT d nodes), the fixed axis 5 with the
/// direction `axis`, and a SYMMETRIC d node of the points about the axis. The three lines have the parallel class 7.
/// The result is the system, the stack of the two bonds of the points (the top is the last item), and the SYMMETRIC.
fn coupled_system(axis: [f64; 2]) -> (System<TestApp>, Vec<Id<Bond>>, Id<DNode>) {
    let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
    s.app.shapes.insert(1, Shape::Point([0.0, 0.0]));
    s.app.shapes.insert(2, Shape::Point([0.0, 1.0]));
    s.app.shapes.insert(3, Shape::Line([0.0, 0.0], [1.0, 0.0]));
    s.app.shapes.insert(4, Shape::Line([0.0, 1.0], [1.0, 0.0]));
    s.app.shapes.insert(5, Shape::Line([0.0, 0.0], axis));
    s.app.dimensions.insert(10, (DType::Coincident, 0.0));
    s.app.dimensions.insert(11, (DType::Coincident, 0.0));
    s.app.dimensions.insert(12, (DType::Symmetric, 0.0));
    let g: Vec<_> = (1..=5).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
    let c1 = s.add_d(AppPtr::from_addr(10), g[0], g[2]).expect("a coincident");
    let c2 = s.add_d(AppPtr::from_addr(11), g[1], g[3]).expect("a coincident");
    let symmetric = s
        .add_d3(AppPtr::from_addr(12), g[0], g[1], g[4])
        .expect("two points and an axis");
    for &line in &g[2..] {
        s.g_nodes[line].classes[0] = 7;
        s.g_nodes[line].fixed = crate::system::nodes::FixedState::FIXED;
    }
    let stack = vec![bond_on(&s, c1, g[0]), bond_on(&s, c2, g[1])];
    (s, stack, symmetric)
}

#[test]
fn two_points_on_parallel_lines_are_coupled_if_the_axis_is_perpendicular_to_the_lines() {
    let (s, stack, symmetric) = coupled_system([0.0, 1.0]);
    assert!(s.symmetry_axis(symmetric).is_some());
    assert!(s.pair_coupled_angles(&stack, symmetric), "the dot product 0");
    let (s, stack, symmetric) = coupled_system([1.0, 0.0]);
    assert!(!s.pair_coupled_angles(&stack, symmetric), "the dot product 1");
    assert!(!s.pair_coupled_angles(&stack[..1], symmetric), "one point on a line");
}

#[test]
fn the_fixed_direction_is_the_direction_of_a_fixed_line_with_a_parallel_class() {
    let (mut s, stack, _) = coupled_system([0.0, 1.0]);
    let point = s.bonds[stack[0]].g_node;
    let line = s.other_node(stack[0]);
    assert_eq!(s.fixed_direction(point), None, "a point");
    assert_eq!(s.fixed_direction(line), Some(Vec2::new(1.0, 0.0)));
    s.g_nodes[line].classes[0] = 0;
    assert_eq!(s.fixed_direction(line), None, "no parallel class");
}

#[test]
fn the_level_of_the_pair_asks_the_axis() {
    let (mut s, g, _, _) = pair_system();
    s.g_nodes[g[1]].resolvable_type = 8;
    assert_eq!(
        s.symmetric_pair_resolve_level(g[1]),
        1,
        "the axis has an active bond, thus the code 0"
    );
    let axis_bond = s.active_bonds(g[2])[0];
    s.passify_bond(axis_bond);
    assert_eq!(
        s.symmetric_pair_resolve_level(g[1]),
        3,
        "the axis with no row gives the code 4"
    );
}

#[test]
fn the_resolve_of_the_pair_resolves_the_two_ends_and_the_star() {
    let (mut s, g, distance, symmetric) = pair_system();
    let star = s.d_nodes[symmetric].star.expect("the star");
    let pair = resolved_pair(&mut s, &g, symmetric);
    let data = s.pair_data(pair).clone();
    assert_eq!(data.supports, [bond_on(&s, distance, g[1])]);
    assert!(data.between && !data.line_three && data.equal_radius.is_none());
    for x in [g[0], g[1], star, pair] {
        assert_eq!(s.g_status(x), RESOLVED);
    }
    assert_eq!([s.g_nodes[g[0]].root_number, s.g_nodes[g[1]].root_number], [-1, -1]);
    assert_eq!(s.g_nodes[pair].root_number, 0, "DCM2_r_p_l gives 0");
    assert_eq!(
        s.d_nodes[distance].data.root(1),
        1,
        "the point 2 is on the root 1 side of the axis"
    );
    assert_eq!(s.g_nodes[g[0]].computing_object, Some(pair));
    assert!(
        s.star_d_nodes(star)
            .iter()
            .all(|&d| s.d_nodes[d].bonds.iter().all(|&h| s.bonds[h].passive))
    );
    assert!(s.bonds[bond_on(&s, distance, g[0])].passive);
    assert_eq!(s.d_status(distance), RESOLVED);
}

#[test]
fn the_compute_of_the_pair_moves_the_point_2_to_the_half_distance_and_the_point_1_to_its_mirror() {
    let (mut s, g, _, symmetric) = pair_system();
    let pair = resolved_pair(&mut s, &g, symmetric);
    // The compute of a solve runs in the state 1, in which slot 38 writes the transform slot that the reads apply.
    s.globals.apply_state = ApplyState(1);
    let args = ComputeArgs {
        normal_pass: true,
        transform_propagation: false,
        incremental: false,
        status_only: false,
    };
    assert!(s.symmetric_pair_compute(pair, &args));
    assert_eq!(position(&s, g[1]), Vec2::new(1.0, -2.0));
    assert_eq!(position(&s, g[0]), Vec2::new(1.0, 2.0));
    assert_eq!(s.g_status(pair), UNDER_DEF);
    assert_eq!(s.g_status(g[0]), UNDER_DEF);
    let star = s.pair_data(pair).star;
    assert!(
        s.star_d_nodes(star)
            .iter()
            .all(|&d| s.d_nodes[d].bonds.iter().all(|&h| !s.bonds[h].passive))
    );
    assert!(
        s.symmetric_pair_compute(pair, &args),
        "a pair that is not RESOLVED gives true"
    );
}

#[test]
fn gm_make_symmetric_moves_a_point_onto_the_mirror_of_the_other_point() {
    let (mut s, g, _, _) = pair_system();
    s.globals.apply_state = ApplyState(1);
    s.gm_make_symmetric(g[0], g[1], g[2], 1);
    assert_eq!(position(&s, g[0]), Vec2::new(1.0, 1.5));
    let mut t = Transform2d::IDENTITY;
    s.t_make_symmetric(g[1], g[0], g[2], 1, &mut t);
    assert_eq!((t.tx, t.ty), (0.0, 0.0), "the point 2 is the mirror of the point 1");
}

#[test]
fn the_last_support_between_the_ends_goes_to_the_index_0() {
    let (mut s, g, distance, symmetric) = pair_system();
    s.app.dimensions.insert(12, (DType::Distance, 1.0));
    let to_axis = s
        .add_d(AppPtr::from_addr(12), g[1], g[2])
        .expect("a distance to the axis");
    let p = s.partition_of_d(symmetric);
    let star = s.d_nodes[symmetric].star.expect("the star");
    let (a, b) = (bond_on(&s, to_axis, g[1]), bond_on(&s, distance, g[1]));
    let pair = s.make_symmetric_pair(p, &[a, b], star);
    assert_eq!(s.pair_data(pair).supports, [b, a]);
    assert!(s.pair_data(pair).between);
    assert_eq!(s.pair_support_h_nodes(pair), [b, a]);
    s.erase_symmetric_pair(pair);
    assert!(s.g_nodes.get(pair).is_none());
}

/// The system of [`pair_system`] with the fixed point 4 at (3, 0) and a DISTANCE 2.5 from the point 2 to it, and the
/// pair with the supports of the point 2: the DISTANCE between the points, then the DISTANCE to the point 4. The
/// result is the system, the four g nodes, and the pair.
fn two_support_pair() -> (System<TestApp>, Vec<Id<GNode>>, Id<GNode>) {
    let (mut s, mut g, distance, symmetric) = pair_system();
    s.app.shapes.insert(4, Shape::Point([3.0, 0.0]));
    g.push(s.add_g(AppPtr::from_addr(4)).expect("the point 4"));
    s.fix(g[3]);
    s.app.dimensions.insert(12, (DType::Distance, 2.5));
    let to_point = s
        .add_d(AppPtr::from_addr(12), g[1], g[3])
        .expect("a distance to the point 4");
    let p = s.partition_of_d(symmetric);
    let star = s.d_nodes[symmetric].star.expect("the star");
    let pair = s.make_symmetric_pair(p, &[bond_on(&s, to_point, g[1]), bond_on(&s, distance, g[1])], star);
    (s, g, pair)
}

#[test]
fn two_supports_give_the_root_of_two_points() {
    let (mut s, _, pair) = two_support_pair();
    let data = s.pair_data(pair).clone();
    assert!(data.between && !data.line_three);
    assert_eq!(data.supports.len(), 2);
    assert!(s.pair_calculate_roots(pair, &mut true));
    assert!(matches!(s.g_nodes[pair].root_number, 1 | 2));
}

#[test]
fn the_compute_of_two_supports_puts_the_point_2_at_the_two_distances_and_the_point_1_at_its_mirror() {
    let (mut s, g, pair) = two_support_pair();
    assert!(s.pair_calculate_roots(pair, &mut true));
    s.globals.apply_state = ApplyState(1);
    let supports = s.pair_support_h_nodes(pair);
    assert_ne!(s.pair_compute_root(pair, &supports), TStatus::Failed);
    let (p1, p2, p4) = (position(&s, g[0]), position(&s, g[1]), position(&s, g[3]));
    assert!(
        ((p1 - p2).length() - 4.0).abs() < 1.0e-12,
        "the distance between the points"
    );
    assert!(
        ((p2 - p4).length() - 2.5).abs() < 1.0e-12,
        "the distance to the point 4"
    );
    assert!(
        (p1.x - p2.x).abs() < 1.0e-12 && (p1.y + p2.y).abs() < 1.0e-12,
        "the mirror about the x axis"
    );
}

#[test]
#[should_panic(expected = "DCM2_symmetric_pair::not_consistent (0xae3090, slot 74 of a symmetric pair)")]
fn the_status_walk_of_a_pair_stops_at_its_own_slots() {
    let (mut s, g, _, symmetric) = pair_system();
    s.stop_at_pair_slot(g[0], 74);
    let pair = resolved_pair(&mut s, &g, symmetric);
    s.stop_at_pair_slot(pair, 80);
    s.stop_at_pair_slot(pair, 74);
}

/// The failure path of a pair, as measured with `gdb` in the COMSOL model 2490: `set_not_consistent(16)` gives 8,
/// slot 72 (0xae25b0) marks the two ends and the star, slot 74 (0xae3090) gives 8 to the two ends and to the star, and
/// slot 73 (0xae2580) goes to `gact`.
#[test]
fn the_uncomputed_statuses_of_a_pair_go_to_the_two_ends_and_the_star() {
    let (mut s, g, _, symmetric) = pair_system();
    let pair = resolved_pair(&mut s, &g, symmetric);
    let star = s.pair_data(pair).star;
    let (gact, goth) = (s.gact_node(star), s.goth_node(star));
    s.set_uncomputed_statuses(pair, true);
    for x in [pair, gact, goth, star] {
        assert_eq!(s.s_status(x), 8, "the node {x:?}");
    }
}

#[test]
fn the_root_of_one_support_measures_the_side_of_the_axis() {
    let (mut s, g, distance, symmetric) = pair_system();
    let star = s.d_nodes[symmetric].star.expect("the star");
    let h = bond_on(&s, distance, g[0]);
    assert_eq!(s.sym_pair_g_root(star, h), 0);
    assert_eq!(s.d_nodes[distance].data.root(1), 2, "the point 1 is on the other side");
}

/// The point 1 with two symmetry stars: to the point 2 about the fixed line 3, and to the point 4 about the fixed
/// line 5. The result is the system, the five g nodes, and the two stars.
fn two_star_system() -> (System<TestApp>, Vec<Id<GNode>>, [Id<GNode>; 2]) {
    let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
    s.app.shapes.insert(1, Shape::Point([0.5, 1.0]));
    s.app.shapes.insert(2, Shape::Point([0.5, -1.0]));
    s.app.shapes.insert(3, Shape::Line([0.0, 0.0], [1.0, 0.0]));
    s.app.shapes.insert(4, Shape::Point([-0.5, 1.0]));
    s.app.shapes.insert(5, Shape::Line([0.0, 0.0], [0.0, 1.0]));
    s.app.dimensions.insert(11, (DType::Symmetric, 0.0));
    s.app.dimensions.insert(12, (DType::Symmetric, 0.0));
    let g: Vec<_> = (1..=5).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
    let first = s.add_d3(AppPtr::from_addr(11), g[0], g[1], g[2]).expect("a symmetry");
    let second = s.add_d3(AppPtr::from_addr(12), g[0], g[3], g[4]).expect("a symmetry");
    s.fix(g[2]);
    s.fix(g[4]);
    let stars = [first, second].map(|d| {
        s.prepare_symmetric_for_resolve(d, true);
        s.d_nodes[d].star.expect("the star")
    });
    (s, g, stars)
}

/// The walk of the star partners in `star_set_resolvable` (0x921840): the point 1 has two ladder bonds, thus no end.
/// The walk goes to the partners of the active stars, and a partner with one ladder bond is the end.
#[test]
fn the_walk_of_the_star_partners_finds_the_end_of_the_chain() {
    let (mut s, g, stars) = two_star_system();
    let (along, kind) = s.ladder_types(g[0]);
    let end = s.end_of_chain(g[0], along, kind);
    assert!(end == Some(g[1]) || end == Some(g[3]), "an end is a partner: {end:?}");
    // A passive bond of a star d node makes the star not active: its partner is not in the walk.
    let d = s.star_d_nodes(stars[1])[2];
    let h = s.d_nodes[d].bonds[0];
    s.passify_bond(h);
    assert_eq!(s.end_of_chain(g[0], along, kind), Some(g[1]));
    let d = s.star_d_nodes(stars[0])[2];
    let h = s.d_nodes[d].bonds[0];
    s.passify_bond(h);
    assert_eq!(s.end_of_chain(g[0], along, kind), None, "no active star");
}

/// The circles 1 (radius 1.0) and 2 (radius 1.5) symmetric about the fixed x axis 3, a DISTANCE between them, and the
/// radius node with the value `radius` on the circle 1. The result is the system, the three g nodes, and the pair of
/// the constructor `make_symmetric_pair` (0xae4c80) with the bonds of the circle 2.
fn circle_pair(radius: f64) -> (System<TestApp>, Vec<Id<GNode>>, Id<GNode>) {
    let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
    s.app.shapes.insert(1, Shape::Circle([0.0, 2.0], 1.0));
    s.app.shapes.insert(2, Shape::Circle([0.0, -2.0], 1.5));
    s.app.shapes.insert(3, Shape::Line([0.0, 0.0], [1.0, 0.0]));
    s.app.dimensions.insert(10, (DType::Distance, 4.0));
    s.app.dimensions.insert(11, (DType::Symmetric, 0.0));
    s.app.dimensions.insert(12, (DType::Radius, radius));
    let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
    s.add_d(AppPtr::from_addr(10), g[0], g[1]).expect("a distance");
    let symmetric = s
        .add_d3(AppPtr::from_addr(11), g[0], g[1], g[2])
        .expect("two circles and an axis");
    s.add_r(AppPtr::from_addr(12), g[0]).expect("a radius");
    s.fix(g[2]);
    s.prepare_symmetric_for_resolve(symmetric, true);
    let p = s.partition_of_d(symmetric);
    let star = s.d_nodes[symmetric].star.expect("the star");
    let (stack, _) = s.get_symmetric_pair_bonds(g[1], true, true);
    let pair = s.make_symmetric_pair(p, &stack, star);
    (s, g, pair)
}

/// The radius of a circle in the present state.
fn radius_of(s: &System<TestApp>, g: Id<GNode>) -> f64 {
    s.bond_geometry(g).radius(&s.bond_globals().view)
}

/// `DCM2_symmetric_pair::apply_internal` (0xae32a0): the radius node of the circle 1 goes into the two circles, the
/// circle 1 first (`then_offset_1` with the difference to the radius in the present view).
#[test]
fn the_internal_radius_of_a_pair_goes_into_the_two_circles() {
    let (mut s, g, pair) = circle_pair(2.0);
    s.globals.apply_state = ApplyState(1);
    assert_eq!(s.pair_apply_internal(pair), TStatus::Exact);
    assert_eq!([radius_of(&s, g[0]), radius_of(&s, g[1])], [2.0, 2.0]);
}

/// The radius 0.0 is not valid without option 10050 (`DCM2_g_misc::valid_radius`, 0x5d5a20, asks
/// `allow_zero_radius`): the result is 0 and no circle changes.
#[test]
fn a_radius_that_is_not_valid_gives_0_and_changes_no_circle() {
    let (mut s, g, pair) = circle_pair(0.0);
    let _ = s
        .globals
        .options
        .set_key(crate::options::keys::ALLOW_ZERO_RADIUS, 0, || false);
    s.globals.apply_state = ApplyState(1);
    assert_eq!(s.pair_apply_internal(pair), TStatus::Failed);
    assert_eq!([radius_of(&s, g[0]), radius_of(&s, g[1])], [1.0, 1.5]);
}
