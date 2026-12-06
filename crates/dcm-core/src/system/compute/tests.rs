//! The tests of the walk and of the node compute with hand-made plans.
//!
//! Each test makes the nodes with `add_g` and `add_d`, then writes the state that the plan stage leaves: the
//! fixed state, the status `RESOLVED`, the roots of the bonds (from the root driver), the root of the node, and
//! `resolved_list` in the order of the resolve. Then the walk runs in the apply-transforms state 4. The expected
//! values come from the records of the original (`cargo run -p dcm-oracle --example play`).

use d3u::geom::Vec2;
use dcm_types::AppPtr;
use dcm_types::enums::DType;

use super::*;
use crate::model::geometry::GeometryValue;
use crate::model::list::move_to_list;
use crate::model::view::{ApplyState, TransformSlots};
use crate::options::keys;
use crate::system::nodes::{DNode, FixedState};
use crate::system::test_app::{Shape, TestApp};

/// A system with the resolutions of `DCM_dimension_system1`, the state 4, and the root writes on.
fn system() -> System<TestApp> {
    let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
    s.globals.apply_state = ApplyState(4);
    s.globals.root_writes = true;
    s
}

/// Add a geometry node with its cached value.
fn add(s: &mut System<TestApp>, app: usize, shape: Shape) -> Id<GNode> {
    s.app.shapes.insert(app, shape);
    let g = s.add_g(AppPtr::from_addr(app)).expect("add_g gives a node");
    s.geometry_mut(g).cached = Some(match shape {
        Shape::Point(p) => GeometryValue::Point {
            position: Vec2::new(p[0], p[1]),
        },
        Shape::Line(p, d) => GeometryValue::Line {
            point: Vec2::new(p[0], p[1]),
            direction: Vec2::new(d[0], d[1]),
        },
        Shape::Circle(c, r) => GeometryValue::Circle {
            centre: Vec2::new(c[0], c[1]),
            radius: r,
        },
        Shape::Ellipse(..) | Shape::Set(_) | Shape::Size(_) => {
            unreachable!("the compute tests add no ellipse, no set, and no size")
        }
    });
    s.g_nodes[g].s_status.copy_from_slice(&[RESOLVED; 3]);
    g
}

/// Add a d node of one row between two nodes.
fn constrain(s: &mut System<TestApp>, app: usize, g1: Id<GNode>, g2: Id<GNode>, kind: DType, v: f64) -> Id<DNode> {
    s.app.dimensions.insert(app, (kind, v));
    let d = s.add_d(AppPtr::from_addr(app), g1, g2).expect("add_d gives a node");
    s.d_nodes[d].rows = 1;
    d
}

/// Fix a node as the plan sees it: the fixed state 0 and the status `FIXED`.
fn fix(s: &mut System<TestApp>, g: Id<GNode>) {
    s.g_nodes[g].fixed = FixedState::FIXED;
    s.g_nodes[g].s_status = [FIXED; 3];
}

/// Write the roots of the supports of a free node, as the resolve does: the root driver on the loaded bonds,
/// then the copies of the dimension data go back to the d nodes. The root of the driver is the root of the node.
fn resolve_roots(s: &mut System<TestApp>, g: Id<GNode>) {
    let supports = s.support_h_nodes(g);
    let bonds: Vec<BondData> = supports.iter().map(|&h| s.load_into_bond(h, true).0).collect();
    let mut solver = GeometrySolver::new(bonds);
    solver.geometry = SolverGeometry::Moving;
    let root = solver.root();
    let dimensions: Vec<_> = solver.bonds.iter().map(|b| b.dimension).collect();
    for (&h, dimension) in supports.iter().zip(dimensions) {
        s.store_bond_roots(h, dimension);
    }
    s.g_nodes[g].root_number = root;
}

/// Put the nodes into `resolved_list` in the order of the resolve: each node goes to the head.
fn plan(s: &mut System<TestApp>, resolve_order: &[Id<GNode>]) -> Id<Partition> {
    let p = s.main;
    let list = s.partitions[p].resolved;
    for &g in resolve_order {
        move_to_list(&mut s.g_nodes, &mut s.g_lists, g, Some(list), None);
    }
    s.app.take_log();
    p
}

/// The bits of the matrix of the `transform` callback of slot 0.
fn matrix_bits(s: &System<TestApp>, g: Id<GNode>) -> [u64; 9] {
    let r = &s.globals.resolutions;
    let (m, ..) = s.geometry(g).slots.slots[0].output(r.angular, r.linear);
    let mut bits = [0; 9];
    for (i, v) in m.iter().flatten().enumerate() {
        bits[i] = v.to_bits();
    }
    bits
}

/// The bits of a rigid matrix with the rotation (c, s) and the translation (tx, ty).
fn rigid_bits(c: u64, s: u64, tx: u64, ty: u64) -> [u64; 9] {
    let one = 1.0_f64.to_bits();
    [c, s, tx, s ^ (1 << 63), c, ty, 0, 0, one]
}

#[test]
fn two_points_move_the_free_point_to_6_8() {
    let mut s = system();
    let a = add(&mut s, 1, Shape::Point([0.0, 0.0]));
    let b = add(&mut s, 2, Shape::Point([3.0, 4.0]));
    constrain(&mut s, 3, a, b, DType::Distance, 10.0);
    fix(&mut s, a);
    resolve_roots(&mut s, b);
    let p = plan(&mut s, &[a, b]);
    assert!(s.reset_for_compute(p, false));
    assert!(s.compute_resolved(p, false, false, false));
    // The record of `two_points`: [1, 0, 3, −0.0, 1, 4, 0, 0, 1].
    let (three, four) = (3.0_f64.to_bits(), 4.0_f64.to_bits());
    assert_eq!(matrix_bits(&s, b), rigid_bits(1.0_f64.to_bits(), 0, three, four));
    assert_eq!(s.t_status(b), TStatus::Exact);
    assert_eq!(s.s_status(b), UNDER_DEF);
    // The fixed node does not move. `reset_for_compute` gives it `RESOLVED`, and the compute of a fixed node does
    // not call `restore_graph`. The status pass writes its last status.
    assert_eq!(s.geometry(a).slots.slots[0], Transform2d::IDENTITY);
    assert_eq!(s.s_status(a), RESOLVED);
    assert!(s.partitions[p].compute_complete);
    assert!(s.partitions[p].walked);
    assert!(s.app.take_log().is_empty());
}

#[test]
fn a_point_with_two_distances_to_two_fixed_points() {
    let mut s = system();
    let a = add(&mut s, 1, Shape::Point([0.0, 0.0]));
    let b = add(&mut s, 2, Shape::Point([4.0, 0.0]));
    let c = add(&mut s, 3, Shape::Point([1.8, 1.2]));
    constrain(&mut s, 10, c, a, DType::Distance, 2.5);
    constrain(&mut s, 11, c, b, DType::Distance, 2.5);
    fix(&mut s, a);
    fix(&mut s, b);
    resolve_roots(&mut s, c);
    let p = plan(&mut s, &[a, b, c]);
    assert!(s.compute_resolved(p, false, false, false));
    // The record of `r5_point_two_distances`: the point goes from (1.8, 1.2) to (2.0, 1.5).
    let expected = rigid_bits(1.0_f64.to_bits(), 0, 0x3fc9_9999_9999_9998, 0x3fd3_3333_3333_3334);
    assert_eq!(matrix_bits(&s, c), expected);
    assert_eq!(s.t_status(c), TStatus::Exact);
}

#[test]
fn a_line_with_an_angle_to_a_fixed_line() {
    let mut s = system();
    let l1 = add(&mut s, 1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
    let l2 = add(&mut s, 2, Shape::Line([1.0, 1.0], [0.8, 0.6]));
    constrain(&mut s, 10, l1, l2, DType::Angle, 0.5);
    fix(&mut s, l1);
    resolve_roots(&mut s, l2);
    let p = plan(&mut s, &[l1, l2]);
    assert!(s.compute_resolved(p, false, false, false));
    // The rotation of line 2 in the record of `o4_angle_lines` (a node with one more bond to a point that moved,
    // thus a different centre): c = 0.9897213726748201 and the matrix entry s = 0.14300910625086102.
    let m = matrix_bits(&s, l2);
    assert_eq!(m[0], 0x3fef_abcc_27f9_4c6f);
    assert_eq!(m[1], 0x3fc2_4e1f_5530_566b);
    // The centre of the rotation is the intersection (−0.3333…, 0) of the two lines, thus that point stays.
    let t = s.geometry(l2).slots.slots[0];
    let centre = t.apply(Vec2::new(-1.0 / 3.0, 0.0));
    assert!((centre.x + 1.0 / 3.0).abs() < 1.0e-12 && centre.y.abs() < 1.0e-12);
    assert_eq!(s.t_status(l2), TStatus::Exact);
}

#[test]
fn a_point_on_a_fixed_line() {
    let mut s = system();
    let l = add(&mut s, 1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
    let q = add(&mut s, 2, Shape::Point([5.0, 0.5]));
    constrain(&mut s, 10, q, l, DType::Coincident, 0.0);
    fix(&mut s, l);
    resolve_roots(&mut s, q);
    let p = plan(&mut s, &[l, q]);
    assert!(s.compute_resolved(p, false, false, false));
    // `DCM2_t_p_l` with v = 0: the translation (0, −0.5) puts the point on the line.
    let (zero, half) = (0.0_f64.to_bits(), (-0.5_f64).to_bits());
    assert_eq!(matrix_bits(&s, q), rigid_bits(1.0_f64.to_bits(), 0, zero, half));
    assert_eq!(s.t_status(q), TStatus::Exact);
}

#[test]
fn a_point_at_a_distance_from_a_fixed_line_with_one_more_bond() {
    // The first node of the record `o4_point_line_distance`: point 2 at (2, 3), the line on the x axis, and the
    // distance 4. The bond to point 3 is not a support: the count +16 is 1, and the support is at the head.
    let mut s = system();
    let l = add(&mut s, 1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
    let q2 = add(&mut s, 2, Shape::Point([2.0, 3.0]));
    let q3 = add(&mut s, 3, Shape::Point([5.0, 0.5]));
    constrain(&mut s, 12, q2, q3, DType::Distance, 6.0);
    let d10 = constrain(&mut s, 10, q2, l, DType::Distance, 4.0);
    fix(&mut s, l);
    s.g_nodes[q2].bond_counts.0[0] = 1;
    let supports = s.support_h_nodes(q2);
    assert_eq!(supports.len(), 1);
    assert_eq!(
        s.bonds[supports[0]].d_node, d10,
        "the support is the head of the bond list"
    );
    resolve_roots(&mut s, q2);
    let p = plan(&mut s, &[l, q2]);
    assert!(s.reset_for_compute(p, false));
    assert!(s.compute_resolved(p, false, false, false));
    // The record: [1, 0, 0, −0.0, 1, 1, 0, 0, 1]. The wrong side gives the translation (0, −7).
    let (zero, one) = (0.0_f64.to_bits(), 1.0_f64.to_bits());
    assert_eq!(matrix_bits(&s, q2), rigid_bits(one, 0, zero, one));
}

#[test]
fn a_line_with_an_angle_and_a_distance_to_two_fixed_partners() {
    // The record `r5_line_angle_distance`: line 3 at (1, 0.5) with an angle 0.5 to the fixed line 1 and the
    // distance 1 to the fixed point 2 at (0, 3).
    let mut s = system();
    let l1 = add(&mut s, 1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
    let q2 = add(&mut s, 2, Shape::Point([0.0, 3.0]));
    let direction = f64::from_bits(0x3fdb_e59e_ba3a_165b);
    let l3 = add(&mut s, 3, Shape::Line([1.0, 0.5], [0.9, direction]));
    constrain(&mut s, 10, l1, l3, DType::Angle, 0.5);
    constrain(&mut s, 11, l3, q2, DType::Distance, 1.0);
    fix(&mut s, l1);
    fix(&mut s, q2);
    resolve_roots(&mut s, l3);
    let p = plan(&mut s, &[l1, q2, l3]);
    assert!(s.reset_for_compute(p, false));
    assert!(s.compute_resolved(p, false, false, false));
    let expected = rigid_bits(
        0x3fef_f62d_a045_3e9b,
        0xbfa9_1072_bb10_7db0,
        0xbfe5_2a2b_c68e_b395,
        0x3ff7_bacb_b17c_e106,
    );
    assert_eq!(matrix_bits(&s, l3), expected);
    assert_eq!(s.t_status(l3), TStatus::Exact);
}

#[test]
fn the_abort_tests_of_the_walk() {
    let mut s = system();
    let a = add(&mut s, 1, Shape::Point([0.0, 0.0]));
    let b = add(&mut s, 2, Shape::Point([3.0, 4.0]));
    constrain(&mut s, 3, a, b, DType::Distance, 10.0);
    fix(&mut s, a);
    resolve_roots(&mut s, b);
    let p = plan(&mut s, &[a, b]);
    s.ds_app = AppPtr::from_addr(77);
    s.globals.options.set_key(keys::CALL_ABORT, 1, || false);
    assert!(s.compute_resolved(p, false, false, false));
    // Two nodes: one test before each node, one after each success, and one at the end.
    assert_eq!(s.app.take_log().len(), 5);
    // An abort before the first node stops the walk. +2721 is set also then.
    s.partitions[p].walked = false;
    s.app.abort_answer = true;
    assert!(!s.compute_resolved(p, false, false, false));
    assert!(s.partitions[p].walked);
    assert_eq!(s.app.take_log().len(), 1);
}

#[test]
fn an_empty_plan_gives_true_with_no_abort_test() {
    let mut s = system();
    s.globals.options.set_key(keys::CALL_ABORT, 1, || false);
    let p = s.main;
    assert!(s.compute_resolved(p, false, false, false));
    assert!(s.partitions[p].compute_complete);
    // The constructor writes +2721 = 1, and an empty plan does not change it.
    assert!(s.partitions[p].walked);
    s.partitions[p].walked = false;
    assert!(s.compute_resolved(p, false, false, false));
    assert!(!s.partitions[p].walked);
    assert!(s.app.take_log().is_empty());
}

#[test]
fn the_gates_of_the_last_chance_give_false() {
    let mut s = system();
    let a = add(&mut s, 1, Shape::Point([0.0, 0.0]));
    let p = s.main;
    let (normal, jiggled) = ([true, false, false], [false, false, false]);
    // The gate +2721.
    s.partitions[p].walked = false;
    assert!(!s.try_last_chance(p, a, normal));
    s.partitions[p].walked = true;
    // The last commands 8 and 9.
    s.partitions[p].last_command = 8;
    assert!(!s.try_last_chance(p, a, jiggled));
    s.partitions[p].last_command = 1;
    // Option 10070 off stops only the normal pass. Option 10030 off stops the two passes.
    s.globals.options.set_key(10070, 0, || false);
    assert!(!s.try_last_chance(p, a, normal));
    s.globals.options.set_key(keys::SOLVE_NON_ALGEBRAIC, 0, || false);
    assert!(!s.try_last_chance(p, a, jiggled));
    // A drag reads option 10080 and not option 10070.
    s.globals.options.set_key(keys::SOLVE_NON_ALGEBRAIC, 1, || false);
    s.globals.options.set_key(10080, 0, || false);
    s.partitions[p].last_command = 3;
    assert!(!s.try_last_chance(p, a, jiggled));
    // No gate cleared +2721.
    assert!(s.partitions[p].walked);
}

#[test]
fn a_last_chance_that_wont_solve_clears_the_byte_and_gives_false() {
    // A lone point: `wont_solve` gives `true` for one point, thus `execute` gives the code 3 (measured on
    // o4_not_consistent).
    let mut s = system();
    let a = add(&mut s, 1, Shape::Point([0.0, 0.0]));
    let p = s.main;
    s.partitions[p].last_command = 1;
    s.app.take_log();
    assert!(!s.try_last_chance(p, a, [false, false, false]));
    assert!(!s.partitions[p].walked);
    assert!(s.app.take_log().is_empty());
}

#[test]
fn a_last_chance_on_a_lone_line_wont_solve() {
    // The two extensions of a line (geometry slots 108 and 109) are null, thus `wont_solve` gives `true`.
    let mut s = system();
    let a = add(&mut s, 1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
    let p = s.main;
    s.partitions[p].last_command = 1;
    assert!(!s.try_last_chance(p, a, [false, false, false]));
    assert!(s.app.take_log().iter().all(|line| !line.contains("abort")));
}

#[test]
fn the_half_spaces_of_two_lines_follow_the_table_of_the_notes() {
    let (a, l) = (1.0e-11, 1.0e-8);
    // The test vector of notes section 102.5: d1 = d2 = (1, 0), w = (0, 1). dot = 1 and c = 1 give (RIGHT, LEFT).
    assert_eq!(line_distance_half_spaces(1.0, 1.0, a, l, [0, 0]), [2, 1]);
    assert_eq!(line_distance_half_spaces(-1.0, -1.0, a, l, [0, 0]), [2, 2]);
    assert_eq!(line_distance_half_spaces(-1.0, 1.0, a, l, [0, 0]), [1, 1]);
    assert_eq!(line_distance_half_spaces(1.0, -1.0, a, l, [0, 0]), [1, 2]);
    // A dot product that is less than A counts as 1.0, and a cross product that is less than L counts as 1.0.
    assert_eq!(line_distance_half_spaces(1.0e-12, -1.0, a, l, [0, 0]), [1, 2]);
    assert_eq!(line_distance_half_spaces(-1.0, 1.0e-9, a, l, [0, 0]), [1, 1]);
}

/// The first bond of the bond list of a node.
fn first_bond(s: &System<TestApp>, g: Id<GNode>) -> Id<Bond> {
    nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[g].bonds)[0]
}

/// A translation transform.
fn shift(x: f64, y: f64) -> Transform2d {
    let mut t = Transform2d::IDENTITY;
    t.set_translation(Vec2::new(x, y));
    t
}

#[test]
fn the_projection_onto_a_line_gives_the_foot_point() {
    let line = BondGeometry::new(
        GeometryKind::LINE,
        GeometryValue::Line {
            point: Vec2::new(0.0, 2.0),
            direction: Vec2::new(1.0, 0.0),
        },
    );
    let ctx = system().bond_globals().view;
    // n = (0, −1), (p − b)·n = −3, and p − (−3)·n = (3, 2).
    assert_eq!(
        ln_projected_point(Vec2::new(3.0, 5.0), &line, &ctx),
        Vec2::new(3.0, 2.0)
    );
}

#[test]
fn the_propagation_transform_of_a_partner_that_moved() {
    let mut s = system();
    let a = add(&mut s, 1, Shape::Point([0.0, 0.0]));
    let b = add(&mut s, 2, Shape::Point([3.0, 4.0]));
    constrain(&mut s, 3, a, b, DType::Distance, 5.0);
    let h = first_bond(&s, b);
    // The constructor sets bit 0 of +372, and with that bit the transform is a copy of the slot of the partner.
    // The composition of the state 4 needs the bit clear.
    s.geometry_mut(b).flags_372 = 0;
    let mut p = Transform2d::IDENTITY;
    assert!(
        !s.support_propagation_transform(h, &mut p, 1),
        "a partner that did not move"
    );
    // In the state 4 the transform is slot 0 ∘ (slot 1 ∘ identity) of the partner. The offsets become 0.
    let mut moved = shift(1.0, 2.0);
    moved.offset_1 = 0.5;
    s.geometry_mut(a).slots.slots[0] = moved;
    let mut p = Transform2d::IDENTITY;
    assert!(s.support_propagation_transform(h, &mut p, 1));
    assert_eq!(p, shift(1.0, 2.0));
    // The copy of the rigid concatenation (+344) of the node is the start of the composition.
    s.geometry_mut(b).slots.rigid_copy = Some(shift(0.0, 1.0));
    let mut p = Transform2d::IDENTITY;
    assert!(s.support_propagation_transform(h, &mut p, 1));
    assert_eq!(p, shift(1.0, 3.0));
    // In the state 0 the transform is a copy of slot 0, and an angle gives no transform.
    s.globals.apply_state = ApplyState(0);
    let mut p = Transform2d::IDENTITY;
    assert!(s.support_propagation_transform(h, &mut p, 1));
    assert_eq!(p, shift(1.0, 2.0));
    let d = s.bonds[h].d_node;
    s.d_nodes[d].kind = ConstraintKind(1);
    let mut p = Transform2d::IDENTITY;
    assert!(!s.support_propagation_transform(h, &mut p, 1));
    assert_eq!(p, Transform2d::IDENTITY);
}

#[test]
fn two_partners_that_moved_give_the_average() {
    let mut s = system();
    let a = add(&mut s, 1, Shape::Point([0.0, 0.0]));
    let b = add(&mut s, 2, Shape::Point([4.0, 0.0]));
    let c = add(&mut s, 3, Shape::Point([2.0, 2.0]));
    constrain(&mut s, 4, c, a, DType::Distance, 3.0);
    constrain(&mut s, 5, c, b, DType::Distance, 3.0);
    let bonds = nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[c].bonds);
    let (h1, h2) = (bonds[0], bonds[1]);
    let mut p = Transform2d::IDENTITY;
    s.set_propagation_transform(&mut p, h1, h2);
    assert_eq!(p, Transform2d::IDENTITY, "no partner moved");
    let (q1, q2) = (s.partner(h1), s.partner(h2));
    s.geometry_mut(q1).slots.slots[0] = shift(2.0, 0.0);
    s.set_propagation_transform(&mut p, h1, h2);
    assert_eq!(p, shift(2.0, 0.0), "one partner moved");
    s.geometry_mut(q2).slots.slots[0] = shift(0.0, 2.0);
    let mut p = Transform2d::IDENTITY;
    s.set_propagation_transform(&mut p, h1, h2);
    assert_eq!(p, shift(1.0, 1.0), "the average of (2, 0) and (0, 2)");
}

#[test]
fn two_perpendicular_line_partners_give_the_transform_of_the_first() {
    let mut s = system();
    let a = add(&mut s, 1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
    let b = add(&mut s, 2, Shape::Line([0.0, 0.0], [0.0, 1.0]));
    let c = add(&mut s, 3, Shape::Point([1.0, 1.0]));
    constrain(&mut s, 4, c, a, DType::Coincident, 0.0);
    constrain(&mut s, 5, c, b, DType::Coincident, 0.0);
    let bonds = nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[c].bonds);
    let (h1, h2) = (bonds[0], bonds[1]);
    let (q1, q2) = (s.partner(h1), s.partner(h2));
    s.geometry_mut(q2).slots.slots[0] = shift(2.0, 0.0);
    // With no parallel classes, only the second partner moved.
    assert!(!s.perpendicular(q1, q2));
    let mut p = Transform2d::IDENTITY;
    s.set_propagation_transform(&mut p, h1, h2);
    assert_eq!(p, shift(2.0, 0.0));
    // The classes c and −c make the lines perpendicular. Then the transform of the first partner wins.
    s.g_nodes[q1].classes[0] = 3;
    s.g_nodes[q2].classes[0] = -3;
    assert!(s.perpendicular(q1, q2) && s.perpendicular(q2, q1));
    let mut p = shift(5.0, 5.0);
    s.set_propagation_transform(&mut p, h1, h2);
    assert_eq!(p.translation(), Vec2::ZERO);
    // The class 0 of the first node gives `false`, also if the sum is 0.
    s.g_nodes[q1].classes[0] = 0;
    s.g_nodes[q2].classes[0] = 0;
    assert!(!s.perpendicular(q1, q2));
}

#[test]
fn a_line_that_turns_around_the_projection_moves_a_coincident_point_along_it() {
    let mut s = system();
    let l = add(&mut s, 1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
    let q = add(&mut s, 2, Shape::Point([3.0, 0.0]));
    constrain(&mut s, 3, q, l, DType::Coincident, 0.0);
    s.g_nodes[q].bond_counts.0[0] = 1;
    // The jiggled state 5 reads slot 2 ∘ slot 1. The line turns by π/2 around (3, 0), thus the projection of the
    // point does not move.
    s.globals.apply_state = ApplyState(5);
    let mut turn = Transform2d::IDENTITY;
    turn.then_rotate(Vec2::new(3.0, 0.0), 1.0, 0.0);
    s.geometry_mut(l).slots.slots[2] = turn;
    let h = first_bond(&s, q);
    let mut p = Transform2d::IDENTITY;
    assert!(s.support_propagation_transform(h, &mut p, 1));
    // The line direction is (0, −1): the point moves by (10·L)·(0, −1) along the line.
    let step = 10.0 * s.globals.resolutions.linear;
    assert_eq!((p.c, p.s, p.tx), (turn.c, turn.s, (0.0 * step) + turn.tx));
    assert_eq!(p.ty.to_bits(), ((-step) + turn.ty).to_bits());
    // In the state 4 the correction does not run.
    s.globals.apply_state = ApplyState(4);
    s.geometry_mut(l).slots.slots[0] = turn;
    let mut p = Transform2d::IDENTITY;
    assert!(s.support_propagation_transform(h, &mut p, 1));
    assert_eq!(p, turn);
}

#[test]
fn the_supports_are_the_counted_bonds_with_rows() {
    let mut s = system();
    let a = add(&mut s, 1, Shape::Point([0.0, 0.0]));
    let b = add(&mut s, 2, Shape::Point([3.0, 4.0]));
    constrain(&mut s, 3, a, b, DType::Distance, 10.0);
    assert_eq!(s.support_h_nodes(b).len(), 1);
    // With no rows, the supports are empty.
    let d = s.bonds[s.support_h_nodes(b)[0]].d_node;
    s.d_nodes[d].rows = 0;
    assert!(s.support_h_nodes(b).is_empty());
}

/// A free circle with a CONCENTRIC bond to a fixed point and a DISTANCE bond to a second fixed point. The circle has
/// no radius, thus it is a variable circle. The result is the circle and its two bonds.
fn variable_circle(concentric_rows: i32) -> (System<TestApp>, Id<GNode>, Id<Bond>, Id<Bond>) {
    let mut s = system();
    let a = add(&mut s, 1, Shape::Point([0.0, 0.0]));
    let b = add(&mut s, 2, Shape::Point([5.0, 0.0]));
    let c = add(&mut s, 3, Shape::Circle([1.0, 1.0], 2.0));
    fix(&mut s, a);
    fix(&mut s, b);
    let d1 = constrain(&mut s, 10, c, a, DType::Concentric, 0.0);
    s.d_nodes[d1].rows = concentric_rows;
    constrain(&mut s, 11, c, b, DType::Distance, 1.0);
    s.g_nodes[c].bond_counts.0[0] = 2;
    let bonds = s.active_bonds(c);
    (s, c, bonds[0], bonds[1])
}

#[test]
fn a_variable_circle_with_all_its_freedoms_in_two_bonds_has_the_root_0() {
    let (mut s, c, h1, h2) = variable_circle(2);
    assert!(s.a_variable_circle(c));
    assert_eq!(s.g_g_g_root(h1, h2), 0);
}

#[test]
fn a_variable_circle_with_two_rows_and_two_bonds_to_the_centre_has_the_rigid_root() {
    // The circle has no identity class, thus the two bonds hold the centre (+129): the row 4704, which goes to
    // `root_from_two_rigid` (0x58cc10). The value −1 is from the port, not measured.
    let (mut s, _, h1, h2) = variable_circle(1);
    assert_eq!(s.g_g_g_root(h1, h2), -1);
}

#[test]
fn a_variable_circle_tangent_to_a_line_and_through_a_point_has_the_root_1() {
    let (mut s, c, h1, h2) = tangent_circle();
    assert!(s.a_variable_circle(c));
    assert_eq!(s.variable_circle_set_g_g_root(c, h1, h2), 1);
    assert_eq!(s.g_g_g_root(h1, h2), 1);
    // The original has the roots 79 and 70 at +44 before each of the six computes: the root keeps them.
    let roots = |h: Id<Bond>| s.d_nodes[s.bonds[h].d_node].circle_roots;
    assert_eq!((roots(h1), roots(h2)), ([79, 79], [70, 70]));
}

#[test]
fn the_compute_of_a_variable_circle_tangent_to_a_line_goes_to_the_solver() {
    let (mut s, c, h1, h2) = tangent_circle();
    let mut t = Transform2d::IDENTITY;
    assert_eq!(
        s.variable_circle_set_g_g_compute(c, h1, h2, 1, true, &mut t),
        TStatus::Exact
    );
    // `DCM2_t_c_pl` keeps the radius 0.6 and moves the centre to (0.3 + √0.32, 0.6): tangent to y = 0 and through
    // the point (0.3, 0.8).
    let centre = t.apply(Vec2::new(2.4, 0.6));
    assert_eq!(t.offset_1, 0.0);
    assert!((centre.x - (0.3 + d3u::maths::sqrt(0.32))).abs() < 1e-15, "{centre:?}");
    assert!((centre.y - 0.6).abs() < 1e-15, "{centre:?}");
}

/// The variable circle of `x2_comsol_circles` (measured with gdb at 0x9470c0): the circle (2.4, 0.6) with the radius
/// 0.6, the fixed line y = 0 with the base (−0.5, 0), and the fixed point (0.3, 0.8). The TANGENT has the root 79, and
/// the COINCIDENT 70. The result is the system, the circle, the bond of the TANGENT, and the bond of the COINCIDENT.
fn tangent_circle() -> (System<TestApp>, Id<GNode>, Id<Bond>, Id<Bond>) {
    let mut s = system();
    let l = add(&mut s, 1, Shape::Line([-0.5, 0.0], [1.0, 0.0]));
    let p = add(&mut s, 2, Shape::Point([0.3, 0.8]));
    let c = add(&mut s, 3, Shape::Circle([2.4, 0.6], 0.6));
    fix(&mut s, l);
    fix(&mut s, p);
    // The circle is the second end, thus the order byte (+40) of the two bonds is clear, as in the scenario.
    let tangent = constrain(&mut s, 10, l, c, DType::Tangent, 0.0);
    s.d_nodes[tangent].circle_roots = [79, 79];
    let coincident = constrain(&mut s, 11, p, c, DType::Coincident, 0.0);
    s.d_nodes[coincident].circle_roots = [70, 70];
    s.g_nodes[c].bond_counts.0[0] = 2;
    // The circle is in its own identity class, thus `to_circle_centre` decides +129.
    s.g_nodes[c].identity_class = 1;
    let bonds = s.active_bonds(c);
    let of = |d: Id<DNode>| {
        *bonds
            .iter()
            .find(|&&h| s.bonds[h].d_node == d)
            .expect("a bond of the d node")
    };
    let (h1, h2) = (of(tangent), of(coincident));
    (s, c, h1, h2)
}

/// The ty of the move of the point 3 in the measured compute of `c8_radius_drag` (state 4).
const POINT_3_TY: u64 = 0xBFB9_9999_9999_99A0;

/// The variable circle of `c8_radius_drag` in the state 4: the fixed point 1 at (0, 0), the circle 2 at (0.05, 0)
/// with the radius 2.4, and the fixed point 3 at (1.5, 2.1), which slot 0 moves to (1.5, 2). A CONCENTRIC of two rows
/// to the point 1 and a COINCIDENT with the root 1 to the point 3 hold the three freedoms. The result is the circle
/// and its two bonds.
fn radius_drag_circle() -> (System<TestApp>, Id<GNode>, Id<Bond>, Id<Bond>) {
    let mut s = system();
    let centre = add(&mut s, 1, Shape::Point([0.0, 0.0]));
    let c = add(&mut s, 2, Shape::Circle([0.05, 0.0], 2.4));
    let q = add(&mut s, 3, Shape::Point([1.5, 2.1]));
    fix(&mut s, centre);
    fix(&mut s, q);
    s.geometry_mut(q).slots.slots[0].set_translation(Vec2::new(0.0, f64::from_bits(POINT_3_TY)));
    let concentric = constrain(&mut s, 10, centre, c, DType::Concentric, 0.0);
    s.d_nodes[concentric].rows = 2;
    let coincident = constrain(&mut s, 11, q, c, DType::Coincident, 0.0);
    s.d_nodes[coincident].circle_roots = [1, 1];
    s.g_nodes[c].bond_counts.0[0] = 2;
    let bonds = s.active_bonds(c);
    (s, c, bonds[0], bonds[1])
}

#[test]
fn a_variable_circle_with_all_its_freedoms_moves_to_its_centre_and_its_point() {
    let (mut s, c, h1, h2) = radius_drag_circle();
    assert!(s.a_variable_circle(c));
    let b = !s.a_variable_circle(c);
    // The two orders of the bonds give the same compute: the CONCENTRIC bond selects the centre.
    for (first, second) in [(h1, h2), (h2, h1)] {
        s.geometry_mut(c).slots = TransformSlots::default();
        assert_eq!(s.g_g_g_compute(first, second, true, b), TStatus::Exact);
        // Slot 0 of the measured circle: the propagation average (0, ty), then T with the radius 2.5 − 2.4 and the
        // translation (−0.05, −ty).
        let slot = s.geometry(c).slots.slots[0];
        assert_eq!(slot.offset_1.to_bits(), 0x3FB9_9999_9999_99A0);
        assert_eq!(slot.tx.to_bits(), 0xBFA9_9999_9999_999A);
        assert_eq!(slot.ty.to_bits(), 0);
        let view = s.bond_globals().view;
        assert_eq!(s.bond_geometry(c).value(&view), Vec2::ZERO);
        assert_eq!(s.bond_geometry(c).radius(&view), 2.5);
    }
}

#[test]
fn a_variable_circle_with_two_bonds_to_the_centre_fails() {
    // Two CONCENTRIC bonds are each to the centre: neither bond gives the radius.
    let (mut s, c, h1, h2) = radius_drag_circle();
    for h in [h1, h2] {
        let d = s.bonds[h].d_node;
        s.d_nodes[d].kind = ConstraintKind::CONCENTRIC;
    }
    let b = !s.a_variable_circle(c);
    assert_eq!(s.g_g_g_compute(h1, h2, false, b), TStatus::Failed);
}

#[test]
fn a_variable_circle_with_a_failed_measure_and_no_ambiguous_root_fails() {
    // The root 8 of the COINCIDENT has the signs (1, −1, 1). It gives the radius −2.5, which `valid_radius` refuses.
    // The root has no bit 0x40, thus no component is ambiguous: no flip occurs, and the flags of the dimension data do
    // not change.
    let (mut s, c, h1, h2) = radius_drag_circle();
    let coincident = [h1, h2]
        .map(|h| s.bonds[h].d_node)
        .into_iter()
        .find(|&d| s.d_nodes[d].kind == ConstraintKind::COINCIDENT)
        .expect("the circle has a COINCIDENT bond");
    s.d_nodes[coincident].circle_roots = [8, 8];
    let flags = s.d_nodes[coincident].data.flags;
    let b = !s.a_variable_circle(c);
    assert_eq!(s.g_g_g_compute(h1, h2, false, b), TStatus::Failed);
    assert_eq!(s.d_nodes[coincident].data.flags, flags);
    assert_eq!(s.d_nodes[coincident].circle_roots, [8, 8]);
}

#[test]
fn the_compute_of_a_variable_circle_with_two_bonds_to_the_centre_is_rigid() {
    // The circle has no identity class, thus the two bonds hold the centre (+129): the compute is
    // `DCM2_rigid_set_g_g_compute(h1, h2, root, prop, false, T)`.
    let (mut s, c, h1, h2) = variable_circle(1);
    let (mut t1, mut t2) = (Transform2d::IDENTITY, Transform2d::IDENTITY);
    let r1 = s.variable_circle_set_g_g_compute(c, h1, h2, 0, false, &mut t1);
    let (mut s, _, h1, h2) = variable_circle(1);
    let r2 = s.rigid_set_g_g_compute(h1, h2, 0, false, false, &mut t2);
    assert_eq!(r1, r2);
    assert_eq!(format!("{t1:?}"), format!("{t2:?}"));
}

#[test]
fn a_circle_with_a_radius_bond_is_not_a_variable_circle() {
    // An EQUAL_RADIUS (12) bond in the active bonds makes the circle not variable. With 2 freedoms, the circle is
    // also not variable. Then the root takes the rigid path with no stop.
    let (mut s, c, h1, h2) = variable_circle(1);
    let d = s.bonds[h1].d_node;
    s.d_nodes[d].kind = ConstraintKind(12);
    assert!(!s.a_variable_circle(c));
    s.d_nodes[d].kind = ConstraintKind::DISTANCE;
    s.g_nodes[c].freedoms = 2;
    assert!(!s.a_variable_circle(c));
    let rigid = s.rigid_set_g_g_root(h1, h2, false);
    assert_eq!(s.g_g_g_root(h1, h2), rigid);
}

#[test]
fn the_directed_vector_of_a_renormalised_d_node_measures_its_active_partner() {
    // Two d nodes (the type has no effect): d1 between the points (1, 2) and (4, 6), and d2 between (0, 0) and
    // (0.5, 0.25).
    let mut s = system();
    let a = add(&mut s, 1, Shape::Point([1.0, 2.0]));
    let b = add(&mut s, 2, Shape::Point([4.0, 6.0]));
    let c = add(&mut s, 3, Shape::Point([0.0, 0.0]));
    let e = add(&mut s, 4, Shape::Point([0.5, 0.25]));
    let d1 = constrain(&mut s, 11, a, b, DType::Distance, 0.0);
    let d2 = constrain(&mut s, 12, c, e, DType::Distance, 0.0);
    // A d node that is not renormalised gives (0, 0).
    assert_eq!(s.d_directed_vector(d1, true), Vec2::ZERO);
    let renormalised = |partner, active| crate::system::split_off::Renormalised {
        partner,
        marker: None,
        active,
    };
    s.split_nodes.renormalised.insert(d1, renormalised(d2, true));
    s.split_nodes.renormalised.insert(d2, renormalised(d1, false));
    // The active d1 measures its own ends: e1 − e2 with the order byte, else e2 − e1.
    assert_eq!(s.d_directed_vector(d1, true), Vec2::new(-3.0, -4.0));
    assert_eq!(s.d_directed_vector(d1, false), Vec2::new(3.0, 4.0));
    // The d2 with +320 = 0 measures the ends of its partner d1.
    assert_eq!(s.d_directed_vector(d2, false), Vec2::new(3.0, 4.0));
    s.split_nodes.renormalised.insert(d2, renormalised(d1, true));
    assert_eq!(s.d_directed_vector(d2, false), Vec2::new(0.5, 0.25));
}

/// A ring of two renormalised DISTANCE d nodes with the bytes +320 `active`: d1 between the points (1, 2) and (4, 6),
/// and d2 between (0, 0) and (0.5, 0.25). The value of the data of d2 is 7.
fn renormalised_ring(active: [bool; 2]) -> (System<TestApp>, [Id<DNode>; 2]) {
    let mut s = system();
    let a = add(&mut s, 1, Shape::Point([1.0, 2.0]));
    let b = add(&mut s, 2, Shape::Point([4.0, 6.0]));
    let c = add(&mut s, 3, Shape::Point([0.0, 0.0]));
    let e = add(&mut s, 4, Shape::Point([0.5, 0.25]));
    let d1 = constrain(&mut s, 11, a, b, DType::Distance, 0.0);
    let d2 = constrain(&mut s, 12, c, e, DType::Distance, 7.0);
    let ring = |partner, active| crate::system::split_off::Renormalised {
        partner,
        marker: None,
        active,
    };
    s.split_nodes.renormalised.insert(d1, ring(d2, active[0]));
    s.split_nodes.renormalised.insert(d2, ring(d1, active[1]));
    (s, [d1, d2])
}

#[test]
fn the_loader_of_a_renormalised_d_node_gives_the_data_and_the_measure_of_its_active_partner() {
    let (mut s, [d1, d2]) = renormalised_ring([false, true]);
    let h = s.d_nodes[d1].bonds[0];
    // Without a value, the bond has the own data (the dimension end +8), and there is no write.
    let (b, ok) = s.load_into_bond(h, false);
    assert!(ok);
    assert_eq!(b.dimension, Some(s.d_nodes[d1].data));
    assert_eq!(s.dimension_data_owner(d1), d2);
    let w = s.load_into_bond_writes(h, true);
    let (b, ok) = s.load_written_into_bond(h, true, &w);
    assert!(ok);
    // Slot 156 measures the ends of the active d2, and slot 170 gives the data of d2.
    assert_eq!(b.value.to_bits(), Vec2::new(0.5, 0.25).length().to_bits());
    assert_eq!(b.dimension, Some(s.d_nodes[d2].data));
    assert_eq!(b.dimension.map(|data| data.value()), Some(7.0));
    assert_eq!(s.compute_dimension_data(d1), d2);
    assert_eq!(s.compute_dimension_data(d2), d2);
    // Slot 82 (`renormalised`, 0x3fe3a0) gives 1 for the class.
    assert!(s.d_directed(d1));
}

#[test]
#[should_panic(expected = "writes the system: the caller must use load_into_bond_writes (task B.4, part r)")]
fn the_loader_of_a_renormalised_d_node_with_a_value_and_no_writes_stops() {
    let (s, [d1, _]) = renormalised_ring([false, true]);
    let _ = s.load_into_bond(s.d_nodes[d1].bonds[0], true);
}

#[test]
fn the_effective_value_of_a_renormalised_d_node_measures_the_partner_if_the_partner_is_active() {
    let (s, [d1, d2]) = renormalised_ring([true, true]);
    let partner = Vec2::new(0.5, 0.25).length();
    assert_eq!(s.renormalised_effective_value(d1), (true, partner));
    assert_eq!(s.renormalised_effective_value(d2), (true, 5.0));
    let (s, [d1, _]) = renormalised_ring([true, false]);
    assert_eq!(s.renormalised_effective_value(d1), (true, 5.0));
    assert_eq!(s.d_effective_value(d1), (true, 5.0));
}

#[test]
#[should_panic(expected = "whose ring has no active member (0x403c08) comes with task B.4")]
fn the_effective_value_of_a_ring_with_no_active_member_stops() {
    let (s, [d1, _]) = renormalised_ring([false, false]);
    let _ = s.renormalised_effective_value(d1);
}

#[test]
#[should_panic(expected = "a write changed the dimension data of slot 170")]
fn a_write_between_the_loader_writes_and_the_load_stops() {
    let (mut s, [d1, d2]) = renormalised_ring([false, true]);
    let h = s.d_nodes[d1].bonds[0];
    let w = s.load_into_bond_writes(h, true);
    s.d_nodes[d2].data.value = 1.0;
    let _ = s.load_written_into_bond(h, true, &w);
}

#[test]
fn the_dynamic_root_update_of_a_renormalised_d_node_copies_the_roots_of_its_active_partner() {
    let (mut s, [d1, d2]) = renormalised_ring([false, true]);
    s.d_nodes[d1].data.set_root(1, true, 0);
    s.d_nodes[d1].data.set_root(0, true, 1);
    s.d_nodes[d2].data.set_root(0, true, 1);
    s.d_dynamic_root_update(d1);
    // Steps 1 and 2 act on the data of slot 170 (d2, after its root write), and the own data of d1 does not change.
    let data = s.d_nodes[d2].data;
    assert_eq!(data.root(1), data.root(0));
    assert_eq!((s.d_nodes[d1].data.root(0), s.d_nodes[d1].data.root(1)), (1, 0));
}

/// `toggle_inversion_flag` (0x6636e0) and `set_inverted_through_infinity` (0x6638e0) change the bits 2 and 3 of the
/// word +376 of a circle only. Each toggle changes bit 2, and bit 3 gets the argument.
#[test]
fn the_inversion_bits_change_only_for_a_circle() {
    let mut s = system();
    let c = add(&mut s, 1, Shape::Circle([1.0, 1.0], 2.0));
    let l = add(&mut s, 2, Shape::Line([0.0, 0.0], [1.0, 0.0]));
    for g in [c, l] {
        let geometry = s.geometry_mut(g);
        geometry.toggle_inversion_flag();
        geometry.set_inverted_through_infinity(true);
    }
    let circle = s.geometry(c);
    assert!(circle.inverted() && circle.inverted_through_infinity());
    assert_eq!(circle.inversion_376, 12);
    assert_eq!(s.geometry(l).inversion_376, 0);
    let circle = s.geometry_mut(c);
    circle.toggle_inversion_flag();
    circle.set_inverted_through_infinity(false);
    assert_eq!(circle.inversion_376, 0);
}

/// An inverted end that is not a minimum-distance bond flips the circle root of its end in
/// `DCM2_dynamic_root_update` (0x439f95 thru 0x43a022): a TANGENT of a line and an inverted circle with the root
/// 0x45 gets the root of `DCM2_dm_flip_circle_root(0x45, 2)`.
#[test]
fn an_inverted_circle_flips_the_root_of_its_end() {
    let mut s = system();
    let l = add(&mut s, 1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
    let c = add(&mut s, 2, Shape::Circle([1.0, 2.0], 2.0));
    s.app.dimensions.insert(10, (DType::Tangent, 0.0));
    let d = s.add_d(AppPtr::from_addr(10), l, c).expect("a TANGENT");
    s.d_nodes[d].circle_roots = [0x45, 0x45];
    s.geometry_mut(c).toggle_inversion_flag();
    s.d_dynamic_root_update(d);
    let expected = crate::measure::roots::CircleRoot(0x45).flip(2).0;
    assert_eq!(s.d_nodes[d].circle_roots[1], expected);
}

/// From reading `DCM2_copy_geometry(g)` (0x5bc650): `base_copy` copies the transform slots of `g`, also with "use
/// best code". The copy has no identity, thus `identical_geom` of two copies is `false`.
#[test]
fn the_copy_of_a_rigid_compute_keeps_the_slots_with_use_best_code() {
    let mut s = system();
    let mut point = BondGeometry {
        identity: Some(7),
        ..BondGeometry::new(
            GeometryKind::POINT,
            GeometryValue::Point {
                position: Vec2::new(1.0, 2.0),
            },
        )
    };
    point.slots.slots[2] = shift(0.5, -0.25);
    for best in [false, true] {
        s.globals.use_best_code = best;
        let copy = s.rigid_copy(point);
        assert!(copy.copy);
        assert_eq!(copy.slots, point.slots, "use best code {best}");
        assert_eq!(copy.identity, if best { None } else { Some(7) });
    }
}
