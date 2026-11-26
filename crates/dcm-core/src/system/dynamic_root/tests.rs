//! The tests of the dynamic root update. The expected values come from the reading of the disassembly: no recorded
//! scenario has a half space or a chirality flag, thus the oracle does not measure these branches.

use dcm_types::AppPtr;
use dcm_types::enums::{DType, HalfSpace};

use super::*;
use crate::system::test_app::{Shape, TestApp};

const L: f64 = 1.0e-8;

/// Add two geometries and one constraint between them, and return the system, the d node, and the two g nodes.
fn constrained(a: Shape, b: Shape, kind: DType) -> (System<TestApp>, Id<DNode>, [Id<GNode>; 2]) {
    let mut app = TestApp::default();
    app.shapes.extend([(1, a), (2, b)]);
    app.dimensions.insert(9, (kind, 2.0));
    let mut s = System::new(app, L, 1000.0);
    let g1 = s.add_g(AppPtr::from_addr(1)).expect("a geometry");
    let g2 = s.add_g(AppPtr::from_addr(2)).expect("a geometry");
    let d = s.add_d(AppPtr::from_addr(9), g1, g2).expect("a constraint");
    (s, d, [g1, g2])
}

const P0: Shape = Shape::Point([0.0, 0.0]);
const P1: Shape = Shape::Point([3.0, 4.0]);
const X_AXIS: Shape = Shape::Line([0.0, 0.0], [1.0, 0.0]);
const PARALLEL: Shape = Shape::Line([0.0, 1.0], [1.0, 0.0]);

#[test]
fn the_end_flip_follows_the_flag_not_negative() {
    assert_eq!(end_flip(0, 2, false), (false, true));
    assert_eq!(end_flip(2, 0, true), (false, true));
    assert_eq!(end_flip(2, 2, false), (true, false));
    assert_eq!(end_flip(2, 1, false), (false, true));
    assert_eq!(end_flip(2, 2, true), (false, true));
    assert_eq!(end_flip(2, 1, true), (true, false));
}

#[test]
fn the_half_space_flips_of_points_and_lines_follow_the_disassembly() {
    use GeometryKind as K;
    let (r, l) = (HalfSpace::Right, HalfSpace::Left);
    // Two lines: d1 = true (2 = 2), d2 = false (1 ≠ 2).
    assert_eq!(
        half_space_flips([2, 2], (r, l), false, (K::LINE, K::LINE), false),
        [false, true, false]
    );
    // A stored 0 selects the other end.
    assert_eq!(
        half_space_flips([0, 1], (r, l), false, (K::LINE, K::LINE), false),
        [false, true, true]
    );
    assert_eq!(
        half_space_flips([2, 0], (r, l), false, (K::LINE, K::POINT), false),
        [true, false, false]
    );
    assert_eq!(
        half_space_flips([0, 1], (r, l), false, (K::POINT, K::LINE), false),
        [true, false, false]
    );
    assert_eq!(
        half_space_flips([2, 2], (r, l), false, (K::POINT, K::LINE), false),
        [false, false, false]
    );
    assert_eq!(
        half_space_flips([2, 2], (r, r), false, (K::POINT, K::POINT), false),
        [false; 3]
    );
    // The same offset base: the first output is d1 | d2.
    assert_eq!(
        half_space_flips([2, 2], (r, l), false, (K::POINT, K::LINE), true),
        [true, false, false]
    );
}

#[test]
#[should_panic(expected = "task G.7")]
fn the_half_space_flips_of_a_circle_stop() {
    let n = HalfSpace::NotSpecified;
    let _ = half_space_flips([1, 0], (n, n), false, (GeometryKind::CIRCLE, GeometryKind::LINE), false);
}

#[test]
fn the_line_root_flip_exchanges_the_alignment() {
    assert_eq!(flipped_line_root(1), Some(2));
    assert_eq!(flipped_line_root(2), Some(1));
    assert_eq!(flipped_line_root(3), Some(4));
    assert_eq!(flipped_line_root(4), Some(3));
    for root in [0, 5, 6, -1, i32::MIN] {
        assert_eq!(flipped_line_root(root), None, "root {root}");
    }
}

#[test]
fn two_sides_and_the_swapped_centres_follow_the_types() {
    use GeometryKind as K;
    assert!(!has_two_sides(K::POINT));
    assert!(has_two_sides(K::LINE) && has_two_sides(K::CIRCLE) && has_two_sides(K(6)));
    assert!(!has_two_sides(K::FIXED_RADIUS_CIRCLE) && !has_two_sides(K(7)) && has_two_sides(K(21)));
    assert!(!centres_reach_root_changed(0, K::POINT, K::CIRCLE));
    assert!(!centres_reach_root_changed(0, K::CIRCLE, K::POINT));
    assert!(!centres_reach_root_changed(0, K::LINE, K::LINE));
    assert!(centres_reach_root_changed(7, K::CIRCLE, K::LINE));
    assert!(centres_reach_root_changed(0, K::LINE, K::CIRCLE));
    assert!(!centres_reach_root_changed(6, K::CIRCLE, K::LINE));
}

#[test]
fn the_update_copies_the_roots_and_clears_the_flags() {
    let (mut s, d, _) = constrained(P0, P1, DType::Distance);
    let node = &mut s.d_nodes[d];
    node.circle_roots = [3, 9];
    node.data.roots = [5, 7];
    node.data.flags |= 0x7_0000;
    s.d_dynamic_root_update(d);
    let node = &s.d_nodes[d];
    assert_eq!((node.circle_roots, node.data.roots), ([3, 3], [5, 5]));
    assert_eq!(node.data.flags & 0x7_0000, 0);
    // The flag 0x1000 stays, and the root 1 becomes 3 − 5.
    s.d_nodes[d].data.flags |= flags::RADIUS_INVERTS_ALIGNMENT;
    s.d_dynamic_root_update(d);
    assert_eq!(s.d_nodes[d].data.roots, [5, -2]);
    assert_ne!(s.d_nodes[d].data.flags & flags::RADIUS_INVERTS_ALIGNMENT, 0);
}

#[test]
fn the_rigid_sets_clear_the_flag_0x1000_before_the_update() {
    let (mut s, d, _) = constrained(P0, P1, DType::Distance);
    s.d_nodes[d].data.roots = [1, 2];
    s.d_nodes[d].data.flags |= 0x7_0000;
    // No flag 0x1000: no update.
    s.root_update_after_flag_0x1000(d);
    assert_eq!(s.d_nodes[d].data.roots, [1, 2]);
    s.d_nodes[d].data.flags |= flags::RADIUS_INVERTS_ALIGNMENT;
    s.root_update_after_flag_0x1000(d);
    // The copy runs, and the root 1 is not 3 − 1.
    assert_eq!(s.d_nodes[d].data.roots, [1, 1]);
    assert_eq!(
        s.d_nodes[d].data.flags & (0x7_0000 | flags::RADIUS_INVERTS_ALIGNMENT),
        0
    );
}

#[test]
fn the_lock_and_the_byte_138_keep_the_roots() {
    let (mut s, d, _) = constrained(P0, P1, DType::Distance);
    s.d_nodes[d].circle_roots = [3, 9];
    s.d_nodes[d].data.roots = [5, 7];
    s.globals.root_writes = false;
    s.d_dynamic_root_update(d);
    assert_eq!((s.d_nodes[d].circle_roots, s.d_nodes[d].data.roots), ([3, 9], [5, 7]));
    s.globals.root_writes = true;
    s.d_nodes[d].data.flags |= flags::ROOT_LOCK;
    s.d_dynamic_root_update(d);
    assert_eq!((s.d_nodes[d].circle_roots, s.d_nodes[d].data.roots), ([3, 9], [5, 7]));
}

#[test]
fn the_flag_0x2000_flips_the_root_1_unless_the_ends_are_points() {
    let (mut s, d, _) = constrained(P0, P1, DType::Distance);
    s.d_nodes[d].data.roots = [1, 1];
    s.d_nodes[d].data.flags |= FLIP_BOTH;
    s.d_dynamic_root_update(d);
    assert_eq!(s.d_nodes[d].data.roots, [1, 1]);
    assert_ne!(s.d_nodes[d].data.flags & flags::NEGATE_POINT_DISTANCE, 0);
    let (mut s, d, _) = constrained(P0, X_AXIS, DType::Distance);
    s.d_nodes[d].data.roots = [1, 1];
    s.d_nodes[d].data.flags |= FLIP_BOTH;
    s.d_dynamic_root_update(d);
    assert_eq!(s.d_nodes[d].data.roots, [1, 2]);
    assert_ne!(s.d_nodes[d].data.flags & flags::NEGATE_POINT_DISTANCE, 0);
}

#[test]
fn the_flags_0x4000_and_0x8000_flip_the_circle_root_at_each_end() {
    let (mut s, d, [g1, g2]) = constrained(P0, P1, DType::Distance);
    s.d_nodes[d].circle_roots = [1, 1];
    s.d_nodes[d].data.flags |= FLIP_FIRST;
    s.d_dynamic_root_update(d);
    // DCM2_dm_flip_circle_root(1, 1) = 4 (notes section 98.1).
    assert_eq!(s.d_nodes[d].circle_roots, [1, 4]);
    assert_eq!(s.d_nodes[d].data.flags & 0x7_0000, 0x2_0000);
    s.flip_circle_root(d, g2);
    assert_eq!(s.d_nodes[d].data.flags & 0x7_0000, 0x6_0000);
    s.flip_circle_root(d, g1);
    assert_eq!(s.d_nodes[d].data.flags & 0x7_0000, 0x4_0000);
}

#[test]
fn the_half_spaces_of_two_lines_flip_the_line_roots() {
    let (mut s, d, _) = constrained(X_AXIS, PARALLEL, DType::Distance);
    assert_eq!(s.d_nodes[d].circle_roots, [1, 1]);
    // DCM2_dm_half_spaces(1, 1, line, line) gives (RIGHT, LEFT). The distance 2.0 has the flag NOT_NEGATIVE, thus
    // the stored (LEFT, LEFT) gives a = true and b = false.
    assert_ne!(s.d_nodes[d].data.flags & flags::NOT_NEGATIVE, 0);
    s.d_nodes[d].data.roots = [1, 1];
    s.d_nodes[d].data.half_spaces = [1, 1];
    assert_eq!(s.compute_half_space(d), [false, true, false]);
    s.d_nodes[d].data.flags &= !flags::NOT_NEGATIVE;
    assert_eq!(s.compute_half_space(d), [false, false, true]);
    s.d_nodes[d].data.flags |= flags::NOT_NEGATIVE;
    s.d_dynamic_root_update(d);
    assert_eq!((s.d_nodes[d].circle_roots, s.d_nodes[d].data.roots), ([2, 2], [2, 2]));
    // a and b: only the dimension roots change.
    let (mut s, d, _) = constrained(X_AXIS, PARALLEL, DType::Distance);
    s.d_nodes[d].data.roots = [1, 1];
    s.flip_line_roots(d, true, true);
    assert_eq!((s.d_nodes[d].circle_roots, s.d_nodes[d].data.roots), ([1, 1], [2, 2]));
    // b only: only the circle roots change. A dimension root that is not 1 or 2 stops the flip.
    s.flip_line_roots(d, false, true);
    assert_eq!((s.d_nodes[d].circle_roots, s.d_nodes[d].data.roots), ([2, 2], [2, 2]));
    s.d_nodes[d].data.roots = [0, 0];
    s.flip_line_roots(d, true, false);
    assert_eq!((s.d_nodes[d].circle_roots, s.d_nodes[d].data.roots), ([2, 2], [0, 0]));
}

#[test]
fn the_g_node_update_needs_a_root_number() {
    let (mut s, d, [g1, _]) = constrained(P0, P1, DType::Distance);
    s.d_nodes[d].data.flags |= 0x7_0000;
    s.g_nodes[g1].root_number = -1;
    s.g_dynamic_root_update(g1);
    assert_eq!(s.d_nodes[d].data.flags & 0x7_0000, 0x7_0000);
    s.g_nodes[g1].root_number = 0;
    s.g_dynamic_root_update(g1);
    assert_eq!(s.d_nodes[d].data.flags & 0x7_0000, 0);
}

#[test]
fn the_list_update_runs_on_the_dimension_list() {
    let (mut s, d, _) = constrained(P0, X_AXIS, DType::Distance);
    s.d_nodes[d].data.flags |= 0x7_0000;
    let p = s.partition_of_d(d);
    s.dynamic_root_update_lists(p);
    assert_eq!(s.d_nodes[d].data.flags & 0x7_0000, 0);
}
