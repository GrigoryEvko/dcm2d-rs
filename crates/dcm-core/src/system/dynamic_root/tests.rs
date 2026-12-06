//! The tests of the dynamic root update. The expected values come from the reading of the disassembly. The test
//! `dynamic_root` of `dcm-oracle` measures the same branches on the d nodes of recorded scenarios: no recorded
//! scenario has a half space or a chirality flag, thus that test writes them into the two libraries.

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
fn the_half_space_flips_of_the_circle_arms_follow_the_decision_lists() {
    use GeometryKind as K;
    let (r, l) = (HalfSpace::Right, HalfSpace::Left);
    let flips = |stored, computed, kinds| half_space_flips(stored, computed, false, kinds, false);
    let fixed = |stored, computed, kinds| half_space_flips(stored, computed, false, kinds, true)[0];
    // A circle and a line, the circle first. d1 and no stored h2: LABEL_30.
    assert_eq!(flips([2, 0], (r, l), (K::CIRCLE, K::LINE)), [true, false, false]);
    // d2 and x1: the flag 0x2000 and the flip at g1. The fixed pair keeps d2.
    assert_eq!(flips([1, 1], (r, l), (K::CIRCLE, K::LINE)), [true, true, false]);
    assert!(fixed([1, 1], (r, l), (K::CIRCLE, K::LINE)));
    // d1 and x2: LABEL_99, only the flip at g1.
    assert_eq!(flips([2, 2], (r, l), (K::CIRCLE, K::LINE)), [false, true, false]);
    assert!(fixed([2, 2], (r, l), (K::CIRCLE, K::LINE)));
    // The line first: d1 and x2 give the flag 0x2000 and the flip at g2. d2 with x1 gives LABEL_98.
    assert_eq!(flips([2, 2], (r, l), (K::LINE, K::CIRCLE)), [true, false, true]);
    assert_eq!(flips([1, 1], (r, l), (K::LINE, K::CIRCLE)), [false, false, true]);
    // d1 and d2 with no x: LABEL_102 then LABEL_30.
    assert_eq!(flips([2, 1], (r, l), (K::LINE, K::CIRCLE)), [true, false, false]);
    // Two circles: the two flips become the flag 0x2000.
    assert_eq!(flips([2, 1], (r, l), (K::CIRCLE, K::CIRCLE)), [true, false, false]);
    assert_eq!(flips([2, 2], (r, l), (K::CIRCLE, K::CIRCLE)), [false, true, false]);
    assert_eq!(flips([1, 1], (r, l), (K::CIRCLE, K::CIRCLE)), [false, false, true]);
    // No stored h1: the two flips read d2.
    assert_eq!(flips([0, 1], (r, l), (K::CIRCLE, K::CIRCLE)), [true, false, false]);
    // A circle and a point, a point and a circle.
    assert_eq!(flips([2, 0], (r, l), (K::CIRCLE, K::POINT)), [true, false, false]);
    assert_eq!(flips([0, 1], (r, l), (K::POINT, K::CIRCLE)), [true, false, false]);
    // A curve and a circle: d1, and x2 ⊕ x1 for a stored h2.
    assert_eq!(flips([1, 1], (r, l), (K::PARAMETRIC, K::CIRCLE)), [false, false, true]);
    assert_eq!(flips([1, 1], (r, l), (K::CIRCLE, K::PARAMETRIC)), [true, true, false]);
    // An ellipse and a circle with one stored value: LABEL_83, the first output is !x2 || !x1.
    assert_eq!(flips([1, 0], (r, l), (K::ELLIPSE, K::CIRCLE)), [false, false, false]);
    assert_eq!(flips([2, 0], (r, l), (K::CIRCLE, K::ELLIPSE)), [true, false, false]);
    // Two stored values with no x: LABEL_30.
    assert_eq!(flips([2, 1], (r, l), (K::ELLIPSE, K::CIRCLE)), [true, false, false]);
    // Types out of the table give no output.
    assert_eq!(flips([2, 2], (r, l), (K(7), K::CIRCLE)), [false; 3]);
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
    s.flip_circle_root(d, Some(g2));
    assert_eq!(s.d_nodes[d].data.flags & 0x7_0000, 0x6_0000);
    s.flip_circle_root(d, Some(g1));
    assert_eq!(s.d_nodes[d].data.flags & 0x7_0000, 0x4_0000);
    // flip(4, 2) = 8 and flip(8, 1) = 3. A null g node flips the three signs and toggles no flag: flip(3, 0) = 5.
    assert_eq!(s.d_nodes[d].circle_roots, [1, 3]);
    s.flip_circle_root(d, None);
    assert_eq!(s.d_nodes[d].circle_roots, [1, 5]);
    assert_eq!(s.d_nodes[d].data.flags & 0x7_0000, 0x4_0000);
}

const CIRCLE: Shape = Shape::Circle([0.0, 3.0], 1.0);
const SMALL_CIRCLE: Shape = Shape::Circle([5.0, 3.0], 0.5);

#[test]
fn the_flag_0x2000_flips_the_circle_roots_of_each_arm() {
    // Two circles: only the flip of the three signs. flip(1, 0) = 2 (notes section 98.1).
    let (mut s, d, _) = constrained(CIRCLE, SMALL_CIRCLE, DType::Distance);
    assert_eq!(s.d_nodes[d].circle_roots, [1, 1]);
    s.d_nodes[d].data.roots = [1, 1];
    s.d_nodes[d].data.flags |= FLIP_BOTH;
    s.d_dynamic_root_update(d);
    assert_eq!((s.d_nodes[d].circle_roots, s.d_nodes[d].data.roots), ([1, 2], [1, 1]));
    assert_eq!(s.d_nodes[d].data.flags & 0x7_0000, flags::NEGATE_POINT_DISTANCE);
    // A circle and a point: flip(1, 0) = 2, then the sign 2 of the point end: flip(2, 2) = 5.
    let (mut s, d, _) = constrained(CIRCLE, P0, DType::Distance);
    s.d_nodes[d].data.flags |= FLIP_BOTH;
    s.d_dynamic_root_update(d);
    assert_eq!(s.d_nodes[d].circle_roots, [1, 5]);
    assert_eq!(s.d_nodes[d].data.flags & 0x7_0000, 0x5_0000);
    // A point and a circle: flip(1, 0) = 2, then the sign 1: flip(2, 1) = 6.
    let (mut s, d, _) = constrained(P0, CIRCLE, DType::Distance);
    s.d_nodes[d].data.flags |= FLIP_BOTH;
    s.d_dynamic_root_update(d);
    assert_eq!(s.d_nodes[d].circle_roots, [1, 6]);
    assert_eq!(s.d_nodes[d].data.flags & 0x7_0000, 0x3_0000);
}

#[test]
fn the_changed_root_compares_the_side_of_the_centre() {
    let (mut s, d, [g1, g2]) = constrained(Shape::Circle([0.0, 1.2], 1.0), X_AXIS, DType::Tangent);
    let globals = s.bond_globals();
    // The test changes the d node while it keeps the two geometries, thus they borrow no spline.
    let plain = |g| {
        s.bond_geometry(g)
            .detached("DCM2_dynamic_root_update", 0x43_9e10, "B.3")
    };
    let (circle, line) = (plain(g1), plain(g2));
    // `DCM2_r_p_l`: normalise((0, 1.2)) × (1, 0) = −1, thus the measured root is 2.
    s.d_nodes[d].data.roots = [2, 2];
    assert!(!dimension_root_changed(&circle, &line, &s.d_nodes[d].data, 1, globals));
    s.d_nodes[d].data.roots = [2, 1];
    assert!(dimension_root_changed(&circle, &line, &s.d_nodes[d].data, 1, globals));
    assert!(!dimension_root_changed(&circle, &line, &s.d_nodes[d].data, 0, globals));
    assert!(centres_have_swapped(&circle, &line, &s.d_nodes[d].data, globals));
    // `DCM2_r_l_p` with the line first: −A > −1 gives the root 2.
    assert!(!dimension_root_changed(&line, &circle, &s.d_nodes[d].data, 0, globals));
    // The lock and the byte +138 keep the stored root, thus no change.
    s.d_nodes[d].data.flags |= flags::ROOT_LOCK;
    assert!(!dimension_root_changed(&circle, &line, &s.d_nodes[d].data, 1, globals));
    s.d_nodes[d].data.flags &= !flags::ROOT_LOCK;
    let no_writes = BondGlobals {
        root_writes: false,
        ..globals
    };
    assert!(!dimension_root_changed(
        &circle,
        &line,
        &s.d_nodes[d].data,
        1,
        no_writes
    ));
    // The type 6 gives `false`, and two circles call no root function.
    let mut data = s.d_nodes[d].data;
    data.kind = crate::model::kinds::ConstraintKind(6);
    assert!(!dimension_root_changed(&circle, &line, &data, 1, globals));
    assert!(!dimension_root_changed(
        &circle,
        &circle,
        &s.d_nodes[d].data,
        1,
        globals
    ));
}

#[test]
fn the_changed_root_of_a_tangent_with_a_zero_radius_measures_the_tangent() {
    let (mut s, d, [g1, g2]) = constrained(Shape::Circle([0.0, 1.2], 1.0), X_AXIS, DType::Tangent);
    s.d_nodes[d].data.roots = [2, 1];
    let globals = s.bond_globals();
    let zero_circle = |y: f64| {
        let mut circle = s.bond_geometry(g1);
        circle.value = crate::model::geometry::GeometryValue::Circle {
            centre: d3u::geom::Vec2::new(0.0, y),
            radius: 0.0,
        };
        circle
    };
    let line = s.bond_geometry(g2);
    // The near points are 1.2 apart, thus L ≤ 1.2 and the root function measures the root 2.
    assert!(dimension_root_changed(
        &zero_circle(1.2),
        &line,
        &s.d_nodes[d].data,
        1,
        globals
    ));
    // The centre is on the line: L > 0, thus the result is `false` before the root function.
    assert!(!dimension_root_changed(
        &zero_circle(0.0),
        &line,
        &s.d_nodes[d].data,
        1,
        globals
    ));
}

#[test]
fn the_swapped_centres_flip_the_sign_3_of_a_root_with_the_bit_0x40() {
    use GeometryKind as K;
    let (s, d, _) = constrained(Shape::Circle([0.0, 1.2], 1.0), X_AXIS, DType::Tangent);
    let mut data = s.d_nodes[d].data;
    data.roots = [1, 1];
    // A minimum-distance root does not change.
    let root = adjust_roots_for_swapped_centres(K::CIRCLE, K::LINE, &mut data, CircleRoot(1), true);
    assert_eq!((root, data.roots), (CircleRoot(1), [1, 1]));
    // 0x40: the circle is g1 and bit 0 is clear, bit 2 is clear: the side is 3. flip(0x40, 3) = 0x44.
    let root = adjust_roots_for_swapped_centres(K::CIRCLE, K::LINE, &mut data, CircleRoot(0x40), true);
    assert_eq!((root, data.roots), (CircleRoot(0x44), [1, 2]));
    // The side 2 (bit 2 set) and an ambiguous component 2 (0x20) do not change.
    let root = adjust_roots_for_swapped_centres(K::CIRCLE, K::LINE, &mut data, CircleRoot(0x44), true);
    assert_eq!((root, data.roots), (CircleRoot(0x44), [1, 2]));
    let root = adjust_roots_for_swapped_centres(K::CIRCLE, K::LINE, &mut data, CircleRoot(0x60), true);
    assert_eq!((root, data.roots), (CircleRoot(0x60), [1, 2]));
    // Without `apply`, the root changes but the dimension root does not.
    let root = adjust_roots_for_swapped_centres(K::LINE, K::CIRCLE, &mut data, CircleRoot(0x40), false);
    assert_eq!((root, data.roots), (CircleRoot(0x44), [1, 2]));
    // A point and a circle do not pass the pair test.
    let root = adjust_roots_for_swapped_centres(K::POINT, K::CIRCLE, &mut data, CircleRoot(0x40), true);
    assert_eq!(root, CircleRoot(0x40));
}

#[test]
fn the_update_writes_the_adjusted_root_of_the_swapped_centres() {
    let (mut s, d, _) = constrained(Shape::Circle([0.0, 1.2], 1.0), X_AXIS, DType::Tangent);
    // The measured root of `DCM2_r_p_l` is 2, thus the stored root 1 is a change.
    s.d_nodes[d].circle_roots = [0x40, 0x40];
    s.d_nodes[d].data.roots = [1, 1];
    s.d_dynamic_root_update(d);
    assert_eq!(
        (s.d_nodes[d].circle_roots, s.d_nodes[d].data.roots),
        ([0x40, 0x44], [1, 2])
    );
    // The measured root 2 is the stored root: no change.
    s.d_nodes[d].circle_roots = [0x40, 0x40];
    s.d_nodes[d].data.roots = [2, 2];
    s.d_dynamic_root_update(d);
    assert_eq!(
        (s.d_nodes[d].circle_roots, s.d_nodes[d].data.roots),
        ([0x40, 0x40], [2, 2])
    );
}

#[test]
fn slot_317_runs_the_update_only_with_a_half_space_in_the_dimension_list() {
    let (mut s, d, _) = constrained(P0, X_AXIS, DType::Distance);
    s.d_nodes[d].data.flags |= 0x7_0000;
    s.refresh_roots_from_half_space(d);
    assert_eq!(s.d_nodes[d].data.flags & 0x7_0000, 0x7_0000);
    s.d_nodes[d].data.half_spaces = [0, 2];
    s.refresh_roots_from_half_space(d);
    assert_eq!(s.d_nodes[d].data.flags & 0x7_0000, 0);
    // A d node of the system dimension list does not get the step.
    let p = s.partition_of_d(d);
    let list = s.partitions[p].system_dimensions;
    crate::model::list::move_to_list(&mut s.d_nodes, &mut s.d_lists, d, Some(list), None);
    s.d_nodes[d].data.flags |= 0x7_0000;
    s.refresh_roots_from_half_space(d);
    assert_eq!(s.d_nodes[d].data.flags & 0x7_0000, 0x7_0000);
    // Slot 317 alone does not test the list.
    s.update_roots_from_half_space(d);
    assert_eq!(s.d_nodes[d].data.flags & 0x7_0000, 0);
}

/// A DISTANCE of an inverted circle with a minimum-distance root: `LABEL_70` (0x43a238) writes the root 0 in the
/// form with the bit 0x40, then the root is not a minimum-distance root, and the inverted end flips its sign
/// (`flip_circle_root(g1)`, 0x439fae).
#[test]
fn an_inverted_circle_rebuilds_and_flips_the_root() {
    let (mut s, d, [g1, _]) = constrained(CIRCLE, P0, DType::Distance);
    assert!(!s.geometry(g1).inverted());
    s.geometry_mut(g1).inversion_376 = 4;
    s.d_nodes[d].circle_roots = [2, 2];
    s.d_dynamic_root_update(d);
    let [s1, s2, s3] = CircleRoot(2).signs();
    let expected = CircleRoot::build(true, s1, s2, s3).flip(1).0;
    assert_eq!(s.d_nodes[d].circle_roots[1], expected);
}

#[test]
fn the_root_function_of_the_changed_root_follows_the_masks() {
    use ChangedRoot as R;
    use GeometryKind as K;
    let f = |a: i32, b: i32| changed_root_function(K(a), K(b));
    assert_eq!(f(2, 1), Some(R::PointLine));
    assert_eq!(f(12, 1), Some(R::PointLine));
    assert_eq!(f(1, 2), Some(R::LinePoint));
    assert_eq!(f(1, 12), Some(R::LinePoint));
    // Two circles, a circle and a point, and two lines call no root function.
    for (a, b) in [(2, 2), (2, 12), (2, 0), (1, 1), (2, 12), (12, 12), (-1, 1), (1, 3)] {
        assert_eq!(f(a, b), None, "{a} {b}");
    }
    assert_eq!(f(2, 3), Some(R::PointCurve));
    assert_eq!(f(0, 21), Some(R::PointCurve));
    assert_eq!(f(0, 19), None);
    assert_eq!(f(3, 3), None);
    assert_eq!(f(3, 4), Some(R::CurveCurve));
    assert_eq!(f(4, 12), Some(R::CurvePoint));
    assert_eq!(f(18, 1), Some(R::CurveLine));
    assert_eq!(f(1, 20), Some(R::LineCurve));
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
