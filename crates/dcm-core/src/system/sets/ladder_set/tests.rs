//! The tests of the ladder resolved set.

use d3u::geom::Vec2;
use dcm_types::AppPtr;
use dcm_types::enums::DType;

use super::{FLIP_ALIGNMENT, LadderSetData, reset_original, update_tangent_aligned};
use crate::construct::bond::BondData;
use crate::construct::bond::tests::globals;
use crate::construct::geometry::BondGeometry;
use crate::model::arena::Id;
use crate::model::dimension::DimensionData;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::transform::Transform2d;
use crate::system::System;
use crate::system::failure::FlaggedNodes;
use crate::system::nodes::GNode;
use crate::system::test_app::{Shape, TestApp};

/// A point at (1, 2).
fn point() -> BondGeometry<'static> {
    BondGeometry::new(
        GeometryKind::POINT,
        GeometryValue::Point {
            position: Vec2::new(1.0, 2.0),
        },
    )
}

/// A line through the origin along x.
fn line() -> BondGeometry<'static> {
    BondGeometry::new(
        GeometryKind::LINE,
        GeometryValue::Line {
            point: Vec2::ZERO,
            direction: Vec2::new(1.0, 0.0),
        },
    )
}

/// A bond of a DISTANCE from `moving` to `fixed` with the flags `flags` in its dimension data.
fn bond(moving: BondGeometry<'static>, fixed: BondGeometry<'static>, flags: u32) -> BondData<'static> {
    let mut data = DimensionData::new(ConstraintKind::DISTANCE, true, 1.0, 0, None, None);
    data.flags = flags;
    BondData::with_root(Some(moving), Some(fixed), Some(data), true, 0, 1.0, globals())
}

/// A circle at the origin with the radius 1.
fn circle() -> BondGeometry<'static> {
    BondGeometry::new(
        GeometryKind::CIRCLE,
        GeometryValue::Circle {
            centre: Vec2::ZERO,
            radius: 1.0,
        },
    )
}

/// `update_tangent_aligned` (0x2be0b0) copies the bit 0x10. With the bit 0x1000, a point and a circle (the circle has
/// a type bit of 0x404) give the opposite, and a point and a line do not.
#[test]
fn the_flip_bit_changes_the_alignment_of_a_point_and_a_circle() {
    let mut b = bond(point(), point(), 0x10);
    update_tangent_aligned(&mut b);
    assert!(b.alignment);
    let mut b = bond(point(), line(), 0x10 | FLIP_ALIGNMENT);
    update_tangent_aligned(&mut b);
    assert!(b.alignment);
    let mut b = bond(point(), circle(), FLIP_ALIGNMENT);
    update_tangent_aligned(&mut b);
    assert!(b.alignment);
    let mut b = bond(point(), circle(), 0x10 | FLIP_ALIGNMENT);
    update_tangent_aligned(&mut b);
    assert!(!b.alignment);
    let mut b = bond(point(), line(), 0);
    b.dimension = None;
    b.alignment = true;
    update_tangent_aligned(&mut b);
    assert!(b.alignment);
}

/// `reset_original` (0x5bc390) gives a copy with the slots and the cached value of the geometry (`base_copy`).
#[test]
fn a_reset_copy_keeps_the_slots() {
    let mut g = point();
    let mut t = Transform2d::IDENTITY;
    t.then_translate(Vec2::new(3.0, 4.0));
    g.slots.slots[4] = t;
    let copy = reset_original(g, false);
    assert!(copy.copy);
    assert_eq!(copy.value, g.value);
    assert_eq!(copy.slots, g.slots);
    assert_eq!(copy.kind, GeometryKind::POINT);
}

/// With "use best code" the copy has the object +400: the port stops.
#[test]
#[should_panic(expected = "reset_original (0x5bc390) with use best code")]
fn a_reset_copy_with_best_code_stops() {
    let _ = reset_original(line(), true);
}

/// The byte +528 of the data counts the symmetry objects modulo 2. The data clones.
#[test]
fn the_data_of_a_set_clones() {
    let data = LadderSetData {
        supports: Vec::new(),
        links: vec![None],
        kind: 3,
        reflected: true,
    };
    let copy = data.clone();
    assert_eq!(copy.kind, 3);
    assert!(copy.reflected);
    assert_eq!(copy.links, [None]);
}

/// The points 1 and 2 that are symmetric about the fixed line 3, a DISTANCE between the points, and a ladder resolved
/// set with the two bonds of the DISTANCE as its supports (X on the point 1) and the bond of the first star d node of
/// the symmetry star as its ladder bond. The result is the system, the three g nodes, the star, and the set.
fn ladder_system() -> (System<TestApp>, Vec<Id<GNode>>, Id<GNode>, Id<GNode>) {
    let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
    s.app.shapes.insert(1, Shape::Point([0.5, 1.0]));
    s.app.shapes.insert(2, Shape::Point([0.5, -1.0]));
    s.app.shapes.insert(3, Shape::Line([0.0, 0.0], [1.0, 0.0]));
    s.app.dimensions.insert(10, (DType::Distance, 2.0));
    s.app.dimensions.insert(11, (DType::Symmetric, 0.0));
    let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
    let distance = s.add_d(AppPtr::from_addr(10), g[0], g[1]).expect("a distance");
    let symmetric = s
        .add_d3(AppPtr::from_addr(11), g[0], g[1], g[2])
        .expect("two points and an axis");
    s.fix(g[2]);
    s.prepare_symmetric_for_resolve(symmetric, true);
    let star = s.d_nodes[symmetric].star.expect("the SYMMETRIC has its star");
    let ladder = s.d_nodes[s.star_d_nodes(star)[0]].bonds[0];
    let [x, y] = s.d_nodes[distance].bonds;
    let p = s.partition_of_d(distance);
    // The constructor reads the stacks from their top.
    let set = s.make_ladder_set(p, &[y, x], &[ladder], 0);
    (s, g, star, set)
}

/// Slot 72 (0xae4df0) gives 10 to the star and calls `not_changed` of the point 1 (X). Slot 74 (0xae5c80) gives the
/// status to the star and to the two points. Measured with `gdb` in the CAD model 14959: the original calls the two
/// slots from `set_uncomputed_statuses` with a flag and the status 8.
#[test]
fn the_failure_slots_of_a_set_mark_the_star_and_the_supports() {
    let (mut s, g, star, set) = ladder_system();
    let mut flag = FlaggedNodes::new();
    s.not_changed(set, false, None, false, Some(&mut flag));
    assert_eq!(s.s_status(star), 1, "10 is not worse than the status 1");
    s.set_node_status(star, 13);
    s.not_changed(set, false, None, false, Some(&mut flag));
    assert_eq!(s.s_status(star), 10);
    assert!(flag.contains(&g[0]), "the walk starts at the point 1");
    s.not_consistent(set, 8);
    for x in [star, g[0], g[1]] {
        assert_eq!(s.s_status(x), 8, "the node {x:?}");
    }
}
