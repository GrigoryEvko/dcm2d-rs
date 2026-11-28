//! The tests of the ladder resolved set.

use d3u::geom::Vec2;

use super::{FLIP_ALIGNMENT, LadderSetData, reset_original, update_tangent_aligned};
use crate::construct::bond::BondData;
use crate::construct::bond::tests::globals;
use crate::construct::geometry::BondGeometry;
use crate::model::dimension::DimensionData;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::transform::Transform2d;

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
