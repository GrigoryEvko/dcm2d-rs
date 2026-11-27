use super::*;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::ConstraintKind;

/// The view of the state 4 with the default resolutions of the manager.
fn view() -> ViewContext {
    ViewContext {
        state: ApplyState(4),
        angular: 1.0e-11,
        epsilon: 10.0 * f64::EPSILON,
        renorm: false,
    }
}

/// L and A of the manager.
const RESOLUTIONS: (f64, f64) = (1.0e-8, 1.0e-11);

fn point(x: f64, y: f64) -> BondGeometry<'static> {
    BondGeometry::new(
        GeometryKind::POINT,
        GeometryValue::Point {
            position: Vec2::new(x, y),
        },
    )
}

fn circle(x: f64, y: f64, r: f64) -> BondGeometry<'static> {
    BondGeometry::new(
        GeometryKind::CIRCLE,
        GeometryValue::Circle {
            centre: Vec2::new(x, y),
            radius: r,
        },
    )
}

/// The data of a COINCIDENT constraint between a point and a circle.
fn coincident() -> DimensionData {
    DimensionData::new(
        ConstraintKind::COINCIDENT,
        true,
        0.0,
        0,
        None,
        Some((GeometryKind::POINT, GeometryKind::CIRCLE)),
    )
}

fn bits(v: Vec2) -> (u64, u64) {
    (v.x.to_bits(), v.y.to_bits())
}

#[test]
fn a_help_vector_reads_its_base_and_the_slots_of_the_state() {
    assert_eq!(HelpVector::new(GeometryKind::POINT), Some(HelpVector::default()));
    assert_eq!(HelpVector::new(GeometryKind::CIRCLE), Some(HelpVector::default()));
    assert_eq!(HelpVector::new(GeometryKind(7)), None);
    let mut h = HelpVector::default();
    h.new_vector(Vec2::new(-0.0, 1.5));
    // The state 0 and the untransformed read give the base with its −0.0.
    assert_eq!(h.vector(ApplyState(0), true).x.to_bits(), (-0.0_f64).to_bits());
    assert_eq!(h.vector(ApplyState(4), false).x.to_bits(), (-0.0_f64).to_bits());
    // The state 4 gives (base + slot 0) + slot 1: the −0.0 becomes +0.0.
    assert_eq!(bits(h.vector(ApplyState(4), true)), (0, 1.5_f64.to_bits()));
    h.slots[2] = Vec2::new(1.0, 0.0);
    h.slots[1] = Vec2::new(0.0, 2.0);
    // The state 5 reads slot 2 and adds slot 1. The state 6 reads slot 2 only.
    assert_eq!(h.vector(ApplyState(5), true), Vec2::new(1.0, 3.5));
    assert_eq!(h.vector(ApplyState(6), true), Vec2::new(1.0, 1.5));
}

#[test]
#[should_panic(expected = "the help parameter of DCM2_new_help_point (0x61c610) comes with task B.3")]
fn a_curve_gets_a_help_parameter() {
    let _ = HelpVector::new(GeometryKind::ELLIPSE);
}

#[test]
fn only_the_circle_types_with_a_help_point_at_an_end_have_one() {
    let mut data = coincident();
    assert!(!help_point_available(&data, GeometryKind::CIRCLE));
    data.help_points[1] = true;
    assert!(help_point_available(&data, GeometryKind::CIRCLE));
    assert!(!help_point_available(&data, GeometryKind::POINT));
}

#[test]
fn a_point_projects_onto_a_circle_along_the_radius() {
    let c = circle(0.0, 0.0, 2.4);
    let (q, failed) = gm_projected_point(Vec2::new(1.5, 2.0), &c, &view());
    // The bits of the near point of the measured compute of `c8_radius_drag` (state 4).
    assert_eq!(bits(q), (0x3FF7_0A3D_70A3_D70A, 0x3FFE_B851_EB85_1EB8));
    assert!(!failed);
    let (p, failed) = gm_projected_point(Vec2::new(9.0, 9.0), &point(1.0, 2.0), &view());
    assert_eq!((p, failed), (Vec2::new(1.0, 2.0), false));
    let other = BondGeometry::new(GeometryKind(25), GeometryValue::Point { position: Vec2::ZERO });
    assert_eq!(gm_projected_point(Vec2::ZERO, &other, &view()), (Vec2::ZERO, true));
}

#[test]
fn the_near_points_of_a_circle_and_a_point() {
    let l = RESOLUTIONS.0;
    let (p, q, failed) = gm_near_point(&circle(0.0, 0.0, 2.4), &point(1.5, 2.0), &view(), l);
    assert_eq!(p, Vec2::new(1.5, 2.0));
    assert_eq!(bits(q), (0x3FF7_0A3D_70A3_D70A, 0x3FFE_B851_EB85_1EB8));
    assert!(!failed);
    // The circle is `other`: the two points change places, and the result is the same.
    let (p, q, failed) = gm_near_point(&point(1.5, 2.0), &circle(0.0, 0.0, 2.4), &view(), l);
    assert_eq!(bits(p), (0x3FF7_0A3D_70A3_D70A, 0x3FFE_B851_EB85_1EB8));
    assert_eq!(q, Vec2::new(1.5, 2.0));
    assert!(!failed);
}

fn line(x: f64, y: f64, dx: f64, dy: f64) -> BondGeometry<'static> {
    BondGeometry::new(
        GeometryKind::LINE,
        GeometryValue::Line {
            point: Vec2::new(x, y),
            direction: Vec2::new(dx, dy),
        },
    )
}

#[test]
fn the_near_points_of_a_line_and_a_circle() {
    let l = RESOLUTIONS.0;
    let x = line(0.0, 0.0, 1.0, 0.0);
    // The foot of the centre on the line, and the point of the circle in the direction of the foot.
    let (p, q, failed) = gm_near_point(&x, &circle(1.0, 3.0, 2.0), &view(), l);
    assert_eq!((p, q, failed), (Vec2::new(1.0, 1.0), Vec2::new(1.0, 0.0), false));
    // The line goes through the centre: the point is (d.y·r, −d.x·r) + c.
    let (p, q, _) = gm_near_point(&x, &circle(1.0, 0.0, 2.0), &view(), l);
    assert_eq!((p, q), (Vec2::new(1.0, -2.0), Vec2::new(1.0, 0.0)));
    // The line is `other`: line_near_point asks the circle with the opposite order.
    let (p, q, _) = gm_near_point(&circle(1.0, 3.0, 2.0), &x, &view(), l);
    assert_eq!((p, q), (Vec2::new(1.0, 0.0), Vec2::new(1.0, 1.0)));
    // A point and a line.
    let (p, q, _) = gm_near_point(&point(4.0, 7.0), &x, &view(), l);
    assert_eq!((p, q), (Vec2::new(4.0, 0.0), Vec2::new(4.0, 7.0)));
}

#[test]
fn the_near_points_of_two_circles() {
    let l = RESOLUTIONS.0;
    // The circle g is the smaller one: the point on `other` comes first.
    let (p, q, _) = gm_near_point(&circle(0.0, 0.0, 1.0), &circle(5.0, 0.0, 2.0), &view(), l);
    assert_eq!((p, q), (Vec2::new(3.0, 0.0), Vec2::new(1.0, 0.0)));
    // The circle g is the larger one: the point on g comes first.
    let (p, q, _) = gm_near_point(&circle(0.0, 0.0, 3.0), &circle(5.0, 0.0, 2.0), &view(), l);
    assert_eq!((p, q), (Vec2::new(3.0, 0.0), Vec2::new(3.0, 0.0)));
    // Each centre is on the other circle: the two centres.
    let (p, q, _) = gm_near_point(&circle(0.0, 0.0, 5.0), &circle(5.0, 0.0, 5.0), &view(), l);
    assert_eq!((p, q), (Vec2::ZERO, Vec2::new(5.0, 0.0)));
    // A type with no near point fails with (1, 0).
    let other = BondGeometry::new(GeometryKind(25), GeometryValue::Point { position: Vec2::ZERO });
    assert_eq!(
        gm_near_point(&point(1.0, 1.0), &other, &view(), l),
        (Vec2::new(1.0, 0.0), Vec2::ZERO, true)
    );
}

#[test]
fn the_minimum_distance_roots() {
    let o = Vec2::ZERO;
    let l = RESOLUTIONS.0;
    // The measured roots of `c8_radius_drag`: outside the circle 1, inside 6.
    assert_eq!(build_min_dist_root(Vec2::new(1.5, 2.0), o, 0.0, 2.4, l), CircleRoot(1));
    assert_eq!(build_min_dist_root(Vec2::new(1.5, 1.8), o, 0.0, 2.4, l), CircleRoot(6));
    // Two circles that cut each other, and a small circle in a large one.
    assert_eq!(build_min_dist_root(o, Vec2::new(3.0, 0.0), 2.0, 2.0, l), CircleRoot(2));
    assert_eq!(build_min_dist_root(o, Vec2::new(1.0, 0.0), 2.0, 1.5, l), CircleRoot(3));
    assert_eq!(build_min_dist_root(o, Vec2::new(1.0, 0.0), 1.5, 2.0, l), CircleRoot(4));
    assert_eq!(build_min_dist_root(o, Vec2::new(0.1, 0.0), 2.0, 1.5, l), CircleRoot(5));
    // A NaN takes each `jbe`: the last root, with 1 for r1 ≤ r2.
    assert_eq!(
        build_min_dist_root(Vec2::new(f64::NAN, 0.0), o, 2.0, 1.5, l),
        CircleRoot(5)
    );
    assert_eq!(
        build_min_dist_root(Vec2::new(f64::NAN, 0.0), o, 1.5, 2.0, l),
        CircleRoot(6)
    );
}

#[test]
fn the_radius_of_a_root_follows_the_order() {
    // The root 1 has the signs (−1, 1, 1). The measured compute gives the distance itself.
    assert_eq!(dm_circle_radius(1, false, 2.5, 0.0, 0.0).to_bits(), 2.5_f64.to_bits());
    // The root 4 has the signs (1, 1, 1): (d + r)·1 without the order, (d − r)·(−1) with it.
    assert_eq!(dm_circle_radius(4, false, 2.5, 0.5, 0.25), 2.75);
    assert_eq!(dm_circle_radius(4, true, 2.5, 0.5, 0.25), -1.75);
    // The root 0 has the signs (0, 0, 1): the result is 0 without the order.
    assert_eq!(dm_circle_radius(0, false, 2.5, 0.5, 0.0).to_bits(), 0);
}

#[test]
fn the_dimension_points_of_a_point_and_a_circle() {
    let (mut h1, mut h2) = (HelpVector::default(), HelpVector::default());
    let (p, c) = (point(1.5, 2.0), circle(0.0, 0.0, 2.4));
    let data = coincident();
    let r = get_dimension_points(&p, &c, &data, 1, &mut h1, &mut h2, &view(), RESOLUTIONS.0);
    // The measured result 3: the point is outside the circle and the root 1 has the second sign 1.
    assert_eq!(r, 3);
    assert_eq!(h1.base, Vec2::new(1.5, 2.0));
    assert_eq!(bits(h2.base), (0x3FF7_0A3D_70A3_D70A, 0x3FFE_B851_EB85_1EB8));
    // Inside the circle the root 6 has the second sign −1: the result is 2.
    let inside = point(1.5, 1.8);
    assert_eq!(
        get_dimension_points(&inside, &c, &data, 1, &mut h1, &mut h2, &view(), RESOLUTIONS.0),
        2
    );
}

#[test]
fn the_dimension_points_of_the_root_0_are_the_near_points() {
    let (mut h1, mut h2) = (HelpVector::default(), HelpVector::default());
    let r = get_dimension_points(
        &point(2.0, 0.0),
        &circle(0.0, 0.0, 1.0),
        &coincident(),
        0,
        &mut h1,
        &mut h2,
        &view(),
        RESOLUTIONS.0,
    );
    assert_eq!((r, h1.base, h2.base), (3, Vec2::new(2.0, 0.0), Vec2::new(1.0, 0.0)));
}

/// The result of [`get_dimension_points`] for two geometries and a root.
fn points_result(g1: &BondGeometry, g2: &BondGeometry, root: i32) -> i32 {
    let (mut h1, mut h2) = (HelpVector::default(), HelpVector::default());
    get_dimension_points(g1, g2, &coincident(), root, &mut h1, &mut h2, &view(), RESOLUTIONS.0)
}

#[test]
fn the_dimension_points_of_each_pair_compare_the_signs_of_the_root() {
    // A circle first: the first signs. The point is outside, thus the measured root is 1 (−1, 1, 1).
    let (c, p) = (circle(0.0, 0.0, 2.4), point(1.5, 2.0));
    assert_eq!(points_result(&c, &p, 1), 3);
    assert_eq!(points_result(&c, &p, 2), 2);
    // Two circles that do not cut: the measured root is 1. The root 2 (1, −1, −1) agrees with no sign, the root 5
    // (1, 1, −1) agrees with the second sign.
    let (a, b) = (circle(0.0, 0.0, 1.0), circle(5.0, 0.0, 2.0));
    assert_eq!(points_result(&a, &b, 1), 3);
    assert_eq!(points_result(&a, &b, 2), 2);
    assert_eq!(points_result(&a, &b, 5), 3);
    // Two geometries with no radius always give 2.
    assert_eq!(points_result(&p, &point(0.0, 0.0), 1), 2);
    assert_eq!(points_result(&line(0.0, 0.0, 1.0, 0.0), &p, 4), 2);
}

#[test]
fn the_measured_distance_of_two_concentric_circles_uses_the_signs() {
    let (a, b) = (circle(0.0, 0.0, 1.0), circle(0.0, 0.0, 3.0));
    // The root 1 has the signs (−1, 1): −1·1 − 1·3.
    assert_eq!(
        dm_measured_distance(1, &a, &b, true, &coincident(), &view(), RESOLUTIONS),
        -4.0
    );
    // Without the order the radii change places: −1·3 − 1·1.
    assert_eq!(
        dm_measured_distance(1, &a, &b, false, &coincident(), &view(), RESOLUTIONS),
        -4.0
    );
    assert_eq!(
        dm_measured_distance(4, &a, &b, false, &coincident(), &view(), RESOLUTIONS),
        2.0
    );
    // Two circles that are not concentric: the near points.
    let c = circle(5.0, 0.0, 2.0);
    assert_eq!(
        dm_measured_distance(1, &a, &c, true, &coincident(), &view(), RESOLUTIONS),
        2.0
    );
}

#[test]
fn the_measure_of_a_point_on_a_circle_is_ok() {
    let data = coincident();
    let c = circle(0.0, 0.0, 2.5);
    // Without the order the two geometries change places, thus the near points are of the circle and the point.
    let on = point(1.5, 2.0);
    assert_eq!(
        dm_measured_distance(1, &c, &on, false, &data, &view(), RESOLUTIONS).to_bits(),
        0
    );
    assert!(dm_measures_ok(
        &c,
        &on,
        &data,
        1,
        false,
        true,
        false,
        &view(),
        RESOLUTIONS
    ));
    let off = point(1.5, 2.1);
    assert!(dm_measured_distance(1, &c, &off, false, &data, &view(), RESOLUTIONS) > 0.05);
    assert!(!dm_measures_ok(
        &c,
        &off,
        &data,
        1,
        false,
        true,
        false,
        &view(),
        RESOLUTIONS
    ));
}

#[test]
#[should_panic(expected = "DCM2_correct_dimension_points of DCM2_dm_measures_ok (0x38f3c0) comes with task G.7")]
fn a_measure_with_a_half_space_needs_the_corrected_dimension_points() {
    let c = circle(0.0, 0.0, 2.5);
    let _ = dm_measures_ok(
        &c,
        &point(1.5, 2.0),
        &coincident(),
        1,
        false,
        true,
        true,
        &view(),
        RESOLUTIONS,
    );
}
