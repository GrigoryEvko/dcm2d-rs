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

/// The globals of the tests of the bonds with the view `view`.
fn globals_in(view: ViewContext) -> BondGlobals {
    BondGlobals {
        view,
        ..crate::construct::bond::tests::globals()
    }
}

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
    let g = globals_in(view());
    let (q, failed) = gm_projected_point(Vec2::new(1.5, 2.0), &c, &g);
    // The bits of the near point of the measured compute of `c8_radius_drag` (state 4).
    assert_eq!(bits(q), (0x3FF7_0A3D_70A3_D70A, 0x3FFE_B851_EB85_1EB8));
    assert!(!failed);
    let (p, failed) = gm_projected_point(Vec2::new(9.0, 9.0), &point(1.0, 2.0), &g);
    assert_eq!((p, failed), (Vec2::new(1.0, 2.0), false));
    let other = BondGeometry::new(GeometryKind(25), GeometryValue::Point { position: Vec2::ZERO });
    assert_eq!(gm_projected_point(Vec2::ZERO, &other, &g), (Vec2::ZERO, true));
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

/// The view of the state 11 (the view model mode 0 of `initialise_value`).
fn view_11() -> ViewContext {
    ViewContext {
        state: ApplyState(11),
        ..view()
    }
}

/// The tolerances L and Lg of `x2_comsol_params` (Lg measured with gdb: 0x3d5f3fffffffffff).
fn tolerances() -> PointTolerances {
    PointTolerances {
        linear: 1.0e-8,
        accuracy: f64::from_bits(0x3d5f_3fff_ffff_ffff),
        prepare_undone: false,
        circle_help_points: true,
    }
}

/// The DISTANCE 47 of `x2_comsol_params` between the point 9 (end 0) and the circle 12 (end 1), with the help vector
/// (0, 0) at end 1 and the flag word `flags`.
fn distance_47(flags: u32) -> (BondGeometry<'static>, BondGeometry<'static>, DimensionData) {
    let mut data = DimensionData::new(
        ConstraintKind::DISTANCE,
        true,
        0.0,
        0,
        None,
        Some((GeometryKind::POINT, GeometryKind::CIRCLE)),
    );
    data.flags = flags;
    data.help_points[1] = true;
    data.vectors[1] = crate::model::help_vector::VectorEnd::new(GeometryKind::CIRCLE);
    (point(2.3, 1.1), circle(0.9, 0.6, 0.3), data)
}

#[test]
fn the_help_point_of_an_end_is_the_projection_of_its_vector() {
    // Measured with gdb at 0x38e292 in `x2_comsol_params` (step 129).
    let (p, c, data) = distance_47(0x3000_0005);
    let (mut v1, mut v2) = (HelpVector::default(), HelpVector::default());
    assert!(!dm_help_point(
        &p,
        &data,
        true,
        &mut v1,
        &view_11(),
        tolerances().accuracy
    ));
    assert!(dm_help_point(
        &c,
        &data,
        false,
        &mut v2,
        &view_11(),
        tolerances().accuracy
    ));
    assert_eq!(bits(v1.base), (0x4002_6666_6666_6666, 0x3ff1_9999_9999_999a));
    assert_eq!(bits(v2.base), (0x3fe4_cff4_04b1_d757, 0x3fdb_bff0_0642_7473));
    // The flag 0x40000 mirrors the vector of end 1 through the centre: (1.8, 1.2) projects onto the far side.
    let (_, _, mirrored) = distance_47(0x4_0000);
    assert!(dm_help_point(
        &c,
        &mirrored,
        false,
        &mut v2,
        &view_11(),
        tolerances().accuracy
    ));
    let (u, _) = gm_projected_point(Vec2::new(1.8, 1.2), &c, &globals_in(view_11()));
    assert_eq!(v2.base, u);
    // The flag 0x100000 stops the mirror, and the flag of end 0 has no effect on end 1.
    let (_, _, kept) = distance_47(0x14_0000 | 0x2_0000);
    assert!(dm_help_point(
        &c,
        &kept,
        false,
        &mut v2,
        &view_11(),
        tolerances().accuracy
    ));
    assert_eq!(bits(v2.base), (0x3fe4_cff4_04b1_d757, 0x3fdb_bff0_0642_7473));
}

#[test]
fn the_dimension_points_of_a_help_point_on_the_far_side_of_a_circle() {
    // Measured with gdb at 0x38e30e and 0x38e859 in `x2_comsol_params` (step 129): the turning point gives the antipode
    // of the near point, and `find_help_points` with the case 0 gives 3.
    let (p, c, data) = distance_47(0x3000_0005);
    let (mut h1, mut h2) = (HelpVector::default(), HelpVector::default());
    let r = get_dimension_points_with_tolerances(&p, &c, &data, 77, &mut h1, &mut h2, &view_11(), tolerances());
    assert_eq!(r, 3);
    assert_eq!(bits(h1.base), (0x4002_6666_6666_6666, 0x3ff1_9999_9999_999a));
    assert_eq!(bits(h2.base), (0x3fe3_c260_051d_b498, 0x3fdf_f13d_457b_9e40));
    // `DCM2_dm_distance` (0x395570) with no correction: m = |h2 − h1|, measured at 0xb7d94d.
    let (ok, m) = crate::measure::correct_points::dm_distance(&p, &c, &data, 77, false, 0.0, &view_11(), tolerances());
    assert!(ok);
    assert_eq!(m.to_bits(), 0x3ffc_95f1_171c_8358);
    // With no help point, the function gives the result of `get_dimension_points`.
    let plain = coincident();
    let (mut w1, mut w2) = (HelpVector::default(), HelpVector::default());
    let r = get_dimension_points_with_tolerances(&p, &c, &plain, 1, &mut w1, &mut w2, &view_11(), tolerances());
    assert_eq!(r, points_result(&p, &c, 1));
}

#[test]
#[should_panic(
    expected = "the help point at one end and a circle at the other end in DCM2_get_dimension_points \
                           (0x38e583) comes with task G.7"
)]
fn a_help_point_at_end_1_with_a_circle_at_end_0_stops() {
    let (_, c, data) = distance_47(0);
    let (mut h1, mut h2) = (HelpVector::default(), HelpVector::default());
    let _ = get_dimension_points_with_tolerances(&c, &c, &data, 77, &mut h1, &mut h2, &view_11(), tolerances());
}

#[test]
fn the_help_point_in_the_state_4_with_identity_transforms_is_the_projection() {
    let (_, c, data) = distance_47(0);
    let mut hp = HelpVector::default();
    assert!(dm_help_point(&c, &data, false, &mut hp, &view(), tolerances().accuracy));
    assert_eq!(bits(hp.base), (0x3fe4_cff4_04b1_d757, 0x3fdb_bff0_0642_7473));
}

#[test]
#[should_panic(expected = "DCM2_transform_2d::apply of DCM2_dm_help_point (0x38c995) comes with task G.7")]
fn the_help_point_with_a_translation_stops() {
    let (_, mut c, data) = distance_47(0);
    c.slots.slots[0] = crate::model::transform::Transform2d {
        tx: 1.0,
        ..crate::model::transform::Transform2d::IDENTITY
    };
    let _ = dm_help_point(
        &c,
        &data,
        false,
        &mut HelpVector::default(),
        &view(),
        tolerances().accuracy,
    );
}

#[test]
fn the_help_point_with_the_byte_applies_the_composed_transform_in_the_state_4() {
    use crate::model::transform::Transform2d;
    // Measured with gdb at 0x38c995 in `x2_comsol_points` (the first apply): the state 4, the byte +136 clear, and the
    // composed transform of the circle (the translation of slot 0, and slot 1 with −0.0).
    let (_, mut c, mut data) = distance_47(0);
    let (tx, ty) = (
        f64::from_bits(0xbf99_7505_7e29_ad30),
        f64::from_bits(0x3fd2_c6e1_dbdb_9724),
    );
    c.slots.slots[0] = Transform2d {
        tx,
        ty,
        ..Transform2d::IDENTITY
    };
    c.slots.slots[1] = Transform2d {
        offset_1: -0.0,
        offset_2: -0.0,
        s: -0.0,
        ty: -0.0,
        ..Transform2d::IDENTITY
    };
    let v = Vec2::new(1.5, 1.6);
    data.vectors[1].as_mut().expect("a help vector").new_vector(v);
    let composed = c.transform(&view());
    assert_eq!(
        [composed.c, composed.s, composed.tx, composed.ty].map(f64::to_bits),
        [0x3ff0_0000_0000_0000, 0, tx.to_bits(), ty.to_bits()]
    );
    let out = composed.apply_with_tolerance(v, view().epsilon);
    assert_eq!(bits(out), (0x3ff7_9a2b_ea07_594b, 0x3ffe_4b52_1090_7f63));
    let mut hp = HelpVector::default();
    assert!(dm_help_point_with_byte(
        &c,
        &data,
        false,
        &mut hp,
        &view(),
        tolerances().accuracy,
        false
    ));
    assert_eq!(bits(hp.base), bits(gm_projected_point(out, &c, &globals_in(view())).0));
    // A translation only in slot 1: the byte gives `transform_from_start` (slot 0, the identity), thus no apply.
    c.slots.slots[0] = Transform2d::IDENTITY;
    c.slots.slots[1] = Transform2d {
        tx: 1.0,
        ..Transform2d::IDENTITY
    };
    assert!(dm_help_point_with_byte(
        &c,
        &data,
        false,
        &mut hp,
        &view(),
        tolerances().accuracy,
        true
    ));
    assert_eq!(bits(hp.base), bits(gm_projected_point(v, &c, &globals_in(view())).0));
    assert!(dm_help_point_with_byte(
        &c,
        &data,
        false,
        &mut hp,
        &view(),
        tolerances().accuracy,
        false
    ));
    let moved = Vec2::new(2.5, 1.6);
    assert_eq!(
        bits(hp.base),
        bits(gm_projected_point(moved, &c, &globals_in(view())).0)
    );
    // The state 2 has no composition: slot 2 applies with or without the byte.
    let state_2 = ViewContext {
        state: ApplyState(2),
        ..view()
    };
    c.slots.slots[2] = c.slots.slots[1];
    for byte in [false, true] {
        assert!(dm_help_point_with_byte(
            &c,
            &data,
            false,
            &mut hp,
            &state_2,
            tolerances().accuracy,
            byte
        ));
        assert_eq!(
            bits(hp.base),
            bits(gm_projected_point(moved, &c, &globals_in(state_2)).0)
        );
    }
}

#[test]
fn a_measure_with_a_help_point_uses_the_corrected_dimension_points() {
    let (p, c) = (point(2.0, 0.0), circle(0.0, 0.0, 1.0));
    // The argument `help` takes the path of a help point at an end. The data has no help point, thus the dimension
    // points are the projections.
    let ok = |value: f64, order: bool| {
        let ends = Some((GeometryKind::POINT, GeometryKind::CIRCLE));
        let d = DimensionData::new(ConstraintKind::DISTANCE, true, value, 0, None, ends);
        let (g1, g2) = if order { (&p, &c) } else { (&c, &p) };
        dm_measures_ok_with_points(
            g1,
            g2,
            &d,
            1,
            order,
            false,
            true,
            &view(),
            RESOLUTIONS,
            Some(tolerances()),
        )
    };
    // `correct_dimension_points` of (point, circle) gives 1 for the near side. Without the order byte, the original
    // exchanges the two ends.
    assert!(ok(1.0, true));
    assert!(ok(1.0, false));
    // No dimension points agree with the value 3: the result 0.
    assert!(!ok(3.0, true));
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

fn spline_kind_geometry() -> BondGeometry<'static> {
    let mut g = point(0.0, 0.0);
    g.kind = GeometryKind::SPLINE;
    g
}

#[test]
fn the_measurable_dimensions_follow_the_masks_of_the_types() {
    let (p, c, l) = (point(0.0, 0.0), circle(0.0, 0.0, 1.0), line(0.0, 0.0, 1.0, 0.0));
    // The mask 0x300000041036 gives `true` for each pair, and a type outside the masks or more than 45 gives `false`.
    for kind in [1, 2, 4, 5, 12, 18, 44, 45] {
        assert!(dm_measurable_dimension(&p, &spline_kind_geometry(), kind));
    }
    for kind in [3, 8, 43, 46, -1] {
        assert!(!dm_measurable_dimension(&p, &c, kind));
    }
    // The types 0, 6, and 7: a spline (type bit 0x20 of the mask 0xD0070) or a pattern 17 gives `false`.
    for kind in [0, 6, 7] {
        assert!(dm_measurable_dimension(&l, &c, kind));
        assert!(!dm_measurable_dimension(&c, &spline_kind_geometry(), kind));
        let mut pattern = p;
        pattern.kind = GeometryKind(17);
        assert!(!dm_measurable_dimension(&pattern, &c, kind));
    }
}

#[test]
fn the_measure_of_a_tangent_is_the_distance_of_the_near_points() {
    let globals = crate::construct::bond::tests::globals();
    // A line and a circle: the near point on the circle is (0, 1.25), on the line (0, 0).
    let (l, c) = (line(-1.0, 0.0, 1.0, 0.0), circle(0.0, 2.0, 0.75));
    assert_eq!(dm_measure_dimension(&l, &c, 7, &globals), 1.25);
    assert_eq!(dm_measure_dimension(&c, &l, 0, &globals), 1.25);
    // The type 6 with two circles: |c1 − c2| + (r1 − r2).
    let c2 = circle(3.0, 6.0, 2.0);
    assert_eq!(dm_measure_dimension(&c, &c2, 6, &globals), 5.0 - 1.25);
}

#[test]
#[should_panic(expected = "the dimension type 2 of DCM2_dm_measure_dimension (0x38cd10) comes with task G.7")]
fn the_measure_of_a_radius_is_not_ported() {
    let globals = crate::construct::bond::tests::globals();
    let _ = dm_measure_dimension(&point(0.0, 0.0), &point(1.0, 0.0), 2, &globals);
}

/// The offset of the ellipse with the centre (188, −1), the direction (1, 0), and the radii 3 and 2, at the distance
/// 0x3FD055E6FEACAE42 (slot 129), of the API seed 21.
fn offset_ellipse() -> BondGeometry<'static> {
    BondGeometry {
        offset: Some(crate::construct::offset::OffsetCurve {
            base_kind: GeometryKind::ELLIPSE,
            base_slots: crate::model::view::TransformSlots::default(),
            distance: f64::from_bits(0x3fd0_55e6_feac_ae42),
            parent_is_base: true,
            best_code: false,
            base_curve: crate::construct::offset::BaseCurve::default(),
        }),
        ..BondGeometry::new(
            GeometryKind::OFFSET_ELLIPSE,
            GeometryValue::Ellipse {
                centre: Vec2::new(188.0, -1.0),
                direction: Vec2::new(1.0, 0.0),
                major_radius: 3.0,
                minor_radius: 2.0,
            },
        )
    }
}

/// The case 19 of `DCM2_gm_near_point` (0x5ccef0) for a point and the offset ellipse of the API seed 21, measured with
/// `gdb` (the first call with an offset ellipse, the state 0): q is the point, and the near point on the offset is
/// the near point on the base ellipse plus the offset vector.
#[test]
fn the_near_point_of_an_offset_ellipse_agrees_with_the_original() {
    let globals = crate::construct::bond::tests::globals();
    let p = Vec2::new(
        f64::from_bits(0x4067_e7d7_0229_5e77),
        f64::from_bits(0xbfea_3b2a_8bec_879a),
    );
    let (on_offset, q, failed) = gm_near_point_with_globals(&point(p.x, p.y), &offset_ellipse(), 1.0e-8, &globals);
    let bits = |v: Vec2| (v.x.to_bits(), v.y.to_bits());
    assert_eq!(bits(on_offset), (0x4067_e7d7_0229_5e77, 0xbfea_3b2a_8bec_84ff));
    assert_eq!((bits(q), failed), (bits(p), false));
    // The type 19 has no direction of its own: slot 172 gives the direction of the base ellipse.
    assert_eq!(offset_ellipse().direction(&globals.view), Vec2::new(1.0, 0.0));
}
