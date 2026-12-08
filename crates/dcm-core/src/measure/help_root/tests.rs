use super::*;
use crate::construct::bond::tests::{circle, globals, line, point};

/// The data of a constraint of the type `kind` with a help vector at the end `i` with the base `v`.
fn data_with_help(kind: ConstraintKind, i: usize, v: Vec2, kinds: (GeometryKind, GeometryKind)) -> DimensionData {
    let mut data = DimensionData::new(kind, true, 0.0, 0, None, Some(kinds));
    let k = if i == 0 { kinds.0 } else { kinds.1 };
    let mut end = VectorEnd::new(k).expect("a help vector");
    end.new_vector(v);
    data.help_points[i] = true;
    data.vectors[i] = Some(end);
    data
}

#[test]
fn the_root_of_the_test_vector_of_the_notes_is_65() {
    let root = non_minimum_distance_root(
        Vec2::new(1.0, 0.0),
        Vec2::new(2.0, 0.0),
        Vec2::ZERO,
        Vec2::new(3.0, 0.0),
        1.0e-8,
        1.0e-8,
        Some(Vec2::new(1.0, 0.0)),
    );
    assert_eq!(root, CircleRoot(65));
    // A NaN gives 0 for each compare.
    let nan = Vec2::new(f64::NAN, 0.0);
    assert_eq!(
        non_minimum_distance_root(nan, nan, nan, nan, 1.0e-8, 1.0e-8, Some(nan)),
        CircleRoot(64)
    );
}

#[test]
fn a_point_on_a_circle_with_a_help_vector_on_the_circle_gives_79() {
    // The COINCIDENT 10 of x2_comsol_circles (step 24): the point 9 and the circle 2 with the help point (−0.5, 1.1).
    // Measured with gdb at 0x2b7346: the root 79.
    let (p, c) = (point(-0.5, 1.1), circle(0.3, 1.1, 0.8));
    let data = data_with_help(
        ConstraintKind::COINCIDENT,
        1,
        Vec2::new(-0.5, 1.1),
        (GeometryKind::POINT, GeometryKind::CIRCLE),
    );
    let g = globals();
    assert_eq!(measured_circle_root_with_help(&p, &c, &data, false, &g), CircleRoot(79));
    // With `second`, g1 is the geometry of the end +40: the circle with the help point.
    assert_eq!(measured_circle_root_with_help(&c, &p, &data, true, &g), CircleRoot(86));
    // Two geometries with no radius give 0 before the help points.
    assert_eq!(measured_circle_root_with_help(&p, &p, &data, false, &g), CircleRoot(0));
}

#[test]
fn a_help_point_on_the_far_side_of_the_circle_gives_the_antipode() {
    // The DISTANCE 47 of x2_comsol_params: the point 9 and the circle 12 with the help point (0, 0), on the far side
    // of the circle. Measured with gdb at 0x2b7346 and at the returns of 0x40b020: the root 77 and the class 1.
    let (p, c) = (point(2.3, 1.1), circle(0.9, 0.6, 0.3));
    let data = data_with_help(
        ConstraintKind::DISTANCE,
        1,
        Vec2::ZERO,
        (GeometryKind::POINT, GeometryKind::CIRCLE),
    );
    let root = measured_circle_root_with_help(&p, &c, &data, false, &globals());
    assert_eq!(root, CircleRoot(77));
    // s2 = −1 and s3 = 1: the root does not measure as a minimum distance, thus the class stays 1.
    assert!(!circle_like_minimum_distance(&p, &c, root));
}

#[test]
fn a_tangent_does_not_count_the_help_point_of_an_end_with_no_radius() {
    let (p, c) = (point(2.0, 0.0), circle(0.0, 0.0, 1.0));
    let kinds = (GeometryKind::POINT, GeometryKind::CIRCLE);
    let g = globals();
    // The help point of the point end: p2 is the projection of the point onto the circle, (1, 0).
    let data = data_with_help(ConstraintKind::COINCIDENT, 0, Vec2::new(2.0, 0.0), kinds);
    assert_eq!(measured_circle_root_with_help(&p, &c, &data, false, &g), CircleRoot(95));
    // A TANGENT gives the minimum-distance root of d = 1, r1 = 0, and r2 = 1.
    let data = data_with_help(ConstraintKind::TANGENT, 0, Vec2::new(2.0, 0.0), kinds);
    assert_eq!(measured_circle_root_with_help(&p, &c, &data, false, &g), CircleRoot(1));
}

#[test]
fn the_help_point_of_a_vector_end_is_its_projection_onto_the_geometry() {
    let c = circle(0.0, 0.0, 1.0);
    let mut end = VectorEnd::new(GeometryKind::CIRCLE).expect("a help vector");
    end.new_vector(Vec2::new(-2.0, 0.0));
    let hp = vector_end_help_point(&end, &c, &globals());
    assert_eq!(hp.base, Vec2::new(-1.0, 0.0));
    // The turning point keeps the point of the circle that is nearer to the help point.
    let g = globals();
    let (mut hc, mut hp) = (hp, HelpVector::default());
    let h = hc.vector(g.view.state, true);
    circle_point_turning_point(&c, h, &point(3.0, 0.0), &mut hc, &mut hp, &g.view);
    assert_eq!((hc.base, hp.base), (Vec2::new(-1.0, 0.0), Vec2::new(3.0, 0.0)));
}

#[test]
fn the_like_minimum_distance_test_of_a_circle_reads_the_signs_of_the_root() {
    let (p, c, l) = (point(0.0, 0.0), circle(0.0, 0.0, 1.0), line((0.0, 0.0), (1.0, 0.0)));
    // A minimum-distance root gives true.
    assert!(circle_like_minimum_distance(&p, &c, CircleRoot(1)));
    // The root 79 (0x4F) has s2 = s3 = 1: a point or a line at g1 gives true.
    assert!(circle_like_minimum_distance(&p, &c, CircleRoot(79)));
    assert!(circle_like_minimum_distance(&l, &c, CircleRoot(79)));
    // The root 75 (0x4B) has s2 = 1 and s3 = −1.
    assert!(!circle_like_minimum_distance(&p, &c, CircleRoot(75)));
    // A circle g1 gives s1 + s3 = 0: the root 0x4E has s1 = −1 and s3 = 1, the root 79 has s1 = s3 = 1.
    assert!(circle_like_minimum_distance(&c, &p, CircleRoot(0x4E)));
    assert!(!circle_like_minimum_distance(&c, &p, CircleRoot(79)));
}

#[test]
#[should_panic(expected = "the help points of DCM2_dm_like_minimum_distance with a circle (0x391440)")]
fn the_like_minimum_distance_test_of_two_circles_without_the_data_stops() {
    let c = circle(0.0, 0.0, 1.0);
    let _ = circle_like_minimum_distance(&c, &c, CircleRoot(79));
}

/// The data of a TANGENT of two circles with the help vectors `v0` at the end 0 and `v1` at the end 1.
fn two_circle_data(v0: Vec2, v1: Vec2) -> DimensionData {
    let kinds = (GeometryKind::CIRCLE, GeometryKind::CIRCLE);
    let mut data = data_with_help(ConstraintKind::TANGENT, 0, v0, kinds);
    let mut end = VectorEnd::new(GeometryKind::CIRCLE).expect("a help vector");
    end.new_vector(v1);
    data.help_points[1] = true;
    data.vectors[1] = Some(end);
    data
}

#[test]
fn two_circles_measure_as_a_minimum_distance_if_the_help_points_are_at_the_near_points() {
    // The near points of the circles at (0, 0) and (3, 0) with the radius 1 are (1, 0) and (2, 0). The root 70 is not
    // a minimum-distance root, thus the help points decide.
    let (c1, c2, g) = (circle(0.0, 0.0, 1.0), circle(3.0, 0.0, 1.0), globals());
    let root = CircleRoot(70);
    let near = two_circle_data(Vec2::new(1.0, 0.0), Vec2::new(2.0, 0.0));
    assert!(circle_like_minimum_distance_with_help(&c1, &c2, root, &near, &g));
    // The help point of the circle 1 on the far side: the turning point keeps (−1, 0), which is not the near point.
    let far = two_circle_data(Vec2::new(-1.0, 0.0), Vec2::new(2.0, 0.0));
    assert!(!circle_like_minimum_distance_with_help(&c1, &c2, root, &far, &g));
    // A minimum-distance root gives true before the help points, and a point with a circle reads the signs of the root.
    assert!(circle_like_minimum_distance_with_help(
        &c1,
        &c2,
        CircleRoot(1),
        &far,
        &g
    ));
    let p = point(0.0, 0.0);
    assert_eq!(
        circle_like_minimum_distance_with_help(&p, &c1, CircleRoot(79), &far, &g),
        circle_like_minimum_distance(&p, &c1, CircleRoot(79))
    );
}

#[test]
fn a_fixed_radius_circle_gives_false_at_the_label_10_of_the_like_minimum_distance_test() {
    let mut fixed = circle(3.0, 0.0, 1.0);
    fixed.kind = GeometryKind::FIXED_RADIUS_CIRCLE;
    let data = two_circle_data(Vec2::new(1.0, 0.0), Vec2::new(2.0, 0.0));
    let g = globals();
    assert!(!circle_like_minimum_distance_with_help(
        &circle(0.0, 0.0, 1.0),
        &fixed,
        CircleRoot(70),
        &data,
        &g
    ));
    // A minimum-distance root gives true before the label 10.
    assert!(circle_like_minimum_distance_with_help(
        &circle(0.0, 0.0, 1.0),
        &fixed,
        CircleRoot(1),
        &data,
        &g
    ));
}

#[test]
fn concentric_circles_compare_the_distances_of_the_near_points_and_the_help_points() {
    // n1 − n2 and h1 − h2 have the same length: the difference is less than L.
    let n = [Vec2::new(1.0, 0.0), Vec2::new(2.0, 0.0)];
    let c = [Vec2::new(0.0, 0.0), Vec2::new(0.0, 0.0)];
    assert!(like_minimum_distance_compare(
        1.0e-8,
        c,
        n,
        [Vec2::new(0.0, 1.0), Vec2::new(0.0, 2.0)]
    ));
    assert!(!like_minimum_distance_compare(
        1.0e-8,
        c,
        n,
        [Vec2::new(0.0, 1.0), Vec2::new(0.0, 3.0)]
    ));
    // Two different centres: the help points must be at the near points.
    let apart = [Vec2::new(0.0, 0.0), Vec2::new(3.0, 0.0)];
    assert!(like_minimum_distance_compare(1.0e-8, apart, n, n));
    assert!(!like_minimum_distance_compare(
        1.0e-8,
        apart,
        n,
        [n[0], Vec2::new(2.5, 0.0)]
    ));
}

#[test]
fn a_tangent_line_and_a_circle_with_a_help_point_on_the_circle_use_the_turning_point() {
    let data = data_with_help(
        ConstraintKind::TANGENT,
        1,
        Vec2::new(0.0, 1.0),
        (GeometryKind::LINE, GeometryKind::CIRCLE),
    );
    let (c, g) = (circle(0.0, 0.0, 1.0), globals());
    // The line y = 1 touches the circle at the help point: t1 = t2 = (0, 1).
    let touching = line((0.0, 1.0), (1.0, 0.0));
    assert_eq!(
        measured_circle_root_with_help(&touching, &c, &data, false, &g),
        CircleRoot(79)
    );
    // A line through the centre: the line point is the centre, and the circle point is the normal point (0, 1) that
    // is nearer to the help point than (0, −1).
    let through = line((0.0, 0.0), (1.0, 0.0));
    assert_eq!(
        measured_circle_root_with_help(&through, &c, &data, false, &g),
        CircleRoot(105)
    );
    let (mut hc, mut hl) = (HelpVector::default(), HelpVector::default());
    hc.new_vector(Vec2::new(0.0, 1.0));
    let h = hc.vector(g.view.state, true);
    circle_line_turning_point(&c, h, &through, &mut hc, &mut hl, &g.view, g.linear);
    assert_eq!((hc.base, hl.base), (Vec2::new(0.0, 1.0), Vec2::ZERO));
    // The TANGENT 46 of x2_comsol_params (step 106): the line 2 and the circle 12 with the help point (0.9, 0.3).
    // Measured with gdb at 0x2b7346: the root 79.
    let data = data_with_help(
        ConstraintKind::TANGENT,
        1,
        Vec2::new(0.9, 0.3),
        (GeometryKind::LINE, GeometryKind::CIRCLE),
    );
    let (l, c) = (
        line((0.1, -0.05), (1.599_999_999_999_999_9, 0.35)),
        circle(0.9, 0.6, 0.3),
    );
    assert_eq!(measured_circle_root_with_help(&l, &c, &data, false, &g), CircleRoot(79));
}

/// A help vector with the base `v`.
fn help_at(v: Vec2) -> HelpVector {
    let mut h = HelpVector::default();
    h.new_vector(v);
    h
}

/// The bits of the base of a help vector.
fn base_bits(h: &HelpVector) -> (u64, u64) {
    (h.base.x.to_bits(), h.base.y.to_bits())
}

#[test]
fn the_turning_point_of_two_circles_gives_the_bits_of_the_original() {
    // The first two-circle call of `circle_turning_point` (0x5ce3b0) in `x2_comsol_circles`, measured with gdb at
    // 0x5ce6a4 (the inputs), 0x5ce98e and 0x5cea35 (the two writes), and 0x5cefd1 (the angle test passes, and the
    // signs agree).
    let bits = f64::from_bits;
    let c1 = circle(
        bits(0x3fd3_3333_3333_3333),
        bits(0x3fe9_9999_9999_999a),
        bits(0x3fe9_9999_9999_999a),
    );
    let c2 = circle(
        bits(0x4003_3333_3333_3333),
        bits(0x3fec_cccc_cccc_cccd),
        bits(0x3fe3_3333_3333_3333),
    );
    let h1 = help_at(Vec2::new(bits(0x3ff1_8956_7e50_1277), bits(0x3fe7_0d7e_0fb2_8baa)));
    let h2 = help_at(Vec2::new(bits(0x3ffc_e406_4f4b_5732), bits(0x3fea_2aaa_503f_6621)));
    let g = globals();
    let (mut out1, mut out2) = (HelpVector::default(), HelpVector::default());
    help_turning_point(&c1, &h1, &c2, &h2, &mut out1, &mut out2, &g.view, g.linear, true);
    assert_eq!(base_bits(&out1), (0x3ff1_95e4_2006_f2ec, 0x3fea_d152_adb7_84da));
    assert_eq!(base_bits(&out2), (0x3ffc_cf94_e7fa_c9ce, 0x3feb_e301_fdb6_5c5d));
    // Without option 17401 the function stops before the angle test, with the same help points.
    let (mut plain1, mut plain2) = (HelpVector::default(), HelpVector::default());
    help_turning_point(&c1, &h1, &c2, &h2, &mut plain1, &mut plain2, &g.view, g.linear, false);
    assert_eq!((plain1.base, plain2.base), (out1.base, out2.base));
    assert_eq!(ANGLE_FACTOR.to_bits(), 0x3fe6_9fbe_76c8_b439);
}

#[test]
fn the_turning_point_of_two_concentric_circles_follows_the_help_point_of_the_larger_circle() {
    let (c1, c2, g) = (circle(0.0, 0.0, 1.0), circle(0.0, 0.0, 2.0), globals());
    let h = help_at(Vec2::new(1.0, 0.0));
    let (mut out1, mut out2) = (HelpVector::default(), HelpVector::default());
    help_turning_point(&c1, &h, &c2, &h, &mut out1, &mut out2, &g.view, g.linear, true);
    assert_eq!((out1.base, out2.base), (Vec2::new(1.0, 0.0), Vec2::new(2.0, 0.0)));
    // A help point of the second circle on the other side gives the opposite direction. The first circle gets the
    // negative radius on that direction, thus its point stays at its help point.
    let h2 = help_at(Vec2::new(-1.5, 0.0));
    help_turning_point(&c1, &h, &c2, &h2, &mut out1, &mut out2, &g.view, g.linear, false);
    assert_eq!((out1.base, out2.base), (Vec2::new(1.0, 0.0), Vec2::new(-2.0, 0.0)));
}

#[test]
fn the_second_write_of_the_second_help_point_takes_the_far_point() {
    // The near points are (1, 0) and (2, 0). The two help points are above the centres, thus a · b > 0, but the
    // nearer points give p · q = −1.
    let (c1, c2, g) = (circle(0.0, 0.0, 1.0), circle(3.0, 0.0, 1.0), globals());
    let (h1, h2) = (help_at(Vec2::new(0.1, 1.0)), help_at(Vec2::new(2.9, 1.0)));
    let (mut out1, mut out2) = (HelpVector::default(), HelpVector::default());
    // Without option 17401: the nearer points, and no second write.
    help_turning_point(&c1, &h1, &c2, &h2, &mut out1, &mut out2, &g.view, g.linear, false);
    assert_eq!((out1.base, out2.base), (Vec2::new(1.0, 0.0), Vec2::new(2.0, 0.0)));
    // With option 17401, the second write (0x5cf079) gives the far point 2c2 − t2 = (4, 0): |t2 − h2| is not more
    // than |m2 − h2|.
    help_turning_point(&c1, &h1, &c2, &h2, &mut out1, &mut out2, &g.view, g.linear, true);
    assert_eq!((out1.base, out2.base), (Vec2::new(1.0, 0.0), Vec2::new(4.0, 0.0)));
}

#[test]
fn the_measured_root_of_a_circle_and_an_ellipse_gives_the_bits_of_the_original() {
    // The DISTANCE 10 of the circle 2 and the ellipse 3 of `feat_337_12` (step 10, `add_d`), with no help point.
    // Measured with gdb in `measured_circle_root` (0x2b7070): the start parameter of the projection of the centre in
    // `DCM2_ellipse_turning_point` (0x446fb0), its result, the two vectors of the help points, and the root 1.
    let g = globals();
    let c = circle(100.0, -24.8, 1.150_000_000_000_000_1);
    let e = BondGeometry::new(
        GeometryKind::ELLIPSE,
        crate::model::geometry::GeometryValue::Ellipse {
            centre: Vec2::new(103.0, -25.150_000_000_000_002),
            direction: Vec2::new(1.0, 0.0),
            major_radius: 1.5,
            minor_radius: 0.8,
        },
    );
    let bits = |v: Vec2| (v.x.to_bits(), v.y.to_bits());
    // `DCM2_gm_near_point(&q, g2, g1)`: the point on the circle g1, and q on the ellipse g2.
    let (on_circle, on_ellipse, failed) = gm_near_point_with_globals(&e, &c, g.linear, &g);
    assert!(!failed);
    let mut he = HelpParameter::new(false);
    he.base = help_parameter_of_vector(&e, on_ellipse, &g).expect("an ellipse");
    assert_eq!(he.base.to_bits(), 0x4008_5CAE_F88A_AF34, "the start parameter");
    let mut hc = HelpVector::default();
    hc.new_vector(on_circle);
    let (input, input_c, mut he_out) = (he, hc, he);
    ellipse_circle_turning_point(&e, &input, &c, &input_c, &mut he_out, &mut hc, &g);
    assert_eq!(
        he_out.base.to_bits(),
        0x4008_5CAE_F88A_AF34,
        "the parameter of the turning point"
    );
    assert_eq!(
        bits(hc.base),
        (0x4059_486B_B868_9628, 0xC039_0149_DBF6_E59E),
        "the point of the circle"
    );
    assert_eq!(
        bits(help_parameter_point(&e, &he_out, &g.view)),
        (0x4059_6071_F462_68C2, 0xC039_12B3_5F8A_1903),
        "the point of the ellipse"
    );
    let kinds = (GeometryKind::CIRCLE, GeometryKind::ELLIPSE);
    let data = DimensionData::new(ConstraintKind::DISTANCE, true, 3.16, 0, None, Some(kinds));
    assert_eq!(measured_curve_circle_root(&c, &e, &data, false, &g), CircleRoot(1));
}
