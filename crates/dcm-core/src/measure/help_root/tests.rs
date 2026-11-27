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
fn the_like_minimum_distance_test_of_two_circles_stops() {
    let c = circle(0.0, 0.0, 1.0);
    let _ = circle_like_minimum_distance(&c, &c, CircleRoot(79));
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

#[test]
#[should_panic(expected = "DCM2_gm_turning_point (0x5cf0e0) with help points of the geometry types 2 and 2")]
fn the_turning_point_of_two_circles_with_help_points_stops() {
    let data = data_with_help(
        ConstraintKind::TANGENT,
        1,
        Vec2::new(0.0, 1.0),
        (GeometryKind::CIRCLE, GeometryKind::CIRCLE),
    );
    let _ = measured_circle_root_with_help(&circle(0.0, 3.0, 2.0), &circle(0.0, 0.0, 1.0), &data, false, &globals());
}
