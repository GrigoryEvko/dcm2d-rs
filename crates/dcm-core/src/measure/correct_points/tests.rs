use super::*;
use crate::model::geometry::GeometryValue;
use crate::model::view::ApplyState;

/// The view of the state 4 with the default resolutions of the manager.
fn view() -> ViewContext {
    ViewContext {
        state: ApplyState(4),
        angular: 1.0e-11,
        epsilon: 10.0 * f64::EPSILON,
        renorm: false,
    }
}

/// L of the manager, and an accuracy.
const TOL: PointTolerances = PointTolerances {
    linear: 1.0e-8,
    accuracy: 1.0e-9,
    prepare_undone: false,
    circle_help_points: true,
};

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

fn line(x: f64, y: f64, dx: f64, dy: f64) -> BondGeometry<'static> {
    BondGeometry::new(
        GeometryKind::LINE,
        GeometryValue::Line {
            point: Vec2::new(x, y),
            direction: Vec2::new(dx, dy),
        },
    )
}

/// The data of a constraint of a type between two geometries.
fn data(kind: ConstraintKind, value: f64, g1: GeometryKind, g2: GeometryKind) -> DimensionData {
    DimensionData::new(kind, true, value, 0, None, Some((g1, g2)))
}

/// A help vector with a base vector.
fn help(x: f64, y: f64) -> HelpVector {
    let mut h = HelpVector::default();
    h.new_vector(Vec2::new(x, y));
    h
}

#[test]
fn the_reference_vector_uses_the_centres_for_coincident_points() {
    let (t1, t2) = (1.0e-8, 1.0e-6);
    let o = Vec2::ZERO;
    // Separate help points: their direction.
    let r = hp_ref_vector(Vec2::new(3.0, 0.0), o, Vec2::new(1.0, 0.0), Vec2::new(5.0, 5.0), t1, t2);
    assert_eq!(r, Vec2::new(1.0, 0.0));
    // Coincident help points and coincident centres: the direction from the first centre.
    let a = Vec2::new(1.0, 1.0);
    let r = hp_ref_vector(a, a, o, Vec2::new(0.0, 1.0e-9), t1, t2);
    assert_eq!(r, a.normalised());
    // Coincident help points and separate centres: the direction of the centres.
    let r = hp_ref_vector(a, a, Vec2::new(0.0, 2.0), o, t1, t2);
    assert_eq!(r, Vec2::new(0.0, 1.0));
}

#[test]
fn the_roots_agree_with_the_reference_vector_or_its_opposite() {
    let (h1, h2, c2) = (Vec2::new(2.0, 0.0), Vec2::new(1.0, 0.0), Vec2::ZERO);
    // The point is outside the circle: the root 1 (−1, 1, 1) agrees, the root 2 (1, −1, −1) agrees with −r.
    assert_eq!(dm_equal_roots(h1, h2, h1, c2, 1, 2, TOL.linear, TOL.accuracy), 0);
    assert_eq!(dm_equal_roots(h1, h2, h1, c2, 2, 2, TOL.linear, TOL.accuracy), 1);
    // The help point on the far side of the circle: the root 1 agrees with −r only.
    let far = Vec2::new(-1.0, 0.0);
    assert_eq!(dm_equal_roots(h1, far, h1, c2, 1, 2, TOL.linear, TOL.accuracy), 1);
    // The mask 0 always agrees.
    assert_eq!(dm_equal_roots(h1, far, h1, c2, 1, 0, TOL.linear, TOL.accuracy), 0);
}

#[test]
fn the_search_mirrors_the_help_points_of_the_circles() {
    let (p, c) = (point(2.0, 0.0), circle(0.0, 0.0, 1.0));
    let (mut h1, mut h2) = (help(2.0, 0.0), help(1.0, 0.0));
    assert_eq!(find_help_points(&p, &c, 1, &mut h1, &mut h2, 1, &view(), TOL), 3);
    // The case 2 needs a circle g1, and the case 3 the bit 0x10 of the root.
    assert_eq!(find_help_points(&p, &c, 1, &mut h1, &mut h2, 2, &view(), TOL), 1);
    assert_eq!(find_help_points(&p, &c, 1, &mut h1, &mut h2, 3, &view(), TOL), 1);
    assert_eq!(h2.base, Vec2::new(1.0, 0.0));
    // The case 6 mirrors h2 and keeps the mirror.
    assert_eq!(find_help_points(&p, &c, 1, &mut h1, &mut h2, 6, &view(), TOL), 2);
    assert_eq!(h2.base, Vec2::new(-1.0, 0.0));
    // Two points always agree.
    let q = point(0.0, 0.0);
    assert_eq!(find_help_points(&p, &q, 1, &mut h1, &mut h2, 4, &view(), TOL), 3);
}

#[test]
fn the_ends_of_points_lines_and_circles_give_0() {
    assert_eq!(check_ends(&point(0.0, 0.0), &circle(0.0, 0.0, 1.0), 0.0, TOL.linear), 0);
    assert_eq!(
        check_ends(&line(0.0, 0.0, 1.0, 0.0), &point(0.0, 0.0), 0.0, TOL.linear),
        0
    );
    assert!(gm_has_two_sides(GeometryKind::CIRCLE));
    assert!(!gm_has_two_sides(GeometryKind::FIXED_RADIUS_CIRCLE));
    assert!(!gm_has_two_sides(GeometryKind::POINT));
    assert!(gm_has_two_sides(GeometryKind(20)));
    // An ellipse with no extension has no parametric limits.
    let ellipse = BondGeometry::new(
        GeometryKind::ELLIPSE,
        GeometryValue::Ellipse {
            centre: Vec2::ZERO,
            direction: Vec2::new(1.0, 0.0),
            major_radius: 2.0,
            minor_radius: 1.0,
        },
    );
    assert_eq!(check_ends(&point(0.0, 0.0), &ellipse, 0.0, TOL.linear), 0);
}

#[test]
#[should_panic(expected = "the ends of a curve of the type")]
fn the_ends_of_a_curve_stop() {
    let curve = BondGeometry::new(GeometryKind::SPLINE, GeometryValue::Point { position: Vec2::ZERO });
    let _ = check_ends(&point(0.0, 0.0), &curve, 0.0, TOL.linear);
}

#[test]
fn the_correction_finds_the_far_side_of_a_circle() {
    let (p, c) = (point(2.0, 0.0), circle(0.0, 0.0, 1.0));
    let d = data(ConstraintKind::DISTANCE, 3.0, GeometryKind::POINT, GeometryKind::CIRCLE);
    let (mut h1, mut h2) = (HelpVector::default(), HelpVector::default());
    // The near side agrees at the first test.
    let r = correct_dimension_points(&p, &c, &d, 1, 1.0, &mut h1, &mut h2, &view(), TOL);
    assert_eq!((r, h2.base), (1, Vec2::new(1.0, 0.0)));
    // The case 6 mirrors h2 to the far side, with the sign −1.
    let r = correct_dimension_points(&p, &c, &d, 1, -3.0, &mut h1, &mut h2, &view(), TOL);
    assert_eq!((r, h2.base), (-1, Vec2::new(-1.0, 0.0)));
    // No dimension points agree with the target 3.
    let (mut h1, mut h2) = (HelpVector::default(), HelpVector::default());
    let r = correct_dimension_points(&p, &c, &d, 1, 3.0, &mut h1, &mut h2, &view(), TOL);
    assert_eq!((r, h2.base), (0, Vec2::ZERO));
}

#[test]
fn the_distance_of_a_point_and_a_circle() {
    let (p, c) = (point(2.0, 0.0), circle(0.0, 0.0, 1.0));
    let d = data(ConstraintKind::DISTANCE, 3.0, GeometryKind::POINT, GeometryKind::CIRCLE);
    assert_eq!(dm_distance(&p, &c, &d, 1, true, 1.0, &view(), TOL), (true, 1.0));
    // The correction fails: the improved dimension points measure the near side.
    assert_eq!(dm_distance(&p, &c, &d, 1, true, 3.0, &view(), TOL), (true, 1.0));
    // The circle first.
    let d = data(ConstraintKind::DISTANCE, 1.0, GeometryKind::CIRCLE, GeometryKind::POINT);
    assert_eq!(dm_distance(&c, &p, &d, 1, true, 1.0, &view(), TOL), (true, 1.0));
}

#[test]
fn the_tangent_of_a_circle_and_a_line() {
    let x = line(0.0, 0.0, 1.0, 0.0);
    let d = data(ConstraintKind::TANGENT, 0.0, GeometryKind::CIRCLE, GeometryKind::LINE);
    assert_eq!(
        dm_distance(&circle(0.0, 2.0, 2.0), &x, &d, 1, true, 0.0, &view(), TOL),
        (true, 0.0)
    );
    // A gap of 1: the plain dimension points measure it.
    assert_eq!(
        dm_distance(&circle(0.0, 3.0, 2.0), &x, &d, 1, true, 0.0, &view(), TOL),
        (true, 1.0)
    );
    // Two circles that touch on the outside.
    let d = data(ConstraintKind::TANGENT, 0.0, GeometryKind::CIRCLE, GeometryKind::CIRCLE);
    let (a, b) = (circle(0.0, 0.0, 1.0), circle(3.0, 0.0, 2.0));
    assert_eq!(dm_distance(&a, &b, &d, 1, true, 0.0, &view(), TOL), (true, 0.0));
}

/// The cases 4, 5, and 7 of two circles, and the undo of the case 4. The expected values come from the reading of the
/// code (0x38a0b0), not from a measure of the original.
#[test]
fn the_cases_of_two_circles_mirror_and_undo() {
    let (a, b) = (circle(0.0, 0.0, 1.0), circle(5.0, 0.0, 1.0));
    let (mut h1, mut h2) = (help(1.0, 0.0), help(4.0, 0.0));
    // The root 0x58 has the signs (−1, −1, −1) and the bits 0x18. The case 4 mirrors h1 and h2, the test gives 2,
    // and the case mirrors them again.
    assert_eq!(find_help_points(&a, &b, 0x58, &mut h1, &mut h2, 4, &view(), TOL), 1);
    assert_eq!((h1.base, h2.base), (Vec2::new(1.0, 0.0), Vec2::new(4.0, 0.0)));
    // The case 5 mirrors h1 and keeps the mirror.
    assert_eq!(find_help_points(&a, &b, 0x58, &mut h1, &mut h2, 5, &view(), TOL), 2);
    assert_eq!(h1.base, Vec2::new(-1.0, 0.0));
    // The case 7 mirrors h1 again.
    assert_eq!(find_help_points(&a, &b, 0x58, &mut h1, &mut h2, 7, &view(), TOL), 1);
    assert_eq!((h1.base, h2.base), (Vec2::new(1.0, 0.0), Vec2::new(4.0, 0.0)));
}

/// A point in a fixed-radius circle, which has no two sides: the result 2 starts the two loops of the search. The
/// first loop finds no 3, and the case 6 keeps h2 on the far side. The case 1 of the second loop gives 2. The
/// expected values come from the reading of the code (0x38ed50), not from a measure of the original.
#[test]
fn the_improved_points_search_the_cases_for_a_fixed_radius_circle() {
    let p = point(0.5, 0.0);
    let c = BondGeometry::new(
        GeometryKind::FIXED_RADIUS_CIRCLE,
        GeometryValue::Circle {
            centre: Vec2::ZERO,
            radius: 1.0,
        },
    );
    let d = data(
        ConstraintKind::DISTANCE,
        1.5,
        GeometryKind::POINT,
        GeometryKind::FIXED_RADIUS_CIRCLE,
    );
    let (mut h1, mut h2) = (HelpVector::default(), HelpVector::default());
    let r = get_improved_dimension_points(&p, &c, &d, 1, &mut h1, &mut h2, &view(), TOL);
    assert_eq!((r, h1.base, h2.base), (2, Vec2::new(0.5, 0.0), Vec2::new(-1.0, 0.0)));
    // A circle has two sides: the result 2 stays, with the near points.
    let c = circle(0.0, 0.0, 1.0);
    let (mut h1, mut h2) = (HelpVector::default(), HelpVector::default());
    let r = get_improved_dimension_points(&p, &c, &d, 1, &mut h1, &mut h2, &view(), TOL);
    assert_eq!((r, h2.base), (2, Vec2::new(1.0, 0.0)));
}

/// The readout branch (0x395700): the plain dimension points, no correction, and the sign 2·(n ≠ 2) − 1.
#[test]
fn the_readout_bit_uses_the_plain_points_with_no_correction() {
    let (p, c) = (point(2.0, 0.0), circle(0.0, 0.0, 1.0));
    let mut d = data(ConstraintKind::DISTANCE, 3.0, GeometryKind::POINT, GeometryKind::CIRCLE);
    d.flags |= DATA_HELP_POINTS;
    let (mut t1, mut t2) = (HelpVector::default(), HelpVector::default());
    let n = get_dimension_points_with_tolerances(&p, &c, &d, 1, &mut t1, &mut t2, &view(), TOL);
    let length = (t2.vector(view().state, true) - t1.vector(view().state, true)).length();
    let m = if n == 2 { -length } else { length };
    assert!(n != 0 && length > 0.0);
    // The target 7 does not come back: the readout branch does not correct the points.
    assert_eq!(dm_distance(&p, &c, &d, 1, true, 7.0, &view(), TOL), (true, m));
    assert_eq!(dm_distance(&p, &c, &d, 1, false, 0.0, &view(), TOL), (true, m));
}

/// The readout points (0x395280 and 0x395700) are the plain dimension points of `DCM2_get_dimension_points`, with no
/// correction: the point itself and the near side of the circle for the root 1.
#[test]
fn the_readout_points_are_the_plain_dimension_points() {
    let (p, c) = (point(2.0, 0.0), circle(0.0, 0.0, 1.0));
    let mut d = data(ConstraintKind::DISTANCE, 3.0, GeometryKind::POINT, GeometryKind::CIRCLE);
    d.flags |= DATA_HELP_POINTS;
    let (mut t1, mut t2) = (HelpVector::default(), HelpVector::default());
    let n = get_dimension_points_with_tolerances(&p, &c, &d, 1, &mut t1, &mut t2, &view(), TOL);
    let points = readout_dimension_points(&p, &c, &d, 1, &view(), TOL);
    assert_eq!(points, Some((n, [Vec2::new(2.0, 0.0), Vec2::new(1.0, 0.0)])));
}

#[test]
#[should_panic(expected = "DCM2_m_1d of DCM2_dm_distance (0x395570) for the root 0 or two lines")]
fn the_root_0_needs_the_m_1d_measure() {
    let d = data(ConstraintKind::DISTANCE, 1.0, GeometryKind::POINT, GeometryKind::CIRCLE);
    let _ = dm_distance(&point(2.0, 0.0), &circle(0.0, 0.0, 1.0), &d, 0, true, 1.0, &view(), TOL);
}
