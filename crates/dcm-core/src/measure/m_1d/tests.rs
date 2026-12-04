use d3u::geom::Vec2;

use super::{dm_distance_m_1d, m_1d, m_pa_l, m_pa_p, takes_m_1d};
use crate::construct::bond::BondData;
use crate::construct::bond::tests::{circle, globals, line, point};
use crate::construct::geometry::BondGeometry;
use crate::measure::residual::dm_measured_value;
use crate::model::dimension::DimensionData;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};

/// The data of a DISTANCE between two geometries with the root `root` in the two roots.
fn distance(value: f64, g1: &BondGeometry, g2: &BondGeometry, root: i32) -> DimensionData {
    let mut d = DimensionData::new(ConstraintKind::DISTANCE, true, value, 0, None, Some((g1.kind, g2.kind)));
    d.roots = [root, root];
    d
}

#[test]
fn two_points_give_the_length_of_the_difference() {
    let (a, b) = (point(0.3, 0.1), point(1.7, -2.2));
    let (ok, m) = dm_distance_m_1d(&a, &b, &distance(1.0, &a, &b, 0), 0, globals());
    assert!(ok);
    assert_eq!(
        m.to_bits(),
        (Vec2::new(0.3, 0.1) - Vec2::new(1.7, -2.2)).length().to_bits()
    );
}

#[test]
fn a_circle_has_the_alias_of_a_point_and_gives_the_distance_of_the_centres() {
    let (a, b) = (point(0.0, 0.0), circle(3.0, 4.0, 1.0));
    assert_eq!(
        dm_distance_m_1d(&a, &b, &distance(1.0, &a, &b, 0), 0, globals()),
        (true, 5.0)
    );
}

#[test]
fn a_line_and_a_point_give_the_signed_distance_and_the_root_2_negates_it() {
    let (l, p) = (line((0.0, 1.0), (1.0, 0.0)), point(2.0, 3.5));
    // (p − q) × d = (2, 2.5) × (1, 0) = −2.5.
    assert_eq!(
        dm_distance_m_1d(&l, &p, &distance(1.0, &l, &p, 1), 0, globals()),
        (true, -2.5)
    );
    assert_eq!(
        dm_distance_m_1d(&l, &p, &distance(1.0, &l, &p, 2), 0, globals()),
        (true, 2.5)
    );
    // The point first: (g − f) × d of the line.
    assert_eq!(
        dm_distance_m_1d(&p, &l, &distance(1.0, &p, &l, 1), 0, globals()),
        (true, -2.5)
    );
}

#[test]
fn the_magnitudes_agree_with_dm_measured_value_in_their_bits() {
    let samples = [
        ((0.1, 0.7), (0.6, 0.8), (1.3, -0.4)),
        ((-2.5, 1.25), (0.28, -0.96), (0.000_000_01, 3.3)),
        ((1.0e-9, 2.0), (1.0, 0.0), (5.0, 2.000_000_003)),
    ];
    let view = globals().view;
    for ((qx, qy), (dx, dy), (px, py)) in samples {
        let (l, p) = (line((qx, qy), (dx, dy)), point(px, py));
        let (ok, m) = dm_distance_m_1d(&p, &l, &distance(1.0, &p, &l, 1), 0, globals());
        let line_value = GeometryValue::Line {
            point: l.line_base_point(&view),
            direction: l.line_direction(&view, true, true),
        };
        let point_value = GeometryValue::Point {
            position: p.value(&view),
        };
        let expected = dm_measured_value(ConstraintKind::DISTANCE, &point_value, &line_value, 1.0e-11);
        assert!(ok);
        assert_eq!(Some(m.abs().to_bits()), expected.map(f64::to_bits));
    }
}

#[test]
fn two_parallel_lines_give_the_distance_and_two_other_lines_give_no_value() {
    let (a, b) = (line((0.0, 0.0), (1.0, 0.0)), line((5.0, 2.0), (-1.0, 0.0)));
    assert!(takes_m_1d(&a, &b, &distance(1.0, &a, &b, 7), 7));
    // (pb − pa) × da = (5, 2) × (1, 0) = −2.
    assert_eq!(
        dm_distance_m_1d(&a, &b, &distance(1.0, &a, &b, 1), 7, globals()),
        (true, -2.0)
    );
    let c = line((3.0, 4.0), (0.0, 1.0));
    assert_eq!(
        dm_distance_m_1d(&a, &c, &distance(1.0, &a, &c, 1), 1, globals()),
        (false, 5.0)
    );
}

#[test]
fn the_order_byte_at_0_exchanges_the_two_lines() {
    let (a, b) = (line((0.0, 0.0), (1.0, 0.0)), line((5.0, 2.0), (1.0, 0.0)));
    let mut bond = BondData::with_root(
        Some(a),
        Some(b),
        Some(distance(1.0, &a, &b, 1)),
        true,
        0,
        0.0,
        globals(),
    );
    assert_eq!(m_1d(&bond), (true, -2.0));
    bond.order = false;
    assert_eq!(m_1d(&bond), (true, 2.0));
}

#[test]
fn the_root_0_with_no_help_point_or_two_lines_takes_the_path() {
    let (p, c) = (point(0.0, 0.0), circle(1.0, 0.0, 1.0));
    let mut d = distance(1.0, &p, &c, 0);
    assert!(takes_m_1d(&p, &c, &d, 0));
    assert!(!takes_m_1d(&p, &c, &d, 77));
    d.help_points = [false, true];
    assert!(!takes_m_1d(&p, &c, &d, 0));
}

/// `DCM2_m_p_pa`: a point above an ellipse with no help point. The near point of the ellipse is its top, and the value
/// is the signed distance along the normal of the tangent at that point.
#[test]
fn a_point_and_an_ellipse_give_the_signed_distance_to_the_near_point() {
    let p = point(0.0, 3.0);
    let e = BondGeometry {
        copy: true,
        ..BondGeometry::new(
            GeometryKind::ELLIPSE,
            GeometryValue::Ellipse {
                centre: Vec2::new(0.0, 0.0),
                direction: Vec2::new(1.0, 0.0),
                major_radius: 3.0,
                minor_radius: 1.0,
            },
        )
    };
    let (ok, m) = dm_distance_m_1d(&p, &e, &distance(1.0, &p, &e, 0), 0, globals());
    assert!(ok);
    assert!((m - 2.0).abs() < 1.0e-12, "{m}");
    let (ok, m) = dm_distance_m_1d(&point(0.0, 0.5), &e, &distance(1.0, &p, &e, 0), 0, globals());
    assert!(ok);
    assert!((m + 0.5).abs() < 1.0e-12, "a point inside gives a negative value: {m}");
}

#[test]
#[should_panic(expected = "DCM2_m_l_pa (0x78a950) of DCM2_m_1d comes with task B.3")]
fn the_other_curve_cases_stop() {
    let l = line((0.0, 0.0), (1.0, 0.0));
    let e = BondGeometry::new(
        GeometryKind::ELLIPSE,
        GeometryValue::Point {
            position: Vec2::new(1.0, 0.0),
        },
    );
    let _ = dm_distance_m_1d(&l, &e, &distance(1.0, &l, &e, 0), 0, globals());
}

/// `DCM2_m_pa_l` with no dimension data stops: the original reads the data with no check.
#[test]
#[should_panic(expected = "DCM2_m_pa_l (0x78b240) of a bond with no dimension data")]
fn m_pa_l_with_no_dimension_data_stops() {
    let l = line((0.0, 2.0), (1.0, 0.0));
    let e = BondGeometry::new(
        GeometryKind::ELLIPSE,
        GeometryValue::Ellipse {
            centre: Vec2::new(0.0, 0.0),
            direction: Vec2::new(1.0, 0.0),
            major_radius: 3.0,
            minor_radius: 1.0,
        },
    );
    let mut bond = BondData::with_root(Some(e), Some(l), None, true, 0, 0.0, globals());
    let _ = m_pa_l(&mut bond);
}

/// `DCM2_m_pa_p` with no dimension data stops: the original reads the data with no check.
#[test]
#[should_panic(expected = "DCM2_m_pa_p (0x789f80) of a bond with no dimension data")]
fn m_pa_p_with_no_dimension_data_stops() {
    let p = point(0.0, 0.0);
    let e = BondGeometry::new(
        GeometryKind::ELLIPSE,
        GeometryValue::Ellipse {
            centre: Vec2::new(0.0, 0.0),
            direction: Vec2::new(1.0, 0.0),
            major_radius: 3.0,
            minor_radius: 1.0,
        },
    );
    let mut bond = BondData::with_root(Some(e), Some(p), None, true, 0, 0.0, globals());
    let _ = m_pa_p(&mut bond);
}
