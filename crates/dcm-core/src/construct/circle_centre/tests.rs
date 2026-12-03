use d3u::geom::Vec2;

use super::*;
use crate::construct::bond::tests::globals;
use crate::model::dimension::DimensionData;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::ConstraintKind;
use crate::model::transform::Scale;

/// The ty of the propagation average of the measured compute of `c8_radius_drag` in the state 4.
const AVERAGE_TY: u64 = 0xBFB9_9999_9999_99A0;

fn point(x: f64, y: f64) -> BondGeometry<'static> {
    BondGeometry::new(
        GeometryKind::POINT,
        GeometryValue::Point {
            position: Vec2::new(x, y),
        },
    )
}

/// The COINCIDENT bond of the measured compute in the state 4: the circle (0.05, 0) with the radius 2.4 after the
/// propagation average in slot 0, the point (1.5, 2) as the partner, the root argument 1, and no order.
fn bond() -> BondData<'static> {
    let mut circle = BondGeometry::new(
        GeometryKind::CIRCLE,
        GeometryValue::Circle {
            centre: Vec2::new(0.05, 0.0),
            radius: 2.4,
        },
    );
    circle.slots.slots[0].set_translation(Vec2::new(0.0, f64::from_bits(AVERAGE_TY)));
    let data = DimensionData::new(
        ConstraintKind::COINCIDENT,
        true,
        0.0,
        0,
        None,
        Some((GeometryKind::POINT, GeometryKind::CIRCLE)),
    );
    BondData::with_root(
        Some(circle),
        Some(point(1.5, 2.0)),
        Some(data),
        false,
        1,
        0.0,
        globals(),
    )
}

#[test]
fn a_radius_is_valid_from_the_linear_resolution() {
    assert!(valid_radius(1.0, 1.0e-8));
    assert!(valid_radius(f64::NAN, 1.0e-8));
    assert!(!valid_radius(-1.0, 1.0e-8));
}

#[test]
#[should_panic(expected = "allow_zero_radius) (0x5d5a20) comes with task G.7")]
fn a_zero_radius_asks_the_frustum() {
    let _ = valid_radius(0.0, 1.0e-8);
}

/// The answer of `allow_zero_radius` decides only for a radius between −L and L, and only there the function asks.
#[test]
fn valid_radius_with_asks_only_for_a_radius_near_zero() {
    for answer in [true, false] {
        assert_eq!(valid_radius_with(0.0, 1.0e-8, || answer), answer);
    }
    assert!(valid_radius_with(1.0, 1.0e-8, || panic!(
        "no question for the radius 1"
    )));
    assert!(!valid_radius_with(-1.0, 1.0e-8, || panic!(
        "no question for the radius -1"
    )));
}

#[test]
fn then_offset_1_adds_the_change_of_the_radius() {
    let mut t = Transform2d::IDENTITY;
    t.offset_1 = 0.25;
    then_offset_1(&mut t, 0.5);
    assert_eq!(t.offset_1, 0.75);
}

#[test]
#[should_panic(expected = "then_offset_1 of a scaled transform (0xb18ac0) comes with task B.5")]
fn then_offset_1_of_a_scaled_transform_is_not_ported() {
    let mut t = Transform2d {
        scale: Scale::Iso(2.0),
        ..Transform2d::IDENTITY
    };
    then_offset_1(&mut t, 0.5);
}

#[test]
fn the_circle_moves_to_the_centre_and_the_point() {
    let b = bond();
    let mut t = Transform2d::IDENTITY;
    assert_eq!(t_c_cp_1d(&point(0.0, 0.0), false, &b, &mut t), TStatus::Exact);
    // The measured T of `c8_radius_drag` in the state 4: the radius 2.5 − 2.4, and the centre to (0, 0).
    assert_eq!(t.offset_1.to_bits(), 0x3FB9_9999_9999_99A0);
    assert_eq!(t.tx.to_bits(), 0xBFA9_9999_9999_999A);
    assert_eq!(t.ty.to_bits(), 0x3FB9_9999_9999_99A0);
    assert_eq!((t.c, t.s, t.offset_2), (1.0, 0.0, 0.0));
    // The measure of the moved circle agrees with the COINCIDENT, as `DCM2_circle_centre_radius` measures it.
    let mut moved = b;
    let view = *b.view();
    let mut circle = *b.moving();
    circle.apply_transform(&t, &view);
    moved.load_geom(circle, false);
    assert!(!measures_ok(&b, true));
    assert!(measures_ok(&moved, true));
}

/// A transform of kind 0 from the bits of its offset 1, c, s, tx, and ty.
fn transform(o1: u64, c: u64, s: u64, tx: u64, ty: u64) -> Transform2d {
    Transform2d {
        offset_1: f64::from_bits(o1),
        c: f64::from_bits(c),
        s: f64::from_bits(s),
        tx: f64::from_bits(tx),
        ty: f64::from_bits(ty),
        ..Transform2d::IDENTITY
    }
}

#[test]
fn the_jiggled_pass_moves_the_circle_to_the_jiggled_point() {
    // The measured first compute of `c8_radius_drag` in the state 5, which reads slot 2 after slot 1. Slot 1 of each
    // geometry holds negative zeros.
    let negative_zeros = transform(1 << 63, 0x3FF0_0000_0000_0000, 1 << 63, 0, 1 << 63);
    let mut b = bond();
    b.globals.view.state = crate::model::view::ApplyState(5);
    let view = *b.view();
    if let Some(circle) = b.moving.as_mut() {
        circle.slots = Default::default();
        circle.slots.slots[1] = negative_zeros;
        circle.slots.slots[2] = transform(
            0x3F53_B34B_BD89_C000,
            0x3FEF_FFFF_FBCF_5164,
            0x3F20_603B_D285_CD2D,
            0x3F58_2CED_B4BE_5B8C,
            0xBFB9_20B4_210F_AD3E,
        );
    }
    let mut q = point(1.5, 2.1);
    q.slots.slots[1] = negative_zeros;
    q.slots.slots[2] = transform(
        0,
        0x3FEF_FFFF_FF0A_A448,
        0x3F0F_53EC_E1B4_E80D,
        0x3F47_1F6C_876A_2DFD,
        0xBFB9_93B9_CD15_42E5,
    );
    b.load_geom_f(q);
    let mut centre = point(0.0, 0.0);
    centre.slots.slots[1] = negative_zeros;
    // The help point of the partner is the jiggled point, and the radius is its distance to (0, 0).
    let (mut on_circle, mut on_partner) = (HelpVector::default(), HelpVector::default());
    let mut copy = b;
    let mut moved = *b.moving();
    let mut shift = Transform2d::IDENTITY;
    shift.then_translate(centre.value(&view) - moved.value(&view));
    moved.apply_transform(&shift, &view);
    copy.load_geom(BondGeometry { copy: true, ..moved }, false);
    assert!(get_help_points(&copy, &mut on_circle, &mut on_partner));
    let p = on_partner.vector(view.state, true);
    assert_eq!(
        (p.x.to_bits(), p.y.to_bits()),
        (0x3FF8_0367_8088_9C74, 0x4000_0000_0000_0000)
    );
    assert_eq!(p.length().to_bits(), 0x4004_0105_7F39_A415);
    let mut t = Transform2d::IDENTITY;
    assert_eq!(t_c_cp_1d(&centre, false, &b, &mut t), TStatus::Exact);
    assert_eq!(t.offset_1.to_bits(), 0x3FB9_6B7C_51D7_F540);
    assert_eq!(t.tx.to_bits(), 0xBFAA_5B01_03E5_672C);
    assert_eq!(t.ty.to_bits(), 0x3FB9_211C_EF5B_56FD);
}

#[test]
fn a_bond_with_no_dimension_data_measures_ok() {
    let b = BondData {
        dimension: None,
        ..bond()
    };
    assert!(measures_ok(&b, true));
}

#[test]
fn the_help_points_of_a_bond_with_no_order_take_the_partner_first() {
    let b = bond();
    let (mut on_circle, mut on_partner) = (HelpVector::default(), HelpVector::default());
    assert!(get_help_points(&b, &mut on_circle, &mut on_partner));
    assert_eq!(on_partner.base, Vec2::new(1.5, 2.0));
    let view = *b.view();
    assert_eq!(on_partner.vector(view.state, true), Vec2::new(1.5, 2.0));
}

#[test]
#[should_panic(expected = "the centre that is the partner in DCM2_t_c_cp_1d (0x2e4200) comes with task G.7")]
fn the_centre_that_is_the_partner_is_not_ported() {
    let mut t = Transform2d::IDENTITY;
    let _ = t_c_cp_1d(&point(1.5, 2.0), true, &bond(), &mut t);
}

#[test]
#[should_panic(expected = "the alignment of DCM2_t_c_cp_1d (0x2e401a) comes with task G.7")]
fn a_specified_alignment_is_not_ported() {
    let mut b = bond();
    if let Some(d) = b.dimension.as_mut() {
        d.flags |= crate::model::dimension::flags::ALIGNMENT_SPECIFIED;
    }
    let mut t = Transform2d::IDENTITY;
    let _ = t_c_cp_1d(&point(0.0, 0.0), false, &b, &mut t);
}
