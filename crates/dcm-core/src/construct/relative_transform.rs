//! The roots of a bond of an equal relative transform star (task B.4, part v): the cases 64
//! (`EQUAL_RELATIVE_TRANSFORM_END`) and 65 (`EQUAL_RELATIVE_TRANSFORM_CEN`) of
//! `DCM2_geometry_solver::root_from_one_three_ended` (0x58bf00).

use super::bond::BondData;
use crate::model::kinds::GeometryKind;

/// Panic for a root function that this port does not have yet.
fn not_ported(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) comes with task {task}")
}

/// The cases 64 and 65 of `root_from_one_three_ended` (0x58bf00). The type of the partner (`gm_type_f`) selects the
/// root function. O(1).
///
/// | Type | 0, 2, 12 | 1 | 3 | 4 thru 6, 18, 19, 21 | other |
/// |---|---|---|---|---|---|
/// | 64 | [`r_p_p_rt`] | `DCM2_r_l_l_rt` | `DCM2_r_e_e_rt` | `DCM2_r_pa_pa_rt` | −1 |
/// | 65 | [`r_rt_p_p`] | `DCM2_r_rt_l_l` | `DCM2_r_rt_e_e` | `DCM2_r_rt_pa_pa` | −1 |
///
/// # Panics
///
/// For a type other than 64 or 65, and for the root functions of the lines, the ellipses, and the curves (task B.4).
pub fn root_of_ert_star(b: &mut BondData) -> i32 {
    let partner = b.gm_type_f().0;
    match (b.kind.0, partner) {
        (64, 0 | 2 | 12) => r_p_p_rt(b),
        (65, 0 | 2 | 12) => r_rt_p_p(b),
        (64, 1) => not_ported("DCM2_r_l_l_rt", 0x94_8fb0, "B.4"),
        (65, 1) => not_ported("DCM2_r_rt_l_l", 0x94_9170, "B.4"),
        (64, 3) => not_ported("DCM2_r_e_e_rt", 0x94_9020, "B.4"),
        (65, 3) => not_ported("DCM2_r_rt_e_e", 0x94_91e0, "B.4"),
        (64, 4..=6 | 18 | 19 | 21) => not_ported("DCM2_r_pa_pa_rt", 0x94_9090, "B.4"),
        (65, 4..=6 | 18 | 19 | 21) => not_ported("DCM2_r_rt_pa_pa", 0x94_9250, "B.4"),
        (64 | 65, _) => -1,
        (kind, _) => panic!("root_of_ert_star (0x58bf00) of the bond type {kind}, which is not 64 or 65"),
    }
}

/// `DCM2_r_p_p_rt(b)` (0x948f40): the root is 1 if the alias (slot 3) of the geometry that moves (+0) is not 0, else 0.
/// `set_root` writes it, and the function gives it. O(1).
///
/// With an alias that is not 0, the original also calls slot 114 of the geometry one or two times. The point, the
/// circle, and the fixed-radius circle have the alias 0 (`DCM2_point::alias`, 0x5b07b0), which the measure with `gdb`
/// in `p4_relative_transform` gives for each call.
///
/// # Panics
///
/// If the bond has no geometry that moves, or for an alias that is not 0 (the slot 114 calls, task B.4).
pub fn r_p_p_rt(b: &mut BondData) -> i32 {
    let alias = b
        .moving
        .expect("DCM2_r_p_p_rt (0x948f40) needs the geometry +0")
        .alias();
    root_of_alias(b, alias, 0x94_8f40)
}

/// `DCM2_r_rt_p_p(b)` (0x949100): the root is 1 if the alias (slot 3) of the partner (+8) is not 0, else 0. `set_root`
/// writes it, and the function gives it. O(1).
///
/// # Panics
///
/// If the bond has no partner, or for an alias that is not 0 (the slot 114 calls, task B.4).
pub fn r_rt_p_p(b: &mut BondData) -> i32 {
    let alias = b.fixed.expect("DCM2_r_rt_p_p (0x949100) needs the geometry +8").alias();
    root_of_alias(b, alias, 0x94_9100)
}

/// The common body of [`r_p_p_rt`] and [`r_rt_p_p`] at `address`. O(1).
fn root_of_alias(b: &mut BondData, alias: GeometryKind, address: u32) -> i32 {
    if alias != GeometryKind::POINT {
        not_ported(
            "the slot 114 calls of a root of an equal relative transform",
            address,
            "B.4",
        );
    }
    b.set_root(0);
    0
}

#[cfg(test)]
mod tests {
    use d3u::geom::Vec2;

    use super::root_of_ert_star;
    use crate::construct::bond::BondData;
    use crate::construct::bond::tests::globals;
    use crate::construct::geometry::BondGeometry;
    use crate::model::geometry::GeometryValue;
    use crate::model::kinds::{ConstraintKind, GeometryKind};
    use crate::model::view::TransformSlots;

    fn point(x: f64, y: f64) -> BondGeometry<'static> {
        BondGeometry {
            kind: GeometryKind::POINT,
            value: GeometryValue::Point {
                position: Vec2::new(x, y),
            },
            slots: TransformSlots::default(),
            copy: false,
            frustum: None,
            spline: None,
            offset: None,
            conic: None,
            parametric: None,
            copy_parametric: None,
            identity: None,
        }
    }

    #[test]
    fn the_roots_of_two_points_are_0_and_the_local_root_becomes_0() {
        for kind in [
            ConstraintKind::EQUAL_RELATIVE_TRANSFORM_END,
            ConstraintKind::EQUAL_RELATIVE_TRANSFORM_CEN,
        ] {
            let mut b = BondData::new(
                Some(point(0.0, 0.0)),
                Some(point(1.0, 2.0)),
                None,
                true,
                0.0,
                Some(point(3.0, 4.0)),
                globals(),
            );
            b.kind = kind;
            b.local_root = 7;
            assert_eq!(root_of_ert_star(&mut b), 0);
            assert_eq!(b.local_root, 0);
        }
    }

    #[test]
    #[should_panic(expected = "DCM2_r_l_l_rt (0x948fb0)")]
    fn the_root_of_two_lines_stops() {
        let line = BondGeometry {
            kind: GeometryKind::LINE,
            value: GeometryValue::Line {
                point: Vec2::new(0.0, 0.0),
                direction: Vec2::new(1.0, 0.0),
            },
            ..point(0.0, 0.0)
        };
        let mut b = BondData::new(Some(line), Some(line), None, true, 0.0, Some(line), globals());
        b.kind = ConstraintKind::EQUAL_RELATIVE_TRANSFORM_END;
        let _ = root_of_ert_star(&mut b);
    }
}
