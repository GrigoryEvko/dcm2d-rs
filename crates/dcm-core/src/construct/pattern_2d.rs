//! The constructions of a bond of a 2D pattern star (task B.4, part t): the case 62 (`PATT2D_INT`) of
//! `DCM2_geometry_solver::compute_from_one_three_ended` (0x58df90).

use d3u::geom::Vec2;

use super::bond::BondData;
use super::points_lines::t_l_l_a;
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;

/// Panic for a construction of a 2D pattern star that the port does not have.
fn not_ported(function: &str, address: u32) -> ! {
    panic!("{function} ({address:#x}) of a 2D pattern star comes with task B.4")
}

/// The case 62 of `compute_from_one_three_ended` (0x58df90, decompiled lines 218 to 240): the type of the geometry
/// that moves (+140) selects the construction. O(1).
///
/// | Type | Construction |
/// |---|---|
/// | 0 (point) | [`t_p_p_patt2d`] |
/// | 1 and the negative types | [`t_l_l_patt2d`] (the type 1 only, measured in `x2_comsol_pattern`) |
/// | 2 (circle) | `DCM2_t_c_c_patt2d` (0x7b7fd0) |
/// | 3 (ellipse) | `DCM2_t_e_e_patt2d` (0x7b8200) |
/// | more than 3 | the result 0 ([`TStatus::Failed`]) |
///
/// # Panics
///
/// For the types 2, 3, and the negative types (task B.4), and for the panics of [`t_p_p_patt2d`] and
/// [`t_l_l_patt2d`].
pub fn compute_pattern_2d_star(b: &BondData, t: &mut Transform2d) -> TStatus {
    match b.moving_kind.0 {
        0 => t_p_p_patt2d(b, t),
        1 => t_l_l_patt2d(b, t),
        2 => not_ported("DCM2_t_c_c_patt2d", 0x7b_7fd0),
        3 => not_ported("DCM2_t_e_e_patt2d", 0x7b_8200),
        k if k > 3 => TStatus::Failed,
        _ => not_ported("DCM2_t_l_l_patt2d", 0x7b_84c0),
    }
}

/// `DCM2_t_p_p_patt2d(bond, T)` (0x7b7e00): move a point (+0) to the partner (+8) plus the steps of the 2D pattern
/// (+48). O(1).
///
/// 1. u1 and u2 are slot 91 of the 2D pattern (`patt2d_directions(&u1, &u2, true)`), and v1 and v2 are slot 87
///    (`patt2d_values(&v1, &v2, true)`).
/// 2. m1 and m2 are slot 26 of the dimension data (`patt2d_multipliers(partner, point, &m1, &m2)`, 0x380950):
///    [`BondData::pattern_2d_multipliers`]. The base function of slot 26 (0x312520) writes nothing, but the data of
///    a 2D pattern star is a `DCM2_patt2d_dimension_data`.
/// 3. The step is `(u1·v1)·m1 + (u2·v2)·m2`. The disassembly makes `(u2·v2)·m2` first, then `(u1·v1)·m1`, and each
///    `D3U_vec2::operator*` multiplies the two components.
/// 4. T gets the translation `(partner + step) − point` (`then_translate`), with `gm_value_f` and `gm_value`.
///
/// The result is 2 ([`TStatus::Exact`]). The function does not test a multiplier 0.
///
/// # Panics
///
/// If the bond has no third end, or if the third end is not a 2D pattern.
pub fn t_p_p_patt2d(b: &BondData, t: &mut Transform2d) -> TStatus {
    let step = pattern_2d_step(b, "DCM2_t_p_p_patt2d (0x7b7e00)");
    let target = b.gm_value_f() + step;
    t.then_translate(target - b.gm_value());
    TStatus::Exact
}

/// The step `(u1·v1)·m1 + (u2·v2)·m2` of the 2D pattern of the third end of `b`, as [`t_p_p_patt2d`] makes it. O(1).
fn pattern_2d_step(b: &BondData, name: &str) -> Vec2 {
    let view = b.globals.view;
    let pattern = b.third.unwrap_or_else(|| panic!("{name} needs a third end"));
    let [u1, u2] = pattern.patt2d_directions();
    let [v1, v2] = pattern.patt2d_values(&view, true);
    let [m1, m2] = b.pattern_2d_multipliers;
    let second = (u2 * v2) * f64::from(m2);
    let first = (u1 * v1) * f64::from(m1);
    first + second
}

/// `DCM2_t_l_l_patt2d(bond, T)` (0x7b84c0): turn a line (+0) parallel to the partner line (+8), then move it onto the
/// partner plus the steps of the 2D pattern (+48). O(1).
///
/// 1. pm is the base point of the line that moves (`gm_value`).
/// 2. A new bond data of the two geometries (`DCM2_bond_data(g, f)`, 0x2bc600: no dimension, the order byte 1, the
///    value 0.0) goes to `DCM2_t_l_l_a(new, T, pm)`: the turn around pm.
/// 3. The step of the 2D pattern as in [`t_p_p_patt2d`], and the base b = `gm_value_f` + step.
/// 4. With df = `gm_direction_f` and pm again, the foot q = df·((pm − b)·df) + b, and T gets the translation q − pm
///    (`then_translate`).
///
/// The result is 2 ([`TStatus::Exact`]).
///
/// # Panics
///
/// If the bond has no third end, or if the third end is not a 2D pattern.
pub fn t_l_l_patt2d(b: &BondData, t: &mut Transform2d) -> TStatus {
    let pm = b.gm_value();
    let turn = BondData::new(b.moving, b.fixed, None, true, 0.0, None, b.globals);
    t_l_l_a(&turn, t, Some(pm));
    let step = pattern_2d_step(b, "DCM2_t_l_l_patt2d (0x7b84c0)");
    let base = b.gm_value_f() + step;
    let df = b.gm_direction_f();
    let pm = b.gm_value();
    let along = (pm - base).dot(df);
    let foot = df * along + base;
    t.then_translate(foot - pm);
    TStatus::Exact
}

#[cfg(test)]
mod tests {
    use d3u::geom::Vec2;

    use super::*;
    use crate::construct::bond::tests::{data, globals, point};
    use crate::construct::geometry::BondGeometry;
    use crate::model::geometry::GeometryValue;
    use crate::model::kinds::{ConstraintKind, GeometryKind};

    /// The bond of the moving point of `p4_pattern_2d`: the point (2.25, 1.75), the fixed point at the origin, and
    /// the 2D pattern with the values 2 and 1 along x and y.
    fn bond(multipliers: [i32; 2]) -> BondData<'static> {
        let pattern = BondGeometry::new(
            GeometryKind::PATTERN_2D,
            GeometryValue::Pattern2d {
                values: [2.0, 1.0],
                directions: [Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0)],
                reads: [None; 4],
            },
        );
        let mut b = BondData::new(
            Some(point(2.25, 1.75)),
            Some(point(0.0, 0.0)),
            Some(data(ConstraintKind::PATTERNED_2D, 0.0)),
            true,
            0.0,
            Some(pattern),
            globals(),
        );
        b.kind = ConstraintKind::PATT2D_INT;
        b.pattern_2d_multipliers = multipliers;
        b
    }

    /// Each call of slot 91 puts the kept reads of a reference with no cache into the read log again.
    #[test]
    fn each_call_of_the_directions_logs_the_reads_of_a_reference_with_no_cache() {
        use crate::construct::geometry::{FrustumRead, take_frustum_reads};
        let read = FrustumRead::LineDirection(dcm_types::AppPtr::from_addr(7), Vec2::new(0.0, 1.0));
        let pattern = BondGeometry::new(
            GeometryKind::PATTERN_2D,
            GeometryValue::Pattern2d {
                values: [2.0, 1.0],
                directions: [Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0)],
                reads: [Some(read), None, None, None],
            },
        );
        let _ = take_frustum_reads();
        assert_eq!(pattern.patt2d_directions()[1], Vec2::new(0.0, 1.0));
        let _ = pattern.patt2d_directions();
        assert_eq!(take_frustum_reads(), [read, read]);
    }

    /// The step (2, 2) of the multipliers 1 and 2 gives the translation (−0.25, 0.25), as the `transform` callback of
    /// `p4_pattern_2d` in the record.
    #[test]
    fn the_point_moves_to_the_partner_plus_the_two_steps() {
        let mut t = Transform2d::IDENTITY;
        assert_eq!(compute_pattern_2d_star(&bond([1, 2]), &mut t), TStatus::Exact);
        assert_eq!(t.apply(Vec2::new(2.25, 1.75)), Vec2::new(2.0, 2.0));
        assert_eq!(t.apply(Vec2::ZERO), Vec2::new(-0.25, 0.25));
        let mut t = Transform2d::IDENTITY;
        assert_eq!(
            t_p_p_patt2d(&bond([-1, 0]), &mut t),
            TStatus::Exact,
            "no test of a multiplier 0"
        );
        assert_eq!(t.apply(Vec2::new(2.25, 1.75)), Vec2::new(-2.0, 0.0));
    }

    /// The line through (0.5, 0.25) along y turns around (0.5, 0.25) parallel to the partner along x, then moves onto
    /// the partner plus the step (2, 2): the base point goes to the foot (0.5, 2.0).
    #[test]
    fn the_line_turns_parallel_to_the_partner_and_moves_onto_the_partner_plus_the_two_steps() {
        let mut b = bond([1, 2]);
        b.moving = Some(crate::construct::bond::tests::line((0.5, 0.25), (0.0, 1.0)));
        b.fixed = Some(crate::construct::bond::tests::line((0.0, 0.0), (1.0, 0.0)));
        b.moving_kind = GeometryKind::LINE;
        let mut t = Transform2d::IDENTITY;
        assert_eq!(compute_pattern_2d_star(&b, &mut t), TStatus::Exact);
        let foot = t.apply(Vec2::new(0.5, 0.25));
        assert!((foot - Vec2::new(0.5, 2.0)).length() < 1.0e-12, "the foot {foot:?}");
        let direction = t.apply(Vec2::new(0.5, 1.25)) - foot;
        assert!(
            direction.cross(Vec2::new(1.0, 0.0)).abs() < 1.0e-12,
            "parallel to x: {direction:?}"
        );
    }

    #[test]
    fn a_type_that_moves_more_than_3_gives_the_result_0() {
        let mut b = bond([1, 2]);
        b.moving_kind = GeometryKind::PATTERN_2D;
        let mut t = Transform2d::IDENTITY;
        assert_eq!(compute_pattern_2d_star(&b, &mut t), TStatus::Failed);
        assert_eq!(t, Transform2d::IDENTITY);
    }

    #[test]
    #[should_panic(expected = "DCM2_t_l_l_patt2d (0x7b84c0) of a 2D pattern star comes with task B.4")]
    fn a_negative_type_that_moves_stops() {
        let mut b = bond([1, 2]);
        b.moving_kind = GeometryKind(-1);
        let mut t = Transform2d::IDENTITY;
        compute_pattern_2d_star(&b, &mut t);
    }
}
