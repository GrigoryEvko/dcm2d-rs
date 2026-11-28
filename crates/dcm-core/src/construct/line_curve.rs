//! The root of a line with a parametric partner: `DCM2_r_l_pa` (0x78a6e0), the index 31 of
//! `DCM2_geometry_solver::root_from_one` (0x58c180) for a bond that is not an angle (task G.7, notes section 123).
//!
//! `gdb` measured the 9 calls of `x2_comsol_spline`: the TANGENT 56 between the line 2 and the interpolating spline 53,
//! from the add of step 357 (`DCM2_d_node::activate`) and from `re_evaluate` (`initialise_nodes` and `resolve_more`).
//! Each call is from `DCM2_rigid_set_g_root` and takes the same path:
//!
//! - The side of the end of the spline (`pn_discon_side_f`) is 2. `dm_get_parameter` gives 1, and the discontinuity of
//!   its `nr_info` is null.
//! - The start shape of the spline (+512) and the temporary shape (+1384) are null, thus `DCM2_temp_shape_change`
//!   (0x5c9690) does not change the curve.
//! - The alignment is not specified (the flags +120 are 0x28000000 or 0x28000010), and P′·D ≥ 0 gives
//!   `set_alignment_on_dim_data(true, true)`.
//!
//! The first call solves the tangent point from the help parameter 0 in 6 Newton steps, with the bound path at the
//! lower limit, to t = 0.13118174322832354 (0x3FC0CA90387FBBD0). A trace of the port gave the same bits of x, r, and d
//! at each of the 11 calls of `get_data`, and of t, P, and P′. Each call starts at the help parameter 0. In the last 5
//! calls the line is tangent at t = 0, thus the first residual is solved.
//!
//! The start shape comes only with a shape changer (the node data +392): `initialise_shape_changer` (0x997f70),
//! `spline_update` (0x999b90), and `spline_update_int` (0x997ff0) with a change make the two. The port has no shape
//! changer (refer to `System::spline_update_int`), thus no start shape.

use super::bond::BondData;
use super::ellipse::{current_parameter_f, dm_get_parameter, pn_discon_side_f};
use super::spline_root::{PN_DEFAULT, parametric_point};
use crate::model::dimension::flags;
use crate::model::kinds::GeometryKind;

/// The root of a line that moves with a parametric partner: `DCM2_r_l_pa(b)` (0x78a6e0). The result is 0. O(k) in the
/// iterations of the solve of the tangent point.
///
/// 1. p = `gm_value` and D = `gm_direction` of the line.
/// 2. The side of the end of the partner ([`pn_discon_side_f`]) 2 gives t of [`dm_get_parameter`] on the end of the
///    partner, with the line as the other geometry (`other_dim_end` of +24). The original does not read the result.
///    For a spline the solve is the tangent point in the direction D (`DCM2_parametric_turning_point` with a line).
///    The discontinuity of the `nr_info` is null: the port has no discontinuity map of a spline.
/// 3. P and P′ of the partner at t (slot 61 with `true` and the side), in a `DCM2_temp_shape_change(g, false)`, which
///    has no effect with no start shape.
/// 4. v = (P − p) × D (`D3U_vec2::operator*`), and the root is 2 if v > 0 (`comisd` with `setnbe`, thus a NaN gives
///    1), else 1.
/// 5. With no specified alignment (0x40 of the data), the side is P′·D ≥ 0 (`D3U_vec2::operator%`, `comisd` with
///    `jnb`, thus a NaN gives `false`).
/// 6. With a specified alignment and the flag 0x80 of the data clear, the side is `false` if −A > P′·D (`comisd`
///    with `ja`, thus a NaN gives `true`), with A the angular resolution (manager +96). With the flag 0x80, the side
///    is the flag 0x10 of the data (0x78a806 thru 0x78a93a).
/// 7. `set_alignment_on_dim_data(side, true)`.
///
/// The sides other than 2 give t of [`current_parameter_f`] of the end of the partner (0x78a74f). The measured calls
/// do not take that path or the path of step 6. The path of a discontinuity of the `nr_info` (the
/// `DCM2_discontinuity_checker` at 0x78a8d8) does not occur: the discontinuity maps of the port hold no
/// discontinuity.
///
/// # Panics
///
/// - For a partner that is not a spline or an ellipse, and for a bond with no dimension data (the original reads a
///   null dimension end).
/// - For the panics of [`dm_get_parameter`], [`current_parameter_f`], and of the evaluator (a spline with a side other
///   than 2 stops at `discon_evaluator`). An ellipse partner stops at the turning point of an ellipse and a line
///   (task B.3).
pub fn r_l_pa(b: &mut BondData) -> i32 {
    let globals = b.globals;
    let ctx = globals.view;
    let p = b.gm_value();
    let direction = b.gm_direction();
    let curve = *b.fixed();
    assert!(
        curve.kind == GeometryKind::SPLINE || curve.kind == GeometryKind::ELLIPSE,
        "DCM2_r_l_pa (0x78a6e0) of the partner type {} comes with task G.7",
        curve.kind.0
    );
    let data = b
        .dimension
        .expect("DCM2_r_l_pa (0x78a6e0) of a bond with no dimension data reads a null dimension end (+24)");
    let partner_first = !b.order;
    let side = pn_discon_side_f(b);
    let t = if side == PN_DEFAULT {
        // The discontinuity of the `nr_info` is null for a spline and an ellipse of the port.
        dm_get_parameter(&data, partner_first, &curve, b.moving(), &globals).1
    } else {
        current_parameter_f(&data, partner_first, &ctx)
    };
    let (point, first) = parametric_point(&curve, &ctx, t, side);
    let v = (point - p).cross(direction);
    b.set_root(i32::from(v > 0.0) + 1);
    let side = if b.alignment_specified() {
        let f = b
            .dimension
            .expect("a specified alignment needs the dimension data")
            .flags;
        if f & flags::ALIGNMENT_LOCKED == 0 {
            // `comisd` with `ja` to the side `false` (0x78a930).
            crate::branch::jbe(-globals.angular, first.dot(direction))
        } else {
            f & flags::MEASURED_SIDE != 0
        }
    } else {
        first.dot(direction) >= 0.0
    };
    b.set_alignment_on_dim_data(side, true);
    0
}

#[cfg(test)]
mod tests {
    use std::sync::LazyLock;

    use d3u::geom::Vec2;

    use super::*;
    use crate::construct::bond::tests::{globals, line};
    use crate::construct::geometry::BondGeometry;
    use crate::construct::spline_root::SplineRef;
    use crate::model::dimension::{DimensionData, flags};
    use crate::model::geometry::GeometryValue;
    use crate::model::help_parameter::{ParameterEnd, ParametricLimits};
    use crate::model::kinds::ConstraintKind;
    use crate::model::spline::BsCurve;

    /// The limits [0, 1] of the spline.
    const UNIT: ParametricLimits = ParametricLimits {
        limited: true,
        lo: 0.0,
        hi: 1.0,
    };

    /// The clamped cubic of the control points (0, 0), (1, 2), (3, 2), and (4, 0): P(0.5) = (2, 1.5) and P′(0.5) =
    /// (4.5, 0).
    static CUBIC: LazyLock<BsCurve> = LazyLock::new(|| {
        BsCurve::new(
            3,
            vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
            vec![[0.0, 0.0, 1.0], [1.0, 2.0, 1.0], [3.0, 2.0, 1.0], [4.0, 0.0, 1.0]],
        )
    });

    /// The cubic as a bond geometry.
    fn cubic() -> BondGeometry<'static> {
        BondGeometry {
            spline: Some(SplineRef {
                curve: &CUBIC,
                limits: UNIT,
            }),
            ..BondGeometry::new(GeometryKind::SPLINE, GeometryValue::Spline)
        }
    }

    /// A TANGENT of a line (end 0) and the cubic (end 1) with the help parameter `t` of the cubic, and a bond with the
    /// line that moves.
    fn tangent(p: (f64, f64), d: (f64, f64), t: f64) -> BondData<'static> {
        let g = globals();
        let mut data = DimensionData::new(
            ConstraintKind::TANGENT,
            false,
            0.0,
            0,
            None,
            Some((GeometryKind::LINE, GeometryKind::SPLINE)),
        );
        let mut end = ParameterEnd::new(false);
        end.help.new_parameter(t, UNIT, g.epsilon);
        data.parameters[1] = Some(end);
        data.help_points[1] = true;
        BondData::new(Some(line(p, d)), Some(cubic()), Some(data), true, 0.0, None, g)
    }

    #[test]
    fn the_tangent_point_gives_the_side_of_the_line_and_the_alignment() {
        // The tangent of the cubic is horizontal at t = 0.5, where P = (2, 1.5). v = (P − p) × D.
        for (y, root) in [(1.0, 1), (1.5, 1), (2.0, 2)] {
            let mut b = tangent((0.0, y), (1.0, 0.0), 0.4);
            assert_eq!(r_l_pa(&mut b), 0);
            assert_eq!(b.kept_root(), root, "the line y = {y}");
            let d = b.dimension.expect("the data");
            assert!(d.flags & flags::MEASURED_SIDE != 0, "P′·D = 4.5 ≥ 0");
            assert!(b.alignment);
        }
        // The opposite direction gives P′·D < 0, and also the opposite sign of v.
        let mut b = tangent((0.0, 2.0), (-1.0, 0.0), 0.4);
        assert_eq!(r_l_pa(&mut b), 0);
        assert_eq!(b.kept_root(), 1);
        assert_eq!(b.dimension.expect("the data").flags & flags::MEASURED_SIDE, 0);
        assert!(!b.alignment);
    }

    #[test]
    fn the_solve_converges_to_the_parameter_of_the_tangent() {
        let g = globals();
        let (ok, point, t) = crate::construct::spline_root::parametric_projected_line(
            Vec2::new(0.0, 2.0),
            Vec2::new(1.0, 0.0),
            0.4,
            &cubic(),
            &g,
        );
        assert!(ok);
        assert!((t - 0.5).abs() < 1.0e-12);
        assert!((point - Vec2::new(2.0, 1.5)).length() < 1.0e-12);
    }

    #[test]
    fn a_specified_alignment_uses_the_tolerance_or_the_locked_side() {
        // P′·D = 4.5 is not less than −A: the side is `true`.
        let mut b = tangent((0.0, 1.0), (1.0, 0.0), 0.4);
        b.dimension.as_mut().expect("the data").flags |= flags::ALIGNMENT_SPECIFIED;
        assert_eq!(r_l_pa(&mut b), 0);
        assert!(b.dimension.expect("the data").flags & flags::MEASURED_SIDE != 0);
        // A locked alignment keeps the measured side of the data, here `false`.
        let mut b = tangent((0.0, 1.0), (1.0, 0.0), 0.4);
        b.dimension.as_mut().expect("the data").flags |= flags::ALIGNMENT_SPECIFIED | flags::ALIGNMENT_LOCKED;
        assert_eq!(r_l_pa(&mut b), 0);
        assert_eq!(b.dimension.expect("the data").flags & flags::MEASURED_SIDE, 0);
        assert!(!b.alignment);
    }

    #[test]
    #[should_panic(expected = "DCM2_parametric::discon_evaluator of a spline with the side 1")]
    fn a_side_of_a_discontinuity_stops_at_the_evaluator() {
        let mut b = tangent((0.0, 1.0), (1.0, 0.0), 0.4);
        b.dimension.as_mut().expect("the data").parameters[1]
            .as_mut()
            .expect("the end")
            .mask |= 0x10;
        let _ = r_l_pa(&mut b);
    }
}
