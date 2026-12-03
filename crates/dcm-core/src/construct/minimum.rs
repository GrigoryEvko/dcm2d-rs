//! The construction of a point with a distance and a minimum distance (task K.5, part h): `DCM2_t_1d_1mind`
//! (0xb245a0) and `t_pp_pp_minimum` (0xb1d880).
//!
//! In the drag of a point with a point partner, the minimum d node (`DCM2_minimum_d_node`, a DISTANCE 0.0) joins the
//! point to the partner at the target. `DCM2_geometry_solver::compute_from_two_rigid` (0x58ea30) sends the rows 9 (A
//! the distance, B the minimum) and 117 (the two bonds in the opposite sequence) here. The point goes to the position
//! at the distance from the partner of the distance bond that is nearest to the target.
//!
//! Measured in `c8_arc` (a point on a circle with the radius 2.5): each call of the drag gives the row 9 with the
//! root 9. The partner of the distance bond is the circle (the alias 0, thus the centre), and its value (+64) is the
//! radius 2.5.

use d3u::geom::Vec2;

use super::bond::{BondData, BondGlobals};
use super::ellipse::{dm_get_parameter, dm_set_help_parameter, help_point_available_at, pn_discon_side_f};
use super::geometry::BondGeometry;
use super::spline_root::{parametric_point, parametric_projected_point_with_info};
use crate::branch;
use crate::model::geometry::GeometryValue;
use crate::model::help_parameter::{HelpParameter, ParametricLimits};
use crate::model::kinds::GeometryKind;
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;

/// `DCM2_t_1d_1mind(A, M, root, T)` (0xb245a0): the switch on the alias of the partner of the distance bond `a`
/// (`gm_alias_f`). `m` is the bond of the minimum d node. O(1).
///
/// - The alias 0 (a point, also a circle): [`t_pp_pp_minimum`].
/// - The other aliases that are not 1 or 3: the status 0, and T does not change.
///
/// The root is an argument only of `DCM2_t_pp_pap_minimum`, thus the port does not take it. The call
/// `globals_seed` of the original has no side effect.
///
/// - The alias 1 (a line): [`t_pp_lp_minimum`].
/// - The alias 3 (a parametric curve): [`t_pp_pap_minimum`].
///
/// # Panics
///
/// For the panics of [`t_pp_pap_minimum`].
#[must_use]
pub fn t_1d_1mind(a: &mut BondData, m: &BondData, t: &mut Transform2d) -> TStatus {
    match a.gm_alias_f() {
        GeometryKind::POINT => t_pp_pp_minimum(a, m, t),
        GeometryKind::LINE => t_pp_lp_minimum(a, m, t),
        GeometryKind::ELLIPSE => t_pp_pap_minimum(a, m, t),
        _ => TStatus::Failed,
    }
}

/// The step of the parameter of a failed projection at a limit of the curve in `DCM2_t_pp_pap_minimum` (0x78beb0):
/// the double 1e-5 (0x3ee4f8b588e368f1) at 0xb89a48.
const LIMIT_STEP: f64 = 0.00001;

/// `DCM2_dm_relax_parameter(&t, true, curve, null, point, null)` (0x391ac0) with no dimension data, for the point
/// `p`: a curve of the type 3 (an ellipse) gives `DCM2_ellipse_near_point(curve, point, h, hp, null)` (0x446980) with
/// a new help parameter h (the byte "unmapped" clear), and t is `parameter(true)` of h (slot 227 gives t with no
/// change). Each other type, and a near point that fails, give `None`. O(k) in the iterations of the projection.
fn relax_parameter_at(curve: &BondGeometry, p: Vec2, globals: &BondGlobals) -> Option<f64> {
    if curve.kind != GeometryKind::ELLIPSE {
        return None;
    }
    let point = BondGeometry::new(GeometryKind::POINT, GeometryValue::Point { position: p });
    let mut h = HelpParameter::new(false);
    if super::ellipse_near::ellipse_near_point(curve, &point, &mut h, globals) == 0 {
        return None;
    }
    Some(h.parameter(globals.view.state, true))
}

/// `DCM2_t_pp_pap_minimum(A, M, root, T)` (0x78beb0): a point at the distance r (+64 of `a`) from the parametric
/// curve C of the partner of `a`, near the point f of the partner of `m`. The status is 2, or 0 if the parameter
/// fails. O(k) in the iterations of the projections.
///
/// With p1 and p2 the position of the point through `a` and `m` (`gm_value`), the steps are:
///
/// 1. q = (f + p1) − p2, and the side s of the end of C (`pn_discon_side_f(a)`).
/// 2. The start t₀: without a help point at the end of C (`help_point_available_f`), the relax of the parameter at
///    a point at q with no dimension data (`DCM2_dm_relax_parameter`, an ellipse near point). With a help point, or if that relax fails,
///    `dm_get_parameter` on the end of C (`other_dim_end` of +24) with the point and no `nr_info`.
/// 3. `DCM2_parametric_projected_point(q, t₀, C, &P, &t, nr_info)` (0x77dc90) with a new `nr_info` of the dimension
///    data (the mode 0). A failed projection with the status 7 (or 8) of the `nr_info` gives t = r_s + k (or
///    r_s − k), with r_s the result of the solve (+48) and k = (hi − lo)·0.00001 of the limits of C (slot 66), and
///    slot 227 gives t with no change. Another failure of an ellipse with a help point at the end of C gives t of a
///    second relax at q. Else the result is 0 and T does not change.
/// 4. The signed distance v is r for the root 1 (`root(1)` of the dimension data, or +56 with no data), else −r.
/// 5. The discontinuity of the `nr_info` is null for the curves of the port (the side 2 path), thus P and P′ of C at
///    t (slot 61 with `true` and the side s). If |P′| > ε₁₀ (`comisd`), P′ becomes P′/|P′|. The point is
///    P + v·(P′.y, −P′.x).
/// 6. `DCM2_dm_set_help_parameter` of the end of C with t, then T translates by the point minus p1. The result is 2.
///
/// The root argument is an argument only of this function, and it has no effect.
///
/// # Panics
///
/// For a bond with no dimension data where `dm_get_parameter` reads the dimension end, and for the panics of the
/// projections and of the evaluator.
pub fn t_pp_pap_minimum(a: &mut BondData, m: &BondData, t: &mut Transform2d) -> TStatus {
    let globals = a.globals;
    let curve = *a.fixed();
    let p1 = a.gm_value();
    let p2 = m.gm_value();
    let f = m.gm_value_f();
    let q = (f + p1) - p2;
    let side = pn_discon_side_f(a);
    let partner_first = !a.order;
    let help_point = curve.kind.0 != 0
        && a.dimension
            .is_some_and(|d| help_point_available_at(&d, partner_first, curve.kind));
    let relaxed = if help_point {
        None
    } else {
        relax_parameter_at(&curve, q, &globals)
    };
    let t0 = relaxed.unwrap_or_else(|| {
        let data = a
            .dimension
            .expect("DCM2_t_pp_pap_minimum (0x78beb0) of a bond with no dimension data reads a null dimension end");
        dm_get_parameter(&data, partner_first, &curve, a.moving(), &globals).1
    });
    let (ok, _, projected, info) = parametric_projected_point_with_info(q, t0, &curve, &globals);
    let parameter = if ok {
        projected
    } else if matches!(info.status, 7 | 8) {
        let limits = if curve.kind == GeometryKind::ELLIPSE {
            ParametricLimits::ELLIPSE
        } else {
            curve.spline_limits()
        };
        let step = (limits.hi - limits.lo) * LIMIT_STEP;
        if info.status == 7 {
            step + info.result
        } else {
            info.result - step
        }
    } else {
        let again = if curve.kind == GeometryKind::ELLIPSE && help_point {
            relax_parameter_at(&curve, q, &globals)
        } else {
            None
        };
        match again {
            Some(t) => t,
            None => return TStatus::Failed,
        }
    };
    let root = a.dimension.map_or(a.local_root, |d| d.root(1));
    let v = if root == 1 { a.value } else { -a.value };
    let (point, first) = parametric_point(&curve, &globals.view, parameter, side);
    let len = first.length();
    let u = if len > globals.epsilon {
        Vec2::new(first.x / len, first.y / len)
    } else {
        first
    };
    let target = point + Vec2::new(u.y, -u.x) * v;
    if let Some(d) = a.dimension.as_mut() {
        dm_set_help_parameter(d, partner_first, curve.kind, parameter, globals.view.state);
    }
    t.then_translate(target - p1);
    TStatus::Exact
}

/// `t_pp_pp_minimum(A, M, T)` (0xb1d880, a constprop): a point at the distance r (+64 of `a`) from the point c of the
/// partner of `a`, nearest to the point f of the partner of `m`. The status is 2. O(1).
///
/// With p1 and p2 the position of the point through `a` and `m` (`gm_value`), the steps of the disassembly are:
///
/// 1. v = (c + p2) − p1, and n = `normalise(f − v)` (`D3U_normalise`, 0xb5f8e0).
/// 2. q1 = v + r·n and q2 = v − r·n.
/// 3. `comisd |q1 − f|, |q2 − f|` with `jbe` (0xb1da60): if the branch does not occur, the result is q2. Else q1.
/// 4. T translates by the result minus `gm_value(m)`, which the function reads again.
#[must_use]
pub fn t_pp_pp_minimum(a: &BondData, m: &BondData, t: &mut Transform2d) -> TStatus {
    let p1 = a.gm_value();
    let p2 = m.gm_value();
    let c = a.gm_value_f();
    let v = (c + p2) - p1;
    let f = m.gm_value_f();
    let n = (f - v).normalised();
    let q1 = v + n * a.value;
    let q2 = v - n * a.value;
    let near = (q1 - f).length();
    let chosen = if branch::jbe(near, (q2 - f).length()) { q1 } else { q2 };
    t.then_translate(chosen - m.gm_value());
    TStatus::Exact
}

/// `t_pp_lp_minimum(A, M, T)` (0xb1d690, a constprop): a point at the distance r (+64 of `a`) from the line of the
/// partner of `a`, at the foot of the point f of the partner of `m` on the offset line. The status is 2. O(1).
///
/// With u the direction of the line (`gm_direction_f`), c its base point (`gm_value_f`), and p1 and p2 the position
/// of the point through `a` and `m` (`gm_value`), the steps of the disassembly are:
///
/// 1. The side s is −1 for the root 2 and 1 for the other roots. The root is `root(1)` of the dimension data
///    (+16), or the local root (+56) with no dimension data.
/// 2. n = (u.y, −u.x), and v = ((c + (s·r)·n) + p2) − p1. `cvtsi2sd` of s, then `mulsd` by r.
/// 3. q = ((f − v) · u)·u + v.
/// 4. T translates by q minus `gm_value(m)`, which the function reads again.
#[must_use]
pub fn t_pp_lp_minimum(a: &BondData, m: &BondData, t: &mut Transform2d) -> TStatus {
    let u = a.gm_direction_f();
    let c = a.gm_value_f();
    let f = m.gm_value_f();
    let root = a.dimension.map_or(a.local_root, |d| d.root(1));
    let side = if root == 2 { -1.0 } else { 1.0 };
    let p1 = a.gm_value();
    let p2 = m.gm_value();
    let n = d3u::geom::Vec2::new(u.y, -u.x);
    let v = ((c + n * (side * a.value)) + p2) - p1;
    let q = u * (f - v).dot(u) + v;
    t.then_translate(q - m.gm_value());
    TStatus::Exact
}

#[cfg(test)]
mod tests {
    use d3u::geom::Vec2;

    use super::*;
    use crate::construct::bond::tests::{circle, data, globals, line, point};
    use crate::construct::geometry::BondGeometry;
    use crate::model::kinds::ConstraintKind;

    /// The bond of a point at `p` to `partner`, with the dimension `kind` and the value `v`.
    fn bond(p: Vec2, partner: BondGeometry<'static>, kind: ConstraintKind, v: f64) -> BondData<'static> {
        BondData::new(
            Some(point(p.x, p.y)),
            Some(partner),
            Some(data(kind, v)),
            true,
            v,
            None,
            globals(),
        )
    }

    /// The bonds of a point on the circle at (0, 0) with the radius 2.5, and the partner at `target`.
    fn bonds(p: Vec2, target: Vec2) -> (BondData<'static>, BondData<'static>) {
        let a = bond(p, circle(0.0, 0.0, 2.5), ConstraintKind::DISTANCE, 2.5);
        let m = bond(p, point(target.x, target.y), ConstraintKind::DISTANCE, 0.0);
        (a, m)
    }

    #[test]
    fn the_point_goes_to_the_nearest_point_of_the_circle() {
        let p = Vec2::new(0.0, 2.5);
        let (mut a, m) = bonds(p, Vec2::new(3.0, 4.0));
        let mut t = Transform2d::IDENTITY;
        assert_eq!(t_1d_1mind(&mut a, &m, &mut t), TStatus::Exact);
        // The nearest point is 2.5·(0.6, 0.8) = (1.5, 2.0).
        assert!((t.tx - 1.5).abs() < 1.0e-15 && (t.ty - (2.0 - 2.5)).abs() < 1.0e-15);
    }

    #[test]
    fn a_target_on_the_opposite_side_gives_the_point_of_that_side() {
        // The target is between the centre and the opposite side: the nearer point is on the side of the target.
        let p = Vec2::new(2.5, 0.0);
        let (a, m) = bonds(p, Vec2::new(-1.0, 0.0));
        let mut t = Transform2d::IDENTITY;
        assert_eq!(t_pp_pp_minimum(&a, &m, &mut t), TStatus::Exact);
        assert_eq!((t.tx, t.ty), (-5.0, 0.0));
    }

    #[test]
    fn the_other_aliases_give_the_status_0_and_keep_the_transform() {
        let p = Vec2::new(2.5, 0.0);
        let (mut a, m) = bonds(p, Vec2::new(3.0, 0.0));
        a.fixed = None;
        a.fixed_alias = GeometryKind::LINEAR_PATTERN;
        let mut t = Transform2d::IDENTITY;
        assert_eq!(t_1d_1mind(&mut a, &m, &mut t), TStatus::Failed);
        assert_eq!(t, Transform2d::IDENTITY);
    }

    /// The point goes onto the line at the distance 1 from the x axis, below the target (3, 0.5).
    #[test]
    fn the_distance_to_a_line_gives_the_foot_of_the_target_on_the_offset_line() {
        let p = Vec2::new(0.0, 1.0);
        let mut a = bond(p, line((0.0, 0.0), (1.0, 0.0)), ConstraintKind::DISTANCE, 1.0);
        let m = bond(p, point(3.0, 0.5), ConstraintKind::DISTANCE, 0.0);
        let mut t = Transform2d::IDENTITY;
        assert_eq!(t_1d_1mind(&mut a, &m, &mut t), TStatus::Exact);
        let root = a.dimension.map_or(a.local_root, |d| d.root(1));
        // The root 2 gives the side −1 of the normal (0, −1), thus the line y = 1. The other roots give y = −1.
        let y = if root == 2 { 1.0 } else { -1.0 };
        assert_eq!((t.tx, t.ty), (3.0, y - 1.0));
    }
}
