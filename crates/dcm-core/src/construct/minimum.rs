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

use super::bond::BondData;
use crate::branch;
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
///
/// # Panics
///
/// For the alias 3 (a parametric curve, `DCM2_t_pp_pap_minimum`, 0x78beb0): no scenario of the slice reaches it
/// (task K.5).
#[must_use]
pub fn t_1d_1mind(a: &BondData, m: &BondData, t: &mut Transform2d) -> TStatus {
    match a.gm_alias_f() {
        GeometryKind::POINT => t_pp_pp_minimum(a, m, t),
        GeometryKind::LINE => t_pp_lp_minimum(a, m, t),
        GeometryKind::ELLIPSE => {
            panic!("DCM2_t_pp_pap_minimum (0x78beb0) of DCM2_t_1d_1mind comes with task K.5")
        }
        _ => TStatus::Failed,
    }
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
        let (a, m) = bonds(p, Vec2::new(3.0, 4.0));
        let mut t = Transform2d::IDENTITY;
        assert_eq!(t_1d_1mind(&a, &m, &mut t), TStatus::Exact);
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
        assert_eq!(t_1d_1mind(&a, &m, &mut t), TStatus::Failed);
        assert_eq!(t, Transform2d::IDENTITY);
    }

    /// The point goes onto the line at the distance 1 from the x axis, below the target (3, 0.5).
    #[test]
    fn the_distance_to_a_line_gives_the_foot_of_the_target_on_the_offset_line() {
        let p = Vec2::new(0.0, 1.0);
        let a = bond(p, line((0.0, 0.0), (1.0, 0.0)), ConstraintKind::DISTANCE, 1.0);
        let m = bond(p, point(3.0, 0.5), ConstraintKind::DISTANCE, 0.0);
        let mut t = Transform2d::IDENTITY;
        assert_eq!(t_1d_1mind(&a, &m, &mut t), TStatus::Exact);
        let root = a.dimension.map_or(a.local_root, |d| d.root(1));
        // The root 2 gives the side −1 of the normal (0, −1), thus the line y = 1. The other roots give y = −1.
        let y = if root == 2 { 1.0 } else { -1.0 };
        assert_eq!((t.tx, t.ty), (3.0, y - 1.0));
    }
}
