//! The construction of a variable circle tangent to two lines with its centre at a distance from a third line (task
//! G.7): `DCM2_t_cp_ll_l` (0x2eb950).
//!
//! The arithmetic follows the disassembly: each product and each sum is one rounding, in the sequence of the
//! instructions. `·` is `D3U_vec2::operator%` ([`Vec2::dot`]) and `×` is `D3U_vec2::operator*` ([`Vec2::cross`]).

use d3u::geom::Vec2;

use super::current_signed_distance;
use super::t_c_ppp::signed_distance;
use super::t_cp_pp_l::valid_radius_answered;
use crate::branch::jbe;
use crate::construct::bond::BondData;
use crate::construct::circle_centre::then_offset_1;
use crate::construct::dispatch::FrustumAnswers;
use crate::model::kinds::ConstraintKind;
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;

/// The normal (u.y, −u.x) of a direction: `D3U_vec2(u.y, −u.x)`. O(1).
fn normal(u: Vec2) -> Vec2 {
    Vec2::new(u.y, -u.x)
}

/// Divide each coordinate of `v` by `d`: `D3U_vec2::operator/(double)` (0xb5f130, `divpd`). O(1).
fn divided(v: Vec2, d: f64) -> Vec2 {
    Vec2::new(v.x / d, v.y / d)
}

/// `DCM2_ray_2d::projected_vec(p)` (0x2eb950 calls it with the ray of the partner of the third bond): with n =
/// (u.y, −u.x) for the direction u of the ray at the base point b, the result is p − ((p − b) · n)·n. O(1).
fn projected_vec(base: Vec2, u: Vec2, p: Vec2) -> Vec2 {
    let n = normal(u);
    p - n * (p - base).dot(n)
}

/// The direction of the line of a tangent bond of `DCM2_t_cp_ll_l`: `gm_direction_f`, with the opposite sign for the
/// alignment byte +240 of a specified alignment, or for the kept root 2 ([`BondData::kept_root`]) without a specified
/// alignment. O(1).
fn tangent_direction(b: &BondData) -> Vec2 {
    let u = b.gm_direction_f();
    let flip = if b.alignment_specified() {
        b.alignment
    } else {
        b.kept_root() == 2
    };
    if flip { -u } else { u }
}

/// Move a variable circle tangent to the lines of `a1` and `a2`, with its centre at the distance h (the value +64 of
/// `a3`) from the line of `a3`: `DCM2_t_cp_ll_l(a1, a2, a3, root, T)` (0x2eb950). The function writes T and gives the
/// status 1 or 2, or 0. It does not read the root. O(1).
///
/// With L and A the manager globals +88 and +96, c and R the centre (`gm_value`) and the radius (slot 54) of the
/// circle of `a1`, f the partners (`gm_value_f`), and d1 and d2 the signed distances
/// ([`dm_signed_distance`](crate::construct::non_rigid::dm_signed_distance)) of `a1` and `a2`:
///
/// 1. o is the projection of c onto the line of `a3` (`DCM2_ray_2d::projected_vec` with the base f3 and the direction
///    of `gm_direction_f`). vi = fi − o.
/// 2. u1 and u2 are the directions of the two tangent lines: the opposite sign for the alignment byte +240 of a
///    specified alignment, else for the kept root 2. u3 changes its sign for the kept root 2 of `a3`.
/// 3. The side s1 is −1 if the type (+92) of `a1` is 0 (DISTANCE) and −R > the current signed distance of `a1`
///    ([`current_signed_distance`], `comisd` with `jbe`), else 1. With a type of `a2` that is not 0, g = s1 and
///    s2 = 1. Else with the current signed distance of `a2` less than −R (`cmpltsd`, thus not for a NaN): g = −s1 and
///    s2 = −1. Else g = s1 and s2 = 1.
/// 4. ki = vi × ui, and x = u3 × (u1 − g·u2).
/// 5. Parallel lines (|x| ≤ A, `jbe`, also a NaN): q = h·(u3.y, −u3.x), r1 = ((q − v1)·s1) × u1 − d1, and r2 =
///    ((q − v2)·s2) × u2 − d2. The status 0 if r1 or r2 is not a valid radius (`DCM2_g_misc::valid_radius`), or if L
///    is not more than |r1 − r2|. Else the radius is 0.5·(r1 + r2), and the status 1.
/// 6. Else e = (d1·s1 + k1) − (k2 + s2·d2)·g, q = (e·u3 − (k3 + h)·(u1 − g·u2))/x (`divpd`), and the radius is
///    ((q × u1) − e′)·s1 with e′ = d1·s1 + k1. The status 2, or 0 for a radius that is not valid.
/// 7. T gets the translation (o + q) − c and `then_offset_1(radius − R)`.
///
/// A radius between −L and L asks geometry slot 59 (`allow_zero_radius`) of the circle in the bond `bond` of the
/// solver ([`valid_radius_answered`]). With no answer in `answers`, the status is 0, and the caller must ask the
/// frustum and run the construction again.
///
/// Measured with `gdb` in the CAD seed 18372 (the status 2, eight calls) and in the COMSOL seed 7421 (the statuses 2,
/// 1, 2, and 1): the bits of the translation (the argument of `then_translate`) are the same as in the port.
///
/// # Panics
///
/// As [`current_signed_distance`], [`valid_radius_answered`], and [`then_offset_1`].
pub fn t_cp_ll_l(
    a1: &BondData,
    a2: &BondData,
    a3: &BondData,
    t: &mut Transform2d,
    (answers, bond): (&mut FrustumAnswers, usize),
) -> TStatus {
    let mut valid = |r: f64, linear: f64| valid_radius_answered(r, linear, answers, bond);
    let g = a1.globals;
    let (linear, angular) = (g.linear, g.angular);
    let d1 = signed_distance(a1);
    let d2 = signed_distance(a2);
    let h = a3.value;
    let base = a3.gm_value_f();
    let o = projected_vec(base, a3.gm_direction_f(), a1.gm_value());
    let v1 = a1.gm_value_f() - o;
    let v2 = a2.gm_value_f() - o;
    let v3 = a3.gm_value_f() - o;
    let u1 = tangent_direction(a1);
    let u2 = tangent_direction(a2);
    let u3 = if a3.kept_root() == 2 {
        -a3.gm_direction_f()
    } else {
        a3.gm_direction_f()
    };
    let r = a1.radius();
    // 0x2ebbf2 thru 0x2ec1a7: a type other than 0 skips the current signed distance.
    let s1 = if a1.kind != ConstraintKind::DISTANCE || jbe(-r, current_signed_distance(a1)) {
        1.0
    } else {
        -1.0
    };
    let (gs, s2) = if a2.kind != ConstraintKind::DISTANCE {
        (s1, 1.0)
    } else if current_signed_distance(a2) < -r {
        (-s1, -1.0)
    } else {
        (s1, 1.0)
    };
    let k1 = v1.cross(u1);
    let k2 = v2.cross(u2);
    let k3 = v3.cross(u3);
    let x = u3.cross(u1 - u2 * gs);
    let (q, radius, status) = if jbe(x.abs(), angular) {
        let q = normal(u3) * h;
        let r1 = ((q - v1) * s1).cross(u1) - d1;
        let r2 = ((q - v2) * s2).cross(u2);
        if valid(r1, linear) != Some(true) {
            return TStatus::Failed;
        }
        let r2 = r2 - d2;
        // 0x2ec269: `comisd L, |r1 − r2|` with `jbe` to the status 0.
        if valid(r2, linear) != Some(true) || jbe(linear, (r1 - r2).abs()) {
            return TStatus::Failed;
        }
        (q, 0.5 * (r1 + r2), TStatus::Resolution)
    } else {
        let e = d1 * s1 + k1;
        let coefficient = e - (k2 + s2 * d2) * gs;
        let q = divided(u3 * coefficient - (u1 - u2 * gs) * (k3 + h), x);
        let radius = (q.cross(u1) - e) * s1;
        if valid(radius, linear) != Some(true) {
            return TStatus::Failed;
        }
        (q, radius, TStatus::Exact)
    };
    t.then_translate((o + q) - a1.gm_value());
    then_offset_1(t, radius - r);
    status
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::construct::bond::tests::{circle, data, globals, line};
    use crate::construct::geometry::BondGeometry;

    /// A bond of the circle (1, 1) with the radius 1, the line partner `fixed`, the type `kind`, and the value `v`.
    fn bond(fixed: BondGeometry<'static>, kind: ConstraintKind, v: f64) -> BondData<'static> {
        BondData::new(
            Some(circle(1.0, 1.0, 1.0)),
            Some(fixed),
            Some(data(kind, v)),
            true,
            v,
            None,
            globals(),
        )
    }

    #[test]
    fn the_circle_touches_the_two_lines_at_the_distance_from_the_third_line() {
        // The direction of the line y = 0 puts the circle at its left side: the centre (3, 3) with the radius 3.
        let a1 = bond(line((0.0, 0.0), (-1.0, 0.0)), ConstraintKind::TANGENT, 0.0);
        let a2 = bond(line((0.0, 0.0), (0.0, 1.0)), ConstraintKind::TANGENT, 0.0);
        let a3 = bond(line((0.0, 5.0), (1.0, 0.0)), ConstraintKind::DISTANCE, 2.0);
        let mut t = Transform2d::IDENTITY;
        let mut answers = FrustumAnswers::default();
        let status = t_cp_ll_l(&a1, &a2, &a3, &mut t, (&mut answers, 0));
        assert_eq!(status, TStatus::Exact);
        assert!(answers.asked.is_none());
        let (x, y, r) = (1.0 + t.tx, 1.0 + t.ty, 1.0 + t.offset_1);
        assert!(
            (x.abs() - r).abs() < 1.0e-12,
            "the circle touches x = 0: ({x}, {y}), {r}"
        );
        assert!(
            (y.abs() - r).abs() < 1.0e-12,
            "the circle touches y = 0: ({x}, {y}), {r}"
        );
        assert!(
            ((y - 5.0).abs() - 2.0).abs() < 1.0e-12,
            "the centre is at 2 from y = 5: ({x}, {y})"
        );
        assert_eq!((x, y, r), (3.0, 3.0, 3.0));
    }

    #[test]
    fn the_projection_onto_a_ray_removes_the_normal_part() {
        let p = projected_vec(Vec2::new(0.0, 5.0), Vec2::new(1.0, 0.0), Vec2::new(3.0, 1.0));
        assert_eq!(p, Vec2::new(3.0, 5.0));
    }
}
