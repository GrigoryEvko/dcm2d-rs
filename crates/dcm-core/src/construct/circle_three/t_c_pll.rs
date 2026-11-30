//! The construction of a variable circle through or tangent to a partner with the alias 0 (a point or a circle) and
//! tangent to two lines (task G.7): `DCM2_t_c_pll` (0x2f1900).
//!
//! The arithmetic follows the disassembly: each product and each sum is one rounding, in the sequence of the
//! instructions. `·` is `D3U_vec2::operator%` ([`Vec2::dot`]) and `×` is `D3U_vec2::operator*` ([`Vec2::cross`]).

use d3u::geom::Vec2;
use d3u::maths;

use super::current_signed_distance;
use super::t_c_ppp::{aligned, signed_distance};
use crate::branch::jbe;
use crate::construct::bond::BondData;
use crate::construct::circle_centre::{then_offset_1, valid_radius};
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;

/// Divide each coordinate of `v` by `d`: `D3U_vec2::operator/(double)` (0xb5f130, `divpd`). O(1).
fn divided(v: Vec2, d: f64) -> Vec2 {
    Vec2::new(v.x / d, v.y / d)
}

/// The direction of the line of a tangent bond of `DCM2_t_c_pll` (0x2f1a56 thru 0x2f1d2a). O(1).
///
/// u is `gm_direction_f`. With a specified alignment, u changes its sign for the alignment byte +240 set. Else u
/// changes its sign for the kept root 2 ([`BondData::kept_root`]), and again if −R is more than the current signed
/// distance ([`current_signed_distance`]), with R the radius of the circle of the bond (`comisd` with `jbe`, thus a
/// NaN gives no change). The original reads the roots of the two lines first, then the two current signed
/// distances: the values are the same.
///
/// # Panics
///
/// As [`current_signed_distance`] and [`BondData::radius`].
fn tangent_direction(b: &BondData) -> Vec2 {
    let mut u = b.gm_direction_f();
    if b.alignment_specified() {
        if b.alignment {
            u = -u;
        }
        return u;
    }
    if b.kept_root() == 2 {
        u = -u;
    }
    let d = current_signed_distance(b);
    if -b.radius() > d {
        u = -u;
    }
    u
}

/// Move a variable circle through or tangent to the partner of `a1` (the alias 0) and tangent to the lines of `a2`
/// and `a3`: `DCM2_t_c_pll(a1, a2, a3, root, T)` (0x2f1900). The function writes T and gives the status 1 or 2, or 0.
/// O(1).
///
/// With L and A the manager globals +88 and +96, c and R the centre (slot 53) and the radius (slot 54) of the circle
/// of `a1`, f the partners (`gm_value_f`), and u2 and u3 the directions of the two lines (`gm_direction_f`, with the
/// sign of the alignment, of the kept root 2, and of the current signed distance against −R):
///
/// 1. k = root − 1, or 1 − k if −L > the value (+64) of `a1` (`cmovbe`, thus k for a NaN).
/// 2. d1 is the signed distance ([`dm_signed_distance`](crate::construct::non_rigid::dm_signed_distance)) of `a1`, as
///    |d1| or −|d1| for a specified alignment (byte +240). d2 and d3 are the signed distances of `a2` and `a3`.
/// 3. g = u2 · u3, x = u2 × u3, and m = 0.5·((1 − g)² + x²). The status 0 if A² > m.
/// 4. e3 = (d1 − d3) − (f3 − f1) × u3, and e2 = (d1 − d2) − (f2 − f1) × u2. If L ≤ |e3| (`jbe`, also a NaN): the
///    status 2 for L ≤ |e2|, else the status 1 and e2 = 0. If L > |e3|: the status 1 and e3 = 0, and also e2 = 0 for
///    L > |e2|. The status 0 if 0 > e2·e3, except for L > |e3| and L > |e2|.
/// 5. p = (x·e2)·u2 + (g·e2 + e3)·(u2.y, −u2.x), z = ±√(((e3 + e3)·e2)/m) with the sign of e3 (`cmpltsd`, thus + for
///    a NaN), and the radius r = ((e3 + e2) + x·z)/m − d1 for k ≠ 0. For k = 0, z becomes −z and r = ((e3 + e2) −
///    x·z′)/m − d1 with z′ the value before the sign change.
/// 6. A radius that is not valid (`DCM2_g_misc::valid_radius`) gives the status 0. Else the new centre is f1 + (p +
///    z·(u2 − u3))/m (`divpd`). T gets the translation from c to the new centre and `then_offset_1(r − R)`.
///
/// Measured with `gdb` in the CAD seed 14570: the status 2 and the bits of the translation (the argument of
/// `then_translate`) of the first six calls are the same as in the port, for example (0x3fae070d0aa9f920,
/// 0xbfb47ecb95eb7630) in the call 1.
///
/// # Panics
///
/// As [`current_signed_distance`], [`valid_radius`], and [`then_offset_1`].
pub fn t_c_pll(a1: &BondData, a2: &BondData, a3: &BondData, root: i32, t: &mut Transform2d) -> TStatus {
    let g = a1.globals;
    let (linear, angular) = (g.linear, g.angular);
    let k = root.wrapping_sub(1);
    let k = if jbe(-linear, a1.value) {
        k
    } else {
        1i32.wrapping_sub(k)
    };
    let d1 = aligned(a1, signed_distance(a1));
    let d2 = signed_distance(a2);
    let d3 = signed_distance(a3);
    let (f1, f2, f3) = (a1.gm_value_f(), a2.gm_value_f(), a3.gm_value_f());
    let (w2, w3) = (f2 - f1, f3 - f1);
    let u2 = tangent_direction(a2);
    let u3 = tangent_direction(a3);
    let dot = u2.dot(u3);
    let x = u2.cross(u3);
    let m = 0.5 * ((1.0 - dot) * (1.0 - dot) + x * x);
    if angular * angular > m {
        return TStatus::Failed;
    }
    let mut e3 = (d1 - d3) - w3.cross(u3);
    let mut e2 = (d1 - d2) - w2.cross(u2);
    let (big3, big2) = (jbe(linear, e3.abs()), jbe(linear, e2.abs()));
    let status = if big3 && big2 {
        TStatus::Exact
    } else {
        TStatus::Resolution
    };
    if !big3 {
        e3 = 0.0;
    }
    if !big2 {
        e2 = 0.0;
    }
    // 0x2f1e08: the test of the signs, which the original skips for two small values (0x2f2138).
    if (big3 || big2) && 0.0 > e2 * e3 {
        return TStatus::Failed;
    }
    let p = u2 * (x * e2) + Vec2::new(u2.y, -u2.x) * (dot * e2 + e3);
    let q = maths::sqrt((e3 + e3) * e2 / m);
    let mut z = if e3 < 0.0 { -q } else { q };
    let sum = e3 + e2;
    let xz = x * z;
    let radius = if k != 0 {
        (sum + xz) / m - d1
    } else {
        z = -z;
        (sum - xz) / m - d1
    };
    if !valid_radius(radius, linear) {
        return TStatus::Failed;
    }
    let centre = f1 + divided(p + (u2 - u3) * z, m);
    let c = a1.moving().value(a1.view());
    t.then_translate(centre - c);
    then_offset_1(t, radius - a1.radius());
    status
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::construct::bond::tests::{circle, data, globals, line, point};
    use crate::construct::geometry::BondGeometry;
    use crate::model::kinds::ConstraintKind;

    /// A bond of the circle (1, 1) with the radius 1, the partner `fixed`, and the type `kind` with the value 0.
    fn bond(fixed: BondGeometry<'static>, kind: ConstraintKind) -> BondData<'static> {
        BondData::new(
            Some(circle(1.0, 1.0, 1.0)),
            Some(fixed),
            Some(data(kind, 0.0)),
            true,
            0.0,
            None,
            globals(),
        )
    }

    #[test]
    fn the_two_roots_give_the_two_circles_through_the_point() {
        // The circles tangent to y = 0 and x = 0 through (2, 1) have the centres (1, 1) and (5, 5).
        let a1 = bond(point(2.0, 1.0), ConstraintKind::COINCIDENT);
        let a2 = bond(line((0.0, 0.0), (-1.0, 0.0)), ConstraintKind::TANGENT);
        let a3 = bond(line((0.0, 0.0), (0.0, 1.0)), ConstraintKind::TANGENT);
        let mut radii = Vec::new();
        for root in [1, 2] {
            let mut t = Transform2d::IDENTITY;
            assert_eq!(t_c_pll(&a1, &a2, &a3, root, &mut t), TStatus::Exact);
            let (x, y, r) = (1.0 + t.tx, 1.0 + t.ty, 1.0 + t.offset_1);
            assert!((x - r).abs() < 1.0e-12 && (y - r).abs() < 1.0e-12, "({x}, {y}), {r}");
            let through = (Vec2::new(2.0, 1.0) - Vec2::new(x, y)).length();
            assert!((through - r).abs() < 1.0e-12, "({x}, {y}), {r}");
            radii.push(r);
        }
        radii.sort_by(f64::total_cmp);
        assert!(
            (radii[0] - 1.0).abs() < 1.0e-12 && (radii[1] - 5.0).abs() < 1.0e-12,
            "{radii:?}"
        );
    }
}
