//! The root of a variable circle through or tangent to a partner and tangent to two lines (task K.5):
//! `DCM2_r_c_pll` (0x2f21e0).
//!
//! The arithmetic follows the disassembly: each product and each sum is one rounding, in the sequence of the
//! instructions. `·` is `D3U_vec2::operator%` ([`Vec2::dot`]) and `×` is `D3U_vec2::operator*` ([`Vec2::cross`]).

use d3u::geom::Vec2;
use d3u::maths;

use super::current_signed_distance;
use crate::branch::jbe;
use crate::construct::bond::BondData;

/// Divide each coordinate of `v` by `d`: `D3U_vec2::operator/(double)` (0xb5f130, `divpd`). O(1).
fn divided(v: Vec2, d: f64) -> Vec2 {
    Vec2::new(v.x / d, v.y / d)
}

/// The direction `u` of a partner line at `f`, with the sign that points to the side of the centre `c` of the circle:
/// u, or −u if 0 > (c − f) × u. O(1).
fn side_direction(u: Vec2, c: Vec2, f: Vec2) -> Vec2 {
    if 0.0 > (c - f).cross(u) { -u } else { u }
}

/// The root of a circle through (or at a distance from) the partner of `a1` and tangent to the lines of `a2` and
/// `a3`: `DCM2_r_c_pll(a1, a2, a3)` (0x2f21e0). The root is 1 or 2, or −1. O(1).
///
/// With A the manager globals +96 and Lg the g2 globals +88 of `a1`, r the radius of the circle, f1, f2, and f3 the
/// partners, and d1, d2, and d3 the current signed distances of the three bonds
/// ([`current_signed_distance`]):
///
/// 1. u2 and u3 are the directions of the lines of `a2` and `a3`, with the sign that points to the side of the
///    centre (`side_direction`). u2 changes its sign again if −r > d2, and u3 if −r > d3.
/// 2. With c = u2 · u3 and s = u2 × u3, q = 0.5·((1 − c)² + s²). The root is −1 if A² > q (two lines with the same
///    direction).
/// 3. e3 = (d1 − d3) − (f3 − f1) × u3 and e2 = (d1 − d2) − (f2 − f1) × u2. The root is 2 if Lg > |e3| or Lg > |e2|,
///    and −1 if 0 > e2·e3.
/// 4. With n = (u2.y, −u2.x), b = (s·e2)·u2 + (c·e2 + e3)·n, and t = ±√(2·e3·e2/q) (the sign of e3), the two
///    centres are f1 + (b + t·(u2 − u3))/q and f1 + (b − t·(u2 − u3))/q.
/// 5. The root is 2 if the first centre is not farther from the centre of the circle than the second (`comisd` with
///    `setbe`, thus a NaN gives 2), else 1.
///
/// # Panics
///
/// As [`current_signed_distance`], and for a bond with no geometry that moves.
#[must_use]
pub fn r_c_pll(a1: &BondData, a2: &BondData, a3: &BondData) -> i32 {
    let g = a1.globals;
    let (angular, lg) = (g.angular, g.accuracy);
    let m2 = a2.moving().value(a2.view());
    let m3 = a3.moving().value(a3.view());
    let r = a1.radius();
    let (f1, f2, f3) = (a1.gm_value_f(), a2.gm_value_f(), a3.gm_value_f());
    let (w2, w3) = (f2 - f1, f3 - f1);
    let mut u2 = side_direction(a2.gm_direction_f(), m2, f2);
    let mut u3 = side_direction(a3.gm_direction_f(), m3, f3);
    let d1 = current_signed_distance(a1);
    let d2 = current_signed_distance(a2);
    let d3 = current_signed_distance(a3);
    if -r > d2 {
        u2 = -u2;
    }
    if -r > d3 {
        u3 = -u3;
    }
    let cosine = u2.dot(u3);
    let sine = u2.cross(u3);
    let q = 0.5 * ((1.0 - cosine) * (1.0 - cosine) + sine * sine);
    if angular * angular > q {
        return -1;
    }
    let e3 = d1 - d3 - w3.cross(u3);
    let e2 = d1 - d2 - w2.cross(u2);
    if lg > e3.abs() || lg > e2.abs() {
        return 2;
    }
    if 0.0 > e2 * e3 {
        return -1;
    }
    let n = Vec2::new(u2.y, -u2.x);
    let b = u2 * (sine * e2) + n * (cosine * e2 + e3);
    let s = maths::sqrt((e3 + e3) * e2 / q);
    // `cmpltsd` and `blendvpd`: −s for e3 < 0, else s (a NaN keeps s).
    let t = if e3 < 0.0 { -s } else { s };
    let p1 = f1 + divided(b + (u2 - u3) * t, q);
    let p2 = f1 + divided(b - (u2 - u3) * t, q);
    let c = a1.moving().value(a1.view());
    let second = (p2 - c).length();
    let first = (p1 - c).length();
    i32::from(jbe(first, second)) + 1
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::construct::bond::BondGlobals;
    use crate::construct::bond::tests::{circle, data, globals, line, point};
    use crate::construct::geometry::BondGeometry;
    use crate::model::kinds::ConstraintKind;

    /// A value from its bits.
    fn f(bits: u64) -> f64 {
        f64::from_bits(bits)
    }

    /// A bond of the circle of the CAD model of the seed 14570 with the partner `fixed` and the root 79.
    fn bond(fixed: BondGeometry<'static>, kind: ConstraintKind) -> BondData<'static> {
        let c = circle(
            f(0xbff4_b70f_b15e_f7e7),
            f(0xbff7_308c_33ce_5728),
            f(0x3fe3_3333_3333_3334),
        );
        let g = BondGlobals {
            accuracy: 6.716_849_298_982_197e-14,
            ..globals()
        };
        BondData::with_root(Some(c), Some(fixed), Some(data(kind, 0.0)), false, 79, 0.0, g)
    }

    /// The first two calls of `DCM2_r_c_pll` in the CAD model of the seed 14570 (size 30), measured with `gdb` at
    /// 0x2f2711: a point and two TANGENT lines, in the two orders of the lines. The two centres are the bits of the
    /// original, and the roots are 1 and 2.
    #[test]
    fn the_two_orders_of_the_lines_of_the_cad_seed_14570() {
        let tangent = ConstraintKind::TANGENT;
        let a1 = bond(point(f(0xc009_9999_9999_999a), -0.75), ConstraintKind::DISTANCE);
        let l1 = bond(
            line(
                (f(0xbfe4_b582_20bc_4263), f(0xbfff_1ed8_d60a_c5f7)),
                (f(0xbfb7_2d59_c45f_1fcc), f(0x3fef_de5b_6e02_cbae)),
            ),
            tangent,
        );
        let l2 = bond(
            line(
                (f(0xbfd3_3333_3333_3334), f(0xbfec_cccc_cccc_cccd)),
                (f(0xbfef_f510_453f_92f3), f(0x3faa_7289_0d2b_c910)),
            ),
            tangent,
        );
        assert_eq!(r_c_pll(&a1, &l1, &l2), 1);
        assert_eq!(r_c_pll(&a1, &l2, &l1), 2);
        // Two parallel lines with the same direction give −1, and a line through the partner gives 2.
        let l3 = bond(
            line((0.0, -3.0), (f(0xbfb7_2d59_c45f_1fcc), f(0x3fef_de5b_6e02_cbae))),
            tangent,
        );
        assert_eq!(r_c_pll(&a1, &l1, &l3), -1);
        let through = bond(line((f(0xc009_9999_9999_999a), -0.75), (1.0, 0.0)), tangent);
        assert_eq!(r_c_pll(&a1, &through, &l1), 2);
    }
}
