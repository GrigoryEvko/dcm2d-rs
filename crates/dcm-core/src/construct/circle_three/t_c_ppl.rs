//! The construction of a variable circle through or tangent to two partners with the alias 0 (points or circles) and
//! tangent to a line (task G.7): `DCM2_t_c_ppl` (0x2f02e0).
//!
//! The arithmetic follows the disassembly: each product and each sum is one rounding, in the sequence of the
//! instructions. `·` is `D3U_vec2::operator%` ([`Vec2::dot`]) and `×` is `D3U_vec2::operator*` ([`Vec2::cross`]).

use d3u::geom::Vec2;
use d3u::maths;

use super::current_signed_distance;
use super::roots::c_ppl_estimate_errors_int;
use super::t_c_ppp::{aligned, signed_distance};
use crate::branch::jbe;
use crate::construct::bond::BondData;
use crate::construct::circle_centre::{then_offset_1, valid_radius};
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;

/// The direction of the line of the bond `b` for `DCM2_t_c_ppl` (0x2f04e3 thru 0x2f0c0b). O(1).
///
/// u is `gm_direction_f`. With a specified alignment, u changes its sign for the alignment byte +240 set. Else u
/// changes its sign for the kept root 2 ([`BondData::kept_root`]), and again if −R is more than the current signed
/// distance ([`current_signed_distance`]), with R the radius of the circle of `b` (`comisd` with `jbe`, thus a NaN
/// gives no change).
///
/// # Panics
///
/// As [`current_signed_distance`] and [`BondData::radius`].
fn line_direction(b: &BondData) -> Vec2 {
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

/// `max` as `cmplesd` with `blendvpd` gives it: `m` if e ≤ m, else e (thus e for a NaN).
fn larger(e: f64, m: f64) -> f64 {
    if e <= m { m } else { e }
}

/// Move a variable circle through or tangent to the partners of `a1` and `a2` (the alias 0, points or circles) and
/// tangent to the line of `a3`: `DCM2_t_c_ppl(a1, a2, a3, root, T)` (0x2f02e0). The function writes T and gives the
/// status 2, or 0. O(1).
///
/// With L and A the manager globals +88 and +96, R and c the radius (slot 54) and the centre (slot 53) of the circle
/// of `a1`, f the partners (`gm_value_f`), and u the direction of the line of `a3`. u is `gm_direction_f`. With a
/// specified alignment, u changes its sign for the alignment byte +240 set. Else u changes its sign for the kept root
/// 2, and again if −R is more than the current signed distance of `a3`:
///
/// 1. d1 and d2 are the signed distances ([`dm_signed_distance`](crate::construct::non_rigid::dm_signed_distance))
///    of `a1` and `a2`, as |d| or −|d| for a specified alignment (byte +240). d3 is the signed distance of `a3`.
/// 2. w = f1 − f2 and q = w · w. The status 0 if L² > q. k = w × u, s = w · u, e = d2 − d1, and a = 1 − (e·k)/q. The
///    status 0 if L > |a|.
/// 3. m = (k − d2) + d1, v10 = ((0.5·((f1 − f3) + (f2 − f3))) × u − d3) + h with h = 0.5·(d1 + d2), g = e²/q − 1,
///    v50 = (s·v10)·g, v58 = (v10² − ((0.25·a)·a)·q)·g, b = m², and x = v50² − b·v58.
/// 4. `c_ppl_estimate_errors_int` (0x2ed280) for the three permutations gives the largest differences eb, ev, and ex
///    to b, v50, and x (`cmplesd` with `blendvpd`, from −1).
/// 5. The status 0 if −ex > x. With ex ≤ x (`jbe`, also a NaN), z = √x, else z = 0.
/// 6. With eb ≤ b (`jbe`, also a NaN): t1 = (z − v50)/b and t2 = (−v50 − z)/b. Else the status 0 if ev > |v50|, and
///    t1 = t2 = (−v58·0.5)/v50.
/// 7. The two values change places if 0 > a, and with the bit 0x200 of the root if |t1 − p| > |t2 − p|, with p =
///    ((c − f1) × w)/q.
/// 8. The value t is t1 for the bit 1 of the root, else t2. The radius is r = (s·t + v10)/a − h. A radius that is not
///    valid (`DCM2_g_misc::valid_radius`) gives the status 0.
/// 9. The new centre is (0.5·(f1 + f2) + ((e·(h + r))/q)·w) + t·(w.y, −w.x). T gets the translation from c to the new
///    centre and `then_offset_1(r − R)`.
///
/// Measured with `gdb` in the CAD seed 18682 (four calls with the root 1): the status 2, and the bits of the
/// translation and of the radius change (the arguments of `then_translate` and `then_offset_1`) are the same as in
/// the port. For example the translation (0xbf8f363d03618200, 0x3f7543236f16b900) and the change 0x3f8541b0b79ef140
/// in the call 1.
///
/// # Panics
///
/// As [`current_signed_distance`], [`valid_radius`], and [`then_offset_1`].
pub fn t_c_ppl(a1: &BondData, a2: &BondData, a3: &BondData, root: i32, t: &mut Transform2d) -> TStatus {
    let g = a1.globals;
    let (linear, angular) = (g.linear, g.angular);
    let d1 = aligned(a1, signed_distance(a1));
    let d2 = aligned(a2, signed_distance(a2));
    let d3 = signed_distance(a3);
    let (f1, f2, f3) = (a1.gm_value_f(), a2.gm_value_f(), a3.gm_value_f());
    let w = f1 - f2;
    let (v63, v64) = (f2 - f3, f1 - f3);
    let q = w.dot(w);
    if linear * linear > q {
        return TStatus::Failed;
    }
    let u = line_direction(a3);
    let k = w.cross(u);
    let s = w.dot(u);
    let e = d2 - d1;
    let a = 1.0 - e * k / q;
    if linear > a.abs() {
        return TStatus::Failed;
    }
    let h = 0.5 * (d1 + d2);
    let v10 = (((v64 + v63) * 0.5).cross(u) - d3) + h;
    let b = {
        let m = (k - d2) + d1;
        m * m
    };
    let gain = e * e / q - 1.0;
    let v50 = s * v10 * gain;
    let v58 = (v10 * v10 - 0.25 * a * a * q) * gain;
    let x = v50 * v50 - b * v58;
    let (mut eb, mut ev, mut ex) = (-1.0, -1.0, -1.0);
    for permutation in 0..3 {
        let [b_k, v_k, x_k] = c_ppl_estimate_errors_int(permutation, [f1, f2, f3], u, [d1, d2, d3], linear, angular);
        eb = larger((b_k - b).abs(), eb);
        ev = larger((v_k - v50).abs(), ev);
        ex = larger((x_k - x).abs(), ex);
    }
    if -ex > x {
        return TStatus::Failed;
    }
    let z = if jbe(ex, x) { maths::sqrt(x) } else { 0.0 };
    let (mut t1, mut t2) = if jbe(eb, b) {
        ((z - v50) / b, (-v50 - z) / b)
    } else {
        if ev > v50.abs() {
            return TStatus::Failed;
        }
        let one = -v58 * 0.5 / v50;
        (one, one)
    };
    if 0.0 > a {
        (t1, t2) = (t2, t1);
    }
    if root & 0x200 != 0 {
        let c = a1.moving().value(a1.view());
        let p = (c - f1).cross(w) / q;
        if (t1 - p).abs() > (t2 - p).abs() {
            (t1, t2) = (t2, t1);
        }
    }
    let along = if root & 1 != 0 { t1 } else { t2 };
    let radius = (s * along + v10) / a - h;
    if !valid_radius(radius, linear) {
        return TStatus::Failed;
    }
    let mut centre = (f1 + f2) * 0.5;
    centre = centre + w * (e * (h + radius) / q);
    centre = centre + Vec2::new(w.y, -w.x) * along;
    let c = a1.moving().value(a1.view());
    t.then_translate(centre - c);
    then_offset_1(t, radius - a1.radius());
    TStatus::Exact
}

#[cfg(test)]
mod tests {
    use super::larger;

    #[test]
    fn larger_takes_the_new_value_for_a_nan() {
        assert_eq!(larger(1.0, 2.0), 2.0);
        assert_eq!(larger(3.0, 2.0), 3.0);
        assert!(larger(f64::NAN, 2.0).is_nan());
        assert_eq!(larger(1.0, f64::NAN), 1.0);
    }
}
