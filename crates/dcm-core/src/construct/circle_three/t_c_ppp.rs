//! The construction of a variable circle through or tangent to three partners with the alias 0 (points or circles)
//! (task G.7): `DCM2_t_c_ppp` (0x2ee990) with `DCM2_circle_from_three_points` (0x2ed880).
//!
//! The arithmetic follows the disassembly: each product and each sum is one rounding, in the sequence of the
//! instructions. `·` is `D3U_vec2::operator%` ([`Vec2::dot`]) and `×` is `D3U_vec2::operator*` ([`Vec2::cross`]).

use d3u::geom::Vec2;
use d3u::maths;

use super::current_signed_distance;
use super::roots::{PppSystem, c_ppp_estimate_errors, distance_from_tangent_line};
use crate::branch::jbe;
use crate::construct::bond::BondData;
use crate::construct::circle_centre::{then_offset_1, valid_radius};
use crate::construct::non_rigid::dm_signed_distance;
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;
use crate::system::prepare::maxsd;

/// Divide each coordinate of `v` by `d`: `D3U_vec2::operator/(double)` (0xb5f130, `divpd`). O(1).
fn divided(v: Vec2, d: f64) -> Vec2 {
    Vec2::new(v.x / d, v.y / d)
}

/// The signed distance of a bond for the constructions of a variable circle: `DCM2_dm_signed_distance` with the
/// partner (+8), the value (+64), the order byte (+40), and the root argument (+44). O(1).
pub(super) fn signed_distance(b: &BondData) -> f64 {
    dm_signed_distance(b.fixed.as_ref(), b.value, b.order, b.root_argument, b.view())
}

/// The signed distance `s` of a bond with its specified alignment: |s|, or −|s| for the alignment byte +240 set.
/// Without a specified alignment, `s`. O(1).
pub(super) fn aligned(b: &BondData, s: f64) -> f64 {
    if !b.alignment_specified() {
        return s;
    }
    if b.alignment { -s.abs() } else { s.abs() }
}

/// The result of [`circle_from_three_points`]: the radius (`*a8`), the centre (`*a9`), and the count of solutions
/// (1 or 2).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct CircleThroughThree {
    /// The new radius
    pub(super) radius: f64,
    /// The new centre
    pub(super) centre: Vec2,
    /// 1 for one solution or a solution to the resolution, 2 for two separate solutions
    pub(super) count: i32,
}

/// `DCM2_circle_from_three_points(p1, d1, p2, d2, p3, d3, circle, &r, &c, root, L, E, Lg)` (0x2ed880): the circle
/// with the signed distances `d` from the three positions `p`. `radius` is the radius of `circle` (slot 54 with
/// `true`). `None` is the result 0. O(1).
///
/// 1. The positions become relative to their centroid ((p1 + p2) + p3)/3 (`divpd`). With the bit 4 of `root`, the
///    position and the distance 1 change places with 3, else with the bit 2, 1 changes places with 2.
/// 2. The system s is [`PppSystem`] of the positions and the distances. `None` if Lg² > |v15|. The coefficient v58 of
///    r² is (v63′ + v17·v18·v18) + (v78² − v75²) with v63′ = ((−2·v73)·v78)·v18 if Lg > |v75 + v78|, else the v58 of
///    the system. Then v79 = (v58·4)·constant, and the discriminant is x = v63² − v79.
/// 3. e7, e8, and e9 are [`c_ppp_estimate_errors`]. The system is not sure (U) if v63² > 0 and E > |v79|/v63², or if
///    |v58 − e9| > |v58|.
/// 4. With U: `None` for the bit 1 of `root`, or for |v58 − e9| > |v63|. The radius is −constant/v63, or `radius`
///    if L is more than this value. The count is 1.
/// 5. Else with m = max(E·v79, max(E·v63², |x − e7|)) (`maxsd`) more than x: the radius is −v63/(v58 + v58), and the
///    count is 1.
/// 6. Else the two radii are r1 = −(v63 − √x)/(v58 + v58) and r2 = −(v63 + √x)/(v58 + v58). The one radius that is
///    valid (`DCM2_g_misc::valid_radius`, first r1, then r2) is the radius. If the two are valid, or the two are not
///    valid, the radius is r2 for the bit 1 of `root`, else r1.
/// 7. With the bits 0xC0 of `root`: the distance t of `distance_from_tangent_line` (the positions 1 or 2 change
///    places with 3 if L > |d1|, or else if L > |d2|) keeps the radius if t > L for the bit 0x40, or if L > t without
///    it. Else the other radius of step 6 is the radius. The count is 1, plus 1 if |r2 − (−(√e7 + e8)/(e9 + e9))| ≤
///    10·Lg (`setbe`, thus also for a NaN).
/// 8. A radius r that is not valid gives `None`. With k = v68·r + v69 and m = v78·r + v76, the centre is
///    ((v75·k − v67·m)/v15, (v73·k − v66·m)/(v67·v73 − v66·v75)) plus the centroid.
///
/// The original uses C `sqrt` for a negative value and `sqrtsd` for the other values: the bits are the same.
///
/// # Panics
///
/// As [`valid_radius`].
#[allow(clippy::too_many_arguments)]
pub(super) fn circle_from_three_points(
    p: [Vec2; 3],
    d: [f64; 3],
    radius: f64,
    root: i32,
    linear: f64,
    epsilon: f64,
    accuracy: f64,
) -> Option<CircleThroughThree> {
    let centroid = divided((p[0] + p[1]) + p[2], 3.0);
    let mut p = p.map(|q| q - centroid);
    let mut d = d;
    if root & 4 != 0 {
        p.swap(0, 2);
        d.swap(0, 2);
    } else if root & 2 != 0 {
        p.swap(0, 1);
        d.swap(0, 1);
    }
    let s = PppSystem::new(p, d);
    if accuracy * accuracy > s.v15.abs() {
        return None;
    }
    // 0x2edb94: `comisd Lg, |v75 + v78|` with `ja` to the other sequence of the sum (0x2ee040).
    let v58 = if accuracy > (s.v75 + s.v78).abs() {
        let v63 = ((-2.0 * s.v73) * s.v78) * s.v18;
        let v25 = s.v17 * s.v18 * s.v18;
        (v63 + v25) + (s.v78 * s.v78 - s.v75 * s.v75)
    } else {
        s.v58
    };
    let v79 = (v58 * 4.0) * s.constant;
    let x = s.v74 - v79;
    let [e7, e8, e9] = c_ppp_estimate_errors(p, d, accuracy);
    let v33 = (v58 - e9).abs();
    let m = maxsd(epsilon * v79, maxsd(epsilon * s.v74, (x - e7).abs()));
    let unsure = (s.v74 > 0.0 && epsilon > v79.abs() / s.v74) || v33 > v58.abs();
    let (radius, count) = if unsure {
        if root & 1 != 0 || v33 > s.v63.abs() {
            return None;
        }
        let one = -s.constant / s.v63;
        (if linear > one { radius } else { one }, 1)
    } else if !jbe(m, x) {
        (-s.v63 / (v58 + v58), 1)
    } else {
        let q = maths::sqrt(x);
        let two = v58 + v58;
        let r2 = -(s.v63 + q) / two;
        let r1 = -(s.v63 - q) / two;
        let (valid1, valid2) = (valid_radius(r1, linear), valid_radius(r2, linear));
        let (mut first, other) = if valid1 != valid2 {
            if valid1 { (r1, r2) } else { (r2, r1) }
        } else if root & 1 != 0 {
            (r2, r1)
        } else {
            (r1, r2)
        };
        if root & 0xC0 != 0 {
            let mut q = p;
            if linear > d[0].abs() {
                q.swap(0, 2);
            } else if linear > d[1].abs() {
                q.swap(1, 2);
            }
            let t = distance_from_tangent_line(q, first, &s);
            let keep = if root & 0x40 != 0 { t > linear } else { linear > t };
            if !keep {
                first = other;
            }
        }
        let estimate = -(maths::sqrt(e7) + e8) / (e9 + e9);
        (first, 1 + i32::from(jbe((r2 - estimate).abs(), accuracy * 10.0)))
    };
    if !valid_radius(radius, linear) {
        return None;
    }
    let k = s.v68 * radius + s.v69;
    let m = radius * s.v78 + s.v76;
    let centre = Vec2::new(
        (s.v75 * k - s.v67 * m) / s.v15,
        (s.v73 * k - s.v66 * m) / (s.v67 * s.v73 - s.v66 * s.v75),
    );
    Some(CircleThroughThree {
        radius,
        centre: centre + centroid,
        count,
    })
}

/// Move a variable circle through or tangent to the partners of `a1`, `a2`, and `a3` (the alias 0, points or
/// circles): `DCM2_t_c_ppp(a1, a2, a3, root, T)` (0x2ee990). The function writes T and gives the status 1 or 2, or 0.
/// O(1).
///
/// With L, A, and E the manager globals +88, +96, and +104, Lg the g2 globals +88, c and R the centre (`gm_value`)
/// and the radius (slot 54) of the circle of `a1`, and f the partners (`gm_value_f`):
///
/// 1. The status 0 if L is more than |f1 − f2|, |f2 − f3|, or |f3 − f1| (`comisd` with `ja`, thus a NaN continues).
/// 2. si is the signed distance of the bond i ([`dm_signed_distance`]). With a specified alignment, si becomes |si|, or
///    −|si| for the alignment byte +240 set.
/// 3. Three partners on a line (A > |unit(f1 − f2) × unit(f1 − f3)|): if L > |si − ci| for the three bonds, with si
///    the signed distance before the alignment and ci the current signed distance ([`current_signed_distance`]), T
///    becomes the identity and the status is 1. Else 0.
/// 4. Else `DCM2_circle_from_three_points` (0x2ed880) of the partners and the distances of step 2 gives the radius r
///    and the centre q, or the status 0. T gets the translation q − c and `then_offset_1(r − R)`. The status is the
///    count of the solutions.
///
/// Measured with `gdb` in the CAD seed 28463 (six calls from the row 0 of `variable_circle_compute_from_three`, the
/// roots 257 and 259): the result 2 and the bits of the radius and of the centre of `DCM2_circle_from_three_points`
/// are the same as in the port.
///
/// # Panics
///
/// As [`dm_signed_distance`], [`current_signed_distance`], `DCM2_circle_from_three_points`, and [`then_offset_1`].
pub fn t_c_ppp(a1: &BondData, a2: &BondData, a3: &BondData, root: i32, t: &mut Transform2d) -> TStatus {
    let g = a1.globals;
    let c = a1.gm_value();
    let r = a1.radius();
    let f = [a1.gm_value_f(), a2.gm_value_f(), a3.gm_value_f()];
    let lengths = [(f[0] - f[1]).length(), (f[1] - f[2]).length(), (f[2] - f[0]).length()];
    if lengths.iter().any(|&x| g.linear > x) {
        return TStatus::Failed;
    }
    let raw = [signed_distance(a1), signed_distance(a2), signed_distance(a3)];
    let d = [aligned(a1, raw[0]), aligned(a2, raw[1]), aligned(a3, raw[2])];
    let u = (f[0] - f[1]).normalised();
    let w = (f[0] - f[2]).normalised();
    // 0x2eec77: `comisd A, |u × w|` with `jbe` to the circle (0x2eed40).
    if g.angular > u.cross(w).abs() {
        let on = |b: &BondData, s: f64| g.linear > (s - current_signed_distance(b)).abs();
        if on(a1, raw[0]) && on(a2, raw[1]) && on(a3, raw[2]) {
            t.set_identity();
            return TStatus::Resolution;
        }
        return TStatus::Failed;
    }
    let Some(circle) = circle_from_three_points(f, d, r, root, g.linear, g.epsilon, g.accuracy) else {
        return TStatus::Failed;
    };
    t.then_translate(circle.centre - c);
    then_offset_1(t, circle.radius - r);
    if circle.count == 2 {
        TStatus::Exact
    } else {
        TStatus::Resolution
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A vector of the bits of its two coordinates.
    fn v(x: u64, y: u64) -> Vec2 {
        Vec2::new(f64::from_bits(x), f64::from_bits(y))
    }

    #[test]
    fn the_first_circle_of_the_cad_seed_28463() {
        // Measured with `gdb` at the entry and at the return (0x2eee07) of the first call.
        let p = [
            v(0xbfe5_5980_48d8_e3cd, 0x3fd0_4f81_7b04_7c3f),
            v(0x3fb2_ee64_619a_4910, 0x3fbb_7004_0d70_408c),
            v(0xbfe9_4b31_3531_ae8c, 0x3fee_10d2_d2c6_1000),
        ];
        let linear = f64::from_bits(0x3e45_798e_e230_8c3a);
        let epsilon = f64::from_bits(0x3ce4_0000_0000_0000);
        let accuracy = f64::from_bits(0x3d15_6320_c0a7_c39f);
        let circle = circle_from_three_points(p, [0.0; 3], 0.5, 257, linear, epsilon, accuracy)
            .expect("three separate points give a circle");
        assert_eq!(circle.count, 2);
        assert_eq!(circle.radius.to_bits(), 0x3fe4_a1d4_7061_bf71);
        assert_eq!(circle.centre.x.to_bits(), 0xbfc8_e60b_418e_4a48);
        assert_eq!(circle.centre.y.to_bits(), 0x3fe6_302a_08b0_2eb0);
    }

    #[test]
    fn three_points_on_a_line_give_no_circle() {
        let p = [Vec2::new(0.0, 0.0), Vec2::new(1.0, 1.0), Vec2::new(2.0, 2.0)];
        assert_eq!(circle_from_three_points(p, [0.0; 3], 1.0, 1, 1e-8, 1e-14, 1e-12), None);
    }
}
