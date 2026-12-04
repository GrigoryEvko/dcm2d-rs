//! The construction of a variable circle tangent to two lines with its centre at a distance from a point (task G.7):
//! `DCM2_t_cp_ll_p` (0x2e9310).
//!
//! The arithmetic follows the disassembly: each product and each sum is one rounding, in the sequence of the
//! instructions. `·` is `D3U_vec2::operator%` ([`Vec2::dot`]) and `×` is `D3U_vec2::operator*` ([`Vec2::cross`]).

use d3u::geom::Vec2;

use super::current_signed_distance;
use super::t_c_ppp::signed_distance;
use crate::branch::jbe;
use crate::construct::bond::BondData;
use crate::construct::circle_centre::{then_offset_1, valid_radius};
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;

/// Divide each coordinate of `v` by `d`: `D3U_vec2::operator/(double)` (0xb5f130, `divpd`). O(1).
fn divided(v: Vec2, d: f64) -> Vec2 {
    Vec2::new(v.x / d, v.y / d)
}

/// `D3U_vec2::normalise()` (0xb5f710) in place: `v / |v|` (`divpd`) with the scaled length ([`Vec2::length`]), or
/// (1, 0) for a length that is not more than 1e-20. A NaN length gives the division. O(1).
fn normalise(v: Vec2) -> Vec2 {
    let len = v.length();
    if len <= 1.0e-20 {
        Vec2::new(1.0, 0.0)
    } else {
        divided(v, len)
    }
}

/// The direction of the line of a tangent bond (0x2e93f1 thru 0x2e9474 and the branches at 0x2e9b20 thru 0x2ea054),
/// with the radius `r` of the circle of the first bond: `gm_direction_f`, with the opposite sign for the alignment
/// byte +240 of a specified alignment. Without a specified alignment, the opposite sign for the kept root 2
/// ([`BondData::kept_root`]), and again if −r is more than the current signed distance ([`current_signed_distance`],
/// `comisd` with `jbe`, thus a NaN gives no change). O(1).
fn tangent_direction(b: &BondData, r: f64) -> Vec2 {
    let mut u = b.gm_direction_f();
    if b.alignment_specified() {
        return if b.alignment { -u } else { u };
    }
    if b.kept_root() == 2 {
        u = -u;
    }
    if -r > current_signed_distance(b) {
        u = -u;
    }
    u
}

/// The side code of a candidate centre (0x2e98b2 thru 0x2e9991): with c = v·w1 and s = v·w2, the code is 2 for
/// A > |c| (`ja`), else 1 for c > 0 (`setnbe`) and 0 otherwise. Then 8 is added for A > |s| (`comisd` with `jbe`, a
/// NaN goes to the other branch), else 4 for s > 0. O(1).
fn side_code(v: Vec2, w1: Vec2, w2: Vec2, angular: f64) -> i32 {
    let c = v.dot(w1);
    let s = v.dot(w2);
    let mut code = if angular > c.abs() { 2 } else { i32::from(c > 0.0) };
    if jbe(angular, s.abs()) {
        if s > 0.0 {
            code += 4;
        }
    } else {
        code += 8;
    }
    code
}

/// The two candidates of `DCM2_t_cp_ll_p`: the offsets of the centre from f3, the radii, and the status.
struct Candidates {
    /// The first offset of the centre from f3 and its radius
    first: (Vec2, f64),
    /// The second offset of the centre from f3 and its radius
    second: (Vec2, f64),
    /// The status: 1 or 2
    status: TStatus,
}

/// Move a variable circle tangent to the lines of `a1` and `a2`, with its centre at the distance h (the value +64 of
/// `a3`) from the partner of `a3`: `DCM2_t_cp_ll_p(a1, a2, a3, root, T)` (0x2e9310). The function writes T and gives
/// the status 1 or 2, or 0. O(1).
///
/// With L, A, and E the manager globals +88, +96, and +104, R the radius of the circle of `a1` (slot 54), fi the
/// partners (`gm_value_f`), di the signed distances of `a1` and `a2` (`DCM2_dm_signed_distance`), u1 and u2 the
/// directions of the two lines (`tangent_direction`), and x = u2 × u1:
///
/// 1. Parallel lines (A > |x|, `jbe` to the other branch, thus a NaN gives two lines that cross): the status 0 for
///    u2 · u1 > 0. The radius r = (((f2 − f1) × u1 − d1) − d2)·0.5 must be valid. s = f1 × u1 + (d1 + r), v =
///    (−u1) · f3, w = s·n − f3 with n = (u1.y, −u1.x), and q = v² − (w · w − h²). For L² > |q|: one candidate with
///    t = −v. Else q ≤ 0 (`jbe`) gives the status 0, else t = √q − v and t′ = −v − √q. The offsets are
///    (s·n + t·u1) − f3. The status is 1 for |x| > E, else 2 (the root count of the two candidates stays 2).
/// 2. Two lines that cross: m = ((1 − u2 · u1)² + x²)·0.5, k1 = (f1 − f3) × u1 + d1, k2 = d2 + (f2 − f3) × u2, w =
///    k1·u2 − k2·u1, e = m·(k1 + k2), and c = w · w − x²·h·h. For L² > |m + m|: the status 0 for L > |e|, else one
///    root ρ = (−c·0.5)/e. Else q = e² − c·(m + m): for L² > |q| one root −e/(m + m), else q ≤ 0 gives 0, and the two
///    roots (√q − e)/(m + m) and (−e − √q)/(m + m) with the status 2. The offset of a root ρ is
///    ((ρ + k1)·u2 − (ρ + k2)·u1)/x (`divpd`).
/// 3. The selection: w1 = u1 + u2 for u2 · u1 > 0, else u1 − u2 (also a NaN), w2 = (w1.y, −w1.x), both normalised.
///    Each offset times σ (−1 for 0 > h, else 1), normalised, gives a side code (`side_code`). Each candidate gets
///    a vote for the bits 0 and 1 of `root` against its code, and with the bit 3 of `root` clear, for the bits 2 and
///    3. With −L > r1 and r2 > L, the second candidate. Else with −L > r2 and r1 > L, or with fewer votes for the
///    second candidate, the first candidate. Else with different votes, the second candidate. With the same votes,
///    the centre stays the zero vector of the original (0x2e94a3).
/// 4. The radius r of the selection must be valid. T gets the translation C − c (`gm_value` of `a1`) and
///    `then_offset_1(r − R)`.
///
/// # Panics
///
/// As [`current_signed_distance`], [`valid_radius`], and [`then_offset_1`].
pub fn t_cp_ll_p(a1: &BondData, a2: &BondData, a3: &BondData, root: i32, t: &mut Transform2d) -> TStatus {
    let g = a1.globals;
    let (linear, angular) = (g.linear, g.angular);
    let d1 = signed_distance(a1);
    let d2 = signed_distance(a2);
    let h = a3.value;
    // 0x2e93aa: `comisd 0.0, h` with `cmova`, thus a NaN gives 1.
    let sign: f64 = if 0.0 > h { -1.0 } else { 1.0 };
    let (f1, f2, f3) = (a1.gm_value_f(), a2.gm_value_f(), a3.gm_value_f());
    let radius = a1.radius();
    let u1 = tangent_direction(a1, radius);
    let u2 = tangent_direction(a2, radius);
    let dot = u2.dot(u1);
    let x = u2.cross(u1);
    let candidates = if jbe(angular, x.abs()) {
        crossing_candidates(a1, [f1, f2, f3], [u1, u2], [d1, d2], h, [dot, x])
    } else {
        parallel_candidates(a1, [f1, f2, f3], u1, [d1, d2], h, [dot, x])
    };
    let Some(Candidates { first, second, status }) = candidates else {
        return TStatus::Failed;
    };
    let w1 = if dot > 0.0 { u1 + u2 } else { u1 - u2 };
    let w2 = normalise(Vec2::new(w1.y, -w1.x));
    let w1 = normalise(w1);
    let c1 = side_code(normalise(first.0 * sign), w1, w2, angular);
    let c2 = side_code(normalise(second.0 * sign), w1, w2, angular);
    let mut v1 = i32::from(((root >> 1) | (c1 >> 1)) & 1 == 0 && (c1 ^ root) & 1 == 0);
    let mut v2 = i32::from((((c2 >> 1) | (root ^ c2)) & 1 | ((root >> 1) & 1)) == 0);
    if root & 8 == 0 {
        v1 += i32::from((((c1 >> 2) ^ (root >> 2)) & 1 | (c1 >> 3)) == 0);
        v2 += i32::from((((c2 >> 2) ^ (root >> 2)) & 1 | (c2 >> 3)) == 0);
    }
    let (r1, r2) = (first.1, second.1);
    let (centre, r) = if -linear > r1 && r2 > linear {
        (f3 + second.0, r2)
    } else if (-linear > r2 && r1 > linear) || v2 < v1 {
        (f3 + first.0, r1)
    } else if v2 != v1 {
        (f3 + second.0, r2)
    } else {
        (Vec2::new(0.0, 0.0), r1)
    };
    if !valid_radius(r, linear) {
        return TStatus::Failed;
    }
    t.then_translate(centre - a1.gm_value());
    then_offset_1(t, r - a1.radius());
    status
}

/// Step 1 of [`t_cp_ll_p`] (0x2e94d6 thru 0x2e97d3, and 0x2ea0b8): the candidates of two parallel lines, or `None`
/// for the status 0. O(1).
fn parallel_candidates(
    a1: &BondData,
    [f1, f2, f3]: [Vec2; 3],
    u1: Vec2,
    [d1, d2]: [f64; 2],
    h: f64,
    [dot, x]: [f64; 2],
) -> Option<Candidates> {
    let g = a1.globals;
    let linear = g.linear;
    // 0x2e94e0: `comisd u2 · u1, 0.0` with `jbe`, thus a NaN continues.
    if dot > 0.0 {
        return None;
    }
    let r = (((f2 - f1).cross(u1) - d1) - d2) * 0.5;
    if !valid_radius(r, linear) {
        return None;
    }
    // 0x2e957e: `comisd |x|, E` with `cmova`, thus a NaN gives 2.
    let status = if x.abs() > g.epsilon {
        TStatus::Resolution
    } else {
        TStatus::Exact
    };
    let s = f1.cross(u1) + (d1 + r);
    let v = (-u1).dot(f3);
    let n = Vec2::new(u1.y, -u1.x);
    let w = n * s - f3;
    let q = v * v - (w.dot(w) - h * h);
    // 0x2e9681: `comisd L², |q|` with `jbe` to the square root.
    let (t1, t2, status) = if jbe(linear * linear, q.abs()) {
        if jbe(q, 0.0) {
            return None;
        }
        let root = d3u::maths::sqrt(q);
        (root - v, -v - root, status)
    } else {
        (-v, -v, TStatus::Resolution)
    };
    Some(Candidates {
        first: ((n * s + u1 * t1) - f3, r),
        second: ((n * s + u1 * t2) - f3, r),
        status,
    })
}

/// Step 2 of [`t_cp_ll_p`] (0x2e9c40 thru 0x2e9f47, 0x2e9fd0, and 0x2ea128): the candidates of two lines that
/// cross, or `None` for the status 0. O(1).
fn crossing_candidates(
    a1: &BondData,
    [f1, f2, f3]: [Vec2; 3],
    [u1, u2]: [Vec2; 2],
    [d1, d2]: [f64; 2],
    h: f64,
    [dot, x]: [f64; 2],
) -> Option<Candidates> {
    let linear = a1.globals.linear;
    let xx = x * x;
    let m = ((1.0 - dot) * (1.0 - dot) + xx) * 0.5;
    let k1 = (f1 - f3).cross(u1) + d1;
    let k2 = d2 + (f2 - f3).cross(u2);
    let w = u2 * k1 - u1 * k2;
    let twice = m + m;
    let e = m * (k1 + k2);
    let c = w.dot(w) - xx * h * h;
    let square = linear * linear;
    // 0x2e9dde: `comisd L², |m + m|` with `ja`.
    let (rho1, rho2, status) = if square > twice.abs() {
        if linear > e.abs() {
            return None;
        }
        let rho = (-c * 0.5) / e;
        (rho, rho, TStatus::Resolution)
    } else {
        let q = e * e - c * twice;
        // 0x2e9e04: `comisd L², |q|` with `jbe` to the square root.
        if jbe(square, q.abs()) {
            if jbe(q, 0.0) {
                return None;
            }
            let root = d3u::maths::sqrt(q);
            ((root - e) / twice, (-e - root) / twice, TStatus::Exact)
        } else {
            let rho = -e / twice;
            (rho, rho, TStatus::Resolution)
        }
    };
    let offset = |rho: f64| divided(u2 * (rho + k1) - u1 * (rho + k2), x);
    Some(Candidates {
        first: (offset(rho1), rho1),
        second: (offset(rho2), rho2),
        status,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::construct::bond::tests::{circle, data, globals, line, point};
    use crate::construct::geometry::BondGeometry;
    use crate::model::kinds::ConstraintKind;

    /// A bond of the circle (1, 1) with the radius 1, the partner `fixed`, the type `kind`, and the value `v`.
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

    /// The lines y = 0 and x = 0 cross: the circle touches the two lines, and its centre (ρ, ρ) is at the distance 5
    /// from the point (0, 4). The two roots are ρ = (8 ± √136)/4, and the selection keeps the positive radius,
    /// because the other root is less than −L.
    #[test]
    fn the_circle_touches_the_two_lines_at_the_distance_from_the_point() {
        let a1 = bond(line((0.0, 0.0), (-1.0, 0.0)), ConstraintKind::TANGENT, 0.0);
        let a2 = bond(line((0.0, 0.0), (0.0, 1.0)), ConstraintKind::TANGENT, 0.0);
        let a3 = bond(point(0.0, 4.0), ConstraintKind::DISTANCE, 5.0);
        let mut t = Transform2d::IDENTITY;
        let status = t_cp_ll_p(&a1, &a2, &a3, 0, &mut t);
        assert_eq!(status, TStatus::Exact);
        let (x, y, r) = (1.0 + t.tx, 1.0 + t.ty, 1.0 + t.offset_1);
        assert!(
            (x.abs() - r).abs() < 1.0e-12,
            "the circle touches x = 0: ({x}, {y}), {r}"
        );
        assert!(
            (y.abs() - r).abs() < 1.0e-12,
            "the circle touches y = 0: ({x}, {y}), {r}"
        );
        let h = d3u::maths::sqrt(x * x + (y - 4.0) * (y - 4.0));
        assert!(
            (h - 5.0).abs() < 1.0e-12,
            "the centre is at 5 from (0, 4): ({x}, {y}), {h}"
        );
        assert!(r > 0.0);
    }

    #[test]
    fn the_side_code_has_the_bits_of_the_two_products() {
        let (w1, w2) = (Vec2::new(1.0, 0.0), Vec2::new(0.0, -1.0));
        assert_eq!(side_code(Vec2::new(1.0, -1.0), w1, w2, 1.0e-11), 1 + 4);
        assert_eq!(side_code(Vec2::new(0.0, 1.0), w1, w2, 1.0e-11), 2);
        assert_eq!(side_code(Vec2::new(-1.0, 0.0), w1, w2, 1.0e-11), 8);
    }
}
