//! The construction of a variable circle through a point, tangent to a line, and with its centre at a distance from a
//! second point (task G.7): `DCM2_t_cp_pl_p` (0x2eab70).
//!
//! The arithmetic follows the disassembly: each product and each sum is one rounding, in the sequence of the
//! instructions. `·` is `D3U_vec2::operator%` ([`Vec2::dot`]) and `×` is `D3U_vec2::operator*` ([`Vec2::cross`]).

use d3u::geom::Vec2;
use d3u::maths;

use super::t_c_ppp::signed_distance;
use crate::branch::{jb, jbe};
use crate::construct::bond::BondData;
use crate::construct::circle_centre::{then_offset_1, valid_radius};
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;
use crate::system::star::gm_distance_to_point;

/// The radius −1 that the original writes for a solution that does not exist. It is not a valid radius.
const NO_RADIUS: f64 = -1.0;

/// The normal (u.y, −u.x) of a direction: `D3U_vec2(u.y, −u.x)`. O(1).
fn normal(u: Vec2) -> Vec2 {
    Vec2::new(u.y, -u.x)
}

/// The centre and the radius of `DCM2_t_cp_pl_p` for the point f1 on the line of `a2` (0x2ead18 thru 0x2eb11d).
/// O(1).
///
/// With v = f1 − f3, n = (u.y, −u.x), m = (2·v) · n, and x = m² − (v · v − h²)·4 for the value h of `a3`: `None` if
/// x ≤ −L·L (`jbe`, also a NaN). z = 0 if L·L > |x|, else √x. The centre is f1 + ((−m − z)·0.5)·n. The centre
/// becomes f1 + ((z − m)·0.5)·n if [(c − f3) × u > 0] is not the bit 0 of k, or else if [0 > (c − f2) × u] is not
/// the kept root of `a2` minus 1. The radius is |c − f1|, or −1 for |(c − f3) × u| > L with [(c − f3) × u > 0] not
/// the bit 0 of k, or for |(c − f1) · u| > L with [(c − f1) · u > 0] not the kept root minus 1.
fn on_line(a2: &BondData, f: [Vec2; 3], u: Vec2, h: f64, k: i32, linear: f64) -> Option<(Vec2, f64)> {
    let [f1, f2, f3] = f;
    let v = f1 - f3;
    let n = normal(u);
    let m = (v * 2.0).dot(n);
    let x = m * m - (v.dot(v) - h * h) * 4.0;
    if jbe(x, -linear * linear) {
        return None;
    }
    let z = if linear * linear > x.abs() { 0.0 } else { maths::sqrt(x) };
    let side = k & 1;
    let root = a2.kept_root().wrapping_sub(1);
    let mut centre = f1 + n * ((-m - z) * 0.5);
    let wrong_side = i32::from((centre - f3).cross(u) > 0.0) != side;
    if wrong_side || i32::from(0.0 > (centre - f2).cross(u)) != root {
        centre = f1 + n * ((z - m) * 0.5);
    }
    let radius = (centre - f1).length();
    let across = (centre - f3).cross(u);
    let along = (centre - f1).dot(u);
    // 0x2eafc3 thru 0x2eb109: the test of `along` runs only if the test of `across` keeps the radius.
    let across_wrong = !jbe(across.abs(), linear) && i32::from(across > 0.0) != side;
    let along_wrong = !jbe(along.abs(), linear) && i32::from(along > 0.0) != root;
    Some((centre, if across_wrong || along_wrong { NO_RADIUS } else { radius }))
}

/// The centre, the radius, and the status of `DCM2_t_cp_pl_p` for the point f1 off the line of `a2` (0x2eb000 thru
/// 0x2eb7a2). O(1).
///
/// With v = f1 − f3: the status 2 with the radius −1 if L ≤ |v · u| (`ja` not taken). Else:
///
/// 1. a = (f2 − f1) × u and b = (f2 − f3) × u. If a·b ≤ 0 (`jbe`), the side s is 1 and the flag e is set. Else s
///    is −1 if |b| > |a|, else 1, and e is |b| ≤ |a| (`setbe`).
/// 2. g = 1 if (2 for e, else 1) is not the kept root of `a2`, else −1. l = |v|, w = ((g·(f2 − f1)) × u), and x =
///    ((s + s)·l)² − ((((w + w)·l) + v · v) − h²)·4 for the value h of `a3`. `None` if x < 0 (`jb`, also a NaN).
/// 3. The radii are r1 = (−(s + s)·l − √x)·0.5 and r2 = (√x − (s + s)·l)·0.5, and the centres are ci = f1 +
///    ((s·ri + w)·g)·(u.y, −u.x).
/// 4. y1 = −(r1·(2·s) + w)·w and y2 = −((2·s)·r2 + w)·w. For yi ≥ 0 (`jb` not taken), ci moves by √yi·u, in the
///    direction −u for the bit 2 of k. Else ri becomes −1. The status is 2 if y1 ≥ 0 and y2 ≥ 0, else 1.
/// 5. The result is (c2, r2) if r1 ≤ L (`jbe`, also a NaN), else (c1, r1).
fn off_line(a2: &BondData, f: [Vec2; 3], u: Vec2, h: f64, k: i32, linear: f64) -> Option<(Vec2, f64, TStatus)> {
    let [f1, f2, f3] = f;
    let v = f1 - f3;
    if jbe(linear, v.dot(u).abs()) {
        return Some((Vec2::new(0.0, 0.0), NO_RADIUS, TStatus::Exact));
    }
    let a = (f2 - f1).cross(u);
    let b = (f2 - f3).cross(u);
    // 0x2eb1bc: `comisd a·b, 0` with `jbe`, then `cmova` and `setbe` of |b| against |a|.
    let (s, e): (i32, bool) = if jbe(a * b, 0.0) {
        (1, true)
    } else {
        let e = jbe(b.abs(), a.abs());
        (if e { 1 } else { -1 }, e)
    };
    let g = if (if e { 2 } else { 1 }) != a2.kept_root() {
        1
    } else {
        -1
    };
    let length = v.length();
    let (sf, gf) = (f64::from(s), f64::from(g));
    let twice = (sf + sf) * length;
    let w = ((f2 - f1) * gf).cross(u);
    let x = twice * twice - ((((w + w) * length) + v.dot(v)) - h * h) * 4.0;
    if jb(x, 0.0) {
        return None;
    }
    let q = maths::sqrt(x);
    let mut r1 = (-twice - q) * 0.5;
    let mut r2 = (q - twice) * 0.5;
    let n = normal(u);
    let mut c1 = f1 + n * ((sf * r1 + w) * gf);
    let mut c2 = f1 + n * ((sf * r2 + w) * gf);
    let double = f64::from(s.wrapping_add(s));
    let y1 = -(r1 * double + w) * w;
    let y2 = -(double * r2 + w) * w;
    let back = k & 2 != 0;
    let moved = |c: &mut Vec2, y: f64, r: &mut f64| {
        if jb(y, 0.0) {
            *r = NO_RADIUS;
            return false;
        }
        let step = u * maths::sqrt(y);
        *c = if back { *c - step } else { *c + step };
        true
    };
    let exact = moved(&mut c1, y1, &mut r1) & moved(&mut c2, y2, &mut r2);
    let status = if exact { TStatus::Exact } else { TStatus::Resolution };
    Some(if jbe(r1, linear) {
        (c2, r2, status)
    } else {
        (c1, r1, status)
    })
}

/// Move a variable circle through the partner of `a1` (a point or a circle), tangent to the line of `a2`, with its
/// centre at the distance h (the value +64 of `a3`) from the partner of `a3`: `DCM2_t_cp_pl_p(a1, a2, a3, root, T)`
/// (0x2eab70). The function writes T and gives the status 1 or 2, or 0. O(1).
///
/// With L the manager globals +88, f the partners (`gm_value_f`), u the direction of the line (`gm_direction_f` of
/// `a2`), and k = root − 1:
///
/// 1. The status 0 if the signed distance
///    ([`dm_signed_distance`](crate::construct::non_rigid::dm_signed_distance)) of `a1` or of `a2` is more than L in
///    magnitude.
/// 2. With L more than the distance of f1 from the line (`DCM2_gm_distance_to_point`, `jbe`): the centre and the
///    radius of the point on the line, with the status 1. Else the centre, the radius, and the status of the point
///    off the line. Each path can give the status 0.
/// 3. A radius r that is not valid (`DCM2_g_misc::valid_radius`) gives the status 0. Else T gets the translation from
///    the centre of the circle (`gm_value`) to the new centre and `then_offset_1(r − R)`, with R the radius of the
///    circle.
///
/// The radius −1 of a solution that does not exist is not valid. In the original the centre of such a solution can
/// be (0, 0).
///
/// Measured with `gdb` in the CAD seed 6076 (calls with the root 1, f1 off the line): the bits of the translation and
/// of the radius change (the arguments of `then_translate` and `then_offset_1`) are the same as in the port, for
/// example (0x3f90e6e94cc45c00, 0x3fa458a26bc5aec0) and 0 in the call 1. In the COMSOL seed 16775 the six calls give
/// the status 0. The path of the point on the line is from the disassembly.
///
/// # Panics
///
/// For a partner of `a2` that is not a point or a line (`gm_distance_to_point`), and as [`valid_radius`] and
/// [`then_offset_1`].
pub fn t_cp_pl_p(a1: &BondData, a2: &BondData, a3: &BondData, root: i32, t: &mut Transform2d) -> TStatus {
    let linear = a1.globals.linear;
    let d1 = signed_distance(a1);
    let d2 = signed_distance(a2);
    let h = a3.value;
    if d1.abs() > linear || d2.abs() > linear {
        return TStatus::Failed;
    }
    let k = root.wrapping_sub(1);
    let f1 = a1.gm_value_f();
    let f3 = a3.gm_value_f();
    let u = a2.gm_direction_f();
    let f2 = a2.gm_value_f();
    let f = [f1, f2, f3];
    let solution = if jbe(linear, gm_distance_to_point(f1, a2.fixed(), a2.view())) {
        off_line(a2, f, u, h, k, linear)
    } else {
        on_line(a2, f, u, h, k, linear).map(|(c, r)| (c, r, TStatus::Resolution))
    };
    let Some((centre, radius, status)) = solution else {
        return TStatus::Failed;
    };
    if !valid_radius(radius, linear) {
        return TStatus::Failed;
    }
    t.then_translate(centre - a1.gm_value());
    then_offset_1(t, radius - a1.radius());
    status
}
