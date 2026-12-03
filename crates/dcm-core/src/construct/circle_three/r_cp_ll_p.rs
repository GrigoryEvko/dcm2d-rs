//! The root of a variable circle tangent to two lines with its centre at a distance from a point (task K.5):
//! `DCM2_r_cp_ll_p` (0x2ea250).
//!
//! The arithmetic follows the disassembly: each product and each sum is one rounding, in the sequence of the
//! instructions. `·` is `D3U_vec2::operator%` ([`Vec2::dot`]) and `×` is `D3U_vec2::operator*` ([`Vec2::cross`]).

use d3u::geom::Vec2;

use super::current_signed_distance;
use crate::branch::jbe;
use crate::construct::bond::BondData;
use crate::construct::circle_centre::valid_radius_with;
use crate::construct::dispatch::ZeroRadius;
use crate::model::kinds::ConstraintKind;

/// `DCM2_g_misc::valid_radius(g, r)` (0x5d5a20) for the geometry that moves in the bond `moving` of the solver,
/// with the answer of geometry slot 59 (`allow_zero_radius`) in `zero`. The result is `None` if the caller must ask
/// the frustum first: `zero` becomes [`ZeroRadius::Asked`]. O(1).
///
/// # Panics
///
/// For a radius between −L and L with [`ZeroRadius::Stop`]: the caller of the root gives no answer.
fn valid_radius_zero(r: f64, linear: f64, (zero, moving): (&mut ZeroRadius, usize)) -> Option<bool> {
    let mut asked = false;
    let valid = valid_radius_with(r, linear, || match *zero {
        ZeroRadius::Answer(answer) => {
            *zero = ZeroRadius::Used(answer);
            answer
        }
        ZeroRadius::Used(answer) => answer,
        ZeroRadius::Ask | ZeroRadius::Asked(..) => {
            *zero = ZeroRadius::Asked(moving, crate::construct::geometry::frustum_read_count());
            asked = true;
            false
        }
        ZeroRadius::Stop => panic!(
            "geometry slot 59 (allow_zero_radius) of valid_radius (0x5d5a20) in DCM2_r_cp_ll_p (0x2ea250) asks the \
             frustum, and the caller of the root gives no answer: this caller comes with task G.7"
        ),
    });
    (!asked).then_some(valid)
}

/// The direction of the line of a tangent bond of `DCM2_r_cp_ll_p` (0x2ea2f0 thru 0x2eaaa7), with the radius `r` of
/// the circle of the first bond. O(1).
///
/// u is `gm_direction_f`. With a specified alignment, u changes its sign for the alignment byte +240 set. Else u
/// changes its sign for the kept root 2 ([`BondData::kept_root`]), and again if −r is more than the current signed
/// distance ([`current_signed_distance`], `comisd` with `jbe`, thus a NaN gives no change).
///
/// # Panics
///
/// As [`current_signed_distance`].
fn tangent_direction(b: &BondData, r: f64) -> Vec2 {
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
    if -r > current_signed_distance(b) {
        u = -u;
    }
    u
}

/// Return `true` if the two lines of `DCM2_r_cp_ll_p` give a circle that the root can describe (0x2ea478 thru
/// 0x2ea8fb). O(1).
///
/// With A the angular resolution, u1 × u2 below A, or a support relationship of the type 4 (`PARALLEL`) from `a1` to
/// `a2` ([`BondData::support_relationship`]), gives the parallel test. Else the test of the two lines that cross.
///
/// - Two lines that cross: k1 = (f1 − f3) × u1 + d1, k2 = d2 + (f2 − f3) × u2, x = u2 × u1, m = ((1 − u2 · u1)² +
///   x²)·0.5, e = (k1 + k2)·m, w = k1·u2 − k2·u1, and q = e² − ((w · w) − (x²·l)·l)·(m + m), with l = |c3 − f3|.
///   `false` if L² is more than |m + m| and more than |e|, or if 0 > q.
/// - Parallel lines: the radius r = (((f2 − f1) × u1 − d1) − d2)·0.5 must be valid (`DCM2_g_misc::valid_radius`).
///   With s = (r + d1) + f1 × u1, w = s·(u1.y, −u1.x) − f3, and q = ((−u1) · f3)² − ((w · w) − l²): `false` for
///   L² ≤ |q| (`ja` not taken) and q ≤ 0 (`jbe`, also a NaN).
///
/// The result is `None` if the radius test must ask the frustum ([`valid_radius_zero`]).
///
/// # Panics
///
/// As [`valid_radius_zero`].
fn has_circle(
    a1: &BondData,
    a2: &BondData,
    f: [Vec2; 3],
    u: [Vec2; 2],
    d: [f64; 2],
    l: f64,
    zero: (&mut ZeroRadius, usize),
) -> Option<bool> {
    let g = a1.globals;
    let (linear, angular) = (g.linear, g.angular);
    let [f1, f2, f3] = f;
    let [u1, u2] = u;
    let [d1, d2] = d;
    let dot = u2.dot(u1);
    let x = u2.cross(u1);
    let parallel = a1.support_relationship(a2, ConstraintKind::PARALLEL);
    let square = linear * linear;
    // 0x2ea49a: `comisd A, |x|` with `ja` to the parallel lines, thus a NaN gives two lines that cross.
    if jbe(angular, x.abs()) && !parallel {
        let k1 = (f1 - f3).cross(u1) + d1;
        let k2 = d2 + (f2 - f3).cross(u2);
        let xx = x * x;
        let m = ((1.0 - dot) * (1.0 - dot) + xx) * 0.5;
        let twice = m + m;
        let e = (k1 + k2) * m;
        let w = u2 * k1 - u1 * k2;
        let q = e * e - (w.dot(w) - xx * l * l) * twice;
        // 0x2ea621: `comisd L², |m + m|` with `ja`, then `comisd L², |e|` with `ja` to the result −1.
        if square > twice.abs() && square > e.abs() {
            return Some(false);
        }
        return Some(jbe(0.0, q));
    }
    let r = (((f2 - f1).cross(u1) - d1) - d2) * 0.5;
    if !valid_radius_zero(r, linear, zero)? {
        return Some(false);
    }
    let s = (r + d1) + f1.cross(u1);
    let v = (-u1).dot(f3);
    let w = Vec2::new(u1.y, -u1.x) * s - f3;
    let q = v * v - (w.dot(w) - l * l);
    Some(square > q.abs() || q > 0.0)
}

/// The root of a variable circle tangent to the lines of `a1` and `a2`, with its centre at a distance from the
/// partner of `a3`: `DCM2_r_cp_ll_p(a1, a2, a3)` (0x2ea250). O(1).
///
/// With A the angular resolution (manager globals +96), c3 the position of the geometry that moves in `a3`
/// (`gm_value`), f the partners (`gm_value_f`), u1 and u2 the directions of the lines (`gm_direction_f`, with the sign
/// of the alignment, of the kept root 2, and of the current signed distance against −R for the radius R of the circle
/// of `a1`), and d1 and d2 the current signed distances ([`current_signed_distance`]) of `a1` and `a2`:
///
/// 1. −1 if the two lines give no circle (`has_circle`).
/// 2. n = unit(c3 − f3) (`D3U_vec2::normalise`). w = u1 + u2 if u2 · u1 > 0, else u1 − u2 (`jbe`, also a NaN).
///    p = unit(w) and q = unit((w.y, −w.x)).
/// 3. The root is 2 if A > |n · p|, else 1 for n · p > 0 and 0 for the other values. It gets 8 if A > |n · q|, else
///    4 if n · q > 0.
///
/// Measured with `gdb` in the CAD seeds 38398 (four calls, the root 5) and 30880 (two calls, the root 1): the roots
/// are the same as in the port. The function reads no geometry through the frustum.
///
/// The radius test of two parallel lines can ask geometry slot 59 (`allow_zero_radius`) of the circle that moves in
/// the bond `zero.1`. If `zero.0` has no answer, it becomes [`ZeroRadius::Asked`] and the result is −1, which the
/// caller does not use.
///
/// # Panics
///
/// As [`current_signed_distance`], and for a radius test that asks the frustum with [`ZeroRadius::Stop`].
#[must_use]
pub fn r_cp_ll_p(a1: &BondData, a2: &BondData, a3: &BondData, zero: (&mut ZeroRadius, usize)) -> i32 {
    let angular = a1.globals.angular;
    let c3 = a3.gm_value();
    let r = a1.radius();
    let u1 = tangent_direction(a1, r);
    let u2 = tangent_direction(a2, r);
    let f = [a1.gm_value_f(), a2.gm_value_f(), a3.gm_value_f()];
    let d = [current_signed_distance(a1), current_signed_distance(a2)];
    let l = (c3 - f[2]).length();
    if has_circle(a1, a2, f, [u1, u2], d, l, zero) != Some(true) {
        return -1;
    }
    let n = (c3 - f[2]).normalised();
    let w = if u2.dot(u1) > 0.0 { u1 + u2 } else { u1 - u2 };
    let p = w.normalised();
    let q = Vec2::new(w.y, -w.x).normalised();
    let (along, across) = (n.dot(p), n.dot(q));
    let mut root = if angular > along.abs() {
        2
    } else {
        i32::from(along > 0.0)
    };
    if angular > across.abs() {
        root += 8;
    } else if across > 0.0 {
        root += 4;
    }
    root
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A radius more than L or less than −L needs no answer. A radius between −L and L asks, then uses the answer.
    #[test]
    fn a_zero_radius_asks_the_frustum_once() {
        let mut zero = ZeroRadius::Ask;
        assert_eq!(valid_radius_zero(1.0, 1.0e-8, (&mut zero, 1)), Some(true));
        assert_eq!(valid_radius_zero(-1.0, 1.0e-8, (&mut zero, 1)), Some(false));
        assert_eq!(zero, ZeroRadius::Ask);
        assert_eq!(valid_radius_zero(0.0, 1.0e-8, (&mut zero, 1)), None);
        assert!(matches!(zero, ZeroRadius::Asked(1, _)));
        let mut zero = ZeroRadius::Answer(true);
        assert_eq!(valid_radius_zero(0.0, 1.0e-8, (&mut zero, 0)), Some(true));
        assert_eq!(zero, ZeroRadius::Used(true));
        assert_eq!(valid_radius_zero(0.0, 1.0e-8, (&mut zero, 0)), Some(true));
    }
}
