//! The real roots of a cubic and of a quartic polynomial: the unit `poly_34`, `DCM2_solve_cubic` (0x8592f0) and
//! `DCM2_solve_quartic` (0x859c70).
//!
//! Each polynomial has the leading coefficient 1. The functions keep the operation order of the disassembly, and the
//! maths goes through `d3u::maths`, thus the bits agree with the original. A compare that the disassembly makes with
//! `comisd` and `jbe` is written `a <= b || a.is_nan()`, which is `true` for a NaN.

use core::f64::consts::TAU;

use d3u::maths;

/// `maxsd dst, src`: `dst` if `dst > src`, else `src` (also for a NaN operand).
fn maxsd(dst: f64, src: f64) -> f64 {
    if dst > src { dst } else { src }
}

/// The real roots of x³ + a·x² + b·x + c: `DCM2_solve_cubic(roots, a, b, c, tol)` (0x8592f0). The result is the
/// number of roots (1 or 3) and the roots. The original does not read `tol`. O(1).
///
/// With q = (a·a − 3·b)/9 and r = ((c·27) + ((a + a)·a)·a − b·(9·a))/54:
///
/// - If (q·q)·q > r·r (`comisd` with `ja`), θ = `acos` of r/√(q·q·q), clamped into [−1, 1] (`maxsd(−1, x)`, thus a
///   NaN stays). With m = √q·(−2), the three roots are cos(θ/3)·m − a/3, cos((2π + θ)/3)·m − a/3, and
///   cos((θ − 2π)/3)·m − a/3.
/// - Else A = `pow`(|r| + √(r·r − q·q·q), 1/3)·s, with s = −1 unless r < 0 (`cmpnltsd`, thus a NaN gives −1). The root
///   is (q/A + A) − a/3, with q/A replaced by 0 if A is 0.
#[must_use]
pub fn solve_cubic(a: f64, b: f64, c: f64, tol: f64) -> (usize, [f64; 3]) {
    let _ = tol;
    let q = (a * a - 3.0 * b) / 9.0;
    let third = a / 3.0;
    let r = (c * 27.0 + (((a + a) * a) * a - b * (9.0 * a))) / 54.0;
    let r2 = r * r;
    let q3 = (q * q) * q;
    if q3 > r2 {
        let x = r / maths::sqrt(q3);
        let clamped = if x > 1.0 { 1.0 } else { maxsd(-1.0, x) };
        let theta = maths::acos(clamped);
        let m = maths::sqrt(q) * -2.0;
        let first = maths::cos(theta / 3.0) * m - third;
        let second = maths::cos((TAU + theta) / 3.0) * m - third;
        let last = maths::cos((theta - TAU) / 3.0) * m - third;
        return (3, [first, second, last]);
    }
    let sign = if r < 0.0 { 1.0 } else { -1.0 };
    let big = maths::pow(r.abs() + maths::sqrt(r2 - q3), 0.333_333_333_333_333_3) * sign;
    let small = if big == 0.0 { 0.0 } else { q / big };
    (1, [(small + big) - third, 0.0, 0.0])
}

/// One quadratic factor x² + p·x + s of [`solve_quartic_monic`]: the roots go to `roots[at]` and `roots[at + 1]`. The
/// result is `Some(1)` for a double root (tol > |p·p − 4·s|), `Some(2)` for two roots, and `None` for no real root
/// (p·p − 4·s ≤ 0, or a NaN). O(1).
///
/// The first root is 0.5·(−p − √D) if p > 0, else 0.5·(√D − p). The second root is s divided by the first, or 0 if
/// the first root is 0.
fn quadratic_factor(roots: &mut [f64; 4], at: usize, p: f64, s: f64, tol: f64) -> Option<usize> {
    let discriminant = p * p - 4.0 * s;
    if tol > discriminant.abs() {
        roots[at] = p * -0.5;
        return Some(1);
    }
    if discriminant <= 0.0 || discriminant.is_nan() {
        return None;
    }
    let root = maths::sqrt(discriminant);
    let sum = if p > 0.0 { -p - root } else { root - p };
    let first = 0.5 * sum;
    roots[at] = first;
    roots[at + 1] = if first == 0.0 { 0.0 } else { s / first };
    Some(2)
}

/// The static `solve_quartic(roots, a, b, c, d, tol, relative)` (0x859630): the real roots of
/// x⁴ + a·x³ + b·x² + c·x + d. The result is the number of roots (0 thru 4) and the roots. O(1).
///
/// 1. The resolvent cubic `DCM2_solve_cubic(−b, c·a − 4·d, (4·d·b − c·c) − (d·a)·a, tol)`.
/// 2. The first root y of the cubic with e = ((a·0.25)·a + y) − b ≥ 0 and f = (y·0.25)·y − d ≥ 0 (`comisd` with `jb`
///    and `jnb`, thus a NaN goes to the next root). No such root gives 0.
/// 3. P = √e, Q = √f, negated if 0.5·a·y − c < 0. The two factors are x² + (0.5·a + P)·x + (0.5·y + Q) and
///    x² + (0.5·a − P)·x + ((0.5·y + Q) − 2·Q).
/// 4. The tolerance of a double root is
///    `maxsd(|a|³, maxsd(|b|^1.5, maxsd(√|d|, |y|^1.5)))·relative/10` (`pow` for the powers).
fn solve_quartic_monic(a: f64, b: f64, c: f64, d: f64, tol: f64, relative: f64) -> (usize, [f64; 4]) {
    let mut roots = [0.0; 4];
    let (count, cubic) = solve_cubic(-b, c * a - 4.0 * d, (4.0 * d * b - c * c) - (d * a) * a, tol);
    let base = (a * 0.25) * a;
    let found = cubic[..count].iter().find_map(|&y| {
        let e = (base + y) - b;
        let f = (y * 0.25) * y - d;
        (e >= 0.0 && f >= 0.0).then_some((y, e, f))
    });
    let Some((y, e, f)) = found else {
        return (0, roots);
    };
    let p = maths::sqrt(e);
    let q = maths::sqrt(f);
    let half_a = 0.5 * a;
    let q = if half_a * y - c < 0.0 { -q } else { q };
    let first_p = half_a + p;
    let first_s = 0.5 * y + q;
    let pa = maths::pow(a.abs(), 3.0);
    let pb = maths::pow(b.abs(), 1.5);
    let pd = maths::sqrt(d.abs());
    let py = maths::pow(y.abs(), 1.5);
    let limit = maxsd(pa, maxsd(pb, maxsd(pd, py))) * relative / 10.0;
    let at = quadratic_factor(&mut roots, 0, first_p, first_s, limit).unwrap_or(0);
    let second = quadratic_factor(&mut roots, at, half_a - p, first_s - (q + q), limit).unwrap_or(0);
    (at + second, roots)
}

/// The real roots of x⁴ + a·x³ + b·x² + c·x + d: `DCM2_solve_quartic(roots, a, b, c, d, tol, relative)` (0x859c70).
/// The result is the number of roots (0 thru 4) and the roots, in the order of the factors. O(1).
///
/// If |d| > 1 (`comisd` with `ja`, thus a NaN does not scale), the function solves the reciprocal polynomial (the
/// coefficients c/d, b/d, a/d, and 1/d), then each root becomes 1/root. Else it solves the polynomial directly. Refer
/// to the static `solve_quartic` (0x859630, `solve_quartic_monic`) for the steps.
#[must_use]
pub fn solve_quartic(a: f64, b: f64, c: f64, d: f64, tol: f64, relative: f64) -> (usize, [f64; 4]) {
    if d.abs() <= 1.0 || d.is_nan() {
        return solve_quartic_monic(a, b, c, d, tol, relative);
    }
    let (count, mut roots) = solve_quartic_monic(c / d, b / d, a / d, 1.0 / d, tol, relative);
    for root in &mut roots[..count] {
        *root = 1.0 / *root;
    }
    (count, roots)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_cubic_with_three_roots_gives_the_three_roots() {
        // (x − 1)(x − 2)(x − 3) = x³ − 6x² + 11x − 6
        let (n, roots) = solve_cubic(-6.0, 11.0, -6.0, 0.0);
        assert_eq!(n, 3);
        let mut sorted = roots;
        sorted.sort_by(f64::total_cmp);
        for (r, e) in sorted.iter().zip([1.0, 2.0, 3.0]) {
            assert!((r - e).abs() < 1e-12, "{r} {e}");
        }
    }

    #[test]
    fn a_cubic_with_one_real_root_gives_that_root() {
        // (x − 2)(x² + 1) = x³ − 2x² + x − 2
        let (n, roots) = solve_cubic(-2.0, 1.0, -2.0, 0.0);
        assert_eq!(n, 1);
        assert!((roots[0] - 2.0).abs() < 1e-12);
    }

    #[test]
    fn a_quartic_with_four_roots_gives_the_four_roots() {
        // (x − 1)(x + 1)(x − 2)(x + 3) = x⁴ + x³ − 7x² − x + 6, with |d| > 1 for the reciprocal path
        let (n, roots) = solve_quartic(1.0, -7.0, -1.0, 6.0, 1e-10, 1e-10);
        assert_eq!(n, 4);
        let mut sorted = roots;
        sorted.sort_by(f64::total_cmp);
        for (r, e) in sorted.iter().zip([-3.0, -1.0, 1.0, 2.0]) {
            assert!((r - e).abs() < 1e-9, "{r} {e}");
        }
    }

    #[test]
    fn a_quartic_with_two_real_roots_gives_two_roots() {
        // (x² − 0.25)(x² + 0.5) = x⁴ + 0.25x² − 0.125. The resolvent has a double root, thus the roots have an error
        // of approximately 4e-9.
        let (n, roots) = solve_quartic(0.0, 0.25, 0.0, -0.125, 1e-10, 1e-10);
        assert_eq!(n, 2);
        let mut sorted = [roots[0], roots[1]];
        sorted.sort_by(f64::total_cmp);
        assert!(
            (sorted[0] + 0.5).abs() < 1e-8 && (sorted[1] - 0.5).abs() < 1e-8,
            "{sorted:?}"
        );
    }
}
