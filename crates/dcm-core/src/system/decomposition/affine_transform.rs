//! `DCM2_affine_transform`: the transform of a `DCM2_affine_g_node`, and the functions that compute it.
//!
//! # The layout
//!
//! The transform has 0x48 bytes. The two vectors u (+0) and v (+16) are the two axes of the transform, and the four
//! doubles +32 thru +56 are the two scales (s1, s2), and the scalar product and the cross product of the axes after
//! the transform (c, s). The byte +64 is set when the transform is the identity to the relative resolution.
//!
//! `apply` (0xb29640) writes a point p in the coordinates of the two axes, scales each coordinate, and then turns the
//! axes so that their scalar product becomes c and their cross product becomes s.
//!
//! # The computes
//!
//! `compute` (0xb28a40) gets the three d nodes of the node (+536, +544, then +528), their values, the key of
//! `DCM2_affine_search::possible`, and the three resolutions of the manager globals (+88, +96, +104). The key selects
//! the axes and one of the functions `compute_p_p_p_p` (0xb26f50), `compute_p_l_p_p` (0xb274a0), `compute_p_p_l_p`
//! (0xb271d0), `compute_l_p_l_p` (0xb27c80), and `compute_2a` (0xb28150). These functions find the two scales so
//! that the two dimensions get their values. Most of them solve two quadratic equations with
//! `simultaneous_quadratics` (0xb26330).
//!
//! The functions read the geometries through [`AffineGeometries`], in the sequence of the original, because a part
//! child records each read.

use d3u::geom::Vec2;
use d3u::maths;

use crate::branch::{jbe, maxsd};

/// The bits of `key − 10` of the keys whose axes are the two lines of the third d node (+528): the keys 16, 17, 18,
/// 20, 21, 22, 24, 25, 26, and 48 (the mask 0x400001DDC0 at 0xb28ac0).
const ANGLE_AXES_KEYS: u64 = 0x40_0001_DDC0;

/// The geometry reads of the computes. Each function is one slot of `DCM2_geometry`.
pub(crate) trait AffineGeometries {
    /// The handle of a geometry
    type G: Copy;
    /// The type of the geometry (+24) is 1 (a line).
    fn is_line(&self, g: Self::G) -> bool;
    /// Slot 169, `value(true)`.
    fn value(&self, g: Self::G) -> Vec2;
    /// Slot 52, `line_direction(true, true)`.
    fn direction(&self, g: Self::G) -> Vec2;
    /// Slot 51, `line_base_point(true)`.
    fn base_point(&self, g: Self::G) -> Vec2;
}

/// A `DCM2_affine_transform`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AffineTransform {
    /// The first axis (+0)
    pub u: Vec2,
    /// The second axis (+16)
    pub v: Vec2,
    /// The scale of the first axis (+32)
    pub s1: f64,
    /// The scale of the second axis (+40)
    pub s2: f64,
    /// The scalar product of the axes after the transform (+48)
    pub c: f64,
    /// The cross product of the axes after the transform (+56)
    pub s: f64,
    /// The byte +64: the transform is the identity
    pub identity: bool,
}

impl AffineTransform {
    /// `DCM2_affine_transform::apply(p)` (0xb29640): the image of the point `p`. O(1).
    ///
    /// With a = p × v and b = p × u, the image is `((s1·u)·a − (s2·(c·u − s·(u.y, −u.x)))·b) / (u × v)`.
    #[must_use]
    pub fn apply(&self, p: Vec2) -> Vec2 {
        let (u, v) = (self.u, self.v);
        let a = p.cross(v);
        let first = scale(scale(u, self.s1), a);
        let b = p.cross(u);
        let normal = scale(Vec2::new(u.y, -u.x), self.s);
        let along = scale(u, self.c);
        let second = scale(scale(sub(along, normal), self.s2), b);
        let d = u.cross(v);
        let r = sub(first, second);
        Vec2::new(r.x / d, r.y / d)
    }
}

/// One d node of the compute: the two ends of its first bond (+120 and its pair), the value of slot 156
/// (`effective_value`), and the root of the chirality 1 of its dimension data (slot 40).
#[derive(Clone, Copy, Debug)]
pub(crate) struct AffineRecord<G> {
    /// The g node of the first bond, then of its pair
    pub ends: [G; 2],
    /// The value of slot 156
    pub value: f64,
    /// `DCM2_dimension_data::root(1)` (0x3842f0) of the dimension data
    pub root: i32,
}

/// The arguments of `compute` (0xb28a40).
#[derive(Clone, Copy, Debug)]
pub(crate) struct AffineInput<G> {
    /// The d nodes +528, +536, and +544 of the node, or null
    pub records: [Option<AffineRecord<G>>; 3],
    /// The key of `possible` (+556)
    pub key: i32,
    /// The output of `possible` (+560)
    pub out: i32,
    /// The manager globals +88, +96, and +104
    pub tolerances: [f64; 3],
}

/// The scalar product `k·w` (`operator*(double, D3U_vec2)` and `D3U_vec2::operator*(double)`, one product per
/// coordinate).
fn scale(w: Vec2, k: f64) -> Vec2 {
    Vec2::new(w.x * k, w.y * k)
}

/// `D3U_vec2::operator-`.
fn sub(a: Vec2, b: Vec2) -> Vec2 {
    Vec2::new(a.x - b.x, a.y - b.y)
}

/// The geometry of a record end. The original reads it through the pointer, thus a null record stops it.
fn end<G: Copy>(r: Option<AffineRecord<G>>, i: usize) -> G {
    r.expect("DCM2_affine_transform::compute reads a geometry of a d node that is null")
        .ends[i]
}

/// `DCM2_affine_transform::compute(...)` (0xb28a40) into `t`. The result is 1 for a success, 0 or −1 for a failure.
/// O(1).
///
/// Let a1 and a2 be the ends of the record +536, a5 and a6 those of +544, and a9 and a10 those of +528, with the
/// values a3, a7, and a11. E1, E2, and E3 are the three tolerances.
///
/// 1. The axes. For the keys of [`ANGLE_AXES_KEYS`] and 64: u and v are the directions of a9 and a10, and (c, s) is
///    (cos a11, sin a11). For the key 10: the directions of a1 and a5. For the keys 0 thru 9 (not 3 and 7): the
///    directions of the lines of the records, or the normals of one line, or for the key 0 the unit vectors from a2
///    to a1 and from a6 to a5. Then c = u·v and s = u × v. Each other key gives −1.
/// 2. The byte +64 becomes 0. If E2 > |u × v|: −1.
/// 3. The flips f1 and f2: the root of the chirality 1 of the data is 2, for a record that the key bits 3 and 0xC
///    select. For a key of 47 or less, a negative value (−E1 > value) becomes positive and its flip changes. Then a
///    value less than E1 gives 0.
/// 4. The key selects the function of the scales. A result of 0 or less is the result.
/// 5. For a key more than 15, s1·s2 < 0 gives 0. For the key 48, the scales are 1, and this test does not occur.
/// 6. If c and s are the products of the axes to E3, and the two scales are 1 to E3, the byte +64 becomes 1. The
///    result is 1.
///
/// # Panics
///
/// For a geometry of a null record.
pub(crate) fn compute<A: AffineGeometries>(geo: &A, input: &AffineInput<A::G>, t: &mut AffineTransform) -> i32 {
    let key = input.key;
    let [r0, r1, r2] = input.records;
    let mut a3 = r1.map_or(0.0, |r| r.value);
    let mut a7 = r2.map_or(0.0, |r| r.value);
    let a11 = r0.map_or(0.0, |r| r.value);
    let [e1, e2, e3] = input.tolerances;
    if key > 9 {
        let c = key - 10;
        if !(0..=0x36).contains(&c) {
            return -1;
        }
        if (1_u64 << c) & ANGLE_AXES_KEYS != 0 {
            t.u = geo.direction(end(r0, 0));
            t.v = geo.direction(end(r0, 1));
            let cos = maths::cos(a11);
            let sin = maths::sin(a11);
            t.c = cos;
            t.s = sin;
        } else if c == 0x36 {
            let (sin, cos) = maths::sincos(a11);
            t.u = geo.direction(end(r0, 0));
            t.v = geo.direction(end(r0, 1));
            t.c = cos;
            t.s = sin;
        } else if c == 0 {
            t.u = geo.direction(end(r1, 0));
            t.v = geo.direction(end(r2, 0));
            t.c = t.u.dot(t.v);
            t.s = t.u.cross(t.v);
        } else {
            return -1;
        }
    } else {
        if !axes_of_key(geo, key, r1, r2, t) {
            return -1;
        }
        t.c = t.u.dot(t.v);
        t.s = t.u.cross(t.v);
    }
    t.identity = false;
    if e2 > t.u.cross(t.v).abs() {
        return -1;
    }
    let mut f1 = r1.is_some_and(|r| key & 3 != 0 && r.root == 2);
    let mut f2 = r2.is_some_and(|r| key & 0xC != 0 && r.root == 2);
    if key <= 47 {
        let m = -e1;
        if m > a3 {
            f1 = !f1;
            a3 = -a3;
        }
        if m > a7 {
            f2 = !f2;
            a7 = -a7;
        }
        if e1 > a3 || e1 > a7 {
            return 0;
        }
    }
    let tol = [e1, e2];
    let result = match key {
        0 | 16 => p_p_p_p(
            geo,
            t,
            [end(r1, 0), end(r1, 1), end(r2, 0), end(r2, 1)],
            [a3, a7],
            [f1, f2, key & 0x10 != 0],
            tol,
        ),
        1 | 2 | 17 | 18 => {
            let (mut line, mut point) = (end(r1, 0), end(r1, 1));
            if geo.is_line(point) {
                std::mem::swap(&mut line, &mut point);
            }
            match input.out {
                0 => p_l_p_p(geo, t, [point, line, end(r2, 0), end(r2, 1)], [a3, a7], [f1, f2], tol),
                1 => p_p_l_p(geo, t, [end(r2, 0), end(r2, 1), line, point], [a7, a3], [f2, f1], tol),
                _ => return -1,
            }
        }
        4 | 8 | 20 | 24 => {
            let (mut line, mut point) = (end(r2, 0), end(r2, 1));
            if !geo.is_line(line) {
                std::mem::swap(&mut line, &mut point);
            }
            match input.out {
                0 => p_l_p_p(geo, t, [point, line, end(r1, 0), end(r1, 1)], [a7, a3], [f2, f1], tol),
                1 => p_p_l_p(geo, t, [end(r1, 0), end(r1, 1), line, point], [a3, a7], [f1, f2], tol),
                _ => return -1,
            }
        }
        5 | 21 => {
            let (mut l1, mut p1) = (end(r1, 0), end(r1, 1));
            if !geo.is_line(l1) {
                std::mem::swap(&mut l1, &mut p1);
            }
            let (mut l2, mut p2) = (end(r2, 0), end(r2, 1));
            if geo.is_line(p2) {
                std::mem::swap(&mut l2, &mut p2);
            }
            l_p_l_p(geo, t, [l1, p1, l2, p2], [a3, a7], [f1, f2], tol)
        }
        6 | 9 | 10 | 22 | 25 | 26 => {
            let (mut p1, mut l1) = (end(r1, 0), end(r1, 1));
            if geo.is_line(p1) {
                std::mem::swap(&mut l1, &mut p1);
            }
            let (mut p2, mut l2) = (end(r2, 0), end(r2, 1));
            if geo.is_line(p2) {
                std::mem::swap(&mut l2, &mut p2);
            }
            l_p_l_p(geo, t, [l1, p1, l2, p2], [a3, a7], [f1, f2], tol)
        }
        48 => {
            t.s1 = 1.0;
            t.s2 = 1.0;
            return identity_test(t, e3);
        }
        64 => compute_2a(),
        _ => return -1,
    };
    if result <= 0 {
        return result;
    }
    if key > 15 && 0.0 > t.s2 * t.s1 {
        return 0;
    }
    identity_test(t, e3)
}

/// The axes of the keys 0 thru 9 (the jump table at 0xb28ab1). `false` for the keys 3 and 7 and the keys less than
/// 0. O(1).
fn axes_of_key<A: AffineGeometries>(
    geo: &A,
    key: i32,
    r1: Option<AffineRecord<A::G>>,
    r2: Option<AffineRecord<A::G>>,
    t: &mut AffineTransform,
) -> bool {
    let normal_of = |w: Vec2| Vec2::new(w.y, -w.x);
    match key {
        0 => {
            let q2 = geo.value(end(r1, 1));
            let q1 = geo.value(end(r1, 0));
            t.u = sub(q1, q2).normalised();
            let q6 = geo.value(end(r2, 1));
            let q5 = geo.value(end(r2, 0));
            t.v = sub(q5, q6).normalised();
        }
        1 | 5 | 9 => {
            let first = if geo.is_line(end(r1, 0)) {
                end(r1, 0)
            } else {
                end(r1, 1)
            };
            t.u = geo.direction(first);
            match key {
                1 => t.v = normal_of(t.u),
                5 => {
                    let second = if geo.is_line(end(r2, 0)) {
                        end(r2, 0)
                    } else {
                        end(r2, 1)
                    };
                    t.v = geo.direction(second);
                }
                _ => t.v = geo.direction(end(r2, 0)),
            }
        }
        2 => {
            t.u = geo.direction(end(r1, 0));
            t.v = normal_of(t.u);
        }
        4 => {
            let second = if geo.is_line(end(r2, 0)) {
                end(r2, 0)
            } else {
                end(r2, 1)
            };
            t.v = geo.direction(second);
            t.u = normal_of(t.v);
        }
        6 => {
            t.u = geo.direction(end(r1, 0));
            let second = if geo.is_line(end(r2, 0)) {
                end(r2, 0)
            } else {
                end(r2, 1)
            };
            t.v = geo.direction(second);
        }
        8 => {
            t.v = geo.direction(end(r2, 0));
            t.u = normal_of(t.v);
        }
        _ => return false,
    }
    true
}

/// Step 6 of [`compute`] (0xb29185): the byte +64 with the tolerance `e3`. The result is 1. O(1).
fn identity_test(t: &mut AffineTransform, e3: f64) -> i32 {
    if e3 > (t.u.dot(t.v) - t.c).abs()
        && e3 > (t.u.cross(t.v) - t.s).abs()
        && e3 > (t.s1 - 1.0).abs()
        && e3 > (t.s2 - 1.0).abs()
    {
        t.identity = true;
    }
    1
}

/// The five cross products of the scale functions: c0 = u × v, then p × u, p × v, q × u, and q × v, in this sequence.
fn crosses(t: &AffineTransform, p: Vec2, q: Vec2) -> [f64; 5] {
    let c0 = t.u.cross(t.v);
    let c1 = p.cross(t.u);
    let c2 = p.cross(t.v);
    let c3 = q.cross(t.u);
    let c4 = q.cross(t.v);
    [c0, c1, c2, c3, c4]
}

/// `DCM2_affine_transform::compute_p_p_p_p(a1, a2, a3, a4, a5, a6, f1, f2, f3)` (0xb26f50): two point-point
/// distances. O(1).
///
/// If f1 and f2 are different and f3 is set, the result is 0. Else p = a1 − a2 and q = a3 − a4 (slot 169), and
/// [`simultaneous_quadratics`] solves the two equations of the distances for (s1, s2). With a positive result: with
/// f3, f1 negates the two scales. Else f1 negates s1, and f2 negates s2.
fn p_p_p_p<A: AffineGeometries>(
    geo: &A,
    t: &mut AffineTransform,
    g: [A::G; 4],
    a: [f64; 2],
    f: [bool; 3],
    tol: [f64; 2],
) -> i32 {
    let [f1, f2, f3] = f;
    if f2 != f1 && f3 {
        return 0;
    }
    let q2 = geo.value(g[1]);
    let q1 = geo.value(g[0]);
    let p = sub(q1, q2);
    let q4 = geo.value(g[3]);
    let q3 = geo.value(g[2]);
    let q = sub(q3, q4);
    let [c0, c1, c2, c3, c4] = crosses(t, p, q);
    let d1 = a[0] * a[0] * c0 * c0;
    let d2 = a[1] * a[1] * c0 * c0;
    let m = -2.0 * t.c;
    let k = [
        c2 * c2 / d1,
        c1 * c1 / d1,
        m * c2 * c1 / d1,
        c4 * c4 / d2,
        c3 * c3 / d2,
        m * c4 * c3 / d2,
    ];
    let (mut s1, mut s2) = (t.s1, t.s2);
    let result = simultaneous_quadratics(k, &mut s1, &mut s2, [d1, d2], tol);
    t.s1 = s1;
    t.s2 = s2;
    if result <= 0 {
        return result;
    }
    if f3 {
        if f1 {
            t.s1 = -t.s1;
            t.s2 = -t.s2;
        }
    } else {
        if f1 {
            t.s1 = -t.s1;
        }
        if f2 {
            t.s2 = -t.s2;
        }
    }
    result
}

/// `DCM2_affine_transform::compute_p_p_l_p(a1, a2, a3, a4, a5, a6, f1, f2)` (0xb271d0): a point-point distance a5
/// between a1 and a2, and a point-line distance a6 from the point a4 to the line a3. O(1).
///
/// p = a1 − a2 and q = a4 − a3 (slot 169). With c0 = u × v and k = c0²·a5, the first equation has the factor a5·k,
/// and the second the factor k·a6. The sign of the second factor changes with f2, with the sign of `dir(a3) · p`
/// (a negative value), and with f1. Then [`simultaneous_quadratics`] solves the equations.
fn p_p_l_p<A: AffineGeometries>(
    geo: &A,
    t: &mut AffineTransform,
    g: [A::G; 4],
    a: [f64; 2],
    f: [bool; 2],
    tol: [f64; 2],
) -> i32 {
    let q2 = geo.value(g[1]);
    let q1 = geo.value(g[0]);
    let p = sub(q1, q2);
    let q3 = geo.value(g[2]);
    let q4 = geo.value(g[3]);
    let q = sub(q4, q3);
    let [c0, c1, c2, c3, c4] = crosses(t, p, q);
    let k = c0 * c0 * a[0];
    let d1 = a[0] * k;
    let mut d2 = k * a[1];
    let m = -2.0 * t.c * c2 * c1 / d1;
    let first = [c2 * c2 / d1, c1 * c1 / d1, m];
    if f[1] {
        d2 = -d2;
    }
    let along = geo.direction(g[2]).dot(p);
    if along < 0.0 {
        d2 = -d2;
    }
    if f[0] {
        d2 = -d2;
    }
    let last = (c2 * c3 - c1 * c4) * t.s / d2;
    let k = [first[0], first[1], first[2], 0.0, 0.0, last];
    let (mut s1, mut s2) = (t.s1, t.s2);
    let result = simultaneous_quadratics(k, &mut s1, &mut s2, [d1, d2], tol);
    t.s1 = s1;
    t.s2 = s2;
    result
}

/// `DCM2_affine_transform::compute_p_l_p_p(a1, a2, a3, a4, a5, a6, f1, f2)` (0xb274a0): a point-line distance a5
/// from the point a1 to the line a2, and a point-point distance a6 between a3 and a4. O(1).
///
/// p = a3 − a4 and q = a1 − a2 (slot 169), and d = dir(a2) (slot 52). The point-line equation is linear in s1 and
/// s2: with S = a5·(u × v) (negated by f1), a line parallel to u gives the coefficient x2 of s2, a line parallel to
/// v the coefficient x1 of s1, and each other line gives no coefficient. The point-point equation is A·s2² + B·s1² +
/// C·s1·s2 = 1 (C negated by f2). A coefficient that is too small (E1 > |S·x|) removes its scale: with one scale, the
/// other comes from the quadratic. With two, s1 comes from the quadratic of [`maxsd`] and s2 from the line.
fn p_l_p_p<A: AffineGeometries>(
    geo: &A,
    t: &mut AffineTransform,
    g: [A::G; 4],
    a: [f64; 2],
    f: [bool; 2],
    tol: [f64; 2],
) -> i32 {
    let [e1, e2] = tol;
    let q4 = geo.value(g[3]);
    let q3 = geo.value(g[2]);
    let p = sub(q3, q4);
    let q2 = geo.value(g[1]);
    let q1 = geo.value(g[0]);
    let q = sub(q1, q2);
    let d = geo.direction(g[1]);
    let c0 = t.u.cross(t.v);
    let c1 = q.cross(t.u);
    let c2 = q.cross(t.v);
    let c3 = p.cross(t.u);
    let c4 = p.cross(t.v);
    let mut s = a[0] * c0;
    if f[0] {
        s = -s;
    }
    // The coefficients x1 (of s1, xmm5) and x2 (of s2, xmm4) of the point-line equation.
    let (x1, x2) = if e1 > d.cross(t.u).abs() {
        (0.0, c1 * t.s * d.dot(t.u) / s)
    } else if e1 > d.cross(t.v).abs() {
        (c2 * t.s * d.dot(t.v) / s, 0.0)
    } else {
        (0.0, 0.0)
    };
    let den = a[1] * a[1] * c0 * c0;
    let big_a = c4 * c4 / den;
    let big_b = c3 * c3 / den;
    let mut big_c = t.c * -2.0 * c4 * c3 / den;
    if f[1] {
        big_c = -big_c;
    }
    let n1 = (s * x1).abs();
    let n2 = (s * x2).abs();
    if e1 > n1 {
        if e1 > n2 {
            return -1;
        }
        // Only s2 in the point-line equation: s2 = 1/x2, then B·s1² + C'·s1 + (A·s2² − 1) = 0.
        let r = 1.0 / x2;
        t.s2 = r;
        let k = big_b * r * r - 1.0;
        let c = r * big_c;
        if e2 > big_a.abs() {
            if e2 > c.abs() {
                return -1;
            }
            let x = -k / c;
            t.s1 = x;
            return i32::from(x > 0.0);
        }
        let disc = c * c - 4.0 * big_a * k;
        if 0.0 > disc {
            return 0;
        }
        let x = larger_positive_root(c, maths::sqrt(disc), big_a);
        t.s1 = x;
        return i32::from(x > 0.0);
    }
    if e1 > n2 {
        // Only s1 in the point-line equation: s1 = 1/x1, then B·s2² + C'·s2 + (A·s1² − 1) = 0.
        let r = 1.0 / x1;
        t.s1 = r;
        let k = big_a * r * r - 1.0;
        let c = r * big_c;
        if e2 > big_b.abs() {
            if e2 > c.abs() {
                return -1;
            }
            let x = -k / c;
            t.s2 = x;
            return i32::from(x > 0.0);
        }
        let disc = c * c - 4.0 * big_b * k;
        if 0.0 > disc {
            return 0;
        }
        let x = larger_positive_root(c, maths::sqrt(disc), big_b);
        t.s2 = x;
        return i32::from(x > 0.0);
    }
    // s2 = (1 − x1·s1)/x2 in the quadratic: K·s1² + Cq·s1 + Bq = 0.
    let x2sq = x2 * x2;
    let k = x1 * big_b * x1 / x2sq + big_a + x1 * big_c / x2;
    let bq = big_b / x2sq - 1.0;
    let cq = big_c / x2 + -2.0 * big_b * x1 / x2sq;
    let x = if e2 > k.abs() {
        if e2 > cq.abs() {
            return -1;
        }
        -bq / cq
    } else {
        let disc = cq * cq - bq * (4.0 * k);
        if 0.0 > disc {
            return 0;
        }
        let sq = maths::sqrt(disc);
        maxsd((sq - cq) * 0.5 / k, (-cq - sq) * 0.5 / k)
    };
    let y = (1.0 - x1 * x) / x2;
    t.s1 = x;
    t.s2 = y;
    i32::from(y * x > 0.0)
}

/// The root of `a·x² + c·x + k = 0` with the square root `sq` of the discriminant in the cases of
/// [`p_l_p_p`] (0xb279f0 and 0xb27994): the roots r1 = (sq − c)·0.5/a and r2 = (−c − sq)·0.5/a; the larger one if it
/// is positive, else the other one. O(1).
fn larger_positive_root(c: f64, sq: f64, a: f64) -> f64 {
    let r1 = (sq - c) * 0.5 / a;
    let r2 = 0.5 * (-c - sq) / a;
    let (big, small) = if r1 > r2 { (r1, r2) } else { (r2, r1) };
    if 0.0 < big { big } else { small }
}

/// `DCM2_affine_transform::compute_l_p_l_p(a1, a2, a3, a4, a5, a6, f1, f2)` (0xb27c80): two point-line distances, a5
/// from the point a2 to the line a1, and a6 from the point a4 to the line a3. O(1).
///
/// The line a1 must be parallel to u or v (to E1), else the result is −1. If it is parallel to v, the two
/// distances change their places (with their values and flips). For each distance, m is the point minus the base
/// point of its line (slot 51), and the scale of the other axis is the reciprocal of `(axis · d)·(m × axis)·s /
/// (a·(u × v))`, negated by the flip. A coefficient less than E2 gives 0. The result is 1.
fn l_p_l_p<A: AffineGeometries>(
    geo: &A,
    t: &mut AffineTransform,
    g: [A::G; 4],
    a: [f64; 2],
    f: [bool; 2],
    tol: [f64; 2],
) -> i32 {
    let [e1, e2] = tol;
    let d1 = geo.direction(g[0]);
    let d2 = geo.direction(g[2]);
    let (m1, m2, first, second, flips, values) = if e1 > d1.cross(t.u).abs() {
        let b1 = geo.base_point(g[0]);
        let m1 = sub(geo.value(g[1]), b1);
        let b2 = geo.base_point(g[2]);
        let m2 = sub(geo.value(g[3]), b2);
        (m1, m2, d1, d2, f, a)
    } else {
        if jbe(e1, d1.cross(t.v).abs()) {
            return -1;
        }
        let b2 = geo.base_point(g[2]);
        let m1 = sub(geo.value(g[3]), b2);
        let first = d2;
        let second = geo.direction(g[0]);
        let b1 = geo.base_point(g[0]);
        let m2 = sub(geo.value(g[1]), b1);
        (m1, m2, first, second, [f[1], f[0]], [a[1], a[0]])
    };
    let c0 = t.u.cross(t.v);
    let k1 = m1.cross(t.u);
    let k2 = m2.cross(t.v);
    let mut x1 = values[0] * c0;
    if flips[0] {
        x1 = -x1;
    }
    let y1 = t.u.dot(first) * (k1 * t.s) / x1;
    if e2 > y1.abs() {
        return 0;
    }
    t.s2 = 1.0 / y1;
    let mut x2 = values[1] * c0;
    if flips[1] {
        x2 = -x2;
    }
    let y2 = k2 * t.s * t.v.dot(second) / x2;
    if e2 > y2.abs() {
        return 0;
    }
    t.s1 = 1.0 / y2;
    1
}

/// The labels of [`simultaneous_quadratics`]: the addresses of the blocks in the disassembly.
#[derive(Clone, Copy, Debug)]
enum Q {
    /// 0xb263ab: the second equation, with no scale known from the first
    B263AB,
    /// 0xb263bb: the tests of the second equation
    B263BB,
    /// 0xb263f1: the general case of two full equations
    B263F1,
    /// 0xb26480: one square term of the first equation is too small
    B26480,
    /// 0xb264dd: s2 from the second equation with s1 known
    B264DD,
    /// 0xb264fd: the linear case of s2
    B264FD,
    /// 0xb2667a: the quadratic case of s2
    B2667A,
    /// 0xb265a2: no linear term in the first equation
    B265A2,
    /// 0xb265b8: s1 from an equation with s2 known
    B265B8,
    /// 0xb26a00: s1 from the second equation with s2 known
    B26A00,
    /// 0xb26a08: the coefficients of that equation
    B26A08,
    /// 0xb265e6: the linear or quadratic case of s1
    B265E6,
    /// 0xb26638: s2 from an equation with s1 known
    B26638,
    /// 0xb26760: s2 from the first equation alone
    B26760,
    /// 0xb26860: the difference of the two equations
    B26860,
    /// 0xb26958: the ratio of the two scales is known
    B26958,
}

/// `simultaneous_quadratics(k1, …, k6, &s1, &s2, d1, d2, e1, e2)` (0xb26330): the positive solution (s1, s2) of
///
/// - `k1·s1² + k2·s2² + k3·s1·s2 = 1`,
/// - `k4·s1² + k5·s2² + k6·s1·s2 = 1`.
///
/// The result is 1 for a solution, 0 for no positive solution, and −1 for a degenerate system. O(1).
///
/// A term with |d·k| less than e2 does not count (d1 for the first equation, d2 for the second). With one square
/// term, that equation gives one scale directly, and the other equation gives the other scale. Two equations with
/// no mixed term give the two scales from the determinant. Else the difference of the equations gives the ratio of
/// the scales, and the first equation its size (with e1 as the limit of the value under the square root).
///
/// The function is the disassembly as a state machine of its blocks, with the registers as local values (`x0`
/// thru `x10` are `xmm0` thru `xmm10`, and the flags `al`, `r12`, and `r13` are the bytes of the registers), because
/// the decompiled text is not reliable (its variable allocation failed). The register `xmm6` is 1.0 at each read.
/// The calls of `sqrt` for a negative value give the same NaN as `sqrtsd`.
#[expect(
    clippy::too_many_lines,
    reason = "one block per label of the disassembly keeps the port verifiable"
)]
fn simultaneous_quadratics(k: [f64; 6], s1: &mut f64, s2: &mut f64, d: [f64; 2], tol: [f64; 2]) -> i32 {
    let [a1, a2, a3, a4, a5, a6] = k;
    let [a9, a10] = d;
    let [a11, x9] = tol;
    let (mut x0, mut x1, mut x2, mut x3, mut x4, mut x5) = (a1, a2, a3, a4, a5, a6);
    let mut x7 = a10;
    let mut x10 = a1;
    let x11 = (a9 * a3).abs();
    let x12 = (a10 * a6).abs();
    let (mut al, mut r12, mut r13) = (false, false, false);
    let mut label = Q::B263AB;
    if x9 > x11 {
        let s1_small = x9 > (a1 * a9).abs();
        let s2_small = x9 > (a9 * a2).abs();
        r13 = s1_small || s2_small;
        // 0xb26480
        if s1_small && !s2_small {
            r12 = true;
            al = true;
            label = Q::B26760;
        } else if !s1_small && s2_small {
            al = true;
            label = Q::B26480;
        }
    }
    loop {
        match label {
            Q::B26480 => {
                // `al` is set: the square term of s2 is too small, thus s1 = 1/√k1.
                let x13 = maths::sqrt(x10);
                x0 = 1.0 / x13;
                *s1 = x0;
                if x9 > x12 {
                    r13 = true;
                    label = Q::B263BB;
                    continue;
                }
                x7 = x0;
                x0 *= x0;
                label = Q::B264DD;
            }
            Q::B263AB => {
                r12 = false;
                al = false;
                label = if x9 > x12 { Q::B263BB } else { Q::B26860 };
            }
            Q::B263BB => {
                x0 = (x3 * x7).abs();
                x7 = (x7 * x4).abs();
                let dl = x9 > x0;
                let cl = x9 > x7;
                if dl || cl {
                    // 0xb26540
                    if !cl && dl {
                        // 0xb26730: s2 = 1/√k5 of the second equation.
                        x0 = maths::sqrt(x4);
                        *s2 = 1.0 / x0;
                        if al {
                            return 1;
                        }
                        r12 = true;
                        label = Q::B263F1;
                        continue;
                    }
                    if !dl && cl {
                        // 0xb26559: s1 = 1/√k4 of the second equation.
                        x0 = maths::sqrt(x3);
                        al = true;
                        *s1 = 1.0 / x0;
                        if r12 {
                            return 1;
                        }
                    }
                }
                label = Q::B263F1;
            }
            Q::B263F1 => {
                if jbe(x9, x11) {
                    label = Q::B265A2;
                    continue;
                }
                if al {
                    label = Q::B26638;
                    continue;
                }
                if r12 {
                    label = Q::B265B8;
                    continue;
                }
                x0 = x1 * x3;
                x2 = x10 * x4;
                x2 -= x0;
                if x9 > x2.abs() {
                    return -1;
                }
                x4 -= x1;
                x4 /= x2;
                if 0.0 > x4 {
                    return 0;
                }
                x10 -= x3;
                x10 /= x2;
                if 0.0 > x10 {
                    return 0;
                }
                *s1 = maths::sqrt(x4);
                *s2 = maths::sqrt(x10);
                return 1;
            }
            Q::B264DD => {
                x0 *= x3;
                x1 = x4;
                x7 *= x5;
                let small = x9 > x1.abs();
                x0 -= 1.0;
                label = if small { Q::B264FD } else { Q::B2667A };
            }
            Q::B264FD => {
                if x9 > x7.abs() {
                    return -1;
                }
                x1 = -x0 / x7;
                *s2 = x1;
                return i32::from(x1 > 0.0);
            }
            Q::B2667A => {
                let mut y1 = 4.0 * x4;
                y1 *= x0;
                x0 = x7 * x7;
                x0 -= y1;
                if 0.0 > x0 {
                    return 0;
                }
                x0 = maths::sqrt(x0);
                x1 = (x0 - x7) * 0.5 / x4;
                x2 = (-x7 - x0) * 0.5 / x4;
                *s2 = choose_root(x1, x2, 1.0);
                return i32::from(*s2 > 0.0);
            }
            Q::B265A2 => {
                if al {
                    label = Q::B26638;
                    continue;
                }
                label = if r12 { Q::B265B8 } else { Q::B26860 };
            }
            Q::B265B8 => {
                x0 = *s2;
                x7 = x0 * x0;
                if r13 {
                    label = Q::B26A08;
                    continue;
                }
                x7 *= x1;
                x3 = x10;
                x2 *= x0;
                x7 -= 1.0;
                label = Q::B265E6;
            }
            Q::B26A00 => {
                x7 = x0 * x0;
                label = Q::B26A08;
            }
            Q::B26A08 => {
                x5 *= x0;
                x7 *= x4;
                x2 = x5;
                x7 -= 1.0;
                label = Q::B265E6;
            }
            Q::B265E6 => {
                if x9 > x3.abs() {
                    if x9 > x2.abs() {
                        return -1;
                    }
                    x1 = -x7 / x2;
                    *s1 = x1;
                    return i32::from(x1 > 0.0);
                }
                let mut y1 = 4.0 * x3;
                y1 *= x7;
                x0 = x2 * x2;
                x0 -= y1;
                if 0.0 > x0 {
                    return 0;
                }
                x0 = maths::sqrt(x0);
                x1 = (x0 - x2) * 0.5 / x3;
                let r2 = (-x2 - x0) * 0.5 / x3;
                *s1 = choose_root(x1, r2, 1.0);
                return i32::from(*s1 > 0.0);
            }
            Q::B26638 => {
                x7 = *s1;
                x0 = x7 * x7;
                if r13 {
                    label = Q::B264DD;
                    continue;
                }
                x0 *= x10;
                x4 = x1;
                x7 *= x2;
                let small = x9 > x4.abs();
                x0 -= 1.0;
                label = if small { Q::B264FD } else { Q::B2667A };
            }
            Q::B26760 => {
                let x13 = maths::sqrt(x1);
                x0 = 1.0 / x13;
                *s2 = x0;
                if jbe(x9, x12) {
                    label = Q::B26A00;
                    continue;
                }
                r13 = true;
                al = false;
                label = Q::B263BB;
            }
            Q::B26860 => {
                let x6 = x1 - x4;
                x0 = x10 - x3;
                x4 = x2 - x5;
                if x9 > x6.abs() {
                    if x9 > x4.abs() {
                        return -1;
                    }
                    x3 = -x0 / x4;
                    label = Q::B26958;
                    continue;
                }
                let mut y3 = 4.0 * x6;
                y3 *= x0;
                x0 = x4 * x4;
                x0 -= y3;
                if 0.0 > x0 {
                    return 0;
                }
                x0 = maths::sqrt(x0);
                let mut r1 = (x0 - x4) * 0.5 / x6;
                let mut r2 = 0.5 * (-x4 - x0) / x6;
                if jbe(r1, r2) {
                    std::mem::swap(&mut r1, &mut r2);
                }
                x3 = r2;
                if r1 > x9 {
                    if r2 > x9 {
                        let q1 = if 1.0 > r1 { r1 } else { 1.0 / r1 };
                        let q2 = if 1.0 > r2 { r2 } else { 1.0 / r2 };
                        x3 = if q2 < q1 { r1 } else { r2 };
                    } else {
                        x3 = r1;
                    }
                }
                label = Q::B26958;
            }
            Q::B26958 => {
                if 0.0 > x3 {
                    return 0;
                }
                x1 = x1 * x3 * x3 + x10;
                x2 = x2 * x3 + x1;
                if a11 > x2 {
                    return 0;
                }
                let r = 1.0 / maths::sqrt(x2);
                *s1 = r;
                *s2 = r * x3;
                return 1;
            }
        }
    }
}

/// The choice between the two roots `r1` and `r2` of the quadratic blocks of [`simultaneous_quadratics`] (0xb266e5
/// and 0xb2680f): the larger root first, then the root whose value or reciprocal (with `one` as the limit) is
/// nearer to 1. O(1).
fn choose_root(r1: f64, r2: f64, one: f64) -> f64 {
    let (big, small) = if r1 > r2 { (r1, r2) } else { (r2, r1) };
    let q1 = if one > big { big } else { one / big };
    let q2 = if one > small { small } else { one / small };
    if q2 < q1 { big } else { small }
}

/// `DCM2_affine_transform::compute_2a(a1, a2, a)` (0xb28150) for the key 64 (two angles and no other record): the
/// scales that give the two lines a1 and a2 the angle a.
///
/// # Panics
///
/// Always: no measured session gets to the key 64, and the port of this function (470 instructions with two
/// `atan2` tests of the roots) comes with task N.3.
fn compute_2a() -> i32 {
    panic!("DCM2_affine_transform::compute_2a (0xb28150) for the key 64 comes with task N.3")
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Points with their values, as the geometries of the tests.
    struct Points(Vec<Vec2>);

    impl AffineGeometries for Points {
        type G = usize;

        fn is_line(&self, _: usize) -> bool {
            false
        }

        fn value(&self, g: usize) -> Vec2 {
            self.0[g]
        }

        fn direction(&self, _: usize) -> Vec2 {
            unreachable!("the tests use points only")
        }

        fn base_point(&self, _: usize) -> Vec2 {
            unreachable!("the tests use points only")
        }
    }

    /// The identity transform: the axes x and y, the scales 1, c = 0, and s = 1.
    fn identity() -> AffineTransform {
        AffineTransform {
            u: Vec2::new(1.0, 0.0),
            v: Vec2::new(0.0, 1.0),
            s1: 1.0,
            s2: 1.0,
            c: 0.0,
            s: 1.0,
            identity: false,
        }
    }

    #[test]
    fn apply_of_the_identity_gives_the_point() {
        let p = Vec2::new(3.5, -1.25);
        assert_eq!(identity().apply(p), p);
    }

    #[test]
    fn apply_scales_each_axis() {
        let t = AffineTransform {
            s1: 2.0,
            s2: 3.0,
            ..identity()
        };
        assert_eq!(t.apply(Vec2::new(1.0, 1.0)), Vec2::new(2.0, 3.0));
    }

    #[test]
    fn simultaneous_quadratics_with_no_mixed_term_uses_the_determinant() {
        let (mut s1, mut s2) = (0.0, 0.0);
        let r = simultaneous_quadratics(
            [1.0, 2.0, 0.0, 3.0, 1.0, 0.0],
            &mut s1,
            &mut s2,
            [1.0, 1.0],
            [1e-8, 1e-9],
        );
        assert_eq!(r, 1);
        assert_eq!(s1, maths::sqrt(-1.0 / -5.0));
        assert_eq!(s2, maths::sqrt(-2.0 / -5.0));
    }

    #[test]
    fn simultaneous_quadratics_with_one_square_term_in_each_equation() {
        let (mut s1, mut s2) = (0.0, 0.0);
        let r = simultaneous_quadratics(
            [0.25, 0.0, 0.0, 0.0, 1.0, 0.0],
            &mut s1,
            &mut s2,
            [16.0, 9.0],
            [1e-8, 1e-9],
        );
        assert_eq!((r, s1, s2), (1, 2.0, 1.0));
    }

    #[test]
    fn simultaneous_quadratics_with_no_solution_gives_0() {
        let (mut s1, mut s2) = (0.0, 0.0);
        // s1² = 1 and 2·s1² + 2·s2² = 1 have no real solution: the first equation gives s1 = 1, and then the second
        // needs 2·s2² = −1.
        let r = simultaneous_quadratics(
            [1.0, 0.0, 0.0, 2.0, 2.0, 0.0],
            &mut s1,
            &mut s2,
            [1.0, 1.0],
            [1e-8, 1e-9],
        );
        assert_eq!(r, 0);
    }

    #[test]
    fn choose_root_takes_the_root_nearer_to_1() {
        assert_eq!(choose_root(0.9, 3.0, 1.0), 0.9);
        assert_eq!(choose_root(4.0, 0.2, 1.0), 4.0);
    }

    #[test]
    fn compute_of_two_distances_scales_the_first_axis() {
        // The key 0: A B with the distance 4 (the value 2 now) and C D with the distance 3 (the value 3 now).
        let geo = Points(vec![
            Vec2::new(0.0, 0.0),
            Vec2::new(2.0, 0.0),
            Vec2::new(0.0, 0.0),
            Vec2::new(0.0, 3.0),
        ]);
        let record = |ends: [usize; 2], value: f64| Some(AffineRecord { ends, value, root: 0 });
        let input = AffineInput {
            records: [None, record([0, 1], 4.0), record([2, 3], 3.0)],
            key: 0,
            out: 0,
            tolerances: [1e-8, 1e-11, 1e-14],
        };
        let mut t = AffineTransform::default();
        assert_eq!(compute(&geo, &input, &mut t), 1);
        assert_eq!((t.s1, t.s2, t.identity), (2.0, 1.0, false));
        assert_eq!(t.apply(Vec2::new(2.0, 0.0)), Vec2::new(4.0, 0.0));
        assert_eq!(t.apply(Vec2::new(0.0, 3.0)), Vec2::new(0.0, 3.0));
    }

    #[test]
    fn identity_test_needs_the_scales_1_and_the_products_of_the_axes() {
        let mut t = identity();
        assert_eq!(identity_test(&mut t, 1e-14), 1);
        assert!(t.identity);
        let mut t = AffineTransform { s1: 0.5, ..identity() };
        assert_eq!(identity_test(&mut t, 1e-14), 1);
        assert!(!t.identity, "the scale 0.5 is not 1");
    }

    #[test]
    fn compute_of_an_unknown_key_gives_minus_1() {
        let geo = Points(Vec::new());
        let input = AffineInput {
            records: [None; 3],
            key: 3,
            out: 0,
            tolerances: [1e-8, 1e-11, 1e-14],
        };
        assert_eq!(compute(&geo, &input, &mut AffineTransform::default()), -1);
    }
}
