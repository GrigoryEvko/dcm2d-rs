//! The B-spline curve of a spline geometry: `DCM2_bs2_curve`, its base `DCM2_bs2_basis_funcs`, and the span cache
//! `DCM2_bs2_bf_cache` (notes section 123).
//!
//! `DCM2_spline` (0x5dd720) holds the curve of the application spline ("app-spl") at +536. The curve keeps the
//! control points in the homogeneous form (w x, w y, w). The basis functions of one span come from the span cache:
//! one evaluator for each of the degrees 1, 2, and 3, and a general evaluator for a higher degree. The cache holds
//! values that only the knots give, thus the port calculates them again at each evaluation. The results are the same
//! bits.

use crate::branch::{jb, jbe};

/// The sign bit of the constant `xmmword_B872A0`: the original negates with `xorpd`.
fn negate(v: f64) -> f64 {
    f64::from_bits(v.to_bits() ^ 0x8000_0000_0000_0000)
}

/// The side of a parameter at a knot: `DCM2_bs2_parameter::Side`. `DCM2_spline::external_parametric_evaluator`
/// (0x5dc7b0) gives `Lower` (−1) for `DCM_DS_LOWER` (0) and `Upper` (−2) for each other value (`cmp r13d, 1` with
/// `adc`).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Side {
    /// −1: the span at the left of a knot. The bisection of `span_index` uses `t <= knot`.
    Lower,
    /// −2: the span at the right of a knot. The bisection of `span_index` uses `t < knot`.
    Upper,
}

impl Side {
    /// Return the side of a `DCM_discontinuity_side` value: 0 gives `Lower`, each other value gives `Upper`.
    #[must_use]
    pub const fn of_discontinuity_side(side: i32) -> Self {
        if side == 0 { Self::Lower } else { Self::Upper }
    }
}

/// A B-spline curve in the plane: `DCM2_bs2_curve`.
#[derive(Clone, PartialEq, Debug)]
pub struct BsCurve {
    /// The degree (+128)
    pub degree: usize,
    /// The knot vector (+144, its count at +152)
    pub knots: Vec<f64>,
    /// The control points in the homogeneous form (w x, w y, w) (+168, 24 bytes each)
    pub points: Vec<[f64; 3]>,
    /// The rational flag (+184)
    pub rational: bool,
}

impl BsCurve {
    /// Make a curve: `DCM2_bs2_basis_funcs::set(p, n, knots, null)` (0x2c27a0) and `DCM2_bs2_curve::set_cp(wvec)`
    /// (0x2c7aa0). The curve is rational if a weight is not 1.0 (`bs_rational`, 0x2c4a40). O(n) in the control
    /// points.
    #[must_use]
    pub fn new(degree: usize, knots: Vec<f64>, points: Vec<[f64; 3]>) -> Self {
        let rational = points.iter().any(|cp| cp[2] != 1.0);
        Self {
            degree,
            knots,
            points,
            rational,
        }
    }

    /// `DCM2_bs2_basis_funcs::span_index(t, side)` (0x2c2c30): the index s of the span `knots[s] .. knots[s + 1]` that
    /// holds `t`. O(log n) in the knots.
    ///
    /// The span is between `knots[p]` and `knots[n − p − 1]`, with n the knot count and p the degree. The bisection
    /// keeps the lower index. A parameter at the start or before it gives the last span of the knots that are equal
    /// to `knots[p]`. A parameter at the end or after it gives the span n − p − 2, or the span before the knots that
    /// are equal to the end knot. A NaN parameter takes the branches `jb` and `jbe` of the original.
    ///
    /// # Panics
    ///
    /// If the knot vector has less than p + 3 knots, or if all the knots of the end are equal: the original reads
    /// before the array.
    #[must_use]
    pub fn span_index(&self, t: f64, side: Side) -> usize {
        let p = self.degree;
        let k = &self.knots;
        let last = k.len() - p - 1;
        let end = k[last];
        if jb(t, end) {
            let start = k[p];
            if jb(start, t) {
                let (mut lo, mut hi, mut next) = (p, last, p + 1);
                while next < hi {
                    let mid = (lo + hi) / 2;
                    let left = match side {
                        Side::Lower => jbe(t, k[mid]),
                        Side::Upper => jb(t, k[mid]),
                    };
                    if left {
                        hi = mid;
                    } else {
                        lo = mid;
                        next = mid + 1;
                    }
                }
                lo
            } else {
                let mut i = p;
                while start == k[i + 1] {
                    i += 1;
                }
                i
            }
        } else {
            let mut result = last - 1;
            if end == k[last - 1] {
                let mut j = last - 2;
                loop {
                    result = j;
                    if end != k[j] {
                        break;
                    }
                    j -= 1;
                }
            }
            result
        }
    }

    /// `DCM2_bs2_basis_funcs::evaluate(param, n, out)` (0x2c48c0) for the span `s`: the values of the p + 1 basis
    /// functions that are not zero in the span, and of their first `n` derivatives. Row k of the result holds the
    /// derivative k, with p + 1 values. O(n p).
    ///
    /// The span cache (`DCM2_bs2_bf_cache::cache_span_data`, 0x2c4600) and the evaluator of the degree:
    ///
    /// - 1: inline in 0x2c48c0
    /// - 2: `D2Eval::set` (0x2c30b0) and `D2Eval::evaluate` (0x2c3140)
    /// - 3: `D3Eval::set` (0x2c3220) and `D3Eval::evaluate` (0x2c33e0).
    ///
    /// The rows of the derivatives more than p are zero.
    ///
    /// # Panics
    ///
    /// For a degree more than 3: `DnEval` (0x2c3560, 0x2c3580) comes with task B.3.
    #[must_use]
    pub fn basis(&self, s: usize, t: f64, n: usize) -> Vec<f64> {
        let p = self.degree;
        let mut out = vec![0.0; (n + 1) * (p + 1)];
        let k = &self.knots;
        match p {
            1 => {
                let (c0, c1) = (k[s], k[s + 1]);
                let c2 = 1.0 / (c0 - c1);
                let c3 = negate(c2);
                out[0] = (t - c1) * c2;
                out[1] = (t - c0) * c3;
                if n > 0 {
                    out[2] = c2;
                    out[3] = c3;
                }
            }
            2 => {
                let c = d2_set(&k[s - 1..s + 3]);
                d2_evaluate(&c, t, n, &mut out);
            }
            3 => {
                let c = d3_set(&k[s - 2..s + 4]);
                d3_evaluate(&c, t, n, &mut out);
            }
            _ => panic!(
                "DCM2_bs2_bf_cache::DnEval (0x2c3580) of the degree {p} comes with task B.3: the port has the degrees \
                 1, 2, and 3"
            ),
        }
        out
    }

    /// `DCM2_bs2_curve::evaluate(param, n, out)` (0x2c80b0): the point and its first `n` derivatives at `t` in the span
    /// `s`, as (x, y) pairs. O(n p).
    ///
    /// Each component of row k is a sum that starts at +0.0 and adds the products basis × control point from the
    /// left to the right (the vector loop at 0x2c8240 adds the two products of a pair one after the other). Thus a sum
    /// of zero products is +0.0.
    ///
    /// # Panics
    ///
    /// For a rational curve: the evaluation with weights (0x2c7e30) comes with task B.3. Also for the stops of
    /// [`Self::basis`].
    #[must_use]
    pub fn evaluate(&self, s: usize, t: f64, n: usize) -> Vec<[f64; 2]> {
        assert!(
            !self.rational,
            "DCM2_bs2_curve::evaluate of a rational curve (0x2c7e30) comes with task B.3"
        );
        let p = self.degree;
        let basis = self.basis(s, t, n);
        let points = &self.points[s - p..=s];
        basis
            .chunks_exact(p + 1)
            .map(|row| {
                let mut sum = [0.0, 0.0];
                for (b, cp) in row.iter().zip(points) {
                    sum[0] += cp[0] * b;
                    sum[1] += cp[1] * b;
                }
                sum
            })
            .collect()
    }
}

/// `DCM2_bs2_bf_cache::D2Eval::set(funcs, s)` (0x2c30b0) with the knots s − 1 thru s + 2: the six values of the cache.
fn d2_set(k: &[f64]) -> [f64; 6] {
    let (k0, k1, k2, k3) = (k[0], k[1], k[2], k[3]);
    let c2 = 1.0 / ((k2 - k0) * (k2 - k1));
    let c3 = 1.0 / ((k3 - k1) * (k2 - k1));
    [k1, k2, c2, c3, c2 + c2, c3 + c3]
}

/// `DCM2_bs2_bf_cache::D2Eval::evaluate(t, n, out)` (0x2c3140).
fn d2_evaluate(c: &[f64; 6], t: f64, n: usize, out: &mut [f64]) {
    let u = t - c[1];
    let v = t - c[0];
    let n0 = u * u * c[2];
    let n2 = v * v * c[3];
    out[0] = n0;
    out[2] = n2;
    out[1] = 1.0 - (n0 + n2);
    if n > 0 {
        let d0 = u * c[4];
        let d2 = v * c[5];
        out[3] = d0;
        out[5] = d2;
        out[4] = negate(d0 + d2);
        if n != 1 {
            out[6] = c[4];
            out[8] = c[5];
            out[7] = negate(c[4] + c[5]);
        }
    }
}

/// `DCM2_bs2_bf_cache::D3Eval::set(funcs, s)` (0x2c3220) with the knots s − 2 thru s + 3: the 15 values of the
/// cache, in the order of the operations of the disassembly. The constants at 0xb883e8, 0xb879c8, 0xb89608, and
/// 0xb89610 are 1.0, −1.0, 3.0, and 6.0.
fn d3_set(k: &[f64]) -> [f64; 15] {
    let (k0, k1, k2, k3, k4, k5) = (k[0], k[1], k[2], k[3], k[4], k[5]);
    let a = k1 - k2;
    let h = k3 - k2;
    let e5 = k5 - k2;
    let b = k4 - k1;
    let e4 = k4 - k2;
    let g = k1 - k3;
    let f = k3 - k0;
    let aa = a * a;
    let c0 = 1.0 / (f * (h * g));
    let e = -1.0 / (g * b * h);
    let ff = 1.0 / (b * e4 * h);
    let gg = 1.0 / (h * e4 * e5);
    let two_a = a + a;
    let c6 = h * aa * e;
    let c5 = (negate(two_a) * h - aa) * e - a * e4 * ff;
    let c4 = (two_a + h) * e + (a + e4) * ff + e5 * gg;
    let c3 = negate(e) - ff - gg;
    [
        k2,
        k3,
        c0,
        c3,
        c4,
        c5,
        c6,
        gg,
        c3 * 3.0,
        c3 * 6.0,
        c4 + c4,
        c0 * 3.0,
        c0 * 6.0,
        3.0 * gg,
        gg * 6.0,
    ]
}

/// `DCM2_bs2_bf_cache::D3Eval::evaluate(t, n, out)` (0x2c33e0).
fn d3_evaluate(c: &[f64; 15], t: f64, n: usize, out: &mut [f64]) {
    let u = t - c[1];
    let v = t - c[0];
    let uu = u * u;
    let vv = v * v;
    let n0 = u * uu * c[2];
    let n2 = ((c[3] * v + c[4]) * v + c[5]) * v + c[6];
    let n3 = v * vv * c[7];
    out[0] = n0;
    out[2] = n2;
    out[3] = n3;
    out[1] = 1.0 - (n0 + n2 + n3);
    if n == 0 {
        return;
    }
    let d0 = uu * c[11];
    let d2 = (c[8] * v + c[10]) * v + c[5];
    let d3 = vv * c[13];
    out[4] = d0;
    out[6] = d2;
    out[7] = d3;
    out[5] = negate(d0 + d2 + d3);
    if n == 1 {
        return;
    }
    let e0 = u * c[12];
    let e2 = c[9] * v + c[10];
    let e3 = v * c[14];
    out[8] = e0;
    out[10] = e2;
    out[11] = e3;
    out[9] = negate(e0 + e2 + e3);
    if n == 2 {
        return;
    }
    out[12] = c[12];
    out[14] = c[9];
    out[15] = c[14];
    out[13] = negate(c[12] + c[9] + c[14]);
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The clamped quadratic spline of the scenario `b3_spline_point`.
    fn quadratic() -> BsCurve {
        BsCurve {
            degree: 2,
            knots: vec![0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0],
            points: vec![[0.0, 0.0, 1.0], [1.0, 2.0, 1.0], [3.0, 2.0, 1.0], [4.0, 0.0, 1.0]],
            rational: false,
        }
    }

    /// The clamped cubic Bézier of the scenario `b3_comsol_spline`.
    fn cubic(points: [[f64; 2]; 4]) -> BsCurve {
        BsCurve {
            degree: 3,
            knots: vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
            points: points.map(|[x, y]| [x, y, 1.0]).to_vec(),
            rational: false,
        }
    }

    #[test]
    fn the_span_of_an_interior_knot_depends_on_the_side() {
        let c = quadratic();
        assert_eq!(c.span_index(0.25, Side::Lower), 2);
        assert_eq!(c.span_index(0.75, Side::Lower), 3);
        assert_eq!(c.span_index(0.5, Side::Lower), 2);
        assert_eq!(c.span_index(0.5, Side::Upper), 3);
        // The start and the end, and the parameters outside them.
        assert_eq!(c.span_index(0.0, Side::Upper), 2);
        assert_eq!(c.span_index(-1.0, Side::Upper), 2);
        assert_eq!(c.span_index(1.0, Side::Lower), 3);
        assert_eq!(c.span_index(2.0, Side::Lower), 3);
        // A NaN takes the branch `jb`: the bisection, which keeps the lower index.
        assert_eq!(c.span_index(f64::NAN, Side::Lower), 2);
        assert_eq!(Side::of_discontinuity_side(0), Side::Lower);
        assert_eq!(Side::of_discontinuity_side(1), Side::Upper);
    }

    #[test]
    fn the_quadratic_gives_the_values_of_the_record() {
        let c = quadratic();
        // `b3_spline_point`, the entry 22: (1, 1.5), (4, 4), (+0, −16).
        let values = c.evaluate(2, 0.25, 2);
        assert_eq!(values, [[1.0, 1.5], [4.0, 4.0], [0.0, -16.0]]);
        assert_eq!(values[2][0].to_bits(), 0);
        // The entry 378: (3, 1.5), (4, −4).
        assert_eq!(c.evaluate(3, 0.75, 1), [[3.0, 1.5], [4.0, -4.0]]);
    }

    #[test]
    fn the_cubic_gives_the_bits_of_the_record() {
        // `b3_comsol_spline`, the entry 427 before the drag.
        let c = cubic([[0.0, 0.0], [1.0, 2.0], [3.5, 2.0], [4.0, 0.0]]);
        let s = c.span_index(0.5, Side::Lower);
        assert_eq!(s, 3);
        assert_eq!(c.evaluate(s, 0.5, 2), [[2.1875, 1.5], [4.875, 0.0], [-1.5, -12.0]]);
        // The entry 819 after the drag, with the points of the entries 813 thru 816.
        let c = cubic([
            [0.0, 0.0],
            [
                f64::from_bits(0x3ff4_cccc_cccc_cccd),
                f64::from_bits(0x4003_3333_3333_3333),
            ],
            [
                f64::from_bits(0x400e_13d0_5e5a_59ec),
                f64::from_bits(0x3fff_3e9c_f4f6_6af0),
            ],
            [4.0, 0.0],
        ]);
        let [p] = c.evaluate(3, 0.5, 0)[..] else {
            panic!("one pair")
        };
        assert_eq!(p.map(f64::to_bits), [0x4003_2dd4_89c8_481f, 0x3ffa_1de1_4242_ce80]);
    }

    #[test]
    fn the_linear_basis_and_the_rows_after_the_degree() {
        let c = BsCurve {
            degree: 1,
            knots: vec![0.0, 0.0, 2.0, 2.0],
            points: vec![[1.0, 1.0, 1.0], [3.0, 5.0, 1.0]],
            rational: false,
        };
        assert_eq!(c.basis(1, 0.5, 2), [0.75, 0.25, -0.5, 0.5, 0.0, 0.0]);
        assert_eq!(c.evaluate(1, 0.5, 1), [[1.5, 2.0], [1.0, 2.0]]);
        // The rows after the degree of the quadratic are zero.
        assert_eq!(quadratic().basis(2, 0.25, 3)[9..], [0.0; 3]);
    }

    #[test]
    #[should_panic(expected = "DnEval (0x2c3580) of the degree 4")]
    fn a_quartic_stops() {
        let c = BsCurve {
            degree: 4,
            knots: [[0.0; 5], [1.0; 5]].concat(),
            points: vec![[0.0, 0.0, 1.0]; 5],
            rational: false,
        };
        let _ = c.basis(4, 0.5, 0);
    }
}
