//! The line integrals of the PGM loop dimensions: `DCM2_line_integral_computer` (0x78 bytes, constructor 0x67d500)
//! and its Gauss-Legendre data `DCM2_gl_integrator_data` (0x280 bytes, constructor 0x65c170).
//!
//! # The original
//!
//! The constructor of the manager globals (0x5a6ba0) makes one `DCM2_gl_integrator_data` with the accuracy of the
//! manager globals +104 at that time (0x3CE4000000000000, [`GL_ACCURACY`]), and one `DCM2_line_integral_computer`
//! (manager globals +392). The data holds the abscissas and the weights of the Gauss-Legendre rules of the orders 1
//! thru 40 ([`GlTable`]).
//!
//! The hub of a loop dimension sums one value for each edge. The value of an edge comes from one function for each
//! edge kind:
//!
//! | Edge | Length | Area |
//! |---|---|---|
//! | Line | `compute_line_length` (0x67e3d0) | `compute_line_area` (0x67f3c0) |
//! | Circular arc | `compute_arc_length` (0x67e410) | `compute_arc_area` (0x67f430) |
//! | Elliptical arc | `compute_elliptical_arc_length` (0x67eae0) | `compute_elliptical_arc_area` (0x67fb00) |
//! | Parametric, spline | `compute_parametric_length` (0x67e4f0) | `compute_parametric_area` (0x67f5a0) |
//!
//! The functions of a line and of a circular arc are closed forms. The elliptical functions are thunks of the
//! parametric functions. A parametric function divides the parameter range at the discontinuities of the curve
//! (`get_discons_in_range`, 0x67d5b0), and integrates each piece with one Gauss-Legendre rule
//! (`compute_line_integral`, 0x67dd20). Then `compute_recursive_line_integral` (0x67e1d0) halves the piece until the
//! sum of the two halves agrees with the whole to the tolerance (+104), with a maximum depth of 20.
//!
//! # The port
//!
//! [`LineIntegral`] holds the state of the computer that the rules read: the order (+8), the parameter map of the
//! piece (+56 and +64), and the tolerance (+104). The integrand is a closure of the caller: the evaluator of the
//! curve (slot 61 of the geometry) with the integrand kind (+12) of the original, for example [`length_integrand`]
//! and [`area_integrand`]. The curves and their discontinuities stay with the caller.

use std::sync::OnceLock;

use d3u::geom::Vec2;
use d3u::maths;

/// The accuracy of the Newton iteration of the Gauss-Legendre roots: the manager globals +104 at the time of the
/// constructor of the integrator data (0x5a6ba0, decompiled line 76).
pub const GL_ACCURACY: f64 = f64::from_bits(0x3CE4_0000_0000_0000);

/// The maximum order of a Gauss-Legendre rule of the data.
pub const MAX_ORDER: usize = 40;

/// The maximum depth of `compute_recursive_line_integral` (0x67e1d0): a call at a depth of more than 20 that does
/// not agree fails.
const MAX_DEPTH: i32 = 20;

/// The abscissas and the weights of the Gauss-Legendre rules of the orders 1 thru 40: `DCM2_gl_integrator_data`
/// (the arrays +0 thru +312 and +320 thru +632).
#[derive(Clone, Debug, PartialEq)]
pub struct GlTable {
    /// The abscissas of each order, at the index order − 1, in increasing sequence
    abscissas: Vec<Vec<f64>>,
    /// The weights of each order, at the index order − 1
    weights: Vec<Vec<f64>>,
}

impl GlTable {
    /// `DCM2_gl_integrator_data(accuracy)` (0x65c170): `evaluate_weights_and_abscissas(n, accuracy)` (0x65bf70) for
    /// the orders 1 thru 40. O(n³) in the maximum order.
    #[must_use]
    pub fn new(accuracy: f64) -> Self {
        let mut table = Self {
            abscissas: Vec::with_capacity(MAX_ORDER),
            weights: Vec::with_capacity(MAX_ORDER),
        };
        for n in 1..=MAX_ORDER {
            let (x, w) = rule(n, accuracy);
            table.abscissas.push(x);
            table.weights.push(w);
        }
        table
    }

    /// The abscissas and the weights of the rule of the order `n`, 1 thru 40. O(1).
    ///
    /// # Panics
    ///
    /// For an order outside 1 thru 40.
    #[must_use]
    pub fn rule(&self, n: usize) -> (&[f64], &[f64]) {
        (&self.abscissas[n - 1], &self.weights[n - 1])
    }
}

/// `evaluate_weights_and_abscissas(n, accuracy)` (0x65bf70): the roots of the Legendre polynomial of the order `n`
/// and their weights. O(n²) for each Newton step.
///
/// For each root k from 0 thru (n + 1) / 2 − 1, the start is `cos((k + 0.75)·π / (n + 0.5))`. Each Newton step
/// evaluates P(n) and P(n − 1) with the recurrence, the derivative `(x·P(n) − P(n − 1))·n / (x² − 1)`, and the step
/// `P(n) / P'`. The steps continue while `accuracy <= |x|` and `|x|·accuracy <= |step|`, then one more step occurs.
/// The weight is `2 / ((1 − x²)·P'²)` with the derivative of the last step. The abscissas are −x at k and x at
/// n − 1 − k.
fn rule(n: usize, accuracy: f64) -> (Vec<f64>, Vec<f64>) {
    let order = f64::from(u32::try_from(n).expect("an order of 40 or less"));
    let mut abscissas = vec![0.0; n];
    let mut weights = vec![0.0; n];
    for k in 0..n.div_ceil(2) {
        let index = f64::from(u32::try_from(k).expect("an index of 40 or less"));
        let mut x = maths::cos((index + 0.75) * std::f64::consts::PI / (order + 0.5));
        let mut derivative;
        let mut last = false;
        loop {
            loop {
                let (mut previous, mut p) = (0.0, 1.0);
                let mut j = 0;
                let value = loop {
                    let jf = f64::from(j);
                    j += 1;
                    let next = ((jf + jf + 1.0) * x * p - previous * jf) / (jf + 1.0);
                    if usize::try_from(j).is_ok_and(|j| j == n) {
                        break next;
                    }
                    previous = p;
                    p = next;
                };
                // `p` is P(n − 1) here, also for n = 1 (the loop breaks before its update).
                derivative = (x * value - p) * order / (x * x - 1.0);
                let step = value / derivative;
                x -= step;
                if last || !(accuracy <= x.abs() && x.abs() * accuracy <= step.abs()) {
                    break;
                }
            }
            if last {
                break;
            }
            last = true;
        }
        abscissas[k] = -x;
        abscissas[n - 1 - k] = x;
        let w = 2.0 / ((1.0 - x * x) * derivative * derivative);
        weights[k] = w;
        weights[n - 1 - k] = w;
    }
    (abscissas, weights)
}

/// The Gauss-Legendre data of the manager globals: [`GlTable::new`] with [`GL_ACCURACY`], computed one time.
#[must_use]
pub fn gl_table() -> &'static GlTable {
    static TABLE: OnceLock<GlTable> = OnceLock::new();
    TABLE.get_or_init(|| GlTable::new(GL_ACCURACY))
}

/// The state of `DCM2_line_integral_computer` that the rules read.
#[derive(Clone, Copy, Debug)]
pub struct LineIntegral<'a> {
    /// The Gauss-Legendre data (+0)
    table: &'a GlTable,
    /// The order of the rule (+8), 1 thru 40
    pub order: usize,
    /// The scale of the parameter map of the piece (+56): 2 / (b − a)
    scale: f64,
    /// The shift of the parameter map of the piece (+64): (a + b) / (a − b)
    shift: f64,
    /// The tolerance of the recursive halves (+104)
    pub tolerance: f64,
}

impl<'a> LineIntegral<'a> {
    /// A computer with the rule of the order `order` and the tolerance `tolerance`. The constructor (0x67d500)
    /// writes the order 3 and the tolerance 0x3D3C25C268497682, and each caller writes its own order and tolerance
    /// before the first rule. The map of the piece comes from the range of each piece.
    #[must_use]
    pub const fn new(table: &'a GlTable, order: usize, tolerance: f64) -> Self {
        Self {
            table,
            order,
            scale: 1.0,
            shift: 0.0,
            tolerance,
        }
    }

    /// Write the map of the piece from `a` to `b` (+24, +32, +56, and +64). O(1).
    fn set_range(&mut self, a: f64, b: f64) {
        self.scale = 2.0 / (b - a);
        self.shift = (a + b) / (a - b);
    }

    /// The parameter of the abscissa `x` of the rule: `(x − shift) / scale`. O(1).
    fn parameter(&self, x: f64) -> f64 {
        (x - self.shift) / self.scale
    }

    /// `compute_line_integral(&value)` (0x67dd20) on the piece of the last range: the sum of the
    /// weight times the integrand at each abscissa, from the first, divided by the scale. O(n) in the order.
    ///
    /// `integrand(t, lower)` gives the integrand at the parameter t. The first abscissa has the side
    /// `DCM_DS_UPPER` (`lower` is `false`), the others the side `DCM_DS_LOWER`. The sum starts with
    /// `w₀·f₀ + 0.0`, and the last term is `f·w`.
    pub fn line_integral(&self, integrand: &mut impl FnMut(f64, bool) -> f64) -> f64 {
        let n = self.order.clamp(1, MAX_ORDER);
        let (x, w) = self.table.rule(n);
        let mut sum = w[0] * integrand(self.parameter(x[0]), false) + 0.0;
        for k in 1..n.saturating_sub(1) {
            sum += w[k] * integrand(self.parameter(x[k]), true);
        }
        if n > 1 {
            sum += integrand(self.parameter(x[n - 1]), true) * w[n - 1];
        }
        sum / self.scale
    }

    /// `compute_recursive_line_integral(whole, a, b, depth, &value)` (0x67e1d0): `None` for a failure. O(2^d) in the
    /// depth d.
    ///
    /// The two halves of the piece from `a` to `b` at `(a + b)·0.5` get [`Self::line_integral`]. If the tolerance is
    /// more than `|left + right − whole|`, the result is `left + right`. Else a depth of more than 20 fails, and each
    /// half gets the same function with its own value at the depth + 1.
    pub fn recursive_line_integral(
        &mut self,
        integrand: &mut impl FnMut(f64, bool) -> f64,
        whole: f64,
        a: f64,
        b: f64,
        depth: i32,
    ) -> Option<f64> {
        let middle = (a + b) * 0.5;
        self.set_range(a, middle);
        let left = self.line_integral(integrand);
        self.set_range(middle, b);
        let right = self.line_integral(integrand);
        if self.tolerance > (left + right - whole).abs() {
            return Some(left + right);
        }
        if depth > MAX_DEPTH {
            return None;
        }
        let left = self.recursive_line_integral(integrand, left, a, middle, depth + 1)?;
        let right = self.recursive_line_integral(integrand, right, middle, b, depth + 1)?;
        Some(left + right)
    }

    /// The pieces of `compute_parametric_length` (0x67e4f0) and of `compute_parametric_area` (0x67f5a0) from `a` to
    /// `b` with the discontinuities `discons` (in increasing sequence, inside the range): the pair (success, value).
    /// O(p·2^d) in the pieces p and the depth d.
    ///
    /// Each piece gets [`Self::line_integral`], then, with `recursive`, [`Self::recursive_line_integral`]. A failed
    /// recursion keeps the value of the rule and makes the success `false`. The sum is `(first + 0.0)`, then each
    /// middle piece is added, and the last piece is added at the end (`last + sum`).
    pub fn pieces(
        &mut self,
        integrand: &mut impl FnMut(f64, bool) -> f64,
        a: f64,
        b: f64,
        discons: &[f64],
        recursive: bool,
    ) -> (bool, f64) {
        let mut piece = |s: &mut Self, from: f64, to: f64| {
            s.set_range(from, to);
            let whole = s.line_integral(integrand);
            if !recursive {
                return (true, whole);
            }
            match s.recursive_line_integral(integrand, whole, from, to, 0) {
                Some(value) => (true, value),
                None => (false, whole),
            }
        };
        let Some((&first, _)) = discons.split_first() else {
            let (ok, value) = piece(self, a, b);
            return (ok, value + 0.0);
        };
        let (mut ok, value) = piece(self, a, first);
        let mut sum = value + 0.0;
        for pair in discons.windows(2) {
            let (good, value) = piece(self, pair[0], pair[1]);
            ok &= good;
            // The original adds the sum to the value: the addition commutes, thus the bits are the same.
            sum += value;
        }
        let last = *discons.last().unwrap_or(&first);
        let (good, value) = piece(self, last, b);
        (ok && good, value + sum)
    }
}

/// The integrand of the kind 1 (a length): `|r'(t)|` with `D3U_vec2::length` (0xb5f680).
#[must_use]
pub fn length_integrand(derivative: Vec2) -> f64 {
    derivative.length()
}

/// The integrand of the kind 2 (an area about `centre`, +40): `(0.5·(r(t) − centre)) × r'(t)`.
#[must_use]
pub fn area_integrand(point: Vec2, derivative: Vec2, centre: Vec2) -> f64 {
    ((point - centre) * 0.5).cross(derivative)
}

/// The integrand of the kinds 4 (k = 0, x) and 5 (k = 1, y) of `function_evaluator` (0x67da50), which
/// `compute_parametric_centroid_times_area` (0x67ee30) uses: `(((r(t) − centre) × r'(t))·(r(t) − centre)ₖ) / 3`.
#[must_use]
pub fn centroid_integrand(point: Vec2, derivative: Vec2, centre: Vec2, k: i32) -> f64 {
    let u = point - centre;
    let coordinate = if k == 1 { u.y } else { u.x };
    u.cross(derivative) * coordinate / 3.0
}

/// `get_discons_in_range(geometry, a, b, &list)` (0x67d5b0) of a spline with limits: the knots (slot 144) that are
/// more than `a + P` and less than `b − P`, with the parametric accuracy P (slot 187). O(n²) in the knots n.
///
/// A knot after the first that is less than P from the knot before it does not go into the list. Then `D3U_sort`
/// sorts the list, and each value that is less than P from the value before it goes out of the list, one at a time
/// from the start.
#[must_use]
pub fn spline_discons_in_range(knots: &[f64], a: f64, b: f64, accuracy: f64) -> Vec<f64> {
    let mut list = Vec::new();
    let mut previous = 0.0;
    for (i, &knot) in knots.iter().enumerate() {
        let near = i > 0 && accuracy > (previous - knot).abs();
        previous = knot;
        if near || knot <= a + accuracy || b - accuracy <= knot {
            continue;
        }
        list.push(knot);
    }
    list.sort_by(f64::total_cmp);
    while let Some(j) = (1..list.len()).find(|&j| accuracy > (list[j] - list[j - 1]).abs()) {
        list.remove(j);
    }
    list
}

/// `true` if the knot vector `knots` of a spline of the degree `degree` has a discontinuity: an interior knot (more
/// than `knots[degree]` and less than `knots[n − degree − 1]`) with a multiplicity of `degree` or more. That is the
/// count (+1232) of `DCM2_bs2_basis_funcs::knot_multiplicity(degree, 3, …)` (0x2c2d30) that
/// `DCM2_spline::update_dcm_spline_geometry` (0x5db6f0) writes, for a spline with limits. O(n) in the knots.
#[must_use]
pub fn spline_has_discons(knots: &[f64], degree: usize) -> bool {
    let n = knots.len();
    if n < 2 * degree + 2 {
        return false;
    }
    let (lo, hi) = (knots[degree], knots[n - degree - 1]);
    knots
        .chunk_by(|x, y| x.to_bits() == y.to_bits())
        .any(|run| run[0] > lo && run[0] < hi && run.len() >= degree)
}

/// `compute_line_length(geometry, a, b, &value)` (0x67e3d0): `|a − b|`. O(1).
#[must_use]
pub fn line_length(a: Vec2, b: Vec2) -> f64 {
    (a - b).length()
}

/// The angle of the arc from `a` to `b` about `centre` with `atan2`: the end angle gets 2π if the start angle is
/// more. O(1).
fn arc_angles(centre: Vec2, a: Vec2, b: Vec2) -> (f64, f64) {
    let (u, v) = (a - centre, b - centre);
    let start = maths::atan2(u.y, u.x);
    let mut end = maths::atan2(v.y, v.x);
    if start > end {
        end += std::f64::consts::TAU;
    }
    (start, end)
}

/// `compute_arc_length(circle, a, b, &value)` (0x67e410): the angle from `a` to `b` about the centre (slot 53 of the
/// circle) times the radius (slot 54). Equal ends give 0. O(1).
#[must_use]
pub fn arc_length(centre: Vec2, radius: f64, a: Vec2, b: Vec2) -> f64 {
    let (start, end) = arc_angles(centre, a, b);
    (end - start) * radius
}

/// `compute_line_area(geometry, a, b, centre, &value)` (0x67f3c0): `((a − centre) × (b − centre))·0.5`. O(1).
#[must_use]
pub fn line_area(a: Vec2, b: Vec2, centre: Vec2) -> f64 {
    (a - centre).cross(b - centre) * 0.5
}

/// `compute_arc_area(circle, a, b, centre, &value)` (0x67f430). O(1).
///
/// If the linear resolution (manager globals +88) is not more than `|a − b|`, the value is
/// `((c − centre) × (b − a) + r·r·(end − start))·0.5` with the circle centre c and the arc angles. Else the arc is a
/// full circle: `π·r·r`.
#[must_use]
pub fn arc_area(circle_centre: Vec2, radius: f64, a: Vec2, b: Vec2, centre: Vec2, linear_resolution: f64) -> f64 {
    if linear_resolution <= (a - b).length() {
        let (start, end) = arc_angles(circle_centre, a, b);
        ((circle_centre - centre).cross(b - a) + radius * radius * (end - start)) * 0.5
    } else {
        std::f64::consts::PI * radius * radius
    }
}

/// `compute_line_centroid_times_area(geometry, a, b, centre, k, &value)` (0x67eaf0): the coordinate `k` (0 for x,
/// 1 for y) of `((a − centre) + (b − centre))·((a − centre) × (b − centre)) / 6`, with the operators of `D3U_vec2`
/// (`operator*(double)` 0xb5f100 and `operator/(double)` 0xb5f130 act on the two coordinates). O(1).
#[must_use]
pub fn line_centroid_times_area(a: Vec2, b: Vec2, centre: Vec2, k: i32) -> f64 {
    let (u, v) = (a - centre, b - centre);
    let s = (u + v) * u.cross(v);
    let value = Vec2::new(s.x / 6.0, s.y / 6.0);
    if k == 0 { value.x } else { value.y }
}

/// `compute_arc_centroid_times_area(circle, a, b, centre, k, &value)` (0x67ebb0): the coordinate `k` of the moment
/// of the area of the arc from `a` to `b` about `centre`. O(1).
///
/// With c = the circle centre − `centre`, a and b also minus `centre`, r² = r·r, and the angle dθ of the arc (the
/// end angle gets 2π if the start angle is more, with `atan2` of the two ends about c), the steps of the
/// disassembly:
///
/// - x: `(c.x·r²)·dθ·0.5 + ((b.y − a.y)·(c.x·c.x + 2r²) − c.x·c.y·(b.x − a.x) + (b.x·b.y − a.x·a.y)·c.x −
///   (b.x·b.x − a.x·a.x)·c.y) / 6`
/// - y: `(c.y·r²)·dθ·0.5 + ((b.y − a.y)·(c.x·c.y) − (c.y·c.y + 2r²)·(b.x − a.x) − (b.x·b.y − a.x·a.y)·c.y +
///   (b.y·b.y − a.y·a.y)·c.x) / 6`
#[must_use]
pub fn arc_centroid_times_area(circle_centre: Vec2, radius: f64, a: Vec2, b: Vec2, centre: Vec2, k: i32) -> f64 {
    let c = circle_centre - centre;
    let (a, b) = (a - centre, b - centre);
    let r2 = radius * radius;
    let start = maths::atan2(a.y - c.y, a.x - c.x);
    let mut end = maths::atan2(b.y - c.y, b.x - c.x);
    if start > end {
        end += std::f64::consts::TAU;
    }
    let angle = end - start;
    let products = b.x * b.y - a.x * a.y;
    let dx = b.x - a.x;
    let dy = b.y - a.y;
    let cxy = c.x * c.y;
    let twice = r2 + r2;
    if k == 0 {
        let s = dy * (c.x * c.x + twice) - cxy * dx + products * c.x - (b.x * b.x - a.x * a.x) * c.y;
        c.x * r2 * angle * 0.5 + s / 6.0
    } else {
        let s = dy * cxy - (c.y * c.y + twice) * dx - products * c.y + (b.y * b.y - a.y * a.y) * c.x;
        c.y * r2 * angle * 0.5 + s / 6.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_moment_of_a_half_disc_gives_its_centroid() {
        // The half disc of radius 1 above the x axis: the arc from (1, 0) to (−1, 0) and the line back. The area is
        // π/2, and the centroid is (0, 4/(3π)).
        let o = Vec2::ZERO;
        let (a, b) = (Vec2::new(1.0, 0.0), Vec2::new(-1.0, 0.0));
        let area = arc_area(o, 1.0, a, b, o, 1e-8) + line_area(b, a, o);
        let my = arc_centroid_times_area(o, 1.0, a, b, o, 1) + line_centroid_times_area(b, a, o, 1);
        let mx = arc_centroid_times_area(o, 1.0, a, b, o, 0) + line_centroid_times_area(b, a, o, 0);
        assert!((area - std::f64::consts::FRAC_PI_2).abs() < 1e-15);
        assert!(
            (my / area - 4.0 / (3.0 * std::f64::consts::PI)).abs() < 1e-15,
            "{}",
            my / area
        );
        assert!(mx.abs() < 1e-15, "{mx}");
        // About a different centre, the moment of a triangle is its area times its centroid.
        let (p, q, centre) = (Vec2::new(3.0, 1.0), Vec2::new(1.0, 4.0), Vec2::new(1.0, 1.0));
        let area = line_area(p, q, centre);
        let mx = line_centroid_times_area(p, q, centre, 0);
        assert!((mx / area - (2.0 + 0.0) / 3.0).abs() < 1e-15);
    }

    /// The bits of a slice of doubles.
    fn bits(values: &[f64]) -> Vec<u64> {
        values.iter().map(|v| v.to_bits()).collect()
    }

    #[test]
    fn the_rules_have_the_bits_of_the_original() {
        // Measured with `gdb` at `compute_line_integral` (0x67dd20) in the pgm session of the seed 3118: the data of
        // the manager globals +8.
        let table = GlTable::new(GL_ACCURACY);
        let (x, w) = table.rule(1);
        assert_eq!((bits(x), bits(w)), (vec![0], vec![0x4000_0000_0000_0000]));
        let (x, w) = table.rule(3);
        assert_eq!(bits(x), [0xbfe8_c97e_f43f_7248, 0, 0x3fe8_c97e_f43f_7248]);
        assert_eq!(
            bits(w),
            [0x3fe1_c71c_71c7_1c6f, 0x3fec_71c7_1c71_c71c, 0x3fe1_c71c_71c7_1c6f]
        );
        let (x, w) = table.rule(6);
        assert_eq!(
            bits(x),
            [
                0xbfed_d6ca_4e80_a01e,
                0xbfe5_28a0_9655_c95e,
                0xbfce_8b12_d036_75c5,
                0x3fce_8b12_d036_75c5,
                0x3fe5_28a0_9655_c95e,
                0x3fed_d6ca_4e80_a01e
            ]
        );
        assert_eq!(
            bits(w),
            [
                0x3fc5_edf6_01e2_dbfd,
                0x3fd7_16b7_b579_4c1b,
                0x3fdd_f24d_4995_45e8,
                0x3fdd_f24d_4995_45e8,
                0x3fd7_16b7_b579_4c1b,
                0x3fc5_edf6_01e2_dbfd
            ]
        );
        let (x, w) = table.rule(7);
        assert_eq!(
            bits(&x[..4]),
            [0xbfee_5f17_8e7c_6229, 0xbfe7_ba9f_9be3_a1d6, 0xbfd9_f95d_f119_fd62, 0]
        );
        assert_eq!(
            bits(&w[..4]),
            [
                0x3fc0_92f6_9f82_6d56,
                0x3fd1_e6b1_713d_8645,
                0x3fd8_6fe7_4ee3_2b3f,
                0x3fda_bfd7_e03c_2fa6
            ]
        );
        let (x, w) = table.rule(40);
        assert_eq!(
            bits(&[x[0], x[19], x[39]]),
            [0xbfef_f190_359a_e7c8, 0xbfa3_d9fa_7259_c6fa, 0x3fef_f190_359a_e7c8]
        );
        assert_eq!(
            bits(&[w[0], w[19], w[39]]),
            [0x3f72_84e7_1463_c06c, 0x3fb3_d76e_07d0_1470, 0x3f72_84e7_1463_c06c]
        );
    }

    #[test]
    fn a_rule_integrates_a_polynomial_of_its_degree_exactly() {
        let table = gl_table();
        let mut computer = LineIntegral::new(table, 3, 1e-12);
        // x⁵ + x² from 0 to 2 is 64/6 + 8/3 = 13.333...; the rule of the order 3 is exact for the degree 5.
        let mut f = |t: f64, _: bool| t * t * t * t * t + t * t;
        let (ok, value) = computer.pieces(&mut f, 0.0, 2.0, &[], true);
        assert!(ok);
        assert!((value - 40.0 / 3.0).abs() < 1e-12, "{value}");
        let (ok, split) = computer.pieces(&mut f, 0.0, 2.0, &[0.5, 1.5], false);
        assert!(ok && (split - 40.0 / 3.0).abs() < 1e-12, "{split}");
    }

    #[test]
    fn the_recursion_halves_until_the_sum_agrees() {
        let table = gl_table();
        let mut computer = LineIntegral::new(table, 3, 1e-13);
        // The circumference of the unit circle as the length of (cos t, sin t).
        let mut f = |t: f64, _: bool| length_integrand(Vec2::new(-maths::sin(t), maths::cos(t)));
        let (ok, value) = computer.pieces(&mut f, 0.0, std::f64::consts::TAU, &[], true);
        assert!(ok && (value - std::f64::consts::TAU).abs() < 1e-12, "{value}");
    }

    #[test]
    fn the_length_of_an_ellipse_has_the_bits_of_the_original() {
        // Measured with `gdb` at `compute_parametric_length` (0x67e4f0) in the pgm session of the seed 3118: the ellipse
        // app#1 (the cached values at +528 thru +559), the range 0 thru 2π, the tolerance 0x3d80b30000000000, and the
        // result 0x402e35c26a9b0a8a. The rule has the order 3, and the ellipse has no discontinuity. The length does
        // not read the centre (99.5, 13.5).
        let direction = Vec2::new(
            f64::from_bits(0xbfee_eb93_e846_de1c),
            f64::from_bits(0x3fd0_7c2f_a430_4483),
        );
        let (a, b) = (
            f64::from_bits(0x4006_0000_0000_0000),
            f64::from_bits(0x4000_3f7c_ed91_6873),
        );
        // The evaluator of an ellipse (slot 61, 0x443870): P′ = (−A)·s + B·c.
        let d = direction.normalised();
        let (major, minor) = (d * a, Vec2::new(d.y, -d.x) * -b);
        let mut f = |t: f64, _: bool| {
            let (s, c) = maths::sincos(t);
            length_integrand((-major) * s + minor * c)
        };
        let mut computer = LineIntegral::new(gl_table(), 3, f64::from_bits(0x3d80_b300_0000_0000));
        let (ok, value) = computer.pieces(&mut f, 0.0, f64::from_bits(0x4019_21fb_5444_2d18), &[], true);
        assert!(ok);
        assert_eq!(value.to_bits(), 0x402e_35c2_6a9b_0a8a, "{value}");
    }

    #[test]
    fn the_closed_forms_of_a_line_and_an_arc() {
        let (a, b, o) = (Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0), Vec2::ZERO);
        assert_eq!(line_length(a, b), std::f64::consts::SQRT_2);
        assert_eq!(line_area(a, b, o), 0.5);
        assert!((arc_length(o, 2.0, a, b) - std::f64::consts::PI).abs() < 1e-15);
        // From (0, 1) to (1, 0) the arc goes the long way: three quarters.
        assert!((arc_length(o, 1.0, b, a) - 1.5 * std::f64::consts::PI).abs() < 1e-15);
        assert_eq!(arc_area(o, 1.0, a, a, o, 1e-8), std::f64::consts::PI);
        let quarter = arc_area(o, 1.0, a, b, o, 1e-8);
        assert!((quarter - std::f64::consts::FRAC_PI_4).abs() < 1e-15);
    }

    #[test]
    fn the_discontinuities_of_a_spline_are_its_inner_knots_in_the_range() {
        let knots = [0.0, 0.0, 0.0, 0.0, 0.5, 0.5 + 1e-12, 0.75, 1.0, 1.0, 1.0, 1.0];
        // The second knot of the pair is too near to the first. The knot 0.75 is outside the range.
        assert_eq!(spline_discons_in_range(&knots, 0.0, 0.7, 1e-10), vec![0.5]);
        assert_eq!(spline_discons_in_range(&knots, 0.0, 1.0, 1e-10), vec![0.5, 0.75]);
        assert!(spline_discons_in_range(&knots, 0.5, 0.75, 1e-10).is_empty());
        assert!(!spline_has_discons(&knots, 3));
        assert!(spline_has_discons(&[0.0, 0.0, 0.5, 0.5, 1.0, 1.0], 1));
        assert!(!spline_has_discons(&[0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], 3));
    }

    #[test]
    fn the_moment_integrand_of_a_circle_gives_its_centroid() {
        // The unit circle about (2, 1): the area is π, and the moment of the area about the origin is π·(2, 1).
        let table = gl_table();
        let mut computer = LineIntegral::new(table, 6, 1e-12);
        let centre = Vec2::new(2.0, 1.0);
        let at = |t: f64| {
            let (c, s) = (maths::cos(t), maths::sin(t));
            (centre + Vec2::new(c, s), Vec2::new(-s, c))
        };
        let tau = std::f64::consts::TAU;
        let (_, area) = computer.pieces(
            &mut |t, _| {
                let (p, d) = at(t);
                area_integrand(p, d, Vec2::ZERO)
            },
            0.0,
            tau,
            &[],
            true,
        );
        let (_, mx) = computer.pieces(
            &mut |t, _| {
                let (p, d) = at(t);
                centroid_integrand(p, d, Vec2::ZERO, 0)
            },
            0.0,
            tau,
            &[],
            true,
        );
        let (_, my) = computer.pieces(
            &mut |t, _| {
                let (p, d) = at(t);
                centroid_integrand(p, d, Vec2::ZERO, 1)
            },
            0.0,
            tau,
            &[],
            true,
        );
        assert!((area - std::f64::consts::PI).abs() < 1e-10, "{area}");
        assert!((mx / area - 2.0).abs() < 1e-10, "{mx}");
        assert!((my / area - 1.0).abs() < 1e-10, "{my}");
    }
}
