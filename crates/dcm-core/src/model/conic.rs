//! The conic curve of a conic geometry: `DCM2_cc_curve`, and its temporary evaluator `DCM2_qc_bezier` with the base
//! `DCM2_qc_base`.
//!
//! `DCM2_cc_curve` (56 bytes) is a conic as a rational quadratic Bezier curve: three control points and the value rho.
//! The weight of the middle control point is `w = rho / (1 - rho)`, and the two end weights are 1. Thus rho 0.5 gives a
//! parabola, a rho less than 0.5 gives an ellipse, and a rho more than 0.5 gives a hyperbola.
//!
//! Each method of the curve makes a `DCM2_qc_bezier` (168 bytes) on the stack over the three control points and rho,
//! and calls the same method of that object. The object can cache the implicit equation of the conic
//! (`DCM2_qc_bezier::implicitize`, 0x8ea810), but the cache lives only during one call of a curve method.
//!
//! Each branch that a NaN takes is the branch of the original. Where the disassembly has `comisd` with `jbe` or `jb`,
//! the code uses [`jbe`] and [`jb`]. A comparison with `>` is a `ja` (or a `setnbe`), which is not taken for a NaN.

use d3u::geom::{Resolution, Trans2, Transform2, Vec2};
use d3u::maths;

use crate::branch::{jb, jbe};

/// The status of [`CcCurve::conic_information`] for a full result (0x700).
pub const INFO_FULL: u32 = 0x700;
/// The status of [`CcCurve::conic_information`] for a circular conic that is a straight line (0x300).
pub const INFO_CIRCULAR_LINE: u32 = 0x300;

/// The five parameters of the tests in `DCM2_qc_bezier::consistent_info` (0x8ed130): `xmmword_BA4020`,
/// `xmmword_BA4030`, and 1.0.
const CHECK_PARAMETERS: [f64; 5] = [0.0, 0.25, 0.5, 0.75, 1.0];

/// The double at 0xb8cf90: the two coordinates of the direction at 45 degrees in `DCM2_qc_base::direction`.
const HALF_SQRT_2: f64 = f64::from_bits(0x3FE6_A09E_667F_3BCD);

/// The vector `(y, -x)`: `D3U_vec2::operator!` (0xb5f1e0). It turns the vector clockwise by 90 degrees.
fn perp(v: Vec2) -> Vec2 {
    Vec2::new(v.y, -v.x)
}

/// The vector divided by `d` in each coordinate: `D3U_vec2::operator/(double)` (0xb5f130, `divpd`).
fn div(v: Vec2, d: f64) -> Vec2 {
    Vec2::new(v.x / d, v.y / d)
}

/// `maxsd a, b`: `a` if `a > b`, else `b` (also if one value is a NaN).
fn maxsd(a: f64, b: f64) -> f64 {
    if a > b { a } else { b }
}

/// `minsd a, b`: `a` if `a < b`, else `b` (also if one value is a NaN).
fn minsd(a: f64, b: f64) -> f64 {
    if a < b { a } else { b }
}

/// A conic curve: `DCM2_cc_curve`.
///
/// The derived `Clone` gives the result of the copy constructor (0x2d31b0) and of `operator=` (0x2d3840): the two
/// copy the scalar fields and a new array of the control points.
#[derive(Clone, PartialEq, Debug, Default)]
pub struct CcCurve {
    /// The machine accuracy (+0)
    pub machine_accuracy: f64,
    /// The linear resolution (+8)
    pub resabs: f64,
    /// The angular resolution (+16)
    pub resnor: f64,
    /// The Bezier flag (byte +24). `create_bezier` sets it.
    pub bezier: bool,
    /// The circular flag (byte +25). It tells the evaluator that the conic is a circle.
    pub circular: bool,
    /// The value rho of the Bezier form (+32)
    pub rho: f64,
    /// The control points (+48; their count at +40)
    pub points: Vec<Vec2>,
}

impl CcCurve {
    /// Make an empty curve: the constructor `DCM2_cc_curve()` (0x2d3180) sets all the fields to zero.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Set the three accuracies: `set_accuracies` (0x2d3310).
    pub fn set_accuracies(&mut self, machine_accuracy: f64, resabs: f64, resnor: f64) {
        self.machine_accuracy = machine_accuracy;
        self.resabs = resabs;
        self.resnor = resnor;
    }

    /// Make the Bezier form from rho and three control points: `create_bezier(double, int, D3U_vec2 const*)`
    /// (0x2d32a0).
    ///
    /// The original accepts only a count of 3. Then it sets the Bezier flag, clears the circular flag (one 16-bit
    /// write of the value 1), and copies the points. For a different count it returns false and changes nothing.
    pub fn create_bezier(&mut self, rho: f64, points: &[Vec2]) -> bool {
        if points.len() != 3 {
            return false;
        }
        self.bezier = true;
        self.circular = false;
        self.rho = rho;
        self.points = points.to_vec();
        true
    }

    /// Make `n` control points with the value zero: `set_n_control_points` (0x2d3370).
    pub fn set_n_control_points(&mut self, n: usize) {
        self.points = vec![Vec2::ZERO; n];
    }

    /// Set the control point `i`: `set_control_point` (0x2d3430).
    ///
    /// # Panics
    ///
    /// If `i` is not a valid index. The original writes outside the array.
    pub fn set_control_point(&mut self, i: usize, p: Vec2) {
        self.points[i] = p;
    }

    /// Set the control point `i`: `conic_update_control_point` (0x2d3410). It has the same code as
    /// [`Self::set_control_point`].
    ///
    /// # Panics
    ///
    /// If `i` is not a valid index.
    pub fn conic_update_control_point(&mut self, i: usize, p: Vec2) {
        self.points[i] = p;
    }

    /// Copy the first `n` points of `points` into the `n` control points: `update_control_point_positions` (0x2d33e0).
    /// O(n).
    ///
    /// # Panics
    ///
    /// If `points` has less than `n` points. The original reads outside the array.
    pub fn update_control_point_positions(&mut self, points: &[Vec2]) {
        let n = self.points.len();
        self.points.copy_from_slice(&points[..n]);
    }

    /// Set rho: `set_bezier_rho` (0x2d3360).
    pub fn set_bezier_rho(&mut self, rho: f64) {
        self.rho = rho;
    }

    /// Set the circular flag: `set_circular` (0x2d3350).
    pub fn set_circular(&mut self, circular: bool) {
        self.circular = circular;
    }

    /// Return the control point `i`: `conic_control_point` (0x2d3450).
    ///
    /// # Panics
    ///
    /// If `i` is not a valid index.
    #[must_use]
    pub fn conic_control_point(&self, i: usize) -> Vec2 {
        self.points[i]
    }

    /// Make the temporary evaluator over the first three control points and rho, as each curve method does.
    ///
    /// # Panics
    ///
    /// If the curve has less than three control points. The original reads outside the array.
    #[must_use]
    pub fn qc_bezier(&self) -> QcBezier<'_> {
        QcBezier::new(&self.points, self.rho, self)
    }

    /// Evaluate the curve at `t`: `evaluate` (0x2d36d0), through `DCM2_qc_bezier::evaluate` (0x8ee340).
    ///
    /// The result is the status, the point, and the first, second, and third derivatives. The status is false and the
    /// four vectors are zero if rho is not in `[machine_accuracy, 1 - machine_accuracy]`. The original computes each
    /// output only if the caller gives a pointer for it. The outputs do not depend on each other, thus this function
    /// computes all four with the bits of the original.
    ///
    /// # Panics
    ///
    /// If the curve has less than three control points.
    #[must_use]
    pub fn evaluate(&self, t: f64) -> (bool, Vec2, Vec2, Vec2, Vec2) {
        self.qc_bezier().evaluator(t)
    }

    /// Return the start point, the point at `t = 0`: `start` (0x2d3620). It is zero if rho is not valid.
    ///
    /// # Panics
    ///
    /// If the curve has less than three control points.
    #[must_use]
    pub fn start(&self) -> Vec2 {
        self.qc_bezier().evaluator(0.0).1
    }

    /// Return the end point, the point at `t = 1`: `end` (0x2d3670). It is zero if rho is not valid.
    ///
    /// # Panics
    ///
    /// If the curve has less than three control points.
    #[must_use]
    pub fn end(&self) -> Vec2 {
        self.qc_bezier().evaluator(1.0).1
    }

    /// Return the status and the direction of the primary axis: `direction` (0x2d3470), through
    /// `DCM2_qc_bezier::direction` (0x8eb850). A false status can come with the direction (1, 0).
    ///
    /// # Panics
    ///
    /// If the curve has less than three control points.
    #[must_use]
    pub fn direction(&self) -> (bool, Vec2) {
        self.qc_bezier().direction()
    }

    /// Return the conic information for the axis direction `dir`: `conic_information` (0x2d34b0), through
    /// `DCM2_qc_bezier::conic_information` (0x8ed920).
    ///
    /// The original writes to three references. Some paths do not write all of them, thus this function takes the
    /// values that the caller holds before the call (`vertex`, `focus`, `eccentricity`) and returns the values after
    /// the call. The names are an interpretation: for an ellipse and a hyperbola the two points are a vertex and the
    /// related focus, and for a circle they are the middle point of the arc and the centre. The status is 0,
    /// [`INFO_CIRCULAR_LINE`], or [`INFO_FULL`].
    ///
    /// # Panics
    ///
    /// If the curve has less than three control points.
    #[must_use]
    pub fn conic_information(&self, dir: Vec2, vertex: Vec2, focus: Vec2, eccentricity: f64) -> (u32, Vec2, Vec2, f64) {
        self.qc_bezier().conic_information(dir, vertex, focus, eccentricity)
    }

    /// Return the parameter of the curve point that is nearest to `p`: `parameter` (0x2d3740).
    ///
    /// The function starts the Newton iteration `nr` (0x2d2ec0) at `t = 0` and at `t = 1`. If the two results are different points,
    /// it selects the nearer one, with a preference for the result of `t = 1` in the linear resolution.
    ///
    /// # Panics
    ///
    /// If the curve has less than three control points.
    #[must_use]
    pub fn parameter(&self, p: Vec2) -> f64 {
        let (q0, t0) = nr(self, p, 0.0);
        let (q1, t1) = nr(self, p, 1.0);
        let d0 = (p - q0).length();
        let d1 = (p - q1).length();
        let d01 = (q0 - q1).length();
        if jbe(self.resabs, d01) {
            if jbe(self.resabs + d1, d0) { t1 } else { t0 }
        } else if d1 > d0 {
            t0
        } else {
            t1
        }
    }

    /// Scale the control points about the origin: `scale` (0x2d3510). O(n) in the control points.
    ///
    /// The original applies a `D3U_trans2` with the identity rotation and the scale `factor`
    /// (`D3U_trans2::apply`, 0xb5e6d0). Thus each point is `(1 x + 0 y, -0 x + 1 y) * factor + (0, 0)`, and the bits
    /// are those of that sequence (for example, a coordinate −0 becomes +0).
    pub fn scale(&mut self, factor: f64) {
        let t = Trans2 {
            scale: factor,
            ..Trans2::IDENTITY
        };
        for p in &mut self.points {
            *p = t.apply(*p);
        }
    }

    /// Transform the control points with a matrix of the C interface: `transform(double const (*)[3])` (0x2d3590).
    /// O(n) in the control points.
    ///
    /// The original makes a `D3U_trans2` with the constructor 0xb5d500, which normalises `(c, s)` with the tolerance
    /// 1e-16, and applies it to each point.
    pub fn transform(&mut self, m: &Transform2) {
        let t = trans2_from_matrix(m);
        for p in &mut self.points {
            *p = t.apply(*p);
        }
    }
}

/// The transform of the constructor `D3U_trans2(D3U_resolution const&, double const (*)[3], null, null, null)`
/// (0xb5d500).
///
/// It reads `c` and `s` from row 0 and the translation from `[0][2]` and `[1][2]`. If the length of `(c, s)` is more
/// than 1e-16 and differs from 1 by more than 1e-16, it divides `(c, s)` by the length. The two offsets are zero and the
/// scale is 1. `D3U_trans2::set_transform` (0xb5d800) is different: it uses the tolerance 1e-10.
fn trans2_from_matrix(m: &Transform2) -> Trans2 {
    let (mut c, mut s) = (m.0[0][0], m.0[0][1]);
    let length = maths::sqrt(c * c + s * s);
    if length > 1.0e-16 && (length - 1.0).abs() > 1.0e-16 {
        c /= length;
        s /= length;
    }
    Trans2 {
        offset_1: 0.0,
        offset_2: 0.0,
        scale: 1.0,
        c,
        s,
        translation: Vec2::new(m.0[0][2], m.0[1][2]),
    }
}

/// The static function `nr(DCM2_cc_curve const*, D3U_vec2 const&, double, D3U_vec2*, double*)` (0x2d2ec0): a Newton
/// iteration from the parameter `t` to the curve point that is nearest to `p`.
///
/// Each step adds `|p - q| cos(a) / |q'|` to the parameter, with `q` the curve point and `a` the angle between `p - q`
/// and the tangent `q'`. The parameter stays in `[0, 1]`. The iteration stops after 40 steps, or if the point is in the
/// linear resolution, or if the tangent is shorter than the linear resolution, or if the angle is normal in the angular
/// resolution. At a step out of the curve near an end, the result is that end. The result is the last point and the
/// parameter. After the last step the parameter is the next one, not the parameter of the point.
fn nr(curve: &CcCurve, p: Vec2, start: f64) -> (Vec2, f64) {
    let mut t = start;
    let mut count = 40;
    loop {
        let (_, point, tangent, _, _) = curve.qc_bezier().evaluator(t);
        let dist = (p - point).length();
        if curve.resabs > dist {
            return (point, t);
        }
        let tangent_length = tangent.length();
        if curve.resabs > tangent_length {
            return (point, t);
        }
        let along = tangent.normalised();
        let to_p = (p - point).normalised();
        let cos = to_p.dot(along);
        let resnor = curve.resnor;
        if resnor > cos.abs() {
            return (point, t);
        }
        let step = dist * cos / tangent_length;
        if 0.0 > step {
            if resnor > t.abs() {
                return (curve.qc_bezier().evaluator(0.0).1, 0.0);
            }
        } else if resnor > (t - 1.0).abs() {
            return (curve.qc_bezier().evaluator(1.0).1, 1.0);
        }
        let next = step + t;
        count -= 1;
        t = if 0.0 > next { 0.0 } else { minsd(1.0, next) };
        if count == 0 {
            return (point, t);
        }
    }
}

/// Return true if the three points are one point in the tolerance `tol`: `DCM2_collapsed_to_point` (0x8e9500). Each
/// of |b − a|, |c − b|, and |a − c|, in this order, must be less than `tol` (`comisd tol, length` with `ja`, `jbe`, and
/// `setnbe`: each is `tol > length`, thus a NaN length gives `false`). O(1).
pub(crate) fn collapsed_to_point(a: Vec2, b: Vec2, c: Vec2, tol: f64) -> bool {
    tol > (b - a).length() && tol > (c - b).length() && tol > (a - c).length()
}

/// Return true if `b` is on the line of `a` and `c` in the tolerances: `DCM2_colinear_points` (0x8e95b0).
///
/// The points are colinear if the distance of `b` from the line `a c` is less than `tol`. Else they are colinear if
/// the directions `a b` and `b c` have a scalar product more than `resnor` and a cross product less than `resnor`.
pub(crate) fn colinear_points(a: Vec2, b: Vec2, c: Vec2, tol: f64, resnor: f64) -> bool {
    let line = (c - a).normalised();
    if tol > (b - a).cross(line).abs() {
        return true;
    }
    let d1 = (b - a).normalised();
    let d2 = (c - b).normalised();
    if jbe(d1.dot(d2), resnor) {
        return false;
    }
    resnor > d1.cross(d2).abs()
}

/// The static function `ellipse_delta(D3U_vec2 const&, D3U_vec2 const&, D3U_vec2 const&, double, double)`
/// (0x8e9400): the error of the point `p` for the ellipse with the centre `c`, the primary axis `dir`, and the
/// semi-axes `a` and `b`.
///
/// The value is `|(|p - f2| + |p - f1|) - 2a|`, with the foci `f1` and `f2` at `c ± sqrt(1 - b²/a²) a dir`.
fn ellipse_delta(p: Vec2, c: Vec2, dir: Vec2, a: f64, b: f64) -> f64 {
    let ratio = b * b / (a * a);
    let offset = dir * (maths::sqrt(1.0 - ratio) * a);
    let f1 = c + offset;
    let f2 = c - offset;
    let d1 = (p - f1).length();
    let d2 = (p - f2).length();
    (d2 + d1 - (a + a)).abs()
}

/// The axes of an ellipse or a hyperbola: the outputs of `DCM2_qc_base::get_ellipse` and `get_hyperbola`.
#[derive(Clone, Copy, Debug)]
struct Axes {
    /// The centre
    centre: Vec2,
    /// The semi-axis along the direction
    major: f64,
    /// The other semi-axis
    minor: f64,
    /// The eccentricity
    eccentricity: f64,
    /// The vertex on the axis
    vertex: Vec2,
    /// The focus that is near to the vertex
    focus: Vec2,
}

/// The temporary evaluator of a conic: `DCM2_qc_bezier` with its base `DCM2_qc_base` (168 bytes).
///
/// The base `DCM2_qc_base` holds the curve pointer, the frame of the implicit equation, and its six coefficients.
/// `implicitize` writes them. In the frame, the point `X = (p - origin) / scale` of the conic obeys
/// `A X² + 2 B X Y + C Y² + 2 D X + 2 E Y + F = 0`.
#[derive(Clone, Debug)]
pub struct QcBezier<'a> {
    /// The curve that gives the accuracies (+0)
    curve: &'a CcCurve,
    /// The scale of the frame (+8). The constructor sets 1.
    scale: f64,
    /// The origin of the frame (+16). The constructor sets zero.
    origin: Vec2,
    /// The coefficients A, B, C, D, E, and F of the implicit equation (+32 to +72)
    coeffs: [f64; 6],
    /// The flag that `implicitize` sets (byte +80)
    implicit: bool,
    /// The three control points (+88, +104, +120)
    points: [Vec2; 3],
    /// The value rho (+136)
    rho: f64,
}

impl<'a> QcBezier<'a> {
    /// Make the evaluator: the constructor `DCM2_qc_bezier(D3U_vec2 const*, double, DCM2_cc_curve const*)` (0x8ea780),
    /// which calls the base constructor `DCM2_qc_base(DCM2_cc_curve const*)` (0x8e9a20).
    ///
    /// # Panics
    ///
    /// If `points` has less than three points.
    #[must_use]
    pub fn new(points: &[Vec2], rho: f64, curve: &'a CcCurve) -> Self {
        Self {
            curve,
            scale: 1.0,
            origin: Vec2::ZERO,
            coeffs: [0.0; 6],
            implicit: false,
            points: [points[0], points[1], points[2]],
            rho,
        }
    }

    /// The machine accuracy of the curve: `DCM2_qc_base::machine_accuracy` (0x8e9a60).
    #[must_use]
    pub fn machine_accuracy(&self) -> f64 {
        self.curve.machine_accuracy
    }

    /// The linear resolution of the curve: `DCM2_qc_base::resabs` (0x8e9a70).
    #[must_use]
    pub fn resabs(&self) -> f64 {
        self.curve.resabs
    }

    /// The angular resolution of the curve: `DCM2_qc_base::resnor` (0x8e9a80).
    #[must_use]
    pub fn resnor(&self) -> f64 {
        self.curve.resnor
    }

    /// The middle point of the two end points, `0.5 (P0 + P2)`.
    fn chord_middle(&self) -> Vec2 {
        (self.points[0] + self.points[2]) * 0.5
    }

    /// The shoulder point `rho P1 + (1 - rho) M`, with `M` the middle point of the chord.
    fn shoulder(&self) -> Vec2 {
        self.points[1] * self.rho + self.chord_middle() * (1.0 - self.rho)
    }

    /// Evaluate at `t`: `evaluator` (0x8ec800). `evaluate` (0x8ee340) is a thunk to it.
    ///
    /// The result is the status, the point, and the first, second, and third derivatives. The status is true if rho is
    /// in `[m, 1 - m]`, with `m` the machine accuracy. A NaN rho also gives true, because the second test is a `jbe`.
    /// Else the status is false and the four vectors are zero.
    #[must_use]
    pub fn evaluator(&self, t: f64) -> (bool, Vec2, Vec2, Vec2, Vec2) {
        let rho = self.rho;
        let ma = self.machine_accuracy();
        if ma > rho || !jbe(ma, 1.0 - rho) {
            return (false, Vec2::ZERO, Vec2::ZERO, Vec2::ZERO, Vec2::ZERO);
        }
        let [p0, p1, p2] = self.points;
        let w = rho / (1.0 - rho);
        let s = 1.0 - t;
        let t2 = t * t;
        let w2 = w + w;
        let b1 = t * w2 * s;
        let b0 = s * s;
        // The numerator of the point and its first and second derivatives.
        let num = p0 * b0 + p1 * b1 + p2 * t2;
        let num1 = (p0 * (t - 1.0) + p1 * (w * (1.0 - (t + t))) + p2 * t) * 2.0;
        let num2 = (p0 - p1 * w2 + p2) * 2.0;
        // The denominator, its powers, and its first and second derivatives (the second is constant).
        let den = b1 + b0 + t2;
        let den2 = den * den;
        let den3 = den2 * den;
        let dd1 = (2.0 - w2) * ((t + t) - 1.0);
        let dd2 = (1.0 - w) * 4.0;

        let point = div(num, den);
        let first = div(num1, den) - num * (dd1 / den2);

        let a = div(num2, den);
        let b = div(num1 * dd1, den2);
        let c = div(num, den2) * dd2;
        let d = div(num, den3) * dd1 * dd1;
        let second = a - b * 2.0 - c + d * 2.0;

        let dd1_2 = dd1 * dd1;
        let e = div(-num2 * dd1, den2);
        let f = div(num1 * (dd1_2 + dd1_2), den3);
        let g = div(num1 * dd2 + num2 * dd1, den2) - f;
        let h = div(num * 2.0 * dd1 * dd2, den3);
        let k = div(num1 * dd2, den2) - h;
        let l = div(num * 3.0 * dd1 * dd1_2, den2 * den2);
        let m = div(num1 * dd1_2 + num * 2.0 * dd1 * dd2, den3) - l;
        let third = e - g * 2.0 - k + m * 2.0;

        (true, point, first, second, third)
    }

    /// The type of the conic for rho, with the machine accuracy as the tolerance: `type()` (0x8eacd0). Refer to
    /// [`Self::type_with`].
    #[must_use]
    pub fn type_(&self) -> u32 {
        self.type_with(self.machine_accuracy())
    }

    /// The type of the conic for rho, with the tolerance `tol`: `type(double)` (0x8ead40).
    ///
    /// The values: 0 for rho less than `tol` (a degenerate ellipse), 2 for an ellipse, 6 for rho 0.5 in the tolerance
    /// (a parabola), 3 for a hyperbola, and 5 for rho more than `1 - tol` (a degenerate hyperbola).
    #[must_use]
    pub fn type_with(&self, tol: f64) -> u32 {
        let rho = self.rho;
        if jb(0.5 - tol, rho) {
            if jb(rho, tol + 0.5) {
                6
            } else {
                2 * u32::from(rho > 1.0 - tol) + 3
            }
        } else {
            2 * u32::from(jbe(tol, rho))
        }
    }

    /// Return true if the two legs of the control polygon have the same length in the tolerance `tol`, and each leg is
    /// not shorter than `tol`: `symmetric(double)` (0x8eb060).
    #[must_use]
    pub fn symmetric(&self, tol: f64) -> bool {
        let [p0, p1, p2] = self.points;
        let l1 = (p1 - p0).length();
        let l2 = (p2 - p1).length();
        jbe(tol, l1) && jbe(tol, l2) && tol > (l1 - l2).abs()
    }

    /// Return the centre of an ellipse or a hyperbola: `centre(D3U_vec2&)` (0x8eb0f0).
    ///
    /// The centre is on the line from the middle point `M` of the chord to `P1`. There is no centre (`None`) for rho
    /// 0.5 in the machine accuracy.
    #[must_use]
    pub fn centre(&self) -> Option<Vec2> {
        let ma = self.machine_accuracy();
        let rho = self.rho;
        let [p0, p1, p2] = self.points;
        let middle = div(p0 + p2, 2.0);
        if jb(0.5 - ma, rho) {
            if jb(rho, ma + 0.5) {
                return None;
            }
            let factor = rho * rho / (rho + rho - 1.0);
            Some(middle + (p1 - middle) * factor)
        } else {
            let factor = (1.0 - rho) * (1.0 - rho) / (1.0 - (rho + rho));
            Some(p1 + (middle - p1) * factor)
        }
    }

    /// The type of a conic that can be degenerate: `degenerate_type()` (0x8eada0).
    ///
    /// The values: 0 for three points in the linear resolution, 1 for equal end points, 2 for colinear control points,
    /// 3 for a parabola, or a degenerate hyperbola, or a shoulder point near `P1`, 4 for a degenerate ellipse, 5 for a
    /// conic that is not degenerate.
    #[must_use]
    pub fn degenerate_type(&self) -> u32 {
        let [p0, p1, p2] = self.points;
        let l01 = (p0 - p1).length();
        let l12 = (p1 - p2).length();
        let l02 = (p0 - p2).length();
        let res = self.resabs();
        if res > l01 && res > l12 && res > l02 {
            return 0;
        }
        let middle = self.chord_middle();
        if res > l02 {
            return 1;
        }
        let chord = (p2 - p0).normalised();
        if res > (p1 - p0).cross(chord).abs() {
            return 2;
        }
        let shoulder = self.points[1] * self.rho + middle * (1.0 - self.rho);
        let lift = (p1 - shoulder).length();
        let ma = self.machine_accuracy();
        let rho = self.rho;
        if jb(0.5 - ma, rho) && !jb(rho, 0.5 + ma) && rho > 1.0 - ma {
            return 3;
        }
        if res > lift {
            return 3;
        }
        let height = (shoulder - middle).length();
        let ma = self.machine_accuracy();
        if !jb(0.5 - ma, rho) && ma > rho {
            return 4;
        }
        4 + u32::from(jbe(res, height))
    }

    /// The type of an ellipse with symmetric legs: `ellipse_type(double)` (0x8eb2c0).
    ///
    /// The values: 0 for a conic that is not an ellipse or that has no centre, 1 for legs that are not symmetric in
    /// `tol` or for end points at different distances from the centre, 3 for rho less than the machine accuracy, 4 if
    /// the shoulder point is at the distance of the end points from the centre, else 2 or 3 if the end points are
    /// nearer or farther than the shoulder point.
    #[must_use]
    pub fn ellipse_type(&self, tol: f64) -> u32 {
        let ma = self.machine_accuracy();
        let rho = self.rho;
        if jb(0.5 - ma, rho) {
            return 0;
        }
        let [p0, p1, p2] = self.points;
        let l1 = (p1 - p0).length();
        let l2 = (p2 - p1).length();
        if tol > l1 || tol > l2 || jbe(tol, (l1 - l2).abs()) {
            return 1;
        }
        if ma > rho {
            return 3;
        }
        let shoulder = self.chord_middle() * (1.0 - rho) + p1 * rho;
        let Some(centre) = self.centre() else {
            return 0;
        };
        let r0 = (p0 - centre).length();
        let r2 = (p2 - centre).length();
        if !jb((r0 - r2).abs(), tol) {
            return 1;
        }
        let rs = (shoulder - centre).length();
        if !jbe(tol, (r0 - rs).abs()) && tol > (rs - r2).abs() {
            return 4;
        }
        2 + u32::from(r0 - tol > rs)
    }

    /// Return the primary direction of a conic with symmetric legs, if the control points give it directly:
    /// `simple_direction(D3U_vec2&)` (0x8eb550). The original writes the direction only if it returns true.
    #[must_use]
    pub fn simple_direction(&self) -> Option<Vec2> {
        let [p0, p1, p2] = self.points;
        let middle = self.chord_middle();
        let ma = self.machine_accuracy();
        let rho = self.rho;
        let kind = if jb(0.5 - ma, rho) {
            if jb(rho, ma + 0.5) {
                return Some((middle - p1).normalised());
            }
            2 * u32::from(rho > 1.0 - ma) + 3
        } else {
            2 * u32::from(jbe(ma, rho))
        };
        let res = self.resabs();
        let l1 = (p1 - p0).length();
        let l2 = (p2 - p1).length();
        if res > l1 || res > l2 || jbe(res, (l1 - l2).abs()) {
            return None;
        }
        match kind {
            3 | 5 => Some((middle - p1).normalised()),
            1 => None,
            _ => match self.ellipse_type(res) {
                3 => Some((p2 - p0).normalised()),
                2 | 4 => Some((middle - p1).normalised()),
                _ => None,
            },
        }
    }

    /// Write the implicit equation of the conic in a local frame: `implicitize()` (0x8ea810).
    ///
    /// The origin of the frame is `P0`, and the scale is the longest side of the control triangle (`maxsd` in the
    /// sequence of the original). The equation has the coefficients of [`QcBezier`]. The code keeps the sequence of
    /// the packed operations of the original, one lane at a time.
    pub fn implicitize(&mut self) {
        let [p0, p1, p2] = self.points;
        let l01 = (p1 - p0).length();
        let l12 = (p2 - p1).length();
        let l20 = (p0 - p2).length();
        self.origin = p0;
        self.scale = maxsd(l01, maxsd(l12, l20));
        let q0 = Vec2::ZERO;
        let q1 = div(p1 - self.origin, self.scale);
        let q2 = div(p2 - self.origin, self.scale);

        let a = q2.y - q0.y;
        let d21 = q2 - q1;
        let d20 = q2 - q0;
        let d01 = q0 - q1;
        let r = self.rho - 0.5;
        let r2 = r * r;
        let aa = a * a;
        let ax = a * d20.x;
        let ay = a * d20.y;
        let s1 = d01.y * d21.y;
        let s2 = d01.y * d21.x + d21.y * d01.x;
        let s3 = d21.x * d01.x;
        let xx = d20.x * d20.x;
        let coeff_a = 0.25 * aa + s1 + (4.0 * s1 - aa) * r + (ay + 4.0 * s1) * r2;
        let coeff_b = (-0.5 * s2 - 0.25 * ax) + (ax - 2.0 * s2) * r - (ax + 2.0 * s2) * r2;
        let coeff_c = 0.25 * xx + s3 + (4.0 * s3 - xx) * r + (4.0 * s3 + xx) * r2;

        let k1 = q2.x * q1.y - q2.y * q1.x;
        let k2 = q1.y * q0.x - q1.x * q0.y;
        let k3 = q2.x * q0.y - q2.y * q0.x;
        let w = Vec2::new(k2 * d21.x + k1 * d01.x, k2 * d21.y + k1 * d01.y);
        let w2 = w + w;
        let kd = Vec2::new(k3 * d20.x, k3 * d20.y);
        let x = (q0.y - q1.y) * k1 + (q2.y - q1.y) * k2;
        let x = x + x - a * k3;
        let coeff_d = (x * r + (0.5 * w.y + 0.25 * kd.y)) + (kd.y + w2.y) * r2;
        let coeff_e = ((kd.x - w2.x) * r + (-0.5 * w.x - 0.25 * kd.x)) - (kd.x + w2.x) * r2;
        let kk = k2 * k1;
        let k33 = k3 * k3;
        let coeff_f = 0.25 * k33 + kk + (4.0 * kk - k33) * r + (4.0 * kk + k33) * r2;

        self.coeffs = [coeff_a, coeff_b, coeff_c, coeff_d, coeff_e, coeff_f];
        self.implicit = true;
    }

    /// The primary direction from the implicit equation: `DCM2_qc_base::direction(double, D3U_vec2&)` (0x8e9a90).
    ///
    /// The direction makes the angle `atan(2B / (A - C)) / 2` with the x axis. If `A - C` and `B` are both in `tol`,
    /// the result is the status false and (1, 0) if `|A|` is in `tol`, else the status true and `dir` without a change.
    #[must_use]
    pub fn base_direction(&self, tol: f64, dir: Vec2) -> (bool, Vec2) {
        let [a, b, c, ..] = self.coeffs;
        let diff = a - c;
        let b2 = b + b;
        if jbe(tol, diff.abs()) {
            let (sin, cos) = maths::sincos(maths::atan(b2 / diff) * 0.5);
            return (true, Vec2::new(cos, sin));
        }
        if jbe(tol, b2.abs()) {
            return (true, Vec2::new(HALF_SQRT_2, HALF_SQRT_2));
        }
        if jbe(a.abs(), tol) {
            return (false, Vec2::new(1.0, 0.0));
        }
        (true, dir)
    }

    /// The two values of the quadratic form for the axis `u`: `alpha` along `u` and `beta` along the normal.
    fn axis_forms(&self, u: Vec2) -> (f64, f64) {
        let [a, b, c, ..] = self.coeffs;
        let b2 = b + b;
        let (ux, nv) = (u.x, -u.y);
        let alpha = ux * a * ux - b2 * ux * nv + c * nv * nv;
        let beta = a * nv * nv + b2 * nv * ux + c * ux * ux;
        (alpha, beta)
    }

    /// Move a point of the local frame to the frame of the curve: `scale p + origin`.
    fn to_curve(&self, p: Vec2) -> Vec2 {
        p * self.scale + self.origin
    }

    /// Return the axes of an ellipse with the primary axis `u`: `DCM2_qc_base::get_ellipse` (0x8e9ba0).
    ///
    /// The original writes the centre before the last tests, and the other outputs only if it returns true. The
    /// callers do not use the centre after a false status, thus this function returns `None` for it.
    fn get_ellipse(&self, u: Vec2) -> Option<Axes> {
        let [_, _, _, d, e, f] = self.coeffs;
        let (ux, uy, nv) = (u.x, u.y, -u.y);
        let (alpha, beta) = self.axis_forms(u);
        let ma = self.machine_accuracy();
        if ma > alpha.abs() || ma > beta.abs() {
            return None;
        }
        let g = d * ux - e * nv;
        let p = -g / alpha;
        let h = d * nv + e * ux;
        let q = -h / beta;
        let xq = ux * q;
        let yq = nv * q;
        let centre = Vec2::new(ux * p + nv * q, uy * p + ux * q);
        let k = g * g / alpha - f + h * h / beta;
        let kx = k / alpha;
        if ma > kx {
            return None;
        }
        let ky = k / beta;
        if ma > ky {
            return None;
        }
        let (major, minor, eccentricity) = if jbe(alpha, beta) {
            (maths::sqrt(kx), maths::sqrt(ky), maths::sqrt(1.0 - alpha / beta))
        } else {
            (maths::sqrt(ky), maths::sqrt(kx), maths::sqrt(1.0 - beta / alpha))
        };
        let m = p - major;
        let vertex = Vec2::new(m * ux + yq, uy * m + xq);
        let n = p - major * eccentricity;
        let focus = Vec2::new(ux * n + yq, uy * n + xq);
        Some(Axes {
            centre: self.to_curve(centre),
            major: major * self.scale,
            minor: minor * self.scale,
            eccentricity,
            vertex: self.to_curve(vertex),
            focus: self.to_curve(focus),
        })
    }

    /// Return the axes of a hyperbola with the primary axis `u`: `DCM2_qc_base::get_hyperbola` (0x8ea1f0).
    ///
    /// As in [`Self::get_ellipse`], the function returns `None` for a false status.
    fn get_hyperbola(&self, u: Vec2) -> Option<Axes> {
        let [_, _, _, d, e, f] = self.coeffs;
        let ma = self.machine_accuracy();
        let (ux, uy, nv) = (u.x, u.y, -u.y);
        let (alpha, beta) = self.axis_forms(u);
        if ma > alpha.abs() || ma > beta.abs() {
            return None;
        }
        let g = d * ux - e * nv;
        let h = d * nv + e * ux;
        let q = -h / beta;
        let xq = ux * q;
        let yq = nv * q;
        let p = -g / alpha;
        let centre = Vec2::new(ux * p + nv * q, uy * p + ux * q);
        let ab = alpha * beta;
        if ab >= -ma {
            return None;
        }
        let k = f * ab - h * h * alpha - g * g * beta;
        if ma > k.abs() {
            return None;
        }
        let s1 = -k / (alpha * ab);
        if 0.0 > s1 {
            return None;
        }
        let s2 = k / (ab * beta);
        if 0.0 > s2 {
            return None;
        }
        let major = maths::sqrt(s1);
        let minor = maths::sqrt(s2);
        let eccentricity = maths::sqrt(1.0 - alpha / beta);
        let m = major + p;
        let vertex = Vec2::new(m * ux + yq, uy * m + xq);
        let n = major * eccentricity + p;
        let focus = Vec2::new(ux * n + yq, uy * n + xq);
        Some(Axes {
            centre: self.to_curve(centre),
            major: major * self.scale,
            minor: minor * self.scale,
            eccentricity,
            vertex: self.to_curve(vertex),
            focus: self.to_curve(focus),
        })
    }

    /// Return the primary direction of the conic: `direction(D3U_vec2&)` (0x8eb850).
    ///
    /// The direction starts as (1, 0). A false status can come with that value or with the value of
    /// [`Self::base_direction`]. For colinear control points of a hyperbola, the function calls itself on a conic
    /// with the middle point moved by two linear resolutions.
    pub fn direction(&mut self) -> (bool, Vec2) {
        let unit_x = Vec2::new(1.0, 0.0);
        let [p0, p1, p2] = self.points;
        let l01 = (p0 - p1).length();
        let l12 = (p1 - p2).length();
        let l02 = (p0 - p2).length();
        let res = self.resabs();
        if res > l01 && res > l12 && res > l02 {
            return (false, unit_x);
        }
        let middle = self.chord_middle();
        if res > l02 {
            let lift = middle - p1;
            if res > lift.length() {
                return (false, unit_x);
            }
            return (true, lift.normalised());
        }
        let ma = self.machine_accuracy();
        let rho = self.rho;
        let kind = if jb(0.5 - ma, rho) {
            if jb(rho, ma + 0.5) {
                6
            } else if jbe(rho, 1.0 - ma) {
                3
            } else {
                let a = (p2 - p1).normalised();
                let b = (p0 - p1).normalised();
                return (true, (b + a).normalised());
            }
        } else if jbe(ma, rho) {
            2
        } else {
            let chord = (p2 - p0).normalised();
            let normal = perp(chord);
            let foot = p1 - normal * (p1 - p0).dot(normal);
            if res > (foot - middle).length() {
                return (true, chord);
            }
            return (true, (middle - foot).normalised());
        };

        let resnor = self.resnor();
        if colinear_points(p0, p1, p2, res, resnor) {
            return self.colinear_direction(kind, middle, resnor);
        }
        if let Some(dir) = self.simple_direction() {
            return (true, dir);
        }
        if !self.implicit {
            self.implicitize();
        }
        let tol_rho = maxsd(rho * rho * 4.0, (1.0 - rho) * (1.0 - rho)) * res * res;
        let tol = maxsd(self.machine_accuracy(), tol_rho);
        let start = (middle - p1).normalised();
        let (ok, mut dir) = self.base_direction(tol, start);
        if !ok {
            return (false, dir);
        }
        match kind {
            3 => {
                let a = (middle - p1).normalised();
                let b = (p2 - p1).normalised();
                let c = (p0 - p1).normalised();
                let d = (c + b).normalised();
                let reference = (a + d).normalised();
                dir = align(dir, reference);
            }
            6 => {
                let reference = (middle - p1).normalised();
                dir = align(dir, reference);
            }
            _ => {
                match self.get_ellipse(dir) {
                    Some(axes) => {
                        if res > (axes.major - axes.minor).abs() {
                            return (true, start);
                        }
                        let other = ellipse_delta(p0, axes.centre, perp(dir), axes.major, axes.minor);
                        if ellipse_delta(p0, axes.centre, dir, axes.major, axes.minor) > other {
                            dir = perp(dir);
                        }
                    }
                    None => {
                        let chord = (p2 - p0).normalised();
                        if dir.cross(chord).abs() > perp(dir).cross(chord).abs() {
                            dir = perp(dir);
                        }
                    }
                }
                let chord = (p2 - p0).normalised();
                let normal = perp(chord);
                let s = (p1 - p0).dot(normal);
                let foot = p1 - normal * s;
                let sign = if 0.0 < s { -1.0 } else { 1.0 };
                let side = normal * sign;
                let mut axis = chord;
                if (middle - foot).length() > res {
                    axis = (middle - foot).normalised();
                }
                let mut reference = side;
                if dir.cross(side).abs() > dir.cross(axis).abs() {
                    reference = axis;
                }
                if 0.0 > dir.dot(reference) {
                    dir = -dir;
                }
            }
        }
        (true, dir)
    }

    /// The part of [`Self::direction`] for colinear control points.
    fn colinear_direction(&self, kind: u32, middle: Vec2, resnor: f64) -> (bool, Vec2) {
        let unit_x = Vec2::new(1.0, 0.0);
        let [p0, p1, p2] = self.points;
        let res = self.resabs();
        let chord = (p2 - p0).normalised();
        let normal = perp(chord);
        let foot = p1 - normal * (p1 - p0).dot(normal);
        if self.curve.circular {
            return (true, normal);
        }
        if kind == 2 || kind == 6 {
            if jbe(res, (foot - middle).length()) {
                return (true, (middle - foot).normalised());
            }
            if kind == 6 {
                return (false, unit_x);
            }
            return (true, chord);
        }
        let span = (p2 - p0).length();
        let height = (foot - middle).length();
        if res > height {
            return (true, normal);
        }
        if jbe(0.5 * span, height) {
            return (true, (middle - foot).normalised());
        }
        let apex = foot + normal * (res + res);
        if colinear_points(p0, apex, p2, res, resnor) {
            return (false, unit_x);
        }
        let mut inner = QcBezier::new(&[p0, apex, p2], self.rho, self.curve);
        let (ok, dir) = inner.direction();
        if !ok {
            return (false, unit_x);
        }
        let along = dir.cross(chord);
        if jbe(dir.cross(normal).abs(), along.abs()) {
            (true, normal)
        } else {
            (true, (middle - foot).normalised())
        }
    }

    /// Return true if the conic information `p`, `q`, `e` agrees with the curve: `consistent_info` (0x8ed130).
    ///
    /// For a circle (`circular`, or `sqrt(2 resnor) > e`), `q` is the centre: the curve points at five parameters must
    /// be at the distance `|q - p|` from `q`, with a tangent normal to the radius. Else `q` is the focus of the conic
    /// with the eccentricity `e` and the axis `u`, and the curve points must agree with the focus and the directrix.
    #[must_use]
    pub fn consistent_info(&self, u: Vec2, p: Vec2, q: Vec2, e: f64) -> bool {
        let resabs = self.resabs();
        let resnor = self.resnor();
        let circular = self.curve.circular;
        let [p0, _, p2] = self.points;
        if circular || !jbe(maths::sqrt(resnor + resnor), e) {
            let d = (q - p).normalised();
            if !jbe(d.cross(u).abs(), resnor) {
                return false;
            }
            let l0 = (p - p0).length();
            let l2 = (p2 - p).length();
            if (l0 - l2).abs() > resabs {
                return false;
            }
            let radius = (q - p).length();
            for t in CHECK_PARAMETERS {
                let (_, point, tangent, _, _) = self.evaluator(t);
                let tangent = tangent.normalised();
                if ((point - q).length() - radius).abs() > resabs {
                    return false;
                }
                if (point - q).dot(tangent).abs() > resabs {
                    return false;
                }
            }
            return true;
        }
        let dist = (p - q).length();
        if resnor > (1.0 - e).abs() && resabs > dist {
            return true;
        }
        if dist > resabs && 0.0 > u.dot((q - p).normalised()) {
            return circular;
        }
        let d = (p - q).length();
        let base = p - u * (d / e);
        let normal = perp(u);
        let h = (q - base).length();
        if resabs > h {
            return true;
        }
        let m2h = h * -2.0;
        let one_e2 = 1.0 - e * e;
        let ma = self.machine_accuracy();
        for t in CHECK_PARAMETERS {
            let (_, point, tangent, _, _) = self.evaluator(t);
            let tangent = tangent.normalised();
            if 10.0 * resnor > u.cross(tangent).abs() {
                continue;
            }
            let back = perp(normal);
            let s = (point - base).dot(back);
            let foot = point - back * s;
            let g = (foot - base).length();
            let target = if ma > one_e2.abs() {
                foot + u * (-(g * g + h * h) / m2h)
            } else {
                let e2 = e * e;
                let mut disc = (h * e2 * h - g * ((1.0 - e2) * g)) * 4.0;
                if 0.0 > disc {
                    disc = 0.0;
                }
                let root = maths::sqrt(disc);
                let c1 = foot + u * ((root - m2h) / (one_e2 + one_e2));
                let c2 = foot + u * ((-m2h - root) / (one_e2 + one_e2));
                if (c2 - point).length() > (c1 - point).length() {
                    c1
                } else {
                    c2
                }
            };
            if (target - point).length() > resabs {
                return circular;
            }
        }
        true
    }

    /// Return the conic information for the axis `u`: `conic_information` (0x8ed920). Refer to
    /// [`CcCurve::conic_information`] for the inputs and the outputs.
    pub fn conic_information(
        &mut self,
        u: Vec2,
        vertex: Vec2,
        focus: Vec2,
        eccentricity: f64,
    ) -> (u32, Vec2, Vec2, f64) {
        let [p0, p1, p2] = self.points;
        let circular = self.curve.circular;
        match self.degenerate_type() {
            0 => return (0, p1, p1, 1.0),
            1 => {
                let v = self.shoulder();
                return (INFO_FULL, v, v, if circular { 0.0 } else { 1.0 });
            }
            2 => {
                return if circular {
                    (INFO_CIRCULAR_LINE, p1, p1, 0.0)
                } else {
                    (0, p1, p1, 1.0)
                };
            }
            3 => return (INFO_FULL, p1, p1, 1.0),
            4 => {
                let end = if jbe(u.dot(p2 - p0), 0.0) { p2 } else { p0 };
                return (INFO_FULL, end, end, 1.0);
            }
            _ => {}
        }
        let unchanged = (0, vertex, focus, eccentricity);
        if circular {
            let (ok, point, ..) = self.evaluator(0.5);
            if !ok {
                return unchanged;
            }
            let Some(centre) = self.centre() else {
                return unchanged;
            };
            if !self.consistent_info(u, point, centre, 0.0) {
                return unchanged;
            }
            return (INFO_FULL, point, centre, 0.0);
        }
        let resnor = self.resnor();
        let rho = self.rho;
        let kind = if jb(0.5 - resnor, rho) {
            if jb(rho, 0.5 + resnor) {
                return self.parabola_information(u, vertex, focus);
            }
            2 * u32::from(rho > 1.0 - resnor) + 3
        } else {
            2 * u32::from(jbe(resnor, rho))
        };
        let Some(centre) = self.centre() else {
            return unchanged;
        };
        if !self.implicit {
            self.implicitize();
        }
        let (mut vertex, mut focus, mut eccentricity) = (vertex, focus, eccentricity);
        if kind == 3 || kind == 5 {
            if let Some(axes) = self.get_hyperbola(u) {
                (vertex, focus, eccentricity) = (axes.vertex, axes.focus, axes.eccentricity);
            } else {
                eccentricity = 1.0;
                vertex = self.shoulder();
                focus = vertex;
            }
        } else if kind % 2 == 0 {
            if let Some(axes) = self.get_ellipse(u) {
                (vertex, focus, eccentricity) = (axes.vertex, axes.focus, axes.eccentricity);
            } else {
                eccentricity = 1.0;
                vertex = if jbe(u.dot(p2 - p0), 0.0) { p2 } else { p0 };
                focus = vertex;
            }
            if maths::sqrt(resnor + resnor) > eccentricity {
                vertex = self.evaluator(0.5).1;
                focus = centre;
                eccentricity = 0.0;
            }
        }
        let status = if self.consistent_info(u, vertex, focus, eccentricity) {
            INFO_FULL
        } else {
            0
        };
        (status, vertex, focus, eccentricity)
    }

    /// The part of [`Self::conic_information`] for rho 0.5 in the angular resolution: the vertex and the focus of a
    /// parabola from the two end tangents.
    fn parabola_information(&self, u: Vec2, vertex: Vec2, focus: Vec2) -> (u32, Vec2, Vec2, f64) {
        let [p0, p1, p2] = self.points;
        let t0 = (p1 - p0).normalised();
        let t1 = (p2 - p1).normalised();
        // The reflections of `u` at the two end tangents: the directions from the ends to the focus.
        let r0 = t0 * u.dot(t0) - perp(t0) * u.cross(t0);
        let r1 = t1 * u.dot(t1) - perp(t1) * u.cross(t1);
        let det = r0.cross(r1);
        let focus = if jbe(self.resnor(), det.abs()) {
            let n = div(r1, det);
            p0 + r0 * (p2 - p0).cross(n)
        } else {
            if jbe(self.resabs(), (p2 - p0).cross(r0).abs()) {
                return (0, vertex, focus, 1.0);
            }
            (p0 + p2) * 0.5
        };
        let d0 = (p0 - focus).length();
        let base = p0 - u * d0;
        let h = (focus - base).cross(perp(u));
        let vertex = focus - u * (h.abs() * 0.5);
        (INFO_FULL, vertex, focus, 1.0)
    }
}

/// Turn `dir` by 90 degrees if it is nearer to the normal of `reference`, then reverse it if it points away from
/// `reference`. The direction keeps its value for a NaN in the tests.
fn align(dir: Vec2, reference: Vec2) -> Vec2 {
    let mut dir = dir;
    if dir.cross(reference).abs() > perp(dir).cross(reference).abs() {
        dir = perp(dir);
    }
    if 0.0 > dir.dot(reference) {
        dir = -dir;
    }
    dir
}

/// Return true if the two conics have the same form: `D3U_geom_utils::conics_equal` (0xb5c420). O(n) in the control
/// points.
///
/// The two Bezier flags must agree. For two Bezier forms, the two values of rho must agree in the angular resolution
/// (the second field of `res`). The control points must have the same count, and each pair must be nearer than 1e-16
/// (a NaN distance gives false).
#[must_use]
pub fn conics_equal(a: &CcCurve, b: &CcCurve, res: &Resolution) -> bool {
    if a.bezier {
        if !b.bezier || (a.rho - b.rho).abs() > res.angular {
            return false;
        }
    } else if b.bezier {
        return false;
    }
    a.points.len() == b.points.len()
        && a.points
            .iter()
            .zip(&b.points)
            .all(|(&p, &q)| 1.0e-16 > (p - q).length())
}

#[cfg(test)]
mod tests {
    use std::fmt::Write as _;

    use super::*;

    /// `DCM2_collapsed_to_point` (0x8e9500): the three distances must each be less than the tolerance, and a NaN
    /// distance gives `false` (each compare is `tol > length`).
    #[test]
    fn three_points_collapse_only_if_each_distance_is_less_than_the_tolerance() {
        let tol = 1.0e-8;
        let a = Vec2::new(1.0, 2.0);
        let near = Vec2::new(1.0 + 0.4e-8, 2.0);
        assert!(collapsed_to_point(a, near, a, tol));
        assert!(!collapsed_to_point(a, Vec2::new(1.0 + 2.0 * tol, 2.0), a, tol));
        assert!(!collapsed_to_point(a, a, Vec2::new(f64::NAN, 2.0), tol));
        // The three points of a circular conic in a line are colinear, and a turn of 90° is not.
        let (b, c) = (Vec2::new(2.0, 2.0), Vec2::new(3.0, 2.0));
        assert!(colinear_points(a, b, c, tol, 1.0e-10));
        assert!(!colinear_points(a, b, Vec2::new(2.0, 3.0), tol, 1.0e-10));
    }

    /// Make a Bezier curve with the accuracies of the measurements: 1e-14, 1e-8, and 1e-10.
    fn curve(points: [[f64; 2]; 3], rho: f64, circular: bool) -> CcCurve {
        let mut c = CcCurve::new();
        c.set_accuracies(1.0e-14, 1.0e-8, 1.0e-10);
        assert!(c.create_bezier(rho, &points.map(|[x, y]| Vec2::new(x, y))));
        c.set_circular(circular);
        c
    }

    /// The rho of a quarter circle: the weight `w = cos(45 degrees)` gives `rho = w / (1 + w)`.
    fn quarter_rho() -> f64 {
        let w = maths::sqrt(0.5);
        w / (1.0 + w)
    }

    /// Write the bits of the two coordinates of a vector.
    fn bits(out: &mut String, v: Vec2) {
        write!(out, " {:016x} {:016x}", v.x.to_bits(), v.y.to_bits()).unwrap();
    }

    /// Write the results of the probe for one curve, in the format of the C program of the measurement: the point and
    /// the derivatives at four parameters, the direction, the conic information, and the parameter of a point.
    fn report(out: &mut String, label: &str, c: &CcCurve, probe: Vec2) {
        writeln!(out, "== {label}").unwrap();
        for t in [0.0, 0.3, 0.5, 1.0] {
            let (ok, p, d1, d2, d3) = c.evaluate(t);
            write!(out, "p {t} {}", u8::from(ok)).unwrap();
            bits(out, p);
            bits(out, d1);
            write!(out, "\nq {t}").unwrap();
            bits(out, d2);
            bits(out, d3);
            out.push('\n');
        }
        let (ok, dir) = c.direction();
        write!(out, "d {}", u8::from(ok)).unwrap();
        bits(out, dir);
        let (status, vertex, focus, e) = c.conic_information(dir, Vec2::new(7.0, 7.0), Vec2::new(8.0, 8.0), 9.0);
        write!(out, "\ni {status:x}").unwrap();
        bits(out, vertex);
        bits(out, focus);
        writeln!(out, " {:016x}", e.to_bits()).unwrap();
        writeln!(out, "t {:016x}", c.parameter(probe).to_bits()).unwrap();
    }

    /// Return true if the two words are equal, or if they are the bits of two NaN values. A NaN result can have a
    /// different sign: the compiler can swap the operands of a commutative operation, and on x86 the sign of the
    /// result comes from the first operand when the two are NaN.
    fn same_word(got: &str, want: &str) -> bool {
        let nan = |w: &str| u64::from_str_radix(w, 16).is_ok_and(|b| w.len() == 16 && f64::from_bits(b).is_nan());
        got == want || (nan(got) && nan(want))
    }

    /// A case of the measurement: the label, the control points, rho, the circular flag, and the point for
    /// `parameter`.
    type Case = (&'static str, [[f64; 2]; 3], f64, bool, [f64; 2]);

    /// The report of all the cases of the measurement.
    fn full_report() -> String {
        let mut out = String::new();
        let rq = quarter_rho();
        let skew = [[0.0, 0.0], [1.0, 2.0], [3.0, 0.5]];
        let cases: [Case; 22] = [
            (
                "ellipse_quarter",
                [[2.0, 0.0], [2.0, 1.0], [0.0, 1.0]],
                rq,
                false,
                [1.5, 0.9],
            ),
            (
                "circle_quarter",
                [[1.0, 0.0], [1.0, 1.0], [0.0, 1.0]],
                rq,
                true,
                [0.8, 0.8],
            ),
            ("parabola", [[0.0, 0.0], [1.0, 1.0], [2.0, 0.0]], 0.5, false, [0.6, 0.7]),
            (
                "hyperbola",
                [[0.0, 0.0], [1.0, 2.0], [3.0, 0.5]],
                0.7,
                false,
                [1.2, 1.1],
            ),
            (
                "ellipse_general",
                [[0.3, -0.2], [1.7, 2.1], [3.1, 0.4]],
                0.3,
                false,
                [2.0, 1.0],
            ),
            (
                "colinear_hyperbola",
                [[0.0, 0.0], [0.5, 0.0], [2.0, 0.0]],
                0.7,
                false,
                [0.7, 0.1],
            ),
            (
                "colinear_ellipse",
                [[0.0, 0.0], [0.5, 0.0], [2.0, 0.0]],
                0.3,
                false,
                [0.7, 0.1],
            ),
            ("bad_rho", [[0.0, 0.0], [1.0, 1.0], [2.0, 0.0]], 1.0, false, [0.7, 0.1]),
            ("parabola_skew", skew, 0.5, false, [-1.0, -1.0]),
            ("tiny_rho", skew, 1.0e-16, false, [5.0, 1.0]),
            ("near_one_rho", skew, 1.0 - 1.0e-15, false, [1.0, 1.9]),
            ("nan_rho", skew, f64::NAN, false, [1.0, 1.0]),
            (
                "nan_point",
                [[0.0, 0.0], [1.0, 2.0], [f64::NAN, 0.5]],
                0.3,
                false,
                [1.0, 1.0],
            ),
            (
                "one_point",
                [[1.0, 1.0], [1.0, 1.0], [1.0, 1.0]],
                0.3,
                false,
                [1.0, 1.0],
            ),
            ("closed", [[1.0, 1.0], [2.0, 3.0], [1.0, 1.0]], 0.3, true, [1.0, 1.0]),
            (
                "colinear_circle",
                [[0.0, 0.0], [1.0, 0.0], [2.0, 0.0]],
                0.3,
                true,
                [1.0, 1.0],
            ),
            (
                "colinear_parabola",
                [[0.0, 0.0], [1.5, 0.0], [2.0, 0.0]],
                0.5,
                false,
                [1.0, 1.0],
            ),
            (
                "symmetric_ellipse",
                [[0.0, 0.0], [1.0, 1.0], [2.0, 0.0]],
                0.3,
                false,
                [1.0, 0.2],
            ),
            (
                "symmetric_hyperbola",
                [[0.0, 0.0], [1.0, 1.0], [2.0, 0.0]],
                0.8,
                false,
                [1.0, 0.2],
            ),
            (
                "flat_ellipse",
                [[0.0, 0.0], [1.0, 0.1], [5.0, 0.3]],
                0.2,
                false,
                [4.0, 0.1],
            ),
            (
                "tall_ellipse",
                [[0.0, 0.0], [0.2, 3.0], [1.0, 0.0]],
                0.45,
                false,
                [0.5, 2.0],
            ),
            ("far_probe", skew, 0.4, false, [10.0, -3.0]),
        ];
        for (label, points, rho, circular, [x, y]) in cases {
            report(&mut out, label, &curve(points, rho, circular), Vec2::new(x, y));
        }
        let a = curve(skew, 0.4, false);
        let b = curve([[0.0, 0.0], [1.0, 2.0], [3.0, 0.5 + 1.0e-17]], 0.4 + 1.0e-12, false);
        let c = curve([[0.0, 0.0], [1.0, 2.0], [f64::NAN, 0.5]], 0.4, false);
        let mut d = a.clone();
        d.bezier = false;
        let res1 = Resolution::new(1.0e-8, 1.0e-10);
        let res2 = Resolution::new(1.0e-8, 1.0e-13);
        let equal = [
            conics_equal(&a, &b, &res1),
            conics_equal(&a, &b, &res2),
            conics_equal(&a, &c, &res1),
            conics_equal(&c, &c, &res1),
            conics_equal(&a, &d, &res1),
            conics_equal(&d, &d, &res1),
        ];
        writeln!(out, "== equal").unwrap();
        let flags: Vec<String> = equal.iter().map(|&e| u8::from(e).to_string()).collect();
        writeln!(out, "e {}", flags.join(" ")).unwrap();
        let mut c = curve([[-0.0, 1.5], [2.25, -3.0], [0.1, 0.7]], 0.4, false);
        c.scale(1.7);
        writeln!(out, "== scale").unwrap();
        for &p in &c.points {
            out.push('s');
            bits(&mut out, p);
            out.push('\n');
        }
        c.transform(&Transform2([[0.6, 0.8, 1.25], [-0.8, 0.6, -2.5], [0.0, 0.0, 1.0]]));
        writeln!(out, "== transform").unwrap();
        for &p in &c.points {
            out.push('t');
            bits(&mut out, p);
            out.push('\n');
        }
        // A matrix with a rotation part of length 2: the constructor of `D3U_trans2` normalises it.
        c.transform(&Transform2([[1.2, 1.6, 0.5], [-1.6, 1.2, 0.25], [0.0, 0.0, 1.0]]));
        writeln!(out, "== transform2").unwrap();
        for &p in &c.points {
            out.push('t');
            bits(&mut out, p);
            out.push('\n');
        }
        out
    }

    /// The output of the C program that calls `DCM2_cc_curve::evaluate`, `direction`, `conic_information`,
    /// `parameter`, `scale`, `transform`, and `D3U_geom_utils::conics_equal` of `libdcu2d.so` 78.3.0 on the same
    /// curves (measured 2026-12-01, with the `atan` and `sincos` of glibc in the process).
    const MEASURED: &str = "\
== ellipse_quarter
p 0 1 4000000000000000 0000000000000000 0000000000000000 3ff6a09e667f3bce
q 0 c010000000000000 3fea827999fcef28 c01c1e24cc824c96 c00c1e24cc824c9e
p 0.3 1 3ffcb74d239e9eaa 3fdc3db9bcbf3175 bff6c54703832e88 3ff7274d9898c06b
q 0.3 c014308344eff684 bfe858dfc43ed7f2 3ffa86f79c2086c0 c019a33ff2b2e24f
p 0.5 1 3ff6a09e667f3bcd 3fe6a09e667f3bcd c002bec333018866 3ff2bec333018866
q 0.5 c00f0ed99bed9b2d bfff0ed99bed9b2d 40234c065e4060dc c0134c065e4060dc
p 1 1 0000000000000000 3ff0000000000000 c006a09e667f3bce 0000000000000000
q 1 3ffa827999fcef28 c000000000000000 401c1e24cc824c9e 400c1e24cc824c96
d 1 bff0000000000000 bcaa68f9b80e10e0
i 700 4000000000000000 3c9a68f9b80e10e3 3ffbb67ae8584caa 3c88838f2c110db0 3febb67ae8584caa
t 3fe01ae8ddd1f7ec
== circle_quarter
p 0 1 3ff0000000000000 0000000000000000 0000000000000000 3ff6a09e667f3bce
q 0 c000000000000000 3fea827999fcef28 c00c1e24cc824c96 c00c1e24cc824c9e
p 0.3 1 3fecb74d239e9eaa 3fdc3db9bcbf3175 bfe6c54703832e88 3ff7274d9898c06b
q 0.3 c004308344eff684 bfe858dfc43ed7f2 3fea86f79c2086c0 c019a33ff2b2e24f
p 0.5 1 3fe6a09e667f3bcd 3fe6a09e667f3bcd bff2bec333018866 3ff2bec333018866
q 0.5 bfff0ed99bed9b2d bfff0ed99bed9b2d 40134c065e4060dc c0134c065e4060dc
p 1 1 0000000000000000 3ff0000000000000 bff6a09e667f3bce 0000000000000000
q 1 3fea827999fcef28 c000000000000000 400c1e24cc824c9e 400c1e24cc824c96
d 1 bfe6a09e667f3bcc bfe6a09e667f3bcc
i 700 3fe6a09e667f3bcd 3fe6a09e667f3bcd bcb0000000000000 bcb0000000000000 0000000000000000
t 3fdfffffffff85de
== parabola
p 0 1 0000000000000000 0000000000000000 4000000000000000 4000000000000000
q 0 0000000000000000 c010000000000000 0000000000000000 0000000000000000
p 0.3 1 3fe3333333333334 3fdae147ae147ae2 4000000000000001 3fe999999999999b
q 0.3 0000000000000000 c010000000000001 0000000000000000 0000000000000000
p 0.5 1 3ff0000000000000 3fe0000000000000 4000000000000000 0000000000000000
q 0.5 0000000000000000 c010000000000000 0000000000000000 0000000000000000
p 1 1 4000000000000000 0000000000000000 4000000000000000 c000000000000000
q 1 0000000000000000 c010000000000000 0000000000000000 0000000000000000
d 1 0000000000000000 bff0000000000000
i 700 3ff0000000000000 3fe0000000000000 3ff0000000000000 0000000000000000 3ff0000000000000
t 3fd5c4e25b4af692
== hyperbola
p 0 1 0000000000000000 0000000000000000 4012aaaaaaaaaaaa 4022aaaaaaaaaaaa
q 0 c03c38e38e38e38b c050dc71c71c71c6 4072c71c71c71c6f 4085871c71c71c6f
p 0.3 1 3fe9a41a41a41a41 3ff4906906906906 3ffcd73679f80888 3ffb4e7d1c550d86
q 0.3 bffdcc265df90858 c022877f7a613c44 40364ecbf13513aa 4042411ab425bd80
p 0.5 1 3ff2666666666666 3ff7999999999999 3ffcccccccccccce 3fd3333333333334
q 0.5 3ffae147ae147ae0 c017851eb851eb85 403147ae147ae148 40070a3d70a3d70a
p 1 1 4008000000000000 3fe0000000000000 4022aaaaaaaaaaaa c01bffffffffffff
q 1 404f38e38e38e38c c04a2aaaaaaaaaa9 4084471c71c71c6e c080955555555553
d 1 3fce16a0591adbc2 bfef1a74d197b509
i 700 3ff1c90f07333a02 3ff779849a2261b7 3ff2b07f746d5835 3ff3bc8878831330 3ff408cfb057a416
t 3fde93f7b1dcd5c8
== ellipse_general
p 0 1 3fd3333333333333 bfc999999999999a 3ff3333333333334 3fff8af8af8af8b0
q 0 4017c57c57c57c58 3ffc3655ae7f7a3c 40284b3b8f26a946 c01de43c4e37d3d6
p 0.3 1 3feed2308158ed24 3fda9c4b73dfa9c7 4009ed8ff4a75b7b 3ffe1b5a43784009
q 0.3 401875c55135c2ee c009942b5d71c4a2 c032351d11ef9033 c036bf483b1fe0d3
p 0.5 1 3ffb333333333334 3fe6666666666668 400f5c28f5c28f5d 3feae147ae147ae2
q 0.5 bcd0000000000000 c01ae147ae147ae3 c042d0e560418938 c02020c49ba5e355
p 1 1 4008cccccccccccd 3fd999999999999a 3ff3333333333334 bff7507507507508
q 1 c017c57c57c57c58 bfe913da62386cb2 40284b3b8f26a945 40295b80d22c7b9b
d 1 bfedfbebfdc30797 bfd65b510513a123
i 700 4009ab94fdd36907 3fcb32ce1333aa08 4006ff82118ac137 3fb684ab47a95a9c 3fe8ea6b30a299e9
t 3fe2a0615bab076b
== colinear_hyperbola
p 0 1 0000000000000000 0000000000000000 4002aaaaaaaaaaaa 0000000000000000
q 0 c02a38e38e38e38b 0000000000000000 4061c71c71c71c6f 0000000000000000
p 0.3 1 3fdb7cb7cb7cb7cc 0000000000000000 3ff12e827f2161ad 0000000000000000
q 0.3 bfdb5cc73f2f38e9 0000000000000000 4027c823aa51ed2e 0000000000000000
p 0.5 1 3fe4cccccccccccd 0000000000000000 3ff3333333333334 0000000000000000
q 0.5 3ffae147ae147ae3 0000000000000000 40270a3d70a3d70a 0000000000000000
p 1 1 4000000000000000 0000000000000000 401bffffffffffff 0000000000000000
q 1 4047aaaaaaaaaaa8 0000000000000000 407eaaaaaaaaaaa7 0000000000000000
d 1 0000000000000000 bff0000000000000
i 0 3fe0000000000000 0000000000000000 3fe0000000000000 0000000000000000 3ff0000000000000
t 3fe14b133dfa4588
== colinear_ellipse
p 0 1 0000000000000000 0000000000000000 3fdb6db6db6db6dc 0000000000000000
q 0 40107d6343eb1a1f 0000000000000000 40266402fc44aa2b 0000000000000000
p 0.3 1 3fd6bca1af286bcb 0000000000000000 40002547d36ce763 0000000000000000
q 0.3 4015faaaa577808a 0000000000000000 c020967f628dad0a 0000000000000000
p 0.5 1 3feb333333333334 0000000000000000 4006666666666666 0000000000000000
q 0.5 3ffae147ae147ade 0000000000000000 c03ae147ae147ae0 0000000000000000
p 1 1 4000000000000000 0000000000000000 3ff4924924924924 0000000000000000
q 1 c0117829cbc14e5d 0000000000000000 4018a1367be52196 0000000000000000
d 1 3ff0000000000000 0000000000000000
i 0 3fe0000000000000 0000000000000000 3fe0000000000000 0000000000000000 3ff0000000000000
t 3ff0000000000000
== bad_rho
p 0 0 0000000000000000 0000000000000000 0000000000000000 0000000000000000
q 0 0000000000000000 0000000000000000 0000000000000000 0000000000000000
p 0.3 0 0000000000000000 0000000000000000 0000000000000000 0000000000000000
q 0.3 0000000000000000 0000000000000000 0000000000000000 0000000000000000
p 0.5 0 0000000000000000 0000000000000000 0000000000000000 0000000000000000
q 0.5 0000000000000000 0000000000000000 0000000000000000 0000000000000000
p 1 0 0000000000000000 0000000000000000 0000000000000000 0000000000000000
q 1 0000000000000000 0000000000000000 0000000000000000 0000000000000000
d 1 0000000000000000 bff0000000000000
i 700 3ff0000000000000 3ff0000000000000 3ff0000000000000 3ff0000000000000 3ff0000000000000
t 3ff0000000000000
== parabola_skew
p 0 1 0000000000000000 0000000000000000 4000000000000000 4010000000000000
q 0 4000000000000000 c01c000000000000 0000000000000000 0000000000000000
p 0.3 1 3fe6147ae147ae15 3fec51eb851eb853 4004cccccccccccd 3ffe666666666668
q 0.3 4000000000000001 c01c000000000001 0000000000000000 0000000000000000
p 0.5 1 3ff4000000000000 3ff2000000000000 4008000000000000 3fe0000000000000
q 0.5 4000000000000000 c01c000000000000 0000000000000000 0000000000000000
p 1 1 4008000000000000 3fe0000000000000 4010000000000000 c008000000000000
q 1 4000000000000000 c01c000000000000 0000000000000000 0000000000000000
d 1 3fd19507ecf5b9e8 bfeec4cddeae0556
i 700 3ff1c57dad110ad8 3ff17f7fae57ac26 3ff4873ecade304c 3fdf656f1826a43a 3ff0000000000000
t 0000000000000000
== tiny_rho
p 0 0 0000000000000000 0000000000000000 0000000000000000 0000000000000000
q 0 0000000000000000 0000000000000000 0000000000000000 0000000000000000
p 0.3 0 0000000000000000 0000000000000000 0000000000000000 0000000000000000
q 0.3 0000000000000000 0000000000000000 0000000000000000 0000000000000000
p 0.5 0 0000000000000000 0000000000000000 0000000000000000 0000000000000000
q 0.5 0000000000000000 0000000000000000 0000000000000000 0000000000000000
p 1 0 0000000000000000 0000000000000000 0000000000000000 0000000000000000
q 1 0000000000000000 0000000000000000 0000000000000000 0000000000000000
d 1 3fef9089fd7aa121 3fc50b06a8fc6c07
i 700 0000000000000000 0000000000000000 0000000000000000 0000000000000000 3ff0000000000000
t 3ff0000000000000
== near_one_rho
p 0 0 0000000000000000 0000000000000000 0000000000000000 0000000000000000
q 0 0000000000000000 0000000000000000 0000000000000000 0000000000000000
p 0.3 0 0000000000000000 0000000000000000 0000000000000000 0000000000000000
q 0.3 0000000000000000 0000000000000000 0000000000000000 0000000000000000
p 0.5 0 0000000000000000 0000000000000000 0000000000000000 0000000000000000
q 0.5 0000000000000000 0000000000000000 0000000000000000 0000000000000000
p 1 0 0000000000000000 0000000000000000 0000000000000000 0000000000000000
q 1 0000000000000000 0000000000000000 0000000000000000 0000000000000000
d 1 3fcd688b2ff4a8d9 bfef24db1094205a
i 700 3ff0000000000000 4000000000000000 3ff0000000000000 4000000000000000 3ff0000000000000
t 3ff0000000000000
== nan_rho
p 0 1 7ff8000000000000 7ff8000000000000 7ff8000000000000 7ff8000000000000
q 0 7ff8000000000000 7ff8000000000000 fff8000000000000 fff8000000000000
p 0.3 1 7ff8000000000000 7ff8000000000000 7ff8000000000000 7ff8000000000000
q 0.3 7ff8000000000000 7ff8000000000000 fff8000000000000 fff8000000000000
p 0.5 1 7ff8000000000000 7ff8000000000000 7ff8000000000000 7ff8000000000000
q 0.5 7ff8000000000000 7ff8000000000000 fff8000000000000 fff8000000000000
p 1 1 7ff8000000000000 7ff8000000000000 7ff8000000000000 7ff8000000000000
q 1 7ff8000000000000 7ff8000000000000 fff8000000000000 fff8000000000000
d 1 3fd19507ecf5b9e8 bfeec4cddeae0556
i 700 3ff1c57dad110ad8 3ff17f7fae57ac26 3ff4873ecade304c 3fdf656f1826a43a 3ff0000000000000
t 3ff0000000000000
== nan_point
p 0 1 7ff8000000000000 0000000000000000 7ff8000000000000 3ffb6db6db6db6dc
q 0 7ff8000000000000 3ff7d6343eb1a1f4 fff8000000000000 c01a96c38b918a12
p 0.3 1 7ff8000000000000 3fe10d79435e50d9 7ff8000000000000 3ff9e167d6aacd40
q 0.3 7ff8000000000000 c006d1772ea481d0 fff8000000000000 c033bdc13a6e536e
p 0.5 1 7ff8000000000000 3fe8cccccccccccd 7ff8000000000000 3fe6666666666666
q 0.5 7ff8000000000000 c017851eb851eb86 fff8000000000000 c01ae147ae147ae0
p 1 1 7ff8000000000000 3fe0000000000000 7ff8000000000000 bff4924924924925
q 1 7ff8000000000000 bfe43eb1a1f58d10 fff8000000000000 4025f889545693c8
d 1 7ff8000000000000 7ff8000000000000
i 700 fff8000000000000 7ff8000000000000 7ff8000000000000 7ff8000000000000 7ff8000000000000
t 3ff0000000000000
== one_point
p 0 1 3ff0000000000000 3ff0000000000000 0000000000000000 0000000000000000
q 0 0000000000000000 0000000000000000 0000000000000000 0000000000000000
p 0.3 1 3ff0000000000000 3ff0000000000000 3ca0000000000000 3ca0000000000000
q 0.3 3cc0000000000000 3cc0000000000000 bce0000000000000 bce0000000000000
p 0.5 1 3ff0000000000000 3ff0000000000000 0000000000000000 0000000000000000
q 0.5 0000000000000000 0000000000000000 0000000000000000 0000000000000000
p 1 1 3ff0000000000000 3ff0000000000000 0000000000000000 0000000000000000
q 1 0000000000000000 0000000000000000 0000000000000000 0000000000000000
d 0 3ff0000000000000 0000000000000000
i 0 3ff0000000000000 3ff0000000000000 3ff0000000000000 3ff0000000000000 3ff0000000000000
t 3ff0000000000000
== closed
p 0 1 3ff0000000000000 3ff0000000000000 3feb6db6db6db6dc 3ffb6db6db6db6dc
q 0 3fcf58d0fac687d0 3fdf58d0fac687d8 c01426cf7ca432c2 c02426cf7ca432c1
p 0.3 1 3ff3ca1af286bca2 3ff79435e50d7945 3fe2feaeda9e3d67 3ff2feaeda9e3d66
q 0.3 c00207e489446782 c01207e489446784 c022d878dbda41ed c032d878dbda41ec
p 0.5 1 3ff4cccccccccccd 3ff9999999999999 0000000000000000 0000000000000000
q 0.5 c00ae147ae147ae2 c01ae147ae147ae1 0000000000000000 0000000000000000
p 1 1 3ff0000000000000 3ff0000000000000 bfeb6db6db6db6dc bffb6db6db6db6dc
q 1 3fcf58d0fac687d0 3fdf58d0fac687d8 401426cf7ca432c2 402426cf7ca432c1
d 1 bfdc9f25c5bfedd9 bfec9f25c5bfedd9
i 700 3ff4cccccccccccc 3ff9999999999999 3ff4cccccccccccc 3ff9999999999999 0000000000000000
t 3ff0000000000000
== colinear_circle
p 0 1 0000000000000000 0000000000000000 3feb6db6db6db6dc 0000000000000000
q 0 4010fac687d6343e 0000000000000000 40215a4f1d1b9d7a 0000000000000000
p 0.3 1 3fde50d79435e50e 0000000000000000 4002851daec0af0f 0000000000000000
q 0.3 401178b1832666ab 0000000000000000 c02a02bbd07ace02 0000000000000000
p 0.5 1 3ff0000000000000 0000000000000000 4006666666666666 0000000000000000
q 0.5 0000000000000000 0000000000000000 c03ae147ae147ae0 0000000000000000
p 1 1 4000000000000000 0000000000000000 3feb6db6db6db6dc 0000000000000000
q 1 c010fac687d6343f 0000000000000000 40215a4f1d1b9d7e 0000000000000000
d 1 0000000000000000 bff0000000000000
i 300 3ff0000000000000 0000000000000000 3ff0000000000000 0000000000000000 0000000000000000
t 0000000000000000
== colinear_parabola
p 0 1 0000000000000000 0000000000000000 4008000000000000 0000000000000000
q 0 c000000000000000 0000000000000000 0000000000000000 0000000000000000
p 0.3 1 3fe9eb851eb851ed 0000000000000000 4003333333333335 0000000000000000
q 0.3 c000000000000001 0000000000000000 0000000000000000 0000000000000000
p 0.5 1 3ff4000000000000 0000000000000000 4000000000000000 0000000000000000
q 0.5 c000000000000000 0000000000000000 0000000000000000 0000000000000000
p 1 1 4000000000000000 0000000000000000 3ff0000000000000 0000000000000000
q 1 c000000000000000 0000000000000000 0000000000000000 0000000000000000
d 1 bff0000000000000 0000000000000000
i 0 3ff8000000000000 0000000000000000 3ff8000000000000 0000000000000000 3ff0000000000000
t 3fd8722191a026bf
== symmetric_ellipse
p 0 1 0000000000000000 0000000000000000 3feb6db6db6db6dc 3feb6db6db6db6dc
q 0 4010fac687d6343e 3fcf58d0fac687d0 40215a4f1d1b9d7a c01426cf7ca432c1
p 0.3 1 3fde50d79435e50e 3fce50d79435e510 4002851daec0af0f 3fe2feaeda9e3d66
q 0.3 401178b1832666ab c00207e489446783 c02a02bbd07ace02 c022d878dbda41ec
p 0.5 1 3ff0000000000000 3fd3333333333333 4006666666666666 0000000000000000
q 0.5 0000000000000000 c00ae147ae147ae1 c03ae147ae147ae0 0000000000000000
p 1 1 4000000000000000 0000000000000000 3feb6db6db6db6dc bfeb6db6db6db6dc
q 1 c010fac687d6343f 3fcf58d0fac687d0 40215a4f1d1b9d7e 401426cf7ca432c1
d 1 3ff0000000000000 0000000000000000
i 700 bfbb570f5ff3fed0 bfcccccccccccccc 3f9a41b240de1760 bfcccccccccccccc 3fec2bc08f4bfa98
t 3fe000000000584e
== symmetric_hyperbola
p 0 1 0000000000000000 0000000000000000 4020000000000001 4020000000000001
q 0 c05b000000000004 c05c000000000004 40a1700000000004 40a2000000000004
p 0.3 1 3fea5616a7a5616c 3fe7c9a0d97c9a0f 3ff12aa4adc7e777 3fe40c6e1b4e5eac
q 0.3 c009bf8a02c92e44 c011da5c6282ac17 403b5825abdb19bb 403832f8761afb09
p 0.5 1 3ff0000000000000 3fe999999999999a 3fe9999999999998 0000000000000000
q 0.5 0000000000000000 c0047ae147ae147a 40270a3d70a3d709 0000000000000000
p 1 1 4000000000000000 0000000000000000 4020000000000001 c020000000000001
q 1 405b000000000004 c05c000000000004 40a1700000000005 c0a2000000000004
d 1 0000000000000000 bff0000000000000
i 700 3ff0000000000000 3fe9999999999999 3ff0000000000000 3fe641644161baca 3ff645640568c1c3
t 3fc670a7888136ec
== flat_ellipse
p 0 1 0000000000000000 0000000000000000 3fe0000000000000 3fa999999999999a
q 0 4025000000000000 3fe4cccccccccccd 4045600000000000 4003cccccccccccd
p 0.3 1 3fe9ed5059b184ac 3fac077975b8fe22 4015865ce2945ee1 3fd5c1491819dc4b
q 0.3 40330468e4f89154 3ff15ed6dd034ac9 c034bad49609d3ee bff9d025ff304369
p 0.5 1 400199999999999a 3fc1eb851eb851eb 4020000000000000 3fdeb851eb851eb8
q 0.5 400eb851eb851eb8 3fc0624dd2f1aa00 c05ccccccccccccc c01ba5e353f7ced8
p 1 1 4014000000000000 3fd3333333333333 4000000000000000 3fb9999999999998
q 1 c028000000000000 bfe6666666666666 4042000000000000 4001fffffffffffe
d 1 3feff198fc756a04 3fae58d7fe4a5944
i 700 bf8a311c7282655e bf5d8c8c44846685 bf8a260a97045d5f bf5d874a29de8915 3fefffef0d8f3aeb
t 3fe7b8ad49e549dd
== tall_ellipse
p 0 1 0000000000000000 0000000000000000 3fd4f2094f2094f2 4013a2e8ba2e8ba2
q 0 3ff955e5c3e9ff28 c018fde26152832a 3ff036c707a7add7 c03186d3f475b5c2
p 0.3 1 3fc5ff31965ff31a 3ff1dbb76eddbb77 3fea3058a1220388 400269fe514bea7b
q 0.3 3ff9442a562a465d c025914faacf57ad bff2feb1673e883b c02510590dcf4b16
p 0.5 1 3fd75c28f5c28f5c 3ff5999999999999 3ff199999999999a 0000000000000000
q 0.5 3ff3020c49ba5e35 c027c28f5c28f5c2 c0051eb851eb8521 0000000000000000
p 1 1 3ff0000000000000 0000000000000000 3ff4f2094f2094f2 c013a2e8ba2e8ba2
q 1 bfd55e5c3e9ff281 c018fde26152832a c003ef89368218b3 403186d3f475b5c2
d 1 3fb9d1f13d1b41de bfefd639e72f8476
i 700 3fd6b589cbfd574e 3ff5977fd09d98c2 3fd708b59d75577d 3ff4ca651d0b2727 3fefc8bfcdc35a3f
t 3fe85b1d3a727bd0
== far_probe
p 0 1 0000000000000000 0000000000000000 3ff5555555555556 4005555555555556
q 0 401471c71c71c71c bfe8e38e38e38e40 40138e38e38e38e1 c02871c71c71c71d
p 0.3 1 3fe47711dc47711f 3fe682fa0be82fa1 40074ab7f54afed8 3ffceaa1ce3fc7e4
q 0.3 4012c292d9eda04b c01408d9da6498e3 c0225ba3765fc002 c02a215e30d6d917
p 0.5 1 3ff4cccccccccccd 3fee666666666667 400ccccccccccccc 3fe3333333333333
q 0.5 3ffeb851eb851eb8 c01ae147ae147ae1 c03147ae147ae146 c0070a3d70a3d708
p 1 1 4008000000000000 3fe0000000000000 4005555555555555 c000000000000000
q 1 c010e38e38e38e36 c002aaaaaaaaaaac c001c71c71c71c68 4029555555555556
d 1 3fe5846f5e9a0e84 bfe7af7f79ecc672
i 700 3fd8da967ef04036 3fe0728ad5ec1bdf 3ff2bc6562e1fa09 bfd63e0897ad37b0 3fdedd4424fb0cf7
t 3ff0000000000000
== equal
e 1 0 0 0 0 1
== scale
s 0000000000000000 4004666666666666
s 400e999999999999 c014666666666666
s 3fc5c28f5c28f5c3 3ff30a3d70a3d70a
== transform
t 400a51eb851eb852 bfef0a3d70a3d70c
t bfe11eb851eb8520 c0213d70a3d70a3d
t 40026e978d4fdf3c bffec083126e978e
== transform2
t 3ffb2b020c49ba5d c007b645a1cac084
t c01ade353f7ced91 c011f9db22d0e560
t 3fd6113404ea4a88 c005f8a0902de00e
";

    #[test]
    fn the_port_gives_the_measured_bits() {
        let got = full_report();
        let mut lines = got.lines();
        for (n, want) in MEASURED.lines().enumerate() {
            let line = lines.next().unwrap_or_default();
            let same = line.split(' ').count() == want.split(' ').count()
                && line.split(' ').zip(want.split(' ')).all(|(g, w)| same_word(g, w));
            assert!(same, "line {}:\n got: {line}\nwant: {want}", n + 1);
        }
        assert_eq!(lines.next(), None);
    }

    #[test]
    fn the_end_points_are_the_first_and_the_third_control_point() {
        for rho in [0.5, quarter_rho(), 0.2, 0.8] {
            let c = curve([[0.3, -1.25], [2.0, 4.0], [5.5, 0.75]], rho, false);
            assert_eq!(c.start(), Vec2::new(0.3, -1.25));
            assert_eq!(c.end(), Vec2::new(5.5, 0.75));
            assert_eq!(c.evaluate(0.0).1, c.start());
        }
    }

    #[test]
    fn rho_one_half_is_a_parabola() {
        let c = curve([[0.0, 0.0], [1.0, 2.0], [4.0, 0.0]], 0.5, false);
        let (ok, p, d1, d2, d3) = c.evaluate(0.5);
        assert!(ok);
        // The weights are 1: 0.25 P0 + 0.5 P1 + 0.25 P2, the derivative 2 (P2 - P0) / 2 at the middle, the constant
        // second derivative 2 (P0 - 2 P1 + P2), and no third derivative.
        assert_eq!(p, Vec2::new(1.5, 1.0));
        assert_eq!(d1, Vec2::new(4.0, 0.0));
        assert_eq!(d2, Vec2::new(4.0, -8.0));
        assert_eq!(d3, Vec2::ZERO);
        assert_eq!(c.qc_bezier().type_(), 6);
    }

    #[test]
    fn the_quarter_circle_has_the_radius_one() {
        let c = curve([[1.0, 0.0], [1.0, 1.0], [0.0, 1.0]], quarter_rho(), true);
        for i in 0..=10 {
            let t = f64::from(i) / 10.0;
            let (ok, p, d1, ..) = c.evaluate(t);
            assert!(ok);
            assert!((p.length() - 1.0).abs() < 1.0e-15, "t {t}: {p:?}");
            assert!(
                p.dot(d1).abs() < 1.0e-14,
                "t {t}: the tangent is not normal to the radius"
            );
        }
        let q = c.qc_bezier();
        assert_eq!(q.type_(), 2);
        // The centre has a rounding error: the original gives the same bits (the focus of `circle_quarter`).
        let centre = q.centre().unwrap();
        assert_eq!(centre.x.to_bits(), 0xbcb0_0000_0000_0000);
        assert!(centre.length() < 1.0e-15);
        assert!(q.symmetric(1.0e-8));
    }

    #[test]
    fn the_implicit_equation_holds_on_the_curve() {
        for (points, rho) in [
            ([[0.3, -0.2], [1.7, 2.1], [3.1, 0.4]], 0.3),
            ([[0.0, 0.0], [1.0, 2.0], [3.0, 0.5]], 0.7),
            ([[0.0, 0.0], [1.0, 2.0], [3.0, 0.5]], 0.5),
        ] {
            let c = curve(points, rho, false);
            let mut q = c.qc_bezier();
            q.implicitize();
            assert!(q.implicit);
            let [a, b, cc, d, e, f] = q.coeffs;
            for i in 0..=8 {
                let p = c.evaluate(f64::from(i) / 8.0).1;
                let x = div(p - q.origin, q.scale);
                let value = a * x.x * x.x + 2.0 * b * x.x * x.y + cc * x.y * x.y + 2.0 * d * x.x + 2.0 * e * x.y + f;
                assert!(value.abs() < 1.0e-14, "rho {rho}, point {i}: {value}");
            }
        }
    }

    #[test]
    fn an_invalid_rho_gives_the_status_false_and_zero_vectors() {
        for rho in [0.0, 1.0, 1.0e-15, -0.5, 2.0] {
            let c = curve([[0.0, 0.0], [1.0, 2.0], [3.0, 0.5]], rho, false);
            assert_eq!(
                c.evaluate(0.25),
                (false, Vec2::ZERO, Vec2::ZERO, Vec2::ZERO, Vec2::ZERO)
            );
        }
        // A NaN rho passes the second test of the original (`jbe`).
        let c = curve([[0.0, 0.0], [1.0, 2.0], [3.0, 0.5]], f64::NAN, false);
        assert!(c.evaluate(0.25).0);
    }

    #[test]
    fn the_degenerate_types() {
        let type_of = |points: [[f64; 2]; 3], rho: f64| curve(points, rho, false).qc_bezier().degenerate_type();
        assert_eq!(type_of([[1.0, 1.0], [1.0, 1.0], [1.0, 1.0]], 0.3), 0);
        assert_eq!(type_of([[1.0, 1.0], [2.0, 3.0], [1.0, 1.0]], 0.3), 1);
        assert_eq!(type_of([[0.0, 0.0], [1.0, 0.0], [2.0, 0.0]], 0.3), 2);
        assert_eq!(type_of([[0.0, 0.0], [1.0, 2.0], [3.0, 0.5]], 1.0 - 1.0e-15), 3);
        assert_eq!(type_of([[0.0, 0.0], [1.0, 2.0], [3.0, 0.5]], 1.0e-16), 4);
        assert_eq!(type_of([[0.0, 0.0], [1.0, 2.0], [3.0, 0.5]], 0.3), 5);
    }

    #[test]
    fn the_types_of_rho() {
        let q = |rho: f64| {
            curve([[0.0, 0.0], [1.0, 2.0], [3.0, 0.5]], rho, false)
                .qc_bezier()
                .type_with(1.0e-3)
        };
        assert_eq!(q(1.0e-4), 0);
        assert_eq!(q(0.3), 2);
        assert_eq!(q(0.5005), 6);
        assert_eq!(q(0.7), 3);
        assert_eq!(q(0.9995), 5);
        // A NaN takes the branches `jb`: the parabola.
        assert_eq!(q(f64::NAN), 6);
    }

    #[test]
    fn the_setters_mirror_the_original() {
        let mut c = CcCurve::new();
        assert_eq!(c, CcCurve::default());
        assert!(!c.create_bezier(0.4, &[Vec2::ZERO; 2]));
        assert!(!c.bezier);
        c.set_circular(true);
        assert!(c.create_bezier(0.4, &[Vec2::ZERO, Vec2::new(1.0, 1.0), Vec2::new(2.0, 0.0)]));
        assert!(c.bezier && !c.circular);
        c.set_bezier_rho(0.25);
        c.set_control_point(1, Vec2::new(5.0, 6.0));
        c.conic_update_control_point(2, Vec2::new(7.0, 8.0));
        assert_eq!(c.conic_control_point(1), Vec2::new(5.0, 6.0));
        assert_eq!(c.conic_control_point(2), Vec2::new(7.0, 8.0));
        let copy = c.clone();
        assert_eq!(copy, c);
        c.update_control_point_positions(&[
            Vec2::new(1.0, 0.0),
            Vec2::new(2.0, 0.0),
            Vec2::new(3.0, 0.0),
            Vec2::ZERO,
        ]);
        assert_eq!(
            c.points,
            vec![Vec2::new(1.0, 0.0), Vec2::new(2.0, 0.0), Vec2::new(3.0, 0.0)]
        );
        c.set_n_control_points(4);
        assert_eq!(c.points, vec![Vec2::ZERO; 4]);
        assert_eq!(c.rho, 0.25);
    }

    #[test]
    fn the_parameter_of_a_curve_point() {
        let c = curve([[0.3, -0.2], [1.7, 2.1], [3.1, 0.4]], 0.3, false);
        for t in [0.1, 0.4, 0.75] {
            let p = c.evaluate(t).1;
            assert!((c.parameter(p) - t).abs() < 1.0e-6, "t {t}");
        }
    }
}
