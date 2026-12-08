//! `DCM2_subdiagram::minimise(normal, propagate, &residual, &done)` (0x6f3730, notes section 69): the Lagrange–Newton
//! method of a subdiagram with a minimum d node (`minimise.cpp`).
//!
//! The minimum row is the `DCM2_dimension_row` of the minimum d node in the list +336 ([`Subdiagram::min_rows`]). Its
//! objective is the squared distance of its two points (`dm_minimum_residual`, 0x3ed5b0). The rows of the list +304
//! are the constraints. Each iteration solves the system of `form_l2_lhs` (0x6f2f00) and `form_l2_rhs` (0x6f2690):
//!
//! ```text
//! [  H  −Jᵀ ] [ δ ]     [  g ]
//! [ −J   0  ] [ μ ] = − [ −r ]
//! ```
//!
//! H is the Hessian of the objective (`second_derivatives`, 0x6f2fb0), g is the gradient of the Lagrangian
//! (`minimum_derivatives`, 0x6f3130), J and r are the Jacobian and the residuals of the constraints, and λ, the sum of
//! the steps μ, are the multipliers.
//!
//! The path of `c8_rectangle` (measured with `gdb`): three computes of the step 85 call `minimise` one time each, with
//! n = 7 and m = 6. The two parallel lines of the subdiagram share one angle unknown (`remove_equivalences`), thus
//! the PARALLEL has no row. The loop does 3, 7, and 6 steps, with no degenerate solve, no jiggle, and no halving,
//! and gives 3. Each iteration calls the abort test of the application one time. The solution x of each solve (13
//! values) and the merit of each trial agree in bits with the original.
//!
//! The path of `c8_polygon` (measured with `gdb`): three calls of `minimise`, with 3, 6, and 6 solves (15 solves, and
//! n + m = 19 values of x). Each x and each merit of a trial agree in bits with the original.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_matrix::{Matrix, maths_frustum_solve_general_linear, solve_degenerate_linear};

use super::dependence_row::ChildRow;
use super::process::MatrixRow;
use super::subdiagram::{NumericG, Subdiagram};
use crate::branch;
use crate::measure::derivative::{COMPONENTS, GeometryDerivatives, NumericGeometry, zero_derivatives};
use crate::measure::residual::position;
use crate::measure::roots::CircleRoot;
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::system::{Partition, System};

/// The iteration limit of `minimise` (the dword 60 at `rsp+0x64`, 0x6f37d5) for a subdiagram with rows.
const ITERATION_LIMIT: i32 = 60;

/// The first value of the last minimum distance (v239 of the decompiled 0x6f3730).
const NO_DISTANCE: f64 = -100.0;

/// The start factor of the uniform scale of the step (0xba0bf8): 1.1.
const SCALE_START: f64 = 1.1;

/// A merit of a trial step that is not more than this value (0xb8a4d0) is accepted: 100.0.
const MERIT_LIMIT: f64 = 100.0;

/// A merit of a trial step that is not more than this factor (0xb883e0) times the last merit is accepted: 10.0.
const MERIT_FACTOR: f64 = 10.0;

/// The trial at which a rejected step ends `minimise` with the result 0.
const LAST_TRIAL: i32 = 5;

/// The largest n with no reduced system (`cmp eax, 0C8h` at 0x6f3dc3): 200.
const REDUCED_LIMIT: i32 = 200;

/// The side of the matrices of `dm_minimum_2nd_derivatives` (0x3d10f0): 7.
const SECOND_SIDE: usize = 7;

/// The result of `minimise` (0x6f3730): the result code, the out value `a3`, and the out flag `a4`.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct MinimiseResult {
    /// The result: 3 (converged), 2 (converged with the resolutions), or 0
    pub status: i32,
    /// `minsd(v53, v238)`: the smaller of the last merit and the merit of the last accepted step
    pub residual: f64,
    /// The out flag `a4`: 1 at the end of the function
    pub done: bool,
}

/// The second derivatives of the minimum row: `dm_minimum_2nd_derivatives(ng1, ng2, A, B, C)` (0x3d10f0). O(1).
///
/// The function writes 2.0 at (0, 0) and (1, 1) of A (g1 with g1) and of B (g2 with g2), and −2.0 at (0, 0) and (1, 1)
/// of C (g1 with g2). The other entries of the 7 × 7 matrices stay 0.0.
#[must_use]
pub fn dm_minimum_2nd_derivatives() -> [Matrix; 3] {
    let mut out = [
        Matrix::zeros(SECOND_SIDE, SECOND_SIDE),
        Matrix::zeros(SECOND_SIDE, SECOND_SIDE),
        Matrix::zeros(SECOND_SIDE, SECOND_SIDE),
    ];
    for (m, value) in out.iter_mut().zip([2.0, 2.0, -2.0]) {
        for i in 0..2 {
            *m.get_mut(i, i).expect("the matrix is 7 x 7") = value;
        }
    }
    out
}

/// The fields of the d node of a dimension row that [`dm_2nd_derivatives`] reads.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct SecondRow {
    /// The dimension type of the data (+8)
    pub kind: i32,
    /// The flag word of the data (+120): the bits 0x40 and 0x10 give the signs
    pub flags: u32,
    /// The root of the data with the chirality 1 (`DCM2_dimension_data::root`, 0x3842f0)
    pub data_root: i32,
    /// The circle root of the d node with the chirality 1 (`DCM2_d_node::circle_root`)
    pub circle_root: i32,
}

/// Each entry of `m` divided by `s`: `matrix::operator/=` (all rows and columns). O(r·c).
fn divide(m: &mut Matrix, s: f64) {
    for v in m.as_column_major_mut() {
        *v /= s;
    }
}

/// The second derivatives of a dimension row: `DCM2_derivatives::dm_2nd_derivatives(ng1, ng2, data, root, k, A, B,
/// C, &flag)` (0x3c21e0). The result is the three 7 × 7 matrices A (g1 with g1), B (g2 with g2), and C (g1 with g2).
/// `zero` is 10ε of the manager globals (+104). The function does not read the component k. O(1).
///
/// The signs (s1, s2, s3) of the circle root (`DCM2_dm_circle_signs`), and σ = 1 for a minimum-distance root, else
/// s3. The two numeric geometries get `zero_derivatives` (the caller reads their step limits). With t1 and t2 the
/// types of the two geometries and T the dimension type of the data, a type T of 0, 6, or 7 is a distance:
///
/// - t1 more than 17 (`ja`) sets the flag, and the types 3 thru 6 and 17 (the mask 0x20078) do nothing.
/// - A point or a circle t1 (the mask 0x1005) and a point or a circle t2, a distance T that is not a COINCIDENT of
///   two geometries of the same type (T 6): with v = p1 − p2 (slot 169 of each), v² = v % v, and |v| = `sqrtsd`
///   of v², nothing if 10ε > |v| (`comisd` with `ja`). Else with (a, b) = (1, −1) for the bit 0x40 of the data, and
///   (σ, −σ) otherwise: A(0, 0) = ((1 − v.x·v.x/v²)·a)/|v|, A(0, 1) = (((b·v.y)·v.x)/v²)/|v|, A(1, 1) = ((1 −
///   v.y·v.y/v²)·a)/|v|, A(1, 0) = A(0, 1). C is −A in the four entries, and B is A.
/// - A point or a circle t1 and a line t2, a distance T: d is the direction of the line (slot 52 with `(true, true)`)
///   and p1 the position (slot 169). With the bit 0x40, (w, e) = (−d, 1) with the bit 0x10, else (d, −1). Else e =
///   −σ, and w = f·d with f = e and e = σ for the data root 2, else f = σ. C(0, 1) = w.x and C(1, 1) = w.y, then C
///   gets the division by the angle scale L2 of the line (+40). B(1, 1) = ((e·(p1 − r2)) % (d.y, −d.x))/(L2·L2), with
///   r2 the reference point of the line (+8).
/// - A point or a circle t1 and an ellipse t2: the flag for a T that is not 2. Each other t2 sets the flag.
/// - A line t1 and a point or a circle t2, a distance T: d is the direction of the line and p2 the position of t2.
///   With the bit 0x40, (e, f) = (1, −1) with the bit 0x10, else (−1, 1). Else (e, f) = (σ, −σ) for the data root 2,
///   and (−σ, σ) otherwise. A(1, 1) = ((e·(p2 − r1)) % (d.y, −d.x))/(L1·L1), C(1, 0) = d.x·f, C(1, 1) = f·d.y, then C
///   gets the division by L1.
/// - Each other t1 sets the flag. The flag has no reader in `second_derivatives`.
#[must_use]
pub fn dm_2nd_derivatives(ng1: &NumericGeometry, ng2: &NumericGeometry, row: &SecondRow, zero: f64) -> [Matrix; 3] {
    let mut a = Matrix::zeros(SECOND_SIDE, SECOND_SIDE);
    let mut b = Matrix::zeros(SECOND_SIDE, SECOND_SIDE);
    let mut c = Matrix::zeros(SECOND_SIDE, SECOND_SIDE);
    let root = CircleRoot(row.circle_root);
    let sigma = if root.is_minimum_distance() { 1 } else { root.signs()[2] };
    let (t1, t2, k) = (ng1.kind(), ng2.kind(), row.kind);
    let distance = k == 0 || k == 6 || k == 7;
    let set = |m: &mut Matrix, i: usize, j: usize, v: f64| *m.get_mut(i, j).expect("the matrix is 7 x 7") = v;
    let bit = |t: i32, mask: u32| u32::try_from(t).is_ok_and(|t| t <= 17 && (mask >> t) & 1 != 0);
    let point_like = |t: i32| t == 0 || t == 2 || t == 12;
    if bit(t1, 0x1005) {
        if point_like(t2) {
            if (t1 != t2 || k != 6) && k != 2 && distance {
                let v = position(&ng1.value) - position(&ng2.value);
                let squared = v.dot(v);
                let length = d3u::maths::sqrt(squared);
                // `comisd` of 10ε and |v| with `ja` (0x3c259b) skips the terms: a NaN length writes them.
                if branch::jbe(zero, length) {
                    let (p, q) = if row.flags & 0x40 != 0 {
                        (1.0, -1.0)
                    } else {
                        (f64::from(sigma), f64::from(sigma.wrapping_neg()))
                    };
                    let a00 = ((1.0 - v.x * v.x / squared) * p) / length;
                    let a01 = (((q * v.y) * v.x) / squared) / length;
                    let a11 = ((1.0 - v.y * v.y / squared) * p) / length;
                    for (i, j, value) in [(0, 0, a00), (0, 1, a01), (1, 1, a11), (1, 0, a01)] {
                        set(&mut a, i, j, value);
                        set(&mut c, i, j, -value);
                        set(&mut b, i, j, value);
                    }
                }
            }
        } else if t2 == 1 && distance {
            let p1 = position(&ng1.value);
            let GeometryValue::Line { direction: d, .. } = ng2.value else {
                unreachable!("a numeric geometry of the type 1 is a line")
            };
            let (w, e) = if row.flags & 0x40 != 0 {
                if row.flags & 0x10 != 0 { (-d, 1) } else { (d, -1) }
            } else {
                let e = sigma.wrapping_neg();
                let (f, e) = if row.data_root == 2 { (e, sigma) } else { (sigma, e) };
                let f = f64::from(f);
                (Vec2::new(f * d.x, f * d.y), e)
            };
            set(&mut c, 0, 1, w.x);
            set(&mut c, 1, 1, w.y);
            divide(&mut c, ng2.angle_scale);
            let n = Vec2::new(d.y, -d.x);
            let u = (p1 - ng2.reference) * f64::from(e);
            let value = u.dot(n);
            set(&mut b, 1, 1, value / (ng2.angle_scale * ng2.angle_scale));
        }
    } else if t1 == 1 && point_like(t2) && distance {
        let p2 = position(&ng2.value);
        let GeometryValue::Line { direction: d, .. } = ng1.value else {
            unreachable!("a numeric geometry of the type 1 is a line")
        };
        let (e, f) = if row.flags & 0x40 != 0 {
            if row.flags & 0x10 != 0 { (1, -1) } else { (-1, 1) }
        } else if row.data_root == 2 {
            (sigma, sigma.wrapping_neg())
        } else {
            (sigma.wrapping_neg(), sigma)
        };
        let n = Vec2::new(d.y, -d.x);
        let u = (p2 - ng1.reference) * f64::from(e);
        set(&mut a, 1, 1, u.dot(n) / (ng1.angle_scale * ng1.angle_scale));
        let f = f64::from(f);
        set(&mut c, 1, 0, d.x * f);
        set(&mut c, 1, 1, f * d.y);
        divide(&mut c, ng1.angle_scale);
    }
    [a, b, c]
}

/// The objective of the minimum row: `DCM2_derivatives::dm_minimum_residual(g1, g2)` (0x3ed5b0). O(1).
///
/// With `v = p1 − p2` of the two positions (slot 169, `value(true)`), the result is `v % v`: `v.x·v.x + v.y·v.y`.
#[must_use]
pub fn dm_minimum_residual(p1: Vec2, p2: Vec2) -> f64 {
    let v = p1 - p2;
    v.dot(v)
}

/// The derivatives of the objective of the minimum row: `DCM2_derivatives::dm_minimum_derivatives(ng1, ng2)`
/// (0x3ed200). O(1).
///
/// The two geometries get `zero_derivatives(L, A)` first. With `v = p1 − p2`, g1 gets `(v.x + v.x, v.y + v.y)` and g2
/// gets `(v.x · −2.0, −2.0 · v.y)`, in the order of the original.
#[must_use]
pub fn dm_minimum_derivatives(
    g1: &NumericGeometry,
    g2: &NumericGeometry,
    linear: f64,
    angular: f64,
) -> [GeometryDerivatives; 2] {
    let mut d1 = zero_derivatives(g1, linear, angular);
    let mut d2 = zero_derivatives(g2, linear, angular);
    let v = position(&g1.value) - position(&g2.value);
    d1.values[0] = v.x + v.x;
    d2.values[0] = v.x * -2.0;
    d1.values[1] = v.y + v.y;
    d2.values[1] = -2.0 * v.y;
    [d1, d2]
}

/// `DCubed::dcm2::matrix::v1::matrix::add_submatrix(sub, row, column)` (0x6bd290): `M[row + i][column + j] =
/// M[row + i][column + j] + sub[i][j]`. The function does nothing if the sub-matrix does not fit, or if it has no row
/// or no column. O(rows · columns) of the sub-matrix.
fn add_submatrix(m: &mut Matrix, sub: &Matrix, row: usize, column: usize) {
    let (rows, columns) = (sub.rows(), sub.cols());
    if rows + row > m.rows() || column + columns > m.cols() || columns == 0 || rows == 0 {
        return;
    }
    for j in 0..columns {
        for i in 0..rows {
            let value = sub.get(i, j).expect("in the sub-matrix");
            let x = m.get_mut(row + i, column + j).expect("in the matrix");
            *x += value;
        }
    }
}

/// `form_l2_lhs(J, H, K, n)` (0x6f2f00): the matrix K = [[H, −Jᵀ], [−J, 0]] of the side n + m. O((n + m)²).
///
/// K becomes zero (`matrix::zero`). A = J · −1.0 (each entry times −1.0) and B = Aᵀ. Then `add_submatrix` adds H at
/// (0, 0), B at (0, n), and A at (n, 0). The additions to 0.0 change each −0.0 to +0.0.
#[must_use]
pub fn form_l2_lhs(j: &Matrix, h: &Matrix, n: usize) -> Matrix {
    let size = j.rows() + j.cols();
    let mut k = Matrix::zeros(size, size);
    let a = Matrix::from_column_major(
        j.rows(),
        j.cols(),
        j.as_column_major().iter().map(|x| x * -1.0).collect(),
    );
    let b = a.transpose();
    add_submatrix(&mut k, h, 0, 0);
    add_submatrix(&mut k, &b, 0, n);
    add_submatrix(&mut k, &a, n, 0);
    k
}

/// `form_l2_rhs(g, r, out)` (0x6f2690): the vector `[g, 0.0 + (−r)]` of the size n + m. O(n + m).
#[must_use]
pub fn form_l2_rhs(g: &[f64], r: &[f64]) -> Vec<f64> {
    let mut out = vec![0.0; g.len() + r.len()];
    out[..g.len()].copy_from_slice(g);
    for (x, ri) in out[g.len()..].iter_mut().zip(r) {
        *x += -ri;
    }
    out
}

/// The uniform scale of the step of `minimise` (0x6f3e73 to 0x6f3ed9, and 0x6f5295). O(n + m).
///
/// f = 1.1. For each of the first n entries with `|x_i|` more than its limit (`comisd` and `jbe`), f =
/// `minsd(limit_i / |x_i|, f)`. If 1.0 > f (`ja`), each of the n + m entries gets f.
pub fn scale_step(x: &mut [f64], limits: &[f64]) {
    let mut f = SCALE_START;
    for (xi, &limit) in x.iter().zip(limits) {
        let size = xi.abs();
        if !branch::jbe(size, limit) {
            let q = limit / size;
            f = if q < f { q } else { f };
        }
    }
    if 1.0 > f {
        for xi in x.iter_mut() {
            *xi *= f;
        }
    }
}

impl<F: Application> System<F> {
    /// `DCM2_subdiagram::minimise(normal, propagate, &residual, &done)` (0x6f3730). O(iterations · ((n + m)³ + m·k)).
    ///
    /// 1. `process_for_compute(false, &flag, null, false)` and `initialise_accuracies` (0x75cae0). The limit is 60
    ///    iterations, or −1 with no row. `update_inequalities(v, true)` writes m.
    /// 2. `lock_parameters` (slot 488 of each row, empty). λ = 0. The merit v238 is
    ///    [`Self::minimum_derivatives`] plus the sum of [`Self::residuals`], after [`Self::subdiagram_derivatives`].
    ///    The step x has the value 1.0 in each of its n + m entries. The byte +359 gets the byte +245 of the
    ///    manager globals (0 in the port), or else slot 64 of the subdiagram if it is not the base function: for a
    ///    last chance, `is_last_chance_with_created_min_dist` (0x67d280), the drag mode 2.
    /// 3. Each iteration: the abort test of the application. Then [`Self::check_convergence`] (not strict) and
    ///    [`Self::check_minimised`] with the last distance end the loop with the result 3. Else the last distance
    ///    becomes [`Self::minimum_distance`], and `unlock_parameters` (slot 496, empty) runs. A
    ///    `pre_iteration_check` or a `new_parameter_equation` gives new residuals and derivatives.
    ///    [`Self::second_derivatives`], [`form_l2_lhs`], [`form_l2_rhs`], and the solve of K x = −rhs
    ///    (`DCM2_internal_maths_frustum::solve_general_linear`, 0x55b6a0). The byte +359 or a failed solve goes to
    ///    `DCM2_solve_degenerate_linear` (0x681e60). If that also fails (LABEL_89), the first iteration calls
    ///    [`Self::jiggle_and_restart`] with the factor 1.0 and the step data, λ becomes 1.0, the last distance
    ///    becomes −100.0, and the residuals, the derivatives, and the merit are new. In a later iteration, the
    ///    function ends as at the limit of 60 iterations, but with no `update_inequalities` and no test of m > n.
    ///    Else [`scale_step`] and [`Self::check_step`].
    /// 4. A step that `check_step` accepts: [`Self::modify_geometries`], λ = λ + μ, and the merit of the trial. A
    ///    merit not more than 100.0 or not more than 10 times v238 (`comisd` and `jbe`) is accepted:
    ///    `move_parameters_over_discontinuities` (slot 552, empty), then [`Self::post_iteration_check`] with the flag
    ///    gives new values, else v238 is the merit. Else x gets −0.5 at the first trial and 0.5 after that. The fifth
    ///    rejected trial ends the function as at the limit of 60 iterations (the step 8).
    /// 5. A step that `check_step` rejects: `post_iteration_check(x, false, false)` can ask for new values.
    /// 6. The sentinel `DCM2_iteration_clean_up_sentinel` calls slot 560 of each row (empty).
    /// 7. A last chance calls its slot 4 (`update_last_chance_cost(2)`, 0x67d240): the cost +26064 gets `2·n·m·m`.
    ///    The trial loop also calls slot 14 (`is_last_chance`, 0x67d270) of a last chance before each trial, which
    ///    only gives 1. The result 3 gives `compute_succeeded(false)`. The rows of the list +304 go. `reset_flags`
    ///    (0xabb690) clears the record pointers (+296) of the g nodes, which the port does not keep. The residual is
    ///    `minsd(v53, v238)`.
    /// 8. At the limit of 60 iterations (LABEL_73): slot 4, `update_inequalities`, and then m not more than n, the
    ///    strict [`Self::check_convergence`], and the strict [`Self::check_minimised`] give `compute_succeeded(true)`
    ///    and the result 2. Else each member gets slot 241 (`reset_geometry_transform(true)`), and the result is 0.
    ///
    /// The arguments `normal` and `propagate` have no reader in the function.
    ///
    /// # Panics
    ///
    /// For a subdiagram with no row (the limit −1), for an abort, for more than 200 unknowns (the reduced system),
    /// for a new parameter equation, and for the panics of the steps.
    pub fn minimise(&mut self, p: Id<Partition>, s: &mut Subdiagram) -> MinimiseResult {
        let (processed, _) = self.process_for_compute(p, s, false, false, false);
        assert!(
            processed,
            "a failed process_for_compute of minimise (0x6f3730) is not in the slice"
        );
        self.subdiagram_initialise_accuracies(s);
        let limit = if s.m == 0 { -1 } else { ITERATION_LIMIT };
        // The original ignores the result of `update_inequalities(v, true)` here. With `keep`, the tracker reads no
        // residual.
        let _ = self.update_inequalities(s, &[], true);
        let n = usize::try_from(s.n).expect("n is not negative");
        let m = usize::try_from(s.m).expect("m is not negative");
        let mut j = Matrix::zeros(m, n);
        let mut limits = vec![0.0; n];
        let mut r = vec![0.0; m];
        let mut h = Matrix::zeros(n, n);
        let mut g = vec![0.0; n];
        let mut lambda = vec![0.0; m];
        let mut x = vec![1.0; n + m];
        let residual = self.residuals(s, &mut r);
        self.subdiagram_derivatives(s, &mut j, &mut limits);
        let mut merit = self.minimum_derivatives(s, &mut g, &j, &lambda) + residual;
        // Byte +245 of the manager globals (`DCM2_set_force_min_dist_drag`), else slot 64 (slot 8): the base function,
        // or `is_last_chance_with_created_min_dist` (0x67d280) of a last chance: the drag mode +26056 is 2.
        s.flag_359 = self.globals.backdoor.force_min_dist_drag || (s.last_chance && s.last_chance_drag_mode == 2);
        // A subdiagram with no row has the limit −1 (0x6f3ba3): LABEL_123 gives slot 4, and v6 = 0 goes to LABEL_75
        // with no test (slot 241 of each member, the result 0). A port of that path moved 17 of the 31 feat sessions
        // of this stop to a difference (for example the seed 1044, a different `transform` callback). The cause is
        // open, thus the path stays a stop.
        assert!(
            limit > 0,
            "minimise (0x6f3730) of a subdiagram with no row (the slot 1928 of the members) is not in the slice"
        );
        let mut iteration = 0;
        let mut last_distance = NO_DISTANCE;
        loop {
            assert!(
                !self.user_abort(false),
                "the abort of minimise (0x6f3730) is not in the slice"
            );
            if self.check_convergence(s, &r, false) && self.check_minimised(s, &g, &x, last_distance, false) {
                break;
            }
            last_distance = self.minimum_distance(s);
            // `new_parameter_equation` (slot 544) gives 0 for the four row classes of the port.
            if self.subdiagram_pre_iteration_check(s) {
                let residual = self.residuals(s, &mut r);
                self.subdiagram_derivatives(s, &mut j, &mut limits);
                merit = self.minimum_derivatives(s, &mut g, &j, &lambda) + residual;
            }
            self.second_derivatives(s, &mut h, &mut limits, &lambda);
            assert!(
                s.n <= REDUCED_LIMIT,
                "the reduced system of minimise (0x6f3730) for more than 200 unknowns is not in the slice"
            );
            let k = form_l2_lhs(&j, &h, n);
            let rhs = form_l2_rhs(&g, &r);
            // The copy v307 of K goes to `DCM2_solve_degenerate_linear` (0x681e60) with the globals +96 and +104. A
            // failed solve does not change x.
            let res = self.globals.resolutions;
            // Measured with `gdb` in the CAD model 1168: the x of each degenerate solve (7 solves of two last chances,
            // 24 and 16 values) agrees in bits with the original.
            let solved = (!s.flag_359 && {
                self.solve_general_linear_line(k.rows(), k.cols());
                let outcome = maths_frustum_solve_general_linear(&k, &rhs, &mut x, None, None);
                self.note_maths_frustum(s, outcome.used_lapack);
                outcome.solved
            }) || {
                // `DCM2_solve_degenerate_linear` (0x681e60) calls `form_nr_svd`, which takes a journal line number,
                // under the test of `DCM2_matrix_rank`.
                self.maths_frustum_svd_line(&k);
                let outcome = solve_degenerate_linear(&k, &rhs, &mut x, res.angular, res.relative, None, None);
                self.note_maths_frustum(s, outcome.used_lapack);
                outcome.solved
            };
            if !solved {
                // LABEL_89: `jiggle_and_restart(1.0, true)` at the first iteration, else the end of `minimise`.
                if iteration != 0 {
                    return self.minimise_end(s, (&r, &g, &x), last_distance, merit, false);
                }
                let _ = self.jiggle_and_restart(s, 1.0, true);
                lambda.fill(1.0);
                let residual = self.residuals(s, &mut r);
                self.subdiagram_derivatives(s, &mut j, &mut limits);
                last_distance = NO_DISTANCE;
                merit = self.minimum_derivatives(s, &mut g, &j, &lambda) + residual;
            } else {
                scale_step(&mut x, &limits);
                if self.check_step(s, &mut x, false) {
                    let vectors = (&mut r[..], &mut j, &mut limits[..], &mut g[..]);
                    match self.minimise_trial_steps(s, &mut x, &mut lambda, vectors, merit) {
                        Ok(value) => merit = value,
                        Err(last) => {
                            // The fifth rejected trial (0x6f525a): v231 = 60, thus LABEL_124 goes to LABEL_73 as at the
                            // limit. The residual is `minsd(v53, v238)` (0x6f447b), with v53 the merit of the last
                            // trial.
                            let residual = if last < merit { last } else { merit };
                            return self.minimise_end(s, (&r, &g, &x), last_distance, residual, true);
                        }
                    }
                } else if self.post_iteration_check(s, &x, false, false) {
                    let residual = self.residuals(s, &mut r);
                    self.subdiagram_derivatives(s, &mut j, &mut limits);
                    merit = residual + self.minimum_derivatives(s, &mut g, &j, &lambda);
                }
            }
            iteration += 1;
            if iteration == limit {
                return self.minimise_end(s, (&r, &g, &x), last_distance, merit, true);
            }
        }
        Self::minimise_last_chance_cost(s);
        self.compute_succeeded(s, false);
        self.delete_rows(s);
        // The result 3 writes v53 = v238 (0x6f4192), thus `minsd(v53, v238)` is the merit.
        MinimiseResult {
            status: 3,
            residual: merit,
            done: true,
        }
    }

    /// Slot 4 of a last chance at LABEL_123 and LABEL_328 of `minimise` (0x6f54c2): `update_last_chance_cost(2)`
    /// (0x67d240) adds `2·n·m·m` (`imul` of dwords) to the cost +26064. The base slot 4 does nothing. O(1).
    fn minimise_last_chance_cost(s: &mut Subdiagram) {
        if s.last_chance {
            let cost = 2_i32.wrapping_mul(s.n).wrapping_mul(s.m).wrapping_mul(s.m);
            s.last_chance_cost = s.last_chance_cost.wrapping_add(cost);
        }
    }

    /// The end of `minimise` (0x6f3730) with no result 3: at the limit of 60 iterations or after the fifth rejected
    /// trial (`at_limit`, 0x6f43f8, LABEL_124, and LABEL_73), or after a failed solve in an iteration after the first
    /// one (LABEL_89 and LABEL_122). The residual is `minsd(v53, v238)`: the merit v238 (v53 = v238), or after the
    /// fifth rejected trial the smaller of the merit of the last trial and v238. O(n + m + members).
    ///
    /// 1. Slot 4 ([`Self::minimise_last_chance_cost`]). The original calls it after the strict tests of a failed
    ///    solve, but the tests do not read the cost.
    /// 2. At the limit only: [`Self::update_inequalities`] with `false`. The result 2 goes to LABEL_75.
    /// 3. The strict [`Self::check_convergence`] and the strict [`Self::check_minimised`] with the last distance give
    ///    `compute_succeeded(true)` and the result 2 (LABEL_324).
    /// 4. Else LABEL_75: slot 241 (`reset_geometry_transform(true)`) of each member from the record 0, and the result
    ///    0.
    ///
    /// Then the rows go, as for the result 3.
    ///
    /// Measured with `gdb` in the CAD model 5395 (step 22): the `minimise` of a last chance (drag mode 1) gets to the
    /// limit and gives 0.
    fn minimise_end(
        &mut self,
        s: &mut Subdiagram,
        (r, g, x): (&[f64], &[f64], &[f64]),
        last_distance: f64,
        residual: f64,
        at_limit: bool,
    ) -> MinimiseResult {
        Self::minimise_last_chance_cost(s);
        // LABEL_73: the result 1 (a row changed) gives new residuals, and the result 2 the status 0.
        let updated = if at_limit {
            self.update_inequalities(s, r, false)
        } else {
            0
        };
        let new_residuals;
        let r = if updated == 1 {
            // The vector r (16 values in the object) keeps the size of the old row count: `update_inequalities` does not
            // resize it, and `residuals` (0x75e3e0) clears only that size, then writes the residual of each active row
            // at its row number, also beyond the size. `check_convergence` reads r at the row numbers. The ineq models
            // of the seeds 1006, 1065, 3762, and 3978 add an inequality row here in a last chance.
            let mut v = r.to_vec();
            let rows = usize::try_from(s.m).expect("m is not negative");
            if v.len() < rows {
                v.resize(rows, 0.0);
            }
            let _ = self.residuals(s, &mut v);
            new_residuals = v;
            &new_residuals[..]
        } else {
            r
        };
        let too_many_rows = updated == super::ie_tracker::TOO_MANY_ROWS;
        let converged =
            !too_many_rows && self.check_convergence(s, r, true) && self.check_minimised(s, g, x, last_distance, true);
        let status = if converged {
            self.compute_succeeded(s, true);
            2
        } else {
            let members: Vec<_> = s.g.iter().map(|record| record.node).collect();
            for node in members {
                self.reset_geometry_transform(node);
            }
            0
        };
        self.delete_rows(s);
        MinimiseResult {
            status,
            residual,
            done: true,
        }
    }

    /// The trial steps of `minimise` (0x6f41a8 to 0x6f43b1) after `check_step` accepts the step. The result is `Ok`
    /// with the new merit v238, or `Err` with the merit v53 of the fifth rejected trial. O(trials · (n + m·k)).
    ///
    /// Each trial: [`Self::modify_geometries`] with x, λ_i = λ_i + x_(n+i), the residuals, the derivatives, and the
    /// merit `minimum_derivatives + Σr²`. A merit that is not more than 100.0, or not more than 10 times the last merit
    /// (`comisd` and `jbe`, thus a NaN is accepted), ends the trials. Then `post_iteration_check(x, false, true)` can
    /// ask for new values. Else x gets −0.5 at the first trial and 0.5 after that. After the fifth rejected trial (x
    /// has the factor 0.5 again), `minimise` ends as at the limit of 60 iterations (0x6f525a), with r, J, g, and λ of
    /// the last trial.
    ///
    /// Measured with `gdb` in the CAD models 19497 and 11724: the fifth rejected trial ends 10 calls of `minimise`,
    /// each with the result 0. The result and the bits of the residual of each of the 26 calls of the two models agree
    /// with the original.
    ///
    /// # Panics
    ///
    /// For a new parameter equation (the step data of `modify_geometries`).
    fn minimise_trial_steps(
        &mut self,
        s: &mut Subdiagram,
        x: &mut [f64],
        lambda: &mut [f64],
        (r, j, limits, g): (&mut [f64], &mut Matrix, &mut [f64], &mut [f64]),
        merit: f64,
    ) -> Result<f64, f64> {
        let n = g.len();
        let mut trial = 1;
        loop {
            self.modify_geometries(s, x);
            for (l, xi) in lambda.iter_mut().zip(&x[n..]) {
                *l += xi;
            }
            let residual = self.residuals(s, r);
            self.subdiagram_derivatives(s, j, limits);
            let value = self.minimum_derivatives(s, g, j, lambda) + residual;
            if branch::jbe(value, MERIT_LIMIT) || branch::jbe(value, MERIT_FACTOR * merit) {
                if self.post_iteration_check(s, x, false, true) {
                    let residual = self.residuals(s, r);
                    self.subdiagram_derivatives(s, j, limits);
                    return Ok(self.minimum_derivatives(s, g, j, lambda) + residual);
                }
                return Ok(value);
            }
            let factor = if trial == 1 { -0.5 } else { 0.5 };
            for xi in x.iter_mut() {
                *xi *= factor;
            }
            if trial == LAST_TRIAL {
                return Err(value);
            }
            trial += 1;
        }
    }

    /// `DCM2_subdiagram::pre_iteration_check()` (0x75a310): the OR of slot 320 of each row of the list +304. Slot 320
    /// is 0x6cf240 (`xor eax, eax`) for a dimension row, a radius row, and a `DCM2_pp_on_l_row`, and
    /// [`Self::singular_pre_iteration_check`] (0x6d3570) for a singular tangent row. O(m).
    #[must_use]
    pub fn subdiagram_pre_iteration_check(&self, s: &Subdiagram) -> bool {
        s.rows.iter().rev().fold(false, |any, row| {
            any | (row.singular.is_some() && self.singular_pre_iteration_check(s, row))
        })
    }

    /// `DCM2_subdiagram::min_row()` (0x6f2ef0): the head of the list +336. O(1).
    ///
    /// # Panics
    ///
    /// For a subdiagram with no minimum row.
    fn min_row(s: &Subdiagram) -> &MatrixRow {
        s.min_rows
            .last()
            .expect("min_row (0x6f2ef0) needs a row in the list +336")
    }

    /// The two ends of the minimum row, with the type test of the slice. O(1).
    ///
    /// # Panics
    ///
    /// For an end that is not a point: the circle centre of `write_derivative` and the sets of
    /// `convert_to_set_derivatives` are not in the slice.
    fn minimum_ends(&self, row: &MatrixRow) -> [Id<crate::system::nodes::GNode>; 2] {
        let d = row.d_node("the minimum row (0x6f2ef0)");
        let ends = self.d_ends(d);
        assert!(
            ends.iter()
                .all(|&g| self.geometry(g).kind == crate::model::kinds::GeometryKind::POINT),
            "a minimum row (0x6f2ef0) with an end that is not a point is not in the slice"
        );
        ends
    }

    /// `DCM2_dimension_row::minimum_distance()` (slot 312, 0x6d0380) of the minimum row: the square root of
    /// [`dm_minimum_residual`] of the two ends (the geometries of the g nodes, slot 169 `value(true)`). O(1).
    #[must_use]
    pub fn minimum_distance(&self, s: &Subdiagram) -> f64 {
        let [g1, g2] = self.minimum_ends(Self::min_row(s));
        let p = |g| position(&self.numeric_geometry(&NumericG::new(g)).value);
        d3u::maths::sqrt(dm_minimum_residual(p(g1), p(g2)))
    }

    /// `DCM2_subdiagram::check_minimised(g, x, last, strict)` (0x6f2de0). O(n + m).
    ///
    /// The tolerance is A (manager globals +96), or L (+88) with `strict`. The result is `true` with no row, if each
    /// multiplier step `|x_(n+i)|` is not more than the tolerance (`comisd` and `jbe`), if the tolerance is more than
    /// `|last − minimum_distance|` (`ja`), or if each `|g_i|` is not more than the tolerance.
    #[must_use]
    pub fn check_minimised(&self, s: &Subdiagram, g: &[f64], x: &[f64], last: f64, strict: bool) -> bool {
        let r = &self.globals.resolutions;
        let tolerance = if strict { r.linear } else { r.angular };
        let n = usize::try_from(s.n).unwrap_or(0);
        let m = usize::try_from(s.m).unwrap_or(0);
        if m == 0 || x[n..n + m].iter().all(|v| branch::jbe(v.abs(), tolerance)) {
            return true;
        }
        if tolerance > (last - self.minimum_distance(s)).abs() {
            return true;
        }
        g[..n].iter().all(|v| branch::jbe(v.abs(), tolerance))
    }

    /// `DCM2_subdiagram::minimum_derivatives(g, J, λ)` (0x6f3130): the gradient of the Lagrangian. The result is
    /// `Σ g_i²` in the order of the index. O(n·m).
    ///
    /// 1. The row number 0 of the minimum row becomes 0 (`set_row_number(0, 0)`, 0x6db790).
    /// 2. g = 0. A 1 × n matrix D gets slot 280 of the minimum row ([`Self::write_minimum_derivative`]) with
    ///    limits of the value L/A, which the function does not keep.
    /// 3. `deactivate_all` (0x6da250) and `activate_all` (0x6da230) of the list +304 write the byte +68 of each row
    ///    to 0 and then to 1. Only the dependence rows (+344) read the byte between the two calls: a dependence row
    ///    with the minimum row as a child (`has_ref`, 0x6db730) calls its slot 280 into D. The port stops there.
    /// 4. g_i = D(0, i). Then g_i = g_i − (Jᵀλ)_i, with each `(Jᵀλ)_i = Σ_k Jᵀ(i, k)·λ_k` from 0.0 in the order of k.
    #[must_use]
    pub fn minimum_derivatives(&self, s: &mut Subdiagram, g: &mut [f64], j: &Matrix, lambda: &[f64]) -> f64 {
        // `DCM2_dependence_row::has_ref(row, null)` (0x6db730): a child of a dependence row is the minimum row. Then
        // slot 280 of the dependence row writes into D with the byte +68 of the other rows clear.
        let minimum = ChildRow::Minimum(s.min_rows.len().saturating_sub(1));
        assert!(
            !s.dependence_rows
                .iter()
                .any(|d| d.children.iter().any(|c| c.row == minimum)),
            "DCM2_dependence_row::write_derivative (0x718cb0) of minimum_derivatives (0x6f3130) comes with task N.3 \
             (dependence row)"
        );
        let row = s
            .min_rows
            .last_mut()
            .expect("minimum_derivatives (0x6f3130) needs a row in the list +336");
        row.numbers[0] = 0;
        let n = usize::try_from(s.n).expect("n is not negative");
        let res = &self.globals.resolutions;
        let mut limits = vec![res.linear / res.angular; n];
        g.fill(0.0);
        let mut d = Matrix::zeros(1, n);
        self.write_minimum_derivative(s, Self::min_row(s), &mut d, &mut limits);
        for (i, gi) in g.iter_mut().enumerate() {
            *gi = d.get(0, i).expect("D is 1 x n");
        }
        let jt = j.transpose();
        let product: Vec<f64> = (0..jt.rows())
            .map(|i| {
                lambda
                    .iter()
                    .enumerate()
                    .fold(0.0, |sum, (k, l)| sum + jt.get(i, k).expect("in Jᵀ") * l)
            })
            .collect();
        if g.len() == product.len() {
            for (gi, p) in g.iter_mut().zip(&product) {
                *gi -= p;
            }
        }
        g.iter().fold(0.0, |sum, x| sum + x * x)
    }

    /// `DCM2_dimension_row::write_derivative(D, limits)` (slot 280, 0x709c50) of the minimum row. O(k).
    ///
    /// For each component with a row number of 0 or more: [`dm_minimum_derivatives`] of the two ends. The byte +379
    /// (`snap_special_case`) is clear. The effective type of a DISTANCE is not an angle, and the two ends are points,
    /// thus no centre derivative goes to 0. Then `write_derivative_terms` (0x708cb0) of the two ends, and
    /// [`Self::write_variable_derivative`] (0x7098d0) of the variable of the d node, as for each dimension row (the
    /// minimum path goes to LABEL_6 of 0x709c50). The minimum d node has no internal equal dimension.
    pub fn write_minimum_derivative(&self, s: &Subdiagram, row: &MatrixRow, d: &mut Matrix, limits: &mut [f64]) {
        let [g1, g2] = self.minimum_ends(row);
        let r1 = Self::numeric_record(s, g1).expect("each end of a row has a record");
        let r2 = Self::numeric_record(s, g2).expect("each end of a row has a record");
        let (ng1, ng2) = (self.numeric_geometry(r1), self.numeric_geometry(r2));
        let res = &self.globals.resolutions;
        for &number in &row.numbers {
            let Ok(number) = usize::try_from(number) else {
                continue;
            };
            let [d1, d2] = dm_minimum_derivatives(&ng1, &ng2, res.linear, res.angular);
            self.write_derivative_terms(s, r1, number, &d1, d, limits);
            self.write_derivative_terms(s, r2, number, &d2, d, limits);
            self.write_variable_derivative(s, self.v_variable_g(row.d), number, d);
        }
    }

    /// `DCM2_subdiagram::second_derivatives(H, limits, λ)` (0x6f2fb0): the Hessian of the objective. O(n²) for the
    /// zero, and O(k²) for the row.
    ///
    /// H becomes zero. The minimum row writes its terms (slot 288, [`Self::write_minimum_2nd_derivatives`]). With the
    /// byte +359 (the drag mode 2 of a last chance), each row of the list +304 from the head, and each of its
    /// components k with a row number i of 0 or more: an n × n matrix M becomes zero, slot 288 of the row writes its
    /// second derivatives of the component k into M with the same limits ([`Self::write_row_2nd_derivatives`]), and
    /// then H = H − M·λ_i (each entry: `H(a, b) − M(a, b)·λ_i`). The equation rows are in the same list: a linear
    /// equation writes nothing into M, and a non-linear equation writes its finite differences
    /// (`nl_write_2nd_derivatives`).
    ///
    /// # Panics
    ///
    /// Where [`Self::write_row_2nd_derivatives`] panics.
    pub fn second_derivatives(&mut self, s: &Subdiagram, h: &mut Matrix, limits: &mut [f64], lambda: &[f64]) {
        h.as_column_major_mut().fill(0.0);
        if let Some(row) = s.min_rows.last() {
            self.write_minimum_2nd_derivatives(s, row, h, limits);
        }
        if !s.flag_359 {
            return;
        }
        let n = usize::try_from(s.n).expect("n is not negative");
        let mut m = Matrix::zeros(n, n);
        for at in s.rows_from_head() {
            let index = match at {
                super::solve::RowAt::Matrix(index) => index,
                super::solve::RowAt::Equation(index) => {
                    // Slot 288 of the row of a linear equation is the base `DCM2_equation_row::write_2nd_derivatives`
                    // (0x703930), which does nothing. The row of a non-linear equation is
                    // `DCM2_nl_equation_row::write_2nd_derivatives` (0x703a90).
                    let Ok(number) = usize::try_from(s.nl_rows[index]) else {
                        continue;
                    };
                    m.as_column_major_mut().fill(0.0);
                    let e = s.equations[index];
                    if self.e_nodes[e].equation.kind == crate::system::e_node::EType::NON_LINEAR {
                        self.nl_write_2nd_derivatives(s, e, &mut m);
                    }
                    let l = lambda[number];
                    for (hv, mv) in h.as_column_major_mut().iter_mut().zip(m.as_column_major_mut().iter()) {
                        *hv -= mv * l;
                    }
                    continue;
                }
            };
            let row = &s.rows[index];
            for (k, &number) in row.numbers.iter().enumerate() {
                let Ok(number) = usize::try_from(number) else {
                    continue;
                };
                m.as_column_major_mut().fill(0.0);
                self.write_row_2nd_derivatives(s, row, k, &mut m, limits);
                let l = lambda[number];
                for (hv, mv) in h.as_column_major_mut().iter_mut().zip(m.as_column_major_mut().iter()) {
                    *hv -= mv * l;
                }
            }
        }
    }

    /// Slot 288 (`write_2nd_derivatives(M, limits, k, &flag)`) of a row of the list +304 for a component k. Only the
    /// star rows read k. The flag of the original has no reader in `second_derivatives`. O(k²).
    ///
    /// - A radius row: the base `DCM2_matrix_row::write_2nd_derivatives` (0x703930, slot 288 of the vtable
    ///   0xde9250), which does nothing.
    /// - A dimension row: `DCM2_dimension_row::write_2nd_derivatives` (0x704f80). The row is not the minimum row (the
    ///   list +336). An internal equal dimension (+288) of two concentric circles (the types 2 and 12, and
    ///   `DCM2_g_node::concentric`, 0x48d0f0) writes nothing. Each other d node gets [`dm_2nd_derivatives`] of its two
    ///   ends with the root `circle_root(1)` of the d node. Then `convert_to_set_2nd_derivatives` (0x704ce0) and
    ///   `convert_to_set_2nd_x_derivatives` (0x704ea0) do nothing for two ends that are not in a numerical set, and
    ///   `write_2nd_derivative_terms` (0x703550) for (g1, g1), (g2, g2), and (g1, g2). The step limits of the
    ///   two numeric geometries are those of the `zero_derivatives` of `dm_2nd_derivatives`.
    /// - A `DCM2_pp_on_l_row`: [`Self::write_pp_on_l_2nd_derivatives`].
    /// - A singular tangent row or a star row: the six blocks of [`Self::second_row_blocks`] in their order, with
    ///   `write_2nd_derivative_terms` and the step limits of `zero_derivatives` of the three numeric geometries.
    /// - A parametric row: [`Self::parametric_write_2nd_derivatives`] (0x706f30).
    /// - An equal derivative row: 0x704cb0 writes only the flag.
    /// - A parameter row: 0x703930 writes nothing.
    ///
    /// # Panics
    ///
    /// For an end in a numerical set (a record of the types 7 to 10: `dm_derivatives` and the set conversions), and
    /// for the panics of [`Self::second_row_blocks`] and [`Self::parametric_write_2nd_derivatives`].
    pub fn write_row_2nd_derivatives(
        &self,
        s: &Subdiagram,
        row: &MatrixRow,
        k: usize,
        m: &mut Matrix,
        limits: &mut [f64],
    ) {
        if row.parametric.is_some() {
            self.parametric_write_2nd_derivatives(s, row, k, m, limits);
            return;
        }
        // Slot 288 of an equal derivative row is 0x704cb0: the flag becomes 1, and no entry changes. Slot 288 of a
        // parameter row and of a scale row (0x703930) is empty.
        // Slot 288 of a loop row is the same 0x704cb0.
        if row.equal_derivative.is_some() || row.parameter.is_some() || row.scale.is_some() || row.loop_row.is_some() {
            return;
        }
        if let Some((g, blocks)) = self.second_row_blocks(s, row, k) {
            self.write_second_row_blocks(s, g, &blocks, m, limits);
            return;
        }
        let crate::system::nodes::VNode::D(d) = row.d else {
            return;
        };
        if let Some(pp) = &row.pp_on_l {
            self.write_pp_on_l_2nd_derivatives(s, d, pp, m, limits);
            return;
        }
        let [g1, g2] = self.d_ends(d);
        let r1 = Self::numeric_record(s, g1).expect("each end of a row has a record");
        let r2 = Self::numeric_record(s, g2).expect("each end of a row has a record");
        let in_set = |r: &NumericG| (7..=10).contains(&self.geometry(r.node).kind.0);
        assert!(
            !in_set(r1) && !in_set(r2),
            "the numerical set of DCM2_dimension_row::write_2nd_derivatives (0x704f80) is not in the slice"
        );
        // `dm_2nd_derivatives` writes terms only for the points, the circles, and the lines. The other types (a
        // pattern node, for example) give zero blocks, and their numeric geometries can have no value in the port.
        let valued = |g: Id<crate::system::nodes::GNode>| matches!(self.geometry(g).kind.0, 0 | 1 | 2 | 12);
        let circle = |g: Id<crate::system::nodes::GNode>| matches!(self.geometry(g).kind.0, 2 | 12);
        let skipped = !valued(g1)
            || !valued(g2)
            || (self.an_internal_equal_dimension(d) && circle(g1) && circle(g2) && self.concentric_classes(g1, g2));
        let [a, b, c] = if skipped {
            [
                Matrix::zeros(SECOND_SIDE, SECOND_SIDE),
                Matrix::zeros(SECOND_SIDE, SECOND_SIDE),
                Matrix::zeros(SECOND_SIDE, SECOND_SIDE),
            ]
        } else {
            let (ng1, ng2) = (self.numeric_geometry(r1), self.numeric_geometry(r2));
            let data = &self.d_nodes[d].data;
            let res = &self.globals.resolutions;
            let row_data = SecondRow {
                kind: data.kind.0,
                flags: data.flags,
                data_root: data.root(1),
                circle_root: self.d_nodes[d].circle_roots[1],
            };
            // The read of slot 52 of a line in the two branches of a point or a circle and a line: a callback for a
            // part child.
            let k = row_data.kind;
            let point_like = |t: i32| t == 0 || t == 2 || t == 12;
            if k == 0 || k == 6 || k == 7 {
                if point_like(ng1.kind()) && ng2.kind() == 1 {
                    self.record_line_reads(g2, &[crate::system::no_cache::LineRead::Direction]);
                } else if ng1.kind() == 1 && point_like(ng2.kind()) {
                    self.record_line_reads(g1, &[crate::system::no_cache::LineRead::Direction]);
                }
            }
            dm_2nd_derivatives(&ng1, &ng2, &row_data, res.relative)
        };
        let (l1, l2) = (self.record_step_limits(r1), self.record_step_limits(r2));
        self.write_2nd_derivative_terms((r1, &l1), (r1, &l1), true, &a, m, limits);
        self.write_2nd_derivative_terms((r2, &l2), (r2, &l2), true, &b, m, limits);
        self.write_2nd_derivative_terms((r1, &l1), (r2, &l2), false, &c, m, limits);
    }

    /// `DCM2_pp_on_l_row::write_2nd_derivatives(M, limits, k, &flag)` (slot 288, 0x706b90) of the d node `d` with the
    /// two points P1 (+72) and P2 (+80) and the line L (+88). O(1).
    ///
    /// `dm_ppd_on_l_2nd_derivatives` (0x3c5870) writes three 4 × 4 matrices: A (P1 with L), B (P2 with L), and C (L
    /// with L). With n = (d.y, −d.x) for the direction d of L (slot 52 with `(true, true)`), (a, b) = (−1, 1) for
    /// the root 1 of the data and (1, −1) otherwise, swapped by the bit 0x10000 of the data flags: A(0, 1) = n.x·a
    /// and A(1, 1) = a·n.y, B(0, 1) = n.x·b and B(1, 1) = b·n.y, then A and B get the division by the angle scale S
    /// of L (+40). C(1, 1) = ((a·(p1 − p2)) % d)/(S·S) with p1 and p2 the positions of the points (slot 169). The
    /// three geometries are not in a numerical set, thus the set conversions do nothing. Then
    /// `write_2nd_derivative_terms` (0x703550) for (P1, L), (P2, L), and (L, L).
    ///
    /// `dm_ppd_on_l_2nd_derivatives` does not call `zero_derivatives`. The port gives the step limits of
    /// `zero_derivatives` to the three numeric geometries, as for the other rows.
    ///
    /// # Panics
    ///
    /// For a geometry in a numerical set.
    pub fn write_pp_on_l_2nd_derivatives(
        &self,
        s: &Subdiagram,
        d: Id<crate::system::nodes::DNode>,
        pp: &super::pp_on_l::PpOnL,
        m: &mut Matrix,
        limits: &mut [f64],
    ) {
        let records = [pp.p1, pp.p2, pp.line].map(|g| {
            let record = Self::numeric_record(s, g).expect("each geometry of the row has a record");
            assert!(
                !(7..=10).contains(&self.geometry(record.node).kind.0),
                "the numerical set of DCM2_pp_on_l_row::write_2nd_derivatives (0x706b90) is not in the slice"
            );
            record
        });
        let ng = records.map(|r| self.numeric_geometry(r));
        let (p1, p2) = (position(&ng[0].value), position(&ng[1].value));
        self.record_line_reads(pp.line, &[crate::system::no_cache::LineRead::Direction]);
        let GeometryValue::Line { direction: dir, .. } = ng[2].value else {
            panic!("the line of a DCM2_pp_on_l_row (0x706b90) is a line")
        };
        let data = &self.d_nodes[d].data;
        let (mut a, mut b) = if data.root(1) == 1 { (-1.0, 1.0) } else { (1.0, -1.0) };
        if data.flags & crate::model::dimension::flags::NEGATE_POINT_DISTANCE != 0 {
            std::mem::swap(&mut a, &mut b);
        }
        let n = Vec2::new(dir.y, -dir.x);
        let scale = ng[2].angle_scale;
        let mut ma = Matrix::zeros(4, 4);
        let mut mb = Matrix::zeros(4, 4);
        let mut mc = Matrix::zeros(4, 4);
        let set = |m: &mut Matrix, i: usize, j: usize, v: f64| *m.get_mut(i, j).expect("the matrix is 4 x 4") = v;
        set(&mut ma, 0, 1, n.x * a);
        set(&mut ma, 1, 1, a * n.y);
        set(&mut mb, 0, 1, n.x * b);
        set(&mut mb, 1, 1, b * n.y);
        divide(&mut ma, scale);
        divide(&mut mb, scale);
        let value = ((p1 - p2) * a).dot(dir);
        set(&mut mc, 1, 1, value / (scale * scale));
        let res = &self.globals.resolutions;
        let l = ng.map(|g| zero_derivatives(&g, res.linear, res.angular).step_limits);
        let [r1, r2, rl] = records;
        self.write_2nd_derivative_terms((r1, &l[0]), (rl, &l[2]), false, &ma, m, limits);
        self.write_2nd_derivative_terms((r2, &l[1]), (rl, &l[2]), false, &mb, m, limits);
        self.write_2nd_derivative_terms((rl, &l[2]), (rl, &l[2]), true, &mc, m, limits);
    }

    /// `DCM2_dimension_row::write_2nd_derivatives(H, limits, 0, flag)` (slot 288, 0x704f80) of the minimum row. O(k²).
    ///
    /// [`dm_minimum_2nd_derivatives`] gives the three 7 × 7 matrices. The two ends are not in a numerical set. Then
    /// `write_2nd_derivative_terms` (0x703550) for (g1, g1), (g2, g2), and (g1, g2). The step limits of the two
    /// numeric geometries (+104) are those of the last `dm_minimum_derivatives`: `minimise` always calls
    /// `minimum_derivatives` after `derivatives`. Thus they are the limits of [`zero_derivatives`].
    pub fn write_minimum_2nd_derivatives(&self, s: &Subdiagram, row: &MatrixRow, h: &mut Matrix, limits: &mut [f64]) {
        let [g1, g2] = self.minimum_ends(row);
        let r1 = Self::numeric_record(s, g1).expect("each end of a row has a record");
        let r2 = Self::numeric_record(s, g2).expect("each end of a row has a record");
        let res = &self.globals.resolutions;
        let l1 = zero_derivatives(&self.numeric_geometry(r1), res.linear, res.angular).step_limits;
        let l2 = zero_derivatives(&self.numeric_geometry(r2), res.linear, res.angular).step_limits;
        let [a, b, c] = dm_minimum_2nd_derivatives();
        self.write_2nd_derivative_terms((r1, &l1), (r1, &l1), true, &a, h, limits);
        self.write_2nd_derivative_terms((r2, &l2), (r2, &l2), true, &b, h, limits);
        self.write_2nd_derivative_terms((r1, &l1), (r2, &l2), false, &c, h, limits);
    }

    /// The six `write_2nd_derivative_terms` (0x703550) of a singular tangent row or a star row: (g1, g1), (g2, g2),
    /// (g3, g3), (g1, g2), (g1, g3), and (g2, g3), in this order. A block with no rows is not written (the block (g3,
    /// g3) of a midstar row). The step limits of each numeric geometry (+104) are
    /// those of `zero_derivatives` (0x74f260), as for the dimension rows: L/A, and π/8 · L for the angle of a line
    /// or a linear pattern (the type of the numeric geometry of a pattern is the type of a line). O(k²).
    pub fn write_second_row_blocks(
        &self,
        s: &Subdiagram,
        g: [Id<crate::system::nodes::GNode>; 3],
        blocks: &[Matrix; 6],
        h: &mut Matrix,
        limits: &mut [f64],
    ) {
        let records = g.map(|x| Self::numeric_record(s, x).expect("each geometry of the row has a record"));
        let l = records.map(|r| self.record_step_limits(r));
        for ((a, b), block) in [(0, 0), (1, 1), (2, 2), (0, 1), (0, 2), (1, 2)].into_iter().zip(blocks) {
            // A midstar row (0x708670) writes no block (g3, g3): its block has no rows.
            if block.rows() == 0 {
                continue;
            }
            self.write_2nd_derivative_terms((records[a], &l[a]), (records[b], &l[b]), a == b, block, h, limits);
        }
    }

    /// The step limits of `zero_derivatives(L, A)` (0x74f260) of the numeric geometry of a record: L/A, and π/8 · L
    /// (the angle scale +40) for the component 1 of a line and of a linear pattern, and for the component 2 of an
    /// ellipse. The type is the type of the geometry (+24, `DCM2_numeric_geometry::type`), thus the function does not
    /// read the values. O(1).
    pub(super) fn record_step_limits(&self, r: &NumericG) -> [f64; COMPONENTS] {
        use crate::model::kinds::GeometryKind;
        let res = &self.globals.resolutions;
        let mut l = [res.linear / res.angular; COMPONENTS];
        match self.geometry(r.node).kind {
            GeometryKind::LINE | GeometryKind::LINEAR_PATTERN => l[1] = core::f64::consts::FRAC_PI_8 * r.angle_scale,
            GeometryKind::ELLIPSE => l[2] = core::f64::consts::FRAC_PI_8 * r.angle_scale,
            _ => {}
        }
        l
    }

    /// `DCM2_matrix_row::write_2nd_derivative_terms(H, limits, g1, g2, ng1, ng2, M)` (0x703550). O(k1·k2).
    ///
    /// For each free component i of the record of g1 (fixed type 0) with a column `c_i` less than the columns of H,
    /// and each free component j of the record of g2 with a column `c_j` less than the columns of H: `H(c_i, c_j) =
    /// M(i, j)`, and also `H(c_j, c_i)` if the two numeric geometries are different (`same` clear). If `|M(i, j)|` is
    /// more than A, the limit `c_j` becomes the step limit j of ng2 if it is more, and then the limit `c_i` the step
    /// limit i of ng1. The nodes have no offset base (slot 96).
    pub(super) fn write_2nd_derivative_terms(
        &self,
        (r1, l1): (&NumericG, &[f64; COMPONENTS]),
        (r2, l2): (&NumericG, &[f64; COMPONENTS]),
        same: bool,
        m: &Matrix,
        h: &mut Matrix,
        limits: &mut [f64],
    ) {
        let angular = self.globals.resolutions.angular;
        let column = |r: &NumericG, c: usize| usize::try_from(r.columns[c]).expect("a free component has a column");
        for (i, &limit1) in l1.iter().enumerate().take(self.n_freedoms(r1.node)) {
            if r1.fixed[i] != 0 {
                continue;
            }
            let ci = column(r1, i);
            if ci >= h.cols() {
                continue;
            }
            for (jj, &limit2) in l2.iter().enumerate().take(self.n_freedoms(r2.node)) {
                if r2.fixed[jj] != 0 {
                    continue;
                }
                let cj = column(r2, jj);
                if cj >= h.cols() {
                    continue;
                }
                let value = m.get(i, jj).expect("M is 7 x 7");
                *h.get_mut(ci, cj).expect("in H") = value;
                if !same {
                    *h.get_mut(cj, ci).expect("in H") = value;
                }
                if value.abs() > angular {
                    if limits[cj] > limit2 {
                        limits[cj] = limit2;
                    }
                    if limits[ci] > limit1 {
                        limits[ci] = limit1;
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::geometry::GeometryValue;
    use crate::system::nodes::{DNode, GNode, VNode};
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    /// The system, the subdiagram, the three g nodes, and the two d nodes of [`dragged_point`].
    type Model = (System<TestApp>, Subdiagram, [Id<GNode>; 3], [Id<DNode>; 2]);

    /// K (13 × 13, in the order of the columns) at the first solve of the first `minimise` of the step 85 of
    /// `c8_rectangle`: the `rdi` of the call of `solve_general_linear` at 0x6f3e66 (measured with `gdb`).
    const RECTANGLE_K: &str = concat!(
        "0000000000000000 0000000000000000 0000000000000000 0000000000000000 0000000000000000 0000000000000000 ",
        "0000000000000000 0000000000000000 bff0000000000000 bff0000000000000 bcaa79394c9e8a0a bcaa79394c9e8a0a ",
        "0000000000000000 0000000000000000 0000000000000000 0000000000000000 0000000000000000 0000000000000000 ",
        "0000000000000000 0000000000000000 0000000000000000 bcaa79394c9e8a0a bcaa79394c9e8a0a 3ff0000000000000 ",
        "3ff0000000000000 0000000000000000 0000000000000000 0000000000000000 4000000000000000 0000000000000000 ",
        "0000000000000000 0000000000000000 0000000000000000 0000000000000000 0000000000000000 0000000000000000 ",
        "0000000000000000 3caa79394c9e8a0a bff0000000000000 0000000000000000 0000000000000000 0000000000000000 ",
        "4000000000000000 0000000000000000 0000000000000000 0000000000000000 0000000000000000 0000000000000000 ",
        "0000000000000000 0000000000000000 bff0000000000000 bcaa79394c9e8a0a 0000000000000000 0000000000000000 ",
        "0000000000000000 0000000000000000 0000000000000000 0000000000000000 0000000000000000 0000000000000000 ",
        "bff0000000000000 0000000000000000 0000000000000000 0000000000000000 bff0000000000000 0000000000000000 ",
        "0000000000000000 0000000000000000 0000000000000000 0000000000000000 0000000000000000 0000000000000000 ",
        "400921fb54442d18 3ff41b2f769cf0e2 3cd4cad1b382eda2 c00921fb54442d18 3cc0a2415c68be1c bff41b2f769cf0dd ",
        "0000000000000000 0000000000000000 0000000000000000 0000000000000000 0000000000000000 0000000000000000 ",
        "0000000000000000 bff0000000000000 0000000000000000 0000000000000000 bff0000000000000 0000000000000000 ",
        "0000000000000000 0000000000000000 0000000000000000 0000000000000000 0000000000000000 0000000000000000 ",
        "400921fb54442d18 bff0000000000000 0000000000000000 0000000000000000 0000000000000000 0000000000000000 ",
        "0000000000000000 0000000000000000 bff0000000000000 bcaa79394c9e8a0a 0000000000000000 0000000000000000 ",
        "bff0000000000000 3ff41b2f769cf0e2 0000000000000000 0000000000000000 0000000000000000 0000000000000000 ",
        "0000000000000000 0000000000000000 0000000000000000 bff0000000000000 bcaa79394c9e8a0a 0000000000000000 ",
        "0000000000000000 0000000000000000 3cd4cad1b382eda2 0000000000000000 0000000000000000 0000000000000000 ",
        "0000000000000000 0000000000000000 0000000000000000 0000000000000000 bcaa79394c9e8a0a 3ff0000000000000 ",
        "0000000000000000 0000000000000000 0000000000000000 c00921fb54442d18 bff0000000000000 0000000000000000 ",
        "0000000000000000 0000000000000000 0000000000000000 0000000000000000 0000000000000000 bcaa79394c9e8a0a ",
        "3ff0000000000000 3caa79394c9e8a0a bff0000000000000 0000000000000000 3cc0a2415c68be1c 0000000000000000 ",
        "0000000000000000 0000000000000000 0000000000000000 0000000000000000 0000000000000000 0000000000000000 ",
        "0000000000000000 0000000000000000 bff0000000000000 bcaa79394c9e8a0a bff0000000000000 bff41b2f769cf0dd ",
        "0000000000000000 0000000000000000 0000000000000000 0000000000000000 0000000000000000 0000000000000000 ",
        "0000000000000000",
    );

    /// The right side (`rsi`, its data at +128) of the same solve.
    const RECTANGLE_RHS: &str = concat!(
        "0000000000000000 0000000000000000 bf563ff7e5578000 bf6d3540c85cb000 0000000000000000 0000000000000000 ",
        "0000000000000000 0000000000000000 bc752dc7707ed4d5 0000000000000000 bcd08bc3cfe31646 0000000000000000 ",
        "bcbbcc15c3a67758",
    );

    /// The solution x of the same solve, at 0x6f3e6b.
    const RECTANGLE_X: &str = concat!(
        "8000000000000000 3f5557d82414adca bf41131350108b07 3f5557d82414adcb 3f31131350107c76 3f2b2cc85a6c06ab ",
        "3f4557d824149d3f bf4f75a2912008cd 3f63a9859ab40584 bf63a9859ab40584 3f4f75a2912008cd bf4f75a2912008cf ",
        "bf63a9859ab40584",
    );

    /// The values of a dump of hexadecimal bits.
    fn values(bits: &str) -> Vec<f64> {
        bits.split_whitespace()
            .map(|x| f64::from_bits(u64::from_str_radix(x, 16).expect("hexadecimal bits")))
            .collect()
    }

    /// The bits of values.
    fn bits(values: &[f64]) -> Vec<u64> {
        values.iter().map(|x| x.to_bits()).collect()
    }

    /// The first solve of `c8_rectangle` (n = 7, m = 6): H and J of K, and g and r of the right side, give the measured
    /// K and right side again, and the solve gives the measured x in bits.
    #[test]
    fn the_first_solve_of_the_rectangle_agrees_with_the_original() {
        let (n, m) = (7, 6);
        let k = Matrix::from_column_major(n + m, n + m, values(RECTANGLE_K));
        let rhs = values(RECTANGLE_RHS);
        let h = Matrix::from_column_major(n, n, (0..n * n).map(|i| k.get(i % n, i / n).expect("in K")).collect());
        let j = Matrix::from_column_major(
            m,
            n,
            (0..m * n).map(|i| -k.get(n + i % m, i / m).expect("in K")).collect(),
        );
        let r: Vec<f64> = rhs[n..].iter().map(|x| -x).collect();
        assert_eq!(
            bits(form_l2_lhs(&j, &h, n).as_column_major()),
            bits(k.as_column_major())
        );
        assert_eq!(bits(&form_l2_rhs(&rhs[..n], &r)), bits(&rhs));
        let mut x = vec![1.0; n + m];
        assert!(maths_frustum_solve_general_linear(&k, &rhs, &mut x, None, None).solved);
        assert_eq!(bits(&x), bits(&values(RECTANGLE_X)));
    }

    /// The fixed line 1 (y = 0), the free point 2 at (1, 2), and the fixed point 3 at (3, 3). The DISTANCE 10 of 1.5
    /// joins 2 and 1, and the DISTANCE 11 of 0.0 joins 2 and 3 and is a minimum d node. The subdiagram of the point 2
    /// has the order of `seek_numerical`.
    fn dragged_point() -> Model {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Line([0.0, 0.0], [1.0, 0.0])),
            (2, Shape::Point([1.0, 2.0])),
            (3, Shape::Point([3.0, 3.0])),
        ]);
        app.dimensions
            .extend([(10, (DType::Distance, 1.5)), (11, (DType::Distance, 0.0))]);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<Id<GNode>> = (1..=3)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        let d10 = s.add_d(AppPtr::from_addr(10), g[1], g[0]).expect("a distance");
        let d11 = s.add_d(AppPtr::from_addr(11), g[1], g[2]).expect("a distance");
        s.fix(g[0]);
        s.fix(g[2]);
        s.minimum_d_nodes.insert(d11);
        let main = s.main;
        assert!(s.evaluate_prepare(main, 1, &[]));
        let mut sub = Subdiagram::new(g[1], false);
        s.collect_members(&mut sub);
        s.estimate_size(&mut sub);
        s.re_order_nodes(&mut sub);
        (s, sub, [g[0], g[1], g[2]], [d10, d11])
    }

    /// The minimum of the distance from (3, 3) on the line y = 1.5 is (3, 1.5). The minimum row goes to the list +336
    /// and adds nothing to m. The loop converges with the result 3.
    #[test]
    fn minimise_moves_the_point_to_the_nearest_position() {
        let (mut s, mut sub, [_, p2, p3], [_, d11]) = dragged_point();
        let main = s.main;
        s.init_numerics(&mut sub);
        assert!(sub.minimum, "init_numerics sets the byte +356 for the minimum d node");
        let result = s.minimise(main, &mut sub);
        assert_eq!(result.status, 3);
        assert!(result.done && result.residual < 1e-12);
        assert_eq!((sub.n, sub.m), (2, 1));
        assert_eq!(sub.min_rows.len(), 1);
        assert_eq!(sub.min_rows[0].d, VNode::D(d11));
        assert!(sub.rows.is_empty(), "minimise deletes the rows of the list +304");
        let p = position(&s.numeric_geometry(&NumericG::new(p2)).value);
        assert!(
            (p.x - 3.0).abs() < 1e-9 && (p.y - 1.5).abs() < 1e-9,
            "the point is at {p:?}"
        );
        assert!((s.minimum_distance(&sub) - 1.5).abs() < 1e-9);
        let q = position(&s.numeric_geometry(&NumericG::new(p3)).value);
        assert_eq!((q.x, q.y), (3.0, 3.0));
    }

    /// Slot 4 of a last chance (`update_last_chance_cost(2)`) adds `2·n·m·m` to the cost, and the base slot 4 adds
    /// nothing. A minimum d node is satisfied also far from its value (slot 122 goes to LABEL_20 of 0x40f150).
    #[test]
    fn a_last_chance_minimise_adds_its_cost_and_a_minimum_is_satisfied() {
        let (s, mut sub, [_, p2, _], [d10, d11]) = dragged_point();
        (sub.n, sub.m) = (13, 11);
        System::<TestApp>::minimise_last_chance_cost(&mut sub);
        assert_eq!(sub.last_chance_cost, 0);
        let mut lc = Subdiagram::new_last_chance(p2);
        (lc.n, lc.m, lc.last_chance_cost) = (13, 11, 1620);
        System::<TestApp>::minimise_last_chance_cost(&mut lc);
        assert_eq!(lc.last_chance_cost, 1620 + 3146);
        assert!(
            s.d_node_satisfied(d11),
            "the minimum d node of 0.0 joins (1, 2) and (3, 3)"
        );
        assert!(
            !s.d_node_satisfied(d10),
            "the point is at the distance 2 from the line, not 1.5"
        );
    }

    /// The gradient of the Lagrangian and the Hessian of the objective at the start: g = 2(p2 − p3) − Jᵀλ with λ = 0,
    /// and H = 2I on the two unknowns of the point. The fixed partner writes nothing.
    #[test]
    fn the_derivatives_of_the_minimum_row() {
        let (mut s, mut sub, ..) = dragged_point();
        let main = s.main;
        let (processed, _) = s.process_for_compute(main, &mut sub, false, false, false);
        assert!(processed && sub.min_rows.len() == 1);
        let (n, m) = (2, 1);
        let mut j = Matrix::zeros(m, n);
        let mut limits = vec![0.0; n];
        s.subdiagram_derivatives(&sub, &mut j, &mut limits);
        let mut g = vec![0.0; n];
        let sum = s.minimum_derivatives(&mut sub, &mut g, &j, &[0.0]);
        assert_eq!(g, [-4.0, -2.0]);
        assert_eq!(sum, 20.0);
        assert_eq!(sub.min_rows[0].numbers, [0]);
        // With λ = 1, the row of the distance to the line (dy = 1) gives g = (−4, −2 − 1).
        let sum = s.minimum_derivatives(&mut sub, &mut g, &j, &[1.0]);
        assert_eq!((g[0], sum), (-4.0, 16.0 + g[1] * g[1]));
        let mut h = Matrix::from_column_major(n, n, vec![9.0; n * n]);
        s.second_derivatives(&sub, &mut h, &mut limits, &[0.0]);
        assert_eq!(h.as_column_major(), &[2.0, 0.0, 0.0, 2.0]);
        assert!(s.check_minimised(&sub, &[0.0, 0.0], &[0.0, 0.0, 5.0], 0.0, false));
        assert!(!s.check_minimised(&sub, &[1.0, 0.0], &[0.0, 0.0, 5.0], -100.0, false));
        let distance = s.minimum_distance(&sub);
        assert!(s.check_minimised(&sub, &[1.0, 0.0], &[0.0, 0.0, 5.0], distance, true));
        assert!(!s.subdiagram_pre_iteration_check(&sub));
        assert_eq!(s.update_inequalities(&mut sub, &[], false), 0);
        assert_eq!(sub.m, 1);
        // The simplex tracker (+372) keeps m and does not compare it with n.
        sub.m = 9;
        sub.linear_inequalities = true;
        assert_eq!(s.update_inequalities(&mut sub, &[], false), 0);
        assert_eq!(sub.m, 9);
        sub.linear_inequalities = false;
        assert_eq!(
            s.update_inequalities(&mut sub, &[], false),
            i32::from(sub.m_156 > sub.n) * 2
        );
        assert_eq!(sub.m, sub.m_156);
        assert!(s.prune_equivalences(&mut sub).is_empty());
    }

    /// `prune_equivalences` (0xab2720) collects the d nodes of the types 2, 4, and 5 whose two ends have different
    /// owners of the component 0, the last candidate first. With the type 4, the two distances become candidates,
    /// and they join different owner pairs, thus no record is a duplicate.
    #[test]
    fn prune_equivalences_collects_the_candidates() {
        let (mut s, mut sub, _, [d10, d11]) = dragged_point();
        let main = s.main;
        let (processed, _) = s.process_for_compute(main, &mut sub, false, false, false);
        assert!(processed);
        s.d_nodes[d10].kind = crate::model::kinds::ConstraintKind(4);
        assert_eq!(s.prune_equivalences(&mut sub), [d10]);
        s.d_nodes[d11].kind = crate::model::kinds::ConstraintKind(4);
        assert_eq!(s.prune_equivalences(&mut sub), [d11, d10]);
        assert!(sub.v.iter().all(|r| !r.duplicate));
    }

    /// Make a numeric point.
    fn point(x: f64, y: f64) -> NumericGeometry {
        NumericGeometry {
            value: GeometryValue::Point {
                position: Vec2::new(x, y),
            },
            fixed_radius: false,
            reference: Vec2::ZERO,
            angle_scale: 1.0,
            reversed: false,
        }
    }

    #[test]
    fn the_minimum_residual_and_its_derivatives() {
        assert_eq!(dm_minimum_residual(Vec2::new(4.0, 3.0), Vec2::new(1.0, -1.0)), 25.0);
        let [d1, d2] = dm_minimum_derivatives(&point(4.0, 3.0), &point(1.0, -1.0), 1e-8, 1e-11);
        assert_eq!(&d1.values[..2], &[6.0, 8.0]);
        assert_eq!(&d2.values[..2], &[-6.0, -8.0]);
        assert_eq!(d1.step_limits, [1e-8 / 1e-11; COMPONENTS]);
        let [a, b, c] = dm_minimum_2nd_derivatives();
        assert_eq!(
            (a.get(0, 0), a.get(1, 1), a.get(0, 1), a.get(2, 2)),
            (Some(2.0), Some(2.0), Some(0.0), Some(0.0))
        );
        assert_eq!(b.get(1, 1), Some(2.0));
        assert_eq!((c.get(0, 0), c.get(1, 1)), (Some(-2.0), Some(-2.0)));
    }

    /// The DISTANCE of two points (3, 4) and (0, 0) with a minimum-distance root: A is (I − v·vᵀ/v²)/|v| with the
    /// sign −1 off the diagonal, B is A, and C is −A. A COINCIDENT of two points writes nothing.
    #[test]
    fn the_second_derivatives_of_a_point_distance() {
        let row = SecondRow {
            kind: 0,
            flags: 0,
            data_root: 0,
            circle_root: 0,
        };
        let [a, b, c] = dm_2nd_derivatives(&point(3.0, 4.0), &point(0.0, 0.0), &row, 1e-14);
        let a00 = ((1.0 - 3.0 * 3.0 / 25.0) * 1.0) / 5.0;
        let a01 = ((-4.0 * 3.0) / 25.0) / 5.0;
        let a11 = ((1.0 - 4.0 * 4.0 / 25.0) * 1.0) / 5.0;
        for (i, j, value) in [(0, 0, a00), (0, 1, a01), (1, 0, a01), (1, 1, a11)] {
            assert_eq!(a.get(i, j), Some(value));
            assert_eq!(b.get(i, j), Some(value));
            assert_eq!(c.get(i, j), Some(-value));
        }
        assert_eq!(a.get(2, 2), Some(0.0));
        let coincident = SecondRow { kind: 6, ..row };
        let [a, ..] = dm_2nd_derivatives(&point(3.0, 4.0), &point(0.0, 0.0), &coincident, 1e-14);
        assert_eq!(a.get(0, 0), Some(0.0));
        // Two points nearer than 10ε write nothing.
        let [a, ..] = dm_2nd_derivatives(&point(0.0, 0.0), &point(0.0, 0.0), &row, 1e-14);
        assert_eq!(a.get(0, 0), Some(0.0));
    }

    /// A point and a line: C(0, 1) and C(1, 1) are σ·d divided by the angle scale, and B(1, 1) is ((−σ)·(p − r)) %
    /// (d.y, −d.x) divided by the square of the angle scale.
    #[test]
    fn the_second_derivatives_of_a_point_and_a_line() {
        let line = NumericGeometry {
            value: GeometryValue::Line {
                point: Vec2::ZERO,
                direction: Vec2::new(0.6, 0.8),
            },
            fixed_radius: false,
            reference: Vec2::new(1.0, 0.0),
            angle_scale: 2.0,
            reversed: false,
        };
        let row = SecondRow {
            kind: 0,
            flags: 0,
            data_root: 0,
            circle_root: 0,
        };
        let [a, b, c] = dm_2nd_derivatives(&point(3.0, 4.0), &line, &row, 1e-14);
        assert_eq!((c.get(0, 1), c.get(1, 1)), (Some(0.6 / 2.0), Some(0.8 / 2.0)));
        let u = Vec2::new(2.0, 4.0) * -1.0;
        assert_eq!(b.get(1, 1), Some(u.dot(Vec2::new(0.8, -0.6)) / 4.0));
        assert_eq!(a.get(1, 1), Some(0.0));
        // The line first: A(1, 1), and C(1, 0) and C(1, 1).
        let [a, _, c] = dm_2nd_derivatives(&line, &point(3.0, 4.0), &row, 1e-14);
        assert_eq!(a.get(1, 1), Some(u.dot(Vec2::new(0.8, -0.6)) / 4.0));
        assert_eq!((c.get(1, 0), c.get(1, 1)), (Some(0.6 / 2.0), Some(0.8 / 2.0)));
    }

    #[test]
    fn form_l2_gives_the_lagrange_system() {
        // J = [[1, 0], [0, -2], [3, 0]] (m = 3, n = 2), H = [[2, 0], [0, 2]].
        let j = Matrix::from_row_major(3, 2, &[1.0, 0.0, 0.0, -2.0, 3.0, 0.0]);
        let h = Matrix::from_row_major(2, 2, &[2.0, 0.0, 0.0, 2.0]);
        let k = form_l2_lhs(&j, &h, 2);
        let expected: [[f64; 5]; 5] = [
            [2.0, 0.0, -1.0, 0.0, -3.0],
            [0.0, 2.0, 0.0, 2.0, 0.0],
            [-1.0, 0.0, 0.0, 0.0, 0.0],
            [0.0, 2.0, 0.0, 0.0, 0.0],
            [-3.0, 0.0, 0.0, 0.0, 0.0],
        ];
        for (i, row) in expected.iter().enumerate() {
            for (c, &e) in row.iter().enumerate() {
                let value = k.get(i, c).expect("in K");
                assert_eq!(value.to_bits(), e.to_bits(), "K({i}, {c})");
            }
        }
        let rhs = form_l2_rhs(&[1.5, -2.5], &[0.25, 0.0, -1.0]);
        let bits: Vec<u64> = rhs.iter().map(|x| x.to_bits()).collect();
        let expected: Vec<u64> = [1.5, -2.5, -0.25, 0.0, 1.0].iter().map(|x: &f64| x.to_bits()).collect();
        assert_eq!(bits, expected);
    }

    #[test]
    fn the_step_gets_the_scale_of_the_first_n_entries() {
        let mut x = vec![4.0, -1.0, 8.0];
        scale_step(&mut x, &[2.0, 10.0]);
        assert_eq!(x, [2.0, -0.5, 4.0]);
        let mut y = vec![1.0, 1.0, 100.0];
        scale_step(&mut y, &[2.0, 10.0]);
        assert_eq!(y, [1.0, 1.0, 100.0]);
        // `comisd` with `jbe`: a NaN entry is not more than its limit, thus the factor stays 1.1.
        let mut z = vec![f64::NAN, 3.0];
        scale_step(&mut z, &[2.0]);
        assert!(z[0].is_nan() && z[1] == 3.0);
    }
}
