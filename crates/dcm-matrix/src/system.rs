//! The solvers of square systems: `linear_system_1x1`, `linear_system_2x2`, `linear_system_nxn`, and `lu_solver`.
//!
//! Each solver gives the solution of `A x = -b`. The first three solvers take the matrix in row order,
//! as `matrix_raw_row_major` (0x6be030) gives it. `lu_solver` takes a [`Matrix`] in column order.
//!
//! The functions take slices, in the order of the fields of the original objects: the size, the
//! matrix, the right-hand side, and the solution. Thus a differential test can give the same buffers
//! to the original and to this crate.

use crate::ops::maxsd;
use crate::{Matrix, TINY, ZERO_TOLERANCE};

/// Solve one equation `a x = -b`: `linear_system_1x1::solve` (0x6bb750).
///
/// The function fails if `|a| < 10ε`. A NaN in `a` does not cause a failure. If the function fails,
/// it does not change `x`.
///
/// # Panics
///
/// If `a`, `b`, or `x` is empty.
#[must_use]
pub fn solve_1x1(a: &[f64], b: &[f64], x: &mut [f64]) -> bool {
    let (a, b) = (a[0], b[0]);
    if ZERO_TOLERANCE > a.abs() {
        return false;
    }
    x[0] = -b / a;
    true
}

/// Solve two equations `A x = -b`: `linear_system_2x2::solve` (0x6bb7a0).
///
/// `a` holds the matrix in row order. The function divides the matrix by its largest absolute value
/// `s`, and fails if `s < 10ε`. Then it applies Cramer's rule to the scaled matrix `S`, with the
/// determinant `det(S) * s`. It fails if the absolute value of that determinant is less than 10ε.
/// If the function fails, it does not change `x`.
///
/// # Panics
///
/// If `a` has fewer than 4 values, or `b` or `x` has fewer than 2 values.
#[must_use]
pub fn solve_2x2(a: &[f64], b: &[f64], x: &mut [f64]) -> bool {
    let (a00, a01, a10, a11) = (a[0], a[1], a[2], a[3]);
    // The original applies `maxsd` in this sequence. Thus it ignores a NaN.
    let mut scale = maxsd(a00.abs(), 0.0);
    scale = maxsd(a01.abs(), scale);
    scale = maxsd(a10.abs(), scale);
    scale = maxsd(a11.abs(), scale);
    if ZERO_TOLERANCE > scale {
        return false;
    }
    let (s00, s01, s10, s11) = (a00 / scale, a01 / scale, a10 / scale, a11 / scale);
    let det = (s00 * s11 - s10 * s01) * scale;
    if ZERO_TOLERANCE > det.abs() {
        return false;
    }
    let (b0, b1) = (b[0], b[1]);
    x[0] = -(s11 * b0 - s01 * b1) / det;
    x[1] = -(s00 * b1 - s10 * b0) / det;
    true
}

/// The LU factors of `P A` with scaled partial pivots: the state of `linear_system_nxn` after
/// `plu_factorise` (0x6bba90).
#[derive(Clone, PartialEq, Debug)]
pub struct PluFactors {
    n: usize,
    lu: Vec<f64>,
    pivots: Vec<usize>,
}

impl PluFactors {
    /// Return the number of unknowns.
    #[must_use]
    pub const fn n(&self) -> usize {
        self.n
    }

    /// Return the factors in row order. `L` is below the diagonal, with a unit diagonal that the
    /// array does not hold. `U` is on and above the diagonal.
    #[must_use]
    pub fn lu(&self) -> &[f64] {
        &self.lu
    }

    /// Return the pivot rows. At step `k`, the factorisation swapped row `k` and row `pivots[k]`.
    #[must_use]
    pub fn pivots(&self) -> &[usize] {
        &self.pivots
    }

    /// Solve `A x = -b` with the factors: the second half of `linear_system_nxn::solve` (0x6bc0d0).
    ///
    /// O(n²).
    ///
    /// # Panics
    ///
    /// If `b` or `x` has fewer than `n` values.
    pub fn solve(&self, b: &[f64], x: &mut [f64]) {
        let n = self.n;
        let lu = &self.lu;
        x[..n].copy_from_slice(&b[..n]);
        // The forward substitution applies the swaps in the sequence of the factorisation.
        for j in 0..n {
            if self.pivots[j] != j {
                x.swap(j, self.pivots[j]);
            }
            let mut sum = x[j];
            for k in 0..j {
                sum -= x[k] * lu[j * n + k];
            }
            x[j] = sum;
        }
        // The back substitution starts from the negative value, thus the result is the solution of A x = -b.
        for i in (0..n).rev() {
            let mut sum = -x[i];
            for k in i + 1..n {
                sum -= lu[i * n + k] * x[k];
            }
            x[i] = sum / lu[i * n + i];
        }
    }
}

/// Factorise `P A = L U` with scaled partial pivots: `linear_system_nxn::plu_factorise` (0x6bba90).
///
/// `a` holds the `n x n` matrix in row order. The function returns `None` if the original sets its
/// singular flag (byte 41 of `linear_system_nxn`). O(n³).
///
/// The tests of the original, in sequence:
///
/// 1. The scale of a row is its largest absolute value. The matrix is singular if the largest scale is
///    less than 10ε, or if a scale is not more than 10ε times the largest scale.
/// 2. At step `k`, the search for the pivot compares `|a_rk| / scale_r` with the best value. **The
///    original stores `|a_rk|` as the best value, not the ratio.** This port keeps that behaviour.
/// 3. The matrix is singular if the scale of the pivot row is less than 10ε, or if 10ε times that
///    scale is not less than `|pivot|`. It is also singular if no ratio is more than -1.0, which
///    occurs only with a NaN.
/// 4. For the last pivot `d` with the row scale `s`, the matrix is singular if `s < 10ε`, or if
///    `-10ε s <= d <= 10ε s`. A NaN in `d` does not cause a singular matrix.
///
/// For `n = 0` the port returns the empty factorisation: a 0 x 0 matrix is not singular, and its
/// solve writes nothing. A defect of the original: it skips the scale loop, and the test of the last
/// pivot reads the value before its scale array (`scale[-1]`, the address of the array, a denormal
/// less than 10ε), thus it reports a singular matrix.
///
/// # Panics
///
/// If `a` has fewer than `n * n` values.
#[must_use]
pub fn plu_factorise(n: usize, a: &[f64]) -> Option<PluFactors> {
    if n == 0 {
        return Some(PluFactors {
            n,
            lu: Vec::new(),
            pivots: Vec::new(),
        });
    }
    let mut lu = a[..n * n].to_vec();
    let mut scale = vec![0.0; n];
    let mut largest = 0.0;
    for (i, row_scale) in scale.iter_mut().enumerate() {
        for &value in &lu[i * n..(i + 1) * n] {
            if value.abs() > *row_scale {
                *row_scale = value.abs();
            }
        }
        largest = maxsd(*row_scale, largest);
    }
    if ZERO_TOLERANCE > largest {
        return None;
    }
    let floor = largest * ZERO_TOLERANCE;
    if scale.iter().any(|&row_scale| floor >= row_scale) {
        return None;
    }

    let mut pivots = vec![0; n];
    for k in 0..n - 1 {
        let mut best = -1.0;
        let mut pivot_row = None;
        for (r, &row_scale) in scale.iter().enumerate().skip(k) {
            let value = lu[r * n + k].abs();
            if value / row_scale > best {
                best = value;
                pivot_row = Some(r);
            }
        }
        let p = pivot_row?;
        let pivot_scale = scale[p];
        if ZERO_TOLERANCE > pivot_scale || pivot_scale * ZERO_TOLERANCE >= best {
            return None;
        }
        if p != k {
            for c in 0..n {
                lu.swap(k * n + c, p * n + c);
            }
            scale.swap(k, p);
        }
        pivots[k] = p;
        let pivot = lu[k * n + k];
        for r in k + 1..n {
            let factor = lu[r * n + k] / pivot;
            for c in k + 1..n {
                lu[r * n + c] -= lu[k * n + c] * factor;
            }
            lu[r * n + k] = factor;
        }
    }
    pivots[n - 1] = n - 1;
    let last_scale = scale[n - 1];
    let last = lu[n * n - 1];
    if ZERO_TOLERANCE > last_scale {
        return None;
    }
    let lower = last_scale * -ZERO_TOLERANCE;
    // The original jumps to "not singular" if `last < lower` or if the values are unordered.
    if last >= lower && -lower >= last {
        return None;
    }
    Some(PluFactors { n, lu, pivots })
}

/// Solve `A x = -b` for an `n x n` matrix in row order: `linear_system_nxn::solve` (0x6bc0d0).
///
/// The function returns `false` if [`plu_factorise`] finds a singular matrix. Then it does not change
/// `x`. O(n³).
///
/// # Panics
///
/// If `a` has fewer than `n * n` values, or `b` or `x` has fewer than `n` values.
#[must_use]
pub fn solve_nxn(n: usize, a: &[f64], b: &[f64], x: &mut [f64]) -> bool {
    match plu_factorise(n, a) {
        Some(factors) => {
            factors.solve(b, x);
            true
        }
        None => false,
    }
}

/// The LU solver of Numerical Recipes (`ludcmp` and `lubksb`): `DCubed::dcm2::matrix::v1::lu_solver`.
///
/// `matrix::inverse` (0x6bdab0) and `DCM2_matrix_cyclic_banded` use it. It is different from
/// [`plu_factorise`]: it uses Crout's method with implicit pivots, and its tolerance is [`TINY`].
#[derive(Clone, PartialEq, Debug)]
pub struct LuSolver {
    lu: Matrix,
    index: Vec<usize>,
    initialised: bool,
}

impl LuSolver {
    /// Make a solver with a copy of a square matrix: `lu_solver::lu_solver` (0x6bccf0). O(n²).
    ///
    /// # Panics
    ///
    /// If the matrix is not square. The original uses the number of rows as the size.
    #[must_use]
    pub fn new(matrix: &Matrix) -> Self {
        assert_eq!(
            matrix.rows(),
            matrix.cols(),
            "lu_solver must have a square matrix, but the matrix has {} rows and {} columns",
            matrix.rows(),
            matrix.cols()
        );
        Self {
            lu: matrix.clone(),
            index: vec![0; matrix.rows()],
            initialised: false,
        }
    }

    /// Return `true` after a successful [`Self::initialise`].
    #[must_use]
    pub const fn is_initialised(&self) -> bool {
        self.initialised
    }

    /// Return the factors in column order, in the layout of `ludcmp`.
    #[must_use]
    pub const fn lu(&self) -> &Matrix {
        &self.lu
    }

    /// Return the pivot rows of `ludcmp`.
    #[must_use]
    pub fn index(&self) -> &[usize] {
        &self.index
    }

    /// Factorise the matrix in place: `lu_solver::initialise` (0x6bc4c0). O(n³).
    ///
    /// The function fails if the largest absolute value of a row, or the absolute value of a pivot, is
    /// less than [`TINY`]. Numerical Recipes replaces a zero pivot, but the original fails. If the
    /// pivot test has a tie, the last row wins. A matrix with no rows gives success.
    #[must_use]
    pub fn initialise(&mut self) -> bool {
        let n = self.lu.rows();
        let a = &mut self.lu.data;
        let at = |row: usize, col: usize| row + col * n;
        let mut inverse_scale = vec![0.0; n];
        for (i, inverse) in inverse_scale.iter_mut().enumerate() {
            let mut big = 0.0;
            for j in 0..n {
                big = maxsd(a[at(i, j)].abs(), big);
            }
            if TINY > big {
                return false;
            }
            *inverse = 1.0 / big;
        }
        for j in 0..n {
            for i in 1..j {
                let mut sum = a[at(i, j)];
                for k in 0..i {
                    sum -= a[at(i, k)] * a[at(k, j)];
                }
                a[at(i, j)] = sum;
            }
            let mut big = 0.0;
            let mut imax = 0;
            for i in j..n {
                let mut sum = a[at(i, j)];
                for k in 0..j {
                    sum -= a[at(i, k)] * a[at(k, j)];
                }
                a[at(i, j)] = sum;
                let dum = sum.abs() * inverse_scale[i];
                if dum >= big {
                    big = dum;
                    imax = i;
                }
            }
            if j != imax {
                for k in 0..n {
                    a.swap(at(imax, k), at(j, k));
                }
                inverse_scale[imax] = inverse_scale[j];
            }
            self.index[j] = imax;
            let pivot = a[at(j, j)];
            if TINY > pivot.abs() {
                return false;
            }
            if j + 1 < n {
                let dum = 1.0 / pivot;
                for i in j + 1..n {
                    a[at(i, j)] = a[at(i, j)] * dum;
                }
            }
        }
        self.initialised = true;
        true
    }

    /// Solve `A x = -b` in place: `lu_solver::solve` (0x6bca40). O(n²).
    ///
    /// On entry, `b` holds the right-hand side. On exit, it holds the solution. If
    /// [`Self::initialise`] did not succeed, the function does not change `b`.
    ///
    /// # Panics
    ///
    /// If `b` has fewer than `n` values.
    pub fn solve(&self, b: &mut [f64]) {
        if !self.initialised {
            return;
        }
        let n = self.lu.rows();
        let a = &self.lu.data;
        let at = |row: usize, col: usize| row + col * n;
        for value in &mut b[..n] {
            *value = -*value;
        }
        let mut first_nonzero = None;
        for i in 0..n {
            let ip = self.index[i];
            let mut sum = b[ip];
            b[ip] = b[i];
            if let Some(ii) = first_nonzero {
                for j in ii..i {
                    sum -= a[at(i, j)] * b[j];
                }
            } else if sum != 0.0 {
                first_nonzero = Some(i);
            }
            b[i] = sum;
        }
        for i in (0..n).rev() {
            let mut sum = b[i];
            for j in i + 1..n {
                sum -= a[at(i, j)] * b[j];
            }
            b[i] = sum / a[at(i, i)];
        }
    }
}

/// The tolerance of the check of [`inverse`]: `qword_BA01A0` (0x3e694c583ada5b53, about 4.71e-8).
pub const INVERSE_CHECK: f64 = f64::from_bits(0x3e69_4c58_3ada_5b53);

/// `matrix::inverse(out, check)` (0x6bdab0): the inverse of a square matrix in `out`, column by column. Return
/// `false` if [`LuSolver::initialise`] fails, or if `check` is set and the product of the matrix and the inverse is
/// not the identity. O(n³).
///
/// 1. A [`LuSolver`] of the matrix. A failure of its initialise returns `false` and leaves `out` as it is.
/// 2. For each column j: the side −e_j (each value 0.0, and −1.0 at j), which [`LuSolver::solve`] turns into the
///    column j of the inverse. The column goes into the column j of `out`, with the rows of `out` as its stride.
/// 3. With `check`: for each row r of the matrix and each column i of `out`, the sum from 0.0 of the products of the
///    row and the column must be in [`INVERSE_CHECK`] of 1.0 if i = r, else of 0.0 (`comisd` with `ja`).
///
/// The size is the number of rows of the matrix.
///
/// # Panics
///
/// If the matrix is not square, or if `out` has fewer than n columns of n values.
#[must_use]
pub fn inverse(matrix: &Matrix, out: &mut Matrix, check: bool) -> bool {
    let n = matrix.rows();
    let mut lu = LuSolver::new(matrix);
    if !lu.initialise() {
        return false;
    }
    let ld = out.rows;
    let mut column = vec![0.0; n];
    for j in 0..n {
        column.fill(0.0);
        column[j] = -1.0;
        lu.solve(&mut column);
        out.data[j * ld..j * ld + n].copy_from_slice(&column);
    }
    if !check {
        return true;
    }
    for r in 0..n {
        for i in 0..n {
            let mut sum = 0.0;
            for k in 0..n {
                sum += matrix.data[r + k * n] * out.data[i * ld + k];
            }
            let target = if i == r { (sum - 1.0).abs() } else { sum.abs() };
            if target > INVERSE_CHECK {
                return false;
            }
        }
    }
    true
}

#[cfg(test)]
mod tests {
    use super::*;

    const EPS10: f64 = ZERO_TOLERANCE;

    /// Return the residual `A x + b` of a system in row order.
    fn residual(n: usize, a: &[f64], b: &[f64], x: &[f64]) -> Vec<f64> {
        (0..n)
            .map(|i| (0..n).fold(b[i], |sum, j| sum + a[i * n + j] * x[j]))
            .collect()
    }

    #[test]
    fn one_unknown_gives_minus_b_over_a() {
        let mut x = [7.0];
        assert!(solve_1x1(&[4.0], &[2.0], &mut x));
        assert_eq!(x, [-0.5]);
    }

    #[test]
    fn one_unknown_fails_below_ten_epsilon_and_not_at_it() {
        let mut x = [7.0];
        assert!(!solve_1x1(&[EPS10 * 0.999], &[1.0], &mut x));
        assert_eq!(x, [7.0], "a failure does not change x");
        assert!(solve_1x1(&[-EPS10], &[1.0], &mut x));
        assert_eq!(x, [1.0 / EPS10]);
        assert!(solve_1x1(&[f64::NAN], &[1.0], &mut x), "a NaN passes the test");
    }

    #[test]
    fn two_unknowns_use_cramer_on_the_scaled_matrix() {
        // A = [[2, 1], [1, 3]] and b = (-3, -5): the solution of A x = -b = (3, 5) is x = (0.8, 1.4).
        let a = [2.0, 1.0, 1.0, 3.0];
        let mut x = [0.0; 2];
        assert!(solve_2x2(&a, &[-3.0, -5.0], &mut x));
        let s = [2.0 / 3.0, 1.0 / 3.0, 1.0 / 3.0, 1.0];
        let det = (s[0] * s[3] - s[2] * s[1]) * 3.0;
        assert_eq!(x[0], -(s[3] * -3.0 - s[1] * -5.0) / det);
        assert_eq!(x[1], -(s[0] * -5.0 - s[2] * -3.0) / det);
        assert!((x[0] - 0.8).abs() < 1e-15 && (x[1] - 1.4).abs() < 1e-15);
    }

    #[test]
    fn two_unknowns_fail_for_a_small_matrix_or_a_small_determinant() {
        let mut x = [9.0, 9.0];
        let small = EPS10 * 0.5;
        assert!(!solve_2x2(&[small, 0.0, 0.0, small], &[1.0, 1.0], &mut x));
        assert!(!solve_2x2(&[1.0, 2.0, 2.0, 4.0], &[1.0, 1.0], &mut x));
        assert_eq!(x, [9.0, 9.0]);
        // A determinant of exactly 10ε passes: det(S) * s with s = 1.
        assert!(solve_2x2(&[1.0, 0.0, 0.0, EPS10], &[1.0, 1.0], &mut x));
        // A scale of exactly 10ε passes too. Then S = I, and the determinant is 1 * 10ε.
        assert!(solve_2x2(&[EPS10, 0.0, 0.0, EPS10], &[1.0, -2.0], &mut x));
        assert_eq!(x, [-1.0 / EPS10, 2.0 / EPS10]);
        // A NaN in the matrix is ignored by the scale, and the NaN determinant passes the test.
        assert!(solve_2x2(&[f64::NAN, 0.0, 0.0, 1.0], &[1.0, 1.0], &mut x));
        assert!(x[0].is_nan());
    }

    #[test]
    fn plu_solves_a_three_by_three_system() {
        let a = [2.0, 1.0, 1.0, 4.0, -6.0, 0.0, -2.0, 7.0, 2.0];
        let b = [-5.0, 2.0, -9.0];
        let mut x = [0.0; 3];
        assert!(solve_nxn(3, &a, &b, &mut x));
        // A x = -b has the solution (1, 1, 2).
        for (value, expected) in x.iter().zip([1.0, 1.0, 2.0]) {
            assert!((value - expected).abs() < 1e-14, "{x:?}");
        }
        assert!(residual(3, &a, &b, &x).iter().all(|r| r.abs() < 1e-14));
    }

    #[test]
    fn plu_compares_the_ratio_with_the_absolute_value_of_the_best_row() {
        // Row scales 1, 100, 1 and column 0 ratios 0.5, 0.01, 0.9: row 2 wins, as in a usual search.
        let a = [0.5, 1.0, 0.0, 1.0, 100.0, 0.0, 0.9, 0.0, 1.0];
        assert_eq!(plu_factorise(3, &a).unwrap().pivots()[0], 2);
        // Ratios 0.5 (row 0, |a| = 50) and 1.0 (row 1, |a| = 0.9). A usual scaled search selects row 1.
        // The original compares the ratio 1.0 with the stored best value 50, thus it keeps row 0.
        let b = [50.0, 100.0, 0.0, 0.9, 0.1, 0.0, 0.0, 0.0, 1.0];
        assert_eq!(plu_factorise(3, &b).unwrap().pivots(), &[0, 1, 2]);
    }

    #[test]
    fn plu_reports_the_singular_tests() {
        // The largest scale is less than 10ε.
        let tiny = EPS10 * 0.5;
        assert!(plu_factorise(3, &[tiny, 0.0, 0.0, 0.0, tiny, 0.0, 0.0, 0.0, tiny]).is_none());
        // A row scale equal to 10ε times the largest scale.
        let rel = EPS10;
        assert!(plu_factorise(3, &[1.0, 0.0, 0.0, 0.0, rel, 0.0, 0.0, 0.0, 1.0]).is_none());
        // A row scale more than that limit passes the first test.
        let ok = 2.0 * EPS10;
        assert!(plu_factorise(3, &[1.0, 0.0, 0.0, 0.0, ok, 0.0, 0.0, 0.0, 1.0]).is_some());
        // Two equal rows: the last pivot is 0.
        assert!(plu_factorise(3, &[1.0, 2.0, 3.0, 1.0, 2.0, 3.0, 0.0, 1.0, 5.0]).is_none());
        // A zero matrix is singular. An empty matrix is not: its factorisation is empty, and its solve writes
        // nothing.
        assert!(plu_factorise(3, &[0.0; 9]).is_none());
        let empty = plu_factorise(0, &[]).expect("the factorisation of a 0 x 0 matrix");
        assert!(empty.n() == 0 && empty.lu().is_empty() && empty.pivots().is_empty());
        let mut x = [7.0];
        assert!(solve_nxn(0, &[], &[], &mut x));
        assert_eq!(x, [7.0]);
        // One unknown: only the test of the last pivot applies.
        assert!(plu_factorise(1, &[3.0]).is_some());
    }

    #[test]
    fn plu_last_pivot_boundary_uses_the_scale_of_the_row() {
        // A = [[1, 1], [1, 1 + δ]]: the last pivot is exactly δ, and the scale of its row is 1 + δ.
        // The matrix is singular if |δ| <= 10ε (1 + δ).
        let singular = [1.0, 1.0, 1.0, 1.0 + EPS10];
        assert!(plu_factorise(2, &singular).is_none());
        let regular = [1.0, 1.0, 1.0, 1.0 + 2.0 * EPS10];
        let factors = plu_factorise(2, &regular).unwrap();
        assert_eq!(factors.pivots(), &[0, 1]);
        assert_eq!(factors.lu()[3], 2.0 * EPS10);
        // A NaN fails the test of the largest scale, because the scale ignores it.
        assert!(plu_factorise(1, &[f64::NAN]).is_none());
    }

    #[test]
    fn plu_pivot_tests_apply_at_each_step() {
        // A = [[1, 1, 0], [1, 1 + δ, 0], [0, 0, 1]]. Step 0 leaves the pivot δ at step 1, with the
        // row scale 1 + δ. The matrix is singular if 10ε (1 + δ) >= δ.
        let at_limit = [1.0, 1.0, 0.0, 1.0, 1.0 + EPS10, 0.0, 0.0, 0.0, 1.0];
        assert!(plu_factorise(3, &at_limit).is_none());
        let above = [1.0, 1.0, 0.0, 1.0, 1.0 + 2.0 * EPS10, 0.0, 0.0, 0.0, 1.0];
        let factors = plu_factorise(3, &above).unwrap();
        assert_eq!(factors.pivots(), &[0, 1, 2]);
        assert_eq!(factors.lu()[4], 2.0 * EPS10);
    }

    #[test]
    fn plu_failure_does_not_change_x() {
        let mut x = [5.0; 3];
        assert!(!solve_nxn(3, &[0.0; 9], &[1.0; 3], &mut x));
        assert_eq!(x, [5.0; 3]);
    }

    #[test]
    fn lu_solver_solves_and_negates() {
        let a = Matrix::from_row_major(3, 3, &[2.0, 1.0, 1.0, 4.0, -6.0, 0.0, -2.0, 7.0, 2.0]);
        let mut solver = LuSolver::new(&a);
        assert!(solver.initialise());
        let mut b = [-5.0, 2.0, -9.0];
        solver.solve(&mut b);
        for (value, expected) in b.iter().zip([1.0, 1.0, 2.0]) {
            assert!((value - expected).abs() < 1e-14, "{b:?}");
        }
    }

    #[test]
    fn lu_solver_fails_for_a_tiny_row_or_a_tiny_pivot() {
        let tiny_row = Matrix::from_row_major(2, 2, &[1.0, 0.0, 0.0, 1e-31]);
        let mut solver = LuSolver::new(&tiny_row);
        assert!(!solver.initialise());
        assert!(!solver.is_initialised());
        let mut b = [1.0, 2.0];
        solver.solve(&mut b);
        assert_eq!(b, [1.0, 2.0], "no solve before a successful initialise");

        let singular = Matrix::from_row_major(2, 2, &[1.0, 2.0, 2.0, 4.0]);
        assert!(!LuSolver::new(&singular).initialise());
        // A pivot of exactly 1e-30 passes the test.
        let limit = Matrix::from_row_major(2, 2, &[1.0, 0.0, 0.0, 1e-30]);
        assert!(LuSolver::new(&limit).initialise());
        assert!(LuSolver::new(&Matrix::zeros(0, 0)).initialise());
    }

    #[test]
    fn lu_solver_skips_the_leading_zeros_of_b() {
        // lubksb starts the sum at the first nonzero value of b. With b = (0, 0, c), the result must
        // agree with a full forward substitution.
        let a = Matrix::from_row_major(3, 3, &[4.0, 1.0, 0.5, 1.0, 3.0, 0.25, 0.5, 0.25, 2.0]);
        let mut solver = LuSolver::new(&a);
        assert!(solver.initialise());
        let mut b = [0.0, 0.0, 1.0];
        solver.solve(&mut b);
        let rows = a.to_row_major();
        assert!(residual(3, &rows, &[0.0, 0.0, 1.0], &b).iter().all(|r| r.abs() < 1e-15));
    }

    #[test]
    #[should_panic(expected = "lu_solver must have a square matrix")]
    fn lu_solver_rejects_a_rectangle() {
        let _ = LuSolver::new(&Matrix::zeros(2, 3));
    }
}
