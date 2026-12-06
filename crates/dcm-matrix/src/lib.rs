//! Matrices and linear solvers.
//!
//! The original library has this layer in the namespace `DCubed::dcm2::matrix::v1` and in the units
//! `matrix_*`, `banded`, and `row_dep`. The core calls this layer, and this layer does not call the core.
//!
//! The original has these solvers (measured: names and addresses in `dcu2d_functions.json`):
//!
//! - LU with scaled partial pivots: `linear_system_nxn::plu_factorise` (0x6bba90) and `lu_solver` (0x6bc4c0).
//!   Closed forms for one and two unknowns: `linear_system_1x1::solve`, `linear_system_2x2::solve`.
//!   Refer to [`system`].
//! - The solution `x = A^T (A A^T)^-1 b` for a matrix that is not square. If the matrix has fewer
//!   rows than columns, this is the solution with the minimum norm:
//!   `solve_general_linear` (0x6b9990). Refer to [`general`].
//! - The singular value decomposition of Golub and Reinsch: `form_nr_svd` (0x6b6990). Refer to [`svd`].
//! - A sparse Cholesky factorisation of `A A^T` for large systems: `solve_sparse_linear_system` (0x6cb0d0).
//!   Refer to [`sparse`].
//! - A banded LU for splines (unit `banded`, 0x2b3940): refer to [`banded`]. A two-phase simplex (unit
//!   `matrix_simplex`).
//!
//! The original has no QR factorisation and no dense Cholesky factorisation.
//!
//! # The sign of the solution
//!
//! Each solver of the original gives the solution of `A x = -b`, not `A x = b`. The Newton loop
//! gives the residual as `b`, thus the solution is the Newton step. This crate keeps that convention.
//!
//! # The order of the operations
//!
//! The original has no fused multiply-add, and its compiler does not change the order of a sum. Each
//! function of this crate does the operations of the original in the same order. Thus it gives the
//! same bits for the same input, if the input has no NaN. This crate does not copy the payload of a NaN.
//!
//! The application can supply its own LAPACK routines through the maths frustum,
//! [`dcm_types::ffi::DCM_maths_frustum_functions`]: `dgels`, `dgesdd`, `dgesv`, and `maths_get_version`.
//! [`select_path`] gives the rule that selects LAPACK or the internal solvers. The [`Lapack`] trait
//! is the interface of these routines.

pub use dcm_types::ffi::DCM_maths_frustum_functions;

pub mod banded;
pub mod general;
mod ops;
pub mod rank;
pub mod simplex;
pub mod sparse;
pub mod svd;
pub mod system;

pub use general::{
    Lapack, SolveOutcome, calculate_aat, calculate_aat_non_sparse, calculate_aat_sparse,
    maths_frustum_solve_general_linear, solve_general_linear,
};
pub use rank::{
    MatrixRank, NullSpaces, matrix_rank, matrix_rank_with_dependence, matrix_rank_with_null_spaces,
    matrix_rank_with_shifted_dependence,
};
pub use simplex::{Simplex, SimplexCallbacks};
pub use sparse::{SparseCol, SparseOutcome, solve_sparse_linear_system};
pub use svd::{form_nr_svd, solve_degenerate_linear, solve_general_linear_from_nr_svd};
pub use system::{LuSolver, PluFactors, plu_factorise, solve_1x1, solve_2x2, solve_nxn};

/// The tolerance of the internal dense solvers: `10 * f64::EPSILON`.
///
/// `plu_factorise` (0x6bba90) uses it as the floor of the row scale and of the relative pivot.
/// `matrix::a_zero_row` (0x6bdf70) uses it as the zero test of each value.
pub const ZERO_TOLERANCE: f64 = 10.0 * f64::EPSILON;

/// The tolerance of `lu_solver::initialise` (0x6bc4c0) and of `form_nr_svd` (0x6b6990): `1e-30`.
///
/// The original stores it at 0xBA0010. The two functions use it in place of the zero tests of
/// Numerical Recipes.
pub const TINY: f64 = 1e-30;

/// The limit of the dense solver: the maximum number of rows or columns.
///
/// If the number of rows or the number of columns is not more than this limit, the maths adapter
/// selects the dense solver. If not, it selects the sparse solver.
///
/// `DCM2_internal_maths_frustum::solve_general_linear` (0x55b6a0) selects the dense solver if the
/// number of rows or the number of columns is 127 or less.
pub const DENSE_LIMIT: usize = 127;

/// The LAPACK cutoff that the library uses when the cutoff is negative.
///
/// `DCM2_manager_globals` stores the cutoff at byte 128. Its constructor (0x5a6ba0) sets -1.
/// `solve_general_linear` (0x6b9990) replaces a negative cutoff with 100.
pub const DEFAULT_LAPACK_CUTOFF: usize = 100;

/// The solver that the original selects for a linear system.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum SolverPath {
    /// The internal dense solvers: LU, or the minimum-norm normal equations.
    InternalDense,
    /// The internal sparse solver. A square matrix goes to the dense LU. Another matrix goes to the
    /// Cholesky factorisation of `A A^T`. If a pivot is negative, a dense LU of `A A^T` follows. If a
    /// pivot is too small, the solve fails.
    InternalSparse,
    /// The LAPACK routines of the application.
    Lapack,
}

/// Select the solver for a system with `rows` rows and `cols` columns.
///
/// - `cutoff` is the value from `DCM2_set_lapack_cutoff`. `None` is a negative value.
/// - `lapack_complete` is `true` if the application gave the three LAPACK routines.
///   `register_maths_frustum_functions` (0x3b18f0) accepts all three routines or none.
///
/// The library uses LAPACK only if `min(rows, cols)` is more than the cutoff
/// (`solve_general_linear`, 0x6b9990). Otherwise, [`DENSE_LIMIT`] selects the dense or the sparse solver.
#[must_use]
pub fn select_path(rows: usize, cols: usize, cutoff: Option<usize>, lapack_complete: bool) -> SolverPath {
    if lapack_complete && uses_lapack(rows, cols, cutoff) {
        SolverPath::Lapack
    } else if rows <= DENSE_LIMIT || cols <= DENSE_LIMIT {
        SolverPath::InternalDense
    } else {
        SolverPath::InternalSparse
    }
}

/// Return `true` if `min(rows, cols)` is more than the cutoff. A cutoff of `None` is 100.
///
/// The LAPACK test of `solve_general_linear` (0x6b9990), `solve_sparse_linear_system` (0x6cb0d0), and
/// `form_nr_svd` (0x6b6990). Each function uses LAPACK only if the three LAPACK routines are also present.
#[must_use]
pub(crate) fn uses_lapack(rows: usize, cols: usize, cutoff: Option<usize>) -> bool {
    rows.min(cols) > cutoff.unwrap_or(DEFAULT_LAPACK_CUTOFF)
}

/// A dense matrix of `f64` values in column order: `DCubed::dcm2::matrix::v1::matrix`.
///
/// The original stores the value at row `i` and column `j` at the index `i + j * rows`.
/// The evidence: the constructor `matrix(int, int)` (0x6bcdd0) stores the rows at byte 8 and the
/// columns at byte 12. `matrix::a_zero_row` (0x6bdf70) steps by the number of rows along a row.
/// `matrix_raw_column_major` (0x6be210) is a plain copy for LAPACK.
#[derive(Clone, PartialEq, Debug, Default)]
pub struct Matrix {
    rows: usize,
    cols: usize,
    data: Vec<f64>,
}

impl Matrix {
    /// Make a matrix of zeros. O(rows * cols).
    ///
    /// # Panics
    ///
    /// If `rows * cols` is more than `usize::MAX`.
    #[must_use]
    pub fn zeros(rows: usize, cols: usize) -> Self {
        let len = rows
            .checked_mul(cols)
            .expect("the number of matrix values is more than usize::MAX");
        Self {
            rows,
            cols,
            data: vec![0.0; len],
        }
    }

    /// Make a matrix from its values in column order. O(1).
    ///
    /// # Panics
    ///
    /// If `data` does not hold `rows * cols` values.
    #[must_use]
    pub fn from_column_major(rows: usize, cols: usize, data: Vec<f64>) -> Self {
        assert!(
            rows.checked_mul(cols) == Some(data.len()),
            "a {rows} x {cols} matrix must have {rows} * {cols} values, but the column data has {} values",
            data.len()
        );
        Self { rows, cols, data }
    }

    /// Make a matrix from its values in row order. O(rows * cols).
    ///
    /// # Panics
    ///
    /// If `data` does not hold `rows * cols` values.
    #[must_use]
    pub fn from_row_major(rows: usize, cols: usize, data: &[f64]) -> Self {
        assert!(
            rows.checked_mul(cols) == Some(data.len()),
            "a {rows} x {cols} matrix must have {rows} * {cols} values, but the row data has {} values",
            data.len()
        );
        let mut matrix = Self::zeros(rows, cols);
        for i in 0..rows {
            for j in 0..cols {
                matrix.data[i + j * rows] = data[i * cols + j];
            }
        }
        matrix
    }

    /// Return the number of rows.
    #[must_use]
    pub const fn rows(&self) -> usize {
        self.rows
    }

    /// Return the number of columns.
    #[must_use]
    pub const fn cols(&self) -> usize {
        self.cols
    }

    /// Return the value at a row and a column, or `None` if the position is outside the matrix.
    #[must_use]
    pub fn get(&self, row: usize, col: usize) -> Option<f64> {
        (row < self.rows && col < self.cols).then(|| self.data[row + col * self.rows])
    }

    /// Return a mutable reference to the value at a row and a column, or `None` if the position is outside the matrix.
    pub fn get_mut(&mut self, row: usize, col: usize) -> Option<&mut f64> {
        (row < self.rows && col < self.cols).then(|| &mut self.data[row + col * self.rows])
    }

    /// Return all the values in column order, as LAPACK takes them with the leading dimension `rows`.
    #[must_use]
    pub fn as_column_major(&self) -> &[f64] {
        &self.data
    }

    /// Return all the values in column order, for a change in place.
    #[must_use]
    pub fn as_column_major_mut(&mut self) -> &mut [f64] {
        &mut self.data
    }

    /// Return a copy of the values in row order: `matrix_raw_row_major` (0x6be030). O(rows * cols).
    ///
    /// The dense solvers of the original take the matrix in this order.
    #[must_use]
    pub fn to_row_major(&self) -> Vec<f64> {
        let mut raw = Vec::with_capacity(self.data.len());
        for i in 0..self.rows {
            raw.extend((0..self.cols).map(|j| self.data[i + j * self.rows]));
        }
        raw
    }

    /// Return the transpose: `matrix::transpose` (0x6bddf0). O(rows * cols).
    #[must_use]
    pub fn transpose(&self) -> Self {
        Self {
            rows: self.cols,
            cols: self.rows,
            data: self.to_row_major(),
        }
    }

    /// Return the largest absolute value, or 0.0 for an empty matrix: `matrix::max_absolute_value` (0x6bdf00).
    ///
    /// The original applies `maxsd` to each value in column order, thus it ignores a NaN. O(rows * cols).
    #[must_use]
    pub fn max_absolute_value(&self) -> f64 {
        self.data.iter().fold(0.0, |max, value| ops::maxsd(value.abs(), max))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn get_outside_the_matrix_gives_none() {
        let mut m = Matrix::zeros(2, 3);
        *m.get_mut(1, 2).unwrap() = 5.0;
        assert_eq!(m.get(1, 2), Some(5.0));
        assert_eq!(m.get(2, 0), None);
        assert_eq!(m.get(0, 3), None);
    }

    #[test]
    fn values_are_in_column_order() {
        let mut m = Matrix::zeros(2, 3);
        for (row, col, value) in [(0, 0, 1.0), (1, 0, 2.0), (0, 1, 3.0), (1, 2, 6.0)] {
            *m.get_mut(row, col).unwrap() = value;
        }
        assert_eq!(m.as_column_major(), &[1.0, 2.0, 3.0, 0.0, 0.0, 6.0]);
    }

    #[test]
    fn row_order_and_column_order_agree() {
        let m = Matrix::from_row_major(2, 3, &[1.0, 2.0, 3.0, 4.0, 5.0, 6.0]);
        assert_eq!(m.as_column_major(), &[1.0, 4.0, 2.0, 5.0, 3.0, 6.0]);
        assert_eq!(m.to_row_major(), vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0]);
        assert_eq!(Matrix::from_column_major(2, 3, m.as_column_major().to_vec()), m);
        let t = m.transpose();
        assert_eq!((t.rows(), t.cols()), (3, 2));
        assert_eq!(t.get(2, 1), Some(6.0));
        assert_eq!(t.get(0, 1), Some(4.0));
    }

    #[test]
    #[should_panic(expected = "must have 2 * 2 values")]
    fn a_short_value_list_is_rejected() {
        let _ = Matrix::from_column_major(2, 2, vec![1.0; 3]);
    }

    #[test]
    fn the_largest_absolute_value_ignores_a_nan() {
        let m = Matrix::from_row_major(2, 2, &[1.0, -7.0, f64::NAN, 3.0]);
        assert_eq!(m.max_absolute_value(), 7.0);
        assert_eq!(Matrix::zeros(0, 4).max_absolute_value(), 0.0);
    }

    #[test]
    fn lapack_needs_all_routines_and_a_system_above_the_cutoff() {
        assert_eq!(select_path(101, 101, None, true), SolverPath::Lapack);
        assert_eq!(select_path(100, 500, None, true), SolverPath::InternalDense);
        assert_eq!(select_path(101, 101, None, false), SolverPath::InternalDense);
        assert_eq!(select_path(20, 20, Some(10), true), SolverPath::Lapack);
        assert_eq!(select_path(20, 20, Some(20), true), SolverPath::InternalDense);
    }

    #[test]
    fn large_systems_without_lapack_use_the_sparse_solver() {
        assert_eq!(select_path(128, 128, None, false), SolverPath::InternalSparse);
        assert_eq!(select_path(127, 900, None, false), SolverPath::InternalDense);
        assert_eq!(select_path(900, 127, None, false), SolverPath::InternalDense);
    }
}
