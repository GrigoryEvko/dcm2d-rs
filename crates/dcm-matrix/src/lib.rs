//! Matrices and linear solvers.
//!
//! The original library has this layer in the namespace `DCubed::dcm2::matrix::v1` and in the units
//! `matrix_*`, `banded`, and `row_dep`. The core calls this layer, and this layer does not call the core.
//!
//! The original has these solvers (measured: names and addresses in `dcu2d_functions.json`):
//!
//! - LU with scaled partial pivots: `linear_system_nxn::plu_factorise` (0x6bba90) and `lu_solver` (0x6bc4c0).
//!   Closed forms for one and two unknowns: `linear_system_1x1::solve`, `linear_system_2x2::solve`.
//! - The solution `x = A^T (A A^T)^-1 b` for a matrix that is not square. If the matrix has fewer
//!   rows than columns, this is the solution with the minimum norm:
//!   `solve_general_linear` (0x6b9990).
//! - The singular value decomposition of Golub and Reinsch: `form_nr_svd` (0x6b6990).
//! - A sparse Cholesky factorisation of `A A^T` for large systems: `solve_sparse_linear_system` (0x6cb0d0).
//! - A banded LU for splines (unit `banded`, 0x2b3940) and a two-phase simplex (unit `matrix_simplex`).
//!
//! The original has no QR factorisation and no dense Cholesky factorisation.
//!
//! The application can supply its own LAPACK routines through the maths frustum,
//! [`dcm_types::ffi::DCM_maths_frustum_functions`]: `dgels`, `dgesdd`, `dgesv`, and `maths_get_version`.
//! [`select_path`] gives the rule that selects LAPACK or the internal solvers.

pub use dcm_types::ffi::DCM_maths_frustum_functions;

/// The tolerance of the internal dense solvers: `10 * f64::EPSILON`.
///
/// `plu_factorise` (0x6bba90) uses it as the floor of the row scale and of the relative pivot.
/// `matrix::a_zero_row` (0x6bdf70) uses it as the zero test of each value.
pub const ZERO_TOLERANCE: f64 = 10.0 * f64::EPSILON;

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
    /// The internal sparse solver: the Cholesky factorisation of `A A^T`, then a dense LU if it fails.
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
    let cutoff = cutoff.unwrap_or(DEFAULT_LAPACK_CUTOFF);
    if lapack_complete && rows.min(cols) > cutoff {
        SolverPath::Lapack
    } else if rows <= DENSE_LIMIT || cols <= DENSE_LIMIT {
        SolverPath::InternalDense
    } else {
        SolverPath::InternalSparse
    }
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
