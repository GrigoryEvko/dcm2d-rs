//! Matrices and linear solvers.
//!
//! The original library has this layer in the namespace `DCubed::dcm2::matrix::v1` and in the units
//! `matrix_*`, `banded`, and `row_dep`. The core calls this layer, and this layer does not call the core.
//!
//! The application can supply its own LAPACK routines through the maths frustum,
//! [`dcm_types::ffi::DCM_maths_frustum_functions`]: `dgels`, `dgesdd`, `dgesv`, and `maths_get_version`.
//! Without them, the library uses its own solvers.

pub use dcm_types::ffi::DCM_maths_frustum_functions;

/// A dense matrix of `f64` values in row order.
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
        (row < self.rows && col < self.cols).then(|| self.data[row * self.cols + col])
    }

    /// Return a mutable reference to the value at a row and a column, or `None` if the position is outside the matrix.
    pub fn get_mut(&mut self, row: usize, col: usize) -> Option<&mut f64> {
        (row < self.rows && col < self.cols).then(|| &mut self.data[row * self.cols + col])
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
}
