//! The general linear solve: `solve_general_linear` (0x6b9990), the products `A A^T`, and the maths
//! adapter `DCM2_internal_maths_frustum::solve_general_linear` (0x55b6a0).
//!
//! A square system goes to [`solve_1x1`], [`solve_2x2`], or [`solve_nxn`]. For a matrix `A` that is
//! not square, the original calculates `A A^T`, solves `(A A^T) y = -b` with the same solvers, and
//! gives `x = A^T y`. If `A` has fewer rows than columns and full rank, `x` is the solution of
//! `A x = -b` with the minimum norm. If `A` has more rows than columns, `A A^T` is singular, and
//! the solve usually fails.

use crate::sparse::solve_sparse_linear_system;
use crate::system::{solve_1x1, solve_2x2, solve_nxn};
use crate::{DENSE_LIMIT, Matrix, uses_lapack};

/// The LAPACK routines of the application, as the maths frustum gives them.
///
/// The original uses these routines only if the application registers all three routines `dgels`,
/// `dgesdd`, and `dgesv` (`register_maths_frustum_functions`, 0x3b18f0). Thus a value of this trait
/// is a complete set. This crate does not implement LAPACK: the caller gives an implementation that
/// calls the routines of [`crate::DCM_maths_frustum_functions`].
///
/// Each method gives the solution of `A x = -b`, as the internal solvers do.
pub trait Lapack {
    /// `LAPACK_solve_general_linear` (0x6bad50): the LAPACK branch of [`solve_general_linear`].
    ///
    /// Return `true` if the solve succeeds.
    fn solve_general_linear(&self, a: &Matrix, b: &[f64], x: &mut [f64]) -> bool;

    /// `solve_linear_system_using_LAPACK` (0x6c9fe0): the LAPACK branch of [`solve_sparse_linear_system`].
    ///
    /// Return `true` if the solve succeeds.
    fn solve_linear_system(&self, a: &Matrix, b: &[f64], x: &mut [f64]) -> bool;

    /// `LAPACK_form_nr_svd` (0x6bb2c0): the LAPACK branch of `form_nr_svd` (0x6b6990).
    ///
    /// Return `true` if the decomposition succeeds.
    fn form_svd(&self, a: &Matrix, w: &mut [f64], u: Option<&mut Matrix>, v: Option<&mut Matrix>) -> bool;
}

/// The result of a linear solve of the original.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct SolveOutcome {
    /// The return value of the original: `true` if the solve succeeds.
    pub solved: bool,
    /// The flag that the original writes through its `bool *` argument: `true` if the solve used LAPACK.
    ///
    /// The maths adapter sets the solve status 18 when this flag is set.
    pub used_lapack: bool,
}

/// Calculate `A A^T` with a sum over each column: `calculate_AAt_non_sparse` (0x6beeb0).
///
/// `a` holds the `rows x cols` matrix in row order. The function writes the symmetric `rows x rows`
/// result to `aat`. Each entry is `((0 + p_0) + p_1) + ...` with `p_k = a_jk a_ik`, in the sequence
/// of `k`. O(rows² cols).
///
/// The original has no caller of this function. [`calculate_aat`] has the same code inline.
///
/// # Panics
///
/// If `a` has fewer than `rows * cols` values, or `aat` has fewer than `rows * rows` values.
pub fn calculate_aat_non_sparse(a: &[f64], rows: usize, cols: usize, aat: &mut [f64]) {
    for i in 0..rows {
        let row_i = &a[i * cols..(i + 1) * cols];
        for j in i..rows {
            let row_j = &a[j * cols..(j + 1) * cols];
            let mut sum = 0.0;
            for (aj, ai) in row_j.iter().zip(row_i) {
                sum += aj * ai;
            }
            aat[j * rows + i] = sum;
            aat[i * rows + j] = sum;
        }
    }
}

/// Calculate `A A^T` with a sum over the common nonzero columns: `calculate_AAt_sparse` (0x6bf010).
///
/// The original puts each value that is not 0.0 (a NaN included) into a row list in the order of the
/// columns. For each pair of rows, it adds the products of the common columns in that order, from
/// 0.0. For finite values, the result agrees with [`calculate_aat_non_sparse`]. A product with an
/// infinite value and a zero is NaN in the dense sum, but this function does not calculate it.
/// O(rows² · the largest row count).
///
/// # Panics
///
/// If `a` has fewer than `rows * cols` values, or `aat` has fewer than `rows * rows` values.
pub fn calculate_aat_sparse(a: &[f64], rows: usize, cols: usize, aat: &mut [f64]) {
    let lists: Vec<Vec<(usize, f64)>> = (0..rows)
        .map(|i| {
            (0..cols)
                .filter_map(|k| {
                    let value = a[i * cols + k];
                    (value != 0.0).then_some((k, value))
                })
                .collect()
        })
        .collect();
    for i in 0..rows {
        for j in i..rows {
            let (row_i, row_j) = (&lists[i], &lists[j]);
            let mut sum = 0.0;
            let mut cursor = 0;
            for &(col, value_i) in row_i {
                while cursor < row_j.len() && col > row_j[cursor].0 {
                    cursor += 1;
                }
                let Some(&(col_j, value_j)) = row_j.get(cursor) else {
                    break;
                };
                if col == col_j {
                    sum += value_j * value_i;
                }
            }
            aat[j * rows + i] = sum;
            aat[i * rows + j] = sum;
        }
    }
}

/// Calculate `A A^T`: `calculate_AAt` (0x6bf2c0).
///
/// `a` holds the `rows x cols` matrix in row order. The function counts the values that are not 0.0
/// (a NaN included). If the count is more than `rows * 0.1 * cols`, it uses the dense sum of
/// [`calculate_aat_non_sparse`]. If not, it uses [`calculate_aat_sparse`]. O(rows² cols).
///
/// # Panics
///
/// If `a` has fewer than `rows * cols` values, or `aat` has fewer than `rows * rows` values.
pub fn calculate_aat(a: &[f64], rows: usize, cols: usize, aat: &mut [f64]) {
    // The original converts the two sizes and the count to double, and multiplies in this sequence.
    let limit = rows as f64 * 0.1 * cols as f64;
    let count = a[..rows * cols].iter().filter(|&&value| value != 0.0).count();
    if count as f64 > limit {
        calculate_aat_non_sparse(a, rows, cols, aat);
    } else {
        calculate_aat_sparse(a, rows, cols, aat);
    }
}

/// Solve `A x = -b`: `DCubed::dcm2::matrix::v1::solve_general_linear` (0x6b9990).
///
/// - If `lapack` is present and `min(rows, cols)` is more than the cutoff, the function calls
///   [`Lapack::solve_general_linear`] and sets [`SolveOutcome::used_lapack`]. A cutoff of `None`
///   is a negative cutoff, which the original replaces with 100.
/// - A square system goes to [`solve_1x1`], [`solve_2x2`], or [`solve_nxn`].
/// - Another system goes to [`calculate_aat`], then to the same solvers with `rows` unknowns, and
///   then the function writes `x = A^T y`. Each value of `x` is a sum from 0.0 in the sequence of the rows.
///
/// The function reads `b[..rows]` and writes `x[..cols]`. If the solve fails, it does not change `x`.
/// The complexity is O(n³) with `n = rows`, plus O(rows² cols) for `A A^T`.
///
/// # Panics
///
/// If `b` has fewer than `rows` values or `x` has fewer than `cols` values.
#[must_use]
pub fn solve_general_linear(
    a: &Matrix,
    b: &[f64],
    x: &mut [f64],
    lapack: Option<&dyn Lapack>,
    cutoff: Option<usize>,
) -> SolveOutcome {
    let (rows, cols) = (a.rows(), a.cols());
    if let Some(lapack) = lapack.filter(|_| uses_lapack(rows, cols, cutoff)) {
        return SolveOutcome {
            solved: lapack.solve_general_linear(a, b, x),
            used_lapack: true,
        };
    }
    let raw = a.to_row_major();
    let solved = if rows == cols {
        solve_square(rows, &raw, b, x)
    } else {
        let mut aat = vec![0.0; rows * rows];
        calculate_aat(&raw, rows, cols, &mut aat);
        let mut y = vec![0.0; rows];
        let solved = solve_square(rows, &aat, b, &mut y);
        if solved {
            for (j, xj) in x[..cols].iter_mut().enumerate() {
                let mut sum = 0.0;
                for (i, yi) in y.iter().enumerate() {
                    sum += raw[i * cols + j] * yi;
                }
                *xj = sum;
            }
        }
        solved
    };
    SolveOutcome {
        solved,
        used_lapack: false,
    }
}

/// Select the solver of a square system with `n` unknowns, as `solve_general_linear` does.
fn solve_square(n: usize, a: &[f64], b: &[f64], x: &mut [f64]) -> bool {
    match n {
        1 => solve_1x1(a, b, x),
        2 => solve_2x2(a, b, x),
        _ => solve_nxn(n, a, b, x),
    }
}

/// Solve `A x = -b` through the maths adapter: `DCM2_internal_maths_frustum::solve_general_linear` (0x55b6a0).
///
/// If the rows or the columns are [`DENSE_LIMIT`] (127) or less, the adapter calls
/// [`solve_general_linear`]. If not, it calls [`solve_sparse_linear_system`]. `cutoff` is the value at
/// byte 128 of `DCM2_manager_globals`, and `lapack` is the frustum at byte 152.
///
/// The original also writes a journal, and sets the solve status 18 if
/// [`SolveOutcome::used_lapack`] is set. The caller does these two things.
///
/// # Panics
///
/// As [`solve_general_linear`] and [`solve_sparse_linear_system`].
#[must_use]
pub fn maths_frustum_solve_general_linear(
    a: &Matrix,
    b: &[f64],
    x: &mut [f64],
    lapack: Option<&dyn Lapack>,
    cutoff: Option<usize>,
) -> SolveOutcome {
    if a.rows() <= DENSE_LIMIT || a.cols() <= DENSE_LIMIT {
        solve_general_linear(a, b, x, lapack, cutoff)
    } else {
        let outcome = solve_sparse_linear_system(a, b, x, cutoff, lapack);
        SolveOutcome {
            solved: outcome.solved,
            used_lapack: outcome.used_lapack,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::cell::Cell;

    /// A LAPACK stand-in that records its calls and writes a marker value.
    #[derive(Default)]
    struct Recorder {
        general: Cell<usize>,
        system: Cell<usize>,
    }

    impl Lapack for Recorder {
        fn solve_general_linear(&self, _: &Matrix, _: &[f64], x: &mut [f64]) -> bool {
            self.general.set(self.general.get() + 1);
            x[0] = 42.0;
            true
        }

        fn solve_linear_system(&self, _: &Matrix, _: &[f64], x: &mut [f64]) -> bool {
            self.system.set(self.system.get() + 1);
            x[0] = 43.0;
            false
        }

        fn form_svd(&self, _: &Matrix, _: &mut [f64], _: Option<&mut Matrix>, _: Option<&mut Matrix>) -> bool {
            false
        }
    }

    #[test]
    fn the_two_products_agree_for_finite_values() {
        let a = [1.0, 0.0, 2.0, 0.0, 3.0, 0.0, -1.0, 4.0, 0.5, 0.0, 0.0, 2.0];
        let (mut dense, mut sparse) = ([0.0; 9], [0.0; 9]);
        calculate_aat_non_sparse(&a, 3, 4, &mut dense);
        calculate_aat_sparse(&a, 3, 4, &mut sparse);
        assert_eq!(dense, sparse);
        assert_eq!(dense, [5.0, 1.0, 0.5, 1.0, 26.0, 9.5, 0.5, 9.5, 4.25]);
    }

    #[test]
    fn the_sparse_product_skips_an_infinite_value_against_a_zero() {
        let a = [f64::INFINITY, 0.0, 0.0, 1.0];
        let (mut dense, mut sparse) = ([0.0; 4], [0.0; 4]);
        calculate_aat_non_sparse(&a, 2, 2, &mut dense);
        calculate_aat_sparse(&a, 2, 2, &mut sparse);
        assert!(dense[1].is_nan());
        assert_eq!(sparse[1], 0.0);
    }

    #[test]
    fn the_product_selects_the_dense_sum_above_one_tenth() {
        // 2 x 5: the limit is 1.0. One nonzero value is not more than the limit: the sparse sum.
        let mut one = [0.0; 10];
        one[0] = f64::INFINITY;
        let mut aat = [7.0; 4];
        calculate_aat(&one, 2, 5, &mut aat);
        assert_eq!(aat, [f64::INFINITY, 0.0, 0.0, 0.0]);
        // Two values are more than the limit: the dense sum, which gives NaN for inf * 0.
        let mut two = one;
        two[6] = 1.0;
        calculate_aat(&two, 2, 5, &mut aat);
        assert!(aat[1].is_nan());
    }

    #[test]
    fn a_square_system_uses_the_square_solvers() {
        let a = Matrix::from_row_major(2, 2, &[2.0, 1.0, 1.0, 3.0]);
        let mut x = [0.0; 2];
        let outcome = solve_general_linear(&a, &[-3.0, -5.0], &mut x, None, None);
        assert_eq!(
            outcome,
            SolveOutcome {
                solved: true,
                used_lapack: false
            }
        );
        let mut direct = [0.0; 2];
        assert!(solve_2x2(&a.to_row_major(), &[-3.0, -5.0], &mut direct));
        assert_eq!(x, direct);
    }

    #[test]
    fn a_wide_system_gives_the_minimum_norm_solution() {
        // x1 + x2 = 2 (b = -2): the minimum-norm solution is (1, 1).
        let a = Matrix::from_row_major(1, 2, &[1.0, 1.0]);
        let mut x = [0.0; 2];
        assert!(solve_general_linear(&a, &[-2.0], &mut x, None, None).solved);
        assert_eq!(x, [1.0, 1.0]);
    }

    #[test]
    fn a_tall_system_fails_because_a_at_is_singular() {
        let a = Matrix::from_row_major(3, 2, &[1.0, 0.0, 0.0, 1.0, 1.0, 1.0]);
        let mut x = [9.0; 2];
        assert!(!solve_general_linear(&a, &[1.0; 3], &mut x, None, None).solved);
        assert_eq!(x, [9.0; 2]);
    }

    #[test]
    fn lapack_is_used_only_above_the_cutoff() {
        let recorder = Recorder::default();
        let a = Matrix::from_row_major(2, 2, &[2.0, 1.0, 1.0, 3.0]);
        let mut x = [0.0; 2];
        let internal = solve_general_linear(&a, &[1.0, 1.0], &mut x, Some(&recorder), Some(2));
        assert!(!internal.used_lapack && internal.solved);
        let external = solve_general_linear(&a, &[1.0, 1.0], &mut x, Some(&recorder), Some(1));
        assert!(external.used_lapack && external.solved);
        assert_eq!((x[0], recorder.general.get()), (42.0, 1));
        // The default cutoff is 100.
        assert!(!solve_general_linear(&a, &[1.0, 1.0], &mut x, Some(&recorder), None).used_lapack);
    }

    #[test]
    fn the_adapter_selects_the_sparse_path_above_127() {
        let recorder = Recorder::default();
        let mut x = vec![0.0; 128];
        let a = Matrix::zeros(128, 128);
        let outcome = maths_frustum_solve_general_linear(&a, &vec![0.0; 128], &mut x, Some(&recorder), Some(0));
        assert_eq!(recorder.system.get(), 1);
        assert_eq!(
            outcome,
            SolveOutcome {
                solved: false,
                used_lapack: true
            }
        );
        let narrow = Matrix::zeros(128, 127);
        let outcome = maths_frustum_solve_general_linear(&narrow, &vec![0.0; 128], &mut x, Some(&recorder), Some(0));
        assert_eq!(recorder.general.get(), 1);
        assert!(outcome.used_lapack);
    }
}
