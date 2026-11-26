//! Property tests of the solvers on random well-conditioned systems.
//!
//! The tests do not compare bits with the original. They make sure of these properties:
//!
//! - Each solver gives a small residual.
//! - The three paths of a wide system give the same minimum-norm solution.
//! - The two products `A A^T` agree bit for bit on finite values.

use dcm_matrix::sparse::{CholeskyStatus, SparseCholeskyFactor, SparseCol, solve_sparse_linear_system};
use dcm_matrix::svd::{form_nr_svd, solve_degenerate_linear};
use dcm_matrix::system::{LuSolver, solve_nxn};
use dcm_matrix::{Matrix, ZERO_TOLERANCE, calculate_aat_non_sparse, calculate_aat_sparse, solve_general_linear};
use proptest::prelude::*;

/// The largest number of values that a strategy makes for one matrix.
const MAX_VALUES: usize = 144;

/// Return the largest absolute value of `A x + b`, with `A` in row order.
fn residual(rows: usize, cols: usize, a: &[f64], x: &[f64], b: &[f64]) -> f64 {
    (0..rows)
        .map(|i| (0..cols).fold(b[i], |sum, j| sum + a[i * cols + j] * x[j]).abs())
        .fold(0.0, f64::max)
}

/// Return the largest absolute difference of two vectors.
fn distance(x: &[f64], y: &[f64]) -> f64 {
    x.iter().zip(y).map(|(p, q)| (p - q).abs()).fold(0.0, f64::max)
}

/// Make an `n x n` matrix in row order with the diagonal `n + 1` and other values in `[-1, 1)`.
fn dominant(n: usize, values: &[f64]) -> Vec<f64> {
    let mut a = values[..n * n].to_vec();
    for i in 0..n {
        a[i * n + i] += n as f64 + 1.0;
    }
    a
}

/// Make a `rows x cols` matrix in row order, `rows < cols`, as `[2 I | R]` with `R` in `[-1, 1)`.
fn wide(rows: usize, cols: usize, values: &[f64]) -> Vec<f64> {
    let mut a = vec![0.0; rows * cols];
    for i in 0..rows {
        a[i * cols + i] = 2.0;
        for j in rows..cols {
            a[i * cols + j] = values[i * cols + j];
        }
    }
    a
}

/// Return values in `[-1, 1)`, with some exact zeros.
fn entries() -> impl Strategy<Value = Vec<f64>> {
    prop::collection::vec(prop_oneof![3 => -1.0..1.0_f64, 1 => Just(0.0)], MAX_VALUES)
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(256))]

    #[test]
    fn square_solves_have_a_small_residual(n in 1_usize..=9, values in entries(), b in prop::collection::vec(-10.0..10.0_f64, 9)) {
        let rows = dominant(n, &values);
        let a = Matrix::from_row_major(n, n, &rows);
        let mut x = vec![0.0; n];
        prop_assert!(solve_general_linear(&a, &b[..n], &mut x, None, None).solved);
        prop_assert!(residual(n, n, &rows, &x, &b) < 1e-12, "residual {}", residual(n, n, &rows, &x, &b));
    }

    #[test]
    fn the_lu_solver_agrees_with_the_plu_solver(n in 1_usize..=9, values in entries(), b in prop::collection::vec(-10.0..10.0_f64, 9)) {
        let rows = dominant(n, &values);
        let mut plu = vec![0.0; n];
        prop_assert!(solve_nxn(n, &rows, &b[..n], &mut plu));
        let mut solver = LuSolver::new(&Matrix::from_row_major(n, n, &rows));
        prop_assert!(solver.initialise());
        let mut lu = b[..n].to_vec();
        solver.solve(&mut lu);
        prop_assert!(distance(&plu, &lu) < 1e-13, "{plu:?} {lu:?}");
    }

    #[test]
    fn wide_solves_give_the_minimum_norm_solution(
        rows in 1_usize..=5,
        extra in 1_usize..=6,
        values in entries(),
        b in prop::collection::vec(-10.0..10.0_f64, 5),
    ) {
        let cols = rows + extra;
        let raw = wide(rows, cols, &values);
        let a = Matrix::from_row_major(rows, cols, &raw);
        let b = &b[..rows];

        let mut dense = vec![0.0; cols];
        prop_assert!(solve_general_linear(&a, b, &mut dense, None, None).solved);
        prop_assert!(residual(rows, cols, &raw, &dense, b) < 1e-12);

        // The sparse solver has no size limit, thus a small wide system goes to its Cholesky path.
        let mut sparse = vec![0.0; cols];
        let outcome = solve_sparse_linear_system(&a, b, &mut sparse, None, None);
        prop_assert!(outcome.solved && !outcome.cholesky_failed);
        prop_assert!(distance(&dense, &sparse) < 1e-12, "{dense:?} {sparse:?}");

        // The SVD pseudo-inverse is the minimum-norm solution of a full-rank system.
        let mut svd = vec![0.0; cols];
        prop_assert!(solve_degenerate_linear(&a, b, &mut svd, 1e-10, ZERO_TOLERANCE, None, None).solved);
        prop_assert!(distance(&dense, &svd) < 1e-12, "{dense:?} {svd:?}");
    }

    #[test]
    fn the_two_aat_products_agree_bit_for_bit(rows in 1_usize..=8, cols in 1_usize..=12, values in entries()) {
        let a = &values[..rows * cols];
        let mut dense = vec![0.0; rows * rows];
        let mut sparse = vec![1.0; rows * rows];
        calculate_aat_non_sparse(a, rows, cols, &mut dense);
        calculate_aat_sparse(a, rows, cols, &mut sparse);
        let dense_bits: Vec<u64> = dense.iter().map(|v| v.to_bits()).collect();
        let sparse_bits: Vec<u64> = sparse.iter().map(|v| v.to_bits()).collect();
        prop_assert_eq!(dense_bits, sparse_bits);
    }

    #[test]
    fn the_svd_rebuilds_the_matrix(rows in 1_usize..=7, cols in 1_usize..=7, values in entries()) {
        let mut raw = values[..rows * cols].to_vec();
        raw[0] = 1.5;
        let a = Matrix::from_row_major(rows, cols, &raw);
        let (mut u, mut v) = (Matrix::default(), Matrix::default());
        let mut w = vec![0.0; cols];
        prop_assert!(form_nr_svd(&a, &mut w, Some(&mut u), Some(&mut v), None, None).solved);
        prop_assert!(w.iter().all(|&value| value >= 0.0));
        for i in 0..rows {
            for j in 0..cols {
                let rebuilt = (0..cols).fold(0.0, |sum, k| sum + u.get(i, k).unwrap() * w[k] * v.get(j, k).unwrap());
                prop_assert!((rebuilt - raw[i * cols + j]).abs() < 1e-12, "({i}, {j}): {rebuilt}");
            }
        }
        // V is orthogonal.
        for p in 0..cols {
            for q in 0..cols {
                let dot = (0..cols).fold(0.0, |sum, k| sum + v.get(k, p).unwrap() * v.get(k, q).unwrap());
                let expected = if p == q { 1.0 } else { 0.0 };
                prop_assert!((dot - expected).abs() < 1e-12, "V^T V ({p}, {q}) = {dot}");
            }
        }
    }

    #[test]
    fn the_sparse_cholesky_solves_random_spd_systems(n in 1_usize..=12, values in entries(), b in prop::collection::vec(-10.0..10.0_f64, 12)) {
        // A = B B^T + n I, with B in row order. Each zero of B makes the pattern sparse.
        let bm = &values[..n * n];
        let mut a = Matrix::zeros(n, n);
        let mut full = vec![0.0; n * n];
        for i in 0..n {
            for j in 0..n {
                let mut sum = if i == j { n as f64 } else { 0.0 };
                for k in 0..n {
                    sum += bm[i * n + k] * bm[j * n + k];
                }
                full[i * n + j] = sum;
                if i <= j {
                    *a.get_mut(i, j).unwrap() = sum;
                }
            }
        }
        let factor = SparseCholeskyFactor::new(&SparseCol::from_dense(&a), false);
        prop_assert_eq!(factor.status(), CholeskyStatus::Factorised);
        let mut x = b[..n].to_vec();
        factor.solve(&mut x);
        let negative: Vec<f64> = b[..n].iter().map(|v| -v).collect();
        prop_assert!(residual(n, n, &full, &x, &negative) < 1e-11);
    }
}
