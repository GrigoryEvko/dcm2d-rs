//! The numeric rank of a matrix: `DCM2_matrix_rank` (`lin_sys.cpp`, 0x6812f0).
//!
//! The function calculates the singular values with [`form_nr_svd`], sorts a copy of them from the largest to the
//! smallest with [`sort_descending`], and finds the smallest value that it keeps. Two ratio limits find a gap in the
//! values. The estimate is the ratio of the smallest kept value to the largest value.
//!
//! The port has the call of `DCM2_subdiagram::matrix_rank` (0x765090): no row dependence, no output matrices, and
//! the argument 0 for the shift flag of the cutoff.

use crate::Matrix;
use crate::general::Lapack;
use crate::ops::jbe;
use crate::svd::{form_nr_svd, sort_descending};

/// The strategy 0 of `DCM2_matrix_rank_strategy`: the gap limit is `500 · max |a_ij|`.
pub const STRATEGY_SCALED: i32 = 0;

/// The strategy 1 of `DCM2_matrix_rank_strategy`: the fixed gap limits 1e10 and 1e5.
pub const STRATEGY_FIXED: i32 = 1;

/// The result of [`matrix_rank`].
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct MatrixRank {
    /// The rank: the index of the smallest kept singular value plus 1, or 0 if the function fails
    pub rank: i32,
    /// The count that the function writes through its sixth argument: `i − c` for the last step at the index i, thus
    /// 0 or less
    pub count: i32,
    /// The estimate that the function writes through its fifth argument: the smallest kept value divided by the
    /// largest value, or 0.0 if the function fails
    pub estimate: f64,
    /// The cutoff `0.99 · σ_c` for the row dependence (the local double after the scan), or 0.0 if the function
    /// fails
    pub cutoff: f64,
}

impl MatrixRank {
    /// The result of a failure: the function writes 0 through the two pointers and returns 0.
    const FAILED: Self = Self {
        rank: 0,
        count: 0,
        estimate: 0.0,
        cutoff: 0.0,
    };
}

/// Return the rank of `a`: `DCM2_matrix_rank(globals, g2, a, null, &estimate, &count, singular, false, strategy,
/// null, null)` (0x6812f0). O(rows cols² + cols³) for the decomposition.
///
/// `angular` is the angular resolution (byte 96 of `DCM2_manager_globals`), and `zero` is 10ε (byte 104). With
/// `n = max(rows, cols)`:
///
/// 1. The function fails if `zero` is more than `max |a_ij|` (`comisd` and `jbe`).
/// 2. [`form_nr_svd`] writes the singular values into a vector of n zeros. A failure of the decomposition gives a
///    failure.
/// 3. [`sort_descending`] sorts a copy of the n values. The function fails if `angular` is more than the first
///    value (`comisd` and `jbe` at 0x68163f).
/// 4. The limits: the strategy 0 gives the gap limit `500 · max |a_ij|` and the step limit 5. With `singular`, the
///    gap limit gets the factor 100 and the step limit is 500. Without it and with 4 columns or fewer, the gap
///    limit gets the factor 10 and the step limit is 50. The strategy 1 gives 1e10 and 1e5. Each other strategy
///    gives 0.0 and 0.0.
/// 5. The scan: the index c starts at `cols − 1`, and the count at 0. The scan goes from the smallest value up,
///    with `p` the value after the present value `σ_i`, or 0.0 for the last value. If `angular > p`, c becomes i.
///    Else if `σ_i / p` is more than the gap limit and `p < 1`, c becomes i and the count 0. Else if the ratio is
///    more than the step limit and `p < 1`, the count becomes `i − c`. The scan stops after the value with
///    `p > 1`.
/// 6. The rank is `c + 1`, the estimate `σ_c / σ_0`, and the cutoff `σ_c · 0.99`.
///
/// # Panics
///
/// For a matrix with no row and no column that passes step 1, which the original reads outside its vector for.
#[must_use]
pub fn matrix_rank(
    a: &Matrix,
    singular: bool,
    strategy: i32,
    angular: f64,
    zero: f64,
    lapack: Option<&dyn Lapack>,
    cutoff: Option<usize>,
) -> MatrixRank {
    rank_and_values(a, singular, false, strategy, angular, zero, lapack, cutoff, None, None).0
}

/// [`matrix_rank_with_dependence`] with the shift flag (the eighth argument of 0x6812f0) set or clear. O(rows cols²
/// + cols³) for the decomposition, and O(n²) for the dependence.
///
/// With `shift`, the cutoff of the dependence is `0.99 · σ_(c + count)` in place of `0.99 · σ_c`, with the count of
/// [`MatrixRank::count`] (0 or less). Thus the cutoff is a value that is more than or equal to `σ_c`, and more columns
/// of U go into the dependence. The rank, the count, and the estimate do not change.
///
/// # Panics
///
/// For a matrix that is not square, and for the panics of [`matrix_rank`].
#[must_use]
#[expect(clippy::too_many_arguments, reason = "the arguments of DCM2_matrix_rank (0x6812f0)")]
pub fn matrix_rank_with_shifted_dependence(
    a: &Matrix,
    singular: bool,
    shift: bool,
    strategy: i32,
    angular: f64,
    zero: f64,
    lapack: Option<&dyn Lapack>,
    cutoff: Option<usize>,
) -> (MatrixRank, Option<Vec<f64>>) {
    assert_eq!(
        a.rows(),
        a.cols(),
        "the row dependence of DCM2_matrix_rank (0x6812f0) needs the square Jacobian of the subdiagram"
    );
    let n = a.rows();
    let mut u = Matrix::zeros(n, n);
    let (rank, w) = rank_and_values(
        a,
        singular,
        shift,
        strategy,
        angular,
        zero,
        lapack,
        cutoff,
        Some(&mut u),
        None,
    );
    let Some(w) = w else {
        return (rank, None);
    };
    (rank, Some(load_dependence(&u, &w, rank, angular)))
}

/// `DCM2_row_dependence::load(U, w, cutoff)` (0x948b80) after `init(n)`: the values of the dependence of a square
/// matrix of n rows. A rank of n gives n zeros. O(n²).
fn load_dependence(u: &Matrix, w: &[f64], rank: MatrixRank, angular: f64) -> Vec<f64> {
    let n = u.rows();
    let mut d = vec![0.0; n];
    if usize::try_from(rank.rank).ok() != Some(n) {
        for (i, value) in d.iter_mut().enumerate() {
            // `cutoff > w_j` is false for a NaN, thus a NaN singular value does not count.
            for (j, _) in w.iter().enumerate().filter(|&(_, &x)| rank.cutoff > x) {
                let x = u.get(i, j).expect("U is n × n").abs();
                if x > angular && (angular > *value || x > *value) {
                    *value = x;
                }
            }
        }
    }
    d
}

/// The result of [`matrix_rank_with_null_spaces`].
#[derive(Clone, PartialEq, Debug)]
pub struct NullSpaces {
    /// The rank, the count, the estimate, and the cutoff of [`matrix_rank`]
    pub rank: MatrixRank,
    /// The values of the row dependence, or `None` after a failure (the original then calls `zero_matrix`)
    pub dependence: Option<Vec<f64>>,
    /// The tenth argument of 0x6812f0: the columns of V for the singular values below the cutoff, in the order of
    /// the decomposition. An identity of n × n if no value is below the cutoff, or after a failure.
    pub kernel: Matrix,
    /// The eleventh argument of 0x6812f0: the columns of U for the same singular values, with the same rule
    pub cokernel: Matrix,
}

/// Return the rank of the square matrix `a`, the row dependence, and the two null spaces:
/// `DCM2_matrix_rank(globals, g2, a, dependence, null, null, false, false, 0, &kernel, &cokernel)` (0x6812f0).
/// O(n³) for the decomposition.
///
/// The two matrices start as identities of n × n (`resize` and `set_identity`). After the rank, with k the number
/// of singular values w_j (in the order of the decomposition) with `cutoff > w_j` (`cmpltpd`, false for a NaN), and
/// k > 0, the kernel becomes n × k with the column j of V for each such value, and the cokernel n × k with the column
/// j of U. With k = 0 the two identities stay.
///
/// # Panics
///
/// For a matrix that is not square, and for the panics of [`matrix_rank`].
#[must_use]
pub fn matrix_rank_with_null_spaces(
    a: &Matrix,
    angular: f64,
    zero: f64,
    lapack: Option<&dyn Lapack>,
    cutoff: Option<usize>,
) -> NullSpaces {
    assert_eq!(
        a.rows(),
        a.cols(),
        "the null spaces of DCM2_matrix_rank (0x6812f0) need the square Jacobian of the subdiagram"
    );
    let n = a.rows();
    let identity = || {
        let mut m = Matrix::zeros(n, n);
        for i in 0..n {
            *m.get_mut(i, i).expect("the diagonal is in the matrix") = 1.0;
        }
        m
    };
    let (mut u, mut v) = (Matrix::zeros(n, n), Matrix::zeros(n, n));
    let (rank, w) = rank_and_values(
        a,
        false,
        false,
        STRATEGY_SCALED,
        angular,
        zero,
        lapack,
        cutoff,
        Some(&mut u),
        Some(&mut v),
    );
    let Some(w) = w else {
        return NullSpaces {
            rank,
            dependence: None,
            kernel: identity(),
            cokernel: identity(),
        };
    };
    let dependence = load_dependence(&u, &w, rank, angular);
    let kept: Vec<usize> = (0..n).filter(|&j| rank.cutoff > w[j]).collect();
    let columns = |m: &Matrix| {
        if kept.is_empty() {
            return identity();
        }
        let mut data = Vec::with_capacity(n * kept.len());
        for &j in &kept {
            data.extend((0..n).map(|i| m.get(i, j).expect("the matrix is n × n")));
        }
        Matrix::from_column_major(n, kept.len(), data)
    };
    NullSpaces {
        rank,
        dependence: Some(dependence),
        kernel: columns(&v),
        cokernel: columns(&u),
    }
}

/// Return the rank of `a` and the row dependence: `DCM2_matrix_rank(globals, g2, a, dependence, null, null,
/// singular, false, strategy, null, null)` (0x6812f0) with a `DCM2_row_dependence`. O(rows cols² + cols³) for the
/// decomposition, and O(n²) for the dependence.
///
/// The rank is the rank of [`matrix_rank`]. `init` (0x948a30) gives the dependence n zero values. If the rank is
/// not n, `DCM2_row_dependence::load(U, w, cutoff)` (0x948b80) uses the matrix U of the decomposition and the
/// singular values w in the order of the decomposition: for each row i and each column j with `cutoff > w_j` and
/// `|U_ij| > angular`, the value i becomes `|U_ij|` if the row is independent (`angular > d_i`) or if `|U_ij|` is
/// more than `d_i`. A row i is independent if `angular > d_i` (0x948800).
///
/// The result has no dependence (`None`) if the function fails. The original then calls `zero_matrix` (0x948ab0).
///
/// # Panics
///
/// For a matrix that is not square, and for the panics of [`matrix_rank`].
#[must_use]
pub fn matrix_rank_with_dependence(
    a: &Matrix,
    singular: bool,
    strategy: i32,
    angular: f64,
    zero: f64,
    lapack: Option<&dyn Lapack>,
    cutoff: Option<usize>,
) -> (MatrixRank, Option<Vec<f64>>) {
    matrix_rank_with_shifted_dependence(a, singular, false, strategy, angular, zero, lapack, cutoff)
}

/// The steps of [`matrix_rank`], with the matrices U and V of the decomposition in `u` and `v` if they are present.
/// The second value is the vector of the singular values in the order of the decomposition, or `None` after a
/// failure. `shift` is the shift flag of the cutoff (refer to [`matrix_rank_with_shifted_dependence`]).
#[expect(clippy::too_many_arguments, reason = "the arguments of DCM2_matrix_rank (0x6812f0)")]
fn rank_and_values(
    a: &Matrix,
    singular: bool,
    shift: bool,
    strategy: i32,
    angular: f64,
    zero: f64,
    lapack: Option<&dyn Lapack>,
    cutoff: Option<usize>,
    u: Option<&mut Matrix>,
    v: Option<&mut Matrix>,
) -> (MatrixRank, Option<Vec<f64>>) {
    let cols = a.cols();
    let n = a.rows().max(cols);
    let largest = a.max_absolute_value();
    if !jbe(zero, largest) {
        return (MatrixRank::FAILED, None);
    }
    assert!(
        n > 0,
        "DCM2_matrix_rank (0x6812f0) of an empty matrix reads outside its vector"
    );
    let mut w = vec![0.0; n];
    if !form_nr_svd(a, &mut w, u, v, lapack, cutoff).solved {
        return (MatrixRank::FAILED, None);
    }
    let mut sorted = w.clone();
    sort_descending(&mut sorted);
    let first = sorted[0];
    if !jbe(angular, first) {
        return (MatrixRank::FAILED, None);
    }
    let (gap, step) = limits(strategy, largest, singular, cols);
    let mut index = i64::try_from(cols).unwrap_or(i64::MAX) - 1;
    let mut count = 0_i64;
    let mut value = 0.0;
    for i in (0..n).rev() {
        let previous = value;
        value = sorted[i];
        let at = i64::try_from(i).unwrap_or(i64::MAX);
        if !jbe(angular, previous) {
            index = at;
        } else {
            // `divsd` and `comisd` with `jbe` (0x68171c): the gap test, then `ja` on `1.0 > p`.
            let ratio = value / previous;
            if !jbe(ratio, gap) && 1.0 > previous {
                index = at;
                count = 0;
            } else if !jbe(ratio, step) && 1.0 > previous {
                count = at - index;
            }
        }
        // `comisd p, 1.0` with `ja` (0x681740).
        if previous > 1.0 {
            break;
        }
    }
    let kept = sorted[usize::try_from(index).expect("the kept index is in the vector")];
    // 0x681ae0: with the shift flag, `0.99 · σ_(c + count)`. Else 0x681839: `σ_c · 0.99`.
    let cutoff = if shift {
        0.99 * sorted[usize::try_from(index + count).expect("the shifted index is in the vector")]
    } else {
        kept * 0.99
    };
    let rank = MatrixRank {
        rank: i32::try_from(index + 1).unwrap_or(i32::MAX),
        count: i32::try_from(count).unwrap_or(i32::MAX),
        estimate: kept / first,
        cutoff,
    };
    (rank, Some(w))
}

/// The gap limit and the step limit of [`matrix_rank`] (0x6816a0 thru 0x6817f6). `largest` is `max |a_ij|`.
fn limits(strategy: i32, largest: f64, singular: bool, cols: usize) -> (f64, f64) {
    match strategy {
        STRATEGY_SCALED => {
            let gap = 500.0 * largest;
            if singular {
                (gap * 100.0, 500.0)
            } else if cols <= 4 {
                (gap * 10.0, 50.0)
            } else {
                (gap, 5.0)
            }
        }
        STRATEGY_FIXED => (1.0e10, 1.0e5),
        _ => (0.0, 0.0),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const ANGULAR: f64 = 1.0e-11;
    const ZERO: f64 = 10.0 * f64::EPSILON;

    fn diagonal(values: &[f64]) -> Matrix {
        let n = values.len();
        let mut data = vec![0.0; n * n];
        for (i, v) in values.iter().enumerate() {
            data[i * n + i] = *v;
        }
        Matrix::from_column_major(n, n, data)
    }

    /// A regular diagonal matrix keeps each value. The estimate is the smallest value over the largest value.
    /// Two equal rows are dependent: the left null vector (1, −1)/√2 gives each row the value 1/√2. A regular matrix
    /// gives no dependence. The rank is the rank of `matrix_rank`.
    #[test]
    fn the_row_dependence_marks_the_rows_of_the_null_space() {
        let equal = Matrix::from_row_major(3, 3, &[1.0, 2.0, 0.0, 1.0, 2.0, 0.0, 0.0, 0.0, 3.0]);
        let (rank, d) = matrix_rank_with_dependence(&equal, false, STRATEGY_SCALED, ANGULAR, ZERO, None, None);
        assert_eq!(
            rank,
            matrix_rank(&equal, false, STRATEGY_SCALED, ANGULAR, ZERO, None, None)
        );
        assert_eq!(rank.rank, 2);
        let d = d.expect("a dependence");
        assert!((d[0] - core::f64::consts::FRAC_1_SQRT_2).abs() < 1.0e-12, "{d:?}");
        assert!((d[1] - core::f64::consts::FRAC_1_SQRT_2).abs() < 1.0e-12, "{d:?}");
        assert!(ANGULAR > d[2], "{d:?}");
        let (rank, d) = matrix_rank_with_dependence(
            &diagonal(&[2.0, 0.5]),
            false,
            STRATEGY_SCALED,
            ANGULAR,
            ZERO,
            None,
            None,
        );
        assert_eq!((rank.rank, d), (2, Some(vec![0.0, 0.0])));
    }

    /// With the shift flag, the cutoff is `0.99 · σ_(c + count)`: the step of the values 0.5 and 0.005 gives the
    /// count −1, thus the cutoff of the value 0.5. The rank and the count do not change.
    #[test]
    fn the_shift_flag_moves_the_cutoff_by_the_count() {
        let a = diagonal(&[0.5, 0.005, 4.0]);
        let (plain, _) =
            matrix_rank_with_shifted_dependence(&a, false, false, STRATEGY_SCALED, ANGULAR, ZERO, None, None);
        let (shifted, d) =
            matrix_rank_with_shifted_dependence(&a, false, true, STRATEGY_SCALED, ANGULAR, ZERO, None, None);
        assert_eq!((plain.rank, plain.count, plain.cutoff), (3, -1, 0.005 * 0.99));
        assert_eq!((shifted.rank, shifted.count, shifted.cutoff), (3, -1, 0.99 * 0.5));
        assert_eq!(d, Some(vec![0.0; 3]));
    }

    /// Two equal rows: the kernel and the cokernel have one column each, the null vectors of A and of Aᵀ. A regular
    /// matrix keeps the two identities.
    #[test]
    fn the_null_spaces_are_the_columns_of_the_small_values() {
        let equal = Matrix::from_row_major(3, 3, &[1.0, 2.0, 0.0, 1.0, 2.0, 0.0, 0.0, 0.0, 3.0]);
        let spaces = matrix_rank_with_null_spaces(&equal, ANGULAR, ZERO, None, None);
        assert_eq!(spaces.rank.rank, 2);
        assert_eq!((spaces.kernel.rows(), spaces.kernel.cols()), (3, 1));
        assert_eq!((spaces.cokernel.rows(), spaces.cokernel.cols()), (3, 1));
        let k: Vec<f64> = (0..3).map(|i| spaces.kernel.get(i, 0).unwrap_or(f64::NAN)).collect();
        assert!(
            (k[0] + 2.0 * k[1]).abs() < 1.0e-12 && k[0].abs() > 0.5 && k[2].abs() < 1.0e-12,
            "{k:?}"
        );
        let c: Vec<f64> = (0..3).map(|i| spaces.cokernel.get(i, 0).unwrap_or(f64::NAN)).collect();
        assert!((c[0] + c[1]).abs() < 1.0e-12 && c[2].abs() < 1.0e-12, "{c:?}");
        assert!(spaces.dependence.is_some());
        let regular = diagonal(&[2.0, 0.5]);
        let spaces = matrix_rank_with_null_spaces(&regular, ANGULAR, ZERO, None, None);
        assert_eq!(spaces.rank.rank, 2);
        assert_eq!(spaces.kernel.to_row_major(), vec![1.0, 0.0, 0.0, 1.0]);
        assert_eq!(spaces.cokernel.to_row_major(), vec![1.0, 0.0, 0.0, 1.0]);
    }

    #[test]
    fn a_regular_matrix_has_the_full_rank() {
        let r = matrix_rank(
            &diagonal(&[2.0, 0.5, 4.0]),
            false,
            STRATEGY_FIXED,
            ANGULAR,
            ZERO,
            None,
            None,
        );
        assert_eq!((r.rank, r.count), (3, 0));
        assert_eq!(r.estimate, 0.5 / 4.0);
        assert_eq!(r.cutoff, 0.5 * 0.99);
    }

    /// A value below the angular resolution is not kept.
    #[test]
    fn a_value_below_the_angular_resolution_is_cut() {
        let r = matrix_rank(
            &diagonal(&[2.0, 1.0e-13, 4.0]),
            false,
            STRATEGY_FIXED,
            ANGULAR,
            ZERO,
            None,
            None,
        );
        assert_eq!((r.rank, r.count), (2, 0));
        assert_eq!(r.estimate, 2.0 / 4.0);
    }

    /// A large gap below 1 cuts the values below it. A smaller step only gives the count `i − c`, which is 0 or
    /// less.
    #[test]
    fn a_gap_cuts_and_a_step_counts() {
        let gap = matrix_rank(
            &diagonal(&[0.5, 1.0e-11 * 2.0, 4.0]),
            false,
            STRATEGY_SCALED,
            ANGULAR,
            ZERO,
            None,
            None,
        );
        assert_eq!((gap.rank, gap.count), (2, 0));
        let step = matrix_rank(
            &diagonal(&[0.5, 0.005, 4.0]),
            false,
            STRATEGY_SCALED,
            ANGULAR,
            ZERO,
            None,
            None,
        );
        assert_eq!((step.rank, step.count), (3, -1));
        assert_eq!(limits(7, 1.0, false, 3), (0.0, 0.0));
        assert_eq!(limits(STRATEGY_SCALED, 2.0, true, 9), (100_000.0, 500.0));
        assert_eq!(limits(STRATEGY_SCALED, 2.0, false, 9), (1000.0, 5.0));
    }

    /// A matrix with values below 10ε, or with a largest singular value below the angular resolution, fails.
    #[test]
    fn a_small_matrix_fails() {
        let r = matrix_rank(
            &diagonal(&[1.0e-16, 0.0]),
            false,
            STRATEGY_FIXED,
            ANGULAR,
            ZERO,
            None,
            None,
        );
        assert_eq!(r, MatrixRank::FAILED);
        let r = matrix_rank(
            &diagonal(&[1.0e-14, 0.0]),
            false,
            STRATEGY_FIXED,
            ANGULAR,
            ZERO,
            None,
            None,
        );
        assert_eq!(r, MatrixRank::FAILED);
    }
}
