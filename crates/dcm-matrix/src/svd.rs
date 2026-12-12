//! The singular value decomposition: `form_nr_svd` (0x6b6990), the solve with it, and the truncated
//! SVD of `DCM2_solve_degenerate_linear` (`lin_sys.cpp`, 0x681e60).
//!
//! `form_nr_svd` is `svdcmp` of Numerical Recipes in C (Golub and Reinsch), with zero-based indices and
//! these changes:
//!
//! - The Householder steps use a scale only if it is more than [`TINY`]. Thus a NaN scale skips the
//!   step. Numerical Recipes uses the test `scale != 0`.
//! - The QR phase uses the test `|x| / anorm < 10ε`. Numerical Recipes uses `|x| + anorm == anorm`.
//! - `pythag` is inline. It selects the larger absolute value as `big`, and gives
//!   `sqrt(r * r + 1) * big` with `r = small / big`, or 0.0 if `big` is 0.
//! - The function does not calculate `U` or `V` if the caller does not want them.
//! - After 29 QR sweeps for one singular value, the function fails and changes no output.
//!
//! The singular values are not sorted. `A = U diag(w) V^T`.

use d3u::maths::sqrt;

use crate::general::{Lapack, SolveOutcome};
use crate::ops::maxsd;
use crate::{Matrix, TINY, ZERO_TOLERANCE, uses_lapack};

/// The number of QR passes for one singular value. The original fails at the 30th test.
const QR_PASSES: u32 = 30;

/// Calculate `sqrt(a² + b²)` as the inline code of `form_nr_svd` does.
fn pythag(a: f64, b: f64) -> f64 {
    let (mut big, mut small) = (a.abs(), b);
    if b.abs() > big {
        big = b.abs();
        small = a;
    }
    if big != 0.0 {
        let ratio = small / big;
        sqrt(ratio * ratio + 1.0) * big
    } else {
        0.0
    }
}

/// Return `-|root|` if `f >= 0`, and `|root|` if not: the `-SIGN(sqrt(s), f)` of Numerical Recipes.
fn householder_sign(root: f64, f: f64) -> f64 {
    if f >= 0.0 { -root.abs() } else { root.abs() }
}

/// The body of `form_nr_svd`: `svdcmp` on the column data `a` of an `m x n` matrix.
///
/// On success, `a` holds `U` if `want_u` is set, `w` holds the singular values, and `v` holds `V` in
/// column order. Return `false` after 29 QR sweeps without convergence, or for an `anorm` that is NaN or
/// that is 0 with a NaN value.
///
/// `anorm` 0 with no NaN value means that each value of the bidiagonal form is 0 (each Householder scale
/// is not more than [`TINY`]). The port then gives the converged zero decomposition: each singular value
/// 0, and the accumulated U and V. A defect of the original: its relative test `|x| / anorm < 10ε` gives
/// NaN for 0 / 0, thus the convergence test does not stop, reads `w[-1]` at `l = 0`, and the
/// cancellation loop starts at `l = -1` and writes `rv1[-1]`, before its heap array (the oracle saw
/// "double free or corruption"). The test `|x| + anorm == anorm` of Numerical Recipes converges there.
/// For a NaN value the port returns `false` at `l = 0` and changes no output. O(m n² + n³).
fn svdcmp(a: &mut [f64], m: usize, n: usize, w: &mut [f64], mut v: Option<&mut [f64]>, want_u: bool) -> bool {
    let at = |row: usize, col: usize| row + col * m;
    let vt = |row: usize, col: usize| row + col * n;
    let mut rv1 = vec![0.0_f64; n];
    let (mut g, mut scale, mut anorm) = (0.0_f64, 0.0_f64, 0.0_f64);

    // The Householder reduction to the bidiagonal form.
    for i in 0..n {
        let l = i + 1;
        rv1[i] = g * scale;
        if i >= m {
            w[i] = 0.0;
            anorm = maxsd(rv1[i].abs() + w[i].abs(), anorm);
            (g, scale) = (0.0, 0.0);
            continue;
        }
        scale = 0.0;
        for k in i..m {
            scale += a[at(k, i)].abs();
        }
        if scale.abs() > TINY {
            let mut s = 0.0;
            for k in i..m {
                let value = a[at(k, i)] / scale;
                a[at(k, i)] = value;
                s += value * value;
            }
            let f = a[at(i, i)];
            let g_column = householder_sign(sqrt(s), f);
            let h = f * g_column - s;
            a[at(i, i)] = f - g_column;
            if l != n {
                for j in l..n {
                    let mut sum = 0.0;
                    for k in i..m {
                        sum += a[at(k, i)] * a[at(k, j)];
                    }
                    let factor = sum / h;
                    for k in i..m {
                        a[at(k, j)] = a[at(k, i)] * factor + a[at(k, j)];
                    }
                }
            }
            for k in i..m {
                a[at(k, i)] = a[at(k, i)] * scale;
            }
            w[i] = scale * g_column;
        } else {
            w[i] = scale * 0.0;
        }
        if l == n {
            anorm = maxsd(rv1[i].abs() + w[i].abs(), anorm);
            continue;
        }
        scale = 0.0;
        for k in l..n {
            scale += a[at(i, k)].abs();
        }
        // As in the column step, a NaN scale skips the step.
        let usable = scale.abs() > TINY;
        if !usable {
            anorm = maxsd(rv1[i].abs() + w[i].abs(), anorm);
            g = 0.0;
            continue;
        }
        let mut s = 0.0;
        for k in l..n {
            let value = a[at(i, k)] / scale;
            a[at(i, k)] = value;
            s += value * value;
        }
        let f = a[at(i, l)];
        g = householder_sign(sqrt(s), f);
        let h = f * g - s;
        a[at(i, l)] = f - g;
        for k in l..n {
            rv1[k] = a[at(i, k)] / h;
        }
        if l != m {
            for j in l..m {
                let mut sum = 0.0;
                for k in l..n {
                    sum += a[at(j, k)] * a[at(i, k)];
                }
                for k in l..n {
                    a[at(j, k)] = rv1[k] * sum + a[at(j, k)];
                }
            }
        }
        for k in l..n {
            a[at(i, k)] = a[at(i, k)] * scale;
        }
        anorm = maxsd(rv1[i].abs() + w[i].abs(), anorm);
    }

    // The accumulation of the right-hand transformations.
    if let Some(v) = v.as_deref_mut().filter(|_| n > 0) {
        v[vt(n - 1, n - 1)] = 1.0;
        let mut g = rv1[n - 1];
        for i in (0..n - 1).rev() {
            let l = i + 1;
            if g != 0.0 {
                for j in l..n {
                    v[vt(j, i)] = a[at(i, j)] / a[at(i, l)] / g;
                }
                for j in l..n {
                    let mut sum = 0.0;
                    for k in l..n {
                        sum += a[at(i, k)] * v[vt(k, j)];
                    }
                    for k in l..n {
                        v[vt(k, j)] = v[vt(k, i)] * sum + v[vt(k, j)];
                    }
                }
            }
            for j in l..n {
                v[vt(i, j)] = 0.0;
                v[vt(j, i)] = 0.0;
            }
            v[vt(i, i)] = 1.0;
            g = rv1[i];
        }
    }

    // The accumulation of the left-hand transformations.
    if want_u {
        for i in (0..m.min(n)).rev() {
            let l = i + 1;
            let diagonal = w[i];
            for j in l..n {
                a[at(i, j)] = 0.0;
            }
            if diagonal == 0.0 {
                for j in i..m {
                    a[at(j, i)] = 0.0;
                }
            } else {
                let g = 1.0 / diagonal;
                for j in l..n {
                    let mut sum = 0.0;
                    for k in l..m {
                        sum += a[at(k, i)] * a[at(k, j)];
                    }
                    let factor = sum / a[at(i, i)] * g;
                    for k in i..m {
                        a[at(k, j)] = a[at(k, i)] * factor + a[at(k, j)];
                    }
                }
                for j in i..m {
                    a[at(j, i)] = a[at(j, i)] * g;
                }
            }
            a[at(i, i)] = a[at(i, i)] + 1.0;
        }
    }

    // A bidiagonal form of zeros is diagonal: the converged zero decomposition. `maxsd` leaves `anorm` at 0 also
    // for a NaN value, thus the test reads each value.
    if anorm == 0.0 && w.iter().chain(&rv1).all(|&x| x == 0.0) {
        return true;
    }

    // The diagonalisation of the bidiagonal form.
    for k in (0..n).rev() {
        let mut passes_left = QR_PASSES;
        loop {
            let mut l = k;
            let cancel = loop {
                if rv1[l].abs() / anorm < ZERO_TOLERANCE {
                    break false;
                }
                if l == 0 {
                    // Only `anorm` 0 with a NaN value, or a NaN `anorm`, gets here. The original reads `w[-1]` and
                    // then writes `rv1[-1]`.
                    return false;
                }
                if w[l - 1].abs() / anorm < ZERO_TOLERANCE {
                    break true;
                }
                l -= 1;
            };
            if cancel {
                let nm = l - 1;
                let (mut c, mut s) = (0.0, 1.0);
                for i in l..=k {
                    let f = s * rv1[i];
                    rv1[i] *= c;
                    if f.abs() / anorm < ZERO_TOLERANCE {
                        break;
                    }
                    let g = w[i];
                    let h = pythag(f, g);
                    w[i] = h;
                    let inverse = 1.0 / h;
                    c = g * inverse;
                    s = -f * inverse;
                    if want_u {
                        for j in 0..m {
                            let (y, z) = (a[at(j, nm)], a[at(j, i)]);
                            a[at(j, nm)] = s * z + c * y;
                            a[at(j, i)] = z * c - y * s;
                        }
                    }
                }
            }
            let z = w[k];
            if l == k {
                if 0.0 > z {
                    w[k] = -z;
                    if let Some(v) = v.as_deref_mut() {
                        for j in 0..n {
                            v[vt(j, k)] = -v[vt(j, k)];
                        }
                    }
                }
                break;
            }
            passes_left -= 1;
            if passes_left == 0 {
                return false;
            }
            let mut x = w[l];
            let nm = k - 1;
            let (y, g, h) = (w[nm], rv1[nm], rv1[k]);
            let mut f = ((y - z) * (y + z) + (g + h) * (g - h)) / ((h + h) * y);
            let root = pythag(f, 1.0);
            let signed_root = if 0.0 > f { -root.abs() } else { root.abs() };
            let shift = (x - z) * (z + x);
            f = ((y / (signed_root + f) - h) * h + shift) / x;
            let (mut c, mut s) = (1.0, 1.0);
            for j in l..=nm {
                let i = j + 1;
                let (mut g, mut y) = (rv1[i], w[i]);
                let h = s * g;
                g *= c;
                let z = pythag(f, h);
                rv1[j] = z;
                c = f / z;
                s = h / z;
                f = f / z * x + g * s;
                g = g * c - x * s;
                let h = y * s;
                y *= c;
                if let Some(v) = v.as_deref_mut() {
                    for row in 0..n {
                        let (xv, zv) = (v[vt(row, j)], v[vt(row, i)]);
                        v[vt(row, j)] = s * zv + c * xv;
                        v[vt(row, i)] = zv * c - xv * s;
                    }
                }
                let z = pythag(f, h);
                w[j] = z;
                if z != 0.0 {
                    let inverse = 1.0 / z;
                    c = f * inverse;
                    s = inverse * h;
                }
                f = c * g + s * y;
                x = y * c - g * s;
                if want_u {
                    for row in 0..m {
                        let (yu, zu) = (a[at(row, j)], a[at(row, i)]);
                        a[at(row, j)] = s * zu + c * yu;
                        a[at(row, i)] = zu * c - yu * s;
                    }
                }
            }
            rv1[l] = 0.0;
            rv1[k] = f;
            w[k] = x;
        }
    }
    true
}

/// Calculate the singular value decomposition `A = U diag(w) V^T`: `form_nr_svd` (0x6b6990).
///
/// - If `lapack` is present and `min(rows, cols)` is more than the cutoff, the function calls
///   [`Lapack::form_svd`] (`dgesdd`) and sets [`SolveOutcome::used_lapack`].
/// - If not, it applies `svdcmp` (refer to the module documentation). On success, it writes the
///   `cols` singular values to `w[..cols]`, `U` (`rows x cols`) to `u`, and `V` (`cols x cols`) to `v`.
///   On failure, it does not change the outputs.
///
/// O(rows cols² + cols³).
///
/// # Panics
///
/// If `w` has fewer than `cols` values.
#[must_use]
pub fn form_nr_svd(
    a: &Matrix,
    w: &mut [f64],
    u: Option<&mut Matrix>,
    v: Option<&mut Matrix>,
    lapack: Option<&dyn Lapack>,
    cutoff: Option<usize>,
) -> SolveOutcome {
    let (m, n) = (a.rows(), a.cols());
    if let Some(lapack) = lapack.filter(|_| uses_lapack(m, n, cutoff)) {
        return SolveOutcome {
            solved: lapack.form_svd(a, w, u, v),
            used_lapack: true,
        };
    }
    let mut data = a.as_column_major().to_vec();
    let mut values = vec![0.0; n];
    let mut v_data = v.is_some().then(|| vec![0.0; n * n]);
    if !svdcmp(&mut data, m, n, &mut values, v_data.as_deref_mut(), u.is_some()) {
        return SolveOutcome::default();
    }
    w[..n].copy_from_slice(&values);
    if let Some(u) = u {
        *u = Matrix::from_column_major(m, n, data);
    }
    if let (Some(v), Some(v_data)) = (v, v_data) {
        *v = Matrix::from_column_major(n, n, v_data);
    }
    SolveOutcome {
        solved: true,
        used_lapack: false,
    }
}

/// Write `A v` to `out`: `mat_mul_m_v` (0x6bec80).
///
/// The function sets all of `out` to 0.0, and then adds `a_ij v_j + out_i` column by column.
/// O(rows * cols).
///
/// # Panics
///
/// If `v` has fewer than `cols` values or `out` has fewer than `rows` values.
pub fn mat_mul_m_v(a: &Matrix, v: &[f64], out: &mut [f64]) {
    out.fill(0.0);
    let rows = a.rows();
    for (j, column) in a.as_column_major().chunks_exact(rows.max(1)).take(a.cols()).enumerate() {
        let factor = v[j];
        for (sum, &value) in out[..rows].iter_mut().zip(column) {
            *sum += value * factor;
        }
    }
}

/// Write `A^T v` to `out[..cols]`: `mat_mul_mt_v` (0x6bedc0).
///
/// Each value is a sum from 0.0 in the sequence of the rows. O(rows * cols).
///
/// # Panics
///
/// If `v` has fewer than `rows` values or `out` has fewer than `cols` values.
pub fn mat_mul_mt_v(a: &Matrix, v: &[f64], out: &mut [f64]) {
    let rows = a.rows();
    let data = a.as_column_major();
    for (j, slot) in out[..a.cols()].iter_mut().enumerate() {
        let mut sum = 0.0;
        for (&value, &factor) in data[j * rows..(j + 1) * rows].iter().zip(&v[..rows]) {
            sum += value * factor;
        }
        *slot = sum;
    }
}

/// Solve `A x = -b` with the decomposition `A = U diag(w) V^T`: `solve_general_linear_from_nr_svd` (0x6b9820).
///
/// The function calculates `t = U^T b`, then `t_j = -t_j / w_j`, or 0.0 if `w_j` is 0.0, and writes
/// `x = V t` with [`mat_mul_m_v`]. Thus it sets all of `x` to 0.0 before it writes `x[..cols]`.
/// O(rows * cols + cols²).
///
/// # Panics
///
/// If `b` has fewer values than `U` has rows, `w` has fewer than `cols` values, or `x` has fewer than
/// `cols` values.
pub fn solve_general_linear_from_nr_svd(u: &Matrix, w: &[f64], v: &Matrix, b: &[f64], x: &mut [f64]) {
    let n = v.rows();
    let mut t = vec![0.0; n];
    mat_mul_mt_v(u, b, &mut t);
    for (j, value) in t.iter_mut().enumerate() {
        *value = if w[j] == 0.0 { 0.0 } else { -*value / w[j] };
    }
    mat_mul_m_v(v, &t, x);
}

/// Return the index of the smallest singular value that the truncated SVD keeps.
///
/// This is the rank rule of `DCM2_solve_degenerate_linear` (0x681e60). `sorted` holds the singular
/// values from the largest to the smallest, `rows` is the number of rows of `J`, and `largest` is `max |J_ij|`.
///
/// 1. The gap limit is `largest * 500`, then `* 100` if `rows <= 4`.
/// 2. The index starts at `rows - 1`. The scan goes from the smallest value up. At index `i`, `previous`
///    is `sorted[i + 1]`, or 0.0 for the last index.
/// 3. If the angular resolution is more than `previous`, the index becomes `i`. If not, the index
///    becomes `i` if `sorted[i] / previous` is more than the gap limit and `previous < 1`. A NaN goes
///    to the gap test (`comisd` and `jbe` at 0x6820f9).
/// 4. The scan stops after the test at an index with `previous > 1`.
///
/// Because `previous` starts at 0.0, the first test always sets the index to `cols - 1` for a positive
/// angular resolution. Thus the start value `rows - 1` has an effect only if the angular resolution is
/// 0.0 or less.
///
/// If no test sets the index and `rows - 1` is outside `sorted` (or `rows` is 0), the result is
/// `sorted.len()`: no singular value is truncated. A defect of the original: it then reads
/// `sorted[rows - 1]`, outside its array, for the truncation limit. O(cols).
#[must_use]
pub fn truncation_index(sorted: &[f64], rows: usize, largest: f64, angular_resolution: f64) -> usize {
    let mut gap_limit = largest * 500.0;
    if rows <= 4 {
        gap_limit *= 100.0;
    }
    let mut index = rows.checked_sub(1);
    let mut previous = 0.0;
    for i in (0..sorted.len()).rev() {
        if angular_resolution > previous || (sorted[i] / previous > gap_limit && previous < 1.0) {
            index = Some(i);
        }
        if previous > 1.0 {
            break;
        }
        previous = sorted[i];
    }
    index.filter(|&i| i < sorted.len()).unwrap_or(sorted.len())
}

/// The number of values that the sort of the original sorts by insertion: 0x118 bytes.
const INSERTION_LIMIT: usize = 35;
/// The start value of the pivot generator of the sort. Each call starts with it.
const PIVOT_SEED: i64 = 1234;
/// The modulus of the pivot generator: 2^31 − 1.
const PIVOT_MODULUS: i64 = 2_147_483_647;

/// Sort the values from the largest to the smallest: `d3_stl::sort<reverse_iterator<double *>, less<double>>`
/// (0x6809d0), which `DCM2_solve_degenerate_linear` calls.
///
/// The original sorts the reversed sequence `s` in the order of `<`. This function reverses the values, sorts `s`
/// with the same compares in the same order, and reverses the values again. Thus a NaN goes where the original puts
/// it. Each compare is `a > b` with `comisd` and `ja`, which is false for a NaN.
///
/// - A part with 35 values or fewer gets an insertion sort: a value moves down while the value before it is more.
/// - A larger part gets a partition step. The pivot is a median of three: the middle value and two values at
///   random positions. The generator is `41358 x mod (2^31 − 1)` with the method of Schrage, from the seed 1234.
///   A stack holds the parts, and the right part is the next one.
///
/// O(n²) in the worst case, O(n log n) usually.
pub fn sort_descending(values: &mut [f64]) {
    values.reverse();
    sort_ascending(values);
    values.reverse();
}

/// Sort `s` as the original sorts its reversed sequence (refer to [`sort_descending`]).
fn sort_ascending(s: &mut [f64]) {
    let mut seed = PIVOT_SEED;
    let mut parts = vec![(0, s.len())];
    while let Some((first, last)) = parts.pop() {
        let length = last - first;
        if length <= 1 {
            continue;
        }
        if length <= INSERTION_LIMIT {
            insertion_sort(&mut s[first..last]);
            continue;
        }
        let middle = first + length / 2;
        seed = next_pivot_seed(seed);
        let one = first + pivot_offset(seed, length);
        seed = next_pivot_seed(seed);
        let two = first + pivot_offset(seed, length);
        // The median of three of 0x680c08 thru 0x680e07. The value and the position always agree.
        let (m, a, b) = (s[middle], s[one], s[two]);
        let slot = if a > m {
            if m > b {
                middle
            } else if a > b {
                two
            } else {
                one
            }
        } else if a > b {
            one
        } else if m > b {
            two
        } else {
            middle
        };
        let pivot = s[slot];
        let end = last - 1;
        s[slot] = s[end];
        s[end] = pivot;
        let mut store = first;
        for k in first..end {
            let value = s[k];
            if pivot > value {
                s[k] = s[store];
                s[store] = value;
                store += 1;
            }
        }
        s[end] = s[store];
        s[store] = pivot;
        if store != first {
            // The left part ends after the last value, from the pivot down, that is less than the pivot.
            let left_end = (first + 1..store)
                .rev()
                .find(|&j| pivot > s[j])
                .map_or(first + 1, |j| j + 1);
            parts.push((first, left_end));
        }
        if store + 1 != last {
            // The right part starts at the first value after the pivot that is more than the pivot.
            let right_start = (store + 1..last).find(|&i| s[i] > pivot).unwrap_or(last);
            parts.push((right_start, last));
        }
    }
}

/// The insertion sort of the original: a value moves down while the value before it is more (`ja` at 0x680a39).
fn insertion_sort(s: &mut [f64]) {
    for k in 1..s.len() {
        let value = s[k];
        let mut m = k;
        while m > 0 && s[m - 1] > value {
            s[m] = s[m - 1];
            m -= 1;
        }
        s[m] = value;
    }
}

/// The next value of the pivot generator: `41358 x mod (2^31 − 1)` with the method of Schrage.
const fn next_pivot_seed(x: i64) -> i64 {
    let next = 41_358 * (x % 51_924) - 10_855 * (x / 51_924);
    if next < 0 { next + PIVOT_MODULUS } else { next }
}

/// The offset of a random position in a part of `length` values: `(int)(x / (2^31 − 1) · length)`.
fn pivot_offset(x: i64, length: usize) -> usize {
    // The original converts the two integers to `double` (`cvtsi2sd`) and truncates to a 32-bit `int`.
    let offset = (x as f64 / PIVOT_MODULUS as f64 * length as f64) as i32;
    usize::try_from(offset).unwrap_or_default()
}

/// Solve the degenerate system `J x = -b` with a truncated SVD: `DCM2_solve_degenerate_linear` (0x681e60).
///
/// - `angular_resolution` is the value at byte 96 of `DCM2_manager_globals`, and `zero_tolerance` is the
///   value at byte 104 (10ε).
/// - The function fails if `zero_tolerance` is more than `max |J_ij|`, or if the decomposition fails.
///   A NaN tolerance does not cause a failure (`jbe` at 0x681edb).
/// - It makes `J` a `max(rows, cols) x cols` matrix with zero rows, and calls [`form_nr_svd`].
/// - It sorts a copy of the singular values from the largest to the smallest with [`sort_descending`]. It
///   fails if the first value is less than the angular resolution.
/// - It sets each singular value less than `0.99 * sorted[c]` to 0.0, with `c` from [`truncation_index`].
///   Then it calls [`solve_general_linear_from_nr_svd`].
///
/// If `J` has fewer rows than columns, `U` has `cols` rows. Then the original reads `cols` values of
/// `b`, past the end of a vector of `rows` values. This function reads the values of `b` that are
/// present, and uses 0.0 for the others. If the function fails, it does not change `x`.
///
/// The result tells if the decomposition used LAPACK. The maths adapter of the original then sets the
/// solve status 18. O(rows cols² + cols³).
///
/// # Panics
///
/// If `b` has fewer than `rows` values or `x` has fewer than `cols` values.
#[must_use]
pub fn solve_degenerate_linear(
    j: &Matrix,
    b: &[f64],
    x: &mut [f64],
    angular_resolution: f64,
    zero_tolerance: f64,
    lapack: Option<&dyn Lapack>,
    cutoff: Option<usize>,
) -> SolveOutcome {
    let (m, n) = (j.rows(), j.cols());
    assert!(
        b.len() >= m && x.len() >= n,
        "the degenerate solve of a {m} x {n} matrix must have {m} values of b and {n} values of x, but has {} and {}",
        b.len(),
        x.len()
    );
    let rows = m.max(n);
    let mut padded = Matrix::zeros(rows, n);
    for col in 0..n {
        for row in 0..m {
            padded.data[row + col * rows] = j.data[row + col * m];
        }
    }
    let largest = j.max_absolute_value();
    if zero_tolerance > largest || n == 0 {
        return SolveOutcome::default();
    }
    let mut w = vec![0.0; n];
    let mut u = Matrix::zeros(m, n);
    let mut v = Matrix::zeros(n, n);
    let svd = form_nr_svd(&padded, &mut w, Some(&mut u), Some(&mut v), lapack, cutoff);
    let failed = SolveOutcome {
        solved: false,
        used_lapack: svd.used_lapack,
    };
    if !svd.solved {
        return failed;
    }
    let mut sorted = w.clone();
    sort_descending(&mut sorted);
    if angular_resolution > sorted[0] {
        return failed;
    }
    // An index after the last value truncates no singular value.
    if let Some(&kept) = sorted.get(truncation_index(&sorted, m, largest, angular_resolution)) {
        let limit = 0.99 * kept;
        for value in &mut w {
            if limit > *value {
                *value = 0.0;
            }
        }
    }
    let rhs: Vec<f64> = (0..u.rows()).map(|k| b.get(k).copied().unwrap_or(0.0)).collect();
    solve_general_linear_from_nr_svd(&u, &w, &v, &rhs, x);
    svd
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Return `U diag(w) V^T`.
    fn product(u: &Matrix, w: &[f64], v: &Matrix) -> Matrix {
        let (m, n) = (u.rows(), v.rows());
        let mut out = Matrix::zeros(m, n);
        for i in 0..m {
            for j in 0..n {
                let mut sum = 0.0;
                for (k, wk) in w.iter().enumerate() {
                    sum += u.get(i, k).unwrap() * wk * v.get(j, k).unwrap();
                }
                *out.get_mut(i, j).unwrap() = sum;
            }
        }
        out
    }

    /// Return the decomposition, or fail the test.
    fn decompose(a: &Matrix) -> (Matrix, Vec<f64>, Matrix) {
        let (mut u, mut v) = (Matrix::default(), Matrix::default());
        let mut w = vec![0.0; a.cols()];
        let outcome = form_nr_svd(a, &mut w, Some(&mut u), Some(&mut v), None, None);
        assert_eq!(
            outcome,
            SolveOutcome {
                solved: true,
                used_lapack: false
            }
        );
        (u, w, v)
    }

    #[test]
    fn pythag_selects_the_larger_value() {
        assert_eq!(pythag(3.0, 4.0), 5.0);
        assert_eq!(pythag(-4.0, 3.0), 5.0);
        assert_eq!(pythag(0.0, 0.0), 0.0);
        assert_eq!(pythag(0.0, -2.0), 2.0);
        assert!(pythag(f64::NAN, 1.0).is_nan());
    }

    #[test]
    fn the_decomposition_of_a_diagonal_matrix_gives_its_absolute_values() {
        let a = Matrix::from_row_major(3, 3, &[2.0, 0.0, 0.0, 0.0, -3.0, 0.0, 0.0, 0.0, 0.5]);
        let (u, w, v) = decompose(&a);
        assert_eq!(w, vec![2.0, 3.0, 0.5]);
        assert_eq!(product(&u, &w, &v), a);
    }

    #[test]
    fn the_decomposition_rebuilds_a_tall_and_a_wide_matrix() {
        let tall = Matrix::from_row_major(4, 3, &[1.0, 2.0, 0.5, -1.0, 0.0, 3.0, 2.0, 1.0, 1.0, 0.0, -2.0, 4.0]);
        let wide = tall.transpose();
        for a in [tall, wide] {
            let (u, w, v) = decompose(&a);
            assert!(w.iter().all(|&value| value >= 0.0), "{w:?}");
            let rebuilt = product(&u, &w, &v);
            for (x, y) in rebuilt.as_column_major().iter().zip(a.as_column_major()) {
                assert!((x - y).abs() < 1e-13, "{x} {y}");
            }
        }
    }

    #[test]
    fn the_decomposition_without_u_and_v_gives_the_same_values() {
        let a = Matrix::from_row_major(3, 2, &[1.0, 2.0, 3.0, 4.0, 5.0, 6.0]);
        let (_, full, _) = decompose(&a);
        let mut w = vec![0.0; 2];
        assert!(form_nr_svd(&a, &mut w, None, None, None, None).solved);
        assert_eq!(w, full);
    }

    #[test]
    fn a_zero_matrix_has_the_zero_decomposition_where_the_original_reads_outside_its_arrays() {
        let (u, w, v) = decompose(&Matrix::zeros(2, 2));
        assert_eq!(w, vec![0.0; 2]);
        assert_eq!(u.to_row_major(), vec![1.0, 0.0, 0.0, 1.0]);
        assert_eq!(v.to_row_major(), vec![1.0, 0.0, 0.0, 1.0]);
        // A NaN value fails, and a failure does not change w.
        let mut w = vec![7.0; 2];
        let outcome = form_nr_svd(
            &Matrix::from_row_major(2, 2, &[f64::NAN; 4]),
            &mut w,
            None,
            None,
            None,
            None,
        );
        assert!(!outcome.solved);
        assert_eq!(w, vec![7.0; 2]);
    }

    #[test]
    fn a_householder_step_needs_a_scale_more_than_tiny() {
        // For [1, s], the row step of i = 0 has the scale |s| after the column step. With s = 1e-30,
        // the original skips the row step, thus V stays I before the sign change of column 0.
        let (_, _, skipped) = decompose(&Matrix::from_row_major(1, 2, &[1.0, TINY]));
        assert_eq!(skipped.get(1, 1), Some(1.0));
        let (_, _, applied) = decompose(&Matrix::from_row_major(1, 2, &[1.0, 2.0 * TINY]));
        assert!(applied.get(1, 1).unwrap() < 0.0, "{applied:?}");
    }

    #[test]
    fn the_svd_solve_inverts_a_full_rank_matrix() {
        let a = Matrix::from_row_major(3, 3, &[2.0, 1.0, 1.0, 4.0, -6.0, 0.0, -2.0, 7.0, 2.0]);
        let (u, w, v) = decompose(&a);
        let mut x = vec![5.0; 4];
        solve_general_linear_from_nr_svd(&u, &w, &v, &[-5.0, 2.0, -9.0], &mut x);
        for (value, expected) in x.iter().zip([1.0, 1.0, 2.0, 0.0]) {
            assert!((value - expected).abs() < 1e-13, "{x:?}");
        }
        assert_eq!(x[3], 0.0, "the product sets all of x to zero first");
    }

    #[test]
    fn the_matrix_vector_products_add_in_sequence() {
        let a = Matrix::from_row_major(2, 3, &[1.0, 2.0, 3.0, 4.0, 5.0, 6.0]);
        let mut out = [9.0; 3];
        mat_mul_m_v(&a, &[1.0, 0.0, -1.0], &mut out);
        assert_eq!(out, [-2.0, -2.0, 0.0]);
        mat_mul_mt_v(&a, &[1.0, -1.0], &mut out);
        assert_eq!(out, [-3.0, -3.0, -3.0]);
    }

    #[test]
    fn the_sort_of_the_original_gives_the_descending_order_of_finite_values() {
        // 8 and 200 values: the insertion sort, and the partition steps with the pivot generator.
        for count in [8_usize, 200] {
            let mut values: Vec<f64> = (0..count).map(|k| ((k * 7919 % 1009) as f64) - 500.0).collect();
            let mut expected = values.clone();
            expected.sort_by(|p, q| q.total_cmp(p));
            sort_descending(&mut values);
            assert_eq!(values, expected);
        }
    }

    #[test]
    fn the_pivot_generator_is_the_minimal_standard_with_41358() {
        // 41358 · 1234 = 51035772 is less than 2^31 − 1.
        assert_eq!(next_pivot_seed(1234), 51_035_772);
        assert_eq!(next_pivot_seed(PIVOT_MODULUS - 1), PIVOT_MODULUS - 41_358);
    }

    #[test]
    fn the_rank_rule_cuts_below_the_angular_resolution() {
        // previous = 0 sets index 2. 1e-12 is less than the resolution: index 1. Then 5 > 1 stops.
        assert_eq!(truncation_index(&[10.0, 5.0, 1e-12], 3, 10.0, 1e-8), 1);
        // No value below the resolution and no gap: the index stays at the smallest value.
        assert_eq!(truncation_index(&[10.0, 5.0, 2.0], 3, 10.0, 1e-8), 2);
    }

    #[test]
    fn the_rank_rule_cuts_after_a_large_gap_below_one() {
        // rows <= 4: the gap limit is 1 * 500 * 100 = 50000. 1 / 1e-7 = 1e7 is more than the limit.
        assert_eq!(truncation_index(&[1.0, 1e-7], 2, 1.0, 1e-10), 0);
        // The ratio 1e4 is more than 500 but less than 50000: a cut with 5 rows, no cut with 4 rows.
        assert_eq!(truncation_index(&[1.0, 1e-4], 5, 1.0, 1e-10), 0);
        assert_eq!(truncation_index(&[1.0, 1e-4], 4, 1.0, 1e-10), 1);
        // A gap above 1 is not a cut: previous must be less than 1.
        assert_eq!(truncation_index(&[1e9, 2.0], 5, 1.0, 1e-10), 1);
    }

    #[test]
    fn the_rank_rule_stops_after_a_value_more_than_one() {
        // The scan does a test at index 1 with previous = 1e-9 (a cut), then at index 0 with previous = 2, and stops.
        assert_eq!(truncation_index(&[100.0, 2.0, 1e-9], 5, 100.0, 1e-10), 1);
        // The scan stops at index 1 (previous = 1.2), thus it does no test of the gap 1e12 / 1.5 at index 0.
        assert_eq!(truncation_index(&[1e12, 1.5, 1.2], 5, 1.0, 1e-10), 2);
    }

    #[test]
    fn the_rank_rule_boundaries_are_strict() {
        // previous = 1.0 does not stop the scan, but the next value up does.
        assert_eq!(truncation_index(&[3.0, 1.5, 1.0, 0.5], 5, 1.0, 2.0), 0);
        let above_one = 1.0 + f64::EPSILON;
        assert_eq!(truncation_index(&[3.0, 1.5, above_one, 0.5], 5, 1.0, 2.0), 1);
        // A ratio equal to the gap limit 500 is not a cut.
        assert_eq!(truncation_index(&[250.0, 0.5], 5, 1.0, 1e-10), 1);
        assert_eq!(truncation_index(&[251.0, 0.5], 5, 1.0, 1e-10), 0);
        // A resolution equal to previous goes to the gap test (here no cut), not to the cut below it.
        assert_eq!(truncation_index(&[1.0, 1e-8], 5, 1e6, 1e-8), 1);
        assert_eq!(truncation_index(&[1.0, 1e-8], 5, 1e6, 2e-8), 0);
        // A NaN resolution goes to the gap test: 1 / 0.5 is not a gap.
        assert_eq!(truncation_index(&[1.0, 0.5], 5, 1.0, f64::NAN), 1);
    }

    #[test]
    fn a_value_equal_to_the_limit_stays() {
        // J = diag(1, w). With the resolution 0.995, the cut index is 0 and the limit is 0.99 * 1.
        let mut x = [0.0; 2];
        let equal = Matrix::from_row_major(2, 2, &[1.0, 0.0, 0.0, 0.99]);
        assert!(solve_degenerate_linear(&equal, &[-1.0, -1.0], &mut x, 0.995, ZERO_TOLERANCE, None, None).solved);
        assert!((x[0] - 1.0).abs() < 1e-15 && (x[1] - 1.0 / 0.99).abs() < 1e-15, "{x:?}");
        let below = Matrix::from_row_major(2, 2, &[1.0, 0.0, 0.0, f64::from_bits(0.99_f64.to_bits() - 1)]);
        assert!(solve_degenerate_linear(&below, &[-1.0, -1.0], &mut x, 0.995, ZERO_TOLERANCE, None, None).solved);
        assert!((x[0] - 1.0).abs() < 1e-15 && x[1] == 0.0, "{x:?}");
    }

    #[test]
    fn a_nan_tolerance_does_not_stop_the_degenerate_solve() {
        let mut x = [0.0; 2];
        let j = Matrix::from_row_major(2, 2, &[1.0, 0.0, 0.0, 1.0]);
        assert!(solve_degenerate_linear(&j, &[-1.0, -1.0], &mut x, 1e-10, f64::NAN, None, None).solved);
    }

    #[test]
    fn the_rank_rule_keeps_the_start_value_only_without_a_positive_resolution() {
        // With a resolution of 0, the ratio 0 / 0 is NaN, thus no test sets the index.
        assert_eq!(truncation_index(&[0.0, 0.0], 1, 1.0, 0.0), 0);
        // The start value 2 is outside the array, where the original reads past it: the index 2 after the last
        // value truncates nothing.
        assert_eq!(truncation_index(&[0.0, 0.0], 3, 1.0, 0.0), 2);
        // The ratio 1 / 0 is infinite: a cut at index 0.
        assert_eq!(truncation_index(&[1.0, 0.0], 3, 1.0, 0.0), 0);
        assert_eq!(truncation_index(&[], 0, 1.0, 1.0), 0);
    }

    #[test]
    fn a_truncation_index_after_the_last_value_truncates_nothing() {
        // A zero 3 x 2 matrix with the tolerance and the resolution 0: the zero decomposition, no index from the
        // two zero values, and the start value 2 of 3 rows is outside them. The solve skips the zero values, thus
        // x = 0, where the original reads outside its arrays.
        let j = Matrix::zeros(3, 2);
        let mut x = [5.0; 2];
        assert!(solve_degenerate_linear(&j, &[-1.0, -1.0, 0.0], &mut x, 0.0, 0.0, None, None).solved);
        assert_eq!(x, [0.0; 2]);
    }

    #[test]
    fn the_degenerate_solve_drops_the_small_singular_value() {
        let j = Matrix::from_row_major(2, 2, &[1.0, 0.0, 0.0, 1e-14]);
        let mut x = [0.0; 2];
        let outcome = solve_degenerate_linear(&j, &[-1.0, -1.0], &mut x, 1e-10, ZERO_TOLERANCE, None, None);
        assert!(outcome.solved && !outcome.used_lapack);
        assert_eq!(x, [1.0, 0.0]);
    }

    #[test]
    fn the_degenerate_solve_gives_the_minimum_norm_step_of_a_wide_matrix() {
        let j = Matrix::from_row_major(1, 2, &[1.0, 1.0]);
        let mut x = [0.0; 2];
        assert!(solve_degenerate_linear(&j, &[-2.0], &mut x, 1e-10, ZERO_TOLERANCE, None, None).solved);
        for value in x {
            assert!((value - 1.0).abs() < 1e-15, "{x:?}");
        }
    }

    #[test]
    fn the_degenerate_solve_fails_for_a_small_matrix_or_a_small_largest_value() {
        let mut x = [3.0; 2];
        let tiny = Matrix::from_row_major(1, 2, &[ZERO_TOLERANCE / 2.0, 0.0]);
        assert!(!solve_degenerate_linear(&tiny, &[1.0], &mut x, 1e-10, ZERO_TOLERANCE, None, None).solved);
        let at_limit = Matrix::from_row_major(1, 2, &[ZERO_TOLERANCE, 0.0]);
        assert!(solve_degenerate_linear(&at_limit, &[1.0], &mut x, 1e-20, ZERO_TOLERANCE, None, None).solved);
        x = [3.0; 2];
        let small = Matrix::from_row_major(1, 2, &[1e-9, 0.0]);
        assert!(!solve_degenerate_linear(&small, &[1.0], &mut x, 1e-8, ZERO_TOLERANCE, None, None).solved);
        assert_eq!(x, [3.0; 2]);
    }
}
