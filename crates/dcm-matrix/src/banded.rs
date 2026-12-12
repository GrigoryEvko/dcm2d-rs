//! The banded LU of the spline solver: `DCM2_matrix_non_cyclic_banded` (unit `banded`, vtable 0xD8C7A8), and the
//! cyclic banded matrix of a periodic spline, `DCM2_matrix_cyclic_banded` (vtable 0xD8C7E8, [`CyclicBanded`]).
//!
//! The original is the `bandec` and `banbks` of Numerical Recipes with indices from 0. Row i of the compact storage
//! holds the `m1 + m2 + 1` values of the band, and the value at the column j is at the index `m1 + j − i` of the row
//! (`operator()`, 0x2b5ba0, slot 2 of the vtable). `factorise` (0x2b3940, slot 3) gives the LU factors with partial
//! pivots, and `solve` (0x2b3df0, slot 4) gives the solution of `A x = −b`, as the other solvers of this crate.
//!
//! The vector loops of the original do the same operations of each value in the same order as the scalar loops.
//! Thus the port uses only the scalar form.

use crate::{LuSolver, Matrix};

/// The pivot that `factorise` (0x2b3940) writes for a zero pivot: 1e-20 (0xb88cb0).
pub const TINY_PIVOT: f64 = 1.0e-20;

/// A banded matrix and its LU factors: `DCM2_matrix_non_cyclic_banded` (0x138 bytes).
#[derive(Clone, PartialEq, Debug)]
pub struct NonCyclicBanded {
    /// The number of subdiagonals (+8)
    m1: usize,
    /// The number of superdiagonals (+12)
    m2: usize,
    /// The number of rows (+16)
    n: usize,
    /// The compact rows (+24): n rows of `m1 + m2 + 1` values
    rows: Vec<f64>,
    /// The multipliers of the lower factor (the `matrix(n, m1)` at +32, in column order)
    lower: Vec<f64>,
    /// The pivot row of each step (the `DCM2_int_vector` at +256)
    pivots: Vec<usize>,
    /// The byte +20: 1 after the constructor and a factorisation, 0 after a zero pivot
    factorised: bool,
}

impl NonCyclicBanded {
    /// `DCM2_matrix_non_cyclic_banded(m1, m2, n)` (0x2b4960) and `initialise` (0x2b4780): a band of zeros. O(n (m1 +
    /// m2)).
    #[must_use]
    pub fn new(m1: usize, m2: usize, n: usize) -> Self {
        Self {
            m1,
            m2,
            n,
            rows: vec![0.0; n * (m1 + m2 + 1)],
            lower: vec![0.0; n * m1],
            pivots: vec![0; n],
            factorised: true,
        }
    }

    /// Return the number of subdiagonals, the number of superdiagonals, and the number of rows.
    #[must_use]
    pub const fn shape(&self) -> (usize, usize, usize) {
        (self.m1, self.m2, self.n)
    }

    /// Return the byte +20: `false` after a zero pivot.
    #[must_use]
    pub const fn factorised(&self) -> bool {
        self.factorised
    }

    /// The width of a compact row: `m1 + m2 + 1`.
    const fn width(&self) -> usize {
        self.m1 + self.m2 + 1
    }

    /// `operator()(i, j)` (0x2b5ba0): the value at the row `i` and the column `j`, at the index `m1 + j − i` of the
    /// compact row `i`. O(1).
    ///
    /// # Panics
    ///
    /// If the column is outside the band of the row.
    pub fn entry_mut(&mut self, i: usize, j: usize) -> &mut f64 {
        let k = (self.m1 + j)
            .checked_sub(i)
            .filter(|&k| k < self.width())
            .unwrap_or_else(|| panic!("the column {j} is outside the band of the row {i}"));
        let w = self.width();
        &mut self.rows[i * w + k]
    }

    /// `factorise(tol, globals)` (0x2b3940): `bandec` of Numerical Recipes. The two arguments are not read. Return
    /// `false` for a zero pivot: the pivot becomes [`TINY_PIVOT`] and the byte +20 becomes 0. O(n m1 (m1 + m2)).
    ///
    /// 1. The first m1 rows move to the left by m1 − i values, and the free values at the right become 0.
    /// 2. For each column k: the pivot is the first value of largest magnitude in the rows k thru l − 1, with l =
    ///    min(m1 + k + 1, n). A value takes the place of the pivot only if `|value| > |pivot|`. Then the rows
    ///    interchange, and
    ///    each row r after k gets `a[r][j − 1] = a[r][j] − a[k][j] f` with `f = a[r][0] / a[k][0]`.
    pub fn factorise(&mut self) -> bool {
        let (m1, n, w) = (self.m1, self.n, self.width());
        self.factorised = true;
        for i in 0..m1 {
            let shift = m1 - i;
            let row = &mut self.rows[i * w..(i + 1) * w];
            row.copy_within(shift..w, 0);
            row[w - shift..].fill(0.0);
        }
        let mut l = m1;
        for k in 0..n {
            if l < n {
                l += 1;
            }
            let mut pivot = self.rows[k * w];
            let mut p = k;
            for j in k + 1..l {
                let value = self.rows[j * w];
                // `ucomisd` with `cmova` gives the row, and `cmpnltsd` with `blendvpd` gives the pivot: a NaN changes
                // neither.
                if value.abs() > pivot.abs() {
                    p = j;
                }
                if pivot.abs() < value.abs() {
                    pivot = value;
                }
            }
            self.pivots[k] = p;
            if pivot == 0.0 {
                self.rows[k * w] = TINY_PIVOT;
                self.factorised = false;
                return false;
            }
            if p != k {
                for j in 0..w {
                    self.rows.swap(k * w + j, p * w + j);
                }
            }
            for r in k + 1..l {
                let f = self.rows[r * w] / self.rows[k * w];
                self.lower[k + (r - k - 1) * n] = f;
                for j in 1..w {
                    self.rows[r * w + j - 1] = self.rows[r * w + j] - self.rows[k * w + j] * f;
                }
                self.rows[r * w + w - 1] = 0.0;
            }
        }
        true
    }

    /// `solve(b, tol)` (0x2b3df0): `banbks` of Numerical Recipes for the right side −b. The tolerance is not read.
    /// The result replaces `b`. O(n (m1 + m2)).
    ///
    /// The original negates each value of `b` first (`xorpd` with the sign bit). Then the forward pass interchanges
    /// the values of each pivot and subtracts `lower × b[k]`, and the back pass subtracts `a[i][k] b[i + k]` for k = 1
    /// thru l − 1, in this sequence, and divides by the pivot.
    ///
    /// # Panics
    ///
    /// If `b` does not hold n values.
    pub fn solve(&self, b: &mut [f64]) {
        let (m1, n, w) = (self.m1, self.n, self.width());
        assert_eq!(
            b.len(),
            n,
            "the right side of a banded solve must have one value for each row"
        );
        for v in b.iter_mut() {
            *v = f64::from_bits(v.to_bits() ^ 0x8000_0000_0000_0000);
        }
        let mut l = m1;
        for k in 0..n {
            let p = self.pivots[k];
            if p != k {
                b.swap(k, p);
            }
            if l < n {
                l += 1;
            }
            for r in k + 1..l {
                b[r] -= self.lower[k + (r - k - 1) * n] * b[k];
            }
        }
        let mut l = 1;
        for i in (0..n).rev() {
            let mut sum = b[i];
            for k in 1..l {
                sum -= self.rows[i * w + k] * b[k + i];
            }
            b[i] = sum / self.rows[i * w];
            if l < w {
                l += 1;
            }
        }
    }
}

/// The solver of a factorised [`CyclicBanded`]: the objects +48 thru +96 of the original.
#[derive(Clone, PartialEq, Debug)]
enum CyclicSolver {
    /// No factorisation: the pointers of `clean_up_solver` (0x2b4bc0) are null
    Unfactorised,
    /// The band B (+48) of the values that do not wrap, with no corner (the corner size +32 is 0 or less)
    Band(NonCyclicBanded),
    /// The band B (+48) and the corner of the wrapped values: the rows P (+56), the n × k matrix V = B⁻¹ U (+72), and
    /// the k × k matrix (I + V_P)⁻¹ (+80)
    Corner {
        /// The band of the values that do not wrap
        band: NonCyclicBanded,
        /// The row of each corner column (+56)
        rows: Vec<usize>,
        /// The solution of B for each corner column (+72), in column order
        v: Matrix,
        /// The inverse of the corner matrix (+80)
        inverse: Matrix,
    },
    /// The dense LU (+96) of the whole matrix, after a zero pivot of B
    Dense(LuSolver),
}

/// A cyclic banded matrix and its factors: `DCM2_matrix_cyclic_banded` (0x68 bytes, vtable 0xD8C7E8).
///
/// The matrix of a periodic spline solve: row i holds the `m1 + m2 + 1` values of the band, and a column outside
/// 0 thru n − 1 wraps to the other end (`operator()`, 0x2b5bc0). The band can be wider than n: then two slots of a row
/// are one column, and the slot of a value depends on the column that the caller gives.
///
/// `factorise` (0x2b4e00) splits the matrix into the band B of the values that do not wrap (a [`NonCyclicBanded`]) and
/// the k corner columns of the wrapped values. It solves B for each corner column (the matrix V) and inverts the
/// corner matrix I + V_P with the dense LU (`matrix::inverse`, [`crate::system::inverse`]). `solve` (0x2b4230) then
/// gives the solution of B and corrects it with V and the inverse: the formula of Sherman, Morrison, and Woodbury. If
/// B has a zero pivot, a dense [`LuSolver`] of the whole matrix takes its place.
#[derive(Clone, PartialEq, Debug)]
pub struct CyclicBanded {
    /// The number of subdiagonals (+8)
    m1: usize,
    /// The number of superdiagonals (+12)
    m2: usize,
    /// The number of rows (+16)
    n: usize,
    /// The compact rows (+24): n rows of `m1 + m2 + 1` values
    rows: Vec<f64>,
    /// The byte +20: 1 after the constructor and a factorisation, 0 after a failure of the corner inverse or of the
    /// dense LU
    factorised: bool,
    /// The factors
    solver: CyclicSolver,
}

impl CyclicBanded {
    /// `DCM2_matrix_cyclic_banded(m1, m2, n)` (0x2b4900) and `initialise` (0x2b4840): a band of zeros. O(n (m1 + m2)).
    #[must_use]
    pub fn new(m1: usize, m2: usize, n: usize) -> Self {
        Self {
            m1,
            m2,
            n,
            rows: vec![0.0; n * (m1 + m2 + 1)],
            factorised: true,
            solver: CyclicSolver::Unfactorised,
        }
    }

    /// Return the number of subdiagonals, the number of superdiagonals, and the number of rows.
    #[must_use]
    pub const fn shape(&self) -> (usize, usize, usize) {
        (self.m1, self.m2, self.n)
    }

    /// Return the byte +20: `false` after a failed factorisation.
    #[must_use]
    pub const fn factorised(&self) -> bool {
        self.factorised
    }

    /// The width of a compact row: `m1 + m2 + 1`.
    const fn width(&self) -> usize {
        self.m1 + self.m2 + 1
    }

    /// The slot of the column `j` in the compact row `i` (`operator()`, 0x2b5bc0): s = m1 + j − i, then s + n if s
    /// is negative, else s − n if j − i > m2. O(1).
    ///
    /// # Panics
    ///
    /// If the slot is outside the row: the original reads outside its array.
    fn slot(&self, i: usize, j: usize) -> usize {
        let (m1, m2, n) = (signed(self.m1), signed(self.m2), signed(self.n));
        let d = signed(j) - signed(i);
        let mut s = m1 + d;
        if s < 0 {
            s += n;
        } else if d > m2 {
            s -= n;
        }
        usize::try_from(s)
            .ok()
            .filter(|&s| s < self.width())
            .unwrap_or_else(|| panic!("the column {j} is outside the cyclic band of the row {i}"))
    }

    /// The value at the row `i` and the column `j` ([`Self::slot`]). O(1).
    fn entry(&self, i: usize, j: usize) -> f64 {
        self.rows[i * self.width() + self.slot(i, j)]
    }

    /// `operator()(i, j)` (0x2b5bc0): the value at the row `i` and the column `j`, at the slot s = m1 + j − i of the
    /// compact row, then s + n if s is negative, else s − n if j − i > m2. O(1).
    ///
    /// # Panics
    ///
    /// If the slot is outside the row.
    pub fn entry_mut(&mut self, i: usize, j: usize) -> &mut f64 {
        let k = i * self.width() + self.slot(i, j);
        &mut self.rows[k]
    }

    /// `factorise(tol, globals)` (0x2b4e00). The two arguments go only to the band, which does not read them.
    /// Return `false` if the corner inverse or the dense LU fails. O(n (m1 + m2)² + n k (m1 + m2) + k³) for the k
    /// corner columns, or O(n³) for the dense LU.
    ///
    /// 1. The band B (m1, m2, n) gets the value of each column j of the row i from max(0, i − m1) thru min(i + m2,
    ///    n − 1). Then [`NonCyclicBanded::factorise`].
    /// 2. With no zero pivot: the corner sizes k2 = m2 (or n − m1 − 1 if n − m1 ≤ m2) and k1 = m1 (or n − m2 − 1 if
    ///    n − m2 ≤ m1), and k = k1 + k2. If k ≤ 0, the result is `true`.
    /// 3. For each column c < k2: the side holds −A(r, c) for the rows r from n − k2 + c, else 0. For each column c
    ///    < k1: the side holds −A(r, n − k1 + c) for the rows r thru c, else 0. [`NonCyclicBanded::solve`] of each
    ///    side gives the columns of V, in this sequence.
    /// 4. The rows P are i for i < k2, else i + n − k. The corner matrix holds V(P(i), j) at (i, j), plus 1.0 on the
    ///    diagonal, and [`crate::system::inverse`] gives its inverse and the result.
    /// 5. After a zero pivot of B: a dense n × n matrix gets A(i, j) for the columns j from i − m1 up to i + m2 − 1
    ///    (the original stops before i + m2), each wrapped into 0 thru n − 1. Its [`LuSolver::initialise`] gives the
    ///    result.
    ///
    /// # Panics
    ///
    /// For a negative corner size with k > 0, and for a wrapped column that is still outside 0 thru n − 1: the
    /// original reads and writes outside its arrays.
    pub fn factorise(&mut self) -> bool {
        self.factorised = true;
        let (m1, m2, n) = (self.m1, self.m2, self.n);
        let mut band = NonCyclicBanded::new(m1, m2, n);
        for i in 0..n {
            for j in i.saturating_sub(m1)..=(i + m2).min(n - 1) {
                *band.entry_mut(i, j) = self.entry(i, j);
            }
        }
        if !band.factorise() {
            return self.factorise_dense();
        }
        let (sn, sm1, sm2) = (signed(n), signed(m1), signed(m2));
        let k2 = if sn - sm1 <= sm2 { sn - sm1 - 1 } else { sm2 };
        let k1 = if sn - sm2 <= sm1 { sn - sm2 - 1 } else { sm1 };
        if k1 + k2 <= 0 {
            self.solver = CyclicSolver::Band(band);
            return true;
        }
        let (Ok(k1), Ok(k2)) = (usize::try_from(k1), usize::try_from(k2)) else {
            panic!(
                "the corner sizes {k1} and {k2} of DCM2_matrix_cyclic_banded::factorise (0x2b4e00) write before its arrays"
            )
        };
        let k = k1 + k2;
        let mut v = Matrix::zeros(n, k);
        let mut side = vec![0.0; n];
        for c in 0..k2 {
            let start = n - k2 + c;
            side[..start].fill(0.0);
            for (r, value) in side.iter_mut().enumerate().skip(start) {
                *value = -self.entry(r, c);
            }
            band.solve(&mut side);
            v.data[c * n..(c + 1) * n].copy_from_slice(&side);
        }
        for c in 0..k1 {
            let column = n - k1 + c;
            for (r, value) in side.iter_mut().enumerate().take(c + 1) {
                *value = -self.entry(r, column);
            }
            side[c + 1..].fill(0.0);
            band.solve(&mut side);
            v.data[(k2 + c) * n..(k2 + c + 1) * n].copy_from_slice(&side);
        }
        let rows: Vec<usize> = (0..k).map(|i| if i < k2 { i } else { i + n - k }).collect();
        let mut corner = Matrix::zeros(k, k);
        for (i, &r) in rows.iter().enumerate() {
            for j in 0..k {
                corner.data[i + j * k] = v.data[r + j * n];
            }
            corner.data[i + i * k] += 1.0;
        }
        let mut inverse = Matrix::zeros(k, k);
        let result = crate::system::inverse(&corner, &mut inverse, false);
        if !result {
            self.factorised = false;
        }
        self.solver = CyclicSolver::Corner { band, rows, v, inverse };
        result
    }

    /// The dense LU of [`Self::factorise`] after a zero pivot of the band (0x2b4e00, the decompiled lines 782 thru
    /// 862). O(n³).
    fn factorise_dense(&mut self) -> bool {
        let (m1, m2, n) = (signed(self.m1), signed(self.m2), signed(self.n));
        let mut dense = Matrix::zeros(self.n, self.n);
        for i in 0..self.n {
            let si = signed(i);
            for j in si - m1..si + m2 {
                let mut w = if j >= 0 { j } else { j + n };
                if w >= n {
                    w -= n;
                }
                let w = usize::try_from(w).unwrap_or_else(|_| {
                    panic!(
                        "the wrapped column {w} of DCM2_matrix_cyclic_banded::factorise (0x2b4e00) is before its array"
                    )
                });
                dense.data[i + self.n * w] = self.entry(i, w);
            }
        }
        let mut lu = LuSolver::new(&dense);
        let result = lu.initialise();
        if !result {
            self.factorised = false;
        }
        self.solver = CyclicSolver::Dense(lu);
        result
    }

    /// `solve(b, tol)` (0x2b4230): the solution of `A x = −b` replaces `b`. The tolerance goes only to the band, which
    /// does not read it. O(n (m1 + m2 + k) + k²), or O(n²) for the dense LU.
    ///
    /// The dense LU gives the solution at once ([`LuSolver::solve`]). Else [`NonCyclicBanded::solve`] gives x, and
    /// with corner columns: t = −x(P), u = (I + V_P)⁻¹ t, and x(r) = (V u)(r) + x(r), each sum from 0.0 in the sequence
    /// of the columns.
    ///
    /// # Panics
    ///
    /// Before a factorisation (the original reads a null pointer), and if `b` does not hold n values.
    pub fn solve(&self, b: &mut [f64]) {
        match &self.solver {
            CyclicSolver::Unfactorised => {
                panic!("DCM2_matrix_cyclic_banded::solve (0x2b4230) before a factorisation reads a null pointer")
            }
            CyclicSolver::Dense(lu) => lu.solve(b),
            CyclicSolver::Band(band) => band.solve(b),
            CyclicSolver::Corner { band, rows, v, inverse } => {
                band.solve(b);
                let k = rows.len();
                let t: Vec<f64> = rows.iter().map(|&r| -b[r]).collect();
                let u: Vec<f64> = (0..k)
                    .map(|j| {
                        let mut sum = 0.0;
                        for (l, tl) in t.iter().enumerate() {
                            sum += inverse.data[j + l * k] * tl;
                        }
                        sum
                    })
                    .collect();
                for (r, value) in b.iter_mut().enumerate().take(self.n) {
                    let mut sum = 0.0;
                    for (l, ul) in u.iter().enumerate() {
                        sum += v.data[r + l * self.n] * ul;
                    }
                    // The original adds the sum to the value (`addsd`): the two orders give the same bits.
                    *value += sum;
                }
            }
        }
    }
}

/// A size or an index as an `i64`, for the signed arithmetic of the original.
fn signed(value: usize) -> i64 {
    i64::try_from(value).expect("a size of a banded matrix fits in an i64")
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Make the band of a dense matrix in row order.
    fn band(m1: usize, m2: usize, dense: &[&[f64]]) -> NonCyclicBanded {
        let n = dense.len();
        let mut a = NonCyclicBanded::new(m1, m2, n);
        for (i, row) in dense.iter().enumerate() {
            for (j, &v) in row.iter().enumerate() {
                if j + m1 >= i && j <= i + m2 {
                    *a.entry_mut(i, j) = v;
                }
            }
        }
        a
    }

    #[test]
    fn a_tridiagonal_system_gives_the_solution_of_the_negated_side() {
        let mut a = band(1, 1, &[&[2.0, 1.0, 0.0], &[1.0, 2.5, 1.0], &[0.0, 1.0, 2.5]]);
        assert!(a.factorise());
        assert_eq!(
            (a.lower.clone(), a.pivots.clone()),
            (vec![0.5, 0.5, 0.0], vec![0, 1, 2])
        );
        // A (1, 1, 1) = (3, 4.5, 3.5), thus the side (−3, −4.5, −3.5) gives (1, 1, 1).
        let mut b = [-3.0, -4.5, -3.5];
        a.solve(&mut b);
        assert_eq!(b, [1.0, 1.0, 1.0]);
    }

    #[test]
    fn a_full_band_interchanges_the_rows_of_a_larger_pivot() {
        let mut a = band(1, 1, &[&[1.0, 2.0], &[4.0, 3.0]]);
        assert_eq!(a.shape(), (1, 1, 2));
        assert!(a.factorised());
        assert!(a.factorise());
        assert_eq!(a.pivots, [1, 1]);
        // A (1, 2) = (5, 10).
        let mut b = [-5.0, -10.0];
        a.solve(&mut b);
        assert_eq!(b, [1.0, 2.0]);
    }

    #[test]
    fn a_zero_pivot_writes_the_tiny_pivot_and_fails() {
        let mut a = band(0, 1, &[&[0.0, 1.0], &[0.0, 1.0]]);
        assert!(!a.factorise());
        assert!(!a.factorised());
        assert_eq!(a.rows[0].to_bits(), 0x3bc7_9ca1_0c92_4223);
    }

    #[test]
    #[should_panic(expected = "outside the band")]
    fn an_entry_outside_the_band_stops() {
        let mut a = NonCyclicBanded::new(1, 0, 3);
        let _ = a.entry_mut(0, 1);
    }

    /// Make a cyclic band of a dense matrix in row order: the value of each column j of the row i from i − m1 thru
    /// i + m2, with j wrapped into 0 thru n − 1.
    fn cyclic(m1: usize, m2: usize, dense: &[&[f64]]) -> CyclicBanded {
        let n = dense.len();
        let mut a = CyclicBanded::new(m1, m2, n);
        for (i, row) in dense.iter().enumerate() {
            for d in 0..=m1 + m2 {
                let j = (i + n + d - m1) % n;
                *a.entry_mut(i, j) = row[j];
            }
        }
        a
    }

    #[test]
    fn a_column_of_a_cyclic_band_wraps_to_the_other_end() {
        let mut a = CyclicBanded::new(1, 1, 4);
        *a.entry_mut(0, 3) = 5.0;
        *a.entry_mut(3, 0) = 7.0;
        // The column 3 of the row 0 is the column −1 (the slot 0), and the column 0 of the row 3 is the column 4.
        assert_eq!(a.rows[0], 5.0);
        assert_eq!(a.rows[3 * 3 + 2], 7.0);
        assert_eq!(a.shape(), (1, 1, 4));
    }

    #[test]
    fn a_cyclic_tridiagonal_system_gives_the_solution_of_the_negated_side() {
        let mut a = cyclic(
            1,
            1,
            &[
                &[4.0, 1.0, 0.0, 1.0],
                &[1.0, 4.0, 1.0, 0.0],
                &[0.0, 1.0, 4.0, 1.0],
                &[1.0, 0.0, 1.0, 4.0],
            ],
        );
        assert!(a.factorise());
        assert!(a.factorised());
        // The corner has the columns 0 and 3: the rows P are 0 and 3.
        let CyclicSolver::Corner { rows, .. } = &a.solver else {
            panic!("a band with corner values gives the corner solver")
        };
        assert_eq!(rows, &[0, 3]);
        // A (1, 2, 3, 4) = (10, 12, 18, 20).
        let mut b = [-10.0, -12.0, -18.0, -20.0];
        a.solve(&mut b);
        for (x, expected) in b.iter().zip([1.0, 2.0, 3.0, 4.0]) {
            assert!((x - expected).abs() < 1.0e-12, "{b:?}");
        }
    }

    #[test]
    fn a_zero_pivot_of_the_band_takes_the_dense_lu_without_the_last_superdiagonal() {
        // The band B has the column 0 of zeros in the reach of the first pivot. The dense matrix of the original stops
        // before the column i + m2, thus it is (0, 0, 2), (0, 3, 0), (0, 1, 2): singular.
        let mut a = cyclic(1, 1, &[&[0.0, 1.0, 2.0], &[0.0, 3.0, 1.0], &[1.0, 1.0, 2.0]]);
        assert!(!a.factorise());
        assert!(!a.factorised());
        assert!(matches!(a.solver, CyclicSolver::Dense(_)));
    }

    #[test]
    #[should_panic(expected = "before a factorisation")]
    fn a_cyclic_solve_before_the_factorisation_stops() {
        CyclicBanded::new(1, 1, 3).solve(&mut [0.0; 3]);
    }
}
