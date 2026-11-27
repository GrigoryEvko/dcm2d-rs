//! The banded LU of the spline solver: `DCM2_matrix_non_cyclic_banded` (unit `banded`, vtable 0xD8C7A8).
//!
//! The original is the `bandec` and `banbks` of Numerical Recipes with indices from 0. Row i of the compact storage
//! holds the `m1 + m2 + 1` values of the band, and the value at the column j is at the index `m1 + j − i` of the row
//! (`operator()`, 0x2b5ba0, slot 2 of the vtable). `factorise` (0x2b3940, slot 3) gives the LU factors with partial
//! pivots, and `solve` (0x2b3df0, slot 4) gives the solution of `A x = −b`, as the other solvers of this crate.
//!
//! The vector loops of the original do the same operations of each value in the same order as the scalar loops.
//! Thus the port uses only the scalar form.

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
}
