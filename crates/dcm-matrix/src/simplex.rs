//! The two-phase tableau simplex of the original: `DCubed::dcm2::matrix::v1::simplex` (unit `matrix_simplex`).
//!
//! The simplex solves `A x = b` with `x ≥ 0` and minimises `costᵀ x`. The tableau has m + 1 rows and
//! columns: the column 0 is the objective, the columns 1 to n are the unknowns, the columns n + 1 to n + m are the
//! artificial unknowns of phase 1, and the last column is the right-hand side. Row 0 is the objective row.
//!
//! The original keeps the tableau two times in compressed columns (`sparse_col<double>`): `rows` (+48) has one
//! column for each tableau row, and `cols` (+168) has one column for each tableau column. Some steps write 0.0 into
//! an entry of only one of the two copies and keep the entry. A pivot (`sparse_col<double>::pivot`, 0x6c8bd0) builds
//! `rows` again and makes `cols` its transpose. Thus this module keeps the two copies and changes them as the
//! original does. The basis is two index vectors: the column of each row (+608) and the row of each column (+688),
//! with −1 for none.
//!
//! [`Simplex::solve`] (0x6c8070) has three phases:
//!
//! 1. [`Simplex::form_tableau`] (0x6c4230), then [`Simplex::do_it`] (0x6c3560) until the callback accepts the
//!    artificial values ([`Simplex::artificial_variables_satisfied`], 0x6c18b0) or no pivot improves the objective.
//! 2. [`Simplex::remove_artificial_variables`] (0x6c6f20) with the objective `lower` (+16), then `do_it`.
//! 3. [`Simplex::setup_minimise_variables`] (0x6c5390) with the objective `cost` (+24), then `do_it` and
//!    [`Simplex::output_solution`] (0x6c1290).
//!
//! The pivot choice ([`Simplex::best_pivot`], 0x6c1cf0) uses the minimum ratio test in each column with a negative
//! reduced cost. With the byte +36 (`DCM2_simplex_solve` gives 1), the candidates go into a list that an insertion
//! sort orders by `faster_pivot_info::operator<` (0x6c8a80), and the first candidate that [`Simplex::check_pivot`]
//! (0x6c0590) accepts is the pivot. `check_pivot` calculates the solution after the pivot, and
//! [`Simplex::check_solution`] (0x6bfde0) gives the residual `A x − b` to the callback.

use crate::sparse::SparseCol;
use crate::{Matrix, ZERO_TOLERANCE};

/// The tolerance of the reduced cost in [`Simplex::best_pivot`]: the bits of `1e3 · ZERO_TOLERANCE` that the
/// original compares with `d / ‖row 0‖` (0x6c1e27).
const REDUCED_COST_TOLERANCE: f64 = -2.220_446_049_250_313e-13;

/// The drop tolerance of the pivot that [`Simplex::do_pivot`] (0x6c1790) gives to `sparse_col<double>::pivot`.
const PIVOT_EPS: f64 = 1.0e-32;

/// The limit of `|pivot|` in `faster_pivot_info::operator<` (0x6c8a80): the bits 0x3FEF_FFFF_FFFF_FFEC.
const UNIT_PIVOT: f64 = 0.999_999_999_999_997_8;

/// The largest list of pivot candidates that the insertion sort of [`Simplex::best_pivot`] orders: 0x578 bytes of
/// 40-byte items. A longer list goes to a randomised quicksort first.
const INSERTION_SORT_LIMIT: usize = 35;

/// The two functions that the simplex calls (the function pointers +720 and +728 with the data +712).
pub trait SimplexCallbacks {
    /// The test of the residual vector `r` (`constraints_satisfied`, 0xad1090, in `DCM2_simplex_solve`). The flag is
    /// the argument of `artificial_variables_satisfied`.
    fn constraints_satisfied(&mut self, flag: bool, r: &[f64]) -> bool;

    /// The abort test (`aborting_simplex`, 0xad0d70), which `do_it` calls at each 100th iteration from 0.
    fn aborting(&mut self) -> bool;
}

/// One pivot candidate of [`Simplex::best_pivot`]: `faster_pivot_info` (40 bytes).
#[derive(Clone, Copy, PartialEq, Debug)]
struct PivotInfo {
    /// The tableau row (+8)
    row: i32,
    /// The tableau column (+12)
    col: usize,
    /// The pivot value (+16)
    pivot: f64,
    /// The improvement of the objective, `|ratio · reduced cost|` (+24)
    improvement: f64,
    /// The index of the reduced cost in the objective row (+32)
    index: usize,
}

impl PivotInfo {
    /// `faster_pivot_info::operator<(other)` (0x6c8a80). O(1).
    ///
    /// A negative row gives `false`. If one of the two pivots is not more than [`UNIT_PIVOT`] in size: two pivots
    /// that differ by less than 10ε compare the improvements (if they differ by 10ε or more, the larger improvement
    /// comes first), then the indices. Else the improvements come first (a difference of more than 10ε), then the
    /// indices (pivots that differ by not more than 10ε). In the other cases the larger pivot comes first.
    fn less(&self, other: &Self) -> bool {
        if self.row < 0 {
            return false;
        }
        let (x, y) = (self.pivot, other.pivot);
        if x.abs() <= UNIT_PIVOT || y.abs() <= UNIT_PIVOT {
            if (y - x).abs() < ZERO_TOLERANCE {
                if (other.improvement - self.improvement).abs() >= ZERO_TOLERANCE {
                    return self.improvement > other.improvement;
                }
                return self.index < other.index;
            }
        } else {
            if (other.improvement - self.improvement).abs() > ZERO_TOLERANCE {
                return self.improvement > other.improvement;
            }
            if (y - x).abs() <= ZERO_TOLERANCE {
                return self.index < other.index;
            }
        }
        x > y
    }
}

/// `maxsd a, b`: `a` if `a > b`, else `b`.
fn maxsd(a: f64, b: f64) -> f64 {
    if a > b { a } else { b }
}

/// `DCubed::dcm2::matrix::v1::simplex` (0x2f0 bytes): the problem, the two copies of the tableau, and the basis.
#[derive(Clone, Debug)]
pub struct Simplex<'a> {
    /// The matrix A (+0), m × n
    a: &'a Matrix,
    /// The right-hand side b (+8), m values
    b: &'a [f64],
    /// The objective of phase 2 (+16)
    lower: &'a [f64],
    /// The objective of phase 3 (+24)
    cost: &'a [f64],
    /// The iteration limit (+32): a value of 0 or less gives no limit other than twice the tableau columns
    limit: i32,
    /// The byte +36: the candidate list of [`Self::best_pivot`]
    faster: bool,
    /// The tableau rows as the columns of a sparse matrix (+48)
    rows: SparseCol,
    /// The tableau columns (+168)
    cols: SparseCol,
    /// The tableau rows before the last pivot (the alternate buffers of +48, with the count +152)
    previous: Option<SparseCol>,
    /// The basic column of each tableau row (+608)
    row_basis: Vec<i32>,
    /// The basic row of each tableau column (+688)
    col_row: Vec<i32>,
    /// The phase (+704)
    phase: i32,
    /// The smallest pivot value of the present `do_it` (+736)
    pub min_pivot: f64,
    /// The largest pivot value of the present `do_it` (+744)
    pub max_pivot: f64,
}

impl<'a> Simplex<'a> {
    /// The constructor `simplex(A, b, lower, cost, data, satisfied, out, aborting, limit, faster)` (0x6c1420): the
    /// phase −1 and empty tableaux. O(1).
    #[must_use]
    pub fn new(a: &'a Matrix, b: &'a [f64], lower: &'a [f64], cost: &'a [f64], limit: i32, faster: bool) -> Self {
        Self {
            a,
            b,
            lower,
            cost,
            limit,
            faster,
            rows: SparseCol::default(),
            cols: SparseCol::default(),
            previous: None,
            row_basis: Vec::new(),
            col_row: Vec::new(),
            phase: -1,
            min_pivot: f64::MAX,
            max_pivot: 0.0,
        }
    }

    /// The number of tableau columns: the rows of the sparse matrix +48.
    fn tableau_cols(&self) -> usize {
        self.rows.rows()
    }

    /// The number of tableau rows: the columns of the sparse matrix +48.
    fn tableau_rows(&self) -> usize {
        self.rows.cols()
    }

    /// The right-hand side of the tableau row `r`, or 0.0 if the row has no entry in the last column.
    fn rhs(&self, r: usize) -> f64 {
        self.rows.last_row_value(r)
    }

    /// Put a dense tableau into the two sparse copies, as the end of `form_tableau` does. O(rows · cols).
    fn store(&mut self, t: &Matrix) {
        self.cols = SparseCol::from_dense(t);
        self.rows = self.cols.transpose();
    }

    /// `simplex::solve()` (0x6c8070): the three phases. The result is 0 if the callback accepted the artificial
    /// values, 1 if phase 1 found no pivot, 2 if phase 1 failed, and 3 if phase 2 failed. `out` gets the solution
    /// (+40). O(iterations · nnz).
    pub fn solve(&mut self, callbacks: &mut dyn SimplexCallbacks, out: &mut [f64]) -> i32 {
        self.phase = 1;
        self.form_tableau();
        let mut more = true;
        if !self.do_it(callbacks, &mut more) {
            return 2;
        }
        let result = i32::from(more);
        if !self.artificial_variables_satisfied(callbacks, false) {
            return 2;
        }
        if !self.remove_artificial_variables() {
            return result;
        }
        self.phase = 2;
        if !self.do_it(callbacks, &mut more) {
            return 3;
        }
        self.setup_minimise_variables();
        self.phase = 3;
        let _ = self.do_it(callbacks, &mut more);
        self.output_solution(out);
        result
    }

    /// `simplex::form_tableau()` (0x6c4230): the tableau of phase 1. O(m · (n + m)).
    ///
    /// Row 0 has 1.0 in the column 0 and in each artificial column. Row i + 1 has the row i of A, negated if
    /// `b[i] < 0`, 1.0 in its artificial column n + 1 + i, and `|b[i]|` (the same test) in the last column. Then row 0
    /// gets `row 0 − row j` for each row j in sequence. The basis is the artificial column n + j for the row j, and
    /// the column 0 for row 0.
    pub fn form_tableau(&mut self) {
        let (m, n) = (self.a.rows(), self.a.cols());
        let (rows, cols) = (m + 1, m + n + 2);
        self.row_basis.resize(rows, 0);
        self.col_row.resize(cols, 0);
        let mut t = Matrix::zeros(rows, cols);
        let set = |t: &mut Matrix, r: usize, c: usize, v: f64| *t.get_mut(r, c).expect("in the tableau") = v;
        set(&mut t, 0, 0, 1.0);
        for i in 0..m {
            set(&mut t, 0, n + 1 + i, 1.0);
        }
        for i in 0..m {
            let negative = self.b[i] < 0.0;
            for j in 0..n {
                let v = self.a.get(i, j).expect("in A");
                set(&mut t, i + 1, 1 + j, if negative { -v } else { v });
            }
            set(&mut t, i + 1, n + 1 + i, 1.0);
            set(&mut t, i + 1, cols - 1, if negative { -self.b[i] } else { self.b[i] });
        }
        for j in 1..rows {
            for c in 0..cols {
                let v = t.get(0, c).expect("in the tableau") - t.get(j, c).expect("in the tableau");
                set(&mut t, 0, c, v);
            }
        }
        self.row_basis.fill(-1);
        self.col_row.fill(-1);
        self.col_row[0] = 0;
        self.row_basis[0] = 0;
        for j in 1..rows {
            self.row_basis[j] = i32::try_from(n + j).expect("a column index fits in i32");
            self.col_row[n + j] = i32::try_from(j).expect("a row index fits in i32");
        }
        self.store(&t);
    }

    /// `simplex::do_it(&more)` (0x6c3560): the pivots of one phase. The result is `false` if the iteration limit
    /// (twice the tableau columns, or +32 if less and more than 0) or the abort callback stops the loop. O(iterations
    /// · nnz).
    ///
    /// Each iteration: the abort callback at each 100th iteration from 0. In phase 1, a `true` of
    /// [`Self::artificial_variables_satisfied`] clears `more` and ends the loop. In the later phases, a right-hand
    /// side of row 0 that is missing or less than 10ε in size ends the loop. Then [`Self::best_pivot`] (no pivot ends
    /// the loop) and [`Self::do_pivot`]. A failed pivot puts the basis back. In the phases 2 and 3, after the first
    /// iteration, a pivot that decreases the right-hand side of row 0 is undone (the previous tableau and basis come
    /// back) and ends the loop.
    pub fn do_it(&mut self, callbacks: &mut dyn SimplexCallbacks, more: &mut bool) -> bool {
        self.min_pivot = f64::MAX;
        self.max_pivot = 0.0;
        *more = true;
        let mut limit = 2 * i32::try_from(self.tableau_cols()).expect("the columns fit in i32");
        if self.limit > 0 {
            limit = limit.min(self.limit);
        }
        let mut iteration = 0;
        while iteration < limit {
            if iteration % 100 == 0 && callbacks.aborting() {
                return false;
            }
            if self.phase == 1 {
                if self.artificial_variables_satisfied(callbacks, true) {
                    *more = false;
                    return true;
                }
            } else {
                let range = self.rows.column_range(0);
                if range.is_empty()
                    || self.rows.row_indices()[range.end - 1] + 1 != self.tableau_cols()
                    || self.rows.values()[range.end - 1].abs() < ZERO_TOLERANCE
                {
                    return true;
                }
            }
            let Some((row, col, pivot)) = self.best_pivot(callbacks) else {
                return true;
            };
            let saved = (self.col_row.clone(), self.row_basis.clone());
            let before = self.rhs(0);
            if !self.do_pivot(row, col, pivot) {
                (self.col_row, self.row_basis) = saved;
                return true;
            }
            if self.phase > 1 && iteration != 0 && before > self.rhs(0) {
                if let Some(previous) = self.previous.as_mut() {
                    std::mem::swap(&mut self.rows, previous);
                    self.cols = self.rows.transpose();
                }
                (self.col_row, self.row_basis) = saved;
                return true;
            }
            iteration += 1;
        }
        false
    }

    /// `simplex::do_pivot(row, col, pivot)` (0x6c1790). The result is `false` for the pivot value 0.0. O(nnz).
    ///
    /// The pivot value updates the smallest (+736) and the largest (+744) pivot. The basis gets `col` for `row`, and
    /// the old basic column of the row gets no row. Each right-hand side of the rows 1 and more that is negative
    /// becomes 0.0 in the copy +48. Then `sparse_col<double>::pivot` with the drop tolerance 1e-32.
    pub fn do_pivot(&mut self, row: usize, col: usize, pivot: f64) -> bool {
        if self.min_pivot > pivot {
            self.min_pivot = pivot;
        }
        if pivot > self.max_pivot {
            self.max_pivot = pivot;
        }
        if let Ok(old) = usize::try_from(self.row_basis[row]) {
            self.col_row[old] = -1;
        }
        self.row_basis[row] = i32::try_from(col).expect("a column index fits in i32");
        self.col_row[col] = i32::try_from(row).expect("a row index fits in i32");
        let last = self.tableau_cols() - 1;
        for j in 1..self.tableau_rows() {
            let range = self.rows.column_range(j);
            if !range.is_empty() && self.rows.row_indices()[range.end - 1] == last {
                let v = &mut self.rows.values_mut()[range.end - 1];
                if *v < 0.0 {
                    *v = 0.0;
                }
            }
        }
        match self.rows.pivot(row, col, PIVOT_EPS, pivot, &mut self.cols) {
            Some(previous) => {
                self.previous = Some(previous);
                true
            }
            None => false,
        }
    }

    /// `simplex::best_pivot(&row, &col, &pivot)` (0x6c1cf0): the pivot of the next iteration, or `None`.
    /// O(nnz + k log k) in the candidates.
    ///
    /// 1. ‖row 0‖ = max · √(Σ (v / max)²) over the entries of row 0, with max the largest `|v|` (`maxsd`).
    /// 2. Each entry of row 0 in a column c from 1 until the last column: a reduced cost d that is not negative is
    ///    skipped, and a d with `d / ‖row 0‖ ≥ −1e3·10ε` becomes 0.0 in the copy +48 and is skipped.
    /// 3. The ratio test of column c in the copy +168, with t = 10ε · ‖column c‖: each entry of a row r ≥ 1 with a
    ///    value a > 0 (an a with `t > a` becomes 0.0 and is skipped) gives the ratio `rhs(r) / a`. The smallest
    ///    ratio wins. For an equal ratio, the smaller right-hand side gives the row, and a right-hand side that is
    ///    not more than the right-hand side of the best row keeps the pivot and the ratio of the best row.
    /// 4. The improvement is `|ratio · d|`. With the byte +36, the candidates are sorted by
    ///    `faster_pivot_info::operator<` and the first that [`Self::check_pivot`] accepts is the pivot. Else the largest pivot
    ///    wins (two pivots that differ by less than 10ε compare the improvements, then the earlier entry).
    ///
    /// # Panics
    ///
    /// For more than 35 candidates (the randomised quicksort of the original has no port).
    pub fn best_pivot(&mut self, callbacks: &mut dyn SimplexCallbacks) -> Option<(usize, usize, f64)> {
        let range = self.rows.column_range(0);
        if range.is_empty() {
            return None;
        }
        let mut largest = 0.0;
        for k in range.clone() {
            largest = maxsd(self.rows.values()[k].abs(), largest);
        }
        let mut sum = 0.0;
        for k in range.clone() {
            let q = self.rows.values()[k] / largest;
            sum += q * q;
        }
        let norm = largest * d3u::maths::sqrt(sum);
        let last = self.tableau_cols() - 1;
        let mut candidates = Vec::new();
        let (mut best_index, mut best_improvement, mut best_pivot) = (None, f64::MIN, f64::MIN);
        let mut chosen = None;
        for k in range {
            let c = self.rows.row_indices()[k];
            if c >= last {
                break;
            }
            if c == 0 {
                continue;
            }
            let d = self.rows.values()[k];
            if d >= 0.0 {
                continue;
            }
            if d / norm >= REDUCED_COST_TOLERANCE {
                self.rows.values_mut()[k] = 0.0;
                continue;
            }
            let column = self.cols.column_range(c);
            if column.is_empty() {
                continue;
            }
            let mut squares = 0.0;
            for p in column.clone() {
                let v = self.cols.values()[p];
                squares += v * v;
            }
            let tolerance = ZERO_TOLERANCE * d3u::maths::sqrt(squares);
            let (mut row, mut ratio, mut pivot) = (None, f64::MAX, 0.0);
            for p in column {
                let r = self.cols.row_indices()[p];
                if r == 0 {
                    continue;
                }
                let a = self.cols.values()[p];
                if a <= 0.0 {
                    continue;
                }
                if tolerance > a {
                    self.cols.values_mut()[p] = 0.0;
                    continue;
                }
                let rhs = self.rhs(r);
                let candidate = rhs / a;
                match row {
                    None => (pivot, ratio, row) = (a, candidate, Some(r)),
                    Some(best) if candidate <= ratio => {
                        if candidate == ratio {
                            let best_rhs = self.rhs(best);
                            // 0x6c1f10: `cmplesd` and two `blendvpd`, and the row from `rhs < best_rhs`.
                            let keep = best_rhs <= rhs;
                            if rhs < best_rhs {
                                row = Some(r);
                            }
                            if !keep {
                                (pivot, ratio) = (a, candidate);
                            }
                        } else {
                            (pivot, ratio, row) = (a, candidate, Some(r));
                        }
                    }
                    Some(_) => {}
                }
            }
            let Some(row) = row else {
                continue;
            };
            let improvement = (ratio * d).abs();
            if self.faster {
                candidates.push(PivotInfo {
                    row: i32::try_from(row).expect("a row index fits in i32"),
                    col: c,
                    pivot,
                    improvement,
                    index: k,
                });
                continue;
            }
            let worse = if (pivot - best_pivot).abs() < ZERO_TOLERANCE {
                if (improvement - best_improvement).abs() >= ZERO_TOLERANCE {
                    best_improvement > improvement
                } else {
                    best_index.is_some_and(|b| k > b)
                }
            } else {
                best_pivot > pivot
            };
            if !worse {
                best_index = Some(k);
                best_improvement = improvement;
                best_pivot = pivot;
                chosen = Some((row, c, pivot));
            }
        }
        if !self.faster {
            return chosen;
        }
        assert!(
            candidates.len() <= INSERTION_SORT_LIMIT,
            "the randomised quicksort of more than 35 pivot candidates in simplex::best_pivot (0x6c1cf0) has no port"
        );
        insertion_sort(&mut candidates);
        candidates.into_iter().find_map(|info| {
            let row = usize::try_from(info.row).expect("a candidate has a row");
            self.check_pivot(callbacks, row, info.col, info.pivot)
                .then_some((row, info.col, info.pivot))
        })
    }

    /// `simplex::check_pivot(row, col, pivot, &error, &objective, &norm)` (0x6c0590): the test of a pivot before it
    /// occurs. The result is `false` if the pivot decreases the right-hand side of row 0, else the result of
    /// [`Self::check_solution`] with the basis after the pivot. O(rows + nnz).
    ///
    /// The solution after the pivot has the tableau columns 0 to c − 1 (c the tableau columns): t = rhs(row) /
    /// pivot for `col`, `rhs(k) − a·t` for each other row k with an entry a in column `col` (`rhs(k)` for a = 0.0),
    /// and `rhs(k)` for each row with no entry, each at the basic column of its row. The sum of the squares of these
    /// values gives the norm, which no caller reads.
    #[must_use]
    pub fn check_pivot(&self, callbacks: &mut dyn SimplexCallbacks, row: usize, col: usize, pivot: f64) -> bool {
        let size = self.tableau_cols() - 1;
        let mut solution = vec![0.0; size];
        let t = self.rhs(row) / pivot;
        if col < size {
            solution[col] = t;
        }
        let mut squares = t * t;
        let basic = |k: usize| usize::try_from(self.row_basis[k]).ok().filter(|&b| b < size);
        let mut next = 0;
        for p in self.cols.column_range(col) {
            let k = self.cols.row_indices()[p];
            for q in next..k {
                let rhs = self.rhs(q);
                squares += rhs * rhs;
                if let Some(b) = basic(q) {
                    solution[b] = rhs;
                    if q == 0 && self.rhs(0) > rhs {
                        return false;
                    }
                }
            }
            next = k + 1;
            if k == row {
                continue;
            }
            let a = self.cols.values()[p];
            let mut rhs = self.rhs(k);
            if a == 0.0 {
                squares += rhs * rhs;
                let Some(b) = basic(k) else {
                    continue;
                };
                solution[b] = rhs;
            } else {
                rhs -= a * t;
                squares += rhs * rhs;
                if let Some(b) = basic(k) {
                    solution[b] = rhs;
                }
            }
            if k == 0 && self.rhs(0) > rhs {
                return false;
            }
        }
        for q in next..self.tableau_rows() {
            let rhs = self.rhs(q);
            squares += rhs * rhs;
            if let Some(b) = basic(q) {
                solution[b] = rhs;
            }
        }
        let _norm = d3u::maths::sqrt(squares);
        let mut row_basis = self.row_basis.clone();
        let mut col_row = self.col_row.clone();
        if let Ok(old) = usize::try_from(row_basis[row]) {
            col_row[old] = -1;
        }
        row_basis[row] = i32::try_from(col).expect("a column index fits in i32");
        col_row[col] = i32::try_from(row).expect("a row index fits in i32");
        self.check_solution(callbacks, &solution, &col_row).0
    }

    /// `simplex::check_solution(solution, row_basis, col_row, &error)` (0x6bfde0): the residual of a solution of the
    /// tableau, and the result of the callback with it. The second value is the error `‖r‖`. O(m · n).
    ///
    /// x is the solution in the columns 1 to n, and r = `A x − b` (each sum `s + A_ij x_j` from 0.0). In phase 1, r
    /// first gets the value of each basic artificial unknown, negated if `b[i] < 0` (the test `b[i] >= 0.0`).
    #[must_use]
    pub fn check_solution(
        &self,
        callbacks: &mut dyn SimplexCallbacks,
        solution: &[f64],
        col_row: &[i32],
    ) -> (bool, f64) {
        let (m, n) = (self.a.rows(), self.a.cols());
        let mut r = vec![0.0; m];
        if self.phase == 1 {
            for (i, ri) in r.iter_mut().enumerate() {
                if col_row[n + 1 + i] >= 0 {
                    let v = solution[n + 1 + i];
                    *ri = if self.b[i] >= 0.0 { v } else { -v };
                }
            }
        }
        let x = &solution[1..=n];
        let mut d: Vec<f64> = (0..m)
            .map(|i| {
                x.iter()
                    .enumerate()
                    .fold(0.0, |s, (j, &xj)| s + self.a.get(i, j).expect("in A") * xj)
            })
            .collect();
        if m == self.b.len() {
            for (di, bi) in d.iter_mut().zip(self.b) {
                *di -= bi;
            }
        }
        for (ri, di) in r.iter_mut().zip(&d) {
            *ri += di;
        }
        let error = d3u::maths::sqrt(r.iter().fold(0.0, |s, v| s + v * v));
        (callbacks.constraints_satisfied(false, &r), error)
    }

    /// `simplex::artificial_variables_satisfied(flag)` (0x6c18b0). The result is the result of the callback with the
    /// value of each artificial unknown (0.0 if not basic). O(m · nnz).
    ///
    /// After a `true`, each artificial column from n + 1 that is basic in a row r leaves the basis: the right-hand
    /// side of row r becomes 0.0 in the copy +48. Each entry of row r in the columns 0 to n with a size not more than
    /// 10ε · ‖row r‖ becomes 0.0, and the largest value of the other entries (`maxsd`) gives the pivot column. If
    /// none, the entry with the largest size less than −10ε (none after the first scan). Then [`Self::do_pivot`].
    pub fn artificial_variables_satisfied(&mut self, callbacks: &mut dyn SimplexCallbacks, flag: bool) -> bool {
        let (m, n) = (self.a.rows(), self.a.cols());
        let mut values = vec![0.0; m];
        for (i, v) in values.iter_mut().enumerate() {
            if let Ok(r) = usize::try_from(self.col_row[n + 1 + i]) {
                *v = self.rhs(r);
            }
        }
        if !callbacks.constraints_satisfied(flag, &values) {
            return false;
        }
        let first = n + 1;
        let mut c = first;
        while c < self.tableau_cols() {
            let Ok(r) = usize::try_from(self.col_row[c]) else {
                c += 1;
                continue;
            };
            let range = self.rows.column_range(r);
            let last = self.tableau_cols() - 1;
            if !range.is_empty() && self.rows.row_indices()[range.end - 1] == last {
                self.rows.values_mut()[range.end - 1] = 0.0;
            }
            if range.is_empty() {
                c += 1;
                continue;
            }
            let squares = range
                .clone()
                .fold(0.0, |s, k| s + self.rows.values()[k] * self.rows.values()[k]);
            let norm = d3u::maths::sqrt(squares);
            let (mut best, mut column) = (0.0, None);
            for k in range.clone() {
                let index = self.rows.row_indices()[k];
                if index >= first {
                    break;
                }
                let v = self.rows.values()[k];
                if ZERO_TOLERANCE * norm < v.abs() {
                    if column.is_none() {
                        (best, column) = (v, Some(index));
                    } else {
                        // 0x6c1b0a: `comisd`, `maxsd`, and `cmova`.
                        if v > best {
                            column = Some(index);
                        }
                        best = maxsd(v, best);
                    }
                } else {
                    self.rows.values_mut()[k] = 0.0;
                }
            }
            if column.is_none() {
                for k in range {
                    let index = self.rows.row_indices()[k];
                    if index >= first {
                        break;
                    }
                    let v = self.rows.values()[k];
                    if v < -ZERO_TOLERANCE && (column.is_none() || v.abs() > best.abs()) {
                        column = Some(index);
                        best = v;
                    }
                }
            }
            if let Some(column) = column {
                let _ = self.do_pivot(r, column, best);
            }
            c += 1;
        }
        true
    }

    /// `simplex::remove_artificial_variables()` (0x6c6f20): the tableau of phase 2. The result is `true`. O(m ·
    /// (n + nnz)).
    ///
    /// The new tableau has n + 2 columns: each row r ≥ 1 keeps its entries in the columns 1 to n + 1 and its
    /// right-hand side in the last column. A row whose basic column is not less than n + 1 loses its basic column.
    /// Row 0 is `[1, lower, 0]`, then row 0 − `lower_c` · row r for each column c from 1 to n with `lower_c` not 0.0
    /// and a basic row r (in the sequence of c, with the present value of row 0). A row with no basic column becomes
    /// zero.
    pub fn remove_artificial_variables(&mut self) -> bool {
        let (m, n) = (self.a.rows(), self.a.cols());
        let (rows, cols) = (m + 1, n + 2);
        let last = cols - 1;
        let mut t = Matrix::zeros(rows, cols);
        let old_last = self.tableau_cols() - 1;
        for j in 1..rows {
            let range = self.rows.column_range(j);
            for k in range.clone() {
                let c = self.rows.row_indices()[k];
                if c != 0 {
                    if c >= cols {
                        break;
                    }
                    *t.get_mut(j, c).expect("in the tableau") = self.rows.values()[k];
                }
            }
            let rhs = if !range.is_empty() && self.rows.row_indices()[range.end - 1] == old_last {
                self.rows.values()[range.end - 1]
            } else {
                0.0
            };
            *t.get_mut(j, last).expect("in the tableau") = rhs;
            if usize::try_from(self.row_basis[j]).is_ok_and(|b| b >= last) {
                self.row_basis[j] = -1;
            }
        }
        for c in 0..last {
            if usize::try_from(self.col_row[c]).is_ok_and(|r| r >= rows) {
                self.col_row[c] = -1;
            }
        }
        *t.get_mut(0, 0).expect("in the tableau") = 1.0;
        for (j, &v) in self.lower.iter().enumerate() {
            *t.get_mut(0, 1 + j).expect("in the tableau") = v;
        }
        *t.get_mut(0, last).expect("in the tableau") = 0.0;
        self.eliminate_row_0(&mut t, last);
        for k in 0..rows {
            if self.row_basis[k] < 0 {
                for c in 0..cols {
                    *t.get_mut(k, c).expect("in the tableau") = 0.0;
                }
            }
        }
        self.col_row.resize(cols, 0);
        self.store(&t);
        true
    }

    /// The reduced costs of row 0 in a dense tableau: for each column c from 1 to `end − 1` with a value v of row 0
    /// that is not 0.0 and a basic row r, row 0 gets `T[0][k] − T[r][k]·v` for each column k in sequence. O(cols²).
    fn eliminate_row_0(&self, t: &mut Matrix, end: usize) {
        for c in 1..end {
            let v = t.get(0, c).expect("in the tableau");
            if v == 0.0 {
                continue;
            }
            let Ok(r) = usize::try_from(self.col_row[c]) else {
                continue;
            };
            for k in 0..t.cols() {
                let x = t.get(0, k).expect("in the tableau") - t.get(r, k).expect("in the tableau") * v;
                *t.get_mut(0, k).expect("in the tableau") = x;
            }
        }
    }

    /// `simplex::setup_minimise_variables()` (0x6c5390): the tableau of phase 3 with the objective `cost` (+24).
    /// O(rows · cols · (l + 1)) for l values of `lower` that are not 0.0.
    ///
    /// The tableau gets one more row for each value of `lower` (+16) that is not 0.0, and the basis of the rows
    /// (+608) gets the new rows with 0. The rows 1 and more keep their entries in the columns 1 and more. Then, for
    /// each column c with `lower[c − 1]` not 0.0, in the sequence of c, the next new row r gets 1.0 in the column c:
    ///
    /// 1. A column c that is not basic becomes basic in the row r.
    /// 2. A column c that is basic in a row b becomes basic in the row r: r takes the right-hand side of b, and b
    ///    gets 0.0 in its right-hand side and in the column c. Then the row b has no basic column, and gets the
    ///    column k that is not basic with the largest `|T(b, k)|` that is not 0.0 (a later column wins a tie). The
    ///    row b is divided by T(b, k) in the sequence of the columns, and each other row i before r loses
    ///    `T(b, m)·f` in each column m, with f = T(i, k). The original reads T(b, k) and T(i, k) again for each
    ///    column (the scalar loops of 0x6c5390 that read through the pointer of the element), thus T(b, k) becomes
    ///    1.0 and the columns after k keep their values, and f becomes 0.0 after the column k.
    ///
    /// Row 0 is `[1, cost, 0]`. For each column c with `lower[c − 1]` not 0.0, each row other than the basic row of
    /// c loses `T(basic, j)·T(i, c)` in each column j. Then the reduced costs as in
    /// [`Self::remove_artificial_variables`], for the columns 1 to c − 2.
    pub fn setup_minimise_variables(&mut self) {
        let (old_rows, cols) = (self.tableau_rows(), self.tableau_cols());
        let extra = self.lower.iter().filter(|&&v| v != 0.0).count();
        let rows = old_rows + extra;
        let mut t = Matrix::zeros(rows, cols);
        for j in 1..old_rows {
            for k in self.rows.column_range(j) {
                let c = self.rows.row_indices()[k];
                if c != 0 {
                    *t.get_mut(j, c).expect("in the tableau") = self.rows.values()[k];
                }
            }
        }
        self.row_basis.resize(rows, 0);
        let get = |t: &Matrix, r: usize, c: usize| t.get(r, c).expect("in the tableau");
        let set = |t: &mut Matrix, r: usize, c: usize, v: f64| *t.get_mut(r, c).expect("in the tableau") = v;
        let index = |i: usize| i32::try_from(i).expect("an index fits in i32");
        let last = cols - 1;
        let mut next = old_rows;
        for (l, &v) in self.lower.iter().enumerate() {
            if v == 0.0 {
                continue;
            }
            let c = l + 1;
            set(&mut t, next, c, 1.0);
            let Ok(b) = usize::try_from(self.col_row[c]) else {
                self.col_row[c] = index(next);
                self.row_basis[next] = index(c);
                next += 1;
                continue;
            };
            let rhs = get(&t, b, last);
            set(&mut t, next, last, rhs);
            set(&mut t, b, last, 0.0);
            set(&mut t, b, c, 0.0);
            self.col_row[c] = index(next);
            self.row_basis[next] = index(c);
            let mut best = 0.0_f64;
            let mut column = None;
            for k in 0..cols {
                if self.col_row[k] >= 0 {
                    continue;
                }
                let a = get(&t, b, k);
                if a != 0.0 {
                    let size = a.abs();
                    let take = best <= size;
                    best = best.max(size);
                    if take {
                        column = Some(k);
                    }
                }
            }
            self.row_basis[b] = -1;
            if let Some(k) = column {
                for m in 0..cols {
                    let value = get(&t, b, m) / get(&t, b, k);
                    set(&mut t, b, m, value);
                }
                for i in (0..next).filter(|&i| i != b) {
                    if get(&t, i, k) == 0.0 {
                        continue;
                    }
                    let first = get(&t, i, 0) - get(&t, i, k) * get(&t, b, 0);
                    set(&mut t, i, 0, first);
                    for m in 1..cols {
                        let value = get(&t, i, m) - get(&t, b, m) * get(&t, i, k);
                        set(&mut t, i, m, value);
                    }
                }
                self.row_basis[b] = index(k);
                self.col_row[k] = index(b);
            }
            next += 1;
        }
        set(&mut t, 0, 0, 1.0);
        if cols > 2 {
            for j in 0..cols - 2 {
                set(&mut t, 0, 1 + j, self.cost[j]);
            }
        }
        set(&mut t, 0, last, 0.0);
        for (l, &v) in self.lower.iter().enumerate() {
            if v == 0.0 {
                continue;
            }
            let basic = usize::try_from(self.col_row[l + 1]).expect("the column of a value of +16 is basic");
            for i in (0..rows).filter(|&i| i != basic) {
                let f = get(&t, i, l + 1);
                if f == 0.0 {
                    continue;
                }
                for j in 0..cols {
                    let value = get(&t, i, j) - get(&t, basic, j) * f;
                    set(&mut t, i, j, value);
                }
            }
        }
        if cols > 2 {
            self.eliminate_row_0(&mut t, cols - 1);
        }
        self.store(&t);
    }

    /// `simplex::output_solution()` (0x6c1290): `out[j]` gets the right-hand side of the basic row of the column
    /// j + 1, or 0.0. O(cols).
    pub fn output_solution(&self, out: &mut [f64]) {
        out.fill(0.0);
        let size = self.tableau_cols() - 1;
        let mut values = vec![0.0; size];
        for (i, v) in values.iter_mut().enumerate() {
            if let Ok(r) = usize::try_from(self.col_row[i]) {
                *v = self.rhs(r);
            }
        }
        for (j, o) in out.iter_mut().enumerate() {
            *o = values[j + 1];
        }
    }
}

/// The insertion sort of [`Simplex::best_pivot`] (the code after 0x6c2f50): each item goes before the items that
/// it is less than ([`PivotInfo::less`]), from its position to the start. O(k²).
fn insertion_sort(items: &mut [PivotInfo]) {
    for i in 1..items.len() {
        let x = items[i];
        if x.row < 0 {
            continue;
        }
        let mut j = i;
        while j > 0 && x.less(&items[j - 1]) {
            items[j] = items[j - 1];
            j -= 1;
        }
        items[j] = x;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The callbacks of a test: a residual is accepted if each value is less than 1e-9 in size, and no abort.
    struct Accept;

    impl SimplexCallbacks for Accept {
        fn constraints_satisfied(&mut self, _flag: bool, r: &[f64]) -> bool {
            r.iter().all(|v| v.abs() < 1e-9)
        }

        fn aborting(&mut self) -> bool {
            false
        }
    }

    #[test]
    fn the_first_tableau_has_the_artificial_basis() {
        let a = Matrix::from_row_major(2, 2, &[1.0, 2.0, 3.0, 4.0]);
        let b = [1.0, -2.0];
        let zeros = [0.0; 2];
        let mut s = Simplex::new(&a, &b, &zeros, &zeros, -1, true);
        s.form_tableau();
        assert_eq!((s.tableau_rows(), s.tableau_cols()), (3, 6));
        assert_eq!(s.row_basis, [0, 3, 4]);
        assert_eq!(s.col_row, [0, -1, -1, 1, 2, -1]);
        // Row 0 is [1, −(1 − 3), −(2 − 4), 0, 0, −(1 + 2)].
        assert_eq!(s.rhs(0), -3.0);
        assert_eq!(s.rhs(2), 2.0);
    }

    #[test]
    fn a_pivot_makes_the_column_a_unit_column() {
        let a = Matrix::from_row_major(1, 2, &[2.0, 1.0]);
        let b = [4.0];
        let zeros = [0.0; 2];
        let mut s = Simplex::new(&a, &b, &zeros, &zeros, -1, true);
        s.form_tableau();
        assert!(s.do_pivot(1, 1, 2.0));
        assert_eq!(s.row_basis, [0, 1]);
        assert_eq!(s.rhs(1), 2.0);
        // Row 0 had −2 in column 1: it becomes 0.0 and the entry is dropped.
        assert!(!s.rows.row_indices()[s.rows.column_range(0)].contains(&1));
        assert!(s.previous.is_some());
    }

    #[test]
    fn the_minimum_l1_solution_of_one_equation() {
        // x⁺ − x⁻ = 3 with the costs 1 and 1: x⁺ = 3.
        let a = Matrix::from_row_major(1, 2, &[1.0, -1.0]);
        let b = [3.0];
        let zeros = [0.0; 2];
        let cost = [1.0, 1.0];
        let mut s = Simplex::new(&a, &b, &zeros, &cost, -1, true);
        let mut out = [0.0; 2];
        let result = s.solve(&mut Accept, &mut out);
        assert!(result <= 1);
        assert_eq!(out, [3.0, 0.0]);
    }

    /// The callbacks of a minimisation of `DCM2_simplex_solve` with m rows before the minimum rows: each of the m
    /// values must not be more than `tolerance` in size, and the sum of the squares of the other values must be less
    /// than `tolerance²` (the test of `constraints_satisfied`, 0xad1090, with a_lin as the tolerance of each row).
    struct Minimum {
        /// The count of the rows before the minimum rows
        m: usize,
        /// a_lin of the subdiagram
        tolerance: f64,
    }

    impl SimplexCallbacks for Minimum {
        fn constraints_satisfied(&mut self, _flag: bool, r: &[f64]) -> bool {
            let sum = r[self.m..].iter().fold(0.0, |sum, v| sum + v * v);
            sum < self.tolerance * self.tolerance && r[..self.m].iter().all(|v| v.abs() <= self.tolerance)
        }

        fn aborting(&mut self) -> bool {
            false
        }
    }

    /// The values of a list of bits.
    fn values(bits: &[u64]) -> Vec<f64> {
        bits.iter().map(|&b| f64::from_bits(b)).collect()
    }

    /// Solve the problem `(A, b, lower, cost)` of a minimisation and compare the solution with the bits `expected`.
    fn solve_minimum(a: &Matrix, b: &[u64], lower: &[u64], cost: &[u64], callbacks: &mut Minimum, expected: &[u64]) {
        let (b, lower, cost) = (values(b), values(lower), values(cost));
        let mut s = Simplex::new(a, &b, &lower, &cost, -1, true);
        let mut out = vec![0.0; a.cols()];
        assert!(s.solve(callbacks, &mut out) <= 1);
        assert_eq!(out.iter().map(|v| v.to_bits()).collect::<Vec<_>>(), expected);
    }

    /// The fifth `simplex` of the ineq model 2709 (the first minimisation, measured with `gdb` at the constructor
    /// 0x6c1420 and at the destructor 0x6bfc00): m = 0, n = 2, two slack columns, and one minimum row.
    #[test]
    fn the_minimum_row_alone_gives_the_step_of_the_original() {
        let a = Matrix::from_column_major(
            1,
            8,
            values(&[
                0xbfd6_c7be_dbe4_6325,
                0x3fd6_c7be_dbe4_6325,
                0xbfed_e77d_d268_1d50,
                0x3fed_e77d_d268_1d50,
                0,
                0x8000_0000_0000_0000,
                0x3ff0_0000_0000_0000,
                0xbff0_0000_0000_0000,
            ]),
        );
        let one = 0x3ff0_0000_0000_0000;
        let mut callbacks = Minimum {
            m: 0,
            tolerance: f64::from_bits(0x3d4f_9000_0000_0000),
        };
        solve_minimum(
            &a,
            &[0xbf81_e523_397e_cd09],
            &[0, 0, 0, 0, 0, 0, one, one],
            &[one, one, one, one, 0, 0x4054_0000_001a_ca64, 0, 0],
            &mut callbacks,
            &[0, 0, 0x3f83_2630_d1a5_49d1, 0, 0, 0, 0, 0],
        );
    }

    /// The first `simplex` of the ineq model 3 (measured with `gdb` as in the model 2709): m = 2, n = 3, one slack
    /// column, and one minimum row. The nonzero values of `lower` add a row in `setup_minimise_variables`.
    #[test]
    fn a_minimum_row_after_two_rows_gives_the_step_of_the_original() {
        let a = Matrix::from_column_major(
            3,
            9,
            values(&[
                0,
                0x3fe5_8c80_7df9_ea65,
                0xbfeb_4343_7acb_505d,
                0x8000_0000_0000_0000,
                0xbfe5_8c80_7df9_ea65,
                0x3feb_4343_7acb_505d,
                0,
                0xbfe7_a828_e357_eddd,
                0xbfe0_c160_2c6f_5eb9,
                0x8000_0000_0000_0000,
                0x3fe7_a828_e357_eddd,
                0x3fe0_c160_2c6f_5eb9,
                0x3ff0_0000_0000_0000,
                0xbff0_0000_0000_0000,
                0,
                0xbff0_0000_0000_0000,
                0x3ff0_0000_0000_0000,
                0x8000_0000_0000_0000,
                0xbff0_0000_0000_0000,
                0,
                0,
                0,
                0,
                0x3ff0_0000_0000_0000,
                0,
                0,
                0xbff0_0000_0000_0000,
            ]),
        );
        let one = 0x3ff0_0000_0000_0000;
        let weight = 0x4056_8000_0000_0000;
        let mut callbacks = Minimum {
            m: 2,
            tolerance: f64::from_bits(0x3d50_ee12_f9b1_0b16),
        };
        solve_minimum(
            &a,
            &[0x3cf0_0000_0000_0000, 0x8000_0000_0000_0000, 0xbf6e_2e72_1b09_11b5],
            &[0, 0, 0, 0, 0, 0, 0, one, one],
            &[one, one, one, one, weight, weight, 0, 0, 0],
            &mut callbacks,
            &[0x3f66_b621_2e47_2d45, 0, 0x3f64_b009_f264_51c7, 0, 0, 0, 0, 0, 0],
        );
    }

    #[test]
    fn the_candidates_sort_by_pivot_then_improvement() {
        let info = |pivot, improvement, index| PivotInfo {
            row: 1,
            col: 1,
            pivot,
            improvement,
            index,
        };
        let mut items = [info(0.5, 1.0, 0), info(0.75, 1.0, 1), info(0.5, 2.0, 2)];
        insertion_sort(&mut items);
        assert_eq!(items.map(|i| i.index), [1, 2, 0]);
        // Two unit pivots compare the improvements first.
        assert!(info(1.0, 2.0, 5).less(&info(2.0, 1.0, 0)));
    }
}
