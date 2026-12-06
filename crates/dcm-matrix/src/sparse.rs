//! The sparse path: `solve_sparse_linear_system` (0x6cb0d0) and its sparse Cholesky factorisation.
//!
//! The maths adapter uses this path if the number of rows and the number of columns are more than
//! [`crate::DENSE_LIMIT`].
//! For a matrix that is not square, the original calculates the upper triangle of `A A^T`, factorises
//! it with an up-looking Cholesky method, and gives `x = A^T y`. The symbolic analysis is the method of
//! CSparse (Davis): the elimination tree, a postorder, and the column counts of Gilbert, Ng, and Peyton.
//!
//! The order of the floating-point operations in the factorisation depends on the order of the
//! elimination tree. Thus this module copies the symbolic analysis of the original step by step.

use std::ops::Range;

use d3u::maths::sqrt;

use crate::general::Lapack;
use crate::system::solve_nxn;
use crate::{Matrix, ZERO_TOLERANCE, uses_lapack};

/// The tolerance of the sparse Cholesky factor without column scales: the bits `0x3B17D783FFFFFFFB`.
///
/// The value is approximately 4.93e-24, which is near `(1e4 · f64::EPSILON)²`. The constructor of
/// `sparse_cholesky_factor` (0x6cd350) stores it at byte 128 if its `bool` argument is `false`.
pub const CHOLESKY_TOLERANCE: f64 = f64::from_bits(0x3B17_D783_FFFF_FFFB);

/// A sparse matrix in compressed columns: `DCubed::dcm2::matrix::v1::sparse_col<double>`.
///
/// Column `j` holds the entries `col_starts[j]..col_starts[j + 1]` of `row_indices` and `values`.
/// The original keeps the row indices of each column in sequence, from the smallest to the largest.
#[derive(Clone, PartialEq, Debug, Default)]
pub struct SparseCol {
    rows: usize,
    cols: usize,
    col_starts: Vec<usize>,
    row_indices: Vec<usize>,
    values: Vec<f64>,
}

impl SparseCol {
    /// Make a sparse matrix from a dense matrix, as `solve_sparse_linear_system` (0x6cb0d0) does.
    ///
    /// The function keeps each value that is not 0.0 (a NaN included), in column order. O(rows * cols).
    #[must_use]
    pub fn from_dense(a: &Matrix) -> Self {
        let (rows, cols) = (a.rows(), a.cols());
        let data = a.as_column_major();
        let mut col_starts = Vec::with_capacity(cols + 1);
        let mut row_indices = Vec::new();
        let mut values = Vec::new();
        for j in 0..cols {
            col_starts.push(row_indices.len());
            for (i, &value) in data[j * rows..(j + 1) * rows].iter().enumerate() {
                if value != 0.0 {
                    row_indices.push(i);
                    values.push(value);
                }
            }
        }
        col_starts.push(row_indices.len());
        Self {
            rows,
            cols,
            col_starts,
            row_indices,
            values,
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

    /// Return the number of stored entries.
    #[must_use]
    pub fn nnz(&self) -> usize {
        self.values.len()
    }

    /// Return the start of each column, and the end of the last column. The list has `cols + 1` items.
    #[must_use]
    pub fn col_starts(&self) -> &[usize] {
        &self.col_starts
    }

    /// Return the row index of each entry.
    #[must_use]
    pub fn row_indices(&self) -> &[usize] {
        &self.row_indices
    }

    /// Return the value of each entry.
    #[must_use]
    pub fn values(&self) -> &[f64] {
        &self.values
    }

    /// Return the range of the entries of column `j`.
    fn column(&self, j: usize) -> Range<usize> {
        self.col_starts[j]..self.col_starts[j + 1]
    }

    /// Return the transpose, as `solve_sparse_linear_system_using_cholesky` (0x6ca760) makes it.
    ///
    /// The function counts the entries of each row, and then puts the entries in column order. Thus
    /// the row indices of each new column go from the smallest to the largest. O(rows + cols + nnz).
    #[must_use]
    pub fn transpose(&self) -> Self {
        let mut next = vec![0; self.rows];
        for &row in &self.row_indices {
            next[row] += 1;
        }
        let mut col_starts = Vec::with_capacity(self.rows + 1);
        let mut total = 0;
        for slot in &mut next {
            col_starts.push(total);
            let start = total;
            total += *slot;
            *slot = start;
        }
        col_starts.push(total);
        let mut row_indices = vec![0; total];
        let mut values = vec![0.0; total];
        for j in 0..self.cols {
            for p in self.column(j) {
                let slot = &mut next[self.row_indices[p]];
                row_indices[*slot] = j;
                values[*slot] = self.values[p];
                *slot += 1;
            }
        }
        Self {
            rows: self.cols,
            cols: self.rows,
            col_starts,
            row_indices,
            values,
        }
    }

    /// Return the upper triangle of `A B`: `sparse_col<double>::product_upper_triangular` (0x6cc9d0).
    ///
    /// The result has the rows of `a` and the columns of `b`, and holds the entries with `row <= col`.
    /// For entry `(r, j)`, the function reads the entries `(k, j)` of `b` in their sequence. For each
    /// `k`, it reads column `k` of `a` until the row is more than `j`. The first product `a_rk b_kj`
    /// sets the value, and the function adds each other product as `p + value`. At the end, two
    /// transposes put the row indices of each column in sequence, from the smallest to the largest.
    /// The complexity is the number of products, plus O(nnz).
    ///
    /// # Panics
    ///
    /// If a row index of `b` is not less than the columns of `a`.
    #[must_use]
    pub fn product_upper_triangular(a: &Self, b: &Self) -> Self {
        let rows = a.rows;
        let cols = b.cols;
        // The symbolic phase: count the entries of each column of the result.
        let mut marker = vec![0; rows];
        let mut col_starts = Vec::with_capacity(cols + 1);
        let mut total = 0;
        for j in 0..cols {
            col_starts.push(total);
            for p in b.column(j) {
                for q in a.column(b.row_indices[p]) {
                    let row = a.row_indices[q];
                    if row > j {
                        break;
                    }
                    if marker[row] <= j {
                        marker[row] = j + 1;
                        total += 1;
                    }
                }
            }
        }
        col_starts.push(total);

        // The numeric phase: the marker stores `j + 1` for each row of column `j`.
        marker.fill(0);
        let mut sums = vec![0.0; rows];
        let mut row_indices = vec![0; total];
        let mut values = vec![0.0; total];
        let mut next = 0;
        for j in 0..cols {
            for p in b.column(j) {
                let factor = b.values[p];
                for q in a.column(b.row_indices[p]) {
                    let row = a.row_indices[q];
                    if row > j {
                        break;
                    }
                    let product = a.values[q] * factor;
                    if marker[row] > j {
                        sums[row] += product;
                    } else {
                        marker[row] = j + 1;
                        sums[row] = product;
                        row_indices[next] = row;
                        next += 1;
                    }
                }
            }
            for q in col_starts[j]..col_starts[j + 1] {
                values[q] = sums[row_indices[q]];
            }
        }
        let unsorted = Self {
            rows,
            cols,
            col_starts,
            row_indices,
            values,
        };
        unsorted.transpose().transpose()
    }

    /// Return the range of the entries of column `j`. O(1).
    pub(crate) fn column_range(&self, j: usize) -> Range<usize> {
        self.column(j)
    }

    /// Return the values for a change in place. The simplex writes 0.0 into some entries and keeps them in the
    /// structure. O(1).
    pub(crate) fn values_mut(&mut self) -> &mut [f64] {
        &mut self.values
    }

    /// The last entry of column `j` if its row is `rows − 1`, else 0.0: the right-hand side of a tableau row in the
    /// simplex. The original reads `max(start, 0) < end` and the row of the entry `end − 1`. O(1).
    pub(crate) fn last_row_value(&self, j: usize) -> f64 {
        let (start, end) = (self.col_starts[j], self.col_starts[j + 1]);
        if start < end && self.row_indices[end - 1] + 1 == self.rows {
            self.values[end - 1]
        } else {
            0.0
        }
    }

    /// `sparse_col<double>::pivot(column, row, eps, pivot, transpose)` (0x6c8bd0): one Gauss-Jordan step of the
    /// simplex on a matrix whose columns are the rows of the tableau. The result is `false` for the pivot value 0.0,
    /// with no change. O(nnz + rows + cols).
    ///
    /// `self` holds the tableau rows as its columns, and `transpose` holds the tableau columns (the same values).
    /// The steps of the original:
    ///
    /// 1. Column `column` of `self` (the pivot row) gets `v / pivot` for each value.
    /// 2. For each entry of column `row` of `transpose` (the pivot column of the tableau), with the tableau row k
    ///    and the factor f: the columns of `self` before k are copied. Column `column` is copied. Each other column
    ///    k is merged with the pivot row in the sequence of the rows: an entry of the two gets `b − a·f`, or 0.0 at
    ///    the row `row`. An entry of the pivot row only gets `a·(−f)`, and an entry of column k only keeps b.
    ///    The scale of an entry is `|a·f| + |b| + 1.0`, or `|value| + 1.0` for an entry of one column. An entry
    ///    is kept only if `scale·eps <= |value|` and the value is not 0.0.
    /// 3. The columns after the last entry are copied. The old arrays become the previous state (the alternate
    ///    buffers of the original, which `simplex::do_it` can restore), and `transpose` gets the transpose of the
    ///    new matrix.
    pub(crate) fn pivot(
        &mut self,
        column: usize,
        row: usize,
        eps: f64,
        pivot: f64,
        transpose: &mut Self,
    ) -> Option<Self> {
        if pivot == 0.0 {
            return None;
        }
        for k in self.column(column) {
            self.values[k] /= pivot;
        }
        let mut starts = vec![0; self.cols + 1];
        let mut indices = Vec::with_capacity(self.values.len() + self.rows);
        let mut values = Vec::with_capacity(self.values.len() + self.rows);
        let copy = |j: usize, starts: &mut Vec<usize>, indices: &mut Vec<usize>, values: &mut Vec<f64>| {
            starts[j] = values.len();
            for k in self.column(j) {
                indices.push(self.row_indices[k]);
                values.push(self.values[k]);
            }
        };
        let mut next = 0;
        let pivot_row = self.column(column);
        for p in transpose.column(row) {
            let k = transpose.row_indices[p];
            while next < k {
                copy(next, &mut starts, &mut indices, &mut values);
                next += 1;
            }
            if k == column {
                copy(k, &mut starts, &mut indices, &mut values);
                next = k + 1;
                continue;
            }
            starts[k] = values.len();
            let factor = transpose.values[p];
            let (mut i, mut j) = (pivot_row.start, self.col_starts[k]);
            let end = self.col_starts[k + 1];
            while i < pivot_row.end || j < end {
                let ra = if i < pivot_row.end {
                    self.row_indices[i]
                } else {
                    self.rows
                };
                let rb = if j < end { self.row_indices[j] } else { self.rows };
                let (value, size, scale, r) = if ra >= rb {
                    let b = self.values[j];
                    j += 1;
                    let size_b = b.abs();
                    if ra <= rb {
                        let product = self.values[i] * factor;
                        i += 1;
                        let (value, size) = if rb == row {
                            (0.0, 0.0)
                        } else {
                            (b - product, (b - product).abs())
                        };
                        // 0x6c8e9c: `|a·f| + |b| + 1.0`.
                        (value, size, product.abs() + size_b + 1.0, rb)
                    } else {
                        (b, size_b, size_b + 1.0, rb)
                    }
                } else {
                    let value = self.values[i] * -factor;
                    i += 1;
                    (value, value.abs(), value.abs() + 1.0, ra)
                };
                if scale * eps <= size && value != 0.0 {
                    indices.push(r);
                    values.push(value);
                }
            }
            next = k + 1;
        }
        while next < self.cols {
            copy(next, &mut starts, &mut indices, &mut values);
            next += 1;
        }
        starts[self.cols] = values.len();
        let previous = Self {
            rows: self.rows,
            cols: self.cols,
            col_starts: std::mem::replace(&mut self.col_starts, starts),
            row_indices: std::mem::replace(&mut self.row_indices, indices),
            values: std::mem::replace(&mut self.values, values),
        };
        *transpose = self.transpose();
        Some(previous)
    }

    /// Return `S v`: `operator*(sparse_col<double> const&, vector const&)` (0x6cd220).
    ///
    /// The original reads the values of `v` in sequence. For each entry of column `j`, it adds
    /// `s_ij v_j + result_i`. The result has `rows` values. O(rows + nnz).
    ///
    /// # Panics
    ///
    /// If `v` has more values than the matrix has columns. The original reads past its column starts.
    #[must_use]
    pub fn mul_vector(&self, v: &[f64]) -> Vec<f64> {
        assert!(
            v.len() <= self.cols,
            "the vector has {} values, but the sparse matrix has only {} columns",
            v.len(),
            self.cols
        );
        let mut result = vec![0.0; self.rows];
        for (j, &factor) in v.iter().enumerate() {
            for p in self.column(j) {
                let row = self.row_indices[p];
                result[row] += self.values[p] * factor;
            }
        }
        result
    }
}

/// The symbolic analysis of a symmetric matrix: `DCubed::dcm2::matrix::v1::sparse_elim_tree`.
///
/// The constructor of `sparse_cholesky_factor` (0x6cd350) calculates the tree, the postorder, and the
/// first descendants. `set_row_subtree_count_for_index_map` (0x6cc340) calculates the column counts.
#[derive(Clone, PartialEq, Eq, Debug)]
pub struct EliminationTree {
    parent: Vec<Option<usize>>,
    post: Vec<usize>,
    first: Vec<Option<usize>>,
    counts: Vec<usize>,
}

impl EliminationTree {
    /// Analyse the upper triangle of a square sparse matrix. O(nnz · α(n)), with α the inverse Ackermann function.
    ///
    /// The function reads only the entries with `row < col`, and stops each column at the first other entry.
    #[must_use]
    pub fn new(a: &SparseCol) -> Self {
        let parent = elimination_tree(a);
        let post = postorder(&parent);
        let n = parent.len();
        let mut first = vec![None; n];
        let mut delta = vec![0_i64; n];
        for (k, &j) in post.iter().enumerate() {
            if first[j].is_none() {
                delta[j] += 1;
            }
            let mut node = Some(j);
            while let Some(current) = node {
                if first[current].is_some() {
                    break;
                }
                first[current] = Some(k);
                node = parent[current];
            }
        }
        let counts = column_counts(a, &parent, &post, &first, delta);
        Self {
            parent,
            post,
            first,
            counts,
        }
    }

    /// Return the parent of each node, or `None` for a root.
    #[must_use]
    pub fn parent(&self) -> &[Option<usize>] {
        &self.parent
    }

    /// Return the nodes in postorder.
    #[must_use]
    pub fn post(&self) -> &[usize] {
        &self.post
    }

    /// Return the postorder index of the first descendant of each node.
    #[must_use]
    pub fn first(&self) -> &[Option<usize>] {
        &self.first
    }

    /// Return the number of entries of each column of the Cholesky factor, the diagonal included.
    #[must_use]
    pub fn counts(&self) -> &[usize] {
        &self.counts
    }
}

/// Calculate the elimination tree with path compression (Liu), as the original does.
///
/// For each column `k` from 1, the function reads the entries with `row < k`. O(nnz · α(n)).
fn elimination_tree(a: &SparseCol) -> Vec<Option<usize>> {
    let n = a.cols;
    let mut parent = vec![None; n];
    let mut ancestor: Vec<Option<usize>> = vec![None; n];
    for k in 1..n {
        for p in a.column(k) {
            let mut node = a.row_indices[p];
            if node >= k {
                break;
            }
            loop {
                let next = ancestor[node];
                ancestor[node] = Some(k);
                match next {
                    None => {
                        parent[node] = Some(k);
                        break;
                    }
                    Some(up) if up < k => node = up,
                    Some(_) => break,
                }
            }
        }
    }
    parent
}

/// Return the postorder of a forest, from a depth-first search. The search starts at each root and
/// goes to the children of each node, from the smallest index to the largest. O(n).
fn postorder(parent: &[Option<usize>]) -> Vec<usize> {
    let n = parent.len();
    let mut head = vec![None; n];
    let mut next = vec![None; n];
    for j in (0..n).rev() {
        if let Some(up) = parent[j] {
            next[j] = head[up];
            head[up] = Some(j);
        }
    }
    let mut post = Vec::with_capacity(n);
    let mut stack = Vec::new();
    for root in (0..n).filter(|&j| parent[j].is_none()) {
        stack.push(root);
        while let Some(&top) = stack.last() {
            match head[top] {
                None => {
                    stack.pop();
                    post.push(top);
                }
                Some(child) => {
                    head[top] = next[child];
                    stack.push(child);
                }
            }
        }
    }
    post
}

/// Calculate the column counts of the Cholesky factor: `set_row_subtree_count_for_index_map` (0x6cc340).
///
/// `delta` holds 1 for each leaf of the tree and 0 for each other node. The method is `cs_counts` of
/// CSparse for a symmetric matrix, with a union-find structure. O(nnz · α(n)).
fn column_counts(
    a: &SparseCol,
    parent: &[Option<usize>],
    post: &[usize],
    first: &[Option<usize>],
    mut delta: Vec<i64>,
) -> Vec<usize> {
    let n = parent.len();
    // The columns of each row of `a`, from the smallest to the largest.
    let rows_of = a.transpose();
    let mut max_first: Vec<Option<usize>> = vec![None; n];
    let mut previous_leaf: Vec<Option<usize>> = vec![None; n];
    let mut ancestor: Vec<usize> = (0..n).collect();
    for &j in post {
        if let Some(up) = parent[j] {
            delta[up] -= 1;
        }
        for p in rows_of.column(j) {
            let col = rows_of.row_indices[p];
            if col <= j || first[j] <= max_first[col] {
                continue;
            }
            max_first[col] = first[j];
            delta[j] += 1;
            if let Some(leaf) = previous_leaf[col].replace(j) {
                let mut root = leaf;
                while ancestor[root] != root {
                    root = ancestor[root];
                }
                let mut node = leaf;
                while node != root {
                    let up = ancestor[node];
                    ancestor[node] = root;
                    node = up;
                }
                delta[root] -= 1;
            }
        }
        if let Some(up) = parent[j] {
            ancestor[j] = up;
        }
    }
    for j in 0..n {
        if let Some(up) = parent[j] {
            delta[up] += delta[j];
        }
    }
    // The method gives exact counts, each 1 or more. A negative count cannot occur.
    delta
        .into_iter()
        .map(|count| usize::try_from(count).unwrap_or(0))
        .collect()
}

/// The result of the sparse Cholesky factorisation: bytes 137 and 138 of `sparse_cholesky_factor`.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum CholeskyStatus {
    /// The factorisation is complete.
    Factorised,
    /// A pivot `d` has `|d|` less than the tolerance (byte 138). The original does not try the dense LU.
    SmallPivot,
    /// A pivot is negative (byte 137). The original tries the dense LU of `A A^T`.
    NegativePivot,
}

/// The Cholesky factor `L` of a symmetric positive definite matrix: `sparse_cholesky_factor`.
#[derive(Clone, PartialEq, Debug)]
pub struct SparseCholeskyFactor {
    l: SparseCol,
    status: CholeskyStatus,
}

impl SparseCholeskyFactor {
    /// Factorise `A = L L^T`: `sparse_cholesky_factor::sparse_cholesky_factor` (0x6cd350).
    ///
    /// `a` holds the upper triangle, with the diagonal, in compressed columns. The method is the
    /// up-looking factorisation of CSparse (`cs_chol`): row `k` of `L` comes from a sparse triangular
    /// solve along the elimination tree. The tests of the original:
    ///
    /// - The tolerance starts at [`CHOLESKY_TOLERANCE`]. If `scale_columns` is set, it starts at 10ε.
    ///   Then the function first fails with [`CholeskyStatus::SmallPivot`] if the largest absolute value
    ///   of a column is less than 10ε. For each row, it multiplies the tolerance by
    ///   `sqrt(Σ 1 / l_ii²)` if that sum is more than 1, and then by the largest value of the column.
    /// - The factorisation fails with [`CholeskyStatus::SmallPivot`] if the tolerance is more than `|d|`,
    ///   and with [`CholeskyStatus::NegativePivot`] if `d < 0`. A NaN passes the two tests.
    ///
    /// The complexity is O(the number of flops of the factorisation).
    #[must_use]
    pub fn new(a: &SparseCol, scale_columns: bool) -> Self {
        let n = a.cols;
        let tree = EliminationTree::new(a);
        let base = if scale_columns {
            ZERO_TOLERANCE
        } else {
            CHOLESKY_TOLERANCE
        };
        let column_max = if scale_columns {
            let mut maxima = Vec::with_capacity(n);
            for j in 0..n {
                let mut max = 0.0;
                for &value in &a.values[a.column(j)] {
                    if value.abs() > max {
                        max = value.abs();
                    }
                }
                if base > max {
                    return Self::failed(n, CholeskyStatus::SmallPivot);
                }
                maxima.push(max);
            }
            Some(maxima)
        } else {
            None
        };

        let mut col_starts = Vec::with_capacity(n + 1);
        let mut total = 0;
        for &count in &tree.counts {
            col_starts.push(total);
            total += count;
        }
        col_starts.push(total);
        let mut l_rows = vec![0; total];
        let mut l_values = vec![0.0; total];
        let mut next = col_starts.clone();
        let mut x = vec![0.0; n];
        let mut marked = vec![false; n];
        let mut path = Vec::new();
        let mut order = Vec::new();

        for k in 0..n {
            // The nonzero pattern of row k, in topological order (cs_ereach). The last node of `order`
            // is the first node to eliminate.
            for p in a.column(k) {
                let row = a.row_indices[p];
                if row > k {
                    break;
                }
                if row < k {
                    let mut node = row;
                    while !marked[node] {
                        path.push(node);
                        marked[node] = true;
                        match tree.parent[node] {
                            Some(up) if up < k => node = up,
                            _ => break,
                        }
                    }
                    while let Some(node) = path.pop() {
                        order.push(node);
                    }
                }
                x[row] = a.values[p];
            }
            let mut d = x[k];
            x[k] = 0.0;
            let mut tolerance = base;
            if !order.is_empty() {
                let mut inverse_sum = 0.0;
                while let Some(i) = order.pop() {
                    marked[i] = false;
                    let value = x[i];
                    x[i] = 0.0;
                    let diagonal = l_values[col_starts[i]];
                    let lki = value / diagonal;
                    if scale_columns {
                        inverse_sum += 1.0 / (diagonal * diagonal);
                    }
                    for q in col_starts[i] + 1..next[i] {
                        let row = l_rows[q];
                        x[row] -= l_values[q] * lki;
                    }
                    l_rows[next[i]] = k;
                    l_values[next[i]] = lki;
                    next[i] += 1;
                    d -= lki * lki;
                }
                if scale_columns && inverse_sum > 1.0 {
                    tolerance *= sqrt(inverse_sum);
                }
            }
            if let Some(maxima) = &column_max {
                tolerance *= maxima[k];
            }
            if tolerance > d.abs() {
                return Self::failed(n, CholeskyStatus::SmallPivot);
            }
            if 0.0 > d {
                return Self::failed(n, CholeskyStatus::NegativePivot);
            }
            l_rows[next[k]] = k;
            l_values[next[k]] = sqrt(d);
            next[k] += 1;
        }
        debug_assert_eq!(next[..n], col_starts[1..], "the column counts must be exact");
        Self {
            l: SparseCol {
                rows: n,
                cols: n,
                col_starts,
                row_indices: l_rows,
                values: l_values,
            },
            status: CholeskyStatus::Factorised,
        }
    }

    /// Make the result of a failed factorisation.
    fn failed(n: usize, status: CholeskyStatus) -> Self {
        Self {
            l: SparseCol {
                rows: n,
                cols: n,
                col_starts: vec![0; n + 1],
                row_indices: Vec::new(),
                values: Vec::new(),
            },
            status,
        }
    }

    /// Return the status of the factorisation.
    #[must_use]
    pub const fn status(&self) -> CholeskyStatus {
        self.status
    }

    /// Return the factor `L`, with the diagonal as the first entry of each column. After a failure,
    /// the factor has no entries.
    #[must_use]
    pub const fn l(&self) -> &SparseCol {
        &self.l
    }

    /// Solve `L L^T x = b` in place, as `solve_symmetric_positive_definite_sparse_linear_system` (0x6ca4f0) does.
    ///
    /// O(n + nnz(L)).
    ///
    /// # Panics
    ///
    /// If `x` has fewer than `n` values.
    pub fn solve(&self, x: &mut [f64]) {
        let l = &self.l;
        for j in 0..l.cols {
            let range = l.column(j);
            let xj = x[j] / l.values[range.start];
            x[j] = xj;
            for q in range.start + 1..range.end {
                let row = l.row_indices[q];
                x[row] -= l.values[q] * xj;
            }
        }
        for j in (0..l.cols).rev() {
            let range = l.column(j);
            let mut sum = x[j];
            for q in range.start + 1..range.end {
                sum -= x[l.row_indices[q]] * l.values[q];
            }
            x[j] = sum / l.values[range.start];
        }
    }
}

/// The result of [`solve_symmetric_positive_definite_sparse_linear_system`].
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct SpdOutcome {
    /// The return value of the original: `true` if the solve succeeds.
    pub solved: bool,
    /// The `bool *` argument of the original: `true` if the factorisation found a small pivot.
    pub small_pivot: bool,
}

/// Solve `A x = b` in place for a symmetric positive definite matrix:
/// `solve_symmetric_positive_definite_sparse_linear_system` (0x6ca4f0).
///
/// `a` holds the upper triangle. If the factorisation fails, the function does not change `x`.
///
/// # Panics
///
/// If `x` has fewer than `n` values.
#[must_use]
pub fn solve_symmetric_positive_definite_sparse_linear_system(
    a: &SparseCol,
    x: &mut [f64],
    scale_columns: bool,
) -> SpdOutcome {
    let factor = SparseCholeskyFactor::new(a, scale_columns);
    match factor.status {
        CholeskyStatus::NegativePivot => SpdOutcome::default(),
        CholeskyStatus::SmallPivot => SpdOutcome {
            solved: false,
            small_pivot: true,
        },
        CholeskyStatus::Factorised => {
            factor.solve(x);
            SpdOutcome {
                solved: true,
                small_pivot: false,
            }
        }
    }
}

/// The result of [`solve_sparse_linear_system_using_cholesky`], with the two matrices that the
/// original gives through its pointer arguments.
#[derive(Clone, PartialEq, Debug)]
pub struct CholeskyOutcome {
    /// The return value of the original: `true` if the solve succeeds.
    pub solved: bool,
    /// The `bool &` argument of the original: `true` if the solve failed with a small pivot.
    pub small_pivot: bool,
    /// The transpose `A^T`.
    pub transpose: SparseCol,
    /// The upper triangle of `A A^T`.
    pub product: SparseCol,
}

/// Solve `A x = -b` with the Cholesky factorisation of `A A^T`:
/// `solve_sparse_linear_system_using_cholesky` (0x6ca760).
///
/// The function calculates `A^T`, the upper triangle of `A A^T`, and `y` from `(A A^T) y = -b`. If
/// the solve succeeds, it writes `x = A^T y` to `x[..cols]`. If it fails, it does not change `x`.
///
/// # Panics
///
/// If `b` has fewer than `rows` values or `x` has fewer than `cols` values.
#[must_use]
pub fn solve_sparse_linear_system_using_cholesky(
    a: &SparseCol,
    b: &[f64],
    x: &mut [f64],
    scale_columns: bool,
) -> CholeskyOutcome {
    let transpose = a.transpose();
    let product = SparseCol::product_upper_triangular(a, &transpose);
    let mut y: Vec<f64> = b[..a.rows].iter().map(|value| -value).collect();
    let spd = solve_symmetric_positive_definite_sparse_linear_system(&product, &mut y, scale_columns);
    if spd.solved {
        let solution = transpose.mul_vector(&y);
        x[..solution.len()].copy_from_slice(&solution);
    }
    CholeskyOutcome {
        solved: spd.solved,
        small_pivot: spd.small_pivot,
        transpose,
        product,
    }
}

/// The result of [`solve_sparse_linear_system`].
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct SparseOutcome {
    /// The return value of the original: `true` if the solve succeeds.
    pub solved: bool,
    /// The first `bool *` argument of the original: `true` if the solve used LAPACK.
    pub used_lapack: bool,
    /// The second `bool *` argument of the original: `true` if the Cholesky solve failed.
    pub cholesky_failed: bool,
}

/// Solve `A x = -b` for a large matrix: `solve_sparse_linear_system` (0x6cb0d0).
///
/// - If `lapack` is present and `min(rows, cols)` is more than the cutoff, the function calls
///   [`Lapack::solve_linear_system`].
/// - A square matrix goes to [`solve_nxn`] with the matrix in row order.
/// - Another matrix goes to [`solve_sparse_linear_system_using_cholesky`] without column scales. If
///   that solve fails with a negative pivot, the function makes the dense symmetric matrix from the
///   upper triangle of `A A^T`. Then it solves that matrix with [`solve_nxn`], and writes `x = A^T y`.
///   If the solve fails with a small pivot, the function fails.
///
/// The function reads `b[..rows]` and writes `x[..cols]`. If the solve fails, it does not change `x`.
///
/// # Panics
///
/// If `b` has fewer than `rows` values or `x` has fewer than `cols` values.
#[must_use]
pub fn solve_sparse_linear_system(
    a: &Matrix,
    b: &[f64],
    x: &mut [f64],
    cutoff: Option<usize>,
    lapack: Option<&dyn Lapack>,
) -> SparseOutcome {
    let (rows, cols) = (a.rows(), a.cols());
    if let Some(lapack) = lapack.filter(|_| uses_lapack(rows, cols, cutoff)) {
        return SparseOutcome {
            solved: lapack.solve_linear_system(a, b, x),
            used_lapack: true,
            cholesky_failed: false,
        };
    }
    if rows == cols {
        // The original solves with the column data of the transpose, which is the row data of `a`.
        return SparseOutcome {
            solved: solve_nxn(rows, &a.to_row_major(), b, x),
            ..SparseOutcome::default()
        };
    }
    let sparse = SparseCol::from_dense(a);
    let cholesky = solve_sparse_linear_system_using_cholesky(&sparse, b, x, false);
    if cholesky.solved {
        return SparseOutcome {
            solved: true,
            ..SparseOutcome::default()
        };
    }
    if cholesky.small_pivot {
        return SparseOutcome {
            cholesky_failed: true,
            ..SparseOutcome::default()
        };
    }
    let product = &cholesky.product;
    let n = product.cols;
    let mut dense = vec![0.0; n * n];
    if product.rows == n {
        for j in 0..n {
            for p in product.column(j) {
                let row = product.row_indices[p];
                let value = product.values[p];
                if row < j {
                    dense[row + j * n] = value;
                    dense[j + row * n] = value;
                } else {
                    if row == j {
                        dense[j + j * n] = value;
                    }
                    break;
                }
            }
        }
    }
    let mut y = b[..n].to_vec();
    let solved = solve_nxn(n, &dense, &b[..n], &mut y);
    if solved {
        let solution = cholesky.transpose.mul_vector(&y);
        x[..solution.len()].copy_from_slice(&solution);
    }
    SparseOutcome {
        solved,
        used_lapack: false,
        cholesky_failed: true,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Return the upper triangle of a dense symmetric matrix in row order, as a sparse matrix.
    fn upper(n: usize, rows: &[f64]) -> SparseCol {
        let mut a = Matrix::zeros(n, n);
        for i in 0..n {
            for j in i..n {
                *a.get_mut(i, j).unwrap() = rows[i * n + j];
            }
        }
        SparseCol::from_dense(&a)
    }

    #[test]
    fn the_sparse_matrix_keeps_nonzero_values_in_column_order() {
        let a = Matrix::from_row_major(2, 3, &[1.0, 0.0, f64::NAN, 0.0, -2.0, 3.0]);
        let s = SparseCol::from_dense(&a);
        assert_eq!(s.col_starts(), &[0, 1, 2, 4]);
        assert_eq!(s.row_indices(), &[0, 1, 0, 1]);
        assert!(s.values()[2].is_nan());
        let t = s.transpose();
        assert_eq!((t.rows(), t.cols()), (3, 2));
        assert_eq!(t.col_starts(), &[0, 2, 4]);
        assert_eq!(t.row_indices(), &[0, 2, 1, 2]);
        assert_eq!(t.transpose().row_indices(), s.row_indices());
    }

    #[test]
    fn the_product_is_the_upper_triangle_of_a_at() {
        let a = Matrix::from_row_major(3, 4, &[1.0, 0.0, 2.0, 0.0, 3.0, 0.0, -1.0, 4.0, 0.5, 0.0, 0.0, 2.0]);
        let s = SparseCol::from_dense(&a);
        let p = SparseCol::product_upper_triangular(&s, &s.transpose());
        assert_eq!(p.col_starts(), &[0, 1, 3, 6]);
        assert_eq!(p.row_indices(), &[0, 0, 1, 0, 1, 2]);
        assert_eq!(p.values(), &[5.0, 1.0, 26.0, 0.5, 9.5, 4.25]);
    }

    #[test]
    fn the_product_adds_each_term_after_the_first() {
        // The first product sets the value without a sum from 0.0. A tiny negative product that
        // underflows to -0.0 stays -0.0, but a sum from 0.0 gives +0.0.
        let tiny = 1e-200;
        let a = Matrix::from_row_major(2, 2, &[tiny, 0.0, -tiny, 0.0]);
        let s = SparseCol::from_dense(&a);
        let p = SparseCol::product_upper_triangular(&s, &s.transpose());
        assert_eq!(p.row_indices(), &[0, 0, 1]);
        assert!(p.values()[1] == 0.0 && p.values()[1].is_sign_negative());
    }

    #[test]
    fn the_vector_product_adds_in_column_order() {
        let s = SparseCol::from_dense(&Matrix::from_row_major(2, 2, &[1.0, 2.0, 0.0, 3.0]));
        assert_eq!(s.mul_vector(&[1.0, 1.0]), vec![3.0, 3.0]);
        assert_eq!(s.mul_vector(&[1.0]), vec![1.0, 0.0]);
    }

    #[test]
    fn the_tree_and_the_counts_agree_with_csparse() {
        // An arrow matrix: every row connects to the last column, and the first two rows connect.
        //   x x . x
        //   . x . x
        //   . . x x
        //   . . . x
        let a = upper(
            4,
            &[
                4.0, 1.0, 0.0, 1.0, 0.0, 4.0, 0.0, 1.0, 0.0, 0.0, 4.0, 1.0, 0.0, 0.0, 0.0, 4.0,
            ],
        );
        let tree = EliminationTree::new(&a);
        assert_eq!(tree.parent(), &[Some(1), Some(3), Some(3), None]);
        assert_eq!(tree.post(), &[0, 1, 2, 3]);
        assert_eq!(tree.counts(), &[3, 2, 2, 1]);
    }

    #[test]
    fn the_cholesky_factor_solves_a_positive_definite_system() {
        let rows = [
            4.0, 1.0, 0.0, 1.0, 1.0, 4.0, 0.0, 1.0, 0.0, 0.0, 4.0, 1.0, 1.0, 1.0, 1.0, 4.0,
        ];
        let a = upper(4, &rows);
        let factor = SparseCholeskyFactor::new(&a, false);
        assert_eq!(factor.status(), CholeskyStatus::Factorised);
        assert_eq!(factor.l().values()[0], 2.0);
        let b = [1.0, 2.0, 3.0, 4.0];
        let mut x = b;
        factor.solve(&mut x);
        for i in 0..4 {
            let r = (0..4).fold(-b[i], |sum, j| sum + rows[i * 4 + j] * x[j]);
            assert!(r.abs() < 1e-14, "row {i}: {r}");
        }
    }

    #[test]
    fn the_cholesky_factor_reports_small_and_negative_pivots() {
        let singular = upper(2, &[1.0, 1.0, 1.0, 1.0]);
        assert_eq!(
            SparseCholeskyFactor::new(&singular, false).status(),
            CholeskyStatus::SmallPivot
        );
        let indefinite = upper(2, &[1.0, 2.0, 2.0, 1.0]);
        assert_eq!(
            SparseCholeskyFactor::new(&indefinite, false).status(),
            CholeskyStatus::NegativePivot
        );
        // The pivot test is strict: |d| equal to the tolerance passes.
        let limit = upper(1, &[CHOLESKY_TOLERANCE]);
        assert_eq!(
            SparseCholeskyFactor::new(&limit, false).status(),
            CholeskyStatus::Factorised
        );
        let below = upper(1, &[CHOLESKY_TOLERANCE / 2.0]);
        assert_eq!(
            SparseCholeskyFactor::new(&below, false).status(),
            CholeskyStatus::SmallPivot
        );
        // With column scales, a column with a largest value below 10ε fails first.
        let small = upper(2, &[1.0, 0.0, 0.0, ZERO_TOLERANCE / 2.0]);
        assert_eq!(
            SparseCholeskyFactor::new(&small, true).status(),
            CholeskyStatus::SmallPivot
        );
        assert_eq!(
            SparseCholeskyFactor::new(&small, false).status(),
            CholeskyStatus::Factorised
        );
    }

    #[test]
    fn the_spd_solve_gives_the_two_flags() {
        let mut x = [1.0, 1.0];
        let negative =
            solve_symmetric_positive_definite_sparse_linear_system(&upper(2, &[1.0, 2.0, 2.0, 1.0]), &mut x, false);
        assert_eq!(negative, SpdOutcome::default());
        let small =
            solve_symmetric_positive_definite_sparse_linear_system(&upper(2, &[1.0, 1.0, 1.0, 1.0]), &mut x, false);
        assert_eq!(
            small,
            SpdOutcome {
                solved: false,
                small_pivot: true
            }
        );
        assert_eq!(x, [1.0, 1.0]);
    }

    #[test]
    fn the_cholesky_path_gives_the_minimum_norm_solution() {
        // x1 + x2 = 2 and x2 + x3 = 4 (b = -(2, 4)): x = A^T (A A^T)^-1 (2, 4) = (0, 2, 2).
        let a = Matrix::from_row_major(2, 3, &[1.0, 1.0, 0.0, 0.0, 1.0, 1.0]);
        let mut x = [9.0; 3];
        let outcome =
            solve_sparse_linear_system_using_cholesky(&SparseCol::from_dense(&a), &[-2.0, -4.0], &mut x, false);
        assert!(outcome.solved && !outcome.small_pivot);
        for (value, expected) in x.iter().zip([0.0, 2.0, 2.0]) {
            assert!((value - expected).abs() < 1e-14, "{x:?}");
        }
    }

    #[test]
    fn the_sparse_solve_uses_lu_for_a_square_matrix() {
        let a = Matrix::from_row_major(3, 3, &[2.0, 1.0, 1.0, 4.0, -6.0, 0.0, -2.0, 7.0, 2.0]);
        let b = [-5.0, 2.0, -9.0];
        let (mut x, mut direct) = ([0.0; 3], [0.0; 3]);
        let outcome = solve_sparse_linear_system(&a, &b, &mut x, None, None);
        assert_eq!(
            outcome,
            SparseOutcome {
                solved: true,
                ..SparseOutcome::default()
            }
        );
        assert!(solve_nxn(3, &a.to_row_major(), &b, &mut direct));
        assert_eq!(x, direct);
    }

    #[test]
    fn a_rank_deficient_system_fails() {
        // Two equal rows: A A^T is singular, and the last pivot is a rounding error. Thus the Cholesky
        // solve fails with a small or a negative pivot. The LU of A A^T also fails.
        let a = Matrix::from_row_major(2, 3, &[1.0, 2.0, 3.0, 1.0, 2.0, 3.0]);
        let mut x = [9.0; 3];
        let outcome = solve_sparse_linear_system(&a, &[1.0, 1.0], &mut x, None, None);
        assert_eq!(
            outcome,
            SparseOutcome {
                solved: false,
                used_lapack: false,
                cholesky_failed: true
            }
        );
        assert_eq!(x, [9.0; 3]);
    }
}
