//! The matrix steps of the generation of one FOA data (`DCM2_foa_data`): the singular value decomposition, the
//! generalised freedoms, the inverse of the derivative matrix, and the dependence of the freedoms on the supports.
//!
//! The matrices are column-major [`Matrix`] values as `DCubed::dcm2::matrix::v1::matrix` (+8 rows, +12 columns, +16
//! the data with the leading dimension of the rows). The product (`operator*`, 0x6bf6d0) sums from k = 0 with the
//! start 0.0, and the port does the same.

use std::collections::HashSet;

use dcm_frustum::app::Application;
use dcm_matrix::{Matrix, form_nr_svd};

use super::super::System;
use super::model::{DEPENDENT, FIXED, FoaProcessor, FreedomKind, FreedomNode, INDEPENDENT};
use crate::model::arena::Id;

/// `DCM2_foa_processor::zero_singular_value(w)` (0x5373e0): `w < 1e-8`.
#[must_use]
pub fn zero_singular_value(w: f64) -> bool {
    w < 0.000_000_01
}

/// `DCM2_foa_processor::insufficient_dependence(c)` (0x5373c0): `A > |c|` with the angular resolution A.
#[must_use]
pub fn insufficient_dependence(angular: f64, c: f64) -> bool {
    angular > c.abs()
}

/// The product `a · b`: `operator*(matrix const&, matrix const&)` (0x6bf6d0). Each value is the sum over k from 0 of
/// `a_ik · b_kj`, from the start 0.0. O(m·n·k).
#[must_use]
pub fn product(a: &Matrix, b: &Matrix) -> Matrix {
    let (m, n, inner) = (a.rows(), b.cols(), a.cols());
    let mut c = Matrix::zeros(m, n);
    let (ad, bd) = (a.as_column_major(), b.as_column_major());
    let ld = b.rows();
    let out = c.as_column_major_mut();
    for i in 0..m {
        for j in 0..n {
            let mut sum = 0.0;
            for k in 0..inner {
                sum += ad[i + k * m] * bd[k + j * ld];
            }
            out[i + j * m] = sum;
        }
    }
    c
}

/// The sum `a + b` of two matrices of the same size: `operator+(matrix const&, matrix const&)`. O(m·n).
///
/// # Panics
///
/// If the sizes differ.
#[must_use]
pub fn sum(a: &Matrix, b: &Matrix) -> Matrix {
    assert_eq!(
        (a.rows(), a.cols()),
        (b.rows(), b.cols()),
        "the sum of two matrices of one size"
    );
    let mut c = a.clone();
    for (x, y) in c.as_column_major_mut().iter_mut().zip(b.as_column_major()) {
        *x += y;
    }
    c
}

/// The identity matrix of the side `n`: `matrix(n, n)` and `matrix::set_identity`. O(n²).
#[must_use]
pub fn identity(n: usize) -> Matrix {
    let mut m = Matrix::zeros(n, n);
    for k in 0..n {
        if let Some(slot) = m.get_mut(k, k) {
            *slot = 1.0;
        }
    }
    m
}

/// `matrix::copy_submatrix(src)` (0x6bcff0) into a new matrix of `rows` × `cols`: the common block of `src`, and 0.0
/// elsewhere. O(rows·cols).
#[must_use]
pub fn submatrix(src: &Matrix, rows: usize, cols: usize) -> Matrix {
    let mut dst = Matrix::zeros(rows, cols);
    for j in 0..cols.min(src.cols()) {
        for i in 0..rows.min(src.rows()) {
            if let (Some(value), Some(slot)) = (src.get(i, j), dst.get_mut(i, j)) {
                *slot = value;
            }
        }
    }
    dst
}

/// The matrix of `m − 1` rows of `ensure_non_singular` (0x52a790) without the row `r` of `src`: each column keeps
/// the rows before `r`, and the rows after `r` (up to `m` and the rows of `src`) move up by one. O(m·n).
#[must_use]
pub fn without_row(src: &Matrix, r: usize, m: usize) -> Matrix {
    let rows = m.saturating_sub(1);
    let mut dst = Matrix::zeros(rows, src.cols());
    for j in 0..src.cols() {
        for i in 0..rows {
            let from = if i < r { i } else { i + 1 };
            if let (Some(value), Some(slot)) = (src.get(from, j), dst.get_mut(i, j)) {
                *slot = value;
            }
        }
    }
    dst
}

/// The index of a matrix row or column from an `int` of the original.
///
/// # Panics
///
/// For a negative index: the original reads out of its matrix there.
fn at(index: i32) -> usize {
    usize::try_from(index).expect("a matrix index of the analysis is not negative")
}

/// Add `value` to the element (i, j) of `m`.
///
/// # Panics
///
/// Outside the matrix: the original writes out of its matrix there.
pub fn add_at(m: &mut Matrix, i: i32, j: i32, value: f64) {
    let slot = m.get_mut(at(i), at(j)).expect("the element is in the matrix");
    *slot += value;
}

/// Write `value` into the element (i, j) of `m`.
///
/// # Panics
///
/// Outside the matrix: the original writes out of its matrix there.
pub fn set_at(m: &mut Matrix, i: i32, j: i32, value: f64) {
    *m.get_mut(at(i), at(j)).expect("the element is in the matrix") = value;
}

/// Read the element (i, j) of `m`.
///
/// # Panics
///
/// Outside the matrix: the original reads out of its matrix there.
#[must_use]
pub fn get_at(m: &Matrix, i: i32, j: i32) -> f64 {
    m.get(at(i), at(j)).expect("the element is in the matrix")
}

/// The result of `DCM2_foa_data::invert_and_multiply` (0x5296d0): the product and the smallest singular value that is
/// not zero.
#[derive(Clone, Debug, PartialEq)]
pub struct Inverse {
    /// The product `A⁺ · B`
    pub product: Matrix,
    /// The smallest singular value that is not zero
    pub smallest: f64,
}

impl<F: Application> System<F> {
    /// `DCM2_foa_data::singular_value_decomposition(A, w, V, want_u, want_v)` (0x529280): the decomposition of the
    /// square copy (the side max(rows, columns)) of `a` with `DCM2_internal_maths_frustum::form_nr_svd` (0x55bac0).
    /// With `want_u`, `a` gets U (its own size, `copy_submatrix`). The result is the singular values and V, or `None`
    /// if the decomposition fails. O(n³).
    ///
    /// The maths adapter takes a journal line number each time ([`System::solve_general_linear_line`] has the same
    /// rule). The port gives no LAPACK to the decomposition.
    pub(super) fn foa_svd(&self, a: &mut Matrix, want_u: bool) -> Option<(Vec<f64>, Matrix)> {
        let side = a.rows().max(a.cols());
        let square = submatrix(a, side, side);
        self.solve_general_linear_line(side, side);
        let mut w = vec![0.0; side];
        let mut u = Matrix::zeros(side, side);
        let mut v = Matrix::zeros(side, side);
        let outcome = form_nr_svd(&square, &mut w, want_u.then_some(&mut u), Some(&mut v), None, None);
        if !outcome.solved {
            return None;
        }
        if want_u {
            *a = submatrix(&u, a.rows(), a.cols());
        }
        Some((w, v))
    }

    /// `DCM2_foa_data::invert_and_multiply(A, B, X, &w, u, v)` (0x5296d0): `X = V·W⁺·Uᵀ·B` from the decomposition of the
    /// square copy of A (m × n, the side n), if the m first singular values are not zero. Else `None`. The result
    /// also has the smallest singular value that is not zero; the original also copies its columns of U and V into
    /// two vectors that no caller reads. An insufficient largest value of A gives `None`. O(n³).
    pub(super) fn foa_invert_and_multiply(&self, a: &Matrix, b: &Matrix) -> Option<Inverse> {
        let angular = self.globals.resolutions.angular;
        if insufficient_dependence(angular, a.max_absolute_value()) {
            return None;
        }
        let n = a.cols();
        let m = a.rows();
        let mut square = submatrix(a, n, n);
        let (w, v) = self.foa_svd(&mut square, true)?;
        let mut count = 0;
        let mut smallest_index: Option<usize> = None;
        let mut smallest = 0.0;
        for (k, &value) in w.iter().enumerate().take(m) {
            if !zero_singular_value(value) {
                count += 1;
                if smallest_index.is_none() || smallest > value.abs() {
                    smallest_index = Some(k);
                    smallest = value.abs();
                }
            }
        }
        if count != m {
            return None;
        }
        let mut inverse_w = Matrix::zeros(n, n);
        for (k, &value) in w.iter().enumerate().take(n) {
            if !zero_singular_value(value)
                && let Some(slot) = inverse_w.get_mut(k, k)
            {
                *slot = 1.0 / value;
            }
        }
        let ut = square.transpose();
        let vw = product(&v, &inverse_w);
        let pseudo = product(&vw, &ut);
        Some(Inverse {
            product: product(&pseudo, b),
            smallest,
        })
    }

    /// `DCM2_foa_data::generalise_freedoms(A, &k, check)` (0x529c50) of the FOA data `data` with the derivative matrix
    /// `a` (m × n): the n generalised freedoms of the right singular vectors of A. The result is `None` if the
    /// largest value of A is insufficient, or if the decomposition fails or the rank of A is not m. Else it is
    /// k = n − m, and without `check` the data has its generalised freedoms (the byte +144) and `a` becomes `A·V`. With
    /// `check`, the function only tests the rank. O(n³ + n·s) in the freedoms and the supports.
    ///
    /// The steps without `check`:
    ///
    /// 1. A generalised freedom for each column of V (the creation step of the processor, the solving list, +112 the
    ///    index i, +128 the order i + 1).
    /// 2. The supports S: the dependees of each generalised freedom of the data, else each freedom that is not
    ///    fixed, once each, with +116 the index. `D` (n × |S|) has 1 at (+112, +116), or the coefficients of the
    ///    dependees, and `E = Vᵀ·D`.
    /// 3. Each generalised freedom j loads its dependees from the row j of E. A zero singular value moves it to the
    ///    system supports (+116 the count of such), else +116 is the count of the others.
    /// 4. Each freedom of the data that is not fixed becomes dependent (the dependent list), and each fixed freedom
    ///    goes to the fixed list. Each such freedom depends on each generalised freedom j with `V(+112, j)`, then
    ///    `replace_dependees`.
    pub(super) fn foa_generalise_freedoms(
        &mut self,
        pr: &mut FoaProcessor,
        data: Id<super::model::FoaData>,
        a: &mut Matrix,
        check: bool,
    ) -> Option<i32> {
        let angular = self.globals.resolutions.angular;
        if insufficient_dependence(angular, a.max_absolute_value()) {
            return None;
        }
        let n = a.cols();
        let m = a.rows();
        let k = i32::try_from(n).unwrap_or(i32::MAX) - i32::try_from(m).unwrap_or(i32::MAX);
        let mut square = submatrix(a, n, n);
        let (w, v) = self.foa_svd(&mut square, false)?;
        let rank = w.iter().take(n).filter(|&&value| !zero_singular_value(value)).count();
        if rank != m {
            return None;
        }
        if check {
            return Some(k);
        }
        let solving = pr.named.solving;
        let mut generalised = Vec::with_capacity(n);
        for i in 0..n {
            let g = pr.new_freedom(FreedomKind::Generalised { dependees: Vec::new() }, solving);
            let node = &mut pr.freedoms[g];
            node.step = pr.step;
            node.component = -1;
            let index = i32::try_from(i).unwrap_or(i32::MAX);
            node.column = index;
            node.order = index + 1;
            pr.verify_dependee_list(g);
            generalised.push(g);
        }
        pr.data[data].generalised_freedoms = generalised.clone();
        let vt = v.transpose();
        // The supports: the stack of the original, from its last push in the walk of the loads.
        let mut stack: Vec<Id<FreedomNode>> = Vec::new();
        let mut flagged = HashSet::new();
        let current: Vec<_> = pr.data[data].current().to_vec();
        let mut supports = 0;
        for &f in &current {
            if pr.freedoms[f].status == FIXED {
                continue;
            }
            if let FreedomKind::Generalised { dependees } = &pr.freedoms[f].kind {
                for &(dependee, _) in dependees.clone().iter() {
                    let Some(x) = dependee else { continue };
                    if flagged.insert(x) {
                        pr.freedoms[x].support = supports;
                        supports += 1;
                        stack.push(x);
                    }
                }
            } else if flagged.insert(f) {
                pr.freedoms[f].support = supports;
                supports += 1;
                stack.push(f);
            }
        }
        let mut d = Matrix::zeros(n, at(supports));
        for &f in &current {
            if pr.freedoms[f].status == FIXED {
                continue;
            }
            let column = pr.freedoms[f].column;
            if matches!(pr.freedoms[f].kind, FreedomKind::Generalised { .. }) {
                for e in pr.dependee_records_of(f).unwrap_or_default() {
                    let y = pr.dependent_freedom(e);
                    if flagged.contains(&y) {
                        let partner = pr.dependee_records[e].partner.expect("a partner");
                        let c = pr.dependent_records[partner].coefficient;
                        add_at(&mut d, column, pr.freedoms[y].support, c);
                    }
                }
            } else {
                set_at(&mut d, column, pr.freedoms[f].support, 1.0);
            }
        }
        let e = product(&vt, &d);
        let system = pr.named.system_supports;
        let (mut others, mut zeros) = (0, 0);
        for (j, &g) in generalised.iter().enumerate() {
            let dependees = load_dependees(&e, j, &stack, pr);
            pr.freedoms[g].kind = FreedomKind::Generalised { dependees };
            if zero_singular_value(w[j]) {
                pr.freedoms[g].support = zeros;
                pr.move_freedom(g, system);
                zeros += 1;
            } else {
                pr.freedoms[g].support = others;
                others += 1;
            }
        }
        for &x in &stack {
            pr.freedoms[x].support = 0;
        }
        let (dependent, fixed) = (pr.named.dependent, pr.named.fixed);
        for &f in &current {
            if pr.freedoms[f].status == FIXED {
                pr.move_freedom(f, fixed);
            } else {
                pr.freedoms[f].status = DEPENDENT;
                pr.move_freedom(f, dependent);
            }
        }
        for (j, &g) in generalised.iter().enumerate() {
            for &f in &current {
                if pr.freedoms[f].status != FIXED {
                    let c = get_at(&v, pr.freedoms[f].column, i32::try_from(j).unwrap_or(i32::MAX));
                    if !FoaProcessor::ignorable(angular, c) {
                        pr.record_dependence(f, g, c, true, angular);
                    }
                }
            }
        }
        for &f in &current {
            if pr.freedoms[f].status != FIXED {
                pr.replace_dependees(f, angular);
            }
        }
        *a = product(a, &v);
        pr.data[data].generalised = true;
        Some(k)
    }

    /// `DCM2_foa_data::ensure_non_singular(A1, A2)` (0x52a790): the rows of A1 (m × n) that depend on the other rows
    /// go, with their rows of A2. The result is the new row count, or −1. O(m·n³) in the decompositions.
    ///
    /// 1. An insufficient largest value of A1 gives 0 if the largest value of A2 is also insufficient, else −1.
    /// 2. The decomposition of the square copy of A1 (the side max(m, n)) with U and V. A failure gives −1. With r
    ///    singular values that are not zero: r = m gives m, r = 0 gives the result of step 1 for A2, and r > m gives
    ///    r.
    /// 3. Else the first column j of U with a zero singular value whose row is removable: if the column has no
    ///    dependence on A2 (each product with a column of A2 is insufficient), the row i < m with the largest |U(i,
    ///    j)| more than 1e-8 that is not insufficient. Else the same search over the removable rows of A2 only
    ///    ([`Self::foa_removable_a2_row`]). The search stops at the last row of the square copy, and a row found
    ///    there is the row at once. No column gives −1.
    /// 4. The row goes from A1 and A2. If the rows are then r, the result is r. Else the new square copy gets its
    ///    decomposition (with U, its result is not read, and r stays), and step 3 starts again.
    ///
    /// Each product sums from the first row from 0.0, as the paired sum of the original does.
    pub(super) fn foa_ensure_non_singular(&self, pr: &FoaProcessor, a1: &mut Matrix, a2: &mut Matrix) -> i32 {
        let angular = self.globals.resolutions.angular;
        let insufficient_a2 = |a2: &Matrix| i32::from(insufficient_dependence(angular, a2.max_absolute_value())) - 1;
        if insufficient_dependence(angular, a1.max_absolute_value()) {
            return insufficient_a2(a2);
        }
        let n = a1.cols();
        let mut m = a1.rows();
        let mut side = m.max(n);
        if side == 0 {
            return -1;
        }
        let mut u = submatrix(a1, side, side);
        let Some((mut w, _)) = self.foa_svd(&mut u, true) else {
            return -1;
        };
        let rank = w.iter().take(side).filter(|&&x| !zero_singular_value(x)).count();
        let count = |k: usize| i32::try_from(k).unwrap_or(i32::MAX);
        if rank == m {
            return count(m);
        }
        if rank == 0 {
            return insufficient_a2(a2);
        }
        if m <= rank {
            return count(rank);
        }
        loop {
            let Some(row) = (0..side).find_map(|j| self.foa_dependent_row(pr, a1, a2, &u, &w, j, side)) else {
                return -1;
            };
            *a1 = without_row(a1, row, m);
            *a2 = without_row(a2, row, m);
            m -= 1;
            if rank == m {
                return count(m);
            }
            side = m.max(n);
            u = submatrix(a1, side, side);
            w.resize(side, 0.0);
            if let Some((values, _)) = self.foa_svd(&mut u, true) {
                w = values;
            }
            if side == 0 {
                return -1;
            }
        }
    }

    /// The row search of step 3 of [`Self::foa_ensure_non_singular`] in the column `j` of U, or `None`. O(m·s) in
    /// the rows and the columns of A2.
    #[allow(clippy::too_many_arguments)]
    fn foa_dependent_row(
        &self,
        pr: &FoaProcessor,
        a1: &Matrix,
        a2: &Matrix,
        u: &Matrix,
        w: &[f64],
        j: usize,
        side: usize,
    ) -> Option<usize> {
        let angular = self.globals.resolutions.angular;
        if !zero_singular_value(w[j]) {
            return None;
        }
        let at = |i: usize| u.get(i, j).expect("the element is in U");
        // `zero_null_space_dependence` (0x5373a0) is `A > |x|`, the test of `insufficient_dependence`.
        let dependent = (0..a2.cols()).any(|c| {
            let mut sum = 0.0;
            for i in 0..a2.rows() {
                sum += at(i) * a2.get(i, c).expect("the element is in A2");
            }
            !insufficient_dependence(angular, sum)
        });
        let mut best: Option<usize> = None;
        let mut largest = 0.000_000_01;
        for k in 1..=side {
            let i = k - 1;
            let value = at(i).abs();
            if insufficient_dependence(angular, value) {
                continue;
            }
            if i >= a1.rows() {
                break;
            }
            // `comisd` with `jbe` in the two searches: a NaN is no candidate.
            let larger = !crate::branch::jbe(value, largest);
            let candidate = if dependent {
                self.foa_removable_a2_row(pr, a2, i) && larger
            } else {
                larger
            };
            if candidate {
                if side <= k {
                    return Some(i);
                }
                best = Some(i);
                largest = value;
            }
        }
        best
    }

    /// `DCM2_foa_g_data::ensure_non_singular_removable_A2_row(A2, i)` (slot 1, 0x51a480): `false` if a local support
    /// (+248) that is a system variable (slot 30) has a sufficient value in the row i of A2. O(s).
    fn foa_removable_a2_row(&self, pr: &FoaProcessor, a2: &Matrix, i: usize) -> bool {
        let angular = self.globals.resolutions.angular;
        let row = i32::try_from(i).unwrap_or(i32::MAX);
        pr.list_nodes(pr.named.local_supports).into_iter().all(|f| {
            !self.foa_constraint_a_system_variable(pr, f)
                || insufficient_dependence(angular, get_at(a2, row, pr.freedoms[f].column))
        })
    }

    /// `DCM2_foa_data::count_system_supports()` (0x525d80): the freedoms of the local supports (+248) with the status
    /// 2, and the dependee freedoms of each local support with the status 1, once each. O(n) in the supports and
    /// their records.
    #[must_use]
    pub(super) fn foa_count_system_supports(pr: &FoaProcessor) -> i32 {
        let mut seen = HashSet::new();
        for f in pr.list_nodes(pr.named.local_supports) {
            match pr.freedoms[f].status {
                DEPENDENT => {
                    for r in pr.dependent_records_of(f).unwrap_or_default() {
                        seen.insert(pr.dependee_freedom(r));
                    }
                }
                INDEPENDENT => {
                    seen.insert(f);
                }
                _ => {}
            }
        }
        i32::try_from(seen.len()).unwrap_or(i32::MAX)
    }

    /// `DCM2_foa_data::populate_dependence_matrix(D)` (0x51f5b0): for each local support (+248) in the list order, a
    /// dependent support adds the coefficient of each of its records at (its +112, the index +116 of the dependee),
    /// and an independent support writes 1.0 at (its +112, its +116). The first visit of a system support gives it
    /// the next index (+116). Then each of these system supports goes to the system supports (+288), from the last
    /// visit. O(n) in the supports and their records.
    pub(super) fn foa_populate_dependence_matrix(pr: &mut FoaProcessor, d: &mut Matrix) {
        let mut flagged = HashSet::new();
        let mut stack = Vec::new();
        let mut index = 0;
        for f in pr.list_nodes(pr.named.local_supports) {
            match pr.freedoms[f].status {
                DEPENDENT => {
                    for r in pr.dependent_records_of(f).unwrap_or_default() {
                        let x = pr.dependee_freedom(r);
                        let column = if flagged.insert(x) {
                            stack.push(x);
                            pr.freedoms[x].support = index;
                            index += 1;
                            index - 1
                        } else {
                            pr.freedoms[x].support
                        };
                        add_at(d, pr.freedoms[f].column, column, pr.dependent_records[r].coefficient);
                    }
                }
                INDEPENDENT => {
                    let column = if flagged.insert(f) {
                        stack.push(f);
                        pr.freedoms[f].support = index;
                        index += 1;
                        index - 1
                    } else {
                        pr.freedoms[f].support
                    };
                    set_at(d, pr.freedoms[f].column, column, 1.0);
                }
                _ => {}
            }
        }
        let system = pr.named.system_supports;
        for &x in stack.iter().rev() {
            pr.move_freedom(x, system);
        }
    }

    /// `DCM2_foa_data::reform_A_matrices(A1', A2', A1, A2)` (0x51fa70) of the data `data`: the columns of the
    /// generalised freedoms with the status 2 go into A1' (the column +116) or, for a system support, into A2' (the
    /// column k + +116, negated), and the columns of the local supports of A2 go into A2' (the same columns). Then
    /// each generalised freedom with the status 2 gets its new column: a system support goes to the local supports
    /// with +112 = k + +116, and each other freedom gets +116 = 0 and the next column. O(m·n).
    pub(super) fn foa_reform_a_matrices(
        pr: &mut FoaProcessor,
        data: Id<super::model::FoaData>,
        a1_new: &mut Matrix,
        a2_new: &mut Matrix,
        a1: &Matrix,
        a2: &Matrix,
    ) {
        let rows = i32::try_from(a1_new.rows()).unwrap_or(i32::MAX);
        let k = i32::try_from(a2.cols()).unwrap_or(i32::MAX);
        let system = pr.named.system_supports;
        let local = pr.named.local_supports;
        let current: Vec<_> = pr.data[data].current().to_vec();
        let supports = pr.list_nodes(local);
        for i in 0..rows {
            for &f in &current {
                if pr.freedoms[f].status != INDEPENDENT {
                    continue;
                }
                let value = get_at(a1, i, pr.freedoms[f].column);
                let s = pr.freedoms[f].support;
                if pr.list_of(f) == Some(system) {
                    set_at(a2_new, i, k + s, -value);
                } else {
                    set_at(a1_new, i, s, value);
                }
            }
            for &f in &supports {
                let column = pr.freedoms[f].column;
                set_at(a2_new, i, column, get_at(a2, i, column));
            }
        }
        let mut next = 0;
        for &f in &current {
            if pr.freedoms[f].status != INDEPENDENT {
                continue;
            }
            if pr.list_of(f) == Some(system) {
                pr.move_freedom(f, local);
                pr.freedoms[f].column = pr.freedoms[f].support + k;
                pr.freedoms[f].support = 0;
            } else {
                pr.freedoms[f].support = 0;
                pr.freedoms[f].column = next;
                next += 1;
            }
        }
    }

    /// `DCM2_foa_data::record_dependence_data(D)` (0x5261b0) of the data `data`: each freedom of the data with the
    /// status 2 that is not a system support becomes dependent, and depends on each system support (+288) with the
    /// coefficient `D(+112, +116 of the support)` that is not ignorable (no look into the hash table). Then a freedom
    /// with a dependence gets `replace_dependees`, and a freedom with none gets `mark_dependent_on_fixed` and becomes
    /// fixed (it stays in its list). O(n·s).
    pub(super) fn foa_record_dependence_data(
        &self,
        pr: &mut FoaProcessor,
        data: Id<super::model::FoaData>,
        d: &Matrix,
    ) {
        let angular = self.globals.resolutions.angular;
        let system = pr.named.system_supports;
        let current: Vec<_> = pr.data[data].current().to_vec();
        for f in current {
            if pr.freedoms[f].status != INDEPENDENT || pr.list_of(f) == Some(system) {
                continue;
            }
            pr.freedoms[f].status = DEPENDENT;
            pr.verify_dependent_list(f);
            for s in pr.list_nodes(system) {
                let c = get_at(d, pr.freedoms[f].column, pr.freedoms[s].support);
                if !FoaProcessor::ignorable(angular, c) {
                    pr.record_dependence(f, s, c, false, angular);
                }
            }
            if pr.has_dependents(f) {
                pr.replace_dependees(f, angular);
            } else {
                pr.mark_dependent_on_fixed(f);
                pr.freedoms[f].status = FIXED;
            }
        }
    }
}

/// `DCM2_foa_generalised_freedom::load_dependees(E, j, stack)` (0x5380d0): for each column c of the row `j` of E with
/// a value that is not 0.0, the value and the first freedom of the stack (from its last push) whose +116 is c, or
/// `None`. O(c·s).
fn load_dependees(
    e: &Matrix,
    j: usize,
    stack: &[Id<FreedomNode>],
    pr: &FoaProcessor,
) -> Vec<(Option<Id<FreedomNode>>, f64)> {
    let mut out = Vec::new();
    for c in 0..e.cols() {
        let value = e.get(j, c).unwrap_or(0.0);
        if value == 0.0 {
            continue;
        }
        let column = i32::try_from(c).unwrap_or(i32::MAX);
        let found = stack.iter().rev().copied().find(|&x| pr.freedoms[x].support == column);
        out.push((found, value));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_product_sums_from_the_first_term() {
        let a = Matrix::from_row_major(2, 3, &[1.0, 2.0, 3.0, 4.0, 5.0, 6.0]);
        let b = Matrix::from_row_major(3, 1, &[1.0, 0.5, 0.25]);
        let c = product(&a, &b);
        assert_eq!((c.rows(), c.cols()), (2, 1));
        assert_eq!(c.to_row_major(), vec![((1.0 + 1.0) + 0.75), ((4.0 + 2.5) + 1.5)]);
    }

    #[test]
    fn without_row_moves_the_later_rows_up() {
        // `ensure_non_singular` (0x52a790): the row 1 of a 3 × 2 matrix goes, the row 2 becomes the row 1.
        let a = Matrix::from_row_major(3, 2, &[1.0, 2.0, 3.0, 4.0, 5.0, 6.0]);
        assert_eq!(without_row(&a, 1, 3).to_row_major(), vec![1.0, 2.0, 5.0, 6.0]);
        assert_eq!(without_row(&a, 2, 3).to_row_major(), vec![1.0, 2.0, 3.0, 4.0]);
        assert_eq!(without_row(&a, 0, 3).to_row_major(), vec![3.0, 4.0, 5.0, 6.0]);
    }

    #[test]
    fn the_submatrix_keeps_the_common_block_and_pads_with_zero() {
        let a = Matrix::from_row_major(1, 2, &[7.0, 8.0]);
        assert_eq!(submatrix(&a, 2, 2).to_row_major(), vec![7.0, 8.0, 0.0, 0.0]);
        assert_eq!(submatrix(&a, 1, 1).to_row_major(), vec![7.0]);
    }

    #[test]
    fn the_decomposition_of_a_distance_row_gives_the_singular_values_of_the_original() {
        // Measured with `gdb` in the api session of the seed 2994 (`DCM2_foa_data::singular_value_decomposition`,
        // 0x529280): the generalisation of a point with a distance to a point on a line copies the derivative row
        // into a 2 × 2 matrix. The singular values are 1.0 and 0.0, bit for bit.
        let a = Matrix::from_column_major(
            2,
            2,
            vec![
                f64::from_bits(0xbfe8_f2e0_3036_90ec),
                0.0,
                f64::from_bits(0x3fe4_09fa_91ab_7587),
                0.0,
            ],
        );
        let mut w = vec![0.0; 2];
        let mut v = Matrix::zeros(2, 2);
        assert!(form_nr_svd(&a, &mut w, None, Some(&mut v), None, None).solved);
        assert_eq!(
            w.iter().map(|x| x.to_bits()).collect::<Vec<_>>(),
            [0x3ff0_0000_0000_0000, 0]
        );
        assert!(zero_singular_value(w[1]) && !zero_singular_value(w[0]));
    }
}
