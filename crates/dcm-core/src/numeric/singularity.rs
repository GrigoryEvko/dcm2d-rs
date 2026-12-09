//! The singularity analysis of a subdiagram at its start point: `DCM2_subdiagram::start_point_singularity_analysis`
//! (0x97ec20) and `second_order_subdiagram_diagnostics` (0x97ded0), with their static helpers and the second
//! derivatives of the rows (slot 288, `write_2nd_derivatives`, and slot 296, `non_zero_2nd_derivative_entries`).
//!
//! The diagnostics compare the rank of the Jacobian J with the rank of the second derivatives of the dependent rows
//! in the null space of J. A first-order dependence whose second-order matrix has a rank is a singular dependence.
//! The analysis runs two passes: the first pass has only the constraint rows (`make_only_constraint_rows_active`),
//! and the second pass all the rows, if the first pass removed some.
//!
//! A matrix of the original holds its values in column order. The 7 × 7 (or 4 × 4) blocks of the second derivatives
//! of one row have a row for each component of the first geometry and a column for each component of the second.

use dcm_frustum::app::Application;
use dcm_matrix::{Matrix, matrix_rank, matrix_rank_with_null_spaces};

use super::cache::{RESTORE_DETAIL_1, StateCache};
use super::pp_on_l::PpOnL;
use super::process::MatrixRow;
use super::rank::{RowDependence, zero_matrix_values};
use super::solve::RowAt;
use super::subdiagram::{NumericG, Subdiagram, VRecord};
use crate::measure::roots::CircleRoot;
use crate::model::arena::Id;
use crate::model::dimension::{DimensionData, flags};
use crate::model::geometry::GeometryValue;
use crate::model::kinds::ConstraintKind;
use crate::system::System;
use crate::system::e_node::EType;
use crate::system::nodes::{DNode, GNode, VNode};

/// The limit of the kernel columns of `second_order_subdiagram_diagnostics` (0x97ded0): more columns give a failure.
const KERNEL_LIMIT: usize = 100;

/// The side of the blocks of `DCM2_dimension_row::write_2nd_derivatives` (0x704f80).
const DIMENSION_BLOCK: usize = 7;

/// The side of the blocks of `DCM2_pp_on_l_row::write_2nd_derivatives` (0x706b90).
const PP_ON_L_BLOCK: usize = 4;

/// The bit 0x40 of the flag word +120 of the dimension data, which `dm_2nd_derivatives` (0x3c21e0) reads.
const ALIGNED: u32 = flags::ALIGNMENT_SPECIFIED;

/// The bit 0x10 of the flag word +120, the measured side of an alignment.
const SIDE: u32 = flags::MEASURED_SIDE;

/// The geometry types that `dm_2nd_derivatives` gives no second derivative and no failure for as the first end
/// (the mask 0x20078: the types 3, 4, 5, 6, and 17).
const NO_SECOND_DERIVATIVES: u64 = 0x2_0078;

/// The geometry types of a point or a circle (the mask 0x1005: the types 0, 2, and 12).
const POINT_OR_CIRCLE: u64 = 0x1005;

/// The result of `second_order_subdiagram_diagnostics` (0x97ded0): `DCM2_second_order_diagnostic_info`. Each field
/// gives its offset.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct SecondOrderInfo {
    /// The byte +1: the strict `check_convergence` of the residuals at the start point
    pub converged: bool,
    /// +4: the dependent constraint rows of the first pass, m − rank
    pub first: i32,
    /// +8: the first-order dependences of the first pass that the second derivatives do not resolve
    pub first_unresolved: i32,
    /// +12: the more dependent rows of the second pass (the dimension rows)
    pub second: i32,
    /// +16: the dependences of the second pass that the second derivatives do not resolve, less +8
    pub second_unresolved: i32,
}

impl SecondOrderInfo {
    /// The singular count that `start_point_singularity_analysis` writes at +2608: +12 + +4 − +8 − +16, with the
    /// wrap of the `add` and `sub` of the original.
    #[must_use]
    pub const fn singular_count(&self) -> i32 {
        self.second
            .wrapping_add(self.first)
            .wrapping_sub(self.first_unresolved)
            .wrapping_sub(self.second_unresolved)
    }
}

/// The value at the row `i` and the column `j` of `m`. O(1).
fn at(m: &Matrix, i: usize, j: usize) -> f64 {
    m.get(i, j).expect("the entry is in the matrix")
}

/// Write `value` at the row `i` and the column `j` of `m`. O(1).
fn put(m: &mut Matrix, i: usize, j: usize, value: f64) {
    *m.get_mut(i, j).expect("the entry is in the matrix") = value;
}

/// Divide each entry of `m` by `value`: `matrix::operator/=` (all the entries, the zeros too). O(rows · cols).
fn divide(m: &mut Matrix, value: f64) {
    for x in m.as_column_major_mut() {
        *x /= value;
    }
}

/// An identity of n × n (`resize` and `set_identity`). O(n²).
fn identity(n: usize) -> Matrix {
    let mut m = Matrix::zeros(n, n);
    for i in 0..n {
        put(&mut m, i, i, 1.0);
    }
    m
}

/// `Cᵀ S` with sums from 0.0 in the order of the rows (the loops of `second_order_subdiagram_diagnostics` after
/// `calc_2nd_deriv_matrix_wrt_null_space_variables`: the pairs of the SIMD loop add one product after the other).
/// O(k · c · s).
fn transpose_product(c: &Matrix, s: &Matrix) -> Matrix {
    let mut out = Matrix::zeros(c.cols(), s.cols());
    for i in 0..c.cols() {
        for j in 0..s.cols() {
            let mut sum = 0.0;
            for k in 0..c.rows() {
                sum += at(c, k, i) * at(s, k, j);
            }
            put(&mut out, i, j, sum);
        }
    }
    out
}

/// The row numbers and the byte +69 of each row: `DCM2_sub_row_state_cache` (0x97cb70). The original keeps the
/// rows from the head of the list +304, and `restore` (0x97cf20) writes the numbers back with `set_row_number` and
/// the two bytes +68 and +69. The port has no byte +68.
fn save_rows(s: &Subdiagram) -> (Vec<(Vec<i32>, bool)>, Vec<i32>) {
    let rows = s.rows.iter().map(|r| (r.numbers.clone(), r.occ)).collect();
    (rows, s.nl_rows.clone())
}

/// `DCM2_sub_row_state_cache::restore` (0x97cf20, inlined at the end of 0x97ded0). It does not change m and s.
fn restore_saved_rows(s: &mut Subdiagram, (rows, nl_rows): (Vec<(Vec<i32>, bool)>, Vec<i32>)) {
    for (row, (numbers, occ)) in s.rows.iter_mut().zip(rows) {
        row.numbers = numbers;
        row.occ = occ;
    }
    s.nl_rows = nl_rows;
}

/// A dependent row number of the list +304: the row and its component, or the equation row of an e record.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Dependent {
    /// The component of a row of [`Subdiagram::rows`]
    Row(usize, usize),
    /// The equation row of the e record with this index of [`Subdiagram::equations`]
    Equation(usize),
}

/// The dependent row numbers of the rows from the head of the list +304, in that order: each number of 0 or more
/// that is not independent (`DCM2_row_dependence::independent`, 0x948800). O(m).
fn dependent_numbers(s: &Subdiagram, dependence: &RowDependence) -> Vec<(Dependent, usize)> {
    let mut out = Vec::new();
    let dependent = |number: i32| {
        usize::try_from(number)
            .ok()
            .filter(|&r| !dependence.base_independent(r))
    };
    for at in s.rows_from_head() {
        match at {
            RowAt::Matrix(index) => {
                for (k, &number) in s.rows[index].numbers.iter().enumerate() {
                    if let Some(number) = dependent(number) {
                        out.push((Dependent::Row(index, k), number));
                    }
                }
            }
            RowAt::Equation(index) => {
                if let Some(number) = dependent(s.nl_rows[index]) {
                    out.push((Dependent::Equation(index), number));
                }
            }
        }
    }
    out
}

/// A record of the v array (+72): a d or r record of [`Subdiagram::v`], or an e record of
/// [`Subdiagram::equations`].
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Record {
    /// The record with this index of [`Subdiagram::v`]
    V(usize),
    /// The e record with this index of [`Subdiagram::equations`]
    Equation(usize),
}

/// The records of the v array (+72) in their order: each e record comes after the d and r records of its slot
/// ([`Subdiagram::equation_slots`]). O(v + e).
fn records(s: &Subdiagram) -> Vec<Record> {
    let mut out = Vec::with_capacity(s.v.len() + s.equations.len());
    let mut next = 0;
    for i in 0..=s.v.len() {
        while s.equation_slots.get(next).is_some_and(|&at| at <= i) {
            out.push(Record::Equation(next));
            next += 1;
        }
        if i < s.v.len() {
            out.push(Record::V(i));
        }
    }
    out
}

/// `get_dependent_v_nodes(subdiagram, dependence, out, n)` (0x97d1a0): the records whose row (slot 824, then +8)
/// has a dependent number between its first and its last number. O(m).
///
/// A record with no row, or with a first or a last number below 0, or a first number more than the last, does not
/// count. An equation row has one number.
fn dependent_v_records(s: &Subdiagram, dependence: &RowDependence) -> Vec<Record> {
    let mut out = Vec::new();
    for record in records(s) {
        let (first, last) = match record {
            Record::V(i) => {
                let Some(row) = s.row_of_record(i).map(|row| &s.rows[row]) else {
                    continue;
                };
                let (Some(&first), Some(&last)) = (row.numbers.first(), row.numbers.last()) else {
                    panic!("get_dependent_v_nodes (0x97d1a0) reads the number −1 of a row with no number");
                };
                (first, last)
            }
            Record::Equation(j) => (s.nl_rows[j], s.nl_rows[j]),
        };
        if (first | last) < 0 || first > last {
            continue;
        }
        let (first, last) = (first.unsigned_abs() as usize, last.unsigned_abs() as usize);
        if (first..=last).any(|r| !dependence.base_independent(r)) {
            out.push(record);
        }
    }
    out
}

/// `get_cokernel_for_dependent_rows(globals, subdiagram, out, U0, dependence, rank, m, n)` (0x97d900): the rows of
/// the left null space for the dependent rows. `None` is the result 0. O(n · k + m · k).
///
/// 1. With m ≥ n, the base is U0. Else the first n − rank columns j of U0 have the sum of the squares of the rows m
///    to n − 1 (from 0.0, in the order of the rows). A sum more than 10ε marks the column (the padding rows of
///    J give such columns). The count of the other columns must be m − rank, else the result is `None`. The base is
///    n × (m − rank): each other column, with its rows 0 to m − 1, and zeros below.
/// 2. The result has a row for each dependent row number (from the head of the list +304) and m − rank columns:
///    the row of the base at that number.
///
/// # Panics
///
/// If U0 has fewer columns than the original reads.
fn cokernel_for_dependent_rows(
    s: &Subdiagram,
    zero: f64,
    u0: &Matrix,
    dependence: &RowDependence,
    rank: i32,
    m: i32,
    n: i32,
) -> Option<Matrix> {
    let k = usize::try_from(m - rank).expect("the rank is not more than m");
    let base = if m >= n {
        u0.clone()
    } else {
        let examined = usize::try_from(n - rank).expect("the rank is not more than n");
        assert!(
            u0.cols() >= examined,
            "get_cokernel_for_dependent_rows (0x97d900) reads a column outside the left null space"
        );
        let (m, n) = (m.unsigned_abs() as usize, n.unsigned_abs() as usize);
        let kept: Vec<usize> = (0..examined)
            .filter(|&j| {
                let mut sum = 0.0;
                for i in m..n {
                    let x = at(u0, i, j);
                    sum += x * x;
                }
                // `comisd sum, 10ε` with `jbe` (0x97da54): a NaN sum does not mark the column.
                crate::branch::jbe(sum, zero)
            })
            .collect();
        if kept.len() != k {
            return None;
        }
        let mut base = Matrix::zeros(n, k);
        for (t, &j) in kept.iter().enumerate() {
            for i in 0..m.min(n) {
                put(&mut base, i, t, at(u0, i, j));
            }
        }
        base
    };
    let rows = dependent_numbers(s, dependence);
    let mut out = Matrix::zeros(rows.len(), k);
    if k > 0 {
        assert!(
            base.cols() >= k,
            "get_cokernel_for_dependent_rows (0x97d900) reads a column outside the left null space"
        );
        for (t, &(_, number)) in rows.iter().enumerate() {
            for j in 0..k {
                put(&mut out, t, j, at(&base, number, j));
            }
        }
    }
    Some(out)
}

impl<F: Application> System<F> {
    /// `DCM2_subdiagram::start_point_singularity_analysis(trial)` (0x97ec20). The result of the original is 1. O(n + m)
    /// and the cost of [`Self::second_order_subdiagram_diagnostics`].
    ///
    /// 1. A state cache of the present state (`DCM2_subdiagram_state_cache(this, false)`), then
    ///    `restore_state_from_cache(trial, detail 1)`: the start point of the trial solve. Then
    ///    `regenerate_during_compute(true, false)` of each member with active dependees.
    /// 2. The singular count (+2608) becomes 0. If the diagnostics give a result, the count is
    ///    [`SecondOrderInfo::singular_count`]. With a count above 0, each dependent v node goes to the front of the
    ///    singular list, in the order of the records.
    /// 3. `restore_state_from_cache` of the own cache (detail 1), and the regenerate of step 1 again.
    ///
    /// # Panics
    ///
    /// For the panics of the caches and of the diagnostics.
    pub fn start_point_singularity_analysis(&mut self, s: &mut Subdiagram, trial: &StateCache) {
        let own = self.state_cache(s, false);
        self.restore_state_from_cache(trial, s, RESTORE_DETAIL_1);
        self.regenerate_dependee_members(s);
        s.singular_count = 0;
        if let Some((info, dependent)) = self.second_order_subdiagram_diagnostics(s) {
            s.singular_count = info.singular_count();
            if s.singular_count > 0 {
                for record in dependent {
                    let node = match record {
                        Record::V(i) => VRecord::V(s.v[i].node),
                        Record::Equation(i) => VRecord::E(s.equations[i]),
                    };
                    s.singular_list.insert(0, node);
                }
            }
        }
        self.restore_state_from_cache(&own, s, RESTORE_DETAIL_1);
        self.regenerate_dependee_members(s);
    }

    /// `DCM2_g_node::regenerate_during_compute(true, false)` (0x8fd980) of each member with active dependees, in the
    /// order of the records (the two loops of 0x97ec20). O(n).
    fn regenerate_dependee_members(&mut self, s: &Subdiagram) {
        let members: Vec<Id<GNode>> = s.g.iter().map(|r| r.node).collect();
        for g in members {
            if self.active_dependees(g) {
                let _ = self.regenerate_during_compute(g, true, false);
            }
        }
    }

    /// `DCM2_subdiagram::make_only_constraint_rows_active()` (0x75f5f0): m becomes 0, and each row from the head of
    /// the list +304 with slot 632 ([`Self::solve_constraints_row`]) gets the next row numbers. Each other row gets
    /// −1 (`omit_row`) and a clear byte +69. Then s (+164) becomes max(m, n). O(m).
    ///
    /// The order is the reverse of [`Subdiagram::restore_rows`], thus the numbers are different. Slot 632 of an
    /// equation row (0x6cfe90) is the rigid flag of its e node: refer to [`Self::remove_dimensions`].
    pub fn make_only_constraint_rows_active(&self, s: &mut Subdiagram) {
        let mut m = 0_i32;
        for at in s.rows_from_head() {
            let index = match at {
                RowAt::Matrix(index) => index,
                RowAt::Equation(index) => {
                    let rigid = self.e_nodes[s.equations[index]].equation.kind == EType::RIGID_LINEAR;
                    s.nl_rows[index] = if rigid { m } else { -1 };
                    m += i32::from(rigid);
                    continue;
                }
            };
            if self.solve_constraints_row(&s.rows[index]) {
                let row = &mut s.rows[index];
                row.set_row_numbers_from(m);
                m += i32::try_from(row.numbers.len()).unwrap_or(i32::MAX);
            } else {
                let row = &mut s.rows[index];
                row.omit_row(-1);
                row.occ = false;
            }
        }
        s.m = m;
        s.side = s.m.max(s.n);
    }

    /// The Jacobian of s × s and `DCM2_matrix_rank(J, dependence, null, null, false, false, 0, &kernel, &cokernel)`
    /// (0x6812f0) in `second_order_subdiagram_diagnostics`, with the journal line of the decomposition. A failure
    /// gives the values of `zero_matrix` (0x948ab0). O(s³).
    fn rank_with_null_spaces(&mut self, s: &Subdiagram) -> (i32, RowDependence, Matrix, Matrix) {
        let side = usize::try_from(s.side).expect("the side is not negative");
        let n = usize::try_from(s.n).expect("n is not negative");
        let mut j = Matrix::zeros(side, side);
        let mut limits = vec![0.0; n];
        self.subdiagram_derivatives(s, &mut j, &mut limits);
        self.maths_frustum_svd_line(&j);
        let r = self.globals.resolutions;
        let spaces = matrix_rank_with_null_spaces(&j, r.angular, r.relative, None, None);
        let values = spaces.dependence.unwrap_or_else(|| zero_matrix_values(side, side));
        (
            spaces.rank.rank,
            RowDependence::of_values(r.angular, values),
            spaces.kernel,
            spaces.cokernel,
        )
    }

    /// The rank of `Cᵀ S` (`DCM2_matrix_rank(P, null, null, null, false, false, 0, null, null)`) with its journal
    /// line. O(k³).
    fn second_order_rank(&self, c: &Matrix, s2: &Matrix) -> i32 {
        let p = transpose_product(c, s2);
        self.maths_frustum_svd_line(&p);
        let r = &self.globals.resolutions;
        matrix_rank(&p, false, 0, r.angular, r.relative, None, None).rank
    }

    /// `DCM2_subdiagram::second_order_subdiagram_diagnostics(info, out, &count)` (0x97ded0). The result is `None`
    /// for the result 0, else the info and the indices of the dependent v records (`out` and `count`). O(s³) for the
    /// decompositions, and O(d · n²) for the second derivatives of the d dependent rows.
    ///
    /// 1. A row state cache, `restore_rows`, the residuals of s rows and the strict `check_convergence`, and
    ///    [`Self::make_only_constraint_rows_active`]. Let m₁ be the new m.
    /// 2. The first pass, with m₁ > 0: J₁ and its rank r₁, the dependence D₁, the kernel N₁ and the cokernel C₁. The
    ///    dependent records of D₁ give `out`. More than 100 kernel columns give `None`, and so does m₁ − r₁ < 0. With
    ///    a = m₁ − r₁ > 0: `get_cokernel_for_dependent_rows` (0x97d900, `None` gives `None`), then
    ///    `calc_2nd_deriv_matrix_wrt_null_space_variables` (0x97d290) with N₁ and N₁ (`None` gives `None`). If the second
    ///    derivatives are zero, b = a, else b = a − rank(Cᵀ S). With m₁ ≤ 0, N₁ is an identity of n × n and a = b = 0.
    /// 3. `restore_rows`. If m is not more than m₁, the result has a, b, and two zeros.
    /// 4. The second pass with all the rows: J₂, r₂, D₂, N₂, and C₂. D₂ gives `out` again. More than 100 kernel
    ///    columns, or e = m − r₂ < 0, give `None`. c = e − a. With e = a, d = 0. Else the cokernel and the second
    ///    derivatives with N₁ and N₂ (each `None` gives `None`), f = e, less rank(Cᵀ S) if the derivatives are not
    ///    zero, and d = f − b.
    /// 5. The row cache writes back the numbers of the rows (m and s keep the values of `restore_rows`).
    ///
    /// # Panics
    ///
    /// For the panics of the steps.
    pub fn second_order_subdiagram_diagnostics(
        &mut self,
        s: &mut Subdiagram,
    ) -> Option<(SecondOrderInfo, Vec<Record>)> {
        let saved = save_rows(s);
        s.restore_rows();
        let side = usize::try_from(s.side).expect("the side is not negative");
        let mut r = vec![0.0; side];
        let _ = self.residuals(s, &mut r);
        let converged = self.check_convergence(s, &r, true);
        self.make_only_constraint_rows_active(s);
        let result = self.second_order_passes(s, converged);
        restore_saved_rows(s, saved);
        result
    }

    /// The two passes of [`Self::second_order_subdiagram_diagnostics`] after `make_only_constraint_rows_active`
    /// (the decompiled lines 150 to 543).
    fn second_order_passes(&mut self, s: &mut Subdiagram, converged: bool) -> Option<(SecondOrderInfo, Vec<Record>)> {
        let m1 = s.m;
        let n = s.n;
        let zero = self.globals.resolutions.relative;
        let mut out = Vec::new();
        let (first, first_unresolved, kernel1) = if m1 <= 0 {
            (0, 0, identity(usize::try_from(n).expect("n is not negative")))
        } else {
            let (rank, dependence, kernel, cokernel) = self.rank_with_null_spaces(s);
            out = dependent_v_records(s, &dependence);
            if kernel.cols() > KERNEL_LIMIT {
                return None;
            }
            let first = s.m - rank;
            if first < 0 {
                return None;
            }
            let unresolved = if first == 0 {
                0
            } else {
                let c = cokernel_for_dependent_rows(s, zero, &cokernel, &dependence, rank, s.m, n)?;
                let (s2, zero_derivatives) = self.second_derivatives_in_null_space(s, &dependence, &kernel, &kernel)?;
                if zero_derivatives {
                    first
                } else {
                    first - self.second_order_rank(&c, &s2)
                }
            };
            (first, unresolved, kernel)
        };
        s.restore_rows();
        let mut info = SecondOrderInfo {
            converged,
            first,
            first_unresolved,
            second: 0,
            second_unresolved: 0,
        };
        if s.m <= m1 {
            return Some((info, out));
        }
        let (rank, dependence, kernel, cokernel) = self.rank_with_null_spaces(s);
        out = dependent_v_records(s, &dependence);
        if kernel.cols() > KERNEL_LIMIT {
            return None;
        }
        let all = s.m - rank;
        if all < 0 {
            return None;
        }
        info.second = all - first;
        if all != first {
            let c = cokernel_for_dependent_rows(s, zero, &cokernel, &dependence, rank, s.m, n)?;
            let (s2, zero_derivatives) = self.second_derivatives_in_null_space(s, &dependence, &kernel1, &kernel)?;
            let mut resolved = all;
            if !zero_derivatives {
                resolved -= self.second_order_rank(&c, &s2);
            }
            info.second_unresolved = resolved - first_unresolved;
        }
        Some((info, out))
    }

    /// `calc_2nd_deriv_matrix_wrt_null_space_variables(subdiagram, out, dependence, N₁, N₂, n, &zero)` (0x97d290).
    /// The result is `None` for the result 0, else the matrix S and the flag `zero`. O(d · (n² + k₁ k₂ v²)) for d
    /// dependent rows with v variables.
    ///
    /// S has a row for each dependent row number (from the head of the list +304) and k₂ · k₁ columns, with k the
    /// columns of N. `zero` starts as `true`. For each dependent number of a row, slot 288 writes the second
    /// derivatives H (n × n, zero first) of the component of the number, and its failure flag gives `None`. Slot 296
    /// gives the variables of the row. A row with variables clears `zero`, and for each i < k₁ and j < k₂ the column
    /// i · k₂ + j gets Σ_p (Σ_q H(p, q) N₂(q, j)) N₁(p, i), with p and q the variables in their order and the sums
    /// from 0.0.
    ///
    /// # Panics
    ///
    /// For the panics of the second derivatives.
    fn second_derivatives_in_null_space(
        &mut self,
        s: &Subdiagram,
        dependence: &RowDependence,
        kernel1: &Matrix,
        kernel2: &Matrix,
    ) -> Option<(Matrix, bool)> {
        let n = usize::try_from(s.n).expect("n is not negative");
        let rows = dependent_numbers(s, dependence);
        let (k1, k2) = (kernel1.cols(), kernel2.cols());
        let mut out = Matrix::zeros(rows.len(), k2 * k1);
        let mut zero = true;
        for (t, &(dependent, _)) in rows.iter().enumerate() {
            let mut h = Matrix::zeros(n, n);
            let variables = match dependent {
                Dependent::Row(index, component) => {
                    let row = &s.rows[index];
                    if self.write_2nd_derivatives(s, row, component, &mut h) {
                        return None;
                    }
                    self.non_zero_2nd_derivative_entries(s, row, n)
                }
                Dependent::Equation(index) => {
                    // Slots 288 and 296 of a `DCM2_equation_row` (0x703930 and 0x703940) write nothing and give no
                    // variable. The slots of a `DCM2_nl_equation_row` (0x703a90 and 0x704040) set no failure.
                    let e = s.equations[index];
                    if self.e_nodes[e].equation.kind != EType::NON_LINEAR {
                        continue;
                    }
                    self.nl_write_2nd_derivatives(s, e, &mut h);
                    self.nl_non_zero_2nd_derivative_entries(s, e, n)
                }
            };
            if variables.is_empty() {
                continue;
            }
            zero = false;
            for i in 0..k1 {
                for j in 0..k2 {
                    let mut outer = 0.0;
                    for &p in &variables {
                        let mut inner = 0.0;
                        for &q in &variables {
                            inner += at(&h, p, q) * at(kernel2, q, j);
                        }
                        outer += inner * at(kernel1, p, i);
                    }
                    put(&mut out, t, i * k2 + j, outer);
                }
            }
        }
        Some((out, zero))
    }

    /// Slot 288 of a row, `write_2nd_derivatives(H, limits, component, &fail)`: the second derivatives of the row in
    /// H. The result is the failure flag. O(1) for the slice.
    ///
    /// - A dimension row: [`Self::dimension_write_2nd_derivatives`] (0x704f80).
    /// - A `DCM2_pp_on_l_row`: [`Self::pp_on_l_write_2nd_derivatives`] (0x706b90).
    /// - A radius row: the empty base function (0x703930).
    /// - A singular tangent row (0x706630) or a star row (0x705a60, 0x705490): the six blocks of
    ///   [`Self::second_row_blocks`] for the component, which set no failure.
    /// - A parametric row: [`Self::parametric_write_2nd_derivatives`] (0x706f30), which sets no failure.
    /// - An equal derivative row: 0x704cb0, which writes no entry and sets the failure.
    /// - A parameter row: 0x703930, which writes no entry and sets no failure.
    ///
    /// The step limits of the original are a local vector of the caller, which reads no limit. Thus the port does
    /// not keep them.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::second_row_blocks`] and [`Self::parametric_write_2nd_derivatives`].
    fn write_2nd_derivatives(&self, s: &Subdiagram, row: &MatrixRow, component: usize, h: &mut Matrix) -> bool {
        if row.parametric.is_some() {
            let mut limits = vec![0.0; h.cols()];
            self.parametric_write_2nd_derivatives(s, row, component, h, &mut limits);
            return false;
        }
        // Slot 288 of an equal derivative row and of a loop row (0x704cb0) writes no entry and sets the failure.
        if row.equal_derivative.is_some() || row.loop_row.is_some() || row.curve_length.is_some() {
            return true;
        }
        // Slot 288 of a parameter row and of a scale row (0x703930) is empty: no entry and no failure.
        if row.parameter.is_some() || row.scale.is_some() {
            return false;
        }
        if let Some((g, blocks)) = self.second_row_blocks(s, row, component) {
            let mut limits = vec![0.0; h.cols()];
            self.write_second_row_blocks(s, g, &blocks, h, &mut limits);
            return false;
        }
        match (row.d, &row.pp_on_l) {
            (VNode::R(_), _) => false,
            (VNode::D(d), Some(pp)) => self.pp_on_l_write_2nd_derivatives(s, d, pp, h),
            (VNode::D(d), None) => self.dimension_write_2nd_derivatives(s, d, component, h),
        }
    }

    /// Slot 296 of a row, `non_zero_2nd_derivative_entries(v)`: the free columns of the ends of the row, in the order
    /// of the columns. A radius row has the base function (0x703940), which gives no column. O(n).
    ///
    /// A dimension row (0x703a20) adds the two ends of the d node, and a `DCM2_pp_on_l_row` (0x704410) its two points
    /// and its line, with `more_non_zero_2nd_derivatives` (0x703950): each component with the fixed type 0 and a
    /// column of 0 or more. A singular tangent row (0x7043b0) and a star row (0x704280, 0x7041e0) add their three
    /// geometries ([`Self::second_row_geometries`]). A parametric row (0x704460) adds its two ends and the columns of
    /// its free help parameters.
    fn non_zero_2nd_derivative_entries(&self, s: &Subdiagram, row: &MatrixRow, n: usize) -> Vec<usize> {
        // Slot 296 of an equal derivative row, of a parameter row, and of a scale row is the base function (0x703940).
        if row.equal_derivative.is_some()
            || row.parameter.is_some()
            || row.scale.is_some()
            || row.loop_row.is_some()
            || row.curve_length.is_some()
        {
            return Vec::new();
        }
        let ends: Vec<Id<GNode>> = match (row.d, &row.pp_on_l, self.second_row_geometries(row)) {
            (_, _, Some(g)) => g.to_vec(),
            (VNode::R(_), _, None) => Vec::new(),
            (VNode::D(_), Some(pp), None) => vec![pp.p1, pp.p2, pp.line],
            (VNode::D(d), None, None) => self.d_ends(d).to_vec(),
        };
        let mut marks = vec![false; n];
        // `DCM2_parametric_row::non_zero_2nd_derivative_entries` (0x704460) also adds the column of each help
        // parameter that is not fixed (status 1) and not locked.
        if let Some(p) = row.parametric.as_deref() {
            for q in &p.parameters {
                let free = q.numeric.fixed != super::parametric_row::PARAMETER_FIXED && !q.numeric.locked;
                if let Ok(column) = usize::try_from(q.numeric.column)
                    && free
                {
                    marks[column] = true;
                }
            }
        }
        for g in ends {
            let Some(r) = Self::numeric_record(s, g) else {
                continue;
            };
            // `more_non_zero_2nd_derivatives` (0x703950) reads the record of `use_numericg`: for a member of a
            // numerical set, the record of the set, with the freedoms and the columns of the set.
            let r = self.numerical_set_record(s, r).unwrap_or(r);
            for c in 0..self.subdiagram_n_freedoms(s, r.node) {
                if r.fixed.get(c).copied() != Some(0) {
                    continue;
                }
                if let Ok(column) = usize::try_from(r.columns[c]) {
                    marks[column] = true;
                }
            }
        }
        (0..n).filter(|&i| marks[i]).collect()
    }

    /// `DCM2_dimension_row::write_2nd_derivatives(H, limits, component, &fail)` (0x704f80). The result is the
    /// failure flag. O(1).
    ///
    /// 1. The data of the type 7 (a TANGENT) with the bit 0x40 sets the flag, and the steps continue.
    /// 2. Three blocks of 7 × 7: B₁₁, B₂₂, and B₁₂. The row is not the minimum row (`min_row`, 0x6f2ef0): the port
    ///    keeps the minimum rows in [`Subdiagram::min_rows`]. An internal equal dimension of two concentric circles
    ///    (the types 2 and 12) has no second derivatives. Else [`Self::dm_2nd_derivatives`] with the circle root
    ///    `circle_root(1)`.
    /// 3. With an end in a numerical set (`in_numerical_set`, [`Self::numerical_set_record`]): `dm_derivatives`
    ///    ([`Self::set_member_first_derivatives`]) writes the first derivatives of the two ends of `component`. Then
    ///    `convert_to_set_2nd_derivatives` (0x704ce0) of g₁ with B₁₁ and of g₂ with B₂₂, and
    ///    `convert_to_set_2nd_x_derivatives` (0x704ea0) with B₁₂ (refer to the module `set_second_derivatives`). An end
    ///    that is not in a numerical set keeps its block and its record.
    /// 4. `write_2nd_derivative_terms` (0x703550, [`Self::write_2nd_derivative_terms`]) for (g₁, g₁, B₁₁), (g₂, g₂,
    ///    B₂₂), and (g₁, g₂, B₁₂), with the records after the conversion. The entries go to the two triangles of H
    ///    only for two different numeric geometries: two members of one set have the same record of the set.
    ///
    /// # Panics
    ///
    /// For an end in a numerical set of two concentric circles of an internal equal dimension (the first derivatives
    /// are the values of an earlier row), and for the panics of the conversions.
    fn dimension_write_2nd_derivatives(&self, s: &Subdiagram, d: Id<DNode>, component: usize, h: &mut Matrix) -> bool {
        let node = &self.d_nodes[d];
        let mut fail = node.data.flags & ALIGNED != 0 && node.data.kind == ConstraintKind::TANGENT;
        let [g1, g2] = self.d_ends(d);
        let r1 = Self::numeric_record(s, g1).expect("each end of a row has a record");
        let r2 = Self::numeric_record(s, g2).expect("each end of a row has a record");
        let sets = [r1, r2].map(|r| self.numerical_set_record(s, r));
        let mut blocks = [(); 3].map(|()| Matrix::zeros(DIMENSION_BLOCK, DIMENSION_BLOCK));
        let circle = |g: Id<GNode>| matches!(self.geometry(g).kind.0, 2 | 12);
        let concentric_circles =
            self.an_internal_equal_dimension(d) && circle(g1) && circle(g2) && self.concentric_classes(g1, g2);
        if !concentric_circles {
            fail |= self.dm_2nd_derivatives([r1, r2], &node.data, node.circle_roots[1], &mut blocks);
        }
        let mut records = [r1, r2];
        if sets.iter().any(Option::is_some) {
            assert!(
                !concentric_circles,
                "convert_to_set_2nd_derivatives (0x704ce0) after the concentric circles of an internal equal dimension \
                 reads the first derivatives of an earlier row: task N.3"
            );
            let first = self.set_member_first_derivatives(s, d, component, [r1, r2]);
            for k in 0..2 {
                if let Some(set) = sets[k] {
                    let (block, set_fail) =
                        self.convert_to_set_2nd_derivatives([r1, r2][k], set, &blocks[k], &first[k]);
                    blocks[k] = block;
                    fail |= set_fail;
                    records[k] = set;
                }
            }
            let (block, set_fail) = self.convert_to_set_2nd_x_derivatives([r1, r2], sets, &blocks[2]);
            blocks[2] = block;
            fail |= set_fail;
        }
        let [b11, b22, b12] = &blocks;
        let [ra, rb] = records;
        let (la, lb) = (self.record_step_limits(ra), self.record_step_limits(rb));
        let mut limits = vec![0.0; h.cols()];
        self.write_2nd_derivative_terms((ra, &la), (ra, &la), true, b11, h, &mut limits);
        self.write_2nd_derivative_terms((rb, &lb), (rb, &lb), true, b22, h, &mut limits);
        let same = ra.node == rb.node;
        self.write_2nd_derivative_terms((ra, &la), (rb, &lb), same, b12, h, &mut limits);
        fail
    }

    /// `dm_derivatives(ng1, ng2, data, circle_root(1), component, shared, concentric, equal)` (0x3f48e0) in
    /// `DCM2_dimension_row::write_2nd_derivatives` (0x704f80) for an end in a numerical set: the first derivatives
    /// of the two ends (+88 of their numeric geometries), with the data of slot 170 of the d node, `shared` of
    /// `shared_line_angle_freedoms` (0xaba6c0), `concentric` of `DCM2_g_node::concentric`, and `equal` of
    /// `an_internal_equal_distance`, as in [`Self::write_derivative`]. The reads of a part child go into the read log.
    /// O(1).
    fn set_member_first_derivatives(
        &self,
        s: &Subdiagram,
        d: Id<DNode>,
        component: usize,
        r: [&NumericG; 2],
    ) -> [crate::measure::derivative::GeometryDerivatives; 2] {
        use crate::measure::derivative::{DerivativeContext, DerivativeRow, dm_derivatives_with_curve};
        let node = &self.d_nodes[d];
        let data = &self.d_nodes[self.dimension_data_owner(d)].data;
        let ends = r.map(|x| x.node);
        let shared = self.shared_line_angle_freedoms(s, d);
        let row = DerivativeRow {
            kind: data.kind,
            data_root: data.roots[1],
            circle_root: CircleRoot(node.circle_roots[1]),
            component: i32::try_from(component).unwrap_or(i32::MAX),
            shared_line_angle_freedoms: shared,
            concentric: self.concentric_classes(ends[0], ends[1]),
            internal_equal_distance: self.an_internal_equal_distance(d),
        };
        let res = &self.globals.resolutions;
        let ctx = DerivativeContext {
            linear: res.linear,
            angular: res.angular,
            zero: res.relative,
            angle_scale: s.scales.scales[0],
            g2_byte_104: false,
        };
        self.dm_derivatives_reads(data.kind, ends, shared, ctx.g2_byte_104);
        let (ng1, ng2) = (self.numeric_geometry(r[0]), self.numeric_geometry(r[1]));
        dm_derivatives_with_curve(&ng1, &ng2, &row, &ctx, None, |first| self.curve_end(d, r, first))
    }

    /// `DCM2_derivatives::dm_2nd_derivatives(ng1, ng2, data, root, component, B₁₁, B₂₂, B₁₂, &fail)` (0x3c21e0). The
    /// result is the failure flag. O(1).
    ///
    /// With t₁ and t₂ the types of the two ends, T the type of the data (+8), s₃ the third sign of the root (1 for a
    /// minimum-distance root), and 10ε the manager globals +104:
    ///
    /// 1. t₁ above 17 fails. t₁ of the mask 0x20078 (3, 4, 5, 6, 17) gives zero blocks.
    /// 2. t₁ a point or a circle (0, 2, 12):
    ///    - t₂ a point or a circle: if not (t₁ = t₂ and T = 6), and T is 0, 6, or 7: u = p₁ − p₂ (slot 169), q = u·u,
    ///      r = √q. If 10ε ≤ r: with the bit 0x40 of the data, a = 1 and b = −1, else a = s₃ and b = −s₃. Then
    ///      B₁₁(0, 0) = (1 − uₓuₓ/q)·a/r, B₁₁(0, 1) = B₁₁(1, 0) = b·u_y·uₓ/q/r, B₁₁(1, 1) = (1 − u_y u_y/q)·a/r,
    ///      B₂₂ = B₁₁, and B₁₂ = −B₁₁.
    ///    - t₂ a line: if T is 0, 6, or 7, with the direction d of the line (slot 52), its normal n = (d_y, −dₓ), its
    ///      reference point c (+8), and its angle scale L (+40): the column 1 of B₁₂ gets e·d, then B₁₂ /= L, and
    ///      B₂₂(1, 1) = (f·(p₁ − c))·n / (L·L). With the bit 0x40: e = −1 and f = 1, or e = 1 and f = −1 with the bit
    ///      0x10. Else f = −s₃, and e = s₃, or e = −s₃ and f = s₃ for the data root 2.
    ///    - t₂ an ellipse: T other than 2 fails. Each other t₂ fails.
    /// 3. t₁ a line and t₂ a point or a circle: if T is 0, 6, or 7, with the line values of g₁: B₁₁(1, 1) =
    ///    (f·(p₂ − c))·n / (L·L), B₁₂(1, 0) = dₓ·e and B₁₂(1, 1) = e·d_y, then B₁₂ /= L. With the bit 0x40: f = −1 and
    ///    e = 1 without the bit 0x10, else f = 1 and e = −1. Else f = −s₃ and e = s₃, or f = s₃ and e = −s₃ for the
    ///    data root 2. A line and each other t₂ give zero blocks.
    /// 4. Each other t₁ fails.
    ///
    /// The function also zeroes the first derivatives of the two numeric geometries (`zero_derivatives`). The port
    /// keeps no first derivatives in the records.
    fn dm_2nd_derivatives(&self, r: [&NumericG; 2], data: &DimensionData, root: i32, b: &mut [Matrix; 3]) -> bool {
        let t1 = u64::try_from(self.geometry(r[0].node).kind.0).unwrap_or(u64::MAX);
        let t2 = u64::try_from(self.geometry(r[1].node).kind.0).unwrap_or(u64::MAX);
        let kind = data.kind.0;
        let root = CircleRoot(root);
        let s3 = if root.is_minimum_distance() { 1 } else { root.signs()[2] };
        let data_root = data.roots[1];
        let aligned = data.flags & ALIGNED != 0;
        let side = data.flags & SIDE != 0;
        let valued = matches!(kind, 0 | 6 | 7);
        if t1 > 17 {
            return true;
        }
        if (1 << t1) & NO_SECOND_DERIVATIVES != 0 {
            return false;
        }
        let point_or_circle = |t: u64| t <= 12 && (1 << t) & POINT_OR_CIRCLE != 0;
        if point_or_circle(t1) {
            match t2 {
                0 | 2 | 12 => {
                    if (t1 != t2 || kind != 6) && kind != 2 && valued {
                        self.point_point_2nd(r, aligned, s3, b);
                    }
                    false
                }
                1 => {
                    if valued {
                        let (e, f) = if aligned {
                            if side { (-1.0, 1.0) } else { (1.0, -1.0) }
                        } else if data_root == 2 {
                            (f64::from(-s3), f64::from(s3))
                        } else {
                            (f64::from(s3), f64::from(-s3))
                        };
                        self.point_line_2nd(r[0], r[1], e, f, false, b);
                    }
                    false
                }
                3 => kind != 2,
                _ => true,
            }
        } else if t1 == 1 {
            if point_or_circle(t2) && valued {
                let (e, f) = if aligned {
                    if side { (-1.0, 1.0) } else { (1.0, -1.0) }
                } else if data_root == 2 {
                    (f64::from(-s3), f64::from(s3))
                } else {
                    (f64::from(s3), f64::from(-s3))
                };
                self.point_line_2nd(r[1], r[0], e, f, true, b);
            }
            false
        } else {
            true
        }
    }

    /// The point-point (or circle centre) case of [`Self::dm_2nd_derivatives`] (the decompiled lines 98 to 143).
    /// O(1).
    fn point_point_2nd(&self, r: [&NumericG; 2], aligned: bool, s3: i32, b: &mut [Matrix; 3]) {
        let [p1, p2] = r.map(|x| self.numeric_centre(x));
        let u = p1 - p2;
        let q = u.dot(u);
        let length = d3u::maths::sqrt(q);
        // `comisd 10ε, r` with `ja` (0x3c2597): a NaN length takes the path of the blocks.
        if self.globals.resolutions.relative > length {
            return;
        }
        let (a, c) = if aligned {
            (1.0, -1.0)
        } else {
            (f64::from(s3), f64::from(-s3))
        };
        let h00 = (1.0 - u.x * u.x / q) * a / length;
        let h01 = c * u.y * u.x / q / length;
        let h11 = (1.0 - u.y * u.y / q) * a / length;
        let [b11, b22, b12] = b;
        for (m, sign) in [(b11, 1.0), (b12, -1.0), (b22, 1.0)] {
            let (x00, x01, x11) = if sign < 0.0 {
                (-h00, -h01, -h11)
            } else {
                (h00, h01, h11)
            };
            put(m, 0, 0, x00);
            put(m, 0, 1, x01);
            put(m, 1, 1, x11);
            put(m, 1, 0, x01);
        }
    }

    /// The point-line cases of [`Self::dm_2nd_derivatives`] (the decompiled lines 147 to 191, and 214 to 249). `p` is
    /// the record of the point or the circle, `l` the record of the line. `line_first` selects the case of a line as
    /// the first end: then the line blocks are B₁₁ and the rows of B₁₂. O(1).
    fn point_line_2nd(&self, p: &NumericG, l: &NumericG, e: f64, f: f64, line_first: bool, b: &mut [Matrix; 3]) {
        let point = self.numeric_centre(p);
        // Slot 169 of the point, then slot 52 of the line (the decompiled lines 149 and 152, or 216 and 219): a
        // callback for a part child. Measured with `gdb` in the CAD model of the seed 10921 (return address 0x3c275f).
        self.record_line_reads(l.node, &[crate::system::no_cache::LineRead::Direction]);
        let ng = self.numeric_geometry(l);
        let GeometryValue::Line { direction, .. } = ng.value else {
            panic!("the second end of dm_2nd_derivatives (0x3c21e0) is a line");
        };
        let normal = d3u::geom::Vec2::new(direction.y, -direction.x);
        let scale = ng.angle_scale;
        let curvature = ((point - ng.reference) * f).dot(normal) / (scale * scale);
        let [b11, b22, b12] = b;
        if line_first {
            put(b11, 1, 1, curvature);
            put(b12, 1, 0, direction.x * e);
            put(b12, 1, 1, e * direction.y);
        } else {
            put(b12, 0, 1, e * direction.x);
            put(b12, 1, 1, e * direction.y);
            put(b22, 1, 1, curvature);
        }
        divide(b12, scale);
    }

    /// The position of a point or the centre of a circle (slot 169, `value(true)`) of a record. O(1).
    ///
    /// # Panics
    ///
    /// For a record of a different type.
    fn numeric_centre(&self, r: &NumericG) -> d3u::geom::Vec2 {
        match self.numeric_geometry(r).value {
            GeometryValue::Point { position } => position,
            GeometryValue::Circle { centre, .. } => centre,
            _ => panic!("value(true) of dm_2nd_derivatives (0x3c21e0) reads a point or a circle"),
        }
    }

    /// `DCM2_pp_on_l_row::write_2nd_derivatives(H, limits, component, &fail)` (0x706b90) with
    /// `dm_ppd_on_l_2nd_derivatives` (0x3c5870). The result is the failure flag, which the function does not set.
    /// O(1).
    ///
    /// With p₁ and p₂ the two points (slot 169), d the direction of the line (slot 52), n = (d_y, −dₓ), and L the
    /// angle scale of the line (+40): a = −1 and b = 1 for the data root 1, else a = 1 and b = −1. The bit 0 of the
    /// byte +122 swaps a and b. Then B₁ (p₁, line) gets B₁(0, 1) = nₓ·a and B₁(1, 1) = a·n_y, and B₂ (p₂, line) the
    /// same with b. B₁ /= L and B₂ /= L. B₃ (line, line) gets B₃(1, 1) = (a·(p₁ − p₂))·d / (L·L). Last,
    /// [`Self::write_2nd_derivative_block`] of (p₁, line, B₁), (p₂, line, B₂), and (line, line, B₃).
    ///
    /// # Panics
    ///
    /// For an end in a numerical set (a record of the types 7 to 10).
    fn pp_on_l_write_2nd_derivatives(&self, s: &Subdiagram, d: Id<DNode>, pp: &PpOnL, h: &mut Matrix) -> bool {
        let records = [pp.p1, pp.p2, pp.line]
            .map(|g| Self::numeric_record(s, g).expect("each geometry of a pp_on_l row has a record"));
        for r in records {
            assert!(
                !(7..=10).contains(&self.geometry(r.node).kind.0),
                "convert_to_set_2nd_derivatives (0x704ce0) of a pp_on_l row in a numerical set is not in the slice"
            );
        }
        let data = &self.d_nodes[d].data;
        let p1 = self.numeric_centre(records[0]);
        let p2 = self.numeric_centre(records[1]);
        // `dm_ppd_on_l_2nd_derivatives` (0x3c5870, the decompiled lines 31 thru 33) reads slot 169 of the two points,
        // then slot 52 of the line: a callback for a part child.
        self.record_line_reads(pp.line, &[crate::system::no_cache::LineRead::Direction]);
        let ng = self.numeric_geometry(records[2]);
        let GeometryValue::Line { direction, .. } = ng.value else {
            panic!("the line of a pp_on_l row is a line");
        };
        let normal = d3u::geom::Vec2::new(direction.y, -direction.x);
        let (mut a, mut b) = if data.roots[1] == 1 { (-1.0, 1.0) } else { (1.0, -1.0) };
        if data.flags & flags::NEGATE_POINT_DISTANCE != 0 {
            core::mem::swap(&mut a, &mut b);
        }
        let mut blocks = [(); 3].map(|()| Matrix::zeros(PP_ON_L_BLOCK, PP_ON_L_BLOCK));
        let scale = ng.angle_scale;
        {
            let [b1, b2, b3] = &mut blocks;
            put(b1, 0, 1, normal.x * a);
            put(b1, 1, 1, a * normal.y);
            put(b2, 0, 1, normal.x * b);
            put(b2, 1, 1, b * normal.y);
            divide(b1, scale);
            divide(b2, scale);
            put(b3, 1, 1, ((p1 - p2) * a).dot(direction) / (scale * scale));
        }
        let [b1, b2, b3] = &blocks;
        self.write_2nd_derivative_block(s, h, [pp.p1, pp.line], b1);
        self.write_2nd_derivative_block(s, h, [pp.p2, pp.line], b2);
        self.write_2nd_derivative_block(s, h, [pp.line, pp.line], b3);
        false
    }

    /// `DCM2_matrix_row::write_2nd_derivative_terms(H, limits, g_a, g_b, ng_a, ng_b, B)` (0x703550) of the block
    /// `block` for the ends `g`: refer to the port in `numeric/minimise.rs`. The function writes the entries of H, it
    /// does not add them. O(k²) in the freedoms.
    ///
    /// The step limits go only into the local vector of `calc_2nd_deriv_matrix_wrt_null_space_variables`, which
    /// reads no limit. Thus the port gives the limits of `zero_derivatives` and drops the vector.
    fn write_2nd_derivative_block(&self, s: &Subdiagram, h: &mut Matrix, g: [Id<GNode>; 2], block: &Matrix) {
        let (Some(ra), Some(rb)) = (Self::numeric_record(s, g[0]), Self::numeric_record(s, g[1])) else {
            return;
        };
        let (la, lb) = (self.record_step_limits(ra), self.record_step_limits(rb));
        let mut limits = vec![0.0; h.cols()];
        self.write_2nd_derivative_terms((ra, &la), (rb, &lb), g[0] == g[1], block, h, &mut limits);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::numeric::params::SubResolvabilityParameters;
    use crate::numeric::subdiagram::tests::free_angle_lines;

    /// The count adds the two dependent counts and subtracts the two unresolved counts.
    #[test]
    fn the_singular_count_is_the_resolved_dependences() {
        let info = SecondOrderInfo {
            converged: true,
            first: 2,
            first_unresolved: 1,
            second: 3,
            second_unresolved: 1,
        };
        assert_eq!(info.singular_count(), 3);
        assert_eq!(SecondOrderInfo::default().singular_count(), 0);
    }

    /// `Cᵀ S` has a row for each column of C and a column for each column of S.
    #[test]
    fn the_product_transposes_the_cokernel() {
        let c = Matrix::from_row_major(2, 1, &[1.0, 2.0]);
        let s = Matrix::from_row_major(2, 2, &[3.0, 4.0, 5.0, 6.0]);
        let p = transpose_product(&c, &s);
        assert_eq!((p.rows(), p.cols()), (1, 2));
        assert_eq!(p.to_row_major(), vec![13.0, 16.0]);
    }

    /// An e record comes after the d and r records of its slot.
    #[test]
    fn the_e_records_go_into_the_v_array_at_their_slots() {
        let (_, [_, l2, ..], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        assert!(records(&sub).is_empty());
        sub.equation_slots = vec![0, 0];
        assert_eq!(records(&sub), vec![Record::Equation(0), Record::Equation(1)]);
    }

    /// The well-defined free angle lines with the parameter byte 3: the diagnostics of the start point find no
    /// dependence, thus the count is 0, the state stays 1, and the rows get back their numbers.
    #[test]
    fn a_well_defined_subdiagram_has_no_singular_dependence() {
        let (mut s, [_, l2, ..], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        let mut params = SubResolvabilityParameters::global(true, false, false);
        params.0[3] = true;
        assert_eq!(s.subdiagram_resolvable(&mut sub, &mut params, true, None), 1);
        assert_eq!((sub.singular_count, sub.singular_list.len()), (0, 0));
        let numbers: Vec<Vec<i32>> = sub.rows.iter().map(|r| r.numbers.clone()).collect();
        let (info, dependent) = s
            .second_order_subdiagram_diagnostics(&mut sub)
            .expect("the diagnostics of a regular Jacobian give a result");
        assert_eq!(
            (info.first, info.first_unresolved, info.second, info.second_unresolved),
            (0, 0, 0, 0)
        );
        assert!(dependent.is_empty());
        let after: Vec<Vec<i32>> = sub.rows.iter().map(|r| r.numbers.clone()).collect();
        assert_eq!(after, numbers);
        let p = sub.partition.unwrap_or(s.main);
        s.update_degree_of_singularity(p);
        assert_eq!(s.partitions[p].singularity_degree, 0);
    }
}
