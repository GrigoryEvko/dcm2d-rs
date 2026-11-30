//! The fast spline solver of an interpolating spline: `DCM2_fast_spline_solver` (0x148 bytes, constructor 0x9aba70)
//! and its rows (`DCM2_fast_spline_solver_row`, 0x48 bytes, constructor 0x9abde0).
//!
//! `create_fast_spline_solver` (0x98f360) makes the solver at the end of `process_spline` (0x9a07a0) if
//! `spline_attributes_ok` (0x9abd00) gives `true`, and keeps it at the node data +384 only if `initialise`
//! (0x9abfb0) gives `true`. `initialise` puts the conditions into groups of equal parameters, in the sequence of the
//! list (`ic_node(i, false)`, the array +352), and makes one row for each group. The solver is correct only if the
//! rows have one condition for each control point.
//!
//! `gdb` measured each `process_spline` of the `InterpolationCurve` of `x2_comsol_spline` (eight calls): four `G_COI`
//! conditions at four different parameters give the four rows (0, 0, 0), (1, 1, 1), (2, 2, 2), and (3, 3, 3) (the
//! first index, the last index, and the offset). Interpretation from the counts of the rows (4 for 4 control
//! points): `initialise` gives `true`, and the solver stays.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_matrix::banded::NonCyclicBanded;

use super::nodes::GNode;
use super::spline_interp::InterpCondition;
use crate::branch::jbe;
use crate::model::arena::Id;
use crate::model::spline::Side;
use crate::system::System;
use crate::system::prepare::maxsd;

/// One row of the solver: the conditions `first` thru `last` of one parameter.
#[derive(Clone, PartialEq, Eq, Debug)]
pub struct FastSplineRow {
    /// The index of the first condition (+16)
    pub first: usize,
    /// The index of the last condition (+20)
    pub last: usize,
    /// The highest derivative of the conditions (+24): 0, 1 for `DERIV1`, `DERIV1_DIR`, and `DERIV1_LEN`, 2 for
    /// `DERIV2`
    pub derivative: i32,
    /// The order of the spline (+28): slot 140 (`order(false)`) of the spline
    pub order: usize,
    /// The sum of the counts of the rows before this row (+32)
    pub offset: usize,
    /// The number of conditions that are not `DERIV1_LEN` (+36)
    pub count: usize,
    /// The index of the `DERIV1_LEN` condition (+40), else `None` (−1)
    pub length_condition: Option<usize>,
    /// The derivative of each condition of the row (the array +56)
    pub derivatives: Vec<i32>,
}

impl FastSplineRow {
    /// `DCM2_fast_spline_solver_row(data, first, last, offset)` (0x9abde0). O(k) in the k conditions of the row.
    ///
    /// The types `COI` and `G_COI` give the derivative 0, `DERIV1` and `DERIV1_DIR` the derivative 1, and `DERIV2`
    /// the derivative 2. Each of them adds 1 to the count. `DERIV1_LEN` gives the derivative 1, and its index goes to
    /// +40. The array +64 of `order × (derivative + 1)` doubles has no value before the solve.
    ///
    /// # Panics
    ///
    /// For a `CURVATURE` condition: the original writes no derivative for it, and its entry of the array +56 is memory
    /// with no value (task B.3).
    fn new(conditions: &[InterpCondition], first: usize, last: usize, order: usize, offset: usize) -> Self {
        let mut row = Self {
            first,
            last,
            derivative: 0,
            order,
            offset,
            count: 0,
            length_condition: None,
            derivatives: Vec::with_capacity(last + 1 - first),
        };
        for (i, c) in conditions.iter().enumerate().take(last + 1).skip(first) {
            let derivative = match c.kind {
                0 | 1 => 0,
                2 | 5 | 6 => 1,
                3 => 2,
                kind => panic!(
                    "the condition of the type {kind} of DCM2_fast_spline_solver_row (0x9abde0) comes with task B.3"
                ),
            };
            row.derivative = row.derivative.max(derivative);
            if c.kind == 6 {
                row.length_condition = Some(i);
            } else {
                row.count += 1;
            }
            row.derivatives.push(derivative);
        }
        row
    }
}

/// The rows of a `DCM2_fast_spline_solver` after `initialise` (the array +312 with its count +304).
#[derive(Clone, PartialEq, Eq, Debug)]
pub struct FastSplineSolver {
    /// The rows, one for each group of conditions at one parameter, in the sequence of the conditions
    pub rows: Vec<FastSplineRow>,
    /// The band of the matrix (+320 and +324, −1 from the constructor): the largest numbers of subdiagonals and of
    /// superdiagonals of the solves
    pub band: (i32, i32),
    /// The number of rows of the banded matrix (+8): the control points (node data +328) at the last change of the
    /// band, or 0 before the first solve
    pub matrix_rows: usize,
}

impl FastSplineSolver {
    /// `DCM2_fast_spline_solver::initialise()` (0x9abfb0) on the conditions in the sequence of the list (the array
    /// +352) of a spline of the order `order` with `n` control points. Return the solver, or `None` if the counts of
    /// the rows are not `n` (the result `false`, and `create_fast_spline_solver` deletes the solver). O(m) in the m
    /// conditions.
    ///
    /// A condition goes into the group of the last condition that started a group if its parameter t is not more
    /// than that parameter plus `maxsd(tol, |t| tol)`, with `tol` the relative resolution (manager globals +104).
    /// The compare is `comisd` with `jbe`, thus a NaN parameter goes into the group. Each other condition closes
    /// the group and starts a new one. The last group gives the last row.
    ///
    /// # Panics
    ///
    /// For no condition: the original reads the type of a null condition. Also for the stops of the rows.
    #[must_use]
    pub fn initialise(conditions: &[InterpCondition], order: usize, n: usize, tol: f64) -> Option<Self> {
        let last = conditions.len().checked_sub(1).expect(
            "DCM2_fast_spline_solver::initialise (0x9abfb0) reads the condition 0 of a spline with no condition",
        );
        let mut rows = Vec::new();
        let mut start = 0;
        let mut end = 0;
        let mut offset = 0;
        let mut previous = conditions[0].parameter;
        for (i, c) in conditions.iter().enumerate() {
            let t = c.parameter;
            if !jbe(t, maxsd(tol, t.abs() * tol) + previous) {
                let row = FastSplineRow::new(conditions, start, end, order, offset);
                offset += row.count;
                rows.push(row);
                start = i;
                previous = t;
            }
            end = i;
        }
        let row = FastSplineRow::new(conditions, start, last, order, offset);
        let total = offset + row.count;
        rows.push(row);
        (total == n).then_some(Self {
            rows,
            band: (-1, -1),
            matrix_rows: 0,
        })
    }
}

/// The result of a fast solve with a residual of more than the linear resolution (`DCM2_fast_spline_solver::solve`).
pub const FAST_NOT_SOLVED: u32 = 4;

impl<F: Application> System<F> {
    /// `DCM2_fast_spline_solver::solve()` (0x9ac5f0) of the fast solver of the spline `g`: one Newton step of the
    /// control points for the conditions of the rows. The result is 0, or [`FAST_NOT_SOLVED`] if a residual is more
    /// than the linear resolution L (manager globals +88) after the step. O(n (m1 + m2)²) in the n control points.
    ///
    /// 1. `calculate_influence` (0x9ac560) of each row: the span s of the parameter of its first condition (`ic_node`,
    ///    `span_index` with the side −1), and the first control point s − p (+44, +48), with p the degree. The rows
    ///    k thru k + c − 1 of a row (the offset k and the count c) give the band: m1 = max(k − (s − p)) and m2 =
    ///    max(s − k), from −1.
    /// 2. If m1 or m2 is more than the band of the solver (+320, +324), the band becomes (m1, m2), and a new
    ///    `DCM2_matrix_non_cyclic_banded(m1, m2, n)` (0x2b4960) takes the place of the matrix (+8), with n the
    ///    control points (node data +328). Then `zero` (slot 5, 0x2b41d0).
    /// 3. `write_derivative` (0x9ac3d0) of each row: for each condition i of the row that is not `DERIV1_LEN` (the
    ///    type 6), with its derivative d, the matrix row k (from the offset) gets the basis values of the derivative d
    ///    (`DCM2_bs2_basis_funcs::evaluate`, 0x2c48c0) in the columns s − p thru s. A zero value is not written.
    /// 4. `factorise` (slot 3, 0x2b3940). If it succeeds: `write_residual` (0x9ac1d0) of each row into the x (+16)
    ///    and the y (+160) residuals, `solve` (slot 4, 0x2b3df0) of the two, and each control point i (slot 142, with
    ///    no transform) gets (x\[i\], y\[i\]) added (slot 145).
    /// 5. `write_residual` of each row again. The residual of a condition is the derivative d of the curve
    ///    (`DCM2_bs2_curve::evaluate`, 0x2c80b0) minus `compute_vector` of the condition. A `DERIV1_DIR` (the type 5)
    ///    of a row with a `DERIV1_LEN` condition takes the unit vector of its vector times the x of the vector of the
    ///    `DERIV1_LEN` condition.
    /// 6. For i from 0 to n − 1: |x\[i\]| > L gives 4. Then |y\[i\]| > L gives 4, and a |y\[i\]| that is not
    ///    less than or equal to L (a NaN) gives 0 at once.
    ///
    /// Measured with `gdb` in the generated CAD model of seed 13592 (the regenerations of `write_derivative` of a
    /// dependence row on a cubic interpolation dependent with five control points): the 30 solves give 0, and the
    /// 150 control points of slot 145 have the bits of the port, for example (0x3ff49f2d3820e156,
    /// 0x3f949af3970abd2a) for the point 1 of the first solve.
    ///
    /// # Panics
    ///
    /// For a spline with no fast solver, for a split spline (the conditions and the curve of the original), and for
    /// the stops of the evaluators (a rational curve, a degree more than 3).
    pub(crate) fn fast_spline_solve(&mut self, g: Id<GNode>) -> u32 {
        assert!(
            !self.split_nodes.parent.contains_key(&g),
            "DCM2_fast_spline_solver::solve (0x9ac5f0) of a split spline comes with task B.3"
        );
        let mut solver = self
            .spline(g)
            .fast_solver
            .clone()
            .expect("DCM2_fast_spline_solver::solve (0x9ac5f0) of a spline with a fast solver");
        let n = self.spline(g).control_nodes.len();
        let spans: Vec<(i32, i32)> = solver
            .rows
            .iter()
            .map(|row| {
                let t = self.ic_node(g, row.first).parameter;
                let curve = &self.spline(g).curve;
                let s = curve.span_index(t, Side::Lower);
                (index(s) - index(curve.degree), index(s))
            })
            .collect();
        let (mut m1, mut m2) = (-1, -1);
        for (row, &(first, span)) in solver.rows.iter().zip(&spans) {
            for k in index(row.offset)..index(row.offset + row.count) {
                m1 = m1.max(k - first);
                m2 = m2.max(span - k);
            }
        }
        if solver.band.0 < m1 || solver.band.1 < m2 {
            solver.band = (m1, m2);
            solver.matrix_rows = n;
        }
        let width = |w: i32| usize::try_from(w).expect("the band of a fast solve is not negative");
        let mut matrix = NonCyclicBanded::new(width(solver.band.0), width(solver.band.1), solver.matrix_rows);
        for (row, &(first, span)) in solver.rows.iter().zip(&spans) {
            self.fast_row_write_derivative(g, row, first, span, &mut matrix);
        }
        let m = self.spline(g).conditions.len();
        let (mut rx, mut ry) = (vec![0.0; m], vec![0.0; m]);
        if matrix.factorise() {
            for row in &solver.rows {
                self.fast_row_write_residual(g, row, &mut rx, &mut ry);
            }
            let rows = solver.matrix_rows;
            matrix.solve(&mut rx[..rows]);
            matrix.solve(&mut ry[..rows]);
            for i in 0..n {
                let [wx, wy, w] = self.spline(g).curve.points[i];
                let [x, y] = if w > 0.0 { [wx / w, wy / w] } else { [0.0, 0.0] };
                self.spline_update_control_point(g, i, [x + rx[i], y + ry[i]]);
            }
        }
        for row in &solver.rows {
            self.fast_row_write_residual(g, row, &mut rx, &mut ry);
        }
        self.spline_mut(g)
            .fast_solver
            .as_mut()
            .expect("the fast solver of the spline")
            .clone_from(&solver);
        let linear = self.globals.resolutions.linear;
        for i in 0..n {
            if rx[i].abs() > linear {
                return FAST_NOT_SOLVED;
            }
            let y = ry[i].abs();
            if !jbe(y, linear) {
                return if y > linear { FAST_NOT_SOLVED } else { 0 };
            }
        }
        0
    }

    /// `DCM2_fast_spline_solver_row::write_derivative(matrix)` (0x9ac3d0) of `row` of the spline `g`, with the first
    /// control point `first` and the span `span` of `calculate_influence`. O(k p) in the k conditions of the row.
    fn fast_row_write_derivative(
        &self,
        g: Id<GNode>,
        row: &FastSplineRow,
        first: i32,
        span: i32,
        matrix: &mut NonCyclicBanded,
    ) {
        let curve = &self.spline(g).curve;
        let t = self.ic_node(g, row.first).parameter;
        let s = curve.span_index(t, Side::Lower);
        let derivative = usize::try_from(row.derivative).expect("the derivative of a fast row is not negative");
        let basis = curve.basis(s, t, derivative);
        let mut k = row.offset;
        for i in row.first..=row.last {
            if self.ic_node(g, i).kind == DERIV1_LEN {
                continue;
            }
            let d = usize::try_from(row.derivatives[i - row.first]).expect("a derivative is not negative");
            for (c, column) in (first..=span).enumerate() {
                let value = basis[row.order * d + c];
                if value != 0.0 {
                    *matrix.entry_mut(k, width_index(column)) = value;
                }
            }
            k += 1;
        }
    }

    /// `DCM2_fast_spline_solver_row::write_residual(x, y)` (0x9ac1d0) of `row` of the spline `g`. O(k p) in the k
    /// conditions of the row.
    fn fast_row_write_residual(&self, g: Id<GNode>, row: &FastSplineRow, rx: &mut [f64], ry: &mut [f64]) {
        let curve = &self.spline(g).curve;
        let t = self.ic_node(g, row.first).parameter;
        let s = curve.span_index(t, Side::Lower);
        let derivative = usize::try_from(row.derivative).expect("the derivative of a fast row is not negative");
        let values = curve.evaluate(s, t, derivative);
        let mut k = row.offset;
        for i in row.first..=row.last {
            let c = self.ic_node(g, i);
            if c.kind == DERIV1_LEN {
                continue;
            }
            let mut target = self.interp_vector(c, true);
            if c.kind == DERIV1_DIR
                && let Some(l) = row.length_condition
            {
                let length = self.interp_vector(self.ic_node(g, l), true)[0];
                let unit = Vec2::new(target[0], target[1]).normalised();
                target = [length * unit.x, length * unit.y];
            }
            let d = usize::try_from(row.derivatives[i - row.first]).expect("a derivative is not negative");
            rx[k] = values[d][0] - target[0];
            ry[k] = values[d][1] - target[1];
            k += 1;
        }
    }
}

/// The type `DERIV1_DIR` of a condition.
const DERIV1_DIR: i32 = 5;

/// The type `DERIV1_LEN` of a condition.
const DERIV1_LEN: i32 = 6;

/// An index as the `int` of the original. O(1).
///
/// # Panics
///
/// For an index of more than `i32::MAX`.
fn index(i: usize) -> i32 {
    i32::try_from(i).expect("an index of a fast solve is an int")
}

/// A column of the band as an index. O(1).
///
/// # Panics
///
/// For a negative column (a span before the degree).
fn width_index(column: i32) -> usize {
    usize::try_from(column).expect("a column of a fast solve is not negative")
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A `G_COI` condition at the parameter `t`.
    fn g_coi(index: i32, t: f64) -> InterpCondition {
        InterpCondition {
            parameter: t,
            ..InterpCondition::new(index, 1)
        }
    }

    #[test]
    fn four_conditions_at_four_parameters_give_the_measured_rows() {
        let params = [0.0, 0.3517230966081128, 0.644_706_018_983_531_7, 1.0];
        let conditions: Vec<_> = (0..4).map(|i| g_coi(i, params[i as usize])).collect();
        let solver = FastSplineSolver::initialise(&conditions, 4, 4, 1.0e-12).expect("four rows for four points");
        let rows: Vec<_> = solver
            .rows
            .iter()
            .map(|r| (r.first, r.last, r.offset, r.count))
            .collect();
        assert_eq!(rows, [(0, 0, 0, 1), (1, 1, 1, 1), (2, 2, 2, 1), (3, 3, 3, 1)]);
        assert!(solver.rows.iter().all(|r| r.derivatives == [0] && r.order == 4));
        // Five control points need five conditions.
        assert_eq!(FastSplineSolver::initialise(&conditions, 4, 5, 1.0e-12), None);
    }

    #[test]
    fn conditions_at_one_parameter_give_one_row() {
        let mut conditions = vec![g_coi(0, 0.0), g_coi(1, 0.5), g_coi(2, 0.5 + 1.0e-14), g_coi(3, 1.0)];
        conditions[2].kind = 2;
        let solver = FastSplineSolver::initialise(&conditions, 4, 4, 1.0e-12).expect("four conditions");
        let rows: Vec<_> = solver
            .rows
            .iter()
            .map(|r| (r.first, r.last, r.offset, r.count, r.derivative))
            .collect();
        assert_eq!(rows, [(0, 0, 0, 1, 0), (1, 2, 1, 2, 1), (3, 3, 3, 1, 0)]);
        assert_eq!(solver.rows[1].derivatives, [0, 1]);
        // A NaN parameter goes into the group.
        conditions[2].parameter = f64::NAN;
        let solver = FastSplineSolver::initialise(&conditions, 4, 4, 1.0e-12).expect("four conditions");
        assert_eq!(solver.rows.len(), 3);
    }

    #[test]
    fn a_length_condition_does_not_count() {
        let mut conditions = vec![g_coi(0, 0.0), g_coi(1, 0.0), g_coi(2, 1.0)];
        conditions[1].kind = 6;
        let solver = FastSplineSolver::initialise(&conditions, 3, 2, 1.0e-12).expect("two counted conditions");
        assert_eq!(solver.rows[0].length_condition, Some(1));
        assert_eq!((solver.rows[0].count, solver.rows[0].derivative), (1, 1));
    }

    #[test]
    #[should_panic(expected = "the condition of the type 4 of DCM2_fast_spline_solver_row (0x9abde0)")]
    fn a_curvature_condition_stops() {
        let mut conditions = vec![g_coi(0, 0.0), g_coi(1, 1.0)];
        conditions[1].kind = 4;
        let _ = FastSplineSolver::initialise(&conditions, 2, 2, 1.0e-12);
    }
}
