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

use super::spline_interp::InterpCondition;
use crate::branch::jbe;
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
        (total == n).then_some(Self { rows })
    }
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
