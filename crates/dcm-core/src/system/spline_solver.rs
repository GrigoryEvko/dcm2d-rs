//! The spline solver of the interpolation conditions: `DCM2_spline_solver::solve` (0x2cf930) and its rows (notes
//! section 123).
//!
//! The solver finds the control points of a spline that satisfy the interpolation conditions. Each condition gives a
//! row (`DCM2_spline_solver_row`) of one or two equations. The unknowns are the (x, y) pairs of the control points
//! that are free, one pair for each equivalence class. A square system with only the rows of the types 0 thru 3 goes
//! into a banded matrix ([`dcm_matrix::banded::NonCyclicBanded`], or [`dcm_matrix::banded::CyclicBanded`] for a
//! periodic spline). Then a Newton loop with a line search changes the
//! unknowns until the step is less than the tolerance.
//!
//! `gdb` measured the add of the `InterpolationCurve` of `x2_comsol_spline`: four COI rows (0x2cd080), one banded
//! matrix (7, 7, 8), four `write_derivative` calls (0x2cc7f0), two banded solves (0x2b3df0), and the result 0.

use dcm_matrix::banded::{CyclicBanded, NonCyclicBanded};

use crate::branch::{jb, jbe};
use crate::model::spline::{BsCurve, Side};
use crate::system::prepare::{Box2, maxsd};

/// The result of a solve: all the conditions are satisfied, or there is no row.
pub const SOLVED: u32 = 0;
/// The result of a solve with more equations than unknowns.
pub const OVER_DEFINED: u32 = 3;
/// The result of a solve with a residual that is not less than the linear resolution.
pub const NOT_SOLVED: u32 = 4;

/// The divisors of the two scale values (`xmmword_B89860`): 2π and 100.
const SCALE_DIVISORS: [f64; 2] = [std::f64::consts::TAU, 100.0];

/// The maximum number of Newton steps (the counter `v292` stops at 40).
const MAX_STEPS: u32 = 40;

/// The number of tries of the line search (`v297`).
const LINE_SEARCH_TRIES: u32 = 10;

/// One condition of the solver: a `DCM2_ss_data` (48 bytes) of the `DCM2_ss_data_vector`.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct SolverCondition {
    /// The `DCM_bs_itype` (+0)
    pub kind: i32,
    /// The parameter on the spline (+8)
    pub parameter: f64,
    /// The vector (+16)
    pub vector: [f64; 2],
    /// The weight (+32)
    pub weight: f64,
    /// The byte +40: the solver ignores the condition
    pub skip: bool,
}

/// The arguments of `DCM2_spline_solver::solve(periodic, order, linear, knots, n, weights, freedoms, classes, m,
/// conditions, points, accuracy, globals, g2)` (0x2cf930).
#[derive(Clone, Copy, Debug)]
pub struct SolveInput<'a> {
    /// The periodic flag (a1)
    pub periodic: bool,
    /// The order of the spline (a2): the degree + 1
    pub order: usize,
    /// The flag a3: with only the rows of the types 0 thru 3, one Newton step gives the result
    pub linear: bool,
    /// The knots (a4)
    pub knots: &'a [f64],
    /// The weight of each control point (a6)
    pub weights: &'a [f64],
    /// The `DCM_bs_cp_freedom` of each control point (a7): 0 `FREE`, 1 `FIXED`
    pub freedoms: &'a [i32],
    /// The equivalence class of each control point (a8)
    pub classes: &'a [usize],
    /// The conditions (a10)
    pub conditions: &'a [SolverCondition],
    /// The linear resolution (manager globals +88)
    pub linear_resolution: f64,
    /// The relative resolution (manager globals +104)
    pub relative_resolution: f64,
}

/// The outputs of a solve.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct SolveOutcome {
    /// The result: [`SOLVED`], [`OVER_DEFINED`], or [`NOT_SOLVED`]
    pub result: u32,
    /// The two values that the solve writes into the manager globals +296 and +304: s / 2π and s² / 100, with s =
    /// `maxsd(linear resolution, largest side of the box of the control points)`. `None` if the solve stops before.
    pub scale: Option<[f64; 2]>,
}

/// The unknowns of the control points: the index map of the solver (+16) and the first control point of each
/// equivalence class.
#[derive(Clone, PartialEq, Eq, Debug)]
pub struct Unknowns {
    /// The index of the x unknown of each control point, or `None` for a fixed control point
    pub map: Vec<Option<usize>>,
    /// The first control point of each class (the vector `s` of the original)
    pub first: Vec<usize>,
    /// The number of unknowns (`v288`): two for each free class
    pub count: usize,
}

/// The index map of `solve` (0x2cf930, the decompiled lines 343 thru 440). O(n) in the control points.
///
/// The first control point of a class takes the next pair of unknowns if it is free, or no unknown if it is fixed.
/// Each other control point of the class takes the unknowns of the first.
///
/// A periodic spline then rotates each index of the map (also the −1 of a fixed control point): the index less s,
/// plus the number of unknowns if the difference is negative, with s = (order − 2) rounded to an even number toward
/// zero (the decompiled lines 392 thru 440). Thus a fixed control point of a periodic spline gets an index if the
/// rotation makes it positive, as in the original.
///
/// # Panics
///
/// For a freedom that is not 0 or 1: the original keeps the value of the last solve (task B.3). For a rotated index
/// that stays negative and is not −1: the original reads before its arrays.
#[must_use]
pub fn unknowns(freedoms: &[i32], classes: &[usize], periodic: bool, order: usize) -> Unknowns {
    let mut unknowns = plain_unknowns(freedoms, classes);
    if periodic {
        let count = index(unknowns.count);
        let d = index(order) - 2;
        // `(d + (d >>> 31)) & ~1`: the division by 2 toward zero, times 2.
        let shift = (d + i64::from(d < 0)) & !1;
        for m in &mut unknowns.map {
            let mut v = m.map_or(-1, index) - shift;
            if v < 0 {
                v += count;
            }
            *m = match usize::try_from(v) {
                Ok(v) => Some(v),
                Err(_) if v == -1 => None,
                Err(_) => panic!(
                    "the rotated index {v} of the unknowns of a periodic spline in DCM2_spline_solver::solve (0x2cf930) \
                     reads before its arrays"
                ),
            };
        }
    }
    unknowns
}

/// The index map of [`unknowns`] before the rotation of a periodic spline. O(n) in the control points.
fn plain_unknowns(freedoms: &[i32], classes: &[usize]) -> Unknowns {
    let n = freedoms.len();
    let mut first: Vec<Option<usize>> = vec![None; n];
    let mut map = vec![None; n];
    let mut count = 0;
    for i in 0..n {
        let class = classes[i];
        if let Some(f) = first[class] {
            map[i] = map[f];
            continue;
        }
        first[class] = Some(i);
        match freedoms[i] {
            0 => {
                map[i] = Some(count);
                count += 2;
            }
            1 => map[i] = None,
            other => {
                panic!("the control point freedom {other} in DCM2_spline_solver::solve (0x2cf930) comes with task B.3")
            }
        }
    }
    Unknowns {
        map,
        first: first.into_iter().map(|f| f.unwrap_or(usize::MAX)).collect(),
        count,
    }
}

/// A row of the types `COI` and `G_COI` (`DCM2_spline_coi_row`, 0x1c8 bytes, vtable 0xD8CF70), `DERIV1` (2,
/// `DCM2_spline_deriv1_row`, 0x1d0 bytes, vtable 0xD8D050), or `DERIV2` (3, `DCM2_spline_deriv2_row`, 0x1d8 bytes): the
/// derivative of the order 0, 1, or 2 of the curve at the parameter, with a target vector. Each of these rows is
/// linear in the control points.
#[derive(Clone, PartialEq, Debug)]
pub struct CoiRow {
    /// The index of the first equation (+8)
    pub row: usize,
    /// The parameter (+16)
    pub parameter: f64,
    /// The first control point of the span (+32): the span − the degree
    pub first: usize,
    /// The span (+36): the last control point
    pub span: usize,
    /// The target vector (+264)
    pub target: [f64; 2],
    /// The order of the derivative: 0 for `COI` and `G_COI`, 1 for `DERIV1`, and 2 for `DERIV2`
    pub order: usize,
    /// The values of the basis functions at the parameter (+432): the p + 1 values of each derivative of the order 0
    /// thru [`Self::order`], one row after the other
    pub basis: Vec<f64>,
    /// The weight W of the curve at the parameter (+448 of a `COI` row): the sum of basis × weight from 0.0
    pub weight: f64,
    /// The factors of the derivative rows (+448 thru +464): the factor of N, N′, and N″ in the derivative of the
    /// rational basis function. For `DERIV1`, −W′ / W² and 1 / W. For `DERIV2`, (2W′·W′ − W″·W) / W³,
    /// −(2W·W′) / W³, and W² / W³. Zero for a `COI` row.
    pub factors: [f64; 3],
}

impl CoiRow {
    /// The number of equations of the row (+12).
    pub const EQUATIONS: usize = 2;

    /// `DCM2_spline_coi_row(row, curve, t, vector)` (0x2cd080): the span of `t` (the side `Lower`), the basis
    /// functions (`DCM2_bs2_basis_funcs::evaluate`, n = 0), and the weight of the curve (the third value of
    /// `DCM2_bs2_curve::evaluate` into a `DCM2_bs2_wvec`, 0x2c7e30). O(p) for the degree p.
    #[must_use]
    pub fn new(row: usize, curve: &BsCurve, parameter: f64, target: [f64; 2]) -> Self {
        Self::with_order(row, curve, parameter, target, 0)
    }

    /// The constructor of the row of the derivative of the order `order`: [`Self::new`] for 0,
    /// `DCM2_spline_deriv1_row(row, curve, t, vector)` (0x2cdb70) for 1, and `DCM2_spline_deriv2_row` (0x2ce520) for
    /// 2. O(p) for the degree p.
    ///
    /// The span of `t` (the side `Lower`), the basis functions with the derivatives thru `order`
    /// (`DCM2_bs2_basis_funcs::evaluate`), and the weights W, W′, and W″ of the curve: the third value of each
    /// derivative of `DCM2_bs2_curve::evaluate` into a `DCM2_bs2_wvec` (0x2c7e30), each the sum of basis × weight in
    /// the sequence of the control points, from 0.0. Then the factors ([`Self::factors`]): for the order 2, i = 1 / (W·W·W),
    /// ((W′ + W′)·W′ − W″·W)·i, (W + W)·W′·(−i), and W·W·i, in this order of operations.
    #[must_use]
    pub fn with_order(row: usize, curve: &BsCurve, parameter: f64, target: [f64; 2], order: usize) -> Self {
        let p = curve.degree;
        let span = curve.span_index(parameter, Side::Lower);
        let basis = curve.basis(span, parameter, order);
        let points = &curve.points[span - p..=span];
        let weights: Vec<f64> = basis
            .chunks_exact(p + 1)
            .map(|row| {
                let mut sum = 0.0;
                for (b, cp) in row.iter().zip(points) {
                    sum += b * cp[2];
                }
                sum
            })
            .collect();
        let weight = weights[0];
        let factors = match order {
            0 => [0.0; 3],
            1 => [-weights[1] / (weight * weight), 1.0 / weight, 0.0],
            _ => {
                let (w, w1, w2) = (weight, weights[1], weights[2]);
                let inv = 1.0 / (w * w * w);
                [((w1 + w1) * w1 - w2 * w) * inv, (w + w) * w1 * -inv, w * w * inv]
            }
        };
        Self {
            row,
            parameter,
            first: span - p,
            span,
            target,
            order,
            basis,
            weight,
            factors,
        }
    }

    /// `write_residual(residuals, globals)` (0x2c88c0 of a `COI`, 0x2c8a90 of a `DERIV1`, 0x2c8bc0 of a `DERIV2`): the
    /// derivative of the order of the row of the curve at the parameter (`DCM2_bs2_curve::evaluate` into a
    /// `DCM2_bs2_evec`), minus the target. O(p²).
    pub fn write_residual(&self, curve: &BsCurve, residuals: &mut [f64]) {
        let values = curve.evaluate(self.span, self.parameter, self.order);
        let point = values[self.order];
        residuals[self.row] = point[0] - self.target[0];
        residuals[self.row + 1] = point[1] - self.target[1];
    }

    /// `write_derivative_terms(accuracy, globals)` (0x2c8cf0 of a `COI`, 0x2c9d40 of a `DERIV1`, 0x2ca8c0 of a
    /// `DERIV2`): the 2 × 2(p + 1) matrix of the row (+40, in column order). The value v_k of the control point k is
    /// at the rows 0 and 1 of the columns 2k and 2k + 1, with w_k the weight of the control point:
    ///
    /// - `COI`: (w_k / W)·N_k
    /// - `DERIV1`: (N_k·f0 + N′_k·f1)·w_k
    /// - `DERIV2`: ((f0·N_k + f1·N′_k) + f2·N″_k)·w_k
    ///
    /// The matrix of a row has two rows, thus the original takes the branch of the general row count (the scalar
    /// loop and its vector form compute the same products). O(p²).
    fn derivative_terms(&self, curve: &BsCurve) -> Vec<f64> {
        let p = self.span - self.first;
        let n = p + 1;
        let f = self.factors;
        let mut terms = vec![0.0; 2 * 2 * n];
        for k in 0..n {
            let w = curve.points[self.first + k][2];
            let b = &self.basis;
            let value = match self.order {
                0 => w / self.weight * b[k],
                1 => (b[k] * f[0] + b[n + k] * f[1]) * w,
                _ => (f[0] * b[k] + f[1] * b[n + k] + f[2] * b[2 * n + k]) * w,
            };
            terms[4 * k] = value;
            terms[4 * k + 3] = value;
        }
        terms
    }

    /// `DCM2_spline_solver_row::write_derivative(banded, map, accuracy, globals)` (0x2cc7f0): add the terms of each
    /// control point of the span that is not fixed to the columns of its unknowns. O(p²).
    pub fn write_derivative(&self, curve: &BsCurve, matrix: &mut Banded, map: &[Option<usize>]) {
        let terms = self.derivative_terms(curve);
        for (j, col) in map[self.first..=self.span].iter().enumerate() {
            let Some(col) = *col else { continue };
            let k = 2 * j;
            for r in 0..Self::EQUATIONS {
                for c in 0..2 {
                    let entry = matrix.entry_mut(self.row + r, col + c);
                    *entry += terms[r + (k + c) * 2];
                }
            }
        }
    }

    /// `DCM2_spline_solver_row::solved(residuals, tol)` (0x2c8860, inline in `solve`): each residual of the row is
    /// less than `tol` (`jb`). O(1).
    #[must_use]
    pub fn solved(&self, residuals: &[f64], tol: f64) -> bool {
        residuals[self.row..self.row + Self::EQUATIONS]
            .iter()
            .all(|r| jb(r.abs(), tol))
    }

    /// The first and the last unknown of the row: the minimum and the maximum index of the control points of the
    /// span that are not fixed, and the maximum + 1 (the decompiled lines 677 thru 795). A span with no unknown
    /// gives −1 and 0. O(p).
    ///
    /// A periodic spline with `count` unknowns first moves each index c by ± `count` to the nearer side of the first
    /// equation e of the row (the decompiled lines 726 thru 768): c − `count` if c > e and c − e > e − (c − `count`),
    /// and c + `count` if c < e and e − c > `count` + c − e. Thus the band of a row can start before 0.
    fn columns(&self, map: &[Option<usize>], periodic: bool, count: usize) -> (i64, i64) {
        let (e, count) = (index(self.row), index(count));
        let cols = map[self.first..=self.span].iter().flatten().map(|&c| {
            let c = index(c);
            if !periodic {
                c
            } else if c > e && c - e > e - (c - count) {
                c - count
            } else if c < e && e - c > count + c - e {
                c + count
            } else {
                c
            }
        });
        let lo = cols.clone().min().unwrap_or(-1);
        let hi = cols.max().unwrap_or(-1) + 1;
        (lo, hi)
    }
}

/// The banded matrix of a square solve with linear rows (the decompiled lines 1014 thru 1028): a
/// `DCM2_matrix_non_cyclic_banded`, or a `DCM2_matrix_cyclic_banded` for a periodic spline. The solver calls the
/// slots 2 (`operator()`), 3 (`factorise`), and 4 (`solve`) of its vtable.
#[derive(Clone, PartialEq, Debug)]
pub enum Banded {
    /// The matrix of a spline that is not periodic
    NonCyclic(NonCyclicBanded),
    /// The matrix of a periodic spline
    Cyclic(CyclicBanded),
}

impl Banded {
    /// Slot 2 (`operator()`, 0x2b5ba0 or 0x2b5bc0): the value at the row `i` and the column `j`. O(1).
    pub fn entry_mut(&mut self, i: usize, j: usize) -> &mut f64 {
        match self {
            Self::NonCyclic(m) => m.entry_mut(i, j),
            Self::Cyclic(m) => m.entry_mut(i, j),
        }
    }

    /// Slot 3 (`factorise`, 0x2b3940 or 0x2b4e00). Return `false` for a failure.
    pub fn factorise(&mut self) -> bool {
        match self {
            Self::NonCyclic(m) => m.factorise(),
            Self::Cyclic(m) => m.factorise(),
        }
    }

    /// Slot 4 (`solve`, 0x2b3df0 or 0x2b4230): the solution of `A x = −b` replaces `b`.
    pub fn solve(&self, b: &mut [f64]) {
        match self {
            Self::NonCyclic(m) => m.solve(b),
            Self::Cyclic(m) => m.solve(b),
        }
    }
}

/// An index as an `i64`, for the band arithmetic of the original with −1.
fn index(i: usize) -> i64 {
    i64::try_from(i).expect("an index of the spline solver fits in an i64")
}

/// The sum of the squares of the residuals, in the sequence of the vector, from 0.0. O(m).
fn sum_of_squares(residuals: &[f64]) -> f64 {
    let mut sum = 0.0;
    for r in residuals {
        sum += r * r;
    }
    sum
}

/// The curve of the solver (`DCM2_bs2_basis_funcs::set(order − 1, n + order, knots, null)` and `set_cp`). O(n).
fn curve(order: usize, knots: &[f64], points: &[[f64; 3]]) -> BsCurve {
    BsCurve::new(order - 1, knots.to_vec(), points.to_vec())
}

/// `DCM2_spline_solver::solve` (0x2cf930) with the rows of the types `COI`, `G_COI`, `DERIV1`, and `DERIV2`
/// ([`CoiRow`]). `points` holds the control points: the first points at the call, the result after a solve with the
/// result [`SOLVED`]. O(s m n²) for s Newton steps, m conditions, and n control points.
///
/// 1. The unknowns ([`unknowns`], with the rotation of a periodic spline), and the curve with the points (w x, w y, w)
///    of the first point of each class. The curve of a periodic spline is the plain curve of its n control points.
/// 2. A row for each condition that is not skipped, with the next free equation index. No row gives [`SOLVED`].
///    More equations than unknowns give [`OVER_DEFINED`].
/// 3. The scale values of the manager globals +296 and +304 ([`SolveOutcome::scale`]), and the tolerance of the
///    step: `maxsd(linear resolution, s0) × relative resolution`, with the largest side s0 of the box of the points
///    and the origin.
/// 4. The bands of the rows (the periodic form moves each column to the nearer side of the row), and a banded matrix
///    (m1, m2, m): a [`CyclicBanded`] for a periodic spline, else a [`NonCyclicBanded`].
/// 5. The Newton loop: the derivatives and the factorisation at the first step only (each row is linear), the
///    banded solve of the residuals, and a line search that halves the step until the sum of the squares of the
///    residuals decreases (10 tries). The loop stops when each value of the step is `jbe` the tolerance, or after
///    40 steps.
/// 6. The residuals of the last curve: if each is less than the linear resolution, the unknowns go into `points` and
///    the result is [`SOLVED`]. Else [`NOT_SOLVED`].
///
/// # Panics
///
/// For the branches that the measured adds do not reach (task B.3): the rows of the types 4 thru 6, a system that is
/// not square (`solve_general`), and no knots.
#[must_use]
pub fn solve(input: &SolveInput<'_>, points: &mut [[f64; 2]]) -> SolveOutcome {
    let outcome = |result| SolveOutcome { result, scale: None };
    if input.conditions.is_empty() {
        return outcome(SOLVED);
    }
    assert!(
        !input.knots.is_empty(),
        "DCM2_spline_solver::solve (0x2cf930) with no knots comes with task B.3"
    );
    let unknowns = unknowns(input.freedoms, input.classes, input.periodic, input.order);
    let map = &unknowns.map;
    let mut homogeneous: Vec<[f64; 3]> = (0..points.len())
        .map(|i| {
            let [x, y] = points[unknowns.first[input.classes[i]]];
            let w = input.weights[i];
            [w * x, w * y, w]
        })
        .collect();
    let mut bs = curve(input.order, input.knots, &homogeneous);
    let mut rows = Vec::new();
    let mut equations = 0;
    for condition in input.conditions.iter().filter(|c| !c.skip) {
        match condition.kind {
            0..=3 => {
                // The types 0 and 1 give a `COI` row, 2 a `DERIV1` row, and 3 a `DERIV2` row.
                let order = usize::try_from(condition.kind).map_or(0, |k| k.saturating_sub(1));
                rows.push(CoiRow::with_order(
                    equations,
                    &bs,
                    condition.parameter,
                    condition.vector,
                    order,
                ));
                equations += CoiRow::EQUATIONS;
            }
            4..=6 => panic!(
                "the spline solver row of the condition type {} (0x2cf930) comes with task B.3",
                condition.kind
            ),
            _ => {}
        }
    }
    if rows.is_empty() {
        return outcome(SOLVED);
    }
    if equations > unknowns.count {
        return outcome(OVER_DEFINED);
    }
    let mut bounds = Box2::UNSET;
    for &[x, y] in points.iter() {
        bounds.add(d3u::geom::Vec2::new(x, y));
    }
    let size = maxsd(input.linear_resolution, bounds.max_side());
    let scale = [size / SCALE_DIVISORS[0], (size * size) / SCALE_DIVISORS[1]];
    bounds.add(d3u::geom::Vec2::new(0.0, 0.0));
    let tol = maxsd(input.linear_resolution, bounds.max_side()) * input.relative_resolution;
    assert!(
        equations == unknowns.count,
        "DCM2_spline_solver::solve_general (0x2cf930) of a system that is not square comes with task B.3"
    );
    let mut lower = 0;
    let mut upper = 0;
    for row in &rows {
        let (lo, hi) = row.columns(map, input.periodic, unknowns.count);
        for e in (row.row..row.row + CoiRow::EQUATIONS).map(index) {
            if lo < e {
                lower = lower.max(e - lo);
            }
            if hi > e {
                upper = upper.max(hi - e);
            }
        }
    }
    let width = |w: i64| usize::try_from(w).expect("a band width is not negative");
    let (m1, m2) = (width(lower), width(upper));
    let mut matrix = if input.periodic {
        Banded::Cyclic(CyclicBanded::new(m1, m2, equations))
    } else {
        Banded::NonCyclic(NonCyclicBanded::new(m1, m2, equations))
    };
    let mut x = vec![0.0; unknowns.count];
    for (i, point) in points.iter().enumerate() {
        if let Some(m) = map[i].filter(|_| unknowns.first[input.classes[i]] == i) {
            x[m] = point[0];
            x[m + 1] = point[1];
        }
    }
    let mut residuals = vec![0.0; equations];
    for row in &rows {
        row.write_residual(&bs, &mut residuals);
    }
    let mut f0 = sum_of_squares(&residuals);
    let mut step_count = 1;
    loop {
        if step_count == 1 {
            for row in &rows {
                row.write_derivative(&bs, &mut matrix, map);
            }
            if !matrix.factorise() {
                break;
            }
        }
        let mut dx = residuals.clone();
        matrix.solve(&mut dx);
        if input.linear {
            for (xi, d) in x.iter_mut().zip(&dx) {
                *xi += d;
            }
            write_points(points, map, &x);
            return SolveOutcome {
                result: SOLVED,
                scale: Some(scale),
            };
        }
        let mut step = 1.0;
        let mut tries = LINE_SEARCH_TRIES;
        let f = loop {
            for (i, cp) in homogeneous.iter_mut().enumerate() {
                let Some(m) = map[i] else { continue };
                let px = x[m] + step * dx[m];
                let py = dx[m + 1] * step + x[m + 1];
                let w = input.weights[i];
                *cp = [w * px, w * py, w];
            }
            bs = curve(input.order, input.knots, &homogeneous);
            for row in &rows {
                row.write_residual(&bs, &mut residuals);
            }
            let f = sum_of_squares(&residuals);
            if f0 > f {
                break Some(f);
            }
            step *= 0.5;
            tries -= 1;
            if tries == 0 {
                break None;
            }
        };
        let Some(f) = f else { break };
        for (xi, d) in x.iter_mut().zip(&dx) {
            *xi += step * d;
        }
        let converged = dx.iter().all(|d| jbe((step * d).abs(), tol));
        step_count += 1;
        if converged || step_count == MAX_STEPS {
            break;
        }
        f0 = f;
    }
    for row in &rows {
        row.write_residual(&bs, &mut residuals);
    }
    let result = if rows.iter().all(|row| row.solved(&residuals, input.linear_resolution)) {
        write_points(points, map, &x);
        SOLVED
    } else {
        NOT_SOLVED
    };
    SolveOutcome {
        result,
        scale: Some(scale),
    }
}

/// Write the unknowns into each control point that is not fixed. O(n).
fn write_points(points: &mut [[f64; 2]], map: &[Option<usize>], x: &[f64]) {
    for (point, m) in points.iter_mut().zip(map) {
        if let Some(m) = *m {
            *point = [x[m], x[m + 1]];
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A clamped cubic with the parameters 0, 1/3, 2/3, and 1.
    fn bezier_input<'a>(conditions: &'a [SolverCondition], freedoms: &'a [i32]) -> SolveInput<'a> {
        const KNOTS: [f64; 8] = [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
        SolveInput {
            periodic: false,
            order: 4,
            linear: false,
            knots: &KNOTS,
            weights: &[1.0; 4],
            freedoms,
            classes: &[0, 1, 2, 3],
            conditions,
            linear_resolution: 1.0e-8,
            relative_resolution: f64::from_bits(0x3ce4_0000_0000_0000),
        }
    }

    fn coi(parameter: f64, vector: [f64; 2]) -> SolverCondition {
        SolverCondition {
            kind: 0,
            parameter,
            vector,
            weight: 1.0,
            skip: false,
        }
    }

    #[test]
    fn the_classes_share_their_unknowns_and_a_fixed_point_has_none() {
        let u = unknowns(&[0, 1, 0, 0], &[0, 1, 0, 2], false, 4);
        assert_eq!(u.map, [Some(0), None, Some(0), Some(2)]);
        assert_eq!((u.first[0], u.first[2], u.count), (0, 3, 4));
    }

    #[test]
    fn the_coi_row_of_a_bezier_has_the_basis_of_the_span() {
        let points = vec![[0.0, 0.0, 1.0], [1.0, 2.0, 1.0], [3.0, 2.0, 1.0], [4.0, 0.0, 1.0]];
        let bs = curve(4, &[0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], &points);
        let row = CoiRow::new(2, &bs, 0.5, [2.0, 1.0]);
        assert_eq!((row.first, row.span), (0, 3));
        assert_eq!(row.basis, [0.125, 0.375, 0.375, 0.125]);
        assert_eq!(row.weight, 1.0);
        let mut residuals = [0.0; 4];
        row.write_residual(&bs, &mut residuals);
        // P(0.5) = (2, 1.5).
        assert_eq!(residuals, [0.0, 0.0, 0.0, 0.5]);
        assert!(!row.solved(&residuals, 1.0e-8));
        assert!(row.solved(&[0.0, 0.0, 0.0, 1.0e-9], 1.0e-8));
    }

    #[test]
    fn four_points_give_the_bezier_through_them() {
        let targets = [[0.0, 0.0], [1.0, 1.0], [2.0, 1.0], [3.0, 0.0]];
        let params = [0.0, 1.0 / 3.0, 2.0 / 3.0, 1.0];
        let conditions: Vec<SolverCondition> = params.iter().zip(targets).map(|(&t, v)| coi(t, v)).collect();
        let mut points = targets;
        let out = solve(&bezier_input(&conditions, &[0; 4]), &mut points);
        assert_eq!(out.result, SOLVED);
        // The largest side of the box is 3: s / 2π and s² / 100.
        assert_eq!(out.scale, Some([3.0 / std::f64::consts::TAU, 9.0 / 100.0]));
        assert_eq!((points[0], points[3]), (targets[0], targets[3]));
        // The inner control points of the cubic through the four points: (1, 1.5) and (2, 1.5).
        for (p, q) in points[1..3].iter().zip([[1.0, 1.5], [2.0, 1.5]]) {
            assert!((p[0] - q[0]).abs() < 1.0e-12 && (p[1] - q[1]).abs() < 1.0e-12, "{p:?}");
        }
    }

    /// The points 6 thru 9 of `x2_comsol_spline`.
    const POINTS: [[u64; 2]; 4] = [
        [0x3fb9_9999_9999_999a, 0xbfb9_9999_9999_999a],
        [0x3fe9_9999_9999_999a, 0x3fe3_3333_3333_3333],
        [0x3ff9_9999_9999_999a, 0x3fd9_9999_9999_999a],
        [0x4003_3333_3333_3333, 0x3ff0_0000_0000_0000],
    ];

    /// Solve the four `G_COI` conditions of the add of a spline of `x2_comsol_spline`. Return the control points.
    fn comsol(first: [f64; 2], params: [u64; 2], inner: [[u64; 2]; 2]) -> Vec<[u64; 2]> {
        let mut targets: Vec<[f64; 2]> = POINTS.iter().map(|p| p.map(f64::from_bits)).collect();
        targets[0] = first;
        let params = [0.0, f64::from_bits(params[0]), f64::from_bits(params[1]), 1.0];
        let conditions: Vec<SolverCondition> = params
            .iter()
            .zip(&targets)
            .map(|(&t, &v)| SolverCondition { kind: 1, ..coi(t, v) })
            .collect();
        let mut points = vec![
            targets[0],
            inner[0].map(f64::from_bits),
            inner[1].map(f64::from_bits),
            targets[3],
        ];
        let out = solve(&bezier_input(&conditions, &[0; 4]), &mut points);
        assert_eq!(out.result, SOLVED);
        points.iter().map(|p| p.map(f64::to_bits)).collect()
    }

    /// The control points at the entry of `update_spline_geometry` (0x5dbd20) after the adds of the splines 10 and 30
    /// (`gdb`), from the first control points at the entry of 0x990e80.
    #[test]
    fn the_adds_of_x2_comsol_spline_give_the_measured_control_points() {
        let first = POINTS[0].map(f64::from_bits);
        let points = comsol(
            first,
            [0x3fd6_82a1_974b_8017, 0x3fe4_a16e_8462_322b],
            [
                [0x3fe8_6dc7_36e2_d92c, 0x3fe2_0760_d07c_72c5],
                [0x3ffa_6423_69bb_e468, 0x3fdb_f937_0a00_7a03],
            ],
        );
        assert_eq!(
            points,
            [
                POINTS[0],
                [0x3fdf_1ce0_63d9_54be, 0x3ffa_3aa5_a311_c8a4],
                [0x3ffe_1be5_856a_92ad, 0xbfe3_0c84_951e_4f41],
                POINTS[3],
            ]
        );
        let points = comsol(
            [0.0, 0.0],
            [0x3fd6_a86c_876f_1b8b, 0x3fe4_abc9_bc48_723b],
            [
                [0x3fe8_1a7a_9fdd_d5c4, 0x3fe2_13db_f7e6_6053],
                [0x3ffa_5929_1677_7b83, 0x3fdb_d848_1033_3f56],
            ],
        );
        assert_eq!(
            points,
            [
                [0, 0],
                [0x3fe1_aa0a_c689_631e, 0x3ff8_fb69_2a1f_ed45],
                [0x3ffd_9161_0321_b4d7, 0xbfe1_f6d2_543f_da88],
                POINTS[3],
            ]
        );
    }

    #[test]
    fn the_linear_flag_takes_one_newton_step() {
        let targets = [[0.0, 0.0], [1.0, 1.0], [2.0, 1.0], [3.0, 0.0]];
        let params = [0.0, 1.0 / 3.0, 2.0 / 3.0, 1.0];
        let conditions: Vec<SolverCondition> = params.iter().zip(targets).map(|(&t, v)| coi(t, v)).collect();
        let mut points = targets;
        let input = SolveInput {
            linear: true,
            ..bezier_input(&conditions, &[0; 4])
        };
        let out = solve(&input, &mut points);
        assert_eq!(out.result, SOLVED);
        assert!((points[1][1] - 1.5).abs() < 1.0e-12, "{points:?}");
        // A fixed control point keeps its position, and the other three are over-defined by four conditions.
        let mut points = targets;
        let out = solve(&bezier_input(&conditions, &[0, 0, 1, 0]), &mut points);
        assert_eq!((out.result, points), (OVER_DEFINED, targets));
    }

    #[test]
    fn more_equations_than_unknowns_give_over_defined() {
        let conditions = [coi(0.0, [0.0, 0.0]), coi(0.5, [1.0, 1.0]), coi(1.0, [2.0, 0.0])];
        let mut points = [[0.0, 0.0]; 4];
        let out = solve(&bezier_input(&conditions, &[0, 1, 1, 0]), &mut points);
        assert_eq!(
            out,
            SolveOutcome {
                result: OVER_DEFINED,
                scale: None
            }
        );
        assert_eq!(solve(&bezier_input(&[], &[0; 4]), &mut points).result, SOLVED);
    }

    #[test]
    #[should_panic(expected = "the spline solver row of the condition type 4 (0x2cf930)")]
    fn a_curvature_condition_stops() {
        let conditions = [SolverCondition {
            kind: 4,
            ..coi(0.0, [1.0, 0.0])
        }];
        let _ = solve(&bezier_input(&conditions, &[0; 4]), &mut [[0.0; 2]; 4]);
    }

    #[test]
    fn the_derivative_rows_of_a_bezier_have_the_derivatives_of_the_curve() {
        let points = vec![[0.0, 0.0, 1.0], [1.0, 2.0, 1.0], [3.0, 2.0, 1.0], [4.0, 0.0, 1.0]];
        let bs = curve(4, &[0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], &points);
        // C′(0) = 3(P1 − P0) = (3, 6), and C″(0) = 6(P2 − 2P1 + P0) = (6, −12).
        let first = CoiRow::with_order(0, &bs, 0.0, [3.0, 5.0], 1);
        assert_eq!((first.first, first.span, first.order), (0, 3, 1));
        assert_eq!((first.factors[1], first.factors[2]), (1.0, 0.0));
        let second = CoiRow::with_order(2, &bs, 0.0, [6.0, -12.0], 2);
        assert_eq!(second.factors, [0.0, -0.0, 1.0]);
        let mut residuals = [0.0; 4];
        first.write_residual(&bs, &mut residuals);
        second.write_residual(&bs, &mut residuals);
        assert_eq!(residuals, [0.0, 1.0, 0.0, 0.0]);
        // The terms of the first derivative at t = 0 are N′ = (−3, 3, 0, 0) for each control point.
        let terms = first.derivative_terms(&bs);
        assert_eq!(
            (terms[0], terms[3], terms[4], terms[7], terms[8]),
            (-3.0, -3.0, 3.0, 3.0, 0.0)
        );
    }

    #[test]
    fn the_end_points_and_the_end_derivatives_give_the_hermite_bezier() {
        let deriv = |t: f64, v: [f64; 2]| SolverCondition { kind: 2, ..coi(t, v) };
        let conditions = [
            coi(0.0, [0.0, 0.0]),
            deriv(0.0, [3.0, 3.0]),
            deriv(1.0, [3.0, -3.0]),
            coi(1.0, [3.0, 0.0]),
        ];
        let mut points = [[0.0, 0.0]; 4];
        let input = SolveInput {
            linear: true,
            ..bezier_input(&conditions, &[0; 4])
        };
        assert_eq!(solve(&input, &mut points).result, SOLVED);
        // P1 = P0 + C′(0) / 3 and P2 = P3 − C′(1) / 3.
        for (p, q) in points.iter().zip([[0.0, 0.0], [1.0, 1.0], [2.0, 1.0], [3.0, 0.0]]) {
            assert!(
                (p[0] - q[0]).abs() < 1.0e-12 && (p[1] - q[1]).abs() < 1.0e-12,
                "{points:?}"
            );
        }
    }
}
