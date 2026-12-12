//! The derivative writer of a `DCM2_dependence_row` (slot 280, `write_derivative`, 0x718cb0) and its callees:
//! `dependee_has_influence` (0x714500), `update_curve` (0x713780), `regenerate` (0x713190), and
//! `calculate_derivatives` (0x714110).
//!
//! The row gives the derivatives of the rows of its children (the matrix rows that the regeneration of the dependent
//! changes) for the components of the dependee (a control point of a spline), with a finite difference: the dependee
//! moves by a step h, the dependent regenerates, and the children give their residuals again. At the end, the dependee
//! moves back and the dependent regenerates again. Thus the function changes the geometries of the system, and the
//! bits of the dependee after the move back can differ from the bits before the call, as in the original.
//!
//! # The measured path (`gdb` in the generated CAD model of seed 7987)
//!
//! A point on a clamped cubic spline of four control points (the identity classes 1 thru 4). Each call of
//! `write_derivative` with influence calls `update_curve` one time for the step +h of each free component and one time
//! for the move back. `calculate_derivatives` gets h = S·(10·A) (for example 1.0556186653840657e-10), and no call
//! takes the step −h.

use dcm_frustum::app::Application;
use dcm_matrix::Matrix;

use super::dependence_row::{CHILD_COLUMNS, ChildRow, DependenceRow};
use super::subdiagram::Subdiagram;
use crate::measure::derivative::{COMPONENTS as MAX_COMPONENTS, GeometryDerivatives, zero_derivatives};
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::spline::Side;
use crate::system::System;
use crate::system::nodes::GNode;

/// The set type bits (0x4000380) of a geometry (+28): a dependee or a record of a set takes other paths.
const SET_TYPE_BITS: u32 = 0x400_0380;

/// The type of a pattern d node (25): a child row of a d node of this type has influence.
const PATTERN_D_NODE: i32 = 25;

/// The flags of the children of a dependence row during one call of `write_derivative`: the bytes +72 (the
/// regeneration moved a help parameter out of the limits of its curve) and +73 (`calculate_derivatives` wrote the
/// matrix of the child).
#[derive(Clone, Debug, Default)]
struct ChildFlags {
    /// The byte +72 of each child
    outside: Vec<bool>,
    /// The byte +73 of each child
    calculated: Vec<bool>,
}

impl ChildFlags {
    /// Two flags `false` for each of `n` children. O(n).
    fn new(n: usize) -> Self {
        Self {
            outside: vec![false; n],
            calculated: vec![false; n],
        }
    }

    /// `true` if a child has the byte +72. O(n).
    fn any_outside(&self) -> bool {
        self.outside.iter().any(|&b| b)
    }
}

impl<F: Application> System<F> {
    /// `DCM2_dependence_row::write_derivative(J, limits)` (slot 280, 0x718cb0) of the dependence row `k` of `s`.
    /// O(c·(m + r)) in the components, the children rows, and the regenerations.
    ///
    /// 1. With no influence ([`Self::dependee_has_influence`]), nothing changes.
    /// 2. `DCM2_regeneration_cache(dependent)` (0x8fba80) keeps the curve only for an interpolation dependent (slot 52
    ///    of the node data, `an_interp_dependent_spline`). Else `restore` (0x8fbf50) gives `false`.
    /// 3. The derivatives of the numeric geometry of the dependee become zero (`zero_derivatives(L, A)`). With n =
    ///    `n_freedoms(dependee)`, a dependee with no free component (or a fixed set record) changes nothing more.
    /// 4. a = `angle_component` of the dependee (2 for the type 17). `set_allow_move_off_dcon(false)` of the children
    ///    (slot 81). R0 = the residuals (slot 304) of the children with an active row.
    /// 5. The stack A of the regenerated parametric dependees of the dependent (the types 5 and 6), and the stack D of
    ///    `collect_dependents` of the dependent.
    /// 6. For each free component c, with h = +128 (or +120 for c = a): the increments undo the offset of the last
    ///    component and add h to c. If `update_curve` (0x713780) succeeds, R+ = the residuals of the children, and
    ///    `calculate_derivatives` (0x714110) writes (R+ − R0)/h. Only if the update fails or a child has the byte
    ///    +72, the step −h follows (the increment −2h) with its derivatives.
    /// 7. `set_allow_move_off_dcon(true)`. The increments become −(the offsets). If the stacks A and D have not more
    ///    than one node each and the cache restores the curve (an interpolation dependent), `canonical_modify` moves
    ///    the dependee and each identical dependee back with no regeneration. Else `update_curve` moves the dependee
    ///    back and regenerates the dependent, and a failure or a child with the byte +72 stops here. Then, if a
    ///    component was free, each child with an active row and the byte +73 writes its derivatives: for each active
    ///    row i, the derivatives of the dependee get the entries (i, 0) thru (i, 5) of the matrix of the child, and
    ///    `write_derivative_terms(J, limits, row, dependee, ng)` adds them.
    ///
    /// The port does not keep the byte +72 of the numeric parameters (`set_allow_move_off_dcon`), because no function
    /// of the port reads it: only the discontinuities of a help parameter, which stop, read it.
    ///
    /// # Panics
    ///
    /// For a set dependee or record, for a regenerated parametric dependee of the dependent (the stack A), for a
    /// dependee in a numerical set (`convert_to_set_derivatives`), and for the panics of the callees. All are task
    /// N.3 (dependence row).
    pub fn dependence_write_derivative(&mut self, s: &Subdiagram, k: usize, j: &mut Matrix, limits: &mut [f64]) {
        // The matrices of the children stay in the row of `s` after the call: the entries that a call does not write
        // keep the values of the last call.
        let row = &s.dependence_rows[k];
        if !self.dependee_has_influence(s, row) {
            return;
        }
        let cache = self.regeneration_cache(row.dependent);
        let record = Self::numeric_record(s, row.dependee)
            .expect("the dependee of a dependence row has a record")
            .clone();
        let r = &self.globals.resolutions;
        let mut derivatives = zero_derivatives(&self.numeric_geometry(&record), r.linear, r.angular);
        let n = self.subdiagram_n_freedoms(s, row.dependee);
        if !(0..n).any(|c| super::scaling::fixed_type(&record, c) == 0) {
            return;
        }
        assert!(
            self.geometry(record.node).type_bit & SET_TYPE_BITS == 0
                && self.geometry(row.dependee).type_bit & SET_TYPE_BITS == 0,
            "the set record of DCM2_dependence_row::write_derivative (0x718cb0) comes with task N.3 (dependence row)"
        );
        let angle = if self.geometry(row.dependee).kind.0 == 17 {
            2
        } else {
            self.subdiagram_angle_component(s, row.dependee)
        };
        let rows = j.rows();
        let mut base = vec![0.0; rows];
        for child in &row.children {
            self.child_residual(s, child.row, &mut base);
        }
        assert!(
            !self.has_regenerated_parametric_dependee(row.dependent),
            "the regenerated parametric dependees of update_curve (0x713780) come with task N.3 (dependence row)"
        );
        let dependents = self.collect_dependents(s, row);
        let mut flags = ChildFlags::new(row.children.len());
        let mut increments = [0.0; MAX_COMPONENTS];
        let mut offsets = [0.0; MAX_COMPONENTS];
        let mut last = 0;
        let mut first = true;
        for c in 0..n {
            if super::scaling::fixed_type(&record, c) != 0 {
                continue;
            }
            let h = if usize::try_from(angle).ok() == Some(c) {
                row.angle_step
            } else {
                row.step
            };
            if last != 0 {
                increments[last - 1] = 0.0;
            }
            let undo = 0.0 - offsets[last];
            offsets[last] = 0.0;
            offsets[c] = h;
            increments[last] = undo;
            increments[c] = h;
            let mut backward = true;
            if self.update_curve(s, row, &dependents, &increments, &mut flags) {
                let plus = self.children_residuals(s, row, rows, &flags);
                self.calculate_derivatives(s, row, &plus, &base, c, h, &mut flags);
                backward = flags.any_outside();
            }
            if backward {
                increments[c] = -2.0 * h;
                offsets[c] = -h;
                if c != 0 {
                    increments[last] = 0.0;
                    offsets[last] = 0.0;
                }
                if self.update_curve(s, row, &dependents, &increments, &mut flags) {
                    let minus = self.children_residuals(s, row, rows, &flags);
                    self.calculate_derivatives(s, row, &minus, &base, c, -h, &mut flags);
                }
            }
            last = c;
            first = false;
        }
        for (x, o) in increments.iter_mut().zip(&offsets).take(n) {
            *x = -o;
        }
        // The stack A is empty (refer to the test above), thus its count is not more than 1.
        if dependents.len() <= 1 && self.restore_regeneration_cache(&cache) {
            self.move_dependees(s, row, &increments);
        } else if !self.update_curve(s, row, &dependents, &increments, &mut flags) || flags.any_outside() {
            return;
        }
        if first {
            return;
        }
        assert!(
            !(7..=10).contains(&self.geometry(record.node).kind.0),
            "convert_to_set_derivatives of DCM2_dependence_row::write_derivative (0x718cb0) comes with task N.3 \
             (dependence row)"
        );
        for (i, child) in row.children.iter().enumerate() {
            let m = Self::child_row(s, child.row);
            if m.n_active_rows() == 0 || !flags.calculated[i] {
                continue;
            }
            let count = m.numbers.len();
            let matrix = child.matrix.borrow();
            for (index, &number) in m.numbers.iter().enumerate() {
                let Ok(number) = usize::try_from(number) else {
                    continue;
                };
                for col in 0..CHILD_COLUMNS {
                    derivatives.values[col] = matrix[index + count * col];
                }
                let values = GeometryDerivatives { ..derivatives };
                self.write_derivative_terms(s, &record, number, &values, j, limits);
            }
        }
    }

    /// Slot 52 of the node data of `g` (`an_interp_dependent_spline`): a spline with the dependence `INTERP` (1).
    /// O(1).
    pub(super) fn interp_dependent(&self, g: Id<GNode>) -> bool {
        self.geometry(g).kind == GeometryKind::SPLINE && self.spline(g).dependence == 1
    }

    /// The test of the stack A of `write_derivative` (0x718cb0): an active DEPENDENCE or OFFSET bond of `dependent`
    /// (its dependent) whose dependee (slot 308) is of the type 5 or 6 and a regenerated parametric
    /// (`a_regenerated_parametric`). O(b) in the bonds.
    fn has_regenerated_parametric_dependee(&self, dependent: Id<GNode>) -> bool {
        self.active_bonds(dependent).into_iter().any(|h| {
            let d = self.bonds[h].d_node;
            if !matches!(self.d_nodes[d].kind.0, 15 | 24) {
                return false;
            }
            let [g, e] = self.d_ends(d);
            g == dependent && matches!(self.geometry(e).kind.0, 5 | 6)
        })
    }

    /// Slot 304 (`write_residual`) of the matrix row of a child with an active row (and the byte +68, which the
    /// constructor of `DCM2_matrix_row` sets). O(1) for a parametric row.
    ///
    /// The slot of each class of the list +304 is the slot of [`Self::residuals`] (0x75e3e0): `pp_on_l` (0x71ae90),
    /// and [`Self::write_residual`] for the dimension row (0x719da0), the parametric row (0x71b0d0), the radius row
    /// (0x71a620), the star row (0x71aa20), and the singular tangent row (0x71ad40).
    ///
    /// # Panics
    ///
    /// For a child of the list +336 (the minimum residual of `min_row`, task N.3, dependence row), and for the
    /// panics of the residual writers.
    fn child_residual(&self, s: &Subdiagram, row: ChildRow, r: &mut [f64]) {
        let m = Self::child_row(s, row);
        if m.n_active_rows() == 0 {
            return;
        }
        assert!(
            matches!(row, ChildRow::Row(_)),
            "the residual of a child of a dependence row in the list +336 of the minimum rows comes with task N.3 \
             (dependence row)"
        );
        match &m.pp_on_l {
            Some(pp) => self.pp_on_l_write_residual(m, pp, r),
            None => self.write_residual(s, m, r),
        }
    }

    /// The residuals of the children of `row` that do not have the byte +72, in a new zero vector of `rows` values.
    /// O(m).
    fn children_residuals(&self, s: &Subdiagram, row: &DependenceRow, rows: usize, flags: &ChildFlags) -> Vec<f64> {
        let mut r = vec![0.0; rows];
        for (child, &outside) in row.children.iter().zip(&flags.outside) {
            if !outside {
                self.child_residual(s, child.row, &mut r);
            }
        }
        r
    }

    /// `DCM2_dependence_row::calculate_derivatives(R, R0, c, h)` (0x714110). O(m) in the rows of the children.
    ///
    /// Each child with no byte +72 gets the byte +73. For each active row i of the child with the row number k, the
    /// entry (i, c) of the matrix of the child becomes (R\[k\] − R0\[k\]) / h. An interpolation dependent (slot 52)
    /// gives 0.0 if |R\[k\] − R0\[k\]| < S·ε (`cmpltsd` and `blendvpd`), with S the size (+240) and ε the relative
    /// resolution. A rho variable dependee (slot 311) is not in the port.
    #[allow(clippy::too_many_arguments)]
    fn calculate_derivatives(
        &self,
        s: &Subdiagram,
        row: &DependenceRow,
        r: &[f64],
        r0: &[f64],
        c: usize,
        h: f64,
        flags: &mut ChildFlags,
    ) {
        let size = s.size.as_ref().map_or(0.0, |z| z.size);
        let tolerance = size * self.globals.resolutions.relative;
        let interp = self.interp_dependent(row.dependent);
        for (i, child) in row.children.iter().enumerate() {
            if flags.outside[i] {
                continue;
            }
            flags.calculated[i] = true;
            let m = Self::child_row(s, child.row);
            let count = m.numbers.len();
            let mut matrix = child.matrix.borrow_mut();
            for (index, &number) in m.numbers.iter().enumerate() {
                let Ok(k) = usize::try_from(number) else {
                    continue;
                };
                let difference = r[k] - r0[k];
                let mut d = difference / h;
                if interp && difference.abs() < tolerance {
                    d = 0.0;
                }
                matrix[index + count * c] = d;
            }
        }
    }

    /// `DCM2_dependence_row::update_curve(A, D, increments)` (0x713780): the move of the dependee and the regeneration
    /// of the dependents. The result is `false` if a regeneration failed. O(d) in the dependents, plus the
    /// regenerations.
    ///
    /// 1. Each child loses the byte +72.
    /// 2. `canonical_modify(increments, n)` of the dependee and of each identical dependee (+112), with n =
    ///    `n_freedoms(dependee)`.
    /// 3. An interpolation dependent (slot 52) calls [`Self::regenerate_interp_dependent`] (0x7134b0): the result 0
    ///    gives `true` and the result 1 gives `false` at once. The result 2 continues.
    /// 4. The stack A (empty in the port) regenerates the regenerated parametric dependees.
    /// 5. Each node of the stack D from its top that is not a rigid copy (slot 304) gets [`Self::dependence_regenerate`].
    ///
    /// # Panics
    ///
    /// For the panics of the callees.
    fn update_curve(
        &mut self,
        s: &Subdiagram,
        row: &DependenceRow,
        dependents: &[Id<GNode>],
        increments: &[f64; MAX_COMPONENTS],
        flags: &mut ChildFlags,
    ) -> bool {
        flags.outside.fill(false);
        self.move_dependees(s, row, increments);
        if self.interp_dependent(row.dependent) {
            match self.regenerate_interp_dependent(row) {
                0 => return true,
                1 => return false,
                _ => {}
            }
        }
        let mut ok = true;
        for &g in dependents.iter().rev() {
            if !self.dependence_regenerate(s, row, g, flags) {
                ok = false;
            }
        }
        ok
    }

    /// `canonical_modify(increments, n)` of the dependee of `row` and of each identical dependee (+112), with n =
    /// `n_freedoms(dependee)`. O(k) in the identical dependees.
    fn move_dependees(&mut self, s: &Subdiagram, row: &DependenceRow, increments: &[f64; MAX_COMPONENTS]) {
        for &g in std::iter::once(&row.dependee).chain(&row.identical) {
            let record = Self::numeric_record(s, g)
                .expect("a dependee of a dependence row has a record")
                .clone();
            self.canonical_modify(&record, increments);
        }
    }

    /// `DCM2_dependence_row::regenerate_interp_dependent()` (0x7134b0) of the interpolation dependent of `row`: 0 if
    /// the fast solve moved the curve, 1 if it failed, and 2 if the function did not act. O(1) for the result 2.
    ///
    /// The result is 2 if the node data (slot 58) has no `DCM2_spline_solver` (+376) or the solver has no factored
    /// matrix (+8), if the dependent is in a set (`my_set(false)`), or if the parameterisation (+48) is not 0. These
    /// tests change nothing, thus a parameterisation that is not 0 gives 2 for each solver. Else, for the first
    /// condition (`ic_node(i, false)`, not of the type 6) on the dependee, `DCM2_spline_solver::fast_solve`
    /// (0x2cc410) moves the control points with the factored matrix of the last solve.
    ///
    /// Measured with `gdb` in the generated CAD model of seed 13592: each of the 30 calls finds a solver with a
    /// factored matrix, no set, and the parameterisation 2, and gives 2.
    ///
    /// # Panics
    ///
    /// For the parameterisation 0 (the solver of the node data and `fast_solve`, task N.3, dependence row).
    fn regenerate_interp_dependent(&self, row: &DependenceRow) -> u32 {
        let g = row.dependent;
        if self.my_set(g).is_some() || self.spline(g).parameterisation != 0 {
            return 2;
        }
        panic!(
            "the fast_solve (0x2cc410) of DCM2_dependence_row::regenerate_interp_dependent (0x7134b0) comes with task \
             N.3 (dependence row)"
        )
    }

    /// `DCM2_dependence_row::regenerate(g)` (0x713190): the regeneration of a dependent `g` with a smaller linear
    /// accuracy, and the test of the help parameters of the children on `g`. The result is the result of the
    /// regeneration. O(m) in the children, plus the regeneration.
    ///
    /// 1. With Lg the linear accuracy (g2 globals +88) and m = `fmin(a_lin, 0.1·h)` (a_lin +272 of the subdiagram,
    ///    h the step +128), Lg > m sets m. Then `regenerate_during_compute(false, true)` (0x8fd980), and Lg gets its
    ///    old value. A failure gives `false` at once.
    /// 2. Slot 80 of each child (0x6cf370 for each row class of the port, read with `gdb` from the vtables) does
    ///    nothing. A child that is not a parametric row or a parameter row has no parameter (slot 29 is the base
    ///    function 0x6cfae0).
    /// 3. With limits (slot 66, hi and lo) and the parametric accuracy p (slot 187): the numeric parameter of each
    ///    child on `g` (slot 29, `parameter_with_base`) with a value v > hi + p or lo − p > v gives the child the byte
    ///    +72. Before the test, a parameter fixed during the solve (+52 is 2) gets `set_value(lo)` for the limit 1
    ///    (+92) and `set_value(hi)` for the limit 2.
    ///
    /// `update_variables` (0xace960) writes the limit into the value of a parameter fixed during the solve, and the
    /// limits of a spline do not change when its control points move. Thus the write gives the same bits. Measured with
    /// `gdb` in the generated CAD model of seed 791: 7161 calls (each gives `true`), and each of the 2121 calls of
    /// `set_value` from this function writes the value 0x0000000000000000 (the limit 1, lo) over the same bits.
    ///
    /// # Panics
    ///
    /// For a write of a limit that changes the value of a parameter fixed
    /// during the solve (the port reads the rows of an immutable subdiagram), and for the panics of
    /// `regenerate_during_compute` (task N.3, dependence row).
    fn dependence_regenerate(
        &mut self,
        s: &Subdiagram,
        row: &DependenceRow,
        g: Id<GNode>,
        flags: &mut ChildFlags,
    ) -> bool {
        let old = self.globals.linear_accuracy;
        let bound = s.a_lin.min(0.1 * row.step);
        if old > bound {
            self.globals.linear_accuracy = bound;
        }
        let ok = self.regenerate_during_compute(g, false, true);
        self.globals.linear_accuracy = old;
        if !ok {
            return false;
        }
        if self.geometry(g).kind != GeometryKind::SPLINE {
            return true;
        }
        let limits = self.spline(g).limits;
        if !limits.limited {
            return true;
        }
        let accuracy = limits.accuracy(self.globals.resolutions.relative);
        for (i, child) in row.children.iter().enumerate() {
            let m = Self::child_row(s, child.row);
            if m.n_active_rows() == 0 {
                continue;
            }
            // Slot 29 (`parameter_with_base`) of each class other than the parametric row and the parameter row is the
            // base function 0x6cfae0, which gives null. `DCM2_parameter_row::parameter_with_base` (0x6d4fc0) gives its
            // numeric parameter (+88) if `g` is the offset base of the g node of the first bond of its d node.
            // `offset_base` (slot 13 of the node data) of a g node with no offset is the node itself. A
            // `DCM2_sing_tang_para_row` (0x6d4ee0) gives its help parameter (+176) for g2.
            let q = if let Some(p) = m.parametric.as_deref() {
                p.parameters.iter().find(|q| q.g == g)
            } else if let Some(r) = m.parameter.as_deref() {
                self.parameter_row_owner(s, r).filter(|_| self.d_ends(r.d)[0] == g)
            } else if let Some(st) = &m.singular {
                self.singular_parameter_with_base(s, st, g)
            } else {
                None
            };
            let Some(q) = q else {
                continue;
            };
            let v = q.numeric.value;
            if q.numeric.fixed == super::parametric_row::PARAMETER_FIXED_DURING_SOLVE {
                let at_limit = match q.numeric.limit {
                    1 => Some(limits.lo),
                    2 => Some(limits.hi),
                    _ => None,
                };
                assert!(
                    at_limit.is_none_or(|t| t.to_bits() == v.to_bits()),
                    "the set_value (0x74f6f0) of DCM2_dependence_row::regenerate (0x713190) that moves a parameter fixed \
                     during the solve to its limit comes with task N.3 (dependence row)"
                );
            }
            if v > limits.hi + accuracy || limits.lo - accuracy > v {
                flags.outside[i] = true;
            }
        }
        true
    }

    /// `DCM2_dependence_row::dependee_has_influence() const` (0x714500): `true` if a step of the dependee can change
    /// a child. O(m·p) in the children and the degree.
    ///
    /// 1. A dependent that is not a spline, an interpolation dependent (slot 52), or a set dependee gives `true`.
    /// 2. A child whose row has no numeric parameter (slot 27), or whose d node (slot 82) has the type 25, gives
    ///    `true`. Slot 27 gives 0 for each class of the port other than `DCM2_parametric_row` (0x6cf9f0) and
    ///    `DCM2_equal_derivative_row` (0x6cfc10, its one help parameter): a dimension row, a radius row, a `pp_on_l`
    ///    row, a singular tangent row, and a star row take the base function (0x6cf9d0). A `DCM2_parameter_row`
    ///    (0x6cf9e0) has the numeric parameter of its owner row after `get_parameters`. The rows of the other classes
    ///    that override the slot (`DCM2_normal_row`, `DCM2_curve_length_row`, and `DCM2_cp_parametric_row`) are not in
    ///    the port.
    /// 3. For each numeric parameter of a child on the dependent (the base of its geometry, slot 177): the span s of
    ///    its value (`span_index` with the side −1) and the control points s − p thru s (p the degree). A control
    ///    point with an identity class (+144) more than 0 and equal to the class of the dependee gives `true`. A
    ///    periodic spline first maps the value into the period of the knots (`map_to_period` with E, plus the period
    ///    for a result less than lo), and the control point indices wrap: (n + i) % n.
    /// 4. Else `false`.
    ///
    /// # Panics
    ///
    /// For a discontinuity at the value (`is_discon`, task N.3, dependence row).
    #[must_use]
    pub fn dependee_has_influence(&self, s: &Subdiagram, row: &DependenceRow) -> bool {
        let dependent = row.dependent;
        if self.geometry(dependent).kind != GeometryKind::SPLINE
            || self.interp_dependent(dependent)
            || self.geometry(row.dependee).type_bit & SET_TYPE_BITS != 0
        {
            return true;
        }
        let spline = self.spline(dependent);
        let limits = spline.limits;
        let n = i64::try_from(spline.control_nodes.len()).expect("the number of control points fits in an i64");
        let curve = &spline.curve;
        let class = self.g_nodes[row.dependee].identity_class;
        let original = self.split_original(dependent);
        for child in &row.children {
            let m = Self::child_row(s, child.row);
            // Slot 27 (`n_numeric_parameters`) of a row that is not a parametric row is the base function 0x6cf9d0,
            // which gives 0. An equal derivative row has one help parameter (0x6cfc10 gives 1, and slot 28,
            // `numeric_parameter(0)`, 0x6cfa90, gives the numeric parameter +80 of its subdiagram parameter).
            // A parameter row (`n_numeric_parameters`, 0x6cf9e0) has one numeric parameter after `get_parameters`:
            // the parameter of its owner row.
            let (d, parameters) = if let Some(r) = m.parameter.as_deref() {
                let Some(q) = self.parameter_row_owner(s, r) else {
                    return true;
                };
                (r.d, core::slice::from_ref(q))
            } else if let Some(p) = m.parametric.as_deref() {
                (p.d, p.parameters.as_slice())
            } else if let Some(e) = m.equal_derivative.as_deref() {
                (e.d, core::slice::from_ref(&e.parameter))
            } else {
                return true;
            };
            if self.d_nodes[d].kind.0 == PATTERN_D_NODE {
                return true;
            }
            for q in parameters {
                if self.split_original(s.record(q.record).node) != original {
                    continue;
                }
                let t = q.numeric.value;
                let _ = self.help_parameter_limits(dependent, "dependee_has_influence (0x714500)");
                let same_class = |i: usize| {
                    self.control_point(dependent, i).is_some_and(|cp| {
                        self.g_nodes[cp].identity_class > 0 && self.g_nodes[cp].identity_class == class
                    })
                };
                let influenced = if limits.limited {
                    let span = curve.span_index(t, Side::Lower);
                    let first = span.saturating_sub(curve.degree);
                    (first..=span).any(same_class)
                } else {
                    // A periodic spline: t in the period of the knots p and n − p − 1 (`map_to_period` with E), plus
                    // the period if it is less than lo. The control points s − p thru s wrap at n: (n + i) % n.
                    let relative = self.globals.resolutions.relative;
                    let mut u = crate::model::help_parameter::map_to_period(t, relative, limits.hi, limits.lo);
                    if limits.lo > u {
                        u += limits.hi - limits.lo;
                    }
                    let span = i64::try_from(curve.span_index(u, Side::Lower)).expect("a span fits in an i64");
                    let first = span - i64::try_from(curve.degree).expect("the degree fits in an i64");
                    (first..=span).any(|i| same_class(usize::try_from((n + i) % n).expect("a wrapped index")))
                };
                if influenced {
                    return true;
                }
            }
        }
        false
    }
}
