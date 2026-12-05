//! `DCM2_parameter_row` (vtable 0xdecf80, constructor 0x6dfbd0) and its two subclasses of the port: the
//! `DCM2_fixed_parameter_row` (vtable 0xded7c0, constructor 0x6dfdb0) and the `DCM2_equal_parameter_row` (vtable
//! 0xdeda80, constructor 0x6e1480). `d_node_row` (0xab1720, case 0x2E) makes one of them for a PARAMETER_VALUE d node
//! (the type 46):
//!
//! 1. Slot 78 (`var_para_d_node`) of each d node of the port is the base function, which gives `false`. Thus
//!    `DCM2_d_node::interp_parameter_bond` (0x408d10) decides first: a `DCM2_interp_parameter_row` (not in the port).
//! 2. An internal equal parameter value (`an_internal_equal_parameter_value`, the handler +288 of an equal parameter)
//!    gets a `DCM2_equal_parameter_row`.
//! 3. Else, with the byte +368 of the subdiagram clear, a `DCM2_fixed_parameter_row`. The port does not write the
//!    byte.
//!
//! Each row is a `DCM2_dimension_row` with the d node at +72 and one row. Then +80 is the p node of the d node
//! (`DCM2_g_node::parameter_node(d)`, 0x854dc0, of the g node of the first bond), +88 the numeric parameter, and the
//! byte +96 tells if the row owns its numeric parameter. The equal row adds +104 (the p node of the defining hes node)
//! and +112 (the equal parameter). The relocations of the vtables give these slots of the dimension row base:
//!
//! | Slot | `DCM2_fixed_parameter_row` | `DCM2_equal_parameter_row` |
//! |---|---|---|
//! | 208, 224, `numeric_parameter` | 0x6cf900, 0x6cfa70: +88 | the same |
//! | 216, `n_numeric_parameters` | 0x6cf9e0: 1 if +88 is not null | the same |
//! | 232, `parameter_with_base` | 0x6d4fc0 | the same |
//! | 272, `allocate_variables` | 0x6d9f50: 0 without the byte +96 | the same |
//! | 280, `write_derivative` | 0x70f440 | 0x70f470 |
//! | 288, 296, the second derivatives | 0x703930 (no entry, no flag), 0x703940 (no column) | the same |
//! | 304, `write_residual` | 0x71c9c0 (`DCM2_parameter_row`) | 0x71cd70 |
//! | 384, `solved` | 0x6cf4d0: tol1 > \|r\| | the same |
//! | 416, `type` | 0x6cef40: 24 | 0x6cef50: 26 |
//! | 424, `measure_variable_g` | 0x6e32b0: empty | the same |
//! | 432, `get_parameters` | 0x6d70b0 | the same |
//! | 448, `omit_from_solve_constraints` | 0x6cfc60: `level != 0` | the same |
//! | 568, `affected_by_regeneration` | the dimension row (0x6d5400) | 0x6d3d00 |
//! | 584, `possible_occ_row` | 0x6d5f30 | 0x6cfce0: 0 |
//! | 640, `update_pruned_parameters` | 0x6d2f00: only with the byte +96 | the same |
//! | 648, `set_allow_move_off_dcon` | 0x6d0030: the byte +72 of +88 | the same |
//!
//! # The measured path (`gdb` in the wide sessions of the seeds 1, 515, and 2433)
//!
//! `get_parameters` of each row finds the numeric parameter of a different row: the parametric row of the d node of
//! the bond (+112) of the p node. The byte +96 stays clear, thus `allocate_variables` gives 0, and the column of the
//! numeric parameter comes from the parametric row. The port keeps the key of the shared parameter (the d node and the
//! bond), and reads the parameter in the owner row (refer to [`ParameterRow::shared`]).

use dcm_frustum::app::Application;
use dcm_matrix::Matrix;

use super::parametric_row::{NumericParameter, SubdiagramParameter};
use super::process::MatrixRow;
use super::solve::RowAt;
use super::subdiagram::Subdiagram;
use crate::model::arena::Id;
use crate::model::help_parameter::map_to_period;
use crate::system::System;
use crate::system::equal_distance::EqualLink;
use crate::system::nodes::{Bond, DNode, FixedState, GNode};
use crate::system::p_node::PNode;

/// The type of a `DCM2_fixed_parameter_row`: slot 52 (`type`, 0x6cef40) gives 24.
pub const FIXED_PARAMETER_ROW_TYPE: i32 = 24;

/// The type of a `DCM2_equal_parameter_row`: slot 52 (`type`, 0x6cef50) gives 26.
pub const EQUAL_PARAMETER_ROW_TYPE: i32 = 26;

/// The type of a `DCM2_var_parameter_row`: slot 52 (`type`, 0x6cef60) gives 29.
pub const VAR_PARAMETER_ROW_TYPE: i32 = 29;

/// The class of a parameter row.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ParameterRowKind {
    /// A `DCM2_fixed_parameter_row` (vtable 0xded7c0)
    Fixed,
    /// A `DCM2_equal_parameter_row` (vtable 0xdeda80)
    Equal,
    /// A `DCM2_var_parameter_row` (vtable 0xdedd40, constructor 0x6dfcc0): the row of the `DCM2_var_para_d_node` of
    /// the variable of the terms of a p node
    Var,
}

/// A `DCM2_parameter_row`: the fields after the `DCM2_dimension_row` (+72 is the d node).
#[derive(Clone, PartialEq, Eq, Debug)]
pub struct ParameterRow {
    /// The class of the row
    pub kind: ParameterRowKind,
    /// The PARAMETER_VALUE d node (+72)
    pub d: Id<DNode>,
    /// The p node (+80): `DCM2_g_node::parameter_node(d)` (0x854dc0) of the g node of the first bond of the d node
    pub p_node: Option<Id<PNode>>,
    /// The numeric parameter (+88) as the key of its owner row: the d node and the bond of `numeric_parameter(d, h)`
    /// (slot 208) that `get_parameters` asked. `None` before `get_parameters` (slot 432).
    pub shared: Option<(Id<DNode>, Id<Bond>)>,
    /// The equal parameter (+112) of an equal row: slot 272 (`equal_para`) of slot 77 (`equal_size`) of the d node
    pub equal: Option<Id<GNode>>,
}

/// Slot 208 (`numeric_parameter(d, h)`) of a row that owns numeric parameters: the index of the parameter of the
/// bond `h` of `d` in [`MatrixRow::numeric_parameters`], or `None`. O(1).
///
/// - `DCM2_parametric_row` (0x6cf930): the first help parameter (+80) for the first bond (+120) of its d node, the
///   second (+88) for its pair.
/// - `DCM2_equal_derivative_row` (0x6cf970): its help parameter for the first bond of its d node.
/// - The other rows of the port own no numeric parameter: the base function (0x6cf8f0) gives null, and a parameter row
///   gives its shared parameter (refer to [`System::parameter_get_parameters`]).
fn owned_parameter<F: Application>(system: &System<F>, row: &MatrixRow, d: Id<DNode>, h: Id<Bond>) -> Option<usize> {
    let [h1, h2] = system.d_nodes[d].bonds;
    if let Some(p) = row.parametric.as_deref() {
        if p.d != d {
            return None;
        }
        return if h == h1 { Some(0) } else { (h == h2).then_some(1) };
    }
    if let Some(e) = row.equal_derivative.as_deref() {
        return (e.d == d && h == h1).then_some(0);
    }
    None
}

impl<F: Application> System<F> {
    /// The fields of a parameter row of the PARAMETER_VALUE `d` after the base `DCM2_dimension_row`. `make_rows` makes
    /// the matrix row and regenerates the two ends first. O(h) in the hes nodes of an equal parameter.
    ///
    /// - The base `DCM2_parameter_row` (0x6dfbd0): +80 gets `DCM2_g_node::parameter_node(d)` of the g node of the
    ///   first bond, +88 is null, and the byte +96 is clear.
    /// - An equal row (0x6e1480) then gets +104 = null, and +112 = slot 272 (`equal_para`) of slot 77 (`equal_size`)
    ///   of the d node. With no defining hes node (`DCM2_equal_size::defining`, 0x487770),
    ///   [`Self::equal_para_initialise_value_for_row`] writes the size of the equal parameter. +104 gets the p node of
    ///   the defining hes node, or of the first hes node whose p node is fixed, or of the d node. No slot of the row
    ///   reads +104, thus the port does not keep it.
    ///
    /// # Panics
    ///
    /// For an equal row of a d node with no equal parameter, and for the panics of the steps.
    pub fn make_parameter_row(&mut self, d: Id<DNode>, kind: ParameterRowKind) -> ParameterRow {
        let g1 = self.d_ends(d)[0];
        let p_node = self.g_parameter_node(g1, d);
        let equal = match kind {
            ParameterRowKind::Fixed | ParameterRowKind::Var => None,
            ParameterRowKind::Equal => {
                let equal = self
                    .equal_size_of_d(d)
                    .filter(|&g| self.is_equal_para(g))
                    .expect("slot 272 (equal_para) of the equal size of an internal equal parameter value");
                if self.equal_size_defining(equal).is_none() {
                    self.equal_para_initialise_value_for_row(equal);
                }
                Some(equal)
            }
        };
        ParameterRow {
            kind,
            d,
            p_node,
            shared: None,
            equal,
        }
    }

    /// `DCM2_equal_para::initialise_value_for_row()` (0x484940) of the equal parameter `g`: the size from the
    /// parameters of the p nodes of its hes nodes. O(h) in the hes nodes.
    ///
    /// The walk takes the hes nodes from the head of the list +528. The first hes node whose p node is fixed (+248 is
    /// 0) gives its value (`DCM2_p_node::parameter_value`). With no such node, the value is the mean of the values of
    /// all hes nodes: each value adds to the sum (`value + sum`), and the sum divides by the count. Then the scalar
    /// freedom gets the value (`set_value(v, false)`), and +552 gets it. An empty list gives no change.
    pub fn equal_para_initialise_value_for_row(&mut self, g: Id<GNode>) {
        let hes = self.equal_size(g).hes.clone();
        if hes.is_empty() {
            return;
        }
        let mut sum = 0.0;
        let mut count = 0_u32;
        let mut fixed = None;
        for &x in &hes {
            let Some(EqualLink::Parameter { p_node, .. }) = self.d_nodes[x].equal else {
                panic!("initialise_value_for_row (0x484940): the d node of a hes node has no equal parameter handler");
            };
            let value = self.p_node_parameter_value(p_node);
            if self.p_nodes.nodes[p_node].fixed == FixedState::FIXED {
                fixed = Some(value);
                break;
            }
            // `addsd xmm0, [sum]`: the IEEE sum does not change with the order of the two operands.
            sum += value;
            count += 1;
        }
        let v = fixed.unwrap_or_else(|| sum / f64::from(count));
        let state = self.globals.apply_state;
        let es = self.equal_size_mut(g);
        es.set_value_in(state, v);
        es.size = v;
    }

    /// `DCM2_parameter_row::get_parameters()` (slot 432, 0x6d70b0) of each parameter row of `s`, from the head of the
    /// list +304. `process_for_resolve` and `process_for_compute` call slot 432 of each row before slot 272
    /// (`allocate_variables`). Slot 432 of the other row classes gives 1 with no write. O(m²) in the rows.
    ///
    /// A row with a numeric parameter (+88) gives 1 at once. Else, with b the bond (+112) of the p node (+80) and D
    /// the d node of b, the walk asks slot 208 (`numeric_parameter(D, b)`) of each other row, from the next row (+16)
    /// of the circular list. The first parameter that a row gives goes into +88. A parameter row gives its own +88:
    /// the walk reads it only after `get_parameters` of that row, and it is the parameter of the same owner row. Thus
    /// the port keeps the key (D, b), and [`Self::parameter_row_numeric`] reads the parameter in the owner row.
    ///
    /// # Panics
    ///
    /// For a row with no p node, and if no other row has the parameter: the row then makes its own
    /// `DCM2_numeric_parameter` (a CURVE_LENGTH with the status 11, or `dm_parametric_dimension_point`), which is not
    /// in the port (task N.3, part p).
    pub fn parameter_get_parameters(&self, s: &mut Subdiagram) {
        let order: Vec<usize> = s
            .rows_from_head()
            .into_iter()
            .filter_map(|at| match at {
                RowAt::Matrix(i) => Some(i),
                RowAt::Equation(_) => None,
            })
            .collect();
        for &i in &order {
            let Some(row) = s.rows[i].parameter.as_deref() else {
                continue;
            };
            if row.shared.is_some() {
                continue;
            }
            let p = row
                .p_node
                .expect("get_parameters (0x6d70b0) of a parameter row with no p node (+80)");
            let h = self.p_nodes.nodes[p].bond;
            let d = self.bonds[h].d_node;
            let owner = s
                .rows
                .iter()
                .enumerate()
                .any(|(k, x)| k != i && owned_parameter(self, x, d, h).is_some());
            assert!(
                owner,
                "get_parameters (0x6d70b0) of a parameter row whose p node has no row with its numeric parameter: the \
                 own DCM2_numeric_parameter comes with task N.3 (part p)"
            );
            s.rows[i].parameter.as_deref_mut().expect("a parameter row").shared = Some((d, h));
        }
    }

    /// The subdiagram parameter that holds the numeric parameter (+88) of the parameter row `row` in its owner row of
    /// `s`, or `None` before `get_parameters`. O(m) in the rows.
    #[must_use]
    pub fn parameter_row_owner<'a>(&self, s: &'a Subdiagram, row: &ParameterRow) -> Option<&'a SubdiagramParameter> {
        let (d, h) = row.shared?;
        s.rows
            .iter()
            .find_map(|x| owned_parameter(self, x, d, h).map(|i| &x.numeric_parameters()[i]))
    }

    /// The numeric parameter (+88) of the parameter row `row` in its owner row of `s` (refer to
    /// [`Self::parameter_get_parameters`]). O(m) in the rows.
    ///
    /// # Panics
    ///
    /// Before `get_parameters`, and if the owner row is not in `s`.
    #[must_use]
    pub fn parameter_row_numeric<'a>(&self, s: &'a Subdiagram, row: &ParameterRow) -> &'a NumericParameter {
        let (d, h) = row
            .shared
            .expect("the numeric parameter (+88) of a parameter row after get_parameters (0x6d70b0)");
        s.rows
            .iter()
            .find_map(|x| owned_parameter(self, x, d, h).map(|i| &x.numeric_parameters()[i].numeric))
            .expect("the owner row of the numeric parameter of a parameter row is in the subdiagram")
    }

    /// The parameter `t` of the curve `g` for the residual of a parameter row: slot 225 (`mapped_parameter`) of the
    /// geometry, after `map_to_period(t, 10ε, hi, lo)` if slot 66 (`parametric_limits`) gives no limits. Slot 225 is
    /// the identity for an ellipse and a spline (refer to [`Self::help_parameter_limits`]). O(k) in the knots of a
    /// spline.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::help_parameter_limits`].
    fn parameter_residual_values(&self, g: Id<GNode>, t: f64, target: f64, reader: &str) -> (f64, f64) {
        let limits = self.help_parameter_limits(g, reader);
        if limits.limited {
            return (t, target);
        }
        let zero = self.globals.resolutions.relative;
        (
            map_to_period(t, zero, limits.hi, limits.lo),
            map_to_period(target, zero, limits.hi, limits.lo),
        )
    }

    /// Slot 304 (`write_residual(r)`) of a parameter row: `DCM2_parameter_row::write_residual` (0x71c9c0) of a fixed
    /// row and of a var row, `DCM2_equal_parameter_row::write_residual` (0x71cd70) of an equal row. O(m + h) in the rows and the hes
    /// nodes.
    ///
    /// With t the value of the numeric parameter (+88), the residual of the first row number is (t′ − v′)·S:
    ///
    /// - A fixed row: v is `parameter(true)` (slot 4) of the help object of the p node (+80,
    ///   `DCM2_p_node::enquire_help_point`, 0x853070), because the byte +448 of the subdiagram is clear. The curve is
    ///   the geometry of the help object (slot 33): the curve of the p node. S is the parameter scale (+48) of the
    ///   record of the first end of the d node.
    /// - An equal row: v is slot 377 (the size) of the equal parameter (+112). The curve is
    ///   `DCM2_equal_para::parametric(true)` (0x485880): the first hes node from the head whose curve (the end of its
    ///   d node whose original is the curve of its p node) has a record. S is the parameter scale of that record.
    ///
    /// t′ and v′ are the values on the curve: slot 225 (`mapped_parameter`, the identity for an ellipse and a spline)
    /// after `map_to_period(t, 10ε, hi, lo)` if slot 66 (`parametric_limits`) gives no limits.
    ///
    /// # Panics
    ///
    /// For a row with no active row number, before `get_parameters`, for an equal row with no curve with a record (the
    /// original reads a null node), and for the panics of the reads.
    pub fn parameter_write_residual(&self, s: &Subdiagram, row: &MatrixRow, r: &mut [f64]) {
        let p = row.parameter.as_deref().expect("a parameter row");
        let t = self.parameter_row_numeric(s, p).value;
        let (curve, scale_node, target) = match p.kind {
            ParameterRowKind::Fixed | ParameterRowKind::Var => {
                let q = p
                    .p_node
                    .expect("DCM2_parameter_row::write_residual (0x71c9c0) of a row with no p node (+80)");
                let curve = self.parametric(q);
                // With the byte +448 and slot 13 (`parametric_end`) of the help object of the p node, the target is
                // the limit of slot 69 (`effective_limits`): the lower limit for the end 1, else the upper limit.
                let end = self.p_node_help_parametric_end(q);
                let target = if s.fixed_hp_pass && end != 0 {
                    let limits = self.help_parameter_limits(curve, "write_residual of a fixed help point");
                    if end == 1 { limits.lo } else { limits.hi }
                } else {
                    self.p_node_parameter_value(q)
                };
                (curve, self.d_ends(p.d)[0], target)
            }
            ParameterRowKind::Equal => {
                let equal = p.equal.expect("an equal parameter row has its equal parameter (+112)");
                let curve = self
                    .equal_para_parametric(s, equal)
                    .expect("DCM2_equal_para::parametric(true) (0x485880) gives a curve with a record");
                (curve, curve, self.equal_scalar_size(equal))
            }
        };
        let (t, target) = self.parameter_residual_values(curve, t, target, "write_residual of a parameter row");
        let scale = Self::numeric_record(s, scale_node)
            .expect("the curve of a parameter row has a record (numeric_geom)")
            .parameter_scale;
        let number = usize::try_from(row.numbers[0]).expect("the parameter row has an active row number");
        r[number] = (t - target) * scale;
    }

    /// `DCM2_equal_para::parametric(true)` (0x485880) of the equal parameter `g` in `s`: the first hes node from the
    /// head of the list +528 whose curve has a record (+296). The curve is the g node of the first bond of the d node
    /// of the hes node if its original (slot 62) is the curve of the p node of the hes node, else the g node of the
    /// second bond. `None` if no curve has a record. O(h·n) in the hes nodes and the records.
    ///
    /// # Panics
    ///
    /// For a hes node with no equal parameter handler (the original reads a null p node).
    #[must_use]
    pub fn equal_para_parametric(&self, s: &Subdiagram, g: Id<GNode>) -> Option<Id<GNode>> {
        self.equal_size(g).hes.iter().find_map(|&x| {
            let Some(EqualLink::Parameter { p_node, .. }) = self.d_nodes[x].equal else {
                panic!(
                    "DCM2_equal_para::parametric (0x485880): the d node of a hes node has no equal parameter handler"
                );
            };
            let [g1, g2] = self.d_ends(x);
            let curve = if self.parametric(p_node) == self.split_original(g1) {
                g1
            } else {
                g2
            };
            Self::numeric_record(s, curve).map(|_| curve)
        })
    }

    /// Slot 280 (`write_derivative(J, limits)`) of a parameter row. The row writes no step limit. O(m) in the rows.
    ///
    /// - A fixed row (0x70f440): with the column c of the numeric parameter (+88) of 0 or more, J\[row\]\[c\] becomes
    ///   1.0.
    /// - An equal row (0x70f470): with c of 0 or more and a parameter that is not fixed (the status 1 or 2), J\[row\]\[c\]
    ///   increases by 1.0. If the equal parameter has a record (+296), J\[row\]\[c0\] decreases by 1.0, with c0 the
    ///   column of the component 0 of the record (`comp(0)`).
    /// - A var row (0x70f510): with c of 0 or more and a parameter that is not fixed (the status +52 is not 1),
    ///   J\[row\]\[c\] becomes 1.0. If the variable (+144) of the p node has a record (+296), J\[row\]\[c0\] decreases by
    ///   1.0, with c0 the column of the component 0 of that record.
    ///
    /// # Panics
    ///
    /// For a row with no active row number, before `get_parameters`, and for an equal parameter or a variable whose
    /// component 0 has no column (the original writes at a negative index).
    pub fn parameter_write_derivative(&self, s: &Subdiagram, row: &MatrixRow, j: &mut Matrix) {
        let p = row.parameter.as_deref().expect("a parameter row");
        let number = usize::try_from(row.numbers[0]).expect("the parameter row has an active row number");
        let n = self.parameter_row_numeric(s, p);
        let column = usize::try_from(n.column).ok();
        match p.kind {
            ParameterRowKind::Fixed => {
                if let Some(c) = column {
                    *j.get_mut(number, c).expect("the row and the column are in J") = 1.0;
                }
            }
            ParameterRowKind::Var => {
                if let Some(c) = column
                    && n.fixed != super::parametric_row::PARAMETER_FIXED
                {
                    *j.get_mut(number, c).expect("the row and the column are in J") = 1.0;
                }
                let variable = p
                    .p_node
                    .and_then(|q| self.p_nodes.nodes[q].variable)
                    .and_then(|v| Self::numeric_record(s, v));
                if let Some(record) = variable {
                    let c = usize::try_from(record.columns[0]).expect(
                        "the component 0 of the variable of a var parameter row has a column (the original writes at \
                         a negative index)",
                    );
                    *j.get_mut(number, c).expect("the row and the column are in J") -= 1.0;
                }
            }
            ParameterRowKind::Equal => {
                if let Some(c) = column
                    && !n.fixed_or_fixed_during_solve()
                {
                    *j.get_mut(number, c).expect("the row and the column are in J") += 1.0;
                }
                let equal = p.equal.expect("an equal parameter row has its equal parameter (+112)");
                if let Some(record) = Self::numeric_record(s, equal) {
                    let c = usize::try_from(record.columns[0]).expect(
                        "the component 0 of the equal parameter of an equal parameter row has a column (the original \
                         writes at a negative index)",
                    );
                    *j.get_mut(number, c).expect("the row and the column are in J") -= 1.0;
                }
            }
        }
    }

    /// `DCM2_parameter_row::solved(r, tol1, tol2)` (slot 384, 0x6cf4d0): tol1 > |r| of the first row number
    /// (`comisd` with `seta`, thus a NaN is not solved). O(1).
    ///
    /// # Panics
    ///
    /// For a row with no active row number.
    #[must_use]
    pub fn parameter_row_solved(row: &MatrixRow, r: &[f64], tol1: f64) -> bool {
        let number = usize::try_from(row.numbers[0]).expect("the parameter row has an active row number");
        tol1 > r[number].abs()
    }

    /// Slot 584 (`possible_occ_row(a1)`) of a parameter row. O(1).
    ///
    /// - A fixed row (0x6d5f30): `false` with `a1` and the bit 0 of +296 or the type 2 of the d node, and `false` if
    ///   one end of the d node has the global fixed state 1. Else slot 632 ([`Self::solve_constraints_row`]).
    /// - An equal row and a var row (0x6cfce0): `false`.
    #[must_use]
    pub fn parameter_possible_occ_row(&self, row: &MatrixRow, a1: bool) -> bool {
        let p = row.parameter.as_deref().expect("a parameter row");
        if matches!(p.kind, ParameterRowKind::Equal | ParameterRowKind::Var) {
            return false;
        }
        let node = &self.d_nodes[p.d];
        if a1 && (node.flags & 1 != 0 || node.kind.0 == 2) {
            return false;
        }
        if self.d_ends(p.d).iter().any(|&g| self.global_fixed_state(g) == 1) {
            return false;
        }
        self.solve_constraints_row(row)
    }

    /// `DCM2_equal_parameter_row::affected_by_regeneration(g)` (slot 568, 0x6d3d00): `false` if the bond (+112) of the
    /// p node (+80) does not have the passive state 1 (+52). Else `true` if the identity class (+144) of the original
    /// of `g` (slot 62) is more than 0 and is the class of the original of the curve of the p node. O(1).
    ///
    /// # Panics
    ///
    /// For a row with no p node.
    #[must_use]
    pub fn equal_parameter_affected_by_regeneration(&self, p: &ParameterRow, g: Id<GNode>) -> bool {
        let q = p
            .p_node
            .expect("affected_by_regeneration (0x6d3d00) of an equal parameter row with no p node (+80)");
        if !self.bonds[self.p_nodes.nodes[q].bond].passive {
            return false;
        }
        let class = self.g_nodes[self.split_original(g)].identity_class;
        class > 0 && self.g_nodes[self.split_original(self.parametric(q))].identity_class == class
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::numeric::subdiagram::NumericV;
    use crate::system::nodes::VNode;
    use crate::system::test_app::TestApp;

    /// A matrix row of one active row with the number 2 on the d node `d`.
    fn one_row(d: Id<DNode>) -> MatrixRow {
        let mut v = NumericV::new(VNode::D(d));
        v.statuses = vec![3];
        MatrixRow::of_record(0, &v, 2)
    }

    /// `DCM2_parameter_row::solved` (0x6cf4d0) compares tol1 with |r| of the first row number (`seta`): a residual
    /// at the tolerance and a NaN residual are not solved.
    #[test]
    fn a_parameter_row_is_solved_only_below_the_first_tolerance() {
        let (_, _, d) = crate::numeric::subdiagram::tests::free_angle_lines();
        let row = one_row(d[0]);
        let r = [9.0, 9.0, -0.25];
        assert!(System::<TestApp>::parameter_row_solved(&row, &r, 0.5));
        assert!(!System::<TestApp>::parameter_row_solved(&row, &r, 0.25));
        assert!(!System::<TestApp>::parameter_row_solved(
            &row,
            &[0.0, 0.0, f64::NAN],
            1.0
        ));
    }

    /// The two row types of slot 52 that `contains_a_pgm_loop_dimension_row` (50), `calculate_if_internally_well_defined`
    /// (22), and `process_for_resolve` (45) do not count.
    #[test]
    fn the_parameter_rows_have_the_measured_types() {
        assert_eq!(FIXED_PARAMETER_ROW_TYPE, 24);
        assert_eq!(EQUAL_PARAMETER_ROW_TYPE, 26);
        assert!(![22, 45, 50].contains(&FIXED_PARAMETER_ROW_TYPE));
        assert!(![22, 45, 50].contains(&EQUAL_PARAMETER_ROW_TYPE));
    }
}
