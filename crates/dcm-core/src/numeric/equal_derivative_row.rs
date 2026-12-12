//! `DCM2_equal_derivative_row` (vtable 0xdf0680, constructor 0x6e0d50): the row of an internal d node of an equal
//! derivative (the types 49 and 51 thru 54), and its subclass `DCM2_equal_direction_row` (vtable 0xdf0940,
//! constructor 0x6e0900) for the type 49. Also the slots of the equal size `DCM2_equal_dir` (vtable 0xdc8a80) that the
//! numeric solve calls.
//!
//! The row is a `DCM2_dimension_row` with the d node at +72, one help parameter (+80, a `DCM2_subdiagram_parameter`
//! of the first bond of the d node), and the equal size g node at +88 (slot 616 of the d node). The relocations of the
//! vtable 0xdf0940 give these slots of the row base:
//!
//! | Slot | Function |
//! |---|---|
//! | 208, 224, `numeric_parameter` | 0x6cf970, 0x6cfa90: the help parameter |
//! | 216, `n_numeric_parameters` | 0x6cfc10: 1 |
//! | 272, `allocate_variables` | 0x6d02b0: `allocate_variable` of a help parameter with the byte +72 |
//! | 352, `update_variables` | 0x6cf330: slot 9 of the help parameter (0xace960) |
//! | 376, `correct_jiggle_sign` | 0x6d0e30: 0xad0340 of the help parameter |
//! | 392, `variables_at_compute_success` | 0x6d3bb0 |
//! | 400, `reset_variables` | 0x6cf850: slot 11 of the help parameter (0xace8d0) |
//! | 448, `omit_from_solve_constraints` | 0x6cfc70 |
//! | 584, 600, 616, the occurrence rows | 0x6d3240, 0x6d6f20, 0x6d56d0 |
//! | 648, `set_allow_move_off_dcon` | 0x6d3020 |
//!
//! The slots 288 and 296 (the second derivatives) are 0x704cb0 (the flag `true`, no entry) and 0x703940 (no entry).
//! `DCM2_equal_direction_row` adds the slots 280 (`write_derivative`, 0x710590), 304 (`write_residual`, 0x71da00),
//! 384 (`solved`, 0x6cf6f0), and 416 (`type`, 0x6cf040: 40).
//!
//! # The measured path (`gdb` in the wide session of the seed 14197)
//!
//! An EQUAL_DIRECTION of a line and an ellipse has two internal d nodes of the type 49, each with a row. The row of
//! the ellipse end has a help parameter with the byte +72 (`initialise_parameter`), and the row of the line end has
//! none. Each `resolvable` and each compute then calls `allocate_variables`, `n_numeric_parameters` and
//! `numeric_parameter` (`save_parameters`), `correct_jiggle_sign`, `DCM2_equal_dir::canonical_modify_ng` and
//! `update_variables` (`modify_geometries`), `write_derivative`, `write_residual` (with `DCM2_equal_derivative_handler::
//! size`), `solved`, and `reset_variables`. `DCM2_subdiagram::resolve` calls `DCM2_equal_size::resolve_numerically`
//! and `numerical_equal_d_resolved` of each internal d node. `initialise_variables` and the compute call
//! `DCM2_equal_dir::compute_size`.

use core::f64::consts::{PI, TAU};

use dcm_frustum::app::Application;
use dcm_matrix::Matrix;

use super::parametric_row::{PARAMETER_FIXED, SubdiagramParameter};
use super::process::MatrixRow;
use super::subdiagram::Subdiagram;
use crate::construct::direction_point::aligned_target;
use crate::measure::derivative::zero_derivatives;
use crate::measure::parametric::parameter_range;
use crate::model::arena::Id;
use crate::model::dimension::flags;
use crate::model::kinds::GeometryKind;
use crate::system::System;
use crate::system::equal_derivative::derivatives;
use crate::system::equal_distance::{EqualLink, EqualSizeKind};
use crate::system::nodes::{DNode, GNode};

/// The type of a `DCM2_equal_direction_row`: slot 52 (`type`, 0x6cf040) gives 40.
pub const EQUAL_DIRECTION_ROW_TYPE: i32 = 40;

/// The side `DCM_PN_DEFAULT` (2), which `compute_size` (0x481bf0) gives to slot 61.
const PN_DEFAULT: i32 = 2;

/// The s node statuses 1 and 3, for which `DCM2_equal_dir::compute_size` (0x481bf0) measures the head of the hes list.
const HEAD_STATUSES: [i32; 2] = [1, 3];

/// A `DCM2_equal_derivative_row`: the fields after the `DCM2_dimension_row`.
#[derive(Clone, PartialEq, Debug)]
pub struct EqualDerivativeRow {
    /// The type of the row (slot 52): [`EQUAL_DIRECTION_ROW_TYPE`] for a `DCM2_equal_direction_row` (the type 49 of
    /// the d node), [`crate::numeric::equal_curvature_row::EQUAL_CURVATURE_ROW_TYPE`] for a `DCM2_equal_curvature_row`
    /// (the type 51)
    pub row_type: i32,
    /// The internal d node (+72)
    pub d: Id<DNode>,
    /// The help parameter (+80) of the first bond (+120) of the d node
    pub parameter: SubdiagramParameter,
    /// The equal size g node (+88): slot 616 of the d node
    pub size: Option<Id<GNode>>,
}

/// The angle `a` in (−π, π], as `write_residual` (0x71da00) wraps it: `comisd` with `jbe` for π and for −π, thus a
/// NaN does not change. O(1).
fn wrap_residual_angle(a: f64) -> f64 {
    if a > PI {
        a - TAU
    } else if -PI > a {
        a + TAU
    } else {
        a
    }
}

impl<F: Application> System<F> {
    /// The fields of `DCM2_equal_derivative_row(first, d, list, 1)` (0x6e0d50, and its copy in the constructor of
    /// `DCM2_equal_direction_row`, 0x6e0900) after the base `DCM2_dimension_row`. `make_rows` makes the matrix row
    /// and regenerates the two ends first. O(n) in the records.
    ///
    /// 1. +80 is null, then +88 gets slot 616 (`equal_size`) of the d node.
    /// 2. The help parameter: `DCM2_subdiagram_parameter(h, ng, false, subdiagram)` (0xacf030) of the first bond h of
    ///    the d node, with the record of its g node ([`Self::make_subdiagram_parameter`]).
    /// 3. With the byte +72, `initialise_parameter(ng2)` (0xacf660) with the record of the other end:
    ///    `dm_init_parameter_values(end, ng, ng2, &t, null, true)` (0x3ece30) with the present value, then
    ///    `set_value(t)` ([`Self::initialise_parameter_value`]).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::make_subdiagram_parameter`] and [`Self::initialise_parameter_value`].
    pub fn make_equal_derivative_row(&self, s: &Subdiagram, d: Id<DNode>) -> EqualDerivativeRow {
        let size = self.equal_size_of_d(d);
        let h = self.d_nodes[d].bonds[0];
        let mut parameter = self.make_subdiagram_parameter(s, h, 0, false);
        if parameter.alias {
            self.initialise_parameter_value(d, &mut parameter);
        }
        let row_type = match self.d_nodes[d].kind.0 {
            51 => super::equal_curvature_row::EQUAL_CURVATURE_ROW_TYPE,
            52 => super::equal_curvature_row::EQUAL_CURVATURE_DERIVATIVE_ROW_TYPE,
            53 => super::equal_vector_row::EQUAL_FIRST_DERIVATIVE_ROW_TYPE,
            54 => super::equal_vector_row::EQUAL_SECOND_DERIVATIVE_ROW_TYPE,
            _ => EQUAL_DIRECTION_ROW_TYPE,
        };
        EqualDerivativeRow {
            row_type,
            d,
            parameter,
            size,
        }
    }

    /// `true` if `row` is a `DCM2_equal_curvature_row` (the type 41 of slot 52). O(1).
    #[must_use]
    pub fn is_equal_curvature_row(row: &MatrixRow) -> bool {
        row.equal_derivative
            .as_deref()
            .is_some_and(|e| e.row_type == super::equal_curvature_row::EQUAL_CURVATURE_ROW_TYPE)
    }

    /// `true` if `row` is a `DCM2_equal_curvature_derivative_row` (the type 42 of slot 52). O(1).
    #[must_use]
    pub fn is_equal_curvature_derivative_row(row: &MatrixRow) -> bool {
        row.equal_derivative
            .as_deref()
            .is_some_and(|e| e.row_type == super::equal_curvature_row::EQUAL_CURVATURE_DERIVATIVE_ROW_TYPE)
    }

    /// `DCM2_d_node::size()` (0x409e20) of an internal d node of an equal derivative: slot 2 of its handler,
    /// `DCM2_equal_derivative_handler::size` (0x46e7c0). O(1).
    ///
    /// The size s is slot 377 of the equal size ([`Self::equal_scalar_size`]). Without the byte +560, the result is s
    /// if the dimension data of the d node has the measured side (bit 0x10 of +120), else s + π, with −2π if the sum
    /// is more than π ([`aligned_target`]).
    ///
    /// # Panics
    ///
    /// If `x` has no equal derivative handler, and for the byte +560 (task C.1fc).
    #[must_use]
    pub fn equal_derivative_handler_size(&self, x: Id<DNode>) -> f64 {
        let Some(EqualLink::Derivative { size, .. }) = self.d_nodes[x].equal else {
            panic!("DCM2_equal_derivative_handler::size (0x46e7c0) of a d node with no equal derivative handler");
        };
        assert!(
            !self.equal_size(size).scalar_size,
            "DCM2_equal_derivative_handler::size (0x46e7c0) with the byte +560 of the equal size comes with task C.1fc"
        );
        let aligned = self.d_nodes[x].data.flags & flags::MEASURED_SIDE != 0;
        aligned_target(aligned, self.equal_scalar_size(size))
    }

    /// The direction of the first end g1 of an equal direction row: the argument of P′ (slot 61, with t the value of
    /// the help parameter and the side of slot 80 of the dimension data) for a geometry whose `alias()` is 3, else the
    /// argument of `direction(true, true)` (slot 52) for a line, else `None`. O(p²) in the degree of a spline.
    ///
    /// # Panics
    ///
    /// For the panics of the evaluators of [`derivatives`].
    fn equal_direction_argument(&self, e: &EqualDerivativeRow, g1: Id<GNode>) -> Option<f64> {
        let globals = self.bond_globals();
        let b = self.bond_geometry(g1);
        if self.alias_is_parametric(g1) {
            let side = self.pn_discon_side(e.d, 0);
            let (first, _) = derivatives(&b, &globals.view, e.parameter.numeric.value, side, globals.accuracy);
            Some(first.argument())
        } else if b.kind == GeometryKind::LINE {
            Some(b.line_direction(&globals.view, true, true).argument())
        } else {
            None
        }
    }

    /// `DCM2_equal_direction_row::write_residual(r)` (slot 304, 0x71da00). O(n) in the records.
    ///
    /// With s = `DCM2_d_node::size` of the d node ([`Self::equal_derivative_handler_size`]) and a the direction of g1
    /// (refer to `equal_direction_argument`: the argument of P′ for an end whose `alias()` is 3, the argument of the
    /// direction of a line, else s), the residual of the first row number is (a − s)·L, with a − s in (−π, π]
    /// (`comisd` with `jbe` for each limit) and L the angle scale (+40) of the record of g1.
    ///
    /// # Panics
    ///
    /// If the row has no active row number or g1 has no record, and for the panics of
    /// [`Self::equal_derivative_handler_size`] and of the evaluators.
    pub fn equal_direction_write_residual(&self, s: &Subdiagram, row: &MatrixRow, r: &mut [f64]) {
        let e = row.equal_derivative.as_deref().expect("an equal derivative row");
        let g1 = self.d_ends(e.d)[0];
        let scale = Self::numeric_record(s, g1)
            .expect("the first end of an equal direction row has a record (numeric_geom)")
            .angle_scale;
        let size = self.equal_derivative_handler_size(e.d);
        let a = self.equal_direction_argument(e, g1).unwrap_or(size);
        let number = usize::try_from(row.numbers[0]).expect("the equal direction row has an active row number");
        r[number] = wrap_residual_angle(a - size) * scale;
    }

    /// `DCM2_equal_direction_row::solved(r, tol1, tol2)` (slot 384, 0x6cf6f0, the same function as
    /// `DCM2_deriv1_dir_row::solved`): tol2 > |r| of the first row number (`comisd` with `seta`, thus a NaN is not
    /// solved). O(1).
    ///
    /// # Panics
    ///
    /// If the row has no active row number.
    #[must_use]
    pub fn equal_direction_row_solved(row: &MatrixRow, r: &[f64], tol2: f64) -> bool {
        let number = usize::try_from(row.numbers[0]).expect("the equal direction row has an active row number");
        tol2 > r[number].abs()
    }

    /// `DCM2_equal_direction_row::write_derivative(J, limits)` (slot 280, 0x710590). O(n) in the records.
    ///
    /// 1. The numeric geometry of g1 gets `zero_derivatives(L, A)` (L and A of the manager globals +88 and +96). A line
    ///    (the type 1) gets 1.0 for the component 1. An ellipse (the type 3) gets −1.0 for the component 2, and with
    ///    T = `tan(t)` (t the value of the help parameter), a and b the radii (slots 57 and 58 with `true`), and w =
    ///    (a·a)·(T·T) + b·b: if w > 0, (b·L)·T/w for the component 3 and ((−L)·a)·T/w for the component 4, with L the
    ///    angle scale (+40). Each other type gets −1.0 for the component 2.
    /// 2. `write_derivative_terms` of g1 for the first row number (a record in a numerical set calls
    ///    `convert_to_set_derivatives`).
    /// 3. A help parameter with the byte +72 that is not fixed (+52 is not 1) and not locked: P′ and P″ (slot 61 with t
    ///    and the side of slot 80 of the dimension data), l = |P′|. If l > 0, +24 = (P′ × P″)·L / (l·l), else +24
    ///    stays 0.0. With m = 1.0 if l < 10ε (`cmpltsd`), else l: if |P″| ≤ 10ε (`jbe`, thus also a NaN), +32 =
    ///    0.5·range·S_p, else +32 = m·0.5/|P″|·S_p, with range the parameter range (0x74f5d0) and S_p the parameter
    ///    scale (+48). The column c of the help parameter gets +24/S_p + J, and the step limit c becomes +32 if it is
    ///    more. A locked help parameter adds 1.0 to its column.
    /// 4. The equal size (+88), if it has a record (`numeric_geom`): `zero_derivatives(L, A)`, −1.0 for the component
    ///    0, and the column of the component 0 of its record (`use_numericg`, then `comp(0)`) gets −1.0 + J. The step
    ///    limit of that column becomes L/A if it is more.
    ///
    /// # Panics
    ///
    /// If the row has no active row number, if g1 has no record, for a record in a numerical set (the types 7 to 10,
    /// task N.3), for an equal size whose component 0 has no column, and for the panics of the evaluators and of
    /// `write_derivative_terms`.
    pub fn equal_direction_write_derivative(
        &self,
        s: &Subdiagram,
        row: &MatrixRow,
        j: &mut Matrix,
        limits: &mut [f64],
    ) {
        let e = row.equal_derivative.as_deref().expect("an equal derivative row");
        let number = usize::try_from(row.numbers[0]).expect("the equal direction row has an active row number");
        let res = self.globals.resolutions;
        let g1 = self.d_ends(e.d)[0];
        let r1 =
            Self::numeric_record(s, g1).expect("the first end of an equal direction row has a record (numeric_geom)");
        let ng = self.numeric_geometry(r1);
        let mut d = zero_derivatives(&ng, res.linear, res.angular);
        let kind = self.geometry(g1).kind;
        let globals = self.bond_globals();
        let b = self.bond_geometry(g1);
        let t = e.parameter.numeric.value;
        match kind {
            GeometryKind::LINE => d.values[1] = 1.0,
            GeometryKind::ELLIPSE => {
                let tangent = d3u::maths::tan(t);
                let a = b.ellipse_major_radius(&globals.view, true);
                let minor = b.ellipse_minor_radius(&globals.view, true);
                let w = a * a * (tangent * tangent) + minor * minor;
                d.values[2] = -1.0;
                if w > 0.0 {
                    d.values[3] = minor * r1.angle_scale * tangent / w;
                    d.values[4] = -r1.angle_scale * a * tangent / w;
                }
            }
            _ => d.values[2] = -1.0,
        }
        assert!(
            !(7..=10).contains(&self.geometry(r1.node).kind.0),
            "convert_to_set_derivatives of DCM2_equal_direction_row::write_derivative (0x710590) comes with task N.3"
        );
        self.write_derivative_terms(s, r1, number, &d, j, limits);
        let p = &e.parameter;
        if p.alias {
            let column = || usize::try_from(p.numeric.column).expect("a free help parameter has a column");
            if p.numeric.fixed != PARAMETER_FIXED && !p.numeric.locked {
                let side = self.pn_discon_side(e.d, 0);
                let (first, second) = derivatives(&b, &globals.view, t, side, globals.accuracy);
                let l = first.length();
                let parameter_scale = r1.parameter_scale;
                let curvature = if l > 0.0 {
                    first.cross(second) * r1.angle_scale / (l * l)
                } else {
                    0.0
                };
                let m = if l < res.relative { 1.0 } else { l };
                let second_length = second.length();
                let limit = if crate::branch::jbe(second_length, res.relative) {
                    0.5 * parameter_range(ng.kind(), || b.spline_limits()) * parameter_scale
                } else {
                    m * 0.5 / second_length * parameter_scale
                };
                let c = column();
                *j.get_mut(number, c).expect("the row and the column are in J") += curvature / parameter_scale;
                if limits[c] > limit {
                    limits[c] = limit;
                }
            }
            if p.numeric.locked {
                *j.get_mut(number, column()).expect("the row and the column are in J") += 1.0;
            }
        }
        let Some(size) = e.size else {
            return;
        };
        if Self::numeric_record(s, size).is_none() {
            return;
        }
        let record = s.record(self.use_numericg(s, size));
        let c = usize::try_from(record.columns[0])
            .expect("the component 0 of the equal size of an equal direction row has a column");
        *j.get_mut(number, c).expect("the row and the column are in J") += -1.0;
        let limit = res.linear / res.angular;
        if limits[c] > limit {
            limits[c] = limit;
        }
    }

    /// `DCM2_equal_derivative_row::variables_at_compute_success()` (slot 49, 0x6d3bb0). O(1).
    ///
    /// With the byte +376 of the subdiagram (the t nodes) clear, a help parameter that is not fixed (+52 is not 1)
    /// gives its value t to two dimension data:
    ///
    /// 1. `DCM2_dm_set_help_parameter(g1, data, t, null)` (0x38c9b0) of the data of the internal d node: with a help
    ///    point at the end of g1 (`help_point_available`), `DCM2_dim_end::set_help_parameter(t, null)` (0x389860,
    ///    [`Self::dim_end_set_help_parameter`]).
    /// 2. The data of the equal derivative d node (slot 81, `my_equal_derivative_d_node`): slot 6 (`single_geometry`)
    ///    selects the active end of the handler (0x4701d0). Else `DCM2_dimension_data::set_help_parameter(g1, t,
    ///    null)` (0x386650) writes the first end that has a dim end and a geometry that `matches_fp` (0x380470)
    ///    finds equal to the geometry of g1, end 0 first.
    ///
    /// The compare of step 2 is a compare of the geometries, not of the g nodes: g1 can be a copy of the ellipse at
    /// the end of the equal derivative d node. Measured with `gdb` in the wide session of the seed 7548 (an
    /// EQUAL_DIRECTION of a line and an ellipse): after the second numeric solve, the help parameter of that end gets
    /// `0x4008D0C6CDD13332`, and `post_solve_satisfied` then relaxes the direction point from that value.
    ///
    /// # Panics
    ///
    /// For an equal derivative d node with one geometry at its two ends (task C.1fc). With the byte +376: slot 10 of
    /// the subdiagram parameter has no port.
    pub fn equal_derivative_variables_at_compute_success(&mut self, e: &EqualDerivativeRow) {
        // The byte +376 of the subdiagram is `use_t_nodes` of the partition of the d node of the row.
        if self.use_t_nodes(self.partition_of_d(e.d)) {
            crate::system::t_nodes::t_node_stop(
                "slot 10 of the subdiagram parameter in DCM2_equal_derivative_row::variables_at_compute_success",
                0x6d_3bb0,
            );
        }
        let p = &e.parameter;
        if p.numeric.fixed == PARAMETER_FIXED {
            return;
        }
        let t = p.numeric.value;
        let g1 = self.d_ends(e.d)[0];
        let kind = self.geometry(g1).kind;
        let data = &self.d_nodes[e.d].data;
        if crate::measure::dimension_points::help_point_available(data, kind) && data.help_points[0] {
            self.dim_end_set_help_parameter(e.d, 0, t);
        }
        let Some(EqualLink::Derivative { origin, .. }) = self.d_nodes[e.d].equal else {
            panic!("variables_at_compute_success (0x6d3bb0) of a d node with no equal derivative handler");
        };
        let ends = self.d_ends(origin);
        assert!(
            ends[0] != ends[1],
            "slot 6 (single_geometry) of DCM2_equal_derivative_row::variables_at_compute_success (0x6d3bb0) comes \
             with task C.1fc"
        );
        let geometry = self.g_nodes[g1].geometry;
        let data = &self.d_nodes[origin].data;
        let has_end = |i: usize| data.parameters[i].is_some() || data.vectors[i].is_some();
        if let Some(end) = (0..2).find(|&i| has_end(i) && self.matches_fp(self.g_nodes[ends[i]].geometry, geometry)) {
            self.dim_end_set_help_parameter(origin, end, t);
        }
    }

    /// `DCM2_equal_derivative_row::omit_from_solve_constraints(level)` (slot 448, 0x6cfc70): with the bit 0x20 of +296
    /// of the d node, `level != 1`. Else, with no t node of the help parameter (+48, which the port does not have),
    /// `level != 2`. O(1).
    #[must_use]
    pub fn equal_derivative_omit_from_solve_constraints(&self, e: &EqualDerivativeRow, level: i32) -> bool {
        if self.d_nodes[e.d].flags & 0x20 != 0 {
            level != 1
        } else {
            level != 2
        }
    }

    /// `DCM2_equal_derivative_row::possible_occ_row(a1)` (slot 584, 0x6d3240): `false` with `a1`, else `true` if
    /// neither the g node of the first bond (+120) of the d node nor the g node of its pair has the global fixed state
    /// 1. O(1).
    #[must_use]
    pub fn equal_derivative_possible_occ_row(&self, e: &EqualDerivativeRow, a1: bool) -> bool {
        if a1 {
            return false;
        }
        self.d_ends(e.d).iter().all(|&g| self.global_fixed_state(g) != 1)
    }

    /// The test of `DCM2_equal_derivative_row::remove_row(k, n)` (slot 616, 0x6d56d0) after the write of the row
    /// numbers: without the byte +376 of the subdiagram, `remove_over_defined_parameter_row` (0x6cfda0) with the bit
    /// 0x20 of +296 of the d node, and `remove_equal_pnodes` (0x6d2be0), which acts only with the bit 0x40 of +296.
    /// O(1).
    ///
    /// # Panics
    ///
    /// With the bit 0x20 or 0x40 of +296 of the d node (the p nodes of the equal parameters, task C.1fc).
    pub fn equal_derivative_remove_row(&self, e: &EqualDerivativeRow) {
        // With the byte +376 of the subdiagram (`use_t_nodes` of the partition of the d node), the tests do not run.
        if self.use_t_nodes(self.partition_of_d(e.d)) {
            return;
        }
        assert!(
            self.d_nodes[e.d].flags & 0x60 == 0,
            "remove_over_defined_parameter_row (0x6cfda0) and remove_equal_pnodes (0x6d2be0) of an equal derivative \
             row with the bits 0x20 or 0x40 of +296 come with task C.1fc"
        );
    }

    /// `DCM2_equal_dir::canonical_modify_ng(ng, increments, k)` (slot 248, 0x4817a0) of the equal size `g`, with the
    /// increment `u` of the component 0 and the angle scale L (+40) of the record. O(1).
    ///
    /// v = u/L + slot 377 (`DCM2_equal_scalar::size`: +552 without the byte +560). v > π (`comisd` with `jbe`) gives
    /// v − 2π, else v ≤ −π (`jb` not taken, thus a NaN does not change) gives v + 2π. Then
    /// `DCM2_scalar_freedom::set_value(v, false)` of the scalar freedom in the present state, and +552 = v.
    ///
    /// # Panics
    ///
    /// For the byte +560 of the equal size (task C.1fc).
    pub fn equal_dir_canonical_modify(&mut self, g: Id<GNode>, u: f64, scale: f64) {
        let mut v = u / scale + self.equal_scalar_size(g);
        if v > PI {
            v -= TAU;
        } else if v <= -PI {
            v += TAU;
        }
        let state = self.globals.apply_state;
        let es = self.equal_size_mut(g);
        es.set_value_in(state, v);
        es.size = v;
    }

    /// `DCM2_equal_dir::initialise_variable()` (slot 259, 0x481ef0): slot 367 is `DCM2_equal_dir::compute_size`
    /// (0x481ed0), thus with a hes node (+8 of the list +528), [`Self::equal_dir_compute_size`]. O(h) in the hes
    /// nodes.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::equal_dir_compute_size`].
    pub fn equal_dir_initialise_variable(&mut self, g: Id<GNode>) {
        let _ = self.equal_dir_compute_size(g);
    }

    /// `DCM2_equal_dir::compute_size()` (slot 367, 0x481ed0 and 0x481bf0): the size of the equal size `g` from one of
    /// its internal d nodes. The result is `true` with no hes node. O(h) in the hes nodes, and the solve of slot 192.
    ///
    /// 1. The hes node x: the head of the circular list +528 for the s node status 1 or 3, else its tail (+24 of the
    ///    head). The internal d node of x and its g1 (the first bond), and the equal derivative d node (slot 81,
    ///    `my_equal_derivative_d_node`).
    /// 2. Without the byte +560: if the measured side (bit 0x10 of +120) of the data of the equal derivative d node is
    ///    clear, `set_anti_aligned` (0x470650) of the d node of the next hes node (+16) clears the bit 0x10 of its data,
    ///    and `set_aligned` (0x470670) of x sets the bit of its data.
    /// 3. An end whose `alias()` is not 3 gives the argument of `direction(true, true)` (slot 52) for a line, and the
    ///    result `true`. Each other type gives 0.0 and `false`.
    /// 4. An end whose `alias()` is 3: with no p node, slot 192 of the equal derivative d node (`get_help_parameters`,
    ///    [`Self::equal_derivative_help_parameters`]) gives t1 and t2, and t is t1 if g1 is the g node of its first
    ///    bond, else t2. The argument of P′ of slot 61 (t, `DCM_PN_DEFAULT`) is the value.
    /// 5. `DCM2_scalar_freedom::set_value(v, false)` and +552 = v.
    ///
    /// # Panics
    ///
    /// For the byte +560 (task C.1fc), for a p node at the end (`DCM2_p_node::parameter_value`, task C.1fc), and for
    /// the panics of [`Self::equal_derivative_help_parameters`] and of the evaluators.
    pub fn equal_dir_compute_size(&mut self, g: Id<GNode>) -> bool {
        let es = self.equal_size(g);
        assert!(
            es.kind == EqualSizeKind::Dir,
            "DCM2_equal_dir::compute_size (0x481ed0) of an equal size that is not a DCM2_equal_dir"
        );
        assert!(
            !es.scalar_size,
            "DCM2_equal_dir::compute_size (0x481bf0) with the byte +560 of the equal size comes with task C.1fc"
        );
        let (Some(&head), Some(&tail)) = (es.hes.first(), es.hes.last()) else {
            return true;
        };
        let at = if HEAD_STATUSES.contains(&self.s_status(g)) {
            0
        } else {
            es.hes.len() - 1
        };
        let x = if at == 0 { head } else { tail };
        let next = es.hes[(at + 1) % es.hes.len()];
        let Some(EqualLink::Derivative { origin, .. }) = self.d_nodes[x].equal else {
            panic!("compute_size (0x481bf0): the d node of a hes node has no equal derivative handler");
        };
        if self.d_nodes[origin].data.flags & flags::MEASURED_SIDE == 0 {
            self.d_nodes[next].data.flags &= !flags::MEASURED_SIDE;
            self.d_nodes[x].data.flags |= flags::MEASURED_SIDE;
        }
        let h = self.d_nodes[x].bonds[0];
        let g1 = self.bonds[h].g_node;
        let globals = self.bond_globals();
        let b = self.bond_geometry(g1);
        let (ok, v) = if self.alias_is_parametric(g1) {
            assert!(
                self.parameter_node_of_bond(g1, h).is_none(),
                "DCM2_p_node::parameter_value of DCM2_equal_dir::compute_size (0x481bf0) comes with task C.1fc"
            );
            let (_, t1, t2) = self.equal_derivative_help_parameters(origin);
            let t = if g1 == self.d_ends(origin)[0] { t1 } else { t2 };
            let (first, _) = derivatives(&b, &globals.view, t, PN_DEFAULT, globals.accuracy);
            (true, first.argument())
        } else if b.kind == GeometryKind::LINE {
            (true, b.line_direction(&globals.view, true, true).argument())
        } else {
            (false, 0.0)
        };
        let state = self.globals.apply_state;
        let es = self.equal_size_mut(g);
        es.set_value_in(state, v);
        es.size = v;
        ok
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_residual_angle_wraps_into_the_half_open_interval() {
        assert_eq!(wrap_residual_angle(PI), PI);
        assert_eq!(wrap_residual_angle(-PI), -PI);
        assert_eq!(wrap_residual_angle(PI + 0.5), PI + 0.5 - TAU);
        assert_eq!(wrap_residual_angle(-PI - 0.5), -PI - 0.5 + TAU);
        assert!(wrap_residual_angle(f64::NAN).is_nan());
    }
}
