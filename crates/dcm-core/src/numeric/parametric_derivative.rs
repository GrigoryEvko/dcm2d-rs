//! The derivatives and the residuals of a `DCM2_parametric_row` (vtable 0xdeb0a0): `write_derivative` (slot 280,
//! 0x70bfe0) with `write_2nd_parameter_row_derivatives` (slot 87, 0x70cab0), and `write_residual` (slot 304,
//! 0x71b0d0) with `write_2nd_parameter_residual` (slot 89, 0x71b780).
//!
//! The row has the dimension row (its first row number), then a row for each help parameter that writes a row
//! (`DCM2_subdiagram_parameter::write_row`). The measures are in [`crate::measure::parametric`].
//!
//! # The measured path (`gdb` in the generated CAD model of seed 11949)
//!
//! The 2240 CAD models of 20000 that stopped at `write_derivative` have the COINCIDENT of a point (the first end)
//! and an ellipse, with no zero curvature. Thus the first help parameter (the point) is fixed and writes no row, and
//! the second (the ellipse) writes the row of slot 87.

use dcm_frustum::app::Application;
use dcm_matrix::Matrix;

use super::parametric_row::{NO_DISCON_SIDE, PARAMETER_FIXED, ParametricRow, SubdiagramParameter, end_discon_side};
use super::process::MatrixRow;
use super::subdiagram::{NumericG, Subdiagram};
use crate::measure::parametric::{
    CurveData, EndInput, FootFlags, ParameterState, ParametricContext, ParametricDerivatives, ParametricEnd,
    Scalability, dm_parametric_derivatives, dm_parametric_residual, parameter_range, parametric_derivative,
    parametric_residual,
};
use crate::measure::residual::{d_node_effective_value, dm_distance_to_circle, radius};
use crate::measure::roots::CircleRoot;
use crate::model::arena::Id;
use crate::model::dimension::DimensionData;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::GeometryKind;
use crate::system::System;
use crate::system::no_cache::LineRead;
use crate::system::nodes::{DNode, GNode};

/// The offset type bits of a geometry (slot 121, +28): the mask 0xF0000.
const OFFSET_TYPE_BITS: u32 = 0xF_0000;

/// The circle types (2 and 12) of the circle steps of `write_residual` (0x71b0d0).
const fn is_circle(kind: GeometryKind) -> bool {
    matches!(kind.0, 2 | 12)
}

/// The circle steps of `DCM2_parametric_row::write_residual` (0x71b0d0, the decompiled lines 76 thru 117) for a d node
/// that is not an internal equal distance: the measure m and the target t of the dimension row. O(1).
///
/// A minimum-distance root (`DCM2_d_node::min_dist_bond`, 0x4077a0) and a row with no circle end keep m and the
/// effective value t. Else a circle as the first end gives m = [`dm_distance_to_circle`]`(r1, root, true, m, 0)`,
/// then a circle as the second end gives m = `dm_distance_to_circle(r2, root, false, m, 0)`. The target becomes the
/// value of the dimension data (`DCM2_dimension_data::value`), because the measure is now a distance from the
/// circle and not from its centre.
///
/// `circles` tells which ends are circles (the types 2 and 12), and `values` holds the values of the two ends.
fn circle_residual_terms(
    measure: f64,
    target: f64,
    data: &DimensionData,
    root: CircleRoot,
    circles: [bool; 2],
    values: [&GeometryValue; 2],
) -> (f64, f64) {
    if root.is_minimum_distance() || circles == [false, false] {
        return (measure, target);
    }
    let radius = |g: &GeometryValue| radius(g).expect("a circle end has a radius");
    let mut m = measure;
    if circles[0] {
        m = dm_distance_to_circle(radius(values[0]), root, true, m, 0.0);
    }
    if circles[1] {
        m = dm_distance_to_circle(radius(values[1]), root, false, m, 0.0);
    }
    (m, data.value())
}

/// The inputs of the two ends of a parametric row: the numeric geometries, the curve data of the help parameters,
/// their states, and the scalabilities.
struct RowEnds {
    /// The numeric geometries of the first and of the second end
    ends: [ParametricEnd; 2],
    /// `DCM2_subdiagram_parameter::pt_on_curve` of the two help parameters
    curves: [CurveData; 2],
    /// The states of the two numeric parameters
    states: [ParameterState; 2],
    /// `determine_g_node_scalability` of the two g nodes
    scales: [Scalability; 2],
}

impl RowEnds {
    /// The input of the end `i` (0 or 1). O(1).
    fn input(&self, i: usize) -> EndInput<'_> {
        EndInput {
            end: &self.ends[i],
            curve: &self.curves[i],
            parameter: self.states[i],
            scale: self.scales[i],
        }
    }
}

impl<F: Application> System<F> {
    /// The fields of the numeric geometry of the record `r` that the parametric measures read. O(1).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::numeric_geometry`] and of [`Self::numeric_parameter_range`].
    pub fn parametric_end(&self, r: &NumericG) -> ParametricEnd {
        let geometry = self.geometry(r.node);
        let ng = self.numeric_geometry(r);
        ParametricEnd {
            range: self.numeric_parameter_range(r.node),
            kind: geometry.kind.0,
            value: ng.value,
            base: self.node_base_value(r.node),
            reference: r.reference,
            angle_scale: r.angle_scale,
            parameter_scale: r.parameter_scale,
            accuracy: self.bond_globals().accuracy,
            offset: geometry.type_bit & OFFSET_TYPE_BITS != 0,
            reversed: r.reversed,
        }
    }

    /// `DCM2_numeric_geometry::parameter_range()` (0x74f5d0) of the numeric geometry of the g node `g`: slot 66 of a
    /// curve of the mask 0x340070 reads the limits of its bond geometry ([`parameter_range`]). O(1).
    ///
    /// # Panics
    ///
    /// For the panics of [`parameter_range`], and for a curve of the mask 0x340070 with no curve data.
    #[must_use]
    pub fn numeric_parameter_range(&self, g: Id<GNode>) -> f64 {
        parameter_range(self.geometry(g).kind.0, || self.bond_geometry(g).spline_limits())
    }

    /// The values of the solver for the parametric measures: L, A, and 10ε of the manager globals, and the angle
    /// scale S/(2π) of the derivative scales of `s`. O(1).
    pub fn parametric_context(&self, s: &Subdiagram) -> ParametricContext {
        let r = &self.globals.resolutions;
        ParametricContext {
            linear: r.linear,
            angular: r.angular,
            zero: r.relative,
            angle_scale: s.scales.scales[0],
        }
    }

    /// `DCM2_matrix_row::determine_g_node_scalability(s, g, &scalability)` (0x709240). O(n) in the records.
    ///
    /// Slot 302 (`copy_parent`, 0x31d7d0) of a g node gives the node. With no record (`use_numericg`), or for an
    /// ellipse (the type 3), the kind is 0. The record type 5 reads the spline data ([`Self::spline_scalability`]),
    /// and the types 7, 8, and 9 the set of the node. The other types give the kind 0.
    ///
    /// # Panics
    ///
    /// For a node of the types 7, 8, and 9 (the scale vectors of slot 616 or 624 of a set, task N.3), and for the
    /// panics of [`Self::spline_scalability`].
    pub fn determine_g_node_scalability(&self, s: &Subdiagram, g: Id<GNode>) -> Scalability {
        let Some(r) = Self::numeric_record(s, g) else {
            return Scalability::NONE;
        };
        let kind = self.geometry(g).kind;
        if kind == GeometryKind::ELLIPSE {
            return Scalability::NONE;
        }
        let record_kind = self.geometry(r.node).kind.0;
        if record_kind == 5 {
            return self.spline_scalability(r.node);
        }
        assert!(
            !(7..=9).contains(&record_kind),
            "determine_g_node_scalability (0x709240) of the type {record_kind} comes with task N.3"
        );
        Scalability::NONE
    }

    /// The case of a spline record (the type 5) of `determine_g_node_scalability` (0x709240): the rigidity (+36) of
    /// the spline node data (slot 58 of the node data), through the base functions `flexible`, `rigid`, `scalable`,
    /// and `bi_scalable` of `DCM2_spline_g_node_data`. O(1).
    ///
    /// `FLEXIBLE` (3) and `RIGID` (0) give the kind 0, and `SCALABLE` (1) the kind 1 with no vector. Another rigidity
    /// gives the kind 0.
    ///
    /// # Panics
    ///
    /// For `UNI_SCALABLE` (2) and `BI_SCALABLE` (4): the kinds 2 and 3 read the scale vectors of slot 616 or 624 of
    /// the set of the node (`my_set`), task N.3.
    #[must_use]
    pub fn spline_scalability(&self, g: Id<GNode>) -> Scalability {
        match self.spline(g).rigidity {
            1 => Scalability {
                kind: 1,
                ..Scalability::NONE
            },
            rigidity @ (2 | 4) => panic!(
                "the scale vector of determine_g_node_scalability (0x709240) of a spline with the rigidity {rigidity} \
                 comes with task N.3"
            ),
            _ => Scalability::NONE,
        }
    }

    /// `DCM2_subdiagram_parameter::pt_on_curve()` (0xad0570), that is `DCM2_numeric_parameter::pt_on_curve()`
    /// (0x74f770), with no discontinuity object (+40). O(1).
    ///
    /// For a geometry with the alias 3 (slot 3), `DCM2_curve_data(g, t′, true, side)` (0x2c0370) with t′ the
    /// snapped value (slot 227, the identity for an ellipse) and the side of the parameter: slot 61 of the geometry
    /// with `true`. For each other geometry, the value and three zero vectors.
    ///
    /// The geometry is the geometry (+64 of the numeric parameter) of the g node of the bond (+40), which the
    /// constructor of `DCM2_subdiagram_parameter` (0xacf030) gives, not the geometry of the record. Measured with
    /// `gdb` in the `wide` model of the seed 17712: the curve data comes from a `DCM2_ellipse`, whose evaluator
    /// normalises the turned direction, where the record has a copy geometry.
    ///
    /// # Panics
    ///
    /// For a parametric geometry other than an ellipse, a spline, or a conic (slot 227 and slot 61, task N.3).
    pub fn pt_on_curve(&self, p: &SubdiagramParameter) -> CurveData {
        self.curve_data_at(p.g, p.numeric.value, p.numeric.side)
    }

    /// [`Self::pt_on_curve`] of a numeric parameter of the g node `g` with the value `t` and the discontinuity side
    /// `side`. O(1).
    ///
    /// # Panics
    ///
    /// As [`Self::pt_on_curve`].
    pub fn curve_data_at(&self, g: Id<GNode>, t: f64, side: i32) -> CurveData {
        let kind = self.geometry(g).kind;
        if !matches!(kind.0, 3..=6 | 18..=21) {
            return CurveData::of_value(t);
        }
        let view = self.bond_globals().view;
        let geometry = self.bond_geometry(g);
        let (point, first, second) = match kind {
            // Slot 61 of a `DCM2_copy_geometry` is the evaluator of a copy (0x775fe0). Measured with `gdb` in the last
            // chance of the CAD model of the seed 4008: the residuals of the third iteration agree only with it.
            GeometryKind::ELLIPSE => {
                let e = geometry.slot_61_ellipse(&view, t, true, self.bond_globals().accuracy);
                (e.point, e.first, e.second)
            }
            // The map of a spline has no discontinuity (refer to `help_parameter_limits`), thus slot 227 gives t. The
            // evaluator clamps t to the limits, and the curve data keeps t.
            GeometryKind::SPLINE => {
                let e = geometry.spline_evaluator(&view, t, true, side);
                (e.point, e.first, e.second)
            }
            // A conic has no discontinuity (`DCM2_conic::parametric_n_discons`, 0x307ae0, gives 0), thus slot 227
            // gives t. Slot 61 is `DCM2_conic::parametric_evaluator` (0x306290), which reads no side.
            GeometryKind::CONIC => {
                let e = geometry.conic_evaluator(&view, t, true);
                (e.point, e.first, e.second)
            }
            other => panic!(
                "slot 227 and slot 61 of pt_on_curve (0x74f770) of the parametric type {} come with task N.3",
                other.0
            ),
        };
        CurveData {
            t,
            point,
            first,
            second,
        }
    }

    /// Record the reads `reads` of a line end with no cache (a part child) of the parametric row `p`, in the sequence
    /// of the measures of the original. A line end with a cache records nothing. O(1).
    ///
    /// The measures read the line through its geometry: `dm_parametric_residual` (0x3ec750) reads slot 52
    /// (`line_direction`) and then slot 51 (`line_base_point`), and `parametric_residual` (0x77ab90),
    /// `dm_parametric_derivatives` (0x3e3cc0), and `parametric_derivative` (0x777ff0) read slot 52. Measured with
    /// `gdb` in the feat session of the seed 493: each Newton step of a line and an ellipse reads the direction and
    /// the base point in the residual, the direction in the residual of the help parameter, and the direction in
    /// each of the two derivatives.
    fn parametric_row_line_reads(&self, p: &ParametricRow, reads: &[LineRead]) {
        for q in &p.parameters {
            if self.geometry(q.g).kind == GeometryKind::LINE {
                self.record_line_reads(q.g, reads);
            }
        }
    }

    /// The discontinuity side of the end `end` of the d node `d`: slot 10 of its dimension data
    /// (`pn_discon_side(g)`, 0x382930), which is 2 for an end with no help parameter. O(1).
    pub(crate) fn pn_discon_side(&self, d: Id<DNode>, end: usize) -> i32 {
        self.d_nodes[d].data.parameters[end].map_or(NO_DISCON_SIDE, |e| end_discon_side(e.mask))
    }

    /// The inputs of the two ends of the parametric row `p` in `s`. O(n) in the records.
    ///
    /// The values of each end are the values of the g node of its bond (+40 of the help parameter), and the other
    /// fields come from its record (+24, `use_numericg`). The two differ for a child node, whose record is the record
    /// of its parent (+60). The residual (`dm_parametric_residual`, 0x3ec750) reads the geometry (+208) of the g node of
    /// each bond, and the derivatives read the same values. Measured with `gdb` in the CAD model of the seed 33751: the
    /// point of the residual has the x value 0x3FE4F98FA1E0AA53 of the bond, and the record of the parent gives
    /// 0x3FE4F98FA1E0AA52. The angle and radius derivatives of the same row agree only with the value of the bond.
    fn row_ends(&self, s: &Subdiagram, p: &ParametricRow) -> RowEnds {
        let [g1, g2] = self.d_ends(p.d);
        let [a, b] = &p.parameters;
        RowEnds {
            ends: [a, b].map(|q| ParametricEnd {
                value: self.node_present_value(q.g),
                base: self.node_base_value(q.g),
                ..self.parametric_end(s.record(q.record))
            }),
            curves: [a, b].map(|q| self.pt_on_curve(q)),
            states: [a, b].map(|q| ParameterState {
                locked: q.numeric.locked,
                side: self.pn_discon_side(p.d, q.end),
            }),
            scales: [g1, g2].map(|g| self.determine_g_node_scalability(s, g)),
        }
    }

    /// Stop by name for a record in a numerical set: `in_numerical_set` (a record of the types 7 to 10) calls
    /// `convert_to_set_derivatives`. O(1).
    ///
    /// # Panics
    ///
    /// For a record of the types 7 to 10 (task N.3).
    fn assert_not_in_numerical_set(&self, r: &NumericG, reader: &str) {
        assert!(
            !(7..=10).contains(&self.geometry(r.node).kind.0),
            "convert_to_set_derivatives of {reader} comes with task N.3"
        );
    }

    /// `DCM2_parametric_row::write_derivative(J, limits)` (slot 280, 0x70bfe0). O(n) in the records.
    ///
    /// 1. The scalabilities of the two ends ([`Self::determine_g_node_scalability`]) and the curve data of the two
    ///    help parameters ([`Self::pt_on_curve`]).
    /// 2. With an active first row number: [`dm_parametric_derivatives`] with the circle root of the d node
    ///    (`circle_root(1)`), `write_derivative_terms` for the two ends, `write_parameter_derivative` (0xad0600) of
    ///    the two help parameters (with `false`, `false`), `write_variable_derivative`, and
    ///    `write_equal_dist_and_angle_derivative`. The port has no offset node, thus
    ///    `write_offset_scale_derivatives` does not run.
    /// 3. With more than one row and an active second row number: slot 86
    ///    (`write_1st_parameter_row_derivatives`, 0x70c5a0) for a first help parameter that writes a row, then slot 87
    ///    (`write_2nd_parameter_row_derivatives`, 0x70cab0) for a second help parameter that writes a row, with the
    ///    next row number.
    ///
    /// # Panics
    ///
    /// For a zero curvature (`dm_parametric_zero_curvature_derivatives`, 0x3e95b0), for a fixed end tangent (+96),
    /// and for the panics of the steps.
    pub fn parametric_write_derivative(&self, s: &Subdiagram, row: &MatrixRow, j: &mut Matrix, limits: &mut [f64]) {
        let p = row.parametric.as_deref().expect("a parametric row");
        assert!(
            !p.fixed_end_tangent,
            "the fixed end tangent (+96) of DCM2_parametric_row::write_derivative (0x70bfe0) comes with task N.3"
        );
        let ends = self.row_ends(s, p);
        let [r1, r2] = p.parameters.map(|q| s.record(q.record));
        if let Ok(number) = usize::try_from(row.numbers[0]) {
            assert!(
                !p.zero_curvature,
                "dm_parametric_zero_curvature_derivatives (0x3e95b0) comes with task N.3"
            );
            let root = CircleRoot(self.d_nodes[p.d].circle_roots[1]);
            let data_root = self.d_nodes[p.d].data.roots[1];
            let ctx = self.parametric_context(s);
            self.parametric_row_line_reads(p, &[LineRead::Direction]);
            let derivatives = dm_parametric_derivatives(ends.input(0), ends.input(1), root, data_root, &ctx);
            for (r, d) in [r1, r2].into_iter().zip(&derivatives) {
                self.assert_not_in_numerical_set(r, "DCM2_parametric_row::write_derivative (0x70bfe0)");
                self.write_derivative_terms(s, r, number, &d.end, j, limits);
            }
            for (q, d) in p.parameters.iter().zip(&derivatives) {
                Self::write_parameter_derivative(s, q, d, number, j, limits, false, false);
            }
            self.write_variable_derivative(s, self.v_variable_g(row.d), number, j);
            self.write_equal_dist_and_angle_derivative(s, p.d, number, j);
        }
        if p.count <= 1 {
            return;
        }
        let Ok(number) = usize::try_from(row.numbers[1]) else {
            return;
        };
        // Slot 86 gets the second row number (+56, its index 1), which then increments for slot 87.
        let mut number = number;
        if p.parameters[0].write_row() {
            self.write_1st_parameter_row_derivatives(s, p, &ends, j, limits, number);
            number += 1;
        }
        if row.numbers[p.count - 1] >= 0 && p.parameters[1].write_row() {
            self.write_2nd_parameter_row_derivatives(s, p, &ends, j, limits, number);
        }
    }

    /// `DCM2_parametric_row::write_1st_parameter_row_derivatives(J, limits, row)` (slot 86, 0x70c5a0): the row of the
    /// first help parameter. O(n) in the records.
    ///
    /// With l1 (l2) the lock of the first (second) help parameter with the side 2 of its end:
    ///
    /// 1. [`parametric_derivative`] with the first end first (the byte +97, l1, l2).
    /// 2. Without l1: `write_derivative_terms` for the first end and then the second end. The offset node of the
    ///    first end (slot 12 of its node data) is not in the port. Then [`Self::write_parameter_derivative`] of the two
    ///    help parameters (with `true`, `false`).
    /// 3. With l1: a fixed first help parameter goes to the writes of the help parameters of step 2. Else the column
    ///    of the first help parameter gets 1.0.
    ///
    /// # Panics
    ///
    /// For the panics of [`parametric_derivative`], and for a record in a numerical set.
    fn write_1st_parameter_row_derivatives(
        &self,
        s: &Subdiagram,
        p: &ParametricRow,
        ends: &RowEnds,
        j: &mut Matrix,
        limits: &mut [f64],
        number: usize,
    ) {
        let [first, second] = &p.parameters;
        let locked = ends.states[0].locked && ends.states[0].side == 2;
        let flags = FootFlags {
            both: p.byte_97,
            locked_other: locked,
            locked: ends.states[1].locked && ends.states[1].side == 2,
            data_flags: self.d_nodes[p.d].data.flags,
        };
        let ctx = self.parametric_context(s);
        self.parametric_row_line_reads(p, &[LineRead::Direction]);
        let [d1, d2] = parametric_derivative(ends.input(0), ends.input(1), flags, &ctx);
        let [r1, r2] = p.parameters.map(|q| s.record(q.record));
        if !locked {
            for (r, d) in [(r1, &d1), (r2, &d2)] {
                self.assert_not_in_numerical_set(
                    r,
                    "DCM2_parametric_row::write_1st_parameter_row_derivatives (0x70c5a0)",
                );
                self.write_derivative_terms(s, r, number, &d.end, j, limits);
            }
        } else if first.numeric.fixed != PARAMETER_FIXED {
            let column = usize::try_from(first.numeric.column).expect("a help parameter with a row has a column");
            *j.get_mut(number, column).expect("the row and the column are in J") += 1.0;
            return;
        }
        Self::write_parameter_derivative(s, first, &d1, number, j, limits, true, false);
        Self::write_parameter_derivative(s, second, &d2, number, j, limits, true, false);
    }

    /// `DCM2_parametric_row::write_2nd_parameter_row_derivatives(J, limits, row)` (slot 87, 0x70cab0): the row of the
    /// second help parameter. O(n) in the records.
    ///
    /// With b = (+64 = 3) or (the two help parameters have the byte +72), and the flag l = the first help parameter
    /// is locked and the side of the first end is 2:
    ///
    /// 1. If the side of the second end is not 2 or its help parameter is not locked: [`parametric_derivative`]
    ///    with the second end first (b, `false`, l), `write_derivative_terms` for the first end and then the second
    ///    end. Then [`Self::write_parameter_derivative`] of the two help parameters (with `true`, `false`).
    /// 2. Else `parametric_derivative` with `true` as a6. A fixed second help parameter goes to the step 1 writes of
    ///    the help parameters. Else the column of the second help parameter gets 1.0.
    ///
    /// # Panics
    ///
    /// For the panics of [`parametric_derivative`], and for a record in a numerical set.
    fn write_2nd_parameter_row_derivatives(
        &self,
        s: &Subdiagram,
        p: &ParametricRow,
        ends: &RowEnds,
        j: &mut Matrix,
        limits: &mut [f64],
        number: usize,
    ) {
        let [first, second] = &p.parameters;
        let both = p.count == 3 || (first.alias && second.alias);
        let locked = ends.states[0].locked && ends.states[0].side == 2;
        let unlocked = ends.states[1].side != 2 || !ends.states[1].locked;
        let flags = FootFlags {
            both,
            locked_other: !unlocked,
            locked,
            data_flags: self.d_nodes[p.d].data.flags,
        };
        let ctx = self.parametric_context(s);
        self.parametric_row_line_reads(p, &[LineRead::Direction]);
        let [d2, d1] = parametric_derivative(ends.input(1), ends.input(0), flags, &ctx);
        let [r1, r2] = p.parameters.map(|q| s.record(q.record));
        if unlocked {
            for (r, d) in [(r1, &d1), (r2, &d2)] {
                self.assert_not_in_numerical_set(
                    r,
                    "DCM2_parametric_row::write_2nd_parameter_row_derivatives (0x70cab0)",
                );
                self.write_derivative_terms(s, r, number, &d.end, j, limits);
            }
        } else if second.numeric.fixed != PARAMETER_FIXED {
            let column = usize::try_from(second.numeric.column).expect("a help parameter with a row has a column");
            *j.get_mut(number, column).expect("the row and the column are in J") += 1.0;
            return;
        }
        Self::write_parameter_derivative(s, first, &d1, number, j, limits, true, false);
        Self::write_parameter_derivative(s, second, &d2, number, j, limits, true, false);
    }

    /// `DCM2_subdiagram_parameter::write_parameter_derivative(row, J, limits, a4, a5)` (0xad0600): the derivative of
    /// the row for the help parameter `q`, from +24 and +32 of the numeric geometry of its end (`d`). O(1).
    ///
    /// A parameter with the fixed status 1 or with no column (+88 < 0) writes nothing. With f the fixed status 1 or
    /// 2 and k the lock byte (+24): without `a5`, f becomes `f | k` if not `a4`. With `a5` and not `a4`, f becomes
    /// k. If f is set, the column gets 1.0 only with k. Else (and with `a4` and `a5`) the column gets
    /// `+24 / S_p + J`, and the step limit of the column becomes +32 if it is more than +32.
    #[allow(clippy::too_many_arguments)]
    pub(super) fn write_parameter_derivative(
        s: &Subdiagram,
        q: &SubdiagramParameter,
        d: &ParametricDerivatives,
        number: usize,
        j: &mut Matrix,
        limits: &mut [f64],
        a4: bool,
        a5: bool,
    ) {
        if q.numeric.fixed == PARAMETER_FIXED {
            return;
        }
        let Ok(column) = usize::try_from(q.numeric.column) else {
            return;
        };
        let locked = q.numeric.locked;
        let fixed = q.numeric.fixed_or_fixed_during_solve();
        let flag = match (a4, a5) {
            (false, false) => Some(fixed || locked),
            (true, false) => Some(fixed),
            (false, true) => Some(locked),
            (true, true) => None,
        };
        let entry = j.get_mut(number, column).expect("the row and the column are in J");
        if flag == Some(true) {
            if locked {
                *entry += 1.0;
            }
            return;
        }
        let scale = s.record(q.record).parameter_scale;
        // The original adds +24 / S_p + J. An addition gives the same bits in the two orders.
        *entry += d.parameter / scale;
        if limits[column] > d.parameter_limit {
            limits[column] = d.parameter_limit;
        }
    }

    /// `DCM2_parametric_row::write_residual(r)` (slot 304, 0x71b0d0). O(n) in the records.
    ///
    /// 1. With an active first row number: the target t is the effective value of the d node (slot 156), and the
    ///    measure m is [`dm_parametric_residual`] of the two ends with the curve data of the help parameters. A
    ///    circle end of a d node with no minimum distance bond goes through `DCM2_dm_distance_to_circle`, and then t
    ///    is the value of the dimension data (`circle_residual_terms`). Without the fixed end tangent (+96), r of
    ///    the row becomes m − t.
    /// 2. With more than one row and an active second row number: slot 88 (`write_1st_parameter_residual`) for a
    ///    first help parameter that writes a row, then slot 89 (`write_2nd_parameter_residual`, 0x71b780) for a second
    ///    help parameter that writes a row, with the next row number.
    ///
    /// # Panics
    ///
    /// For an internal equal distance (slot 274 and slot 377), for a zero curvature
    /// (`dm_parametric_zero_curvature_residual`, 0x3ecd50), for a fixed end tangent, and for the panics of the
    /// measures.
    pub fn parametric_write_residual(&self, s: &Subdiagram, row: &MatrixRow, r: &mut [f64]) {
        let p = row.parametric.as_deref().expect("a parametric row");
        assert!(
            !p.fixed_end_tangent,
            "the fixed end tangent (+96) of DCM2_parametric_row::write_residual (0x71b0d0) comes with task N.3"
        );
        let ends = self.row_ends(s, p);
        if let Ok(number) = usize::try_from(row.numbers[0]) {
            let d = &self.d_nodes[p.d];
            assert!(
                !self.an_internal_equal_distance(p.d),
                "the internal equal distance of DCM2_parametric_row::write_residual (0x71b0d0) comes with task N.3"
            );
            assert!(
                !self.loader_writes(p.d),
                "slot 156 of a renormalised d node in DCM2_parametric_row::write_residual (0x71b0d0) comes with task \
                 B.5"
            );
            let root = CircleRoot(d.circle_roots[1]);
            let target = d_node_effective_value(
                &d.data,
                root,
                &ends.ends[0].value,
                &ends.ends[1].value,
                self.globals.resolutions.linear,
            );
            assert!(
                !p.zero_curvature,
                "dm_parametric_zero_curvature_residual (0x3ecd50) comes with task N.3"
            );
            self.parametric_row_line_reads(p, &[LineRead::Direction, LineRead::Point]);
            let measure = dm_parametric_residual(
                ends.input(0),
                ends.input(1),
                d.data.roots[1],
                self.globals.resolutions.relative,
            );
            let [g1, g2] = self.d_ends(p.d);
            let (m, t) = circle_residual_terms(
                measure,
                target.value,
                &d.data,
                root,
                [g1, g2].map(|g| is_circle(self.geometry(g).kind)),
                [&ends.ends[0].value, &ends.ends[1].value],
            );
            r[number] = m - t;
        }
        if p.count <= 1 {
            return;
        }
        let Ok(number) = usize::try_from(row.numbers[1]) else {
            return;
        };
        // Slot 88 gets the second row number (+56, its index 1), which then increments for slot 89.
        let mut number = number;
        if p.parameters[0].write_row() {
            self.write_1st_parameter_residual(s, p, &ends, r, number);
            number += 1;
        }
        if row.numbers[p.count - 1] >= 0 && p.parameters[1].write_row() {
            self.write_2nd_parameter_residual(s, p, &ends, r, number);
        }
    }

    /// `DCM2_parametric_row::write_1st_parameter_residual(r, row)` (slot 88, 0x71b5f0). O(1).
    ///
    /// If the side of the first end is 2 and its help parameter is locked, r of the row becomes 0. Else r of the row
    /// becomes [`parametric_residual`] with the first end first (the byte +97, `false`, and the lock of the second
    /// help parameter with the side 2 of the second end).
    fn write_1st_parameter_residual(
        &self,
        s: &Subdiagram,
        p: &ParametricRow,
        ends: &RowEnds,
        r: &mut [f64],
        number: usize,
    ) {
        if ends.states[0].side == 2 && ends.states[0].locked {
            r[number] = 0.0;
            return;
        }
        let flags = FootFlags {
            both: p.byte_97,
            locked_other: false,
            locked: ends.states[1].locked && ends.states[1].side == 2,
            data_flags: self.d_nodes[p.d].data.flags,
        };
        self.parametric_row_line_reads(p, &[LineRead::Direction]);
        r[number] = parametric_residual(ends.input(0), ends.input(1), flags, &self.parametric_context(s));
    }

    /// `DCM2_parametric_row::write_2nd_parameter_residual(r, row)` (slot 89, 0x71b780). O(1).
    ///
    /// If the side of the second end is 2 and its help parameter is locked, r of the row becomes 0. Else, with b =
    /// (+64 = 3) or (slot 3 of the two geometries gives 3), r of the row becomes [`parametric_residual`] with the
    /// second end first (b, `false`, and the lock of the first help parameter with the side 2 of the first end).
    fn write_2nd_parameter_residual(
        &self,
        s: &Subdiagram,
        p: &ParametricRow,
        ends: &RowEnds,
        r: &mut [f64],
        number: usize,
    ) {
        if ends.states[1].side == 2 && ends.states[1].locked {
            r[number] = 0.0;
            return;
        }
        let alias = |e: &ParametricEnd| matches!(e.kind, 3..=6 | 18..=21);
        let flags = FootFlags {
            both: p.count == 3 || (alias(&ends.ends[0]) && alias(&ends.ends[1])),
            locked_other: false,
            locked: ends.states[0].locked && ends.states[0].side == 2,
            data_flags: self.d_nodes[p.d].data.flags,
        };
        self.parametric_row_line_reads(p, &[LineRead::Direction]);
        r[number] = parametric_residual(ends.input(1), ends.input(0), flags, &self.parametric_context(s));
    }
}
