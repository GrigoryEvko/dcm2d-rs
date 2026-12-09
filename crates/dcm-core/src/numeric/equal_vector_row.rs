//! The rows of the internal d nodes of the types 53 (`DERIVATIVE1`) and 54 (`DERIVATIVE2`) of an EQUAL_FIRST_DERIVATIVE
//! and an EQUAL_SECOND_DERIVATIVE: `DCM2_equal_first_derivative_row` (constructor 0x6e0be0, vtable 0xdf1180) and
//! `DCM2_equal_second_derivative_row` (constructor 0x6e0790). Also the slots of their equal sizes `DCM2_equal_first`
//! and `DCM2_equal_second` (a `DCM2_equal_der` with a vector freedom) that the numeric solve calls.
//!
//! Each row is a `DCM2_equal_derivative_row` (refer to `numeric/equal_derivative_row.rs`) with two row numbers: the
//! residual is the difference of the derivative of the curve g1 at the help parameter and the derivative of the equal
//! size, one row for each component.

use d3u::geom::Vec2;
use d3u::maths;
use dcm_frustum::app::Application;
use dcm_matrix::Matrix;

use super::equal_derivative_row::EqualDerivativeRow;
use super::parametric_row::PARAMETER_FIXED;
use super::process::MatrixRow;
use super::subdiagram::Subdiagram;
use crate::measure::parametric::{parameter_range, zero_parametric_derivatives};
use crate::model::arena::Id;
use crate::model::dimension::flags;
use crate::model::kinds::GeometryKind;
use crate::system::System;
use crate::system::equal_derivative::derivatives;
use crate::system::equal_distance::{EqualLink, EqualSizeKind};
use crate::system::nodes::GNode;

/// The type of a `DCM2_equal_first_derivative_row`: slot 52 (`type`, 0x6cf070) gives 43.
pub const EQUAL_FIRST_DERIVATIVE_ROW_TYPE: i32 = 43;

/// The type of a `DCM2_equal_second_derivative_row`: slot 52 (`type`, 0x6cf080) gives 44.
pub const EQUAL_SECOND_DERIVATIVE_ROW_TYPE: i32 = 44;

/// The s node statuses 1 and 3, for which `compute_size` (0x480ac0, 0x480d30) measures the head of the hes list.
const HEAD_STATUSES: [i32; 2] = [1, 3];

/// The side `DCM_PN_DEFAULT` (2) of slot 61 in `DCM2_equal_second::compute_size` (0x480d30) and in the help parameter
/// part of `DCM2_equal_first_derivative_row::write_derivative` (0x7117c0).
const PN_DEFAULT: i32 = 2;

/// The two row numbers of an equal derivative vector row: the rows of the x and the y components. O(1).
///
/// # Panics
///
/// If a row of the two is not active (the original writes the residual at the index −1).
fn row_numbers(row: &MatrixRow) -> [usize; 2] {
    [0, 1].map(|i| usize::try_from(row.numbers[i]).expect("the two rows of an equal derivative vector row are active"))
}

impl<F: Application> System<F> {
    /// `true` if `row` is a `DCM2_equal_first_derivative_row` or a `DCM2_equal_second_derivative_row` (the types 43 and
    /// 44 of slot 52). O(1).
    #[must_use]
    pub fn is_equal_vector_row(row: &MatrixRow) -> bool {
        row.equal_derivative.as_deref().is_some_and(|e| {
            matches!(
                e.row_type,
                EQUAL_FIRST_DERIVATIVE_ROW_TYPE | EQUAL_SECOND_DERIVATIVE_ROW_TYPE
            )
        })
    }

    /// The target of the residual of an equal derivative vector row: with the byte +550 clear, `DCM2_equal_der::deriv`
    /// (0x486200) of the equal size (+88 of the row), negated (`operator*=(−1.0)`) if
    /// `DCM2_equal_derivative_handler::anti_aligned` (0x470620, the bit 0x10 of +120 of the data of the d node is clear).
    /// O(1).
    ///
    /// # Panics
    ///
    /// For the byte +550 (`DCM2_hes_node::my_deriv`, the localised solve, task K.5).
    fn equal_vector_target(&self, e: &EqualDerivativeRow) -> Vec2 {
        let size = e.size.expect("an equal derivative vector row has an equal size");
        assert!(
            !self.equal_size(size).scalar_size,
            "DCM2_hes_node::my_deriv of an equal derivative vector row with the byte +550 comes with task K.5"
        );
        let v = self.equal_der_deriv(size);
        if self.d_nodes[e.d].data.flags & flags::MEASURED_SIDE == 0 {
            v * -1.0
        } else {
            v
        }
    }

    /// `DCM2_equal_first_derivative_row::write_residual(r)` (slot 38, 0x71de70) and
    /// `DCM2_equal_second_derivative_row::write_residual(r)` (0x71dfd0). O(p²) in the degree of a spline.
    ///
    /// D is P′ (or P″) of slot 61 of g1 at the value of the help parameter, with the side of slot 10 of the data of the
    /// d node for g1. With the target s of `equal_vector_target`, the residual of the first row number is D.x − s.x,
    /// and of the second D.y − s.y.
    ///
    /// # Panics
    ///
    /// If a row number is not active, and for the panics of the target and of the evaluators.
    pub fn equal_vector_write_residual(&self, row: &MatrixRow, r: &mut [f64]) {
        let e = row.equal_derivative.as_deref().expect("an equal derivative row");
        let target = self.equal_vector_target(e);
        let g1 = self.d_ends(e.d)[0];
        let globals = self.bond_globals();
        let b = self.bond_geometry(g1);
        let side = self.pn_discon_side(e.d, 0);
        let (first, second) = derivatives(&b, &globals.view, e.parameter.numeric.value, side, globals.accuracy);
        let d = if e.row_type == EQUAL_FIRST_DERIVATIVE_ROW_TYPE {
            first
        } else {
            second
        };
        let [n0, n1] = row_numbers(row);
        r[n0] = d.x - target.x;
        r[n1] = d.y - target.y;
    }

    /// `DCM2_equal_first_derivative_row::solved(r, tol1, tol2)` (slot 48, 0x6cf720, the same function as
    /// `DCM2_deriv1_row::solved`): tol1 > |r| of the two row numbers (`comisd` with `seta`, thus a NaN is not solved).
    /// O(1).
    ///
    /// # Panics
    ///
    /// If a row number is not active.
    #[must_use]
    pub fn equal_vector_row_solved(row: &MatrixRow, r: &[f64], tol1: f64) -> bool {
        let [n0, n1] = row_numbers(row);
        tol1 > r[n0].abs() && tol1 > r[n1].abs()
    }

    /// `DCM2_matrix_row::has_scaling_freedom(g)` (0x6dbce0): slot 302 (`copy_parent`, 0x31d7d0) of `g` gives the node.
    /// The result is `true` if it has a record (+296) and the record of `use_numericg` has a node of the types 7 thru 9
    /// (a scalable set). O(n) in the records.
    ///
    /// # Panics
    ///
    /// For a record of a scalable set (the scale derivatives of the equal derivative vector rows, task N.3).
    pub(crate) fn has_scaling_freedom(&self, s: &Subdiagram, g: Id<GNode>) -> bool {
        if Self::numeric_record(s, g).is_none() {
            return false;
        }
        let record = s.record(self.use_numericg(s, g));
        let scalable = (7..=9).contains(&self.geometry(record.node).kind.0);
        assert!(
            !scalable,
            "has_scaling_freedom (0x6dbce0) of a scalable set in an equal derivative vector row comes with task N.3"
        );
        false
    }

    /// `DCM2_equal_first_derivative_row::write_derivative(J, limits)` (slot 35, 0x7117c0) and
    /// `DCM2_equal_second_derivative_row::write_derivative` (0x712120). O(n) in the records.
    ///
    /// 1. The numeric geometry of g1 gets `zero_derivatives(L, A)`. For an ellipse (the type 3), with (sin t, cos t)
    ///    of t the value of the help parameter, (sin φ, cos φ) of φ = `ellipse_argument(true)` (0x43eea0: `atan2(−d.y,
    ///    d.x)` of the unit direction d of slot 56), a and b the radii (slots 57 and 58 with `true`), and L the angle
    ///    scale (+40), the derivatives of the components 2 thru 4 for the first row number, then for the second:
    ///    - P′: ((sin t·(sin φ·a) + (cos φ·b)·cos t)/L, −cos φ·sin t, cos t·sin φ), then (((a·cos φ)·sin t −
    ///      (b·sin φ)·cos t)/L, sin t·sin φ, cos t·cos φ).
    ///    - P″: ((cos t·(sin φ·a) − (cos φ·b)·sin t)/L, −cos φ·cos t, −sin φ·sin t), then (((cos φ·a)·cos t +
    ///      (b·sin φ)·sin t)/L, cos t·sin φ, (−cos φ)·sin t).
    ///
    ///    Each row gets `write_derivative_terms` of g1 (a record in a numerical set calls `convert_to_set_derivatives`).
    ///    For each other type, with D the derivative (P′ or P″ of slot 61 at t, with the side of slot 10 of the data
    ///    for g1), l = |D| and (sin a, cos a) of a = `argument(D)`: the component 2 is l·sin a/L for the first row
    ///    number and (−l)·cos a/L for the second. With `has_scaling_freedom`, the component 3 is D.x/L, then D.y/L.
    /// 2. A help parameter with the byte +72 that is not fixed (+52 is not 1) and not locked: P′, P″, and P‴ of slot 61
    ///    at t (`DCM_PN_DEFAULT` for the first derivative; the side of slot 10 of the data for g1 and, with no "use best
    ///    code", `estimate_3rd_derivative` for the second). With l = |P′| and m = 1.0 if l < 10ε (`cmpltsd`), else l:
    ///    if |P″| ≤ 10ε (`jbe`, thus also a NaN), the limit is 0.5·range·S_p, else m·0.5/|P″|·S_p, with the range of
    ///    the numeric geometry (0x74f5d0) and the parameter scale S_p (+48). The column c of the help parameter gets
    ///    `J[n0][c] = D′.x/S_p` and `J[n1][c] = D′.y/S_p` (written, not added), with D′ = P″ for the first derivative and
    ///    P‴ for the second, and the step limit c becomes the limit if it is more. A locked help parameter adds 1.0 to
    ///    its column in the two rows.
    /// 3. The equal size (+88), if it has a record (`numeric_geom`): `zero_derivatives(L, A)`, then −1.0 for the
    ///    components 0 and 1, or 1.0 if `anti_aligned` (the byte +550 is clear). The column of the component 0 of its
    ///    record gets the value of the component 0 + J in the first row, and the column of the component 1 the value
    ///    of the component 1 + J in the second row. Each step limit becomes L/A if it is more.
    ///
    /// # Panics
    ///
    /// If a row number is not active, if g1 has no record, for a record in a numerical set or a scalable set (task
    /// N.3), for the side of a
    /// second derivative that is not `DCM_PN_DEFAULT` (`estimate_3rd_derivative` with a side, task B.3), for the byte
    /// +550 (task K.5), and for the panics of the evaluators and of `write_derivative_terms`.
    pub fn equal_vector_write_derivative(&self, s: &Subdiagram, row: &MatrixRow, j: &mut Matrix, limits: &mut [f64]) {
        let e = row.equal_derivative.as_deref().expect("an equal derivative row");
        let second = e.row_type == EQUAL_SECOND_DERIVATIVE_ROW_TYPE;
        let [n0, n1] = row_numbers(row);
        let res = self.globals.resolutions;
        let g1 = self.d_ends(e.d)[0];
        let r1 = Self::numeric_record(s, g1)
            .expect("the first end of an equal derivative vector row has a record (numeric_geom)");
        let kind = self.geometry(g1).kind;
        let mut d = zero_parametric_derivatives(&self.parametric_end(r1), res.linear, res.angular).end;
        let globals = self.bond_globals();
        let b = self.bond_geometry(g1);
        let t = e.parameter.numeric.value;
        assert!(
            !(7..=10).contains(&self.geometry(r1.node).kind.0),
            "convert_to_set_derivatives of the equal derivative vector row (0x7117c0) comes with task N.3"
        );
        let scale = r1.angle_scale;
        if kind == GeometryKind::ELLIPSE {
            let (st, ct) = maths::sincos(t);
            let direction = b.ellipse_direction(&globals.view, true, true);
            let (sp, cp) = maths::sincos(maths::atan2(-direction.y, direction.x));
            let a = b.ellipse_major_radius(&globals.view, true);
            let minor = b.ellipse_minor_radius(&globals.view, true);
            let rows: [[f64; 3]; 2] = if second {
                [
                    [(ct * (sp * a) - cp * minor * st) / scale, -cp * ct, -sp * st],
                    [(cp * a * ct + minor * sp * st) / scale, ct * sp, -cp * st],
                ]
            } else {
                [
                    [(st * (sp * a) + cp * minor * ct) / scale, -cp * st, ct * sp],
                    [(a * cp * st - minor * sp * ct) / scale, st * sp, ct * cp],
                ]
            };
            for (number, values) in [n0, n1].into_iter().zip(rows) {
                d.values[2..5].copy_from_slice(&values);
                self.write_derivative_terms(s, r1, number, &d, j, limits);
            }
        } else {
            let side = self.pn_discon_side(e.d, 0);
            let (first, second_derivative) = derivatives(&b, &globals.view, t, side, globals.accuracy);
            let v = if second { second_derivative } else { first };
            let l = v.length();
            let (sin, cos) = maths::sincos(v.argument());
            let scaling = self.has_scaling_freedom(s, g1);
            d.values[2] = l * sin / scale;
            if scaling {
                d.values[3] = v.x / scale;
            }
            self.write_derivative_terms(s, r1, n0, &d, j, limits);
            d.values[2] = -l * cos / scale;
            if scaling {
                d.values[3] = v.y / scale;
            }
            self.write_derivative_terms(s, r1, n1, &d, j, limits);
        }
        let p = &e.parameter;
        if p.alias {
            let column = || usize::try_from(p.numeric.column).expect("a free help parameter has a column");
            if p.numeric.fixed != PARAMETER_FIXED && !p.numeric.locked {
                let side = if second {
                    self.pn_discon_side(e.d, 0)
                } else {
                    PN_DEFAULT
                };
                assert!(
                    !second || side == PN_DEFAULT,
                    "estimate_3rd_derivative (0x77ae00) with the side {side} of the equal second derivative row \
                     (0x712120) comes with task B.3"
                );
                let (first, second_derivative) = derivatives(&b, &globals.view, t, side, globals.accuracy);
                let change = if second {
                    crate::construct::direction_point::third_derivative(&b, t, &globals)
                } else {
                    second_derivative
                };
                let l = first.length();
                let m = if l < res.relative { 1.0 } else { l };
                let second_length = second_derivative.length();
                let parameter_scale = r1.parameter_scale;
                let limit = if crate::branch::jbe(second_length, res.relative) {
                    0.5 * parameter_range(kind.0, || b.spline_limits()) * parameter_scale
                } else {
                    m * 0.5 / second_length * parameter_scale
                };
                let c = column();
                *j.get_mut(n0, c).expect("the row and the column are in J") = change.x / parameter_scale;
                *j.get_mut(n1, c).expect("the row and the column are in J") = change.y / parameter_scale;
                if limits[c] > limit {
                    limits[c] = limit;
                }
            }
            if p.numeric.locked {
                for number in [n0, n1] {
                    *j.get_mut(number, column()).expect("the row and the column are in J") += 1.0;
                }
            }
        }
        let Some(size) = e.size else {
            return;
        };
        if Self::numeric_record(s, size).is_none() {
            return;
        }
        assert!(
            !self.equal_size(size).scalar_size,
            "the equal size of the equal derivative vector row (0x7117c0) with the byte +550 comes with task K.5"
        );
        let value = if self.d_nodes[e.d].data.flags & flags::MEASURED_SIDE == 0 {
            1.0
        } else {
            -1.0
        };
        let record = s.record(self.use_numericg(s, size));
        let limit = res.linear / res.angular;
        for (k, number) in [n0, n1].into_iter().enumerate() {
            let c = usize::try_from(record.columns[k])
                .expect("the components of the equal size of an equal derivative vector row have columns");
            *j.get_mut(number, c).expect("the row and the column are in J") += value;
            if limits[c] > limit {
                limits[c] = limit;
            }
        }
    }
    /// `DCM2_equal_der::canonical_modify_ng(ng, increments, k)` (slot 248, 0x481990) of the equal size `g` with the
    /// increments `u` of the components 0 and 1. O(1).
    ///
    /// v = `deriv` + u with no scale (the derivative +552 with the byte +550 clear, refer to
    /// [`Self::equal_der_deriv`]), then `set_deriv(v)`: `DCM2_vec_2d_freedom::set_value(v, false)` and +552 = v.
    pub fn equal_der_canonical_modify(&mut self, g: Id<GNode>, u: Vec2) {
        let v = self.equal_der_deriv(g) + u;
        self.equal_der_set_deriv(g, v);
    }

    /// `DCM2_equal_first::initialise_variable()` (slot 259, 0x4810d0) and `DCM2_equal_second::initialise_variable()`
    /// (0x481110): slot 367 is the `compute_size` of the class, thus with a hes node (+8 of the list +528),
    /// [`Self::equal_der_compute_size`]. O(h) in the hes nodes.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::equal_der_compute_size`].
    pub fn equal_der_initialise_variable(&mut self, g: Id<GNode>) {
        let _ = self.equal_der_compute_size(g);
    }

    /// `DCM2_equal_first::compute_size()` (slot 367, 0x480d00 and 0x480ac0) and `DCM2_equal_second::compute_size()`
    /// (0x480f50 and 0x480d30): the derivative of the equal size `g` from one of its internal d nodes. The result is
    /// always `true`. O(h) in the hes nodes, and the solve of slot 192.
    ///
    /// With no hes node (+8 of the list +528), no change. Else:
    ///
    /// 1. The hes node x: the head of the circular list +528 for the s node status 1 or 3, else its tail (+24 of the
    ///    head). The internal d node of x and its g1 (the first bond), and the equal derivative d node (slot 81,
    ///    `my_equal_derivative_d_node`).
    /// 2. Without the byte +550: if the measured side (bit 0x10 of +120) of the data of the equal derivative d node is
    ///    clear, `set_anti_aligned` (0x470650) of the d node of the next hes node (+16) clears the bit 0x10 of its data,
    ///    and `set_aligned` (0x470670) of x sets the bit of its data.
    /// 3. With no p node of g1: slot 192 of the equal derivative d node (`get_help_parameters`,
    ///    [`Self::equal_derivative_help_parameters`]) gives t1 and t2, and t is t1 if g1 is the g node of its first
    ///    bond, else t2.
    /// 4. P′ of slot 61 at t for a `DCM2_equal_first`, with the side of slot 10 of the data of x for g1 (the disassembly
    ///    pushes it at 0x480c2c), and P″ with `DCM_PN_DEFAULT` for a `DCM2_equal_second`.
    /// 5. `DCM2_vec_2d_freedom::set_value(v, false)` and +552 = v.
    ///
    /// # Panics
    ///
    /// For the byte +550 (task K.5), for a p node at the end (`DCM2_p_node::parameter_value`, task C.1fc), and for
    /// the panics of [`Self::equal_derivative_help_parameters`] and of the evaluators.
    pub fn equal_der_compute_size(&mut self, g: Id<GNode>) -> bool {
        let es = self.equal_size(g);
        let second = match es.kind {
            EqualSizeKind::First => false,
            EqualSizeKind::Second => true,
            kind => panic!("DCM2_equal_der::compute_size of the equal size {kind:?}, which is not a DCM2_equal_der"),
        };
        assert!(
            !es.scalar_size,
            "compute_size (0x480ac0, 0x480d30) with the byte +550 of the DCM2_equal_der comes with task K.5"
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
            panic!("compute_size (0x480ac0): the d node of a hes node has no equal derivative handler");
        };
        if self.d_nodes[origin].data.flags & flags::MEASURED_SIDE == 0 {
            self.d_nodes[next].data.flags &= !flags::MEASURED_SIDE;
            self.d_nodes[x].data.flags |= flags::MEASURED_SIDE;
        }
        let h = self.d_nodes[x].bonds[0];
        let g1 = self.bonds[h].g_node;
        assert!(
            self.parameter_node_of_bond(g1, h).is_none(),
            "DCM2_p_node::parameter_value of DCM2_equal_der compute_size (0x480ac0, 0x480d30) comes with task C.1fc"
        );
        let (_, t1, t2) = self.equal_derivative_help_parameters(origin);
        let t = if g1 == self.d_ends(origin)[0] { t1 } else { t2 };
        let globals = self.bond_globals();
        let b = self.bond_geometry(g1);
        let v = if second {
            derivatives(&b, &globals.view, t, PN_DEFAULT, globals.accuracy).1
        } else {
            let side = self.pn_discon_side(x, 0);
            derivatives(&b, &globals.view, t, side, globals.accuracy).0
        };
        self.equal_der_set_deriv(g, v);
        true
    }
}
