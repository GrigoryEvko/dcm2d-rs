//! `DCM2_equal_curvature_row` (vtable 0xdf0c00, constructor 0x6e0ed0): the row of an internal d node of the type 51
//! (an end of an EQUAL_CURVATURE), and the slots of the equal size `DCM2_equal_cur` (vtable of the constructor
//! 0x485f00) that the numeric solve calls.
//!
//! The row is a `DCM2_equal_derivative_row` ([`EqualDerivativeRow`]) with the byte of its constructor set. The
//! relocations of the vtable 0xdf0c00 give the slots that the class replaces: 280 (`write_derivative`, 0x710b00),
//! 304 (`write_residual`, 0x71db70), 328 (`post_iteration_check`, 0x6dc9e0), 384 (`solved`, 0x6d14c0), 416 (`type`,
//! 0x6cf050: 41), and 680 (`recalculate_scales`, 0x6e35a0). The two slots 328 and 680 call `set_scale_factor(false)`
//! (0x6dc5b0). The other slots are the slots of `DCM2_equal_derivative_row`.
//!
//! The field +96 of the row is the interpolation condition of `find_matching_interp_condition` (0x6de6f0), which
//! needs the interpolation conditions of a spline (slot 59 of the g node +120). The port has no interpolation
//! condition, thus the field is null and the help parameter of the row gives the parameter.
//!
//! The curvature scale (+56 of the numeric geometry) of the record of the equal size scales the residual of the row.
//! `set_curvature_scale` (0xaad3f0) gives it 0.01·S² (the subdiagram +408) for a curvature, and `set_scale_factor`
//! changes it.

use dcm_frustum::app::Application;
use dcm_matrix::Matrix;

use super::equal_derivative_row::EqualDerivativeRow;
use super::parametric_row::PARAMETER_FIXED;
use super::process::{MatrixRow, required};
use super::subdiagram::Subdiagram;
use crate::branch::{jbe, maxsd, minsd};
use crate::construct::direction_point::estimate_third_derivative;
use crate::measure::curvature::{curvature, curvature_derivative, curvature_derivatives, radius_of_curvature};
use crate::measure::derivative::zero_derivatives;
use crate::measure::parametric::parameter_range;
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::system::System;
use crate::system::equal_derivative::derivatives;
use crate::system::equal_distance::{EqualLink, EqualSizeKind};
use crate::system::nodes::{DNode, GNode, VNode};

/// The type of a `DCM2_equal_curvature_row`: slot 52 (`type`, 0x6cf050) gives 41.
pub const EQUAL_CURVATURE_ROW_TYPE: i32 = 41;

/// The type of a `DCM2_equal_curvature_derivative_row` (vtable 0xdf0ec0, constructor 0x6e1120): slot 52 (`type`,
/// 0x6cf060) gives 42.
pub const EQUAL_CURVATURE_DERIVATIVE_ROW_TYPE: i32 = 42;

/// The side `DCM_PN_DEFAULT` (2).
const PN_DEFAULT: i32 = 2;

/// The s node statuses 1 and 3, for which `compute_size` (0x482e30) and `is_curvature` (0x482d90) take the head of the
/// hes list.
const HEAD_STATUSES: [i32; 2] = [1, 3];

/// 0.01 (the double at 0xb91270): the factor of the subdiagram size in `set_scale_factor` (0x6dc5b0).
const SIZE_FACTOR: f64 = f64::from_bits(0x3f84_7ae1_47ae_147b);
/// 0.05 (the double at 0xba0be0).
const SCALE_FACTOR: f64 = f64::from_bits(0x3fa9_9999_9999_999a);
/// 20.0 (the double at 0xba0be8): the factor of the diagnostic mode.
const DIAGNOSTIC_FACTOR: f64 = 20.0;
/// 1/1.1 (the double at 0xba0bf0) and 1.1 (the double at 0xba0bf8): the ratios that `set_scale_factor` accepts.
const RATIO_LOW: f64 = f64::from_bits(0x3fed_1745_d174_5d17);
/// 1.1 (the double at 0xba0bf8).
const RATIO_HIGH: f64 = f64::from_bits(0x3ff1_9999_9999_999a);

/// `DCM2_ellipse_curvature_components(&a, &b, &t, &S, is_curvature, &d3, &d4)`: the derivatives of the curvature (or
/// of the radius of curvature) of an ellipse at t by its two radii a and b, times S. The result is (d3, d4), or `None`
/// for a curvature with w ≤ 0 (the function writes nothing). O(1).
///
/// With (s, c) = `sincos(t)` and w = (c·c)·(b·b) + (s·s)·(a·a), r = √w and q = w·r:
///
/// - A curvature: d3 = (b·q − (((a·a)·3.0)·b)·(s·s)·r)·S / ((w·w)·w) and d4 = (q·a − (((a·3.0)·(b·b))·(c·c))·r)·S /
///   ((w·w)·w).
/// - A radius: d3 = ((s·s)·(3.0·r)/b − q/(b·(a·a)))·S and d4 = ((3.0·r)·(c·c)/a − q/(a·(b·b)))·S.
#[must_use]
pub fn ellipse_curvature_components(a: f64, b: f64, t: f64, scale: f64, is_curvature: bool) -> Option<(f64, f64)> {
    let (s, c) = d3u::maths::sincos(t);
    let (s2, c2) = (s * s, c * c);
    let (a2, b2) = (a * a, b * b);
    let w = c2 * b2 + s2 * a2;
    let r = d3u::maths::sqrt(w);
    let q = w * r;
    if is_curvature {
        if w <= 0.0 || w.is_nan() {
            return None;
        }
        let cube = w * w * w;
        let d3 = (b * q - a2 * 3.0 * b * s2 * r) * scale / cube;
        let d4 = (q * a - a * 3.0 * b2 * c2 * r) * scale / cube;
        Some((d3, d4))
    } else {
        let d3 = (s2 * (3.0 * r) / b - q / (b * a2)) * scale;
        let d4 = (3.0 * r * c2 / a - q / (a * b2)) * scale;
        Some((d3, d4))
    }
}

impl<F: Application> System<F> {
    /// `DCM2_equal_size::my_defining_hes(flag)` (0x482cd0) of the equal size `g`: the d node of the defining hes node,
    /// or `None`. O(h) in the hes nodes.
    ///
    /// The result is `None` for the root −1, for an unmovable node (slot 94), for a node with active radius bonds
    /// (the count +16 of the list +176), and for an equal size with active hes nodes (the count +16 of the list +528).
    /// Else the array +536 with one hes node gives that hes node. With no array and `flag` clear, the tail hes node is
    /// the result if the two bonds of its d node have the same dword +52.
    ///
    /// # Panics
    ///
    /// For the test of the dwords +52 of the two bonds (task C.1fi).
    fn equal_size_defining_hes(&self, g: Id<GNode>, flag: bool) -> Option<Id<DNode>> {
        let node = &self.g_nodes[g];
        if node.root_number == -1 || self.unmovable(g) || node.radius_bond_counts.0[0] > 0 {
            return None;
        }
        let es = self.equal_size(g);
        if es.active != 0 {
            return None;
        }
        match &es.defining {
            Some(array) => (array.len() == 1).then(|| array[0]),
            None if !flag && !es.hes.is_empty() => panic!(
                "the test of the bonds of the tail hes node in DCM2_equal_size::my_defining_hes (0x482cd0) comes with \
                 task C.1fi"
            ),
            None => None,
        }
    }

    /// The hes node that `DCM2_equal_cur::compute_size` (0x482e30) measures: the index into the hes list of the
    /// equal size `g` of its head for the s node status 1 or 3, else of its tail (+24 of the head). O(1).
    fn equal_cur_measured_hes(&self, g: Id<GNode>) -> usize {
        if HEAD_STATUSES.contains(&self.s_status(g)) {
            0
        } else {
            self.equal_size(g).hes.len() - 1
        }
    }

    /// `DCM2_equal_cur::is_curvature()` (0x485ff0 and 0x482d90) of the equal size `g`: `false` with no hes node. Else
    /// `is_curvature` (slot 205) of the equal derivative d node of the defining hes node
    /// (`equal_size_defining_hes` with `false`), or of the hes node of `equal_cur_measured_hes`.
    /// O(h) in the hes nodes.
    ///
    /// # Panics
    ///
    /// For the test of the bonds of the tail hes node in `equal_size_defining_hes` (task C.1fi).
    #[must_use]
    pub fn equal_cur_is_curvature(&self, g: Id<GNode>) -> bool {
        let es = self.equal_size(g);
        if es.hes.is_empty() {
            return false;
        }
        let x = self
            .equal_size_defining_hes(g, false)
            .unwrap_or_else(|| es.hes[self.equal_cur_measured_hes(g)]);
        let Some(EqualLink::Derivative { origin, .. }) = self.d_nodes[x].equal else {
            panic!("is_curvature (0x482d90): the d node of a hes node has no equal derivative handler");
        };
        self.equal_derivative_is_curvature(origin)
    }

    /// `DCM2_equal_cur::compute_size()` (slot 367, 0x4830c0 and 0x482e30): the size of the equal size `g` from one of
    /// its internal d nodes. The result is `true` with no hes node. O(h) in the hes nodes, and the solve of slot 192.
    ///
    /// 1. The hes node x of `equal_cur_measured_hes`, its internal d node, the g1 of that d node (the first
    ///    bond), and the equal derivative d node (slot 81, `my_equal_derivative_d_node`).
    /// 2. Without the byte +560: if the measured side (bit 0x10 of +120) of the data of the equal derivative d node is
    ///    clear, `set_anti_aligned` (0x470650) of the d node of the next hes node (+16) clears the bit 0x10 of its
    ///    data, and `set_aligned` (0x470670) of x sets the bit of its data.
    /// 3. The result is `true` for a circle of the type 2 and for an end whose `alias()` is 3, else `false`. The
    ///    parameter t is 0.0, but for an end whose `alias()` is 3: with no p node, slot 192 of the equal derivative d
    ///    node (`get_help_parameters`) gives t1 and t2, and t is t1 if g1 is the g node of its first bond, else t2.
    /// 4. The value is the curvature of g1 at t (`DCM2_geometry::curvature(t, true, side)`) if `is_curvature`
    ///    ([`Self::equal_cur_is_curvature`]), else its radius of curvature, with the side of slot 10 of the data of the
    ///    internal d node.
    /// 5. `DCM2_scalar_freedom::set_value(v, false)` and +552 = v.
    ///
    /// # Panics
    ///
    /// For the byte +560 (task C.1fi), for a p node at the end (`DCM2_p_node::parameter_value`, task C.1fi), and for
    /// the panics of [`Self::equal_derivative_help_parameters`] and of the measures.
    pub fn equal_cur_compute_size(&mut self, g: Id<GNode>) -> bool {
        let es = self.equal_size(g);
        assert!(
            es.kind == EqualSizeKind::Cur,
            "DCM2_equal_cur::compute_size (0x4830c0) of an equal size that is not a DCM2_equal_cur"
        );
        assert!(
            !es.scalar_size,
            "DCM2_equal_cur::compute_size (0x482e30) with the byte +560 of the equal size comes with task C.1fi"
        );
        if es.hes.is_empty() {
            return true;
        }
        let at = self.equal_cur_measured_hes(g);
        let x = es.hes[at];
        let next = es.hes[(at + 1) % es.hes.len()];
        let Some(EqualLink::Derivative { origin, .. }) = self.d_nodes[x].equal else {
            panic!("compute_size (0x482e30): the d node of a hes node has no equal derivative handler");
        };
        if self.d_nodes[origin].data.flags & crate::model::dimension::flags::MEASURED_SIDE == 0 {
            self.d_nodes[next].data.flags &= !crate::model::dimension::flags::MEASURED_SIDE;
            self.d_nodes[x].data.flags |= crate::model::dimension::flags::MEASURED_SIDE;
        }
        let h = self.d_nodes[x].bonds[0];
        let g1 = self.bonds[h].g_node;
        let mut ok = self.geometry(g1).kind == GeometryKind::CIRCLE;
        let mut t = 0.0;
        if self.alias_is_parametric(g1) {
            assert!(
                self.parameter_node_of_bond(g1, h).is_none(),
                "DCM2_p_node::parameter_value of DCM2_equal_cur::compute_size (0x482e30) comes with task C.1fi"
            );
            let (_, t1, t2) = self.equal_derivative_help_parameters(origin);
            t = if g1 == self.d_ends(origin)[0] { t1 } else { t2 };
            ok = true;
        }
        let globals = self.bond_globals();
        let b = self.bond_geometry(g1);
        let side = self.d_nodes[x].data.parameters[0]
            .map_or(PN_DEFAULT, |e| crate::numeric::parametric_row::end_discon_side(e.mask));
        let v = if self.equal_cur_is_curvature(g) {
            curvature(&b, t, side, &globals)
        } else {
            radius_of_curvature(&b, t, side, &globals)
        };
        let state = self.globals.apply_state;
        let es = self.equal_size_mut(g);
        es.set_value_in(state, v);
        es.size = v;
        ok
    }

    /// `DCM2_equal_cur::initialise_variable()` (slot 259, 0x4830e0): slot 367 is `DCM2_equal_cur::compute_size`
    /// (0x4830c0), thus with a hes node, [`Self::equal_cur_compute_size`]. O(h) in the hes nodes.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::equal_cur_compute_size`].
    pub fn equal_cur_initialise_variable(&mut self, g: Id<GNode>) {
        let _ = self.equal_cur_compute_size(g);
    }

    /// `DCM2_equal_cur::canonical_modify_ng(ng, increments, k)` (slot 248, 0x4815c0) of the equal size `g`, with the
    /// increment `u` of the component 0 and the curvature scale C (+56) of the record. O(1).
    ///
    /// v = u/C + slot 377 (`DCM2_equal_scalar::size`: +552 without the byte +560). Then
    /// `DCM2_scalar_freedom::set_value(v, false)` of the scalar freedom in the present state, and +552 = v.
    ///
    /// # Panics
    ///
    /// For the byte +560 of the equal size (task C.1fi).
    pub fn equal_cur_canonical_modify(&mut self, g: Id<GNode>, u: f64, scale: f64) {
        let v = u / scale + self.equal_scalar_size(g);
        let state = self.globals.apply_state;
        let es = self.equal_size_mut(g);
        es.set_value_in(state, v);
        es.size = v;
    }

    /// The size of an equal curvature row: slot 377 of the equal size of the row, negated if the d node of the row is
    /// anti-aligned (`DCM2_equal_derivative_handler::anti_aligned`, 0x470620: the bit 0x10 of +120 of its data is
    /// clear). `write_residual` (0x71db70) and `solved` (0x6d14c0) call `DCM2_d_node::size` first, but without the
    /// byte +560 its result goes nowhere. O(1).
    ///
    /// # Panics
    ///
    /// For a row with no equal size, and for the byte +560 (task C.1fi).
    fn equal_curvature_row_size(&self, e: &EqualDerivativeRow) -> f64 {
        let size = e.size.expect("an equal curvature row has an equal size");
        assert!(
            !self.equal_size(size).scalar_size,
            "the size of an equal curvature row with the byte +560 of the equal size comes with task C.1fi"
        );
        let s = self.equal_scalar_size(size);
        if self.d_nodes[e.d].data.flags & crate::model::dimension::flags::MEASURED_SIDE == 0 {
            -s
        } else {
            s
        }
    }

    /// The parameter of g1 of the internal d node `d` that the static `get_current_radius` (0x6d1410) and
    /// `get_current_curvature` (0x6d12a0) read: 0.0 for a g1 whose `alias()` is not 3. Else, with `init`, `DCM2_dim_end::parameter_value` of the
    /// end of the bond +120 ([`Self::equal_derivative_end_parameter`]), and without it the value of the help parameter
    /// of the row of `d` (slot 103 of `d`, then the row +8 and its parameter +80). `own` is the row in construction,
    /// whose record already points to it. O(m) in the rows.
    ///
    /// # Panics
    ///
    /// Without `init`, for a d node with no equal derivative row in `s`.
    fn current_curvature_parameter(
        &self,
        s: &Subdiagram,
        d: Id<DNode>,
        init: bool,
        own: Option<&EqualDerivativeRow>,
    ) -> f64 {
        let g1 = self.d_ends(d)[0];
        if !self.alias_is_parametric(g1) {
            return 0.0;
        }
        if init {
            return self.equal_derivative_end_parameter(d, 0).0;
        }
        if let Some(e) = own.filter(|e| e.d == d) {
            return e.parameter.numeric.value;
        }
        s.rows
            .iter()
            .find_map(|r| r.equal_derivative.as_deref().filter(|e| e.d == d))
            .expect("get_current_curvature: the d node has an equal derivative row (slot 103, then +8)")
            .parameter
            .numeric
            .value
    }

    /// `get_current_curvature(d, init)` (or `get_current_radius(d, init)` for `radius`): the curvature (the radius of
    /// curvature) of g1 of `d` at the parameter of [`Self::current_curvature_parameter`], with `true` and the side of
    /// the end of the bond +120 (`DCM2_dim_end::pn_discon_side`). O(m) in the rows.
    fn current_curvature(
        &self,
        s: &Subdiagram,
        d: Id<DNode>,
        init: bool,
        own: Option<&EqualDerivativeRow>,
        radius: bool,
    ) -> f64 {
        let t = self.current_curvature_parameter(s, d, init, own);
        let g1 = self.d_ends(d)[0];
        let b = self.bond_geometry(g1);
        let side = self.equal_derivative_end_parameter_side(d, 0);
        let globals = self.bond_globals();
        if radius {
            radius_of_curvature(&b, t, side, &globals)
        } else {
            curvature(&b, t, side, &globals)
        }
    }

    /// The side of the end `i` of the data of `d`: `pn_discon_side` (0x389400), 2 for an end with no help parameter.
    /// O(1).
    fn equal_derivative_end_parameter_side(&self, d: Id<DNode>, i: usize) -> i32 {
        self.d_nodes[d].data.parameters[i]
            .map_or(PN_DEFAULT, |e| crate::numeric::parametric_row::end_discon_side(e.mask))
    }

    /// The v record of the internal d node `other` in `s` if it is required (`numeric_v(other)` of slot 103, then
    /// `DCM2_numeric_v::required(false)`). O(n) in the v records.
    fn required_record_of(s: &Subdiagram, other: Id<DNode>) -> bool {
        s.v.iter().find(|r| r.node == VNode::D(other)).is_some_and(required)
    }

    /// `DCM2_equal_curvature_row::set_scale_factor(init)` (0x6dc5b0) of the equal curvature row `e`: the curvature
    /// scale of the record of the equal size, and `is_curvature` of the equal derivative d node. The result is `true`
    /// if one of the two changes. O(m) in the rows.
    ///
    /// The other internal d node is `DCM2_equal_derivative_handler::other` (0x471150), and it counts if its v record
    /// in `s` is required. With L the value of `current_curvature` (the radius or the curvature), `init` goes
    /// only to the measure of the other d node:
    ///
    /// 1. In the diagnostic mode (+177) with a circle (the types 2 and 12) at one of the two ends of the d node of the
    ///    row: `set_is_curvature(true)` if `is_curvature` is clear (the result becomes `true`).
    /// 2. Else, with m = `minsd(|R2|, |R1|)` (R1 the radius of the d node, R2 the radius of the other d node or R1)
    ///    and l = 0.01·S (S the size +240 of the subdiagram): if m > l (`ja`) and `is_curvature` is clear,
    ///    `set_is_curvature(true)` and the result `true`. Else, if l ≥ m (`jb` not taken) and `is_curvature` is set,
    ///    `set_is_curvature(false)` and the result `true`.
    /// 3. With `is_curvature`: s is the size of the equal size (slot 377), κ1 and κ2 the curvatures of the two d nodes
    ///    (κ2 = κ1 with no other d node), and c = `minsd((S·S)·0.01, 0.05·S / M)` with M = `maxsd` of |s|, |κ1|, |κ2|,
    ///    |κ1 − s|, |κ2 − s|, and E (manager globals +104), in this sequence. The diagnostic mode multiplies c by 20.
    ///    If c/C (C the curvature scale) is less than 1/1.1 (`ja`) or more than 1.1, C becomes c and the result
    ///    `true`.
    /// 4. Without `is_curvature`: if |1 − C| > E (`comisd` with `jbe`), C becomes 1.0 and the result `true`.
    ///
    /// # Panics
    ///
    /// For an equal size with no record in `s`, for the byte +560 (task C.1fi), and for the panics of the measures.
    pub fn equal_curvature_set_scale_factor(&mut self, s: &mut Subdiagram, e: &EqualDerivativeRow, init: bool) -> bool {
        let d = e.d;
        let Some(EqualLink::Derivative { origin, .. }) = self.d_nodes[d].equal else {
            panic!("set_scale_factor (0x6dc5b0) of a d node with no equal derivative handler");
        };
        let other = self.equal_derivative_other(d);
        let with_other = Self::required_record_of(s, other);
        let epsilon = self.globals.resolutions.relative;
        let size = s.size.expect("estimate_size runs before the rows").size;
        let circle = self
            .d_ends(d)
            .iter()
            .any(|&g| matches!(self.geometry(g).kind.0, 2 | 12));
        let mut changed;
        if s.diagnostic && circle {
            changed = false;
            if !self.equal_derivative_is_curvature(origin) {
                self.set_equal_derivative_is_curvature(origin, true);
                changed = true;
            }
        } else {
            let r1 = self.current_curvature(s, d, false, Some(e), true);
            let r2 = if with_other {
                self.current_curvature(s, other, init, Some(e), true)
            } else {
                r1
            };
            let m = minsd(r2.abs(), r1.abs());
            let limit = SIZE_FACTOR * size;
            changed = false;
            if m > limit && !self.equal_derivative_is_curvature(origin) {
                self.set_equal_derivative_is_curvature(origin, true);
                changed = true;
            } else if !crate::branch::jb(limit, m) && self.equal_derivative_is_curvature(origin) {
                self.set_equal_derivative_is_curvature(origin, false);
                changed = true;
            }
        }
        let es_node = e.size.expect("an equal curvature row has an equal size");
        let record = s
            .record_of(es_node)
            .expect("the equal size of an equal curvature row has a record (+296)");
        let old = s.record(record).curvature_scale;
        if self.equal_derivative_is_curvature(origin) {
            let value = self.equal_scalar_size(es_node);
            let k1 = self.current_curvature(s, d, false, Some(e), false);
            let k2 = if with_other {
                self.current_curvature(s, other, init, Some(e), false)
            } else {
                k1
            };
            let mut largest = maxsd(value.abs(), k1.abs());
            largest = maxsd(largest, k2.abs());
            largest = maxsd(largest, (k1 - value).abs());
            largest = maxsd(largest, (k2 - value).abs());
            largest = maxsd(largest, epsilon);
            let mut scale = minsd((size * size) * SIZE_FACTOR, (SCALE_FACTOR * size) / largest);
            if s.diagnostic {
                scale *= DIAGNOSTIC_FACTOR;
            }
            let ratio = scale / old;
            // The two compares are `comisd` with `ja` and `jbe` (0x6dc8a8, 0x6dc8ae): a NaN ratio keeps the scale,
            // which `RangeInclusive::contains` does not give.
            #[allow(clippy::manual_range_contains)]
            if RATIO_LOW > ratio || ratio > RATIO_HIGH {
                s.record_mut(record).curvature_scale = scale;
                return true;
            }
            changed
        } else {
            if (1.0 - old).abs() > epsilon {
                s.record_mut(record).curvature_scale = 1.0;
                return true;
            }
            changed
        }
    }

    /// `set_is_curvature(b)` (0x45f2a0) of the equal derivative d node `d`: the byte +312 of the status slot of the
    /// apply state. O(1).
    fn set_equal_derivative_is_curvature(&mut self, d: Id<DNode>, value: bool) {
        let slot = crate::system::edit::status_slot(self.globals.apply_state.0);
        if let Some(fields) = self.d_nodes[d].equal_derivative.as_mut() {
            fields.is_curvature[slot] = value;
        }
    }

    /// The measure of g1 of an equal curvature row: the curvature (with `is_curvature` of the equal derivative d node)
    /// or the radius of curvature of g1 at the parameter of the row (0.0 for a g1 whose `alias()` is not 3), with
    /// `true` and the side of slot 10 of the data of the d node. O(p²) in the degree of a spline.
    fn equal_curvature_row_measure(&self, e: &EqualDerivativeRow, is_curvature: bool) -> f64 {
        let g1 = self.d_ends(e.d)[0];
        let t = if self.alias_is_parametric(g1) {
            e.parameter.numeric.value
        } else {
            0.0
        };
        let b = self.bond_geometry(g1);
        let side = self.equal_derivative_end_parameter_side(e.d, 0);
        let globals = self.bond_globals();
        if is_curvature {
            curvature(&b, t, side, &globals)
        } else {
            radius_of_curvature(&b, t, side, &globals)
        }
    }

    /// The equal derivative d node (slot 81) of the internal d node of the row `e`. O(1).
    fn equal_curvature_origin(&self, e: &EqualDerivativeRow) -> Id<DNode> {
        let Some(EqualLink::Derivative { origin, .. }) = self.d_nodes[e.d].equal else {
            panic!("an equal curvature row of a d node with no equal derivative handler");
        };
        origin
    }

    /// The curvature scale C (+56) of the record of the equal size of the row `e`. O(n) in the records.
    fn equal_curvature_record_scale(s: &Subdiagram, e: &EqualDerivativeRow) -> f64 {
        let size = e.size.expect("an equal curvature row has an equal size");
        Self::numeric_record(s, size)
            .expect("the equal size of an equal curvature row has a record (+296)")
            .curvature_scale
    }

    /// `DCM2_equal_curvature_row::write_residual(r)` (slot 304, 0x71db70). O(n) in the records.
    ///
    /// With s the size of the row (`equal_curvature_row_size`) and m the measure of g1
    /// (`equal_curvature_row_measure`), the residual of the first row number is (m − s)·C, with C the curvature
    /// scale of the record of the equal size.
    ///
    /// # Panics
    ///
    /// If the row has no active row number, and for the panics of the measures.
    pub fn equal_curvature_write_residual(&self, s: &Subdiagram, row: &MatrixRow, r: &mut [f64]) {
        let e = row.equal_derivative.as_deref().expect("an equal derivative row");
        let size = self.equal_curvature_row_size(e);
        let is_curvature = self.equal_derivative_is_curvature(self.equal_curvature_origin(e));
        let m = self.equal_curvature_row_measure(e, is_curvature);
        let number = usize::try_from(row.numbers[0]).expect("the equal curvature row has an active row number");
        r[number] = (m - size) * Self::equal_curvature_record_scale(s, e);
    }

    /// `DCM2_equal_curvature_row::solved(r, tol1, tol2)` (slot 384, 0x6d14c0). O(m) in the rows.
    ///
    /// The value is v = r/C of the first row number, with C the curvature scale of the record of the equal size. With
    /// `is_curvature`, κ is the curvature of g1 at the parameter of the row and s the size of the row:
    ///
    /// - If |s| ≤ 1 or |κ| ≤ 1 (`comisd` with `jbe`): with m = `minsd(L/A, Lg/E)`, the tolerance τ = tol1/(m·m). If
    ///   |κ| > A/L, τ = `maxsd(tol1/(1/κ·(1/κ)), τ)`. For g1 whose `alias()` is 3, a successful curvature derivative
    ///   k′ gives τ = `maxsd(|tol1·k′|, τ)`. Then, if the v record of the other d node is required: its g1, the
    ///   parameter of its row (0.0 for a g1 whose `alias()` is not 3), and R its radius of curvature: if L/A > |R|,
    ///   τ = `maxsd(tol1/(R·R), τ)`, and for its g1 whose `alias()` is 3, its curvature derivative gives τ as above.
    ///   tol1 becomes τ.
    /// - Else v becomes 1/κ − 1/s.
    ///
    /// The result is tol1 > |v| (`comisd` with `seta`).
    ///
    /// # Panics
    ///
    /// If the row has no active row number, and for the panics of the measures.
    #[must_use]
    pub fn equal_curvature_row_solved(&self, s: &Subdiagram, row: &MatrixRow, r: &[f64], tol1: f64) -> bool {
        let e = row.equal_derivative.as_deref().expect("an equal derivative row");
        let number = usize::try_from(row.numbers[0]).expect("the equal curvature row has an active row number");
        let mut v = r[number] / Self::equal_curvature_record_scale(s, e);
        let mut tolerance = tol1;
        if self.equal_derivative_is_curvature(self.equal_curvature_origin(e)) {
            let size = self.equal_curvature_row_size(e);
            let k = self.equal_curvature_row_measure(e, true);
            if jbe(size.abs(), 1.0) || jbe(k.abs(), 1.0) {
                let globals = self.bond_globals();
                let ratio = globals.linear / globals.angular;
                let m = minsd(ratio, globals.accuracy / globals.epsilon);
                let mut t = tol1 / (m * m);
                if k.abs() > 1.0 / ratio {
                    let inverse = 1.0 / k * (1.0 / k);
                    t = maxsd(tol1 / inverse, t);
                }
                let derivative = |d: Id<DNode>, p: f64, t: &mut f64| {
                    let g = self.d_ends(d)[0];
                    if self.alias_is_parametric(g) {
                        let b = self.bond_geometry(g);
                        let side = self.equal_derivative_end_parameter_side(d, 0);
                        let (ok, k) = curvature_derivative(&b, p, side, &globals);
                        if ok {
                            *t = maxsd((tol1 * k).abs(), *t);
                        }
                    }
                };
                let p = if self.alias_is_parametric(self.d_ends(e.d)[0]) {
                    e.parameter.numeric.value
                } else {
                    0.0
                };
                derivative(e.d, p, &mut t);
                let other = self.equal_derivative_other(e.d);
                if Self::required_record_of(s, other) {
                    let g2 = self.d_ends(other)[0];
                    let p2 = self.current_curvature_parameter(s, other, false, None);
                    let side = self.equal_derivative_end_parameter_side(other, 0);
                    let radius = radius_of_curvature(&self.bond_geometry(g2), p2, side, &globals);
                    if ratio > radius.abs() {
                        t = maxsd(tol1 / (radius * radius), t);
                    }
                    derivative(other, p2, &mut t);
                }
                tolerance = t;
            } else {
                v = 1.0 / k - 1.0 / size;
            }
        }
        tolerance > v.abs()
    }

    /// `DCM2_equal_curvature_row::write_derivative(J, limits)` (slot 280, 0x710b00). O(n) in the records.
    ///
    /// C is the curvature scale of the record of the equal size, and `is_curvature` of the equal derivative d node.
    ///
    /// 1. The numeric geometry of g1 gets `zero_derivatives(L, A)`. A circle (the type 2) gets −C/(r·r) for the
    ///    component 2 with `is_curvature` (0 for r ≤ 0), else C, with r the radius of slot 54 (`true`). An ellipse (the
    ///    type 3) gets the components 3 and 4 of [`ellipse_curvature_components`] with the radii (slots 57 and 58 with
    ///    `true`) and the parameter of the row. A spline gets nothing out of a numerical scalable set.
    /// 2. `write_derivative_terms` of g1 for the first row number.
    /// 3. A help parameter with the byte +72 that is not fixed (+52 is not 1) and not locked: P′, P″ (slot 61 with t
    ///    and the side of slot 10 of the data) and P‴ (`estimate_3rd_derivative`, without "use best code"), l = |P′|
    ///    and m = (l·l)·l. With `is_curvature`: if l > Lg, +24 = (m·(P′ × P‴) − ((l·3.0)·(P′ × P″))·(P′ · P″))·C/(m·m).
    ///    With f = l if Lg ≤ l (`jbe`), else 1.0: +32 = f·0.5/|P″|·S_p if |P″| > E, else 0.5·range·S_p. Without
    ///    `is_curvature`: with c = P′ × P″, if c > Lg·Lg, +24 = ((((c·3.0)·l)·(P′ · P″)) − (P′ × P‴)·m)·C/(c·c), and +32
    ///    = 0.5·range·S_p. The column of the help parameter gets +24/S_p + J, and its step limit becomes +32 if it is
    ///    more. A locked help parameter adds 1.0 to its column.
    /// 4. The equal size (+88), if it has a record: `zero_derivatives(L, A)`, 1.0 for the component 0 if the d node is
    ///    anti-aligned, else −1.0, and the column of the component 0 of its record gets that value + J. The step limit
    ///    of that column becomes L/A if it is more.
    ///
    /// # Panics
    ///
    /// If the row has no active row number, if g1 has no record, for a record in a numerical set (the types 7 to 10,
    /// task N.3), for a spline in a numerical scalable set and for "use best code" or a side that is not 2 of the help
    /// parameter (task C.1fi), for an equal size whose component 0 has no column, and for the panics of the
    /// evaluators.
    pub fn equal_curvature_write_derivative(
        &self,
        s: &Subdiagram,
        row: &MatrixRow,
        j: &mut Matrix,
        limits: &mut [f64],
    ) {
        let e = row.equal_derivative.as_deref().expect("an equal derivative row");
        let number = usize::try_from(row.numbers[0]).expect("the equal curvature row has an active row number");
        let res = self.globals.resolutions;
        let g1 = self.d_ends(e.d)[0];
        let r1 =
            Self::numeric_record(s, g1).expect("the first end of an equal curvature row has a record (numeric_geom)");
        let ng = self.numeric_geometry(r1);
        let scale = Self::equal_curvature_record_scale(s, e);
        let is_curvature = self.equal_derivative_is_curvature(self.equal_curvature_origin(e));
        let mut d = zero_derivatives(&ng, res.linear, res.angular);
        let globals = self.bond_globals();
        let b = self.bond_geometry(g1);
        let side = self.equal_derivative_end_parameter_side(e.d, 0);
        let t = e.parameter.numeric.value;
        match self.geometry(g1).kind {
            GeometryKind::CIRCLE => {
                let r = b.radius(&globals.view);
                d.values[2] = if is_curvature {
                    if r > 0.0 { -scale / (r * r) } else { 0.0 }
                } else {
                    scale
                };
            }
            GeometryKind::ELLIPSE => {
                let a = b.ellipse_major_radius(&globals.view, true);
                let minor = b.ellipse_minor_radius(&globals.view, true);
                if let Some((d3, d4)) = ellipse_curvature_components(a, minor, t, scale, is_curvature) {
                    (d.values[3], d.values[4]) = (d3, d4);
                }
            }
            // `DCM2_matrix_row::in_numerical_scalable_set` (0x6dbc80): the record of `use_numericg` has the type 7 thru
            // 9.
            GeometryKind::SPLINE => assert!(
                !(7..=9).contains(&self.geometry(s.record(self.use_numericg(s, g1)).node).kind.0),
                "the spline of DCM2_equal_curvature_row::write_derivative (0x710b00) in a numerical scalable set comes \
                 with task C.1fi"
            ),
            _ => {}
        }
        assert!(
            !(7..=10).contains(&self.geometry(r1.node).kind.0),
            "convert_to_set_derivatives of DCM2_equal_curvature_row::write_derivative (0x710b00) comes with task N.3"
        );
        self.write_derivative_terms(s, r1, number, &d, j, limits);
        let p = &e.parameter;
        if p.alias {
            let column = || usize::try_from(p.numeric.column).expect("a free help parameter has a column");
            if p.numeric.fixed != PARAMETER_FIXED && !p.numeric.locked {
                assert!(
                    !globals.best_code && side == PN_DEFAULT,
                    "the third derivative of DCM2_equal_curvature_row::write_derivative (0x710b00) with \"use best \
                     code\" or a side that is not 2 comes with task C.1fi"
                );
                let (first, second) = derivatives(&b, &globals.view, t, side, globals.accuracy);
                let third = estimate_third_derivative(&b, t, &globals);
                let l = first.length();
                let m = l * l * l;
                let parameter_scale = r1.parameter_scale;
                let range = || 0.5 * parameter_range(ng.kind(), || b.spline_limits()) * parameter_scale;
                let mut derivative = 0.0;
                let limit = if is_curvature {
                    if l > globals.accuracy {
                        let a = first.cross(third) * m;
                        let b = l * 3.0 * first.cross(second);
                        derivative = (a - b * first.dot(second)) * scale / (m * m);
                    }
                    let f = if jbe(globals.accuracy, l) { l } else { 1.0 };
                    let second_length = second.length();
                    if second_length > res.relative {
                        f * 0.5 / second_length * parameter_scale
                    } else {
                        range()
                    }
                } else {
                    let c = first.cross(second);
                    if c > globals.accuracy * globals.accuracy {
                        let a = c * 3.0 * l * first.dot(second);
                        derivative = (a - first.cross(third) * m) * scale / (c * c);
                    }
                    range()
                };
                let c = column();
                *j.get_mut(number, c).expect("the row and the column are in J") += derivative / parameter_scale;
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
        let anti_aligned = self.d_nodes[e.d].data.flags & crate::model::dimension::flags::MEASURED_SIDE == 0;
        let record = s.record(self.use_numericg(s, size));
        let c = usize::try_from(record.columns[0])
            .expect("the component 0 of the equal size of an equal curvature row has a column");
        *j.get_mut(number, c).expect("the row and the column are in J") += if anti_aligned { 1.0 } else { -1.0 };
        let limit = res.linear / res.angular;
        if limits[c] > limit {
            limits[c] = limit;
        }
    }

    /// `post_iteration_check(δ, flag)` (slot 328) and `recalculate_scales` (slot 680) of the equal derivative row
    /// `index`: `set_scale_factor(false)` of a `DCM2_equal_curvature_row` (0x6dc9e0, 0x6e35a0,
    /// [`Self::equal_curvature_set_scale_factor`]) and of a `DCM2_equal_curvature_derivative_row` (0x6dcbb0, 0x6e35b0,
    /// [`Self::equal_curvature_derivative_set_scale_factor`]). The slots of a `DCM2_equal_direction_row` are the base
    /// functions, which give `false`. The result is `true` if a scale or `is_curvature` changes. O(m) in the rows.
    pub fn equal_curvature_rows_recalculate_scales(&mut self, s: &mut Subdiagram, index: usize) -> bool {
        let Some(e) = s.rows[index].equal_derivative.as_deref().cloned() else {
            return false;
        };
        match e.row_type {
            EQUAL_CURVATURE_ROW_TYPE => self.equal_curvature_set_scale_factor(s, &e, false),
            EQUAL_CURVATURE_DERIVATIVE_ROW_TYPE => self.equal_curvature_derivative_set_scale_factor(s, &e, false),
            _ => false,
        }
    }

    /// `DCM2_equal_cur_d::compute_size()` (slot 367, 0x480aa0 and 0x480870): the size of the equal size `g` from one
    /// of its internal d nodes. The result is `true` with no hes node. O(h) in the hes nodes, and the solve of slot
    /// 192.
    ///
    /// The steps 1 and 2 of [`Self::equal_cur_compute_size`] (the hes node x, the alignment of the hes nodes, and t
    /// from slot 192 for an end whose `alias()` is 3), then `DCM2_geometry::curvature_derivative(&k′, t, true, side)`
    /// ([`curvature_derivative`]) of g1 with the side of slot 10 of the data of the internal d node. The value is k′,
    /// and the result is the success of the curvature derivative. `DCM2_scalar_freedom::set_value(k′, false)` and
    /// +552 = k′.
    ///
    /// # Panics
    ///
    /// For the byte +560 (task C.1fi), for a p node at the end (`DCM2_p_node::parameter_value`, task C.1fi), and for
    /// the panics of [`Self::equal_derivative_help_parameters`] and of the measure.
    pub fn equal_cur_d_compute_size(&mut self, g: Id<GNode>) -> bool {
        let es = self.equal_size(g);
        assert!(
            es.kind == EqualSizeKind::CurD,
            "DCM2_equal_cur_d::compute_size (0x480aa0) of an equal size that is not a DCM2_equal_cur_d"
        );
        assert!(
            !es.scalar_size,
            "DCM2_equal_cur_d::compute_size (0x480870) with the byte +560 of the equal size comes with task C.1fi"
        );
        if es.hes.is_empty() {
            return true;
        }
        let at = self.equal_cur_measured_hes(g);
        let x = es.hes[at];
        let next = es.hes[(at + 1) % es.hes.len()];
        let Some(EqualLink::Derivative { origin, .. }) = self.d_nodes[x].equal else {
            panic!("compute_size (0x480870): the d node of a hes node has no equal derivative handler");
        };
        if self.d_nodes[origin].data.flags & crate::model::dimension::flags::MEASURED_SIDE == 0 {
            self.d_nodes[next].data.flags &= !crate::model::dimension::flags::MEASURED_SIDE;
            self.d_nodes[x].data.flags |= crate::model::dimension::flags::MEASURED_SIDE;
        }
        let h = self.d_nodes[x].bonds[0];
        let g1 = self.bonds[h].g_node;
        let mut t = 0.0;
        if self.alias_is_parametric(g1) {
            assert!(
                self.parameter_node_of_bond(g1, h).is_none(),
                "DCM2_p_node::parameter_value of DCM2_equal_cur_d::compute_size (0x480870) comes with task C.1fi"
            );
            let (_, t1, t2) = self.equal_derivative_help_parameters(origin);
            t = if g1 == self.d_ends(origin)[0] { t1 } else { t2 };
        }
        let globals = self.bond_globals();
        let b = self.bond_geometry(g1);
        let side = self.equal_derivative_end_parameter_side(x, 0);
        let (ok, v) = curvature_derivative(&b, t, side, &globals);
        let state = self.globals.apply_state;
        let es = self.equal_size_mut(g);
        es.set_value_in(state, v);
        es.size = v;
        ok
    }

    /// `DCM2_equal_cur_d::initialise_variable()` (slot 259, 0x481470): with a hes node,
    /// [`Self::equal_cur_d_compute_size`]. O(h) in the hes nodes.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::equal_cur_d_compute_size`].
    pub fn equal_cur_d_initialise_variable(&mut self, g: Id<GNode>) {
        let _ = self.equal_cur_d_compute_size(g);
    }

    /// `DCM2_equal_cur_d::canonical_modify_ng(ng, increments, k)` (slot 248, 0x481700) of the equal size `g`, with
    /// the increment `u` of the component 0 and the curvature derivative scale C′ (+64) of the record. O(1).
    ///
    /// v = u/C′ + slot 377 (+552 without the byte +560), then `DCM2_scalar_freedom::set_value(v, false)` and +552 = v.
    ///
    /// # Panics
    ///
    /// For the byte +560 of the equal size (task C.1fi).
    pub fn equal_cur_d_canonical_modify(&mut self, g: Id<GNode>, u: f64, scale: f64) {
        self.equal_cur_canonical_modify(g, u, scale);
    }

    /// `get_current_curvature_derivative(d, init)` (0x6d1350): k′ of g1 of `d` at the parameter of
    /// `current_curvature_parameter`, with `true` and the side of the end of the bond +120. O(m) in the rows.
    fn current_curvature_derivative(
        &self,
        s: &Subdiagram,
        d: Id<DNode>,
        init: bool,
        own: Option<&EqualDerivativeRow>,
    ) -> f64 {
        let t = self.current_curvature_parameter(s, d, init, own);
        let g1 = self.d_ends(d)[0];
        let side = self.equal_derivative_end_parameter_side(d, 0);
        curvature_derivative(&self.bond_geometry(g1), t, side, &self.bond_globals()).1
    }

    /// `DCM2_equal_curvature_derivative_row::set_scale_factor(init)` (0x6dc9f0) of the row `e`: the curvature
    /// derivative scale C′ (+64) of the record of the equal size. The result is `true` if C′ changes. O(m) in the rows.
    ///
    /// The other internal d node counts if its v record in `s` has the representative status 3
    /// (`DCM2_numeric_v::representative_nv_status`, the largest status of its rows). With S the size +240 of the
    /// subdiagram, s the size of the equal size (slot 377), k′₁ of the d node and k′₂ of the other d node (or k′₁),
    /// each from `current_curvature_derivative` (with `init` only for the other d node): c = `minsd(S·0.05, (S·0.05) /
    /// M)` with M = `maxsd` of |s|, |k′₁|, |k′₂|, |k′₁ − s|, |k′₂ − s|, and E, in this sequence. The diagnostic mode does
    /// not change c. If c/C′ is less than 1/1.1 (`ja`) or more than 1.1, C′ becomes c and the result is `true`.
    ///
    /// # Panics
    ///
    /// For an equal size with no record in `s`, and for the panics of the measures.
    pub fn equal_curvature_derivative_set_scale_factor(
        &mut self,
        s: &mut Subdiagram,
        e: &EqualDerivativeRow,
        init: bool,
    ) -> bool {
        let d = e.d;
        let other = self.equal_derivative_other(d);
        let with_other =
            s.v.iter()
                .find(|r| r.node == VNode::D(other))
                .is_some_and(|r| r.statuses.iter().copied().max() == Some(3));
        let epsilon = self.globals.resolutions.relative;
        let size = s.size.expect("estimate_size runs before the rows").size;
        let es_node = e.size.expect("an equal curvature derivative row has an equal size");
        let value = self.equal_scalar_size(es_node);
        let k1 = self.current_curvature_derivative(s, d, false, Some(e));
        let k2 = if with_other {
            self.current_curvature_derivative(s, other, init, Some(e))
        } else {
            k1
        };
        let record = s
            .record_of(es_node)
            .expect("the equal size of an equal curvature derivative row has a record (+296)");
        let old = s.record(record).curvature_derivative_scale;
        let mut largest = maxsd(value.abs(), k1.abs());
        largest = maxsd(largest, k2.abs());
        largest = maxsd(largest, (k1 - value).abs());
        largest = maxsd(largest, (k2 - value).abs());
        largest = maxsd(largest, epsilon);
        let scale = minsd(size * SCALE_FACTOR, (size * SCALE_FACTOR) / largest);
        let ratio = scale / old;
        // The two compares keep the scale for a NaN ratio, as in `equal_curvature_set_scale_factor`.
        #[allow(clippy::manual_range_contains)]
        if RATIO_LOW > ratio || ratio > RATIO_HIGH {
            s.record_mut(record).curvature_derivative_scale = scale;
            return true;
        }
        false
    }

    /// The curvature derivative scale C′ (+64) of the record of the equal size of the row `e`. O(n) in the records.
    fn equal_curvature_derivative_record_scale(s: &Subdiagram, e: &EqualDerivativeRow) -> f64 {
        let size = e.size.expect("an equal curvature derivative row has an equal size");
        Self::numeric_record(s, size)
            .expect("the equal size of an equal curvature derivative row has a record (+296)")
            .curvature_derivative_scale
    }

    /// `DCM2_equal_curvature_derivative_row::write_residual(r)` (slot 304, 0x71dd20). O(n) in the records.
    ///
    /// With s the size of the row (slot 377, negated for an anti-aligned d node) and k′ the curvature derivative of
    /// g1 at the parameter of the row (0.0 for a g1 whose `alias()` is not 3): the residual of the first row number is
    /// (k′ − s)·C′ for a successful [`curvature_derivative`], else the size +240 of the subdiagram.
    ///
    /// # Panics
    ///
    /// If the row has no active row number, and for the panics of the measure.
    pub fn equal_curvature_derivative_write_residual(&self, s: &Subdiagram, row: &MatrixRow, r: &mut [f64]) {
        let e = row.equal_derivative.as_deref().expect("an equal derivative row");
        let size = self.equal_curvature_row_size(e);
        let g1 = self.d_ends(e.d)[0];
        let t = if self.alias_is_parametric(g1) {
            e.parameter.numeric.value
        } else {
            0.0
        };
        let side = self.equal_derivative_end_parameter_side(e.d, 0);
        let (ok, k) = curvature_derivative(&self.bond_geometry(g1), t, side, &self.bond_globals());
        let number = usize::try_from(row.numbers[0]).expect("the equal curvature row has an active row number");
        r[number] = if ok {
            (k - size) * Self::equal_curvature_derivative_record_scale(s, e)
        } else {
            s.size.expect("estimate_size runs before the residuals").size
        };
    }

    /// `DCM2_equal_curvature_derivative_row::solved(r, tol1, tol2)` (slot 384, 0x6d1960). O(1).
    ///
    /// With m = Lg/E, τ = tol1/(m·(m·m)). For g1 whose `alias()` is 3: h is its parametric accuracy (slot 187), l = |P′|
    /// at the parameter of the row, and k″ of [`curvature_derivatives`] (its success is not read). τ = `maxsd(|h·k″|,
    /// τ)`, and if l > tol1, τ = `maxsd(|k″/l·tol1|, τ)`. The result is τ > |r/C′| of the first row number
    /// (`setnbe`).
    ///
    /// # Panics
    ///
    /// If the row has no active row number, and for the panics of the measures.
    #[must_use]
    pub fn equal_curvature_derivative_row_solved(&self, s: &Subdiagram, row: &MatrixRow, r: &[f64], tol1: f64) -> bool {
        let e = row.equal_derivative.as_deref().expect("an equal derivative row");
        let globals = self.bond_globals();
        let m = globals.accuracy / globals.epsilon;
        let mut tolerance = tol1 / (m * (m * m));
        let g1 = self.d_ends(e.d)[0];
        if self.alias_is_parametric(g1) {
            let b = self.bond_geometry(g1);
            let h = match b.kind {
                GeometryKind::SPLINE => b.spline_limits(),
                _ => crate::model::help_parameter::ParametricLimits::ELLIPSE,
            }
            .accuracy(globals.epsilon);
            let t = e.parameter.numeric.value;
            let side = self.equal_derivative_end_parameter_side(e.d, 0);
            let l = derivatives(&b, &globals.view, t, side, globals.accuracy).0.length();
            let (_, _, k2) = curvature_derivatives(&b, t, side, &globals, true);
            tolerance = maxsd((h * k2).abs(), tolerance);
            if l > tol1 {
                tolerance = maxsd((k2 / l * tol1).abs(), tolerance);
            }
        }
        let number = usize::try_from(row.numbers[0]).expect("the equal curvature row has an active row number");
        tolerance > (r[number] / Self::equal_curvature_derivative_record_scale(s, e)).abs()
    }

    /// `DCM2_equal_curvature_derivative_row::write_derivative(J, limits)` (slot 280, 0x711300). O(n) in the records.
    ///
    /// 1. The numeric geometry of g1 gets `zero_derivatives(L, A)`. An ellipse with the two radii more than Lg gets the
    ///    components 3 and 4 of [`ellipse_curvature_derivative_components`] with the parameter of the row and C′.
    /// 2. `write_derivative_terms` of g1 for the first row number.
    /// 3. A help parameter with the byte +72 that is not fixed and not locked: with a successful k″ of
    ///    [`curvature_derivatives`] at its value, +24 = C′·k″ and +32 = 0.5·range·S_p. The column of the help parameter
    ///    gets +24/S_p + J, and its step limit becomes +32 if it is more. A locked help parameter adds 1.0.
    /// 4. The equal size: 1.0 for an anti-aligned d node, else −1.0, in the column of its component 0, whose step limit
    ///    becomes L/A if it is more.
    ///
    /// # Panics
    ///
    /// As [`Self::equal_curvature_write_derivative`], and for a failed k″ of the help parameter (task C.1fi).
    pub fn equal_curvature_derivative_write_derivative(
        &self,
        s: &Subdiagram,
        row: &MatrixRow,
        j: &mut Matrix,
        limits: &mut [f64],
    ) {
        let e = row.equal_derivative.as_deref().expect("an equal derivative row");
        let number = usize::try_from(row.numbers[0]).expect("the equal curvature row has an active row number");
        let res = self.globals.resolutions;
        let g1 = self.d_ends(e.d)[0];
        let r1 = Self::numeric_record(s, g1)
            .expect("the first end of an equal curvature derivative row has a record (numeric_geom)");
        let ng = self.numeric_geometry(r1);
        let scale = Self::equal_curvature_derivative_record_scale(s, e);
        let mut d = zero_derivatives(&ng, res.linear, res.angular);
        let globals = self.bond_globals();
        let b = self.bond_geometry(g1);
        let side = self.equal_derivative_end_parameter_side(e.d, 0);
        let t = e.parameter.numeric.value;
        match self.geometry(g1).kind {
            GeometryKind::ELLIPSE => {
                let a = b.ellipse_major_radius(&globals.view, true);
                let minor = b.ellipse_minor_radius(&globals.view, true);
                if a > globals.accuracy && minor > globals.accuracy {
                    let (d3, d4) = ellipse_curvature_derivative_components(a, minor, t, scale);
                    (d.values[3], d.values[4]) = (d3, d4);
                }
            }
            GeometryKind::SPLINE => assert!(
                !(7..=9).contains(&self.geometry(s.record(self.use_numericg(s, g1)).node).kind.0),
                "the spline of DCM2_equal_curvature_derivative_row::write_derivative (0x711300) in a numerical \
                 scalable set comes with task C.1fi"
            ),
            _ => {}
        }
        assert!(
            !(7..=10).contains(&self.geometry(r1.node).kind.0),
            "convert_to_set_derivatives of DCM2_equal_curvature_derivative_row::write_derivative (0x711300) comes with \
             task N.3"
        );
        self.write_derivative_terms(s, r1, number, &d, j, limits);
        let p = &e.parameter;
        if p.alias {
            let column = || usize::try_from(p.numeric.column).expect("a free help parameter has a column");
            if p.numeric.fixed != PARAMETER_FIXED && !p.numeric.locked {
                let (ok, _, k2) = curvature_derivatives(&b, t, side, &globals, true);
                assert!(
                    ok,
                    "a failed curvature derivative of DCM2_equal_curvature_derivative_row::write_derivative (0x711300) \
                     comes with task C.1fi"
                );
                let derivative = scale * k2;
                let limit = parameter_range(ng.kind(), || b.spline_limits()) * 0.5 * r1.parameter_scale;
                let c = column();
                *j.get_mut(number, c).expect("the row and the column are in J") += derivative / r1.parameter_scale;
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
        let anti_aligned = self.d_nodes[e.d].data.flags & crate::model::dimension::flags::MEASURED_SIDE == 0;
        let record = s.record(self.use_numericg(s, size));
        let c = usize::try_from(record.columns[0])
            .expect("the component 0 of the equal size of an equal curvature derivative row has a column");
        *j.get_mut(number, c).expect("the row and the column are in J") += if anti_aligned { 1.0 } else { -1.0 };
        let limit = res.linear / res.angular;
        if limits[c] > limit {
            limits[c] = limit;
        }
    }
}

/// `DCM2_ellipse_curvature_derivative_components(&a, &b, &t, &C′, &E, &d3, &d4)`: the derivatives of the curvature
/// derivative of an ellipse at t by its two radii a and b, times C′. E is not read. O(1).
///
/// With (s, c) = `sincos(t)`, σ = sin(t + t), w = (c·c)·(b·b) + (s·s)·(a·a), q = w·(w·w), p = (w·w)·(w·w), and δ = b·b −
/// a·a: d3 = ((b·b − (a·a)·3.0)/q − (((a·a)·6.0)·δ)·(s·s)/p)·((b·1.5)·σ)·C′ and d4 = ((3.0·(b·b) − a·a)/q −
/// (((b·b)·6.0)·δ)·(c·c)/p)·((a·1.5)·σ)·C′.
#[must_use]
pub fn ellipse_curvature_derivative_components(a: f64, b: f64, t: f64, scale: f64) -> (f64, f64) {
    let (s, c) = d3u::maths::sincos(t);
    let (s2, c2) = (s * s, c * c);
    let sigma = d3u::maths::sin(t + t);
    let delta = b * b - a * a;
    let w = c2 * (b * b) + s2 * (a * a);
    let w2 = w * w;
    let q = w * (w * w);
    let p = w2 * w2;
    let d3 = ((b * b - a * a * 3.0) / q - a * a * 6.0 * delta * s2 / p) * (b * 1.5 * sigma) * scale;
    let d4 = ((3.0 * (b * b) - a * a) / q - b * b * 6.0 * delta * c2 / p) * (a * 1.5 * sigma) * scale;
    (d3, d4)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_ellipse_curvature_components_agree_with_a_difference_of_the_curvature() {
        let (a, b, t): (f64, f64, f64) = (3.0, 1.5, 0.7);
        let k = |a: f64, b: f64| {
            let (s, c) = d3u::maths::sincos(t);
            let w = c * c * b * b + s * s * a * a;
            a * b / (w * d3u::maths::sqrt(w))
        };
        let h = 1.0e-6;
        let (d3, d4) = ellipse_curvature_components(a, b, t, 1.0, true).expect("w > 0");
        assert!((d3 - (k(a + h, b) - k(a - h, b)) / (2.0 * h)).abs() < 1.0e-6, "{d3}");
        assert!((d4 - (k(a, b + h) - k(a, b - h)) / (2.0 * h)).abs() < 1.0e-6, "{d4}");
        let (r3, r4) = ellipse_curvature_components(a, b, t, 1.0, false).expect("a radius");
        let r = |a: f64, b: f64| 1.0 / k(a, b);
        assert!((r3 - (r(a + h, b) - r(a - h, b)) / (2.0 * h)).abs() < 1.0e-6, "{r3}");
        assert!((r4 - (r(a, b + h) - r(a, b - h)) / (2.0 * h)).abs() < 1.0e-6, "{r4}");
    }
}
