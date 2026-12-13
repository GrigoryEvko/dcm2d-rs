//! `DCM2_equal_derivative_d_node` (0x148 bytes, vtable 0xdbf128, constructor 0x45edb0): the d node of the types 19
//! (`EQUAL_DIRECTION`), 20 (`EQUAL_CURVATURE`), 21 (`EQUAL_FIRST_DERIVATIVE`), 22 (`EQUAL_SECOND_DERIVATIVE`), and 36
//! (`EQUAL_CURVATURE_DERIVATIVE`) of `add_d` with no t nodes.
//!
//! The partition `add_d` (0x6506a0) makes this class for these types if `use_t_nodes` (0xaf7ca0) is false. Else it
//! calls `DCM2_make_t_equal_derivative_d_node` (0xaf5140), which the port does not have. The class has two fields more
//! than a plain d node: the three bytes +312 thru +314 (`is_curvature` of each status slot, the constructor writes 1
//! into each), and the equal size at +320 (null after the constructor, `construct` writes it).
//!
//! The slots that the class replaces in the vtable of `DCM2_d_node` (0xdb7590), read from the relocations of the
//! vtable (0xdbf138 is slot 0): 21 (`erase`, 0x45f5f0, a thunk to the base function), 37 (`clean_up`, 0x45f5e0), 42
//! (`compute_output_status`, 0x45f600), 77 (`equal_size`, 0x461490), 192 (`get_help_parameters`, 0x45e210), 193
//! (`help_points`, 0x45dcd0), 194 (`update_help_points`, 0x45fcd0), 205 (`is_curvature`, 0x45db60), 242 and 243
//! (`equal_derivative_d_node`, 0x461470 and 0x461480, the node itself), 258 (`set_alignment`, 0x45f240), and 259
//! (`model_satisfied`, 0x6fb690). The slots 150 and 151 are the export functions.

use dcm_frustum::app::Application;

use d3u::geom::Vec2;

use super::System;
use super::equal_distance::{EqualLink, EqualSizeKind};
use super::nodes::{Bond, DNode, GNode};
use crate::construct::derivative_points::relax_curvature_points;
use crate::construct::direction_point::{
    RelaxKind, aligned_target, direction_angle, relax_curvature_against, relax_derivative_parameter,
    relax_derivative_vector, relax_direction,
};
use crate::construct::geometry::{BondGeometry, ViewContext};
use crate::measure::curvature::{curvature, curvature_derivative, curvature_derivatives, radius_of_curvature};
use crate::model::arena::Id;
use crate::model::dimension::flags;
use crate::model::help_parameter::{HelpParameter, ParameterEnd, ParametricLimits};
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::status::NodeStatus;
use crate::numeric::parametric_row::end_discon_side as end_side;

/// The ed alignment `DCM_ED_ALIGNMENT_CURRENT` (2): `set_alignment` measures the present alignment.
const ED_ALIGNMENT_CURRENT: i32 = 2;
/// The side `DCM_PN_DEFAULT` (2) of `DCM2_dim_end::pn_discon_side` (0x389400) for an end with bit 4 of +36 clear.
const PN_DEFAULT: i32 = 2;

/// The fields of a `DCM2_equal_derivative_d_node` after the fields of the base class.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct EqualDerivativeClass {
    /// The bytes +312 thru +314: `is_curvature` (slot 205, 0x45db60) of each status slot (`DCM2_at_to_sid` of the
    /// apply state). The constructor writes 1 into each, and `set_is_curvature` (0x45f2a0) writes one of them.
    pub is_curvature: [bool; 3],
    /// The equal size g node at +320 (slot 77, 0x461490), or `None` (a null pointer). The constructor and slot 37
    /// (`clean_up`, 0x45f5e0) write null.
    pub equal_size: Option<Id<GNode>>,
}

impl Default for EqualDerivativeClass {
    fn default() -> Self {
        Self {
            is_curvature: [true; 3],
            equal_size: None,
        }
    }
}

/// The slots of `DCM2_equal_derivative_d_node` (vtable 0xdbf128) that have no port: (slot, name, address). The
/// destructors, the export functions, and the slots with a port are not in the table. A ported function of the base
/// class stops at these slots.
/// Slot 192 (`get_help_parameters`, 0x45e210) has the port [`System::equal_derivative_help_parameters`].
/// Slot 194 (`update_help_points`, 0x45fcd0) has the port [`System::equal_derivative_update_help_points`].
/// Slot 259 (`model_satisfied`, 0x6fb690) has the port [`System::equal_derivative_model_satisfied`].
pub const EQUAL_DERIVATIVE_D_OVERRIDES: [(u16, &str, u32); 4] = [
    (193, "DCM2_equal_derivative_d_node::help_points", 0x45_dcd0),
    (205, "DCM2_equal_derivative_d_node::is_curvature", 0x45_db60),
    (242, "DCM2_equal_derivative_d_node::equal_derivative_d_node", 0x46_1470),
    (243, "DCM2_equal_derivative_d_node::equal_derivative_d_node", 0x46_1480),
];

/// The parametric accuracy (slot 187) of an ellipse, a spline, a conic, or a parametric curve of the application:
/// [`ParametricLimits::accuracy`] of its limits. O(1).
///
/// # Panics
///
/// For a geometry of another type (task B.3).
fn parametric_accuracy(b: &BondGeometry<'_>, globals: &crate::construct::bond::BondGlobals) -> f64 {
    let limits = match b.kind {
        GeometryKind::ELLIPSE => ParametricLimits::ELLIPSE,
        GeometryKind::SPLINE | GeometryKind::CONIC | GeometryKind::PARAMETRIC => b.spline_limits(),
        // `DCM2_offset_curve::parametric_accuracy` (0x5d6c90): slot 187 of the base curve (+392).
        kind if (18..=21).contains(&kind.0) => return parametric_accuracy(&b.offset_base(), globals),
        kind => panic!(
            "parametric_accuracy (slot 187) of the geometry type {} of an equal derivative comes with task B.3",
            kind.0
        ),
    };
    limits.accuracy(globals.epsilon)
}

/// Return `true` for the types of the class: 19 thru 22 and 36.
#[must_use]
pub const fn is_equal_derivative_type(kind: i32) -> bool {
    matches!(kind, 19..=22 | 36)
}

/// The first and the second derivatives (P′(t), P″(t)) of slot 61 (`parametric_evaluator(t, null, &P′, &P″, null,
/// true, side, false)`) of an ellipse, a copy of an ellipse, a spline, a conic, or an offset curve. `lg` is Lg (g2
/// globals +88). O(p²) in the degree of a spline.
///
/// # Panics
///
/// For the other types (task B.3), and for the panics of the evaluators.
pub(crate) fn derivatives(b: &BondGeometry<'_>, ctx: &ViewContext, t: f64, side: i32, lg: f64) -> (Vec2, Vec2) {
    match b.kind {
        GeometryKind::ELLIPSE if b.copy => {
            let e = b.copy_ellipse_evaluator(ctx, t, true, lg);
            (e.first, e.second)
        }
        GeometryKind::ELLIPSE => {
            let e = b.ellipse_evaluator(ctx, t, true);
            (e.first, e.second)
        }
        GeometryKind::SPLINE => {
            let e = b.spline_evaluator(ctx, t, true, side);
            (e.first, e.second)
        }
        GeometryKind::CONIC => {
            let e = b.conic_evaluator(ctx, t, true);
            (e.first, e.second)
        }
        GeometryKind::OFFSET_ELLIPSE => {
            let e = b.offset_evaluator(ctx, t, true, true);
            (e.first, e.second)
        }
        // `DCM2_offset_curve::parametric_evaluator` (0x5d8b60) gives the side to the base curve.
        GeometryKind::OFFSET_PARAMETRIC | GeometryKind::OFFSET_CONIC | GeometryKind::OFFSET_SPLINE => {
            let e = b.offset_curve_evaluator(ctx, t, true, side, true);
            (e.first, e.second)
        }
        kind => panic!(
            "slot 61 (parametric_evaluator) of the geometry type {} in current_alignment (0x45ee00) comes with task B.3",
            kind.0
        ),
    }
}

/// One derivative of slot 61 with the other outputs null: P′ (`parametric_evaluator(t, null, &P′, null, null, true,
/// side, false)`), or P″ with `second`. A parametric curve of the application asks the application for that output
/// only. An offset of a parametric curve, a conic, or a spline asks its base for P‴ only for Q″ (the base of a
/// parametric curve gives one callback with its three outputs). Each other curve gives the output of [`derivatives`].
/// O(p²) in the degree of a spline.
///
/// # Panics
///
/// For the panics of [`derivatives`] and of the evaluator of a parametric curve.
pub(crate) fn derivative(b: &BondGeometry<'_>, ctx: &ViewContext, t: f64, side: i32, lg: f64, second: bool) -> Vec2 {
    if b.kind == GeometryKind::PARAMETRIC {
        let wanted = [false, !second, second];
        let e = b.parametric_app_evaluator(ctx, t, true, side, wanted);
        return if second { e.second } else { e.first };
    }
    if matches!(
        b.kind,
        GeometryKind::OFFSET_PARAMETRIC | GeometryKind::OFFSET_CONIC | GeometryKind::OFFSET_SPLINE
    ) {
        // With a null Q″, `DCM2_offset_curve::parametric_evaluator` (0x5d8b60) does not ask the base for P‴.
        let e = b.offset_curve_evaluator(ctx, t, true, side, second);
        return if second { e.second } else { e.first };
    }
    let (first, second_derivative) = derivatives(b, ctx, t, side, lg);
    if second { second_derivative } else { first }
}

impl<F: Application> System<F> {
    /// Return the fields of the equal derivative class of `d`, or `None` for a d node of a different class. O(1).
    #[must_use]
    pub fn equal_derivative_class(&self, d: Id<DNode>) -> Option<&EqualDerivativeClass> {
        self.d_nodes[d].equal_derivative.as_ref()
    }

    /// `DCM2_d_node::an_internal_equal_derivative()` (0x40b710): `true` if the handler +288 has slot 6
    /// (`equal_derivative_handler`), that is for an internal d node of an equal derivative. O(1).
    #[must_use]
    pub fn an_internal_equal_derivative(&self, d: Id<DNode>) -> bool {
        matches!(self.d_nodes[d].equal, Some(EqualLink::Derivative { .. }))
    }

    /// The stop of `stop_at_override` for a `DCM2_equal_derivative_d_node`. O(k) in the rows of the table.
    ///
    /// # Panics
    ///
    /// If the class replaces `slot` with a function that has no port ([`EQUAL_DERIVATIVE_D_OVERRIDES`]): tasks B.3
    /// and B.4.
    pub(crate) fn stop_at_equal_derivative_override(&self, d: Id<DNode>, slot: u16) {
        if self.equal_derivative_class(d).is_none() {
            return;
        }
        if let Some(&(_, name, address)) = EQUAL_DERIVATIVE_D_OVERRIDES.iter().find(|o| o.0 == slot) {
            panic!("{name} ({address:#x}, slot {slot} of an equal derivative d node) comes with tasks B.3 and B.4");
        }
    }

    /// `DCM2_equal_derivative_d_node::set_alignment(null)` (slot 258, 0x45f240). O(1) for a line and an ellipse.
    ///
    /// The cached ed alignment (`DCM2_dimension_data::ed_alignment`, 0x385dd0: +76, because the manager globals byte
    /// +146 is 0) gives a. The value `DCM_ED_ALIGNMENT_CURRENT` (2) takes the present alignment
    /// ([`Self::current_ed_alignment`]) in its place. Then the measured side (bit 0x10 of the flag word +120) is set if
    /// the result is 0, and clear for each other result. No counter changes.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::current_ed_alignment`].
    pub(crate) fn equal_derivative_set_alignment(&mut self, d: Id<DNode>) {
        let a = self.d_nodes[d].data.alignments[1];
        let result = if a == ED_ALIGNMENT_CURRENT {
            i32::from(self.current_ed_alignment(d))
        } else {
            a
        };
        let data = &mut self.d_nodes[d].data;
        if result == 0 {
            data.flags |= flags::MEASURED_SIDE;
        } else {
            data.flags &= !flags::MEASURED_SIDE;
        }
    }

    /// The parameter and the side of the end `i` of `d` for the curve evaluations of the class: `parameter_value`
    /// (0x389830, `parameter(true)` of the help object in the apply state) if the end has a help object, else 0.0, and
    /// `pn_discon_side` (0x389400) of the end. O(1).
    ///
    /// `pn_discon_side` gives 2 (`DCM_PN_DEFAULT`) if bit 4 of the mask +36 is clear, else 1 if bit 5 is clear and 0 if
    /// it is set.
    ///
    /// # Panics
    ///
    /// For a help vector at the end: slot 4 of a help vector (task G.7).
    pub(crate) fn equal_derivative_end_parameter(&self, d: Id<DNode>, i: usize) -> (f64, i32) {
        let data = &self.d_nodes[d].data;
        assert!(
            data.vectors[i].is_none(),
            "DCM2_dim_end::parameter_value (0x389830) of a help vector comes with task G.7"
        );
        let Some(end) = data.parameters[i] else {
            return (0.0, PN_DEFAULT);
        };
        let t = end.help.parameter(self.globals.apply_state, true);
        (t, end_side(end.mask))
    }

    /// `DCM2_t_equal_derivative_d_node::current_alignment()` (0xaf56f0) of the t d node `d`: `true` if the derivatives
    /// of the two ends point to opposite sides. O(p²) in the degree of a spline.
    ///
    /// Slot 197 (`initialise_after_constraints`, 0xafe380) of the t node of each end first: with the start value set
    /// (+544), it only writes the byte +545, which the port does not keep. Then the slots 348 thru 354 of the g nodes of
    /// the two bonds, g1 first. A t node evaluates its curve (slot 377) at its value (slot 382, the scalar value in the
    /// apply state) with the side of its end (slot 381, `pn_discon_side` of the dim end). Another g node takes the base
    /// slot. Each sign test is `comisd` with `setb` against 0, thus a NaN gives `true`. The cases of the type:
    ///
    /// - 19: the unit vector of P′ (slot 348, `tangent_direction`, `D3U_vec2::normalise`) of a t node. The base slot
    ///   gives the direction of a line (slot 172 with `true`, `true`) and (0, 0) for other geometries. The result is
    ///   the scalar product < 0.
    /// - 20: slot 350 (`t_radius_of_curvature`) of g1 and of g2, then, because +328 is 1, κ₂·κ₁ < 0 with slot 351
    ///   (`t_curvature`). The base slots read the geometry at the parameter 0.0 with `DCM_PN_DEFAULT`.
    /// - 21 and 22: P′ (slot 352, `tangent_vec`) or P″ (slot 353, `tangent_vec_derivative`), and the scalar product <
    ///   0. The base slot 353 gives (0, 0).
    /// - 36: k′₁·k′₂ < 0 with slot 354 (`t_curvature_derivative`, the side `DCM_PN_DEFAULT`). The base slot gives 0.
    ///
    /// # Panics
    ///
    /// For a t node with no start value (slot 367 of slot 197), and for the panics of the evaluations.
    pub(crate) fn t_current_alignment(&self, d: Id<DNode>) -> bool {
        let kind = self.d_nodes[d].kind.0;
        let [g1, g2] = self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node);
        for g in [g1, g2] {
            if self.g_nodes[g].t_node.as_deref().is_some_and(|t| !t.value_set) {
                super::t_nodes::t_node_stop("slot 367 of DCM2_t_node::initialise_after_constraints", 0xaf_e380);
            }
        }
        let globals = self.bond_globals();
        let view = globals.view;
        let state = self.globals.apply_state;
        let data = &self.d_nodes[d].data;
        // The curve, the value, and the side of a t node at the end `i`, or `None` for another g node.
        let at = |g: Id<GNode>, i: usize| -> Option<(BondGeometry<'_>, f64, i32)> {
            let t = self.g_nodes[g].t_node.as_deref()?;
            let curve = self.t_parametric(g).expect("a t node has its curve");
            let value = crate::model::scalar_freedom::value(t.start, &t.transforms, state);
            let side = data.parameters[i].map_or(PN_DEFAULT, |end| end_side(end.mask));
            Some((self.bond_geometry(curve), value, side))
        };
        let negative = |x: f64| crate::branch::jb(x, 0.0);
        let base_tangent = |g: Id<GNode>| {
            let b = self.bond_geometry(g);
            if b.kind == GeometryKind::LINE {
                b.direction(&view)
            } else {
                Vec2::ZERO
            }
        };
        match kind {
            19 => {
                let vector = |g: Id<GNode>, i: usize| match at(g, i) {
                    Some((b, t, side)) => derivative(&b, &view, t, side, globals.accuracy, false).normalised(),
                    None => base_tangent(g),
                };
                let v1 = vector(g1, 0);
                negative(v1.dot(vector(g2, 1)))
            }
            20 => {
                let radius = |g: Id<GNode>, i: usize| match at(g, i) {
                    Some((b, t, side)) => radius_of_curvature(&b, t, side, &globals),
                    None => radius_of_curvature(&self.bond_geometry(g), 0.0, PN_DEFAULT, &globals),
                };
                let kappa = |g: Id<GNode>, i: usize| match at(g, i) {
                    Some((b, t, side)) => curvature(&b, t, side, &globals),
                    None => curvature(&self.bond_geometry(g), 0.0, PN_DEFAULT, &globals),
                };
                let _ = (radius(g1, 0), radius(g2, 1));
                let k1 = kappa(g1, 0);
                negative(kappa(g2, 1) * k1)
            }
            21 | 22 => {
                let second = kind == 22;
                let vector = |g: Id<GNode>, i: usize| match at(g, i) {
                    Some((b, t, side)) => derivative(&b, &view, t, side, globals.accuracy, second),
                    None if second => Vec2::ZERO,
                    None => base_tangent(g),
                };
                let v1 = vector(g1, 0);
                negative(v1.dot(vector(g2, 1)))
            }
            36 => {
                let k = |g: Id<GNode>, i: usize| {
                    at(g, i).map_or(0.0, |(b, t, _)| curvature_derivative(&b, t, PN_DEFAULT, &globals).1)
                };
                let k1 = k(g1, 0);
                negative(k1 * k(g2, 1))
            }
            _ => false,
        }
    }

    /// `DCM2_equal_derivative_d_node::current_alignment()` (0x45ee00): `true` if the derivatives of the two ends point
    /// to opposite sides. O(p²) in the degree of a spline.
    ///
    /// The geometries are g1 (the bond +120) and g2 (its pair), and the parameters and the sides come from
    /// [`Self::equal_derivative_end_parameter`]. Each sign test is `comisd` with `setb` against 0, thus a NaN gives
    /// `true`. The cases of the type:
    ///
    /// - `EQUAL_DIRECTION` (19): the vector of an end is P′ of slot 61 at its parameter for a geometry whose `alias()`
    ///   (slot 3) is 3, the direction of slot 172 (`direction(true, true)`) for a line (the type +24 is 1), and (0, 0)
    ///   for other geometries. The result is `D3U_vec2::operator%(v1, v2) < 0` (the scalar product).
    /// - `EQUAL_CURVATURE` (20): R₁ = [`radius_of_curvature`] of g1. If 0.01·L/A > |R₁| (`comisd` with `jbe`), the
    ///   result is R₁·R₂ < 0 with R₂ of g2. Else κ₁·κ₂ < 0 with [`curvature`], g1 first.
    /// - `EQUAL_FIRST_DERIVATIVE` (21) and `EQUAL_SECOND_DERIVATIVE` (22): P′ (or P″) of slot 61 of each end, and
    ///   the result is the scalar product < 0.
    /// - `EQUAL_CURVATURE_DERIVATIVE` (36): k′₁·k′₂ < 0 with [`curvature_derivative`], g1 first.
    ///
    /// # Panics
    ///
    /// For the panics of [`derivatives`], [`curvature`], [`radius_of_curvature`], and [`curvature_derivative`].
    pub(crate) fn current_ed_alignment(&self, d: Id<DNode>) -> bool {
        let kind = self.d_nodes[d].kind.0;
        let [g1, g2] = self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node);
        let globals = self.bond_globals();
        let view = globals.view;
        let (t1, side1) = self.equal_derivative_end_parameter(d, 0);
        let (t2, side2) = self.equal_derivative_end_parameter(d, 1);
        let (b1, b2) = (self.bond_geometry(g1), self.bond_geometry(g2));
        let negative = |x: f64| crate::branch::jb(x, 0.0);
        match kind {
            19 => {
                let vector = |g: Id<GNode>, b: &BondGeometry<'_>, t: f64, side: i32| -> Vec2 {
                    if self.alias_is_parametric(g) {
                        derivative(b, &view, t, side, globals.accuracy, false)
                    } else if b.kind == GeometryKind::LINE {
                        b.direction(&view)
                    } else {
                        Vec2::ZERO
                    }
                };
                let v1 = vector(g1, &b1, t1, side1);
                let v2 = vector(g2, &b2, t2, side2);
                negative(v1.dot(v2))
            }
            20 => {
                let r1 = radius_of_curvature(&b1, t1, side1, &globals);
                let limit = (0.01 * self.globals.resolutions.linear) / self.globals.resolutions.angular;
                if crate::branch::jbe(limit, r1.abs()) {
                    let k1 = curvature(&b1, t1, side1, &globals);
                    negative(curvature(&b2, t2, side2, &globals) * k1)
                } else {
                    negative(r1 * radius_of_curvature(&b2, t2, side2, &globals))
                }
            }
            21 | 22 => {
                let second = kind == 22;
                let v1 = derivative(&b1, &view, t1, side1, globals.accuracy, second);
                let v2 = derivative(&b2, &view, t2, side2, globals.accuracy, second);
                negative(v1.dot(v2))
            }
            36 => {
                let (_, k1) = curvature_derivative(&b1, t1, side1, &globals);
                negative(k1 * curvature_derivative(&b2, t2, side2, &globals).1)
            }
            _ => panic!(
                "DCM2_equal_derivative_d_node::current_alignment (0x45ee00) of the type {kind} comes with task B.3"
            ),
        }
    }

    /// `DCM2_idimension_system::process_equal_derivative_constraints()` (0x45fcb0) of the partition `p`. O(d) in the
    /// d nodes.
    ///
    /// The function returns if the global data count +76 (the equal derivative d nodes of `count_dimension`) is 0.
    /// Else `process_eq_der_list` (0x45fbf0) walks `dimension_list` from the head: a d node whose two bonds are passive
    /// (slot 106, the base `passive`) does not change, and a d node whose slot 242 (`equal_derivative_d_node`) is not
    /// null gets `construct` ([`Self::construct_equal_derivative`]). The result (a construct occurred) goes nowhere.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::construct_equal_derivative`].
    pub(crate) fn process_equal_derivative_constraints(&mut self, p: Id<super::Partition>) {
        if self.partitions[p].global_data.equal_derivatives == 0 {
            return;
        }
        let list = self.partitions[p].dimensions;
        for d in crate::model::list::nodes_of(&self.d_nodes, &self.d_lists, list) {
            let [h1, h2] = self.d_nodes[d].bonds;
            if self.bonds[h1].passive && self.bonds[h2].passive {
                continue;
            }
            if self.equal_derivative_class(d).is_some() {
                self.construct_equal_derivative(d);
            }
        }
    }

    /// `DCM2_equal_derivative_d_node::construct(unknown_list, system_dimension_list)` (0x45f8a0) of the d node `d`.
    /// O(b) in the bonds of the two ends.
    ///
    /// 1. `new_equal_size_class` (0x634ad0) adds 1 to the dword +2528 and gives the class.
    /// 2. The equal size of the type goes to +320: `DCM2_equal_dir` for 19 ([`Self::new_equal_size`]),
    ///    `DCM2_equal_cur` for 20, `DCM2_equal_first` for 21, `DCM2_equal_second` for 22, and `DCM2_equal_cur_d` for
    ///    36. Then slot 194 (`initialise`) of the equal size.
    /// 3. `DCM2_g_node::parameter_node(h)` (0x854f50) of each end, before the internal d nodes.
    /// 4. [`Self::make_equal_derivative`] on the end of the bond +120, then on the end of its pair bond.
    /// 5. The byte +64 of the hes node (slot 76) of the first internal d node gets 1. The byte of the second gets 0 if
    ///    the measured side (bit 0x10 of +120) of `d` is clear.
    /// 6. With `collect_constraint_loops(2)`, a `DCM2_constraint_loop(d, "equal_derivative_d_node::construct")` of
    ///    the two internal d nodes. The port keeps it in `PlanState::equal_distance_loops`, with the loops of the
    ///    equal distances in the sequence of their constructors.
    /// 7. Slot 58 (`DCM2_d_node::prune(15)`, 0x4145f0): with no helper object (+288) and no t node,
    ///    [`Self::prune_without_t_nodes`].
    ///
    /// `gdb` measured the line and the ellipse of the wide session of the seed 14197: the constructors, the
    /// `set_n_constraints` of each handler from `just_constructed` and from `activate`, and no callback.
    ///
    /// # Panics
    ///
    /// With t nodes, `DCM2_construct_t_equal_derivative` (0xaf6e10, task B.2), and for the stops of
    /// [`Self::make_equal_derivative`]. The classes of 20 and 36 have the constructor of `DCM2_equal_dir` with their
    /// own vtables, and the classes of 21 and 22 the constructor of `DCM2_equal_der` with a vector freedom.
    pub(crate) fn construct_equal_derivative(&mut self, d: Id<DNode>) {
        let p = self.partition_of_d(d);
        assert!(
            !self.use_t_nodes(p),
            "DCM2_construct_t_equal_derivative (0xaf6e10) of an equal derivative d node comes with task B.2"
        );
        let kind = self.d_nodes[d].kind.0;
        let size_kind = match kind {
            19 => EqualSizeKind::Dir,
            20 => EqualSizeKind::Cur,
            21 => EqualSizeKind::First,
            22 => EqualSizeKind::Second,
            _ => EqualSizeKind::CurD,
        };
        self.partitions[p].plan.equal_size_classes += 1;
        let class = self.partitions[p].plan.equal_size_classes;
        let size = self.new_equal_size(p, class, size_kind);
        if let Some(fields) = self.d_nodes[d].equal_derivative.as_mut() {
            fields.equal_size = Some(size);
        }
        let [h1, h2] = self.d_nodes[d].bonds;
        let ends = [h1, h2].map(|h| (h, self.bonds[h].g_node));
        let p_nodes = ends.map(|(h, g)| self.parameter_node_of_bond(g, h));
        let mut internal = [d; 2];
        for (i, &(h, g)) in ends.iter().enumerate() {
            internal[i] = self.make_equal_derivative(g, h, i, p_nodes[i], size, d);
        }
        let measured = self.d_nodes[d].data.flags & flags::MEASURED_SIDE != 0;
        self.set_hes_aligned(internal[0], true);
        if !measured {
            self.set_hes_aligned(internal[1], false);
        }
        if self.collect_constraint_loops(p, 2) {
            self.partitions[p].plan.equal_distance_loops.push(internal);
        }
        self.prune_without_t_nodes(d, NodeStatus::Redundant);
    }

    /// The byte +64 of the hes node of the internal d node `x` (slot 76, `hes_node`, then +64). O(1).
    fn set_hes_aligned(&mut self, x: Id<DNode>, value: bool) {
        if let Some(EqualLink::Derivative { aligned, .. }) = self.d_nodes[x].equal.as_mut() {
            *aligned = value;
        }
    }

    /// `DCM2_g_node::make_equal_derivative(t, h, p, es, unknown_list, system_dimension_list, origin)` (0x45f670) of
    /// the geometry `g` of the bond `h` (the end `i`) of the equal derivative d node `origin`. Return the internal d
    /// node. O(1).
    ///
    /// 1. The internal type: 49 (`DERIV1_DIR`) for 19, 51 for 20, 53 (`DERIVATIVE1`) for 21, 54 (`DERIVATIVE2`) for
    ///    22, and 52 (`DERIV_CUR`) for 36.
    /// 2. If `alias()` (slot 3) of the geometry of `g` is 3: `DCM2_dim_end::parameter_value` (0x389830) of the end
    ///    gives t ([`Self::equal_derivative_end_parameter`]), and a `DCM2_help_point_dimension` of the internal type
    ///    holds a new help point on the geometry with `new_parameter(t)` as its help point 1 (`set_help_point_1`,
    ///    0x37f6a0). `store_in_cache` has no effect in the port.
    /// 3. The d node: refer to [`Self::new_internal_equal_derivative`]. The other geometry is the g node of the pair
    ///    bond of `h`.
    /// 4. The measured side (bit 0x10 of +120) of the new data, and the handler +40 gets `h`.
    /// 5. Slot 39 (`just_constructed`) and slot 51 (`initialise(false, true, false)`).
    /// 6. With a p node `p`, `DCM2_p_node_util::clone` (0x858bf0).
    ///
    /// # Panics
    ///
    /// For a p node (task C.1ex), for a help point on a geometry that is not an ellipse, a spline, a parametric curve
    /// of the application, a conic, or an offset of these curves, or on a copy
    /// geometry (task B.3), and for the
    /// panics of [`Self::equal_derivative_end_parameter`].
    fn make_equal_derivative(
        &mut self,
        g: Id<GNode>,
        h: Id<Bond>,
        i: usize,
        p_node: Option<Id<crate::system::p_node::PNode>>,
        size: Id<GNode>,
        origin: Id<DNode>,
    ) -> Id<DNode> {
        let internal_kind = match self.d_nodes[origin].kind.0 {
            19 => ConstraintKind::DERIV1_DIR,
            20 => ConstraintKind(51),
            21 => ConstraintKind::DERIVATIVE1,
            22 => ConstraintKind::DERIVATIVE2,
            _ => ConstraintKind::DERIV_CUR,
        };
        let help = self.alias_is_parametric(g).then(|| {
            let geometry = self.geometry(g);
            assert!(
                geometry.original.is_none(),
                "the help point of make_equal_derivative (0x45f670) on a copy geometry comes with task B.3"
            );
            let limits = match geometry.kind {
                // Slot 66 of an offset of an ellipse (`DCM2_offset_curve::parametric_limits`, 0x5d7e90) gives the
                // limits of its base ellipse when the offset has no extension.
                GeometryKind::ELLIPSE | GeometryKind::OFFSET_ELLIPSE => ParametricLimits::ELLIPSE,
                GeometryKind::SPLINE => self.spline(g).limits,
                // Slot 66 (`parametric_limits`) of a parametric curve of the application and of a conic. Slot 66 of an
                // offset curve (`DCM2_offset_curve::parametric_limits`, 0x5d7e90) gives the limits of its base with the
                // extensions off.
                GeometryKind::PARAMETRIC
                | GeometryKind::CONIC
                | GeometryKind::OFFSET_PARAMETRIC
                | GeometryKind::OFFSET_CONIC
                | GeometryKind::OFFSET_SPLINE => self.curve_limits(g),
                kind => panic!(
                    "the help point of make_equal_derivative (0x45f670) on the geometry type {} comes with task B.3",
                    kind.0
                ),
            };
            let (t, _) = self.equal_derivative_end_parameter(origin, i);
            let mut help = HelpParameter::new(false);
            help.new_parameter(t, limits, self.globals.resolutions.relative);
            help
        });
        let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
        let other = self.bonds[pair].g_node;
        let x = self.new_internal_equal_derivative(internal_kind, g, other, help, size, origin, h);
        self.d_nodes[x].data.flags |= flags::MEASURED_SIDE;
        self.just_constructed(x);
        self.initialise_d_node_with(x, Some(false));
        assert!(
            p_node.is_none(),
            "DCM2_p_node_util::clone (0x858bf0) of the p node of an end in make_equal_derivative (0x45f670) comes \
             with task C.1ex"
        );
        x
    }

    /// The d node constructor (0x405980) of `make_equal_derivative`: the type `kind` between `g1` and `g2`, the
    /// dimension `help` (a `DCM2_help_point_dimension` with the help point 1 on `g1`, or null), no application pointer,
    /// `system_dimension_list`, the equal size `size`, and the d node `origin`. O(1).
    ///
    /// The first bond goes to the head of the bond list of `g1`, and the second bond to the head of the bond list of
    /// `g2`. The d node goes to the head of `system_dimension_list` (+144), and it takes the next number of the node
    /// counter. With a dimension, `new_dd_from_hps` (0x405580) gives the data an internal source of the value 0, and
    /// `DCM2_encode_help_points` (0x383710) gives the bit 0 for the types 49 thru 59 if `alias()` of `g1` is 3: the
    /// end of `g1` gets a help parameter whose source (the dimension +136) is `help`. With no dimension, the data has
    /// no help point (the encode gives 0 with no application pointer and no dimension). Then
    /// `DCM2_d_node::make_equal(size, origin)` (0x405250): the types 49 and 51 thru 54 get a
    /// `DCM2_equal_derivative_handler` (0x470130), whose hes node goes to the head of the list +528 of the equal size,
    /// and `make_internal` (0x3846e0) gives the data with no source an internal source of the value 0.
    #[allow(clippy::too_many_arguments)]
    fn new_internal_equal_derivative(
        &mut self,
        kind: ConstraintKind,
        g1: Id<GNode>,
        g2: Id<GNode>,
        help: Option<HelpParameter>,
        size: Id<GNode>,
        origin: Id<DNode>,
        end: Id<Bond>,
    ) -> Id<DNode> {
        let p = self.partition_of_d(origin);
        let list = self.partitions[p].system_dimensions;
        let x = self.construct_plain_d_node(g1, g2, kind, list);
        let data = &mut self.d_nodes[x].data;
        if let Some(help) = help {
            let mut parameter = ParameterEnd::new(false);
            parameter.help = help;
            data.help_point_source[0] = Some(help);
            data.parameters[0] = Some(parameter);
            data.help_points[0] = true;
        }
        crate::system::equal_distance::make_internal(data);
        // The `DCM2_equal_derivative_handler` (0x470130) takes a handle.
        self.skip_handle();
        self.d_nodes[x].equal = Some(EqualLink::Derivative {
            size,
            origin,
            end,
            aligned: true,
            pruned: false,
        });
        let es = self.equal_size_mut(size);
        es.hes.insert(0, x);
        es.active += 1;
        x
    }

    /// `DCM2_equal_derivative_handler::set_n_constraints()` (0x471070) of the internal d node `x`, which
    /// `DCM2_d_node::set_n_constraints` (slot 158, 0x4028c0) calls for a d node whose handler has slot 6
    /// (`equal_derivative_handler`). The rows (+248) get n, the result of `DCM2_dm_n_constraints`, with these
    /// changes. O(1).
    ///
    /// - The type 49 (`an_internal_equal_deriv1_dir`) or 51 (`an_internal_equal_curvature`) with
    ///   [`Self::equal_derivative_free_ends`] of the equal derivative d node: n if the bond of the handler (+40) is
    ///   the bond +120 of the equal derivative d node, else 0.
    /// - Else n − 1 if `alias()` of g1 is 3, else n.
    pub(crate) fn equal_derivative_handler_set_n_constraints(&mut self, x: Id<DNode>, n: i32) {
        let Some(EqualLink::Derivative { origin, end, .. }) = self.d_nodes[x].equal else {
            return;
        };
        let kind = self.d_nodes[x].kind;
        let g1 = self.bonds[self.d_nodes[x].bonds[0]].g_node;
        let first = kind == ConstraintKind::DERIV1_DIR || kind.0 == 51;
        self.d_nodes[x].rows = if first && self.equal_derivative_free_ends(origin) {
            if end == self.d_nodes[origin].bonds[0] { n } else { 0 }
        } else {
            n - i32::from(self.alias_is_parametric(g1))
        };
    }

    /// `DCM2_equal_derivative_d_node::free_ends()` (0x45f2d0) of `d`: `true` if the geometries of the two ends have
    /// `alias()` 3 and no end has a p node. O(1).
    ///
    /// # Panics
    ///
    /// For a p node at an end of two parametric geometries: `find_equal_p_nodes` (task C.1ex).
    pub(crate) fn equal_derivative_free_ends(&self, d: Id<DNode>) -> bool {
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        if !self.alias_is_parametric(g1) || !self.alias_is_parametric(g2) {
            return false;
        }
        assert!(
            self.parameter_node_of_bond(g1, h1).is_none() && self.parameter_node_of_bond(g2, h2).is_none(),
            "DCM2_equal_derivative_d_node::free_ends (0x45f2d0) with a p node (find_equal_p_nodes) comes with task \
             C.1ex"
        );
        true
    }

    /// The help point of the end `i` of the data of `d` for a relax (`DCM2_dim_end::dm_help_point`, 0x38c340): a new
    /// help parameter of the curve with `new_parameter(parameter(true))` of the help object of the end. O(1).
    ///
    /// # Panics
    ///
    /// For a help vector at the end (task G.7), for a locked end (its parameter comes from
    /// `DCM2_dim_end::help_parameter`, a callback, task C.1ex), and for a curve that is not an ellipse, a spline, a
    /// parametric curve of the application, or a conic (task B.3).
    #[must_use]
    pub fn derivative_end_help_point(&self, d: Id<DNode>, i: usize, curve: &BondGeometry<'_>) -> HelpParameter {
        let data = &self.d_nodes[d].data;
        assert!(
            data.vectors[i].is_none(),
            "dm_help_point (0x38c340) of a help vector of an equal derivative comes with task G.7"
        );
        let end = data.parameters[i].expect("the end of the relax has a help parameter");
        assert!(
            !end.help.locked(),
            "DCM2_dim_end::help_parameter (0x389800) of a locked end of an equal derivative comes with task C.1ex"
        );
        let limits = match curve.kind {
            GeometryKind::ELLIPSE => ParametricLimits::ELLIPSE,
            GeometryKind::SPLINE | GeometryKind::PARAMETRIC | GeometryKind::CONIC => curve.spline_limits(),
            kind => panic!(
                "dm_help_point (0x38c340) of the geometry type {} of an equal derivative comes with task B.3",
                kind.0
            ),
        };
        let state = self.globals.apply_state;
        let mut hp = HelpParameter::new(end.help.unmapped);
        hp.new_parameter(
            end.help.parameter(state, true),
            limits,
            self.globals.resolutions.relative,
        );
        hp
    }

    /// `DCM2_equal_derivative_handler::get_help_parameter(&t)` (0x470790) of the internal d node `x`: the success and
    /// t. O(k) in the iterations of the solve.
    ///
    /// With no help point in the data of `x` (`n_help_points`), the result is `false` and 0. Else the end of the bond
    /// +120 has the help parameter. A locked end reads `DCM2_dim_end::help_parameter` first. For the types 49, 51, and
    /// 52, `DCM2_dim_end::dm_relax_derivative_parameter_double(&t, g1, s, is_curvature, measured side)` (0x3927c0)
    /// with s the size of the equal size (slot 377), `is_curvature` of the equal derivative d node (slot 205,
    /// 0x45db60: the byte +312 of the status slot of the apply state), and the measured side (bit 0x10 of +120) of the
    /// data of `x`, with the side of the end:
    ///
    /// - The type 49: `DCM2_parametric_direction_point` (0x77e6d0) with the target s, or s + π for a side that is
    ///   clear ([`relax_direction`]).
    /// - The type 51: `DCM2_parametric_curvature_point` (0x77ebc0) with `is_curvature`, else
    ///   `DCM2_parametric_radius_point` (0x77f0b0), each with the target s, or −s for a side that is clear
    ///   ([`relax_derivative_parameter`]).
    /// - The type 52: `DCM2_parametric_curvature_derivative_point` (0x77f590) with the target s, or −s for a side that
    ///   is clear ([`RelaxKind::CurvatureDerivative`]).
    ///
    /// The types 53 and 54 read the `DCM2_equal_der` (slot 278 of the equal size): with the byte +550 clear, the vector
    /// v of `DCM2_equal_der::deriv` (0x486200) and the measured side of the data of `x` go to
    /// `DCM2_dim_end::dm_relax_derivative_parameter_vec(&t, g1, v, aligned, null)` (0x392a20,
    /// [`relax_derivative_vector`]).
    ///
    /// # Panics
    ///
    /// For the byte +560 (or +550) of the equal size (task C.1fc), for another internal type (the result `false` and
    /// 0, which no measured path gives), and for the panics of [`Self::derivative_end_help_point`] and of the relax.
    #[must_use]
    pub fn equal_derivative_handler_help_parameter(&self, x: Id<DNode>) -> (bool, f64) {
        let node = &self.d_nodes[x];
        if !node.data.help_points.contains(&true) {
            return (false, 0.0);
        }
        let Some(EqualLink::Derivative { size, origin, .. }) = node.equal else {
            panic!("get_help_parameter (0x470790) of a d node with no equal derivative handler");
        };
        assert!(
            matches!(node.kind.0, 49 | 51..=54),
            "DCM2_equal_derivative_handler::get_help_parameter (0x470790) of the internal type {} is not ported",
            node.kind.0
        );
        assert!(
            !self.equal_size(size).scalar_size,
            "get_help_parameter (0x470790) with the byte +560 of the equal size comes with task C.1fc"
        );
        let g1 = self.bonds[node.bonds[0]].g_node;
        let curve = self.bond_geometry(g1);
        let start = self.derivative_end_help_point(x, 0, &curve);
        let (_, side) = self.equal_derivative_end_parameter(x, 0);
        let aligned = node.data.flags & flags::MEASURED_SIDE != 0;
        if matches!(node.kind.0, 53 | 54) {
            let kind = if node.kind.0 == 53 {
                RelaxKind::FirstDerivative
            } else {
                RelaxKind::SecondDerivative
            };
            let v = self.equal_der_deriv(size);
            return relax_derivative_vector(kind, v, aligned, &start, side, &curve, &self.bond_globals());
        }
        let s = self.equal_scalar_size(size);
        if node.kind == ConstraintKind::DERIV1_DIR {
            return relax_direction(aligned_target(aligned, s), &start, side, &curve, &self.bond_globals());
        }
        let kind = if node.kind == ConstraintKind::DERIV_CUR {
            RelaxKind::CurvatureDerivative
        } else {
            self.curvature_relax_kind(origin)
        };
        let target = if aligned { s } else { -s };
        relax_derivative_parameter(kind, target, &start, side, &curve, &self.bond_globals())
    }

    /// `DCM2_equal_derivative_d_node::get_help_parameters(&t1, &t2)` (slot 192, 0x45e210) of the equal derivative
    /// d node `d`: the success, t1, and t2. O(k) in the iterations of the solve.
    ///
    /// With no help point, the result is `false`, 0, and 0. With no fixed parameter and no locked help object, the
    /// help objects of the two ends select the relax:
    ///
    /// - A help object at one end only: `DCM2_dm_relax_derivative_parameter` (0x3922b0) relaxes the parameter of that
    ///   end against the other geometry (`relax_derivative_end`), and the other parameter stays 0.
    /// - A help object at the two ends: `DCM2_dm_relax_derivative_parameters` (0x393ad0) relaxes the two parameters
    ///   together, also if the geometry of the second end is not a curve (`relax_derivative_ends`).
    ///
    /// `is_curvature` (slot 205, 0x45db60: the byte +312 of the status slot of the apply state) goes to the two
    /// relaxes.
    ///
    /// # Panics
    ///
    /// For a fixed parameter or a locked help object (`DCM2_dim_end::help_parameter`, task C.1fi), and for the panics
    /// of the two relaxes.
    #[must_use]
    pub fn equal_derivative_help_parameters(&self, d: Id<DNode>) -> (bool, f64, f64) {
        let node = &self.d_nodes[d];
        let data = &node.data;
        if !data.help_points.contains(&true) {
            return (false, 0.0, 0.0);
        }
        let has = |i: usize| data.parameters[i].is_some() || data.vectors[i].is_some();
        let [h1, h2] = node.bonds;
        assert!(
            !self.has_fixed_parameter(h1) && !self.has_fixed_parameter(h2),
            "get_help_parameters (0x45e210) with a fixed parameter comes with task C.1fi"
        );
        assert!(
            data.parameters
                .iter()
                .flatten()
                .all(|e| e.help.dword_28 != 1 && e.help.dword_32 != 1),
            "DCM2_dim_end::help_parameter of a locked end in get_help_parameters (0x45e210) comes with task C.1fi"
        );
        let aligned = data.flags & flags::MEASURED_SIDE != 0;
        match (has(0), has(1)) {
            (true, false) => {
                let (ok, t) = self.relax_derivative_end(d, 0, aligned);
                (ok, t, 0.0)
            }
            (false, true) => {
                let (ok, t) = self.relax_derivative_end(d, 1, aligned);
                (ok, 0.0, t)
            }
            (false, false) => (false, 0.0, 0.0),
            (true, true) => self.relax_derivative_ends(d, aligned),
        }
    }

    /// `is_curvature()` (slot 205, 0x45db60) of the equal derivative d node `d`: the byte +312 of the status slot of
    /// the apply state (`DCM2_at_to_sid`). O(1).
    ///
    /// # Panics
    ///
    /// If `d` is not an equal derivative d node.
    #[must_use]
    pub fn equal_derivative_is_curvature(&self, d: Id<DNode>) -> bool {
        let slot = super::edit::status_slot(self.globals.apply_state.0);
        self.equal_derivative_class(d)
            .expect("is_curvature (0x45db60) of an equal derivative d node")
            .is_curvature[slot]
    }

    /// The relax kind of the curvature solves of the equal curvature `d`: [`RelaxKind::Curvature`] if slot 205
    /// ([`Self::equal_derivative_is_curvature`]) is set, else [`RelaxKind::Radius`]. O(1).
    fn curvature_relax_kind(&self, d: Id<DNode>) -> RelaxKind {
        if self.equal_derivative_is_curvature(d) {
            RelaxKind::Curvature
        } else {
            RelaxKind::Radius
        }
    }

    /// `DCM2_dm_relax_derivative_parameter(&t, g, data, other, first, is_curvature, null)` (0x3922b0) of the end `i`
    /// of the equal derivative d node `d`: the success and the parameter of that end. O(k) in the iterations of the
    /// solve.
    ///
    /// The start help point of the end (`DCM2_dim_end::dm_help_point`, [`Self::derivative_end_help_point`]), the side
    /// of each end, and `aligned` (the measured side, bit 0x10 of +120, of the data) go to the solve of the type:
    ///
    /// - The type 19: `DCM2_parametric_direction_point` (0x77e400). With a line at the other end, the target is the
    ///   direction of the line (slot 172, `direction(true, true)`), negated if the measured side is clear
    ///   ([`relax_direction`]). Each other geometry that is not a curve gives `false` and the start parameter.
    /// - The type 20: `DCM2_parametric_curvature_point` (0x77e8e0) with `is_curvature`, else
    ///   `DCM2_parametric_radius_point` (0x77edb0) ([`relax_curvature_against`]). The parameter of a curve at the
    ///   other end comes from its help object.
    /// - The types 21 and 22: `DCM2_parametric_deriv1_point` (0x77f790) and `DCM2_parametric_deriv2_point`
    ///   (0x77fb20). The target is P′ (or P″) of slot 61 of the other geometry at the parameter of its end, with the
    ///   side of its end ([`relax_derivative_vector`]).
    ///
    /// # Panics
    ///
    /// For a curve at the other end of an EQUAL_DIRECTION (task C.1fi), for a curve at the other end with no help
    /// object, for a geometry at the other end of the types 21 and 22 that is not an ellipse or a spline (task B.3), and
    /// for the panics of [`Self::derivative_end_help_point`] and of the solves.
    fn relax_derivative_end(&self, d: Id<DNode>, i: usize, aligned: bool) -> (bool, f64) {
        let node = &self.d_nodes[d];
        let ends = node.bonds.map(|h| self.bonds[h].g_node);
        let (curve, other) = (self.bond_geometry(ends[i]), self.bond_geometry(ends[1 - i]));
        let start = self.derivative_end_help_point(d, i, &curve);
        let (_, side) = self.equal_derivative_end_parameter(d, i);
        let globals = self.bond_globals();
        let other_parametric = self.alias_is_parametric(ends[1 - i]);
        // `dm_help_point` of the other end follows the help point of the curve. An end with no help parameter reads
        // `value(true)` (slot 169) of its geometry, or the help vector of the end: for a line with no cache, the
        // callback `line_point` (measured with `gdb` in the matrix session 4459: `DCM2_dim_end::dm_help_point` from
        // `DCM2_dm_relax_derivative_parameter` in the satisfied test of `passify_unusable_dimensions`).
        if !other_parametric && node.data.parameters[1 - i].is_none() {
            let _ = crate::construct::ellipse::dim_end_help_point(&node.data, i == 1, &other, &globals);
        }
        match node.kind.0 {
            19 => match other.kind {
                GeometryKind::LINE => {
                    let target = direction_angle(other.direction(&globals.view), aligned);
                    relax_direction(target, &start, side, &curve, &globals)
                }
                _ if other_parametric => panic!(
                    "DCM2_parametric_direction_point (0x77e400) with a parametric other end comes with task C.1fi"
                ),
                // The case of each other type gives `false` and the start parameter.
                _ => (false, start.parameter(self.globals.apply_state, true)),
            },
            20 | 36 => {
                let (other_t, other_side) = if other_parametric {
                    assert!(
                        node.data.parameters[1 - i].is_some(),
                        "DCM2_dim_end::dm_help_point (0x38c340) of a curve with no help object comes with task C.1fi"
                    );
                    self.equal_derivative_end_parameter(d, 1 - i)
                } else {
                    (0.0, self.equal_derivative_end_parameter(d, 1 - i).1)
                };
                let kind = if node.kind.0 == 36 {
                    RelaxKind::CurvatureDerivative
                } else {
                    self.curvature_relax_kind(d)
                };
                relax_curvature_against(
                    kind, aligned, &curve, &start, side, &other, other_t, other_side, &globals,
                )
            }
            21 | 22 => {
                // `DCM2_parametric_deriv1_point(aligned, g, hp, g2, hp2, out, out2, nr, side, side2)` (0x77f790) and
                // `DCM2_parametric_deriv2_point` (0x77fb20): the target is P′ (or P″) of slot 61 of the other
                // geometry at the parameter of its help point, with its side.
                let (other_t, other_side) = self.equal_derivative_end_parameter(d, 1 - i);
                let (first, second) = derivatives(&other, &globals.view, other_t, other_side, globals.accuracy);
                let (kind, target) = if node.kind.0 == 21 {
                    (RelaxKind::FirstDerivative, first)
                } else {
                    (RelaxKind::SecondDerivative, second)
                };
                relax_derivative_vector(kind, target, aligned, &start, side, &curve, &globals)
            }
            kind => panic!("DCM2_dm_relax_derivative_parameter (0x3922b0) of the type {kind} comes with task C.1fi"),
        }
    }

    /// `DCM2_dm_relax_derivative_parameters(&t1, &t2, g1, g2, data, is_curvature, null)` (0x393ad0) of the equal
    /// derivative d node `d` with a help object at each end: the success, t1, and t2. O(k) in the iterations of the
    /// solve.
    ///
    /// The start help points of the two ends (`DCM2_dm_help_point`, 0x38c5c0) and `aligned` (the measured side, bit
    /// 0x10 of +120, of the data) go to the solve of the type. The type 20 has `DCM2_parametric_curvature_points` (0x783340)
    /// with `is_curvature`, else `DCM2_parametric_radius_points` (0x783060), the type 21
    /// `DCM2_parametric_deriv1_points` (0x782ef0), the type 22 `DCM2_parametric_deriv2_points` (0x782d80), and the type
    /// 36 `DCM2_parametric_curvature_derivative_points` (0x7831d0) ([`relax_curvature_points`]).
    ///
    /// # Panics
    ///
    /// For the type 19 (`DCM2_parametric_direction_points`, 0x7834b0, task C.1fi), and for the panics of
    /// [`Self::derivative_end_help_point`] and of the solve.
    fn relax_derivative_ends(&self, d: Id<DNode>, aligned: bool) -> (bool, f64, f64) {
        let node = &self.d_nodes[d];
        let kind = match node.kind.0 {
            20 => self.curvature_relax_kind(d),
            21 => RelaxKind::FirstDerivative,
            22 => RelaxKind::SecondDerivative,
            36 => RelaxKind::CurvatureDerivative,
            kind => {
                panic!("DCM2_dm_relax_derivative_parameters (0x393ad0) of the type {kind} comes with task C.1fi")
            }
        };
        let ends = node.bonds.map(|h| self.bonds[h].g_node);
        let curves = ends.map(|g| self.bond_geometry(g));
        let start = [0, 1].map(|i| self.derivative_end_help_point(d, i, &curves[i]));
        relax_curvature_points(
            kind,
            aligned,
            [&curves[0], &curves[1]],
            [&start[0], &start[1]],
            &self.bond_globals(),
        )
    }

    /// The write of a relaxed parameter t to the end `i` of the data of `d` in the two `update_help_points` functions
    /// of the equal derivatives: an end with a help parameter that is not locked (+28 and +32 are not 1) gets a new
    /// `DCM2_help_point(g, unmapped)` with `new_parameter(t)`, +32 = 0, and `DCM2_dim_end::set_help_point` (0x389850)
    /// with that help point. An end with no help object does not change. O(1) for an ellipse, O(k) in the knots of a
    /// spline.
    ///
    /// # Panics
    ///
    /// For a help vector at the end (task G.7), and for a geometry that is not an ellipse or a spline (task B.3).
    fn write_relaxed_end_parameter(&mut self, d: Id<DNode>, i: usize, t: f64) {
        let data = &self.d_nodes[d].data;
        assert!(
            data.vectors[i].is_none(),
            "the help vector of update_help_points (0x45fcd0, 0x471210) of an equal derivative comes with task G.7"
        );
        let Some(end) = data.parameters[i] else {
            return;
        };
        if end.help.dword_28 == 1 || end.help.dword_32 == 1 {
            return;
        }
        let g = self.bonds[self.d_nodes[d].bonds[i]].g_node;
        let limits = match self.geometry(g).kind {
            GeometryKind::ELLIPSE => ParametricLimits::ELLIPSE,
            GeometryKind::SPLINE => self.spline(g).limits,
            kind => panic!(
                "DCM2_help_point::new_parameter of update_help_points (0x45fcd0, 0x471210) of the geometry type {} comes \
                 with task B.3",
                kind.0
            ),
        };
        let mut help = HelpParameter::new(end.help.unmapped);
        help.new_parameter(t, limits, self.globals.resolutions.relative);
        let state = self.globals.apply_state;
        let e = self.d_nodes[d].data.parameters[i]
            .as_mut()
            .expect("the end has a help parameter");
        e.help.dword_32 = 0;
        if e.help.dword_28 != 1 {
            e.help.set_value(state, help.parameter(state, true));
        }
    }

    /// `DCM2_equal_derivative_d_node::update_help_points()` (slot 194, 0x45fcd0) of the equal derivative d node `d`.
    /// O(k) in the iterations of the relax.
    ///
    /// With a help point in the data and the d status (`dcm_status`) 11: slot 192
    /// ([`Self::equal_derivative_help_parameters`]) gives t1 and t2, and the end of the bond +120 gets t1 and the end
    /// of its pair t2 (`write_relaxed_end_parameter`). The success of slot 192 is not read.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::equal_derivative_help_parameters`] and of the write.
    pub fn equal_derivative_update_help_points(&mut self, d: Id<DNode>) {
        if !self.d_nodes[d].data.help_points.contains(&true) || self.d_dcm_status(d) != 11 {
            return;
        }
        let (_, t1, t2) = self.equal_derivative_help_parameters(d);
        self.write_relaxed_end_parameter(d, 0, t1);
        self.write_relaxed_end_parameter(d, 1, t2);
    }

    /// `DCM2_equal_derivative_handler::update_help_points()` (0x471210), which slot 194 of a d node (0x404b30) calls
    /// for the internal d node `x` of an equal derivative. O(k) in the iterations of the relax.
    ///
    /// With a help point in the data of `x` and the d status (`dcm_status`) 11, the end of the bond +120 gets the
    /// parameter of [`Self::equal_derivative_handler_help_parameter`] (`write_relaxed_end_parameter`). The
    /// success of the relax is not read.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::equal_derivative_handler_help_parameter`] and of the write.
    pub fn equal_derivative_handler_update_help_points(&mut self, x: Id<DNode>) {
        if !self.d_nodes[x].data.help_points.contains(&true) || self.d_dcm_status(x) != 11 {
            return;
        }
        let data = &self.d_nodes[x].data;
        if data.parameters[0].is_some_and(|e| e.help.dword_28 == 1 || e.help.dword_32 == 1) {
            return;
        }
        let (_, t) = self.equal_derivative_handler_help_parameter(x);
        self.write_relaxed_end_parameter(x, 0, t);
    }

    /// `DCM2_equal_derivative_handler::other()` (0x471150) of the internal d node `x`: the d node of the next hes node
    /// (+16) in the circular hes list of its equal size. O(h) in the hes nodes.
    ///
    /// # Panics
    ///
    /// If `x` has no equal derivative handler or is not in the hes list of its equal size.
    #[must_use]
    pub fn equal_derivative_other(&self, x: Id<DNode>) -> Id<DNode> {
        let Some(EqualLink::Derivative { size, .. }) = self.d_nodes[x].equal else {
            panic!("DCM2_equal_derivative_handler::other (0x471150) of a d node with no equal derivative handler");
        };
        let hes = &self.equal_size(size).hes;
        let i = hes
            .iter()
            .position(|&d| d == x)
            .expect("an internal equal derivative is in the hes list of its equal size");
        hes[(i + 1) % hes.len()]
    }

    /// `DCM2_equal_derivative_handler::reset_for_compute()` (0x470690), which `DCM2_d_node::reset_for_compute`
    /// (0x3fe9c0) calls last for the internal d node `x` of an equal derivative. O(1).
    ///
    /// With a help point in the data of `x`: `DCM2_dimension_data::enquire_help_point(active)` (0x386720) of the data
    /// of the equal derivative d node gives the help object of its end at the bond of the handler (+40, the end 0 if
    /// that bond is the bond +120). The end 0 of `x` then gets that help point (`DCM2_dim_end::set_help_point`,
    /// 0x389850): a help parameter that is not locked (+28 and +32 are not 1) gets `set_value(t)` (slot 28, 0x61aac0)
    /// with t = `parameter(true)` of the help object.
    ///
    /// # Panics
    ///
    /// For a locked end (`set_locked_help_parameter`, task C.1fc), for a help vector at one of the two ends (task G.7),
    /// and if the equal derivative d node has no help object at that end (the original calls a slot of null).
    pub fn equal_derivative_handler_reset_for_compute(&mut self, x: Id<DNode>) {
        let Some(EqualLink::Derivative { origin, end, .. }) = self.d_nodes[x].equal else {
            return;
        };
        if !self.d_nodes[x].data.help_points.contains(&true) {
            return;
        }
        let i = usize::from(self.d_nodes[origin].bonds[0] != end);
        let source = &self.d_nodes[origin].data;
        assert!(
            source.vectors[i].is_none() && self.d_nodes[x].data.vectors[0].is_none(),
            "the help vector of DCM2_equal_derivative_handler::reset_for_compute (0x470690) comes with task G.7"
        );
        let Some(help) = source.parameters[i].map(|e| e.help) else {
            panic!(
                "reset_for_compute (0x470690): the equal derivative d node has no help object at the end of the handler"
            );
        };
        let state = self.globals.apply_state;
        let t = help.parameter(state, true);
        let Some(e) = self.d_nodes[x].data.parameters[0].as_mut() else {
            panic!("reset_for_compute (0x470690): the end 0 of the internal d node has no help object");
        };
        assert!(
            e.help.dword_28 != 1 && e.help.dword_32 != 1,
            "DCM2_dim_end::set_locked_help_parameter of DCM2_equal_derivative_handler::reset_for_compute (0x470690) \
             comes with task C.1fc"
        );
        e.help.set_value(state, t);
    }

    /// The case 19 (EQUAL_DIRECTION) of `DCM2_d_node::satisfied` (slot 107, 0x40f150, decompiled lines 618 thru 690)
    /// of the equal derivative d node `d`. O(k) in the iterations of the relax.
    ///
    /// Slot 192 ([`Self::equal_derivative_help_parameters`]) gives t1 and t2. The vector of each end is P′ of slot 61
    /// at its parameter and the side of its end (slot 11 of the data) for a geometry whose `alias()` is 3, or the
    /// direction of slot 172 for a line. Another type gives `false` (`LABEL_46`). The vector of g1 is negated if the
    /// measured side is clear. With a1 and a2 the arguments of the two vectors, a2 − 2π if a2 > a1 + π (`ja`), else
    /// a2 + 2π if a1 − π > a2. The result is A > |a1 − a2| (`setnbe`), A the angular resolution.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::equal_derivative_help_parameters`] and of the evaluators.
    #[must_use]
    pub fn equal_direction_satisfied(&self, d: Id<DNode>) -> bool {
        use core::f64::consts::{PI, TAU};
        let (_, t1, t2) = self.equal_derivative_help_parameters(d);
        let node = &self.d_nodes[d];
        let globals = self.bond_globals();
        let vector = |i: usize, t: f64| -> Option<Vec2> {
            let g = self.bonds[node.bonds[i]].g_node;
            let b = self.bond_geometry(g);
            if self.alias_is_parametric(g) {
                let side = node.data.parameters[i].map_or(PN_DEFAULT, |e| end_side(e.mask));
                Some(derivatives(&b, &globals.view, t, side, globals.accuracy).0)
            } else if b.kind == GeometryKind::LINE {
                Some(b.direction(&globals.view))
            } else {
                None
            }
        };
        let Some(v1) = vector(0, t1) else {
            return false;
        };
        let a1 = direction_angle(v1, node.data.flags & flags::MEASURED_SIDE != 0);
        let Some(v2) = vector(1, t2) else {
            return false;
        };
        let mut a2 = v2.argument();
        if a2 > a1 + PI {
            a2 -= TAU;
        } else if a1 - PI > a2 {
            a2 += TAU;
        }
        self.globals.resolutions.angular > (a1 - a2).abs()
    }

    /// The case 20 (EQUAL_CURVATURE) of `DCM2_d_node::satisfied` (slot 107, 0x40f150, from 0x411130) of the equal
    /// derivative d node `d`. O(k) in the iterations of the relax.
    ///
    /// Slot 192 ([`Self::equal_derivative_help_parameters`]) gives t1 and t2. With L, A, and E the linear and the
    /// angular resolutions and 10ε (manager globals +88, +96, +104), Lg the linear accuracy, and the side of each end
    /// (slot 11 of the data), the tolerance is L, and:
    ///
    /// - With `is_curvature` (slot 205): κ1 and κ2 are [`curvature`] of g1 at t1 and of g2 at t2. If |κ1| ≤ 1 or
    ///   |κ2| ≤ 1 (`comisd` with `jbe`, thus a NaN), the values are κ1 and κ2, and the tolerance τ is: m = `minsd(L/A,
    ///   Lg/E)` and τ = L/(m·m). If |κ1| > A/L and |κ2| > A/L, τ = `maxsd(L/(r·r), τ)` with r = `maxsd(|1/κ2|,
    ///   |1/κ1|)`. Then for each end whose `alias()` is 3, in the sequence g1, g2: a successful [`curvature_derivative`]
    ///   k′ gives τ = `maxsd(|L·k′|, τ)`. The tolerance is `maxsd(L, τ)`. Else the values are 1/κ1 and 1/κ2.
    /// - Else the values are the radii of curvature ([`radius_of_curvature`]) of g1 at t1 and of g2 at t2.
    ///
    /// The first value is negated if the measured side (bit 0x10 of +120) is clear. The result is tolerance > |v1 −
    /// v2| (`comisd` with `setnbe`, thus a NaN gives `false`).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::equal_derivative_help_parameters`] and of the measures.
    #[must_use]
    pub fn equal_curvature_satisfied(&self, d: Id<DNode>) -> bool {
        use crate::branch::{jbe, maxsd, minsd};
        let (_, t1, t2) = self.equal_derivative_help_parameters(d);
        let node = &self.d_nodes[d];
        let globals = self.bond_globals();
        let ends = node.bonds.map(|h| self.bonds[h].g_node);
        let [b1, b2] = ends.map(|g| self.bond_geometry(g));
        let side = |i: usize| node.data.parameters[i].map_or(PN_DEFAULT, |e| end_side(e.mask));
        let (side1, side2) = (side(0), side(1));
        let l = globals.linear;
        let mut tolerance = l;
        let (v1, v2) = if self.equal_derivative_is_curvature(d) {
            let k1 = curvature(&b1, t1, side1, &globals);
            let k2 = curvature(&b2, t2, side2, &globals);
            if jbe(k1.abs(), 1.0) || jbe(k2.abs(), 1.0) {
                let ratio = l / globals.angular;
                let m = minsd(ratio, globals.accuracy / globals.epsilon);
                let mut t = l / (m * m);
                let inverse = 1.0 / ratio;
                if k1.abs() > inverse && k2.abs() > inverse {
                    let r = maxsd((1.0 / k2).abs(), (1.0 / k1).abs());
                    t = maxsd(l / (r * r), t);
                }
                for (i, (b, tp, s)) in [(&b1, t1, side1), (&b2, t2, side2)].into_iter().enumerate() {
                    if self.alias_is_parametric(ends[i]) {
                        let (ok, k) = curvature_derivative(b, tp, s, &globals);
                        if ok {
                            t = maxsd((l * k).abs(), t);
                        }
                    }
                }
                tolerance = maxsd(l, t);
                (k1, k2)
            } else {
                (1.0 / k1, 1.0 / k2)
            }
        } else {
            (
                radius_of_curvature(&b1, t1, side1, &globals),
                radius_of_curvature(&b2, t2, side2, &globals),
            )
        };
        let v1 = if node.data.flags & flags::MEASURED_SIDE == 0 {
            -v1
        } else {
            v1
        };
        tolerance > (v1 - v2).abs()
    }

    /// The cases 21 (EQUAL_FIRST_DERIVATIVE) and 22 (EQUAL_SECOND_DERIVATIVE) of `DCM2_d_node::satisfied` (slot 107,
    /// 0x40f150, decompiled lines 751 thru 811) of the equal derivative d node `d`. O(k) in the iterations of the
    /// relax.
    ///
    /// Slot 192 ([`Self::equal_derivative_help_parameters`]) gives t1 and t2. v1 is P′ (or P″ for the type 22) of slot
    /// 61 of g1 at t1 with the side of slot 11 of the data, negated (`operator*=(−1.0)`) if the measured side (bit 0x10
    /// of +120) is clear, and v2 the same of g2 at t2 with no negation. With L the linear resolution, the result is L >
    /// |v1.x − v2.x| and L > |v1.y − v2.y| (`comisd` with `jbe` to `false` for the first test, thus a NaN gives
    /// `false`).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::equal_derivative_help_parameters`] and of the evaluators.
    #[must_use]
    pub fn equal_derivative_vector_satisfied(&self, d: Id<DNode>) -> bool {
        let (_, t1, t2) = self.equal_derivative_help_parameters(d);
        let node = &self.d_nodes[d];
        let globals = self.bond_globals();
        let ends = node.bonds.map(|h| self.bonds[h].g_node);
        let vector = |i: usize, t: f64| {
            let b = self.bond_geometry(ends[i]);
            let side = node.data.parameters[i].map_or(PN_DEFAULT, |e| end_side(e.mask));
            let (first, second) = derivatives(&b, &globals.view, t, side, globals.accuracy);
            if node.kind.0 == 21 { first } else { second }
        };
        let v1 = vector(0, t1);
        let v1 = if node.data.flags & flags::MEASURED_SIDE == 0 {
            v1 * -1.0
        } else {
            v1
        };
        let v2 = vector(1, t2);
        let l = globals.linear;
        l > (v1.x - v2.x).abs() && l > (v1.y - v2.y).abs()
    }

    /// The case 36 (EQUAL_CURVATURE_DERIVATIVE) of `DCM2_d_node::satisfied` (slot 107, 0x40f150, from 0x4103b4) of the
    /// equal derivative d node `d`. O(k) in the iterations of the relax.
    ///
    /// Slot 192 ([`Self::equal_derivative_help_parameters`]) gives t1 and t2. With L the linear resolution, Lg the
    /// linear accuracy, and E = 10ε, the tolerance is τ = L/(m·(m·m)) with m = Lg/E. For each end, g1 first, with the
    /// side of slot 11 of the data:
    ///
    /// - A geometry whose `alias()` is 3: h is its parametric accuracy (slot 187), l = |P′| (slot 61), and
    ///   [`curvature_derivatives`] gives the success, k′, and k″. With a success, τ = `maxsd(|h·k″|, τ)`, and if l > L,
    ///   τ = `maxsd(|k″/l·L|, τ)`.
    /// - Else [`curvature_derivative`] gives the success and k′.
    ///
    /// k′ of g1 is negated if the measured side (bit 0x10 of +120) is clear. The result is `true` if the two
    /// successes are set and τ > |k′₁ − k′₂| (`comisd` with `setnbe`).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::equal_derivative_help_parameters`] and of the measures.
    #[must_use]
    pub fn equal_curvature_derivative_satisfied(&self, d: Id<DNode>) -> bool {
        use crate::branch::maxsd;
        let (_, t1, t2) = self.equal_derivative_help_parameters(d);
        let node = &self.d_nodes[d];
        let globals = self.bond_globals();
        let ends = node.bonds.map(|h| self.bonds[h].g_node);
        let l = globals.linear;
        let m = globals.accuracy / globals.epsilon;
        let mut tolerance = l / (m * (m * m));
        let mut measure = |i: usize, t: f64| -> (bool, f64) {
            let b = self.bond_geometry(ends[i]);
            let side = node.data.parameters[i].map_or(PN_DEFAULT, |e| end_side(e.mask));
            if !self.alias_is_parametric(ends[i]) {
                return curvature_derivative(&b, t, side, &globals);
            }
            let h = parametric_accuracy(&b, &globals);
            let length = derivatives(&b, &globals.view, t, side, globals.accuracy).0.length();
            let (ok, k1, k2) = curvature_derivatives(&b, t, side, &globals, true);
            if ok {
                tolerance = maxsd((h * k2).abs(), tolerance);
                if length > l {
                    tolerance = maxsd((k2 / length * l).abs(), tolerance);
                }
            }
            (ok, k1)
        };
        let (ok1, k1) = measure(0, t1);
        let (ok2, k2) = measure(1, t2);
        let k1 = if node.data.flags & flags::MEASURED_SIDE == 0 {
            -k1
        } else {
            k1
        };
        ok1 && ok2 && tolerance > (k1 - k2).abs()
    }

    /// The measured side of `DCM2_temp_equal_derivative_alignment(d, hp1, hp2)` (0x6fa5f0) for the model test of the
    /// equal derivative d node `d`, with the parameters `t` of the help points of the two ends. O(p²) in the degree of
    /// a spline.
    ///
    /// The ed alignment (`DCM2_dimension_data::ed_alignment`, the cached +76) 0 gives `true` and 1 gives `false`. Each
    /// other alignment measures the two ends, g1 first, with `DCM_PN_DEFAULT`:
    ///
    /// - The type 19: the directions of `direction_at_hp` (0x6f6ef0): the unit tangent `normalised(P′)` of a curve,
    ///   the direction of a line, and the turned unit vector from the help point to the centre of a circle. The result
    ///   is `true` if their scalar product is more than 0.
    /// - The type 20: the curvatures ([`curvature`]) at the parameter of a curve, or at 0.0 for the types 1, 2, and 12.
    ///   The result is `true` if their product is more than 0.
    /// - The type 36: the curvature derivatives ([`curvature_derivative`]) in the same way.
    /// - The types 21 and 22: P′ (or P″) of slot 61 at the parameter of each help point. The result is `true` if
    ///   their scalar product is more than 0.
    ///
    /// # Panics
    ///
    /// For a circle end of the type 19 (task C.1fi), and for the panics of the measures.
    fn temp_equal_derivative_alignment(&self, d: Id<DNode>, t: [f64; 2]) -> bool {
        let node = &self.d_nodes[d];
        match node.data.alignments[1] {
            0 => return true,
            1 => return false,
            _ => {}
        }
        let globals = self.bond_globals();
        let ends = node.bonds.map(|h| self.bonds[h].g_node);
        let b = ends.map(|g| self.bond_geometry(g));
        let at = |i: usize| if matches!(b[i].kind.0, 1 | 2 | 12) { 0.0 } else { t[i] };
        match node.kind.0 {
            19 => {
                let direction = |i: usize| match b[i].kind {
                    GeometryKind::LINE => b[i].line_direction(&globals.view, true, true),
                    GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE => panic!(
                        "direction_at_hp (0x6f6ef0) of a circle in DCM2_temp_equal_derivative_alignment comes with task \
                         C.1fi"
                    ),
                    _ => derivatives(&b[i], &globals.view, t[i], PN_DEFAULT, globals.accuracy)
                        .0
                        .normalised(),
                };
                direction(0).dot(direction(1)) > 0.0
            }
            20 => {
                let k1 = curvature(&b[0], at(0), PN_DEFAULT, &globals);
                curvature(&b[1], at(1), PN_DEFAULT, &globals) * k1 > 0.0
            }
            36 => {
                let (_, k1) = curvature_derivative(&b[0], at(0), PN_DEFAULT, &globals);
                k1 * curvature_derivative(&b[1], at(1), PN_DEFAULT, &globals).1 > 0.0
            }
            21 | 22 => {
                let vector = |i: usize| {
                    let (first, second) = derivatives(&b[i], &globals.view, t[i], PN_DEFAULT, globals.accuracy);
                    if node.kind.0 == 21 { first } else { second }
                };
                vector(0).dot(vector(1)) > 0.0
            }
            kind => panic!("DCM2_temp_equal_derivative_alignment (0x6fa5f0) of the type {kind} comes with task C.1fi"),
        }
    }

    /// `DCM2_equal_derivative_d_node::model_satisfied()` (slot 259, 0x6fb690) of the equal derivative d node `d`: a
    /// `DCM_satisfied_status`. The caller sets the resolutions of the query. O(k) in the iterations of the relaxes.
    ///
    /// The help points of the two ends (`DCM2_dim_end::dm_help_point`) give the parameters, and the measured side of
    /// `temp_equal_derivative_alignment` replaces the measured side of the data during the test. L is the
    /// linear resolution.
    ///
    /// - With an end whose type bits are in 0x407 (a point, a line, or a circle; g1 first): the other end is the curve.
    ///   `DCM2_dm_relax_derivative_parameter` of the curve (`relax_derivative_end`) gives the success and t′. A failure
    ///   gives 1. Else e = |H − P(t′)|, with H the point of the start help point and P(t′) the point of slot 61 with
    ///   `DCM_PN_DEFAULT`. A curve end with a p node and e > L gives 1.
    /// - Else `DCM2_dm_relax_derivative_parameters` (`relax_derivative_ends`) gives t′₁ and t′₂, and e₁ and e₂ as
    ///   above. A failure gives 1, and an end with a p node and its e > L gives 1.
    ///
    /// Else the result is 3 (`DCM_SS_SATISFIED`), or with the option 10270 (`FMS_CHECK_HP`) 4 if an e is more than L.
    ///
    /// # Panics
    ///
    /// For the panics of `temp_equal_derivative_alignment`, of the help points, and of the relaxes.
    #[must_use]
    pub fn equal_derivative_model_satisfied(&self, d: Id<DNode>) -> i32 {
        use crate::system::model_satisfied::{SS_HELP_POINTS_NOT_SATISFIED, SS_NOT_SATISFIED, SS_SATISFIED};
        /// Option 10270 (`FMS_CHECK_HP`).
        const CHECK_HELP_POINTS: i32 = 10_270;
        let node = &self.d_nodes[d];
        let bonds = node.bonds;
        let ends = bonds.map(|h| self.bonds[h].g_node);
        let curves = ends.map(|g| self.bond_geometry(g));
        let state = self.globals.apply_state;
        let start = |i: usize| -> f64 {
            if self.alias_is_parametric(ends[i]) && node.data.parameters[i].is_some() {
                self.derivative_end_help_point(d, i, &curves[i]).parameter(state, true)
            } else {
                0.0
            }
        };
        let t = [start(0), start(1)];
        let aligned = self.temp_equal_derivative_alignment(d, t);
        let globals = self.bond_globals();
        let linear = globals.linear;
        let distance = |i: usize, relaxed: f64| -> f64 {
            let (h, _) = crate::construct::spline_root::parametric_point(&curves[i], &globals.view, t[i], PN_DEFAULT);
            let (p, _) =
                crate::construct::spline_root::parametric_point(&curves[i], &globals.view, relaxed, PN_DEFAULT);
            (h - p).length()
        };
        let simple = |g: Id<GNode>| self.geometry(g).type_bit & 0x407 != 0;
        let has_p_node = |i: usize| self.parameter_node_of_bond(ends[i], bonds[i]).is_some();
        let far = if simple(ends[0]) || simple(ends[1]) {
            let i = usize::from(simple(ends[0]));
            let (ok, relaxed) = self.relax_derivative_end(d, i, aligned);
            if !ok {
                return SS_NOT_SATISFIED;
            }
            let e = distance(i, relaxed);
            if has_p_node(i) && e > linear {
                return SS_NOT_SATISFIED;
            }
            e > linear
        } else {
            let (ok, t1, t2) = self.relax_derivative_ends(d, aligned);
            if !ok {
                return SS_NOT_SATISFIED;
            }
            let (e1, e2) = (distance(0, t1), distance(1, t2));
            if (has_p_node(0) && e1 > linear) || (has_p_node(1) && e2 > linear) {
                return SS_NOT_SATISFIED;
            }
            e2 > linear || e1 > linear
        };
        if self.globals.options.flag(CHECK_HELP_POINTS) && far {
            SS_HELP_POINTS_NOT_SATISFIED
        } else {
            SS_SATISFIED
        }
    }

    /// `DCM2_equal_derivative_handler::satisfied(option, a2, a3)` (0x470c00) of the internal d node `x`, which
    /// `DCM2_d_node::satisfied` (0x40f150) calls for a d node whose handler has slot 6. O(k) in the iterations of the
    /// relax.
    ///
    /// [`Self::equal_derivative_handler_help_parameter`] gives the success. With no success and a g1 whose `alias()`
    /// is 3, the result is `false`. Else, for an equal size that is an equal scalar (slot 268) with the byte +560
    /// clear, or an equal derivative (slot 278) with the byte +550 clear, the result is slot 107 of the equal
    /// derivative d node (the handler +40, then its d node) with the same arguments.
    ///
    /// # Panics
    ///
    /// For the bytes +560 and +550 (the cases 49 thru 54 of the measure, task C.1ex), and for the panics of the help
    /// parameter and of the slot 107 of the equal derivative.
    #[must_use]
    pub fn equal_derivative_handler_satisfied(&self, x: Id<DNode>, option: i32) -> bool {
        let Some(EqualLink::Derivative { size, origin, .. }) = self.d_nodes[x].equal else {
            panic!("satisfied (0x470c00) of a d node with no equal derivative handler");
        };
        let (help, _) = self.equal_derivative_handler_help_parameter(x);
        let g1 = self.bonds[self.d_nodes[x].bonds[0]].g_node;
        if !help && self.alias_is_parametric(g1) {
            return false;
        }
        let es = self.equal_size(size);
        assert!(
            (es.kind.derivative_scalar() || es.kind.derivative_vector()) && !es.scalar_size,
            "the measure of DCM2_equal_derivative_handler::satisfied (0x470c00) with the byte +560 (or +550) of the \
             equal size comes with task C.1ex"
        );
        self.d_node_satisfied_option(origin, option)
    }

    /// `alias()` (slot 3 of the geometry, 0x5b03c0) is 3: the types 3 thru 6 and 18 thru 21. The types 2 and 12 give
    /// 0, and the other types give the type. O(1).
    #[must_use]
    pub fn alias_is_parametric(&self, g: Id<GNode>) -> bool {
        matches!(self.geometry(g).kind.0, 3..=6 | 18..=21)
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::*;
    use crate::system::test_app::{Shape, TestApp};

    /// A system with the line 1, the ellipse 2 (the centre (0, 0), the major direction (1, 0), the radii 2 and 1), the
    /// help parameter `t` of the EQUAL_DIRECTION 9 on the ellipse, and the EQUAL_DIRECTION 9 of the line and the
    /// ellipse.
    fn line_and_ellipse(direction: [f64; 2], t: f64, alignment: Option<i32>) -> (System<TestApp>, Id<DNode>) {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Line([0.0, 3.0], direction)),
            (2, Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 2.0, 1.0)),
        ]);
        app.dimensions.insert(9, (DType::EqualDirection, 0.0));
        app.help_parameters.borrow_mut().insert((9, 2), t);
        app.ed_alignment_answer = alignment;
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a line");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("an ellipse");
        s.app.take_log();
        let d = s.add_d(AppPtr::from_addr(9), g1, g2).expect("an EQUAL_DIRECTION");
        (s, d)
    }

    #[test]
    fn an_equal_direction_of_a_line_and_an_ellipse_asks_its_parameter_and_its_alignment() {
        let (s, d) = line_and_ellipse([1.0, 0.0], core::f64::consts::FRAC_PI_2, None);
        // Measured in the recorded wide session of the seed 1804: the type, the parameter of the ellipse two times
        // (no callback in the encode), then the ed alignment.
        assert_eq!(
            s.app.take_log(),
            [
                "dimension_type(9)",
                "ellipse_dimension_parameter(9, 2)",
                "ellipse_dimension_parameter(9, 2)",
                "equal_derivative_alignment(9)"
            ]
        );
        assert_eq!(s.equal_derivative_class(d), Some(&EqualDerivativeClass::default()));
        let node = &s.d_nodes[d];
        assert_eq!(node.data.help_points, [false, true]);
        assert_eq!(node.data.alignments[1], ED_ALIGNMENT_CURRENT);
        assert_eq!(s.partitions[s.main].global_data.equal_derivatives, 1);
    }

    #[test]
    fn the_current_alignment_compares_the_line_and_the_tangent_of_the_ellipse() {
        // At t = π/2, P′ = (−2, 0): a line along (1, 0) is anti-aligned, thus the measured side is clear.
        let (s, d) = line_and_ellipse([1.0, 0.0], core::f64::consts::FRAC_PI_2, None);
        assert!(s.current_ed_alignment(d));
        assert_eq!(s.d_nodes[d].data.flags & flags::MEASURED_SIDE, 0);
        let (s, d) = line_and_ellipse([-1.0, 0.0], core::f64::consts::FRAC_PI_2, None);
        assert!(!s.current_ed_alignment(d));
        assert_ne!(s.d_nodes[d].data.flags & flags::MEASURED_SIDE, 0);
        // A specified alignment is not measured: 0 sets the side, and 1 clears it.
        let (s, d) = line_and_ellipse([-1.0, 0.0], core::f64::consts::FRAC_PI_2, Some(1));
        assert_eq!(s.d_nodes[d].data.flags & flags::MEASURED_SIDE, 0);
        let (s, d) = line_and_ellipse([1.0, 0.0], core::f64::consts::FRAC_PI_2, Some(0));
        assert_ne!(s.d_nodes[d].data.flags & flags::MEASURED_SIDE, 0);
    }

    #[test]
    fn the_curvature_derivative_of_an_ellipse_agrees_with_a_difference_of_the_curvature() {
        let (s, d) = line_and_ellipse([1.0, 0.0], 0.5, None);
        let g = s.bonds[s.d_nodes[d].bonds[1]].g_node;
        let (b, globals) = (s.bond_geometry(g), s.bond_globals());
        let (t, h) = (0.7, 1.0e-6);
        let k = |t: f64| curvature(&b, t, PN_DEFAULT, &globals);
        let speed = derivatives(&b, &globals.view, t, PN_DEFAULT, globals.accuracy)
            .0
            .length();
        let numeric = (k(t + h) - k(t - h)) / (2.0 * h) / speed;
        let (_, exact) = curvature_derivative(&b, t, PN_DEFAULT, &globals);
        assert!(
            (exact - numeric).abs() < 1.0e-6 * exact.abs().max(1.0),
            "{exact} {numeric}"
        );
        // The radius of curvature is the inverse of the curvature.
        let r = radius_of_curvature(&b, t, PN_DEFAULT, &globals);
        assert!((r * k(t) - 1.0).abs() < 1.0e-12);
    }

    #[test]
    fn the_pre_process_skips_an_equal_derivative_with_two_passive_bonds() {
        let (mut s, d) = line_and_ellipse([1.0, 0.0], 0.5, None);
        for h in s.d_nodes[d].bonds {
            s.bonds[h].passive = true;
        }
        let p = s.main;
        s.process_equal_derivative_constraints(p);
    }

    #[test]
    fn the_pre_process_constructs_an_active_equal_derivative() {
        let (mut s, d) = line_and_ellipse([1.0, 0.0], 0.5, None);
        let p = s.main;
        s.process_equal_derivative_constraints(p);
        let size = s
            .equal_derivative_class(d)
            .and_then(|c| c.equal_size)
            .expect("construct writes the equal size");
        let es = s.equal_size(size);
        assert_eq!((es.kind, es.class, es.active), (EqualSizeKind::Dir, 1, 2));
        // The hes node of the second end is at the head of the list.
        let [second, first] = [es.hes[0], es.hes[1]];
        let [h1, h2] = s.d_nodes[d].bonds;
        let ends = |x: Id<DNode>| s.d_nodes[x].bonds.map(|h| s.bonds[h].g_node);
        let (line, ellipse) = (s.bonds[h1].g_node, s.bonds[h2].g_node);
        assert_eq!(ends(first), [line, ellipse]);
        assert_eq!(ends(second), [ellipse, line]);
        for (x, rows, help) in [(first, 1, [false, false]), (second, 0, [true, false])] {
            let node = &s.d_nodes[x];
            assert_eq!(node.kind, ConstraintKind::DERIV1_DIR);
            assert_eq!((node.rows, node.data.help_points), (rows, help));
            assert_ne!(node.data.flags & flags::MEASURED_SIDE, 0);
        }
        let t = s.d_nodes[second].data.parameters[0].map(|e| e.help.base);
        assert_eq!(t, Some(0.5));
        // P′(0.5) of the ellipse points against the line: the measured side of `d` is clear, thus the hes node of the
        // second end is anti-aligned.
        let aligned = |x: Id<DNode>| match s.d_nodes[x].equal {
            Some(EqualLink::Derivative {
                aligned, end, origin, ..
            }) => {
                assert_eq!(origin, d);
                (aligned, end)
            }
            _ => panic!("an internal d node of the equal derivative"),
        };
        assert_eq!(aligned(first), (true, h1));
        assert_eq!(aligned(second), (false, h2));
        assert!(s.bonds[h1].passive && s.bonds[h2].passive);
        let k = crate::system::edit::status_slot(s.globals.apply_state.0);
        assert_eq!(s.d_nodes[d].s_status[k], NodeStatus::Redundant as i32);
    }

    #[test]
    fn the_relax_of_the_help_parameter_gives_the_tangent_of_the_line_direction() {
        let (mut s, d) = line_and_ellipse([1.0, 0.0], 0.5, None);
        let (ok, t1, t2) = s.equal_derivative_help_parameters(d);
        assert!(ok);
        assert_eq!(t1, 0.0);
        // P′(t) = (−2 sin t, cos t) is parallel to (1, 0) at t = π/2 or 3π/2. The measured side is clear, thus the
        // target is the direction (−1, 0): t = π/2.
        assert!((t2 - core::f64::consts::FRAC_PI_2).abs() < 1.0e-9, "{t2}");
        // The satisfied test measures at the relaxed parameter, not at the help parameter 0.5.
        assert!(s.equal_direction_satisfied(d));
        let p = s.main;
        s.process_equal_derivative_constraints(p);
        let size = s
            .equal_derivative_class(d)
            .and_then(|c| c.equal_size)
            .expect("an equal size");
        let [second, first] = [s.equal_size(size).hes[0], s.equal_size(size).hes[1]];
        // The size 0 is the direction (1, 0), and the data of an internal d node has the measured side: the ellipse
        // end relaxes to P′ = (2, 0) at t = 3π/2.
        let (help, t) = s.equal_derivative_handler_help_parameter(second);
        assert!(help && (t - 1.5 * core::f64::consts::PI).abs() < 1.0e-9, "{t}");
        assert_eq!(s.equal_derivative_handler_help_parameter(first), (false, 0.0));
        // The two handlers give slot 107 of `d`.
        assert!(s.equal_derivative_handler_satisfied(first, 0));
        assert!(s.equal_derivative_handler_satisfied(second, 0));
    }

    #[test]
    fn the_construct_of_an_equal_first_derivative_makes_a_vector_size() {
        let (mut s, d) = line_and_ellipse([1.0, 0.0], 0.5, None);
        s.d_nodes[d].kind = ConstraintKind::EQUAL_FIRST_DERIVATIVE;
        s.construct_equal_derivative(d);
        let size = s
            .equal_derivative_class(d)
            .and_then(|c| c.equal_size)
            .expect("an equal size");
        let es = s.equal_size(size);
        assert_eq!(es.kind, EqualSizeKind::First);
        assert_eq!(s.geometry(size).kind, GeometryKind::VECTOR);
        assert_eq!(s.equal_der_deriv(size), Vec2::ZERO);
        assert!(es.hes.iter().all(|&x| s.d_nodes[x].kind == ConstraintKind::DERIVATIVE1));
        // The canonical modify adds the increments with no scale.
        s.equal_der_canonical_modify(size, Vec2::new(0.25, -0.5));
        assert_eq!(s.equal_der_deriv(size), Vec2::new(0.25, -0.5));
    }

    #[test]
    fn the_construct_of_an_equal_curvature_makes_internal_d_nodes_of_the_type_51() {
        let (mut s, d) = line_and_ellipse([1.0, 0.0], 0.5, None);
        s.d_nodes[d].kind = ConstraintKind::EQUAL_CURVATURE;
        s.construct_equal_derivative(d);
        let size = s
            .equal_derivative_class(d)
            .and_then(|c| c.equal_size)
            .expect("an equal size");
        let es = s.equal_size(size);
        assert_eq!(es.kind, EqualSizeKind::Cur);
        assert!(es.hes.iter().all(|&x| s.d_nodes[x].kind == ConstraintKind(51)));
    }

    #[test]
    #[should_panic(expected = "DCM2_equal_derivative_d_node::help_points (0x45dcd0, slot 193")]
    fn a_base_function_stops_at_an_override_with_no_port() {
        let (s, d) = line_and_ellipse([1.0, 0.0], 0.5, None);
        s.stop_at_override(d, 193);
    }
}
