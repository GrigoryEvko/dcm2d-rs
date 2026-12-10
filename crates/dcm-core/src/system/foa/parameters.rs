//! The help parameters of the first-order analysis: the parameters of a d node with an alias parametric end in its
//! constraint data (`DCM2_foa_d_node_data`), their derivatives, and the rows of their parameter equations.
//!
//! A d node of the types of `DCM2_d_node::n_parameters` (0x409ba0) with an alias parametric end (an ellipse, a
//! spline, a conic, or a parametric curve) has one parameter for each such end: the help parameter of the end. The
//! data of the d node then has one row more for each parameter (the parameter equation), and an auxiliary freedom
//! for each unfixed parameter. The derivatives of the d node come from `dm_parametric_derivatives` (0x3e3cc0), and
//! the derivatives of the parameter equations from `parametric_derivative` (0x777ff0), with the numeric parameters of
//! `DCM2_dim_end::dm_init_parameter_values` (0x3ece30).

use dcm_frustum::app::Application;
use dcm_matrix::Matrix;

use super::super::System;
use super::super::nodes::{DNode, FixedState, GNode};
use super::super::p_node::PNode;
use super::linear::{add_at, set_at};
use super::model::{CData, DataKind, FIXED, FoaData, FoaProcessor, FreedomKind, FreedomNode, INDEPENDENT};
use super::not_ported;
use crate::measure::derivative::NumericGeometry;
use crate::measure::parametric::{
    CurveData, EndInput, FootFlags, ParameterState, ParametricContext, ParametricDerivatives, ParametricEnd,
    Scalability, dm_parametric_derivatives, dm_parametric_residual, parametric_derivative, parametric_residual,
};
use crate::measure::residual::dm_residual_with_curve;
use crate::measure::roots::CircleRoot;
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::nodes_of;
use crate::system::no_cache::LineRead;
use crate::system::patterns::circular::map_into_range;

/// The parameter scale (+48) that `init_for_foa` (0x74eeb0) writes for a circle and an ellipse: 1/(2π).
const CIRCLE_PARAMETER_SCALE: f64 = f64::from_bits(0x3FC4_5F30_6DC9_C883);

/// The offset type bits of a geometry (+28).
const OFFSET_TYPE_BITS: u32 = 0xF_0000;

/// One end of a d node in the analysis: its g node, its numeric geometry, and the values that a parametric
/// derivative wrote into the numeric geometry.
pub struct FoaEnd {
    /// The g node of the bond of the end
    pub g: Id<GNode>,
    /// The numeric geometry of `init_for_foa` (0x74eeb0)
    pub geometry: NumericGeometry,
    /// The derivatives (+88) of the last call, and +24 of the last parametric call
    pub derivatives: ParametricDerivatives,
}

impl FoaEnd {
    /// The parameter scale (+48) of the numeric geometry: 1/(2π) for a circle and an ellipse (the types 2 and 3,
    /// `init_for_foa`), else the 1.0 of the constructor (0x74f4d0).
    #[must_use]
    pub fn parameter_scale(&self, kind: GeometryKind) -> f64 {
        if matches!(kind.0, 2 | 3) {
            CIRCLE_PARAMETER_SCALE
        } else {
            1.0
        }
    }
}

impl<F: Application> System<F> {
    /// `DCM2_d_node::find_pnodes(&a, &b)` (0x8564b0): `DCM2_g_node::parameter_node(g, h)` of the g node of each bond
    /// of `d` (the first bond +120 and its pair). O(1).
    pub(super) fn foa_find_pnodes(&self, d: Id<DNode>) -> [Option<Id<PNode>>; 2] {
        self.d_nodes[d]
            .bonds
            .map(|h| self.parameter_node_of_bond(self.bonds[h].g_node, h))
    }

    /// The parameter part of `DCM2_foa_d_node_data::initialise()` (0x5039b0) for the record `c` of the d node `d`
    /// with the parameters `parameters` (`n_parameters`, +144 and +148). O(1).
    ///
    /// 1. The unfixed parameters (+116, +120) are the parameters, and the rows (+96) get one row for each.
    /// 2. An end with a parameter whose p node (`find_pnodes`) is fixed (+248 is 0) or has its FOA data (+224) has no
    ///    unfixed parameter.
    /// 3. A bond with a t node that has its FOA data (+80) takes one row and its unfixed parameter away. The port has
    ///    no t node in the analysis, thus this step does nothing.
    /// 4. The count of the unfixed parameters (+112) is the sum.
    pub(super) fn foa_d_data_parameters(
        &self,
        pr: &mut FoaProcessor,
        c: Id<CData>,
        d: Id<DNode>,
        parameters: [i32; 2],
    ) {
        let record = &mut pr.c_data[c];
        record.parameters = parameters;
        record.unfixed = parameters;
        record.rows += parameters[0] + parameters[1];
        if parameters != [0, 0] {
            let p_nodes = self.foa_find_pnodes(d);
            for end in 0..2 {
                let Some(p) = p_nodes[end] else { continue };
                if parameters[end] > 0
                    && (self.p_nodes.nodes[p].fixed == FixedState::FIXED || pr.p_data.contains_key(&p))
                {
                    pr.c_data[c].unfixed[end] = 0;
                }
            }
        }
        let record = &mut pr.c_data[c];
        record.n_unfixed = record.unfixed[0] + record.unfixed[1];
    }

    /// The freedoms of the p nodes of `collect_extra_supports` (0x505a20) for the record `c` of the d node `d`: for
    /// each end with a parameter (+144, +148) and a p node (`find_pnodes`) that has its FOA data (+224), the freedom
    /// 0 of that data. O(1).
    pub(super) fn foa_p_node_supports(&self, pr: &FoaProcessor, c: Id<CData>, d: Id<DNode>) -> Vec<Id<FreedomNode>> {
        let parameters = pr.c_data[c].parameters;
        if parameters == [0, 0] {
            return Vec::new();
        }
        let p_nodes = self.foa_find_pnodes(d);
        (0..2)
            .filter(|&end| parameters[end] > 0)
            .filter_map(|end| p_nodes[end].and_then(|p| pr.p_data.get(&p)))
            .map(|&data| pr.data[data].current()[0])
            .collect()
    }

    /// The fields of the numeric geometry `n` of the g node `g` that the parametric functions read. O(1).
    ///
    /// # Panics
    ///
    /// For an offset geometry: `DCM2_numeric_geometry::offset_derivatives` (0x74efd0) has no port in the analysis.
    pub(super) fn foa_parametric_end(&self, g: Id<GNode>, n: &NumericGeometry) -> ParametricEnd {
        let geometry = self.geometry(g);
        if geometry.type_bit & OFFSET_TYPE_BITS != 0 {
            not_ported(
                "offset_derivatives of an offset end in the parametric derivatives of the FOA",
                0x74_efd0,
            );
        }
        let kind = geometry.kind;
        ParametricEnd {
            kind: kind.0,
            value: n.value,
            // Only `radii_derivatives` reads the base, and only for an ellipse.
            base: if kind == GeometryKind::ELLIPSE {
                self.node_base_value(g)
            } else {
                n.value
            },
            reference: n.reference,
            angle_scale: n.angle_scale,
            parameter_scale: if matches!(kind.0, 2 | 3) {
                CIRCLE_PARAMETER_SCALE
            } else {
                1.0
            },
            accuracy: self.bond_globals().accuracy,
            offset: false,
            reversed: n.reversed,
            range: self.numeric_parameter_range(g),
        }
    }

    /// The two numeric parameters of the d node `d` with the ends `ends`: `DCM2_numeric_parameter(g, 0, 0,
    /// unmapped, side)` (0x74f680) of the geometry of each end, and the values of
    /// `DCM2_dim_end::dm_init_parameter_values(end, ng1, ng2, &t1, &t2, true)` (0x3ece30) of the first end. The
    /// result is the curve data of each parameter (`pt_on_curve`, 0x74f770) and its state. O(k) in the iterations of
    /// the projections.
    ///
    /// An end with the alias 3 gets the value of `dm_parametric_dimension_point` (0x395140): the help parameter of
    /// the end, else the projection of [`System::help_parameter_value`]. Each other end keeps the value 0.0.
    ///
    /// # Panics
    ///
    /// For an alias end with no help object and a line as the other end: the original then compares the points of
    /// t and t + π with the line, which the port does not have.
    fn foa_numeric_parameters(&self, d: Id<DNode>, ends: [Id<GNode>; 2]) -> [(CurveData, ParameterState); 2] {
        let mut out = [(CurveData::of_value(0.0), ParameterState { locked: false, side: 2 }); 2];
        for end in 0..2 {
            let g = ends[end];
            let value = self.help_parameter_value(d, g, end);
            if value.is_some()
                && self.d_nodes[d].data.parameters[end].is_none()
                && self.geometry(ends[1 - end]).kind == GeometryKind::LINE
            {
                not_ported(
                    "the choice of t or t + π of DCM2_dim_end::dm_init_parameter_values for a line",
                    0x3e_ce30,
                );
            }
            let side = self.pn_discon_side(d, end);
            let t = value.unwrap_or(0.0);
            out[end] = (self.curve_data_at(g, t, side), ParameterState { locked: false, side });
        }
        out
    }

    /// The values of the parametric functions of the analysis: L, A, and 10ε of the manager globals, and the angle
    /// scale S/(2π) of the processor.
    fn foa_parametric_context(&self, pr: &FoaProcessor) -> ParametricContext {
        let r = &self.globals.resolutions;
        ParametricContext {
            linear: r.linear,
            angular: r.angular,
            zero: r.relative,
            angle_scale: pr.scales[0],
        }
    }

    /// Record the reads of the line ends with no cache of a parametric function (`dm_parametric_derivatives` and
    /// `parametric_derivative` read slot 52 of a line). O(1).
    fn foa_parametric_line_reads(&self, ends: [Id<GNode>; 2]) {
        for g in ends {
            if self.geometry(g).kind == GeometryKind::LINE {
                self.record_line_reads(g, &[LineRead::Direction]);
            }
        }
    }

    /// The parametric branch of `DCM2_foa_d_node_data::derivatives(ng1, ng2, k)` (0x502540) for a d node with a
    /// parameter: the numeric parameters ([`Self::foa_numeric_parameters`]), and `dm_parametric_derivatives`
    /// (0x3e3cc0) with the circle root of the chirality 1, the dimension data of the d node, and two scalabilities
    /// of the kind 0. The component k has no effect. O(k) in the iterations of the projections.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::foa_numeric_parameters`] and of [`dm_parametric_derivatives`].
    pub(super) fn foa_parametric_derivatives(
        &self,
        pr: &FoaProcessor,
        d: Id<DNode>,
        ends: [&FoaEnd; 2],
    ) -> [ParametricDerivatives; 2] {
        let gs = [ends[0].g, ends[1].g];
        let [(c1, s1), (c2, s2)] = self.foa_numeric_parameters(d, gs);
        let e1 = self.foa_parametric_end(gs[0], &ends[0].geometry);
        let e2 = self.foa_parametric_end(gs[1], &ends[1].geometry);
        let first = EndInput {
            end: &e1,
            curve: &c1,
            parameter: s1,
            scale: Scalability::NONE,
        };
        let second = EndInput {
            end: &e2,
            curve: &c2,
            parameter: s2,
            scale: Scalability::NONE,
        };
        let node = &self.d_nodes[d];
        let ctx = self.foa_parametric_context(pr);
        self.foa_parametric_line_reads(gs);
        dm_parametric_derivatives(
            first,
            second,
            CircleRoot(node.circle_roots[1]),
            node.data.roots[1],
            &ctx,
        )
    }

    /// `DCM2_foa_d_node_data::write_parameter_eqn_derivatives(A1, data, A2, list, ng1, ng2, second, row)` (0x50a830)
    /// of the record `c` of the d node `d`: the row `row` of the parameter equation of the first or the `second` end.
    /// O(n + s) in the freedoms and the supports.
    ///
    /// 1. The numeric parameters ([`Self::foa_numeric_parameters`]) and `parametric_derivative` (0x777ff0) with the
    ///    parametric end first: for the second end, the flag `both` is set if the two ends have a parameter
    ///    (+144 = (1, 1)). The two scalabilities have the kind 0.
    /// 2. Each freedom of `data` that is not fixed adds its derivative to A1 at (row, +112): the derivative of its
    ///    component for a freedom of an end, or +24 / +48 of its end for an auxiliary freedom of `d`.
    /// 3. Each support of `list` writes its negated derivative into A2 at (row, +112).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::foa_numeric_parameters`] and of [`parametric_derivative`].
    #[allow(clippy::too_many_arguments)]
    pub(super) fn foa_write_parameter_eqn_derivatives(
        &self,
        pr: &FoaProcessor,
        (c, d): (Id<CData>, Id<DNode>),
        data: Id<FoaData>,
        a1: &mut Matrix,
        a2: &mut Matrix,
        ends: [&mut FoaEnd; 2],
        second: bool,
        row: i32,
    ) {
        let [n1, n2] = ends;
        let gs = [n1.g, n2.g];
        let [(c1, s1), (c2, s2)] = self.foa_numeric_parameters(d, gs);
        let e1 = self.foa_parametric_end(gs[0], &n1.geometry);
        let e2 = self.foa_parametric_end(gs[1], &n2.geometry);
        let in1 = EndInput {
            end: &e1,
            curve: &c1,
            parameter: s1,
            scale: Scalability::NONE,
        };
        let in2 = EndInput {
            end: &e2,
            curve: &c2,
            parameter: s2,
            scale: Scalability::NONE,
        };
        let flags = FootFlags {
            both: second && pr.c_data[c].parameters == [1, 1],
            locked_other: false,
            locked: false,
            data_flags: self.d_nodes[d].data.flags,
        };
        let ctx = self.foa_parametric_context(pr);
        self.foa_parametric_line_reads(gs);
        let [d1, d2] = if second {
            let [d2, d1] = parametric_derivative(in2, in1, flags, &ctx);
            [d1, d2]
        } else {
            parametric_derivative(in1, in2, flags, &ctx)
        };
        n1.derivatives = d1;
        n2.derivatives = d2;
        let ends = [&*n1, &*n2];
        for f in pr.data[data].current().to_vec() {
            if pr.freedoms[f].status == FIXED {
                continue;
            }
            if let Some(value) = self.foa_end_derivative(pr, f, d, ends) {
                add_at(a1, row, pr.freedoms[f].column, value);
            }
        }
        for s in pr.list_nodes(pr.named.local_supports) {
            if let Some(value) = self.foa_end_derivative(pr, s, d, ends) {
                set_at(a2, row, pr.freedoms[s].column, -value);
            }
        }
    }

    /// `DCM2_foa_d_node_data::residual(k)` (slot 50, 0x50bd60) of the record `c` of the d node `d`: the dimension
    /// residual for k less than the constraints (+248, [`Self::foa_dimension_residual`]), else the residual of the
    /// parameter row k − constraints ([`Self::foa_parameter_row_residual`]). O(k) in the iterations of the
    /// projections.
    pub(super) fn foa_d_residual(&self, pr: &FoaProcessor, c: Id<CData>, d: Id<DNode>, k: i32) -> f64 {
        let rows = self.d_nodes[d].rows;
        if rows > k {
            self.foa_dimension_residual(pr, c, d, k)
        } else {
            self.foa_parameter_row_residual(pr, c, d)
        }
    }

    /// The two parametric inputs of the residuals of the record `c` of `d`: the numeric geometries of the ends with
    /// `init_for_foa` and the centres of their data, the numeric parameters with the values of
    /// `dm_init_parameter_values`, and their curve data (`pt_on_curve`). O(k) in the iterations of the projections.
    fn foa_residual_ends(&self, pr: &FoaProcessor, d: Id<DNode>) -> [(ParametricEnd, CurveData, ParameterState); 2] {
        let gs = self.d_ends(d);
        let [(c1, s1), (c2, s2)] = self.foa_numeric_parameters(d, gs);
        let n1 = self.foa_numeric_geometry(pr, gs[0]);
        let n2 = self.foa_numeric_geometry(pr, gs[1]);
        self.foa_parametric_line_reads(gs);
        [
            (self.foa_parametric_end(gs[0], &n1.geometry), c1, s1),
            (self.foa_parametric_end(gs[1], &n2.geometry), c2, s2),
        ]
    }

    /// `DCM2_foa_d_node_data::dimension_residual(k)` (0x50b500) of the record `c` of `d`: with a parameter (+144 or
    /// +148), `dm_parametric_residual` of the parametric ends ([`Self::foa_residual_ends`]) and the root of the
    /// dimension data (slot 170). Else `DCM2_derivatives::dm_residual(g1, g2, data, k)` for the types of the mask
    /// 0x400BF (an angle of the type 4 maps into [−π, π]), and for a COINCIDENT that is not a regenerating identity.
    /// O(1).
    ///
    /// # Panics
    ///
    /// For the equal derivatives (the types 49 and 51), for a regenerating identity (`regenerating_identity_residual`),
    /// and for the other types (the original returns an unset value).
    fn foa_dimension_residual(&self, pr: &FoaProcessor, c: Id<CData>, d: Id<DNode>, k: i32) -> f64 {
        let data = &self.d_nodes[self.dimension_data_owner(d)].data;
        if pr.c_data[c].parameters != [0, 0] {
            let [(e1, c1, s1), (e2, c2, s2)] = self.foa_residual_ends(pr, d);
            let first = EndInput {
                end: &e1,
                curve: &c1,
                parameter: s1,
                scale: Scalability::NONE,
            };
            let second = EndInput {
                end: &e2,
                curve: &c2,
                parameter: s2,
                scale: Scalability::NONE,
            };
            return dm_parametric_residual(first, second, data.roots[1], self.globals.resolutions.relative);
        }
        let kind = self.d_nodes[d].kind.0;
        let [g1, g2] = self.d_ends(d);
        let plain = u32::try_from(kind).is_ok_and(|t| t <= 51 && (0x400BF_u64 >> t) & 1 != 0);
        let coincident = kind == 6;
        if coincident && self.d_nodes[d].flags & 1 != 0 && self.currently_regenerating(g1) {
            not_ported(
                "DCM2_derivatives::regenerating_identity_residual of the FOA residual",
                0x50_b500,
            );
        }
        if !plain && !coincident {
            not_ported("dimension_residual of the FOA of this d node type", 0x50_b500);
        }
        let v1 = self.node_present_value(g1);
        let v2 = self.node_present_value(g2);
        self.dm_residual_reads(data.kind, g1, g2);
        let curve = |first| self.curve_end_point(d, [g1, g2], first);
        let measure = dm_residual_with_curve(
            &v1,
            &v2,
            data.kind,
            data.roots[1],
            k,
            self.globals.resolutions.relative,
            curve,
        );
        if kind == 4 {
            map_into_range(measure, -core::f64::consts::PI, core::f64::consts::PI)
        } else {
            measure
        }
    }

    /// `DCM2_foa_d_node_data::parameter_row_residual(k)` (0x50b9a0) of the record `c` of `d`: with a parameter of the
    /// first end (+144), `parametric_residual` with the first end as the parametric end. Else with the second end as
    /// the parametric end, and the flag a5 for two parameters (+144 = (1, 1)). The row k has no effect. O(1).
    fn foa_parameter_row_residual(&self, pr: &FoaProcessor, c: Id<CData>, d: Id<DNode>) -> f64 {
        let data = &self.d_nodes[self.dimension_data_owner(d)].data;
        let [(e1, c1, s1), (e2, c2, s2)] = self.foa_residual_ends(pr, d);
        let in1 = EndInput {
            end: &e1,
            curve: &c1,
            parameter: s1,
            scale: Scalability::NONE,
        };
        let in2 = EndInput {
            end: &e2,
            curve: &c2,
            parameter: s2,
            scale: Scalability::NONE,
        };
        let parameters = pr.c_data[c].parameters;
        let flags = |both| FootFlags {
            both,
            locked_other: false,
            locked: false,
            data_flags: data.flags,
        };
        let ctx = self.foa_parametric_context(pr);
        if parameters[0] != 0 {
            parametric_residual(in1, in2, flags(false), &ctx)
        } else {
            parametric_residual(in2, in1, flags(parameters == [1, 1]), &ctx)
        }
    }

    /// `DCM2_p_node::generate_foa_data(processor)` (0x534c60) of the p node `p`: with a root number of its
    /// parametric (the g node of its list) other than −1, a `DCM2_foa_p_node_data` (vtable 0xD91BC0) with the action
    /// 1 at +224 of the p node, and its generation, which is its `initialise` (0x523af0,
    /// [`Self::foa_p_node_initialise`]). O(1).
    pub(super) fn foa_p_node_generate(&self, pr: &mut FoaProcessor, p: Id<PNode>) {
        let g = self.p_nodes.nodes[p].g_node;
        if self.g_nodes[g].root_number == -1 {
            return;
        }
        let data = pr.data.insert(FoaData::new(DataKind::PNode, g));
        pr.p_data.insert(p, data);
        let f = self.foa_p_node_initialise(pr, p);
        pr.data[data].freedoms = vec![f];
    }

    /// `DCM2_foa_p_node_data::initialise()` (0x523af0) with the action 1 for the p node `p` with the bond h (+112) of
    /// the d node D: the one freedom of the data (+104). O(b) in the bonds of the first g node of D.
    ///
    /// 1. A fixed p node (+248 is 0): a new auxiliary freedom of the end of h with the status 0 in the fixed list.
    /// 2. Else, with no equal parameter (`DCM2_p_node::equal_para(false)`, 0x8548d0) that has its FOA data and does
    ///    not define the p node:
    ///    - With a constraint data of D (+192) that has an auxiliary freedom for h (slot 41), that freedom.
    ///    - With a variable of the p node (+144) that has its FOA data: `make_equal` with the freedom of that data.
    ///    - Else, with a constraint data of D, or with D between rigid nodes (slot 145, `between_rigid(false)`): a new
    ///      auxiliary freedom with the status 0 in the fixed list. Else a new auxiliary freedom with the status 2 in
    ///      the independent list.
    /// 3. Else `make_equal` with the freedom of the data of the equal parameter.
    ///
    /// The original also writes the p node into +176 of the freedom, which no ported reader reads.
    ///
    /// # Panics
    ///
    /// At `make_equal` (0x5239d0) with the data of a variable or of an equal parameter: the variable g nodes and
    /// the equal parameters have no FOA data in the port.
    fn foa_p_node_initialise(&self, pr: &mut FoaProcessor, p: Id<PNode>) -> Id<FreedomNode> {
        let node = &self.p_nodes.nodes[p];
        let h = node.bond;
        let d = self.bonds[h].d_node;
        let end = i32::from(self.d_nodes[d].bonds[0] != h);
        let auxiliary = FreedomKind::Auxiliary { end, d: Some(d) };
        let (fixed, independent) = (pr.named.fixed, pr.named.independent);
        if node.fixed == FixedState::FIXED {
            let f = pr.new_freedom(auxiliary, fixed);
            pr.freedoms[f].status = FIXED;
            return f;
        }
        if self.foa_equal_para(p).is_some() {
            not_ported(
                "DCM2_foa_p_node_data::initialise of a p node with an equal parameter",
                0x52_3af0,
            );
        }
        let record = pr.d_data.get(&d).copied();
        if let Some(c) = record {
            let index = usize::from(self.d_nodes[d].bonds[0] != h);
            if let Some(f) = pr.c_data[c].auxiliary[index] {
                return f;
            }
        }
        if let Some(v) = node.variable
            && pr.g_data.contains_key(&v)
        {
            not_ported(
                "make_equal of DCM2_foa_p_node_data::initialise with the data of the variable",
                0x52_39d0,
            );
        }
        if record.is_some() || self.foa_between_rigid(d) {
            let f = pr.new_freedom(auxiliary, fixed);
            pr.freedoms[f].status = FIXED;
            return f;
        }
        let f = pr.new_freedom(auxiliary, independent);
        pr.freedoms[f].status = INDEPENDENT;
        f
    }

    /// `DCM2_p_node::equal_para(false)` (0x8548d0) with `DCM2_g_node::find_equal_para(g1, g2, p, false)`
    /// (0x8545e0): of the bonds of the first g node g1 of the d node of the bond of `p` (all bonds, the count of the
    /// list), the first whose d node is an internal equal dimension, whose pair is on the second g node g2, and whose
    /// equal parameter p node is `p`. The result is that d node. O(b).
    fn foa_equal_para(&self, p: Id<PNode>) -> Option<Id<DNode>> {
        let d = self.bonds[self.p_nodes.nodes[p].bond].d_node;
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g1].bonds)
            .into_iter()
            .find(|&h| {
                let x = self.bonds[h].d_node;
                self.an_internal_equal_dimension(x)
                    && self.bonds[h].pair.is_some_and(|pair| self.bonds[pair].g_node == g2)
                    && self.equal_para_pnode(x) == Some(p)
            })
            .map(|h| self.bonds[h].d_node)
    }

    /// The derivative of the freedom `f` for the d node `d` with the ends `ends`: slot 33 (`derivative`, the value
    /// +88 of the component +80 of the numeric geometry of its g node) for a freedom of an end, slot 34
    /// (`DCM2_foa_auxiliary_freedom_node::parameter_derivative`, 0x5352a0: +24 / +48 of the numeric geometry of its
    /// end +160) for an auxiliary freedom of `d`, else `None`. O(1).
    pub(super) fn foa_end_derivative(
        &self,
        pr: &FoaProcessor,
        f: Id<FreedomNode>,
        d: Id<DNode>,
        ends: [&FoaEnd; 2],
    ) -> Option<f64> {
        let component = pr.freedoms[f].component;
        let of = |n: &FoaEnd| {
            let index = usize::try_from(component).expect("the component of a freedom of an end is not negative");
            n.derivatives.end.values[index]
        };
        match pr.freedoms[f].kind {
            FreedomKind::Plain(g) if g == ends[0].g => Some(of(ends[0])),
            FreedomKind::Plain(g) if g == ends[1].g => Some(of(ends[1])),
            FreedomKind::Auxiliary { end, d: Some(x) } if x == d => {
                let n = if end == 1 { ends[1] } else { ends[0] };
                Some(n.derivatives.parameter / n.parameter_scale(self.geometry(n.g).kind))
            }
            _ => None,
        }
    }
}
