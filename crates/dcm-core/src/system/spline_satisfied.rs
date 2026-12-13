//! Two cases of `DCM2_d_node::satisfied(option, a2, a3)` (slot 107, 0x40f150) for the internal d nodes of a spline:
//! the PARAMETER_VALUE (46) of a fixed parameter, and the COINCIDENT (6) of a spline and a point.
//!
//! `p_node_prune_in_parallel_with_dependence` (0x632fa0) asks `satisfied(0, 0, 0)` of the parallel constraints of a
//! DEPENDENCE (refer to the module `spline_prune`). `gdb` measured the 32 calls of `x2_comsol_spline`: 16 of the
//! PARAMETER_VALUE of an end condition and 16 of the COINCIDENT of a middle condition, each with the result 1.

use dcm_frustum::app::Application;

use super::System;
use super::nodes::{DNode, GNode};
use crate::construct::ellipse::dm_relax_parameter;
use crate::construct::geometry::BondGeometry;
use crate::construct::spline_root::{
    help_parameter_point, line_spline_correct_dimension_points, line_spline_dimension_points,
    point_spline_correct_dimension_points, spline_line_correct_dimension_points, spline_line_dimension_points,
    spline_point_correct_dimension_points,
};
use crate::model::arena::Id;
use crate::model::dimension::DimensionData;
use crate::model::dimension::flags::ALIGNMENT_SPECIFIED;
use crate::model::kinds::{ConstraintKind, GeometryKind};

/// The bit 4 of the flag word +36 of a dimension end: `DCM2_dimension_data::is_discon_side_specified` (0x3874d0).
const DISCON_SIDE_SPECIFIED: u32 = 0x10;
/// The type CURVE_LENGTH: `relaxed_parameter_value` (0x853940) calls `DCM2_dm_relax_curve_length_parameter` for it.
const CURVE_LENGTH: i32 = 25;
/// The flag of the dimension data (byte +122, 0x40) with which `DCM2_dm_distance` (0x395570) takes the readout branch.
const DATA_HELP_POINTS: u32 = 0x40_0000;

/// `true` if an end of `data` has the bit 4 of its flag word: `DCM2_dimension_data::is_discon_side_specified(g)`
/// (0x3874d0) of a geometry of the end. O(1).
fn discon_side_specified(data: &DimensionData) -> bool {
    let parameters = data
        .parameters
        .iter()
        .flatten()
        .any(|e| e.mask & DISCON_SIDE_SPECIFIED != 0);
    let vectors = data
        .vectors
        .iter()
        .flatten()
        .any(|e| e.mask & DISCON_SIDE_SPECIFIED != 0);
    parameters || vectors
}

impl<F: Application> System<F> {
    /// The bond geometry of a g node with no read log, as `satisfied` reads it: the caller records the reads of a part
    /// child ([`Self::assert_no_satisfied_reads`] stops for a part child at an end). O(1).
    fn satisfied_geometry(&self, g: Id<GNode>) -> BondGeometry<'_> {
        BondGeometry {
            frustum: None,
            ..self.bond_geometry(g)
        }
    }

    /// The case 46 of `DCM2_d_node::satisfied` (0x40f150, decompiled lines 947 thru 998) of the PARAMETER_VALUE `d`
    /// with no helper object (+288). O(k) in the iterations of the projection.
    ///
    /// 1. The p node of `d` is `parameter_node(g1, d)` ([`Self::parameter_node_of_value`]), and c is the d node of its
    ///    bond (+112): the COINCIDENT of the fixed parameter.
    /// 2. v is `DCM2_p_node::parameter_value` (0x853440, [`Self::p_node_parameter_value`]): the fixed parameter.
    /// 3. With the bit 4 of an end of the data of c (`is_discon_side_specified`), the result is slot 107 of c.
    /// 4. c has no helper object, thus `DCM2_p_node::relaxed_parameter_value(&r)` (0x853940): slot 244 of c
    ///    (`external_equal_d_node`) and slot 207 (`normal_constraint`) give null, the p node +128 is null (only
    ///    `add_implied_equal_para`, 0x467500, writes it), and c is not a CURVE_LENGTH. Thus
    ///    `DCM2_dim_end::dm_relax_parameter(&r, curve, other, null)` (0x392270): [`dm_relax_parameter`] with the data
    ///    of c, the end of the bond of the p node, the parametric g node of the p node, and the g node of the pair.
    /// 5. A failed relax gives `true`. Else the result is slot 85 of g1 (`parameter_values_equal(v, r)`,
    ///    [`Self::parameter_values_equal`]).
    ///
    /// `gdb` measured `x2_comsol_spline`: v = r = 1.0 for the last condition and v = r = 0.0 for the first condition.
    ///
    /// # Panics
    ///
    /// For a helper object (+288), for no p node, for a specified discontinuity side, for a COINCIDENT c with a helper
    /// object, or of the type EQUAL or CURVE_LENGTH: task B.3. Also for the panics of the called functions.
    pub(crate) fn parameter_value_satisfied(&self, d: Id<DNode>) -> bool {
        // Slot 8 of the helper object (+288) gives the equal parameter handler of an internal equal parameter value,
        // and its p node (+40) is the p node.
        if let Some(super::equal_distance::EqualLink::Parameter { p_node, .. }) = self.d_nodes[d].equal {
            return self.equal_parameter_value_satisfied(d, p_node);
        }
        assert!(
            self.d_nodes[d].equal.is_none(),
            "satisfied (0x40f150) of a PARAMETER_VALUE with a helper object (+288) comes with task B.3"
        );
        let Some(p) = self.parameter_node_of_value(d) else {
            panic!("satisfied (0x40f150) of a PARAMETER_VALUE with no p node comes with task B.3")
        };
        let fixed = self.p_node_parameter_value(p);
        let h = self.p_nodes.nodes[p].bond;
        let c = self.bonds[h].d_node;
        let node = &self.d_nodes[c];
        assert!(
            !discon_side_specified(&node.data),
            "satisfied (0x40f150) of a PARAMETER_VALUE with a specified discontinuity side comes with task B.3"
        );
        assert!(
            node.equal.is_none() && node.kind != ConstraintKind::EQUAL && node.kind.0 != CURVE_LENGTH,
            "DCM2_p_node::relaxed_parameter_value (0x853940) of the d node type {} with the helper object {} comes \
             with task B.3",
            node.kind.0,
            node.equal.is_some()
        );
        let first = node.bonds[0] == h;
        let curve = self.bonds[h].g_node;
        let other = self.other_node(h);
        let globals = self.bond_globals();
        let (curve_geometry, other_geometry) = (self.satisfied_geometry(curve), self.satisfied_geometry(other));
        let (relaxed, r) = dm_relax_parameter(&node.data, first, &curve_geometry, &other_geometry, &globals);
        if !relaxed {
            return true;
        }
        let g1 = self.bonds[self.d_nodes[d].bonds[0]].g_node;
        self.parameter_values_equal(g1, fixed, r)
    }

    /// The case 46 of `DCM2_d_node::satisfied` (0x40f150, decompiled lines 947 thru 998) of an internal equal
    /// parameter value `d` with the p node `p` of its equal parameter handler. O(k) in the iterations of the relax.
    ///
    /// v is `DCM2_p_node::parameter_value` of `p`, and c is the d node of the bond of `p` (+112). With no specified
    /// discontinuity side of c, `DCM2_p_node::relaxed_parameter_value(&r)` (0x853940,
    /// [`Self::p_node_relaxed_parameter_value`]) gives r. A failed relax gives `true` (LABEL_20). Else the result is
    /// slot 85 of g1 (`parameter_values_equal(v, r)`, [`Self::parameter_values_equal`]).
    ///
    /// # Panics
    ///
    /// For a specified discontinuity side of c, for a helper object of c whose slot 6 is set (`parameters_equal`,
    /// task B.3), and for the panics of the relax.
    fn equal_parameter_value_satisfied(&self, d: Id<DNode>, p: Id<super::p_node::PNode>) -> bool {
        let fixed = self.p_node_parameter_value(p);
        let c = self.bonds[self.p_nodes.nodes[p].bond].d_node;
        let node = &self.d_nodes[c];
        assert!(
            !discon_side_specified(&node.data),
            "satisfied (0x40f150) of a PARAMETER_VALUE with a specified discontinuity side comes with task B.3"
        );
        assert!(
            node.equal.is_none(),
            "DCM2_d_node::parameters_equal of satisfied (0x40f150) of an internal equal parameter value whose p node \
             is on a d node with a helper object comes with task B.3"
        );
        let (relaxed, r) = self.p_node_relaxed_parameter_value(p);
        if !relaxed {
            return true;
        }
        let g1 = self.bonds[self.d_nodes[d].bonds[0]].g_node;
        self.parameter_values_equal(g1, fixed, r)
    }

    /// The case 6 of `DCM2_d_node::satisfied(0, 0, false)` (0x40f150) of the COINCIDENT `d` of a spline and a point,
    /// in the two orders, with the value t (slot 95). O(k) in the iterations of the projection.
    ///
    /// The bit 0 of +296 is clear, and slot 268 of the spline g node is null, thus the case goes to the default case
    /// (decompiled line 1287): the effective type is not 0, thus `satisfied` makes no help points. Slot 93
    /// (`measure_dimension(&m, true, true, false, null, null)`, 0x415ac0) of a COINCIDENT calls `DCM2_dm_distance`
    /// (0x395570) with the target 0.0 and the correction: [`spline_point_correct_dimension_points`] (the spline first)
    /// or [`point_spline_correct_dimension_points`] (the point first) with a result other than 0 gives m = 0.0. A
    /// result 0 gives the measure of [`Self::spline_point_measured_distance`], and a failed measure gives `false`. The
    /// result is L > ||m| − |t||, and a COINCIDENT has no directed distance.
    ///
    /// `gdb` measured the 16 calls of `x2_comsol_spline` with the spline first: `DCM2_correct_dimension_points` gives 1
    /// after `DCM2_get_dimension_points` with the result 3 (the label 42), and the result is 1. With the point first,
    /// the call for the COINCIDENT 31 in step 168 (from the post-solve statuses): `DCM2_get_dimension_points` gives 3
    /// with no turning point, the correction gives 1, m = 0, and the result is 1.
    ///
    /// With `correct` false (the satisfied option 1, a6 of `DCM2_dm_distance` is 0), the correction does not run, and
    /// the measure is the measure of [`Self::spline_point_measured_distance`]. `gdb` measured the CAD model of the
    /// seed 1031 (`failing_constraints`, 0x4359f0, in the incremental compute of a drag).
    ///
    /// A parametric curve of the application (the type 4) takes the same path in the place of the spline: the masks of
    /// `DCM2_get_dimension_points` and `DCM2_correct_dimension_points` hold the type bits of the parametric types.
    ///
    /// A DISTANCE (0) of a point and a parametric curve goes through `measure_undirected_distance` (0x40a310) to
    /// `DCM2_dm_distance` with the target t. A correction gives m = t. Then, with no circle end and not two lines,
    /// `DCM2_dimension_root_changed(g1, g2, dd, 1)` (0x38d540) can change the sign of m, which the result does not
    /// read. `gdb` measured `cb_parametric_open`: the root test calls `DCM2_r_p_pa`, which asks the evaluator for P and
    /// P′. A satisfied DISTANCE that is not between two points also asks `specified_half_spaces_satisfied` (0x40efa0).
    ///
    /// A TANGENT (7) of a spline g1 and a line g2 takes the same path with the target 0.0:
    /// [`spline_line_correct_dimension_points`] and the measure of [`spline_line_dimension_points`]. Then
    /// `DCM2_dm_tangent_alignment_satisfied` (0x3946a0) gives `true` with no alignment flag (+120 bit 0x40), and the
    /// result is the test of the measure. `gdb` measured 565 such calls with the option 1 in 30 generated `wide`
    /// models: each gives 1. A TANGENT of a line g1 and a spline or a parametric curve g2 takes the steps with the two
    /// ends exchanged (`line_spline_tangent_satisfied`).
    ///
    /// # Panics
    ///
    /// For an other type, for other ends, and for the readout bit of the data: task B.3. For the alignment flag of a
    /// TANGENT: task S.3. Also for the panics of [`spline_point_correct_dimension_points`],
    /// [`spline_line_correct_dimension_points`], and [`Self::spline_point_measured_distance`].
    pub(crate) fn spline_coincident_satisfied(&self, d: Id<DNode>, t: f64, correct: bool) -> bool {
        let node = &self.d_nodes[d];
        let [g1, g2] = node.bonds.map(|h| self.bonds[h].g_node);
        let kinds = [g1, g2].map(|g| self.geometry(g).kind);
        let curve = |k: GeometryKind| k == GeometryKind::SPLINE || k == GeometryKind::PARAMETRIC;
        let spline_first = curve(kinds[0]) && kinds[1] == GeometryKind::POINT;
        let distance = node.kind == ConstraintKind::DISTANCE;
        let plain_tangent =
            node.kind == ConstraintKind::TANGENT && node.flags & 1 == 0 && node.data.flags & DATA_HELP_POINTS == 0;
        if plain_tangent && kinds == [GeometryKind::SPLINE, GeometryKind::LINE] {
            return self.spline_line_tangent_satisfied(d, t, correct);
        }
        if plain_tangent && kinds[0] == GeometryKind::LINE && curve(kinds[1]) {
            return self.line_spline_tangent_satisfied(d, t, correct);
        }
        let circle = |k: GeometryKind| matches!(k, GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE);
        let tangent_circle = node.kind == ConstraintKind::TANGENT
            && ((curve(kinds[0]) && circle(kinds[1])) || (circle(kinds[0]) && curve(kinds[1])))
            && node.flags & 1 == 0
            && node.data.flags & DATA_HELP_POINTS == 0;
        if tangent_circle {
            return self.curve_circle_tangent_satisfied(d, t, correct);
        }
        assert!(
            (node.kind == ConstraintKind::COINCIDENT || (distance && kinds.contains(&GeometryKind::PARAMETRIC)))
                && (spline_first || (kinds[0] == GeometryKind::POINT && curve(kinds[1])))
                && node.flags & 1 == 0
                && node.data.flags & DATA_HELP_POINTS == 0,
            "satisfied (0x40f150) of the d node type {} of the geometry types {} and {} comes with task B.3",
            node.kind.0,
            kinds[0].0,
            kinds[1].0
        );
        assert!(
            !distance || self.d_directed_distance(d).0 == 0,
            "satisfied (0x40f150) of a directed distance of a point and a parametric curve comes with task S.3"
        );
        let globals = self.bond_globals();
        let (first, second) = (self.satisfied_geometry(g1), self.satisfied_geometry(g2));
        let target = if distance { t } else { 0.0 };
        let corrected = correct && {
            let (corrected, _) = if spline_first {
                spline_point_correct_dimension_points(&first, &second, &node.data, target, &globals)
            } else {
                point_spline_correct_dimension_points(&first, &second, &node.data, target, &globals)
            };
            corrected != 0
        };
        let m = if corrected {
            target
        } else {
            match self.spline_point_measured_distance(&first, &second, &node.data, spline_first) {
                Some(m) => m,
                None => return false,
            }
        };
        if distance {
            // `measure_undirected_distance` (0x40a310) with a3: no circle end and not two lines, thus the root test.
            // Its result changes only the sign of m.
            let _ = super::dynamic_root::dimension_root_changed(&first, &second, &node.data, 1, globals);
        }
        let satisfied = globals.linear > (m.abs() - t.abs()).abs();
        if satisfied && distance {
            return if node.equal.is_some() {
                self.equal_distance_half_spaces_satisfied(d)
            } else {
                assert!(
                    node.data.half_spaces == [0, 0],
                    "half_space_satisfied of specified_half_spaces_satisfied (0x40efa0) comes with task S.3"
                );
                true
            };
        }
        satisfied
    }

    /// The TANGENT case of [`Self::spline_coincident_satisfied`] for the TANGENT `d` of a spline g1 and a line g2, with
    /// the value t (slot 95). O(k) in the iterations of the solves.
    ///
    /// 1. With `correct`, [`spline_line_correct_dimension_points`] with the target 0.0: a result other than 0 gives
    ///    m = 0.0.
    /// 2. Else `DCM2_dm_distance` (0x395570) calls [`spline_line_dimension_points`] again: the result 3 gives
    ///    m = |v(h2) − v(h1)|, with `vector(true)` of the two help points. The result 0 makes slot 93 give `false`, thus
    ///    the result is `false`.
    /// 3. The result is L > ||m| − |t||.
    ///
    /// # Panics
    ///
    /// For the alignment flag of the TANGENT (the test of `DCM2_dm_tangent_alignment_satisfied`, task S.3), and for
    /// the panics of the two `dimension_points` functions.
    fn spline_line_tangent_satisfied(&self, d: Id<DNode>, t: f64, correct: bool) -> bool {
        let node = &self.d_nodes[d];
        assert!(
            node.data.flags & ALIGNMENT_SPECIFIED == 0,
            "the alignment test of DCM2_dm_tangent_alignment_satisfied (0x3946a0) comes with task S.3"
        );
        let [g1, g2] = node.bonds.map(|h| self.bonds[h].g_node);
        let globals = self.bond_globals();
        let (spline, line) = (self.satisfied_geometry(g1), self.satisfied_geometry(g2));
        let m = if correct && spline_line_correct_dimension_points(&spline, &line, &node.data, 0.0, &globals).0 != 0 {
            0.0
        } else {
            let (result, h1, h2) = spline_line_dimension_points(&spline, &line, &node.data, &globals);
            if result == 0 {
                return false;
            }
            let ctx = &globals.view;
            (h2.vector(ctx.state, true) - help_parameter_point(&spline, &h1, ctx)).length()
        };
        globals.linear > (m.abs() - t.abs()).abs()
    }

    /// The TANGENT case of [`Self::spline_coincident_satisfied`] for the TANGENT `d` of a line g1 and a spline or a
    /// parametric curve g2 (the TANGENT support of a curve end of a directed distance), with the value t (slot 95): the
    /// steps of [`Self::spline_line_tangent_satisfied`] with the two ends exchanged. O(k) in the iterations of the
    /// solves.
    ///
    /// 1. With `correct`, [`line_spline_correct_dimension_points`] with the target 0.0: a result other than 0 gives
    ///    m = 0.0.
    /// 2. Else `DCM2_dm_distance` (0x395570) calls [`line_spline_dimension_points`]: the result 3 gives m = |w2 − w1|,
    ///    with w1 = `vector(true)` of the help vector of the line and w2 the point of the help parameter of the curve.
    ///    The result 0 gives `false`.
    /// 3. The result is L > ||m| − |t||.
    ///
    /// # Panics
    ///
    /// For the alignment flag of the TANGENT (task S.3), and for the panics of the two `dimension_points` functions.
    fn line_spline_tangent_satisfied(&self, d: Id<DNode>, t: f64, correct: bool) -> bool {
        let node = &self.d_nodes[d];
        assert!(
            node.data.flags & ALIGNMENT_SPECIFIED == 0,
            "the alignment test of DCM2_dm_tangent_alignment_satisfied (0x3946a0) comes with task S.3"
        );
        let [g1, g2] = node.bonds.map(|h| self.bonds[h].g_node);
        let globals = self.bond_globals();
        let (line, spline) = (self.satisfied_geometry(g1), self.satisfied_geometry(g2));
        let corrected =
            correct && line_spline_correct_dimension_points(&line, &spline, &node.data, 0.0, &globals).0 != 0;
        let m = if corrected {
            0.0
        } else {
            let (result, h1, h2) = line_spline_dimension_points(&line, &spline, &node.data, &globals);
            if result == 0 {
                return false;
            }
            let ctx = &globals.view;
            (help_parameter_point(&spline, &h2, ctx) - h1.vector(ctx.state, true)).length()
        };
        globals.linear > (m.abs() - t.abs()).abs()
    }

    /// The TANGENT case of [`Self::spline_coincident_satisfied`] for the TANGENT `d` of a spline or a parametric curve and
    /// a circle, in the two orders, with the value t (slot 95). O(k) in the iterations of the solves.
    ///
    /// Slot 93 (`measure_dimension`, 0x415ac0) of a TANGENT calls `DCM2_dm_distance` (0x395570) with the target 0.0, the
    /// circle root of the d node, and the correction
    /// ([`crate::measure::correct_points::dm_distance_with_globals`]): a correction other than 0
    /// (`DCM2_correct_dimension_points`, 0x38f3c0) gives m = 0.0, else m comes from the dimension points of the curve and
    /// the circle. A failed measure gives `false`. Then `DCM2_dm_tangent_alignment_satisfied` (0x3946a0) gives `true`
    /// with no alignment flag (+120 bit 0x40). With the flag, the test reads the help points of the measure
    /// ([`super::satisfied::tangent_alignment_satisfied`]). The result is L > ||m| − |t||, and the result of the
    /// alignment test.
    ///
    /// # Panics
    ///
    /// For the alignment flag with the help points of `DCM2_m_1d` (task S.3), and for the panics of the measure and of
    /// the alignment test.
    fn curve_circle_tangent_satisfied(&self, d: Id<DNode>, t: f64, correct: bool) -> bool {
        let node = &self.d_nodes[d];
        let [g1, g2] = node.bonds.map(|h| self.bonds[h].g_node);
        let globals = self.bond_globals();
        let (first, second) = (self.satisfied_geometry(g1), self.satisfied_geometry(g2));
        let (measured, m, help) = crate::measure::correct_points::dm_distance_with_help(
            &first,
            &second,
            &node.data,
            node.circle_roots[1],
            correct,
            0.0,
            &globals,
            self.point_tolerances(),
        );
        if !measured {
            return false;
        }
        let satisfied = globals.linear > (m.abs() - t.abs()).abs();
        if node.data.flags & ALIGNMENT_SPECIFIED == 0 {
            return satisfied;
        }
        let help = help.unwrap_or_else(|| {
            panic!(
                "the alignment test of DCM2_dm_tangent_alignment_satisfied (0x3946a0) with the help points of \
                 DCM2_m_1d comes with task S.3"
            )
        });
        let (vectors, curve) = self.alignment_help(d, [&first, &second], &help, &globals);
        let inverted = self.geometry(g2).inversion_376 & super::satisfied::INVERTED != 0;
        let aligned = super::satisfied::tangent_alignment_satisfied(
            &node.data,
            [&first, &second],
            vectors,
            curve,
            inverted,
            globals.linear,
            &globals.view,
        );
        satisfied && aligned
    }

    /// The measure of `DCM2_dm_distance` (0x395570) after a correction with the result 0, for a spline and a point in
    /// the order `spline_first`. The type of the data is 6 (a COINCIDENT), thus `DCM2_get_dimension_points` gives the
    /// two new help points h1 and h2 (also `DCM2_get_improved_dimension_points` is that function for two ends with no
    /// radius). The result 3 gives m = |v(h2) − v(h1)|, with `vector(true)` of the two help points. The result 0 (a
    /// failed turning point) is the default case of the switch: `DCM2_dm_distance` gives `false` and writes no m, thus
    /// `None`. Then slot 93 gives `false`, and `satisfied` gives `false`. O(k) in the iterations of the projection.
    ///
    /// # Panics
    ///
    /// For a result other than 3 and 0 (`LABEL_37` and the case 2, task B.3), and for the panics of the two
    /// `dimension_points` functions.
    fn spline_point_measured_distance(
        &self,
        first: &crate::construct::geometry::BondGeometry,
        second: &crate::construct::geometry::BondGeometry,
        data: &crate::model::dimension::DimensionData,
        spline_first: bool,
    ) -> Option<f64> {
        let globals = self.bond_globals();
        let ctx = &globals.view;
        let (result, v1, v2) = if spline_first {
            let (result, h1, h2) =
                crate::construct::spline_root::spline_point_dimension_points(first, second, data, &globals);
            if result == 0 {
                return None;
            }
            let v1 = crate::construct::spline_root::help_parameter_point(first, &h1, ctx);
            (result, v1, h2.vector(ctx.state, true))
        } else {
            let (result, v1, h2) =
                crate::construct::spline_root::point_spline_dimension_points(first, second, data, &globals);
            if result == 0 {
                return None;
            }
            let v2 = crate::construct::spline_root::help_parameter_point(second, &h2, ctx);
            (result, v1, v2)
        };
        assert!(
            result == 3,
            "the result {result} of DCM2_get_dimension_points in DCM2_dm_distance (0x395570) of a spline and a point \
             comes with task B.3"
        );
        Some((v2 - v1).length())
    }
}
