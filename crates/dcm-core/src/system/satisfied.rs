//! The test `satisfied` (slot 107) of the d nodes and the r nodes after a solve (task S.3, part b).
//!
//! `DCM2_idimension_system::post_solve_satisfied` (0x63b640) asks slot 107 of each solved node. The slot measures
//! the constraint in the present view and compares the measure with the value of the constraint. The tolerance is the
//! linear resolution L (manager globals +88), or the angular resolution A (+96) for an angle.
//!
//! The base `DCM2_d_node::satisfied` (0x40f150) first reads the transform of each end that has none of the type bits
//! 0xA703800 (`DCM2_geometry::transform(DCM2_transform_2d *) const`, 0x5b4480). The function writes only into a local
//! copy, thus the port does not do it. Then slot 122 (`is_a_minimum`) gives `true` at once if it is not the base
//! function. Slot 122 of the base vtable (0xdb7960) is `DCM2_v_node::is_a_minimum` (0x287540), thus the original does
//! not call it. Only `DCM2_minimum_d_node` (0x6f2670) overrides it.
//!
//! [`SatisfiedMeasure`] tells which classes the port measures. Only PATTERNED (16) and the PATTERN_VALUE r nodes
//! (27) of a circular pattern give `true` with no measure: the recorded pattern scenarios reach them, thus a panic
//! changes their stop. Each other class that no scenario reaches stops with a named panic.

use std::f64::consts::TAU;

use dcm_frustum::app::Application;

use super::System;
use super::compute::steps::{AngleStepHandler, AngleStepper};
use super::no_cache::LineRead;
use super::nodes::{DNode, GNode, RNode};
use crate::branch::{jb, jbe};
use crate::construct::bond::BondGlobals;
use crate::construct::geometry::BondGeometry;
#[cfg(doc)]
use crate::measure::correct_points::dm_distance;
use crate::measure::correct_points::{MeasureHelp, PointTolerances, dm_distance_with_globals, dm_distance_with_help};
use crate::measure::dimension_points::dm_measured_distance;
use crate::measure::geometries::geometries_midpoint;
use crate::measure::help_point::HelpPoint;
use crate::measure::residual::dm_measured_value;
use crate::measure::roots::CircleRoot;
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};

/// The bit of the dimension data flags (byte +122, 0x40) with which `DCM2_dm_distance` (0x395570) uses the help
/// points of the dimension data.
const DATA_HELP_POINTS: u32 = 0x40_0000;

/// The flag of the dimension data (+120, 0x40) with which the alignment of two lines is specified.
const PP_ALIGNMENT: u32 = 0x40;

/// The flag of the dimension data (+120, 0x10): the measured side of the alignment.
const MEASURED_SIDE: u32 = 0x10;

/// The bit of the inversion word +376 of a geometry that `DCM2_geometry::inverted` (0x6637f0) reads.
pub(super) const INVERTED: u32 = 4;

/// The type bits of an end with a help parameter in `DCM2_dm_tangent_alignment_satisfied` (0x3946a0): the curves (3
/// to 6) and their offsets (16 to 19).
const CURVE_TYPE_BITS: u32 = 0xF_0078;

/// P′ at the parameter `t` of the curve `g`: slot 61 with only the output P′, `transformed`, and the side `side`, as
/// `DCM2_dm_tangent_alignment_satisfied` (0x3946a0) calls it. A parametric curve of the application asks its evaluator
/// only for P′. O(p²) in the degree of a spline.
///
/// # Panics
///
/// For the panics of the evaluators.
fn curve_tangent_at(
    g: &BondGeometry,
    view: &crate::construct::geometry::ViewContext,
    t: f64,
    side: i32,
) -> d3u::geom::Vec2 {
    if g.kind == GeometryKind::PARAMETRIC {
        return g
            .parametric_app_evaluator(view, t, true, side, [false, true, false])
            .first;
    }
    crate::construct::spline_root::parametric_point(g, view, t, side).1
}

/// `DCM2_dm_tangent_alignment_satisfied(data, g1, g2, h1, h2, L)` (0x3946a0) of a TANGENT with the alignment flag
/// (+120 bit 0x40), for the ends g1 and g2. `vectors` are `h1.vector(true)` and `h2.vector(true)` of the help points
/// of the measure, `inverted` is `DCM2_geometry::inverted` of g2, and L is the linear resolution. O(1), plus the
/// evaluator of a curve end.
///
/// 1. u1 is the direction of a line g1 (slot 172 with `(true, true)`), or `!(c1 − v1)` (`D3U_vec2::operator!`, (y,
///    −x)) for a circle g1 (the types 2 and 12) with its centre c1 (slot 53). For a circle, L > |u1| gives `true`
///    (`comisd` with `ja`). A curve g1 (the type bits 0xF0078) gives P′ of slot 61 at its help parameter t1 with the
///    side s1 (`pn_discon_side` of the data for g1). Each other type of g1 gives `true`.
/// 2. u2 is the same for g2 with v2, t2, and s2. For a circle g2, L > |u2| gives `true`, and for two circles L > |c1 −
///    c2| also gives `true` (c1 is read again). Each other type of g2 gives `true`.
/// 3. u1 and u2 get `D3U_vec2::normalise` (0xb5f710). An inverted g2 negates u2, and so does a clear measured side bit
///    (+120 bit 0x10). The result is u1 % u2 > 0 (`seta`).
///
/// `curve` holds t and s of each end: t is `parameter(true)` of a help point with a parameter (`am_i_a_parameter`, slot
/// 10), else 0.0. The caller tests the discontinuity of a curve end with the side 2 (`DCM2_geometry::is_discon`), whose
/// path is not ported.
pub(super) fn tangent_alignment_satisfied(
    data: &crate::model::dimension::DimensionData,
    [g1, g2]: [&BondGeometry; 2],
    [v1, v2]: [d3u::geom::Vec2; 2],
    [(t1, s1), (t2, s2)]: [(f64, i32); 2],
    inverted: bool,
    linear: f64,
    view: &crate::construct::geometry::ViewContext,
) -> bool {
    use d3u::geom::Vec2;
    let perpendicular = |v: Vec2| Vec2::new(v.y, -v.x);
    let circle = |g: &BondGeometry| matches!(g.kind.0, 2 | 12);
    let curve = |g: &BondGeometry| g.type_bit() & CURVE_TYPE_BITS != 0;
    let u1 = if curve(g1) {
        curve_tangent_at(g1, view, t1, s1)
    } else if g1.kind == GeometryKind::LINE {
        g1.direction(view)
    } else if circle(g1) {
        let u = perpendicular(g1.value(view) - v1);
        if linear > u.length() {
            return true;
        }
        u
    } else {
        return true;
    };
    let u2 = if curve(g2) {
        curve_tangent_at(g2, view, t2, s2)
    } else if g2.kind == GeometryKind::LINE {
        g2.direction(view)
    } else if circle(g2) {
        let c2 = g2.value(view);
        let u = perpendicular(c2 - v2);
        if linear > u.length() || (circle(g1) && linear > (g1.value(view) - c2).length()) {
            return true;
        }
        u
    } else {
        return true;
    };
    let u1 = super::drag_compute::normalise_in_place(u1);
    let mut u2 = super::drag_compute::normalise_in_place(u2);
    if inverted {
        u2 = -u2;
    }
    if data.flags & MEASURED_SIDE == 0 {
        u2 = -u2;
    }
    u1.dot(u2) > 0.0
}

/// The measure of slot 107 that the port has for a node.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum SatisfiedMeasure {
    /// The port measures the constraint as the original does.
    Measured,
    /// The port does not measure the constraint. The result is `true` (task S.3).
    NotMeasured,
}

/// Return `true` for a circle or a fixed-radius circle.
fn is_circle(kind: GeometryKind) -> bool {
    matches!(kind, GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE)
}

impl<F: Application> System<F> {
    /// The inputs of `DCM2_dm_tangent_alignment_satisfied` (0x3946a0) from the help points `help` of the measure of
    /// the d node `d` with the ends `ends`: the vectors `vector(true)` (slot 3) of the two help points, and for each end
    /// the help parameter t and the discontinuity side s. O(1), plus the evaluators of a help parameter.
    ///
    /// 1. A help point with a parameter (`am_i_a_parameter`, slot 10) gives t = `parameter(true)` (slot 4), h1 before
    ///    h2. Else t is 0.0. Then the vectors of h1 and h2.
    /// 2. A curve end (the type bits 0xF0078) gets s = `DCM2_dimension_data::pn_discon_side(g)` (0x382930) of its end
    ///    of the data. The side 2 asks `DCM2_geometry::is_discon(t)` (0x774ae0), whose path is not ported. Each other
    ///    end gets s = 2, which the function does not read.
    ///
    /// # Panics
    ///
    /// For an offset ellipse (19) with an ellipse or an offset ellipse when the data has no help point at either end
    /// (`DCM2_dim_end::dm_get_parameters` of the decompiled line 73), for a discontinuity of a curve end (task S.3),
    /// and for the panics of the evaluators.
    pub(super) fn alignment_help(
        &self,
        d: Id<DNode>,
        ends: [&BondGeometry; 2],
        help: &MeasureHelp,
        globals: &BondGlobals,
    ) -> ([d3u::geom::Vec2; 2], [(f64, i32); 2]) {
        let kinds = ends.map(|g| g.kind.0);
        let offset_pair = matches!(kinds, [19, 3 | 19] | [3, 19]);
        assert!(
            !offset_pair || self.d_nodes[d].data.help_points != [false, false],
            "DCM2_dim_end::dm_get_parameters of an offset ellipse in DCM2_dm_tangent_alignment_satisfied (0x3946a0) \
             comes with task S.3"
        );
        let (vectors, parameters) = match help {
            MeasureHelp::Vectors(vectors) => (*vectors, [0.0; 2]),
            MeasureHelp::Points(points) => {
                let parameter = |h: &HelpPoint| match h {
                    HelpPoint::Parameter(_) => h.parameter(globals.view.state),
                    HelpPoint::Vector(_) | HelpPoint::Null => 0.0,
                };
                let parameters = [parameter(&points[0]), parameter(&points[1])];
                let vectors = [points[0].vector(ends[0], globals), points[1].vector(ends[1], globals)];
                (vectors, parameters)
            }
        };
        let mut curve = [(parameters[0], 2), (parameters[1], 2)];
        for (i, g) in ends.iter().enumerate() {
            if g.type_bit() & CURVE_TYPE_BITS == 0 {
                continue;
            }
            let side = self.pn_discon_side(d, i);
            if side == 2 {
                let node = self.d_nodes[d].bonds[i];
                assert!(
                    self.is_discon(
                        self.bonds[node].g_node,
                        "DCM2_dm_tangent_alignment_satisfied (0x3946a0)"
                    )
                    .is_none(),
                    "the discontinuity of a curve end in DCM2_dm_tangent_alignment_satisfied (0x3946a0) comes with \
                     task S.3"
                );
            }
            curve[i].1 = side;
        }
        (vectors, curve)
    }

    /// The two g nodes of the bonds of a d node (+120 and its pair +64).
    fn satisfied_ends(&self, d: Id<DNode>) -> [Id<GNode>; 2] {
        self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node)
    }

    /// The bond geometry of a g node with no read log. Each measure records the reads of a part child in the
    /// sequence of the original ([`LineRead`]), thus the readers do not record them again. O(1).
    pub(super) fn quiet_geometry(&self, g: Id<GNode>) -> BondGeometry<'_> {
        BondGeometry {
            frustum: None,
            ..self.bond_geometry(g)
        }
    }

    /// The tolerances of `DCM2_dm_distance` (0x395570) in slot 107: L (the linear resolution), the linear accuracy of
    /// the g2 globals, and the flags of the globals. O(1).
    pub(super) fn point_tolerances(&self) -> PointTolerances {
        let globals = self.bond_globals();
        PointTolerances {
            linear: self.globals.resolutions.linear,
            accuracy: globals.accuracy,
            prepare_undone: self.globals.prepare_undone,
            circle_help_points: globals.circle_help_points,
        }
    }

    /// The value of a point or a line in the present view, as [`Self::view_value`], with no read log. O(1).
    ///
    /// # Panics
    ///
    /// For a geometry that is not a point or a line.
    fn quiet_value(&self, g: Id<GNode>) -> GeometryValue {
        let view = self.bond_globals().view;
        let geometry = self.quiet_geometry(g);
        match geometry.kind {
            GeometryKind::POINT => GeometryValue::Point {
                position: geometry.value(&view),
            },
            GeometryKind::LINE => GeometryValue::Line {
                point: geometry.line_base_point(&view),
                direction: geometry.line_direction(&view, true, true),
            },
            kind => panic!(
                "the value of the geometry type {} in satisfied (0x40f150) is not a point or a line",
                kind.0
            ),
        }
    }

    /// The case 16 (PATTERNED) of `DCM2_d_node::satisfied` (0x40f150, decompiled lines 1344 thru 1386) for the d node
    /// `d`. O(1).
    ///
    /// 1. A first end of the types 4 thru 6, or a first end whose g node data slot 12 is not the base `offset_node`,
    ///    goes to `parametric_pattern_satisfied` (LABEL_61). The port has no other data class.
    /// 2. `DCM2_geometries_patterned` (0x5c1c20, [`Self::geometries_patterned`]) of the geometries of the first bond
    ///    (+120) and of its pair (+64), the pattern (slot 290), the multiplier m (slot 23 of the data,
    ///    `pattern_multiplier()`, the cached m), and the linear and the angular resolutions.
    /// 3. A `true` result goes to LABEL_65: with the data flag 0x40 (alignment specified),
    ///    `DCM2_check_alignment_against_bit_1_of_root` gives the result. Else the result is `true`.
    ///
    /// # Panics
    ///
    /// For a parametric first end and for the data flag 0x40 (task S.3), and for the panics of
    /// [`Self::geometries_patterned`].
    fn patterned_satisfied(&self, d: Id<DNode>) -> bool {
        let first = self.d_nodes[d].bonds[0];
        let pair = self.bonds[first]
            .pair
            .expect("a bond of a d node has the other bond (+64)");
        let (g1, g2) = (self.bonds[first].g_node, self.bonds[pair].g_node);
        assert!(
            !matches!(self.geometry(g1).kind.0, 4..=6),
            "parametric_pattern_satisfied in satisfied (0x40f150) of a PATTERNED comes with task S.3"
        );
        let pattern = self.patterned_d(d).expect("a PATTERNED d node").pattern;
        let m = self.signed_pattern_multiplier(d, g1, g2);
        if !self.geometries_patterned(g1, g2, pattern, m).0 {
            return false;
        }
        assert!(
            self.d_nodes[d].data.flags & crate::model::dimension::flags::ALIGNMENT_SPECIFIED == 0,
            "DCM2_check_alignment_against_bit_1_of_root in satisfied (0x40f150) of a PATTERNED comes with task S.3"
        );
        true
    }

    /// Tell if the port measures slot 107 of a d node. O(1).
    ///
    /// The port measures DISTANCE (0), ANGLE (1), CONCENTRIC (2), PARALLEL (4), PERPENDICULAR (5), COINCIDENT (6),
    /// TANGENT (7), SYMMETRIC (9), EQUAL_RADIUS (12), EQUAL_MAJOR_RADIUS (44), EQUAL_MINOR_RADIUS (45),
    /// EQUAL_DISTANCE (13), MIDPOINT (14), DEPENDENCE (15),
    /// SIMPLE_DEPENDENCE (24), CURVE_LENGTH (25, `curve_length_satisfied`), PATTERNED_2D (26) of two points, EQUAL_RELATIVE_TRANSFORM (30,
    /// [`Self::equal_relative_transform_satisfied`]), the star d nodes of a symmetry star (40 and 41, [`Self::symmetry_star_satisfied`]), the
    /// pattern d node of a pattern star (42, [`Self::pattern_star_satisfied`]), DIRECTED_DISTANCE (43,
    /// [`Self::directed_vector_satisfied`]), PARAMETER_VALUE (46), the star d nodes
    /// of a midpoint star (47 and 48, [`Self::midstar_satisfied`]), PATT2D_EQ_LINK (63), and RESOLVING_DEPENDENCE (66).
    ///
    /// A PATTERNED (16) gives [`SatisfiedMeasure::NotMeasured`]: slot 107 measures it with its own case
    /// (`patterned_satisfied`, with `DCM2_geometries_patterned`), and the other readers of this function keep their
    /// paths for it.
    ///
    /// # Panics
    ///
    /// For a type that the scenarios do not reach (task S.3).
    #[must_use]
    pub fn d_satisfied_measure(&self, d: Id<DNode>) -> SatisfiedMeasure {
        let kind = self.d_nodes[d].kind.0;
        match kind {
            0 | 1 | 2 | 4 | 5 | 6 | 7 | 9 | 12 | 13 | 14 | 15 | 18 | 24 | 25 | 26 | 30 | 40 | 41 | 42 | 43 | 44
            | 45 | 46 | 47 | 48 | 63 | 66 => SatisfiedMeasure::Measured,
            16 => SatisfiedMeasure::NotMeasured,
            _ => panic!("satisfied (slot 107, 0x40f150) of the d node type {kind} comes with task S.3"),
        }
    }

    /// `satisfied(0, 0, false)` (slot 107) of a d node: `true` if the constraint is satisfied in the present view.
    /// O(1).
    ///
    /// SYMMETRIC uses [`Self::symmetric_satisfied`] (0x401960), and EQUAL_DISTANCE uses
    /// [`Self::equal_distance_satisfied`] (0x462f00). PARAMETER_VALUE and a COINCIDENT with a spline end use the cases of
    /// the module `spline_satisfied`. The other types use the base function (0x40f150):
    ///
    /// | Type | Measure m | Result |
    /// |---|---|---|
    /// | ANGLE | `DCM2_dm_measured_value` of the two lines | r = \|m − t\|, A > \|r − trunc(r/2π + 0.5)·2π\| |
    /// | CONCENTRIC | the length of c1 − c2 | L > m |
    /// | PARALLEL | \|d1 × d2\| | A > m, then slot 183 |
    /// | PERPENDICULAR | \|d1 · d2\| | A > m, then slot 183 |
    /// | EQUAL_RADIUS | \|r1 − r2\| | L > m |
    /// | EQUAL_MAJOR_RADIUS, EQUAL_MINOR_RADIUS | \|a1 − a2\|, \|b1 − b2\| (slots 57 and 58) | L > m |
    /// | DISTANCE, COINCIDENT, TANGENT | refer to [`Self::distance_satisfied`] | L > \|\|m\| − \|t\|\| |
    /// | MIDPOINT | [`geometries_midpoint`] of g1, g2, and g3 (+320) | the result |
    ///
    /// t is the value of slot 95 ([`Self::solved_value`]). Each compare is `comisd` with `seta`: a NaN gives
    /// `false`. A PATTERNED uses the case 16 (`patterned_satisfied`). A COINCIDENT with the bit 0
    /// of +296 (an identity) uses the identity test of `measure_dimension` (`identity_coincident_satisfied`).
    ///
    /// A PATT2D_EQ_LINK (63) is a plain d node (the vtable 0xdb7590, measured with `gdb` in `p4_pattern_2d`). After
    /// the test of the handler (+288), the reads of the transforms, and the reads of the discontinuity sides of the
    /// data (slot 11 of the data), `cmp r15d, 3Fh` with `jz` (0x40f270) gives the result `true` with no measure.
    /// After the same steps, the switch of the types 6 thru 65 (the decompiled line 1341) gives `true` with no measure
    /// for a DEPENDENCE (15) and a SIMPLE_DEPENDENCE (24) (the decompiled lines 1341 and 1342).
    ///
    /// # Panics
    ///
    /// For a d node with an equal handler (+288) that is not an internal distance, for a specified half space of an
    /// internal distance, with the bit 0 of +296 (no help points, and the parametric coincident), with a specified
    /// pp alignment, and for the panics of [`Self::d_satisfied_measure`] and [`Self::distance_satisfied`] (task S.3).
    #[must_use]
    pub fn d_node_satisfied(&self, d: Id<DNode>) -> bool {
        self.d_node_satisfied_option(d, 0)
    }

    /// `satisfied(option, 0, false)` (slot 107) of a d node, as [`Self::d_node_satisfied`] for the option 0.
    /// O(1).
    ///
    /// The option goes only into slot 93 (`measure_dimension`, 0x415ac0) as its argument a2 = `option != 1`
    /// (decompiled lines 410 and 560 of 0x40f150). A DISTANCE (`measure_undirected_distance`, 0x40a310), a COINCIDENT
    /// with no bit 0 of +296, and a TANGENT give a2 to `DCM2_dm_distance` (0x395570) as `correct`: with the option 1,
    /// the dimension points get no correction for the target. `set_depth_numbers_from_driving` (0x639300) uses the
    /// option 1.
    ///
    /// An internal distance of an EQUAL_DISTANCE has an equal distance handler at +288. Slot 6 of the handler
    /// (`equal_derivative_handler`, 0x471340 of `DCM2_equal_dimension_handler`) gives null, thus `satisfied` does not
    /// go to `DCM2_equal_derivative_handler::satisfied` (0x470c00), and the internal distance is measured as a
    /// DISTANCE. Its value t is the size of the handler (refer to [`Self::solved_value`]), and
    /// `DCM2_equal_distance_handler::half_spaces_satisfied` (0x46f230) replaces `specified_half_spaces_satisfied`.
    /// Measured with `gdb` (the measure m and t at 0x4114a3, and the result) in the CAD models of the seeds 13072,
    /// 154, 2173, and 205: the bits of m and t and the 86 results agree.
    ///
    /// # Panics
    ///
    /// As [`Self::d_node_satisfied`]. Also for the option 1 with a directed distance (a2 goes into slot 167 of the
    /// directed object, +272): task S.3.
    #[must_use]
    pub fn d_node_satisfied_option(&self, d: Id<DNode>, option: i32) -> bool {
        let node = &self.d_nodes[d];
        if node.kind == ConstraintKind::EQUAL_T {
            return self.equal_t_satisfied(d);
        }
        if node.kind == ConstraintKind::T_VALUE && self.star_of_d(d).is_some() {
            // Slot 107 of `DCM2_t_star_d_node` (0xb2d620).
            return self.t_star_satisfied(d);
        }
        if node.ted.is_some() {
            // Slot 107 of `DCM2_ted_d_node` (0xaf35c0).
            return self.ted_d_satisfied(d);
        }
        if let Some(star) = self.ted_star_of(d) {
            // Slot 107 of `DCM2_ted_star_d_node` (0xaf3a00).
            return self.ted_star_satisfied(star);
        }
        if node
            .t_d
            .is_some_and(|class| class.kind == super::t_nodes::TDKind::EqualDerivative)
        {
            // Slot 107 of `DCM2_t_equal_derivative_d_node` (0xaf4b10).
            return self.t_equal_derivative_satisfied(d);
        }
        if node
            .t_d
            .is_some_and(|class| class.kind == super::t_nodes::TDKind::CurveLength)
        {
            // Slot 107 of `DCM2_t_curve_length_d_node` (0xaf2220).
            return self.t_curve_length_satisfied(d);
        }
        if let Some(origin) = self.tcl_star_origin(d) {
            // Slot 107 of `DCM2_tcl_star_d_node` (0xaec210).
            return self.t_curve_length_satisfied(origin);
        }
        // Decompiled lines 324 thru 328: after the handler +288 and the transforms of the two ends, slot 122
        // (`is_a_minimum`, 0x6f2670 of a `DCM2_minimum_d_node`) goes to LABEL_20, the result `true`. Measured with `gdb`
        // in the CAD model 1168: the minimum d node of a last chance after `minimise` gives 1.
        if self.is_pgm_spoke(d) {
            // Slot 107 of a `DCM2_pgm_loop_spoke_d_node` (0x841660) gives 1.
            return true;
        }
        if self.is_normal_d(d) {
            // Slot 107 of a `DCM2_normal_d_node` (0x741280) does not call the base function.
            return self.normal_satisfied(d, option);
        }
        if self.is_external_equal_d(d) {
            // Slot 107 of a `DCM2_external_equal_d_node` (0x4bf0d0) does not read the option.
            return self.external_equal_satisfied(d);
        }
        if self.p_nodes.equal_parameters.contains_key(&d) {
            // Slot 107 of a `DCM2_equal_parameter_d_node` (0x466d30) does not read the option.
            return self.equal_parameter_d_satisfied(d);
        }
        // Decompiled lines 260 thru 265: a handler (+288) with slot 6 (`equal_derivative_handler`) gives its own
        // `satisfied` (0x470c00).
        if self.an_internal_equal_derivative(d) {
            return self.equal_derivative_handler_satisfied(d, option);
        }
        if node.equal.is_none() && self.is_a_minimum(d) {
            return true;
        }
        if node.kind == crate::model::kinds::ConstraintKind::EQUAL_DIRECTION && node.equal_derivative.is_some() {
            return self.equal_direction_satisfied(d);
        }
        if node.kind == crate::model::kinds::ConstraintKind::EQUAL_CURVATURE && node.equal_derivative.is_some() {
            return self.equal_curvature_satisfied(d);
        }
        if node.kind.0 == 36 && node.equal_derivative.is_some() {
            return self.equal_curvature_derivative_satisfied(d);
        }
        if matches!(node.kind.0, 21 | 22) && node.equal_derivative.is_some() {
            return self.equal_derivative_vector_satisfied(d);
        }
        match node.kind.0 {
            // Slot 107 of a `DCM2_symmetric_d_node` (0x40f150 case 9): the geometries record the reads of a part child
            // in the sequence of `DCM2_geometries_symmetric`. Measured with `gdb` in `cad_9912_30` (the evaluate of
            // the step 421, `post_solve_satisfied`): two lines with the part child as the second geometry, whose
            // reflection `DCM2_line::DCM2_line` (0x5c9ce0) reads the base point, then the direction.
            9 => return self.symmetric_satisfied(d),
            13 | 46 => {
                self.assert_no_satisfied_reads(d);
                return match node.kind.0 {
                    13 => self.equal_distance_satisfied_option(d, option),
                    _ => self.parameter_value_satisfied(d),
                };
            }
            31 if self.is_arc_length(d) => {
                assert!(
                    node.equal.is_none(),
                    "satisfied (0x40f150) of an arc length d node with a handler at +288 comes with task S.3"
                );
                return self.arc_length_satisfied(d);
            }
            // A RESOLVING_DEPENDENCE (66) is in the mask 0x4E81 of the types 66 thru 80 (0x40f1ab), which goes to the
            // result `true` with no measure.
            15 | 24 | 63 | 66 => {
                assert!(
                    node.equal.is_none(),
                    "satisfied (0x40f150) of the d node type {} with a handler at +288 comes with task S.3",
                    node.kind.0
                );
                return true;
            }
            40 | 41 => {
                // The cases 40 and 41 (decompiled lines 1466 thru 1564) are in the same switch as the case 42: the
                // option, a2, and a3 have no effect.
                assert!(
                    node.equal.is_none(),
                    "satisfied (0x40f150) of a symmetry star d node with a handler at +288 comes with task S.3"
                );
                return self.symmetry_star_satisfied(d);
            }
            43 => {
                assert!(
                    node.equal.is_none(),
                    "satisfied (0x40f150) of a DIRECTED_DISTANCE d node with a handler at +288 comes with task S.3"
                );
                return self.directed_vector_satisfied(d);
            }
            25 => {
                assert!(
                    node.equal.is_none(),
                    "satisfied (0x40f150) of a curve length d node with a handler at +288 comes with task S.3"
                );
                return self.curve_length_satisfied(d);
            }
            42 => {
                // The case 42 (decompiled line 1565) is in the first switch: the option, a2, and a3 have no effect.
                assert!(
                    node.equal.is_none(),
                    "satisfied (0x40f150) of a pattern d node with a handler at +288 comes with task S.3"
                );
                return self.pattern_star_satisfied(d);
            }
            30 => {
                assert!(
                    node.equal.is_none(),
                    "satisfied (0x40f150) of an EQUAL_RELATIVE_TRANSFORM d node with a handler at +288 comes with task \
                     S.3"
                );
                return self.equal_relative_transform_satisfied(d);
            }
            47 | 48 => {
                // The cases 47 and 48 (decompiled lines 609 and 1649) go to LABEL_18 and LABEL_48 with the three ends of
                // the star: the option, a2, and a3 have no effect.
                assert!(
                    node.equal.is_none(),
                    "satisfied (0x40f150) of a midstar d node with a handler at +288 comes with task S.3"
                );
                return self.midstar_satisfied(d);
            }
            _ => {}
        }
        if self.d_satisfied_measure(d) == SatisfiedMeasure::NotMeasured {
            self.assert_no_satisfied_reads(d);
            // The case 16 measures each PATTERNED (decompiled lines 1344 thru 1386). Measured with `gdb`: in the CAD
            // model of the seed 1942, a PATTERNED of a partly over-defined subdiagram, and in the CAD model of the
            // seed 19499 (size 30), a PATTERNED that is not satisfied after an evaluate. `post_solve_satisfied` gives
            // each the status 8. A circular pattern uses slots 179 and 180 of `DCM2_circular_pattern` (0x5be9a0 and
            // 0x5c4d60). Measured with `gdb` in the `matrix` session of the seed 2550: after the second solve, the six
            // PATTERNED d nodes of a circular pattern of points and its PATTERN_VALUE get the status 8, and
            // `DCM2_g_node::not_changed` of `post_solve_satisfied` gives the points the status 10.
            return self.patterned_satisfied(d);
        }
        // The handler +288 of an internal distance is a `DCM2_equal_distance_handler`: its slot 6 gives null (refer to
        // the doc). Measured with `gdb` in the CAD models of the seeds 1031 (`failing_constraints`) and 13072.
        assert!(
            node.equal.is_none() || self.an_internal_equal_distance(d),
            "satisfied (0x40f150) of a d node with an equal handler at +288 that is not an internal distance comes with \
             task S.3"
        );
        assert!(
            node.flags & 1 == 0 || node.kind == ConstraintKind::COINCIDENT,
            "satisfied (0x40f150) of a d node with the bit 0 of +296 that is not a COINCIDENT comes with task S.3"
        );
        if !matches!(node.kind.0, 0 | 1 | 4..=7) {
            self.assert_no_satisfied_reads(d);
        }
        if node.flags & 1 != 0 {
            // Case 6 (0x40f150, decompiled line 1302): the bit 0 with a first end of the type 4, 5, or 6, or a second
            // end of the type 4, goes to `parametric_coincident_satisfied`.
            let [k1, k2] = self.satisfied_ends(d).map(|g| self.geometry(g).kind.0);
            assert!(
                !(matches!(k1, 4..=6) || k2 == 4),
                "DCM2_d_node::parametric_coincident_satisfied (0x40aa70) comes with task S.3"
            );
            return self.identity_coincident_satisfied(d);
        }
        if node.kind == ConstraintKind::PATTERNED_2D {
            return self.patterned_2d_satisfied(d);
        }
        let view = self.bond_globals().view;
        let (linear, angular) = (self.globals.resolutions.linear, self.globals.resolutions.angular);
        let [g1, g2] = self.satisfied_ends(d).map(|g| self.quiet_geometry(g));
        if node.kind == ConstraintKind::MIDPOINT {
            // Slot 175 of the vtable is `DCM2_midpoint_d_node::midpoint`, which reads +320 (measured with `gdb`). The
            // original also asks slot 95, but it does not use the value.
            let g3 = node.extra[0].expect("a MIDPOINT d node keeps its midpoint at +320 (slot 175)");
            assert!(
                !self.geometry(g3).frustum_reads,
                "the reads of the midpoint g3 with no cache in satisfied (0x40f150) are not measured: task K.3"
            );
            return geometries_midpoint(&g1, &g2, &self.quiet_geometry(g3), linear, &view);
        }
        let t = self.solved_value(d);
        match node.kind.0 {
            1 => {
                // Slot 93 (`measure_dimension`, the case 1 at 0x415fe0) calls `DCM2_dm_measured_value(ANGLE, g1, g2)`:
                // the direction of g1, then of g2 ([`Self::measured_value_reads`]).
                let [e1, e2] = self.satisfied_ends(d);
                self.measured_value_reads(ConstraintKind::ANGLE, e1, e2);
                let [v1, v2] = [e1, e2].map(|g| self.quiet_value(g));
                let m = dm_measured_value(ConstraintKind::ANGLE, &v1, &v2, angular)
                    .expect("DCM2_dm_measured_value of two lines with ANGLE has a value");
                let r = (m - t).abs();
                angular > (r - d3u::maths::trunc(r / TAU + 0.5) * TAU).abs()
            }
            2 => linear > (g1.value(&view) - g2.value(&view)).length(),
            4 | 5 => {
                // Slot 93 (`measure_dimension`, 0x415ac0) reads slot 172 (`direction(true, true)`) of g1, then g2 for a
                // PARALLEL, and of g2, then g1 for a PERPENDICULAR. Measured with `gdb` in `cad_9803_30`: the
                // PARALLEL of a line and a part child reads the direction of the part child one time (0x415e70).
                let [e1, e2] = self.satisfied_ends(d);
                let order = if node.kind.0 == 4 { [e1, e2] } else { [e2, e1] };
                for g in order {
                    self.record_line_reads(g, &[LineRead::Direction]);
                }
                // Slot 172 (`direction(true, true)`): slot 52 of a line, slot 94 of a linear pattern (the internal
                // PARALLEL of a pattern node, `passify_unusable_dimensions`).
                let (d1, d2) = (g1.direction(&view), g2.direction(&view));
                let m = if node.kind.0 == 4 {
                    d1.cross(d2).abs()
                } else {
                    d1.dot(d2).abs()
                };
                // `comisd A, m` with `jbe` to the result 0 (0x40f8e1): a NaN gives `false`.
                if jbe(angular, m) {
                    return false;
                }
                self.pp_alignment_satisfied(d)
            }
            12 => linear > (g1.radius(&view) - g2.radius(&view)).abs(),
            // `measure_dimension` (0x415c38 and 0x416130): |slot 57 of g1 − slot 57 of g2| for an EQUAL_MAJOR_RADIUS,
            // and the same with slot 58 for an EQUAL_MINOR_RADIUS, each with `true`.
            44 => linear > (g1.ellipse_major_radius(&view, true) - g2.ellipse_major_radius(&view, true)).abs(),
            45 => linear > (g1.ellipse_minor_radius(&view, true) - g2.ellipse_minor_radius(&view, true)).abs(),
            _ => self.distance_satisfied_correct(d, t, option != 1),
        }
    }

    /// The case 43 (DIRECTED_DISTANCE) of `DCM2_d_node::satisfied` (0x40f150, decompiled line 940). O(1).
    ///
    /// The type goes through LABEL_15 (g1 is the bond +120 and g2 its pair) to LABEL_18, which calls slot 95
    /// ([`Self::solved_value`]) and does not use the value. Then m = `DCM2_dm_measured_vector(g2, g1)` (0x38b020):
    /// slot 169 (`value(true)`) of g2, then of g1, and m = g1 − g2. v is slot 157 (`directed_vector(true)`,
    /// [`Self::d_directed_vector`]): (0, 0) for a plain d node (0x3fefb0), and the measured vector of the active member
    /// for a renormalised d node (0x3ffcc0). The result is L > |m − v| (`comisd` with `seta`: a NaN gives `false`).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::solved_value`].
    #[must_use]
    pub fn directed_vector_satisfied(&self, d: Id<DNode>) -> bool {
        let _ = self.solved_value(d);
        let [g1, g2] = self.satisfied_ends(d);
        let view = self.bond_globals().view;
        let p2 = self.bond_geometry(g2).value(&view);
        let m = self.bond_geometry(g1).value(&view) - p2;
        let v = self.d_directed_vector(d, true);
        self.globals.resolutions.linear > (m - v).length()
    }

    /// The case 6 of `DCM2_d_node::satisfied` (0x40f150) for a COINCIDENT `d` with the bit 0 of +296 (an identity:
    /// `initialise_d_node` gives it to a COINCIDENT of two points, and the IDENTICAL of `make_constraint` to its
    /// COINCIDENT), whose ends are not of the parametric case. O(1).
    ///
    /// Slot 268 of the two ends (`DCM2_g_node::equal_scalar`, measured) is null, thus the case goes to the default
    /// case (decompiled line 1287): the bit 0 gives no help points. Slot 93 (`measure_dimension`, 0x415ac0) tests the
    /// offset bit (+296 bit 2) first. Then the case 6 with the bit 0 does not call `DCM2_dm_distance`: m is 0 if
    /// `DCM2_geometry::identical(g1, g2, L, A, false)` (0x5c35e0) is `true`, else L + L. The result is L > ||m| − |t||,
    /// with t the value of slot 95, and the directed distance (`DCM2_d_node::directed_distance`) must be 0.
    ///
    /// Measured with `gdb` in `cad_14671_30` (the 11 calls `satisfied(1, 0, false)` of `passify_unusable_dimensions`,
    /// 0x6305b0, from `post_process_bf_bonds`): the COINCIDENT d nodes of IDENTICAL circles (the type 2, +296 is
    /// 0x101) call slot 93 (0x40f602) and `identical` (0x4161a0), with no call of `DCM2_dm_distance`. The result of
    /// `satisfied` is the result of `identical` (0 one time, 1 ten times). The path of the points and of the lines is
    /// from reading.
    ///
    /// # Panics
    ///
    /// For an end that is not a point, a line, or a circle (an equal scalar has a slot 268 that is not null), for the
    /// offset bit (`measure_offset_dimension`, 0x409e80), and for a directed distance: task S.3.
    fn identity_coincident_satisfied(&self, d: Id<DNode>) -> bool {
        let ends = self.satisfied_ends(d);
        assert!(
            ends.iter().all(|&g| matches!(self.geometry(g).kind.0, 0 | 1 | 2 | 12)),
            "satisfied (0x40f150) of an identity COINCIDENT with an end that is not a point, a line, or a circle \
             comes with task S.3"
        );
        assert!(
            self.d_nodes[d].flags & 4 == 0,
            "measure_dimension (0x415ac0) of an identity COINCIDENT with the offset bit (+296 bit 2) comes with task \
             S.3"
        );
        assert!(
            self.d_directed_distance(d).0 == 0,
            "satisfied (0x40f150) of an identity COINCIDENT with a directed distance comes with task S.3"
        );
        let view = self.bond_globals().view;
        let (linear, angular) = (self.globals.resolutions.linear, self.globals.resolutions.angular);
        let t = self.solved_value(d);
        // The readers of `BondGeometry` record the reads of a part child in the sequence of `identical`: for two lines
        // the direction of g2, the direction of g1, the base point of g1, then the direction and the base point of g2
        // (`DCM2_gm_distance_to_point`). Measured with `gdb` in the generated model of the seed 555 (the profile `cad`,
        // `passify_unusable_dimensions` of `post_process_bf_bonds`): g1 is the part child, and it reads its direction
        // (0x5c012c), then its base point (0x5c3f2d).
        let [g1, g2] = ends.map(|g| self.bond_geometry(g));
        let m = if crate::construct::identical::identical(&g1, &g2, linear, angular, false, &view) {
            0.0
        } else {
            linear + linear
        };
        linear > (m.abs() - t.abs()).abs()
    }

    /// The constructor of `DCM2_angle_step_handler` (0x9d4f60) that `make_angle_handler` (0x9d50a0) calls: the
    /// steppers and the step count (+16). `None` if the handler has no stepper, thus `is_needed` (slot 2, 0x9d0610)
    /// is `false`. The caller sets the apply-transforms state 0 first. O(n) in the d nodes of the two lists.
    ///
    /// 1. The help point count of the global data (+2400, its +124) must not be 0. Only `DCM2_d_node::activate`
    ///    (0x414b30) adds to it (`n_help_points` of the d node, measured with a `gdb` watchpoint), and `zero` clears
    ///    it. The port gives the sum of the help objects of the d nodes of the two lists.
    /// 2. `find_angles` (0x9d4d20) on the dimension list (+104), then on the system dimension list (+144): an ANGLE
    ///    with no variable (`DCM2_v_node::variable_g`), its value t (slot 95, [`Self::solved_value`]), and the measure
    ///    m (slot 93, [`Self::angle_measure`]). If d = |t − `map_into_range(m, t − π, t + π)`| is π/4 or more (the
    ///    double +24 of the handler, 0x3FE921FB54442D18), the ANGLE gets a stepper, and the step count becomes the
    ///    maximum of the count and `(int) ceil(d / (π/4))` (`roundsd` with the mode 10).
    ///
    /// The steppers are in the sequence of the two lists: `find_angles` pushes the ANGLEs onto a stack, the constructor
    /// pops them and pushes each stepper onto the stack of the handler, and the handler reads its stack from the top.
    /// The constructor of each stepper (`DCM2_angle_stepper`, 0x9d3de0) also measures the ANGLE and makes its mode. The
    /// janitor of `compute_resolved` does these steps again (`initialise_for_compute`) before a reader, thus the port
    /// does them only there.
    ///
    /// Measured with `gdb` in the generated model of the seed 1528 (the profile `comsol`): in the fifteenth solve, the
    /// handler has one stepper and the step count 2 (+16), the help point count is 5, and `compute_resolved`
    /// (0x64c890) calls `compute_in_steps` (0x64c620), which runs `do_the_compute` two times.
    ///
    /// # Panics
    ///
    /// For an ANGLE with an end that is not a line (refer to [`Self::angle_measure`]).
    pub(crate) fn angle_step_handler(&self, p: Id<super::Partition>) -> Option<AngleStepHandler> {
        let lists = [self.partitions[p].dimensions, self.partitions[p].system_dimensions];
        let ds: Vec<Id<DNode>> = lists
            .into_iter()
            .flat_map(|l| crate::model::list::nodes_of(&self.d_nodes, &self.d_lists, l))
            .collect();
        let help: usize = ds
            .iter()
            .map(|&d| {
                let data = &self.d_nodes[d].data;
                (0..2)
                    .filter(|&i| data.parameters[i].is_some() || data.vectors[i].is_some())
                    .count()
            })
            .sum();
        if help == 0 {
            return None;
        }
        let pi = std::f64::consts::PI;
        let mut handler = AngleStepHandler::default();
        for d in ds {
            if self.d_nodes[d].kind != ConstraintKind::ANGLE || self.dimension_has_variable(d) {
                continue;
            }
            let t = self.solved_value(d);
            let Some(m) = self.angle_measure(d) else {
                continue;
            };
            let mapped = super::patterns::map_into_range(m, t - pi, t + pi);
            let change = (t - mapped).abs();
            if jb(change, std::f64::consts::FRAC_PI_4) {
                continue;
            }
            let n = super::jiggle::cvttsd2si((change / std::f64::consts::FRAC_PI_4).ceil());
            handler.n_steps = handler.n_steps.max(n);
            handler.steppers.push(AngleStepper::new(d));
        }
        (!handler.steppers.is_empty()).then_some(handler)
    }

    /// The measure of an ANGLE for the angle steps: `DCM2_d_node::measured_value(&m, true, …)` (d node slot 93) of
    /// `find_angles` (0x9d4d20) and of `DCM2_dimension_stepper_base::initialise` (0x9d2ae0). `None` if the slot gives
    /// `false`. O(1).
    ///
    /// The port measures m with `DCM2_dm_measured_value` of the two lines in the present view, as the ANGLE case of
    /// `satisfied`. A part child (or a copy of a part child) at an end records the reads of `DCM2_dm_measured_value`
    /// ([`Self::measured_value_reads`]): slot 172 of g1, then of g2.
    ///
    /// Measured with `gdb` in the CAD model of the seed 14483 (size 30): in `find_angles` of two renormalised ANGLEs,
    /// each `measure_dimension` (0x415ac0) reads the direction of its end that is a part child (or a copy of it) after
    /// the read of `solved_value`.
    ///
    /// An ellipse end takes the same path in the original: `DCM2_dm_measured_value` reads the direction of slot 172 of
    /// each end, and the direction of an ellipse is its major axis (`DCM2_ellipse::direction`, 0x43ed80). The port
    /// measures it the same way ([`crate::measure::residual::measured_angle`]), but the `matrix` sessions of the seeds
    /// 3150 and 4920 (size 40) then differ later in `DCM_constraint_balance` (32 against 34, and 86 against 87
    /// unknowns: task C.1qb, cause not found). Thus an ellipse end stays a named stop.
    ///
    /// # Panics
    ///
    /// For an ANGLE with an end that is not a line (task S.2).
    pub(crate) fn angle_measure(&self, d: Id<DNode>) -> Option<f64> {
        let ends = self.satisfied_ends(d);
        assert!(
            ends.iter().all(|&g| self.geometry(g).kind == GeometryKind::LINE),
            "the measure (slot 93) of an ANGLE with an end that is not a line in find_angles (0x9d4d20) comes with \
             task S.2"
        );
        self.measured_value_reads(ConstraintKind::ANGLE, ends[0], ends[1]);
        let view = self.bond_globals().view;
        let [d1, d2] = ends.map(|g| self.quiet_geometry(g).direction(&view));
        Some(crate::measure::residual::measured_angle(d1, d2))
    }

    /// The DISTANCE (0), COINCIDENT (6), and TANGENT (7) part of `DCM2_d_node::satisfied` (0x40f150). O(1).
    ///
    /// Slot 93 (`measure_dimension`, 0x415ac0) measures m. A DISTANCE goes through `measure_undirected_distance`
    /// (0x40a310) to `DCM2_dm_distance` (0x395570) with the target t (the result of slot 95). A COINCIDENT and a
    /// TANGENT go directly to `DCM2_dm_distance` with the target 0.0 (`pxor xmm0` at 0x415f29). A TANGENT first
    /// tests the chain of the directed distances at d node +272: the port has no such chain. The sign of m has no
    /// effect on the result.
    ///
    /// - Each end: [`dm_distance_with_globals`] of the two bond geometries. The circle root 0 with no help point, and
    ///   two lines, go to `DCM2_m_1d` (0xb23d60). The other roots use the dimension points with the correction. The
    ///   tolerances are L and the linear accuracy of the g2 globals. A flag `false` gives the result `false`.
    /// - A d node of an offset tree (+296 bit 2) that is not an angle: `measure_offset_dimension` (0x409e80,
    ///   [`Self::measure_offset_dimension`]) with the flag `true`.
    ///
    /// Then a DISTANCE with a circle and a minimum-distance root asks `verify_min_dist_satisfied` (0x40a650):
    /// L > ||m| − |`DCM2_dm_measured_distance`(root, g1, g2, true)||. The result is L > ||m| − |t||. A DISTANCE that
    /// is not between two points also asks `specified_half_spaces_satisfied` (0x40efa0), which gives `true` with no
    /// specified half space. A TANGENT also asks `DCM2_dm_tangent_alignment_satisfied` (0x3946a0), which gives `true`
    /// with no alignment flag (+120 bit 0x40). With the flag, the measure keeps its help points
    /// ([`dm_distance_with_help`]), and the result needs the alignment test (`tangent_alignment_satisfied`) too.
    ///
    /// # Panics
    ///
    /// - For an angle or a directed distance of an offset tree, a directed distance, the readout bit of the dimension data (bit 0x40 of +122) with
    ///   no circle end or with an ellipse end, a specified half space, and the alignment flag of a TANGENT of an
    ///   offset tree, of a curve end, or with `DCM2_m_1d` (task S.3).
    /// - For the panics of [`dm_distance`], for example a circle with the root 0 (task N.3).
    #[must_use]
    pub fn distance_satisfied(&self, d: Id<DNode>, t: f64) -> bool {
        self.distance_satisfied_correct(d, t, true)
    }

    /// [`Self::distance_satisfied`] with the argument a2 of slot 93: `correct` is `option != 1` of slot 107, the
    /// argument `correct` of [`dm_distance`]. O(1).
    ///
    /// # Panics
    ///
    /// As [`Self::distance_satisfied`].
    fn distance_satisfied_correct(&self, d: Id<DNode>, t: f64, correct: bool) -> bool {
        let node = &self.d_nodes[d];
        if node.kind == ConstraintKind::DISTANCE && self.split_nodes.renormalised.contains_key(&d) {
            return self.renormalised_distance_satisfied(d, t);
        }
        if node.flags & 4 == 0 && node.data.flags & DATA_HELP_POINTS == 0 && self.d_directed_distance(d).0 != 0 {
            // `measure_directed_distance` (0x4157f0) gives a2 (`correct`) only to slot 167 of the directed d node,
            // which does not read it. Thus the two options give the same test.
            self.assert_no_satisfied_reads(d);
            return self.directed_distance_satisfied(d, t);
        }
        let distance = node.kind == ConstraintKind::DISTANCE;
        assert!(
            node.data.directed.is_none(),
            "satisfied (0x40f150) of a directed distance comes with task S.3"
        );
        let offset_tree = node.flags & 4 != 0;
        let globals = self.bond_globals();
        let view = globals.view;
        let (linear, angular) = (self.globals.resolutions.linear, self.globals.resolutions.angular);
        let ends = self.satisfied_ends(d);
        let kinds = ends.map(|g| self.geometry(g).kind);
        if kinds.contains(&GeometryKind::SPLINE) || kinds.contains(&GeometryKind::PARAMETRIC) {
            self.assert_no_satisfied_reads(d);
            return self.spline_coincident_satisfied(d, t, correct);
        }
        let two_points = kinds.iter().all(|&k| k == GeometryKind::POINT);
        let root = node.circle_roots[1];
        // An ellipse end and the end of an offset of an ellipse have a help parameter, thus `DCM2_dm_distance` does not
        // go to `DCM2_m_1d`.
        let ellipse = kinds.contains(&GeometryKind::ELLIPSE) || kinds.contains(&GeometryKind::OFFSET_ELLIPSE);
        let circle = is_circle(kinds[0]) || is_circle(kinds[1]);
        // `DCM2_dm_distance` (0x395570) reads the bit only after its `DCM2_m_1d` path, which two points always take.
        // `DCM2_d_node::make_readout` (0x413620) sets the bit for the d node of a measured variable. With a circle end
        // and no ellipse, [`dm_distance`] takes its readout branch. A DISTANCE with no bit 0 of +296 gives
        // `measure_dimension` two new help points of g1 and g2 (0x411f2d), and the readout branch writes the dimension
        // points into them. Only `specified_half_spaces_satisfied` (0x4122d7) reads them, and the half spaces are not
        // specified (refer to the test at the end). Measured with `gdb` in `x2_comsol_params` (step 130, the abort count
        // 467): the DISTANCE 47 of the point 9 and the circle 12. Points and lines with no circle end take the same
        // function: the root 0 with no help point, and two lines, go to `DCM2_m_1d`, which does not read the bit, and
        // the other roots take the readout branch of [`dm_distance`]. An ellipse end also takes the readout branch in
        // the original, which the ellipse measure of the port does not have.
        assert!(
            offset_tree || two_points || node.data.flags & DATA_HELP_POINTS == 0 || !ellipse,
            "satisfied (0x40f150) of a readout d node with an ellipse end comes with task S.3"
        );
        let tol = self.point_tolerances();
        // A COINCIDENT and a TANGENT measure with the target 0.0 (`pxor xmm0` at 0x415f29).
        let target = if distance { t } else { 0.0 };
        let (m, aligned) = if offset_tree {
            // Slot 93 (`DCM2_d_node::measure_dimension`, 0x415ac0) of a d node of an offset tree (the bit 2 of +296):
            // an effective type other than ANGLE gives `measure_offset_dimension`, whose flag is `true`.
            // `verify_min_dist_satisfied` acts only with a circle end, which an offset tree does not have.
            assert!(
                crate::construct::bond::effective_type(node.data.kind) != ConstraintKind::ANGLE
                    && self.d_directed_distance(d).0 == 0,
                "satisfied (0x40f150) of an angle or a directed distance of an offset tree comes with task S.3"
            );
            self.assert_no_satisfied_reads(d);
            (self.measure_offset_dimension(d).1, None)
        } else if circle || ellipse {
            // A TANGENT reads a part child in `DCM2_dm_distance` (0x395570): `DCM2_m_p_l`, the near points of
            // `DCM2_dm_best_dimension_points`, and `DCM2_correct_dimension_points` with `circle_turning_point`
            // (measured with `gdb` in the CAD model of the seed 5629, size 30). The readers of the geometries record
            // these reads.
            let tangent = node.kind == ConstraintKind::TANGENT;
            if !tangent {
                self.assert_no_satisfied_reads(d);
            }
            let [g1, g2] = ends.map(|g| {
                if tangent {
                    self.bond_geometry(g)
                } else {
                    self.quiet_geometry(g)
                }
            });
            // `DCM2_dm_tangent_alignment_satisfied` (0x3946a0) reads the two help points of the measure.
            let aligned_tangent = tangent && node.data.flags & PP_ALIGNMENT != 0;
            // The reads of a part child (or of a copy of one) in the measure with a help parameter and in the alignment
            // test are not measured. Measured with `gdb` in the `matrix` session of the seed 4361 (size 40), which this
            // stop does not catch (the line app#6 is not a part child, but the application answers each read): the
            // original reads `line_point` and `line_direction` of the line in `DCM2_d_node::classify_help_point_type`
            // (`DCM2_dm_like_minimum_distance` and `DCM2_ellipse_turning_point`, from `DCM2_d_node::initialise`) before
            // the two `ellipse_dimension_parameter` callbacks of the step, the port after them (task C.1qb).
            assert!(
                !aligned_tangent || !ellipse || (g1.frustum.is_none() && g2.frustum.is_none()),
                "the reads of a part child in DCM2_dm_distance (0x395570) with a help parameter and the alignment \
                 test of DCM2_dm_tangent_alignment_satisfied (0x3946a0) are not measured: task K.3"
            );
            let (measured, m, help) = if aligned_tangent {
                dm_distance_with_help(&g1, &g2, &node.data, root, correct, target, &globals, tol)
            } else {
                let (measured, m) =
                    dm_distance_with_globals(&g1, &g2, &node.data, root, correct, target, &globals, tol);
                (measured, m, None)
            };
            if !measured {
                return false;
            }
            let part_child = ends.iter().any(|&g| self.geometry(g).frustum_reads);
            if tangent && part_child && crate::measure::m_1d::takes_m_1d(&g1, &g2, &node.data, root) {
                // After a measure of `DCM2_m_1d`, `measure_dimension` gives two help points to `DCM2_dm_distance`,
                // which calls `DCM2_dm_best_dimension_points` (0x390540). With no available help point, that function
                // writes the points of `DCM2_gm_near_point(g2, g1)`: a part child calls the application at each read
                // (measured with `gdb` in the wide model of the seed 2029, size 30: `circle_near_point` reads the base
                // point and the direction of the line in `DCM2_ln_projected_point`).
                assert!(
                    node.data.help_points == [false, false],
                    "the dimension points of DCM2_dm_best_dimension_points (0x390540) with a help point and a part \
                     child in satisfied (0x40f150) are not measured: task K.3"
                );
                // The near point of an ellipse (the case 3) reads the globals of the geometry: measured with `gdb` in
                // `cad_9205_30` (a TANGENT of an ellipse and a part child line after `DCM2_m_pa_l`).
                let _ = crate::measure::dimension_points::gm_near_point_with_globals(&g2, &g1, linear, &globals);
            }
            // `verify_min_dist_satisfied` (0x40a650) acts only with a circle end.
            if distance && !ellipse && CircleRoot(root).is_minimum_distance() {
                let measured = dm_measured_distance(root, &g1, &g2, true, &node.data, &view, (linear, angular));
                // `comisd L, |…|` with `seta` (0x40a6f0): a NaN gives `false`, as `jbe`.
                if jbe(linear, (m.abs() - measured.abs()).abs()) {
                    return false;
                }
            }
            let aligned = aligned_tangent.then(|| {
                let help = help.unwrap_or_else(|| {
                    panic!(
                        "the alignment test of DCM2_dm_tangent_alignment_satisfied (0x3946a0) with the help points of \
                         DCM2_m_1d comes with task S.3"
                    )
                });
                let (vectors, parameters) = self.alignment_help(d, [&g1, &g2], &help, &globals);
                let inverted = self.geometry(ends[1]).inversion_376 & INVERTED != 0;
                tangent_alignment_satisfied(&node.data, [&g1, &g2], vectors, parameters, inverted, linear, &view)
            });
            (m, aligned)
        } else {
            // Points and lines: `DCM2_dm_distance` (0x395570) of the bond geometries. The root 0 with no help point,
            // and two lines, go to `DCM2_m_1d` (0xb23d60). `DCM2_m_l_l_d` (0xb23a20) of two lines that are not
            // parallel (`|d1 × d2| > A`) gives the flag `false`, thus the result is `false`, as for a circle end above.
            self.distance_satisfied_reads(d);
            let [g1, g2] = ends.map(|g| self.quiet_geometry(g));
            let (measured, m) = dm_distance_with_globals(&g1, &g2, &node.data, root, correct, target, &globals, tol);
            if !measured {
                return false;
            }
            (m, None)
        };
        let satisfied = linear > (m.abs() - t.abs()).abs();
        if node.kind == ConstraintKind::TANGENT && node.data.flags & PP_ALIGNMENT != 0 {
            // `p_si128 = v170 & p_si128` at LABEL_215 of 0x40f150, and a TANGENT then gives that result.
            let aligned = aligned.unwrap_or_else(|| {
                panic!(
                    "the alignment test of DCM2_dm_tangent_alignment_satisfied (0x3946a0) of an offset tree comes \
                     with task S.3"
                )
            });
            return satisfied && aligned;
        }
        if satisfied && distance && !two_points {
            // With the handler +288 of an internal distance, slot 4 of the handler gives the handler (decompiled line
            // 527 of 0x40f150), and `DCM2_equal_distance_handler::half_spaces_satisfied` (0x46f230) replaces this test.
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

    /// The case 0 of `DCM2_d_node::satisfied` (0x40f150, decompiled lines 444 thru 460 and LABEL_209) for a renormalised
    /// DISTANCE `d` (slot 82 of a `DCM2_renormalise_d_node` is `true`), with t the value of slot 95. O(1).
    ///
    /// 1. k is the effective type of the dimension data (slot 155, `DCM2_dm_effective_type` of slot 40). With k = 0,
    ///    the original makes the two help points of g1 and g2.
    /// 2. m = `DCM2_dm_measured_value(k, g1, g2)` (the call at 0x41141e): slot 93 is not called. A measure that fails
    ///    gives `false`.
    /// 3. `verify_min_dist_satisfied(m)` (0x40a650): with a circle end and a minimum-distance root (+244),
    ///    L > ||m| − |`DCM2_dm_measured_distance`(root, g1, g2, true)||. Else `true`.
    /// 4. The result is L > ||m| − |t||. With the help points and an end that is not a point,
    ///    `specified_half_spaces_satisfied` (0x40efa0, at 0x4122d7) asks slot 95 again, and then the half spaces of
    ///    the data decide.
    ///
    /// The reads of a part child: slot 95 (in the caller), the measures of steps 2 and 3, and slot 95 of step 4. Measured with
    /// `gdb` in the CAD models of the seeds 125, 3981, 11036, 8732, and 7399 (`failing_constraints`): the reads of the
    /// part child (0x40f32f, 0x411460, 0x4122dc) and the bits of m and t after the call at 0x41141e agree for the 19
    /// measures of the port.
    ///
    /// # Panics
    ///
    /// For a directed distance (`DCM2_d_node::directed_distance` at LABEL_210), for a specified half space (task S.3),
    /// and for an end that is not a point, a line, or a circle (`view_value`, task N.3).
    fn renormalised_distance_satisfied(&self, d: Id<DNode>, t: f64) -> bool {
        let node = &self.d_nodes[d];
        assert!(
            self.d_directed_distance(d).0 == 0,
            "satisfied (0x40f150) of a renormalised directed distance comes with task S.3"
        );
        let view = self.bond_globals().view;
        let (linear, angular) = (self.globals.resolutions.linear, self.globals.resolutions.angular);
        let ends = self.satisfied_ends(d);
        let kinds = ends.map(|g| self.geometry(g).kind);
        let kind = crate::construct::bond::effective_type(node.data.kind);
        self.measured_value_reads(kind, ends[0], ends[1]);
        let [v1, v2] = ends.map(|g| self.quiet_view_value(g));
        let Some(m) = dm_measured_value(kind, &v1, &v2, angular) else {
            return false;
        };
        let root = node.circle_roots[1];
        if (is_circle(kinds[0]) || is_circle(kinds[1])) && CircleRoot(root).is_minimum_distance() {
            // The measure reads a part child: `DCM2_gm_distance_to_point` (0x5c2ec0) reads the direction of a line,
            // then its base point (measured with `gdb` in the CAD model of the seed 27313, size 30).
            let [g1, g2] = ends.map(|g| self.bond_geometry(g));
            let measured = dm_measured_distance(root, &g1, &g2, true, &node.data, &view, (linear, angular));
            // `comisd L, |…|` with `seta`: a NaN gives `false`.
            if jbe(linear, (m.abs() - measured.abs()).abs()) {
                return false;
            }
        }
        if jbe(linear, (m.abs() - t.abs()).abs()) {
            return false;
        }
        let two_points = kinds.iter().all(|&k| k == GeometryKind::POINT);
        if kind == ConstraintKind::DISTANCE && !two_points {
            // The value of slot 95 is the same, but a part child reads its values again.
            let _ = self.solved_value(d);
            assert!(
                node.data.half_spaces == [0, 0],
                "half_space_satisfied of specified_half_spaces_satisfied (0x40efa0) of a renormalised DISTANCE comes \
                 with task S.3"
            );
        }
        true
    }

    /// `DCM2_equal_distance_handler::half_spaces_satisfied(h1, h2)` (0x46f230) of the internal distance `d`. O(1).
    ///
    /// The handler gets its d node from the hes node (+16, its +56, slot 65): this is `d`. The flag n is
    /// −L > `DCM2_d_node::size` (slot 2 of the handler, [`Self::solved_value`]). Slot 77 (`equal_size`) is called,
    /// but its result is not used. Then the half space +92 of the dimension data (slot 40) of `d`: if it is specified,
    /// `DCM2_d_node_util::half_space_satisfied(g1, g2, d, h1, h2, n, +92)` (0x417af0) must be `true`. Then the half
    /// space +96: if it is specified, the result is `half_space_satisfied(g2, g1, d, h2, h1, n, +96)`. Else `true`.
    /// The two tests read no state, thus the port does not compute n when the two half spaces are not specified.
    ///
    /// # Panics
    ///
    /// For a specified half space (`DCM2_d_node_util::half_space_satisfied`, 0x417af0, task S.3).
    pub(crate) fn equal_distance_half_spaces_satisfied(&self, d: Id<DNode>) -> bool {
        assert!(
            self.d_nodes[d].data.half_spaces == [0, 0],
            "DCM2_d_node_util::half_space_satisfied of DCM2_equal_distance_handler::half_spaces_satisfied (0x46f230) \
             comes with task S.3"
        );
        true
    }

    /// `DCM2_d_node::pp_alignment_satisfied()` (slot 183, 0x85be50) of a PARALLEL or a PERPENDICULAR. O(1).
    ///
    /// With no `ALIGNMENT_SPECIFIED` bit (0x40 of the dimension data +120), the result is `true`. Else, with d1 and d2
    /// slot 172 (`direction(true, true)`) of g1 (the bond +120) and g2 (its pair), A the angular resolution, and r the
    /// dword +244 (the circle root of the chirality 1):
    ///
    /// - PARALLEL: m = d1 · d2 (`operator%`). r − 1 < 0 (`js`) gives `false`. With b = (r − 1) & 1, `comisd m, A`
    ///   with `jbe` and b = 0 gives `false`, and m > A with b = 1 gives `false`.
    /// - PERPENDICULAR: m = d1 × d2 (`operator*`). With bit 1 of r − 1, `comisd A, m` with `jbe` gives `false`. Else
    ///   `comisd m, A` with `jbe` gives `false`.
    ///
    /// Then a clear `ALIGNMENT_LOCKED` bit (0x80) gives `true`. With `MEASURED_SIDE` (0x10), the result is `comisd A,
    /// m` with `jbe` (a NaN gives `true`). Else it is the opposite of `comisd m, A` with `ja`, that is `jbe(m, A)`.
    #[must_use]
    pub fn pp_alignment_satisfied(&self, d: Id<DNode>) -> bool {
        use crate::model::dimension::flags::{ALIGNMENT_LOCKED, MEASURED_SIDE};
        let node = &self.d_nodes[d];
        let f = node.data.flags;
        if f & PP_ALIGNMENT == 0 {
            return true;
        }
        let view = self.bond_globals().view;
        let [h1, h2] = node.bonds;
        for h in [h1, h2] {
            self.record_line_reads(self.bonds[h].g_node, &[LineRead::Direction]);
        }
        let d1 = self.quiet_geometry(self.bonds[h1].g_node).direction(&view);
        let d2 = self.quiet_geometry(self.bonds[h2].g_node).direction(&view);
        let a = self.globals.resolutions.angular;
        let r = node.circle_roots[1].wrapping_sub(1);
        let m;
        if node.kind == ConstraintKind::PARALLEL {
            m = d1.dot(d2);
            if r < 0 {
                return false;
            }
            let odd = r & 1 != 0;
            if jbe(m, a) != odd {
                return false;
            }
        } else {
            m = d1.cross(d2);
            // With bit 1 (0x85bf60), the tests of the two bits that follow are the same as at 0x85bf01.
            let wrong_side = if r & 2 != 0 { jbe(a, m) } else { jbe(m, a) };
            if wrong_side {
                return false;
            }
        }
        if f & ALIGNMENT_LOCKED == 0 {
            return true;
        }
        if f & MEASURED_SIDE != 0 { jbe(a, m) } else { jbe(m, a) }
    }

    /// `DCM2_d_node::split_satisfied()` (0x40aa10): `true` if each end is identical to its split parent. O(1).
    ///
    /// [`Self::identical_to_split_parent`] of g1, then of g2. A `false` of g1 skips the test of g2. If one of the two
    /// is `false`, the two calls run again (thus a part child reads its values again), and the result is `false`.
    #[must_use]
    pub fn split_satisfied(&self, d: Id<DNode>) -> bool {
        let [g1, g2] = self.satisfied_ends(d);
        if self.identical_to_split_parent(g1) && self.identical_to_split_parent(g2) {
            return true;
        }
        // The second calls make the same reads again. Their results are not used.
        let _ = (self.identical_to_split_parent(g1), self.identical_to_split_parent(g2));
        false
    }

    /// `DCM2_g_node_util::identical_to_split_parent(g)` (0x608de0). O(1).
    ///
    /// With no parent (slot 48, [`Self::split_parent`]), the result is `true`. Slot 48 of an angular child, a radius
    /// child, and a position child is the base `DCM2_g_node::parent` (0x269a90): slot 3 of the object +112. Their
    /// constructors (0x35f0d0, 0x35f530, 0x35f390) call the g node constructor (0x5e4ee0) with the argument a10
    /// false, thus +112 is a `DCM2_split_parent_data`, whose parent is null (measured with `gdb` for the angular
    /// child in `x2_comsol_model3`). A split child of `make_split_child` gives its parent.
    ///
    /// With a parent P: if slot 113 (`angle_only`) of `g` or of P is true, `DCM2_geometries_parallel(g, P, L, A)`
    /// (0x5c00e0). Else `DCM2_geometry::identical(g, P, L, A, false)` (0x5c35e0). Each read of a part child goes
    /// into the read log.
    ///
    /// Found in the CAD model of the seed 10827 (size 30): `post_solve_satisfied` compares the split child (a copy of
    /// a part child) with the part child, and the original reads the part child five times.
    #[must_use]
    pub fn identical_to_split_parent(&self, g: Id<GNode>) -> bool {
        let Some(parent) = self.split_parent(g) else {
            return true;
        };
        let view = self.bond_globals().view;
        let (linear, angular) = (self.globals.resolutions.linear, self.globals.resolutions.angular);
        let (a, b) = (self.bond_geometry(g), self.bond_geometry(parent));
        if self.angle_only(g) || self.angle_only(parent) {
            super::failure::rig::geometries_parallel(&a, &b, angular, &view)
        } else {
            crate::construct::identical::identical(&a, &b, linear, angular, false, &view)
        }
    }

    /// Tell if the port measures slot 107 of an r node. O(1).
    ///
    /// The port measures RADIUS (3), MAJOR_RADIUS (10), MINOR_RADIUS (11), CURVE_LENGTH (25), PATTERN_VALUE (27) of a
    /// linear or a circular pattern, PATTERN_2D_VALUE_1 (28), PATTERN_2D_VALUE_2 (29), and DISTANCE_SIZE_VALUE (39).
    ///
    /// # Panics
    ///
    /// For a different type (task S.3).
    #[must_use]
    pub fn r_satisfied_measure(&self, r: Id<RNode>) -> SatisfiedMeasure {
        let node = &self.r_nodes[r];
        match node.kind.0 {
            3 | 10 | 11 | 25 | 27 | 28 | 29 | 39 => SatisfiedMeasure::Measured,
            kind => panic!("satisfied (slot 107, 0x93fc50) of the r node type {kind} comes with task S.3"),
        }
    }

    /// `DCM2_r_node::satisfied(0, 0, false)` (slot 107, 0x93fc50) of an r node. O(1).
    ///
    /// Slot 82 (0x93dd40) and slot 170 (0x287b50) of the base class give 0. Slot 82 of a renormalise r node (0x93dec0)
    /// gives 1, thus such a node is satisfied without the manager globals byte +19. A drag construction (+248 bit 1,
    /// slot 88) gives `true` at once for the type 61, and for the types 3, 10, and 11 with a passive radius bond. The
    /// option of slot 107 goes only into slot 82 and slot 170, thus the port has no option argument. For RADIUS, t is
    /// slot 95 (`r_solved_value`, 0x93eec0: the value of the variable +128 or of the dimension data, with `fabs` for
    /// these types), m is the radius of the circle (slot 92, `measured_value`), and the result is
    /// L > |t − m| (`comisd` with `seta`). For MAJOR_RADIUS (10) and MINOR_RADIUS (11), slot 92 calls
    /// `DCM2_dm_measured_radius` (0x38a9a0): m is slot 57 or slot 58 of the ellipse with `true`. For the types 28 and
    /// 29 (decompiled lines 94 to 102), m is the first or the
    /// second value of slot 87 of the 2D pattern geometry: refer to [`Self::pattern_2d_step_measure`]. For the type 27
    /// of a linear pattern (decompiled lines 81 to 93), m is slot 86 (`pattern_value(true)`), and slot 138 of the
    /// linear pattern node is the base `circular_pattern_node` (0x2773a0, the result null). Slot 105 (`an_angle`) of
    /// the base class gives `false` for these types (the type 27 gives `true` only for a circular pattern), thus the
    /// tolerance is L.
    ///
    /// For CURVE_LENGTH (25), m is the length of the curve ([`Self::curve_length_r_measure`]), and a failed measure
    /// gives `false`. The original does not write m for this type: it compares t with a local that an earlier frame
    /// left (original UB, refer to that function). The port does not copy it.
    ///
    /// # Panics
    ///
    /// For a renormalise r node with the manager globals byte +19, and for the panics of
    /// [`Self::r_satisfied_measure`] and [`Self::curve_length_r_measure`].
    #[must_use]
    pub fn r_node_satisfied(&self, r: Id<RNode>) -> bool {
        if self.r_nodes[r].lock.is_some() {
            // Slot 107 of a lock r node is its own function (0x93df60).
            return self.lock_satisfied(r);
        }
        if self.r_nodes[r].conic_circular.is_some() {
            // Slot 107 of a `DCM2_conic_circular_r_node` is its own function (0x93e770).
            return self.conic_valid_circle(self.radius_bond_owner(r));
        }
        // Without the manager globals byte +19, slot 82 decides first: `DCM2_renormalise_r_node::renormalised`
        // (0x93dec0) gives 1, thus a renormalise r node is satisfied with no measure. Measured with `gdb` in the
        // COMSOL model 9244: the two RADIUS renormalise r nodes of `numerical_occs_solved` give 1 at once.
        if self.r_renormalised(r) {
            assert!(
                !self.globals.use_best_code,
                "slot 95 of a renormalise r node with the manager globals byte +19 (solved_value, 0x93fb40) comes \
                 with task S.3"
            );
            return true;
        }
        // A `DCM2_directed_r_node` has its own slot 170 (`from_directed`).
        self.stop_at_directed_r_override(r, 170);
        // LABEL_6 (0x93fc50): a drag construction (+248 bit 1, slot 88) of the type 61, or of the type 3, 10, or 11
        // with a passive radius bond (+52 is 1, `unfix_radius_freedom`), gives `true` with no measure.
        let node = &self.r_nodes[r];
        if node.drag_construction
            && (node.kind.0 == 61 || (matches!(node.kind.0, 3 | 10 | 11) && self.radius_bonds[node.bond].passive))
        {
            return true;
        }
        if self.r_satisfied_measure(r) == SatisfiedMeasure::NotMeasured {
            return true;
        }
        // The measure reads the g node of the list of the radius bond (`*(*(r +120) +8) +24`, the decompiled line 75),
        // which is a position child after `split_position`, and not the geometry node +240.
        let g = self.radius_bond_owner(r);
        let m = match self.r_nodes[r].kind.0 {
            28 | 29 => self.pattern_2d_step_measure(r),
            27 => self.pattern_value(g, true),
            // DISTANCE_SIZE_VALUE: slot 268 of the size (the node itself), then slot 377 (`size`).
            39 => self.equal_scalar_size(g),
            10 => self.ellipse_major_radius(g, true),
            11 => self.ellipse_minor_radius(g, true),
            25 => match self.curve_length_r_measure(r) {
                Some(length) => length,
                None => return false,
            },
            _ => {
                let view = self.bond_globals().view;
                self.quiet_geometry(g).radius(&view)
            }
        };
        let t = self.r_solved_value(r);
        if self.r_nodes[r].kind.0 == 27 && self.geometry(g).kind == GeometryKind::CIRCULAR_PATTERN {
            // Slot 138 of a circular pattern node (0x79daa0) gives the node itself, thus slot 372 decides.
            return self.circular_equal_values(t, m);
        }
        self.globals.resolutions.linear > (t - m).abs()
    }

    /// `DCM2_circular_pattern_node::equal_values(a, b)` (slot 372, 0x79e0b0): `true` if the two angles are equal to
    /// the angular resolution A of the manager globals (+96), in the period 2π. O(1).
    ///
    /// v = `DCM2_g_misc::map_to_period(|b − a|, E, 2π, 0)` (0x5d5970) with the relative resolution E (+104). The
    /// result is `A > v` or `A > |v − 2π|` (`comisd` with `jbe`, thus a NaN gives `false`).
    fn circular_equal_values(&self, a: f64, b: f64) -> bool {
        let r = self.globals.resolutions;
        let v = crate::model::help_parameter::map_to_period((b - a).abs(), r.relative, TAU, 0.0);
        r.angular > v || r.angular > (v - TAU).abs()
    }
}

#[cfg(test)]
mod tests;
