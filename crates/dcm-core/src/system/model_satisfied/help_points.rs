//! The help point path of `DCM2_d_node::model_satisfied` (slot 259, 0x6fc570, the decompiled lines 168 to 289):
//! `relaxed_hps` (0x6fbcb0), `direction_at_hp` (0x6f6ef0), and `DCM2_d_node::half_spaces_satisfied` (0x412340).
//!
//! The four help points of the path are new help points of the two ends (`DCM2_help_point(g, 0)`): h1 and h2 get
//! the help points of the dimension data, and h3 and h4 get the turning points of the two geometries.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::super::System;
use super::super::nodes::{DNode, GNode};
use super::{SS_HELP_POINTS_NOT_SATISFIED, SS_NOT_SATISFIED, SS_SATISFIED};
use crate::construct::bond::BondGlobals;
use crate::construct::ellipse::{
    dim_end_help_point, ellipse_circle_turning_point, ellipse_line_normal_tp, ellipse_line_turning_point,
    ellipse_point_turning_point, help_parameter_point, help_point_available_at, parameter_end_help_point,
};
use crate::construct::ellipse_near::{ellipse_circle_normal_tp, ellipse_ellipse_ntp};
use crate::construct::geometry::{BondGeometry, ViewContext};
use crate::measure::dimension_points::{HelpVector, gm_near_point, gm_projected_point};
use crate::measure::turning_point::{TurningGlobals, TurningPoints, gm_normal_tp, gm_turning_point};
use crate::model::arena::Id;
use crate::model::dimension::DimensionData;
use crate::model::dimension::flags::NOT_NEGATIVE;
use crate::model::help_parameter::{HelpParameter, ParametricLimits};
use crate::model::kinds::{ConstraintKind, GeometryKind};

/// Option 10270 (`FMS_CHECK_HP`, default 1): a help point that is farther than L from its turning point gives
/// `DCM_SS_HELP_POINTS_NOT_SATISFIED`.
const CHECK_HELP_POINTS: i32 = 10_270;

/// The bit 4 of d node +296: the sign of the value follows the root of chirality 1.
const ROOT_SIGN: u32 = 4;

/// Stop at the entry of a function that the port does not have.
fn not_ported(function: &str, address: u32) -> ! {
    panic!("{function} ({address:#x}) comes with task S.3")
}

/// A new help point of a geometry: `DCM2_help_point(g, false)` (0x61c740). O(1).
///
/// # Panics
///
/// For a geometry with no help vector: a curve gets a help parameter (task B.3), and other types get a null help
/// point in the original.
fn new_help_point(g: &BondGeometry) -> HelpVector {
    HelpVector::new(g.kind).unwrap_or_else(|| {
        not_ported(
            &format!(
                "the help point of the geometry type {} in DCM2_d_node::model_satisfied",
                g.kind.0
            ),
            0x6f_c570,
        )
    })
}

/// `relaxed_hps(data, g1, g2, h1, h2, h3, h4)` (0x6fbcb0): the help points of the two ends into h1 and h2, and their
/// turning points into h3 and h4. The result is the result of the turning point. O(1).
///
/// 1. `DCM2_dim_end::dm_help_point(g, hp)` (0x38c340) of end 0 (+32) on g1 writes h1, then of end 1 (+40) on g2
///    writes h2 ([`dim_end_help_point`]). Each result is `true` for an end with a help object.
/// 2. An end with no help object gets the projection (`DCM2_gm_projected_point`, with a null flag) of the help point of
///    the other end: h1 first, from `h2.vector(true)`, then h2, from `h1.vector(true)`.
/// 3. A NORMAL (the data type +8 is 18) uses `DCM2_gm_normal_tp(g1, h1, g2, h2, h3, h4, null)`, the other types
///    `DCM2_gm_turning_point` with the same arguments.
///
/// # Panics
///
/// For the panics of [`dim_end_help_point`], [`gm_projected_point`], and the turning points.
#[allow(clippy::too_many_arguments)]
pub(in crate::system) fn relaxed_hps(
    data: &DimensionData,
    g1: &BondGeometry,
    g2: &BondGeometry,
    hp: [&mut HelpVector; 4],
    globals: &BondGlobals,
    linear: f64,
) -> bool {
    let [h1, h2, h3, h4] = hp;
    let view = &globals.view;
    *h1 = dim_end_help_point(data, true, g1, globals);
    let first = data.vectors[0].is_some();
    *h2 = dim_end_help_point(data, false, g2, globals);
    let second = data.vectors[1].is_some();
    if !first {
        h1.new_vector(gm_projected_point(h2.vector(view.state, true), g1, globals).0);
    }
    if !second {
        h2.new_vector(gm_projected_point(h1.vector(view.state, true), g2, globals).0);
    }
    let points = TurningPoints {
        h1,
        h2,
        out1: h3,
        out2: h4,
    };
    let turning = TurningGlobals {
        view,
        linear,
        flip: globals.circle_help_points,
        bond: Some(globals),
    };
    if data.kind == ConstraintKind::NORMAL {
        gm_normal_tp(g1, g2, points, turning)
    } else {
        gm_turning_point(g1, g2, points, turning)
    }
}

/// A help point of the path: a help vector, or the help parameter of an ellipse (`DCM2_new_help_point` with the mask
/// 0x3C0078).
enum Help {
    /// A help vector
    Vector(HelpVector),
    /// A help parameter of an ellipse
    Parameter(HelpParameter),
}

impl Help {
    /// `vector(true)` (help point slot 3) of the help point on the geometry `g`: the vector of a help vector, or
    /// [`help_parameter_point`] of a help parameter. O(1).
    fn point(&self, g: &BondGeometry, view: &ViewContext) -> Vec2 {
        match self {
            Self::Vector(h) => h.vector(view.state, true),
            Self::Parameter(h) if is_parametric_curve(g.kind) => {
                crate::construct::spline_root::help_parameter_point(g, h, view)
            }
            Self::Parameter(h) => help_parameter_point(g, h, view),
        }
    }
}

/// [`relaxed_hps`] for each pair of ends: the four help points h1 to h4, and the result (`false` for 0). O(1), plus
/// the projections of a curve.
///
/// A parametric curve, a conic, or a spline at one end ([`is_parametric_curve`]) goes to
/// [`crate::construct::spline_root::spline_relaxed_hps`]: `DCM2_gm_turning_point` sends each of the three types to
/// `DCM2_parametric_turning_point` (0x781de0) with the curve first.
///
/// # Panics
///
/// For the panics of [`relaxed_hps`] and [`ellipse_relaxed_hps`].
fn any_relaxed_hps(
    data: &DimensionData,
    g1: &BondGeometry,
    g2: &BondGeometry,
    globals: &BondGlobals,
    linear: f64,
) -> ([Help; 4], bool) {
    if is_parametric_curve(g1.kind) || is_parametric_curve(g2.kind) {
        let first = is_parametric_curve(g1.kind);
        let (spline, other) = if first { (g1, g2) } else { (g2, g1) };
        assert!(
            !is_parametric_curve(other.kind),
            "relaxed_hps (0x6fbcb0) of two parametric curves comes with task B.3"
        );
        let r = crate::construct::spline_root::spline_relaxed_hps(data, first, spline, other, globals);
        let (hs, ho, hs_out, ho_out) = (
            Help::Parameter(r.spline),
            Help::Vector(r.other),
            Help::Parameter(r.spline_out),
            Help::Vector(r.other_out),
        );
        let helps = if first {
            [hs, ho, hs_out, ho_out]
        } else {
            [ho, hs, ho_out, hs_out]
        };
        return (helps, r.ok);
    }
    if is_ellipse_like(g1.kind) || is_ellipse_like(g2.kind) {
        return (ellipse_relaxed_hps(data, g1, g2, globals), true);
    }
    let (mut h1, mut h2) = (new_help_point(g1), new_help_point(g2));
    let (mut h3, mut h4) = (new_help_point(g1), new_help_point(g2));
    let ok = relaxed_hps(data, g1, g2, [&mut h1, &mut h2, &mut h3, &mut h4], globals, linear);
    ([h1, h2, h3, h4].map(Help::Vector), ok)
}

/// Return `true` for the curves that `DCM2_gm_turning_point` sends to `DCM2_parametric_turning_point` (0x781de0) with
/// the curve first: a parametric curve of the application (the type 4), a conic (5), and a spline (6). O(1).
fn is_parametric_curve(kind: GeometryKind) -> bool {
    matches!(
        kind,
        GeometryKind::PARAMETRIC | GeometryKind::CONIC | GeometryKind::SPLINE
    )
}

/// Return `true` for an ellipse (the type 3) and for an offset of an ellipse (the type 19). O(1).
fn is_ellipse_like(kind: GeometryKind) -> bool {
    matches!(kind, GeometryKind::ELLIPSE | GeometryKind::OFFSET_ELLIPSE)
}

/// [`relaxed_hps`] with an ellipse (the type 3) or an offset of an ellipse (the type 19) at one end. The help points of
/// the curve are help parameters (`DCM2_help_point(e, false)`, 0x61c610 with the mask 0x3C0078). O(k) in the
/// iterations of the projection.
///
/// 1. `DCM2_dim_end::dm_help_point(e, he)` (0x38c340) of the end of the ellipse writes `new_parameter` of the
///    parameter of its help parameter (`dimension_parameter`), and gives 1. The other end gets
///    [`dim_end_help_point`].
/// 2. If the other end has no help object, it gets the projection (`DCM2_gm_projected_point`) of the point of the
///    help parameter of the ellipse ([`help_parameter_point`]).
/// 3. `DCM2_gm_turning_point` goes to `DCM2_ellipse_turning_point(e, he, g, hg, he′, hg′, null)` (0x446fb0) with the
///    ellipse first: `point_turning_point`, the case 1 of a line, and `circle_turning_point` call it again in this
///    order. A point gives [`ellipse_point_turning_point`], a line [`ellipse_line_turning_point`], and a circle
///    [`ellipse_circle_turning_point`]. The result
///    is 1. For an offset of an ellipse, `DCM2_gm_turning_point` goes to `DCM2_offset_ellipse_turning_point`
///    (0x5dab60), which calls `DCM2_ellipse_turning_point` of the base ellipse (slot 114) with the same help points
///    when the offset and its base have no extension.
///
/// # Panics
///
/// For two ellipses (or offsets of ellipses), for an ellipse end with no help parameter (the help parameter of `DCM2_help_point::new_vector`),
/// for a NORMAL (`DCM2_ellipse_normal_tp`, 0x4485a0), and for an other end that is not a point, a line, or a circle
/// (task B.3). Also for the panics of the projections.
fn ellipse_relaxed_hps(data: &DimensionData, g1: &BondGeometry, g2: &BondGeometry, globals: &BondGlobals) -> [Help; 4] {
    let view = &globals.view;
    let first = is_ellipse_like(g1.kind);
    let (e, g) = if first { (g1, g2) } else { (g2, g1) };
    let (ie, ig) = if first { (0, 1) } else { (1, 0) };
    let normal = data.kind == ConstraintKind::NORMAL;
    if is_ellipse_like(g.kind) {
        assert!(normal, "relaxed_hps (0x6fbcb0) of two ellipses comes with task B.3");
        return ellipses_normal_relaxed_hps(data, g1, g2, globals);
    }
    assert!(
        data.parameters[ie].is_some(),
        "the help parameter of DCM2_help_point::new_vector in relaxed_hps (0x6fbcb0) comes with task B.3"
    );
    let mut he = HelpParameter::new(false);
    parameter_end_help_point(data, ie == 0, &mut he, globals);
    let mut hg = dim_end_help_point(data, ig == 0, g, globals);
    if data.vectors[ig].is_none() {
        hg.new_vector(gm_projected_point(help_parameter_point(e, &he, view), g, globals).0);
    }
    let mut he_out = HelpParameter::new(false);
    let mut hg_out = new_help_point(g);
    // `DCM2_gm_normal_tp` (0x5d0780) of a point first is `point_turning_point`, which goes to the turning point of the
    // ellipse as `DCM2_gm_turning_point` does.
    if normal && (first || g.kind != GeometryKind::POINT) {
        ellipse_normal_tp(e, &he, g, &hg, &mut he_out, &mut hg_out, globals);
    } else {
        match g.kind {
            // An offset of an ellipse: the turning point of its base ellipse with the help points of the offset.
            GeometryKind::POINT => ellipse_point_turning_point(e, &he, g, &mut he_out, &mut hg_out, globals),
            GeometryKind::LINE => ellipse_line_turning_point(e, &he, g, &mut he_out, &mut hg_out, globals),
            GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE => {
                ellipse_circle_turning_point(e, &he, g, &hg, &mut he_out, &mut hg_out, globals)
            }
            kind => panic!(
                "DCM2_ellipse_turning_point (0x446fb0) of an ellipse and the geometry type {} comes with task B.3",
                kind.0
            ),
        };
    }
    let (he, hg, he_out, hg_out) = (
        Help::Parameter(he),
        Help::Vector(hg),
        Help::Parameter(he_out),
        Help::Vector(hg_out),
    );
    if first {
        [he, hg, he_out, hg_out]
    } else {
        [hg, he, hg_out, he_out]
    }
}

/// The stop of `DCM2_parametric_normal_tp` (0x783620), which an offset of an ellipse or a parametric curve gives in
/// `DCM2_gm_normal_tp` (0x5d0780).
fn parametric_normal_tp_stop() -> ! {
    panic!("DCM2_parametric_normal_tp (0x783620) of relaxed_hps (0x6fbcb0) comes with task B.3")
}

/// `DCM2_gm_normal_tp` (0x5d0780) of the ellipse `e` and the geometry `g` that is not an ellipse, in the two orders of
/// `relaxed_hps` (0x6fbcb0), except a point first (refer to [`ellipse_relaxed_hps`]). `he′` and `hg′` are the new
/// help points of the outputs. O(k) in the iterations of the solves.
///
/// A line first goes to the case 1, which calls the function again with the ellipse first (the type 3 of the second
/// geometry). A circle first goes to `circle_normal_tp` (0x5cf9d0), which calls the function again with the ellipse
/// first for a second geometry that is not a point, a line, or a circle. Thus each order comes to
/// `DCM2_ellipse_normal_tp(e, he, g, hg, he′, hg′)` (0x4485a0). An ellipse of the port has no extension (slots 108 and
/// 109), thus the start of the function does not go to `DCM2_parametric_normal_tp`. Then, with t₀ = `he.parameter(true)`:
///
/// - A point: the result 1, and the two outputs do not change.
/// - A line: [`ellipse_line_normal_tp`].
/// - A circle (the types 2 and 12): [`ellipse_circle_normal_tp`]. `he′` gets `new_parameter` (slot 8) and `hg′` gets
///   `new_vector` (slot 7).
/// - The other types go to `DCM2_gm_normal_tp(g, hg, e, he, hg′, he′)`: `DCM2_parametric_normal_tp` for the types 4 to
///   6 and 18 to 21, else the result 0 with no change.
///
/// The callers do not read the result.
///
/// # Panics
///
/// For an offset of an ellipse and for a parametric curve (`DCM2_parametric_normal_tp`, task B.3), and for the panics
/// of the solves.
fn ellipse_normal_tp(
    e: &BondGeometry,
    he: &HelpParameter,
    g: &BondGeometry,
    hg: &HelpVector,
    he_out: &mut HelpParameter,
    hg_out: &mut HelpVector,
    globals: &BondGlobals,
) {
    if e.kind == GeometryKind::OFFSET_ELLIPSE {
        parametric_normal_tp_stop();
    }
    match g.kind {
        GeometryKind::POINT => {}
        GeometryKind::LINE => {
            let (out, v) = ellipse_line_normal_tp(e, he, g, globals, *he_out);
            *he_out = out;
            hg_out.new_vector(v);
        }
        GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE => {
            let (t, v) = ellipse_circle_normal_tp(e, he, g, hg, globals);
            he_out.new_parameter(t, ParametricLimits::ELLIPSE, globals.epsilon);
            hg_out.new_vector(v);
        }
        kind if matches!(kind.0, 4..=6 | 18..=21) => parametric_normal_tp_stop(),
        _ => {}
    }
}

/// [`relaxed_hps`] of a NORMAL with an ellipse (or an offset of an ellipse) at each end. Each end has a help parameter
/// (`DCM2_dim_end::dm_help_point`, [`parameter_end_help_point`]), thus no projection runs. O(k) in the iterations of the
/// solve.
///
/// `DCM2_gm_normal_tp(g1, h1, g2, h2, h3, h4, null)` (0x5d0780) goes to `DCM2_ellipse_normal_tp` (0x4485a0) for an
/// ellipse g1, and its case 3 (an ellipse g2 with no extension) gives [`ellipse_ellipse_ntp`] of g1 and g2 from
/// (`h1.parameter(true)`, `h2.parameter(true)`). h3 and h4 get `new_parameter` (slot 8) of o1 and o2.
///
/// # Panics
///
/// For an end with no help parameter (task B.3), for an offset of an ellipse at an end (`DCM2_parametric_normal_tp`,
/// task B.3), and for the panics of the solve.
fn ellipses_normal_relaxed_hps(
    data: &DimensionData,
    g1: &BondGeometry,
    g2: &BondGeometry,
    globals: &BondGlobals,
) -> [Help; 4] {
    assert!(
        data.parameters.iter().all(Option::is_some),
        "the help parameter of DCM2_help_point::new_vector in relaxed_hps (0x6fbcb0) comes with task B.3"
    );
    if g1.kind == GeometryKind::OFFSET_ELLIPSE || g2.kind == GeometryKind::OFFSET_ELLIPSE {
        parametric_normal_tp_stop();
    }
    let state = globals.view.state;
    let mut h1 = HelpParameter::new(false);
    parameter_end_help_point(data, true, &mut h1, globals);
    let mut h2 = HelpParameter::new(false);
    parameter_end_help_point(data, false, &mut h2, globals);
    let (t1, t2) = (h1.parameter(state, true), h2.parameter(state, true));
    let (_, o1, o2) = ellipse_ellipse_ntp(g1, g2, t1, t2, globals);
    let (mut h3, mut h4) = (HelpParameter::new(false), HelpParameter::new(false));
    h3.new_parameter(o1, ParametricLimits::ELLIPSE, globals.epsilon);
    h4.new_parameter(o2, ParametricLimits::ELLIPSE, globals.epsilon);
    [h1, h2, h3, h4].map(Help::Parameter)
}

/// `direction_at_hp(hp, g)` (0x6f6ef0): the direction of the geometry `g` at the help point `hp`. O(1).
///
/// - A circle (the types 2 and 12): `!normalised(c − hp.vector(true))` with c the centre (slot 53), that is (u.y,
///   −u.x) of the unit vector u (`D3U_vec2::normalised`, 0xb5f7f0, and `operator!`, 0xb5f1e0).
/// - A line: the direction (slot 52 with `true` and `true`).
/// - Each other type: `D3U_vec2::normalised` of the first derivative of the curve (slot 61 with `transformed`, the
///   side 2, and no other output) at `hp.parameter(true)` (slot 4). The port has this branch for an ellipse
///   ([`BondGeometry::ellipse_evaluator`]), and for a parametric curve, a conic, and a spline
///   ([`crate::construct::spline_root::curve_tangent`]).
///
/// # Panics
///
/// For the derivative of an other curve, or of a copy of an ellipse (task B.3).
fn direction_at_hp(hp: &Help, g: &BondGeometry, view: &ViewContext) -> Vec2 {
    match g.kind {
        GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE => {
            let u = (g.value(view) - hp.point(g, view)).normalised();
            Vec2::new(u.y, -u.x)
        }
        GeometryKind::LINE => g.line_direction(view, true, true),
        GeometryKind::ELLIPSE if !g.copy => {
            let Help::Parameter(h) = hp else {
                unreachable!("the help point of an ellipse is a help parameter")
            };
            let t = h.parameter(view.state, true);
            g.ellipse_evaluator(view, t, true).first.normalised()
        }
        kind if is_parametric_curve(kind) => {
            let Help::Parameter(h) = hp else {
                unreachable!("the help point of a parametric curve is a help parameter")
            };
            let t = h.parameter(view.state, true);
            crate::construct::spline_root::curve_tangent(g, view, t).normalised()
        }
        _ => panic!(
            "the derivative of the geometry type {} in direction_at_hp (0x6f6ef0) comes with task B.3",
            g.kind.0
        ),
    }
}

impl<F: Application> System<F> {
    /// The help point path of `DCM2_d_node::model_satisfied` (0x6fc570) for the d node `d`, with L the linear
    /// resolution of the check (manager globals +88): a `DCM_satisfied_status`. O(1).
    ///
    /// 1. [`relaxed_hps`] gives the help points h1 and h2 and the turning points h3 and h4. A result 0 gives 1.
    /// 2. e1 = |h1 − h3| and e2 = |h2 − h4|. If g1 has a p node for `d` (`DCM2_g_node::parameter_node`) and e1 > L,
    ///    the result is 1. The same for g2 and e2.
    /// 3. If ||h3 − h4| − |v|| > L, with v slot 95 ([`Self::solved_value`]), the result is 1.
    /// 4. A TANGENT with a tangent alignment a that is not 2 or 3 (an unsigned compare of a − 2 with 1): with s = 1
    ///    for a = 0, else −1, and the directions t3 and t4 of [`direction_at_hp`] at h3 on g1 and at h4 on g2, the
    ///    result is 1 if s·(t3 · t4) ≤ 0.
    /// 5. Slot 208 (`normal_d_node`): for a NORMAL, the test of [`Self::normal_alignment_sign`]. The base class
    ///    (0x287630) gives null.
    /// 6. [`Self::half_spaces_satisfied`] of h3 and h4 `false` gives 1. Else the result is 3 if e1 ≤ L and e2 ≤ L, or
    ///    if option 10270 (`FMS_CHECK_HP`) is off, else 4 (`DCM_SS_HELP_POINTS_NOT_SATISFIED`).
    ///
    /// Each compare is `comisd`: a NaN gives `false` for `>` and `≤`.
    ///
    /// Measured with `gdb` at 0x6fca91 in the CAD model of the seed 179 (the DISTANCE 5 of the point 4 and the circle 2
    /// with a help point on the circle): h1 and h3 are `0xBFE873921B765B68 0x4002136CDA15AD2A`, and h2 and h4 are
    /// `0x400790F89D96525C 0x3FFB666F6746DF50`. The port gives the same bits.
    ///
    /// The geometries record the reads of a part child in the sequence of the path. Measured with `gdb` in
    /// `cad_27927_30` (`DCM_degree_of_singularity`, the TANGENT of the part child line 5 and the circle 16): the
    /// base point of the line in `DCM2_dim_end::dm_help_point`, the base point and the direction in the projection of
    /// `relaxed_hps`, then the direction, the base point, the base point, and the direction in `circle_turning_point`.
    ///
    /// # Panics
    ///
    /// For a NORMAL that is not a `DCM2_normal_d_node` (task S.3), for a part child at an end with a spline or an
    /// ellipse at an end (task K.3), and for the panics of [`relaxed_hps`], [`direction_at_hp`], and
    /// [`Self::half_spaces_satisfied`].
    pub(super) fn help_points_model_satisfied(&self, d: Id<DNode>) -> i32 {
        let node = &self.d_nodes[d];
        assert!(
            node.kind != ConstraintKind::NORMAL || self.is_normal_d(d),
            "a NORMAL that is not a DCM2_normal_d_node in DCM2_d_node::model_satisfied (0x6fc570) comes with task S.3"
        );
        let globals = self.bond_globals();
        let view = globals.view;
        let linear = self.globals.resolutions.linear;
        let [n1, n2] = node.bonds.map(|h| self.bonds[h].g_node);
        let (g1, g2) = (self.bond_geometry(n1), self.bond_geometry(n2));
        let curve = |g: &BondGeometry| is_parametric_curve(g.kind) || is_ellipse_like(g.kind);
        if curve(&g1) || curve(&g2) {
            self.assert_no_satisfied_reads(d);
        }
        let ([h1, h2, h3, h4], ok) = any_relaxed_hps(&node.data, &g1, &g2, &globals, linear);
        if !ok {
            return SS_NOT_SATISFIED;
        }
        let [p1, p3] = [&h1, &h3].map(|h| h.point(&g1, &view));
        let [p2, p4] = [&h2, &h4].map(|h| h.point(&g2, &view));
        let e1 = (p1 - p3).length();
        let e2 = (p2 - p4).length();
        if self.existing_p_node(n1, d).is_some() && e1 > linear {
            return SS_NOT_SATISFIED;
        }
        if self.existing_p_node(n2, d).is_some() && e2 > linear {
            return SS_NOT_SATISFIED;
        }
        if ((p3 - p4).length() - self.solved_value(d).abs()).abs() > linear {
            return SS_NOT_SATISFIED;
        }
        if node.kind == ConstraintKind::TANGENT {
            let a = node.data.tan_alignment();
            if (a.wrapping_sub(2) as u32) > 1 {
                let s = if a == 0 { 1.0 } else { -1.0 };
                let (t3, t4) = (direction_at_hp(&h3, &g1, &view), direction_at_hp(&h4, &g2, &view));
                if s * t3.dot(t4) <= 0.0 {
                    return SS_NOT_SATISFIED;
                }
            }
        }
        if let Some(s) = self.normal_alignment_sign(d) {
            let (t3, t4) = (direction_at_hp(&h3, &g1, &view), direction_at_hp(&h4, &g2, &view));
            if t3.cross(t4) * s <= 0.0 {
                return SS_NOT_SATISFIED;
            }
        }
        if !self.half_spaces_satisfied(d) {
            return SS_NOT_SATISFIED;
        }
        if (e1 <= linear && e2 <= linear) || !self.globals.options.flag(CHECK_HELP_POINTS) {
            SS_SATISFIED
        } else {
            SS_HELP_POINTS_NOT_SATISFIED
        }
    }

    /// The sign of the normal alignment test of `DCM2_d_node::model_satisfied` (0x6fc570, decompiled lines 222 to 263)
    /// for the d node `d`: slot 208 (`normal_d_node`) gives the node itself for a `DCM2_normal_d_node`, and null for
    /// each other d node (`None`). O(1).
    ///
    /// With the normal alignment (data +84) 3, or 2 with no support array (+312, also through +320) or a PERPENDICULAR
    /// support (7) with the circle root 0 of the chirality 1, there is no test (`None`). The alignment 1 gives 1.0, the
    /// alignment 2 gives −1.0 if `(root − 1) & 2` is not 0, else 1.0, and each other alignment gives −1.0. The caller
    /// then gives the result 1 if `s·(t3 × t4) ≤ 0` for the directions t3 and t4 of the curves at the turning points.
    fn normal_alignment_sign(&self, d: Id<DNode>) -> Option<f64> {
        let class = self.normal_class(d)?;
        match self.d_nodes[d].data.alignments[3] {
            3 => None,
            2 => {
                let supports = class
                    .real
                    .map_or(class.supports, |r| self.normal_class(r).and_then(|c| c.supports))?;
                let root = self.d_nodes[supports[7]?].circle_roots[1];
                (root != 0).then_some(if (root - 1) & 2 != 0 { -1.0 } else { 1.0 })
            }
            1 => Some(1.0),
            _ => Some(-1.0),
        }
    }

    /// `DCM2_d_node::half_spaces_satisfied(h3, h4, null, null)` (0x412340) of the base class. O(1).
    ///
    /// A type that is not DISTANCE gives `true`. A DISTANCE with an equal distance handler (+288) asks slot 4 of the
    /// handler. Else the result is [`Self::specified_half_spaces_satisfied`]. Only the two stops read the help points
    /// h3 and h4, thus the port does not give them.
    ///
    /// # Panics
    ///
    /// For a handler (`DCM2_equal_distance_handler::half_spaces_satisfied`, 0x46f230, task S.3), and for the panics of
    /// [`Self::specified_half_spaces_satisfied`].
    fn half_spaces_satisfied(&self, d: Id<DNode>) -> bool {
        if self.d_nodes[d].kind != ConstraintKind::DISTANCE {
            return true;
        }
        if self.an_internal_equal_distance(d) {
            not_ported(
                "DCM2_equal_distance_handler::half_spaces_satisfied of DCM2_d_node::half_spaces_satisfied",
                0x46_f230,
            );
        }
        self.specified_half_spaces_satisfied(d)
    }

    /// `DCM2_d_node::specified_half_spaces_satisfied(h1, h2)` (0x40efa0). O(1).
    ///
    /// 1. v is slot 95 ([`Self::solved_value`]). With the bit 4 of +296, v changes its sign if the root of chirality 1
    ///    is not 1.
    /// 2. The flag n is `true`, unless the bit `NOT_NEGATIVE` of the data (+123 bit 0x20) is set and the d node has no
    ///    variable (+128) or −L ≤ v. Then n is `v < 0` for a DISTANCE (with the bit), else `false`.
    /// 3. The half space of end 0 (+92) and then of end 1 (+96): 0 (`DCM_HALF_SPACE_NOT_SPECIFIED`) gives `true`. Else
    ///    `DCM2_d_node_util::half_space_satisfied` (0x417af0) decides.
    ///
    /// # Panics
    ///
    /// For a specified half space: `DCM2_d_node_util::half_space_satisfied` (0x417af0), task S.3.
    fn specified_half_spaces_satisfied(&self, d: Id<DNode>) -> bool {
        let node = &self.d_nodes[d];
        let mut v = self.solved_value(d);
        if node.flags & ROOT_SIGN != 0 && node.data.root(1) != 1 {
            v = -v;
        }
        let not_negative = node.data.flags & NOT_NEGATIVE != 0;
        let linear = self.globals.resolutions.linear;
        let _negative = if not_negative && (!self.dimension_has_variable(d) || -linear <= v) {
            node.kind == ConstraintKind::DISTANCE && v < 0.0
        } else {
            true
        };
        if node.data.half_spaces.iter().any(|&h| h != 0) {
            not_ported(
                "DCM2_d_node_util::half_space_satisfied of specified_half_spaces_satisfied",
                0x41_7af0,
            );
        }
        true
    }

    /// `DCM2_equal_distance_d_node::model_satisfied()` (slot 259, 0x6fc300) of the EQUAL_DISTANCE `d`: a
    /// `DCM_satisfied_status`. O(1), plus the projections of an ellipse.
    ///
    /// 1. [`Self::equal_distance_pair`] of the dimension data (slot 40) and the two ends g1 and g2 gives the distance
    ///    m1 and the two flags a1 and b1. Then the internal dimension data (+328), g3 (+312), and g4 (+320) give m2,
    ///    a2, and b2. A failure of a pair gives 2 (`DCM_SS_UNSUPPORTED_TYPE`).
    /// 2. If |m1 − m2| > L is `false` (`comisd` with `ja` at 0x6fc452: a NaN does not give 1) and
    ///    `DCM2_equal_distance_d_node::half_spaces_satisfied` (0x4640f0) is `true`: with option 10270, 4 if a1, b1, or
    ///    a2 is set, else 3 + b2. Without the option, 3.
    /// 3. Else 1.
    ///
    /// # Panics
    ///
    /// For a specified half space of the four ends (`DCM2_d_node_util::half_space_satisfied`, 0x417af0, task S.3), for
    /// a part child at an end (task K.3), and for the panics of [`Self::equal_distance_pair`].
    pub(super) fn equal_distance_model_satisfied(&self, d: Id<DNode>) -> i32 {
        let node = &self.d_nodes[d];
        let [n1, n2] = node.bonds.map(|h| self.bonds[h].g_node);
        let [n3, n4] = node
            .extra
            .map(|g| g.expect("an EQUAL_DISTANCE d node keeps g3 (+312) and g4 (+320)"));
        let internal = node
            .internal
            .as_ref()
            .expect("an EQUAL_DISTANCE d node keeps its internal dimension data (+328)");
        assert!(
            [n1, n2, n3, n4].iter().all(|&g| !self.geometry(g).frustum_reads),
            "the reads of DCM2_equal_distance_d_node::model_satisfied (0x6fc300) with a part child are not measured: task \
             K.3"
        );
        let Some((m1, a1, b1)) = self.equal_distance_pair(&node.data, n1, n2) else {
            return super::SS_UNSUPPORTED_TYPE;
        };
        let Some((m2, a2, b2)) = self.equal_distance_pair(internal, n3, n4) else {
            return super::SS_UNSUPPORTED_TYPE;
        };
        if (m1 - m2).abs() > self.globals.resolutions.linear {
            return SS_NOT_SATISFIED;
        }
        let specified = node
            .data
            .half_spaces
            .iter()
            .chain(&internal.half_spaces)
            .any(|&h| h != 0);
        if specified {
            not_ported(
                "DCM2_d_node_util::half_space_satisfied of DCM2_equal_distance_d_node::half_spaces_satisfied (0x4640f0)",
                0x41_7af0,
            );
        }
        if !self.globals.options.flag(CHECK_HELP_POINTS) {
            SS_SATISFIED
        } else if a1 || b1 || a2 {
            SS_HELP_POINTS_NOT_SATISFIED
        } else {
            SS_SATISFIED + i32::from(b2)
        }
    }

    /// `DCM2_equal_distance_d_node::calculate_model_satisfied_data(first, &m, h1, h2, &a, &b)` (0x6fbdf0) for the
    /// dimension data `data` of the ends `na` and `nb`: m, a, and b, or `None` for the result 0. O(1), plus the
    /// projections of an ellipse.
    ///
    /// - A help point at an end (`DCM2_dimension_data::help_point_available` of the geometry of na, then of nb):
    ///   [`relaxed_hps`] with two new help points of the ends and the outputs h3 and h4. Its result has no effect. m is
    ///   |h3 − h4|, a is |h1 − h3| > L, and b is |h2 − h4| > L.
    /// - Else, two ends with the same original (slot 62 of the node of their node data, `original`, 0x5eef90): the
    ///   radii of an offset. Else m is |p − q| with the near points of `DCM2_gm_near_point(&q, gb, ga, null)`, and a
    ///   and b stay `false`. The help points of the near points have no reader in the port.
    ///
    /// # Panics
    ///
    /// For two ends with the same original (task S.3), and for the panics of [`any_relaxed_hps`] and the near points.
    fn equal_distance_pair(&self, data: &DimensionData, na: Id<GNode>, nb: Id<GNode>) -> Option<(f64, bool, bool)> {
        let globals = self.bond_globals();
        let view = globals.view;
        let linear = self.globals.resolutions.linear;
        let quiet = |g| BondGeometry {
            frustum: None,
            ..self.bond_geometry(g)
        };
        let (ga, gb) = (quiet(na), quiet(nb));
        if help_point_available_at(data, true, ga.kind) || help_point_available_at(data, false, gb.kind) {
            let ([h1, h2, h3, h4], _) = any_relaxed_hps(data, &ga, &gb, &globals, linear);
            let [p1, p3] = [&h1, &h3].map(|h| h.point(&ga, &view));
            let [p2, p4] = [&h2, &h4].map(|h| h.point(&gb, &view));
            return Some((
                (p3 - p4).length(),
                (p1 - p3).length() > linear,
                (p2 - p4).length() > linear,
            ));
        }
        assert!(
            self.split_original(na) != self.split_original(nb),
            "the offset path of calculate_model_satisfied_data (0x6fbdf0) comes with task S.3"
        );
        let (p, q, _) = gm_near_point(&gb, &ga, &view, linear);
        Some(((p - q).length(), false, false))
    }
}
