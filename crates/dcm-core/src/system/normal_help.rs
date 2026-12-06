//! The help points of a NORMAL between a line and a parametric curve: `DCM2_normal_d_node::get_help_points(h1, h2,
//! nr, true)` (0x73fa20) and `relax_normal_parameters` (0x73d850), which `prepare_for_resolve` (0x743750) calls
//! first (task B.3).
//!
//! The curve end has a help parameter, and the line end has a help vector. The help point of the curve end is the
//! foot point of the normal on the curve, and the help point of the line end is the foot point on the line.
//!
//! `gdb` measured the path of the wide sessions of the seeds 19533 (a line and an ellipse, line first) and 3496 (a
//! line and a spline, line first), with option 10290 at 1: `parameter_node` of the curve end,
//! `DCM2_gm_projected_point`, then `relax_normal_parameters` with `DCM2_gm_intersection_point`.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::System;
use super::nodes::{DNode, GNode};
use crate::branch::jbe;
use crate::construct::bond::BondGlobals;
use crate::construct::ellipse::{ellipse_line_normal_np, ellipse_line_normal_tp, ellipse_line_turning_point};
use crate::construct::geometry::BondGeometry;
use crate::construct::line_intersection::{ellipse_line_intersection, parametric_line_intersection};
use crate::construct::spline_root::{
    PN_DEFAULT, help_parameter_point, line_turning_point_with_info, parametric_line_normal_tp, parametric_point,
};
use crate::measure::dimension_points::{HelpVector, gm_projected_point};
use crate::measure::geometries::gm_distance_to_point;
use crate::model::arena::Id;
use crate::model::help_parameter::{HelpParameter, ParametricLimits};
use crate::model::kinds::GeometryKind;
use crate::numeric::fixed_hp::NrInfo;

/// The help point of one end of a NORMAL: a help vector (a line or a circle) or a help parameter (a curve).
#[derive(Clone, Copy, PartialEq, Debug)]
pub(super) enum EndHelp {
    /// The vector of a `DCM2_help_vector`
    Vector(Vec2),
    /// A `DCM2_help_parameter`
    Parameter(HelpParameter),
}

/// Return `true` for a parametric curve: the measure class (slot 3) of the type is 3 (an ellipse, a parametric
/// curve, a spline, a conic, or an offset curve).
pub(super) fn is_curve(kind: GeometryKind) -> bool {
    kind.class_alias() == GeometryKind::ELLIPSE
}

/// The parametric limits of a curve (slot 66): 2π and 0 for an ellipse, else the limits of
/// [`BondGeometry::spline_limits`]. O(1).
///
/// # Panics
///
/// For the panics of [`BondGeometry::spline_limits`].
pub(super) fn curve_limits(curve: &BondGeometry) -> ParametricLimits {
    if curve.kind == GeometryKind::ELLIPSE {
        ParametricLimits::ELLIPSE
    } else {
        curve.spline_limits()
    }
}

/// `DCM2_gm_intersection_point(g1, h1, g2, h2, out1, out2, nr)` (0x5c5c40) of a curve and a line, in the two
/// orders: the new parameter of the curve and the new point of the line, or `None` if the two do not intersect. The
/// help parameter `hc` of the curve gives the start of the solve. O(k) in the iterations of a solve.
///
/// An ellipse goes to the line case of `DCM2_ellipse_intersection_point` (0x446230, [`ellipse_line_intersection`]),
/// near the point of `hc`. Each other curve goes to the line case of `DCM2_parametric_intersection_point` (0x782630,
/// [`parametric_line_intersection`]) from `parameter(true)` of `hc`.
///
/// # Panics
///
/// For the panics of the two functions and of the evaluators.
fn curve_line_intersection(
    curve: &BondGeometry,
    hc: &HelpParameter,
    line: &BondGeometry,
    globals: &BondGlobals,
) -> Option<(f64, Vec2)> {
    let ctx = &globals.view;
    if curve.kind == GeometryKind::ELLIPSE {
        return ellipse_line_intersection(curve, help_parameter_point(curve, hc, ctx), line, globals);
    }
    parametric_line_intersection(curve, hc.parameter(ctx.state, true), line, globals)
}

/// `DCM2_gm_normal_tp(g1, h1, g2, h2, h1′, h2′, nr)` (0x5d0780) of a curve and a line, in the two orders: a line
/// first starts the function again with the curve first. `out` is the output help parameter of the curve before the
/// call. The result is the new help parameter of the curve and the new help point of the line, or `None` for the
/// result 0 (the outputs do not change). The two functions do not read the help point of the line. O(k) in the
/// iterations of a solve.
///
/// An ellipse goes to `DCM2_ellipse_normal_tp` (0x4485a0, [`ellipse_line_normal_tp`]), and the types 4 to 6 and 18 to
/// 21 go to `DCM2_parametric_normal_tp` (0x783620, [`parametric_line_normal_tp`]).
///
/// # Panics
///
/// For the panics of the two functions.
fn curve_line_normal_tp(
    curve: &BondGeometry,
    hc: &HelpParameter,
    line: &BondGeometry,
    limits: ParametricLimits,
    globals: &BondGlobals,
    out: HelpParameter,
) -> Option<(HelpParameter, Vec2)> {
    if curve.kind == GeometryKind::ELLIPSE {
        return Some(ellipse_line_normal_tp(curve, hc, line, globals, out));
    }
    parametric_line_normal_tp(curve, hc, line, limits, globals, out)
}

/// `DCM2_gm_normal_np(g1, g2, h1, h2)` (0x5d1650) of a curve and a line with no help object on the curve, in the two
/// orders: a line first starts the function again with the curve first. The result is the new help parameter of the
/// curve and the new help point of the line. O(1).
///
/// # Panics
///
/// For a curve that is not an ellipse: `DCM2_parametric_normal_np` (0x777930) with `DCM2_gm_generate_dimensions`
/// comes with task B.3.
fn curve_line_normal_np(curve: &BondGeometry, line: &BondGeometry, globals: &BondGlobals) -> (HelpParameter, Vec2) {
    assert!(
        curve.kind == GeometryKind::ELLIPSE,
        "DCM2_parametric_normal_np (0x777930) of a line and the curve type {} in get_help_points (0x73fa20) comes with \
         task B.3",
        curve.kind.0
    );
    ellipse_line_normal_np(curve, line, globals)
}

impl<F: Application> System<F> {
    /// The help points of a NORMAL `d` between a line and a parametric curve, in the sequence of the bonds:
    /// `DCM2_normal_d_node::get_help_points(h1, h2, nr, relax)` (0x73fa20). O(k) in the iterations of the solve.
    ///
    /// `prepare_for_resolve` (0x743750) gives `relax` = `true`. `relax_help_points(false)` (0x740240) of `satisfied`
    /// gives `false`, and then `normal_rotation` has no effect: the original computes `relax & normal_rotation`.
    ///
    /// The help parameter of the curve starts with `DCM2_dim_end::dm_help_point` (0x38c0c0) of its end: the
    /// manager globals byte +146 is 0, thus `DCM2_dimension_data::frustum_dimension_parameter` (0x386340) gives
    /// `parameter(true)` of the help object of the end, and `new_parameter` (slot 8) writes it into the limits of
    /// the curve. A locked help object (+28 or +32 is 1) gives +28 = 1. An end with no help object gives
    /// `new_parameter(0.0)`. The help vector of the line starts at the point of the line (slot 169).
    ///
    /// With a help object on the curve end (the decompiled labels 11 and 22): the point of the help parameter
    /// (`vector(true)`) goes onto the line (`DCM2_gm_projected_point`), unless the projection fails. Then with
    /// `normal_rotation` ([`Self::normal_rotation`]), [`Self::relax_normal_curve`]. Without it, a curve first
    /// gives `DCM2_gm_normal_tp` ([`curve_line_normal_tp`]), and a line first gives it only if the side of the p
    /// node of the curve (`DCM2_g_node::parameter_node(d)`, then `discon_side`) is 2.
    ///
    /// With no help object on the curve end (the decompiled label 16): with `normal_rotation`,
    /// `DCM2_gm_intersection_point` with the two help points as the outputs. Without it, `DCM2_gm_normal_np`
    /// ([`curve_line_normal_np`]).
    ///
    /// The `nr_info` of the original gives no discontinuity for the curves of the port. The result of the original
    /// (0 for a failed solve) is in [`Self::curve_normal_help_points_with_result`]: `prepare_for_resolve` (0x743750)
    /// does not read it.
    ///
    /// # Panics
    ///
    /// - For a line end with a help object (`dm_help_point` of a line, task B.3).
    /// - For the near point (`DCM2_gm_near_point`, 0x5ccef0) of a failed intersection with no help object (task B.3).
    /// - For the panics of [`Self::relax_normal_curve`], [`curve_line_normal_tp`], and [`curve_line_normal_np`].
    pub(super) fn curve_normal_help_points(&self, d: Id<DNode>, relax: bool) -> [EndHelp; 2] {
        self.curve_normal_help_points_with_result(d, relax).0
    }

    /// [`Self::curve_normal_help_points`] with the result of `get_help_points` (0x73fa20), or `None` for the paths
    /// of `relax_normal_parameters` and `DCM2_gm_intersection_point` (only `relax` takes them). O(k) in the
    /// iterations of the solve.
    ///
    /// - A line first with a side of the p node that is not 2 gives 1 with no `DCM2_gm_normal_tp`.
    /// - `DCM2_gm_normal_tp` gives its result: 1 for an ellipse (the line case of `DCM2_ellipse_normal_tp`, 0x4485a0,
    ///   gives 1), and the result of `DCM2_parametric_normal_tp` (0x783620) for the other curves.
    /// - `DCM2_gm_normal_np` of an ellipse gives 1 (the line case of `DCM2_ellipse_normal_np`, 0x449160).
    ///
    /// # Panics
    ///
    /// As [`Self::curve_normal_help_points`].
    pub(super) fn curve_normal_help_points_with_result(
        &self,
        d: Id<DNode>,
        relax: bool,
    ) -> ([EndHelp; 2], Option<bool>) {
        let [b1, b2] = self.d_nodes[d].bonds;
        let [g1, g2] = [b1, b2].map(|h| self.bonds[h].g_node);
        let line_first = self.geometry(g1).kind == GeometryKind::LINE;
        let (line, curve) = if line_first { (g1, g2) } else { (g2, g1) };
        let (line_end, curve_end) = if line_first { (0, 1) } else { (1, 0) };
        let data = &self.d_nodes[d].data;
        assert!(
            !data.help_points[line_end],
            "DCM2_dim_end::dm_help_point (0x38c0c0) of the line end of a NORMAL in get_help_points (0x73fa20) comes \
             with task B.3"
        );
        let globals = self.bond_globals();
        let ctx = &globals.view;
        let (gl, gc) = (self.bond_geometry(line), self.bond_geometry(curve));
        let limits = curve_limits(&gc);
        let tol = globals.epsilon;
        let mut hc = HelpParameter::new(false);
        let mut hl = gl.value(ctx);
        let has_help = data.help_points[curve_end];
        if has_help {
            let end = data.parameters[curve_end].expect("a curve end with a help point has a help parameter");
            hc.new_parameter(end.help.parameter(ctx.state, true), limits, tol);
            if end.help.locked() {
                hc.dword_28 = 1;
            }
        } else {
            hc.new_parameter(0.0, limits, tol);
        }
        let rotation = relax && self.normal_rotation(d);
        let result;
        if has_help {
            let (projected, failed) = gm_projected_point(help_parameter_point(&gc, &hc, ctx), &gl, &globals);
            if !failed {
                hl = projected;
            }
            if rotation {
                (hc, hl) = self.relax_normal_curve(&gc, hc, &gl, hl, &globals);
                result = None;
            } else {
                // A line first asks the side of the p node of the curve (`parameter_node`, then `discon_side`) only
                // after the projection. A side that is not 2 keeps the two help points (the result 1).
                let side = if line_first {
                    self.existing_p_node(curve, d)
                        .map_or(PN_DEFAULT, |p| self.p_node_discon_side(p))
                } else {
                    PN_DEFAULT
                };
                if side == PN_DEFAULT {
                    let tp = curve_line_normal_tp(&gc, &hc, &gl, limits, &globals, hc);
                    result = Some(tp.is_some());
                    if let Some((c, l)) = tp {
                        (hc, hl) = (c, l);
                    }
                } else {
                    result = Some(true);
                }
            }
        } else if !rotation {
            (hc, hl) = curve_line_normal_np(&gc, &gl, &globals);
            result = Some(true);
        } else {
            result = None;
            let Some((t, p)) = curve_line_intersection(&gc, &hc, &gl, &globals) else {
                panic!(
                    "DCM2_gm_near_point (0x5ccef0) of a line and a curve with no intersection in get_help_points \
                     (0x73fa20) comes with task B.3"
                )
            };
            hc.new_parameter(t, limits, tol);
            hl = p;
        }
        let (hc, hl) = (EndHelp::Parameter(hc), EndHelp::Vector(hl));
        (if line_first { [hl, hc] } else { [hc, hl] }, result)
    }

    /// `relax_normal_parameters(g1, h1, g2, h2, data, nr)` (0x73d850) of a curve with the help parameter `hc` and a
    /// line with the help vector `hl`, in the two orders. The result is the new help parameter and the new help
    /// vector. O(k) in the iterations of the solve.
    ///
    /// 1. Two new help points (`DCM2_new_help_point` with the `unmapped` byte of each input) get the inputs
    ///    (`new_value`, slot 6).
    /// 2. `DCM2_gm_intersection_point` ([`curve_line_intersection`]) writes them: the new parameter goes into the
    ///    limits (`new_parameter`), and the line gets the point of the curve.
    /// 3. If the curve and the line do not intersect, `DCM2_gm_turning_point` with the curve first: the line case of
    ///    `DCM2_ellipse_turning_point` (0x446fb0, [`ellipse_line_turning_point`]) for an ellipse, else of
    ///    `DCM2_parametric_turning_point` (0x781de0, [`line_turning_point_with_info`] with the solving mode 0).
    /// 4. A failed parametric turning point: if the `nr_info` of the solve hit the lower or the upper limit of the
    ///    curve (`DCM2_nr_info::hit_minimum` and `hit_maximum`, [`NrInfo`]), the new help parameter gets
    ///    `new_parameter(t_final)` (slot 8): the result of the 1-D solve (+48), because the geometry +40 is null. The
    ///    `nr_info` of a 1-D solve has no line, thus the new help vector keeps the input `hl`.
    /// 5. An input that is not locked (+28 and +32 are not 1) gets its new help point (`new_value`). The help vector
    ///    of the line is new, thus it is not locked.
    ///
    /// # Panics
    ///
    /// For the panics of the solves.
    fn relax_normal_curve(
        &self,
        gc: &BondGeometry,
        hc: HelpParameter,
        gl: &BondGeometry,
        hl: Vec2,
        globals: &BondGlobals,
    ) -> (HelpParameter, Vec2) {
        let ctx = &globals.view;
        let limits = curve_limits(gc);
        let mut oc = HelpParameter::new(hc.unmapped);
        oc.new_value(&hc, ctx.state);
        let ol = if let Some((t, p)) = curve_line_intersection(gc, &hc, gl, globals) {
            oc.new_parameter(t, limits, globals.epsilon);
            p
        } else if gc.kind == GeometryKind::ELLIPSE {
            let mut ol = HelpVector::default();
            ellipse_line_turning_point(gc, &hc, gl, &mut oc, &mut ol, globals);
            ol.vector(ctx.state, true)
        } else {
            match line_turning_point_with_info(gc, &hc, gl, globals, 0) {
                (Some((tc, tl)), _) => {
                    oc.new_value(&tc, ctx.state);
                    tl.vector(ctx.state, true)
                }
                (None, info) => {
                    let nr = NrInfo::of_solve(info);
                    let accuracy = limits.accuracy(globals.epsilon);
                    if nr.hit_minimum(limits, accuracy) || nr.hit_maximum(limits, accuracy) {
                        oc.new_parameter(nr.result, limits, globals.epsilon);
                    }
                    hl
                }
            }
        };
        let mut hc = hc;
        if !hc.locked() {
            hc.new_value(&oc, ctx.state);
        }
        (hc, ol)
    }

    /// `DCM2_normal_d_node::relax_help_points(false, h1, h2)` (0x740240) of `satisfied` (0x741280) for a NORMAL `d`
    /// between a line and a parametric curve: the local help points of the two ends, in the sequence of the bonds, or
    /// `None` for an end with no help object (`help_point_available`), as `satisfied` gives a null pointer. The
    /// function writes nothing into the dimension data. O(k) in the iterations of the solve.
    ///
    /// For the first end, then the second end, with a help object: a support d node (`support(2)` or `support(3)`)
    /// whose `support_help_point` (slot 260) gives a help point writes it into the local help point (slot 28,
    /// `set_value`). Else the first such end calls `get_help_points(h1, h2, null, false)` (0x73fa20,
    /// [`Self::curve_normal_help_points`]), which writes the two local help points.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::support_help_point`] and of [`Self::curve_normal_help_points`].
    pub(super) fn normal_local_help_points(&self, d: Id<DNode>) -> [Option<EndHelp>; 2] {
        let supports = self.normal_supports(d);
        let available = self.d_nodes[d].data.help_points;
        let mut help = [None; 2];
        let mut computed = false;
        for i in 0..2 {
            if !available[i] {
                continue;
            }
            if let Some(p) = supports[2 + i].and_then(|s| self.support_help_point(s)) {
                help[i] = Some(match p {
                    EndHelp::Parameter(h) => {
                        // Slot 28 of a new help parameter: in the state 0, `set_value` writes slot 0, and
                        // `parameter(true)` then gives the base 0.0.
                        let state = self.globals.apply_state;
                        let mut local = HelpParameter::new(false);
                        local.set_value(state, h.parameter(state, true));
                        EndHelp::Parameter(local)
                    }
                    // The help point of a line end: `l_pa_normal_satisfied` does not read it.
                    vector @ EndHelp::Vector(_) => vector,
                });
            } else {
                if !computed {
                    help = self.curve_normal_help_points(d, false).map(Some);
                }
                computed = true;
            }
        }
        [0, 1].map(|i| help[i].filter(|_| available[i]))
    }

    /// `l_pa_normal_satisfied(line, hl, curve, hc, side)` (0x741030) of `DCM2_normal_d_node::satisfied` (0x741280):
    /// the geometric test of a NORMAL between the line and the curve, with the local help parameter `hc` of the curve
    /// end ([`Self::normal_local_help_points`]) and the discontinuity side `side` of the curve end (slot 10 of the
    /// dimension data, `pn_discon_side(curve)`, 0x382930). O(k) in the iterations of the solve.
    ///
    /// 1. With a side that is not 2, or with no `hc`, the result is `true`.
    /// 2. t = `hc.parameter(true)`. u is the unit tangent of the curve at t (slot 61 with `true` and the side 2, then
    ///    `D3U_normalise`), and d the direction of the line (slot 52 with `(true, true)`).
    /// 3. A new help parameter hc′ of the curve (`DCM2_help_point(curve, false)`). If A > |d · u| (`comisd` with
    ///    `ja`: a NaN does not take this branch), hc′ gets `new_parameter(t)`. Else `DCM2_gm_normal_tp(line, hl,
    ///    curve, hc, hl′, hc′, null)` ([`curve_line_normal_tp`]) writes hc′, and a result 0 gives `false`.
    /// 4. Slot 85 of the curve (`parameter_values_equal`) of `hc′.parameter(true)` and t: `false` gives `false`.
    /// 5. The result is |`DCM2_gm_distance_to_point`(`hc′.vector(true)`, line)| ≤ L (`comisd` with `setbe`: a NaN
    ///    gives `true`).
    ///
    /// The line help point hl does not change the result: the two functions of `DCM2_gm_normal_tp` do not read it.
    ///
    /// # Panics
    ///
    /// For the panics of the evaluators, of [`curve_line_normal_tp`], and of [`Self::parameter_values_equal`].
    pub(super) fn l_pa_normal_satisfied(
        &self,
        line: Id<GNode>,
        curve: Id<GNode>,
        hc: Option<EndHelp>,
        side: i32,
    ) -> bool {
        let Some(hc) = hc else {
            return true;
        };
        if side != PN_DEFAULT {
            return true;
        }
        let EndHelp::Parameter(hc) = hc else {
            panic!("l_pa_normal_satisfied (0x741030) with a help vector on the curve comes with task B.4")
        };
        let globals = self.bond_globals();
        let ctx = &globals.view;
        let (gl, gc) = (self.bond_geometry(line), self.bond_geometry(curve));
        let limits = curve_limits(&gc);
        let t = hc.parameter(ctx.state, true);
        let (_, tangent) = parametric_point(&gc, ctx, t, PN_DEFAULT);
        let u = tangent.normalised();
        let direction = gl.line_direction(ctx, true, true);
        let mut out = HelpParameter::new(false);
        if globals.angular > direction.dot(u).abs() {
            out.new_parameter(t, limits, globals.epsilon);
        } else {
            let Some((c, _)) = curve_line_normal_tp(&gc, &hc, &gl, limits, &globals, out) else {
                return false;
            };
            out = c;
        }
        let state = ctx.state;
        if !self.parameter_values_equal(curve, out.parameter(state, true), hc.parameter(state, true)) {
            return false;
        }
        let p = help_parameter_point(&gc, &out, ctx);
        jbe(gm_distance_to_point(p, &gl, ctx).abs(), globals.linear)
    }
}

/// Return the g node of the curve end and the g node of the line end of a NORMAL between a line and a curve. O(1).
pub(super) fn line_and_curve<F: Application>(s: &System<F>, d: Id<DNode>) -> Option<(Id<GNode>, Id<GNode>)> {
    let [g1, g2] = s.d_nodes[d].bonds.map(|h| s.bonds[h].g_node);
    let (k1, k2) = (s.geometry(g1).kind, s.geometry(g2).kind);
    if k1 == GeometryKind::LINE && is_curve(k2) {
        Some((g1, g2))
    } else if k2 == GeometryKind::LINE && is_curve(k1) {
        Some((g2, g1))
    } else {
        None
    }
}
