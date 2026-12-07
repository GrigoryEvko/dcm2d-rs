//! The roots and the constructions of one bond of a line and a parametric curve (task G.7, notes section 123): the
//! indexes 31 (a line that moves with a curve partner) and 85 (a curve that moves with a line partner) of
//! `DCM2_geometry_solver::root_from_one` (0x58c180) and `compute_from_one` (0x58e350).
//!
//! - 31: [`r_l_pa`], [`t_l_pa`], and [`t_l_pa_translate`]. `DCM2_r_l_pa_a` gives 0, and `DCM2_t_l_pa_a` is
//!   `DCM2_t_l_l_a(T, null)`.
//! - 85: [`r_pa_l`], [`t_pa_l`], and [`t_pa_l_a`]. `DCM2_r_pa_l_a` gives 0.
//!
//! Only [`r_l_pa`] is measured. `gdb` measured the 9 calls of `x2_comsol_spline`: the TANGENT 56 between the line 2 and the interpolating spline 53,
//! from the add of step 357 (`DCM2_d_node::activate`) and from `re_evaluate` (`initialise_nodes` and `resolve_more`).
//! Each call is from `DCM2_rigid_set_g_root` and takes the same path:
//!
//! - The side of the end of the spline (`pn_discon_side_f`) is 2. `dm_get_parameter` gives 1, and the discontinuity of
//!   its `nr_info` is null.
//! - The start shape of the spline (+512) and the temporary shape (+1384) are null, thus `DCM2_temp_shape_change`
//!   (0x5c9690) does not change the curve.
//! - The alignment is not specified (the flags +120 are 0x28000000 or 0x28000010), and P′·D ≥ 0 gives
//!   `set_alignment_on_dim_data(true, true)`.
//!
//! The first call solves the tangent point from the help parameter 0 in 6 Newton steps, with the bound path at the
//! lower limit, to t = 0.13118174322832354 (0x3FC0CA90387FBBD0). A trace of the port gave the same bits of x, r, and d
//! at each of the 11 calls of `get_data`, and of t, P, and P′. Each call starts at the help parameter 0. In the last 5
//! calls the line is tangent at t = 0, thus the first residual is solved.
//!
//! The start shape comes only with a shape changer (the node data +392): `initialise_shape_changer` (0x997f70),
//! `spline_update` (0x999b90), and `spline_update_int` (0x997ff0) with a change make the two. The port has no shape
//! changer (refer to `System::spline_update_int`), thus no start shape.

use d3u::geom::Vec2;

use super::bond::{BondData, BondGlobals};
use super::ellipse::{
    current_parameter_f, dm_get_parameter, dm_set_help_parameter, dm_set_help_parameter_with_info, pn_discon_side_f,
};
use super::geometry::BondGeometry;
use super::parametric_bounds::GenBounds;
use super::points_lines::pp_lpa::{curve_geometry, curve_limits, curve_max_step};
use super::spline_root::{NrSolveInfo, PN_DEFAULT, improve_curve_solution, parametric_derivatives, parametric_point};
use crate::measure::parametric::CurveData;
use crate::model::dimension::flags;
use crate::model::kinds::GeometryKind;
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;
use crate::system::newton_1d::{Newton1d, Nr1Geometry, Nr1Interface, Nr1Limits};

/// The root of a line that moves with a parametric partner: `DCM2_r_l_pa(b)` (0x78a6e0). The result is 0. O(k) in the
/// iterations of the solve of the tangent point.
///
/// 1. p = `gm_value` and D = `gm_direction` of the line.
/// 2. The side of the end of the partner ([`pn_discon_side_f`]) 2 gives t of [`dm_get_parameter`] on the end of the
///    partner, with the line as the other geometry (`other_dim_end` of +24). The original does not read the result.
///    For a spline the solve is the tangent point in the direction D (`DCM2_parametric_turning_point` with a line).
///    The discontinuity of the `nr_info` is null: the port has no discontinuity map of a spline.
/// 3. P and P′ of the partner at t (slot 61 with `true` and the side), in a `DCM2_temp_shape_change(g, false)`, which
///    has no effect with no start shape.
/// 4. v = (P − p) × D (`D3U_vec2::operator*`), and the root is 2 if v > 0 (`comisd` with `setnbe`, thus a NaN gives
///    1), else 1.
/// 5. With no specified alignment (0x40 of the data), the side is P′·D ≥ 0 (`D3U_vec2::operator%`, `comisd` with
///    `jnb`, thus a NaN gives `false`).
/// 6. With a specified alignment and the flag 0x80 of the data clear, the side is `false` if −A > P′·D (`comisd`
///    with `ja`, thus a NaN gives `true`), with A the angular resolution (manager +96). With the flag 0x80, the side
///    is the flag 0x10 of the data (0x78a806 thru 0x78a93a).
/// 7. `set_alignment_on_dim_data(side, true)`.
///
/// The sides other than 2 give t of [`current_parameter_f`] of the end of the partner (0x78a74f). The measured calls
/// do not take that path or the path of step 6. The path of a discontinuity of the `nr_info` (the
/// `DCM2_discontinuity_checker` at 0x78a8d8) does not occur: the discontinuity maps of the port hold no
/// discontinuity.
///
/// # Panics
///
/// - For a partner that is not a spline or an ellipse, and for a bond with no dimension data (the original reads a
///   null dimension end).
/// - For the panics of [`dm_get_parameter`], [`current_parameter_f`], and of the evaluator (a spline with a side other
///   than 2 stops at `discon_evaluator`). An ellipse partner stops at the turning point of an ellipse and a line
///   (task B.3).
pub fn r_l_pa(b: &mut BondData) -> i32 {
    let globals = b.globals;
    let ctx = globals.view;
    let p = b.gm_value();
    let direction = b.gm_direction();
    let curve = *b.fixed();
    // The conic partner stays a stop: after it, the feat seed 3902 gets to `tc_implied_circle_on_curve_2` (0x9f1720,
    // a rule that the port skips), whose `DCM2_st_circle_on_curve_case_2` reads a line with no cache.
    assert!(
        matches!(
            curve.kind,
            GeometryKind::ELLIPSE | GeometryKind::PARAMETRIC | GeometryKind::SPLINE | GeometryKind::OFFSET_ELLIPSE
        ),
        "DCM2_r_l_pa (0x78a6e0) of the partner type {} comes with task G.7",
        curve.kind.0
    );
    let data = b
        .dimension
        .expect("DCM2_r_l_pa (0x78a6e0) of a bond with no dimension data reads a null dimension end (+24)");
    let partner_first = !b.order;
    let side = pn_discon_side_f(b);
    let t = if side == PN_DEFAULT {
        // The discontinuity of the `nr_info` is null for a spline and an ellipse of the port.
        dm_get_parameter(&data, partner_first, &curve, b.moving(), &globals).1
    } else {
        current_parameter_f(&data, partner_first, &ctx)
    };
    let (point, first) = parametric_point(&curve, &ctx, t, side);
    let v = (point - p).cross(direction);
    b.set_root(i32::from(v > 0.0) + 1);
    let side = if b.alignment_specified() {
        let f = b
            .dimension
            .expect("a specified alignment needs the dimension data")
            .flags;
        if f & flags::ALIGNMENT_LOCKED == 0 {
            // `comisd` with `ja` to the side `false` (0x78a930).
            crate::branch::jbe(-globals.angular, first.dot(direction))
        } else {
            f & flags::MEASURED_SIDE != 0
        }
    } else {
        first.dot(direction) >= 0.0
    };
    b.set_alignment_on_dim_data(side, true);
    0
}

/// `CSWTCH_480` (0xBA2060) of `DCM2_t_l_pa`, and the test of the states 7 to 9: the apply-transforms states (g2
/// globals +0) in which the `nr_info` of the construction gets the solving mode 1 (+64). The states 2, 5, 6, 12, and
/// 13 of the table, and 7 to 9. `DCM2_t_l_pa_translate` writes the mode 1 in each state.
#[must_use]
pub const fn solving_mode_of_state(state: i32) -> i32 {
    match state {
        2 | 5..=9 | 12 | 13 => 1,
        _ => 0,
    }
}

/// The side of the end of the partner and t: `pn_discon_side_f`, then `dm_get_parameter` on the end of the partner
/// (`other_dim_end` of +24) with the `nr_info` of the construction, in the order of `DCM2_t_l_pa`. The result of
/// `dm_get_parameter` is not read.
///
/// # Panics
///
/// For the panics of the two `dm_get_parameter` functions.
fn partner_parameter(b: &BondData, data: &crate::model::dimension::DimensionData, mode: i32) -> f64 {
    let globals = b.globals;
    let curve = b.fixed();
    if curve.kind == GeometryKind::SPLINE {
        super::spline_root::dm_get_parameter_in_mode(data, !b.order, curve, b.moving(), &globals, mode).1
    } else {
        dm_get_parameter(data, !b.order, curve, b.moving(), &globals).1
    }
}

/// The construction of a line that moves with a parametric partner: `DCM2_t_l_pa(b, T)` (0x78a1a0). The line turns
/// about its point to the direction of the tangent of the partner, then moves along the normal of the tangent. The
/// result is [`TStatus::Exact`], or [`TStatus::Failed`] for a tangent shorter than ε₁₀. O(k) in the iterations of the
/// solve of the tangent point.
///
/// 1. v = +64. If the root ([`BondData::kept_root`]) is not 1, v = −v. p = `gm_value` and D = `gm_direction` of the
///    line.
/// 2. A new `nr_info` of the data gets the solving mode 1 in the states of [`solving_mode_of_state`].
///    `dm_get_parameter` on the end of the partner gives t (0x78a293), then `pn_discon_side_f` gives the side.
/// 3. P and P′ of the partner at t (slot 61 with `true` and the side). The side 2 reads the discontinuity of the
///    `nr_info` first, which is null in the port.
/// 4. If ε₁₀ > |P′| (`comisd` with `jbe`, thus a NaN continues), the result is 0 with no change. Else u = P′/|P′|.
/// 5. With a specified alignment, or with a locked help object (+28 or +32 is 1) at the end of the partner
///    (`enquire_help_point_f`), u becomes −u if the alignment byte (+240) is clear. Else u becomes −u if 0 > u·D
///    (`comisd` with `ja`, thus a NaN keeps u).
/// 6. c = u·D and s = u × D. `then_rotate(p, s, c, L, A, ε₁₀)` (0xb199c0), then `then_translate(((P − p) × u + v)·(u.y,
///    −u.x))`.
/// 7. [`dm_set_help_parameter`] of the partner with t, and the result 2.
///
/// # Panics
///
/// For a bond with no dimension data, and for the panics of `dm_get_parameter` (with the mode 1, a failed 1-D solve
/// stops in `DCM2_newtraph_1D::run_solver` at `step_over_turning_pt`, task B.2) and of the evaluator.
pub fn t_l_pa(b: &mut BondData, t: &mut Transform2d) -> TStatus {
    let globals = b.globals;
    let ctx = globals.view;
    let v = if b.kept_root() == 1 { b.value } else { -b.value };
    let p = b.gm_value();
    let direction = b.gm_direction();
    let data = b
        .dimension
        .expect("DCM2_t_l_pa (0x78a1a0) of a bond with no dimension data reads a null dimension end (+24)");
    let mode = solving_mode_of_state(ctx.state.0);
    let parameter = partner_parameter(b, &data, mode);
    let side = pn_discon_side_f(b);
    let curve = *b.fixed();
    let (point, first) = parametric_point(&curve, &ctx, parameter, side);
    let len = first.length();
    if !crate::branch::jbe(globals.epsilon, len) {
        return TStatus::Failed;
    }
    let mut u = Vec2::new(first.x / len, first.y / len);
    let partner = end_index(!b.order);
    let locked =
        data.parameters[partner].is_some_and(|e| e.help.locked()) || data.vectors[partner].is_some_and(|e| e.locked());
    if b.alignment_specified() || locked {
        if !b.alignment {
            u = -u;
        }
    } else if 0.0 > u.dot(direction) {
        u = -u;
    }
    let c = u.dot(direction);
    let s = u.cross(direction);
    t.then_rotate_composed(p, s, c, globals.linear, globals.angular, globals.epsilon);
    let normal = Vec2::new(u.y, -u.x);
    t.then_translate(normal * ((point - p).cross(u) + v));
    if let Some(d) = b.dimension.as_mut() {
        dm_set_help_parameter(d, !b.order, curve.kind, parameter, ctx.state);
    }
    TStatus::Exact
}

/// `DCM2_l_pa_translate_data` (vtable 0xdfae48, a `DCM2_parasolve_NR1D`): the interface of the 1-D Newton solve of
/// [`t_l_pa_translate`] for the parameter of the curve where the unit tangent T points along the direction w. The
/// fields give their offsets. The byte +16, which only slot 5 (a discontinuity) writes, stays 0.
///
/// The slots 0, 1, 4, 6, 8 thru 12 are the base functions of `DCM2_parasolve_NR1D`, as in
/// [`super::points_lines::pp_lpa::PpLpaData`]. Slot 7 is the base `NR1_zero_deriv_tolerance` (0x2e13e0), which writes
/// nothing.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct LPaTranslateData<'a> {
    /// The curve (+8)
    pub curve: BondGeometry<'a>,
    /// The direction w (+24): the direction of the line, negated if the alignment byte (+240) of the bond is clear
    pub along: Vec2,
    /// The globals of the curve: A (manager +96), ε₁₀ (manager +104), and Lg (g2 +88)
    pub globals: BondGlobals,
}

impl LPaTranslateData<'_> {
    /// `DCM2_l_pa_translate_data::get_data(&r, &d, c)` (0x785da0) with the unit tangent T and its derivative T′:
    /// r = `atan2(w × T, w·T)` in [−π, π] (a value more than π decreases by 2π, then a value less than −π increases
    /// by 2π, with `comisd` and `jbe`, thus a NaN does not change) and d = T × T′. The result is `true`. O(1).
    fn residual(&self, tangent: Vec2, tangent_derivative: Vec2) -> (f64, f64) {
        let x = self.along.dot(tangent);
        let mut r = d3u::maths::atan2(self.along.cross(tangent), x);
        if r > core::f64::consts::PI {
            r -= core::f64::consts::TAU;
        }
        if -core::f64::consts::PI > r {
            r += core::f64::consts::TAU;
        }
        (r, tangent.cross(tangent_derivative))
    }
}

impl Nr1Interface for LPaTranslateData<'_> {
    /// `DCM2_parasolve_NR1D::NR1_data(r, d, x)` (0x76e870) with the curve data at x and the side `DCM_PN_DEFAULT`,
    /// then the residual of `get_data` (0x785da0) with T and T′ of [`parametric_derivatives`]. The result is `true`. O(p²) in the degree of
    /// a spline.
    fn data(&mut self, r: &mut f64, d: &mut f64, x: f64) -> bool {
        let e = parametric_derivatives(&self.curve, x, PN_DEFAULT, &self.globals);
        (*r, *d) = self.residual(e.tangent, e.tangent_derivative);
        true
    }

    /// `DCM2_l_pa_translate_data::NR1_solved(r)` (0x7939c0): A > |r|.
    fn solved(&self, r: f64) -> bool {
        self.globals.angular > r.abs()
    }

    /// `DCM2_l_pa_translate_data::NR1_solved_low(r)` (0x7939e0): A > |r|.
    fn solved_low(&self, r: f64) -> bool {
        self.globals.angular > r.abs()
    }

    fn max_step(&self) -> Option<f64> {
        curve_max_step(&self.curve)
    }

    fn limits(&self) -> Nr1Limits {
        curve_limits(&self.curve)
    }

    fn geometry(&self) -> Option<Nr1Geometry> {
        Some(curve_geometry(&self.curve, &self.globals))
    }

    /// `DCM2_newtraph_1D::improve_solution()` (0x747980): [`improve_curve_solution`]. O(p²) in the degree.
    fn improve_solution(&mut self, solver: &mut Newton1d) {
        let (curve, globals) = (self.curve, self.globals);
        improve_curve_solution(self, &curve, &globals, solver);
    }

    /// The `DCM2_gen_bound_handler` of a parametric curve with discontinuities (slot 199 of the curve). O(1).
    fn gen_bounds(&self) -> Option<GenBounds<'_>> {
        GenBounds::of(&self.curve, &self.globals)
    }

    /// `get_data(&r, &d, c)` (0x785da0) with the tangents of the curve data. O(1).
    fn curve_data_residual(&mut self, c: &CurveData) -> Option<(bool, f64, f64)> {
        let (tangent, tangent_derivative) = c.tangents(self.globals.epsilon);
        let (r, d) = self.residual(tangent, tangent_derivative);
        Some((true, r, d))
    }

    /// `DCM2_l_pa_translate_data::NR1_solved_at_g1_dcon` (0x785630).
    ///
    /// # Panics
    ///
    /// Always: the discontinuity checker (`DCM2_discontinuity_checker::line_solved`) comes with task CB.P.
    fn solved_at_g1_dcon(&mut self) -> Option<bool> {
        panic!(
            "DCM2_l_pa_translate_data::NR1_solved_at_g1_dcon (0x785630, DCM2_discontinuity_checker::line_solved) comes \
             with task CB.P"
        )
    }
}

/// The construction of a line that moves only by a translation with a parametric partner: `DCM2_t_l_pa_translate(b,
/// T)` (0x78d5c0), the case of `compute_from_one` with the byte +1657, and the last step of [`t_ll_lpa`]. The result
/// is [`TStatus::Exact`], or [`TStatus::Failed`]. O(k) in the iterations of the solves.
///
/// 1. v = +64, and v = −v if the root is not 1. p = `gm_value` and D = `gm_direction` of the line.
/// 2. A new `nr_info` of the data with the solving mode 1. `DCM2_dm_relax_parameter` on the end of the partner
///    (`order` byte +40 ≠ 1) gives t. A failure gives the result 0.
/// 3. P and P′ of the partner at t (slot 61 with `true` and `pn_discon_side_f`). If ε₁₀ > |P′|, the result is 0.
///    Else u = P′/|P′|.
/// 4. With a specified alignment: w = D if the byte +240 is set, else −D. If −A > w·u (`comisd` with `ja`, thus a NaN
///    does not solve), the solve of a [`LPaTranslateData`] of w from the current parameter of the partner
///    ([`current_parameter_f`]) with the option 10120 and the solving mode 0. The `nr_info` of the solver replaces the
///    `nr_info` of step 2. A success gives t of the solve, and P comes again from slot 61.
/// 5. `then_translate(((P − p) × D + v)·(D.y, −D.x))`, then `DCM2_dm_set_help_parameter` of the partner with t and the
///    `nr_info` ([`dm_set_help_parameter_with_info`]), and the result 2.
///
/// # Panics
///
/// - For a bond with no dimension data.
/// - A failed solve of the mode 1 in step 2 stops in `DCM2_newtraph_1D::run_solver` at `step_over_turning_pt` (task
///   B.2).
/// - For the panics of the solves and of the evaluator.
pub fn t_l_pa_translate(b: &mut BondData, t: &mut Transform2d) -> TStatus {
    let globals = b.globals;
    let ctx = globals.view;
    let v = if b.kept_root() == 1 { b.value } else { -b.value };
    let p = b.gm_value();
    let direction = b.gm_direction();
    let data = b
        .dimension
        .expect("DCM2_t_l_pa_translate (0x78d5c0) of a bond with no dimension data reads a null dimension end");
    let curve = *b.fixed();
    let (ok, mut parameter, mut info) = if curve.kind == GeometryKind::SPLINE {
        let (ok, t, info) =
            super::spline_root::dm_relax_parameter_with_info(&data, !b.order, &curve, b.moving(), &globals, 1);
        (ok, t, Some(info))
    } else {
        let (ok, t) = super::ellipse::dm_relax_parameter(&data, !b.order, &curve, b.moving(), &globals);
        (ok, t, None)
    };
    if !ok {
        return TStatus::Failed;
    }
    let side = pn_discon_side_f(b);
    let (mut point, first) = parametric_point(&curve, &ctx, parameter, side);
    let len = first.length();
    if globals.epsilon > len {
        return TStatus::Failed;
    }
    let u = Vec2::new(first.x / len, first.y / len);
    if b.alignment_specified() {
        let w = if b.alignment { direction } else { -direction };
        if !crate::branch::jbe(-globals.angular, w.dot(u)) {
            let start = current_parameter_f(&data, !b.order, &ctx);
            let mut si = LPaTranslateData {
                curve,
                along: w,
                globals,
            };
            let mut solver = Newton1d::default();
            let option = globals.minimize_help_parameter_change;
            let (solved, value) = solver.run_solver(&mut si, start, option, 0, globals.angular, globals.epsilon);
            info = Some(NrSolveInfo {
                status: solver.status,
                result: solver.result,
            });
            if solved {
                parameter = value.unwrap_or(start);
                point = parametric_point(&curve, &ctx, parameter, side).0;
            }
        }
    }
    let normal = Vec2::new(direction.y, -direction.x);
    t.then_translate(normal * ((point - p).cross(direction) + v));
    if let Some(d) = b.dimension.as_mut() {
        dm_set_help_parameter_with_info(d, !b.order, curve.kind, parameter, ctx.state, info);
    }
    TStatus::Exact
}

/// The construction of a line with an angle bond `a` and a distance bond `d` to a parametric partner:
/// `DCM2_t_ll_lpa(A, D, 0, T)` (0x78da90), from `DCM2_t_1d_1a` (0xb25c70) when the line of D has no preferred centre
/// and a curve partner (alias 3). The line turns about the point of the curve, then moves by a translation. The
/// result is the result of [`t_l_pa_translate`]. O(k) in the iterations of the solves.
///
/// 1. `dm_get_parameter` on the end of the partner of D (`other_dim_end` of +24) with the line as the other geometry
///    and a null `nr_info` gives t. The result is not read.
/// 2. P of the partner at t (slot 61 with `true` and `pn_discon_side_f(D)`).
/// 3. `DCM2_t_l_l_a(A, local, P)` writes a new identity transform. A copy of the line gets that transform, and T
///    becomes `local ∘ T` (`DCM2_transform_2d::apply(T, A, ε₁₀, false)`).
/// 4. A copy of D with the copy of the line (`load_geom` with `false`) gives [`t_l_pa_translate`]. The copy shares the
///    dimension data of D, thus the help parameter of the partner goes back into D.
///
/// # Panics
///
/// For a bond D with no dimension data, and for the panics of `dm_get_parameter`, of the evaluator, and of
/// [`t_l_pa_translate`].
pub fn t_ll_lpa(a: &BondData, d: &mut BondData, t: &mut Transform2d) -> TStatus {
    let globals = d.globals;
    let ctx = globals.view;
    let data = d
        .dimension
        .expect("DCM2_t_ll_lpa (0x78da90) of a bond with no dimension data reads a null dimension end (+24)");
    let curve = *d.fixed();
    let (_, parameter) = dm_get_parameter(&data, !d.order, &curve, d.moving(), &globals);
    // Slot 61 with only P (the decompiled line 28): a parametric curve of the application gets null outputs for P′ and P″.
    let point = super::spline_root::parametric_point_only(&curve, &ctx, parameter, pn_discon_side_f(d));
    let mut local = Transform2d::IDENTITY;
    super::points_lines::t_l_l_a(a, &mut local, Some(point));
    let view = *d.view();
    let mut copy = BondGeometry {
        copy: true,
        ..*d.moving()
    };
    copy.apply_transform(&local, &view);
    local.compose_onto(t, globals.angular, globals.epsilon, false);
    let mut moved = *d;
    moved.load_geom(copy, false);
    let status = t_l_pa_translate(&mut moved, t);
    d.dimension = moved.dimension;
    status
}

/// The parameter of the end of the curve that moves, with the line as the other geometry. The side 2 gives
/// `dm_relax_parameter` (`relax`) or `dm_get_parameter` on the end of the curve (the order byte +40, or the end +24)
/// with an `nr_info` of the mode 0, else [`current_parameter_f`] of that end. The result is the success and t.
///
/// # Panics
///
/// For a bond with no dimension data, and for the panics of the called functions.
fn moving_curve_parameter(b: &BondData, side: i32, relax: bool) -> (bool, f64) {
    let globals = b.globals;
    let data = b
        .dimension
        .expect("the parameter of a curve that moves with a line partner reads a null dimension end");
    let curve = b.moving();
    if side != PN_DEFAULT {
        return (true, current_parameter_f(&data, b.order, &globals.view));
    }
    if relax {
        super::ellipse::dm_relax_parameter(&data, b.order, curve, b.fixed(), &globals)
    } else {
        dm_get_parameter(&data, b.order, curve, b.fixed(), &globals)
    }
}

/// The root of a parametric curve that moves with a line partner: `DCM2_r_pa_l(b)` (0x78b080). The result is 0. O(k)
/// in the iterations of the solve.
///
/// 1. q = `gm_value_f` and D = `gm_direction_f` of the line.
/// 2. The side of the end of the curve (`pn_discon_side`) 2 gives t of `DCM2_dm_relax_parameter` on that end (the
///    order byte +40) with a new `nr_info`, whose discontinuity is null in the port. Other sides give
///    `current_parameter`.
/// 3. P and P′ at t (slot 61 with `true` and the side).
/// 4. The root is 2 if (P − q) × D > 0 (a NaN gives 1), else 1.
/// 5. `set_alignment_on_dim_data(P′·D > −A, false)`, with A the angular resolution (a NaN gives `false`).
///
/// # Panics
///
/// For the panics of the parameter and of the evaluator.
pub fn r_pa_l(b: &mut BondData) -> i32 {
    let globals = b.globals;
    let ctx = globals.view;
    let q = b.gm_value_f();
    let direction = b.gm_direction_f();
    let side = super::ellipse::pn_discon_side(b);
    let curve = *b.moving();
    let (_, t) = moving_curve_parameter(b, side, true);
    let (point, first) = parametric_point(&curve, &ctx, t, side);
    let v = (point - q).cross(direction);
    b.set_root(i32::from(v > 0.0) + 1);
    b.set_alignment_on_dim_data(first.dot(direction) > -globals.angular, false);
    0
}

/// The construction of an angle of a parametric curve that moves with a line partner: `DCM2_t_pa_l_a(b, T)`
/// (0x78b420). An ellipse (the type +140 is 3) turns about its centre: `DCM2_t_l_l_a(b, T, gm_value)`. Other curves
/// give `DCM2_t_l_l_a(b, T, null)`.
pub fn t_pa_l_a(b: &BondData, t: &mut Transform2d) -> TStatus {
    let centre = (b.moving_kind == GeometryKind::ELLIPSE).then(|| b.gm_value());
    super::points_lines::t_l_l_a(b, t, centre)
}

/// The construction of a parametric curve that moves with a line partner: `DCM2_t_pa_l(b, T, translate)` (0x78ab70),
/// with `translate` the byte +1657 of the solver (`DCM2_t_pa_l_translate`, 0x78b050, gives `true`). The curve turns
/// about its point P(t) so that its tangent is parallel to the line, then moves onto the line. The result is
/// [`TStatus::Exact`] or [`TStatus::Failed`]. O(k) in the iterations of the solve.
///
/// 1. The side of the end of the curve (`pn_discon_side`). The side 2 gives t of `dm_get_parameter` on the end of the
///    curve (+24) with a new `nr_info` of the data. A result that is not 1 gives 0 if `translate`. Other sides give
///    `current_parameter`.
/// 2. P and P′ at t (slot 61 with `true` and the side), u = `D3U_normalise(P′)`, D = `gm_direction_f`, and n = (D.y,
///    −D.x).
/// 3. With a specified alignment, u becomes −u if the alignment byte (+240) is clear. Else u becomes −u if u·D < 0 (a
///    NaN keeps u).
/// 4. R = `set_rotation(P, D × u, D·u, L)` of an identity transform. If `translate` and R is not the identity
///    (`am_i_identity(ε₁₀, Lg)`), the result is 0. Else T becomes R ∘ T (`DCM2_transform_2d::apply(T, A, ε₁₀,
///    false)`).
/// 5. k = 1 for the root 2, else −1. m = q + (k·v)·n with q = `gm_value_f` and v = +64. Then `then_translate((m + ((P
///    − m)·D)·D) − P)`.
/// 6. [`dm_set_help_parameter`] of the curve with t, and the result 2.
///
/// The path with a discontinuity of the `nr_info` does not occur: the discontinuity maps of the port hold no
/// discontinuity. The scale of the identity transform (`DCM2_identity_trf`) has the flag +8 at 0, thus its slot 1 is
/// not called.
///
/// # Panics
///
/// For the panics of the parameter, of the evaluator, and of `set_rotation` (a rotation shorter than L).
pub fn t_pa_l(b: &mut BondData, t: &mut Transform2d, translate: bool) -> TStatus {
    let globals = b.globals;
    let ctx = globals.view;
    let side = super::ellipse::pn_discon_side(b);
    let (ok, parameter) = moving_curve_parameter(b, side, false);
    if side == PN_DEFAULT && !ok && translate {
        return TStatus::Failed;
    }
    let curve = *b.moving();
    let (point, first) = parametric_point(&curve, &ctx, parameter, side);
    let mut u = first.normalised();
    let direction = b.gm_direction_f();
    let normal = Vec2::new(direction.y, -direction.x);
    if b.alignment_specified() {
        if !b.alignment {
            u = -u;
        }
    } else if u.dot(direction) < 0.0 {
        u = -u;
    }
    let c = direction.dot(u);
    let s = direction.cross(u);
    let mut r = Transform2d::IDENTITY;
    r.set_rotation_about(point, s, c, globals.linear);
    if translate && !r.am_i_identity(globals.epsilon, globals.accuracy) {
        return TStatus::Failed;
    }
    r.compose_onto(t, globals.angular, globals.epsilon, false);
    let k = if b.kept_root() == 2 { 1.0 } else { -1.0 };
    let m = b.gm_value_f() + normal * (k * b.value);
    let along = (point - m).dot(direction);
    t.then_translate((m + direction * along) - point);
    if let Some(d) = b.dimension.as_mut() {
        dm_set_help_parameter(d, b.order, curve.kind, parameter, ctx.state);
    }
    TStatus::Exact
}

/// The index of the end `first` of the dimension data: +32 (end 0) for the first end, +40 (end 1) for the other.
const fn end_index(first: bool) -> usize {
    if first { 0 } else { 1 }
}

#[cfg(test)]
mod tests {
    use std::sync::LazyLock;

    use super::*;
    use crate::construct::bond::tests::{globals, line};
    use crate::construct::geometry::BondGeometry;
    use crate::construct::spline_root::SplineRef;
    use crate::model::dimension::DimensionData;
    use crate::model::geometry::GeometryValue;
    use crate::model::help_parameter::{ParameterEnd, ParametricLimits};
    use crate::model::kinds::ConstraintKind;
    use crate::model::spline::BsCurve;
    use crate::model::view::ApplyState;

    /// The limits [0, 1] of the spline.
    const UNIT: ParametricLimits = ParametricLimits {
        limited: true,
        lo: 0.0,
        hi: 1.0,
    };

    /// The clamped cubic of the control points (0, 0), (1, 2), (3, 2), and (4, 0): P(0.5) = (2, 1.5) and P′(0.5) =
    /// (4.5, 0).
    static CUBIC: LazyLock<BsCurve> = LazyLock::new(|| {
        BsCurve::new(
            3,
            vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
            vec![[0.0, 0.0, 1.0], [1.0, 2.0, 1.0], [3.0, 2.0, 1.0], [4.0, 0.0, 1.0]],
        )
    });

    /// The cubic as a bond geometry.
    fn cubic() -> BondGeometry<'static> {
        BondGeometry {
            spline: Some(SplineRef::new(&CUBIC, UNIT)),
            ..BondGeometry::new(GeometryKind::SPLINE, GeometryValue::Spline)
        }
    }

    /// A TANGENT of a line (end 0) and the cubic (end 1) with the help parameter `t` of the cubic, and a bond with the
    /// line that moves.
    fn tangent(p: (f64, f64), d: (f64, f64), t: f64) -> BondData<'static> {
        let g = globals();
        let mut data = DimensionData::new(
            ConstraintKind::TANGENT,
            false,
            0.0,
            0,
            None,
            Some((GeometryKind::LINE, GeometryKind::SPLINE)),
        );
        let mut end = ParameterEnd::new(false);
        end.help.new_parameter(t, UNIT, g.epsilon);
        data.parameters[1] = Some(end);
        data.help_points[1] = true;
        BondData::new(Some(line(p, d)), Some(cubic()), Some(data), true, 0.0, None, g)
    }

    #[test]
    fn the_tangent_point_gives_the_side_of_the_line_and_the_alignment() {
        // The tangent of the cubic is horizontal at t = 0.5, where P = (2, 1.5). v = (P − p) × D.
        for (y, root) in [(1.0, 1), (1.5, 1), (2.0, 2)] {
            let mut b = tangent((0.0, y), (1.0, 0.0), 0.4);
            assert_eq!(r_l_pa(&mut b), 0);
            assert_eq!(b.kept_root(), root, "the line y = {y}");
            let d = b.dimension.expect("the data");
            assert!(d.flags & flags::MEASURED_SIDE != 0, "P′·D = 4.5 ≥ 0");
            assert!(b.alignment);
        }
        // The opposite direction gives P′·D < 0, and also the opposite sign of v.
        let mut b = tangent((0.0, 2.0), (-1.0, 0.0), 0.4);
        assert_eq!(r_l_pa(&mut b), 0);
        assert_eq!(b.kept_root(), 1);
        assert_eq!(b.dimension.expect("the data").flags & flags::MEASURED_SIDE, 0);
        assert!(!b.alignment);
    }

    #[test]
    fn the_solve_converges_to_the_parameter_of_the_tangent() {
        let g = globals();
        let (ok, point, t) = crate::construct::spline_root::parametric_projected_line(
            Vec2::new(0.0, 2.0),
            Vec2::new(1.0, 0.0),
            0.4,
            &cubic(),
            &g,
            0,
        );
        assert!(ok);
        assert!((t - 0.5).abs() < 1.0e-12);
        assert!((point - Vec2::new(2.0, 1.5)).length() < 1.0e-12);
    }

    /// The globals of the tests in the state 0, where the transforms of the geometries do not apply.
    fn at_state_0(b: &mut BondData) {
        b.globals.view.state = ApplyState(0);
    }

    #[test]
    fn t_l_pa_moves_the_line_onto_the_tangent_of_its_direction() {
        // The tangent of the cubic is parallel to (1, 1) at the parameter t* of the solve. The line moves to touch the
        // curve at P(t*).
        let mut b = tangent((0.0, 1.0), (1.0, 1.0), 0.4);
        at_state_0(&mut b);
        b.set_root(1);
        let mut t = Transform2d::IDENTITY;
        assert_eq!(t_l_pa(&mut b, &mut t), TStatus::Exact);
        let d = Vec2::new(1.0, 1.0).normalised();
        let (ok, point, solved) = crate::construct::spline_root::parametric_projected_line(
            Vec2::new(0.0, 1.0),
            d,
            0.4,
            &cubic(),
            &b.globals,
            0,
        );
        assert!(ok);
        let (_, first) = parametric_point(&cubic(), &b.globals.view, solved, PN_DEFAULT);
        assert!(first.cross(Vec2::new(1.0, 1.0)).abs() < 1.0e-9, "P′ ∥ D at {solved}");
        let q0 = t.apply(Vec2::new(0.0, 1.0));
        let q1 = t.apply(Vec2::new(1.0, 2.0));
        assert!(
            (q1 - q0).cross(first).abs() < 1.0e-9,
            "the line keeps the direction of P′"
        );
        assert!(
            (point - q0).cross(q1 - q0).abs() < 1.0e-9,
            "the line goes through P(t*)"
        );
    }

    /// A TANGENT of the cubic (end 0, the geometry that moves) and a line (end 1) with the help parameter `t`.
    fn curve_moves(p: (f64, f64), d: (f64, f64), t: f64) -> BondData<'static> {
        let g = globals();
        let mut data = DimensionData::new(
            ConstraintKind::TANGENT,
            false,
            0.0,
            0,
            None,
            Some((GeometryKind::SPLINE, GeometryKind::LINE)),
        );
        let mut end = ParameterEnd::new(false);
        end.help.new_parameter(t, UNIT, g.epsilon);
        data.parameters[0] = Some(end);
        data.help_points[0] = true;
        let mut b = BondData::new(Some(cubic()), Some(line(p, d)), Some(data), true, 0.0, None, g);
        at_state_0(&mut b);
        b
    }

    #[test]
    fn r_pa_l_gives_the_side_of_the_tangent_point() {
        // P(0.5) = (2, 1.5) is below the line y = 2: (P − q) × D = 0.5 > 0.
        let mut b = curve_moves((0.0, 2.0), (1.0, 0.0), 0.4);
        assert_eq!(r_pa_l(&mut b), 0);
        assert_eq!(b.kept_root(), 2);
        let mut b = curve_moves((0.0, 1.0), (1.0, 0.0), 0.4);
        assert_eq!(r_pa_l(&mut b), 0);
        assert_eq!(b.kept_root(), 1);
    }

    #[test]
    fn t_pa_l_moves_the_tangent_point_onto_the_line() {
        // The tangent at P(0.5) = (2, 1.5) is parallel to the line y = 2: no turn, and the translation (0, 0.5).
        for translate in [false, true] {
            let mut b = curve_moves((0.0, 2.0), (1.0, 0.0), 0.4);
            b.set_root(2);
            let mut t = Transform2d::IDENTITY;
            assert_eq!(t_pa_l(&mut b, &mut t, translate), TStatus::Exact);
            let q = t.apply(Vec2::new(2.0, 1.5));
            assert!((q - Vec2::new(2.0, 2.0)).length() < 1.0e-12, "{q:?}");
        }
    }

    /// The solve of the mode 1 succeeds, thus `run_solver` (0x74a730) gives its value as in the mode 0. The tangent
    /// of the cubic is horizontal at t = 0.5, where P = (2, 1.5): the line y = 1 moves to y = 1.5.
    #[test]
    fn t_l_pa_translate_solves_in_the_solving_mode_1() {
        let mut b = tangent((0.0, 1.0), (1.0, 0.0), 0.4);
        at_state_0(&mut b);
        let mut t = Transform2d::IDENTITY;
        assert_eq!(t_l_pa_translate(&mut b, &mut t), TStatus::Exact);
        let q = t.apply(Vec2::new(0.0, 1.0));
        assert!((q - Vec2::new(0.0, 1.5)).length() < 1.0e-9, "{q:?}");
    }

    /// The 1-D solve of `DCM2_l_pa_translate_data` finds the parameter where the unit tangent of the cubic points
    /// along w. The solve of `DCM2_para_line_data` (T ∥ w) from the same start gives the same parameter.
    #[test]
    fn the_translate_data_solves_for_the_tangent_along_the_direction() {
        let g = globals();
        let w = Vec2::new(1.0, 1.0).normalised();
        let mut si = LPaTranslateData {
            curve: cubic(),
            along: w,
            globals: g,
        };
        let mut solver = Newton1d::default();
        let (ok, value) = solver.run_solver(&mut si, 0.4, g.minimize_help_parameter_change, 0, g.angular, g.epsilon);
        assert!(ok);
        let t = value.expect("a solved value");
        let (_, _, line) =
            crate::construct::spline_root::parametric_projected_line(Vec2::ZERO, w, 0.4, &cubic(), &g, 0);
        assert!((t - line).abs() < 1.0e-9, "{t} and {line}");
        let e = parametric_derivatives(&cubic(), t, PN_DEFAULT, &g);
        assert!(e.tangent.dot(w) > 0.0);
        assert!(g.angular > w.cross(e.tangent).abs());
    }

    /// The residual is the signed angle from w to T, and the derivative is T × T′.
    #[test]
    fn the_residual_of_the_translate_data_is_the_angle_from_the_direction() {
        let si = LPaTranslateData {
            curve: cubic(),
            along: Vec2::new(1.0, 0.0),
            globals: globals(),
        };
        let (r, d) = si.residual(Vec2::new(0.0, 1.0), Vec2::new(-2.0, 0.0));
        assert_eq!(r, core::f64::consts::FRAC_PI_2);
        assert_eq!(d, 2.0);
        // An opposite tangent gives ±π: `atan2` stays in [−π, π], thus the two corrections do not change it.
        let (r, _) = si.residual(Vec2::new(-1.0, 0.0), Vec2::ZERO);
        assert_eq!(r, core::f64::consts::PI);
        let (r, _) = si.residual(Vec2::new(-1.0, -1.0e-300), Vec2::ZERO);
        assert_eq!(r, -core::f64::consts::PI);
    }

    /// With a specified alignment and a clear alignment byte, w = −D = (−1, 0). The relaxed tangent at t = 0.5 is
    /// (1, 0), thus w·u = −1 < −A and the translate data solves. The tangent of the cubic always has a positive x,
    /// thus the solve fails, and t stays the relaxed parameter 0.5. The help parameter gets the status of the solve.
    #[test]
    fn a_specified_alignment_opposite_to_the_tangent_solves_the_translate_data() {
        let mut b = tangent((0.0, 1.0), (1.0, 0.0), 0.4);
        at_state_0(&mut b);
        b.dimension.as_mut().expect("the data").flags |= flags::ALIGNMENT_SPECIFIED;
        b.alignment = false;
        let mut t = Transform2d::IDENTITY;
        assert_eq!(t_l_pa_translate(&mut b, &mut t), TStatus::Exact);
        let q = t.apply(Vec2::new(0.0, 1.0));
        assert!((q - Vec2::new(0.0, 1.5)).length() < 1.0e-9, "{q:?}");
        let end = b.dimension.expect("the data").parameters[1].expect("the end");
        // In the state 0, `set_value` keeps the base and writes the change into slot 0.
        assert!(
            (end.help.base + end.help.slots[0] - 0.5).abs() < 1.0e-9,
            "{:?}",
            end.help
        );
        assert!(matches!(end.status, 0..=2));
    }

    /// The line through (0, 1) with the direction (1, 1), at the angle 0 to the line y = 0, and tangent to the cubic.
    /// The line turns about the point of the cubic with a tangent along (1, 1), then moves to the tangent point
    /// (2, 1.5) of the horizontal direction. D gets the help parameter 0.5 of the cubic.
    #[test]
    fn t_ll_lpa_turns_the_line_then_moves_it_onto_the_curve() {
        // The copy of the line gets the turn only in a state that applies the transforms: not in the state 0.
        let mut d = tangent((0.0, 1.0), (1.0, 1.0), 0.4);
        d.set_root(1);
        let g = d.globals;
        let data = crate::construct::bond::tests::data(ConstraintKind::ANGLE, 0.0);
        let a = BondData::new(
            Some(line((0.0, 1.0), (1.0, 1.0))),
            Some(line((0.0, 0.0), (1.0, 0.0))),
            Some(data),
            true,
            0.0,
            None,
            g,
        );
        let mut t = Transform2d::IDENTITY;
        assert_eq!(t_ll_lpa(&a, &mut d, &mut t), TStatus::Exact);
        let q0 = t.apply(Vec2::new(0.0, 1.0));
        let q1 = t.apply(Vec2::new(1.0, 2.0));
        assert!((q1.y - q0.y).abs() < 1.0e-9, "{q0:?} {q1:?}");
        assert!((q0.y - 1.5).abs() < 1.0e-9, "{q0:?}");
        let end = d.dimension.expect("the data").parameters[1].expect("the end");
        let solved = end.help.parameter(g.view.state, true);
        assert!((solved - 0.5).abs() < 1.0e-9, "{solved}");
    }

    #[test]
    fn the_status_of_the_solve_gives_the_status_of_the_help_parameter() {
        let statuses: Vec<i32> = (0..20).map(super::super::ellipse::help_status_after_solve).collect();
        assert_eq!(statuses, [2, 2, 2, 1, 1, 1, 2, 2, 2, 2, 2, 2, 2, 2, 2, 0, 2, 0, 0, 2]);
    }

    #[test]
    fn the_states_of_the_table_give_the_solving_mode_1() {
        let modes: Vec<i32> = (0..15).map(solving_mode_of_state).collect();
        assert_eq!(modes, [0, 0, 1, 0, 0, 1, 1, 1, 1, 1, 0, 0, 1, 1, 0]);
    }

    #[test]
    fn a_specified_alignment_uses_the_tolerance_or_the_locked_side() {
        // P′·D = 4.5 is not less than −A: the side is `true`.
        let mut b = tangent((0.0, 1.0), (1.0, 0.0), 0.4);
        b.dimension.as_mut().expect("the data").flags |= flags::ALIGNMENT_SPECIFIED;
        assert_eq!(r_l_pa(&mut b), 0);
        assert!(b.dimension.expect("the data").flags & flags::MEASURED_SIDE != 0);
        // A locked alignment keeps the measured side of the data, here `false`.
        let mut b = tangent((0.0, 1.0), (1.0, 0.0), 0.4);
        b.dimension.as_mut().expect("the data").flags |= flags::ALIGNMENT_SPECIFIED | flags::ALIGNMENT_LOCKED;
        assert_eq!(r_l_pa(&mut b), 0);
        assert_eq!(b.dimension.expect("the data").flags & flags::MEASURED_SIDE, 0);
        assert!(!b.alignment);
    }

    #[test]
    #[should_panic(expected = "DCM2_parametric::discon_evaluator of a spline with the side 1")]
    fn a_side_of_a_discontinuity_stops_at_the_evaluator() {
        let mut b = tangent((0.0, 1.0), (1.0, 0.0), 0.4);
        b.dimension.as_mut().expect("the data").parameters[1]
            .as_mut()
            .expect("the end")
            .mask |= 0x10;
        let _ = r_l_pa(&mut b);
    }
}
