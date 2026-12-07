//! The construction of a point with a line distance and a distance to a parametric curve: `DCM2_t_pp_lpa(A, B, root,
//! T)` (0x78ee10), with its two interfaces of the 1-D Newton solve, `DCM2_pp_lpa_data` (vtable 0xdfb048) and
//! `DCM2_pp_lpa_t_data` (vtable 0xdfafc8).
//!
//! A is the bond to the line (F, d) with the signed distance dA, and B is the bond to the curve C with the signed
//! offset v. The offset point q(t) = P(t) + v·(T.y, −T.x) + (pA − pB) of the curve must be at the distance dA from the
//! line: (q − F) × d = dA.
//!
//! The two interfaces derive from `DCM2_parasolve_NR1D`: the curve data at x with the side `DCM_PN_DEFAULT`, the
//! bounds handler of the curve (slot 199, null for an ellipse, thus the default bounds), the maximum step π/2 for an
//! ellipse, and the curve as the geometry. The byte +16 of the two interfaces, which only slot 5 (a discontinuity)
//! writes, stays 0.

use d3u::geom::Vec2;

use super::pp_pel::{div, ellipse_geometry, normal, parametric_dimension_point_f};
use crate::branch;
use crate::construct::bond::{BondData, BondGlobals};
use crate::construct::ellipse::{
    dm_relax_parameter, dm_set_help_parameter, ellipse_parameter, help_point_available_at,
};
use crate::construct::geometry::BondGeometry;
use crate::construct::parametric::Wanted;
use crate::construct::spline_root::{PN_DEFAULT, improve_curve_solution, parametric_derivatives, parametric_point};
use crate::model::kinds::GeometryKind;
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;
use crate::system::newton_1d::{ANGLE_MAX_STEP, Newton1d, Nr1Geometry, Nr1Interface, Nr1Limits};

/// The limits of the 1-D solve of a curve: `DCM2_parasolve_NR1D::NR1_bounds` (0x76d3b0), slot 199 of the curve. `gdb`
/// measured a null handler at +456 of an ellipse (seed 2 of the profile `cad`), thus the default bounds. A spline
/// gives its `DCM2_para_limits`.
pub(crate) fn curve_limits(curve: &BondGeometry) -> Nr1Limits {
    if curve.kind == GeometryKind::ELLIPSE {
        return Nr1Limits::Default;
    }
    curve.nr1_curve_limits()
}

/// The geometry of the 1-D solve of a curve: `DCM2_parasolve_NR1D::geom` (0x2e1430).
pub(crate) fn curve_geometry(curve: &BondGeometry, globals: &BondGlobals) -> Nr1Geometry {
    if curve.kind == GeometryKind::ELLIPSE {
        return ellipse_geometry(globals);
    }
    Nr1Geometry {
        kind: curve.kind,
        accuracy: curve.spline_limits().accuracy(globals.epsilon),
    }
}

/// `DCM2_parasolve_NR1D::NR1_max_step` (0x76d3d0): π/2 only for the type 3.
pub(crate) fn curve_max_step(curve: &BondGeometry) -> Option<f64> {
    (curve.kind == GeometryKind::ELLIPSE).then_some(ANGLE_MAX_STEP)
}

/// `DCM2_pp_lpa_data` (vtable 0xdfb048, constructor 0x78bae0): the residual (q − F) × d − dA. The fields give their
/// offsets.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct PpLpaData<'a> {
    /// The curve C (+8)
    pub curve: BondGeometry<'a>,
    /// The point F of the line of A (+24): `gm_value_f(A)`
    pub point: Vec2,
    /// The direction d of the line of A (+40): `gm_direction_f(A)`
    pub direction: Vec2,
    /// pA − pB (+56)
    pub offset: Vec2,
    /// dA (+72), the signed value of A
    pub distance: f64,
    /// v (+80), the signed value of B
    pub value: f64,
    /// The byte +104: `get_data` found a point where the offset point turns along the line
    pub turning: bool,
    /// The parameter +112 of the first point of +104
    pub kept: f64,
    /// The globals of the curve: L (manager +88), A (manager +96), Lg (g2 +88), and ε₁₀ (manager +104)
    pub globals: BondGlobals,
}

impl Nr1Interface for PpLpaData<'_> {
    /// `DCM2_parasolve_NR1D::NR1_data(r, d, x)` (0x76e870) and `DCM2_pp_lpa_data::get_data` (0x785ae0). O(p²) in the
    /// degree of a spline.
    ///
    /// With the derivatives of `parametric_derivatives`: q = ((P − F) + (pA − pB)) + v·(T.y, −T.x), r = q × d − dA,
    /// and d′ = (P′ + v·(T′.y, −T′.x)) × d. If |P″| > ε₁₀, the byte +104 is clear, and |normalise(P″) × d| > A: with
    /// s = (−(P′ × d)/(P″ × d))·P′, the byte +104 and +112 = x if L > |r| and 2L > |s × d|. The result is `true`.
    fn data(&mut self, r: &mut f64, d: &mut f64, x: f64) -> bool {
        let e = parametric_derivatives(&self.curve, x, PN_DEFAULT, &self.globals);
        let q = ((e.point - self.point) + self.offset) + normal(e.tangent) * self.value;
        *r = q.cross(self.direction) - self.distance;
        *d = (e.first + normal(e.tangent_derivative) * self.value).cross(self.direction);
        let g = &self.globals;
        if e.second.length() > g.epsilon
            && !self.turning
            && e.second.normalised().cross(self.direction).abs() > g.angular
        {
            let along = e.first.cross(self.direction);
            let across = e.second.cross(self.direction);
            let s = e.first * (-along / across);
            if g.linear > r.abs() && g.linear + g.linear > s.cross(self.direction).abs() {
                self.turning = true;
                self.kept = x;
            }
        }
        true
    }

    /// `DCM2_pp_lpa_data::NR1_solved(r)` (0x788be0): Lg > |r| with the byte +104 clear, else slot 3.
    fn solved(&self, r: f64) -> bool {
        if self.turning {
            self.solved_low(r)
        } else {
            self.globals.accuracy > r.abs()
        }
    }

    /// `DCM2_pp_lpa_data::NR1_solved_low(r)` (0x793a80): L > |r|.
    fn solved_low(&self, r: f64) -> bool {
        self.globals.linear > r.abs()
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

    /// `DCM2_newtraph_1D::improve_solution()` (0x747980) for a spline: `improve_curve_solution`.
    fn improve_solution(&mut self, solver: &mut Newton1d) {
        let (curve, globals) = (self.curve, self.globals);
        improve_curve_solution(self, &curve, &globals, solver);
    }
}

/// `DCM2_pp_lpa_t_data` (vtable 0xdfafc8): the residual T × d of the point where the tangent is parallel to the line.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct PpLpaTData<'a> {
    /// The curve C (+8)
    pub curve: BondGeometry<'a>,
    /// The direction d of the line of A (+40)
    pub direction: Vec2,
    /// The globals of the curve: A (manager +96) and ε₁₀ (manager +104)
    pub globals: BondGlobals,
}

impl Nr1Interface for PpLpaTData<'_> {
    /// `NR1_data` (0x76e870) and `DCM2_pp_lpa_t_data::get_data` (0x785670): r = T × d and d′ = T′ × d. The result is
    /// `true`. O(p²) in the degree of a spline.
    fn data(&mut self, r: &mut f64, d: &mut f64, x: f64) -> bool {
        let e = parametric_derivatives(&self.curve, x, PN_DEFAULT, &self.globals);
        *r = e.tangent.cross(self.direction);
        *d = e.tangent_derivative.cross(self.direction);
        true
    }

    /// `DCM2_pp_lpa_t_data::NR1_solved(r)` (0x793a40): ε₁₀ > |r|.
    fn solved(&self, r: f64) -> bool {
        self.globals.epsilon > r.abs()
    }

    /// `DCM2_pp_lpa_t_data::NR1_solved_low(r)` (0x793a60): A > |r|.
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

    fn improve_solution(&mut self, solver: &mut Newton1d) {
        let (curve, globals) = (self.curve, self.globals);
        improve_curve_solution(self, &curve, &globals, solver);
    }
}

/// `DCM2_g_misc::zero_curvature(g, t)` (0x5d5a70): |P″(t)| ≤ 10·Lg (`setbe`, thus a NaN gives `true`), with P″ of
/// slot 61 with `true` and the side 2. O(p²) in the degree of a spline.
fn zero_curvature(curve: &BondGeometry, t: f64, globals: &BondGlobals) -> bool {
    let (_, _, second) = slot_61(curve, t, globals, [false, false, true]);
    branch::jbe(second.length(), 10.0 * globals.accuracy)
}

/// P, P′, and P″ of slot 61 of `curve` at `t` with `transformed` and the side 2, for the outputs `wanted` of the call
/// of the original. Only a parametric curve of the application sends `wanted` to the application (its cache and its
/// callback). The other curves give the values of [`parametric_derivatives`], which calls no application function.
/// O(p²) in the degree of a spline.
fn slot_61(curve: &BondGeometry, t: f64, globals: &BondGlobals, wanted: Wanted) -> (Vec2, Vec2, Vec2) {
    if curve.kind == GeometryKind::PARAMETRIC {
        let e = curve.parametric_app_evaluator(&globals.view, t, true, PN_DEFAULT, wanted);
        return (e.point, e.first, e.second);
    }
    let e = parametric_derivatives(curve, t, PN_DEFAULT, globals);
    (e.point, e.first, e.second)
}

/// `DCM2_g_misc::zero_curvature_section(g, a, b)` (0x5d5b10): the curve is straight from a to b. O(p²) in the degree
/// of a spline.
///
/// With n = `normalise(P′(a))`: for the ten parameters s = (i·(b − a))/9 + a (i = 0 thru 9), the result is `false` if
/// |P″(s)| > Lg·10 or |(P(s) − P(a)) × n| > Lg. Slot 228 (`in_parameter_discontinuity`) gives `false` for an ellipse
/// and for a spline of the port (no discontinuity). Else `true`.
///
/// # Panics
///
/// For a parametric curve of the application with discontinuities (slot 228, task CB.P).
pub(crate) fn zero_curvature_section(curve: &BondGeometry, a: f64, b: f64, globals: &BondGlobals) -> bool {
    // The first call of slot 61 asks for P and P′, each call of the loop for P and P″ (0x5d5b10).
    let discontinuities = curve.parametric.map_or(0, |r| r.curve.discontinuities.count());
    assert!(
        discontinuities == 0,
        "slot 228 (in_parameter_discontinuity) of a parametric curve with discontinuities in \
         DCM2_g_misc::zero_curvature_section (0x5d5b10) comes with task CB.P"
    );
    let (start, first, _) = slot_61(curve, a, globals, [true, true, false]);
    let n = first.normalised();
    let lg = globals.accuracy;
    let span = b - a;
    (0..10).all(|i| {
        let s = (f64::from(i) * span) / 9.0 + a;
        let (point, _, second) = slot_61(curve, s, globals, [true, false, true]);
        branch::jbe(second.length(), lg * 10.0) && branch::jbe((point - start).cross(n).abs(), lg)
    })
}

/// The construction `DCM2_t_pp_lpa(A, B, root, T)` (0x78ee10) of a point with the line bond `a` and the curve bond
/// `b`. The result is [`TStatus::Exact`], [`TStatus::Resolution`], or [`TStatus::Failed`]. O(k) in the iterations of
/// the solves.
///
/// 1. dA = +64 of A and v = +64 of B, each made positive (the root r − 1 becomes 1 − (r − 1)), then negated if r − 1
///    > 0, with r the root of the bond ([`BondData::kept_root`]).
/// 2. The start t: for an ellipse with no help point of B and a point that moves, [`ellipse_parameter`] of
///    pB − centre. Else `parametric_dimension_point_f(B)`.
/// 3. If the curve has a zero curvature at t and A > |normalise(P′(t)) × d|: `dm_relax_parameter` on the end of the
///    curve gives t2, and t becomes t2 if the curve is straight from t to t2.
/// 4. The solve of [`PpLpaData`] from t (`run_solver` with the option 10120 and the mode 1).
/// 5. With the byte +104: the solve of [`PpLpaTData`] with the same solver from +112 (the mode 0). With a success at
///    s, the offset point q of s (P′ divided by |P′| if |P′| > ε₁₀) gives e = |(q − F) × d − dA|. If L > e, x = s and
///    the status is 2 if e ≤ Lg, else 1. Else a success of step 4 gives the status 2.
/// 6. Without the byte: a success of step 4 gives the status 2 if the tolerance (L with the byte +104 after the
///    residual at x, else Lg) is more than |r(x)|, else 1.
/// 7. A failure: with Lg > |dA|, Lg > |v|, and the limits of the curve (slot 66), the limit of the two that is on the
///    line (|(P − F) × d| < L) and nearer to t, with the status 2 if that distance is less than Lg, else 1. Else
///    [`TStatus::Failed`].
/// 8. P and P′ at x (slot 61 with `true` and the side of `pn_discon_side_f(B)`). If ε₁₀ > |P′|,
///    [`TStatus::Failed`]. Else the move (P + v·(u.y, −u.x)) − pB with u = P′/|P′|, and the help parameter x of the
///    curve end of B.
///
/// # Panics
///
/// For a failed solve of the mode 1 (`step_over_turning_pt`, task B.2), and for the panics of
/// `parametric_dimension_point_f`, `dm_relax_parameter`, and the evaluator.
pub fn t_pp_lpa(a: &BondData, b: &mut BondData, root: i32, t: &mut Transform2d) -> TStatus {
    let _ = root;
    let g = a.globals;
    let ctx = g.view;
    let mut root_a = a.kept_root() - 1;
    let mut root_b = b.kept_root() - 1;
    let mut distance = a.value;
    let mut value = b.value;
    if 0.0 > distance {
        distance = -distance;
        root_a = 1 - root_a;
    }
    if 0.0 > value {
        value = -value;
        root_b = 1 - root_b;
    }
    if root_a > 0 {
        distance = -distance;
    }
    if root_b > 0 {
        value = -value;
    }
    let pa = a.gm_value();
    let pb = b.gm_value();
    let f = a.gm_value_f();
    let d = a.gm_direction_f();
    let curve = *b.fixed();
    let offset = pa - pb;
    let side = super::super::ellipse::pn_discon_side_f(b);
    let mut data = PpLpaData {
        curve,
        point: f,
        direction: d,
        offset,
        distance,
        value,
        turning: false,
        kept: 0.0,
        globals: b.globals,
    };
    let help_point = curve.kind.0 != 0
        && b.dimension
            .is_some_and(|data| help_point_available_at(&data, !b.order, curve.kind));
    let mut start = if !help_point && b.gm_type_f() == GeometryKind::ELLIPSE && b.moving_kind == GeometryKind::POINT {
        ellipse_parameter(&curve, pb - curve.ellipse_centre(&ctx, true), &g)
    } else {
        parametric_dimension_point_f(b, ctx.state)
    };
    if zero_curvature(&curve, start, &g) {
        // Slot 61 with P′ only (decompiled line 158).
        let first = if curve.kind == GeometryKind::PARAMETRIC {
            slot_61(&curve, start, &g, [false, true, false]).1
        } else {
            parametric_point(&curve, &ctx, start, PN_DEFAULT).1
        };
        if g.angular > first.normalised().cross(d).abs() {
            let dimension = b
                .dimension
                .expect("dm_relax_parameter (0x391ac0) of DCM2_t_pp_lpa reads the dimension data of B");
            let (ok, relaxed) = dm_relax_parameter(&dimension, !b.order, &curve, b.moving(), &g);
            if ok && zero_curvature_section(&curve, start, relaxed, &g) {
                start = relaxed;
            }
        }
    }
    let mut x = start;
    let mut solver = Newton1d::default();
    let option = g.minimize_help_parameter_change;
    let (first_ok, solved) = solver.run_solver(&mut data, start, option, 1, g.angular, g.epsilon);
    if let Some(s) = solved {
        x = s;
    }
    let mut status = None;
    if data.turning {
        let mut turning = PpLpaTData {
            curve,
            direction: d,
            globals: b.globals,
        };
        let (ok, at) = solver.run_solver(&mut turning, data.kept, option, 0, g.angular, g.epsilon);
        if ok {
            let s = at.unwrap_or(data.kept);
            let (p, first) = parametric_point(&curve, &ctx, s, side);
            let len = first.length();
            let u = if len > g.epsilon { div(first, len) } else { first };
            let q = (p + normal(u) * value) + offset;
            let e = ((q - f).cross(d) - distance).abs();
            if g.linear > e {
                x = s;
                status = Some(if branch::jbe(e, g.accuracy) { 2 } else { 1 });
            }
        }
        if status.is_none() && first_ok {
            status = Some(2);
        }
    } else if first_ok {
        let (mut r, mut derivative) = (0.0, 0.0);
        let _ = data.data(&mut r, &mut derivative, x);
        let tolerance = if data.turning { g.linear } else { g.accuracy };
        status = Some(i32::from(tolerance > r.abs()) + 1);
    }
    if status.is_none() {
        let limits = if curve.kind == GeometryKind::ELLIPSE {
            None
        } else {
            let l = curve.spline_limits();
            l.limited.then_some((l.hi, l.lo))
        };
        let Some((hi, lo)) = limits.filter(|_| g.accuracy > distance.abs() && g.accuracy > value.abs()) else {
            return TStatus::Failed;
        };
        // Slot 61 with P only for the two limits (decompiled lines 288 and 298).
        let point = |t: f64| {
            if curve.kind == GeometryKind::PARAMETRIC {
                curve
                    .parametric_app_evaluator(&ctx, t, true, side, [true, false, false])
                    .point
            } else {
                parametric_point(&curve, &ctx, t, side).0
            }
        };
        let p_hi = point(hi);
        let p_lo = point(lo);
        let e_hi = (p_hi - f).cross(d).abs();
        let e_lo = (p_lo - f).cross(d).abs();
        let l = g.linear;
        let pick_hi = if l > e_hi {
            branch::jbe(l, e_lo) || (start - lo).abs() > (start - hi).abs()
        } else if l > e_lo {
            false
        } else {
            return TStatus::Failed;
        };
        let (at, e) = if pick_hi { (hi, e_hi) } else { (lo, e_lo) };
        x = at;
        status = Some(if branch::jbe(g.accuracy, e) { 1 } else { 2 });
    }
    let (p, first) = parametric_point(&curve, &ctx, x, side);
    let len = first.length();
    if g.epsilon > len {
        return TStatus::Failed;
    }
    let u = div(first, len);
    let m = (p + normal(u) * value) - pb;
    t.then_translate(m);
    if let Some(dimension) = b.dimension.as_mut() {
        dm_set_help_parameter(dimension, !b.order, curve.kind, x, ctx.state);
    }
    match status {
        Some(2) => TStatus::Exact,
        _ => TStatus::Resolution,
    }
}
