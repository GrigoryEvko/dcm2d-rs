//! The construction of a point with a point distance and a distance to a parametric curve: `DCM2_t_pp_ppa(A, B,
//! root, T)` (0x78dc90), with its two interfaces of the 1-D Newton solve, `DCM2_pp_ppa_data` (vtable 0xdfaf48) and
//! `DCM2_pp_ppa_t_data` (vtable 0xdfaec8).
//!
//! A is the bond to the point partner F with the distance dA (+64). B is the bond to the curve C with the offset v
//! (+64, with the sign of the root of B). The point P(t) + v·n(t) of the offset curve, with n = (T.y, −T.x), must be
//! at the distance dA from F. The vector w(t) = P(t) + v·n(t) + (pA − pB) − F, with pA and pB the positions of the
//! geometry that moves in the two bonds (the same geometry in the two bonds of one node, thus pA − pB is 0).
//!
//! The slots of the two vtables that differ from the base `DCM2_parasolve_NR1D`: 2 (`NR1_solved`), 3
//! (`NR1_solved_low`), 5 (`NR1_solved_at_g1_dcon`, 0x7868d0, only `DCM2_pp_ppa_data`), and 13 (`get_data`). Slot 5 is
//! for a discontinuity of the curve, which a spline of the port does not have. Thus the byte +16 and the point +80 of
//! `DCM2_pp_ppa_data`, which only slot 5 writes, stay 0.

use d3u::geom::Vec2;
use d3u::maths;

use crate::branch::jbe;
use crate::construct::bond::{BondData, BondGlobals};
use crate::construct::ellipse::{current_parameter_checked, dm_get_parameter, dm_set_help_parameter, pn_discon_side_f};
use crate::construct::geometry::BondGeometry;
use crate::construct::parametric_bounds::GenBounds;
use crate::construct::spline_root::{
    PN_DEFAULT, improve_curve_solution, parametric_derivatives, parametric_point, parametric_projected_point,
};
use crate::measure::geometries::gm_distance_to_point_in;
use crate::measure::parametric::CurveData;
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;
use crate::system::newton_1d::{Newton1d, Nr1Geometry, Nr1Interface, Nr1Limits};

/// The normal (v.y, −v.x) of a vector: `D3U_vec2(v.y, −v.x)` (the `xorpd` of the sign bit).
fn normal(v: Vec2) -> Vec2 {
    Vec2::new(v.y, -v.x)
}

/// `maxsd a, b`: a if a > b, else b (also for a NaN operand).
fn maxsd(a: f64, b: f64) -> f64 {
    if a > b { a } else { b }
}

/// The limits of the 1-D solve of a curve: `DCM2_parasolve_NR1D::NR1_bounds` (0x76d3b0), slot 199 of the curve.
fn curve_limits(curve: &BondGeometry) -> Nr1Limits {
    curve.nr1_curve_limits()
}

/// The geometry of the 1-D solve of a curve: `DCM2_parasolve_NR1D::geom` (0x2e1430).
fn curve_geometry(curve: &BondGeometry, globals: &BondGlobals) -> Nr1Geometry {
    Nr1Geometry {
        kind: curve.kind,
        accuracy: curve.spline_limits().accuracy(globals.epsilon),
    }
}

/// `DCM2_pp_ppa_data` (vtable 0xdfaf48): the residual |w|² − dA² of the offset point of the curve. The fields give
/// their offsets.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct PpPpaData<'a> {
    /// The curve C (+8)
    pub curve: BondGeometry<'a>,
    /// The point partner F of A (+24): slot 169 of the partner of A, with `true`
    pub point: Vec2,
    /// pA − pB (+40)
    pub offset: Vec2,
    /// dA (+64), the value of A
    pub distance: f64,
    /// v (+72), the signed value of B
    pub value: f64,
    /// The tolerance of `NR1_solved` (+96): `maxsd(Lg², 2Lg·dA)`, with Lg of the g2 globals of the partner of A (its
    /// +8)
    pub tolerance: f64,
    /// The tolerance of `NR1_solved_low` (+104): `maxsd(L², 2L·dA)`, with L of the manager globals of the partner of A
    /// (its +16)
    pub tolerance_low: f64,
    /// The byte +112: `get_data` found a point where w is almost perpendicular to the curve
    pub turning: bool,
    /// The byte +113: `get_data` found a point of the curve at F with an offset v of almost 0
    pub at_point: bool,
    /// The parameter +120 of the first point of +112 or +113
    pub kept: f64,
    /// The globals of the curve: L (manager +88), Lg (g2 +88), and ε₁₀ (manager +104)
    pub globals: BondGlobals,
}

impl Nr1Interface for PpPpaData<'_> {
    /// `DCM2_parasolve_NR1D::NR1_data(r, d, x)` (0x76e870) and `DCM2_pp_ppa_data::get_data` (0x787d60) with the curve
    /// data at x and the side `DCM_PN_DEFAULT`. O(p²) in the degree.
    ///
    /// With the derivatives of [`parametric_derivatives`]: w = P + v·(T.y, −T.x) + (pA − pB) − F, r = w·w − dA², and
    /// d = (2·w)·(P′ + v·(T′.y, −T′.x)). Then:
    ///
    /// - If Lg > |P − F| and Lg > |v| (`comisd` with `ja`), the byte +113 and +120 = x, and the result `false`. Lg is
    ///   +88 of the g2 globals of the curve (its +8).
    /// - Else k = √(2L), divided by √(|P″| + |w|) if that sum is more than L. L is +88 of the manager globals of the
    ///   curve (its +16). If the byte +112 is clear and k > |T · normalise(w)|, the byte +112 and +120 = x. The result
    ///   is `true`.
    fn data(&mut self, r: &mut f64, d: &mut f64, x: f64) -> bool {
        let e = parametric_derivatives(&self.curve, x, PN_DEFAULT, &self.globals);
        let c = CurveData {
            t: x,
            point: e.point,
            first: e.first,
            second: e.second,
        };
        self.get_data(r, d, &c, (e.tangent, e.tangent_derivative))
    }

    /// `DCM2_pp_ppa_data::get_data(&r, &d, c)` (0x787d60) of the curve data `c` (slot 13), with the tangents of
    /// `DCM2_parametric_derivatives` (0x77c850, the zero ε₁₀). O(1).
    fn curve_data_residual(&mut self, c: &CurveData) -> Option<(bool, f64, f64)> {
        let (mut r, mut d) = (0.0, 0.0);
        let ok = self.get_data(&mut r, &mut d, c, c.tangents(self.globals.epsilon));
        Some((ok, r, d))
    }

    fn gen_bounds(&self) -> Option<GenBounds<'_>> {
        GenBounds::of(&self.curve, &self.globals)
    }

    /// `DCM2_pp_ppa_data::NR1_solved_at_g1_dcon` (0x7868d0).
    ///
    /// # Panics
    ///
    /// Always: the corner of a curve comes with task CB.P.
    fn solved_at_g1_dcon(&mut self) -> Option<bool> {
        panic!("DCM2_pp_ppa_data::NR1_solved_at_g1_dcon (0x7868d0) comes with task CB.P")
    }

    /// `DCM2_pp_ppa_data::NR1_solved(r)` (0x788b20): +96 > |r| if the byte +112 is clear, else slot 3.
    fn solved(&self, r: f64) -> bool {
        if self.turning {
            self.solved_low(r)
        } else {
            self.tolerance > r.abs()
        }
    }

    /// `DCM2_pp_ppa_data::NR1_solved_low(r)` (0x7853a0): +104 > |r|.
    fn solved_low(&self, r: f64) -> bool {
        self.tolerance_low > r.abs()
    }

    /// `DCM2_parasolve_NR1D::NR1_max_step` (0x76d3d0): π/2 only for the type 3, thus no maximum for a spline.
    fn max_step(&self) -> Option<f64> {
        None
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
}

impl PpPpaData<'_> {
    /// `DCM2_pp_ppa_data::get_data(&r, &d, c)` (0x787d60) of the curve data `c` with its unit tangent T and the
    /// derivative T′ (`tangents`): refer to `data`. O(1).
    fn get_data(&mut self, r: &mut f64, d: &mut f64, c: &CurveData, tangents: (Vec2, Vec2)) -> bool {
        let (tangent, tangent_derivative) = tangents;
        let x = c.t;
        let w = c.point + normal(tangent) * self.value + self.offset - self.point;
        *r = w.dot(w) - self.distance * self.distance;
        let derivative = c.first + normal(tangent_derivative) * self.value;
        *d = (w * 2.0).dot(derivative);
        let lg = self.globals.accuracy;
        if lg > (c.point - self.point).length() && lg > self.value.abs() {
            self.at_point = true;
            self.kept = x;
            return false;
        }
        let linear = self.globals.linear;
        let sum = c.second.length() + w.length();
        let mut k = maths::sqrt(linear + linear);
        if sum > linear {
            k /= maths::sqrt(sum);
        }
        if !self.turning && k > tangent.dot(w.normalised()).abs() {
            self.turning = true;
            self.kept = x;
        }
        true
    }
}

/// `DCM2_pp_ppa_t_data` (vtable 0xdfaec8): the residual w·T of the turning point, with w = P + (pA − pB) − F.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct PpPpaTData<'a> {
    /// The curve C (+8)
    pub curve: BondGeometry<'a>,
    /// The point partner F of A (+24): `gm_value_f(A)`
    pub point: Vec2,
    /// pA − pB (+40)
    pub offset: Vec2,
    /// The globals of the curve: L (manager +88) and Lg (g2 +88)
    pub globals: BondGlobals,
}

impl Nr1Interface for PpPpaTData<'_> {
    /// `NR1_data` (0x76e870) and `DCM2_pp_ppa_t_data::get_data` (0x785900): r = w·T and d = w·T′ + P′·T. The result
    /// is `true`. O(p²) in the degree.
    fn data(&mut self, r: &mut f64, d: &mut f64, x: f64) -> bool {
        let e = parametric_derivatives(&self.curve, x, PN_DEFAULT, &self.globals);
        let w = e.point + self.offset - self.point;
        *r = w.dot(e.tangent);
        let along = e.first.dot(e.tangent);
        *d = w.dot(e.tangent_derivative) + along;
        true
    }

    /// `DCM2_pp_ppa_t_data::get_data(&r, &d, c)` (0x785900) of the curve data `c` (slot 13). O(1).
    fn curve_data_residual(&mut self, c: &CurveData) -> Option<(bool, f64, f64)> {
        let (tangent, tangent_derivative) = c.tangents(self.globals.epsilon);
        let w = c.point + self.offset - self.point;
        let along = c.first.dot(tangent);
        Some((true, w.dot(tangent), w.dot(tangent_derivative) + along))
    }

    fn gen_bounds(&self) -> Option<GenBounds<'_>> {
        GenBounds::of(&self.curve, &self.globals)
    }

    /// `DCM2_pp_ppa_t_data::NR1_solved(r)` (0x793a00): Lg > |r| (the g2 globals of the curve, its +8).
    fn solved(&self, r: f64) -> bool {
        self.globals.accuracy > r.abs()
    }

    /// `DCM2_pp_ppa_t_data::NR1_solved_low(r)` (0x793a20): L > |r| (the manager globals of the curve, its +16).
    fn solved_low(&self, r: f64) -> bool {
        self.globals.linear > r.abs()
    }

    fn max_step(&self) -> Option<f64> {
        None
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

/// Panic for a branch of [`t_pp_ppa`] that has no port.
#[cold]
fn stop(what: &str, address: u32) -> ! {
    panic!("{what} ({address:#x}) of DCM2_t_pp_ppa (0x78dc90) comes with task G.7")
}

/// `pp_ppa_constraints_solved(C, t, side, v, F, dA)` (0x785e70, static): 2 if the offset point of the curve at `t`
/// is at the distance |dA| from F to Lg, 1 if it is to L, else 0. O(p²) in the degree.
///
/// Slot 61 of C at `t` with `transformed` = 1 and `side` gives P and P′. The normal is n = (P′.y, −P′.x), divided by
/// |P′| only if |P′| > E (`comisd` with `jbe`, thus a NaN keeps n). Then e = | |P + v·n − F| − |dA| |. Lg > e
/// (`comisd` with `ja`) gives 2, L > e (`setnbe`) gives 1, else 0 (also for a NaN). Lg is +88 of the g2 globals of C
/// (its +8), and L and E are +88 and +104 of its manager globals (its +16).
fn pp_ppa_constraints_solved(
    curve: &BondGeometry,
    globals: &BondGlobals,
    t: f64,
    side: i32,
    value: f64,
    point: Vec2,
    distance: f64,
) -> i32 {
    let (p, first) = parametric_point(curve, &globals.view, t, side);
    let len = first.length();
    let mut n = normal(first);
    if len > globals.epsilon {
        n = Vec2::new(n.x / len, n.y / len);
    }
    let e = ((p + n * value - point).length() - distance.abs()).abs();
    if globals.accuracy > e {
        2
    } else {
        i32::from(globals.linear > e)
    }
}

/// The construction `DCM2_t_pp_ppa(A, B, root, T)` (0x78dc90) of a point with the point bond `a` and the curve bond
/// `b`. The result is [`TStatus::Exact`], [`TStatus::Resolution`], or [`TStatus::Failed`]. O(k) in the iterations of
/// the solves.
///
/// 1. v = +64 of B. With r the root of B (`DCM2_dimension_data::root(1)`, or +56 with no data), s = r − 1. If v < 0,
///    v = −v and s = 1 − s. If s > 0, v = −v.
/// 2. The data of [`PpPpaData`] and t0 of `dm_get_parameter` on the end of the curve (with no `nr_info`). Then the
///    solve from t0 (`run_solver` with the option 10120 and the mode 0). The status s is 2.
/// 3. A converged solve with no byte +112 and no byte +113: the residual at the result (`NR1_data`, which can set
///    the byte +112), and s = 1 if the tolerance (+104 with the byte +112, else +96) is not more than |r|
///    (`cmova`, thus a NaN gives 1).
/// 4. A byte +112: the solve of [`PpPpaTData`] with the same solver from the parameter +120, then
///    `pp_ppa_constraints_solved`. A failure of that path gives the result 0 if the first solve failed.
/// 5. The point at the result t (slot 61 with `true` and the side of `pn_discon_side_f(B)`). If ε₁₀ > |P′|
///    (`comisd` with `ja`), the result is 0. Else u = P′/|P′|, q = P + v·(u.y, −u.x), and the move m = q − pB.
/// 6. The root of `pp_ppa_root(pA + m, F, u, A, L)` (0x785440). If it and the root argument are 1 or 2 and are
///    different (0x78e24b thru 0x78e8c6), the search of the other solution (the private `other_solution`) can
///    replace t and m.
/// 7. `then_translate(m)`, and `DCM2_dm_set_help_parameter` of the curve end of B with t. The result is s.
///
/// A failed first solve with no byte gives `pp_ppa_constraints_solved` (0x785e70) at the last x of the solve: 0 fails the
/// function, else the status and the parameter are the result and that x.
///
/// A first solve with the byte +113 and no byte +112 (the start at the point, 0x78e338) solves again with a new
/// `DCM2_pp_ppa_data` from a step away from the parameter +120 (the private `restart_from_point`). A failure gives the
/// result 0. Else the status is 1 with the byte +112 of that solve, else 2, and step 5 follows.
///
/// # Panics
///
/// For a curve with no bound handler or a general bound handler in the start at the point (task G.7), and for the
/// panics of `run_solver`, of `dm_get_parameter`, of `DCM2_parametric_projected_point`, and of the evaluator.
pub fn t_pp_ppa(a: &BondData, b: &mut BondData, root: i32, t: &mut Transform2d) -> TStatus {
    let globals = b.globals;
    let ctx = globals.view;
    let distance = a.value;
    let mut value = b.value;
    let mut side = b.kept_root() - 1;
    if value < 0.0 {
        value = -value;
        side = 1 - side;
    }
    if side > 0 {
        value = -value;
    }
    let pa = a.gm_value();
    let pb = b.gm_value();
    let f = a.gm_value_f();
    let offset = pa - pb;
    let discon_side = pn_discon_side_f(b);
    let curve = *b.fixed();
    let linear = a.globals.linear;
    let accuracy = a.globals.accuracy;
    let mut data = PpPpaData {
        curve,
        point: a.fixed().value(&a.globals.view),
        offset,
        distance,
        value,
        tolerance: maxsd(accuracy * accuracy, (accuracy + accuracy) * distance),
        tolerance_low: maxsd(linear * linear, (linear + linear) * distance),
        turning: false,
        at_point: false,
        kept: 0.0,
        globals,
    };
    let dimension = b
        .dimension
        .expect("DCM2_t_pp_ppa (0x78dc90) of a bond with no dimension data reads a null dimension end (+24)");
    let (_, t0) = dm_get_parameter(&dimension, !b.order, &curve, b.moving(), &globals);
    let mut solver = Newton1d::default();
    let option = globals.minimize_help_parameter_change;
    let (ok, solved) = solver.run_solver(&mut data, t0, option, 0, globals.angular, globals.epsilon);
    let mut parameter = solved.unwrap_or(t0);
    let mut status = 2;
    if !data.turning && data.at_point {
        // 0x78e338: the solve found a point of the curve at F. The solve starts again at a step from that point.
        match restart_from_point(&data, t0) {
            Some((at, turning)) => {
                parameter = at;
                if turning {
                    status = 1;
                }
            }
            None => return TStatus::Failed,
        }
    } else if !ok && !data.turning {
        // 0x78e2b9: the parameter of the constraints is the field +48 of a copy of the `nr_info` (+56) of the solver,
        // that is the last x of the solve (+104).
        status = pp_ppa_constraints_solved(&curve, &globals, solver.result, discon_side, value, f, distance);
        if status == 0 {
            return TStatus::Failed;
        }
        parameter = solver.result;
    }
    if data.turning {
        // 0x78dfe7: the second solve reuses the solver. A failure fails the function only if the first solve failed
        // (r12b at 0x78e099).
        let mut turning = PpPpaTData {
            curve,
            point: f,
            offset,
            globals,
        };
        let (second, solution) =
            solver.run_solver(&mut turning, data.kept, option, 0, globals.angular, globals.epsilon);
        let at = solution.unwrap_or(data.kept);
        let constraints = if second {
            pp_ppa_constraints_solved(&curve, &globals, at, discon_side, value, f, distance)
        } else {
            0
        };
        if constraints != 0 {
            status = constraints;
            parameter = at;
        } else if !ok {
            return TStatus::Failed;
        }
    } else if !data.at_point {
        // 0x78e760: the residual at the parameter, which can set the byte +112, and `cmova` (a NaN gives 1).
        let (mut r, mut d) = (0.0, 0.0);
        let _ = data.data(&mut r, &mut d, parameter);
        let tolerance = if data.turning {
            data.tolerance_low
        } else {
            data.tolerance
        };
        status = if tolerance > r.abs() { status } else { 1 };
    }
    let (point, first) = parametric_point(&curve, &ctx, parameter, discon_side);
    let len = first.length();
    if globals.epsilon > len {
        return TStatus::Failed;
    }
    let u = Vec2::new(first.x / len, first.y / len);
    let q = point + normal(u) * value;
    let mut m = q - pb;
    let found = pp_ppa_root(pa + m, f, u, a.globals.angular, a.globals.linear);
    if ((found - 1) | (root - 1)) & 2 == 0 && found != root {
        // 0x78e24b thru 0x78e8c6: the other solution. A failure of the search keeps the first solution, and the
        // status does not change. Only a point of the second solution with |P′| < E fails the function.
        match other_solution(&data, a, b, f, t0, parameter, discon_side, pb) {
            OtherSolution::Keep => {}
            OtherSolution::Found(other, move_to) => {
                parameter = other;
                m = move_to;
            }
            OtherSolution::Failed => return TStatus::Failed,
        }
    }
    t.then_translate(m);
    if let Some(d) = b.dimension.as_mut() {
        dm_set_help_parameter(d, !b.order, curve.kind, parameter, ctx.state);
    }
    match status {
        2 => TStatus::Exact,
        1 => TStatus::Resolution,
        _ => TStatus::Failed,
    }
}

/// The factor of the parametric accuracy for the step of [`restart_from_point`]: the double 10.0 at 0xb883e0.
const ACCURACY_STEPS: f64 = 10.0;

/// The path of [`t_pp_ppa`] after a first solve that found a point of the curve at F with an offset of almost 0 (the
/// byte +113, 0x78e338 thru 0x78e676) and no turning point. `first` is the data of the first solve, and `t0` its start
/// parameter. The result is the parameter and the byte +112 of the second solve, or `None` if the second solve fails.
/// O(k) in the iterations of the solve.
///
/// With x the parameter of the byte (+120), a the parametric accuracy of C (slot 187), and L the linear resolution:
///
/// 1. The limits of C (slot 66: hi and lo, and the result `limited`). P′ of C at x (slot 61 with `true` and the side
///    2). The step s is L/|P′| if L ≤ |P′| (`comisd` with `jbe`, thus a NaN length also), else 10·a.
/// 2. With `limited`: a > |x − lo| keeps s, else a > |x − hi| gives −s. Else, and with no limits, s becomes −s
///    unless x < t0 (`cmpnltsd` and `blendvpd`, thus a NaN gives −s).
/// 3. y = x + s. The bound handler of C (slot 199) gives its two bounds (slot 8): u, the value of the first bound
///    (slot 2), and v, the value of the second bound (slot 4). If y > u and u − a > x, y becomes u. Else if v > y and
///    x > a + v, y becomes v. With `limited`, y > hi gives y = hi, and else lo > y gives y = lo.
/// 4. A new `DCM2_pp_ppa_data` with the fields of `first` and clear bytes, and a new solver from y (`run_solver`
///    with the option 10120 and the mode 0).
///
/// # Panics
///
/// For a curve with no bound handler or with the general handler of a parametric curve of the application (task
/// G.7), and for the panics of the solve and of the evaluator.
fn restart_from_point(first: &PpPpaData, t0: f64) -> Option<(f64, bool)> {
    let curve = first.curve;
    let globals = first.globals;
    let limits = curve.spline_limits();
    let accuracy = limits.accuracy(globals.epsilon);
    let x = first.kept;
    let (_, derivative) = parametric_point(&curve, &globals.view, x, 2);
    let len = derivative.length();
    let mut step = if jbe(globals.linear, len) {
        globals.linear / len
    } else {
        accuracy * ACCURACY_STEPS
    };
    let near_lo = limits.limited && accuracy > (x - limits.lo).abs();
    let near_hi = limits.limited && !near_lo && accuracy > (x - limits.hi).abs();
    let below_start = x < t0;
    if near_hi || (!near_lo && !below_start) {
        step = -step;
    }
    let mut y = x + step;
    let (upper, lower) = match curve_limits(&curve) {
        Nr1Limits::Curve { lo, hi } => (f64::from_bits(hi), f64::from_bits(lo)),
        // `BH_current_bounds` (slot 8, the base 0x2b9bb0) of `DCM2_period_limits`: the upper limit (hi) and the
        // lower limit (lo).
        Nr1Limits::Period(p) => (p.hi(), p.lo()),
        other => stop(
            &format!("the bound handler {other:?} of the start at the point (the byte +113)"),
            0x78_e431,
        ),
    };
    if y > upper && upper - accuracy > x {
        y = upper;
    } else if lower > y && x > accuracy + lower {
        y = lower;
    }
    if limits.limited {
        if y > limits.hi {
            y = limits.hi;
        } else if limits.lo > y {
            y = limits.lo;
        }
    }
    let mut data = PpPpaData {
        turning: false,
        at_point: false,
        kept: 0.0,
        ..*first
    };
    let mut solver = Newton1d::default();
    let option = globals.minimize_help_parameter_change;
    let (ok, solved) = solver.run_solver(&mut data, y, option, 0, globals.angular, globals.epsilon);
    ok.then(|| (solved.unwrap_or(y), data.turning))
}

/// The result of the search of the other solution of [`t_pp_ppa`].
#[derive(Clone, Copy, PartialEq, Debug)]
enum OtherSolution {
    /// The search gives no other solution, and the first solution stays (`goto LABEL_14`)
    Keep,
    /// The parameter and the move of the other solution
    Found(f64, Vec2),
    /// The point of the other solution has |P′| < E, and the function fails (`LABEL_36`)
    Failed,
}

/// The search of the other solution of [`t_pp_ppa`] (0x78e24b thru 0x78e8c6), when the root of the first solution is
/// 1 or 2 and is not the requested root. `first` is the data of the first solve, `f` the point F, `t0` the start
/// parameter of the first solve, `t1` its result, and `side` the side of B. O(k) in the iterations of the solves.
///
/// 1. `DCM2_parametric_projected_point(F, t0, C, &Q, &tq, null)` (0x77dc90). If it succeeds, F is on the curve (L >
///    |Q − F|, `DCM2_gm_distance_to_point` of the geometry of A, 0x5c2ec0, with `comisd` and `jbe`), and the reflected
///    parameter t′ = tq + tq − t1 is in the limits of the curve (slot 66 gives no limits, or hi > t′ > lo), the second
///    solve starts at t′. Else it starts at `current_parameter_f` of B (0x2be300). With no help parameter there, the
///    first solution stays.
/// 2. A new `DCM2_pp_ppa_data` with the fields of the first one and clear bytes, and a new solver (`run_solver` with
///    the option 10120 and the mode 0). A failure or the byte +112 keeps the first solution.
/// 3. The point at the result: slot 61 with `true` and the side of B. If E ≤ |P′|, the result is that parameter and
///    the move q − pB, with q = P + v·(u.y, −u.x) and u = P′/|P′|. Else the function fails.
///
/// The original does not test the root of the second solution, and the status of the first solve stays.
#[allow(clippy::too_many_arguments)]
fn other_solution(
    first: &PpPpaData,
    a: &BondData,
    b: &BondData,
    f: Vec2,
    t0: f64,
    t1: f64,
    side: i32,
    pb: Vec2,
) -> OtherSolution {
    let curve = first.curve;
    let globals = first.globals;
    let (projected, q, tq) = parametric_projected_point(f, t0, &curve, &globals);
    // 0x78e93f, 0x78e98b, and 0x78e995: `comisd` with `jbe` to the fallback, thus a NaN takes the fallback.
    let reflected = if projected && !jbe(a.globals.linear, gm_distance_to_point_in(q, a.fixed(), &a.globals)) {
        let t = tq + tq - t1;
        let limits = curve.spline_limits();
        if limits.limited && (jbe(limits.hi, t) || jbe(t, limits.lo)) {
            None
        } else {
            Some(t)
        }
    } else {
        None
    };
    let start = match reflected {
        Some(t) => t,
        None => match current_parameter_checked(b.dimension.as_ref(), !b.order, &globals.view) {
            Some(t) => t,
            None => return OtherSolution::Keep,
        },
    };
    let mut data = PpPpaData {
        turning: false,
        at_point: false,
        kept: 0.0,
        ..*first
    };
    let mut solver = Newton1d::default();
    let option = globals.minimize_help_parameter_change;
    let (ok, solved) = solver.run_solver(&mut data, start, option, 0, globals.angular, globals.epsilon);
    if !ok || data.turning {
        return OtherSolution::Keep;
    }
    let parameter = solved.unwrap_or(start);
    let (point, derivative) = parametric_point(&curve, &globals.view, parameter, side);
    let len = derivative.length();
    // 0x78eb7d: `comisd E, |P′|` with `ja` to the failure, thus a NaN length goes on.
    if a.globals.epsilon > len {
        return OtherSolution::Failed;
    }
    let u = Vec2::new(derivative.x / len, derivative.y / len);
    let q = point + normal(u) * first.value;
    OtherSolution::Found(parameter, q - pb)
}

/// `pp_ppa_root(p, q, P′, A, L)` (0x785440, static): refer to [`super::two_bonds`]. The result is 1 to 4. O(1).
fn pp_ppa_root(p: Vec2, q: Vec2, first: Vec2, angular: f64, linear: f64) -> i32 {
    super::two_bonds::pp_ppa_root(p, q, first, angular, linear)
}

#[cfg(test)]
mod tests {
    use d3u::geom::Vec2;

    use super::{maxsd, normal};

    #[test]
    fn maxsd_takes_the_second_operand_for_a_nan() {
        assert_eq!(maxsd(2.0, 1.0), 2.0);
        assert_eq!(maxsd(1.0, 2.0), 2.0);
        assert_eq!(maxsd(f64::NAN, 3.0), 3.0);
        assert!(maxsd(3.0, f64::NAN).is_nan());
    }

    #[test]
    fn the_normal_turns_the_tangent_clockwise() {
        assert_eq!(normal(Vec2::new(1.0, 0.0)), Vec2::new(0.0, -1.0));
        assert_eq!(normal(Vec2::new(0.0, 1.0)), Vec2::new(1.0, 0.0));
    }
}
