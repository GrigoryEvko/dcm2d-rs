//! The construction of a point with the offset distances to two parametric curves: `DCM2_t_pp_papa(A, B, root, T)`
//! (0x791950), with its two interfaces of the 2-D Newton solve, `DCM2_pp_papa_data` (vtable 0xdfb168) and
//! `DCM2_pp_papa_t_data` (vtable 0xdfb0c8). `DCM2_t_pp_papa_translate` (0x792930) calls `globals_seed` and then this
//! function with the same arguments.
//!
//! A is the bond to the curve C1 with the offset v1 (+64, with the sign of the root and of the alignment of A), and B
//! is the bond to the curve C2 with the offset v2. The offset point Q(t) = P(t) + v·(T.y, −T.x) of each curve, with T
//! the unit tangent, must be the point that moves: Q1(u) − Q2(v) = pA − pB, with pA and pB the positions of the
//! geometry that moves in the two bonds.
//!
//! The two interfaces derive from `DCM2_parasolve_NR2D`: slot 0 is `NR2_data` (0x76e8c0, the curve data of the two
//! curves with the side `DCM_PN_DEFAULT`, then `get_data`), the slots 1 and 2 are the bounds of the two curves (slot
//! 199 of each), the slots 3 and 4 are the base maximum steps (no maximum), and the slots 15 and 16 are the two
//! curves. The slots 7 thru 9 (`NR2_solved_at_g1_dcon`) are for a discontinuity of a curve, which the curves of the
//! port do not have. Thus the byte +24 and the point +64 of `DCM2_pp_papa_data`, which only those slots write, stay 0.

use d3u::geom::Vec2;

use crate::construct::bond::{BondData, BondGlobals};
use crate::construct::derivative_points::{curve_bounds, curve_limits, nr_geometry};
use crate::construct::ellipse::{dm_set_help_parameter, pn_discon_side_f};
use crate::construct::geometry::BondGeometry;
use crate::construct::spline_root::{PN_DEFAULT, parametric_derivatives, parametric_point};
use crate::model::dimension::DimensionData;
use crate::model::help_parameter::HelpParameter;
use crate::model::kinds::GeometryKind;
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;
use crate::system::newton_1d::{Nr1Geometry, Nr1Limits};
use crate::system::newton_2d::{Newton2d, Nr2Derivs, Nr2Interface};

/// The normal (v.y, −v.x) of a vector: `D3U_vec2(v.y, −v.x)`.
fn normal(v: Vec2) -> Vec2 {
    Vec2::new(v.y, -v.x)
}

/// Panic for a branch of [`t_pp_papa`] that has no port.
#[cold]
fn stop(what: &str, address: u32) -> ! {
    panic!("{what} ({address:#x}) of DCM2_t_pp_papa (0x791950) comes with task G.7")
}

/// `DCM2_pp_papa_data` (vtable 0xdfb168): the residual (Q1(u) − Q2(v)) − (pA − pB) of the two offset points. The
/// fields give their offsets.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct PpPapaData<'a> {
    /// The curve C1 of A (+8)
    pub first: BondGeometry<'a>,
    /// The curve C2 of B (+16)
    pub second: BondGeometry<'a>,
    /// pA − pB (+32)
    pub offset: Vec2,
    /// The signed offsets v1 (+48) and v2 (+56)
    pub values: [f64; 2],
    /// The byte +80: `get_data` found a point where the two tangents are almost parallel
    pub turning: bool,
    /// The parameters (u, v) (+88 and +96) of the first point of the byte +80
    pub kept: [f64; 2],
    /// The globals of C1: L (manager +88), Lg (g2 +88), and ε₁₀ (manager +104)
    pub globals: BondGlobals,
}

impl Nr2Interface for PpPapaData<'_> {
    /// `NR2_data(derivs, u, v)` (0x76e8c0) and `DCM2_pp_papa_data::get_data` (0x787080). O(p²) in the degree of a
    /// spline.
    ///
    /// With P, P′, P″, T, and T′ of `DCM2_parametric_derivatives` (0x77c850) of each curve: Q = P + v·(T.y, −T.x) and
    /// Q′ = P′ + v·(T′.y, −T′.x). With r = (Q1 − Q2) − (pA − pB): r1 = r.x, r2 = r.y, ∂r1/∂u = Q′1.x, ∂r1/∂v =
    /// −Q′2.x, ∂r2/∂u = Q′1.y, and ∂r2/∂v = −Q′2.y.
    ///
    /// Then k = √(L + L), divided by √(|P″1| + |P″2|) if that sum is more than ε₁₀ (L and ε₁₀ of the manager globals
    /// of C1). If the byte +80 is clear and k > |T1 × T2|, the byte gets set and +88 gets (u, v). The result is
    /// `true`.
    fn data(&mut self, derivs: &mut Nr2Derivs, u: f64, v: f64) -> bool {
        let [v1, v2] = self.values;
        let e1 = parametric_derivatives(&self.first, u, PN_DEFAULT, &self.globals);
        let q1 = e1.point + normal(e1.tangent) * v1;
        let dq1 = e1.first + normal(e1.tangent_derivative) * v1;
        let e2 = parametric_derivatives(&self.second, v, PN_DEFAULT, &self.globals);
        let q2 = e2.point + normal(e2.tangent) * v2;
        let dq2 = e2.first + normal(e2.tangent_derivative) * v2;
        let r = (q1 - q2) - self.offset;
        *derivs = Nr2Derivs {
            r1: r.x,
            r2: r.y,
            r1_u: dq1.x,
            r1_v: -dq2.x,
            r2_u: dq1.y,
            r2_v: -dq2.y,
        };
        let sum = e1.second.length() + e2.second.length();
        let linear = self.globals.linear;
        let mut k = d3u::maths::sqrt(linear + linear);
        if sum <= self.globals.epsilon {
            if self.turning {
                return true;
            }
        } else {
            k /= d3u::maths::sqrt(sum);
        }
        if !self.turning && k > e1.tangent.cross(e2.tangent).abs() {
            self.turning = true;
            self.kept = [u, v];
        }
        true
    }

    /// `DCM2_pp_papa_data::NR2_solved(r1, r2)` (0x788770): Lg·Lg > r1·r1 + r2·r2 if the byte +80 is clear, else slot
    /// 6.
    fn solved(&self, r1: f64, r2: f64) -> bool {
        if self.turning {
            return self.solved_low(r1, r2);
        }
        let lg = self.globals.accuracy;
        lg * lg > r1 * r1 + r2 * r2
    }

    /// `DCM2_pp_papa_data::NR2_solved_low(r1, r2)` (0x793b20): L·L > r1·r1 + r2·r2.
    fn solved_low(&self, r1: f64, r2: f64) -> bool {
        let l = self.globals.linear;
        l * l > r1 * r1 + r2 * r2
    }

    /// `NR2_bounds_u` (0x76d400): slot 199 of C1.
    fn bounds_u(&self) -> Option<Nr1Limits> {
        curve_bounds(&self.first)
    }

    /// `NR2_bounds_v` (0x76d410): slot 199 of C2.
    fn bounds_v(&self) -> Option<Nr1Limits> {
        curve_bounds(&self.second)
    }

    /// `u_geom` (0x7847e0): C1.
    fn u_geometry(&self) -> Option<Nr1Geometry> {
        Some(nr_geometry(&self.first, &self.globals))
    }

    /// `v_geom` (0x7847f0): C2.
    fn v_geometry(&self) -> Option<Nr1Geometry> {
        Some(nr_geometry(&self.second, &self.globals))
    }
}

/// `DCM2_pp_papa_t_data` (vtable 0xdfb0c8): the turning point of the two curves, where the two tangents are parallel
/// and the vector w = (P1 − P2) − (pA − pB) is normal to C1.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct PpPapaTData<'a> {
    /// The curve C1 (+8)
    pub first: BondGeometry<'a>,
    /// The curve C2 (+16)
    pub second: BondGeometry<'a>,
    /// pA − pB (+32)
    pub offset: Vec2,
    /// The globals of C1: L, A, Lg, and ε₁₀
    pub globals: BondGlobals,
}

impl Nr2Interface for PpPapaTData<'_> {
    /// `NR2_data` (0x76e8c0) and `DCM2_pp_papa_t_data::get_data` (0x785700). O(p²) in the degree of a spline.
    ///
    /// With w = (P1 − P2) − (pA − pB): r1 = T1 × T2, r2 = w·T1, ∂r1/∂u = T′1 × T2, ∂r1/∂v = T1 × T′2, ∂r2/∂u =
    /// w·T′1 + P′1·T1, and ∂r2/∂v = (−P′2)·T1. The result is `true`.
    fn data(&mut self, derivs: &mut Nr2Derivs, u: f64, v: f64) -> bool {
        let e1 = parametric_derivatives(&self.first, u, PN_DEFAULT, &self.globals);
        let e2 = parametric_derivatives(&self.second, v, PN_DEFAULT, &self.globals);
        let w = (e1.point - e2.point) - self.offset;
        let along = e1.first.dot(e1.tangent);
        *derivs = Nr2Derivs {
            r1: e1.tangent.cross(e2.tangent),
            r2: w.dot(e1.tangent),
            r1_u: e1.tangent_derivative.cross(e2.tangent),
            r1_v: e1.tangent.cross(e2.tangent_derivative),
            r2_u: w.dot(e1.tangent_derivative) + along,
            r2_v: (-e2.first).dot(e1.tangent),
        };
        true
    }

    /// `DCM2_pp_papa_t_data::NR2_solved(r1, r2)` (0x793aa0): ε₁₀ > |r1| and Lg > |r2|.
    fn solved(&self, r1: f64, r2: f64) -> bool {
        self.globals.epsilon > r1.abs() && self.globals.accuracy > r2.abs()
    }

    /// `DCM2_pp_papa_t_data::NR2_solved_low(r1, r2)` (0x793ae0): A > |r1| and L > |r2|.
    fn solved_low(&self, r1: f64, r2: f64) -> bool {
        self.globals.angular > r1.abs() && self.globals.linear > r2.abs()
    }

    fn bounds_u(&self) -> Option<Nr1Limits> {
        curve_bounds(&self.first)
    }

    fn bounds_v(&self) -> Option<Nr1Limits> {
        curve_bounds(&self.second)
    }

    fn u_geometry(&self) -> Option<Nr1Geometry> {
        Some(nr_geometry(&self.first, &self.globals))
    }

    fn v_geometry(&self) -> Option<Nr1Geometry> {
        Some(nr_geometry(&self.second, &self.globals))
    }
}

/// The index of the end `first` of the dimension data.
const fn end_index(first: bool) -> usize {
    if first { 0 } else { 1 }
}

/// `DCM2_bond_data::parametric_dimension_point_f(&t)` (0x2bdff0): `dm_parametric_dimension_point(&t, curve, g)`
/// (0x395140) of the end of the partner curve (`other_dim_end` of +24), with g the geometry that moves. O(k) in the
/// iterations of the near point.
///
/// - An end with a help parameter: `parameter(true)` of it (slot 4), and slot 227 gives t with no change.
/// - An end with no help object and a geometry that moves that is not a curve (type bits not in 0xF0078): t of
///   `DCM2_ellipse_near_point(curve, g, h, hg, null)` (0x446980) with a new help parameter h of the curve. For a
///   curve that is not an ellipse, and for a near point that fails, t is 0.0.
///
/// # Panics
///
/// For a bond with no dimension data, for an end with a help vector, and for a curve as the geometry that moves
/// (`dm_get_parameters`, task G.7).
fn parametric_dimension_point_f(b: &BondData) -> f64 {
    let data: DimensionData = b
        .dimension
        .expect("parametric_dimension_point_f (0x2bdff0) of a bond with no dimension data reads a null dimension end");
    let globals = b.globals;
    let i = end_index(!b.order);
    if let Some(end) = data.parameters[i] {
        return end.help.parameter(globals.view.state, true);
    }
    if data.vectors[i].is_some() {
        stop("dm_parametric_dimension_point of an end with a help vector", 0x2b_dff0);
    }
    let moving = b.moving();
    if moving.type_bit() & 0xF_0078 != 0 {
        stop("dm_get_parameters of dm_parametric_dimension_point", 0x2b_dff0);
    }
    let curve = b.fixed();
    if curve.kind != GeometryKind::ELLIPSE {
        if curve.kind == GeometryKind::OFFSET_ELLIPSE {
            stop("dm_parametric_dimension_point of an offset ellipse", 0x2b_dff0);
        }
        return 0.0;
    }
    let mut h = HelpParameter::new(false);
    if crate::construct::ellipse_near::ellipse_near_point(curve, moving, &mut h, &globals) == 0 {
        return 0.0;
    }
    h.parameter(globals.view.state, true)
}

/// The offset point Q = P + v·n of a curve at t with the side `side`: P and P′ of slot 61 (`true`), and n = (u.y,
/// −u.x) with u = P′/|P′| only if |P′| > ε₁₀ (`D3U_vec2::operator/=`), else u = P′. O(p²) in the degree.
fn offset_point(curve: &BondGeometry, globals: &BondGlobals, t: f64, side: i32, v: f64) -> Vec2 {
    let (point, first) = parametric_point(curve, &globals.view, t, side);
    let len = first.length();
    let u = if len > globals.epsilon {
        Vec2::new(first.x / len, first.y / len)
    } else {
        first
    };
    point + normal(u) * v
}

/// The next step of [`t_pp_papa`] after the first solve.
#[derive(Clone, Copy, PartialEq, Debug)]
enum Next {
    /// `LABEL_18`: the point at the parameters
    Finish,
    /// `LABEL_38`: the solve of the turning point
    Turning,
    /// `LABEL_50`: the search at the limits of the two curves
    Limits,
}

/// The signed offset of a bond: v (+64), −v for a root more than 1 (`DCM2_dimension_data::root(1)`, or +56 with no
/// data). With a specified alignment, |v|, and −|v| if the alignment byte (+240) is set. O(1).
fn signed_value(b: &BondData) -> f64 {
    let mut v = b.value;
    if b.dimension.map_or(b.local_root, |d| d.root(1)) > 1 {
        v = -v;
    }
    if b.alignment_specified() {
        v = v.abs();
        if b.alignment {
            v = -v;
        }
    }
    v
}

/// The construction `DCM2_t_pp_papa(A, B, root, T)` (0x791950) of a point with the curve bonds `a` and `b`. The result
/// is [`TStatus::Exact`], [`TStatus::Resolution`], or [`TStatus::Failed`]. The root argument has no effect. O(k) in
/// the iterations of the solves.
///
/// 1. The signed offsets v1 and v2 of the two bonds (+64, negated for a root more than 1, and |v| or −|v| with a
///    specified alignment), pA and pB (`gm_value`), and the sides s1 and
///    s2 of the two curve ends (`pn_discon_side_f`).
/// 2. The solve of [`PpPapaData`] (`DCM2_newtraph_2D::run_solver` with the manager and g2 globals of A) from the
///    parameters of `parametric_dimension_point_f` of A and B. The status s is 2.
/// 3. A converged solve with no byte +80: the point at its result (step 6).
/// 4. A converged solve with the byte +80: if a curve has no limits (slot 66), the solve of the turning point (step
///    5). The test of the limits of two curves with limits (`parameter_values_equal` and `DCM2_geometry::curvature`)
///    has no port. A failed solve: step 5 with the byte +80, else the search at the limits.
/// 5. The solve of [`PpPapaTData`] with the same solver from the parameters +88. If it converges and the offset
///    points Q1 and Q2 at its result (with the sides s1 and s2) give d = |(Q1 − Q2) − (pA − pB)| < L, the result is
///    that solution, and s becomes 1 if d > Lg. Else s is 1, and a first solve that converged gives its result.
///    Else the search at the limits.
/// 6. The search at the limits: the result is 0 if Lg ≤ |v1|, Lg ≤ |v2|, Lg ≤ |pA − pB|, or a curve has no limits.
///    The search of the limits of two curves with limits has no port.
/// 7. The point: P and P′ of C1 at u (slot 61 with `true` and s1). If ε₁₀ > |P′|, the result is 0. Else T translates
///    by P + v1·(u′.y, −u′.x) − pA with u′ = P′/|P′|. Then `DCM2_dm_set_help_parameter` of the curve end of A with u
///    and of B with v. The result is s.
///
/// # Panics
///
/// For the branches of two curves with limits (task G.7), and for the panics of the solves and the evaluators.
pub fn t_pp_papa(a: &mut BondData, b: &mut BondData, t: &mut Transform2d) -> TStatus {
    let globals = a.globals;
    let (v1, v2) = (signed_value(a), signed_value(b));
    let (pa, pb) = (a.gm_value(), b.gm_value());
    let (c1, c2) = (*a.fixed(), *b.fixed());
    let (s1, s2) = (pn_discon_side_f(a), pn_discon_side_f(b));
    let offset = pa - pb;
    let mut data = PpPapaData {
        first: c1,
        second: c2,
        offset,
        values: [v1, v2],
        turning: false,
        kept: [0.0; 2],
        globals,
    };
    let start = [parametric_dimension_point_f(a), parametric_dimension_point_f(b)];
    let mut solver = Newton2d::default();
    let first = solver.run_solver(&mut data, start, globals.angular, globals.epsilon);
    let mut status = 2;
    let mut uv = [0.0; 2];
    let limited = |c: &BondGeometry| curve_limits(c, &globals).0.limited;
    let mut next = match first {
        None if data.turning => Next::Turning,
        None => Next::Limits,
        Some(x) if !data.turning => {
            uv = x;
            Next::Finish
        }
        Some(x) => {
            uv = x;
            if limited(&c1) && limited(&c2) {
                stop(
                    "parameter_values_equal and DCM2_geometry::curvature of two curves with limits",
                    0x79_1950,
                );
            }
            Next::Turning
        }
    };
    if next == Next::Turning {
        let mut turning = PpPapaTData {
            first: c1,
            second: c2,
            offset,
            globals,
        };
        let second = solver.run_solver(&mut turning, data.kept, globals.angular, globals.epsilon);
        let found = second.and_then(|[u, v]| {
            let q1 = offset_point(&c1, &globals, u, s1, v1);
            let q2 = offset_point(&c2, &globals, v, s2, v2);
            let d = ((q1 - q2) - offset).length();
            (globals.linear > d).then_some(([u, v], d))
        });
        next = match found {
            Some((x, d)) => {
                uv = x;
                if d > globals.accuracy {
                    status = 1;
                }
                Next::Finish
            }
            None => {
                status = 1;
                if first.is_some() { Next::Finish } else { Next::Limits }
            }
        };
    }
    if next == Next::Limits {
        let lg = globals.accuracy;
        if lg <= v1.abs() || lg <= v2.abs() || lg <= offset.length() || !limited(&c1) || !limited(&c2) {
            return TStatus::Failed;
        }
        stop("the search at the limits of two curves with limits", 0x79_1950);
    }
    let (point, derivative) = parametric_point(&c1, &globals.view, uv[0], s1);
    let len = derivative.length();
    if globals.epsilon > len {
        return TStatus::Failed;
    }
    let u = Vec2::new(derivative.x / len, derivative.y / len);
    let q = point + normal(u) * v1;
    t.then_translate(q - pa);
    let state = globals.view.state;
    if let Some(d) = a.dimension.as_mut() {
        dm_set_help_parameter(d, !a.order, c1.kind, uv[0], state);
    }
    if let Some(d) = b.dimension.as_mut() {
        dm_set_help_parameter(d, !b.order, c2.kind, uv[1], state);
    }
    if status == 2 {
        TStatus::Exact
    } else {
        TStatus::Resolution
    }
}
