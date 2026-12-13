//! The root of one bond of two parametric curves (task G.7): the index 87 of `DCM2_geometry_solver::root_from_one`
//! (0x58c180) for a distance, `DCM2_r_pa_pa` (0x7914b0), with the two parameters of `DCM2_dm_relax_parameters`
//! (0x393080) and the turning points of two curves.
//!
//! The turning point of two curves with help parameters is `DCM2_gm_turning_point` (0x5cf0e0) of the curve of end 0:
//!
//! - Two ellipses: `ellipse_ellipse_tp` (0x446720) of `DCM2_ellipse_turning_point` (0x446fb0).
//! - An offset of an ellipse with no extension: the turning point of its base ellipse
//!   (`DCM2_offset_ellipse_turning_point`, 0x5dab60), with the same help parameter.
//! - A spline, a conic, or a parametric curve and an ellipse: the case 3 of `DCM2_parametric_turning_point` (0x781de0),
//!   the 2-D solve of [`PaEllTpData`].
//! - Two curves of the types 4 to 6, or such a curve and an offset of an ellipse:
//!   `DCM2_parametric_turning_point(c1, c2, t1, t2, …)` (0x781600), the 2-D solve of [`PaPaTpData`].
//!
//! The curves of the port have no discontinuity, thus the `nr_info` of the caller gets no discontinuity. The paths of an
//! end with no help object stop by name.

use d3u::geom::Vec2;

use super::bond::{BondData, BondGlobals};
use super::derivative_points::{Nr2Info, curve_limits, hit_limit};
use super::ellipse::{
    current_parameter_f, dm_set_help_parameter, parameter_end_help_point, pn_discon_side, pn_discon_side_f,
};
use super::geometry::BondGeometry;
use super::points_lines::pp_lpa::curve_geometry;
use super::spline_root::{
    NrSolveInfo, PN_DEFAULT, ParaPointData, parametric_derivatives, parametric_point, parametric_point_only,
    relax_keeps_help_parameter,
};
use crate::model::dimension::DimensionData;
use crate::model::help_parameter::{HelpParameter, ParametricLimits};
use crate::model::kinds::GeometryKind;
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;
use crate::system::newton_1d::{Newton1d, Nr1Geometry, Nr1Limits};
use crate::system::newton_2d::{Newton2d, Nr2Derivs, Nr2Interface};

/// Stop at a path that has no port.
#[cold]
fn not_ported(what: &str, address: u32, task: &str) -> ! {
    panic!("{what} ({address:#x}) comes with task {task}")
}

/// The index of the end `first` of the dimension data: +32 (end 0) for the first end, +40 (end 1) for the other.
const fn end_index(first: bool) -> usize {
    if first { 0 } else { 1 }
}

/// Divide each component by `s`: `D3U_vec2::operator/(double)` (`divpd`).
fn div(v: Vec2, s: f64) -> Vec2 {
    Vec2::new(v.x / s, v.y / s)
}

/// Return `true` for a spline, a conic, a parametric curve of the application, or an offset of one of them: the curves
/// with the limits of slot 66 ([`BondGeometry::spline_limits`]) that take `DCM2_parametric_turning_point`.
fn is_limited_curve(kind: GeometryKind) -> bool {
    super::spline_root::in_relax_mask(kind)
}

/// The limits of slot 66 of the help parameter of a curve: the period of an ellipse or of an offset of an ellipse, else
/// the limits of the curve. O(1).
pub(crate) fn help_limits(g: &BondGeometry) -> ParametricLimits {
    if is_limited_curve(g.kind) {
        g.spline_limits()
    } else {
        ParametricLimits::ELLIPSE
    }
}

/// Slot 199 (`bounds_handler`) of a curve for a 2-D solve: `None` for an ellipse (the handler +456 is null), else the
/// limit handler of the curve. O(1).
fn curve_handler(g: &BondGeometry) -> Option<Nr1Limits> {
    (g.kind != GeometryKind::ELLIPSE).then(|| g.nr1_curve_limits())
}

/// Slot 227 (`snapped_parameter`) of a curve. An offset of an ellipse gives its argument (0x2745c0). O(1).
fn snapped(g: &BondGeometry, t: f64, globals: &BondGlobals) -> f64 {
    if g.kind == GeometryKind::OFFSET_ELLIPSE {
        return t;
    }
    curve_geometry(g, globals).snapped_parameter(t)
}

/// `DCM2_dim_end::dm_help_point(g, hp)` (0x38c340) of the curve `g` at the end `first` into the stack help parameter
/// `hp`. The result is `true` if the end has a help object (+24 of the end is not null): the original gives 1 for each
/// end with a help object, locked or not (0x38c513). O(1).
///
/// # Panics
///
/// For a curve of another type (task G.7), for an end of a spline, a conic, or a parametric curve with no help object
/// (the help point gets `new_vector` of the value of the curve, task G.7), and for the panics of the two help point
/// functions.
fn end_help(
    data: &DimensionData,
    first: bool,
    g: &BondGeometry,
    hp: &mut HelpParameter,
    globals: &BondGlobals,
) -> bool {
    let i = end_index(first);
    let has = data.help_points[i] || data.parameters[i].is_some();
    match g.kind {
        GeometryKind::ELLIPSE | GeometryKind::OFFSET_ELLIPSE => {
            parameter_end_help_point(data, first, hp, globals);
        }
        kind if is_limited_curve(kind) => {
            if !has {
                not_ported(
                    "DCM2_dim_end::dm_help_point of a curve end with no help object (slot 7 of the value of the curve)",
                    0x38_c340,
                    "G.7",
                );
            }
            super::spline_root::spline_end_help_point(data, first, hp, g.spline_limits(), globals);
        }
        kind => not_ported(
            &format!("DCM2_dm_relax_parameters of the curve type {}", kind.0),
            0x39_3080,
            "G.7",
        ),
    }
    has
}

/// `DCM2_pa_pa_tp_data` (vtable 0xd97a98, a `DCM2_parasolve_NR2D`): the turning point of two curves, where the two
/// tangents are parallel and P1 − P2 is normal to the first curve. u is the parameter of the first curve (+8), v the
/// parameter of the second curve (+16). The bytes +24 and +32 and the root +28, which only the slots of a
/// discontinuity read, are not kept.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct PaPaTpData<'a> {
    /// The first curve (+8)
    pub first: BondGeometry<'a>,
    /// The second curve (+16)
    pub second: BondGeometry<'a>,
    /// The globals of the first curve: L, A, and ε₁₀ (manager +88, +96, +104), and Lg (g2 +88)
    pub globals: BondGlobals,
}

impl Nr2Interface for PaPaTpData<'_> {
    /// `DCM2_parasolve_NR2D::NR2_data(derivs, u, v)` (0x76e8c0, the two curve data with the side `DCM_PN_DEFAULT`) and
    /// `DCM2_pa_pa_tp_data::get_data` (0x76f7c0). O(p²) in the degree of a spline.
    ///
    /// With P, P′, T, and T′ of `DCM2_parametric_derivatives` (0x77c850) of each curve and w = P1 − P2: r1 = w·T1,
    /// r2 = T1 × T2, ∂r1/∂u = (w·T′1) + (P′1·T1), ∂r1/∂v = (−P′2)·T1, ∂r2/∂u = T′1 × T2, and ∂r2/∂v = T1 × T′2. The
    /// result is `true`.
    fn data(&mut self, derivs: &mut Nr2Derivs, u: f64, v: f64) -> bool {
        let e1 = parametric_derivatives(&self.first, u, PN_DEFAULT, &self.globals);
        let e2 = parametric_derivatives(&self.second, v, PN_DEFAULT, &self.globals);
        let w = e1.point - e2.point;
        let along = e1.first.dot(e1.tangent);
        *derivs = Nr2Derivs {
            r1: w.dot(e1.tangent),
            r2: e1.tangent.cross(e2.tangent),
            r1_u: w.dot(e1.tangent_derivative) + along,
            r1_v: (-e2.first).dot(e1.tangent),
            r2_u: e1.tangent_derivative.cross(e2.tangent),
            r2_v: e1.tangent.cross(e2.tangent_derivative),
        };
        true
    }

    /// `DCM2_pa_pa_tp_data::NR2_solved(r1, r2)` (0x76d5a0): Lg > |r1| and ε₁₀ > |r2|.
    fn solved(&self, r1: f64, r2: f64) -> bool {
        self.globals.accuracy > r1.abs() && self.globals.epsilon > r2.abs()
    }

    /// `DCM2_pa_pa_tp_data::NR2_solved_low(r1, r2)` (0x76d5e0): L > |r1| and A > |r2|.
    fn solved_low(&self, r1: f64, r2: f64) -> bool {
        self.globals.linear > r1.abs() && self.globals.angular > r2.abs()
    }

    /// `NR2_bounds_u` (0x76d400): slot 199 of the first curve.
    fn bounds_u(&self) -> Option<Nr1Limits> {
        curve_handler(&self.first)
    }

    /// `NR2_bounds_v` (0x76d410): slot 199 of the second curve.
    fn bounds_v(&self) -> Option<Nr1Limits> {
        curve_handler(&self.second)
    }

    /// `u_geom` (0x7847e0): the first curve.
    fn u_geometry(&self) -> Option<Nr1Geometry> {
        Some(curve_geometry(&self.first, &self.globals))
    }

    /// `v_geom` (0x7847f0): the second curve.
    fn v_geometry(&self) -> Option<Nr1Geometry> {
        Some(curve_geometry(&self.second, &self.globals))
    }

    /// Slot 61 of the first (`i` = 0) or the second curve: P″ with the transform and the side `DCM_PN_DEFAULT`. O(p²)
    /// in the degree.
    fn geometry_second_derivative(&self, i: usize, t: f64) -> Vec2 {
        let g = if i == 0 { &self.first } else { &self.second };
        parametric_derivatives(g, t, PN_DEFAULT, &self.globals).second
    }

    /// Slot 66 of the first or the second curve. O(1).
    fn geometry_limits(&self, i: usize) -> ParametricLimits {
        curve_limits(if i == 0 { &self.first } else { &self.second }, &self.globals).0
    }

    /// Slot 199 of the first or the second curve. O(1).
    fn geometry_bounds_handler(&self, i: usize) -> Option<Nr1Limits> {
        curve_handler(if i == 0 { &self.first } else { &self.second })
    }
}

/// `DCM2_pa_ell_tp_data` (constructor 0x776940, vtable 0xd97a00): the turning point of a curve and an ellipse with no
/// extension. u is the parameter of the curve (+48), v the parameter of the ellipse (+56).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct PaEllTpData<'a> {
    /// The curve (+48): a spline, a conic, or a parametric curve
    pub curve: BondGeometry<'a>,
    /// The ellipse (+56)
    pub ellipse: BondGeometry<'a>,
    /// A and B of `DCM2_ellipse_vector_a` and `DCM2_ellipse_vector_b` of the ellipse (+8, +24)
    pub vectors: (Vec2, Vec2),
    /// A·A − B·B (+40)
    pub k: f64,
    /// The globals of the curve: L, A, and ε₁₀ (manager +88, +96, +104), and Lg (g2 +88)
    pub globals: BondGlobals,
}

impl<'a> PaEllTpData<'a> {
    /// `DCM2_pa_ell_tp_data(curve, ellipse)` (0x776940). The limit handler of v (+64) is a `DCM2_ellipse_limits`
    /// (vtable 0xd8c938) with the curve limits ±10π on the ellipse. O(1).
    #[must_use]
    pub fn new(curve: BondGeometry<'a>, ellipse: BondGeometry<'a>, globals: &BondGlobals) -> Self {
        let vectors = ellipse.ellipse_vectors(&globals.view);
        let (a, b) = vectors;
        Self {
            curve,
            ellipse,
            vectors,
            k: a.dot(a) - b.dot(b),
            globals: *globals,
        }
    }
}

impl Nr2Interface for PaEllTpData<'_> {
    /// `DCM2_pa_ell_tp_data::NR2_data(derivs, u, v)` (0x776fb0): `DCM2_curve_data(curve, u, true, DCM_PN_DEFAULT)` and
    /// `get_data` (0x776b70). O(p²) in the degree of the curve.
    ///
    /// `DCM2_parametric_derivatives` gives P, P′, T, and T′ of the curve at u. With (s, c) = `sincos(v)`: Q = (c₀ +
    /// A·c) + B·s with the centre c₀ (slot 55 with `true`), the tangent Tv = ((−A)·s) + B·c, q = Tv·Tv, r = √q, the
    /// unit tangent n = Tv/r, and n′ = ((r·(((−A)·c) − (B·s))) − (((n·k)·s)·c))/q. With w = Q − P: r1 = w·T, r2 = n × T,
    /// ∂r1/∂u = (w·T′) + ((−P′)·T), ∂r1/∂v = Tv·T, ∂r2/∂u = n × T′, and ∂r2/∂v = n′ × T. The result is `true`.
    fn data(&mut self, derivs: &mut Nr2Derivs, u: f64, v: f64) -> bool {
        let ctx = self.globals.view;
        let (s, c) = d3u::maths::sincos(v);
        let d = parametric_derivatives(&self.curve, u, PN_DEFAULT, &self.globals);
        let (a, b) = self.vectors;
        let q_point = (self.ellipse.ellipse_centre(&ctx, true) + a * c) + b * s;
        let tv = (-a) * s + b * c;
        let q = tv.dot(tv);
        let r = d3u::maths::sqrt(q);
        let n = div(tv, r);
        let curve = ((n * self.k) * s) * c;
        let dn = div((((-a) * c) - (b * s)) * r - curve, q);
        let w = q_point - d.point;
        derivs.r1 = w.dot(d.tangent);
        derivs.r2 = n.cross(d.tangent);
        let minus = (-d.first).dot(d.tangent);
        derivs.r1_u = w.dot(d.tangent_derivative) + minus;
        derivs.r1_v = tv.dot(d.tangent);
        derivs.r2_u = n.cross(d.tangent_derivative);
        derivs.r2_v = dn.cross(d.tangent);
        true
    }

    /// `NR2_solved(r1, r2)` (0x76d500): Lg > |r1| and ε₁₀ > |r2|.
    fn solved(&self, r1: f64, r2: f64) -> bool {
        self.globals.accuracy > r1.abs() && self.globals.epsilon > r2.abs()
    }

    /// `NR2_solved_low(r1, r2)` (0x76d540): L > |r1| and A > |r2|.
    fn solved_low(&self, r1: f64, r2: f64) -> bool {
        self.globals.linear > r1.abs() && self.globals.angular > r2.abs()
    }

    /// `NR2_bounds_u` (0x76d580): slot 199 (`bounds_handler`) of the curve.
    fn bounds_u(&self) -> Option<Nr1Limits> {
        Some(self.curve.nr1_curve_limits())
    }

    /// `NR2_bounds_v`: the `DCM2_ellipse_limits` at +64.
    fn bounds_v(&self) -> Option<Nr1Limits> {
        Some(Nr1Limits::Ellipse { unmapped: false })
    }

    /// `u_geom` (0x784ae0): the curve.
    fn u_geometry(&self) -> Option<Nr1Geometry> {
        Some(curve_geometry(&self.curve, &self.globals))
    }

    /// `v_geom` (0x784af0): the ellipse.
    fn v_geometry(&self) -> Option<Nr1Geometry> {
        Some(Nr1Geometry {
            kind: self.ellipse.kind,
            accuracy: ParametricLimits::ELLIPSE.accuracy(self.globals.epsilon),
        })
    }

    /// Slot 61 of the curve (the variable 0) or of the ellipse (the variable 1): P″ with the transform and the side
    /// `DCM_PN_DEFAULT`. O(p²) in the degree.
    fn geometry_second_derivative(&self, i: usize, t: f64) -> Vec2 {
        let g = if i == 0 { &self.curve } else { &self.ellipse };
        parametric_derivatives(g, t, PN_DEFAULT, &self.globals).second
    }

    /// Slot 66 of the curve (its limits) or of the ellipse (0 and 2π with no limit flag). O(1).
    fn geometry_limits(&self, i: usize) -> ParametricLimits {
        if i == 0 {
            self.curve.spline_limits()
        } else {
            ParametricLimits::ELLIPSE
        }
    }

    /// Slot 199 of the curve, or none for the ellipse. O(1).
    fn geometry_bounds_handler(&self, i: usize) -> Option<Nr1Limits> {
        (i == 0).then(|| self.curve.nr1_curve_limits())
    }
}

/// The result of a turning point of two curves g0 and g1.
#[derive(Clone, Copy, PartialEq, Debug)]
struct Turning {
    /// The result of the solve
    ok: bool,
    /// The parameters that go into the help parameters of g0 and g1 (`new_parameter`, slot 8)
    out: [f64; 2],
    /// The `nr_info` of a 2-D solve of a curve that is not an ellipse (the solver kind +4 is 2), or `None` for two
    /// ellipses (the kind stays 0)
    info: Option<Nr2Info>,
    /// The variable of the solve (0 for u, 1 for v) of g0 and of g1, or `None` if the geometry of the variable is not
    /// that geometry (for example the base ellipse of an offset)
    vars: [Option<usize>; 2],
}

impl Turning {
    /// The same result for the two geometries in the opposite order.
    const fn swapped(self) -> Self {
        Self {
            ok: self.ok,
            out: [self.out[1], self.out[0]],
            info: self.info,
            vars: [self.vars[1], self.vars[0]],
        }
    }
}

/// `DCM2_gm_turning_point(g0, h0, g1, h1, h0, h1, nr)` (0x5cf0e0) of two curves with the help parameters t0 and t1
/// (refer to the table of the module). O(k) in the iterations of the 2-D solve.
///
/// # Panics
///
/// For a curve of another type (task G.7), and for the panics of the solves.
fn curve_turning_point(g0: &BondGeometry, g1: &BondGeometry, t0: f64, t1: f64, globals: &BondGlobals) -> Turning {
    match g0.kind {
        GeometryKind::ELLIPSE => ellipse_turning_point(g0, g1, t0, t1, globals),
        GeometryKind::OFFSET_ELLIPSE => {
            let mut r = ellipse_turning_point(&g0.offset_base(), g1, t0, t1, globals);
            r.vars[0] = None;
            r
        }
        kind if is_limited_curve(kind) => parametric_turning_point(g0, g1, t0, t1, globals),
        kind => not_ported(
            &format!("DCM2_gm_turning_point of the curve type {}", kind.0),
            0x5c_f0e0,
            "G.7",
        ),
    }
}

/// `DCM2_gm_turning_point(g0, h0, g1, h1, h0, h1, nr)` (0x5cf0e0) of two curves with the help parameters t0 and t1,
/// for the callers outside this module: the success of the solve and the parameters that go into h0 and h1
/// (`new_parameter`, slot 8). The `nr_info` of the solve is not given. O(k) in the iterations of the 2-D solve.
///
/// # Panics
///
/// For a curve of another type (task G.7), and for the panics of the solves.
pub(crate) fn turning_point_of_curves(
    g0: &BondGeometry,
    g1: &BondGeometry,
    t0: f64,
    t1: f64,
    globals: &BondGlobals,
) -> (bool, [f64; 2]) {
    let r = curve_turning_point(g0, g1, t0, t1, globals);
    (r.ok, r.out)
}

/// `DCM2_ellipse_turning_point(e, he, g, hg, he, hg, nr)` (0x446fb0) of an ellipse with no extension and a curve g:
/// the case 3 (`ellipse_ellipse_tp`, 0x446720, with a null `nr_info`) for an ellipse g, else `DCM2_gm_turning_point`
/// with g first. O(k) in the iterations of the 2-D solve.
fn ellipse_turning_point(e: &BondGeometry, g: &BondGeometry, t0: f64, t1: f64, globals: &BondGlobals) -> Turning {
    if g.kind == GeometryKind::ELLIPSE {
        let (ok, o0, o1) = super::ellipse_near::ellipse_ellipse_tp(e, g, t0, t1, globals);
        return Turning {
            ok,
            out: [o0, o1],
            info: None,
            vars: [None; 2],
        };
    }
    curve_turning_point(g, e, t1, t0, globals).swapped()
}

/// `DCM2_parametric_turning_point(c, hc, g, hg, hc, hg, nr)` (0x781de0) of a spline, a conic, or a parametric curve c
/// and a curve g. O(k) in the iterations of the 2-D solve.
///
/// - An ellipse g (the case 3, with no extension): the 2-D solve of [`PaEllTpData`] from (t0, t1)
///   (`DCM2_newtraph_2D::run_solver` with the manager and g2 globals of c). A failure gives (t0, t1).
/// - The types 4 to 6 and 18 to 21, also an offset of an ellipse (the case 0x13): [`parametric_turning_point_of_curves`]
///   with the offset as the second curve. The 2-D solve reads the offset with its own evaluator and its limits of
///   slot 66 (the period of the base ellipse, with no limit flag).
///
/// The `nr_info` of the caller gets the `nr_info` of the solve.
fn parametric_turning_point(c: &BondGeometry, g: &BondGeometry, t0: f64, t1: f64, globals: &BondGlobals) -> Turning {
    match g.kind {
        GeometryKind::ELLIPSE => {
            let mut si = PaEllTpData::new(*c, *g, globals);
            let mut solver = Newton2d::default();
            let (ok, out) = match solver.run_solver(&mut si, [t0, t1], globals.angular, globals.epsilon) {
                Some(x) => (true, x),
                None => (false, [t0, t1]),
            };
            Turning {
                ok,
                out,
                info: Some(Nr2Info {
                    status: solver.status,
                    result: solver.result,
                }),
                vars: [Some(0), None],
            }
        }
        kind if kind == GeometryKind::OFFSET_ELLIPSE || is_limited_curve(kind) => {
            parametric_turning_point_of_curves(c, g, t0, t1, globals)
        }
        kind => not_ported(
            &format!("DCM2_parametric_turning_point of a curve and the type {}", kind.0),
            0x78_1de0,
            "G.7",
        ),
    }
}

/// `DCM2_parametric_turning_point(c1, c2, t1, t2, &o1, &o2, nr)` (0x781600): the 2-D solve of [`PaPaTpData`] from (t1,
/// t2) (`DCM2_newtraph_2D::run_solver` with the manager and g2 globals of c1). O(k) in the iterations of the solve, a
/// maximum of 40 for the 2-D solve and 40 for the 1-D solve.
///
/// A success gives the result of the solve. The result of the function is the result of the 2-D solve, also after the
/// 1-D solve of a failure. A failure:
///
/// 1. With c1 at a limit (`hit_minimum` or `hit_maximum` of the `nr_info` of the solve for c1): o1 is that limit
///    (slot 66, lo for the minimum, else hi), and o2 is [`limit_projection`] of the point of c1 at o1 onto c2 from
///    t2. The `nr_info` of the caller gets the result of the 1-D solve (+56), and a 1-D solve that stops at a limit
///    of c2 (the statuses 7 and 8) gives the combined status: 9 or 10 for v alone, 14, 12, 13, or 11 with c1 at its
///    minimum or maximum (the statuses 7 and 8 of the 2-D solve).
/// 2. Else with c2 at a limit: o2 is that limit of c2, and o1 is the 1-D solve of the point of c2 at o2 onto c1 from
///    t1. The original copies the `nr_info` of the 2-D solve (not that of the 1-D solve, 0x7818ef) for the test of a
///    failed 1-D solve and for the combined status. Thus a failed 1-D solve gives the limit of c1 only for the 2-D
///    statuses 7 and 8 of a c1 with no limits, and the `nr_info` of the caller does not change.
/// 3. Else (t1, t2).
///
/// The `nr_info` of the caller gets the `nr_info` of the 2-D solve, with the changes of the steps 1 and 2.
///
/// # Panics
///
/// For the panics of the solves, of the limits, and of the evaluator.
fn parametric_turning_point_of_curves(
    c1: &BondGeometry,
    c2: &BondGeometry,
    t1: f64,
    t2: f64,
    globals: &BondGlobals,
) -> Turning {
    let mut si = PaPaTpData {
        first: *c1,
        second: *c2,
        globals: *globals,
    };
    let mut solver = Newton2d::default();
    let result = solver.run_solver(&mut si, [t1, t2], globals.angular, globals.epsilon);
    let mut info = Nr2Info {
        status: solver.status,
        result: solver.result,
    };
    let vars = [Some(0), Some(1)];
    if let Some(out) = result {
        return Turning {
            ok: true,
            out,
            info: Some(info),
            vars,
        };
    }
    let at_minimum = |i: usize, c: &BondGeometry| hit_limit(info, i, false, c, globals);
    let at_maximum = |i: usize, c: &BondGeometry| hit_limit(info, i, true, c, globals);
    let out = if at_minimum(0, c1) || at_maximum(0, c1) {
        let o1 = limit_of(c1, at_minimum(0, c1), globals);
        let (o2, side) = limit_projection(c1, o1, c2, t2, None, globals);
        info.result[1] = side.result;
        info.status = match (side.status, info.status) {
            (8, 7) => 13,
            (8, 8) => 11,
            (8, _) => 10,
            (7, 7) => 14,
            (7, 8) => 12,
            (7, _) => 9,
            (_, status) => status,
        };
        [o1, o2]
    } else if at_minimum(1, c2) || at_maximum(1, c2) {
        let o2 = limit_of(c2, at_minimum(1, c2), globals);
        let (o1, _) = limit_projection(c2, o2, c1, t1, Some(info.status), globals);
        [o1, o2]
    } else {
        [t1, t2]
    };
    Turning {
        ok: false,
        out,
        info: Some(info),
        vars,
    }
}

/// The limit of slot 66 of the curve `c`: lo if `minimum`, else hi. O(1).
///
/// # Panics
///
/// For the panics of [`curve_limits`].
fn limit_of(c: &BondGeometry, minimum: bool, globals: &BondGlobals) -> f64 {
    let limits = curve_limits(c, globals).0;
    if minimum { limits.lo } else { limits.hi }
}

/// The 1-D solve of the tail of `DCM2_parametric_turning_point` (0x781600): the parameter of the curve `c` nearest to
/// the point of the curve `at` at the parameter `limit` (slot 61 with only P, `true`, and the side `DCM_PN_DEFAULT`),
/// from the start parameter `t`. The result is the parameter and the `nr_info` of the 1-D solve. O(k) in the
/// iterations of the solve, a maximum of 40.
///
/// The solve is `DCM2_newtraph_1D::run_solver` of a [`ParaPointData`] (vtable 0xd97900) with the option 10120 and the
/// solving mode 0. The root of the data (+40) is the root of the `nr_info` of the 2-D solve, which only the slots of
/// a discontinuity read. A success gives the result of the solve. A failure reads the status of the 1-D solve, or
/// `copied_status` if it is not `None` (the status of the 2-D solve that the second branch of the original copies):
/// 7 gives lo of `c` (the second output of slot 66), 8 gives hi, and another status gives `t`.
///
/// # Panics
///
/// For the panics of the solve, of the limits, and of the evaluator.
fn limit_projection(
    at: &BondGeometry,
    limit: f64,
    c: &BondGeometry,
    t: f64,
    copied_status: Option<i32>,
    globals: &BondGlobals,
) -> (f64, NrSolveInfo) {
    let point = parametric_point_only(at, &globals.view, limit, PN_DEFAULT);
    let mut data = ParaPointData {
        curve: *c,
        point,
        globals: *globals,
    };
    let mut solver = Newton1d::default();
    let (ok, value) = solver.run_solver(
        &mut data,
        t,
        globals.minimize_help_parameter_change,
        0,
        globals.angular,
        globals.epsilon,
    );
    let info = NrSolveInfo {
        status: solver.status,
        result: solver.result,
    };
    // A successful solve always writes its output.
    let o = if ok {
        value.unwrap_or(t)
    } else {
        match copied_status.unwrap_or(info.status) {
            7 => curve_limits(c, globals).0.lo,
            8 => curve_limits(c, globals).0.hi,
            _ => t,
        }
    };
    (o, info)
}

/// `DCM2_dm_relax_parameters(&t0, &t1, g0, g1, data, nr)` (0x393080) of two curves with no extension: the parameters
/// t0 of g0 (the curve of end 0) and t1 of g1 (the curve of end 1). The result is the success, t0, and t1. O(k) in the
/// iterations of the 2-D solve.
///
/// 1. The two ends write the stack help parameters h0 and h1 (`DCM2_dim_end::dm_help_point`, 0x38c340), and t0 and
///    t1 are their parameters (`parameter(true)`).
/// 2. With a help object at the two ends: `DCM2_gm_turning_point` (0x5cf0e0) writes h0 and h1 with `new_parameter` (slot 8). A
///    success gives the parameters of h0 and h1.
/// 3. A failure gives t0 and t1. After a 2-D solve of a curve (the solver kind +4 of the `nr_info` is 2), in a state
///    that `relax_keeps_help_parameter` does not accept, a curve at the maximum (else at the minimum) of its limits
///    (`hit_maximum` and `hit_minimum` of the `nr_info`) gets that limit (slot 66). The turning point of two ellipses
///    has a null `nr_info`, thus the kind stays 0 (0x393313).
/// 4. Slot 227 (`snapped_parameter`) of each curve.
///
/// An end with no help object gets the projection of the point of the help point of the other end (the private
/// function `project_help`), and t of that end is the parameter of the projection. With no help object at the two
/// ends, the private function `relax_without_help` gives the result. The `nr_info` of the caller gets the discontinuity of the solve: the curves of the port have no
/// discontinuity, thus the port does not keep it.
///
/// Measured with `gdb` in the matrix sessions of the seeds 40, 557, 1714, 1803, 2052, 2809, 3732, 4036, 4321, and 4449
/// (the calls of 0x393080): an ellipse or an offset of an ellipse with no help object and a curve of the types 4, 5,
/// 6, 18, or 21 with one, and two ellipses (in 4036 an offset of an ellipse and an ellipse) with no help object.
///
/// # Panics
///
/// For a curve of another type, for the paths of `relax_without_help` that have no port, and for the panics of the
/// projections and of the turning point.
#[must_use]
pub fn dm_relax_parameters(
    data: &DimensionData,
    g0: &BondGeometry,
    g1: &BondGeometry,
    globals: &BondGlobals,
) -> (bool, f64, f64) {
    let state = globals.view.state;
    let unmapped = |i: usize| data.parameters[i].is_some_and(|e| e.help.unmapped);
    let mut h0 = HelpParameter::new(unmapped(0));
    let mut h1 = HelpParameter::new(unmapped(1));
    let has0 = end_help(data, true, g0, &mut h0, globals);
    let has1 = end_help(data, false, g1, &mut h1, globals);
    let (mut t0, mut t1) = (h0.parameter(state, true), h1.parameter(state, true));
    if !(has0 || has1) {
        return relax_without_help(g0, g1, [h0, h1], [t0, t1], globals);
    }
    let point = crate::measure::help_point::parameter_point;
    if !has0 {
        t0 = project_help(&mut h0, g0, point(g1, &h1, globals), globals);
    } else if !has1 {
        t1 = project_help(&mut h1, g1, point(g0, &h0, globals), globals);
    }
    let r = curve_turning_point(g0, g1, h0.parameter(state, true), h1.parameter(state, true), globals);
    h0.new_parameter(r.out[0], help_limits(g0), globals.epsilon);
    h1.new_parameter(r.out[1], help_limits(g1), globals.epsilon);
    let (mut o0, mut o1) = if r.ok {
        (h0.parameter(state, true), h1.parameter(state, true))
    } else {
        (t0, t1)
    };
    if !r.ok
        && let Some(info) = r.info
        && !relax_keeps_help_parameter(state.0)
    {
        let limit = |g: &BondGeometry, var: Option<usize>, t: f64| {
            let Some(i) = var else { return t };
            if hit_limit(info, i, true, g, globals) {
                g.spline_limits().hi
            } else if hit_limit(info, i, false, g, globals) {
                g.spline_limits().lo
            } else {
                t
            }
        };
        o0 = limit(g0, r.vars[0], o0);
        o1 = limit(g1, r.vars[1], o1);
    }
    (r.ok, snapped(g0, o0, globals), snapped(g1, o1, globals))
}

/// The end with no help object of `DCM2_dm_relax_parameters` (0x393080) when the other end has one: the help
/// parameter `h` of the curve `g` gets the projection of the point `p` of the other help point, and the result is its
/// parameter (`parameter(true)`), the value t of the end for a failed turning point. O(k) in the iterations of the
/// projection.
///
/// - An offset of an ellipse (the type 19): q = `DCM2_gm_projected_point(p, B)` onto its base ellipse B (slot 114),
///   `h.new_vector(q)`, and t = `h.parameter(true)`. Then `h.new_vector` of the point of the offset at t (slot 61 with
///   only P, `true`, and the side 2). The turning point starts from this help parameter, and t stays the value of
///   a failure.
/// - Another curve: `h.new_vector(DCM2_gm_projected_point(p, g))`, and t. `new_vector` (0x61a140) changes only the
///   help parameter of an ellipse or of an offset of an ellipse.
///
/// # Panics
///
/// For the panics of the projections.
fn project_help(h: &mut HelpParameter, g: &BondGeometry, p: Vec2, globals: &BondGlobals) -> f64 {
    use crate::measure::dimension_points::gm_projected_point;
    let state = globals.view.state;
    let new_vector = |h: &mut HelpParameter, v: Vec2| {
        if let Some(t) = super::ellipse::help_parameter_of_vector(g, v, globals) {
            h.base = t;
        }
    };
    if g.kind == GeometryKind::OFFSET_ELLIPSE {
        let (q, _) = gm_projected_point(p, &g.offset_base(), globals);
        new_vector(h, q);
        let t = h.parameter(state, true);
        let on_offset = super::ellipse::help_parameter_point(g, h, &globals.view);
        new_vector(h, on_offset);
        return t;
    }
    let (q, _) = gm_projected_point(p, g, globals);
    new_vector(h, q);
    h.parameter(state, true)
}

/// `DCM2_dm_relax_parameters` (0x393080) with no help object at the two ends. The result is the success, t0, and t1.
/// O(k) in the iterations of the solve.
///
/// - The same geometry at the two ends (slot 114 of each end gives the same geometry): t0 = t1 = lo of the limits of
///   g0 (slot 66), and the result 1 with no snapped parameter.
/// - Two ellipses: `DCM2_ellipse_near_point(g0, g1, h0, h1, null)` (the case 3, [`ellipses_near_point`]). A success
///   gives the parameters of h0 and h1, else the values of the two ends before (`values`). Then slot 227 of each
///   ellipse, which gives its argument.
///
/// [`ellipses_near_point`]: super::ellipse_near::ellipses_near_point
///
/// # Panics
///
/// For the other types (the near points of a base curve, slot 114, and an offset of an ellipse, whose base is not a
/// geometry of the system in the port): task G.7.
fn relax_without_help(
    g0: &BondGeometry,
    g1: &BondGeometry,
    [mut h0, mut h1]: [HelpParameter; 2],
    values: [f64; 2],
    globals: &BondGlobals,
) -> (bool, f64, f64) {
    if g0.identity.is_some() && g0.identity == g1.identity {
        let lo = curve_limits(g0, globals).0.lo;
        return (true, lo, lo);
    }
    if !(g0.kind == GeometryKind::ELLIPSE && g1.kind == GeometryKind::ELLIPSE) {
        not_ported(
            &format!(
                "DCM2_dm_relax_parameters of the curve types {} and {} with no help object at the two ends (the near \
                 points of the base curves)",
                g0.kind.0, g1.kind.0
            ),
            0x39_3080,
            "G.7",
        );
    }
    let state = globals.view.state;
    let ok = super::ellipse_near::ellipses_near_point(g0, g1, &mut h0, &mut h1, globals) != 0;
    let (t0, t1) = if ok {
        (h0.parameter(state, true), h1.parameter(state, true))
    } else {
        (values[0], values[1])
    };
    (ok, snapped(g0, t0, globals), snapped(g1, t1, globals))
}

/// The root of a distance between two parametric curves: `DCM2_r_pa_pa(b)` (0x7914b0). The result is 0. O(k) in
/// the iterations of the solve of the two parameters.
///
/// The bond with the order byte (+40) clear is swapped first (`DCM2_bond_data::swapped`), thus the curve that moves
/// (C0) is at end 0 and its partner (C1) at end 1. The root and the alignment of the swapped bond go to the dimension
/// data, which the two bonds share. Then:
///
/// 1. s0 = `pn_discon_side` and s1 = `pn_discon_side_f`. If one of them is 2, `DCM2_dm_relax_parameters` (with a new
///    `nr_info` of the dimension data) gives t0 and t1. The discontinuities of the `nr_info` are null for the curves
///    of the port. Each side that is not 2 gives the current parameter of its end (`current_parameter` or
///    `current_parameter_f`).
/// 2. P0 and P0′ of C0 at t0 with s0, and P1 and P1′ of C1 at t1 with s1 (slot 61 with `true`).
/// 3. v = (P0 − P1)·(P0′.y, −P0′.x) (`D3U_vec2::operator%`), and the root is 2 if v < 0.0 (`comisd`, thus a NaN gives
///    1), else 1.
/// 4. With a specified alignment: each end with a help object (`dm_help_point` and `dm_help_point_f`) gives P′ again
///    at `parameter(true)` of its help parameter. Then `set_alignment_on_dim_data(P0′·P1′ > −A, false)`, with A the
///    angular resolution (manager +96).
///
/// # Panics
///
/// For a bond with no dimension data, and for the panics of `DCM2_dm_relax_parameters` (an end with no help object,
/// and a curve type that the port does not have), of the current parameters, and of the evaluator.
pub fn r_pa_pa(b: &mut BondData) -> i32 {
    if b.order {
        r_pa_pa_ordered(b);
    } else {
        let mut s = b.swapped();
        r_pa_pa_ordered(&mut s);
        b.dimension = s.dimension;
    }
    0
}

/// [`r_pa_pa`] of a bond with the order byte set: the curve that moves is at end 0.
fn r_pa_pa_ordered(b: &mut BondData) {
    let globals = b.globals;
    let ctx = globals.view;
    let c0 = *b.moving();
    let c1 = *b.fixed();
    let data = b
        .dimension
        .expect("DCM2_r_pa_pa (0x7914b0) of a bond with no dimension data reads a null dimension end (+24)");
    let s0 = pn_discon_side(b);
    let s1 = pn_discon_side_f(b);
    let (mut t0, mut t1) = (0.0, 0.0);
    if s0 == PN_DEFAULT || s1 == PN_DEFAULT {
        let (_, r0, r1) = dm_relax_parameters(&data, &c0, &c1, &globals);
        (t0, t1) = (r0, r1);
    }
    if s0 != PN_DEFAULT {
        t0 = current_parameter_f(&data, true, &ctx);
    }
    if s1 != PN_DEFAULT {
        t1 = current_parameter_f(&data, false, &ctx);
    }
    let (p0, mut d0) = parametric_point(&c0, &ctx, t0, s0);
    let (p1, mut d1) = parametric_point(&c1, &ctx, t1, s1);
    let normal = Vec2::new(d0.y, -d0.x);
    let v = (p0 - p1).dot(normal);
    b.set_root(i32::from(v < 0.0) + 1);
    if !b.alignment_specified() {
        return;
    }
    // The two stack help points get the byte "unmapped" clear (0x7916a7 and 0x7916b8).
    let state = ctx.state;
    let mut h0 = HelpParameter::new(false);
    if end_help(&data, true, &c0, &mut h0, &globals) {
        d0 = parametric_point(&c0, &ctx, h0.parameter(state, true), s0).1;
    }
    let mut h1 = HelpParameter::new(false);
    if end_help(&data, false, &c1, &mut h1, &globals) {
        d1 = parametric_point(&c1, &ctx, h1.parameter(state, true), s1).1;
    }
    b.set_alignment_on_dim_data(d0.dot(d1) > -globals.angular, false);
}

/// `DCM2_dim_end::dm_get_parameters(&t, &t_other, g, g_other, nr)` (0x394180) of the end `first` of the dimension
/// data on the curve `g`, with the curve `other` at the other end. The result is t of `g` and t of `other`. O(k) in
/// the iterations of the 2-D solve.
///
/// 1. The two ends write their stack help points (`DCM2_dim_end::dm_help_point`, 0x38c340): the end `first`, then the
///    other end. An end with a locked help parameter (+28 or +32 of the help object is 1) sets +28 of its help point.
/// 2. With no locked end: `DCM2_dm_relax_parameters` ([`dm_relax_parameters`]) with the curve of end 0 first, that is
///    `(t, t_other, g, other)` if `first` is set, else `(t_other, t, other, g)`.
/// 3. Two locked ends: t = slot 227 (`snapped_parameter`) of `g` at `parameter(true)` of its help point, and the same
///    for `other` (the two loads of 0x394465 and 0x394487).
///
/// The `nr_info` of the caller only receives the discontinuity of the solve, which the curves of the port do not have.
///
/// # Panics
///
/// For one locked end: the projection of the help point of the locked end onto the other curve and
/// `DCM2_gm_turning_point` of that curve and a point (0x3942d6 thru 0x394400) stop by name. Also for the panics of
/// the help points and of [`dm_relax_parameters`].
#[must_use]
pub fn dm_get_parameters(
    data: &DimensionData,
    first: bool,
    g: &BondGeometry,
    other: &BondGeometry,
    globals: &BondGlobals,
) -> (f64, f64) {
    let locked = |f: bool| data.parameters[end_index(f)].is_some_and(|e| e.help.locked());
    let (locked_g, locked_other) = (locked(first), locked(!first));
    if !locked_g && !locked_other {
        return if first {
            let (_, t, t_other) = dm_relax_parameters(data, g, other, globals);
            (t, t_other)
        } else {
            let (_, t_other, t) = dm_relax_parameters(data, other, g, globals);
            (t, t_other)
        };
    }
    let unmapped = |f: bool| data.parameters[end_index(f)].is_some_and(|e| e.help.unmapped);
    let mut h = HelpParameter::new(unmapped(first));
    let mut h_other = HelpParameter::new(unmapped(!first));
    end_help(data, first, g, &mut h, globals);
    end_help(data, !first, other, &mut h_other, globals);
    if !(locked_g && locked_other) {
        not_ported(
            "DCM2_dim_end::dm_get_parameters with one locked end (the projection of its help point and \
             DCM2_gm_turning_point of the other curve and a point)",
            0x39_4180,
            "G.7",
        );
    }
    let state = globals.view.state;
    (
        snapped(g, h.parameter(state, true), globals),
        snapped(other, h_other.parameter(state, true), globals),
    )
}

/// The construction of a parametric curve that moves with a parametric partner: `DCM2_t_pa_pa(b, T, translate_only)`
/// (0x78cc60). The curve turns until its normal at its parameter is parallel to the normal of the partner, then moves
/// along that normal to the distance of the bond. The result is [`TStatus::Exact`] (the code 2), or
/// [`TStatus::Failed`] (0) for a rotation with `translate_only`. O(k) in the iterations of the solve of the two
/// parameters.
///
/// 1. s0 = `pn_discon_side` and s1 = `pn_discon_side_f`. If none of them is 2, t0 and t1 are the current parameters of
///    the two ends (`current_parameter` and `current_parameter_f`). Else [`dm_get_parameters`] of the end of the curve
///    that moves (+24) with a new `nr_info` of the dimension data, and then each side that is not 2 gives the current
///    parameter of its end. The discontinuities of the `nr_info` are null for the curves of the port, thus the
///    discontinuity checkers do not occur.
/// 2. P0 and P0′ of the curve at t0 with s0, and P1 and P1′ of the partner at t1 with s1 (slot 61 with `true`).
///    n0 = !`D3U_normalise`(P0′) and n1 = !`D3U_normalise`(P1′), with `D3U_vec2::operator!` = (y, −x).
/// 3. With a specified alignment: u = n1 if the alignment byte (+240) is set (the aligned case), else u = −n1. With no
///    specified alignment: the aligned case u = n1 if −A ≤ n1·n0 (`comisd` with `jbe`, thus a NaN is aligned), else
///    u = −n1.
/// 4. R = `set_rotation(P0, s, c, L)` (0xb17e30) with s = u × n0 and c = u·n0 (the cross product at 0x78d233 gives
///    xmm0). With `translate_only`, a rotation that is not the identity to E and Lg (`am_i_identity`) gives 0 with no
///    change of T.
/// 5. n0 turns with R: (y·s + x·c, y·c + x·(−s)) (0x78cf27 thru 0x78cf76). Then `DCM2_transform_2d::apply(T, A, E,
///    false)` of R (R after T). The transform of the copy of the curve (`DCM2_gm_transform` of a
///    `DCM2_copy_geometry`) has no effect that a caller reads.
/// 6. k = −1 if the root ([`BondData::kept_root`]) is 2, else 1. With the order byte (+40) clear and the aligned
///    case, k = −k. `then_translate((P1 − P0) + (v·k)·n0)`, with v the value (+64).
/// 7. `DCM2_dm_set_help_parameter` of the curve with t0, then of the partner with t1, with no `nr_info`.
///
/// # Panics
///
/// For a side 2 and a bond with no dimension data (the original reads a null dimension end), for the short rotation
/// of [`Transform2d::set_rotation_about`], and for the panics of [`dm_get_parameters`], of the current parameters, and
/// of the evaluators.
pub fn t_pa_pa(b: &mut BondData, t: &mut Transform2d, translate_only: bool) -> TStatus {
    let globals = b.globals;
    let ctx = globals.view;
    let c0 = *b.moving();
    let c1 = *b.fixed();
    let s0 = pn_discon_side(b);
    let s1 = pn_discon_side_f(b);
    let data = b.dimension;
    let current = |first: bool| {
        let data = data.expect("current_parameter (0x2be2d0) of a side that is not 2 has dimension data");
        current_parameter_f(&data, first, &ctx)
    };
    let (mut t0, mut t1) = (0.0, 0.0);
    if s0 == PN_DEFAULT || s1 == PN_DEFAULT {
        let data =
            data.expect("DCM2_t_pa_pa (0x78cc60) of a bond with no dimension data reads a null dimension end (+24)");
        (t0, t1) = dm_get_parameters(&data, b.order, &c0, &c1, &globals);
    }
    if s0 != PN_DEFAULT {
        t0 = current(b.order);
    }
    if s1 != PN_DEFAULT {
        t1 = current(!b.order);
    }
    let perpendicular = |v: Vec2| Vec2::new(v.y, -v.x);
    let (p0, d0) = parametric_point(&c0, &ctx, t0, s0);
    let n0 = perpendicular(d0.normalised());
    let (p1, d1) = parametric_point(&c1, &ctx, t1, s1);
    let n1 = perpendicular(d1.normalised());
    let aligned = if b.alignment_specified() {
        b.alignment
    } else {
        crate::branch::jbe(-globals.angular, n1.dot(n0))
    };
    let u = if aligned { n1 } else { -n1 };
    let mut r = Transform2d::IDENTITY;
    r.set_rotation_about(p0, u.cross(n0), u.dot(n0), globals.linear);
    if translate_only && !r.am_i_identity(globals.epsilon, globals.accuracy) {
        return TStatus::Failed;
    }
    let normal = Vec2::new((n0.y * r.s) + (n0.x * r.c), (n0.y * r.c) + (n0.x * (-r.s)));
    r.compose_onto(t, globals.angular, globals.epsilon, false);
    let (mut k, other) = if b.kept_root() == 2 { (-1.0, 1.0) } else { (1.0, -1.0) };
    if !b.order && aligned {
        k = other;
    }
    t.then_translate((p1 - p0) + normal * (b.value * k));
    if let Some(d) = b.dimension.as_mut() {
        dm_set_help_parameter(d, b.order, c0.kind, t0, ctx.state);
        dm_set_help_parameter(d, !b.order, c1.kind, t1, ctx.state);
    }
    TStatus::Exact
}
