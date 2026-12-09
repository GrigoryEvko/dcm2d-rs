//! `DCM2_gm_generate_dimensions(G1, G2, h1, h2, n, alternative)` (0x5aca50): the pairs of help points of the
//! dimensions between two geometries.
//!
//! The deduce (`DCM2_deduce::deduce_constraint`, 0x34cdd0), the auto-constrain (`create_candidate_coin_or_tan`,
//! 0x29f270, and `create_candidate_normal`, 0x29b1e0), and the auto-dimension (`create_candidate_distances`, 0x2a4450
//! and the two other forms) call it. Each pair has one help point on each geometry. The callers keep the pairs whose
//! two points are near: a coincidence or a tangency at that pair.
//!
//! The types: 12 counts as 2 (a circle). If the type of G2 is less than the type of G1, the two geometries and their
//! arrays change places, thus the switch reads the smaller type first. The second type keeps its own number in the
//! switch, where 2 and 12 have the same case. An ellipse with an extension (slot 108 or 109) counts as 4, but the
//! ellipse of the port has no extension.
//!
//! The help point of a point, a line, or a circle is a help vector, and the help point of an ellipse is a help
//! parameter (`DCM2_new_help_point`, 0x61c610): refer to [`GeneratedHelp`].

use core::f64::consts::PI;

use d3u::geom::Vec2;
use dcm_curves::poly_34::solve_quartic;

use super::dimension_points::{HelpVector, gm_near_point_with_globals, gm_projected_point};
use crate::construct::bond::BondGlobals;
use crate::construct::ellipse::{ellipse_circle_turning_point, ellipse_point_turning_point, help_parameter_point};
use crate::construct::geometry::{BondGeometry, ViewContext};
use crate::model::help_parameter::{HelpParameter, ParametricLimits};
use crate::model::kinds::GeometryKind;

mod parametric;

/// The start roots of the point and the ellipse when the quartic is not solved (`xmmword_B989C0`): 0 and 10¹⁶, thus
/// the parameters 0 and almost π.
const POINT_ELLIPSE_ROOTS: [f64; 2] = [0.0, 1.0e16];

/// The start roots of `generate_c_e` (0x5ac410) when the quartic is not solved (`unk_B989A0` and `xmmword_B989B0`).
const CIRCLE_ELLIPSE_ROOTS: [f64; 4] = [0.0, 1.0, 1.0e16, -1.0];

/// Stop the process for a pair of `DCM2_gm_generate_dimensions` that the port does not have.
///
/// # Panics
///
/// Always.
fn not_ported(what: &str) -> ! {
    panic!("{what} of DCM2_gm_generate_dimensions (0x5aca50) comes with task C.1fe")
}

/// A help point of a pair of `DCM2_gm_generate_dimensions`: the object of `DCM2_new_help_point(G, false)` (0x61c610).
/// A point, a line, and a circle get a help vector (the mask 0x2031007). An ellipse gets a help parameter (the mask
/// 0x3C0078) with the period of the ellipse.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum GeneratedHelp {
    /// The help vector of a point, a line, or a circle
    Vector(HelpVector),
    /// The help parameter of an ellipse
    Parameter(HelpParameter),
}

impl GeneratedHelp {
    /// Slot 3 of the help point (`vector(true)`) on its geometry `g`: the vector of a help vector, or the point of
    /// the ellipse at the parameter of a help parameter ([`help_parameter_point`]). O(1).
    ///
    /// # Panics
    ///
    /// For the panics of [`help_parameter_point`].
    #[must_use]
    pub fn vector(&self, g: &BondGeometry, ctx: &ViewContext) -> Vec2 {
        match self {
            Self::Vector(h) => h.vector(ctx.state, true),
            Self::Parameter(h) if matches!(g.kind, GeometryKind::ELLIPSE | GeometryKind::OFFSET_ELLIPSE) => {
                help_parameter_point(g, h, ctx)
            }
            Self::Parameter(h) => crate::construct::spline_root::help_parameter_point(g, h, ctx),
        }
    }

    /// The parameter of a help parameter (slot 4, `parameter(true)`), or `None` for a help vector. O(1).
    #[must_use]
    pub fn parameter(&self, ctx: &ViewContext) -> Option<f64> {
        match self {
            Self::Vector(_) => None,
            Self::Parameter(h) => Some(h.parameter(ctx.state, true)),
        }
    }
}

/// The help point at one end of a `DCM2_help_point_dimension` of a candidate (the auto-constrain and the
/// auto-dimension), at the generation in the present view: the help vector of a circle, or the help parameter of an
/// ellipse.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HelpEnd {
    /// Slot 3 of the help point (`vector(true)`): the vector of a help vector, or the point of the ellipse at the
    /// parameter
    pub point: [f64; 2],
    /// The parameter of a help parameter (slot 4, `parameter(true)`), or `None` for a help vector
    pub parameter: Option<f64>,
    /// The geometry of the end is a type of the mask 0x8100C (a circle, an ellipse, the type 12, or an offset
    /// ellipse), whose help point goes to the frustum calls. The curves of the mask 0x340070 give only the parameter.
    pub point_output: bool,
}

/// The types whose help point goes to the frustum calls in `set_output_vars_1` (0x37f6e0): the types 2, 3, 12, and 19.
const OUTPUT_VECTOR_TYPES: u32 = 0x8_100C;

impl HelpEnd {
    /// The end of a help vector at `v` on a circle. O(1).
    #[must_use]
    pub const fn vector(v: Vec2) -> Self {
        Self {
            point: [v.x, v.y],
            parameter: None,
            point_output: true,
        }
    }

    /// The end of the help point `help` on its geometry `g`. O(1).
    ///
    /// # Panics
    ///
    /// For the panics of [`GeneratedHelp::vector`].
    #[must_use]
    pub fn of(help: &GeneratedHelp, g: &BondGeometry, ctx: &ViewContext) -> Self {
        let v = help.vector(g, ctx);
        Self {
            point: [v.x, v.y],
            parameter: help.parameter(ctx),
            point_output: u32::try_from(g.kind.0).is_ok_and(|t| t < 32 && OUTPUT_VECTOR_TYPES >> t & 1 != 0),
        }
    }

    /// The help points and the values of the frustum calls of a help point dimension (`set_output_vars_1` and
    /// `set_output_vars_2`, 0x37f6e0 and 0x37f7d0): a circle and an ellipse (the mask 0x8100C) give the vector (slot 3
    /// with `true`), and an ellipse also its parameter as the value (its offset base has the type 3). A spline, a
    /// conic, and a parametric curve (the mask 0x340070) give null and the parameter (slot 4 with `true`). An end with
    /// no help point gives null and 0.0. O(1).
    #[must_use]
    pub fn outputs(help: [Option<Self>; 2]) -> ([Option<[f64; 2]>; 2], [f64; 2]) {
        (
            help.map(|h| h.and_then(|h| h.point_output.then_some(h.point))),
            help.map(|h| h.and_then(|h| h.parameter).unwrap_or(0.0)),
        )
    }
}

/// The type of a geometry for the switch of `DCM2_gm_generate_dimensions`: 12 (a circle with a fixed radius) counts
/// as 2. O(1).
const fn switch_type(kind: GeometryKind) -> i32 {
    if kind.0 == 12 { 2 } else { kind.0 }
}

/// `DCM2_gm_generate_dimensions(G1, G2, h1, h2, n, false)` (0x5aca50) for the points, the lines, the circles, and the
/// ellipses. The result has one pair for each dimension: the help point on G1 and the help point on G2. O(1), plus the
/// projections onto an ellipse.
///
/// With A the geometry of the smaller type, B the other geometry, and c the centre of a circle (slot 53):
///
/// - A point and a circle: P is the position of the point (slot 50), and Q its projection on the circle
///   (`DCM2_gm_projected_point`, 0x5c4bb0). The pairs are (P, Q) and (P, 2c − Q).
/// - A line and a circle: `DCM2_gm_near_point(&R, &Q, A, B)` (0x5ccef0) gives R on the circle and Q on the line. The
///   pairs are (Q, R) and (Q, 2c − R).
/// - Two circles (`generate_c_c`, 0x5abf30, with `false`): `DCM2_gm_near_point(&R, &Q, A, B)` gives R on B and Q on A.
///   The four pairs are (Q, R), (2cA − Q, R), (Q, 2cB − R), and (2cA − Q, 2cB − R).
/// - A point and an ellipse, a line and an ellipse, and a circle and an ellipse: refer to the functions
///   `point_ellipse`, `line_ellipse`, and `circle_ellipse` of this module.
/// - A point, a line, or a circle with a parametric curve (the types 4 thru 6 and 18 thru 21): the curve with limits
///   (slot 66) takes `generate_g_pa_non_periodic` with its limits, else `generate_g_pa_periodic` (refer to the module
///   `parametric`). A curve (the types 3 thru 6 and 18 thru 21) with a geometry of a type that is not 16, 17, 25, or
///   26 takes the walk of the two parameter ranges. The paths give a maximum of n pairs.
/// - Each other pair gives no dimension: for example two points, a point and a line, and a pattern (16 and 17) with
///   each type.
///
/// `2c` is `operator*(2.0, c)`. The help points are `DCM2_new_help_point(G, false)` (0x61c610): slot 7
/// (`new_vector`) writes a help vector, and slot 8 (`new_parameter`) a help parameter.
///
/// # Panics
///
/// For the parts of the parametric paths that the port does not have (task C.1fe), and for the panics of the near
/// point, the projections, and the normals. With `alternative` (the argument `true` of `create_candidate_normal`), two
/// circles and a circle with an ellipse take the walk of two temporary ellipses (`circles_normal` and
/// `circle_ellipse_normal` of this module).
#[must_use]
pub fn gm_generate_dimensions(
    g1: &BondGeometry<'_>,
    g2: &BondGeometry<'_>,
    n: usize,
    alternative: bool,
    globals: &BondGlobals,
) -> Vec<(GeneratedHelp, GeneratedHelp)> {
    let (t1, t2) = (switch_type(g1.kind), switch_type(g2.kind));
    let swapped = t2 < t1;
    let (ta, tb) = if swapped { (t2, t1) } else { (t1, t2) };
    let (a, b) = if swapped { (g2, g1) } else { (g1, g2) };
    let curve = |t: i32| matches!(t, 3..=6 | 18..=21);
    if matches!(ta, 0..=2) && matches!(tb, 4..=6 | 18..=21) {
        let c = parametric::Curve { g: b, globals };
        let limits = c.limits();
        let pairs = if limits.limited {
            parametric::generate_g_pa_non_periodic(a, &c, n, limits.lo, limits.hi, alternative)
        } else {
            parametric::generate_g_pa_periodic(a, &c, n, alternative)
        };
        let pairs = pairs
            .into_iter()
            .map(|(hv, hp)| (GeneratedHelp::Vector(hv), GeneratedHelp::Parameter(hp)))
            .collect();
        return order(pairs, swapped);
    }
    if curve(ta) {
        if matches!(tb, 16 | 17 | 25 | 26) {
            return Vec::new();
        }
        let (ca, cb) = (parametric::Curve { g: a, globals }, parametric::Curve { g: b, globals });
        let pairs = parametric::generate_pa_pa(&ca, &cb, n, alternative)
            .into_iter()
            .map(|(h1, h2)| (GeneratedHelp::Parameter(h1), GeneratedHelp::Parameter(h2)))
            .collect();
        return order(pairs, swapped);
    }
    let view = &globals.view;
    let twice = |c: Vec2| Vec2::new(2.0 * c.x, 2.0 * c.y);
    let pairs: Vec<(Vec2, Vec2)> = match (switch_type(a.kind), b.kind.0) {
        (0, 2 | 12) => {
            let p = a.value(view);
            let (q, _) = gm_projected_point(p, b, globals);
            let other = twice(b.value(view)) - q;
            vec![(p, q), (p, other)]
        }
        (1, 2 | 12) if alternative => line_circle_normal(a, b, view),
        (1, 2 | 12) => {
            let (r, q, _) = gm_near_point_with_globals(a, b, globals.linear, globals);
            let other = twice(b.value(view)) - r;
            vec![(q, r), (q, other)]
        }
        (2, 2 | 12) if alternative => return order(circles_normal(a, b, globals), swapped),
        (2, 2 | 12) => {
            let (r, q, _) = gm_near_point_with_globals(a, b, globals.linear, globals);
            let q2 = twice(a.value(view)) - q;
            let r2 = twice(b.value(view)) - r;
            vec![(q, r), (q2, r), (q, r2), (q2, r2)]
        }
        (0, 3) => return order(point_ellipse(a, b, globals), swapped),
        (1, 3) => return order(line_ellipse(a, b, alternative, globals), swapped),
        (2, 3) if alternative => return order(circle_ellipse_normal(a, b, globals), swapped),
        (2, 3) => return order(circle_ellipse(a, b, globals), swapped),
        _ => Vec::new(),
    };
    let pairs = pairs
        .into_iter()
        .map(|(pa, pb)| (vector_help(a.kind, pa), vector_help(b.kind, pb)))
        .collect();
    order(pairs, swapped)
}

/// `generate_p_pa(A, C, h1, h2, u, n)` (0x5aee50) and `generate_c_pa` (0x5af000) of `DCM2_gm_generate_dimensions(G1,
/// G2, h1, h2, u, n)` (0x5af950): the pairs of a point or a circle `a` and a curve with a parameter `curve`, for the
/// candidate distances along the vector u. O(k) in the steps of the walk, a maximum of n pairs.
///
/// With p the position of a point (slot 50 with `true`) or the centre c of a circle (slot 53), a temporary `DCM2_line`
/// through p with the direction (u.y, −u.x) and the globals of `a` takes the walk of a line and the curve: a curve with
/// limits (slot 66) takes `generate_g_pa_non_periodic` with its limits, else `generate_g_pa_periodic`, with no
/// alternative. For a point, the help vector of each pair becomes p. For a circle, the walk gives a maximum of n/2
/// pairs, with r the radius (slot 54) and w = `operator*(r, u)`: the help vectors of the pairs become c + w, and then
/// the same help parameters come again with c − w.
///
/// # Panics
///
/// For a geometry `a` that is not a point or a circle, and for the panics of the walks.
#[must_use]
pub fn vector_curve_pairs(
    a: &BondGeometry<'_>,
    curve: &BondGeometry<'_>,
    u: Vec2,
    n: usize,
    globals: &BondGlobals,
) -> Vec<(Vec2, HelpParameter)> {
    let view = &globals.view;
    let circle = matches!(a.kind, GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE);
    assert!(
        circle || a.kind == GeometryKind::POINT,
        "generate_p_pa and generate_c_pa (0x5aee50, 0x5af000) of the geometry type {}",
        a.kind.0
    );
    let p = a.value(view);
    let w = if circle { u * a.radius(view) } else { Vec2::ZERO };
    let line = BondGeometry::new(
        GeometryKind::LINE,
        crate::model::geometry::GeometryValue::Line {
            point: p,
            direction: Vec2::new(u.y, -u.x),
        },
    );
    let c = parametric::Curve { g: curve, globals };
    let limits = c.limits();
    let k = if circle { n / 2 } else { n };
    let pairs = if limits.limited {
        parametric::generate_g_pa_non_periodic(&line, &c, k, limits.lo, limits.hi, false)
    } else {
        parametric::generate_g_pa_periodic(&line, &c, k, false)
    };
    if !circle {
        return pairs.into_iter().map(|(_, hp)| (p, hp)).collect();
    }
    let plus = pairs.iter().map(|&(_, hp)| (p + w, hp));
    let minus = pairs.iter().map(|&(_, hp)| (p - w, hp));
    plus.chain(minus).collect()
}

/// The pairs in the order of the arguments: the help point on G1 first. O(n).
fn order(pairs: Vec<(GeneratedHelp, GeneratedHelp)>, swapped: bool) -> Vec<(GeneratedHelp, GeneratedHelp)> {
    if !swapped {
        return pairs;
    }
    pairs.into_iter().map(|(ha, hb)| (hb, ha)).collect()
}

/// A new help vector of a geometry of the type `kind` with the vector `v` (slot 7, `new_vector`). O(1).
///
/// # Panics
///
/// For a type with no help vector.
fn vector_help(kind: GeometryKind, v: Vec2) -> GeneratedHelp {
    GeneratedHelp::Vector(new_help_vector(kind, v))
}

/// A new help vector of a geometry of the type `kind` with the vector `v`. O(1).
///
/// # Panics
///
/// For a type with no help vector.
fn new_help_vector(kind: GeometryKind, v: Vec2) -> HelpVector {
    let mut h = HelpVector::new(kind).unwrap_or_else(|| not_ported("a geometry with no help vector"));
    h.new_vector(v);
    h
}

/// A new help parameter of an ellipse with the parameter `t` (slot 8, `new_parameter`: the parameter goes into the
/// period of the ellipse). O(1).
fn new_ellipse_help(t: f64, globals: &BondGlobals) -> HelpParameter {
    let mut h = HelpParameter::new(false);
    h.new_parameter(t, ParametricLimits::ELLIPSE, globals.epsilon);
    h
}

/// The case of a point P and an ellipse E of `DCM2_gm_generate_dimensions` (0x5aca50, the switch case 0 with 3). O(k)
/// in the iterations of the projections.
///
/// With c, u, a, and b the centre, the direction, and the major and the minor radius of E (slots 55 thru 58 with
/// `true`), p the position of P (slot 50), and m = −(u.y, −u.x):
///
/// 1. k1 = a·((−(c − p))·u), k2 = (c − p)·m, and k3 = b·b − a·a.
/// 2. If |k2| > L and b > ε (manager globals +88 and +104 of P, each `comisd` with `ja`): the roots x of
///    x⁴ + ((−2)·(k1 − k3)/(b·k2))·x³ + ((k1 + k3)·(−2)/(b·k2))·x − 1 (`DCM2_solve_quartic` with A and ε). No root
///    gives no pair.
/// 3. Else the roots 0 and 10¹⁶, and with |k3| > L and 1 ≥ |−k1/k3| (`jnb`, thus a NaN does not) also t and −t, with
///    t = `tan(acos(−k1/k3)·0.5)`.
/// 4. Each root x gives the help vector of P at p and the help parameter of E at `atan(x) + atan(x)`. Then
///    `DCM2_gm_turning_point(P, hp, E, he, hp, he)` (0x5cf0e0) goes to the case of a point of
///    `DCM2_ellipse_turning_point` ([`ellipse_point_turning_point`]): the projection of p onto E from that parameter.
///    The turning point is always 1, thus each root gives a pair.
fn point_ellipse(
    point: &BondGeometry,
    ellipse: &BondGeometry,
    globals: &BondGlobals,
) -> Vec<(GeneratedHelp, GeneratedHelp)> {
    let ctx = &globals.view;
    let c = ellipse.ellipse_centre(ctx, true);
    let u = ellipse.ellipse_direction(ctx, true, true);
    let m = -Vec2::new(u.y, -u.x);
    let p = point.value(ctx);
    let major = ellipse.ellipse_major_radius(ctx, true);
    let minor = ellipse.ellipse_minor_radius(ctx, true);
    let k1 = major * (-(c - p)).dot(u);
    let k2 = (c - p).dot(m);
    let k3 = minor * minor - major * major;
    let across = (c - p).dot(m);
    let mut roots = Vec::with_capacity(4);
    if across.abs() > globals.linear && minor > globals.epsilon {
        let scale = minor * k2;
        let cubic = (-2.0 * (k1 - k3)) / scale;
        let linear = ((k1 + k3) * -2.0) / scale;
        let (count, found) = solve_quartic(cubic, 0.0, linear, -1.0, globals.angular, globals.epsilon);
        roots.extend_from_slice(&found[..count]);
    } else {
        roots.extend_from_slice(&POINT_ELLIPSE_ROOTS);
        if k3.abs() > globals.linear {
            let ratio = -k1 / k3;
            if 1.0 >= ratio.abs() {
                let t = d3u::maths::tan(d3u::maths::acos(ratio) * 0.5);
                roots.extend_from_slice(&[t, -t]);
            }
        }
    }
    roots
        .into_iter()
        .map(|x| {
            let hp = new_help_vector(point.kind, p);
            let theta = d3u::maths::atan(x);
            let he = new_ellipse_help(theta + theta, globals);
            let (mut he_out, mut hp_out) = (he, hp);
            ellipse_point_turning_point(ellipse, &he, point, &mut he_out, &mut hp_out, globals);
            (GeneratedHelp::Vector(hp_out), GeneratedHelp::Parameter(he_out))
        })
        .collect()
}

/// The case of a line and a circle of `DCM2_gm_generate_dimensions` (0x5aca50, the switch case 1 with 2 and 12) with
/// the argument `true` (the normal of `create_candidate_normal`). O(1).
///
/// With d the direction of the line (slot 52 with `(true, true)`), c the centre (slot 53), and r the radius (slot 54):
/// the points of the circle c + r·d and c − r·d, and on the line their projections (`DCM2_ln_projected_point`). The
/// pairs are (line, circle).
fn line_circle_normal(line: &BondGeometry, circle: &BondGeometry, view: &ViewContext) -> Vec<(Vec2, Vec2)> {
    let d = line.line_direction(view, true, true);
    let c = circle.value(view);
    let r = circle.radius(view);
    let (near, far) = (c + d * r, c - d * r);
    let project = |p: Vec2| crate::system::compute::ln_projected_point(p, line, view);
    vec![(project(near), near), (project(far), far)]
}

/// The case of a line L and an ellipse E of `DCM2_gm_generate_dimensions` (0x5aca50, the switch case 1 with 3). O(1).
///
/// With (A, B) of `DCM2_ellipse_vectors` and d the direction of L (slot 52 with `(true, true)`): s = (d.y, −d.x), and
/// with `alternative` (the normal) s becomes (s.y, −s.x). Then t = `atan2(B·s, A·s)`. The two pairs are at t and at
/// t + π: the help parameter of E at the parameter, and the help vector of L at the projection of the point of E (slot
/// 3 with `true`) onto L (`DCM2_gm_projected_point`). The function calls no turning point.
fn line_ellipse(
    line: &BondGeometry,
    ellipse: &BondGeometry,
    alternative: bool,
    globals: &BondGlobals,
) -> Vec<(GeneratedHelp, GeneratedHelp)> {
    let ctx = &globals.view;
    let (major, minor) = ellipse.ellipse_vectors(ctx);
    let d = line.line_direction(ctx, true, true);
    let mut s = Vec2::new(d.y, -d.x);
    if alternative {
        s = Vec2::new(s.y, -s.x);
    }
    let mut t = d3u::maths::atan2(minor.dot(s), major.dot(s));
    let mut pairs = Vec::with_capacity(2);
    for _ in 0..2 {
        let he = new_ellipse_help(t, globals);
        let (q, _) = gm_projected_point(help_parameter_point(ellipse, &he, ctx), line, globals);
        pairs.push((vector_help(line.kind, q), GeneratedHelp::Parameter(he)));
        t += PI;
    }
    pairs
}

/// The largest count of pairs of `generate_pa_pa` (0x5aafd0, the `constprop` form of `generate_c_c` and `generate_c_e`
/// with the count 4 and the normal turning point).
const NORMAL_PAIRS: usize = 4;

/// The temporary ellipse of a circle C in `generate_c_c` and `generate_c_e` with `true`: `DCM2_ellipse(null, c, (1,
/// 0), r, r)` (0x43e0a0) with the centre c (slot 53 with `true`), the radius r (slot 54 with `true`) as the two radii,
/// and the globals of C. The ellipse has no g node, thus no transform. O(1).
fn circle_as_ellipse<'g>(circle: &BondGeometry, ctx: &ViewContext) -> BondGeometry<'g> {
    use crate::model::geometry::GeometryValue;
    let r = circle.radius(ctx);
    BondGeometry::new(
        GeometryKind::ELLIPSE,
        GeometryValue::Ellipse {
            centre: circle.value(ctx),
            direction: Vec2::new(1.0, 0.0),
            major_radius: r,
            minor_radius: r,
        },
    )
}

/// `generate_c_c(A, B, ha, hb, true)` (0x5abf30): the pairs of the normal of two circles A and B. O(k₁·k₂) in the
/// steps of the walk, plus the solves.
///
/// Each circle becomes a temporary ellipse ([`circle_as_ellipse`]), and `generate_pa_pa` (0x5aafd0, the walk of two
/// curves with the count 4 and `DCM2_gm_normal_tp`) gives the pairs of help parameters of the two ellipses. Each pair
/// gives the help vector of A at the point of its first help parameter (slot 3 with `true`) and the help vector of B at
/// the point of its second help parameter. The walk of `generate_pa_pa` in 0x5aca50 and the `constprop` form are the
/// same code: refer to `parametric::generate_pa_pa`. The normal of two ellipses is `ellipse_ellipse_ntp`.
///
/// # Panics
///
/// For the panics of the walk and of the solves.
fn circles_normal(a: &BondGeometry, b: &BondGeometry, globals: &BondGlobals) -> Vec<(GeneratedHelp, GeneratedHelp)> {
    let ctx = &globals.view;
    let (ea, eb) = (circle_as_ellipse(a, ctx), circle_as_ellipse(b, ctx));
    let (ca, cb) = (
        parametric::Curve { g: &ea, globals },
        parametric::Curve { g: &eb, globals },
    );
    parametric::generate_pa_pa(&ca, &cb, NORMAL_PAIRS, true)
        .into_iter()
        .map(|(h1, h2)| {
            (
                vector_help(a.kind, ca.help_point(&h1)),
                vector_help(b.kind, cb.help_point(&h2)),
            )
        })
        .collect()
}

/// `generate_c_e(C, E, hc, he, true)` (0x5ac410): the pairs of the normal of a circle C and an ellipse E. O(k₁·k₂) in
/// the steps of the walk, plus the solves.
///
/// C becomes a temporary ellipse ([`circle_as_ellipse`]), and `generate_pa_pa` (0x5aafd0) of that ellipse and E gives
/// the pairs. Each pair gives the help vector of C at the point of its first help parameter (slot 3 with `true`) and
/// the second help parameter, which is a help parameter of E.
///
/// # Panics
///
/// For the panics of the walk and of the solves.
fn circle_ellipse_normal(
    circle: &BondGeometry,
    ellipse: &BondGeometry,
    globals: &BondGlobals,
) -> Vec<(GeneratedHelp, GeneratedHelp)> {
    let temporary = circle_as_ellipse(circle, &globals.view);
    let (cc, ce) = (
        parametric::Curve { g: &temporary, globals },
        parametric::Curve { g: ellipse, globals },
    );
    parametric::generate_pa_pa(&cc, &ce, NORMAL_PAIRS, true)
        .into_iter()
        .map(|(h1, h2)| {
            (
                vector_help(circle.kind, cc.help_point(&h1)),
                GeneratedHelp::Parameter(h2),
            )
        })
        .collect()
}

/// `generate_c_e(C, E, hc, he, false)` (0x5ac410): the pairs of a circle C and an ellipse E. O(k) in the iterations
/// of the projections.
///
/// With ce, u, a, and b the centre, the direction, and the major and the minor radius of E (slots 55 thru 58 with
/// `true`), cc the centre of C (slot 53), and m = −(u.y, −u.x):
///
/// 1. k1 = (−(ce − cc))·u and k2 = (ce − cc)·m.
/// 2. If |k2·b| > A (`comisd` with `ja`): the roots x of x⁴ + ((−2)·(k1·a − (b² − a²))/(k2·b))·x³ +
///    ((k1·a + (b² − a²))·(−2)/(k2·b))·x − 1 (`DCM2_solve_quartic` with A and ε). No root gives no pair. Else the
///    roots 0, 1, 10¹⁶, and −1.
/// 3. Each root x gives two pairs with the parameter t = `atan(x) + atan(x)` of E. The first: the help vector of C at
///    P, the projection of the point of E at t onto C (`DCM2_gm_projected_point`). The second: the help vector of C
///    at 2·cc − P. Each pair goes to `DCM2_gm_turning_point(C, hc, E, he, hc, he)`, that is the case of a circle of
///    `DCM2_ellipse_turning_point` ([`ellipse_circle_turning_point`]), whose result is always 1.
fn circle_ellipse(
    circle: &BondGeometry,
    ellipse: &BondGeometry,
    globals: &BondGlobals,
) -> Vec<(GeneratedHelp, GeneratedHelp)> {
    let ctx = &globals.view;
    let ce = ellipse.ellipse_centre(ctx, true);
    let u = ellipse.ellipse_direction(ctx, true, true);
    let m = -Vec2::new(u.y, -u.x);
    let cc = circle.value(ctx);
    let major = ellipse.ellipse_major_radius(ctx, true);
    let minor = ellipse.ellipse_minor_radius(ctx, true);
    let k1 = (-(ce - cc)).dot(u);
    let k2 = (ce - cc).dot(m);
    let scale = k2 * minor;
    let roots: Vec<f64> = if scale.abs() > globals.angular {
        let k3 = minor * minor - major * major;
        let ka = k1 * major;
        let cubic = (-2.0 * (ka - k3)) / scale;
        let linear = ((ka + k3) * -2.0) / scale;
        let (count, found) = solve_quartic(cubic, 0.0, linear, -1.0, globals.angular, globals.epsilon);
        found[..count].to_vec()
    } else {
        CIRCLE_ELLIPSE_ROOTS.to_vec()
    };
    let mut pairs = Vec::with_capacity(2 * roots.len());
    let mut turn = |v: Vec2, t: f64| {
        let hc = new_help_vector(circle.kind, v);
        let he = new_ellipse_help(t, globals);
        let (mut he_out, mut hc_out) = (he, hc);
        ellipse_circle_turning_point(ellipse, &he, circle, &hc, &mut he_out, &mut hc_out, globals);
        pairs.push((GeneratedHelp::Vector(hc_out), GeneratedHelp::Parameter(he_out)));
    };
    for x in roots {
        let theta = d3u::maths::atan(x);
        let t = theta + theta;
        let point = help_parameter_point(ellipse, &new_ellipse_help(t, globals), ctx);
        let (p, _) = gm_projected_point(point, circle, globals);
        turn(p, t);
        turn(cc * 2.0 - p, t);
    }
    pairs
}
