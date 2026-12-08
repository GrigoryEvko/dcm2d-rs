//! The root of a point with a point distance and a distance to an ellipse: `DCM2_r_pp_pel(A, B)` (0x44c500), with
//! the static `calc_max_min` (0x44a830, the clone `constprop.0`) that finds the parameters of the ellipse where the
//! distance to the point partner has a maximum or a minimum.
//!
//! A is the bond to the point partner F, and B is the bond to the ellipse E. `calc_max_min` solves for the normals of
//! E that go through F, then each start parameter goes through `DCM2_gm_turning_point` (the projection of F onto E,
//! `ellipse_point_turning_point`). The sorted parameters split the period of E into the arcs that the root of B
//! identifies.

use core::f64::consts::{PI, TAU};

use d3u::geom::Vec2;
use d3u::maths;
use dcm_curves::poly_34::solve_quartic;

use crate::branch;
use crate::construct::bond::{BondData, BondGlobals};
use crate::construct::ellipse::{
    dm_set_help_parameter, ellipse_circle_turning_point, ellipse_parameter, ellipse_point_turning_point,
};
use crate::construct::geometry::BondGeometry;
use crate::construct::spline_root::{PN_DEFAULT, parametric_derivatives};
use crate::measure::dimension_points::HelpVector;
use crate::model::help_parameter::{HelpParameter, ParametricLimits, map_to_period};
use crate::model::kinds::GeometryKind;
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;
use crate::model::view::ApplyState;
use crate::system::newton_1d::{ANGLE_MAX_STEP, Newton1d, Nr1Geometry, Nr1Interface, Nr1Limits};

/// The exponent 2/3 of the cusps of `calc_max_min` (0xB90DA0).
const TWO_THIRDS: f64 = 0.666_666_666_666_666_6;

/// The start parameters of `calc_max_min` (0x44a830): the number of parameters (`None` for the early result 0) and
/// the parameters. O(1).
///
/// With c, d, a, and b the centre, the direction, and the major and the minor radius of E (slots 55 thru 58 with
/// `true`), p the point of F (slot 169), and m = (−d.y, d.x):
///
/// - k1 = a·((−(c − p))·d), k2 = (c − p)·m, and k3 = b·b − a·a.
/// - If |(c − p) × d| ≤ L (`comisd` with `jbe`, thus a NaN also), p is on the major axis. Then: if L > |k3| (a
///   circle), θ = `acos` of `normalise(p − c)·d` (clamped to ±1 when the size is more than 1) gives θ and π + θ. Else
///   if 1 ≥ |k1/k3|, θ = `acos(−k1/k3)` gives 0, θ, π, and 2π − θ. Else 0 and π.
/// - Else ε₁₀ > |b·k2| gives `None`. Else the roots x of the quartic
///   x⁴ + ((k1 − k3)·(−2)/(b·k2))·x³ + ((k1 + k3)·(−2)/(b·k2))·x − 1 (`DCM2_solve_quartic` with A and ε₁₀) give
///   2·`atan(x)`, plus 2π if −ε₁₀ is more than the result. No root gives `None`.
fn start_parameters(a: &BondData, b: &BondData) -> Option<(usize, [f64; 4])> {
    let g = a.globals;
    let ctx = &g.view;
    let point = a.fixed();
    let ellipse = b.fixed();
    let centre = ellipse.ellipse_centre(ctx, true);
    let d = ellipse.ellipse_direction(ctx, true, true);
    let m = -Vec2::new(d.y, -d.x);
    let p = point.value(ctx);
    let major = ellipse.ellipse_major_radius(ctx, true);
    let minor = ellipse.ellipse_minor_radius(ctx, true);
    let k1 = major * (-(centre - p)).dot(d);
    let k2 = (centre - p).dot(m);
    let k3 = minor * minor - major * major;
    let across = (centre - p).cross(d);
    if branch::jbe(across.abs(), g.linear) {
        if g.linear > k3.abs() {
            let u = (p - centre).normalised();
            let dot = u.dot(ellipse.ellipse_direction(ctx, true, true));
            let x = if dot.abs() > 1.0 {
                if dot < 0.0 { -1.0 } else { 1.0 }
            } else {
                dot
            };
            let theta = maths::acos(x);
            return Some((2, [theta, PI + theta, 0.0, 0.0]));
        }
        let ratio = k1 / k3;
        if 1.0 >= ratio.abs() {
            let theta = maths::acos(-ratio);
            return Some((4, [0.0, theta, PI, TAU - theta]));
        }
        return Some((2, [0.0, PI, 0.0, 0.0]));
    }
    let scale = minor * k2;
    if g.epsilon > scale.abs() {
        return None;
    }
    let cubic = ((k1 - k3) * -2.0) / scale;
    let linear = ((k1 + k3) * -2.0) / scale;
    let (count, mut roots) = solve_quartic(cubic, 0.0, linear, -1.0, g.angular, g.epsilon);
    if count == 0 {
        return None;
    }
    for x in &mut roots[..count] {
        let theta = maths::atan(*x);
        let theta = theta + theta;
        *x = if -g.epsilon > theta { theta + TAU } else { theta };
    }
    Some((count, roots))
}

/// The sort of the parameters of the turning points in `calc_max_min` (0x44a830). The result is the first two
/// parameters in order, or the four parameters in order for four turning points. A parameter goes before a sorted
/// parameter s unless t − s > −ε₁₀ (`comisd` with `jbe`, thus a NaN goes before). O(1).
///
/// # Panics
///
/// For less than two turning points: the original reads the null help point of the second turning point.
fn sorted_parameters(parameters: &[f64], relative: f64) -> [f64; 4] {
    assert!(
        parameters.len() >= 2,
        "calc_max_min (0x44a830) with {} turning points reads a null help point (the original stops with SIGSEGV)",
        parameters.len()
    );
    let tol = -relative;
    let after = |t: f64, s: f64| t - s > tol;
    let (p0, p1) = (parameters[0], parameters[1]);
    let (s0, s1) = if after(p1, p0) { (p0, p1) } else { (p1, p0) };
    if parameters.len() != 4 {
        return [s0, s1, 0.0, 0.0];
    }
    let p2 = parameters[2];
    let (u0, u1, u2) = if !after(p2, s0) {
        (p2, s0, s1)
    } else if after(p2, s1) {
        (s0, s1, p2)
    } else {
        (s0, p2, s1)
    };
    let p3 = parameters[3];
    if !after(p3, u0) {
        [p3, u0, u1, u2]
    } else if !after(p3, u1) {
        [u0, p3, u1, u2]
    } else if !after(p3, u2) {
        [u0, u1, p3, u2]
    } else {
        [u0, u1, u2, p3]
    }
}

/// The cusp branch of `calc_max_min` (0x44b610): the four parameters of the cusps of the offset of E go to
/// `values[0..4]`, and the sorted parameters go between them. `order[i]` gets the position of the parameter i. O(n²)
/// in the n parameters (a maximum of 4).
///
/// With s and l the smaller and the larger radius and v the signed value, φ = `acos(√((pow(|(v·l)·s|, 2/3) − l·l) /
/// (s·s − l·l)))`. The cusps are φ, π − φ, π + φ, and 2π − φ. A parameter t goes before the first cusp or parameter u
/// (from the position after the last parameter) with −ε₁₀ > t − u. If the first parameter goes after all cusps, all
/// parameters go to `values[4..]`. If a later parameter finds no position, it and the parameters that follow go to
/// the end.
fn merge_cusps(
    sorted: &[f64],
    value: f64,
    large: f64,
    small: f64,
    relative: f64,
    values: &mut [f64; 8],
    order: &mut [i32; 4],
) {
    let m = maths::pow(((value * large) * small).abs(), TWO_THIRDS);
    let phi = maths::acos(maths::sqrt((m - large * large) / (small * small - large * large)));
    values[..4].copy_from_slice(&[phi, PI - phi, PI + phi, TAU - phi]);
    let tol = -relative;
    let n = sorted.len();
    let append = |values: &mut [f64; 8], order: &mut [i32; 4], from: usize| {
        for j in from..n {
            values[j + 4] = sorted[j];
            order[j] = i32::try_from(j + 4).unwrap_or(i32::MAX);
        }
    };
    let Some(k) = (0..4).find(|&k| tol > sorted[0] - values[k]) else {
        append(values, order, 0);
        return;
    };
    order[0] = i32::try_from(k).unwrap_or(i32::MAX);
    values.copy_within(k..4, k + 1);
    values[k] = sorted[0];
    for j in 1..n {
        let last = 3 + j;
        let start = usize::try_from(order[j - 1] + 1).unwrap_or(usize::MAX);
        let Some(m) = (start..=last).find(|&m| tol > sorted[j] - values[m]) else {
            append(values, order, j);
            return;
        };
        order[j] = i32::try_from(m).unwrap_or(i32::MAX);
        values.copy_within(m..=last, m + 1);
        values[m] = sorted[j];
    }
}

/// `calc_max_min(A, B, values, order, &flag, cusps)` (0x44a830, `constprop.0`): the parameters of E where the
/// distance to F has a maximum or a minimum. The result is the number of parameters. O(k) in the iterations of the
/// projections.
///
/// 1. `start_parameters`. `None` gives 0.
/// 2. For each start parameter: a new help point of F (`new_vector` of p) and a new help parameter of E
///    (`new_parameter` of the start parameter), then `DCM2_gm_turning_point(F, hp, E, he, hp, he, null)`, that is
///    `ellipse_point_turning_point`, or `ellipse_circle_turning_point` for a circle F. A turning point that fails
///    does not count. Each parameter then goes into the period: `new_parameter(map_to_period(parameter(true), ε₁₀,
///    2π, 0))`.
/// 3. `sorted_parameters`. A number other than 2 or 4 is the result here, with no change to `values` and `order`.
/// 4. The signed value v: +64 of B, negated if −L > v (then the root r − 1 becomes 1 − (r − 1)), and negated if
///    r − 1 > 0, with r the root of B ([`BondData::kept_root`]). With l and s the larger and the smaller radius (the
///    major radius is the larger unless −L > a − b), `flag` becomes `true` if −L > v, |v| − s·s/l > −L, and
///    −L > |v| − l·l/s.
/// 5. With `cusps` and `flag` (the value before step 4 if step 4 does not set it): `merge_cusps`. Else
///    `values[i]` gets the parameter i, and `order[i]` gets i.
/// 6. The points P(i) of E at `values[order[i]]` (slot 61 with `true`, the side 2). The first i with the minimum
///    |(p − P(i))·(p − P(i))| (`minsd`, and `cmova` for the index) goes first: `order` turns to the left by i.
///
/// # Panics
///
/// For a partner F that is not a point or a circle (the other cases of `DCM2_ellipse_turning_point`), for less than two
/// turning points (the original reads a null help point), and for the panics of the projection.
pub fn calc_max_min(
    a: &BondData,
    b: &BondData,
    values: &mut [f64; 8],
    order: &mut [i32; 4],
    flag: &mut bool,
    cusps: bool,
) -> i32 {
    let Some((count, starts)) = start_parameters(a, b) else {
        return 0;
    };
    let g = a.globals;
    let ctx = &g.view;
    let state = ctx.state;
    let point = a.fixed();
    let ellipse = b.fixed();
    let circle = matches!(point.kind, GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE);
    assert!(
        point.kind == GeometryKind::POINT || circle,
        "DCM2_ellipse_turning_point (0x446fb0) of an ellipse and the geometry type {} in calc_max_min comes with task B.3",
        point.kind.0
    );
    let p = point.value(ctx);
    let mut parameters = Vec::with_capacity(count);
    for &start in &starts[..count] {
        let mut hp =
            HelpVector::new(point.kind).expect("DCM2_new_help_point (0x61c610) of a point gives a help vector");
        hp.new_vector(p);
        let mut he = HelpParameter::new(false);
        he.new_parameter(start, ParametricLimits::ELLIPSE, g.epsilon);
        let start_help = he;
        let turned = if circle {
            let start_point = hp;
            ellipse_circle_turning_point(ellipse, &start_help, point, &start_point, &mut he, &mut hp, &g)
        } else {
            ellipse_point_turning_point(ellipse, &start_help, point, &mut he, &mut hp, &g)
        };
        if turned {
            let t = map_to_period(he.parameter(state, true), g.epsilon, TAU, 0.0);
            he.new_parameter(t, ParametricLimits::ELLIPSE, g.epsilon);
            parameters.push(he.parameter(state, true));
        }
    }
    let sorted = sorted_parameters(&parameters, g.epsilon);
    let n = parameters.len();
    let n_i32 = i32::try_from(n).unwrap_or(i32::MAX);
    if n != 2 && n != 4 {
        return n_i32;
    }
    let mut value = b.value;
    let mut root = b.kept_root() - 1;
    let lim = -g.linear;
    if lim > value {
        value = -value;
        root = 1 - root;
    }
    if root > 0 {
        value = -value;
    }
    let first = ellipse.ellipse_major_radius(ctx, true);
    let second = ellipse.ellipse_minor_radius(ctx, true);
    let (large, small) = if lim > first - second {
        (second, first)
    } else {
        (first, second)
    };
    let size = value.abs();
    let flagged = lim > value && size - small * small / large > lim && lim > size - large * large / small;
    let merge = if flagged {
        *flag = true;
        cusps
    } else {
        cusps && *flag
    };
    if merge {
        merge_cusps(&sorted[..n], value, large, small, g.epsilon, values, order);
    } else {
        values[..n].copy_from_slice(&sorted[..n]);
        for (i, o) in order[..n].iter_mut().enumerate() {
            *o = i32::try_from(i).unwrap_or(i32::MAX);
        }
    }
    let at = |i: usize| {
        let k = usize::try_from(order[i]).expect("an index of calc_max_min (0x44a830) is not negative");
        ellipse.ellipse_evaluator(ctx, values[k], true).point
    };
    let points: Vec<Vec2> = (0..n).map(at).collect();
    let q = point.value(ctx);
    let distance = |x: Vec2| (q - x).dot(q - x).abs();
    let mut least = distance(points[0]);
    let mut nearest = 0;
    for (i, &x) in points.iter().enumerate().skip(1) {
        let di = distance(x);
        if least > di {
            nearest = i;
        }
        least = if di < least { di } else { least };
    }
    order[..n].rotate_left(nearest);
    n_i32
}

/// `DCM2_bond_data::parametric_dimension_point_f(&t)` (0x2bdff0) of a bond to an ellipse: `dm_parametric_dimension_point`
/// (0x395140) of the end of the partner. An end with a help parameter gives `snapped_parameter` (slot 227, no effect
/// for an ellipse) of `parameter(true)` in the apply state `state`. O(1).
///
/// # Panics
///
/// For a bond with no dimension data (the original reads a null end), and for an end with no help parameter
/// (`dm_get_parameters` or `DCM2_ellipse_near_point`, task B.3). The near point of
/// [`crate::construct::ellipse_near::dimension_point_without_help`] at this stop moved 264 of the 733 feat sessions
/// of this stop to a difference (the callbacks `line_direction` and `transform`), thus it stays a stop.
///
/// All 733 sessions come here from `DCM2_t_pp_lpa` (0x78ee10) of a circle that is tangent to a fixed line and has a
/// DISTANCE with no help object to an ellipse. Measured with `gdb` in the feat session of the seed 337 (task C.1ni):
/// with the near point, the start values t (3.0452556054423439 and 3.1074978576907824), the moves of the two calls of
/// `t_pp_lpa` (two compute rounds), and their statuses (2) agree with the original bit for bit. Then
/// `post_solve_satisfied` (0x63b640) of the port finds the DISTANCE, the COINCIDENT of the point on the ellipse, and
/// the TANGENT of the circle not satisfied, because the geometries in the apply state 4 do not have all the moves of
/// the second round (the ellipse is moved for the DISTANCE but not for the COINCIDENT). The original finds all
/// satisfied and sends the four transforms. The cause is after the second compute round, not in this function.
pub(super) fn parametric_dimension_point_f(b: &BondData, state: ApplyState) -> f64 {
    let data = b
        .dimension
        .expect("parametric_dimension_point_f (0x2bdff0) of a bond with no dimension data reads a null dimension end");
    let end = usize::from(b.order);
    let Some(e) = data.parameters[end] else {
        panic!(
            "dm_get_parameters or DCM2_ellipse_near_point of dm_parametric_dimension_point (0x395140) for an ellipse \
             end with no help parameter comes with task B.3"
        )
    };
    e.help.parameter(state, true)
}

/// The arc of the parameter t among four sorted parameters r0 thru r3 in `DCM2_r_pp_pel` (0x44c736), with τ = ε₁₀ the
/// tolerance. The result is 5 thru 8, from the positions of t relative to the parameters. Each compare keeps the
/// branch of the disassembly (`comisd` with `jbe`, `setbe`, `setnbe`, `cmovbe`). O(1).
fn arc_of_four(t: f64, r: [f64; 4], tau: f64) -> i32 {
    let [r0, r1, r2, r3] = r;
    let m = -tau;
    let bit = |b: bool| 2 * i32::from(b);
    if m > r0 - r2 {
        if t - r0 > m && m > t - r2 {
            return bit(branch::jbe(m, t - r1)) + 5;
        }
        if r3 - r2 > m {
            if branch::jbe(m, t - r3) {
                return 6;
            }
            return bit(t - r2 > m) + 6;
        }
        if branch::jbe(t - r3, m) {
            return 8;
        }
        return if branch::jbe(m, t - r0) { 8 } else { 6 };
    }
    if t - r2 > m && m > t - r0 {
        return bit(m > t - r3) + 6;
    }
    if r1 - r0 > m {
        if branch::jbe(m, t - r1) {
            return 7;
        }
        return if branch::jbe(t - r0, m) { 7 } else { 5 };
    }
    if branch::jbe(t - r1, m) {
        return 5;
    }
    bit(m > t - r2) + 5
}

/// The arc of the parameter t between two sorted parameters r0 and r1 in `DCM2_r_pp_pel` (0x44c960), with τ = ε₁₀.
/// The result is 1 or 2. O(1).
fn arc_of_two(t: f64, r0: f64, r1: f64, tau: f64) -> i32 {
    let m = -tau;
    if m > r0 - r1 {
        if branch::jbe(t - r0, m) {
            return 2;
        }
        return if m > t - r1 { 1 } else { 2 };
    }
    if branch::jbe(t - r1, m) {
        return 1;
    }
    if branch::jbe(m, t - r0) { 1 } else { 2 }
}

/// The root of a point with a point partner (bond A) and an ellipse partner (bond B): `DCM2_r_pp_pel(A, B)`
/// (0x44c500). The result is 1, 2, 5 thru 9, or 13. O(k) in the iterations of the projections.
///
/// 1. With a and b the major and the minor radius of E (slots 57 and 58 with `true`), d = `gm_direction_f(B)`, and
///    n = d: if −L > a − b, n = (−d.y, d.x) and b becomes a.
/// 2. With w = `gm_value_f(B)` − `gm_value_f(A)` (the centre of E and the point F): if L > |w × n|, the result is 9
///    if L·(−a) > |w|·a − (a·a − b·b).
/// 3. [`calc_max_min`] with no cusps. Its flag gives 9. A number other than 2 or 4 gives 1.
/// 4. t = `map_to_period(parametric_dimension_point_f(B), ε₁₀, 2π, 0)`. The sorted parameters r(i) =
///    `values[order[i]]`. A parameter r with τ + r > t > r − τ (τ = ε₁₀) gives 13 for four parameters and 9 for two.
///    Else the arc of t: `arc_of_four` or `arc_of_two`.
///
/// # Panics
///
/// For the panics of [`calc_max_min`] and `parametric_dimension_point_f`.
pub fn r_pp_pel(a: &BondData, b: &BondData) -> i32 {
    let pa = a.gm_value_f();
    let g = b.globals;
    let ctx = &g.view;
    let pb = b.gm_value_f();
    let ellipse = b.fixed();
    let r1 = ellipse.ellipse_major_radius(ctx, true);
    let mut r2 = ellipse.ellipse_minor_radius(ctx, true);
    let d = b.gm_direction_f();
    let axis = if -g.linear > r1 - r2 {
        r2 = r1;
        -Vec2::new(d.y, -d.x)
    } else {
        d
    };
    let w = pb - pa;
    if g.linear > w.cross(axis).abs() {
        let e = w.length() * r1 - (r1 * r1 - r2 * r2);
        if g.linear * -r1 > e {
            return 9;
        }
    }
    let mut values = [0.0; 8];
    let mut order = [0; 4];
    let mut flag = false;
    let n = calc_max_min(a, b, &mut values, &mut order, &mut flag, false);
    if flag {
        return 9;
    }
    if n != 2 && n != 4 {
        return 1;
    }
    let t = map_to_period(parametric_dimension_point_f(b, ctx.state), g.epsilon, TAU, 0.0);
    let tau = g.epsilon;
    let r = |i: usize| values[usize::try_from(order[i]).unwrap_or(0)];
    let near = |x: f64| tau + x > t && t > x - tau;
    if n == 2 {
        let (r0, r1) = (r(0), r(1));
        if near(r0) || near(r1) {
            return 9;
        }
        return arc_of_two(t, r0, r1, tau);
    }
    let four = [r(0), r(1), r(2), r(3)];
    if four.iter().any(|&x| near(x)) {
        return 13;
    }
    arc_of_four(t, four, tau)
}

/// The normal (v.y, −v.x) of a vector: `D3U_vec2(v.y, −v.x)`.
pub(super) fn normal(v: Vec2) -> Vec2 {
    Vec2::new(v.y, -v.x)
}

/// Divide each component by `s`: `D3U_vec2::operator/=(double)` (`divpd`).
pub(super) fn div(v: Vec2, s: f64) -> Vec2 {
    Vec2::new(v.x / s, v.y / s)
}

/// The geometry of the 1-D solves of an ellipse: `geom` (0x44dd00 and 0x44dcf0) gives the ellipse, with the parametric
/// accuracy of its period.
pub(super) fn ellipse_geometry(globals: &BondGlobals) -> Nr1Geometry {
    Nr1Geometry {
        kind: GeometryKind::ELLIPSE,
        accuracy: ParametricLimits::ELLIPSE.accuracy(globals.epsilon),
    }
}

/// `DCM2_pp_pel_data` (vtable 0xd8f2c8, constructor 0x44be50): the residual |w|² − dA² of the offset point of the
/// ellipse, with the two function bounds of its limit handler (+72). The fields give their offsets.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct PpPelData<'a> {
    /// The point F (+8): slot 169 of the partner of A, with `true`
    pub point: Vec2,
    /// pA − pB (+24)
    pub offset: Vec2,
    /// The ellipse E (+48)
    pub ellipse: BondGeometry<'a>,
    /// dA (+56): the value of A, or its size if −L is more than the value
    pub distance: f64,
    /// v (+64): the signed value of B
    pub value: f64,
    /// The value of the first function bound (+112, the upper bound): 2π after the constructor
    pub upper: f64,
    /// The value of the second function bound (+136, the lower bound): 0 after the constructor
    pub lower: f64,
    /// The byte +144: the last `NR1_data` found w almost perpendicular to the ellipse
    pub singular: bool,
    /// The parameter +152 of the last `NR1_data` that set the byte +144
    pub singular_parameter: f64,
    /// The globals: L (manager +88), Lg (g2 +88), and ε₁₀ (manager +104)
    pub globals: BondGlobals,
}

impl Nr1Interface for PpPelData<'_> {
    /// `DCM2_pp_pel_data::NR1_data(r, d, x)` (0x44a540). The result is `true`. O(1).
    ///
    /// With the derivatives of `DCM2_parametric_derivatives` (0x77cdb0, the side `DCM_PN_DEFAULT`):
    /// w = ((P + v·(T.y, −T.x)) + (pA − pB)) − F, r = w·w − dA·dA, and d = (2·w)·(P′ + v·(T′.y, −T′.x)). With
    /// k = √(2L), divided by √(|P″| + |w|) if that sum is more than L, the byte +144 gets k > |T·normalise(w)|, and a
    /// set byte writes x into +152.
    fn data(&mut self, r: &mut f64, d: &mut f64, x: f64) -> bool {
        let e = parametric_derivatives(&self.ellipse, x, PN_DEFAULT, &self.globals);
        let w = ((e.point + normal(e.tangent) * self.value) + self.offset) - self.point;
        *r = w.dot(w) - self.distance * self.distance;
        let derivative = e.first + normal(e.tangent_derivative) * self.value;
        *d = (w * 2.0).dot(derivative);
        let linear = self.globals.linear;
        let sum = e.second.length() + w.length();
        let mut k = maths::sqrt(linear + linear);
        if sum > linear {
            k /= maths::sqrt(sum);
        }
        self.singular = k > e.tangent.dot(w.normalised()).abs();
        if self.singular {
            self.singular_parameter = x;
        }
        true
    }

    /// `DCM2_pp_pel_data::NR1_solved(r)` (0x44bd30): Lg > |r| with the byte +144 clear, else slot 3.
    fn solved(&self, r: f64) -> bool {
        if self.singular {
            self.solved_low(r)
        } else {
            self.globals.accuracy > r.abs()
        }
    }

    /// `DCM2_pp_pel_data::NR1_solved_low(r)` (0x44a420): L > |r|.
    fn solved_low(&self, r: f64) -> bool {
        self.globals.linear > r.abs()
    }

    /// `NR1_max_step` (0x44a400): π/2.
    fn max_step(&self) -> Option<f64> {
        Some(ANGLE_MAX_STEP)
    }

    /// `NR1_bounds` (0x44a410): the limit handler +72 with the two function bounds.
    fn limits(&self) -> Nr1Limits {
        Nr1Limits::Bounds {
            lo: self.lower.to_bits(),
            hi: self.upper.to_bits(),
        }
    }

    fn geometry(&self) -> Option<Nr1Geometry> {
        Some(ellipse_geometry(&self.globals))
    }
}

impl PpPelData<'_> {
    /// `DCM2_pp_pel_data::select_bounds_from_start_parameter(&t, cusps, n, values, &found, &index)` (0x44c260). O(m)
    /// in the m = n + 4·`cusps` values.
    ///
    /// The first value u(k) with −τ > t − u(k) (τ = ε₁₀) gives the bounds u(k − 1) and u(k). If t is in τ of u(k − 1)
    /// (τ > t − u(k − 1)), t becomes the middle of the two values, `found` becomes `true`, and `index` k − 1. For k = 0,
    /// the bounds are u(m − 1) and 2π + u(0), and t becomes 2π + t. With no such value, the bounds are u(m − 1) and
    /// 2π + u(0), and a t in τ of u(m − 1) becomes ((u(m − 1) + u(0)) + 2π)·0.5, with `index` m − 1.
    fn select_bounds_from_start_parameter(
        &mut self,
        t: &mut f64,
        cusps: bool,
        n: i32,
        values: &[f64; 8],
        found: &mut bool,
        index: &mut i32,
    ) {
        let count = usize::try_from(n + 4 * i32::from(cusps)).expect("calc_max_min gives 2 or 4 values");
        let tau = self.globals.epsilon;
        let s = *t;
        match (0..count).find(|&k| -tau > s - values[k]) {
            None => {
                let last = values[count - 1];
                if tau > s - last {
                    *found = true;
                    *t = ((last + values[0]) + TAU) * 0.5;
                    *index = i32::try_from(count - 1).unwrap_or(i32::MAX);
                }
                self.upper = TAU + values[0];
                self.lower = last;
            }
            Some(0) => {
                self.upper = TAU + values[0];
                self.lower = values[count - 1];
                *t = TAU + *t;
            }
            Some(k) => {
                let previous = values[k - 1];
                if tau > s - previous {
                    *t = (values[k] + previous) * 0.5;
                    *found = true;
                    *index = i32::try_from(k - 1).unwrap_or(i32::MAX);
                }
                self.upper = values[k];
                self.lower = previous;
            }
        }
    }

    /// `DCM2_pp_pel_data::select_bounds_from_root(root, n, negative, &t, values, order)` (0x44bf40): the arc of the
    /// root between the sorted parameters r(i) = `values[order[i]]`. O(1).
    ///
    /// With k = root − 1 and o = k & 1 (inverted by `negative`): for two parameters the arc (r1, r0) if o is set, else
    /// (r0, r1). For four parameters, with k & 2: (r2, r3), (r3, r0), (r1, r2), or (r0, r1). An arc (l, h) gets 2π on h
    /// unless h − l > −τ (`comisd` with `ja`), but the arc (r0, r1) of two parameters gets 2π unless −τ > r0 − r1. The
    /// bounds are l and h, and t is (h − l)·0.5 + l.
    fn select_bounds_from_root(
        &mut self,
        root: i32,
        n: i32,
        negative: bool,
        t: &mut f64,
        values: &[f64; 8],
        order: &[i32; 4],
    ) {
        if n == 0 {
            *t = 0.0;
            return;
        }
        let k = root.wrapping_sub(1);
        let tol = -self.globals.epsilon;
        let odd = (k & 1 != 0) != negative;
        let r = |i: usize| values[usize::try_from(order[i]).expect("an index of calc_max_min is not negative")];
        let arc = |lo: f64, hi: f64| {
            let hi = if hi - lo > tol { hi } else { hi + TAU };
            (lo, hi)
        };
        let (lo, hi) = if n == 2 {
            let (r0, r1) = (r(0), r(1));
            if odd {
                arc(r1, r0)
            } else {
                (r0, if tol > r0 - r1 { r1 } else { r1 + TAU })
            }
        } else {
            match (odd, k & 2 != 0) {
                (true, true) => arc(r(2), r(3)),
                (true, false) => arc(r(3), r(0)),
                (false, true) => arc(r(1), r(2)),
                (false, false) => arc(r(0), r(1)),
            }
        };
        *t = (hi - lo) * 0.5 + lo;
        self.upper = hi;
        self.lower = lo;
    }

    /// `DCM2_pp_pel_data::find_alternative_start_para(&t)` (0x44c400): a start parameter in the other half of the
    /// period. The result is `true` if t changes. O(1).
    ///
    /// With h and l the upper and the lower bound and τ = ε₁₀: if l > −τ and π − τ > l, then with π − τ < h < 2π − τ,
    /// t becomes (l + π)·0.5 if t > π − τ, else (h + π)·0.5. Else, if h > 2π − τ, t becomes (l + 2π)·0.5 unless
    /// 2π − τ > t, then (h + 2π)·0.5. The other cases give `false`.
    fn find_alternative_start_para(&self, t: &mut f64) -> bool {
        let (hi, lo) = (self.upper, self.lower);
        let tau = self.globals.epsilon;
        if lo > -tau && PI - tau > lo {
            let half = PI - tau;
            if !(hi > half && TAU - tau > hi) {
                return false;
            }
            *t = if *t > half { (lo + PI) * 0.5 } else { (hi + PI) * 0.5 };
            return true;
        }
        let edge = TAU - tau;
        if branch::jbe(hi, edge) {
            return false;
        }
        *t = if branch::jbe(edge, *t) {
            (lo + TAU) * 0.5
        } else {
            (hi + TAU) * 0.5
        };
        true
    }
}

/// `DCM2_pp_pel_t_data` (vtable 0xd8f250, constructor 0x44bda0): the residual w·T of the turning point, with
/// w = (P + (pA − pB)) − F, and the `DCM2_ellipse_limits` of the ellipse (+48, not unmapped).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct PpPelTData<'a> {
    /// The point F (+8): `gm_value_f(A)`
    pub point: Vec2,
    /// pA − pB (+24)
    pub offset: Vec2,
    /// The ellipse E (+40)
    pub ellipse: BondGeometry<'a>,
    /// The globals: L (manager +88) and Lg (g2 +88)
    pub globals: BondGlobals,
}

impl Nr1Interface for PpPelTData<'_> {
    /// `DCM2_pp_pel_t_data::NR1_data(r, d, x)` (0x44a440): r = w·T and d = w·T′ + P′·T. The result is `true`. O(1).
    fn data(&mut self, r: &mut f64, d: &mut f64, x: f64) -> bool {
        let e = parametric_derivatives(&self.ellipse, x, PN_DEFAULT, &self.globals);
        let w = (e.point + self.offset) - self.point;
        *r = w.dot(e.tangent);
        let along = e.first.dot(e.tangent);
        *d = w.dot(e.tangent_derivative) + along;
        true
    }

    /// `NR1_solved(r)` (0x44dcb0): Lg > |r|.
    fn solved(&self, r: f64) -> bool {
        self.globals.accuracy > r.abs()
    }

    /// `NR1_solved_low(r)` (0x44dcd0): L > |r|.
    fn solved_low(&self, r: f64) -> bool {
        self.globals.linear > r.abs()
    }

    /// `NR1_max_step` (0x44a400): π/2.
    fn max_step(&self) -> Option<f64> {
        Some(ANGLE_MAX_STEP)
    }

    /// `NR1_bounds` (0x44a3f0): the `DCM2_ellipse_limits` at +48 with the byte +120 clear.
    fn limits(&self) -> Nr1Limits {
        Nr1Limits::Ellipse { unmapped: false }
    }

    fn geometry(&self) -> Option<Nr1Geometry> {
        Some(ellipse_geometry(&self.globals))
    }
}

/// `solve_singular_pp_pel(F, w, E, &x, t, dA, v)` (0x44cab0, static): the turning point of the ellipse from t, if its
/// offset point is at the distance dA from F. The result is the success, and a success writes x. O(k) in the
/// iterations of the solve.
///
/// The 1-D solve of [`PpPelTData`] from t (`run_solver` with the option 10120 and the mode 0). Then P and P′ at the
/// result s (slot 61 with `true`), with P′ divided by |P′| if |P′| > ε₁₀. The result is `true` if
/// L > ||(P + v·(P′.y, −P′.x)) − F| − dA| (`comisd` with `jbe`, thus a NaN fails).
#[allow(clippy::too_many_arguments)]
fn solve_singular_pp_pel(
    point: Vec2,
    offset: Vec2,
    ellipse: &BondGeometry,
    x: &mut f64,
    start: f64,
    distance: f64,
    value: f64,
    globals: &BondGlobals,
) -> bool {
    let mut data = PpPelTData {
        point,
        offset,
        ellipse: *ellipse,
        globals: *globals,
    };
    let mut solver = Newton1d::default();
    let option = globals.minimize_help_parameter_change;
    let (ok, solved) = solver.run_solver(&mut data, start, option, 0, globals.angular, globals.epsilon);
    if !ok {
        return false;
    }
    let s = solved.unwrap_or(start);
    let e = ellipse.ellipse_evaluator(&globals.view, s, true);
    let len = e.first.length();
    let first = if len > globals.epsilon {
        div(e.first, len)
    } else {
        e.first
    };
    let q = e.point + normal(first) * value;
    if globals.linear > ((q - point).length() - distance).abs() {
        *x = s;
        return true;
    }
    false
}

/// The construction of a point with a point partner (bond A) and an ellipse partner (bond B): `DCM2_t_pp_pel(A, B,
/// root, T)` (0x44ce10). The result is [`TStatus::Exact`], [`TStatus::Resolution`], or [`TStatus::Failed`]. O(k) in
/// the iterations of the solves.
///
/// 1. dA = +64 of A, and v = +64 of B with the sign of the root of B (as in `calc_max_min`). If −L > dA, dA = |dA|
///    and the flag `negative` is set. [`PpPelData`] gets F, pA − pB, dA, v, and the bounds 0 and 2π.
/// 2. `calc_max_min` with the cusps. A number other than 2 or 4 gives [`TStatus::Failed`].
/// 3. With k = root − 1: four parameters and k & 4 clear, or two parameters and k & 4 set, k & 8, or the flag of
///    `calc_max_min` go to the start parameter: t of `parametric_dimension_point_f(B)` in the apply state 0, two times
///    in the period, then `select_bounds_from_start_parameter`.
/// 4. Else the root: an ellipse with |a − b| < Lg, F at the centre C, |dA − a| < Lg, |v| < Lg, and |pA − pB| < Lg
///    gives the move (C + dA·u) − pB with u = `normalise(pB − C)`, the help parameter of u ([`ellipse_parameter`]),
///    and [`TStatus::Exact`]. Else with n the axis of `DCM2_r_pp_pel`: if L > |(C − F) × n| and
///    −L > |C − F| − (a·a − b·b)/root (the original divides by the root), the start parameter of step 3. Else
///    `select_bounds_from_root`.
/// 5. The solve of [`PpPelData`] (`run_solver` with the option 10120 and the mode 0), replaced by
///    `solve_singular_pp_pel` from +152 if the byte +144 is set. A failure tries `find_alternative_start_para`, then
///    (after `select_bounds_from_start_parameter` found t near a value) the bounds of that arc from its middle, then
///    `find_alternative_start_para` again. The same solver serves all solves.
/// 6. With the result x: P and P′ at x (slot 61 with `true`). If ε₁₀ > |P′|, [`TStatus::Failed`]. Else the move
///    (P + v·(u.y, −u.x)) − pB with u = P′/|P′|, the help parameter x of the ellipse end of B, and
///    [`TStatus::Resolution`].
///
/// # Panics
///
/// For the panics of `calc_max_min`, of `parametric_dimension_point_f`, and of `run_solver`.
pub fn t_pp_pel(a: &BondData, b: &mut BondData, root: i32, t: &mut Transform2d) -> TStatus {
    let g = a.globals;
    let ctx = g.view;
    let lim = -g.linear;
    let mut distance = a.value;
    let mut value = b.value;
    let mut side = b.kept_root() - 1;
    if lim > value {
        value = -value;
        side = 1 - side;
    }
    if side > 0 {
        value = -value;
    }
    let negative = lim > distance;
    if negative {
        distance = distance.abs();
    }
    let pa = a.gm_value();
    let pb = b.gm_value();
    let f = a.gm_value_f();
    let ellipse = *b.fixed();
    let offset = pa - pb;
    let mut data = PpPelData {
        point: a.fixed().value(&ctx),
        offset,
        ellipse,
        distance,
        value,
        upper: TAU,
        lower: 0.0,
        singular: false,
        singular_parameter: 0.0,
        globals: b.globals,
    };
    let mut values = [0.0; 8];
    let mut order = [0; 4];
    let mut flag = false;
    let n = calc_max_min(a, b, &mut values, &mut order, &mut flag, true);
    if n != 2 && n != 4 {
        return TStatus::Failed;
    }
    let bits = root.wrapping_sub(1);
    let four_bit = bits & 4 != 0;
    let mut start_path = (four_bit && n == 2) || (!four_bit && n == 4) || bits & 8 != 0 || flag;
    let mut found = false;
    let mut index = 0;
    let mut start = 0.0;
    if !start_path {
        let centre = b.gm_value_f();
        let major = ellipse.ellipse_major_radius(&ctx, true);
        let mut minor = ellipse.ellipse_minor_radius(&ctx, true);
        let partner = a.gm_value_f();
        let diff = major - minor;
        let lg = g.accuracy;
        if lg > diff.abs()
            && lg > (f - centre).length()
            && lg > (distance - major).abs()
            && lg > value.abs()
            && lg > offset.length()
        {
            let u = (pb - centre).normalised();
            let m = (centre + u * distance) - pb;
            t.then_translate(m);
            let parameter = ellipse_parameter(&ellipse, u, &g);
            if let Some(d) = b.dimension.as_mut() {
                dm_set_help_parameter(d, !b.order, ellipse.kind, parameter, ctx.state);
            }
            return TStatus::Exact;
        }
        let d = b.gm_direction_f();
        let axis = if lim > diff {
            minor = major;
            -normal(d)
        } else {
            d
        };
        let w = centre - partner;
        if g.linear > w.cross(axis).abs() && lim > w.length() - (major * major - minor * minor) / f64::from(root) {
            start_path = true;
        } else {
            data.select_bounds_from_root(root, n, negative, &mut start, &values, &order);
        }
    }
    if start_path {
        let s = parametric_dimension_point_f(b, ApplyState(0));
        let s = map_to_period(s, g.epsilon, TAU, 0.0);
        start = map_to_period(s, g.epsilon, TAU, 0.0);
        data.select_bounds_from_start_parameter(&mut start, flag, n, &values, &mut found, &mut index);
    }
    let mut x = start;
    let mut solver = Newton1d::default();
    let option = g.minimize_help_parameter_change;
    let mut solve = |data: &mut PpPelData, from: f64, x: &mut f64| {
        let (ok, solved) = solver.run_solver(data, from, option, 0, g.angular, g.epsilon);
        if let Some(s) = solved {
            *x = s;
        }
        if data.singular {
            solve_singular_pp_pel(f, offset, &ellipse, x, data.singular_parameter, distance, value, &g)
        } else {
            ok
        }
    };
    let mut ok = solve(&mut data, start, &mut x);
    if !ok {
        let alternative = data.find_alternative_start_para(&mut start);
        if alternative {
            ok = solve(&mut data, start, &mut x);
        }
        if !ok && found {
            let i = usize::try_from(index).unwrap_or(0);
            let (hi, lo) = if index == 0 {
                let last = usize::try_from(n + 4 * i32::from(flag) - 1).unwrap_or(0);
                (TAU + values[0], values[last])
            } else {
                (values[i], values[i - 1])
            };
            data.upper = hi;
            data.lower = lo;
            start = 0.5 * (hi + lo);
            ok = solve(&mut data, start, &mut x);
            if ok {
                if alternative {
                    ok = solve(&mut data, start, &mut x);
                }
            } else if data.find_alternative_start_para(&mut start) {
                ok = solve(&mut data, start, &mut x);
            }
        }
    }
    if !ok {
        return TStatus::Failed;
    }
    let e = ellipse.ellipse_evaluator(&ctx, x, true);
    let len = e.first.length();
    if g.epsilon > len {
        return TStatus::Failed;
    }
    let u = div(e.first, len);
    let m = (e.point + normal(u) * value) - pb;
    t.then_translate(m);
    if let Some(d) = b.dimension.as_mut() {
        dm_set_help_parameter(d, !b.order, ellipse.kind, x, ctx.state);
    }
    TStatus::Resolution
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn two_parameters_go_in_order_with_the_tolerance() {
        assert_eq!(sorted_parameters(&[2.0, 1.0], 1e-10)[..2], [1.0, 2.0]);
        assert_eq!(sorted_parameters(&[1.0, 2.0], 1e-10)[..2], [1.0, 2.0]);
    }

    #[test]
    fn four_parameters_go_in_order() {
        assert_eq!(sorted_parameters(&[3.0, 0.5, 2.0, 1.0], 1e-10), [0.5, 1.0, 2.0, 3.0]);
        assert_eq!(sorted_parameters(&[3.0, 2.0, 1.0, 0.5], 1e-10), [0.5, 1.0, 2.0, 3.0]);
        assert_eq!(sorted_parameters(&[0.5, 1.0, 2.0, 3.0], 1e-10), [0.5, 1.0, 2.0, 3.0]);
    }

    #[test]
    #[should_panic(expected = "with 1 turning points reads a null help point")]
    fn one_parameter_stops() {
        let _ = sorted_parameters(&[1.0], 1e-10);
    }

    #[test]
    fn the_arc_of_two_parameters_is_one_or_two() {
        // A parameter between the two parameters gives 1, and a parameter outside gives 2.
        assert_eq!(arc_of_two(1.0, 0.5, 2.0, 1e-10), 1);
        assert_eq!(arc_of_two(3.0, 0.5, 2.0, 1e-10), 2);
        assert_eq!(arc_of_two(0.1, 0.5, 2.0, 1e-10), 2);
    }

    #[test]
    fn the_arcs_of_four_parameters_are_five_thru_eight() {
        let r = [0.5, 1.5, 3.5, 5.5];
        let mut seen: Vec<i32> = [0.1, 1.0, 2.0, 4.0, 6.0]
            .iter()
            .map(|&t| arc_of_four(t, r, 1e-10))
            .collect();
        seen.sort_unstable();
        seen.dedup();
        assert!(seen.iter().all(|x| (5..=8).contains(x)), "{seen:?}");
    }

    #[test]
    fn the_cusps_take_the_parameters_between_them() {
        let mut values = [0.0; 8];
        let mut order = [0; 4];
        // (v·l)·s = 1 with v = 0.5, l = 2, and s = 1: pow(1, 2/3) = 1, thus φ = acos(√((1 − 4)/(1 − 4))) = 0.
        merge_cusps(&[1.0, 4.0], 0.5, 2.0, 1.0, 1e-10, &mut values, &mut order);
        assert_eq!(values[..6], [0.0, 1.0, PI, PI, 4.0, TAU]);
        assert_eq!(order[..2], [1, 4]);
    }
}
