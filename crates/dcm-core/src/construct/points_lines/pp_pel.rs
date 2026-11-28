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
use crate::construct::bond::BondData;
use crate::construct::ellipse::{ellipse_circle_turning_point, ellipse_point_turning_point};
use crate::measure::dimension_points::HelpVector;
use crate::model::help_parameter::{HelpParameter, ParametricLimits, map_to_period};
use crate::model::kinds::GeometryKind;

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
/// for an ellipse) of `parameter(true)`. O(1).
///
/// # Panics
///
/// For a bond with no dimension data (the original reads a null end), and for an end with no help parameter
/// (`dm_get_parameters` or `DCM2_ellipse_near_point`, task B.3).
fn parametric_dimension_point_f(b: &BondData) -> f64 {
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
    e.help.parameter(b.globals.view.state, true)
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
    let t = map_to_period(parametric_dimension_point_f(b), g.epsilon, TAU, 0.0);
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
