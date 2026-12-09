//! The measured circle root of a constraint with a help point (task G.7, part d):
//! `DCM2_dimension_data::measured_circle_root(g1, g2, second)` (0x2b7070, notes section 100.5) when an end has a help
//! object, with `DCM2_dim_end::dm_help_point(hp)` (0x38c0c0), the turning points of `DCM2_gm_turning_point`
//! (0x5cf0e0), and `non_minimum_distance_root` (0x2b5db0).
//!
//! The function reads the geometry in the present view, as the constructions do. Each branch that no scenario reaches
//! stops with the name of its original.

use d3u::geom::Vec2;

use crate::branch::jbe;
use crate::construct::bond::BondGlobals;
use crate::construct::ellipse::{
    ellipse_circle_turning_point, help_parameter_of_vector, help_parameter_point, parameter_end_help_point,
    plain_end_help_point,
};
use crate::construct::geometry::{BondGeometry, ViewContext};
use crate::measure::correct_points::hp_ref_vector;
use crate::measure::dimension_points::{
    HelpVector, circle_near_point, gm_near_point, gm_near_point_with_globals, gm_projected_point,
};
use crate::measure::roots::CircleRoot;
use crate::model::dimension::DimensionData;
use crate::model::help_parameter::HelpParameter;
use crate::model::help_vector::VectorEnd;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::system::compute::ln_projected_point;

/// The type bits of the geometries with a radius: the circle (2) and the fixed-radius circle (12).
const RADIUS_TYPE_BITS: u32 = 0x404;

/// Stop for a branch that no scenario reaches yet.
fn not_ported(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) comes with task {task}")
}

/// Return `true` for an ellipse or an offset of an ellipse (the types 3 and 19): the curves of
/// [`measured_curve_circle_root`] that take the help points and the turning point of an ellipse. O(1).
fn is_ellipse_class(kind: GeometryKind) -> bool {
    matches!(kind, GeometryKind::ELLIPSE | GeometryKind::OFFSET_ELLIPSE)
}

/// Return `true` if the geometry has a radius: a type bit of 0x404.
fn has_radius(g: &BondGeometry) -> bool {
    g.type_bit() & RADIUS_TYPE_BITS != 0
}

/// Return `true` for a circle or a fixed-radius circle.
fn is_circle(g: &BondGeometry) -> bool {
    matches!(g.kind, GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE)
}

/// `DCM2_dim_end::dm_help_point(hp)` (0x38c0c0) for an end with a help vector on the geometry `g`. The result is the
/// help point `hp` of the caller. The original gives 1. O(1).
///
/// 1. v is `vector(true)` (slot 3) of the help vector of the end, in the present state.
/// 2. The manager globals byte +34 is 0 (the constructor writes 0, and the port has no write of it). Thus:
///    - In a state that is not 0, T is the transform of `g` (`DCM2_geometry::transform`). If T is not the identity to
///      E (manager globals +104) and Lg (the g2 globals +88 of `g`), v becomes `T.apply(v, E)` (0xb18cd0, at
///      0x38c31d).
///    - The projection of v onto `g` (`DCM2_gm_projected_point`) replaces v, unless the projection fails.
/// 3. `hp.new_vector(v)` (slot 7).
///
/// `DCM2_dim_end::dm_help_point(g, hp)` (0x38c340) has the same steps for a help vector.
///
/// # Panics
///
/// For the panics of [`gm_projected_point`].
#[must_use]
pub fn vector_end_help_point(end: &VectorEnd, g: &BondGeometry, globals: &BondGlobals) -> HelpVector {
    let view = &globals.view;
    let mut v = end.vector(view.state, true);
    if view.state.0 != 0 {
        let t = g.transform(view);
        if !t.am_i_identity(globals.epsilon, globals.accuracy) {
            v = t.apply_with_tolerance(v, globals.epsilon);
        }
    }
    let (p, failed) = gm_projected_point(v, g, globals);
    if !failed {
        v = p;
    }
    let mut hp = HelpVector::default();
    hp.new_vector(v);
    hp
}

/// The help point of the end `i` of the dimension data on the geometry `g`, and the result of
/// `DCM2_dim_end::dm_help_point(hp)` (0x38c0c0): `true` for an end with a help object. O(1).
///
/// An end with a help vector gives [`vector_end_help_point`]. An end with no help object gives the value of `g`
/// ([`plain_end_help_point`]) and `false`.
///
/// # Panics
///
/// For an end with a help parameter (the ellipse path of 0x38c0c0, `dimension_parameter`, task B.3), and for the
/// panics of the two functions.
fn end_help_point(data: &DimensionData, i: usize, g: &BondGeometry, globals: &BondGlobals) -> (HelpVector, bool) {
    if let Some(end) = data.vectors[i] {
        return (vector_end_help_point(&end, g, globals), true);
    }
    if data.parameters[i].is_some() {
        not_ported("the help parameter of DCM2_dim_end::dm_help_point", 0x38_c0c0, "B.3");
    }
    (plain_end_help_point(data, i == 0, g, &globals.view), false)
}

/// The turning point of a circle and a point with help points: the case of a point of `circle_turning_point(circle,
/// hc, point, hp, out_c, out_p, nr)` (0x5ce3b0, the decompiled lines 273 to 301). h is `hc.vector(true)`, the only
/// read of the two input help points. `h_circle` and `h_point` are the outputs `out_c` and `out_p`. O(1).
///
/// With c the centre (slot 53): `h_point` gets the point (slot 50), and p is `h_point.vector(true)`. With r the radius
/// (slot 54), s = c + r·`D3U_normalise(p − c)` and m = 2c − s. `h_circle` gets m if |s − h| > |m − h|, else s (a NaN
/// gives s).
///
/// `DCM2_gm_turning_point(point, …)` goes to `point_turning_point` (0x5cf2e0), which calls `DCM2_gm_turning_point`
/// again with the circle first. Thus the two orders give this function. The function does not change the `nr_info`.
fn circle_point_turning_point(
    circle: &BondGeometry,
    h: Vec2,
    point: &BondGeometry,
    h_circle: &mut HelpVector,
    h_point: &mut HelpVector,
    view: &ViewContext,
) {
    let c = circle.value(view);
    h_point.new_vector(point.value(view));
    let p = h_point.vector(view.state, true);
    let u = (p - c).normalised();
    let s = c + u * circle.radius(view);
    let m = c * 2.0 - s;
    h_circle.new_vector(if (s - h).length() > (m - h).length() { m } else { s });
}

/// The turning point of a circle and a line with help points: the case of a line of `circle_turning_point(circle,
/// hc, line, hl, out_c, out_l, nr)` (0x5ce3b0, the decompiled lines 87 to 132). h is `hc.vector(true)`, the only read
/// of the two input help points. `h_circle` and `h_line` are the outputs `out_c` and `out_l`. O(1).
///
/// With c the centre (slot 53), d the direction of the line (slot 52 with `true` and `true`), b its base point (slot
/// 51), and r the radius (slot 54):
///
/// - If |(c − b) × d| > L (`comisd` with `ja`): `h_line` gets the projection of c onto the line
///   (`DCM2_ln_projected_point`), and s = c + r·`D3U_normalise(h_line.vector(true) − c)`.
/// - Else (the line goes through c, or a NaN): `h_line` gets c, and s = (d.y, −d.x)·r + c.
///
/// Then m = 2c − s, and `h_circle` gets m if |s − h| > |m − h|, else s. The function does not change the `nr_info`.
/// `DCM2_gm_turning_point(line, …)` (the case 1 of 0x5cf0e0) calls `DCM2_gm_turning_point` again with the circle first,
/// thus the two orders give this function.
fn circle_line_turning_point(
    circle: &BondGeometry,
    h: Vec2,
    line: &BondGeometry,
    h_circle: &mut HelpVector,
    h_line: &mut HelpVector,
    view: &ViewContext,
    linear: f64,
) {
    let c = circle.value(view);
    let d = line.line_direction(view, true, true);
    let b = line.line_base_point(view);
    let s = if (c - b).cross(d).abs() > linear {
        h_line.new_vector(ln_projected_point(c, line, view));
        let u = (h_line.vector(view.state, true) - c).normalised();
        c + u * circle.radius(view)
    } else {
        h_line.new_vector(c);
        let r = circle.radius(view);
        Vec2::new(d.y, -d.x) * r + c
    };
    let m = c * 2.0 - s;
    h_circle.new_vector(if (s - h).length() > (m - h).length() { m } else { s });
}

/// The factor of the angle test of the turning point of two circles (`qword_B99A28` at 0x5cefb8, the bits
/// 0x3fe69fbe76c8b439).
const ANGLE_FACTOR: f64 = 0.707;

/// The point of a circle with the centre `c` and the radius `r` in the direction of `v` from `c`, for two concentric
/// circles of `circle_turning_point` (0x5ce6eb thru 0x5ce98e). O(1).
///
/// With d = `D3U_normalise(v − c)` and k = (h − c) · (v − c): the point is c + r·d for k > 0, c + (0.0·r)·d for
/// k = 0, and c − r·d for k < 0 or a NaN (`comisd` with `jnb`).
fn concentric_point(c: Vec2, r: f64, v: Vec2, h: Vec2) -> Vec2 {
    let d = (v - c).normalised();
    let k = (h - c).dot(v - c);
    let r = if k >= 0.0 {
        if k <= 0.0 { r * 0.0 } else { r }
    } else {
        -r
    };
    c + d * r
}

/// The turning point of two circles with help points: the case of a circle of `circle_turning_point(c1, hc1, c2, hc2,
/// out1, out2, nr)` (0x5ce3b0, the decompiled lines 133 to 267). `h1` and `h2` are the vectors of the input help points
/// (slot 3 with `true`). `flip` is option 17401 (`FCIRCLE_HELPPTS_55078`). O(1).
///
/// With c1 and c2 the centres (slot 53) and r1 and r2 the radii (slot 54), read before the first write:
///
/// 1. If L ≤ |c2 − c1| (`comisd` with `jbe`, thus a NaN also takes this branch): s1 on the circle 1 and t2 on the
///    circle 2 are the near points of the two circles (`circle_near_point(&t2, c2, c1)`, 0x5cdca0). Else (two
///    concentric circles, 0x5ce6eb) v is h2 if r1 ≤ r2 (`jbe`, also for a NaN), else h1. Then s1 and t2 are the points
///    of [`concentric_point`] with v.
/// 2. m1 = 2c1 − s1. `out1` gets m1 if |s1 − h1| > |m1 − h1|, else s1. m2 = 2c2 − t2. `out2` gets m2 if
///    |t2 − h2| > |m2 − h2|, else t2. A NaN gives s1 and t2.
/// 3. The function stops without `flip`, or if r2 ≤ L. With a = h1 − c1 and b = h2 − c2, it also stops if L > |a|,
///    if L > |b|, or if |a · b| ≤ |b|·(|a|·0.707).
/// 4. Else p and q are the vectors of `out1` and `out2` less c1 and c2. If a · b > 0 and p · q > 0 do not agree,
///    `out2` gets the other choice: t2 if |t2 − h2| > |m2 − h2|, else m2 (a NaN gives m2).
///
/// The function does not change the `nr_info`. Measured with `gdb` in `x2_comsol_circles`: each of the two-circle
/// calls takes the branch 1, option 17401 is 1, the step 3 does not stop, and the two signs agree.
#[allow(clippy::too_many_arguments)]
fn two_circle_turning_point(
    g1: &BondGeometry,
    h1: Vec2,
    g2: &BondGeometry,
    h2: Vec2,
    out1: &mut HelpVector,
    out2: &mut HelpVector,
    view: &ViewContext,
    linear: f64,
    flip: bool,
) {
    let (c1, c2) = (g1.value(view), g2.value(view));
    let (r1, r2) = (g1.radius(view), g2.radius(view));
    let (s1, t2) = if jbe(linear, (c2 - c1).length()) {
        let (s1, t2, _) = circle_near_point(g2, g1, view, linear);
        (s1, t2)
    } else {
        // The concentric branch (0x5ce6eb): the help point of the larger circle (h1 for r1 > r2, else h2, `jbe`)
        // gives the direction of the two points.
        let v = if jbe(r1, r2) { h2 } else { h1 };
        (concentric_point(c1, r1, v, h1), concentric_point(c2, r2, v, h2))
    };
    let m1 = c1 * 2.0 - s1;
    out1.new_vector(if (s1 - h1).length() > (m1 - h1).length() {
        m1
    } else {
        s1
    });
    let m2 = c2 * 2.0 - t2;
    out2.new_vector(if (t2 - h2).length() > (m2 - h2).length() {
        m2
    } else {
        t2
    });
    if !flip || jbe(r2, linear) {
        return;
    }
    let (a, b) = (h1 - c1, h2 - c2);
    let (la, lb) = (a.length(), b.length());
    if linear > la || !jbe(linear, lb) {
        return;
    }
    if jbe(a.dot(b).abs(), lb * (la * ANGLE_FACTOR)) {
        return;
    }
    let p = out1.vector(view.state, true) - c1;
    let q = out2.vector(view.state, true) - c2;
    if (a.dot(b) > 0.0) != (p.dot(q) > 0.0) {
        // The second write (0x5cf079) takes the other choice of step 2: t2 if |t2 − h2| > |m2 − h2|, else m2.
        out2.new_vector(if (t2 - h2).length() > (m2 - h2).length() {
            t2
        } else {
            m2
        });
    }
}

/// `DCM2_gm_turning_point(g1, h1, g2, h2, out1, out2, nr)` (0x5cf0e0): the turning point reads the input help points
/// `h1` and `h2` and writes the outputs `out1` and `out2` with `new_vector`. The measured circle root gives the same
/// help points as the inputs and the outputs, and `DCM2_get_dimension_points` (0x38dea0) gives new help points as
/// the inputs. The result of the original is 1 for each pair that the port has. `linear` is L, and `flip` is option
/// 17401 (`FCIRCLE_HELPPTS_55078`), which only two circles read. O(1).
///
/// The types 2 and 12 at g1 go to `circle_turning_point(g1, h1, g2, h2, out1, out2)`, which gives two circles to
/// [`two_circle_turning_point`] in this order.
///
/// # Panics
///
/// For each pair that is not a point, a line, or a circle with a circle: the curves (tasks B.3 and B.4). Also for the
/// panics of [`two_circle_turning_point`].
#[allow(clippy::too_many_arguments)]
pub(crate) fn help_turning_point(
    g1: &BondGeometry,
    h1: &HelpVector,
    g2: &BondGeometry,
    h2: &HelpVector,
    out1: &mut HelpVector,
    out2: &mut HelpVector,
    view: &ViewContext,
    linear: f64,
    flip: bool,
) {
    let (v1, v2) = (h1.vector(view.state, true), h2.vector(view.state, true));
    if g1.kind == GeometryKind::POINT && is_circle(g2) {
        circle_point_turning_point(g2, v2, g1, out2, out1, view);
    } else if is_circle(g1) && g2.kind == GeometryKind::POINT {
        circle_point_turning_point(g1, v1, g2, out1, out2, view);
    } else if g1.kind == GeometryKind::LINE && is_circle(g2) {
        circle_line_turning_point(g2, v2, g1, out2, out1, view, linear);
    } else if is_circle(g1) && g2.kind == GeometryKind::LINE {
        circle_line_turning_point(g1, v1, g2, out1, out2, view, linear);
    } else if is_circle(g1) && is_circle(g2) {
        two_circle_turning_point(g1, v1, g2, v2, out1, out2, view, linear, flip);
    } else {
        panic!(
            "DCM2_gm_turning_point (0x5cf0e0) with help points of the geometry types {} and {} comes with task G.7",
            g1.kind.0, g2.kind.0
        );
    }
}

/// The root of a measure with a help point: `non_minimum_distance_root(t1, t2, p1, p2, L, Lg, ref)` (0x2b5db0, notes
/// section 100.5). O(1).
///
/// A null `ref` becomes [`hp_ref_vector`]`(t1, t2, p1, p2, L, Lg)`. Each pair gives a code `8·[L > |v|] | [v·ref > k]`:
/// v = t1 − p1 and v = t2 − p2 with k = −L, and v = p1 − p2 with k = L. The root is
/// `code1 + 2·code2 + 64 + 4·code3`. Each compare is `comisd` with `setnbe` or `cmova`: a NaN gives 0.
#[must_use]
pub fn non_minimum_distance_root(
    t1: Vec2,
    t2: Vec2,
    p1: Vec2,
    p2: Vec2,
    linear: f64,
    accuracy: f64,
    reference: Option<Vec2>,
) -> CircleRoot {
    let r = reference.unwrap_or_else(|| hp_ref_vector(t1, t2, p1, p2, linear, accuracy));
    let code = |v: Vec2, k: f64| (8 * i32::from(linear > v.length())) | i32::from(v.dot(r) > k);
    CircleRoot(code(t1 - p1, -linear) + 2 * code(t2 - p2, -linear) + 64 + 4 * code(p1 - p2, linear))
}

/// The measured root of two geometries with a help object at an end: `DCM2_dimension_data::measured_circle_root(g1,
/// g2, second)` (0x2b7070). `data` is the dimension data, and `second` selects the end +40 for g1 (E1) and the end
/// +32 for g2 (E2). O(1).
///
/// R1 and R2 tell if g1 and g2 have a radius. With neither, the result is 0. Else:
///
/// 1. p1 and p2 are the values (slot 169). h1 and h2 are the stack help points of E1 and E2 (`dm_help_point`: an end
///    with a help vector gives [`vector_end_help_point`], and an end with no help object gives the value of the
///    geometry). An end with a help object gives p = h.vector(true).
/// 2. A geometry with a radius gives its radius r and its centre p (slots 54 and 53). A geometry with no radius gives
///    r = 0.
/// 3. With a help point only at E2: p1 = `DCM2_gm_projected_point(p2, g1)` goes into h1. With a help point only at
///    E1: p2 = `DCM2_gm_projected_point(p1, g2)` goes into h2. With neither: the near points `DCM2_gm_near_point(g2,
///    g1)` go into h1 and h2.
/// 4. The turning point of g1 and g2 (`DCM2_gm_turning_point`) writes h1 and h2. t1 and t2 are their vectors, and they
///    replace p1 and p2 of a geometry with no radius.
/// 5. For a TANGENT, an end with no radius does not count as an end with a help point.
/// 6. With no help point that counts: [`CircleRoot::minimum_distance`] of |p1 − p2|, r1, r2, and L. Else
///    [`non_minimum_distance_root`] of t1, t2, p1, p2, L, and Lg, with no reference vector.
///
/// The `nr_info` of the turning point has the solver 0 (`DCM2_nr_info(this, 0, null, null)`, 0x74c350). With the
/// solver 0, `hit_maximum` (0x74c620) and `hit_minimum` (0x74c4a0) give `false` for each geometry, thus the
/// reference vector of step 6 is always null.
///
/// # Panics
///
/// For an end with a help parameter (the ellipse path of 0x38c0c0, task B.3), for the turning points of the curves
/// and for the two branches of two circles that no scenario reaches (`DCM2_gm_turning_point`, 0x5cf0e0), and for the
/// panics of [`vector_end_help_point`], [`gm_projected_point`], and [`gm_near_point`].
#[must_use]
pub fn measured_circle_root_with_help(
    g1: &BondGeometry,
    g2: &BondGeometry,
    data: &DimensionData,
    second: bool,
    globals: &BondGlobals,
) -> CircleRoot {
    let (radius1, radius2) = (has_radius(g1), has_radius(g2));
    if !radius1 && !radius2 {
        return CircleRoot(0);
    }
    let view = &globals.view;
    let state = view.state;
    let mut p1 = g1.value(view);
    let mut p2 = g2.value(view);
    let (e1, e2) = (usize::from(second), usize::from(!second));
    let (mut h1, mut help1) = end_help_point(data, e1, g1, globals);
    if help1 {
        p1 = h1.vector(state, true);
    }
    let r1 = if radius1 {
        p1 = g1.value(view);
        g1.radius(view)
    } else {
        0.0
    };
    let (mut h2, mut help2) = end_help_point(data, e2, g2, globals);
    if help2 {
        p2 = h2.vector(state, true);
    }
    let r2 = if radius2 {
        p2 = g2.value(view);
        g2.radius(view)
    } else {
        0.0
    };
    match (help1, help2) {
        (false, true) => {
            p1 = gm_projected_point(p2, g1, globals).0;
            h1.new_vector(p1);
        }
        (true, false) => {
            p2 = gm_projected_point(p1, g2, globals).0;
            h2.new_vector(p2);
        }
        (false, false) => {
            let (on1, on2, _) = gm_near_point_with_globals(g2, g1, globals.linear, globals);
            h1.new_vector(on1);
            h2.new_vector(on2);
        }
        (true, true) => {}
    }
    let (in1, in2) = (h1, h2);
    help_turning_point(
        g1,
        &in1,
        g2,
        &in2,
        &mut h1,
        &mut h2,
        view,
        globals.linear,
        globals.circle_help_points,
    );
    let (t1, t2) = (h1.vector(state, true), h2.vector(state, true));
    if !radius1 {
        p1 = t1;
    }
    if !radius2 {
        p2 = t2;
    }
    if data.kind == ConstraintKind::TANGENT {
        help1 &= radius1;
        help2 &= radius2;
    }
    if !help1 && !help2 {
        return CircleRoot::minimum_distance((p1 - p2).length(), r1, r2, globals.linear);
    }
    non_minimum_distance_root(t1, t2, p1, p2, globals.linear, globals.accuracy, None)
}

/// The measured root of a curve (an ellipse with no extension, an offset ellipse, which takes the path of an ellipse
/// with the turning point of its base, a spline, a parametric curve of the application, a conic, which is a
/// `DCM2_parametric` with the alias 3 and takes the path of a spline, or an offset of one of the last three, which
/// also has the alias 3 and takes the path of a spline with the evaluator of the offset) and
/// a circle (the type 2 or 12), in the two orders: `DCM2_dimension_data::measured_circle_root(g1, g2, second)` (0x2b7070). `data` is the dimension data,
/// and `second` selects the end +40 for g1 (E1) and the end +32 for g2 (E2). O(k) in the iterations of the
/// projections and of the near point.
///
/// The steps are the steps of [`measured_circle_root_with_help`], with a help parameter at the end of the curve:
///
/// 1. p1 and p2 are the values (slot 169). The help point of the curve end is `DCM2_help_point(curve, false)`, and
///    `DCM2_dim_end::dm_help_point` (0x38c0c0) writes it. The alias of the two curves (slot 3) is 3, thus an end with
///    a help object gets `new_parameter` of the dimension parameter of the end and the result 1 (the result 1 also
///    for an end that is not locked): `parameter_end_help_point` for an ellipse, and `spline_end_help_point` in the
///    limits of a spline or a parametric curve. With a help object, p of the
///    curve is `vector(true)` of the help parameter. The circle end gets its help vector, and p of the circle is its
///    centre, with the radius r. The curve has r = 0.
/// 2. With a help object only at one end, the other end gets the projection (`DCM2_gm_projected_point`) of p of the
///    end with the help object, into p and into its help point (the projection onto a spline fails and gives (0, 0)).
///    With no help object, the near points (`DCM2_gm_near_point(g2, g1)`) go into the two help points. `new_vector` of
///    the help parameter writes [`help_parameter_of_vector`], which does not change the help parameter of a spline.
/// 3. `DCM2_gm_turning_point` with the same help points as the inputs and the outputs (`curve_circle_turning_point`).
///    A circle first goes to `circle_turning_point` (0x5ce3b0), which reads the centre of the circle (slot 53) and
///    then calls `DCM2_gm_turning_point` again with the curve first.
/// 4. p of the curve becomes `vector(true)` of its help parameter. For a TANGENT, the curve end does not count as an
///    end with a help object. With no end that counts: [`CircleRoot::minimum_distance`] of |p1 − p2|, r1, r2, and L.
///    Else [`non_minimum_distance_root`]. The reference vector is `hp_ref_vector(t, t, p1, p2, L, Lg)` with t of the
///    curve if the `nr_info` of the turning point of a spline hits a limit of the spline (`hit_maximum` or
///    `hit_minimum`), else null (the `nr_info` of the solver 0 of an ellipse has no hit).
///
/// # Panics
///
/// If the pair is not one of these curves and a circle, for a curve end with a help vector (task G.7), and for the
/// panics of the projections, of the near point, and of the turning points.
#[must_use]
pub fn measured_curve_circle_root(
    g1: &BondGeometry,
    g2: &BondGeometry,
    data: &DimensionData,
    second: bool,
    globals: &BondGlobals,
) -> CircleRoot {
    let is_curve = |g: &BondGeometry| is_ellipse_class(g.kind) || crate::construct::spline_root::in_relax_mask(g.kind);
    let ellipse_first = is_curve(g1);
    let (ellipse, circle) = if ellipse_first { (g1, g2) } else { (g2, g1) };
    assert!(
        is_curve(ellipse) && is_circle(circle) && has_radius(circle),
        "measured_circle_root (0x2b7070) of the geometry types {} and {} is not the pair of a curve and a circle",
        g1.kind.0,
        g2.kind.0
    );
    let spline = !is_ellipse_class(ellipse.kind);
    let view = &globals.view;
    let state = view.state;
    let mut p1 = g1.value(view);
    let mut p2 = g2.value(view);
    let (e1, e2) = (usize::from(second), usize::from(!second));
    let (ie, ic) = if ellipse_first { (e1, e2) } else { (e2, e1) };
    let mut he = HelpParameter::new(false);
    let mut hc = HelpVector::default();
    let (mut help_e, mut help_c) = (false, false);
    let (mut pe, mut pc, mut rc) = (Vec2::ZERO, Vec2::ZERO, 0.0);
    for i in [e1, e2] {
        if i == ie {
            help_e = data.help_points[ie] || data.parameters[ie].is_some();
            assert!(
                data.vectors[ie].is_none(),
                "dm_help_point (0x38c0c0) of a curve end with a help vector comes with task G.7"
            );
            if spline {
                // The alias (slot 3) of a spline is also 3: an end with a help object gets the dimension parameter,
                // and an end with no help object calls `new_vector`, which does not change a help parameter of a
                // spline (0x61a140).
                if help_e {
                    let limits = ellipse.spline_limits();
                    crate::construct::spline_root::spline_end_help_point(data, ie == 0, &mut he, limits, globals);
                }
            } else {
                parameter_end_help_point(data, ie == 0, &mut he, globals);
            }
            pe = if help_e {
                curve_help_point(ellipse, &he, view)
            } else if ellipse_first {
                p1
            } else {
                p2
            };
        } else {
            (hc, help_c) = end_help_point(data, ic, circle, globals);
            rc = circle.radius(view);
            pc = circle.value(view);
        }
    }
    match (help_e, help_c) {
        (false, true) => {
            pe = gm_projected_point(pc, ellipse, globals).0;
            he.base = help_parameter_of_vector(ellipse, pe, globals).unwrap_or(he.base);
        }
        (true, false) => {
            pc = gm_projected_point(pe, circle, globals).0;
            hc.new_vector(pc);
        }
        (false, false) => {
            let (on1, on2, _) = gm_near_point_with_globals(g2, g1, globals.linear, globals);
            let (on_e, on_c) = if ellipse_first { (on1, on2) } else { (on2, on1) };
            he.base = help_parameter_of_vector(ellipse, on_e, globals).unwrap_or(he.base);
            hc.new_vector(on_c);
        }
        (true, true) => {}
    }
    if !ellipse_first {
        let _ = circle.value(view);
    }
    let in_c = hc;
    let nr = curve_circle_turning_point(ellipse, &mut he, circle, &in_c, &mut hc, globals);
    let (te, tc) = (curve_help_point(ellipse, &he, view), hc.vector(state, true));
    pe = te;
    if data.kind == ConstraintKind::TANGENT {
        help_e = false;
    }
    let (t1, t2, r1, r2) = if ellipse_first {
        (p1, p2) = (pe, pc);
        (te, tc, 0.0, rc)
    } else {
        (p1, p2) = (pc, pe);
        (tc, te, rc, 0.0)
    };
    if !help_e && !help_c {
        return CircleRoot::minimum_distance((p1 - p2).length(), r1, r2, globals.linear);
    }
    // `hit_maximum` and `hit_minimum` of g1, then of g2: only the curve can hit a limit, because a circle has none of
    // the type bits 0xF0078 and is not the geometry +32 of the `nr_info`.
    let hit = nr.is_some_and(|nr| {
        let limits = ellipse.spline_limits();
        // The parametric accuracy (slot 187) of a parametric curve of the application is the accuracy of the curve.
        // Slot 187 of an offset curve (`DCM2_offset_curve::parametric_accuracy`, 0x5d6c90) is slot 187 of its base.
        let own = if crate::construct::spline_root::is_offset_curve(ellipse.kind) {
            ellipse.offset_base()
        } else {
            *ellipse
        };
        let accuracy = if own.kind == GeometryKind::PARAMETRIC {
            own.parametric_curve().curve.accuracy
        } else {
            limits.accuracy(globals.epsilon)
        };
        nr.hit_maximum(limits, accuracy) || nr.hit_minimum(limits, accuracy)
    });
    let reference = hit.then(|| hp_ref_vector(te, te, p1, p2, globals.linear, globals.accuracy));
    non_minimum_distance_root(t1, t2, p1, p2, globals.linear, globals.accuracy, reference)
}

/// `vector(true)` of the help parameter of a curve: [`help_parameter_point`] of an ellipse or of an offset of an
/// ellipse, or [`crate::construct::spline_root::help_parameter_point`] of a spline or a parametric curve. O(p²) in the
/// degree of a spline.
fn curve_help_point(curve: &BondGeometry, help: &HelpParameter, view: &ViewContext) -> Vec2 {
    if !is_ellipse_class(curve.kind) {
        crate::construct::spline_root::help_parameter_point(curve, help, view)
    } else {
        help_parameter_point(curve, help, view)
    }
}

/// `DCM2_gm_turning_point(curve, hc, circle, hk, hc, hk, nr)` (0x5cf0e0) of a curve and a circle, with the same help
/// points as the inputs and the outputs. The result is the `nr_info` of the turning point of a spline or a parametric
/// curve, or `None` for an ellipse (`DCM2_ellipse_turning_point` does not write the `nr_info`, which keeps the solver
/// 0). O(k) in the iterations of the projection.
///
/// - An ellipse: [`ellipse_circle_turning_point`]. It reads the input help parameter before it writes it.
/// - An offset of an ellipse with no extension: `DCM2_offset_ellipse_turning_point` (0x5dab60) gives
///   `DCM2_ellipse_turning_point` of its base ellipse (slot 114) with the same help points, thus the same function on
///   the base.
/// - A spline or a parametric curve: `DCM2_parametric_turning_point` (0x781de0) with
///   [`crate::construct::spline_root::parametric_circle_turning_point`] from `parameter(true)` of the help parameter.
///   A success writes `new_parameter(t)` and the point of the circle. The `nr_info` of the projection goes into the
///   `nr_info` of the caller, also for a failure.
fn curve_circle_turning_point(
    curve: &BondGeometry,
    help: &mut HelpParameter,
    circle: &BondGeometry,
    hk: &HelpVector,
    hk_out: &mut HelpVector,
    globals: &BondGlobals,
) -> Option<crate::numeric::fixed_hp::NrInfo> {
    if curve.kind == GeometryKind::ELLIPSE {
        let input = *help;
        ellipse_circle_turning_point(curve, &input, circle, hk, help, hk_out, globals);
        return None;
    }
    if curve.kind == GeometryKind::OFFSET_ELLIPSE {
        // `DCM2_offset_ellipse_turning_point` (0x5dab60): with no extension of the offset and of its base, the turning
        // point of the base ellipse (slot 114) with the help points of the offset.
        let input = *help;
        ellipse_circle_turning_point(&curve.offset_base(), &input, circle, hk, help, hk_out, globals);
        return None;
    }
    let t0 = help.parameter(globals.view.state, true);
    let (out, info) = crate::construct::spline_root::parametric_circle_turning_point(curve, t0, circle, hk, globals, 0);
    if let Some((t, q)) = out {
        help.new_parameter(t, curve.spline_limits(), globals.epsilon);
        hk_out.new_vector(q);
    }
    Some(crate::numeric::fixed_hp::NrInfo::of_solve(info))
}

/// The paths of `DCM2_dm_like_minimum_distance(g1, g2, root, data)` (0x391440) of a pair with a circle.
enum LikePath {
    /// The result, without the help points
    Result(bool),
    /// Two circles (the types 2 and 2): the help points and the turning point (the decompiled label 27)
    HelpPoints,
    /// An ellipse and a circle of the type 2, in the two orders: the label 27 with a help parameter on the ellipse
    EllipseHelpPoints,
}

/// The tests of `DCM2_dm_like_minimum_distance(g1, g2, root, data)` (0x391440) before the help points, for a pair with
/// a circle (the type 2 or 12) at an end. O(1).
///
/// 1. A minimum-distance root (`DCM2_dm_is_min_dist_root`, bit 6 clear) gives `true`.
/// 2. With t1 and t2 the types of g1 and g2: the larger type (t1 if they are equal) is 2, and the other type is 1 or
///    less (an unsigned compare). This selects the sign test (the decompiled lines 193 to 220). Then, with the signs
///    (s1, s2, s3) of the root (`DCM2_dm_circle_signs`): a circle g1 gives s1 + s3 = 0 if t2 is not 2, else `false`. A
///    g1 that is not a circle gives s2 = s3.
/// 3. Else the larger type 2 (thus two circles of the type 2) goes to the help points.
///
/// An ellipse at an end has no extension (slots 108 and 109, `parametric_lower_extension` and
/// `parametric_upper_extension`, are null in the port), thus it keeps the type 3. An ellipse and a circle of the type 2
/// go to the label 27 in the two orders ([`LikePath::EllipseHelpPoints`]). An ellipse and a fixed-radius circle (12)
/// give the type 12 − 2 = 10 at the label 10, which gives `false`.
///
/// The label 10 (a larger type that is not 2 or 3, after the subtraction of 2 more than 1) gives `false` for each
/// pair with a circle: the other type must be 1 or less, thus the larger type is 12, and the type bit of 12 (0x400)
/// has no bit of 0xD0070. Thus the help points and the turning point of that label do not run.
fn circle_like_path(g1: &BondGeometry, g2: &BondGeometry, root: CircleRoot) -> LikePath {
    if root.is_minimum_distance() {
        return LikePath::Result(true);
    }
    let (t1, t2) = (g1.kind.0, g2.kind.0);
    if t1 == 3 || t2 == 3 {
        let circle = if t1 == 3 { t2 } else { t1 };
        return if circle == 2 {
            LikePath::EllipseHelpPoints
        } else {
            LikePath::Result(false)
        };
    }
    let low = |t: i32| u32::try_from(t).is_ok_and(|t| t <= 1);
    let (larger, other_low) = if t2 > t1 { (t2, low(t1)) } else { (t1, low(t2)) };
    if larger != 2 {
        return LikePath::Result(false);
    }
    if !other_low {
        return LikePath::HelpPoints;
    }
    let [s1, s2, s3] = root.signs();
    LikePath::Result(if t1 == 2 { t2 != 2 && s1 + s3 == 0 } else { s2 == s3 })
}

/// `DCM2_dm_like_minimum_distance(g1, g2, root, data)` (0x391440) of a pair with a circle (the type 2 or 12) at an
/// end, without the dimension data: the old form of [`circle_like_minimum_distance_with_help`]. O(1).
///
/// # Panics
///
/// As [`circle_like_minimum_distance_with_help`], and for two circles, which need the help points of the data.
#[must_use]
pub fn circle_like_minimum_distance(g1: &BondGeometry, g2: &BondGeometry, root: CircleRoot) -> bool {
    match circle_like_path(g1, g2, root) {
        LikePath::Result(like) => like,
        LikePath::HelpPoints | LikePath::EllipseHelpPoints => not_ported(
            "the help points of DCM2_dm_like_minimum_distance with a circle",
            0x39_1440,
            "G.7",
        ),
    }
}

/// `DCM2_dm_like_minimum_distance(g1, g2, root, data)` (0x391440) of a pair with a circle (the type 2 or 12) at an
/// end. The result is `true` if the root measures as a minimum distance. O(1).
///
/// The tests before the help points (`circle_like_path`) come first:
///
/// - A minimum-distance root (`DCM2_dm_is_min_dist_root`, bit 6 clear) gives `true`.
/// - With t1 and t2 the types of g1 and g2: the larger type (t1 if they are equal) is 2, and the other type is 1 or
///   less (an unsigned compare). This selects the sign test of the root (the decompiled lines 193 to 220), as
///   [`circle_like_minimum_distance`] does.
///
/// Two circles of the type 2 then go to the decompiled label 27:
///
/// 1. h1 and h2 are the help points of the end +32 on g1 and of the end +40 on g2 (`DCM2_dim_end::dm_help_point`,
///    0x38c0c0).
/// 2. n1 on g1 and n2 on g2 are the near points (`DCM2_gm_near_point(&n2, g2, g1, &failed)`, 0x5ccef0). A failure gives
///    `false`.
/// 3. The turning point of g1 and g2 (`DCM2_gm_turning_point`) reads h1 and h2 and writes them again.
/// 4. If L ≤ |c1 − c2| (the values of slot 169, `comisd` with `jbe`): the result is `true` if L > |n1 − h1| and
///    L > |n2 − h2|, thus if the two help points are at the near points. A NaN gives `false`.
/// 5. Else (concentric, 0x391846): the result is `true` if L > ||n1 − n2| − |h1 − h2||.
///
/// An ellipse and a circle of the type 2 take the same label with a help parameter on the ellipse
/// (`ellipse_circle_like_minimum_distance`).
///
/// Measured with `gdb` in `x2_comsol_circles`: each of the nine calls of two circles (the root 70) takes the step 4,
/// with |n2 − h2| = 0, and gives `true`.
///
/// # Panics
///
/// For the panics of [`vector_end_help_point`], [`gm_near_point`], and the turning points.
#[must_use]
pub fn circle_like_minimum_distance_with_help(
    g1: &BondGeometry,
    g2: &BondGeometry,
    root: CircleRoot,
    data: &DimensionData,
    globals: &BondGlobals,
) -> bool {
    match circle_like_path(g1, g2, root) {
        LikePath::Result(like) => like,
        LikePath::HelpPoints => two_circles_like_minimum_distance(g1, g2, data, globals),
        LikePath::EllipseHelpPoints => ellipse_circle_like_minimum_distance(g1, g2, data, globals),
    }
}

/// The compares of the decompiled label 27 of `DCM2_dm_like_minimum_distance` (0x391440) after a turning point with
/// the result 1: c1 and c2 are the values of g1 and g2 (slot 169, `true`), n1 and n2 the near points, and h1 and h2
/// the vectors (`vector(true)`) of the help points after the turning point. O(1).
///
/// - L ≤ |c1 − c2| (`comisd` with `jbe`): `true` if L > |n1 − h1| and L > |n2 − h2|.
/// - Else (concentric geometries, 0x391846): `true` if L > ||n1 − n2| − |h1 − h2|| (`fabs`, a NaN gives `false`).
fn like_minimum_distance_compare(linear: f64, c: [Vec2; 2], n: [Vec2; 2], h: [Vec2; 2]) -> bool {
    if !jbe(linear, (c[0] - c[1]).length()) {
        return linear > ((n[0] - n[1]).length() - (h[0] - h[1]).length()).abs();
    }
    if jbe(linear, (n[0] - h[0]).length()) {
        return false;
    }
    !jbe(linear, (n[1] - h[1]).length())
}

/// The decompiled label 27 of `DCM2_dm_like_minimum_distance(g1, g2, root, data)` (0x391440) for an ellipse with no
/// extension and a circle of the type 2, in the two orders. O(k) in the iterations of the projections and of the near
/// point.
///
/// 1. `DCM2_help_point(g, false)` of each end, then `DCM2_dim_end::dm_help_point` of the end +32 on g1 and of the
///    end +40 on g2: `parameter_end_help_point` for the ellipse, the help vector of the circle.
/// 2. The near points `DCM2_gm_near_point(&n2, g2, g1, &failed)`. A failure gives `false`.
/// 3. `DCM2_gm_turning_point(g1, h1, g2, h2, h1, h2, null)`: a circle g1 first reads its centre
///    (`circle_turning_point`, 0x5ce3b0), and then the ellipse goes first (`DCM2_ellipse_turning_point`, 0x446fb0,
///    with the result 1).
/// 4. The compares of [`like_minimum_distance_compare`], with the values read in the order g2, g1.
///
/// # Panics
///
/// For an ellipse end with a help vector (task G.7), and for the panics of the near point and the turning point.
fn ellipse_circle_like_minimum_distance(
    g1: &BondGeometry,
    g2: &BondGeometry,
    data: &DimensionData,
    globals: &BondGlobals,
) -> bool {
    let view = &globals.view;
    let ellipse_first = g1.kind == GeometryKind::ELLIPSE;
    let (ellipse, circle) = if ellipse_first { (g1, g2) } else { (g2, g1) };
    let ie = usize::from(!ellipse_first);
    let mut he = HelpParameter::new(false);
    let mut hc = HelpVector::default();
    for i in [0, 1] {
        if i == ie {
            assert!(
                data.vectors[ie].is_none(),
                "dm_help_point (0x38c0c0) of an ellipse end with a help vector comes with task G.7"
            );
            let _ = parameter_end_help_point(data, i == 0, &mut he, globals);
        } else {
            hc = end_help_point(data, i, circle, globals).0;
        }
    }
    let (n1, n2, failed) = gm_near_point_with_globals(g2, g1, globals.linear, globals);
    if failed {
        return false;
    }
    if !ellipse_first {
        let _ = circle.value(view);
    }
    let in_c = hc;
    let _ = curve_circle_turning_point(ellipse, &mut he, circle, &in_c, &mut hc, globals);
    let c2 = g2.value(view);
    let c1 = g1.value(view);
    let (pe, pc) = (curve_help_point(ellipse, &he, view), hc.vector(view.state, true));
    let h = if ellipse_first { [pe, pc] } else { [pc, pe] };
    like_minimum_distance_compare(globals.linear, [c1, c2], [n1, n2], h)
}

/// The decompiled label 27 of `DCM2_dm_like_minimum_distance` (0x3916f0 thru 0x391a91) for two circles: refer to
/// [`circle_like_minimum_distance_with_help`]. O(1).
fn two_circles_like_minimum_distance(
    g1: &BondGeometry,
    g2: &BondGeometry,
    data: &DimensionData,
    globals: &BondGlobals,
) -> bool {
    let (view, linear) = (&globals.view, globals.linear);
    let (mut h1, _) = end_help_point(data, 0, g1, globals);
    let (mut h2, _) = end_help_point(data, 1, g2, globals);
    let (n1, n2, failed) = gm_near_point(g2, g1, view, linear);
    if failed {
        return false;
    }
    let (in1, in2) = (h1, h2);
    help_turning_point(
        g1,
        &in1,
        g2,
        &in2,
        &mut h1,
        &mut h2,
        view,
        linear,
        globals.circle_help_points,
    );
    let c2 = g2.value(view);
    let c1 = g1.value(view);
    let h = [h1.vector(view.state, true), h2.vector(view.state, true)];
    like_minimum_distance_compare(linear, [c1, c2], [n1, n2], h)
}

#[cfg(test)]
mod tests;
