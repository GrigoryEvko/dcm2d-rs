//! The second derivatives of a `DCM2_parametric_row` (vtable 0xdeb0a0), which `minimise` and
//! `second_order_subdiagram_diagnostics` read through slot 288 (`write_2nd_derivatives`, 0x706f30):
//!
//! - [`dm_parametric_2nd_derivatives`] (0x3c5a70): the dimension row (the component 0).
//! - [`dm_parameter_2nd_derivatives`] (0x3cadc0): the row of a help parameter (the components 1 and 2).
//!
//! Each function gives three 7 × 7 blocks: (g1, g1), (g2, g2), and (g1, g2). The rows and the columns are the
//! components of the numeric geometries, and the component [`parameter_component`] of a parametric geometry holds
//! its help parameter. A function writes the upper triangle of each diagonal block, then copies it to the lower
//! triangle.
//!
//! The port has the cases of a parametric geometry with a point (or a circle) and with a line, in the two orders of
//! the dimension row (refer to each function). The cases of two parametric geometries stop by name.

use d3u::geom::Vec2;
use dcm_matrix::Matrix;

use super::{Class, CurveData, ParametricEnd, class, div, perp, point_value, radii_derivatives};

/// The side of the three blocks of `DCM2_parametric_row::write_2nd_derivatives` (0x706f30): 7.
pub const PARAMETRIC_BLOCK: usize = 7;

/// `CSWTCH_260` (0xb8f220): the component of the help parameter for the types 4 to 21.
const PARAMETER_COMPONENTS: [usize; 18] = [3, 3, 3, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 4, 6, 4, 4];

/// `DCM2_parameter_component(type)` (0x3c5a50): the component of the help parameter of a numeric geometry of the
/// type `kind` in a block. The types 4 to 21 read `CSWTCH_260` (3 for a spline), and each other type (an ellipse,
/// for example) gives 5. O(1).
#[must_use]
pub fn parameter_component(kind: i32) -> usize {
    // `kind − 4` as an unsigned number: a type less than 4 is more than 17.
    usize::try_from(kind.wrapping_sub(4))
        .ok()
        .and_then(|i| PARAMETER_COMPONENTS.get(i).copied())
        .unwrap_or(5)
}

/// The unit tangent T, its derivative T′, and its second derivative T″ of
/// `DCM2_parametric_derivatives(g, curve, &P, &P′, &P″, &T, &T′, &T″)` (0x77c850), with P‴ the third derivative of
/// the curve at t. O(1).
///
/// w = √(P′·P′). If w < `zero` (`cmpltsd` and `blendvpd`, thus a NaN stays), w becomes 1.0. T and T′ are those of
/// [`CurveData::tangents`]. T″ = ((P‴ − (2(T·P″))·T′) − ((T·P‴ + T′·P″)·T))/w. `zero` is 10ε of the manager globals
/// of the geometry (+104).
#[must_use]
pub fn tangent_derivatives(curve: &CurveData, zero: f64, third: Vec2) -> [Vec2; 3] {
    let length = d3u::maths::sqrt(curve.first.dot(curve.first));
    let w = if length < zero { 1.0 } else { length };
    let tangent = div(curve.first, w);
    let k = tangent.dot(curve.second);
    let turn = div(curve.second - tangent * k, w);
    let along = tangent * (tangent.dot(third) + turn.dot(curve.second));
    let twice = tangent.dot(curve.second);
    let across = turn * (twice + twice);
    [tangent, turn, div((third - across) - along, w)]
}

/// `DCM2_ellipse_radii_2nd_derivatives(g, t, &o₁, …, &o₁₀)` (0x441600) of a plain ellipse (the type 3): the eight
/// outputs o₁ thru o₈ that the parametric second derivatives read. `None` for a geometry that is not an ellipse.
/// O(1).
///
/// With d the direction, e = −(d.y, −d.x), a and b the radii (the slots 56 to 58 of the ellipse, as in
/// [`radii_derivatives`]), (s, c) = `sincos(t)`, x = ((a·a)·s)·s + ((b·b)·c)·c, and q = √x: if 10ε > q, the
/// outputs are (0, 0). Else, with P′ = ((−a)·d)·s + (b·e)·c, a² − b² = δ, x·q = y, and x·y = z:
///
/// - o₁ = ((s·s)·((((3a)·d)·s − (b·e)·c) + (((s·s)·(3a²))·P′)/x))/y.
/// - o₂ = ((c·c)·(((a·d)·s − ((3b)·e)·c) + ((3b²·(c·c))·P′)/x))/y.
/// - o₃ = ((c·s)·(((b·d)·c − (a·e)·s) + ((c·((3b·a)·s))·P′)/x))/y.
/// - o₄ = (((((−d)·c)/q + ((4a² − b²)·(s·s)·c)·d/y) + ((s·s − 2c·c)·(a·b)·s)·e/y) − ((3a²·δ·(s·s)·(s·s)·c)·d)/z)
///   + ((δ·(b·3a)·(s·s)·s·(c·c))·e)/z.
/// - o₅ = (((((−e)·s)/q + ((c·c − 2s·s)·(a·b)·c)·d/y) + ((4b² − a²)·s·(c·c))·e/y) − ((3b·a·δ·(s·s)·c·(c·c))·d)/z)
///   + ((3b²·δ·s·(c·c)·(c·c))·e)/z.
/// - o₆, o₇, and o₈ are (0, 0): only the offset ellipse (the type 19) writes them.
///
/// # Panics
///
/// For an offset ellipse (the type 19, slot 129 of the offset), and for an end with no ellipse value.
#[must_use]
pub fn radii_2nd_derivatives(end: &ParametricEnd, t: f64, zero: f64) -> Option<[Vec2; 8]> {
    if end.kind & !0x10 != 3 {
        return None;
    }
    assert!(
        end.kind != 19,
        "the offset ellipse of DCM2_ellipse_radii_2nd_derivatives (0x441600) comes with task N.3"
    );
    let crate::model::geometry::GeometryValue::Ellipse {
        direction: d,
        major_radius: a,
        minor_radius: b,
        ..
    } = end.value
    else {
        panic!("DCM2_ellipse_radii_2nd_derivatives (0x441600) of a geometry with no ellipse value")
    };
    let mut out = [Vec2::ZERO; 8];
    let (s, c) = d3u::maths::sincos(t);
    let e = -perp(d);
    let (a2, b2) = (a * a, b * b);
    let x = (((a * a) * s) * s) + (((b * b) * c) * c);
    let q = d3u::maths::sqrt(x);
    // `comisd 10ε, q` with `jbe` to the computation (0x441865): a NaN q computes.
    if !crate::branch::jbe(zero, q) {
        return Some(out);
    }
    let delta = a2 - b2;
    let y = x * q;
    let cc = c * c;
    let ss = s * s;
    let tangent = (d * -a) * s + (e * b) * c;
    let first = |k: f64, v: Vec2, scale: f64| div((v + div(tangent * k, x)) * scale, y);
    out[0] = first((s * s) * (3.0 * a2), ((d * (3.0 * a)) * s) - ((e * b) * c), s * s);
    out[1] = first((3.0 * b2) * (c * c), ((d * a) * s) - ((e * (3.0 * b)) * c), c * c);
    let ab3 = (3.0 * b) * a;
    out[2] = first(c * (ab3 * s), ((d * b) * c) - ((e * a) * s), c * s);
    let z = x * (x * q);
    let major = {
        let v59 = div(e * ((((delta * (b * (3.0 * a))) * ss) * s) * cc), z);
        let v56 = div(d * (((((3.0 * a2) * delta) * ss) * ss) * c), z);
        let v53 = div(e * (((ss - (cc + cc)) * (a * b)) * s), y);
        let v50 = div(d * (((a2 * 4.0 - b2) * ss) * c), y);
        let v48 = div((-d) * c, q);
        (((v48 + v50) + v53) - v56) + v59
    };
    let minor = {
        let v59 = div(e * (((((3.0 * b2) * delta) * s) * cc) * cc), z);
        let v56 = div(d * ((((ab3 * delta) * ss) * c) * cc), z);
        let v53 = div(e * (((b2 * 4.0 - a2) * s) * cc), y);
        let v50 = div(d * (((cc - (ss + ss)) * (a * b)) * c), y);
        let v48 = div((-e) * s, q);
        (((v48 + v50) + v53) - v56) + v59
    };
    out[3] = major;
    out[4] = minor;
    Some(out)
}

/// The help parameter of one end of a parametric row, as the second derivatives read it.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct SecondEnd<'a> {
    /// The numeric geometry
    pub end: &'a ParametricEnd,
    /// `pt_on_curve` of the help parameter
    pub curve: &'a CurveData,
    /// The byte +24 of the numeric parameter: the parameter is locked at a discontinuity
    pub locked: bool,
}

/// The three zero blocks of a parametric row.
fn blocks() -> [Matrix; 3] {
    [(); 3].map(|()| Matrix::zeros(PARAMETRIC_BLOCK, PARAMETRIC_BLOCK))
}

/// Write `value` at the row `i` and the column `j` of `m`. O(1).
fn put(m: &mut Matrix, i: usize, j: usize, value: f64) {
    *m.get_mut(i, j).expect("the entry is in the block") = value;
}

/// The value at the row `i` and the column `j` of `m`. O(1).
fn at(m: &Matrix, i: usize, j: usize) -> f64 {
    m.get(i, j).expect("the entry is in the block")
}

/// `matrix::operator*=(double)`: each entry times `f`, also the zeros. O(entries).
fn scale(m: &mut Matrix, f: f64) {
    for x in m.as_column_major_mut() {
        *x *= f;
    }
}

/// The last loop of the two functions: for each column c from 1 to n − 1, the rows r < c of the column go to the
/// row c, thus M(c, r) = M(r, c). O(n²).
fn symmetrise(m: &mut Matrix, n: usize) {
    for c in 1..n {
        for r in 0..c {
            put(m, c, r, at(m, r, c));
        }
    }
}

/// `DCM2_derivatives::dm_parametric_2nd_derivatives(ng1, ng2, c1, c2, p1, p2, data, A, B, C)` (0x3c5a70): the
/// blocks [A (g1, g1), B (g2, g2), C (g1, g2)] of the dimension row of a parametric row. `data_root` is `root(1)` of
/// the dimension data, `zero` is 10ε (+104 of the globals of the geometry), and `third(i)` gives P‴ of the curve of
/// the end i (refer to [`tangent_derivatives`]). O(1).
///
/// The sign σ is −1 for the data root 2, else 1. The port has these branches:
///
/// - A point or a circle g1 (the decompiled lines 1441 thru 1677): `point_parametric_2nd_derivatives`.
/// - A parametric g1 and a point or a circle g2 (the lines 1080 thru 1311): `parametric_point_2nd_derivatives`.
/// - A parametric g1 and a line g2 (the lines 1312 thru 1439): `parametric_line_2nd_derivatives`.
/// - A line g1 (the lines 1678 thru 1792): `line_parametric_2nd_derivatives`.
/// - A parametric g1 and a g2 of a different type gives the zero blocks.
///
/// # Panics
///
/// For two parametric ends (the decompiled lines 334 thru 1079), task N.3, and for the panics of the branches.
#[must_use]
pub fn dm_parametric_2nd_derivatives(
    first: SecondEnd<'_>,
    second: SecondEnd<'_>,
    data_root: i32,
    zero: f64,
    third: impl FnOnce(usize) -> Vec2,
) -> [Matrix; 3] {
    let sigma = if data_root == 2 { -1.0 } else { 1.0 };
    match (class(first.end.kind), class(second.end.kind)) {
        (Class::Point, _) => point_parametric_2nd_derivatives(first, second, sigma, zero, || third(1)),
        (Class::Parametric, Class::Point) => parametric_point_2nd_derivatives(first, second, sigma, zero, || third(0)),
        (Class::Parametric, Class::Line) => parametric_line_2nd_derivatives(first, second, sigma),
        (Class::Parametric, Class::Parametric) => {
            panic!("the branch of two parametric ends of dm_parametric_2nd_derivatives (0x3c5a70) comes with task N.3")
        }
        (Class::Line, _) => line_parametric_2nd_derivatives(first, second, sigma),
        _ => blocks(),
    }
}

/// The branch of a line g1 of [`dm_parametric_2nd_derivatives`] (the decompiled lines 1678 thru 1792): the mirror of
/// [`parametric_line_2nd_derivatives`], with the curve block in B and the rows of C for the line. The function does
/// not read the locks or the type of g2. O(1).
///
/// With d the direction of the line (slot 52), n(x) = (x.y, −x.x), r₁ the reference point and L₁ the angle scale of
/// the line, P, P′, P″ the curve data of g2, r₂ its reference point, L₂ its angle scale, and k =
/// [`parameter_component`] of g2:
///
/// 1. A(1, 1) = ((−(P − r₁))·n(d))/(L₁·L₁), B(2, 2) = (n(P − r₂)·d)/(L₂·L₂), C(1, 0) = d.x/L₁, C(1, 1) = d.y/L₁,
///    C(1, 2) = (n(P − r₂)·d)/(L₂·L₁), B(k, k) = P″·n(d), C(1, k) = (P′·d)/L₁, and B(2, k) = (P′·d)/L₂.
/// 2. An ellipse g2 (the type 3 or 19): with Pa and Pb of [`radii_derivatives`], the direction e and the radii a and
///    b of the ellipse, (s, c) = `sincos(t)` of its parameter, Va = (−(a·e))·s, and Vb = ((−b)·n(e))·c: C(1, 3) =
///    (Pa·d)/L₁, B(2, 3) = (Pa·d)/L₂, B(3, k) = Va·n(d), C(1, 4) = (Pb·d)/L₁, B(2, 4) = (Pb·d)/L₂, and B(4, k) =
///    Vb·n(d).
/// 3. A, B, and C get the factor σ (also the zeros).
/// 4. A gets its lower triangle for the side 2, and B for the side k + 1.
///
/// # Panics
///
/// For an offset ellipse g2 (the type 19, `offset_parent` of the offset), and for the panics of
/// [`radii_derivatives`].
fn line_parametric_2nd_derivatives(first: SecondEnd<'_>, second: SecondEnd<'_>, sigma: f64) -> [Matrix; 3] {
    let mut m = blocks();
    let e = second.end;
    let curve = second.curve;
    let (_, d) = super::line_value(first.end);
    let nd = perp(d);
    let (r1, r2) = (first.end.reference, e.reference);
    let (l1, l2) = (first.end.angle_scale, e.angle_scale);
    let k = parameter_component(e.kind);
    let [a, b, c] = &mut m;
    put(a, 1, 1, (-(curve.point - r1)).dot(nd) / (l1 * l1));
    put(b, 2, 2, perp(curve.point - r2).dot(d) / (l2 * l2));
    put(c, 1, 0, d.x / l1);
    put(c, 1, 1, d.y / l1);
    put(c, 1, 2, perp(curve.point - r2).dot(d) / (l2 * l1));
    put(b, k, k, curve.second.dot(nd));
    put(c, 1, k, curve.first.dot(d) / l1);
    put(b, 2, k, curve.first.dot(d) / l2);
    if e.kind & !0x10 == 3 {
        assert!(
            e.kind != 19,
            "offset_parent (slot 114) of an offset ellipse in dm_parametric_2nd_derivatives (0x3c5a70) comes with \
             task N.3"
        );
        let (s, cs) = d3u::maths::sincos(curve.t);
        let crate::model::geometry::GeometryValue::Ellipse {
            direction: de,
            major_radius: ra,
            minor_radius: rb,
            ..
        } = e.value
        else {
            panic!("DCM2_ellipse_vector_a (0x43fab0) of a geometry with no ellipse value")
        };
        let r = radii_derivatives(e, curve.t).expect("an ellipse has radii derivatives");
        let va = (-(de * ra)) * s;
        let vb = (perp(de) * -rb) * cs;
        put(c, 1, 3, r.point_major.dot(d) / l1);
        put(b, 2, 3, r.point_major.dot(d) / l2);
        put(b, 3, k, va.dot(nd));
        put(c, 1, 4, r.point_minor.dot(d) / l1);
        put(b, 2, 4, r.point_minor.dot(d) / l2);
        put(b, 4, k, vb.dot(nd));
    }
    scale(a, sigma);
    scale(b, sigma);
    scale(c, sigma);
    symmetrise(a, 2);
    symmetrise(b, k + 1);
    m
}

/// The branch of a parametric g1 and a point or a circle g2 of [`dm_parametric_2nd_derivatives`] (the decompiled
/// lines 1080 thru 1311): the mirror of [`point_parametric_2nd_derivatives`], with the curve block in A. `third`
/// gives P‴ of the curve of g1. O(1).
///
/// With q the point of g2 (slot 169), P, P′ the curve data of g1, r its reference point, L its angle scale, k =
/// [`parameter_component`] of g1, v = q − P, and w = q − r:
///
/// 1. A locked help parameter of g1: with l² = v·v and l = √l², a short v (10ε > l) gives the zero blocks at once.
///    Else, with m = P − r: B(0, 0) = (1 − v.x·v.x/l²)/l, B(0, 1) = ((−v.y)·v.x)/(l²·l), B(1, 1) = (1 −
///    v.y·v.y/l²)/l, the same three entries in A, A(0, 2) = −((v.y − w.y) − (v.x·(w × v))/l²)/(L·l), A(1, 2) = −((w.x
///    − v.x) − (v.y·(w × v))/l²)/(L·l), A(2, 2) = (w·m − (w × m)²/l²)/((L·l)·L). C(0, 0), C(1, 0), C(0, 1), and C(1,
///    1) are −A of the symmetric entries, C(2, 0) = −A(0, 2), and C(2, 1) = −A(1, 2). T, T′, and P′ stay (0, 0).
/// 2. Else, with T, T′, and T″ of [`tangent_derivatives`] and n(x) = (x.y, −x.x): A(0, 2) = T.x/L, A(1, 2) = T.y/L,
///    A(2, 2) = ((−w)·n(T))/(L·L), C(2, 0) = (−T.x)/L, C(2, 1) = (−T.y)/L, C(k, j) = n(T′)ⱼ, A(j, k) = −C(k, j), A(2,
///    k) = ((−w)·T′)/L, and A(k, k) = v·n(T″) − P′·n(T′).
/// 3. An ellipse g1 (the type 3 or 19): as step 3 of [`point_parametric_2nd_derivatives`], with A for B and the
///    transpose of C.
/// 4. Without the lock, C and B (not A) get the factor σ (also the zeros).
/// 5. A gets its lower triangle for the side k + 1, and B for the side 2.
///
/// # Panics
///
/// For the panics of [`radii_derivatives`] and [`radii_2nd_derivatives`].
fn parametric_point_2nd_derivatives(
    first: SecondEnd<'_>,
    second: SecondEnd<'_>,
    sigma: f64,
    zero: f64,
    third: impl FnOnce() -> Vec2,
) -> [Matrix; 3] {
    let mut m = blocks();
    let e = first.end;
    let curve = first.curve;
    let l1 = e.angle_scale;
    let k = parameter_component(e.kind);
    let q = point_value(second.end);
    let v = q - curve.point;
    let w = q - e.reference;
    let mut tangent = Vec2::ZERO;
    let mut turn = Vec2::ZERO;
    let [a, b, c] = &mut m;
    if first.locked {
        let l2v = v.dot(v);
        let l = d3u::maths::sqrt(l2v);
        if zero > l {
            return m;
        }
        let r = curve.point - e.reference;
        let wr = w.cross(r);
        put(b, 0, 0, (1.0 - v.x * v.x / l2v) / l);
        put(b, 0, 1, (-v.y) * v.x / (l2v * l));
        put(b, 1, 1, (1.0 - v.y * v.y / l2v) / l);
        for (i, j) in [(0, 0), (0, 1), (1, 1)] {
            put(a, i, j, at(b, i, j));
        }
        let wv = w.cross(v);
        put(a, 0, 2, -((v.y - w.y) - v.x * wv / l2v) / (l1 * l));
        put(a, 1, 2, -((w.x - v.x) - v.y * wv / l2v) / (l1 * l));
        put(a, 2, 2, (w.dot(r) - wr * wr / l2v) / (l1 * l * l1));
        for (i, j, ai, aj) in [
            (0, 0, 0, 0),
            (1, 0, 0, 1),
            (0, 1, 0, 1),
            (1, 1, 1, 1),
            (2, 0, 0, 2),
            (2, 1, 1, 2),
        ] {
            put(c, i, j, -at(a, ai, aj));
        }
    } else {
        let [t, t1, t2] = tangent_derivatives(curve, zero, third());
        (tangent, turn) = (t, t1);
        put(a, 0, 2, t.x / l1);
        put(a, 1, 2, t.y / l1);
        put(a, 2, 2, (-w).dot(perp(t)) / (l1 * l1));
        put(c, 2, 0, -t.x / l1);
        put(c, 2, 1, -t.y / l1);
        let n1 = perp(t1);
        put(c, k, 0, n1.x);
        put(c, k, 1, n1.y);
        put(a, 0, k, -n1.x);
        put(a, 1, k, -n1.y);
        put(a, 2, k, (-w).dot(t1) / l1);
        put(a, k, k, v.dot(perp(t2)) - curve.first.dot(n1));
    }
    if e.kind & !0x10 == 3 {
        let r = radii_derivatives(e, curve.t).expect("an ellipse has radii derivatives");
        let o = radii_2nd_derivatives(e, curve.t, zero).expect("an ellipse has radii second derivatives");
        let (pa, ta, pb, tb) = (r.point_major, r.tangent_major, r.point_minor, r.tangent_minor);
        for (row, tv) in [(3, ta), (4, tb)] {
            let n = perp(tv);
            put(c, row, 0, n.x);
            put(c, row, 1, n.y);
            put(a, 0, row, -n.x);
            put(a, 1, row, -n.y);
            put(a, 2, row, (-w).dot(tv) / l1);
        }
        put(a, 3, 3, v.cross(o[0]) - (o[5].cross(tangent) + (pa * 2.0).cross(ta)));
        put(
            a,
            3,
            4,
            v.cross(o[2]) + (((-pa).cross(tb) - o[7].cross(tangent)) - pb.cross(ta)),
        );
        put(a, 4, 4, v.cross(o[1]) - ((pb * 2.0).cross(tb) + o[6].cross(tangent)));
        put(a, 3, k, v.cross(o[3]) + (-pa).cross(turn));
        put(a, 4, k, v.cross(o[4]) + (-pb).cross(turn));
    }
    if !first.locked {
        scale(c, sigma);
        scale(b, sigma);
    }
    symmetrise(a, k + 1);
    symmetrise(b, 2);
    m
}

/// The branch of a parametric g1 and a line g2 of [`dm_parametric_2nd_derivatives`] (the decompiled lines 1312 thru
/// 1439). The function does not read the locks. O(1).
///
/// With d the direction of the line (slot 52), n(x) = (x.y, −x.x), r₂ the reference point and L₂ the angle scale of
/// the line, P, P′, P″ the curve data of g1, r₁ its reference point, L₁ its angle scale, and k =
/// [`parameter_component`] of g1:
///
/// 1. B(1, 1) = ((−(P − r₂))·n(d))/(L₂·L₂), A(2, 2) = (n(P − r₁)·d)/(L₁·L₁), C(0, 1) = d.x/L₂, C(1, 1) = d.y/L₂,
///    C(2, 1) = (n(P − r₁)·d)/(L₁·L₂), A(k, k) = P″·n(d), C(k, 1) = (P′·d)/L₂, and A(2, k) = (P′·d)/L₁.
/// 2. An ellipse g1 (the type 3 or 19): with Pa and Pb of [`radii_derivatives`], the direction e and the radii a and
///    b of the ellipse (`offset_parent`, slot 114, is the ellipse itself), (s, c) = `sincos(t)` of its parameter, Va
///    = (−(a·e))·s, and Vb = ((−b)·n(e))·c: C(3, 1) = (Pa·d)/L₂, A(2, 3) = (Pa·d)/L₁, A(3, k) = Va·n(d), C(4, 1) =
///    (Pb·d)/L₂, A(2, 4) = (Pb·d)/L₁, and A(4, k) = Vb·n(d).
/// 3. A, B, and C get the factor σ (also the zeros).
/// 4. A gets its lower triangle for the side k + 1, and B for the side 2.
///
/// `DCM2_parametric_derivatives` of the original also computes T, T′, and T″ (with P‴), which the branch does not
/// read. Thus the port does not compute them.
///
/// # Panics
///
/// For an offset ellipse g1 (the type 19, `offset_parent` of the offset), and for the panics of
/// [`radii_derivatives`].
fn parametric_line_2nd_derivatives(first: SecondEnd<'_>, second: SecondEnd<'_>, sigma: f64) -> [Matrix; 3] {
    let mut m = blocks();
    let e = first.end;
    let curve = first.curve;
    let (_, d) = super::line_value(second.end);
    let nd = perp(d);
    let (r1, r2) = (e.reference, second.end.reference);
    let (l1, l2) = (e.angle_scale, second.end.angle_scale);
    let k = parameter_component(e.kind);
    let [a, b, c] = &mut m;
    put(b, 1, 1, (-(curve.point - r2)).dot(nd) / (l2 * l2));
    put(a, 2, 2, perp(curve.point - r1).dot(d) / (l1 * l1));
    put(c, 0, 1, d.x / l2);
    put(c, 1, 1, d.y / l2);
    put(c, 2, 1, perp(curve.point - r1).dot(d) / (l1 * l2));
    put(a, k, k, curve.second.dot(nd));
    put(c, k, 1, curve.first.dot(d) / l2);
    put(a, 2, k, curve.first.dot(d) / l1);
    if e.kind & !0x10 == 3 {
        assert!(
            e.kind != 19,
            "offset_parent (slot 114) of an offset ellipse in dm_parametric_2nd_derivatives (0x3c5a70) comes with \
             task N.3"
        );
        let (s, cs) = d3u::maths::sincos(curve.t);
        let crate::model::geometry::GeometryValue::Ellipse {
            direction: de,
            major_radius: ra,
            minor_radius: rb,
            ..
        } = e.value
        else {
            panic!("DCM2_ellipse_vector_a (0x43fab0) of a geometry with no ellipse value")
        };
        let r = radii_derivatives(e, curve.t).expect("an ellipse has radii derivatives");
        let va = (-(de * ra)) * s;
        let vb = (perp(de) * -rb) * cs;
        put(c, 3, 1, r.point_major.dot(d) / l2);
        put(a, 2, 3, r.point_major.dot(d) / l1);
        put(a, 3, k, va.dot(nd));
        put(c, 4, 1, r.point_minor.dot(d) / l2);
        put(a, 2, 4, r.point_minor.dot(d) / l1);
        put(a, 4, k, vb.dot(nd));
    }
    scale(a, sigma);
    scale(b, sigma);
    scale(c, sigma);
    symmetrise(a, k + 1);
    symmetrise(b, 2);
    m
}

/// The branch of a point or a circle g1 of [`dm_parametric_2nd_derivatives`] (the decompiled lines 1441 thru 1677).
/// `third` gives P‴ of the curve of g2. O(1).
///
/// With p the point (slot 169), P, P′ the curve data of g2, r its reference point, L its angle scale, k =
/// [`parameter_component`] of g2, v = p − P, and w = p − r:
///
/// 1. A locked help parameter of g2: with l² = v·v and l = √l², a short v (10ε > l) gives the zero blocks at once.
///    Else, with m = P − r: A(0, 0) = (1 − v.x·v.x/l²)/l, A(0, 1) = ((−v.y)·v.x)/(l²·l), A(1, 1) = (1 −
///    v.y·v.y/l²)/l, the same three entries in B, B(0, 2) = −((v.y − w.y) − (v.x·(w × v))/l²)/(L·l), B(1, 2) = −((w.x
///    − v.x) − (v.y·(w × v))/l²)/(L·l), B(2, 2) = (w·m − (w × m)²/l²)/((L·l)·L), and C is −B for the entries (0, 0),
///    (0, 1), (1, 1), (0, 2), and (1, 2), with C(1, 0) = −B(0, 1). T, T′, and P′ stay (0, 0).
/// 2. Else, with T, T′, and T″ of [`tangent_derivatives`] and n(x) = (x.y, −x.x): B(0, 2) = T.x/L, B(1, 2) = T.y/L,
///    B(2, 2) = ((−w)·n(T))/(L·L), C(0, 2) = −T.x/L, C(1, 2) = −T.y/L, C(i, k) = n(T′)ᵢ, B(i, k) = −C(i, k), B(2, k)
///    = ((−w)·T′)/L, and B(k, k) = v·n(T″) − P′·n(T′).
/// 3. An ellipse g2 (the type 3 or 19): with (Pa, Ta, Pb, Tb) of [`radii_derivatives`] and o₁ thru o₈ of
///    [`radii_2nd_derivatives`] at the parameter of g2, and `×` the cross product: C(i, 3) = n(Ta)ᵢ, B(i, 3) =
///    −C(i, 3), B(2, 3) = ((−w)·Ta)/L, B(3, 3) = v × o₁ − (o₆ × T + (2·Pa) × Ta), the same for the column 4 with Tb,
///    B(3, 4) = v × o₃ + (((−Pa) × Tb − o₈ × T) − Pb × Ta), B(4, 4) = v × o₂ − ((2·Pb) × Tb + o₇ × T), B(3, k) = v ×
///    o₄ + (−Pa) × T′, and B(4, k) = v × o₅ + (−Pb) × T′.
/// 4. Without the lock, C and B get the factor σ (also the zeros).
/// 5. A gets its lower triangle for the side 2, and B for the side k + 1.
///
/// # Panics
///
/// For the panics of [`radii_derivatives`] and [`radii_2nd_derivatives`].
fn point_parametric_2nd_derivatives(
    first: SecondEnd<'_>,
    second: SecondEnd<'_>,
    sigma: f64,
    zero: f64,
    third: impl FnOnce() -> Vec2,
) -> [Matrix; 3] {
    let mut m = blocks();
    let e = second.end;
    let curve = second.curve;
    let l2 = e.angle_scale;
    let k = parameter_component(e.kind);
    let p = point_value(first.end);
    let v = p - curve.point;
    let w = p - e.reference;
    let mut tangent = Vec2::ZERO;
    let mut turn = Vec2::ZERO;
    let [a, b, c] = &mut m;
    if second.locked {
        let l2v = v.dot(v);
        let l = d3u::maths::sqrt(l2v);
        if zero > l {
            return m;
        }
        let r = curve.point - e.reference;
        let wr = w.cross(r);
        put(a, 0, 0, (1.0 - v.x * v.x / l2v) / l);
        put(a, 0, 1, (-v.y) * v.x / (l2v * l));
        put(a, 1, 1, (1.0 - v.y * v.y / l2v) / l);
        for (i, j) in [(0, 0), (0, 1), (1, 1)] {
            put(b, i, j, at(a, i, j));
        }
        let wv = w.cross(v);
        put(b, 0, 2, -((v.y - w.y) - v.x * wv / l2v) / (l2 * l));
        put(b, 1, 2, -((w.x - v.x) - v.y * wv / l2v) / (l2 * l));
        put(b, 2, 2, (w.dot(r) - wr * wr / l2v) / (l2 * l * l2));
        for (i, j) in [(0, 0), (0, 1), (1, 1), (0, 2), (1, 2)] {
            put(c, i, j, -at(b, i, j));
        }
        put(c, 1, 0, -at(b, 0, 1));
    } else {
        let [t, t1, t2] = tangent_derivatives(curve, zero, third());
        (tangent, turn) = (t, t1);
        put(b, 0, 2, t.x / l2);
        put(b, 1, 2, t.y / l2);
        put(b, 2, 2, (-w).dot(perp(t)) / (l2 * l2));
        put(c, 0, 2, -t.x / l2);
        put(c, 1, 2, -t.y / l2);
        let n1 = perp(t1);
        put(c, 0, k, n1.x);
        put(c, 1, k, n1.y);
        put(b, 0, k, -n1.x);
        put(b, 1, k, -n1.y);
        put(b, 2, k, (-w).dot(t1) / l2);
        put(b, k, k, v.dot(perp(t2)) - curve.first.dot(n1));
    }
    if e.kind & !0x10 == 3 {
        let r = radii_derivatives(e, curve.t).expect("an ellipse has radii derivatives");
        let o = radii_2nd_derivatives(e, curve.t, zero).expect("an ellipse has radii second derivatives");
        let (pa, ta, pb, tb) = (r.point_major, r.tangent_major, r.point_minor, r.tangent_minor);
        for (column, tv) in [(3, ta), (4, tb)] {
            let n = perp(tv);
            put(c, 0, column, n.x);
            put(c, 1, column, n.y);
            put(b, 0, column, -n.x);
            put(b, 1, column, -n.y);
            put(b, 2, column, (-w).dot(tv) / l2);
        }
        put(b, 3, 3, v.cross(o[0]) - (o[5].cross(tangent) + (pa * 2.0).cross(ta)));
        put(
            b,
            3,
            4,
            v.cross(o[2]) + (((-pa).cross(tb) - o[7].cross(tangent)) - pb.cross(ta)),
        );
        put(b, 4, 4, v.cross(o[1]) - ((pb * 2.0).cross(tb) + o[6].cross(tangent)));
        put(b, 3, k, v.cross(o[3]) + (-pa).cross(turn));
        put(b, 4, k, v.cross(o[4]) + (-pb).cross(turn));
    }
    if !second.locked {
        scale(c, sigma);
        scale(b, sigma);
    }
    symmetrise(a, 2);
    symmetrise(b, k + 1);
    m
}

/// `DCM2_derivatives::dm_parameter_2nd_derivatives(ng1, ng2, c1, c2, p1, p2, M₁, M₂, M₁₂, a10)` (0x3cadc0): the
/// blocks [M₁ (g1, g1), M₂ (g2, g2), M₁₂ (g1, g2)] of the row of the help parameter of the parametric end g1 (the foot
/// of the perpendicular from g2). `zero` is 10ε (+104 of the globals of the geometry), and `third` gives P‴ of the
/// curve of g1. O(1).
///
/// The port has the branch of a point or a circle g2 (the decompiled lines 865 thru 1057), which does not read the
/// locks or a10. With q the point (slot 169), P, P′, P″ the curve data of g1 with T, T′, and T″ of
/// [`tangent_derivatives`], r its reference point, L its angle scale, k = [`parameter_component`] of g1, v = q − P, w
/// = q − r, and n(x) = (x.y, −x.x):
///
/// 1. M₁(0, 2) = −n(T).x/L, M₁(1, 2) = −n(T).y/L, M₁(2, 2) = ((−w)·T)/(L·L), M₁(i, k) = −T′ᵢ, M₁(2, k) = (w·n(T′))/L,
///    and M₁(k, k) = (((−P″)·T) − (2·P′)·T′) − v·T″.
/// 2. M₁₂(2, j) = n(T)ⱼ/L and M₁₂(k, j) = T′ⱼ.
/// 3. An ellipse g1 (the type 3 or 19): with (Pa, Ta, Pb, Tb) of [`radii_derivatives`], o₁ thru o₈ of
///    [`radii_2nd_derivatives`], the direction d and the radii a and b of the ellipse, and (s, c) = (`sin`(t),
///    `cos`(t)) of its parameter t: Va = (−(a·d))·s and Vb = ((−b)·(d.y, −d.x))·c. M₁₂(3, j) = Taⱼ, M₁(i, 3) = −Taᵢ,
///    M₁(2, 3) = (w·n(Ta))/L, M₁(3, 3) = v·o₁ − (o₆·T + (2·Pa)·Ta), M₁(3, k) = v·o₄ + (((−Va)·T − Pa·T′) − P′·Ta),
///    M₁(3, 4) = v·o₃ + (((−Pa)·Tb − o₈·T) − Pb·Ta), the same for the row 4 with Tb, M₁(4, 4) = v·o₂ − ((2·Pb)·Tb +
///    o₇·T), and M₁(4, k) = v·o₅ + (((−Vb)·T − Pb·T′) − P′·Tb).
/// 4. M₁ gets its lower triangle for the side k + 1, and M₂ for the side 2. No block gets the angle scale.
///
/// A line g2 (the decompiled lines 736 thru 864) is `parameter_line_2nd_derivatives`, with `scale` the derivative
/// scale `*(*this + 8)`. Each other type of g2 gives the zero blocks.
///
/// # Panics
///
/// For a parametric g2 (the decompiled lines 195 thru 735), task N.3, and for the panics of [`radii_derivatives`]
/// and [`radii_2nd_derivatives`].
#[must_use]
pub fn dm_parameter_2nd_derivatives(
    first: SecondEnd<'_>,
    second: SecondEnd<'_>,
    zero: f64,
    scale: f64,
    third: impl FnOnce() -> Vec2,
) -> [Matrix; 3] {
    let mut m = blocks();
    match class(second.end.kind) {
        Class::Point => {}
        Class::Parametric => panic!(
            "the branch of a parametric second end of dm_parameter_2nd_derivatives (0x3cadc0) comes with task N.3"
        ),
        Class::Line => return parameter_line_2nd_derivatives(first, second, zero, scale, third),
        Class::Other => return m,
    }
    let e = first.end;
    let curve = first.curve;
    let k = parameter_component(e.kind);
    let q = point_value(second.end);
    let l = e.angle_scale;
    let [t, t1, t2] = tangent_derivatives(curve, zero, third());
    let v = q - curve.point;
    let w = q - e.reference;
    let nt = perp(t);
    let [m1, m2, m12] = &mut m;
    put(m1, 0, 2, -nt.x / l);
    put(m1, 1, 2, -nt.y / l);
    put(m1, 2, 2, (-w).dot(t) / (l * l));
    put(m1, 0, k, -t1.x);
    put(m1, 1, k, -t1.y);
    put(m1, 2, k, w.dot(perp(t1)) / l);
    let along = (-curve.second).dot(t) - (curve.first * 2.0).dot(t1);
    put(m1, k, k, along - v.dot(t2));
    put(m12, 2, 0, nt.x / l);
    put(m12, 2, 1, nt.y / l);
    put(m12, k, 0, t1.x);
    put(m12, k, 1, t1.y);
    if e.kind & !0x10 == 3 {
        let r = radii_derivatives(e, curve.t).expect("an ellipse has radii derivatives");
        let o = radii_2nd_derivatives(e, curve.t, zero).expect("an ellipse has radii second derivatives");
        let crate::model::geometry::GeometryValue::Ellipse {
            direction: d,
            major_radius: a,
            minor_radius: b,
            ..
        } = e.value
        else {
            panic!("DCM2_ellipse_vector_a (0x43fab0) of a geometry with no ellipse value")
        };
        let va = (-(d * a)) * d3u::maths::sin(curve.t);
        let vb = (perp(d) * -b) * d3u::maths::cos(curve.t);
        let (pa, ta, pb, tb) = (r.point_major, r.tangent_major, r.point_minor, r.tangent_minor);
        for (row, tv) in [(3, ta), (4, tb)] {
            put(m12, row, 0, tv.x);
            put(m12, row, 1, tv.y);
            put(m1, 0, row, -tv.x);
            put(m1, 1, row, -tv.y);
            put(m1, 2, row, w.dot(perp(tv)) / l);
        }
        put(m1, 3, 3, v.dot(o[0]) - (o[5].dot(t) + (pa * 2.0).dot(ta)));
        put(
            m1,
            3,
            k,
            v.dot(o[3]) + (((-va).dot(t) - pa.dot(t1)) - curve.first.dot(ta)),
        );
        put(m1, 3, 4, v.dot(o[2]) + (((-pa).dot(tb) - o[7].dot(t)) - pb.dot(ta)));
        put(m1, 4, 4, v.dot(o[1]) - ((pb * 2.0).dot(tb) + o[6].dot(t)));
        put(
            m1,
            4,
            k,
            v.dot(o[4]) + (((-vb).dot(t) - pb.dot(t1)) - curve.first.dot(tb)),
        );
    }
    symmetrise(m1, k + 1);
    symmetrise(m2, 2);
    m
}

/// The branch of a line g2 of [`dm_parameter_2nd_derivatives`] (the decompiled lines 736 thru 864). The function
/// does not read the locks or a10. O(1).
///
/// With d the direction of the line (slot 52), n(x) = (x.y, −x.x), L₂ the angle scale of the line, T, T′, and T″ of
/// [`tangent_derivatives`] of the curve data of g1 (`third` gives P‴), L₁ its angle scale, k =
/// [`parameter_component`] of g1, and `×` the cross product:
///
/// 1. M₂(1, 1) = (n(d)·T)/(L₂·L₂), M₁(2, 2) = ((−d)·n(T))/(L₁·L₁), M₁(2, k) = ((−d)·T′)/L₁, M₁(k, k) = d × T″, and
///    M₁₂(k, 1) = ((−d)·T′)/L₂.
/// 2. An ellipse g1 (the type 3 or 19): with Ta and Tb of [`radii_derivatives`] and o₁ thru o₅ of
///    [`radii_2nd_derivatives`]: M₁₂(3, 1) = ((−n(d)) × Ta)/L₂, M₁(2, 3) = ((−d)·Ta)/L₁, M₁(3, 3) = d × o₁, M₁(3, k)
///    = d × o₄, M₁₂(4, 1) = ((−n(d)) × Tb)/L₂, M₁(2, 4) = ((−d)·Tb)/L₁, M₁(4, 4) = d × o₂, M₁(4, k) = d × o₅, and
///    M₁(3, 4) = d × o₃.
/// 3. The three blocks get the factor `scale` (also the zeros).
/// 4. M₁ gets its lower triangle for the side k + 1, and M₂ for the side 2.
///
/// # Panics
///
/// For the panics of [`radii_derivatives`] and [`radii_2nd_derivatives`].
fn parameter_line_2nd_derivatives(
    first: SecondEnd<'_>,
    second: SecondEnd<'_>,
    zero: f64,
    scale_by: f64,
    third: impl FnOnce() -> Vec2,
) -> [Matrix; 3] {
    let mut m = blocks();
    let e = first.end;
    let curve = first.curve;
    let (_, d) = super::line_value(second.end);
    let nd = perp(d);
    let (l1, l2) = (e.angle_scale, second.end.angle_scale);
    let k = parameter_component(e.kind);
    let [t, t1, t2] = tangent_derivatives(curve, zero, third());
    let [m1, m2, m12] = &mut m;
    put(m2, 1, 1, nd.dot(t) / (l2 * l2));
    put(m1, 2, 2, (-d).dot(perp(t)) / (l1 * l1));
    put(m1, 2, k, (-d).dot(t1) / l1);
    put(m1, k, k, d.cross(t2));
    put(m12, k, 1, (-d).dot(t1) / l2);
    if e.kind & !0x10 == 3 {
        let r = radii_derivatives(e, curve.t).expect("an ellipse has radii derivatives");
        let o = radii_2nd_derivatives(e, curve.t, zero).expect("an ellipse has radii second derivatives");
        put(m12, 3, 1, (-nd).cross(r.tangent_major) / l2);
        put(m1, 2, 3, (-d).dot(r.tangent_major) / l1);
        put(m1, 3, 3, d.cross(o[0]));
        put(m1, 3, k, d.cross(o[3]));
        put(m12, 4, 1, (-nd).cross(r.tangent_minor) / l2);
        put(m1, 2, 4, (-d).dot(r.tangent_minor) / l1);
        put(m1, 4, 4, d.cross(o[1]));
        put(m1, 4, k, d.cross(o[4]));
        put(m1, 3, 4, d.cross(o[2]));
    }
    scale(m1, scale_by);
    scale(m2, scale_by);
    scale(m12, scale_by);
    symmetrise(m1, k + 1);
    symmetrise(m2, 2);
    m
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::geometry::GeometryValue;

    /// The ellipse with the centre (2, 1), the direction (0.6, 0.8), and the radii 3 and 2.
    fn ellipse() -> ParametricEnd {
        let value = GeometryValue::Ellipse {
            centre: Vec2::new(2.0, 1.0),
            direction: Vec2::new(0.6, 0.8),
            major_radius: 3.0,
            minor_radius: 2.0,
        };
        ParametricEnd {
            kind: 3,
            value,
            base: value,
            reference: Vec2::new(2.0, 1.0),
            angle_scale: 1.5,
            parameter_scale: 2.0,
            accuracy: 1.0e-8,
            offset: false,
            reversed: false,
            range: core::f64::consts::TAU,
        }
    }

    /// The point (3, 3).
    fn point() -> ParametricEnd {
        let value = GeometryValue::Point {
            position: Vec2::new(3.0, 3.0),
        };
        ParametricEnd {
            kind: 0,
            value,
            base: value,
            reference: Vec2::new(3.0, 3.0),
            angle_scale: 1.5,
            parameter_scale: 1.0,
            accuracy: 1.0e-8,
            offset: false,
            reversed: false,
            range: 1.0,
        }
    }

    /// The curve data of the ellipse at t: P = c + a·d·cos t + b·e·sin t with e = (−d.y, d.x).
    fn curve(t: f64) -> CurveData {
        let (d, e) = (Vec2::new(0.6, 0.8), Vec2::new(-0.8, 0.6));
        let (s, c) = d3u::maths::sincos(t);
        CurveData {
            t,
            point: Vec2::new(2.0, 1.0) + d * (3.0 * c) + e * (2.0 * s),
            first: d * (-3.0 * s) + e * (2.0 * c),
            second: d * (-3.0 * c) + e * (-2.0 * s),
        }
    }

    /// The third derivative of the ellipse of [`curve`] at t.
    fn third(t: f64) -> Vec2 {
        let (d, e) = (Vec2::new(0.6, 0.8), Vec2::new(-0.8, 0.6));
        let (s, c) = d3u::maths::sincos(t);
        d * (3.0 * s) + e * (-2.0 * c)
    }

    /// The help parameter component: 5 for an ellipse and the types out of the table, 3 for a spline, 6 for the
    /// offset ellipse.
    #[test]
    fn the_parameter_component_follows_the_table() {
        assert_eq!(parameter_component(3), 5);
        assert_eq!(parameter_component(0), 5);
        assert_eq!(parameter_component(5), 3);
        assert_eq!(parameter_component(19), 6);
        assert_eq!(parameter_component(22), 5);
        assert_eq!(parameter_component(i32::MIN), 5);
    }

    /// T″ agrees with a central difference of T′ along the curve.
    #[test]
    fn the_second_derivative_of_the_tangent_agrees_with_a_difference() {
        let t = 0.7;
        let [_, _, t2] = tangent_derivatives(&curve(t), 1e-15, third(t));
        let h = 1e-5;
        let [_, a, _] = tangent_derivatives(&curve(t + h), 1e-15, third(t + h));
        let [_, b, _] = tangent_derivatives(&curve(t - h), 1e-15, third(t - h));
        let estimate = div(a - b, 2.0 * h);
        assert!((estimate - t2).length() < 1e-6, "{estimate:?} {t2:?}");
    }

    /// o₁ and o₄ agree with differences of the radii derivatives for the major radius.
    #[test]
    fn the_radii_second_derivatives_agree_with_differences() {
        let t = 0.7;
        let o = radii_2nd_derivatives(&ellipse(), t, 1e-15).expect("an ellipse");
        let with = |a: f64| {
            let mut e = ellipse();
            if let GeometryValue::Ellipse { major_radius, .. } = &mut e.value {
                *major_radius = a;
            }
            e.base = e.value;
            radii_derivatives(&e, t).expect("an ellipse")
        };
        let h = 1e-6;
        let (up, down) = (with(3.0 + h), with(3.0 - h));
        let d_ta = div(up.tangent_major - down.tangent_major, 2.0 * h);
        assert!((d_ta - o[0]).length() < 1e-6, "{d_ta:?} {:?}", o[0]);
        let d_tb = div(up.tangent_minor - down.tangent_minor, 2.0 * h);
        assert!((d_tb - o[2]).length() < 1e-6, "{d_tb:?} {:?}", o[2]);
        assert_eq!(&o[5..], &[Vec2::ZERO; 3]);
        assert!(radii_2nd_derivatives(&point(), t, 1e-15).is_none());
    }

    /// The ellipse, the line, and the curve data of the first `dm_parametric_2nd_derivatives` (0x3c5a70) and the
    /// first `dm_parameter_2nd_derivatives` (0x3cadc0) with a line in the `wide` session 6392. The `gdb` records of
    /// the curve data, the references, and the angle scales agree in bits with these values.
    fn session_6392() -> (ParametricEnd, ParametricEnd, CurveData) {
        let ellipse = GeometryValue::Ellipse {
            centre: Vec2::new(-0.25, 0.2),
            direction: Vec2::new(-0.999_970_861_636_994_2, -0.007_633_863_829_496_594),
            major_radius: 1.900_000_000_000_000_1,
            minor_radius: 1.25,
        };
        let line = GeometryValue::Line {
            point: Vec2::new(-1.574_001_370_146_085_5, -0.702_263_258_216_493_5),
            direction: Vec2::new(0.844_317_054_431_938, -0.535_843_924_660_321_3),
        };
        let first = ParametricEnd {
            kind: 3,
            value: ellipse,
            base: ellipse,
            reference: Vec2::new(-0.25, 0.2),
            angle_scale: f64::from_bits(0x3fe3_5a6e_01e6_1816),
            parameter_scale: 0.604_788_783_749_202_4,
            accuracy: 4.218_847_493_575_595_5e-14,
            offset: false,
            reversed: false,
            range: core::f64::consts::TAU,
        };
        let second = ParametricEnd {
            kind: 1,
            value: line,
            base: line,
            reference: Vec2::new(
                f64::from_bits(0xbfd0_0000_0000_0002),
                f64::from_bits(0x3fc9_9999_9999_9998),
            ),
            angle_scale: f64::from_bits(0x3fe3_5a6e_01e6_1817),
            parameter_scale: 1.0,
            accuracy: 4.218_847_493_575_595_5e-14,
            offset: false,
            reversed: false,
            range: 1.0,
        };
        let v = |x: u64, y: u64| Vec2::new(f64::from_bits(x), f64::from_bits(y));
        let curve = CurveData {
            t: f64::from_bits(0x3fe9_6ec5_41f3_1519),
            point: v(0xbff9_2f1c_0f8a_2fa1, 0xbfe6_78f0_cbe7_1c9e),
            first: v(0x3ff5_cd8b_2fb7_9910, 0xbfeb_af92_b1c7_c849),
            second: v(0x3ff5_2f1c_0f8a_2fa1, 0x3fec_df57_324d_8304),
        };
        (first, second, curve)
    }

    /// The column-major bits of a block with the entries `(row, column, bits)` and `fill` elsewhere.
    fn expected(fill: u64, entries: &[(usize, usize, u64)]) -> Vec<u64> {
        let mut out = vec![fill; PARAMETRIC_BLOCK * PARAMETRIC_BLOCK];
        for &(i, j, bits) in entries {
            out[j * PARAMETRIC_BLOCK + i] = bits;
        }
        out
    }

    fn bits(m: &Matrix) -> Vec<u64> {
        m.as_column_major().iter().map(|x| x.to_bits()).collect()
    }

    /// The blocks of an ellipse g1 and a line g2 with the data root 2 (σ = −1, thus the zeros are −0.0), recorded
    /// with `gdb` at the return of the first `dm_parametric_2nd_derivatives` of the `wide` session 6392.
    #[test]
    fn the_parametric_line_blocks_of_the_session_6392_agree_with_the_record() {
        let (e, l, c) = session_6392();
        let z = CurveData::of_value(0.0);
        let end = |end, curve| SecondEnd {
            end,
            curve,
            locked: false,
        };
        let [a, b, cm] = dm_parametric_2nd_derivatives(end(&e, &c), end(&l, &z), 2, 2.220_446_049_250_313e-15, |_| {
            unreachable!("the line branch does not read P‴")
        });
        let n = 0x8000_0000_0000_0000;
        let a_entries = [
            (2, 2, 0x4010_16e3_ffae_6080),
            (3, 2, 0x3fef_2399_e00f_c83c),
            (4, 2, 0xbfe4_7a4f_8e5b_6c50),
            (5, 2, 0xc005_59f7_1d9e_39fc),
            (2, 3, 0x3fef_2399_e00f_c83c),
            (5, 3, 0x3fe7_87ee_b3ac_e26c),
            (2, 4, 0xbfe4_7a4f_8e5b_6c50),
            (5, 4, 0xbfe7_8a6b_2c8b_e205),
            (2, 5, 0xc005_59f7_1d9e_39fc),
            (3, 5, 0x3fe7_87ee_b3ac_e26c),
            (4, 5, 0xbfe7_8a6b_2c8b_e205),
            (5, 5, 0x3ff7_8a41_ff82_e2d0),
        ];
        assert_eq!(bits(&a), expected(n, &a_entries));
        assert_eq!(bits(&b), expected(n, &[(1, 1, 0x4010_16e3_ffae_607d)]));
        let c_entries = [
            (0, 1, 0xbff6_563b_6cdb_2007),
            (1, 1, 0x3fec_5a20_5aff_ad16),
            (2, 1, 0x4010_16e3_ffae_607f),
            (3, 1, 0x3fef_2399_e00f_c83a),
            (4, 1, 0xbfe4_7a4f_8e5b_6c4f),
            (5, 1, 0xc005_59f7_1d9e_39fb),
        ];
        assert_eq!(bits(&cm), expected(n, &c_entries));
    }

    /// The branch of a line g1 (the decompiled lines 1678 thru 1792) is the mirror of the branch of a line g2: with the
    /// ends of the `wide` session 6392 in the two orders, A and B change places and C is the transpose, with the same
    /// bits (the original computes each entry with the same operands in the same order).
    #[test]
    fn the_line_parametric_blocks_mirror_the_parametric_line_blocks() {
        let (e, l, c) = session_6392();
        let z = CurveData::of_value(0.0);
        let end = |end, curve| SecondEnd {
            end,
            curve,
            locked: false,
        };
        let unused = |_: usize| -> Vec2 { unreachable!("the line branches do not read P‴") };
        let [a, b, cm] = dm_parametric_2nd_derivatives(end(&e, &c), end(&l, &z), 2, 2.220_446_049_250_313e-15, unused);
        let [a2, b2, cm2] =
            dm_parametric_2nd_derivatives(end(&l, &z), end(&e, &c), 2, 2.220_446_049_250_313e-15, unused);
        assert_eq!(bits(&a2), bits(&b));
        assert_eq!(bits(&b2), bits(&a));
        for i in 0..PARAMETRIC_BLOCK {
            for j in 0..PARAMETRIC_BLOCK {
                assert_eq!(at(&cm2, i, j).to_bits(), at(&cm, j, i).to_bits(), "C({i}, {j})");
            }
        }
        assert_eq!(at(&cm2, 1, 5).to_bits(), 0xc005_59f7_1d9e_39fb);
    }

    /// The blocks of the help parameter of an ellipse g1 and a line g2, with the derivative scale
    /// 0x3FE35A6E01E61817 and P‴ of the port, recorded with `gdb` at the return of the first
    /// `dm_parameter_2nd_derivatives` with a line in the `wide` session 6392.
    #[test]
    fn the_parameter_line_blocks_of_the_session_6392_agree_with_the_record() {
        let (e, l, c) = session_6392();
        let z = CurveData::of_value(0.0);
        let end = |end, curve| SecondEnd {
            end,
            curve,
            locked: false,
        };
        let p3 = Vec2::new(-1.362_525_467_809_716, 0.865_166_270_647_543_1);
        let scale = f64::from_bits(0x3fe3_5a6e_01e6_1817);
        let [m1, m2, m12] =
            dm_parameter_2nd_derivatives(end(&e, &c), end(&l, &z), 2.220_446_049_250_313e-15, scale, || p3);
        let m1_entries = [
            (2, 2, 0x3f34_5fd9_59ad_af7e),
            (3, 2, 0xbf07_a496_88fa_0801),
            (4, 2, 0x3f11_f7f7_86d2_9801),
            (5, 2, 0xbf26_76f8_1e67_1801),
            (2, 3, 0xbf07_a496_88fa_0801),
            (3, 3, 0xbfbb_95d7_61ac_ab9e),
            (4, 3, 0x3fa8_721c_070c_d0b1),
            (5, 3, 0xbfbe_9003_0076_449a),
            (2, 4, 0x3f11_f7f7_86d2_9801),
            (3, 4, 0x3fa8_721c_070c_d0b1),
            (4, 4, 0x3fba_935a_0fe2_ad80),
            (5, 4, 0x3fc7_3a3f_b8ab_cdc3),
            (2, 5, 0xbf26_76f8_1e67_1801),
            (3, 5, 0xbfbe_9003_0076_449a),
            (4, 5, 0x3fc7_3a3f_b8ab_cdc3),
            (5, 5, 0xbfdb_b6fa_b3b7_a585),
        ];
        assert_eq!(bits(&m1), expected(0, &m1_entries));
        assert_eq!(bits(&m2), expected(0, &[(1, 1, 0x3f34_5fd9_59ad_af7c)]));
        let m12_entries = [
            (3, 1, 0xbf07_a496_88fa_0800),
            (4, 1, 0x3f11_f7f7_86d2_9800),
            (5, 1, 0xbf26_76f8_1e67_1800),
        ];
        assert_eq!(bits(&m12), expected(0, &m12_entries));
    }

    /// The blocks of the dimension row and of the parameter row are symmetric, and the dimension row of a point
    /// on an ellipse gives B(k, k) and the sign σ of the data root.
    #[test]
    fn the_blocks_are_symmetric() {
        let (p, e, c, z) = (point(), ellipse(), curve(0.7), CurveData::of_value(0.0));
        let end = |end, curve| SecondEnd {
            end,
            curve,
            locked: false,
        };
        let [a, b, cm] = dm_parametric_2nd_derivatives(end(&p, &z), end(&e, &c), 1, 1e-15, |_| third(0.7));
        let [a2, b2, cm2] = dm_parametric_2nd_derivatives(end(&p, &z), end(&e, &c), 2, 1e-15, |_| third(0.7));
        for i in 0..6 {
            for j in 0..6 {
                assert_eq!(at(&b, i, j).to_bits(), at(&b, j, i).to_bits());
                assert_eq!(at(&b2, i, j), -at(&b, i, j));
            }
        }
        assert!(
            a.as_column_major()
                .iter()
                .chain(a2.as_column_major())
                .all(|&x| x == 0.0)
        );
        assert_eq!(at(&cm2, 0, 2), -at(&cm, 0, 2));
        assert!(at(&b, 5, 5) != 0.0);
        let [m1, m2, m12] = dm_parameter_2nd_derivatives(end(&e, &c), end(&p, &z), 1e-15, 0.5, || third(0.7));
        for i in 0..6 {
            for j in 0..6 {
                assert_eq!(at(&m1, i, j).to_bits(), at(&m1, j, i).to_bits());
            }
        }
        assert!(m2.as_column_major().iter().all(|&x| x == 0.0));
        assert_eq!(at(&m12, 5, 0), tangent_derivatives(&c, 1e-15, third(0.7))[1].x);
    }
}
