//! The roots of a variable circle with three supports that are points or circles (task K.5, part y):
//! `DCM2_r_c_ppp` (0x2eeec0) with `c_ppp_estimate_errors` (0x2ecc50) and `distance_from_tangent_line` (0x2ed0e0),
//! `DCM2_r_c_ppl` (0x2f0cf0) with `c_ppl_estimate_errors_int` (0x2ed280), `DCM2_r_cp_pp_p` (0x2e4bc0), and
//! `DCM2_r_cp_pl_p` (0x2eb870).
//!
//! A name `r_c_ppl` reads the bonds in the sequence of its arguments: "c" is a circle with no bond to its centre,
//! "cp" a circle with its centre on the partner of the last bond, "p" a point or a circle partner (the alias 0), and
//! "l" a line. The arithmetic follows the disassembly: each product and each sum is one rounding, in the sequence of
//! the instructions.

use d3u::geom::Vec2;

use super::current_signed_distance;
use crate::branch::jbe;
use crate::construct::bond::BondData;
use crate::construct::dispatch::ZeroRadius;
use crate::system::prepare::maxsd;

/// The three directions of the perturbations of `c_ppp_estimate_errors` and `c_ppl_estimate_errors_int` (the
/// doubles at 0xb89c48 thru 0xb89c70).
const PERTURBATIONS: [Vec2; 3] = [
    Vec2::new(0.360_57, -0.932_72),
    Vec2::new(-0.860_8, -0.508_92),
    Vec2::new(-0.991_99, 0.126_31),
];

/// The type of a circle (2) or of a fixed-radius circle (12).
const fn is_circle(kind: i32) -> bool {
    kind == 2 || kind == 12
}

/// The root of a circle with its centre on a point, through the partner of `a2` (a point or a circle):
/// `DCM2_r_cp_pp_p(a1, a2, a3)` (0x2e4bc0). O(1).
///
/// With f the partners and m1 the geometry that moves in `a1`: 0 if L > |f1 − f2| (`comisd` with `ja`, thus a NaN
/// continues). Else 1, plus 1 if (m1 − f3) × (f1 − f2) < 0.
#[must_use]
pub fn r_cp_pp_p(a1: &BondData, a2: &BondData, a3: &BondData) -> i32 {
    let l = a1.globals.linear;
    let (f1, f2, f3) = (a1.gm_value_f(), a2.gm_value_f(), a3.gm_value_f());
    let m1 = a1.gm_value();
    let w = f1 - f2;
    if l > w.length() {
        return 0;
    }
    i32::from(0.0 > (m1 - f3).cross(w)) + 1
}

/// The root of a circle with its centre on a point and tangent to the line of `a2`: `DCM2_r_cp_pl_p(a1, a2, a3)`
/// (0x2eb870). O(1).
///
/// With c the centre of the circle of `a1` (slot 53), f1 and f3 the partners of `a1` and `a3`, and u2 the
/// direction of the line: the root is `1 + [(c − f3) × u2 > 0] + 2·[(f1 − c) · u2 > 0]`. The original reads f3 two
/// times.
#[must_use]
pub fn r_cp_pl_p(a1: &BondData, a2: &BondData, a3: &BondData) -> i32 {
    let f1 = a1.gm_value_f();
    let u2 = a2.gm_direction_f();
    let f3 = a3.gm_value_f();
    let c = a1.moving().value(a1.view());
    let side = (c - f3).cross(u2);
    let along = (f1 - c).dot(u2);
    1 + i32::from(side > 0.0) + 2 * i32::from(along > 0.0)
}

/// The values of the linear system of `DCM2_r_c_ppp` (0x2ef23d thru 0x2ef5d5) for the three positions `p` relative
/// to the centre and the three signed distances `d`. The names are the names of the decompiled code.
/// `DCM2_circle_from_three_points` (0x2ed880) calculates the same values in the same sequence of operations.
#[derive(Clone, Copy, Debug)]
pub(super) struct PppSystem {
    /// v66 = p1.x − p3.x
    pub(super) v66: f64,
    /// v67 = p1.y − p3.y
    pub(super) v67: f64,
    /// v68 = d3 − d1
    pub(super) v68: f64,
    /// v69 = ((d3² − d1²) + p1 · p1 − p3 · p3)·0.5
    pub(super) v69: f64,
    /// v73 = p2.x − p3.x
    pub(super) v73: f64,
    /// v75 = p2.y − p3.y
    pub(super) v75: f64,
    /// v76 = ((d3² − d2²) + p2 · p2 − p3 · p3)·0.5
    pub(super) v76: f64,
    /// v78 = d3 − d2
    pub(super) v78: f64,
    /// v15 = v66·v75 − v67·v73, the determinant of the linear system
    pub(super) v15: f64,
    /// v17 = v73² + v75²
    pub(super) v17: f64,
    /// v18 = (v68·v75 − v67·v78)/v15
    pub(super) v18: f64,
    /// v58, the coefficient of r² of the quadratic of the radius
    pub(super) v58: f64,
    /// v63, the coefficient of r
    pub(super) v63: f64,
    /// The constant term of the quadratic of the radius: (p3 · p3 − d3²)·v75² + v71
    pub(super) constant: f64,
    /// v72 = constant·(v58·4), the product of the coefficient of r² and the constant term (times 4)
    pub(super) v72: f64,
    /// v74 = v63²
    pub(super) v74: f64,
}

impl PppSystem {
    /// Make the system of the positions `p` and the signed distances `d`. O(1).
    pub(super) fn new(p: [Vec2; 3], d: [f64; 3]) -> Self {
        let [p1, p2, p3] = p;
        let [d1, d2, d3] = d;
        let v75 = p2.y - p3.y;
        let v68 = d3 - d1;
        let v67 = p1.y - p3.y;
        let v66 = p1.x - p3.x;
        let v73 = p2.x - p3.x;
        let square3 = d3 * d3;
        let v69 = ((square3 - d1 * d1) + p1.dot(p1) - p3.dot(p3)) * 0.5;
        let v78 = d3 - d2;
        let v76 = ((square3 - d2 * d2) + p2.dot(p2) - p3.dot(p3)) * 0.5;
        let v15 = v66 * v75 - v67 * v73;
        let v16 = (v69 * v75 - v67 * v76) / v15;
        let v17 = v73 * v73 + v75 * v75;
        let v18 = (v68 * v75 - v67 * v78) / v15;
        let twice = v73 + v73;
        let v58 = ((v17 * v18 * v18 + v78 * v78) - twice * v78 * v18) - v75 * v75;
        let v19 = (((v17 * v18 * v16 + v78 * v76) - (v78 * v16 + v76 * v18) * v73) - (p3.x * v18 + d3) * (v75 * v75))
            - p3.y * v75 * (v78 - v18 * v73);
        let v63 = v19 + v19;
        let v71 = ((v17 * v16 * v16 + v76 * v76) - twice * v76 * v16)
            - (p3.x * v75 * v16 + p3.y * (v76 - v73 * v16)) * (v75 + v75);
        let v74 = v63 * v63;
        let constant = (p3.dot(p3) - square3) * (v75 * v75) + v71;
        let v72 = constant * (v58 * 4.0);
        Self {
            v66,
            v67,
            v68,
            v69,
            v73,
            v75,
            v76,
            v78,
            v15,
            v17,
            v18,
            v58,
            v63,
            constant,
            v72,
            v74,
        }
    }
}

/// The root of a circle through or tangent to three partners with the alias 0: `DCM2_r_c_ppp(a1, a2, a3)`
/// (0x2eeec0). O(1).
///
/// L, A, and E are the manager globals +88, +96, and +104, Lg is the g2 globals +88, and c and r are the centre
/// (slot 53) and the radius (slot 54) of the circle of `a1`.
///
/// 1. The positions p are the partners minus c. −1 if L is more than the distance of a pair, or if A is more than
///    |u × w| for the unit vectors u = unit(p1 − p2) and w = unit(p1 − p3).
/// 2. d are the signed distances ([`current_signed_distance`]). If |p3.y − p1.y| > |p2.y − p3.y|, the bond 1
///    changes places with the bond 2 (the root gets 2) when |p1.y − p2.y| ≤ |p3.y − p1.y| (`jbe`), else with the bond
///    3 (the root gets 4). The positions, the distances, and the types of the partners change places.
/// 3. The radius is a root of the quadratic `v58·r² + v63·r + …` (refer to `PppSystem`), with the discriminant x =
///    v63² − v72. `c_ppp_estimate_errors` gives the values of the same system for the perturbed positions. The root
///    has no bit 0 if v63² > 0 and E > |v72|/v63², if |v58 − e9| > |v58|, or if `max(((L + L)·v58)², |x − e7|)`
///    (only for |v58| > |v58 − e9|) is more than x. Else the bit 0 is set if the root −(v63 − √x)/2v58 is farther
///    from r than the root −(v63 + √x)/2v58.
/// 4. Three point partners: the root gets 256 if unit(f2 − f1) × unit(f3 − f1) > −A, with the partners f of the
///    bonds in the sequence of the arguments.
/// 5. Two circle partners and one point partner, with the dimension types 6 or 7: the point goes to the third
///    place, and the root gets 64, or 128 if `distance_from_tangent_line` is not more than L (`cmovbe`).
#[must_use]
pub fn r_c_ppp(a1: &BondData, a2: &BondData, a3: &BondData) -> i32 {
    let g = a1.globals;
    let (l, a, e) = (g.linear, g.angular, g.epsilon);
    let view = a1.view();
    let c = a1.moving().value(view);
    let r = a1.radius();
    let mut p = [a1.gm_value_f() - c, a2.gm_value_f() - c, a3.gm_value_f() - c];
    let lengths = [(p[0] - p[1]).length(), (p[1] - p[2]).length(), (p[2] - p[0]).length()];
    if lengths.iter().any(|&x| l > x) {
        return -1;
    }
    let u = (p[0] - p[1]).normalised();
    let w = (p[0] - p[2]).normalised();
    if a > u.cross(w).abs() {
        return -1;
    }
    let mut d = [
        current_signed_distance(a1),
        current_signed_distance(a2),
        current_signed_distance(a3),
    ];
    let mut types = [a1, a2, a3].map(|b| b.fixed().kind.0);
    let mut root: i32 = 0;
    let v12 = (p[2].y - p[0].y).abs();
    if v12 > (p[1].y - p[2].y).abs() {
        let (other, bits) = if jbe((p[0].y - p[1].y).abs(), v12) {
            (1, 2)
        } else {
            (2, 4)
        };
        root = bits;
        p.swap(0, other);
        d.swap(0, other);
        types.swap(0, other);
    }
    let s = PppSystem::new(p, d);
    let x = s.v74 - s.v72;
    let [e7, _, e9] = c_ppp_estimate_errors(p, d, g.accuracy);
    let v21 = s.v58.abs();
    let v25 = (s.v58 - e9).abs();
    let mut v27 = (x - e7).abs();
    if v21 > v25 {
        let t = (l + l) * s.v58;
        v27 = maxsd(t * t, v27);
    }
    let unsure = (s.v74 > 0.0 && e > s.v72.abs() / s.v74) || v25 > v21 || v27 > x;
    if !unsure {
        let q = d3u::maths::sqrt(x);
        let two = s.v58 + s.v58;
        let second = -(s.v63 + q) / two;
        let first = -(s.v63 - q) / two;
        if (first - r).abs() > (second - r).abs() {
            root |= 1;
        }
    }
    let circles = types.iter().filter(|&&t| is_circle(t)).count();
    let points = types.iter().filter(|&&t| t == 0).count();
    if points == 3 {
        let f1 = a1.gm_value_f();
        let n2 = (a2.gm_value_f() - f1).normalised();
        let n3 = (a3.gm_value_f() - f1).normalised();
        return if n2.cross(n3) > -a { root + 256 } else { root };
    }
    let tangent_types = [a1, a2, a3].iter().all(|b| {
        let kind = b
            .dimension
            .as_ref()
            .expect("DCM2_r_c_ppp (0x2ef93b) reads the type of the dimension data (+16) of each bond")
            .kind
            .0;
        (kind.wrapping_sub(6) as u32) <= 1
    });
    if circles != 2 || points != 1 || !tangent_types {
        return root;
    }
    let mut q = p;
    if types[0] != 0 {
        if types[1] == 0 {
            q.swap(1, 2);
        }
    } else {
        q.swap(0, 2);
    }
    let distance = distance_from_tangent_line(q, r, &s);
    root + if jbe(distance, l) { 128 } else { 64 }
}

/// `c_ppp_estimate_errors(p1, p2, p3, d1, d2, d3, &e7, &e8, &e9, Lg)` (0x2ecc50): the discriminant e7, the
/// coefficient e8 of r, and the coefficient e9 of r² of the system of `DCM2_r_c_ppp` for the positions `p` moved by
/// Lg in the three directions of [`PERTURBATIONS`]. O(1).
///
/// The function has its own sequence of the operations. For example e8 is u + u with one difference u, and the
/// factors −2 and 2 of the cross terms multiply first.
pub(super) fn c_ppp_estimate_errors(p: [Vec2; 3], d: [f64; 3], lg: f64) -> [f64; 3] {
    let [q1, q2, q3] = [0, 1, 2].map(|i| p[i] + PERTURBATIONS[i] * lg);
    let [d1, d2, d3] = d;
    let v36 = q2.x - q3.x;
    let v12 = q1.x - q3.x;
    let v34 = d3 - d1;
    let v35 = q2.y - q3.y;
    let v37 = q1.y - q3.y;
    let v27 = d3 * d3;
    let v33 = (d3 * d3 - d1 * d1) + q1.dot(q1);
    let v30 = q3.dot(q3);
    let v31 = d3 - d2;
    let v28 = (d3 * d3 - d2 * d2) + q2.dot(q2);
    let v15 = (v28 - q3.dot(q3)) * 0.5;
    let v16 = v12 * v35 - v37 * v36;
    let v29 = v35 * v35;
    let v17 = (v34 * v35 - v37 * v31) / v16;
    let v18 = ((v33 - v30) * 0.5 * v35 - v37 * v15) / v16;
    let v19 = v36 * v36 + v29;
    let minus_two = -2.0 * v36;
    let e9 = ((v19 * v17 * v17 + v31 * v31) + minus_two * v31 * v17) - v29;
    let v21 = (v19 * v17 * v18 + v31 * v15) - (v31 * v18 + v15 * v17) * v36;
    let u = (v21 - (q3.x * v17 + d3) * v29) - (v31 - v17 * v36) * (q3.y * v35);
    let e8 = u + u;
    let v22 = q3.x * v35 * v18;
    let v26 =
        ((v19 * v18 * v18 + v15 * v15) - (-minus_two) * v15 * v18) - ((v15 - v36 * v18) * q3.y + v22) * (v35 + v35);
    let e7 = e8 * e8 - ((q3.dot(q3) - v27) * v29 + v26) * (4.0 * e9);
    [e7, e8, e9]
}

/// `distance_from_tangent_line(q1, q2, q3, r, v66, v67, v73, v75, v68, v69, v78, v76)` (0x2ed0e0) of
/// `DCM2_r_c_ppp`: the signed distance of the point `q[2]` from the line through the tangent points of the circles
/// `q[0]` and `q[1]`. The radius is `r`, and the values `s` give the centre. O(1).
///
/// With k = v68·r + v69 and m = v78·r + v76, the centre is
/// ((k·v75 − m·v67)/(v75·v66 − v67·v73), (v73·k − v66·m)/(v67·v73 − v75·v66)). The tangent points are the centre plus
/// r·unit(q − centre), and the result is (q3 − t1) × unit(t2 − t1).
pub(super) fn distance_from_tangent_line(q: [Vec2; 3], r: f64, s: &PppSystem) -> f64 {
    let k = s.v68 * r + s.v69;
    let m = s.v78 * r + s.v76;
    let centre = Vec2::new(
        (k * s.v75 - m * s.v67) / (s.v75 * s.v66 - s.v67 * s.v73),
        (s.v73 * k - s.v66 * m) / (s.v67 * s.v73 - s.v75 * s.v66),
    );
    let t1 = centre + (q[0] - centre).normalised() * r;
    let t2 = centre + (q[1] - centre).normalised() * r;
    let direction = (t2 - t1).normalised();
    (q[2] - t1).cross(direction)
}

/// The root of a circle through or tangent to two partners with the alias 0 and tangent to the line of `a3`:
/// `DCM2_r_c_ppl(a1, a2, a3, flag)` (0x2f0cf0). O(1).
///
/// L and A are the manager globals +88 and +96, c and r the centre and the radius of the circle of `a1`, m3 the
/// centre of the circle of `a3`, f the partners, and u the direction of the line.
///
/// 1. u changes its sign if −L > (m3 − f3) × u, and again if −r > d3, with d the signed distances
///    ([`current_signed_distance`]).
/// 2. With w = f1 − f2 and q = w · w: −1 if L² > q. The values are k = w × u, s = w · u, a = 1 − k·(d2 − d1)/q,
///    v5 = (d1 + d2)·0.5 + ((0.5·((f1 − f3) + (f2 − f3))) × u − d3), b = ((k − d2) + d1)², v6 = (d2 − d1)²/q − 1,
///    v7 = (s·v5)·v6, and v44 = (v5² − 0.25·a·a·q)·v6.
/// 3. `c_ppl_estimate_errors_int` (0x2ed280) for the three permutations gives the largest differences to b and to
///    v7 (`cmplesd` with `blendvpd`, from −1).
/// 4. If the difference to b is more than b: −1 if the difference to v7 is more than |v7|, else the one value
///    −v44·0.5/v7 and the bit 512. Else the two values (√|v7² − b·v44| − v7)/b and (−v7 − √…)/b.
/// 5. The two values change places if a < 0, or with `flag` if a ≥ 0 (or a NaN). The root is the bit 512, plus 1,
///    plus 1 if the first value is farther than the second from ((c − f1) × w)/q.
#[must_use]
pub fn r_c_ppl(a1: &BondData, a2: &BondData, a3: &BondData, flag: bool) -> i32 {
    let g = a1.globals;
    let (l, a) = (g.linear, g.angular);
    let c = a1.moving().value(a1.view());
    let m3 = a3.moving().value(a3.view());
    let r = a1.radius();
    let (f1, f2, f3) = (a1.gm_value_f(), a2.gm_value_f(), a3.gm_value_f());
    let mut u = a3.gm_direction_f();
    if -l > (m3 - f3).cross(u) {
        u = -u;
    }
    let d1 = current_signed_distance(a1);
    let d2 = current_signed_distance(a2);
    let d3 = current_signed_distance(a3);
    if -r > d3 {
        u = -u;
    }
    let w = f1 - f2;
    let v53 = f1 - f3;
    let v54 = f2 - f3;
    let q = w.dot(w);
    if l * l > q {
        return -1;
    }
    let k = w.cross(u);
    let s = w.dot(u);
    let v41 = 1.0 - k * (d2 - d1) / q;
    let v5 = (d1 + d2) * 0.5 + (((v53 + v54) * 0.5).cross(u) - d3);
    let b = {
        let t = (k - d2) + d1;
        t * t
    };
    let v6 = (d2 - d1) * (d2 - d1) / q - 1.0;
    let v7 = s * v5 * v6;
    let v44 = (v5 * v5 - 0.25 * v41 * v41 * q) * v6;
    let v43 = d3u::maths::sqrt((v7 * v7 - b * v44).abs());
    let (mut v13, mut v20) = (-1.0, -1.0);
    for permutation in 0..3 {
        let [e45, e55, _] = c_ppl_estimate_errors_int(permutation, [f1, f2, f3], u, [d1, d2, d3], l, a);
        let x = (e45 - b).abs();
        v13 = if x <= v13 { v13 } else { x };
        let y = (e55 - v7).abs();
        v20 = if y <= v20 { v20 } else { y };
    }
    let (bit, mut v22, mut v23) = if v13 > b {
        if !jbe(v20, v7.abs()) {
            return -1;
        }
        let one = -v44 * 0.5 / v7;
        (512, one, one)
    } else {
        (0, (v43 - v7) / b, (-v7 - v43) / b)
    };
    let below = 0.0 > v41;
    let exchange = if flag { !below } else { below };
    if exchange {
        (v22, v23) = (v23, v22);
    }
    let t = (c - f1).cross(w) / q;
    bit + i32::from((t - v22).abs() > (t - v23).abs()) + 1
}

/// `c_ppl_estimate_errors_int(k, f1, f2, f3, u, d1, d2, d3, &b, &v7, &x, L, A)` (0x2ed280) of `DCM2_r_c_ppl`: the
/// values b, v7, and the discriminant x of step 2 of [`r_c_ppl`] for the partners `f` moved by L in the directions of
/// [`PERTURBATIONS`] (the permutation `k` selects the partner of each direction), and the direction u turned by the
/// angle A (`sincos`). O(1).
pub(super) fn c_ppl_estimate_errors_int(k: i32, f: [Vec2; 3], u: Vec2, d: [f64; 3], l: f64, a: f64) -> [f64; 3] {
    let o = PERTURBATIONS.map(|x| x * l);
    let [mut q1, mut q2, mut q3] = f;
    match k {
        1 => {
            q2 = q2 + o[0];
            q3 = q3 + o[1];
            q1 = q1 + o[2];
        }
        2 => {
            q3 = q3 + o[0];
            q1 = q1 + o[1];
            q2 = q2 + o[2];
        }
        0 => {
            q1 = q1 + o[0];
            q2 = q2 + o[1];
            q3 = q3 + o[2];
        }
        _ => {}
    }
    let (sin, cos) = d3u::maths::sincos(a);
    let w = Vec2::new(u.x * cos + u.y * sin, u.y * cos - u.x * sin);
    let v36 = q1 - q2;
    let v37 = q2 - q3;
    let v38 = q1 - q3;
    let [d1, d2, d3] = d;
    let xa = v36.dot(v36);
    let v20 = v36.cross(w);
    let v25 = v36.dot(w);
    let v41 = 1.0 - v20 * (d2 - d1) / xa;
    let v14 = (d2 + d1) * 0.5 + (((v38 + v37) * 0.5).cross(w) - d3);
    let b = {
        let t = (v20 - d2) + d1;
        t * t
    };
    let v15 = (d2 - d1) * (d2 - d1) / xa - 1.0;
    let v16 = v25 * v14 * v15;
    let x = v16 * v16 - (v14 * v14 - 0.25 * v41 * v41 * xa) * v15 * b;
    [b, v16, x]
}

/// The root of a circle through or tangent to the partners of `a1` and `a2` (the alias 0), with its centre on the line
/// of `a3`: `DCM2_r_cp_pp_l(a1, a2, a3)` (0x2e64c0). The function writes the root of `a3`. O(1).
///
/// L, A, and E are the manager globals +88, +96, and +104, and Lg the g2 globals +88. m1 and m3 are the geometries
/// that move in `a1` and `a3`, r the radius of the circle of `a1`, f the partners, u the direction of the line, and
/// d1 and d2 the signed distances ([`current_signed_distance`]).
///
/// 1. With v62 = (m3 − f3) × u: if −Lg > v62, u and v62 change their signs. `set_root(a3, 1 + [−Lg > v62])`.
/// 2. With w = f1 − f2 and q = w · w: −1 if L² > q. n = (w/√q).perp, the normal of w, k = u × n, the mid point h =
///    0.5·(f1 + f2), and t = (m1 − h) · n.
/// 3. For a line parallel to n (A > |k|): the two values ±|t| (in the sequence of the sign of
///    (((d2 − d1)·w)/q) × u against −L·√q) for the position along the line, and (d1 + d2)·0.5 + r for the radius. The
///    root gets 16, and 32 if t < 0.
/// 4. Else 1 if L > |√q − |d2 − d1||. With v = ((d2 − d1)·w)/q, s = v · v, j = v × u, and v15 = v62 −
///    (0.5·((f1 − f3) + (f2 − f3))) × u: the two values of the position solve a quadratic with the coefficient s −
///    k². For L² > |s − k²|, the one value −(v22·0.5)/v20 (with v20 = k·v15·(s − 1) and v22 = (v15² −
///    j·0.25·j·q)·(s − 1)) gives the root 16, or −1 if L·√q > |v20|. Else −1 for a discriminant v20² − v22·(s − k²) ≤
///    0 that is not less than L², else the two roots. j < 0 exchanges the two values and adds 8. The radii are
///    (value·k + v15)/j, with a correction to the radius of the half chord if |√|…| − |radius|| > E and |j| < 0.1.
/// 5. For L > |j| (0x2e6f00): the one position −v15/k, and the two radii ±√(v53/v55) with v53 = q·0.25·(s − 1)·k·k −
///    v15² and v55 = (s − 1)·k·k. Geometry slot 59 (`allow_zero_radius`) of the circle of `a1` gives the answer Z
///    ([`ZeroRadius`]). With A² not more than |v55|, −1 if v53/v55 < L, or < 0 with Z. Else −1 without Z, and −1 if
///    v53/v55 < 0. The bits of the root are 5 to 8.
/// 6. The values nearer to t and to r select the root (`cmpltsd` with `blendvpd`, and `cmovbe` for the bits). −1 if
///    the nearer value is more than 10·L from t or from r.
/// 7. Two point partners (`gm_type_f` 0): the root gets 256 if unit(f1 − f2) × (u.y, −u.x) > −L, with the
///    direction u of `a3` again.
///
/// With [`ZeroRadius::Ask`], the path of step 5 writes [`ZeroRadius::Asked`] with `moving`, the index of `a1` in the
/// solver, and the length of the read log, and gives −1 at once.
///
/// # Panics
///
/// For the path of step 5 with [`ZeroRadius::Stop`]: the caller cannot ask the frustum (task K.5).
#[must_use]
pub fn r_cp_pp_l(
    a1: &BondData,
    a2: &BondData,
    a3: &mut BondData,
    (zero_radius, moving): (&mut ZeroRadius, usize),
) -> i32 {
    let m1 = a1.gm_value();
    let m3 = a3.gm_value();
    let g = a1.globals;
    let (l, a, e) = (g.linear, g.angular, g.epsilon);
    let r = a1.radius();
    let (f1, f2, f3) = (a1.gm_value_f(), a2.gm_value_f(), a3.gm_value_f());
    let mut u = a3.gm_direction_f();
    let mut v62 = (m3 - f3).cross(u);
    let flip = -g.accuracy > v62;
    if flip {
        u = -u;
        v62 = -v62;
    }
    a3.set_root(i32::from(flip) + 1);
    let d1 = current_signed_distance(a1);
    let d2 = current_signed_distance(a2);
    let w = f1 - f2;
    let v84 = f1 - f3;
    let v85 = f2 - f3;
    let mid = (f1 + f2) * 0.5;
    let q = w.dot(w);
    if l * l > q {
        return -1;
    }
    let length = d3u::maths::sqrt(q);
    let unit = Vec2::new(w.x / length, w.y / length);
    let n = Vec2::new(unit.y, -unit.x);
    let k = u.cross(n);
    let along = |x: Vec2| Vec2::new(x.x / q, x.y / q);
    let v89 = along(w * (d2 - d1));
    let c = if a > k.abs() {
        let t = (m1 - mid).dot(n).abs();
        let radius = (d1 + d2) * 0.5 + r;
        let (v24, v25, v70) = if (-l) * length > v89.cross(u) {
            (-t, t, 1)
        } else {
            (t, -t, 0)
        };
        let v35 = (m1 - mid).dot(n);
        PpLCandidates {
            v24,
            v25,
            v30: radius,
            v31: radius,
            v35,
            v23: 0.0 > v35,
            v63: 16,
            v70,
            bits: [4, 2, 3, 1],
        }
    } else {
        if l > (length - (d2 - d1).abs()).abs() {
            return 1;
        }
        let Some(c) = pp_l_candidates(
            PpLInput {
                m1,
                mid,
                n,
                u,
                k,
                q,
                length,
                v89,
                v15: v62 - ((v84 + v85) * 0.5).cross(u),
                globals: (l, a, e),
            },
            (zero_radius, moving),
        ) else {
            return -1;
        };
        c
    };
    let v34 = 10.0 * l;
    let [mut v37, mut v38, v39, v40] = c.bits;
    let e24 = (c.v35 - c.v24).abs();
    let e25 = (c.v35 - c.v25).abs();
    let v46 = if e25 < e24 { c.v25 } else { c.v24 };
    if jbe(e24, e25) {
        v37 = v39;
        v38 = v40;
    }
    if (v46 - c.v35).abs() > v34 {
        return -1;
    }
    let v47 = (d1 + d2) * 0.5;
    let t31 = c.v31 - v47;
    let t30 = c.v30 - v47;
    let h31 = (r - t31).abs();
    let h30 = (r - t30).abs();
    let v51 = if h31 < h30 { t31 } else { t30 };
    if jbe(h30, h31) {
        v37 = v38;
    }
    if (v51 - r).abs() > v34 {
        return -1;
    }
    let v52 = if a1.gm_type_f().0 != 0 || a2.gm_type_f().0 != 0 {
        0
    } else {
        let side = (f1 - f2).normalised();
        let direction = a3.gm_direction_f();
        if side.cross(Vec2::new(direction.y, -direction.x)) > -l {
            256
        } else {
            0
        }
    };
    v52 + 32 * i32::from(c.v23) + c.v63 + v37 + 8 * c.v70
}

/// The two candidates of `DCM2_r_cp_pp_l` for the position along the line (v24 and v25) and for the radius (v30 and
/// v31), with the position t (v35) of the geometry that moves and the bits of the root.
#[derive(Clone, Copy, Debug)]
struct PpLCandidates {
    /// The first position
    v24: f64,
    /// The second position
    v25: f64,
    /// The first radius
    v30: f64,
    /// The second radius
    v31: f64,
    /// The position of the geometry that moves: (m1 − h) · n
    v35: f64,
    /// The bit 32: one value and t < 0
    v23: bool,
    /// The bit 16 of one value
    v63: i32,
    /// The bit 8 (the values exchanged): 0 or 1
    v70: i32,
    /// The parts v37 thru v40 of the root for the selection of step 6: 4, 2, 3, 1, or 8, 6, 7, 5 for step 5
    bits: [i32; 4],
}

/// The values of the quadratic case of `DCM2_r_cp_pp_l` (step 4).
#[derive(Clone, Copy, Debug)]
struct PpLInput {
    /// The geometry that moves in `a1`
    m1: Vec2,
    /// The mid point h of the two partners
    mid: Vec2,
    /// The normal n of w
    n: Vec2,
    /// The direction u of the line
    u: Vec2,
    /// k = u × n
    k: f64,
    /// q = w · w
    q: f64,
    /// √q
    length: f64,
    /// v = ((d2 − d1)·w)/q
    v89: Vec2,
    /// v15 = v62 − (0.5·((f1 − f3) + (f2 − f3))) × u
    v15: f64,
    /// L, A, and E
    globals: (f64, f64, f64),
}

/// The quadratic case of `DCM2_r_cp_pp_l` (0x2e67f8 thru 0x2e6b5e, 0x2e6f00 thru 0x2e712b): the candidates, or
/// `None` for the root −1. O(1).
///
/// # Panics
///
/// For L > |j| with [`ZeroRadius::Stop`] (geometry slot 59 asks the frustum at 0x2e6f54, task K.5).
fn pp_l_candidates(x: PpLInput, (zero_radius, moving): (&mut ZeroRadius, usize)) -> Option<PpLCandidates> {
    let (l, _, e) = x.globals;
    let (k, q, v15) = (x.k, x.q, x.v15);
    let v76 = x.v89.dot(x.v89);
    let v17 = v76 - 1.0;
    let v74 = x.v89.cross(x.u);
    let v18 = v74.abs();
    if l > v18 {
        let allow = match *zero_radius {
            ZeroRadius::Answer(answer) => {
                *zero_radius = ZeroRadius::Used(answer);
                answer
            }
            ZeroRadius::Used(answer) => answer,
            ZeroRadius::Ask | ZeroRadius::Asked(..) => {
                *zero_radius = ZeroRadius::Asked(moving, crate::construct::geometry::frustum_read_count());
                return None;
            }
            ZeroRadius::Stop => panic!(
                "geometry slot 59 (allow_zero_radius) of DCM2_r_cp_pp_l (0x2e6f54) asks the frustum, and the caller \
                 of the root gives no answer: this caller comes with task K.5"
            ),
        };
        return zero_radius_candidates(&x, v17, allow);
    }
    let v19 = v76 - k * k;
    let v20 = k * v15 * v17;
    let v22 = (v15 * v15 - v74 * 0.25 * v74 * q) * v17;
    let square = l * l;
    let (mut v24, mut v25, one) = if jbe(square, v19.abs()) {
        let v57 = v20 * v20 - v22 * v19;
        if square > v57.abs() {
            let t = -v20 / v19;
            (t, t, false)
        } else {
            if jbe(v57, 0.0) {
                return None;
            }
            let root = d3u::maths::sqrt(v57);
            ((root - v20) / v19, (-v20 - root) / v19, false)
        }
    } else {
        if l * x.length > v20.abs() {
            return None;
        }
        let t = -v22 * 0.5 / v20;
        (t, t, true)
    };
    let v70 = if 0.0 > v74 {
        (v24, v25) = (v25, v24);
        1
    } else {
        0
    };
    let v26 = q * 0.25 * v17;
    let v29 = d3u::maths::sqrt(((v26 - v24 * v24) / v17).abs());
    let mut v30 = (v24 * k + v15) / v74;
    let mut v31 = (k * v25 + v15) / v74;
    if (v29 - v30.abs()).abs() > e && 0.1 > v18 {
        v30 = if 0.0 > v30 {
            -v29
        } else if jbe(v30, 0.0) {
            0.0 * v29
        } else {
            v29
        };
        let v32 = if 0.0 > v31 {
            -1.0
        } else if 0.0 < v31 {
            1.0
        } else {
            0.0
        };
        v31 = v32 * d3u::maths::sqrt((v26 - v25 * v25) / v17);
    }
    let v35 = (x.m1 - x.mid).dot(x.n);
    Some(PpLCandidates {
        v24,
        v25,
        v30,
        v31,
        v35,
        v23: one && 0.0 > v35,
        v63: if one { 16 } else { 0 },
        v70,
        bits: [4, 2, 3, 1],
    })
}

/// The path of `DCM2_r_cp_pp_l` for L > |j| (0x2e6f00 thru 0x2e7053) with `v17` = s − 1 and the answer `allow` of
/// `allow_zero_radius`. The candidates, or `None` for the root −1. O(1).
///
/// The position is −v15/k (twice), and the radii are ±√(v53/v55) with v53 = (((q·0.25)·(s − 1))·k)·k − v15² and
/// v55 = ((s − 1)·k)·k. The lower bound of v53/v55 is L, or 0 with `allow`, if A² ≤ |v55| (`jbe`). Else the root
/// is −1 without `allow`, and the bound is 0. A value less than the bound gives −1 (`ja`).
fn zero_radius_candidates(x: &PpLInput, v17: f64, allow: bool) -> Option<PpLCandidates> {
    let (l, a, _) = x.globals;
    let (k, q, v15) = (x.k, x.q, x.v15);
    let v24 = -v15 / k;
    let v53 = q * 0.25 * v17 * k * k - v15 * v15;
    let v55 = v17 * k * k;
    let ratio = v53 / v55;
    let bound = if jbe(a * a, v55.abs()) {
        if allow { 0.0 } else { l }
    } else {
        if !allow {
            return None;
        }
        0.0
    };
    if bound > ratio {
        return None;
    }
    let radius = d3u::maths::sqrt(ratio);
    Some(PpLCandidates {
        v24,
        v25: v24,
        v30: radius,
        v31: -radius,
        v35: (x.m1 - x.mid).dot(x.n),
        v23: false,
        v63: 0,
        v70: 0,
        bits: [8, 6, 7, 5],
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::construct::bond::tests::{circle, data, globals, line, point};
    use crate::construct::geometry::BondGeometry;
    use crate::model::kinds::ConstraintKind;

    /// A COINCIDENT bond of the geometry that moves `moving` to the partner `fixed`, with the root 1.
    fn bond(moving: BondGeometry<'static>, fixed: BondGeometry<'static>) -> BondData<'static> {
        BondData::with_root(
            Some(moving),
            Some(fixed),
            Some(data(ConstraintKind::COINCIDENT, 0.0)),
            false,
            1,
            0.0,
            globals(),
        )
    }

    #[test]
    fn the_root_of_a_centre_on_a_point_gives_the_side_of_the_centre() {
        // The partners (1, 0) and (−1, 0), and the centre partner at the origin: (m1 − f3) × (2, 0) = −2·cy.
        let make = |cy: f64| {
            let c = circle(0.0, cy, 1.0);
            [
                bond(c, point(1.0, 0.0)),
                bond(c, point(-1.0, 0.0)),
                bond(point(0.0, cy), point(0.0, 0.0)),
            ]
        };
        let [a1, a2, a3] = make(0.5);
        assert_eq!(r_cp_pp_p(&a1, &a2, &a3), 2);
        let [a1, a2, a3] = make(-0.5);
        assert_eq!(r_cp_pp_p(&a1, &a2, &a3), 1);
        // Two partners nearer than L give 0.
        assert_eq!(r_cp_pp_p(&a1, &a1, &a3), 0);
    }

    #[test]
    fn the_root_of_a_centre_on_a_point_and_a_tangent_line_gives_two_sides() {
        // The circle at (0, 1) through (1, 1), tangent to the line y = 0 with the direction (1, 0), with its centre on
        // the point (0, 1): (c − f3) × u2 = 0 and (f1 − c) · u2 = 1.
        let c = circle(0.0, 1.0, 1.0);
        let a1 = bond(c, point(1.0, 1.0));
        let a2 = bond(c, line((0.0, 0.0), (1.0, 0.0)));
        let a3 = bond(point(0.0, 1.0), point(0.0, 1.0));
        assert_eq!(r_cp_pl_p(&a1, &a2, &a3), 3);
        // A centre partner above the centre: (c − f3) × u2 = 0.5 gives the bit 1.
        let a3 = bond(point(0.0, 1.0), point(0.0, 1.5));
        assert_eq!(r_cp_pl_p(&a1, &a2, &a3), 4);
        // Below the centre: −0.5.
        let a3 = bond(point(0.0, 1.0), point(0.0, 0.5));
        assert_eq!(r_cp_pl_p(&a1, &a2, &a3), 3);
        // A point partner on the other side of the centre along the line: (f1 − c) · u2 = −1.
        let a1 = bond(c, point(-1.0, 1.0));
        assert_eq!(r_cp_pl_p(&a1, &a2, &a3), 1);
    }

    #[test]
    fn three_points_give_the_bit_256_for_a_counterclockwise_sequence() {
        let c = circle(0.0, 0.1, 0.9);
        let [p1, p2, p3] = [point(1.0, 0.0), point(0.0, 1.0), point(-1.0, 0.0)];
        let root = r_c_ppp(&bond(c, p1), &bond(c, p2), &bond(c, p3));
        assert!(root >= 0 && root & 256 != 0, "{root}");
        let root = r_c_ppp(&bond(c, p3), &bond(c, p2), &bond(c, p1));
        assert!(root >= 0 && root & 256 == 0, "{root}");
        // Two points at one position, or three points on a line, give −1.
        assert_eq!(r_c_ppp(&bond(c, p1), &bond(c, p1), &bond(c, p3)), -1);
        let on_line = point(0.0, 0.0);
        assert_eq!(r_c_ppp(&bond(c, p1), &bond(c, on_line), &bond(c, p3)), -1);
    }

    #[test]
    fn the_estimates_of_c_ppp_agree_with_the_system_for_no_perturbation() {
        // With Lg = 0, the estimate of the coefficient of r² is the coefficient of the system.
        let p = [Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0), Vec2::new(-1.0, 0.0)];
        let d = [0.25, -0.5, 0.125];
        let s = PppSystem::new(p, d);
        let [e7, _, e9] = c_ppp_estimate_errors(p, d, 0.0);
        assert!((e9 - s.v58).abs() < 1.0e-12, "{e9} {}", s.v58);
        assert!((e7 - (s.v74 - s.v72)).abs() < 1.0e-9, "{e7} {}", s.v74 - s.v72);
    }

    #[test]
    fn r_cp_pp_l_asks_the_zero_radius_answer_for_two_points_on_the_circle() {
        // The circle with the centre (0, 1) and the radius √2 through (1, 0) and (−1, 0), with its centre point on the
        // line y = 1. The signed distances are 0, thus j = 0 and the path of `allow_zero_radius`: the position −1 and
        // the radii ±√2. The nearer values give the root 5.
        let r = std::f64::consts::SQRT_2;
        let c = circle(0.0, 1.0, r);
        let (a1, a2) = (bond(c, point(1.0, 0.0)), bond(c, point(-1.0, 0.0)));
        let centre = bond(point(0.0, 1.0), line((0.0, 1.0), (1.0, 0.0)));
        let mut a3 = centre;
        let mut zero = ZeroRadius::Ask;
        assert_eq!(r_cp_pp_l(&a1, &a2, &mut a3, (&mut zero, 1)), -1);
        // The geometries have a cache, thus the read log stays empty.
        assert_eq!(zero, ZeroRadius::Asked(1, 0));
        for answer in [true, false] {
            let mut a3 = centre;
            let mut zero = ZeroRadius::Answer(answer);
            assert_eq!(r_cp_pp_l(&a1, &a2, &mut a3, (&mut zero, 1)), 5);
        }
        // The root of the bond of the centre: (m3 − f3) × u = 0 is not less than −Lg, thus 1.
        let mut a3 = centre;
        let _ = r_cp_pp_l(&a1, &a2, &mut a3, (&mut ZeroRadius::Answer(true), 1));
        let expected = if globals().root_writes { [1, 1] } else { [0, 0] };
        assert_eq!(a3.dimension.map(|d| d.roots), Some(expected));
    }

    #[test]
    fn r_cp_pp_l_with_a_line_of_the_centre_along_the_normal_gives_the_bit_16() {
        // The line x = 0 of the centre is the perpendicular bisector of (1, 0) and (−1, 0): k = 0, thus the parallel
        // branch.
        let c = circle(0.0, 1.0, std::f64::consts::SQRT_2);
        let (a1, a2) = (bond(c, point(1.0, 0.0)), bond(c, point(-1.0, 0.0)));
        let mut a3 = bond(point(0.0, 1.0), line((0.0, 0.0), (0.0, 1.0)));
        let root = r_cp_pp_l(&a1, &a2, &mut a3, (&mut ZeroRadius::Stop, 1));
        assert!(root > 0 && root & 16 != 0, "{root}");
        // Two partners at one position give −1.
        let mut a3 = bond(point(0.0, 1.0), line((0.0, 0.0), (0.0, 1.0)));
        assert_eq!(r_cp_pp_l(&a1, &a1, &mut a3, (&mut ZeroRadius::Stop, 1)), -1);
    }

    #[test]
    fn two_points_and_a_tangent_line_give_a_root() {
        // The circle through (−1, 1) and (1, 1), tangent to the line y = 0: the centre (0, 1) and the radius 1.
        let c = circle(0.0, 1.0, 1.0);
        let a1 = bond(c, point(-1.0, 1.0));
        let a2 = bond(c, point(1.0, 1.0));
        let mut a3 = bond(c, line((0.0, 0.0), (1.0, 0.0)));
        a3.kind = ConstraintKind::TANGENT;
        let root = r_c_ppl(&a1, &a2, &a3, false);
        assert!(root >= 1, "{root}");
        // Two partners at one position give −1.
        assert_eq!(r_c_ppl(&a1, &a1, &a3, false), -1);
    }
}
