//! The construction of a variable circle through two points with its centre on a line (task G.7):
//! `DCM2_t_cp_pp_l` (0x2e4ca0), with `DCM2_solve_quadratic` (0x8591b0) and `DCM2_dm_circle_radius` (0x38c020).
//!
//! The arithmetic follows the disassembly: each product and each sum is one rounding, in the sequence of the
//! instructions. `·` is `D3U_vec2::operator%` ([`Vec2::dot`]) and `×` is `D3U_vec2::operator*` ([`Vec2::cross`]).

use d3u::geom::Vec2;
use d3u::maths;

use crate::branch::jbe;
use crate::construct::bond::BondData;
use crate::construct::circle_centre::then_offset_1;
use crate::construct::dispatch::{FrustumAnswers, FrustumQuestion};
use crate::construct::non_rigid::{dm_signed_distance, t_c_pp};
use crate::measure::roots::CircleRoot;
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;
use crate::system::prepare::maxsd;

/// The flag 0x40 of the dimension data (+120): `DCM2_bond_data::alignment_specified` (0x2be100).
const ALIGNMENT_SPECIFIED: u32 = 0x40;

/// `DCM2_bond_data::alignment_specified()` (0x2be100): the flag 0x40 of the dimension data (+120). No dimension
/// data gives `false`. O(1).
fn alignment_specified(b: &BondData) -> bool {
    b.dimension.as_ref().is_some_and(|d| d.flags & ALIGNMENT_SPECIFIED != 0)
}

/// Divide each coordinate of `v` by `d`: `D3U_vec2::operator/(double)` (0xb5f130, `divpd`). O(1).
fn divided(v: Vec2, d: f64) -> Vec2 {
    Vec2::new(v.x / d, v.y / d)
}

/// `DCM2_g_misc::valid_radius(g, r)` (0x5d5a20) for the geometry that moves in the bond `bond` of the solver:
/// `true` if L is not more than r (`comisd` with `jbe`, thus a NaN is valid), `false` if r is less than −L. Else
/// geometry slot 59 (`allow_zero_radius`) gives the answer. O(1).
///
/// The result is `None` if the list of answers has no more answers ([`FrustumAnswers::answer`]).
///
/// # Panics
///
/// As [`FrustumAnswers::answer`].
pub fn valid_radius_answered(r: f64, linear: f64, answers: &mut FrustumAnswers, bond: usize) -> Option<bool> {
    if jbe(linear, r) {
        return Some(true);
    }
    if -linear > r {
        return Some(false);
    }
    answers.answer(FrustumQuestion::ZeroRadius(bond)).map(|a| a != 0)
}

/// The real roots of a·x² + b·x + c with the tolerance e: `DCM2_solve_quadratic(roots, a, b, c, e)` (0x8591b0).
/// The result is the number of roots and the roots, the smaller root first. O(1).
///
/// 1. If e > |a|: no root if e > |b|, else the root −c/b.
/// 2. Else d = b·b − 4a·c. One root −b·0.5/a if `maxsd`(e, b·b·e) > |d|. No root if 0 > d.
/// 3. Else the two roots (√d − b)·0.5/a and (−b − √d)·0.5/a. The original compares them with `comisd` and `jbe`.
///
/// The original does not write the array for no root. The port gives 0.0.
#[must_use]
pub fn solve_quadratic(a: f64, b: f64, c: f64, e: f64) -> (usize, [f64; 2]) {
    if e > a.abs() {
        if e > b.abs() {
            return (0, [0.0; 2]);
        }
        return (1, [-c / b, 0.0]);
    }
    let square = b * b;
    let d = square - 4.0 * a * c;
    if maxsd(e, square * e) > d.abs() {
        return (1, [-b * 0.5 / a, 0.0]);
    }
    if 0.0 > d {
        return (0, [0.0; 2]);
    }
    let s = maths::sqrt(d);
    let r1 = (s - b) * 0.5 / a;
    let r2 = (-b - s) * 0.5 / a;
    if r2 > r1 { (2, [r1, r2]) } else { (2, [r2, r1]) }
}

/// The radius of a circle at the distance `d` from a partner with the radius `rf`, for the value `v`:
/// `DCM2_dm_circle_radius(root, order, d, rf, v)` (0x38c020). O(1).
///
/// With the signs (s1, s2, s3) of the circle root (`DCM2_dm_circle_signs`) and w = s3·d − v: (w − s2·rf)·(−s1)
/// with `order`, else (w + s1·rf)·s2.
#[must_use]
pub fn dm_circle_radius(root: i32, order: bool, d: f64, rf: f64, v: f64) -> f64 {
    let [s1, s2, s3] = CircleRoot(root).signs();
    let w = f64::from(s3) * d - v;
    if order {
        (w - f64::from(s2) * rf) * f64::from(-s1)
    } else {
        (w + f64::from(s1) * rf) * f64::from(s2)
    }
}

/// The two candidates of `DCM2_t_cp_pp_l`: the position along the line through the two points (v113 and v40), the
/// radius (v38 and v39), and the position across that line (v109 and v37).
#[derive(Clone, Copy, Debug)]
struct Candidate {
    /// The factor of p1 − p2 from the middle point of p1 and p2
    along: f64,
    /// The radius of the circle
    radius: f64,
    /// The factor of the unit normal of p1 − p2
    across: f64,
}

/// The label of the decompiled code where the selection of the candidates continues.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Label {
    /// LABEL_43 (0x2e55b4): the bit 0 of the root selects the candidate
    L43,
    /// LABEL_45 (0x2e55cf): the first candidate moves the circle
    L45,
    /// LABEL_54 (0x2e584f): the radius tests of the bit 4 of the root − 1
    L54,
    /// LABEL_96 (0x2e5e54): the second radius test and the test of the two positions
    L96,
}

/// The values that the selection of the candidates reads.
struct Selection {
    /// The middle point of the two points (v133)
    middle: Vec2,
    /// p1 − p2 (v130)
    chord: Vec2,
    /// The unit normal of p1 − p2 (v136)
    normal: Vec2,
    /// The partner of the third bond (v129)
    p3: Vec2,
    /// The direction of the line (v135)
    u: Vec2,
    /// The value of the third bond (v106)
    v3: f64,
    /// The root − 1 (v123)
    k: i32,
    /// The direction of the line is almost parallel to p1 − p2 (v121)
    parallel: bool,
    /// The bit 0 of the root is clear, or the value of a path (v120)
    even: bool,
    /// L, the linear resolution (manager globals +88)
    linear: f64,
    /// Lg, the linear accuracy (g2 globals +88)
    accuracy: f64,
}

impl Selection {
    /// The centre of a candidate: (m + c·along) + n·across. O(1).
    fn centre(&self, c: &Candidate) -> Vec2 {
        (self.middle + self.chord * c.along) + self.normal * c.across
    }

    /// |(centre − p3) × u − v3|: the distance error of a centre from the line of the third bond. O(1).
    fn error(&self, centre: Vec2) -> f64 {
        ((centre - self.p3).cross(self.u) - self.v3).abs()
    }
}

/// Move a variable circle through the partners of the alias 0 of `a1` and `a2` (points or circles), with its centre
/// at a distance from the line of `a3` (to the centre): `DCM2_t_cp_pp_l(a1, a2, a3, root, T)` (0x2e4ca0). The
/// function writes T and gives the status 1 or 2, or 0. `bond` is the index of `a1` in the solver: geometry slot 59
/// (`allow_zero_radius`) of the geometry that moves in `a1` gives the answers. O(1).
///
/// With L, A, and E the manager globals +88, +96, and +104, Lg the g2 globals +88, d1 and d2 the signed distances of
/// `a1` and `a2` ([`dm_signed_distance`], |d| with the sign of the alignment byte +240 if the alignment is specified),
/// p1, p2, and p3 the partners, v3 the value of `a3`, k = root − 1, and u the direction of the line (−u for the root
/// 2 of the dimension data of `a3`, or of its local root):
///
/// 1. c = p1 − p2, x = c · c, and m = (p1 + p2)·0.5. The result is 0 if L² > x. n is the normal (ĉ.y, −ĉ.x) of
///    ĉ = c/√x, and v16 = u × n.
/// 2. Four paths give two candidates (a position along c, a radius, and a position along n):
///    - A > |v16| (the line is almost parallel to c): the radius comes from the difference of d1 and d2, or from the
///      radius of the circle (slot 54).
///    - L > |d2 − d1|: the roots of a quadratic ([`solve_quadratic`]).
///    - L not more than |√x − |d2 − d1||: a quadratic of the position along c. A line almost perpendicular to c
///      (L > |n′ × u|) asks geometry slot 59.
///    - Else: one candidate on the line ([`dm_circle_radius`]), or `DCM2_t_c_pp` if c is parallel to the line.
/// 3. The bits 0, 1, 3, 4, and 5 of k and the radius tests (`DCM2_g_misc::valid_radius`) select a candidate.
/// 4. The centre of the candidate is m + c·along + n·across. The status becomes 1 if the error of the centre from
///    the line is more than Lg. T gets the translation to the centre and `then_offset_1(radius − R)`.
///
/// The function can write the values (+64) of `a1` and `a2` (`DCM2_t_c_pp`). The result is 0 if the list of answers
/// has no more answers: the caller must ask the frustum ([`FrustumAnswers::asked`]).
///
/// # Panics
///
/// As [`dm_signed_distance`], [`then_offset_1`], `DCM2_t_c_pp`, and [`FrustumAnswers::answer`].
pub fn t_cp_pp_l(
    a1: &mut BondData,
    a2: &mut BondData,
    a3: &BondData,
    root: i32,
    t: &mut Transform2d,
    (answers, bond): (&mut FrustumAnswers, usize),
) -> TStatus {
    t_cp_pp_l_answered(a1, a2, a3, root, t, answers, bond).unwrap_or(TStatus::Failed)
}

/// [`t_cp_pp_l`] with `None` for a question with no answer.
#[allow(clippy::too_many_lines)]
fn t_cp_pp_l_answered(
    a1: &mut BondData,
    a2: &mut BondData,
    a3: &BondData,
    root: i32,
    t: &mut Transform2d,
    answers: &mut FrustumAnswers,
    bond: usize,
) -> Option<TStatus> {
    let g = a1.globals;
    let (l, angular, e, lg) = (g.linear, g.angular, g.epsilon, g.accuracy);
    let v3 = a3.value;
    let mut d1 = dm_signed_distance(a1.fixed.as_ref(), a1.value, a1.order, a1.root_argument, a1.view());
    let mut d2 = dm_signed_distance(a2.fixed.as_ref(), a2.value, a2.order, a2.root_argument, a2.view());
    if alignment_specified(a1) {
        d1 = d1.abs();
        if a1.alignment {
            d1 = -d1;
        }
    }
    if alignment_specified(a2) {
        d2 = d2.abs();
        if a2.alignment {
            d2 = -d2;
        }
    }
    let (p1, p2, p3) = (a1.gm_value_f(), a2.gm_value_f(), a3.gm_value_f());
    let chord = p1 - p2;
    let v131 = p2 - p3;
    let v132 = p1 - p3;
    let middle = (p1 + p2) * 0.5;
    let x = chord.dot(chord);
    if l * l > x {
        return Some(TStatus::Failed);
    }
    let v112 = maths::sqrt(x);
    let unit = divided(chord, v112);
    let mut u = a3.gm_direction_f();
    let root3 = a3.dimension.as_ref().map_or(a3.local_root, |d| d.root(1));
    if root3 == 2 {
        u = -u;
    }
    let k = root.wrapping_sub(1);
    let v119 = k & 4 != 0;
    let normal = Vec2::new(unit.y, -unit.x);
    let v16 = u.cross(normal);
    let v118 = 0.5 * (d1 + d2);
    let mut sel = Selection {
        middle,
        chord,
        normal,
        p3,
        u,
        v3,
        k,
        parallel: angular > v16.abs(),
        even: root & 1 == 0,
        linear: l,
        accuracy: lg,
    };
    let valid = |r: f64, answers: &mut FrustumAnswers| valid_radius_answered(r, l, answers, bond);
    let v20 = (d2 - d1).abs();
    // The candidates A (v113, v38, v109) and B (v40, v39, v37), the status v11, and the next label.
    let (mut a, mut b, mut status, label);
    if sel.parallel {
        let v110 = d1 + d2;
        let along = (p3.cross(u) + v3 - middle.cross(u)) / chord.cross(u);
        let v44 = d1 * d1;
        let v47 = x * (along * along + 0.25);
        let v100 = (v44 + d2 * d2) * 0.5;
        let (radius, v109, v37);
        if (d1 - d2).abs() > l {
            let v95 = ((x + x) * along - d2 * d2 + v44) * 0.5 / (d2 - d1);
            if !valid(v95, answers)? {
                return Some(TStatus::Failed);
            }
            let v75 = v95 * v95 + v110 * v95 + v100 - v47;
            if jbe(0.0, v75) {
                let s = maths::sqrt(v75);
                if k & 8 != 0 {
                    (v109, v37) = (-s, s);
                } else {
                    (v109, v37) = (s, -s);
                }
            } else {
                if -((lg + lg) * v95.abs()) > v75 {
                    return Some(TStatus::Failed);
                }
                (v109, v37) = (0.0, 0.0);
            }
            radius = v95;
        } else {
            if jbe(angular, along.abs()) {
                return Some(TStatus::Failed);
            }
            let mut r = a1.radius();
            let v48 = v110 * r + r * r + v100 - v47;
            if jbe(0.0, v48) {
                v109 = maths::sqrt(v48);
                v37 = -v109;
            } else {
                let v49 = v110 * v110 - (v100 - v47) * 4.0;
                if 0.0 > v49 {
                    return Some(TStatus::Failed);
                }
                let v50 = maths::sqrt(v49);
                r = (-v110 - v50) * 0.5;
                if jbe(r, l) {
                    r = 0.5 * (v50 - v110);
                }
                (v109, v37) = (0.0, 0.0);
                if !valid(r, answers)? {
                    return Some(TStatus::Failed);
                }
            }
            radius = r;
        }
        let v38 = radius + v118 - v118;
        a = Candidate {
            along,
            radius: v38,
            across: v109,
        };
        b = Candidate {
            along,
            radius: v38,
            across: v37,
        };
        status = 1;
        label = if !v119 {
            Label::L43
        } else if valid(v38, answers)? {
            Label::L96
        } else {
            a.across = v37;
            Label::L45
        };
    } else if l > v20 {
        let v109 = -(v3 - (middle - p3).cross(u)) / v16;
        let c = (d1 * d1 + d2 * d2) * 0.5 - x * 0.25 - v109 * v109;
        let (count, r) = solve_quadratic(1.0, d1 + d2, c, e);
        let (v55, v54) = match count {
            1 => {
                status = 1;
                (v118 + r[0], v118 + r[0])
            }
            2 => {
                status = 2;
                let radius = a1.radius();
                sel.even = jbe((radius - r[1]).abs(), (radius - r[0]).abs());
                (r[0] + v118, v118 + r[1])
            }
            _ => {
                status = 1;
                (v118 * -2.0, v118 * -2.0)
            }
        };
        a = Candidate {
            along: 0.0,
            radius: v55 - v118,
            across: v109,
        };
        b = Candidate {
            along: 0.0,
            radius: v54 - v118,
            across: v109,
        };
        label = Label::L54;
    } else if jbe(l, (v112 - v20).abs()) {
        let v124 = d2 - d1;
        let v140 = divided(chord * v124, x);
        let v108 = v140.dot(v140);
        let v24 = v108 - 1.0;
        let v89 = v140.cross(u);
        let v25 = v3 - ((v132 + v131) * 0.5).cross(u);
        let v28 = v89.abs();
        let (v35, v36, v109, v37);
        if jbe(l, v28) {
            let v61 = v108 - v16 * v16;
            let v62 = v16 * v25 * v24;
            let v64 = (v25 * v25 - v89 * 0.25 * v89 * x) * v24;
            let (mut first, mut second);
            if jbe(l * l, v61.abs()) {
                let v76 = v62 * v62 - v64 * v61;
                if jbe(l * l, v76.abs()) {
                    if jbe(v76, 0.0) {
                        return Some(TStatus::Failed);
                    }
                    let v80 = maths::sqrt(v76);
                    status = 2;
                    second = (-v62 - v80) / v61;
                    first = (v80 - v62) / v61;
                } else {
                    status = 1;
                    second = -v62 / v61;
                    first = second;
                }
            } else {
                if l * v112 > v62.abs() {
                    return Some(TStatus::Failed);
                }
                status = 1;
                second = -v64 * 0.5 / v62;
                first = second;
            }
            if 0.0 > v89 {
                (first, second) = (second, first);
            }
            let v66 = 0.25 * x * v24;
            let v68 = maths::sqrt(((v66 - first * first) / v24).abs());
            let mut p = (first * v16 + v25) / v89;
            let mut q = (v16 * second + v25) / v89;
            if (v68 - p.abs()).abs() > e && 0.1 > v28 {
                p = if 0.0 > p {
                    -v68
                } else if p > 0.0 {
                    v68
                } else {
                    0.0 * v68
                };
                let sign = if 0.0 > q {
                    -1.0
                } else if 0.0 < q {
                    1.0
                } else {
                    0.0
                };
                q = sign * maths::sqrt((v66 - second * second) / v24);
            }
            (v35, v36, v109, v37) = (p, q, first, second);
        } else {
            let v90 = v24 * v16 * v16;
            let v30 = x * 0.25 * v24 * v16 * v16 - v25 * v25;
            let allow = answers.answer(FrustumQuestion::ZeroRadius(bond))? != 0;
            let mut v32 = l;
            let v34 = v30 / v90;
            if l * l > v90.abs() {
                if !allow {
                    return Some(TStatus::Failed);
                }
                v32 = 0.0;
            } else if allow {
                v32 = 0.0;
            }
            if v32 > v34 {
                return Some(TStatus::Failed);
            }
            let s = maths::sqrt(v34);
            v37 = -v25 / v16;
            v109 = v37;
            let (r1, r2) = (s - v118, -s - v118);
            if r1 > 0.0 {
                sel.even = r2 > 0.0 && k & 2 != 0;
            } else if r2 > 0.0 {
                sel.even = true;
            }
            status = 2;
            (v35, v36) = (s, -s);
        }
        a = Candidate {
            along: v35 * v124 / x,
            radius: v35 - v118,
            across: v109,
        };
        b = Candidate {
            along: v36 * v124 / x,
            radius: v36 - v118,
            across: v37,
        };
        label = Label::L54;
    } else {
        let v21 = chord.cross(u);
        if l > v21.abs() {
            if ((middle - p3).cross(u) - v3).abs() > l {
                return Some(TStatus::Failed);
            }
            let r = t_c_pp(a1, a2, 0, false, t);
            return Some(if r == TStatus::Failed {
                TStatus::Failed
            } else {
                TStatus::Resolution
            });
        }
        let along = (v3 - (middle - p3).cross(u)) / v21;
        let v72 = ((middle + chord * along) - p1).length();
        let rf = if a1.f_a_circle() { a1.radius_f() } else { 0.0 };
        let radius = dm_circle_radius(a1.root_argument, a1.order, v72, rf, a1.value) + v118 - v118;
        a = Candidate {
            along,
            radius,
            across: 0.0,
        };
        b = a;
        status = 1;
        label = Label::L54;
    }
    let chosen = select(&sel, label, (&mut a, &mut b), &mut |r| valid(r, answers))?;
    let Some(c) = chosen else {
        return Some(TStatus::Failed);
    };
    if !valid(c.radius, answers)? {
        return Some(TStatus::Failed);
    }
    let centre = sel.centre(&c);
    if sel.error(centre) > lg {
        status = 1;
    }
    let circle = a1.moving();
    let view = a1.view();
    t.then_translate(centre - circle.value(view));
    then_offset_1(t, c.radius - circle.radius(view));
    Some(if status == 2 {
        TStatus::Exact
    } else {
        TStatus::Resolution
    })
}

/// The selection of a candidate of `DCM2_t_cp_pp_l` from the label `label` (0x2e55b4 thru 0x2e6249): the candidate
/// that goes to LABEL_45, or `Some(None)` for the status 0. `None` for a question with no answer. O(1).
///
/// - LABEL_54: without the bit 4 of k, LABEL_55. Else the radius of A must be valid for LABEL_96. Else LABEL_44
///   without the bit 0x10 of k, else LABEL_57.
/// - LABEL_96: the radius of B not valid gives LABEL_45 for a parallel line or without the bit 0x10, else LABEL_57.
///   Else the status is 0 if L is not more than the error of each centre. Then LABEL_55.
/// - LABEL_55: LABEL_57 for a line that is not parallel with the bit 0x10, else LABEL_43.
/// - LABEL_43: LABEL_44 if `even`, else LABEL_45. LABEL_44 copies B into A.
/// - LABEL_57: v56 and v57 are the radius tests of A and B. Only B valid gives LABEL_44. Only A valid gives
///   LABEL_45. Else, without the bit 0x20 of k, A stays if its position across is less than Lg (`cmpltsd`), else B.
///   With the bit 0x20, A stays if Lg is more than its position across, else B.
fn select(
    sel: &Selection,
    label: Label,
    (a, b): (&mut Candidate, &mut Candidate),
    valid: &mut impl FnMut(f64) -> Option<bool>,
) -> Option<Option<Candidate>> {
    /// The labels of the decompiled code, as the steps of the loop.
    #[derive(Clone, Copy)]
    enum Step {
        /// A label where a path of the candidates comes in
        At(Label),
        /// LABEL_55 (0x2e5861)
        L55,
        /// LABEL_57 (0x2e587d)
        L57,
        /// LABEL_44 (0x2e55bf)
        L44,
    }
    let (v119, v122, lg) = (sel.k & 4 != 0, sel.k & 0x10 != 0, sel.accuracy);
    let mut step = Step::At(label);
    loop {
        step = match step {
            Step::At(Label::L54) => {
                if !v119 {
                    Step::L55
                } else if valid(a.radius)? {
                    Step::At(Label::L96)
                } else if !v122 {
                    Step::L44
                } else {
                    Step::L57
                }
            }
            Step::At(Label::L96) => {
                if !valid(b.radius)? {
                    if sel.parallel || !v122 {
                        Step::At(Label::L45)
                    } else {
                        Step::L57
                    }
                } else {
                    let near_a = on_line(sel, a);
                    let near_b = on_line(sel, b);
                    if !near_a && !near_b {
                        return Some(None);
                    }
                    Step::L55
                }
            }
            Step::L55 => {
                if !sel.parallel && v122 {
                    Step::L57
                } else {
                    Step::At(Label::L43)
                }
            }
            Step::At(Label::L43) => {
                if sel.even {
                    Step::L44
                } else {
                    Step::At(Label::L45)
                }
            }
            Step::L44 => {
                *a = *b;
                Step::At(Label::L45)
            }
            Step::L57 => {
                let v56 = valid(a.radius)?;
                let v57 = valid(b.radius)?;
                if v57 && !v56 {
                    Step::L44
                } else if v56 && !v57 {
                    Step::At(Label::L45)
                } else if sel.k & 0x20 == 0 {
                    // `cmpltsd`: B.across < Lg keeps A, and a NaN takes B.
                    if jbe(lg, b.across) {
                        *a = *b;
                    }
                    Step::At(Label::L45)
                } else if lg > a.across {
                    Step::At(Label::L45)
                } else {
                    Step::L44
                }
            }
            Step::At(Label::L45) => return Some(Some(*a)),
        };
    }
}

/// The test of one centre in LABEL_96 (0x2e60a8 thru 0x2e6235): `true` if L is more than the error of the centre of
/// the candidate from the line (`comisd` with `setnbe`, thus `false` for a NaN). O(1).
fn on_line(sel: &Selection, c: &Candidate) -> bool {
    sel.linear > sel.error(sel.centre(c))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::construct::bond::tests::{circle, data, globals, line, point};
    use crate::construct::geometry::BondGeometry;
    use crate::model::kinds::ConstraintKind;

    /// A bond of the measured call: the circle that moves, the partner, the value bits, the order byte, the root
    /// argument, and the flags of the dimension data.
    fn bond(fixed: BondGeometry<'static>, value: u64, order: bool, root: i32, flags: u32) -> BondData<'static> {
        let f = f64::from_bits;
        let moving = circle(
            0.291_091_231_387_438_64,
            0.206_782_608_282_239_8,
            f(4_600_719_794_353_778_450),
        );
        let mut d = data(ConstraintKind::DISTANCE, f(value));
        d.flags = flags;
        let mut b = BondData::new(Some(moving), Some(fixed), Some(d), order, f(value), None, globals());
        (b.value, b.root_argument) = (f(value), root);
        b
    }

    /// The call of `DCM2_t_cp_pp_l` in the CAD model of the seed 2351 (size 30), measured with `gdb` at 0x2e4ca0:
    /// the row 1040, the root 4, and the bonds (1, 2, 0). The path asks geometry slot 59 at 0x2e529e, and the
    /// frustum gives 1. The status is 2, and T gets the bits of the original.
    #[test]
    fn the_call_of_the_cad_seed_2351() {
        let p1 = point(-0.112_989_683_096_776_07, 0.219_456_437_335_037_17);
        let p2 = point(-0.085_993_884_028_150_61, 1.019_000_824_365_955_2);
        let base = (-0.086_115_895_693_548_55, 1.015_387_160_552_069_7);
        let u = (-0.033_744_748_835_781_82, -0.999_430_483_788_647_5);
        let mut a1 = bond(p1, 0, true, 1, 0x2000_0000);
        let mut a2 = bond(p2, 0x3fe0_0000_0000_0000, false, 79, 0x3000_0007);
        let mut a3 = bond(line(base, u), 4_600_877_379_321_698_714, true, 0, 0x3000_0003);
        a3.to_centre = true;
        if let Some(d) = a3.dimension.as_mut() {
            d.roots[1] = 2;
        }
        assert_eq!(a1.moving().value(a1.view()).x, 0.291_091_231_387_438_64);
        let mut answers = FrustumAnswers {
            ask: true,
            ..FrustumAnswers::default()
        };
        let mut t = Transform2d::IDENTITY;
        let status = t_cp_pp_l(&mut a1, &mut a2, &a3, 4, &mut t, (&mut answers, 1));
        assert_eq!(status, TStatus::Failed);
        assert!(matches!(answers.asked, Some((FrustumQuestion::ZeroRadius(1), _))));
        let mut answers = FrustumAnswers {
            ask: true,
            answers: vec![1],
            ..FrustumAnswers::default()
        };
        let mut t = Transform2d::IDENTITY;
        assert_eq!(
            t_cp_pp_l(&mut a1, &mut a2, &a3, 4, &mut t, (&mut answers, 1)),
            TStatus::Exact
        );
        assert_eq!((answers.used, answers.asked), (1, None));
        assert_eq!(
            [t.offset_1, t.tx, t.ty].map(f64::to_bits),
            [0x3f82_042d_7c08_6b00, 0xbf72_8442_ecb4_95c0, 0xbf7d_1643_9c16_04e0]
        );
    }

    #[test]
    fn the_roots_of_solve_quadratic() {
        // (x − 1)(x − 3): the smaller root first.
        assert_eq!(solve_quadratic(1.0, -4.0, 3.0, 1.0e-15), (2, [1.0, 3.0]));
        // A double root and a negative discriminant.
        assert_eq!(solve_quadratic(1.0, -2.0, 1.0, 1.0e-15), (1, [1.0, 0.0]));
        assert_eq!(solve_quadratic(1.0, 0.0, 1.0, 1.0e-15).0, 0);
        // A linear equation: −c/b, and no root for b = 0.
        assert_eq!(solve_quadratic(0.0, 2.0, -3.0, 1.0e-15), (1, [1.5, 0.0]));
        assert_eq!(solve_quadratic(0.0, 0.0, 1.0, 1.0e-15).0, 0);
    }

    #[test]
    fn the_signs_of_dm_circle_radius() {
        // The root 4 has the signs (1, 1, 1): (d − v) − rf with the order byte, else (d − v) + rf.
        assert_eq!(dm_circle_radius(4, true, 3.0, 1.0, 0.5), -(2.5 - 1.0));
        assert_eq!(dm_circle_radius(4, false, 3.0, 1.0, 0.5), 2.5 + 1.0);
        // The root 1 has the signs (−1, 1, 1).
        assert_eq!(dm_circle_radius(1, true, 3.0, 1.0, 0.5), 2.5 - 1.0);
    }

    #[test]
    fn a_zero_radius_asks_and_a_negative_radius_is_not_valid() {
        let mut answers = FrustumAnswers {
            ask: true,
            answers: vec![0],
            ..FrustumAnswers::default()
        };
        assert_eq!(valid_radius_answered(1.0, 1.0e-8, &mut answers, 0), Some(true));
        assert_eq!(valid_radius_answered(-1.0, 1.0e-8, &mut answers, 0), Some(false));
        assert_eq!(valid_radius_answered(0.0, 1.0e-8, &mut answers, 0), Some(false));
        assert_eq!(valid_radius_answered(0.0, 1.0e-8, &mut answers, 2), None);
        assert!(matches!(answers.asked, Some((FrustumQuestion::ZeroRadius(2), _))));
    }
}
