//! The construction of a variable circle through a point, tangent to a line, and with its centre on a second line
//! (task G.7): `DCM2_t_cp_pl_l` (0x2e7320).
//!
//! The arithmetic follows the disassembly: each product and each sum is one rounding, in the sequence of the
//! instructions. `·` is `D3U_vec2::operator%` ([`Vec2::dot`]) and `×` is `D3U_vec2::operator*` ([`Vec2::cross`]).

use d3u::geom::Vec2;
use d3u::maths;

use super::t_cp_pp_l::valid_radius_answered;
use crate::branch::jbe;
use crate::construct::bond::BondData;
use crate::construct::circle_centre::then_offset_1;
use crate::construct::dispatch::{FrustumAnswers, FrustumQuestion};
use crate::construct::non_rigid::dm_signed_distance;
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;
use crate::system::prepare::maxsd;

/// The constant at 0xb89c40 (sin 5°): two lines with |u2 × u3| less than this value are almost parallel.
const ALMOST_PARALLEL: f64 = f64::from_bits(0x3fb6_4fd6_b8c2_8102);

/// Divide each coordinate of `v` by `d`: `D3U_vec2::operator/(double)` (0xb5f130, `divpd`). O(1).
fn divided(v: Vec2, d: f64) -> Vec2 {
    Vec2::new(v.x / d, v.y / d)
}

/// The normal (u.y, −u.x) of a direction: `D3U_vec2(u.y, −u.x)`. O(1).
fn normal(u: Vec2) -> Vec2 {
    Vec2::new(u.y, -u.x)
}

/// The signed distance of a bond: `DCM2_dm_signed_distance` with the partner (+8), the value (+64), the order byte
/// (+40), and the root argument (+44). O(1).
fn signed_distance(b: &BondData) -> f64 {
    dm_signed_distance(b.fixed.as_ref(), b.value, b.order, b.root_argument, b.view())
}

/// `DCM2_geometry::can_be_inverted()` (0x5bbb40) of the circle that moves in the bond `bond`: the answer comes from
/// the list of answers (the question [`FrustumQuestion::CanBeInverted`]), or `None`. O(1).
///
/// # Panics
///
/// As [`FrustumAnswers::answer`].
fn can_be_inverted(answers: &mut FrustumAnswers, bond: usize) -> Option<bool> {
    answers.answer(FrustumQuestion::CanBeInverted(bond)).map(|a| a != 0)
}

/// The status of a count of solutions (r14d of the original): 2 is `Exact`, 1 is `Resolution`. O(1).
fn status_of(count: i32) -> TStatus {
    if count == 2 {
        TStatus::Exact
    } else {
        TStatus::Resolution
    }
}

/// Move a variable circle through the partner of `a1` (a point or a circle), tangent to the line of `a2`, with its
/// centre at a distance from the line of `a3`: `DCM2_t_cp_pl_l(a1, a2, a3, root, T)` (0x2e7320). The function
/// writes T and gives the status 1 or 2, or 0. `bond` is the index of `a1` in the solver, and `inversion` is the
/// inversion flag word +376 of the circle ([`GeometrySolver::geometry_inversion`]). O(1).
///
/// With L, A, and E the manager globals +88, +96, and +104, Lg the g2 globals +88, d1 and d2 the signed distances of
/// `a1` and `a2`, f1, f2, and f3 the partners, v3 the value of `a3`, r the radius of the circle, k = root − 1, and u2
/// and u3 the directions of the two lines:
///
/// 1. u2 changes its sign for the alignment byte +240 of `a2` if the alignment is specified, else for the root 2 of
///    `a2` without the bit 0x10 of the root. u3 changes its sign for the root 2 of `a3`. Without a specified
///    alignment, u2 changes its sign again if −r − Lg is more than the current signed distance of `a2`.
/// 2. Two parallel lines (A > |u2 × u3|): the radius is ρ = s·v3 + (f3 − f2) × u2 − d2, with s the sign of u2 · u3.
///    With h = f2 × u2 + (d2 + ρ), n = (u2.y, −u2.x), q = h·n − f1, and a = −u2 · f1, the discriminant is
///    x = a² − (q · q − (d1 + ρ)²). One value t = −a if max(Lg²/E, 2·|q × u2|·L) is more than |x|, else the two
///    values √x − a and −a − √x, else the status 0. The centres are h·n + t·u2. The bit 0 of k selects one. With the
///    bit 2 of k, the bit 3 of k selects the centre on the correct side of the line of `a3`. |u2 × u3| > E gives the
///    status 1.
/// 3. Else b = (f3 − f1) × u3 + v3, e = (d2 − d1) + (f2 − f1) × u2, w = b·u2 − e·u3, and m = e − b·(u2 · u3). With
///    A ≤ |u2 · u3|, the values t are the roots of m² − (w · w)·(u2 · u3)² (one root if max(Lg, L²) is more than the
///    discriminant, else the status 0 for a discriminant of 0 or less). Else t = −(w · w)·0.5/m, or the status 0 if
///    L > |m|. A negative e exchanges the two values. The bit 0 of k selects t, the radius is ρ = t − d1, and the
///    centre is f1 + (b·u2)/(u2 × u3) + (−(ρ + d1 + e)·u3)/(u2 × u3).
/// 4. Two lines at less than 5° (0x3fb64fd6b8c28102) with |(f3 − f1) × u3|, |d1|, |d2|, and |v3| less than Lg: u3
///    changes its sign again for the root 2 of `a3`, ρ = |((f2 − f1) × u2)/((u2 × u3) ∓ 1)|, and the centre is
///    f1 ∓ ρ·u3 (− for the bit 3 of k).
/// 5. The radius must be valid (`DCM2_g_misc::valid_radius`) if the circle cannot become inverted
///    (`DCM2_geometry::can_be_inverted`, three calls). T gets the translation to the centre and `then_offset_1(|ρ| −
///    r)`. For a circle that can become inverted, a sign of ρ that is not the inversion bit toggles the inversion
///    flag (`DCM2_geometry::toggle_inversion_flag`).
///
/// The result is 0 if the list of answers has no more answers: the caller must ask the frustum
/// ([`FrustumAnswers::asked`]).
///
/// # Panics
///
/// For the toggle of the inversion flag (task G.7), and as [`dm_signed_distance`], [`then_offset_1`], and
/// [`FrustumAnswers::answer`].
///
/// [`GeometrySolver::geometry_inversion`]: crate::construct::dispatch::GeometrySolver::geometry_inversion
pub fn t_cp_pl_l(
    a1: &BondData,
    a2: &BondData,
    a3: &BondData,
    root: i32,
    t: &mut Transform2d,
    (answers, bond, inversion): (&mut FrustumAnswers, usize, u32),
) -> TStatus {
    t_cp_pl_l_answered(a1, a2, a3, root, t, (answers, bond, inversion)).unwrap_or(TStatus::Failed)
}

/// [`t_cp_pl_l`] with `None` for a question with no answer.
#[allow(clippy::too_many_lines, clippy::many_single_char_names)]
fn t_cp_pl_l_answered(
    a1: &BondData,
    a2: &BondData,
    a3: &BondData,
    root: i32,
    t: &mut Transform2d,
    (answers, bond, inversion): (&mut FrustumAnswers, usize, u32),
) -> Option<TStatus> {
    let g = a1.globals;
    let (l, angular, e, lg) = (g.linear, g.angular, g.epsilon, g.accuracy);
    let odd = root.wrapping_sub(1) & 1 != 0;
    let d1 = signed_distance(a1);
    let d2 = signed_distance(a2);
    let v3 = a3.value;
    let (f1, f2, f3) = (a1.gm_value_f(), a2.gm_value_f(), a3.gm_value_f());
    let w2 = f2 - f1;
    let w3 = f3 - f1;
    let mut u2 = a2.gm_direction_f();
    let root_of = |b: &BondData| b.dimension.as_ref().map_or(b.local_root, |d| d.root(1));
    if a2.alignment_specified() {
        if a2.alignment {
            u2 = -u2;
        }
    } else if root_of(a2) == 2 && root & 0x10 == 0 {
        u2 = -u2;
    }
    let mut u3 = a3.gm_direction_f();
    if root_of(a3) == 2 {
        u3 = -u3;
    }
    let r = a1.radius();
    if !a2.alignment_specified() {
        let current = super::current_signed_distance(a2);
        if -r - lg > current {
            u2 = -u2;
        }
    }
    let tolerance = maxsd(lg, l * l);
    let cosine = u2.dot(u3);
    let sine = u2.cross(u3);
    let sine_abs = sine.abs();
    let (rho, centre, count);
    if angular > sine_abs {
        let positive = u2.dot(u3) > 0.0;
        let s = f64::from(2 * i32::from(positive) - 1);
        let radius = s * v3 + (f3 - f2).cross(u2) - d2;
        if !can_be_inverted(answers, bond)? && !valid_radius_answered(radius, l, answers, bond)? {
            return Some(TStatus::Failed);
        }
        let h = f2.cross(u2) + (d2 + radius);
        let a = (-u2).dot(f1);
        let q = normal(u2) * h - f1;
        let x = a * a - (q.dot(q) - (d1 + radius) * (d1 + radius));
        let v50 = lg * lg / e;
        let along = q.cross(u2).abs();
        let (t1, t2);
        let mut n = if maxsd(v50, (along + along) * l) > x.abs() {
            (t1, t2) = (-a, -a);
            1
        } else {
            if jbe(x, 0.0) {
                return Some(TStatus::Failed);
            }
            let root_x = maths::sqrt(x);
            (t1, t2) = (root_x - a, -a - root_x);
            2
        };
        let p1 = normal(u2) * h + u2 * t1;
        let p2 = normal(u2) * h + u2 * t2;
        let mut c = if odd { p2 } else { p1 };
        if root & 4 != 0 {
            let side = |p: Vec2| 8 * i32::from((f1 - p).dot(u3) > -l);
            let (s1, s2) = (side(p1), side(p2));
            let wanted = root & 8;
            if wanted == s1 && wanted != s2 {
                c = p1;
            } else if wanted != s1 && wanted == s2 {
                c = p2;
            }
        }
        if sine_abs > e {
            n = 1;
        }
        (rho, centre, count) = (radius, c, n);
    } else {
        let b = w3.cross(u3) + v3;
        let v56 = (d2 - d1) + w2.cross(u2);
        let w = u2 * b - u3 * v56;
        let m = v56 - b * cosine;
        let ww = w.dot(w);
        let (mut t1, mut t2, n);
        if jbe(angular, cosine.abs()) {
            let square = cosine * cosine;
            let discriminant = m * m - ww * square;
            if tolerance > discriminant.abs() {
                n = 1;
                t1 = -m / square;
                t2 = t1;
            } else {
                if jbe(discriminant, 0.0) {
                    return Some(TStatus::Failed);
                }
                let s = maths::sqrt(discriminant);
                n = 2;
                t1 = (s - m) / square;
                t2 = (-m - s) / square;
            }
        } else {
            if l > m.abs() {
                return Some(TStatus::Failed);
            }
            n = 1;
            t1 = -ww * 0.5 / m;
            t2 = t1;
        }
        if 0.0 > v56 {
            (t1, t2) = (t2, t1);
        }
        let mut radius = if odd { t2 - d1 } else { t1 - d1 };
        let mut c = f1 + divided(u2 * b, sine);
        c = c + divided(u3 * -(radius + d1 + v56), sine);
        let small = |x: f64| lg > x.abs();
        if ALMOST_PARALLEL > sine_abs && small(w3.cross(u3)) && small(d1) && small(d2) && small(v3) {
            if root_of(a3) == 2 {
                u3 = -u3;
            }
            // The original also computes the length of the change of the centre, and it does not use it.
            if root & 8 != 0 {
                radius = (w2.cross(u2) / (sine - 1.0)).abs();
                c = f1 - u3 * radius;
            } else {
                radius = (w2.cross(u2) / (sine + 1.0)).abs();
                c = f1 + u3 * radius;
            }
        }
        (rho, centre, count) = (radius, c, n);
    }
    if !can_be_inverted(answers, bond)? && !valid_radius_answered(rho, l, answers, bond)? {
        return Some(TStatus::Failed);
    }
    t.then_translate(centre - a1.gm_value());
    then_offset_1(t, rho.abs() - a1.radius());
    if can_be_inverted(answers, bond)? {
        let inverted = inversion & 4 != 0;
        if (0.0 > rho && !inverted) || (rho > 0.0 && inverted) {
            super::not_ported_root(
                "DCM2_geometry::toggle_inversion_flag of DCM2_t_cp_pl_l",
                0x66_36e0,
                "G.7",
            );
        }
    }
    Some(status_of(count))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::construct::bond::BondGlobals;
    use crate::construct::bond::tests::{circle, data, globals, line, point};
    use crate::construct::geometry::BondGeometry;
    use crate::model::kinds::ConstraintKind;

    /// A value from its bits.
    fn f(bits: u64) -> f64 {
        f64::from_bits(bits)
    }

    /// The globals of the CAD models: Lg is 1.6653345369377348e-14 (the bonds of the port in the two models).
    fn cad_globals() -> BondGlobals {
        BondGlobals {
            accuracy: 1.665_334_536_937_734_8e-14,
            ..globals()
        }
    }

    /// A bond of the circle `moving`: the partner, the type, the value, the order byte, the root argument, the
    /// root 1 of the dimension data, and the byte "to the centre".
    #[allow(clippy::too_many_arguments)]
    fn bond(
        moving: BondGeometry<'static>,
        fixed: BondGeometry<'static>,
        kind: ConstraintKind,
        value: f64,
        order: bool,
        root: i32,
        root1: i32,
        to_centre: bool,
    ) -> BondData<'static> {
        let mut d = data(kind, value);
        d.roots[1] = root1;
        let mut b = BondData::with_root(Some(moving), Some(fixed), Some(d), order, root, value, cad_globals());
        b.to_centre = to_centre;
        b
    }

    /// Run the construction with the answers `false` for each question of `can_be_inverted`. The result is the
    /// status, T, and the number of the questions.
    fn run(a: &[BondData<'static>; 3], root: i32) -> (TStatus, Transform2d, usize) {
        let mut answers = FrustumAnswers {
            ask: true,
            answers: vec![0; 3],
            ..FrustumAnswers::default()
        };
        let mut t = Transform2d::IDENTITY;
        let status = t_cp_pl_l(&a[0], &a[1], &a[2], root, &mut t, (&mut answers, 0, 0));
        assert_eq!(answers.asked, None);
        (status, t, answers.used)
    }

    /// The first call of `DCM2_t_cp_pl_l` in the CAD model of the seed 18531 (size 30), measured with `gdb` at
    /// 0x2e7320: the two lines are parallel, the root is 1, and `can_be_inverted` gives 0 three times. The original
    /// translates by (0xbf2b67c39882f000, 0x3f430d27eacc7800) and gives the radius 0x3fd999999999999a and the status
    /// 2.
    #[test]
    fn the_parallel_lines_of_the_cad_seed_18531() {
        let c = circle(f(0xbfc9_9999_9999_999a), f(0x3ff1_9999_9999_999a), 0.4);
        let u = (f(0xbfef_fffd_c91d_3972), f(0xbf57_cf32_1b1f_94d8));
        let base = (f(0x3fdf_fffb_20d9_e4c7), f(0x3fe6_737e_c1f5_515f));
        let p = point(f(0x3fe0_b386_eaec_feea), f(0x3fe6_73c1_8c93_46b8));
        let value = f(0x3fdb_3333_3333_3334);
        let a = [
            bond(c, p, ConstraintKind::DISTANCE, value, false, 79, 0, false),
            bond(c, line(base, u), ConstraintKind::TANGENT, 0.0, false, 79, 1, false),
            bond(
                point(c_x(&c), c_y(&c)),
                line(base, u),
                ConstraintKind::DISTANCE,
                0.4,
                true,
                0,
                1,
                true,
            ),
        ];
        let (status, t, used) = run(&a, 1);
        assert_eq!((status, used), (TStatus::Exact, 3));
        assert_eq!(
            [t.tx, t.ty, t.offset_1].map(f64::to_bits),
            [0xbf2b_67c3_9882_f000, 0x3f43_0d27_eacc_7800, 0]
        );
    }

    /// The first call of `DCM2_t_cp_pl_l` in the CAD model of the seed 73 (size 30), measured with `gdb` at
    /// 0x2e7320: the two lines are perpendicular, the root is 6, and the test of the almost parallel lines does not
    /// apply. The original translates by (0, 0xbfae05e0b11c2200) and gives `then_offset_1` the value
    /// 0xbf957552b8704f10 (the radius 0x3fdc3da5b0e40427) and the status 1.
    #[test]
    fn the_perpendicular_lines_of_the_cad_seed_73() {
        let c = circle(
            f(0x3fd0_c118_eb65_01db),
            f(0x3ff3_c477_c255_8775),
            f(0x3fdd_94fa_dc6b_0918),
        );
        let tangent = line((f(0x3fd0_c118_eb65_01df), f(0x3fe7_89be_a127_4ab7)), (1.0, 0.0));
        let centre = line(
            (f(0x3fd0_c118_eb65_01e1), f(0xbfe4_c808_853f_bca8)),
            (f(0xbcaa_7939_4c9e_8a0a), 1.0),
        );
        let p = point(f(0xbfc4_61ca_5b16_b10a), f(0x3ff0_b722_4591_aa3a));
        let coincident = ConstraintKind::COINCIDENT;
        let a = [
            bond(c, p, coincident, 0.0, true, 1, 0, false),
            bond(c, tangent, ConstraintKind::TANGENT, 0.0, false, 79, 2, false),
            bond(point(c_x(&c), c_y(&c)), centre, coincident, 0.0, true, 0, 1, true),
        ];
        let (status, t, used) = run(&a, 6);
        assert_eq!((status, used), (TStatus::Resolution, 2));
        assert_eq!(
            [t.tx, t.ty, t.offset_1].map(f64::to_bits),
            [0, 0xbfae_05e0_b11c_2200, 0xbf95_7552_b870_4f10]
        );
    }

    #[test]
    fn a_circle_that_can_become_inverted_asks_the_frustum_and_stops_at_the_toggle() {
        let c = circle(0.0, 2.0, 1.0);
        let p = point(1.0, 2.0);
        let a = [
            bond(c, p, ConstraintKind::COINCIDENT, 0.0, true, 1, 0, false),
            bond(
                c,
                line((0.0, 0.0), (1.0, 0.0)),
                ConstraintKind::TANGENT,
                0.0,
                false,
                79,
                0,
                false,
            ),
            bond(
                point(0.0, 2.0),
                line((0.0, 0.0), (0.0, 1.0)),
                ConstraintKind::COINCIDENT,
                0.0,
                true,
                0,
                0,
                true,
            ),
        ];
        let mut answers = FrustumAnswers {
            ask: true,
            ..FrustumAnswers::default()
        };
        let mut t = Transform2d::IDENTITY;
        assert_eq!(
            t_cp_pl_l(&a[0], &a[1], &a[2], 1, &mut t, (&mut answers, 0, 0)),
            TStatus::Failed
        );
        assert!(matches!(answers.asked, Some((FrustumQuestion::CanBeInverted(0), _))));
        // The answer 1 for each question: the radius of this root is negative, thus the inversion bit gives no
        // toggle. The test of the radius does not occur.
        let mut answers = FrustumAnswers {
            ask: true,
            answers: vec![1; 3],
            ..FrustumAnswers::default()
        };
        let mut t = Transform2d::IDENTITY;
        let status = t_cp_pl_l(&a[0], &a[1], &a[2], 1, &mut t, (&mut answers, 0, 4));
        assert_ne!(status, TStatus::Failed);
        assert_eq!(answers.used, 2);
        // Without the inversion bit, the negative radius toggles the flag: a named stop.
        let stop = std::panic::catch_unwind(|| {
            let mut answers = FrustumAnswers {
                ask: true,
                answers: vec![1; 3],
                ..FrustumAnswers::default()
            };
            let mut t = Transform2d::IDENTITY;
            t_cp_pl_l(&a[0], &a[1], &a[2], 1, &mut t, (&mut answers, 0, 0))
        });
        let text = *stop.expect_err("a panic").downcast::<String>().expect("a text");
        assert!(text.contains("toggle_inversion_flag"), "{text}");
    }

    /// The x coordinate of the centre of a circle.
    fn c_x(c: &BondGeometry) -> f64 {
        c.value(&globals().view).x
    }

    /// The y coordinate of the centre of a circle.
    fn c_y(c: &BondGeometry) -> f64 {
        c.value(&globals().view).y
    }
}
