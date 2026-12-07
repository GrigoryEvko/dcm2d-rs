//! The s index of a circle that the solver moves with its radius (task G.7): `DCM2_geometry_solver::
//! s_index_from_two_non_rigid` (0x58b4b0) and `DCM2_singular_index_ud` (0x96dfc0).
//!
//! `s_index_from_two` (0x58b650) calls the non-rigid function when the byte +1656 is clear and the geometry of the
//! solver (+1672) has the type 2 (a circle). `calculate_s_index` (0x90fa80) gives such a solver for a variable circle.
//!
//! The root of the same solver: `DCM2_geometry_solver::variable_circle_root_from_two_non_rigid` (0x58cc10), with
//! `DCM2_r_c_pl` (0x2e2810).

use std::f64::consts::FRAC_PI_4;

use d3u::geom::Vec2;
use d3u::maths;

use super::bond::{BondData, RADIUS_TYPE_BITS};
use super::circle_centre::valid_radius;
use super::circle_centre::{t_c_cp_1d, then_offset_1};
use super::circle_three::{
    current_signed_distance, r_c_ppp, r_cp_pp_l, t_c_pll, t_c_ppl, t_c_ppp, t_cp_ll_l, t_cp_ll_p, t_cp_pl_l, t_cp_pl_p,
    t_cp_pp_l,
};
use super::dispatch::{FrustumQuestion, GeometrySolver, SolverGeometry};
use super::geometry::{BondGeometry, ViewContext};
use super::points_lines::two_bonds::{r_2d, t_2d};
use super::points_lines::{r_p_l, r_p_p, t_p_l, t_p_p};
use super::s_index::singular_index;
use crate::branch::{jb, jbe};
use crate::measure::correct_points::gm_has_two_sides;
use crate::measure::dimension_points::gm_projected_point;
use crate::measure::roots::CircleRoot;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;
use crate::model::view::ApplyState;
use crate::resolve::s_index::{SIndex, SIndexCase};
use crate::system::dynamic_root::{LOOP_PARAMETRIC_REVERSAL, adjust_roots_for_swapped_centres, dimension_root_changed};

/// The root function that `circle_inverted` (0x590030) calls with the moved copies of the bonds.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum InversionRoot {
    /// `DCM2_r_c_ppp` (0x2eeec0), after `DCM2_t_c_ppp`
    CPpp,
    /// `DCM2_r_cp_pp_l` (0x2e64c0), after `DCM2_t_cp_pp_l`
    CpPpL,
}

/// The three bonds 0, 1, and 2 of `bonds` in the sequence `order`, for mutable access. O(1).
///
/// # Panics
///
/// If `bonds` has less than three bonds, or if `order` is not a sequence of 0, 1, and 2.
fn three_bonds<'b, 'a>(
    bonds: &'b mut [BondData<'a>],
    order: [usize; 3],
) -> (&'b mut BondData<'a>, &'b mut BondData<'a>, &'b mut BondData<'a>) {
    let [b0, b1, b2, ..] = bonds else {
        panic!("a construction of three bonds needs three bonds in the solver");
    };
    match order {
        [0, 1, 2] => (b0, b1, b2),
        [0, 2, 1] => (b0, b2, b1),
        [1, 0, 2] => (b1, b0, b2),
        [1, 2, 0] => (b1, b2, b0),
        [2, 0, 1] => (b2, b0, b1),
        [2, 1, 0] => (b2, b1, b0),
        _ => panic!("the sequence {order:?} of three bonds is not a sequence of 0, 1, and 2"),
    }
}

/// Panic for a function of the non-rigid s index that this port does not have yet.
fn not_ported(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) comes with task {task}")
}

/// An s index with a value and a case.
const fn index(value: f64, case: i32) -> SIndex {
    SIndex {
        value,
        case: SIndexCase(case),
    }
}

/// The star type 64 that `s_index_from_two_non_rigid` does not use.
const STAR_64: ConstraintKind = ConstraintKind(64);

/// The count of constraints of the two bonds that is equal to the freedoms of a circle (3).
const ALL_FREEDOMS: i32 = 3;

/// Return `true` if a bond holds the centre of the circle: the byte +129 (to the centre), or the type of the
/// geometry that moves (+140) is 0. The original calculates it for each bond at its start (0x58b4c2 thru 0x58b4ed).
fn to_centre(b: &BondData) -> bool {
    b.to_centre || b.moving_kind == GeometryKind::POINT
}

/// `DCM2_s_c_ll(a1, a2)` (0x2e1fc0): the value of two line partners of a circle is always 1.0.
const fn s_c_ll(_: &BondData, _: &BondData) -> f64 {
    1.0
}

/// Divide each coordinate of `v` by `d`: `D3U_vec2::operator/=(double)` (0xb5f150, `divpd`).
fn divided(v: Vec2, d: f64) -> Vec2 {
    Vec2::new(v.x / d, v.y / d)
}

/// The value of a variable circle with two partners of the alias 0 (points or circles): `DCM2_s_c_pp(a1, a2)`
/// (0x2e3810). O(1).
///
/// With L and A the linear and angular resolutions of `a1` (manager globals +88 and +96), C the byte "correct s
/// indices required" (g2 globals +8), c the centre of the circle (`gm_value`), and p1 and p2 the partners
/// (`gm_value_f`):
///
/// 1. u1 = c − p1 and u2 = c − p2 of the two bonds, w = p1 − p2, and x = |w|. The directions are parallel (P) if
///    |u1| > L and |u2| > L, and then, with u1 and u2 as unit vectors (`divpd`): if x > L, A > |u1 × u2| and
///    A > |u1 × w|. Else A > |u1 × u2|. A NaN gives no P.
/// 2. s1 and s2 are the signed distances of the two bonds ([`current_signed_distance`]). The side ki is 1 if
///    si > L (`setnbe`), else −1.
/// 3. qi is the dimension point of the bond i minus pi, and mi = |qi|.
/// 4. With P, |r1| > L, and |r2| > L, for the radii ri of the circles of the two bonds (slot 54 with `true`): e1 and
///    e2 are (k1·u1, k2·q2 if m2 > L, else k2·u2) for m1 ≤ L. For m1 > L they are (k1·q1, k2·u2) if m2 ≤ L, else the
///    unit vectors (k1·q1/m1, k2·q2/m2). The result is −1.0 if C is set and e1·e2 > L.
/// 5. The result is 0.0 if L > |x| and not C.
/// 6. If k1 = k2 = −1, the result is 1.0. If k1 = k2 = 1, it is |cos(2·atan2(||s2| − |s1||, x))|.
/// 7. Else, with t = atan2(|s1|, x + |s2|) for k1 = 1, or t = atan2(|s2|, x + |s1|) for k1 = −1, the result is
///    |sin(4·t)|.
///
/// The original also calculates u1 × u2 at the start of the step 6 (0x2e3b80), and does not use it. The comparisons
/// use `comisd` with `jbe` and `ja`, thus a NaN in L > |x| goes to the step 6.
///
/// # Panics
///
/// As [`current_signed_distance`], [`BondData::dimension_point`], and [`BondData::radius`].
fn s_c_pp(a1: &BondData, a2: &BondData) -> f64 {
    let (linear, angular) = (a1.globals.linear, a1.globals.angular);
    let correct = a1.globals.correct_s_indices;
    let (p1, p2) = (a1.gm_value_f(), a2.gm_value_f());
    let (mut u1, mut u2) = (a1.gm_value() - p1, a2.gm_value() - p2);
    let w = p1 - p2;
    let (l1, l2, x) = (u1.length(), u2.length(), w.length());
    // 0x2e395e thru 0x2e3c9d.
    let parallel = if jbe(l1.abs(), linear) || jbe(l2.abs(), linear) {
        false
    } else {
        u1 = divided(u1, l1);
        u2 = divided(u2, l2);
        let c = u1.cross(u2).abs();
        if jbe(x, linear) {
            angular > c
        } else if jbe(angular, c) {
            false
        } else {
            angular > u1.cross(w).abs()
        }
    };
    let (s1, s2) = (current_signed_distance(a1), current_signed_distance(a2));
    // `setnbe` and `lea edx, [rcx+rcx-1]` (0x2e39bf thru 0x2e39d3).
    let side = |s: f64| if s > linear { 1 } else { -1 };
    let (k1, k2): (i32, i32) = (side(s1), side(s2));
    let (f1, f2) = (f64::from(k1), f64::from(k2));
    let (mut q1, mut q2) = (a1.dimension_point() - p1, a2.dimension_point() - p2);
    let (m1, m2) = (q1.length(), q2.length());
    // 0x2e3a6b thru 0x2e3ac0: `comisd |r|, L` with `jbe` for each radius.
    if parallel && a1.radius().abs() > linear && a2.radius().abs() > linear {
        let (e1, e2) = if jbe(m1, linear) {
            (u1 * f1, if jbe(m2, linear) { u2 } else { q2 } * f2)
        } else if m2 > linear {
            q1 = divided(q1, m1);
            q2 = divided(q2, m2);
            (q1 * f1, q2 * f2)
        } else {
            (q1 * f1, u2 * f2)
        };
        // 0x2e3d38 thru 0x2e3d6f: the value −1.0 needs C. Without C, the test of the step 5 follows.
        if correct && e1.dot(e2) > linear {
            return -1.0;
        }
    }
    if linear > x.abs() && !correct {
        return 0.0;
    }
    let (d1, d2) = (s1.abs(), s2.abs());
    if k1 == k2 {
        if k1 == -1 {
            return 1.0;
        }
        let t = maths::atan2((d2 - d1).abs(), x);
        return maths::cos(t + t).abs();
    }
    let t = if k1 == 1 {
        maths::atan2(d1, x + d2)
    } else {
        maths::atan2(d2, x + d1)
    };
    maths::sin(t * 4.0).abs()
}

/// The value of a variable circle with a point partner (the bond `a1`) and a line partner (the bond `a2`):
/// `DCM2_s_c_pl(a1, a2)` (0x2e2920). O(1).
///
/// With L the linear resolution of `a1` (manager globals +88), the steps are:
///
/// 1. d1 and d2 are the absolute values of the signed distances of `a1` and `a2` ([`current_signed_distance`]).
///    The side s is 1 if the signed distance of `a2` is more than L (`setnbe`), else −1.
/// 2. h is the cross product of (point − base of the line) and the direction of the line. u is the vector from the
///    point to the centre of the circle. If |u| > L (`ja`), u becomes a unit vector (two divisions, `divpd`). The
///    original also calculates the cross product of u and the direction, and does not use it (0x2e2c06).
/// 3. r is the radius of the circle of `a2` (slot 54 with `true`). With k the cross product of (centre − base) and
///    the direction, and t = r + s·d2: the sign g is −1 if 0 > k and t > 0, or if 0 > k is false and t > 0 is false.
///    Else g is 1. If L > |t|, g is 1 if 0 < h, else −1 (`cmpnltsd` with `blendvpd`, thus a NaN gives −1).
/// 4. If L > d1 is false (`ja` not taken): v = (s·d2 − g·h) / d1. If L − 1 > v (`jbe` not taken), the result is 1.0.
///    Else it is `cos(atan(v) + π/4)`.
/// 5. If L > d1 and L ≤ d2 (`jbe`), with e = g·h: 1 − d2/e for s = 1. Else 1.0 for e > 0, and 1 + e/d2 for e ≤ 0.
/// 6. If L > d1 and L > d2: |u·direction| if the byte "correct s indices required" (g2 globals +8) is set and
///    L > |h|. Else 1.0.
///
/// Measured in `x2_comsol_circles` (five calls, all from the row 4 of [`singular_index_ud`]): k < 0 and t > 0 in
/// each call, thus g = −1. The calls 1 and 2 take the `atan` path, and the calls 3 thru 5 give 1.0. The other
/// branches are from the disassembly.
///
/// # Panics
///
/// As [`current_signed_distance`] and [`BondData::radius`].
fn s_c_pl(a1: &BondData, a2: &BondData) -> f64 {
    let linear = a1.globals.linear;
    let correct = a1.globals.correct_s_indices;
    let d1 = current_signed_distance(a1).abs();
    // The original calls `current_signed_distance(a2)` two times (0x2e2920, the decompiled lines 35 and 37). A line
    // with no cache reads its base point and its direction at each call.
    let d2 = current_signed_distance(a2).abs();
    let side: i32 = if current_signed_distance(a2) > linear { 1 } else { -1 };
    let base = a2.gm_value_f();
    let direction = a2.gm_direction_f();
    let point = a1.gm_value_f();
    let h = (point - base).cross(direction);
    let mut u = a2.gm_value() - point;
    if u.length() > linear {
        u = divided(u, u.length());
    }
    let r = a2.radius();
    let k = (a2.gm_value() - base).cross(direction);
    let sd2 = f64::from(side) * d2;
    let t = r + sd2;
    // `comisd 0, k` with `ja` (0x2e2a95), then `comisd t, 0` with `ja` in each of the two paths.
    let mut g = if (0.0 > k) == (t > 0.0) { -1.0 } else { 1.0 };
    // 0x2e2ad5 thru 0x2e2af6: `cmpnltsd` of 0 and h.
    if linear > t.abs() {
        g = if 0.0 < h { 1.0 } else { -1.0 };
    }
    // 0x2e2afb: `comisd L, d1` with `ja`.
    if linear > d1 {
        if jbe(linear, d2) {
            let e = g * h;
            if side == 1 {
                return 1.0 - d2 / e;
            }
            return if e > 0.0 { 1.0 } else { 1.0 + e / d2 };
        }
        if correct && linear > h.abs() {
            return u.dot(direction).abs();
        }
        return 1.0;
    }
    let v = (sd2 - g * h) / d1;
    if jbe(linear - 1.0, v) {
        maths::cos(maths::atan(v) + FRAC_PI_4)
    } else {
        1.0
    }
}

/// The root of a variable circle with a point partner (the bond `a1`) and a line partner (the bond `a2`):
/// `DCM2_r_c_pl(a1, a2)` (0x2e2810). O(1).
///
/// With L the linear resolution of `a1` (manager globals +88):
///
/// 1. q is the low bit of `DCM2_r_2d(a1, a2, false, null)` − 1 ([`r_2d`]).
/// 2. t is the signed distance of `a2` ([`current_signed_distance`]) plus the radius of the circle of `a2` (slot 54
///    with `true`). k is the cross product of (centre − base of the line) and the direction of the line.
/// 3. The root is q + 1 if 0 > k and t > 0, or if 0 > k is false and t > 0 is false. Else it is q + 3.
/// 4. The root gets 4 more if L > |t| (`setnbe`).
///
/// Measured in `x2_comsol_circles` (three calls, all from [`GeometrySolver::variable_circle_root_from_two_non_rigid`]
/// with the row 28): `r_2d` gives 1, t = −0 + 0.6, and k = −0.6. Thus the root is 1. Measured with `gdb` in the CAD
/// seeds 18935, 11355, 10772, and 18003: the roots 3, 2, 1, and 4, the same as the port.
///
/// # Panics
///
/// As [`r_2d`] and [`current_signed_distance`].
fn r_c_pl(a1: &mut BondData, a2: &mut BondData) -> i32 {
    let linear = a1.globals.linear;
    let q = r_2d(a1, a2, false, None).wrapping_sub(1) & 1;
    let signed2 = current_signed_distance(a2);
    let r = a2.radius();
    let k = (a2.gm_value() - a2.gm_value_f()).cross(a2.gm_direction_f());
    let t = signed2 + r;
    // `comisd 0, k` with `ja` (0x2e28c5), then `comisd t, 0` with `ja` (0x2e28da or 0x2e2910). A NaN takes the
    // branches of a false comparison.
    let root = if (0.0 > k) == (t > 0.0) { q + 1 } else { q + 3 };
    root + 4 * i32::from(linear > t.abs())
}

/// The root of a variable circle with two partners of the alias 0 (points or circles): `DCM2_r_c_pp(a1, a2)`
/// (0x2e3670). O(1).
///
/// With L the linear resolution of `a1` (manager globals +88), r the radius of the circle of `a1` (slot 54 with
/// `true`), and x the distance between the two partners (`gm_value_f`):
///
/// 1. vi = |si|·ki for the signed distances si of the two bonds ([`current_signed_distance`]), with ki = 1 if L < si,
///    else −1 (`cmpnltsd` with `blendvpd`, thus a NaN gives −1).
/// 2. w = (v1 − v2)² − x². If w ≤ L and w ≤ −L (`comisd` with `ja`, then with `jbe`, thus also for a NaN), the far
///    bit f is 4 if ((−x − v1) − v2)·0.5 + L > r (`setnbe`). Else f is 0.
/// 3. The root is f + `DCM2_r_2d(a1, a2, false, null)` ([`r_2d`]).
///
/// The original also calls `gm_value_f` of the two bonds a second time, and does not use the values.
///
/// # Panics
///
/// As [`current_signed_distance`], [`BondData::radius`], and [`r_2d`].
fn r_c_pp(a1: &mut BondData, a2: &mut BondData) -> i32 {
    let linear = a1.globals.linear;
    let r = a1.radius();
    let x = (a1.gm_value_f() - a2.gm_value_f()).length();
    let (s1, s2) = (current_signed_distance(a1), current_signed_distance(a2));
    let signed = |s: f64| s.abs() * if linear < s { 1.0 } else { -1.0 };
    let (v1, v2) = (signed(s1), signed(s2));
    let e = v1 - v2;
    let w = e * e - x * x;
    let far = if jbe(w, linear) && jbe(w, -linear) {
        4 * i32::from(((-x - v1) - v2) * 0.5 + linear > r)
    } else {
        0
    };
    far.wrapping_add(r_2d(a1, a2, false, None))
}

/// The flag 0x40000 of the dimension data of the line bond. With the order byte (+40) clear, `DCM2_t_c_pl` uses it
/// to flip the side of the line (0x2e22c7).
const FLIP_SIDE_SECOND_END: u32 = 0x4_0000;

/// The flag 0x20000 of the dimension data of the line bond: [`FLIP_SIDE_SECOND_END`] for the order byte set
/// (0x2e20fd).
const FLIP_SIDE_FIRST_END: u32 = 0x2_0000;

/// The signed distance of a value from a partner: `DCM2_dm_signed_distance(f, v, order, root)` (0x38bf50). O(1).
///
/// rf is the radius of the partner (slot 54 with `true`) if the partner has the type bits 0x404, else 0.0. With the
/// signs (s1, s2) of the circle root (`DCM2_dm_circle_signs`), the result is `(v + s2·rf)·(−s1)` with `order`, else
/// `(s1·rf − v)·(−s2)`.
///
/// # Panics
///
/// As [`BondGeometry::radius`].
#[must_use]
pub fn dm_signed_distance(f: Option<&BondGeometry>, v: f64, order: bool, root: i32, view: &ViewContext) -> f64 {
    let rf = match f {
        Some(g) if g.type_bit() & RADIUS_TYPE_BITS != 0 => g.radius(view),
        _ => 0.0,
    };
    let [s1, s2, _] = CircleRoot(root).signs();
    if order {
        (v + f64::from(s2) * rf) * f64::from(s1.wrapping_neg())
    } else {
        (f64::from(s1) * rf - v) * f64::from(s2.wrapping_neg())
    }
}

/// Return `true` for the apply-transforms states in which `DCM2_t_c_pl` adds the radius change of the circle:
/// `CSWTCH_138` (0xb89c28, the bytes 1 0 0 1 1 0 0 0 0 0 1 1 for the states 2 thru 13) or a state 7 thru 9
/// (0x2e21df thru 0x2e23be). These are the states 2, 5, 6, 7, 8, 9, 12, and 13.
const fn adds_radius_change(state: ApplyState) -> bool {
    matches!(state.0, 2 | 5 | 6 | 7 | 8 | 9 | 12 | 13)
}

/// Move a variable circle tangent to a partner with the alias 0 (the bond `a1`, a point or a circle) and to a line
/// (the bond `a2`): `DCM2_t_c_pl(a1, a2, root, negative, T)` (0x2e1fd0). The function writes T and gives the status.
/// O(1).
///
/// With L the linear resolution (manager globals +88), R the radius (slot 54) and c the centre (slot 53) of the
/// circle of `a1`, p the position of the partner of `a1`, b the base and u the direction of the line, and k = root − 1
/// (a byte):
///
/// 1. h = (p − b) × u. d1 = |[`dm_signed_distance`]| of `a1`, with its partner, value (+64), order byte, and root
///    (+44). The sides are (v50, v8) = (−1, 1) for a specified alignment of `a1` with the byte +240 clear, or for no
///    specified alignment and a second signed distance more than −L (`ja`). Else they are (1, −1).
/// 2. The flip f is the flag 0x20000 of the dimension data of `a2` with the order byte of `a2` set, else its flag
///    0x40000.
/// 3. With a specified alignment of `a2`: s is −1.0 for the byte +240 set, else 1.0, and v31 = |v|·s for the value v
///    (+64) of `a2`. Without it: v31 is v, negated if L is not less than its signed distance (`cmpnltsd` with
///    `blendvpd`), and s is 1.0 for k AND 2, else −1.0. With f, s changes its sign.
/// 4. With k AND 4: s is 1.0 if h > 0 (`ja`), else h becomes −h and s is −1.0. Without it, h becomes h·s.
/// 5. v45 = (h + v8·d1) − v31, v42 = v45·0.5, and v32 = v50·d1 + v42.
/// 6. In the states of [`adds_radius_change`] with |v45| > L (`ja`): o1 is the offset 1 of the transform of the circle
///    (`DCM2_geometry::transform`, 0x5b4480). v32 becomes |o1| + v32 for v45 > 0, else v32 − |o1|.
/// 7. With L > |v45|: the radius is valid and v33 = R. Else for v45 > 0: the radius is valid if v32 + L ≤ R (`setbe`),
///    and v33 is v32 if R < v32 + L (`cmpltsd` with `blendvpd`), else R. Else (also a NaN): a v32 that is not a valid
///    radius (`DCM2_g_misc::valid_radius`) gives the status 0. The radius is valid if R > v32 − L is false, and v33 is
///    v32 if v32 − L < R, else R.
/// 8. The sign v19 is −1 if the bit k AND 1 and `negative` are not equal, else 1. v22 = ((−v33) − v8·d1) + v42. If L is
///    not more than |v45| (`jbe`, also a NaN) and not more than |v22|: w = √((v45·−2.0)·v22) and the status is 2. The
///    original uses C `sqrt` for a negative value and `sqrtsd` for the other values: the bits are the same. Else w = 0
///    and the status is 1.
/// 9. The new centre is (p − ((v42 + v22)·s)·(u.y, −u.x)) + (v19·w)·u. T gets the translation from c to the new
///    centre (`then_translate`). With a valid radius v33 becomes R. Then `then_offset_1(v33 − R)` with E (manager
///    globals +104).
///
/// Measured with `gdb` in `x2_comsol_circles` (six calls from the row 4 of
/// [`GeometrySolver::variable_circle_compute_from_two`], at 0x58fe83): the partner of `a1` is a circle (type 2), and
/// the status is 2. The calls 1, 3, and 5 have the state 5 (step 6), and the calls 2, 4, and 6 the state 4.
///
/// Measured with `gdb` in the CAD seeds 18935, 11355, 10772, 11836, and 18003 (21 calls): the status and the bits of
/// offset 1, c, s, tx, and ty of T after each call are the same as in the port. The seed 11355 has the root 2 (the bit
/// k AND 1), the seed 10772 the status 1 (L > |v22|, offset 1 0x3f99999999999980 for a radius that is not valid), and
/// the seed 11836 five calls with the status 0 (step 7, `valid_radius`).
///
/// # Panics
///
/// If the bond `a2` has no dimension data (the original reads a null pointer). As [`dm_signed_distance`],
/// [`valid_radius`], and [`then_offset_1`].
fn t_c_pl(a1: &BondData, a2: &BondData, root: i32, negative: bool, t: &mut Transform2d) -> TStatus {
    let linear = a1.globals.linear;
    let view = *a1.view();
    let circle = a1.moving();
    let r = circle.radius(&view);
    let p = a1.gm_value_f();
    let base = a2.gm_value_f();
    let u = a2.gm_direction_f();
    let mut h = (p - base).cross(u);
    let signed1 = || dm_signed_distance(a1.fixed.as_ref(), a1.value, a1.order, a1.root_argument, &view);
    let d1 = signed1().abs();
    let v2 = a2.value;
    // 0x2e20c3 thru 0x2e22a8: `comisd sd, −L` with `ja`, with the second calculation of the signed distance.
    let near = if a1.alignment_specified() {
        !a1.alignment
    } else {
        signed1() > -linear
    };
    let (v50, v8) = if near { (-1, 1) } else { (1, -1) };
    let flags2 = a2
        .dimension
        .expect("DCM2_t_c_pl (0x2e20f4) reads the dimension data of the line bond (+16)")
        .flags;
    let flip_flag = if a2.order {
        FLIP_SIDE_FIRST_END
    } else {
        FLIP_SIDE_SECOND_END
    };
    let flip = flags2 & flip_flag != 0;
    // `sub ebx, 1` of the root, then `test bl` with the bits 2 and 4 (0x2e214b, 0x2e2305), and the bit 1 (0x2e23fe).
    let k = root.wrapping_sub(1);
    let (v31, side) = if a2.alignment_specified() {
        // 0x2e2117 thru 0x2e2132: the flip f is not read.
        let s = if a2.alignment { -1.0 } else { 1.0 };
        (v2.abs() * s, s)
    } else {
        let signed2 = dm_signed_distance(a2.fixed.as_ref(), v2, a2.order, a2.root_argument, &view);
        let v31 = if linear < signed2 { v2 } else { -v2 };
        let (s, flipped) = if k & 2 != 0 { (1.0, -1.0) } else { (-1.0, 1.0) };
        (v31, if flip { flipped } else { s })
    };
    // 0x2e2370: `comisd h, 0` with `ja`, thus a NaN h changes its sign.
    let side = if k & 4 == 0 {
        h *= side;
        side
    } else if h > 0.0 {
        1.0
    } else {
        h = -h;
        -1.0
    };
    let v49 = f64::from(v8) * d1;
    let v45 = (h + v49) - v31;
    let v42 = v45 * 0.5;
    let mut v32 = f64::from(v50) * d1 + v42;
    let abs45 = v45.abs();
    if adds_radius_change(view.state) && abs45 > linear {
        let o1 = circle.transform(&view).offset_1.abs();
        // 0x2e2674: `comisd v45, 0` with `jbe` to the subtraction (0x2e2750).
        v32 = if jbe(v45, 0.0) { v32 - o1 } else { o1 + v32 };
    }
    let (valid, v33) = if linear > abs45 {
        (true, r)
    } else if jbe(v45, 0.0) {
        // 0x2e26e0: `DCM2_g_misc::valid_radius`, then `comisd R, v32 − L` with `cmova` and `cmpltsd`.
        if !valid_radius(v32, linear) {
            return TStatus::Failed;
        }
        let low = v32 - linear;
        (jbe(r, low), if low < r { v32 } else { r })
    } else {
        let sum = v32 + linear;
        (jbe(sum, r), if r < sum { v32 } else { r })
    };
    let v19 = if (k & 1 != 0) == negative { 1 } else { -1 };
    let v22 = ((-v33) - v49) + v42;
    // 0x2e2423: `comisd L, |v45|` with `jbe` to 0x2e25a0, then `comisd L, |v22|` with `ja`.
    let (w, status) = if jbe(linear, abs45) && jbe(linear, v22.abs()) {
        (maths::sqrt((v45 * -2.0) * v22), TStatus::Exact)
    } else {
        (0.0, TStatus::Resolution)
    };
    let along = u * (f64::from(v19) * w);
    let across = Vec2::new(u.y, -u.x) * ((v42 + v22) * side);
    let centre = (p - across) + along;
    t.then_translate(centre - circle.value(&view));
    // A valid radius makes v33 the radius R (0x2e2590).
    let v33 = if valid { r } else { v33 };
    then_offset_1(t, v33 - r);
    status
}

/// The direction of the line of a bond of `DCM2_t_c_ll`, with the sign of the side of the circle (0x2e152d thru
/// 0x2e158f for `a1`, and 0x2e1562 thru 0x2e1595 for `a2`). O(1).
///
/// d is `gm_direction_f`. With a specified alignment, d changes its sign for the byte +240 set. Else d changes its
/// sign for the kept root 2 ([`BondData::kept_root`]), and again for −R > `current_signed_distance` (`comisd` with
/// `jbe`, thus a NaN gives no change).
///
/// # Panics
///
/// As [`current_signed_distance`].
fn t_c_ll_direction(b: &BondData, r: f64) -> Vec2 {
    let mut d = b.gm_direction_f();
    if b.alignment_specified() {
        if b.alignment {
            d = -d;
        }
        return d;
    }
    if b.kept_root() == 2 {
        d = -d;
    }
    if -r > current_signed_distance(b) {
        d = -d;
    }
    d
}

/// Move a variable circle tangent to two lines (the bonds `a1` and `a2`): `DCM2_t_c_ll(a1, a2, root, T)` (0x2e1440).
/// The function writes T and gives the status 2, or 0. It does not read the root. O(1).
///
/// With L, A, and E the manager globals +88, +96, and +104, Lg the linear accuracy (g2 globals +88), c and R the centre
/// (slot 53) and the radius (slot 54) of the circle of `a1`, s1 and s2 the signed distances ([`dm_signed_distance`])
/// of the two bonds, pi the positions (`gm_value_f`), and ui the directions of [`t_c_ll_direction`]:
///
/// 1. g = u1·u2 (`operator%`) and x = u1 × u2 (`operator*`). The sign e is 1.0 if 0 < g, else −1.0 (`cmpnltsd`).
///    w1 = (p1 − c) × u1 + s1 and w2 = s2 + (p2 − c) × u2. m = !(u1 + u2) and n = !(u1 − u2), with `!v` = (v.y, −v.x).
/// 2. The new radius r is R. If e ≤ 0 (`ja` not taken): r = (R·x)·x − (((w1 + w2)·g)·g)/(1.0 − e).
/// 3. If A ≤ |x| (`ja` not taken), the lines are not parallel:
///    - E > |g + 1|: the centre is c + ((n·(w1 − w2))·0.5)/(1.0 − g).
///    - E > |1.0 − g|: with z = ((r + r) + w1) + w2, the centre is c + ((m·z)·0.5)/(g + 1.0).
///    - Else (also a NaN): (c + ((n·(w1 − w2))·0.5)/(1.0 − g)) + ((m·z)·0.5)/(g + 1.0).
/// 4. Else the lines are parallel. qi is the projection of c onto the partner of the bond i
///    ([`gm_projected_point`]), and ki = qi + !ui·si. r = 0.5·|k1 − k2|.
///    - Lg > |s1| and Lg > |s2|: if L ≤ |(k1 − k2) × u1| (`jbe`, also a NaN), the centre (and the second point) is
///      (q1 + q2)·0.5. Else for e > 0, the result is `DCM2_t_p_l` ([`t_p_l`]) of a copy of `a1` with the value R. Else
///      r = 0, and the centre (and the second point) is q1.
///    - Else the centre is q1 + !u1·(s1 + r) and the second point is q2 + !u2·(s2 + r).
///    - If |centre − second point| > L, the status is 0.
/// 5. A new radius r that is not valid (`DCM2_g_misc::valid_radius`) gives the status 0. Else T gets the translation
///    centre − c and `then_offset_1(r − R)`, and the status is 2.
///
/// Measured with `gdb` in the CAD seed 3521 (seven calls from the row 5 of
/// [`GeometrySolver::variable_circle_compute_from_two`]): the status 2, and the bits of offset 1, c, s, tx, and ty of
/// T after each call are the same as in the port (for example offset 1 0xbfdf54edd7aae121 and tx 0x3ff92e022472054d
/// in the call 1). The parallel lines of step 4 are from the disassembly.
///
/// # Panics
///
/// As [`t_c_ll_direction`], [`dm_signed_distance`], [`gm_projected_point`], [`valid_radius`], and [`then_offset_1`].
fn t_c_ll(a1: &BondData, a2: &BondData, t: &mut Transform2d) -> TStatus {
    let globals = a1.globals;
    let view = *a1.view();
    let circle = a1.moving();
    let s1 = dm_signed_distance(a1.fixed.as_ref(), a1.value, a1.order, a1.root_argument, &view);
    let s2 = dm_signed_distance(a2.fixed.as_ref(), a2.value, a2.order, a2.root_argument, &view);
    let c = circle.value(&view);
    let r = circle.radius(&view);
    let (p1, p2) = (a1.gm_value_f(), a2.gm_value_f());
    let u1 = t_c_ll_direction(a1, r);
    let u2 = t_c_ll_direction(a2, r);
    let g = u1.dot(u2);
    let x = u1.cross(u2);
    // 0x2e15b7: `cmpnltsd 0, g` with `blendvpd`.
    let e = if 0.0 < g { 1.0 } else { -1.0 };
    let w1 = (p1 - c).cross(u1) + s1;
    let w2 = s2 + (p2 - c).cross(u2);
    let perpendicular = |v: Vec2| Vec2::new(v.y, -v.x);
    let m = perpendicular(u1 + u2);
    let n = perpendicular(u1 - u2);
    let mut radius = r;
    if jbe(e, 0.0) {
        radius = (r * x) * x - (((w1 + w2) * g) * g) / (1.0 - e);
    }
    let centre = if jbe(globals.angular, x.abs()) {
        let across = || divided((n * (w1 - w2)) * 0.5, 1.0 - g);
        let along = |z: f64| divided((m * z) * 0.5, g + 1.0);
        if globals.epsilon > (g + 1.0).abs() {
            c + across()
        } else {
            let z = ((radius + radius) + w1) + w2;
            if globals.epsilon > (1.0 - g).abs() {
                c + along(z)
            } else {
                (c + across()) + along(z)
            }
        }
    } else {
        let (q1, _) = gm_projected_point(c, a1.fixed(), &globals);
        let (q2, _) = gm_projected_point(c, a2.fixed(), &globals);
        let k1 = q1 + perpendicular(u1) * s1;
        let k2 = q2 + perpendicular(u2) * s2;
        radius = 0.5 * (k1 - k2).length();
        let (first, second) = if globals.accuracy > s1.abs() && globals.accuracy > s2.abs() {
            if jbe(globals.linear, (k1 - k2).cross(u1).abs()) {
                let mid = (q1 + q2) * 0.5;
                (mid, mid)
            } else if e > 0.0 {
                let mut copy = *a1;
                copy.value = r;
                return t_p_l(&copy, t);
            } else {
                radius = 0.0;
                (q1, q1)
            }
        } else {
            (
                q1 + perpendicular(u1) * (s1 + radius),
                q2 + perpendicular(u2) * (s2 + radius),
            )
        };
        // 0x2e1c9e: `comisd |first − second|, L` with `jbe` to the end.
        if !jbe((first - second).length(), globals.linear) {
            return TStatus::Failed;
        }
        first
    };
    if !valid_radius(radius, globals.linear) {
        return TStatus::Failed;
    }
    t.then_translate(centre - c);
    then_offset_1(t, radius - r);
    TStatus::Exact
}

/// Move a variable circle to two distances from two partners of the alias 0 (points or circles):
/// `DCM2_t_c_pp(a1, a2, root, negative, T)` (0x2e2c60). The function writes the values (+64) of the two bonds and T,
/// and gives the status of `DCM2_t_2d`. O(1) plus [`t_2d`].
///
/// With L the linear resolution (manager globals +88), Lg the linear accuracy (g2 globals +88), R the radius (slot
/// 54) of the circle of `a1`, and x = |p1 − p2| of the partners:
///
/// 1. k = root − 1 (a byte). With `negative`, k becomes k XOR 1 and the root k + 1.
/// 2. si = [`dm_signed_distance`] of the bond i, with its partner, value (+64), order byte (+40), and root (+44). The
///    side k1 is ±1 by the alignment byte (+240) of a specified alignment of `a1` (1 for clear), else 1 if s1 > L,
///    else −1. The side k2 of `a2` is ±1.0 the same way, else −1.0 if L is not less than s2 (`cmpnltsd` with
///    `blendvpd`, thus also for a NaN).
/// 3. With L > |x|: if L > |s1|, or L > |s2|, the two sides are −1. Else f1 = k1. e1 = |s1|·f1 and e2 = |s2|·k2, and
///    q = (e1 − e2)² − x².
/// 4. q < −L (two solutions on one side): with u = ((−x − e1) − e2)/2 and w = ((x − e1) − e2)/2, the target radius
///    is R if u − Lg > R or w + Lg ≤ R, else u if u + Lg > R, else w if w − Lg ≤ R, else u with the bit 4 of k and
///    u > L, else w, plus |o1| of the transform of the circle in the states of [`adds_radius_change`].
/// 5. q ≤ L: the target is R.
/// 6. q > L: w must be a valid radius (else `Failed`). With u as in step 4: in the states 12 and 13, or in a state
///    without the radius change, the target is u if u > R, w if R > w, else R. In the other states with the radius
///    change, o1 limits the change of the radius (0x2e2fb0 thru 0x2e3603).
/// 7. The values become |f1·r + |s1|| and |k2·r + |s2|| for the target r. `DCM2_t_2d(a1, a2, root, T, false, flag,
///    r)` ([`t_2d`]) runs, with the flag set for a target that is not R (in step 6 also for some targets that are
///    R). A failure gives `Failed`. Then `then_offset_1(T, r − R)`, with r = R if the flag of step 6 is clear.
///
/// The original reads `gm_value_f` of the two bonds a second time, and does not use the values.
///
/// Measured with `gdb` in the CAD seed 6459 (two calls from the row 0 of
/// [`GeometrySolver::variable_circle_compute_from_two`]): the root 4, `negative` false, the values 0 before, 0.45
/// after (0x3fdccccccccccccd), and the status 2.
///
/// # Panics
///
/// As [`dm_signed_distance`], [`valid_radius`], [`t_2d`], and [`then_offset_1`].
#[allow(clippy::too_many_lines)]
pub(crate) fn t_c_pp(a1: &mut BondData, a2: &mut BondData, root: i32, negative: bool, t: &mut Transform2d) -> TStatus {
    let linear = a1.globals.linear;
    let accuracy = a1.globals.accuracy;
    let view = *a1.view();
    let circle = *a1.moving();
    let r = circle.radius(&view);
    let x = (a1.gm_value_f() - a2.gm_value_f()).length();
    let mut root = root;
    let mut k = root.wrapping_sub(1) as u8;
    if negative {
        let flipped = root.wrapping_sub(1) ^ 1;
        k = flipped as u8;
        root = flipped.wrapping_add(1);
    }
    let s1 = dm_signed_distance(a1.fixed.as_ref(), a1.value, a1.order, a1.root_argument, &view);
    let s2 = dm_signed_distance(a2.fixed.as_ref(), a2.value, a2.order, a2.root_argument, &view);
    let side1 = if a1.alignment_specified() {
        if a1.alignment { -1 } else { 1 }
    } else {
        2 * i32::from(s1 > linear) - 1
    };
    let mut f2 = if a2.alignment_specified() {
        if a2.alignment { -1.0 } else { 1.0 }
    } else if linear < s2 {
        1.0
    } else {
        -1.0
    };
    let (m1, m2) = (s1.abs(), s2.abs());
    let f1 = if linear > x.abs() && (linear > m1 || !jbe(linear, m2)) {
        f2 = -1.0;
        -1.0
    } else {
        f64::from(side1)
    };
    let e1 = m1 * f1;
    let e2 = m2 * f2;
    let q = (e1 - e2) * (e1 - e2) - x * x;
    let near = ((-x - e1) - e2) * 0.5;
    let far = ((x - e1) - e2) * 0.5;
    let state = view.state;
    let offset_1 = || circle.transform(&view).offset_1;
    // The target radius, the flag of `DCM2_t_2d`, and the radius of `then_offset_1`.
    let (target, flag, last) = if -linear > q {
        if near - accuracy > r {
            (r, false, r)
        } else if !jbe(near + accuracy, r) {
            (near, true, near)
        } else if jbe(far - accuracy, r) {
            if jbe(accuracy + far, r) {
                (r, false, r)
            } else {
                (far, true, far)
            }
        } else if k & 4 != 0 && near > linear {
            (near, true, near)
        } else if adds_radius_change(state) {
            let w = offset_1().abs() + far;
            (w, true, w)
        } else {
            (far, true, far)
        }
    } else if jbe(q, linear) {
        (r, false, r)
    } else {
        if !valid_radius(far, linear) {
            return TStatus::Failed;
        }
        if !matches!(state.0, 12 | 13) && adds_radius_change(state) {
            let o = offset_1();
            let rest = r - o;
            let (w, flag) = if near > rest {
                (if o + near > far { far } else { o + near }, true)
            } else if rest > far {
                let w = far - o;
                (if near > w { near } else { w }, true)
            } else {
                let gap = far - rest;
                if jb(o, (far - near) * 0.5) {
                    if o > gap { (rest - o, true) } else { (r, false) }
                } else if rest - near > gap {
                    let w = rest - o;
                    (if jbe(near, w) { w } else { near }, true)
                } else if r > far {
                    (far, true)
                } else {
                    (r, false)
                }
            };
            (w, flag, if flag { w } else { r })
        } else if near > r {
            (near, true, near)
        } else if r > far {
            (far, true, far)
        } else {
            (r, false, r)
        }
    };
    a1.value = (f1 * target + m1).abs();
    a2.value = (target * f2 + m2).abs();
    let status = t_2d(a1, a2, root, t, false, flag.then_some(target));
    if status == TStatus::Failed {
        return status;
    }
    then_offset_1(t, last - r);
    status
}

/// Move a variable circle onto two partners of the alias 0 (the bonds `a1` and `a2`, on the circle) with its centre
/// at a distance from a third point (the bond `a3`, to the centre): `DCM2_t_cp_pp_p(a1, a2, a3, root, T)`
/// (0x2e4590). The function writes T and gives the status 1 or 2, or 0. O(1).
///
/// With L the linear resolution (manager globals +88), v the value (+64) of `a3`, k = root − 1, c the centre of the
/// circle (`gm_value` of `a1`), and p1, p2, p3 the partners (`gm_value_f`):
///
/// 1. A negative v becomes −v, and k becomes 1 − k unless k is −1.
/// 2. The signed distances ([`dm_signed_distance`]) of `a1` and `a2` must not be more than L in magnitude (`comisd`
///    with `ja`, thus a NaN continues). Else 0.
/// 3. w = p1 − p2. If L > |w| (one point): e = p1 − p3 and u = c − p3. The direction is e/|e| if |e| > L (−e/|e| if
///    L > (e/|e|)·u), else u/|u| if |u| > L, else (1, 0). The new centre is p3 + v·direction, and the status 1.
/// 4. Else, with ŵ = w/|w|, q = (ŵ·((p1 + p2)·0.5 − p3))·ŵ and h = |q|: 0 if h − L > |v|. The offset along
///    (ŵ.y, −ŵ.x) is s = √((v + h)(v − h)) with the status 2 if |v| > L + h, else 0.0 with the status 1. s changes its
///    sign for k > 0, and for k = −1 with (c − p3) × ŵ < 0. The new centre is (p3 + q) + s·(ŵ.y, −ŵ.x).
/// 5. The radius is |centre − p1|. A radius that is not valid gives 0. Else T gets the translation centre − c and
///    `then_offset_1(radius − R)`, with R the radius of the circle (slot 54).
///
/// `·` is `D3U_vec2::operator%` and `×` is `D3U_vec2::operator*`.
///
/// # Panics
///
/// As [`dm_signed_distance`], [`valid_radius`], and [`then_offset_1`].
fn t_cp_pp_p(a1: &BondData, a2: &BondData, a3: &BondData, root: i32, t: &mut Transform2d) -> TStatus {
    let linear = a1.globals.linear;
    let view = *a1.view();
    let circle = *a1.moving();
    let mut k = root.wrapping_sub(1);
    let mut v = a3.value;
    if 0.0 > v {
        v = -v;
        if k != -1 {
            k = 1i32.wrapping_sub(k);
        }
    }
    let s1 = dm_signed_distance(a1.fixed.as_ref(), a1.value, a1.order, a1.root_argument, &view);
    let s2 = dm_signed_distance(a2.fixed.as_ref(), a2.value, a2.order, a2.root_argument, &view);
    if !(jbe(s1.abs(), linear) && jbe(s2.abs(), linear)) {
        return TStatus::Failed;
    }
    let (p1, p2, p3) = (a1.gm_value_f(), a2.gm_value_f(), a3.gm_value_f());
    let c = a1.gm_value();
    let w = p1 - p2;
    let d = w.length();
    let (centre, status) = if linear > d {
        let u = c - p3;
        let m = u.length();
        let e = p1 - p3;
        let n = e.length();
        let direction = if n > linear {
            let e = divided(e, n);
            if linear > e.dot(u) { -e } else { e }
        } else if jbe(m, linear) {
            Vec2::new(1.0, 0.0)
        } else {
            divided(u, m)
        };
        (p3 + direction * v, TStatus::Resolution)
    } else {
        let w = divided(w, d);
        let q = w * w.dot((p1 + p2) * 0.5 - p3);
        let h = q.length();
        let m = v.abs();
        if h - linear > m {
            return TStatus::Failed;
        }
        let (mut s, status) = if m > linear + h {
            (maths::sqrt((v + h) * (v - h)), TStatus::Exact)
        } else {
            (0.0, TStatus::Resolution)
        };
        let flip = if k == -1 { jb((c - p3).cross(w), 0.0) } else { k > 0 };
        if flip {
            s = -s;
        }
        let across = Vec2::new(w.y, -w.x) * s;
        ((p3 + q) + across, status)
    };
    let radius = (centre - p1).length();
    if !valid_radius(radius, linear) {
        return TStatus::Failed;
    }
    t.then_translate(centre - c);
    then_offset_1(t, radius - circle.radius(&view));
    status
}

/// `DCM2_dynamic_root_update(DCM2_bond_data *)` (0x43aa00): the swapped centres test of one bond. O(1).
///
/// g1 is the geometry that moves (+0) and g2 the partner (+8) if the order byte (+40) is set, else the reverse. Only
/// the dimension types 0 and 7 continue. One end must be a circle (the type 2 or 12) and the other end must have two
/// sides (`DCM2_gm_has_two_sides`): first g1 as the circle, then g2. Then, if `DCM2_dimension_root_changed(g1, g2,
/// dd, 1)` gives `true` and dd slot 30 gives `false`, the root (+44) becomes
/// [`adjust_roots_for_swapped_centres`]`(g1, g2, dd, root)`, which can also write root 1 of dd with the byte g2
/// globals +138.
///
/// The bond of the original points to the dimension data of the d node. The port changes the copy of the bond.
///
/// # Panics
///
/// For a bond with no geometry that moves, no partner, or no dimension data, and as [`dimension_root_changed`].
pub fn bond_dynamic_root_update(b: &mut BondData) {
    let mut data = b
        .dimension
        .expect("DCM2_dynamic_root_update (0x43aa00) reads the dimension data of the bond (+16)");
    let kind = data.kind.0;
    if kind != 0 && kind != 7 {
        return;
    }
    let (moving, fixed) = (*b.moving(), *b.fixed());
    let (g1, g2) = if b.order { (moving, fixed) } else { (fixed, moving) };
    let circle = |g: &BondGeometry| matches!(g.kind.0, 2 | 12);
    let pair = (circle(&g1) && gm_has_two_sides(g2.kind)) || (circle(&g2) && gm_has_two_sides(g1.kind));
    if !pair || !dimension_root_changed(&g1, &g2, &data, 1, b.globals) || LOOP_PARAMETRIC_REVERSAL {
        return;
    }
    let root = CircleRoot(b.root_argument);
    let adjusted = adjust_roots_for_swapped_centres(g1.kind, g2.kind, &mut data, root, b.globals.root_writes);
    b.dimension = Some(data);
    if adjusted != root {
        b.root_argument = adjusted.0;
    }
}

/// The s index of two bonds of a variable circle: `DCM2_singular_index_ud(a1, a2)` (0x96dfc0). O(1).
///
/// The row is `4·p1 + p2`, with p1 and p2 the aliases of the partners (`gm_alias_f`). The original reads p1 first.
///
/// | Row | (p1, p2) | Result |
/// |---|---|---|
/// | 0 | (point, point) | `DCM2_s_c_pp(a1, a2)` (0x2e3810) |
/// | 1 | (point, line) | `DCM2_s_c_pl(a1, a2)` (0x96e04b) |
/// | 4 | (line, point) | `DCM2_s_c_pl(a2, a1)` (0x96e08e) |
/// | 5 | (line, line) | `DCM2_s_c_ll`, which gives 1.0 |
/// | 3, 7, 12, 13, 15 | a parametric partner (the bits of 0xB088) | [`singular_index`] |
/// | other, and a row more than 15 | | the case 3 with 0.0 |
///
/// The value v of the rows 0, 1, 4, and 5 gives the case 0 if 0 > v (`comisd` with `ja`), else 3 + (v > 1.5)
/// (`setnbe`). This is [`SIndex::define_from_single_double`], also for a NaN.
///
/// # Panics
///
/// As `DCM2_s_c_pp` (0x2e3810) for the row 0, and as `DCM2_s_c_pl` (0x2e2920) for the rows 1 and 4: the branches
/// that no scenario reaches. As [`singular_index`] for a parametric partner (task B.3).
#[must_use]
pub fn singular_index_ud(a1: &BondData, a2: &BondData) -> SIndex {
    let p1 = a1.gm_alias_f().0;
    let p2 = a2.gm_alias_f().0;
    // `lea ecx, [rax+rbx*4]`, then the signed compares with 15 and 2.
    let row = p2.wrapping_add(p1.wrapping_mul(4));
    let value = match row {
        0 => s_c_pp(a1, a2),
        1 => s_c_pl(a1, a2),
        4 => s_c_pl(a2, a1),
        5 => s_c_ll(a1, a2),
        3 | 7 | 12 | 13 | 15 => return singular_index(a1, a2),
        _ => return index(0.0, 3),
    };
    let mut s = index(0.0, 3);
    s.define_from_single_double(value);
    s
}

impl GeometrySolver<'_> {
    /// The s index of two bonds of a variable circle: `DCM2_geometry_solver::s_index_from_two_non_rigid()`
    /// (0x58b4b0). O(1).
    ///
    /// With c0 and c1 the results of `to_centre` (the byte +129, or the type 0 at +140) for the bonds b0 and b1,
    /// f the freedoms of the geometry of the
    /// solver (`DCM2_gm_degrees_of_freedom`, 3 for a circle), and n the sum of the counts of constraints (+124):
    ///
    /// 1. The start value is the case 2 with 0.0.
    /// 2. If f < n (a signed compare), or a bond has the type 64, the result is the start value.
    /// 3. If n is not 3: two bonds with c0 = c1 go through `convert_from_midpoint` and [`singular_index_ud`].
    ///    Else the result is the case 3 with 1.0.
    /// 4. If n is 3 and c0 or c1 is set: `define_from_single_double(1.0)`, thus the case 3 with 1.0.
    /// 5. Else the row `28·alias(b0) + alias(b1)` of the partners gives the call of `DCM2_s_c_gtpa`. The rows 3 and 31 give
    ///    `DCM2_s_c_gtpa(b0, b1)`, and the rows 84 and 85 give `DCM2_s_c_gtpa(b1, b0)`. The other rows give the
    ///    start value.
    ///
    /// Measured in `c8_radius_drag` (two calls): b0 is the COINCIDENT to the point (1 row, c0 clear), b1 is the
    /// CONCENTRIC to the fixed centre (2 rows, c1 set), and the result is the case 3 with 1.0 (step 4).
    ///
    /// # Panics
    ///
    /// For a solver with no geometry (the original reads a null pointer). For a parametric partner:
    /// `DCM2_s_c_gtpa` (0x7940b0) is not ported (task B.3). As [`singular_index_ud`].
    pub fn s_index_from_two_non_rigid(&mut self) -> SIndex {
        let start = index(0.0, 2);
        let (c0, c1) = (to_centre(&self.bonds[0]), to_centre(&self.bonds[1]));
        let kind = self
            .geometry_kind()
            .expect("s_index_from_two_non_rigid (0x58b4b0) reads the type of the geometry at +1672");
        let freedoms = i32::try_from(kind.freedoms()).expect("the freedoms of a type are less than 6");
        let (b0, b1) = (&self.bonds[0], &self.bonds[1]);
        let rows = b0.n_constraints.wrapping_add(b1.n_constraints);
        if freedoms < rows || b0.kind == STAR_64 || b1.kind == STAR_64 {
            return start;
        }
        if rows != ALL_FREEDOMS {
            if c0 != c1 {
                return index(1.0, 3);
            }
            self.bonds[0].convert_from_midpoint();
            self.bonds[1].convert_from_midpoint();
            return singular_index_ud(&self.bonds[0], &self.bonds[1]);
        }
        if c0 || c1 {
            let mut s = start;
            s.define_from_single_double(1.0);
            return s;
        }
        let row = b0.gm_alias_f().0.wrapping_mul(28).wrapping_add(b1.gm_alias_f().0);
        match row {
            3 | 31 | 84 | 85 => not_ported("DCM2_s_c_gtpa of s_index_from_two_non_rigid", 0x79_40b0, "B.3"),
            _ => start,
        }
    }

    /// The test of `variable_circle_root_from_two_non_rigid` (0x58cc3d thru 0x58ccb0) for two bonds with three
    /// constraints together: the root, or `None` for the switch of the rows. O(1).
    ///
    /// 1. If a partner of a bond has the alias 3 (`gm_alias_f`), the flag of the caller (+1648) becomes 0.
    /// 2. A bond of the type 42 (+92) gives −1.
    /// 3. With b0 of the type 2 (CONCENTRIC): a partner of b0 with the alias 3 and the effective type 0 (DISTANCE) of
    ///    b1 gives −1. Then, if b1 is not a CONCENTRIC, the root is 0.
    /// 4. With b1 a CONCENTRIC (and b0 a CONCENTRIC, or not): a partner of b1 with the alias 3 and the effective type
    ///    0 of b0 gives −1. Else the root is 0.
    /// 5. With no CONCENTRIC, the switch of the rows decides.
    fn three_rows_root(&mut self) -> Option<i32> {
        const NONE: ConstraintKind = ConstraintKind(42);
        let alias_3 = |b: &BondData| b.gm_alias_f() == GeometryKind::ELLIPSE;
        if alias_3(&self.bonds[0]) || alias_3(&self.bonds[1]) {
            if let Some(flag) = self.flag.as_mut() {
                *flag = false;
            }
        }
        let (b0, b1) = (&self.bonds[0], &self.bonds[1]);
        if b0.kind == NONE || b1.kind == NONE {
            return Some(-1);
        }
        let two = ConstraintKind::CONCENTRIC;
        if b0.kind == two {
            if alias_3(b0) && b1.effective_type().0 == 0 {
                return Some(-1);
            }
            if b1.kind != two {
                return Some(0);
            }
        } else if b1.kind != two {
            return None;
        }
        if alias_3(b1) && b0.effective_type().0 == 0 {
            return Some(-1);
        }
        Some(0)
    }

    /// The root of two bonds of a variable circle: `DCM2_geometry_solver::variable_circle_root_from_two_non_rigid()`
    /// (0x58cc10). [`GeometrySolver::root`] calls it for two bonds, the byte +1656 clear, and a circle geometry. O(1)
    /// plus the root function.
    ///
    /// 1. The two bonds go through `convert_from_midpoint`.
    /// 2. If the counts of constraints (+124) of the two bonds add to 3, the types of the bonds can give the root
    ///    (`three_rows_root`, 0x58cc3d). Else the row is `28·alias(b0) + alias(b1)` of the partners (`gm_alias_f`), plus 1568 if b0 holds
    ///    the centre (+129), plus 3136 if b1 holds the centre.
    /// 3. The rows of the switch at 0x58ccd0:
    ///    - 0: `DCM2_r_c_pp(b0, b1)` (0x2e3670). 1: `DCM2_r_c_pl(b0, b1)`. 28: `DCM2_r_c_pl(b1, b0)` (0x2e2810). 29:
    ///      `DCM2_r_c_ll`, which gives 0.
    ///    - 3 and 31 with 2 constraints in b1, and 84 and 85 with 2 constraints in b0: `DCM2_r_c_gtpa`.
    ///    - 1568 and 1569: `DCM2_r_p_p(b0)`. 1596 and 1597: `DCM2_r_p_l(b0, null)`. 3136 and 3164: `DCM2_r_p_p(b1)`.
    ///      3137 and 3165: `DCM2_r_p_l(b1, null)`.
    ///    - The other rows 3, 31, 84, and 85, and the rows 87, 1571, 1599, 1652, 1653, 1655, 3139, 3167, 3220, 3221,
    ///      3223, 4704, 4705, 4707, 4732, 4733, 4735, 4788, 4789, and 4791 (the bit test of 0xB0000000000000B):
    ///      [`GeometrySolver::root_from_two_rigid`] of the bonds 0 and 1.
    ///    - Each other row: −1.
    ///
    /// Measured in `x2_comsol_circles` (three calls from `DCM2_variable_circle_set_g_g_root`): one row in each bond,
    /// no bond to the centre, and the row 28. The other rows are from the disassembly.
    ///
    /// # Panics
    ///
    /// For `DCM2_r_c_gtpa` (0x793c30, task B.3). As the root functions of the rows.
    pub fn variable_circle_root_from_two_non_rigid(&mut self) -> i32 {
        self.bonds[0].convert_from_midpoint();
        self.bonds[1].convert_from_midpoint();
        let (b0, b1) = (&self.bonds[0], &self.bonds[1]);
        if b0.n_constraints.wrapping_add(b1.n_constraints) == ALL_FREEDOMS {
            if let Some(root) = self.three_rows_root() {
                return root;
            }
        }
        let (b0, b1) = (&self.bonds[0], &self.bonds[1]);
        let mut row = b0.gm_alias_f().0.wrapping_mul(28).wrapping_add(b1.gm_alias_f().0);
        if b0.to_centre {
            row = row.wrapping_add(1568);
        }
        if b1.to_centre {
            row = row.wrapping_add(3136);
        }
        let (n0, n1) = (b0.n_constraints, b1.n_constraints);
        let gtpa = || {
            not_ported(
                "DCM2_r_c_gtpa of variable_circle_root_from_two_non_rigid",
                0x79_3c30,
                "B.3",
            )
        };
        let (first, second) = self.bonds.split_at_mut(1);
        let (b0, b1) = (&mut first[0], &mut second[0]);
        match row {
            0 => r_c_pp(b0, b1),
            1 => r_c_pl(b0, b1),
            28 => r_c_pl(b1, b0),
            // `DCM2_r_c_ll` (0x2e1fb0) gives 0.
            29 => 0,
            3 | 31 if n1 == 2 => gtpa(),
            84 | 85 if n0 == 2 => gtpa(),
            1568 | 1569 => r_p_p(b0),
            1596 | 1597 => r_p_l(b0, None),
            3136 | 3164 => r_p_p(b1),
            3137 | 3165 => r_p_l(b1, None),
            3 | 31 | 84 | 85 | 87 | 1571 | 1599 | 1652 | 1653 | 1655 | 3139 | 3167 | 3220 | 3221 | 3223 | 4704
            | 4705 | 4707 | 4732 | 4733 | 4735 | 4788 | 4789 | 4791 => self.root_from_two_rigid(0, 1),
            _ => -1,
        }
    }

    /// Construct a variable circle with two bonds into the transform T:
    /// `DCM2_geometry_solver::variable_circle_compute_from_two(T)` (0x58fab0). [`GeometrySolver::compute`] calls it
    /// for two bonds and a circle geometry. O(1) plus the construction.
    ///
    /// 1. The two bonds go through `convert_from_midpoint`. Then v0 and v1 are their values +72.
    /// 2. The row is `4·alias(b0) + alias(b1)` of the partners, plus 16 if b0 holds the centre (+129), plus 32 if b1
    ///    holds the centre.
    /// 3. The switch of the row, with the root of the solver (+1644) and the flags `comisd 0, v` with `setnbe` (`false`
    ///    for a NaN):
    ///
    /// | Row | Function |
    /// |---|---|
    /// | 0 | `DCM2_t_c_pp(b0, b1, root, 0 > v0·v1, T)` (0x2e2c60) |
    /// | 1 | `DCM2_t_c_pl(b0, b1, root, 0 > v0, T)` |
    /// | 4 | `DCM2_t_c_pl(b1, b0, root, 0 > v1, T)` |
    /// | 3, 7, 12, 13 | `DCM2_t_c_gtpa` (0x793e40) |
    /// | 5 | `DCM2_t_c_ll` (0x2e1440) |
    /// | 16, 17, 19, 23, 28, 29, 20, 21 | `DCM2_t_p_p` or `DCM2_t_p_l` of b0 with byte +88, else the status 0 |
    /// | 32, 36, 44, 45, 33, 37 | `DCM2_t_p_p` or `DCM2_t_p_l` of b1 with byte +416, else the status 0 |
    /// | other | the status 0 |
    ///
    /// 4. A status that is not 0, with one bond to the centre, goes to `DCM2_t_c_cp_1d`. The rows 0 thru 13 have no
    ///    bond to the centre, thus their result is the status of the function.
    ///
    /// Measured in `x2_comsol_circles` (six calls from `DCM2_variable_circle_set_g_g_compute`): the row 4, each with
    /// the status 2.
    ///
    /// # Panics
    ///
    /// For `DCM2_t_c_gtpa` of the rows 3, 7, 12, and 13 (task G.7). As `DCM2_t_c_pp`, `DCM2_t_c_pl`, `DCM2_t_c_ll`,
    /// and [`t_c_cp_1d`].
    pub fn variable_circle_compute_from_two(&mut self, t: &mut Transform2d) -> TStatus {
        self.bonds[0].convert_from_midpoint();
        self.bonds[1].convert_from_midpoint();
        let (b0, b1) = (&self.bonds[0], &self.bonds[1]);
        let (v0, v1) = (b0.effective_value, b1.effective_value);
        let mut row = b0.gm_alias_f().0.wrapping_mul(4).wrapping_add(b1.gm_alias_f().0);
        if b0.to_centre {
            row = row.wrapping_add(16);
        }
        if b1.to_centre {
            row = row.wrapping_add(32);
        }
        if row == 0 {
            // `DCM2_t_c_pp(b0, b1, root, v0·v1 < 0.0, T)`. The row has no bond to the centre, thus the result is the
            // status of the function.
            let root = self.root;
            let (first, second) = self.bonds.split_at_mut(1);
            return t_c_pp(&mut first[0], &mut second[0], root, 0.0 > v0 * v1, t);
        }
        let stop = |function: &str, address: u32| -> TStatus {
            not_ported(
                &format!("{function} (the row {row}) of variable_circle_compute_from_two"),
                address,
                "G.7",
            )
        };
        // The bond to the centre of a row 16 thru 45: its byte +88 selects `DCM2_t_p_p` (0xb21670) or `DCM2_t_p_l`
        // (0xb21b20) into T'. The solver byte +1664 selects `DCM2_t_p_l_vcs` (0xb21cb0): only the constructors and
        // `init` write it (0), thus the port does not keep it.
        let mut tp = Transform2d::IDENTITY;
        let r = match row {
            1 => t_c_pl(b0, b1, self.root, 0.0 > v0, t),
            4 => t_c_pl(b1, b0, self.root, 0.0 > v1, t),
            3 | 7 | 12 | 13 => stop("DCM2_t_c_gtpa", 0x79_3e40),
            5 => t_c_ll(b0, b1, t),
            16 | 17 | 19 | 23 | 28 | 29 if b0.value_valid => t_p_p(b0, &mut tp),
            20 | 21 if b0.value_valid => t_p_l(b0, &mut tp),
            32 | 36 | 44 | 45 if b1.value_valid => t_p_p(b1, &mut tp),
            33 | 37 if b1.value_valid => t_p_l(b1, &mut tp),
            _ => TStatus::Failed,
        };
        let (c0, c1) = (b0.to_centre, b1.to_centre);
        if r == TStatus::Failed || c0 == c1 {
            return r;
        }
        let other = usize::from(!c1);
        self.circle_from_moved_centre(other, &tp, t)
    }

    /// Construct a variable circle with three bonds into the transform T:
    /// `DCM2_geometry_solver::variable_circle_compute_from_three(T)` (0x5902a0). [`GeometrySolver::compute`] calls it
    /// for three bonds, a circle geometry, and not three bonds to the centre. O(1) plus the construction.
    ///
    /// 1. The three bonds go through `convert_from_midpoint`.
    /// 2. The row is `16·alias(b0) + 4·alias(b1) + alias(b2)` of the partners. A bond to the centre (+129) with its
    ///    byte +88 clear gives the status 0. Else it adds 1024 for b0, 256 for b1, and 64 for b2.
    /// 3. The rows with one bond to the centre or none go to the `DCM2_t_c_*` and `DCM2_t_cp_*` constructions of the
    ///    table at 0x5902a0 (each with the bonds in its sequence and the root +1644). After `DCM2_t_c_ppp` (the row 0)
    ///    and `DCM2_t_cp_pp_l` (the rows 65, 260, and 1040, [`t_cp_pp_l`]), `circle_inverted` with the root function
    ///    can set T to the identity and give 0 ([`Self::circle_inverted`]). The port has `DCM2_t_c_ppp`
    ///    ([`t_c_ppp`]), `DCM2_t_cp_pp_p`, `DCM2_t_cp_pp_l`, `DCM2_t_cp_pl_l` ([`t_cp_pl_l`]), and `DCM2_t_cp_ll_p`
    ///    (the rows 84, 273, and 1029, [`t_cp_ll_p`], measured in the CAD seed 25082). A construction that
    ///    asks the frustum gives 0 and the question ([`FrustumAnswers`](super::dispatch::FrustumAnswers)).
    /// 4. Two bonds to the centre (the rows 320, 1088, and 1280 plus the bits of 0x330033): `compute_from_two_rigid` of
    ///    the two bonds to the centre ([`GeometrySolver::compute_from_two_rigid`]). After a success, T moves a copy of
    ///    the geometry of the solver (+1672). A copy of the third bond gets it (`load_geom`), and the result is
    ///    `DCM2_t_c_cp_1d(copy, bond, T)` ([`t_c_cp_1d`]). For the rows 1280, the copy of the bond gets
    ///    `DCM2_dynamic_root_update` ([`bond_dynamic_root_update`]) first.
    /// 5. Each other row gives 0.
    ///
    /// # Panics
    ///
    /// For the other constructions of step 3 (task G.7), for a solver with no geometry in step 4, and as the functions
    /// of steps 3 and 4.
    pub fn variable_circle_compute_from_three(&mut self, t: &mut Transform2d) -> TStatus {
        for b in &mut self.bonds[..3] {
            b.convert_from_midpoint();
        }
        let alias = [0, 1, 2].map(|i| self.bonds[i].gm_alias_f().0);
        let mut row = alias[2].wrapping_add(alias[1].wrapping_add(alias[0].wrapping_mul(4)).wrapping_mul(4));
        for (i, add) in [(0, 1024), (1, 256), (2, 64)] {
            let b = &self.bonds[i];
            if b.to_centre {
                if !b.value_valid {
                    return TStatus::Failed;
                }
                row = row.wrapping_add(add);
            }
        }
        let in_mask = |base: i32| u32::try_from(row - base).is_ok_and(|bit| bit <= 0x15 && 0x33_0033 & (1 << bit) != 0);
        let (pair, third) = if in_mask(320) {
            ((1, 2), 0)
        } else if in_mask(1088) {
            ((0, 2), 1)
        } else if in_mask(1280) {
            ((0, 1), 2)
        } else {
            let root = self.root;
            let b = &self.bonds;
            match row {
                0 => {
                    let status = t_c_ppp(&b[0], &b[1], &b[2], root, t);
                    return self.after_inversion_test(status, t, InversionRoot::CPpp, [0, 1, 2]);
                }
                1 => return t_c_ppl(&b[0], &b[1], &b[2], root, t),
                4 => return t_c_ppl(&b[0], &b[2], &b[1], root, t),
                16 => return t_c_ppl(&b[1], &b[2], &b[0], root, t),
                5 => return t_c_pll(&b[0], &b[1], &b[2], root, t),
                17 => return t_c_pll(&b[1], &b[0], &b[2], root, t),
                20 => return t_c_pll(&b[2], &b[0], &b[1], root, t),
                85 => return self.cp_ll_l(t, [0, 1, 2]),
                277 => return self.cp_ll_l(t, [0, 2, 1]),
                1045 => return self.cp_ll_l(t, [1, 2, 0]),
                84 => return t_cp_ll_p(&b[0], &b[1], &b[2], root, t),
                273 => return t_cp_ll_p(&b[0], &b[2], &b[1], root, t),
                1029 => return t_cp_ll_p(&b[1], &b[2], &b[0], root, t),
                64 => return t_cp_pp_p(&b[0], &b[1], &b[2], root, t),
                68 => return t_cp_pl_p(&b[0], &b[1], &b[2], root, t),
                80 => return t_cp_pl_p(&b[1], &b[0], &b[2], root, t),
                257 => return t_cp_pl_p(&b[0], &b[2], &b[1], root, t),
                272 => return t_cp_pl_p(&b[2], &b[0], &b[1], root, t),
                1025 => return t_cp_pl_p(&b[1], &b[2], &b[0], root, t),
                1028 => return t_cp_pl_p(&b[2], &b[1], &b[0], root, t),
                256 => return t_cp_pp_p(&b[0], &b[2], &b[1], root, t),
                1024 => return t_cp_pp_p(&b[1], &b[2], &b[0], root, t),
                65 => return self.cp_pp_l(t, [0, 1, 2]),
                260 => return self.cp_pp_l(t, [0, 2, 1]),
                1040 => return self.cp_pp_l(t, [1, 2, 0]),
                69 => return self.cp_pl_l(t, [0, 1, 2]),
                81 => return self.cp_pl_l(t, [1, 0, 2]),
                261 => return self.cp_pl_l(t, [0, 2, 1]),
                276 => return self.cp_pl_l(t, [2, 0, 1]),
                1041 => return self.cp_pl_l(t, [1, 2, 0]),
                1044 => return self.cp_pl_l(t, [2, 1, 0]),
                _ => {}
            }
            let function = match row {
                3 | 12 | 48 => "DCM2_t_c_pppa",
                21 => "DCM2_t_c_lll",
                _ => return TStatus::Failed,
            };
            not_ported(
                &format!("{function} of variable_circle_compute_from_three"),
                0x59_02a0,
                "G.7",
            );
        };
        let r = self.compute_from_two_rigid(t, pair.0, pair.1);
        if r == TStatus::Failed {
            return r;
        }
        let geometry = match &self.geometry {
            SolverGeometry::Other(g) => **g,
            SolverGeometry::Moving => *self.bonds[0].moving(),
            SolverGeometry::None => {
                panic!("variable_circle_compute_from_three (0x5902a0) reads the geometry of the solver (+1672)")
            }
        };
        let view = *self.bonds[third].view();
        let mut copy = BondGeometry { copy: true, ..geometry };
        copy.apply_transform(t, &view);
        let mut bond = self.bonds[third];
        bond.load_geom(copy, false);
        if third == 2 {
            bond_dynamic_root_update(&mut bond);
        }
        t_c_cp_1d(&copy, false, &bond, t)
    }

    /// The rows 65, 260, and 1040 of [`Self::variable_circle_compute_from_three`]: [`t_cp_pp_l`] of the bonds in
    /// the sequence `order`, then `circle_inverted` with `DCM2_r_cp_pp_l` ([`Self::circle_inverted`]). A result
    /// `true` of the test writes the identity into T and gives the status 0 (0x590722). O(1) plus the construction.
    ///
    /// # Panics
    ///
    /// As [`t_cp_pp_l`] and [`Self::circle_inverted`].
    fn cp_pp_l(&mut self, t: &mut Transform2d, order: [usize; 3]) -> TStatus {
        let root = self.root;
        let (a1, a2, a3) = three_bonds(&mut self.bonds, order);
        let status = t_cp_pp_l(a1, a2, a3, root, t, (&mut self.answers, order[0]));
        if self.answers.asked.is_some() {
            return TStatus::Failed;
        }
        self.after_inversion_test(status, t, InversionRoot::CpPpL, order)
    }

    /// The rows 85, 277, and 1045 of [`Self::variable_circle_compute_from_three`]: [`t_cp_ll_l`] of the bonds in the
    /// sequence `order`, with the answers of geometry slot 59 for the circle of the first bond. O(1).
    ///
    /// # Panics
    ///
    /// As [`t_cp_ll_l`].
    fn cp_ll_l(&mut self, t: &mut Transform2d, order: [usize; 3]) -> TStatus {
        let (a1, a2, a3) = three_bonds(&mut self.bonds, order);
        let status = t_cp_ll_l(a1, a2, a3, t, (&mut self.answers, order[0]));
        if self.answers.asked.is_some() {
            return TStatus::Failed;
        }
        status
    }

    /// The rows 69, 81, 261, 276, 1041, and 1044 of [`Self::variable_circle_compute_from_three`]: [`t_cp_pl_l`] of
    /// the bonds in the sequence `order`, with the inversion flag word of the geometry of the solver. O(1).
    ///
    /// # Panics
    ///
    /// As [`t_cp_pl_l`].
    fn cp_pl_l(&mut self, t: &mut Transform2d, order: [usize; 3]) -> TStatus {
        let (root, inversion) = (self.root, self.geometry_inversion);
        let (a1, a2, a3) = three_bonds(&mut self.bonds, order);
        let status = t_cp_pl_l(a1, a2, a3, root, t, (&mut self.answers, order[0], inversion));
        if self.answers.asked.is_some() {
            return TStatus::Failed;
        }
        status
    }

    /// The end of a row of `DCM2_t_c_ppp` or `DCM2_t_cp_pp_l` (LABEL_47 at 0x5906f0): `circle_inverted`
    /// ([`Self::circle_inverted`]) with the status of the construction. `true` writes the identity into T and gives
    /// the status 0. Else the status of the construction. O(1) plus the root function.
    ///
    /// # Panics
    ///
    /// As [`Self::circle_inverted`].
    fn after_inversion_test(
        &mut self,
        status: TStatus,
        t: &mut Transform2d,
        f: InversionRoot,
        order: [usize; 3],
    ) -> TStatus {
        match self.circle_inverted(status, t, f, order) {
            Some(false) => status,
            Some(true) => {
                t.set_identity();
                TStatus::Failed
            }
            None => TStatus::Failed,
        }
    }

    /// `DCM2_geometry_solver::circle_inverted(status, T, root function, a4, a5, a6)` (0x590030): `true` if T moves
    /// the circle through an inversion. The bonds `order` of the solver are a4, a5, and a6. O(1) plus the root
    /// function.
    ///
    /// 1. If the byte +1690 is set (the second try of `DCM2_variable_circle_set_g_g_g_compute`), +1689 becomes 0 and
    ///    the result is `false`. Else +1689 becomes 0 and +1690 becomes 1.
    /// 2. The status 0 gives `false`.
    /// 3. Geometry slot 60 (`allow_circle_inversion`) of the geometry of the solver (+1672): the answer 1 (`OFF`)
    ///    gives +1689 (`false`). The answer 2 (`OFF_STRICT`) sets the byte +1691.
    /// 4. Copies of the geometries that move in the three bonds go through T (`apply_transform(T, false)`), and copies
    ///    of the bonds get them (`load_geom`). The root function of the copies gives r.
    /// 5. With R the root of the solver (+1644), i the inversion bit and n the bit "inverted through infinity" of the
    ///    geometry of the solver ([`GeometrySolver::geometry_inversion`]): if the bits 0x100 of r and R are not equal
    ///    and not i, or if i, n, and the bits 0x100 are equal, +1689 becomes 1 and the result is `true`. Else +1689.
    ///
    /// The result is `None` if the list of answers has no answer for slot 60 or for a question of the root function.
    ///
    /// Measured with `gdb` in the CAD model of the seed 2351 (size 30): `DCM2_t_cp_pp_l` gives 2, the frustum gives
    /// 3 (`DEFAULT`) and option 10130 gives 1 (`OFF`), thus the result is 0, and +1689 thru +1691 are (0, 1, 0).
    ///
    /// # Panics
    ///
    /// As the root functions and [`FrustumAnswers::answer`](super::dispatch::FrustumAnswers::answer).
    pub fn circle_inverted(
        &mut self,
        status: TStatus,
        t: &Transform2d,
        f: InversionRoot,
        order: [usize; 3],
    ) -> Option<bool> {
        if self.inversion_tested {
            self.invert_through_infinity = false;
            return Some(false);
        }
        self.invert_through_infinity = false;
        self.inversion_tested = true;
        if status == TStatus::Failed {
            return Some(false);
        }
        let answer = self.answers.answer(FrustumQuestion::CircleInversion)?;
        if answer == 1 {
            return Some(self.invert_through_infinity);
        }
        if answer == 2 {
            self.inversion_strict = true;
        }
        let mut copies = order.map(|i| {
            let b = &self.bonds[i];
            let view = *b.view();
            let mut g = BondGeometry {
                copy: true,
                ..*b.moving()
            };
            g.apply_transform(t, &view);
            let mut c = *b;
            c.load_geom(g, false);
            c
        });
        let root = match f {
            InversionRoot::CPpp => r_c_ppp(&copies[0], &copies[1], &copies[2]),
            InversionRoot::CpPpL => {
                let mut zero = self.answers.zero_radius();
                let [c1, c2, c3] = &mut copies;
                let r = r_cp_pp_l(c1, c2, c3, (&mut zero, order[0]));
                self.answers.after_zero_radius(zero)?;
                r
            }
        };
        let (mine, theirs) = (self.root & 0x100, root & 0x100);
        let inverted = self.geometry_inversion & 4 != 0;
        let through_infinity = self.geometry_inversion & 8 != 0;
        if (mine != theirs && !inverted) || (inverted && through_infinity && mine == theirs) {
            self.invert_through_infinity = true;
            return Some(true);
        }
        Some(self.invert_through_infinity)
    }

    /// The end of [`Self::variable_circle_compute_from_two`] for a row with one bond to the centre (0x58fe9b thru
    /// 0x58ff1e): the bond `i` is the bond that does not go to the centre, and T' moved the centre. O(1).
    ///
    /// 1. T' moves a copy of the geometry that moves of the bond `i` (`DCM2_gm_transform`), and T' goes onto T
    ///    (`DCM2_transform_2d::apply(T', T, A, E, false)`).
    /// 2. `DCM2_dynamic_root_update` of the bond `i` ([`bond_dynamic_root_update`]).
    /// 3. A copy of the bond gets the moved copy (`load_geom`), and the result is `DCM2_t_c_cp_1d(copy, bond, T)`
    ///    ([`t_c_cp_1d`]). The copy is not the partner.
    /// 4. With g1 the moved copy and g2 the partner if the order byte (+40) is set, else the reverse: a dimension type
    ///    that is not 14, with `DCM2_dimension_root_changed(g1, g2, dd, 1)` and not dd slot 30, gives the status 0.
    ///    The original also writes 1 into the byte +1692, which only the solver writes.
    ///
    /// # Panics
    ///
    /// As [`t_c_cp_1d`] and [`dimension_root_changed`].
    fn circle_from_moved_centre(&mut self, i: usize, tp: &Transform2d, t: &mut Transform2d) -> TStatus {
        let b = &self.bonds[i];
        let view = *b.view();
        let mut copy = BondGeometry {
            copy: true,
            ..*b.moving()
        };
        copy.apply_transform(tp, &view);
        tp.compose_onto(t, b.globals.angular, b.globals.epsilon, false);
        bond_dynamic_root_update(&mut self.bonds[i]);
        let mut bond = self.bonds[i];
        bond.load_geom(copy, false);
        let r = t_c_cp_1d(&copy, false, &bond, t);
        let data = bond
            .dimension
            .expect("variable_circle_compute_from_two (0x58fed0) reads the dimension data of the bond (+16)");
        let fixed = *bond.fixed();
        let (g1, g2) = if bond.order { (copy, fixed) } else { (fixed, copy) };
        if data.kind.0 == 14 || !dimension_root_changed(&g1, &g2, &data, 1, bond.globals) || LOOP_PARAMETRIC_REVERSAL {
            r
        } else {
            TStatus::Failed
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::construct::bond::tests::{circle, data, globals, line, point};
    use crate::construct::dispatch::SolverGeometry;
    use crate::construct::geometry::BondGeometry;

    /// A bond of the circle (1, 2) with the radius 1.5, the partner `fixed`, the type `kind`, and `rows` constraints.
    fn bond(fixed: BondGeometry<'static>, kind: ConstraintKind, rows: i32, centre: bool) -> BondData<'static> {
        let mut b = BondData::new(
            Some(circle(1.0, 2.0, 1.5)),
            Some(fixed),
            Some(data(kind, 0.0)),
            true,
            0.0,
            None,
            globals(),
        );
        b.n_constraints = rows;
        b.to_centre = centre;
        b
    }

    /// The solver of `calculate_s_index` for a variable circle: the geometry is the circle of bond 0.
    fn solver(b0: BondData<'static>, b1: BondData<'static>) -> GeometrySolver<'static> {
        let mut s = GeometrySolver::from_two(b0, b1);
        s.set_geometry(SolverGeometry::Moving);
        s
    }

    #[test]
    fn a_concentric_and_a_coincident_give_the_value_1() {
        // `c8_radius_drag`: the COINCIDENT to the point 3 first, and the CONCENTRIC to the fixed point 1.
        let b0 = bond(point(1.5, 2.1), ConstraintKind::COINCIDENT, 1, false);
        let b1 = bond(point(0.0, 0.0), ConstraintKind::CONCENTRIC, 2, true);
        let s = solver(b0, b1).s_index(true);
        assert_eq!(s.case, SIndexCase::VALUE);
        assert_eq!(s.value.to_bits(), 1.0_f64.to_bits());
    }

    #[test]
    fn too_many_rows_and_the_type_64_give_the_case_2() {
        let b0 = bond(point(1.5, 2.1), ConstraintKind::COINCIDENT, 2, false);
        let b1 = bond(point(0.0, 0.0), ConstraintKind::CONCENTRIC, 2, true);
        assert_eq!(solver(b0, b1).s_index_from_two_non_rigid(), index(0.0, 2));
        let b0 = bond(point(1.5, 2.1), ConstraintKind::COINCIDENT, 1, false);
        let mut b1 = bond(point(0.0, 0.0), ConstraintKind::CONCENTRIC, 2, true);
        b1.kind = STAR_64;
        assert_eq!(solver(b0, b1).s_index_from_two_non_rigid(), index(0.0, 2));
    }

    #[test]
    fn two_bonds_of_one_row_go_to_the_partners() {
        // Not the same byte to the centre: the case 3 with 1.0.
        let l1 = line((0.0, 4.0), (1.0, 0.0));
        let l2 = line((4.0, 0.0), (0.0, 1.0));
        let b0 = bond(l1, ConstraintKind::TANGENT, 1, false);
        let b1 = bond(l2, ConstraintKind::TANGENT, 1, true);
        assert_eq!(solver(b0, b1).s_index_from_two_non_rigid(), index(1.0, 3));
        // Two line partners: `DCM2_s_c_ll` gives 1.0.
        let b1 = bond(l2, ConstraintKind::TANGENT, 1, false);
        assert_eq!(solver(b0, b1).s_index_from_two_non_rigid(), index(1.0, 3));
    }

    #[test]
    fn three_rows_with_no_bond_to_the_centre_give_the_start_value_for_two_points() {
        let b0 = bond(point(1.5, 2.1), ConstraintKind::COINCIDENT, 1, false);
        let b1 = bond(point(3.0, 0.0), ConstraintKind::DISTANCE, 2, false);
        assert_eq!(solver(b0, b1).s_index_from_two_non_rigid(), index(0.0, 2));
    }

    #[test]
    fn the_rows_of_singular_index_ud() {
        let p = point(1.5, 2.1);
        let l = line((0.0, 4.0), (1.0, 0.0));
        let a = bond(l, ConstraintKind::TANGENT, 1, false);
        assert_eq!(singular_index_ud(&a, &a), index(1.0, 3));
        // A partner with the alias 2 gives the row 6 or 9: the case 3 with 0.0.
        let mut c = bond(l, ConstraintKind::TANGENT, 1, false);
        c.fixed = None;
        c.fixed_alias = GeometryKind(2);
        assert_eq!(singular_index_ud(&c, &a), index(0.0, 3));
        assert_eq!(singular_index_ud(&a, &c), index(0.0, 3));
        // A circle partner has the alias 0, as a point: the row 0 goes to `DCM2_s_c_pp`.
        let q = bond(circle(5.0, 2.0, 1.0), ConstraintKind::TANGENT, 1, false);
        let pp = singular_index_ud(&q, &bond(p, ConstraintKind::COINCIDENT, 1, false));
        assert!(pp.value.is_finite() && (0.0..=1.0).contains(&pp.value), "{pp:?}");
        // The row 1 goes to `DCM2_s_c_pl(a1, a2)`, and the row 4 to `DCM2_s_c_pl(a2, a1)`: the two orders of the
        // bonds give the same value.
        let mut s = index(0.0, 3);
        s.define_from_single_double(s_c_pl(&q, &a));
        assert_eq!(singular_index_ud(&q, &a), s);
        assert_eq!(singular_index_ud(&a, &q), s);
    }

    /// A bond of one row of the circle (x, y, r) to the partner `fixed`, with the root of circles: 70 for a point
    /// and 79 for a line (+44). The order byte (+40) and the byte to the centre (+129) are clear.
    fn on_circle(x: f64, y: f64, r: f64, fixed: BondGeometry<'static>, kind: ConstraintKind) -> BondData<'static> {
        let root = if fixed.kind == GeometryKind::POINT { 70 } else { 79 };
        let mut b = BondData::new(
            Some(circle(x, y, r)),
            Some(fixed),
            Some(data(kind, 0.0)),
            true,
            0.0,
            None,
            globals(),
        );
        b.n_constraints = 1;
        b.root_argument = root;
        b.order = false;
        b.to_centre = false;
        b
    }

    /// `DCM2_r_c_pp` for the circle (0, 0) with the radius 1 and the points (3, 0) and (0, −2) outside: v1 = 2 and
    /// v2 = 1, thus w = 1 − 13 is less than −L. ((−√13 − 2) − 1)·0.5 + L is not more than 1, thus no far bit, and the
    /// root is the root of `DCM2_r_2d`.
    #[test]
    fn r_c_pp_with_no_far_bit_is_the_root_of_r_2d() {
        let pair = || {
            (
                on_circle(0.0, 0.0, 1.0, point(3.0, 0.0), ConstraintKind::COINCIDENT),
                on_circle(0.0, 0.0, 1.0, point(0.0, -2.0), ConstraintKind::COINCIDENT),
            )
        };
        let (mut a1, mut a2) = pair();
        let (mut c1, mut c2) = pair();
        assert_eq!(r_c_pp(&mut a1, &mut a2), r_2d(&mut c1, &mut c2, false, None));
    }

    /// `DCM2_s_c_pp` for the circle (0, 0) with the radius 1 and two COINCIDENT points. The root 70 has the signs
    /// (−1, 1, 1), thus the signed distance of a point at the distance n from the centre is n − 1.
    #[test]
    fn the_sides_of_two_points_give_the_value_of_s_c_pp() {
        let pair = |p1: (f64, f64), p2: (f64, f64)| {
            let b1 = on_circle(0.0, 0.0, 1.0, point(p1.0, p1.1), ConstraintKind::COINCIDENT);
            let b2 = on_circle(0.0, 0.0, 1.0, point(p2.0, p2.1), ConstraintKind::COINCIDENT);
            (b1, b2)
        };
        let x = |p1: (f64, f64), p2: (f64, f64)| Vec2::new(p1.0 - p2.0, p1.1 - p2.1).length();
        // Two points outside: s1 = 2 and s2 = 1, thus |cos(2·atan2(1, x))|.
        let (p1, p2) = ((3.0, 0.0), (0.0, -2.0));
        let (b1, b2) = pair(p1, p2);
        let t = maths::atan2(1.0, x(p1, p2));
        assert_eq!(s_c_pp(&b1, &b2).to_bits(), maths::cos(t + t).abs().to_bits());
        // The point 2 inside: s2 = −0.5, thus |sin(4·atan2(|s1|, x + |s2|))|.
        let (p1, p2) = ((3.0, 0.0), (0.0, -0.5));
        let (b1, b2) = pair(p1, p2);
        let t = maths::atan2(2.0, x(p1, p2) + 0.5);
        assert_eq!(s_c_pp(&b1, &b2).to_bits(), maths::sin(t * 4.0).abs().to_bits());
        // The point 1 inside: |sin(4·atan2(|s2|, x + |s1|))|.
        let (b2, b1) = pair(p1, p2);
        let t = maths::atan2(2.0, x(p1, p2) + 0.5);
        assert_eq!(s_c_pp(&b1, &b2).to_bits(), maths::sin(t * 4.0).abs().to_bits());
        // Two points inside: 1.0.
        let (b1, b2) = pair((0.5, 0.0), (0.0, -0.5));
        assert_eq!(s_c_pp(&b1, &b2), 1.0);
        // One position of the two points: the directions are parallel, and the value is 0.0. With the byte "correct
        // s indices required", the two unit vectors to the centre have the scalar product 1, thus the value is −1.0.
        let (mut b1, mut b2) = pair((3.0, 0.0), (3.0, 0.0));
        assert_eq!(s_c_pp(&b1, &b2), 0.0);
        b1.globals.correct_s_indices = true;
        b2.globals.correct_s_indices = true;
        assert_eq!(s_c_pp(&b1, &b2), -1.0);
        assert_eq!(singular_index_ud(&b1, &b2), index(-1.0, 0));
    }

    #[test]
    fn the_five_calls_of_s_c_pl_in_circles() {
        // `x2_comsol_circles` (measured with gdb at 0x2e2920): the row 4 of `DCM2_singular_index_ud`, with the line
        // y = 0 (the base (−0.5, 0)) and the linear resolution 1e-8. The columns are the centre, the radius, the
        // point, the order byte of the point bond (+40), |d1|, and the result. The call 4 is the same as the call 3.
        let x3 = f64::from_bits(0x3ffa_f862_5379_d6ee);
        let calls = [
            (
                (2.4, 0.6),
                0.6,
                (0.3, 0.8),
                false,
                0x3ff8_26eb_e52d_d720_u64,
                0x3fee_96cd_68da_daf8_u64,
            ),
            (
                (0.3, 0.8),
                0.8,
                (2.4, 0.6),
                true,
                0x3ff4_f3b8_b1fa_a3ed,
                0x3fed_ff0c_5fee_ff89,
            ),
            (
                (0.3, 0.8),
                0.8,
                (x3, 0.6),
                true,
                0x3fe3_3333_3333_3332,
                0x3ff0_0000_0000_0000,
            ),
            (
                (x3, 0.6),
                0.6,
                (0.3, 0.8),
                false,
                0x3fe9_9999_9999_9999,
                0x3ff0_0000_0000_0000,
            ),
        ];
        for ((cx, cy), r, (px, py), order, d1, value) in calls {
            let on_line = on_circle(cx, cy, r, line((-0.5, 0.0), (1.0, 0.0)), ConstraintKind::TANGENT);
            let mut on_point = on_circle(cx, cy, r, point(px, py), ConstraintKind::COINCIDENT);
            on_point.order = order;
            assert_eq!(current_signed_distance(&on_point).abs().to_bits(), d1);
            assert_eq!(current_signed_distance(&on_line).to_bits(), 0x8000_0000_0000_0000);
            assert_eq!(s_c_pl(&on_point, &on_line).to_bits(), value);
            let s = singular_index_ud(&on_line, &on_point);
            assert_eq!((s.value.to_bits(), s.case), (value, SIndexCase::VALUE));
        }
    }

    #[test]
    fn the_root_of_a_circle_tangent_to_a_line_and_through_a_point_is_1() {
        // `x2_comsol_circles` (measured with gdb at 0x2e2810): `DCM2_r_2d` gives 1, t = −0 + 0.6, and k = −0.6.
        let mut on_line = on_circle(2.4, 0.6, 0.6, line((-0.5, 0.0), (1.0, 0.0)), ConstraintKind::TANGENT);
        let mut on_point = on_circle(2.4, 0.6, 0.6, point(0.3, 0.8), ConstraintKind::COINCIDENT);
        assert_eq!(r_2d(&mut on_point, &mut on_line, false, None), 1);
        assert_eq!(r_c_pl(&mut on_point, &mut on_line), 1);
        // The solver of `DCM2_variable_circle_set_g_g_root`: the line bond first, thus the row 28.
        let mut s = solver(on_line, on_point);
        assert_eq!(s.variable_circle_root_from_two_non_rigid(), 1);
        // The line below the circle with the other direction: k > 0 and t > 0 give q + 3.
        let mut below = on_circle(2.4, 0.6, 0.6, line((-0.5, 0.0), (-1.0, 0.0)), ConstraintKind::TANGENT);
        let q = r_2d(&mut on_point.clone(), &mut below.clone(), false, None).wrapping_sub(1) & 1;
        assert_eq!(r_c_pl(&mut on_point, &mut below), q + 3);
    }

    #[test]
    fn the_signed_distance_reads_the_radius_of_a_circle_partner_only() {
        let view = globals().view;
        let partner = circle(0.3, 0.8, 0.8);
        // `x2_comsol_circles` (measured with gdb at 0x2e20a7 and 0x2e22f6): the root 70 gives the signs (−1, 1), thus
        // the radius of the circle partner. A line partner with the root 79 gives −0.0.
        let d = dm_signed_distance(Some(&partner), 0.0, false, 70, &view);
        assert_eq!(d.to_bits(), 0x3fe9_9999_9999_999a);
        let l = line((-0.5, 0.0), (1.0, 0.0));
        let d = dm_signed_distance(Some(&l), 0.0, false, 79, &view);
        assert_eq!(d.to_bits(), 0x8000_0000_0000_0000);
        // The root 1 has the signs (−1, 1): (v + rf)·1 with the order byte, and (−rf − v)·(−1) without it.
        assert_eq!(dm_signed_distance(Some(&partner), 2.0, true, 1, &view), 2.0 + 0.8);
        assert_eq!(dm_signed_distance(Some(&partner), 2.0, false, 1, &view), -(-0.8 - 2.0));
        assert_eq!(dm_signed_distance(None, 2.0, true, 1, &view), 2.0);
    }

    /// One call of `DCM2_t_c_pl` in `x2_comsol_circles`, measured with gdb at 0x2e1fd0, 0x2e2518, and 0x2e2572.
    struct Measured {
        /// The centre (slot 53) and the radius (slot 54) of the circle that moves
        circle: (u64, u64, u64),
        /// The centre and the radius of the partner circle of the first bond
        partner: (u64, u64, u64),
        /// The x of the base of the line y = 0, with the direction (1, 0)
        base: u64,
        /// The offset 1 of the transform of the circle in the state 5 (0x2e2659), or 0 in the state 4
        offset: u64,
        /// c, s, tx, and ty of T before the call
        before: [u64; 4],
        /// tx and ty of T after the call
        after: (u64, u64),
    }

    /// The six measured calls. The calls 1, 3, and 5 have the state 5, and the calls 2, 4, and 6 the state 4.
    const CALLS: [Measured; 6] = {
        const TURN: (u64, u64) = (0x3fef_ffff_ffaa_53cf, 0x3f02_830b_f9db_2577);
        const R1: u64 = 0x3fe3_3d1a_c1c8_40ff;
        const SIX: u64 = 0x3fe3_3333_3333_3333;
        const B1: u64 = 0xbfdf_f521_3519_9d2c;
        const HALF: u64 = 0xbfe0_0000_0000_0000;
        const P1: (u64, u64, u64) = (0x3fd3_4ac5_a100_6076, 0x3fe9_a2cc_0bb6_4afc, 0x3fe9_a2cc_0bb6_4afc);
        const P2: (u64, u64, u64) = (0x3fd3_3333_3333_3333, 0x3fe9_9999_9999_999a, 0x3fe9_9999_9999_999a);
        const ONE: u64 = 0x3ff0_0000_0000_0000;
        const IDENTITY: [u64; 4] = [ONE, 0, 0, 0];
        [
            Measured {
                circle: (0x4003_3704_566c_3b88, 0x3fe3_40b5_fb92_5f9c, R1),
                partner: P1,
                base: B1,
                offset: 0x3f53_cf1d_2a1b_9800,
                before: [TURN.0, TURN.1, 0x3f50_c222_da58_d5ef, 0x3f42_bdc1_ca5f_29e6],
                after: (0xbfe6_c3bb_bb87_fdd1, 0x3f21_436a_8792_e798),
            },
            Measured {
                circle: (0x4003_3333_3333_3333, SIX, SIX),
                partner: P2,
                base: HALF,
                offset: 0,
                before: IDENTITY,
                after: (0xbfe6_dc08_25d9_1ef0, 0xbca0_0000_0000_0000),
            },
            Measured {
                circle: (0x3ffb_0004_9b1c_47be, 0x3fe3_415c_cf79_02dc, R1),
                partner: P1,
                base: B1,
                offset: 0x3f53_cf1d_2a1b_9800,
                before: [TURN.0, TURN.1, 0x3f50_c222_da58_d5ef, 0x3f42_bdc1_ca5f_29e6],
                after: (0x3f68_4c67_f060_d2f8, 0x3f0b_58b0_757b_9e60),
            },
            Measured {
                circle: (0x3ffa_f862_5379_d6ee, SIX, SIX),
                partner: P2,
                base: HALF,
                offset: 0,
                before: IDENTITY,
                after: (0, 0xbca0_0000_0000_0000),
            },
            Measured {
                circle: (0x3ffa_ff89_d459_5df3, 0x3fe6_717d_b06a_ed38, 0x3fe3_3bb0_88d7_882b),
                partner: (0x3fd3_4ac5_a100_6076, ONE, ONE),
                base: B1,
                offset: 0x3f50_faab_48a9_f000,
                before: [TURN.0, TURN.1, 0x3f50_c222_da58_d5ef, 0x3fb9_9a4b_54bb_9264],
                after: (0x3fc5_328a_bc7d_1084, 0xbf34_1de7_df95_fc00),
            },
            Measured {
                circle: (0x3ffa_f862_5379_d6ee, 0x3fe9_9999_9999_9999, SIX),
                partner: (0x3fd3_3333_3333_3333, ONE, ONE),
                base: HALF,
                offset: 0,
                before: [ONE, 0, 0, 0x3fc9_9999_9999_9998],
                after: (0x3fc4_ef4b_6c93_4138, 0x3ca0_0000_0000_0000),
            },
        ]
    };

    /// The two bonds of a measured call: the bond to the partner circle (the root 70) and the bond to the line (the
    /// root 79). In the state 5 the circle has the offset in slot 2, and its cached radius is R − offset.
    fn measured_bonds(m: &Measured) -> (BondData<'static>, BondData<'static>) {
        let f = f64::from_bits;
        let mut moving = circle(f(m.circle.0), f(m.circle.1), f(m.circle.2));
        let mut g = globals();
        if m.offset != 0 {
            let o1 = f(m.offset);
            let r0 = f(m.circle.2) - o1;
            assert_eq!(
                (o1 + r0).to_bits(),
                m.circle.2,
                "the cached radius gives R in the state 5"
            );
            moving = circle(f(m.circle.0), f(m.circle.1), r0);
            moving.slots.slots[2].offset_1 = o1;
            g.view.state = ApplyState(5);
        }
        let partner = circle(f(m.partner.0), f(m.partner.1), f(m.partner.2));
        let on = |fixed: BondGeometry<'static>, root: i32| {
            let mut b = BondData::new(
                Some(moving),
                Some(fixed),
                Some(data(ConstraintKind::TANGENT, 0.0)),
                true,
                0.0,
                None,
                g,
            );
            (b.n_constraints, b.root_argument, b.order, b.to_centre) = (1, root, false, false);
            b
        };
        (on(partner, 70), on(line((f(m.base), 0.0), (1.0, 0.0)), 79))
    }

    #[test]
    fn the_six_calls_of_t_c_pl_in_circles() {
        for (i, m) in CALLS.iter().enumerate() {
            let (on_partner, on_line) = measured_bonds(m);
            let before = Transform2d {
                c: f64::from_bits(m.before[0]),
                s: f64::from_bits(m.before[1]),
                tx: f64::from_bits(m.before[2]),
                ty: f64::from_bits(m.before[3]),
                ..Transform2d::IDENTITY
            };
            let mut t = before;
            assert_eq!(
                t_c_pl(&on_partner, &on_line, 1, false, &mut t),
                TStatus::Exact,
                "call {}",
                i + 1
            );
            let words = |t: &Transform2d| [t.offset_1, t.offset_2, t.c, t.s, t.tx, t.ty].map(f64::to_bits);
            let mut expected = words(&before);
            (expected[4], expected[5]) = m.after;
            assert_eq!(words(&t), expected, "call {}", i + 1);
            // The solver of `DCM2_variable_circle_set_g_g_compute`: the line bond first, thus the row 4.
            let mut s = GeometrySolver::from_two(on_line, on_partner);
            s.root = 1;
            let mut t = before;
            assert_eq!(s.variable_circle_compute_from_two(&mut t), TStatus::Exact);
            assert_eq!(words(&t), expected, "call {} through the solver", i + 1);
        }
    }

    #[test]
    fn the_bit_1_of_the_root_and_the_negative_flag_select_the_sign_along_the_line() {
        let (on_partner, on_line) = measured_bonds(&CALLS[1]);
        let run = |root: i32, negative: bool| {
            let mut t = Transform2d::IDENTITY;
            (t_c_pl(&on_partner, &on_line, root, negative, &mut t), t)
        };
        // The sign v19 is −1 if the bit k AND 1 and `negative` are not equal.
        assert_eq!(run(2, false), run(1, true));
        assert_eq!(run(2, true), run(1, false));
        assert_ne!(run(2, false).1, run(1, false).1);
        // The point bond first: the row 1 of the solver calls `DCM2_t_c_pl` with the bonds in this sequence, and the
        // flag of the value of the point bond.
        let mut s = solver(on_partner, on_line);
        s.root = 1;
        let mut t1 = Transform2d::IDENTITY;
        let status = s.variable_circle_compute_from_two(&mut t1);
        let mut t2 = Transform2d::IDENTITY;
        let direct = t_c_pl(&on_partner, &on_line, 1, 0.0 > on_partner.effective_value, &mut t2);
        assert_eq!((status, t1), (direct, t2));
        // The row 0 (two point partners) goes to `DCM2_t_c_pp`.
        let mut s = solver(on_partner, on_partner);
        s.root = 1;
        let mut t1 = Transform2d::IDENTITY;
        let status = s.variable_circle_compute_from_two(&mut t1);
        let (mut a, mut b) = (on_partner, on_partner);
        let mut t2 = Transform2d::IDENTITY;
        let negative = 0.0 > a.effective_value * b.effective_value;
        let direct = t_c_pp(&mut a, &mut b, 1, negative, &mut t2);
        assert_eq!((status, t1), (direct, t2));
    }

    #[test]
    fn circle_inverted_asks_one_time_and_the_answer_off_ends_the_test() {
        let p = |x, y| on_circle(0.0, 0.0, 1.0, point(x, y), ConstraintKind::COINCIDENT);
        let mut s = GeometrySolver::from_three(p(1.0, 0.0), p(0.0, 1.0), p(-1.0, 0.0));
        s.answers.ask = true;
        let t = Transform2d::IDENTITY;
        // The status 0 gives `false` with no question, and +1690 stays set for the second try.
        assert_eq!(
            s.circle_inverted(TStatus::Failed, &t, InversionRoot::CPpp, [0, 1, 2]),
            Some(false)
        );
        assert!(s.inversion_tested && s.answers.asked.is_none());
        s.invert_through_infinity = true;
        assert_eq!(
            s.circle_inverted(TStatus::Exact, &t, InversionRoot::CPpp, [0, 1, 2]),
            Some(false)
        );
        assert!(!s.invert_through_infinity);
        // A first test asks slot 60. The answer 1 (`OFF`) gives `false`, and 2 sets +1691.
        s.inversion_tested = false;
        assert_eq!(
            s.circle_inverted(TStatus::Exact, &t, InversionRoot::CPpp, [0, 1, 2]),
            None
        );
        assert!(matches!(s.answers.asked, Some((FrustumQuestion::CircleInversion, _))));
        for (answer, strict) in [(1, false), (2, true)] {
            s.inversion_tested = false;
            s.inversion_strict = false;
            s.answers = super::super::dispatch::FrustumAnswers {
                ask: true,
                answers: vec![answer],
                ..Default::default()
            };
            let r = s.circle_inverted(TStatus::Exact, &t, InversionRoot::CPpp, [0, 1, 2]);
            assert_eq!((r.is_some(), s.inversion_strict), (true, strict));
        }
    }

    #[test]
    fn the_branches_of_s_c_pl_that_no_scenario_measures() {
        // The line y = 0 with the direction (−1, 0): the centre (2.4, 0.6) gives k = 0.6, and the TANGENT gives t =
        // 0.6. Thus g = 1, h = 0.8, the signed distance of the point is |(2.1, −0.2)| − 0.6, and the `atan` path.
        let below = line((-0.5, 0.0), (-1.0, 0.0));
        let on_line = on_circle(2.4, 0.6, 0.6, below, ConstraintKind::TANGENT);
        let on_point = on_circle(2.4, 0.6, 0.6, point(0.3, 0.8), ConstraintKind::COINCIDENT);
        let d1 = Vec2::new(2.1, -0.2).length() - 0.6;
        let v = (-0.0 - 0.8) / d1;
        let expected = maths::cos(maths::atan(v) + FRAC_PI_4);
        assert_eq!(s_c_pl(&on_point, &on_line).to_bits(), expected.to_bits());
        // The point (2.4, 0) is on the circle and on the line: L > d1 and L > d2. Without the byte "correct s indices
        // required", 1.0. With it, h = 0 and u = (0, 1), thus |u·(1, 0)| = 0.
        let mut on_line = on_circle(2.4, 0.6, 0.6, line((-0.5, 0.0), (1.0, 0.0)), ConstraintKind::TANGENT);
        let mut on_point = on_circle(2.4, 0.6, 0.6, point(2.4, 0.0), ConstraintKind::COINCIDENT);
        assert_eq!(s_c_pl(&on_point, &on_line), 1.0);
        on_line.globals.correct_s_indices = true;
        on_point.globals.correct_s_indices = true;
        assert_eq!(s_c_pl(&on_point, &on_line), 0.0);
        // The point (1, 0) on the circle (0, 0) with the radius 1, and the line y = −3 at the distance 2 (s = 1):
        // k = −3, t = 3, thus g = −1, h = −3, e = 3, and the value is 1 − 2/3.
        let on_line = on_circle(0.0, 0.0, 1.0, line((0.0, -3.0), (1.0, 0.0)), ConstraintKind::DISTANCE);
        let on_point = on_circle(0.0, 0.0, 1.0, point(1.0, 0.0), ConstraintKind::COINCIDENT);
        assert_eq!(s_c_pl(&on_point, &on_line), 1.0 - 2.0 / 3.0);
        // The line y = 0.5 cuts the circle (s = −1, d2 = 0.5, k = 0.5, t = 0.5, g = 1). The point (0, 1) is on the
        // other side of the line (h = −0.5), thus e = −0.5 and the value is 1 + e/d2 = 0. The point (1, 0) gives
        // e = 0.5, thus 1.0.
        let on_line = on_circle(0.0, 0.0, 1.0, line((0.0, 0.5), (1.0, 0.0)), ConstraintKind::DISTANCE);
        let on_point = on_circle(0.0, 0.0, 1.0, point(0.0, 1.0), ConstraintKind::COINCIDENT);
        assert_eq!(s_c_pl(&on_point, &on_line), 0.0);
        let on_point = on_circle(0.0, 0.0, 1.0, point(1.0, 0.0), ConstraintKind::COINCIDENT);
        assert_eq!(s_c_pl(&on_point, &on_line), 1.0);
    }
}
