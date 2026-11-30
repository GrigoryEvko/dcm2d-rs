//! The roots and the s index of a variable circle with three bonds (task K.5, parts n and o):
//! `DCM2_geometry_solver::variable_circle_root_from_three` (0x58d010), the root `DCM2_r_cp_pl_l` (0x2e81c0),
//! `DCM2_bond_data::current_signed_distance` (0x2beb50, with `DCM2_dm_current_signed_distance`, 0x38bdf0),
//! `DCM2_geometry_solver::circle_s_index_from_three` (0x58d7a0), and the static `s_cp_pp_l` (0x2e8da0).
//!
//! A name `r_cp_pl_l` reads the three bonds in the order of its arguments: a point on the circle ("p"), a line that
//! is tangent to the circle ("pl"), and a line through the centre ("l"). The solver gives the bonds in this order
//! for the code 22764.

mod roots;
mod s_c;
mod t_cp_pl_l;
mod t_cp_pp_l;

use d3u::geom::Vec2;
pub use roots::{r_c_ppl, r_c_ppp, r_cp_pl_p, r_cp_pp_l, r_cp_pp_p};
pub use s_c::{s_c_lll, s_c_ppl, s_c_ppp};
pub use t_cp_pl_l::t_cp_pl_l;
pub use t_cp_pp_l::{dm_circle_radius, solve_quadratic, t_cp_pp_l, valid_radius_answered};

use super::bond::BondData;
use super::dispatch::GeometrySolver;
use super::non_rigid::dm_signed_distance;
use crate::branch::jbe;
use crate::measure::dimension_points::gm_projected_point;
use crate::measure::roots::CircleRoot;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::resolve::s_index::{SIndex, SIndexCase};
use crate::system::partition::measures::lines_intersect;
use crate::system::prepare::maxsd;

/// The radius bits of a geometry type (0x404): the circle (2) and the fixed-radius circle (12).
const RADIUS_BITS: u32 = 0x404;
/// The constant at 0xb89010 of the one value t of `DCM2_r_cp_pl_l` (step 4, A > |u2 · u3|).
const HALF: f64 = 0.5;
/// The code 21952 + 812 (0x58d0cc): the partners of the bonds 0, 1, and 2 are a line (the bond 0, to the centre), a
/// line, and a point.
const CP_PL_L: i32 = 22_764;
/// The code 21952 + 29 (0x58d0ba): the partners of the bonds 0, 1, and 2 are a line (the bond 0, to the centre), a
/// point, and a line.
const CP_LP_L: i32 = 21_981;

/// The flags of the dimension data (+120) that make `variable_circle_root_from_three` copy the circle root of a point
/// bond (`test` with 0x60000).
const POINT_ROOT_FLAGS: u32 = 0x6_0000;

/// Panic for a root path that this port does not have yet.
fn not_ported_root(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) comes with task {task}")
}

impl GeometrySolver<'_> {
    /// The root of a variable circle with three bonds: `DCM2_geometry_solver::variable_circle_root_from_three()`
    /// (0x58d010). O(1).
    ///
    /// 1. `convert_from_midpoint` of the bonds 0, 1, and 2, in this order.
    /// 2. The code is `28·a0 + 784·a1 + a2`, with a the alias of the partner of each bond (`gm_alias_f`). The code
    ///    gets 21952 for the byte +129 ("to the centre") of the bond 0, 43904 for the bond 1, and 87808 for the
    ///    bond 2.
    /// 3. The codes 1, 28, and 784 (two point partners and a line) first copy the circle root (+136) of a point
    ///    bond to its root argument (+44) (`copy_circle_root_of_point_pair`).
    /// 4. The switch of the code gives the root function and the sequence of the bonds. Each other code gives −1:
    ///
    /// | Code | Function | Bonds |
    /// |---|---|---|
    /// | 0 | [`r_c_ppp`] | 0, 1, 2 |
    /// | 1, 28, 784 | [`r_c_ppl`] | (0, 1, 2), (1, 2, 0), (0, 2, 1) |
    /// | 3, 84, 2352 | `DCM2_r_c_pppa` (0x2e0190): 1 | |
    /// | 29, 785, 812 | `DCM2_r_c_pll` (0x2f21e0) | (1, 0, 2), (0, 1, 2), (2, 0, 1) |
    /// | 813 | `DCM2_r_c_lll` (0x2f3690): 0 | |
    /// | 21952, 43904, 87808 | [`r_cp_pp_p`] | (1, 2, 0), (0, 2, 1), (0, 1, 2) |
    /// | 21953, 22736, 43905, 43932, 87836, 88592 | [`r_cp_pl_p`] | (1, 2, 0), (2, 1, 0), (0, 2, 1), (2, 0, 1), (1, 0, 2), (0, 1, 2) |
    /// | 21980, 44688, 87809 | [`r_cp_pp_l`] (writes the root of its third bond) | (1, 2, 0), (0, 2, 1), (0, 1, 2) |
    /// | 21981, 22764, 44689, 44716, 87837, 88593 | [`r_cp_pl_l`] | (1, 2, 0), (2, 1, 0), (0, 2, 1), (2, 0, 1), (1, 0, 2), (0, 1, 2) |
    /// | 22737, 43933, 88620 | `DCM2_r_cp_ll_p` (0x2ea250) | (1, 2, 0), (0, 2, 1), (0, 1, 2) |
    /// | 22765, 44717, 88621 | `DCM2_r_cp_ll_l` (0x2eab60): 0 | |
    /// | 65856, 65857, 65884, 65885, 66640, 66641, 66668, 66669 | `root_from_two_rigid(0, 1)` | |
    /// | 109760, 109761, 109788, 109789, 110544, 110545, 110572, 110573 | `root_from_two_rigid(0, 2)` | |
    /// | 131712, 131713, 131740, 131741, 132496, 132497, 132524, 132525 | `root_from_two_rigid(1, 2)` | |
    ///
    /// Measured with `gdb` in `x2_comsol_model1` (step 762): in `DCM2_variable_circle_set_g_g_g_root` (0x9474c0) the
    /// code is 22764, and in `DCM2_g_node::calculate_s_index` (0x90fa80) the bonds have a different order and the
    /// code is 21981. The two calls give the root 14. In `x2_comsol_circles`, `calculate_s_index` gives the code
    /// 21981 with the root 2 and the code 22764 with the roots 2 and 9.
    ///
    /// # Panics
    ///
    /// For `DCM2_r_c_pll` and `DCM2_r_cp_ll_p` (task K.5), and as the root functions.
    pub fn variable_circle_root_from_three(&mut self) -> i32 {
        for b in &mut self.bonds[..3] {
            b.convert_from_midpoint();
        }
        let code = self.three_bond_code();
        let flag = match code {
            1 => self.copy_circle_root_of_point_pair(0, 1),
            28 => self.copy_circle_root_of_point_pair(1, 2),
            784 => self.copy_circle_root_of_point_pair(0, 2),
            _ => false,
        };
        // `DCM2_r_cp_pp_l` writes the root of its third bond, and it can ask the frustum.
        let zero = &mut self.zero_radius;
        match code {
            21980 => {
                let (b0, rest) = self.bonds.split_at_mut(1);
                return r_cp_pp_l(&rest[0], &rest[1], &mut b0[0], (zero, 1));
            }
            44688 => {
                let (b0, rest) = self.bonds.split_at_mut(1);
                let (b1, rest) = rest.split_at_mut(1);
                return r_cp_pp_l(&b0[0], &rest[0], &mut b1[0], (zero, 0));
            }
            87809 => {
                let (b01, rest) = self.bonds.split_at_mut(2);
                return r_cp_pp_l(&b01[0], &b01[1], &mut rest[0], (zero, 0));
            }
            _ => {}
        }
        let pll = || -> i32 { not_ported_root("DCM2_r_c_pll of variable_circle_root_from_three", 0x2f_21e0, "K.5") };
        let ll_p = || -> i32 { not_ported_root("DCM2_r_cp_ll_p of variable_circle_root_from_three", 0x2e_a250, "K.5") };
        let [b0, b1, b2] = [&self.bonds[0], &self.bonds[1], &self.bonds[2]];
        match code {
            0 => r_c_ppp(b0, b1, b2),
            1 => r_c_ppl(b0, b1, b2, flag),
            28 => r_c_ppl(b1, b2, b0, flag),
            784 => r_c_ppl(b0, b2, b1, flag),
            3 | 84 | 2352 => 1,
            29 | 785 | 812 => pll(),
            813 | 22765 | 44717 | 88621 => 0,
            21952 => r_cp_pp_p(b1, b2, b0),
            43904 => r_cp_pp_p(b0, b2, b1),
            87808 => r_cp_pp_p(b0, b1, b2),
            21953 => r_cp_pl_p(b1, b2, b0),
            22736 => r_cp_pl_p(b2, b1, b0),
            43905 => r_cp_pl_p(b0, b2, b1),
            43932 => r_cp_pl_p(b2, b0, b1),
            87836 => r_cp_pl_p(b1, b0, b2),
            88592 => r_cp_pl_p(b0, b1, b2),
            CP_LP_L => r_cp_pl_l(b1, b2, b0),
            CP_PL_L => r_cp_pl_l(b2, b1, b0),
            44689 => r_cp_pl_l(b0, b2, b1),
            44716 => r_cp_pl_l(b2, b0, b1),
            87837 => r_cp_pl_l(b1, b0, b2),
            88593 => r_cp_pl_l(b0, b1, b2),
            22737 | 43933 | 88620 => ll_p(),
            65856 | 65857 | 65884 | 65885 | 66640 | 66641 | 66668 | 66669 => self.root_from_two_rigid(0, 1),
            109_760 | 109_761 | 109_788 | 109_789 | 110_544 | 110_545 | 110_572 | 110_573 => {
                self.root_from_two_rigid(0, 2)
            }
            131_712 | 131_713 | 131_740 | 131_741 | 132_496 | 132_497 | 132_524 | 132_525 => {
                self.root_from_two_rigid(1, 2)
            }
            _ => -1,
        }
    }

    /// The step of the codes 1, 28, and 784 of `variable_circle_root_from_three` (0x58d10a thru 0x58d1ef) for the
    /// bonds `i` and `j` of two point partners: if the two bonds have the type 6 (+92), the circle root (+136) of the
    /// first of the two bonds whose dimension data (+16) has a flag of 0x60000 (+120) goes to its root argument
    /// (+44). The result is `true` for a copy (the last argument of `DCM2_r_c_ppl`). O(1).
    ///
    /// # Panics
    ///
    /// For a bond with no dimension data: the original reads a null pointer.
    fn copy_circle_root_of_point_pair(&mut self, i: usize, j: usize) -> bool {
        if self.bonds[i].kind.0 != 6 || self.bonds[j].kind.0 != 6 {
            return false;
        }
        for k in [i, j] {
            let b = &mut self.bonds[k];
            let flags = b
                .dimension
                .as_ref()
                .expect("variable_circle_root_from_three (0x58d010) reads the dimension data (+16) of a point bond")
                .flags;
            if flags & POINT_ROOT_FLAGS != 0 {
                b.root_argument = b.circle_root;
                return true;
            }
        }
        false
    }

    /// The code of the three bonds of `variable_circle_root_from_three` (0x58d041 thru 0x58d094) and of
    /// `circle_s_index_from_three` (0x58d815 thru 0x58d880): `28·a0 + 784·a1 + a2`, with a the alias of the partner
    /// of each bond, plus 21952, 43904, and 87808 for the byte +129 of the bonds 0, 1, and 2. O(1).
    fn three_bond_code(&self) -> i32 {
        let alias = |b: &BondData| b.gm_alias_f().0;
        let [b0, b1, b2] = [&self.bonds[0], &self.bonds[1], &self.bonds[2]];
        let mut code = alias(b2)
            .wrapping_add(alias(b1).wrapping_mul(784))
            .wrapping_add(alias(b0).wrapping_mul(28));
        for (b, add) in [(b0, 21_952), (b1, 43_904), (b2, 87_808)] {
            if b.to_centre {
                code = code.wrapping_add(add);
            }
        }
        code
    }

    /// The s index of a variable circle with three bonds: `DCM2_geometry_solver::circle_s_index_from_three()`
    /// (0x58d7a0). O(1).
    ///
    /// 1. The result is the case 0 (−1.0) if +1656 is set or if [`Self::variable_circle_root_from_three`] gives a
    ///    root less than 0.
    /// 2. `convert_from_midpoint` of the bonds 0, 1, and 2 again, then the code of the root function. The result
    ///    becomes the case 1 (−1.0).
    /// 3. The code selects the function and the order of the bonds:
    ///
    /// | Code | Function | Bonds |
    /// |---|---|---|
    /// | 21980, 44688, 87809 | `DCM2_s_cp_pp_l` ([`s_cp_pp_l`]) | (1, 2, 0), (2, 0, 1), (0, 1, 2) |
    /// | 21981, 22764 | `DCM2_s_cp_pl_l` ([`s_cp_pp_l`]) | (1, 2, 0), (2, 1, 0) |
    /// | 44689, 44716, 87837, 88593 | `DCM2_s_cp_pl_l` ([`s_cp_pp_l`]) | (0, 2, 1), (2, 0, 1), (1, 0, 2), (0, 1, 2) |
    /// | 0 | `DCM2_s_c_ppp` ([`s_c_ppp`]) | (0, 1, 2) |
    /// | 1, 28, 784 | `DCM2_s_c_ppl` ([`s_c_ppl`]) | (0, 1, 2), (1, 2, 0), (0, 2, 1) |
    /// | 29, 785, 812 | `DCM2_s_c_pll` | (1, 0, 2), (0, 1, 2), (2, 0, 1) |
    /// | 813 | `DCM2_s_c_lll` ([`s_c_lll`]) | (0, 1, 2) |
    /// | other | the case 1 | |
    ///
    /// `DCM2_s_cp_pl_l` (0x2e9300) and `DCM2_s_cp_pp_l` (0x2e92f0) each call the static `s_cp_pp_l`. Measured with
    /// `gdb`: the codes 21981 and 22764 in `x2_comsol_model1` and `x2_comsol_circles`. The other orders are from the
    /// decompiled code only.
    ///
    /// # Panics
    ///
    /// For the codes of `DCM2_s_c_pll` (task K.5), and as [`Self::variable_circle_root_from_three`], [`s_cp_pp_l`],
    /// and [`s_c_lll`].
    pub fn circle_s_index_from_three(&mut self) -> SIndex {
        if self.apply || self.variable_circle_root_from_three() < 0 {
            return SIndex::new(SIndexCase::NOT_RESOLVABLE);
        }
        for b in &mut self.bonds[..3] {
            b.convert_from_midpoint();
        }
        let code = self.three_bond_code();
        let [b0, b1, b2] = [&self.bonds[0], &self.bonds[1], &self.bonds[2]];
        match code {
            21_980 | CP_LP_L => s_cp_pp_l(b1, b2, b0),
            CP_PL_L => s_cp_pp_l(b2, b1, b0),
            44_688 | 44_716 => s_cp_pp_l(b2, b0, b1),
            44_689 => s_cp_pp_l(b0, b2, b1),
            87_809 | 88_593 => s_cp_pp_l(b0, b1, b2),
            87_837 => s_cp_pp_l(b1, b0, b2),
            0 => s_c_ppp(b0, b1, b2),
            1 => s_c_ppl(b0, b1, b2),
            28 => s_c_ppl(b1, b2, b0),
            784 => s_c_ppl(b0, b2, b1),
            813 => s_c_lll(b0, b1, b2),
            29 | 785 | 812 => not_ported_root(
                &format!("DCM2_s_c_pll (the code {code}) of circle_s_index_from_three"),
                0x2f_2860,
                "K.5",
            ),
            _ => SIndex::new(SIndexCase::NO_VALUE),
        }
    }
}

/// The s index of a circle through or tangent to `a1` and `a2`, with its centre on the line of `a3`: the static
/// `s_cp_pp_l(a1, a2, a3)` (0x2e8da0) of `DCM2_s_cp_pl_l` and `DCM2_s_cp_pp_l`. O(1).
///
/// L and A are the manager globals +88 and +96 of `a1` (`globals_seed`).
///
/// 1. The code reads the partners f1 and f2 of `a1` and `a2`.
/// 2. If the partner of `a2` is a line (`gm_type_f` 1) and `a2` is a TANGENT (+92 is 7): with u2 and u3 the
///    directions of the partners of `a2` and `a3`, the result is the case 1 (−1.0) if |u2 · u3| > A (`comisd` with
///    `ja`, thus a NaN continues). Else f2 becomes the intersection of the two lines (`DCM2_ray_2d::intersects`,
///    [`lines_intersect`] with the unit directions). Two parallel lines keep f2.
/// 3. With w = f1 − f2: the case 1 if L² > w · w. n is the normal of the unit vector of w, and u3 the direction of
///    the partner of `a3`, negated if the root 1 of `a3` (the dimension data, else the local root +56) is 2. The
///    case 1 if A > |u3 × n|.
/// 4. The signed distances s1 and s2 of `a1` and `a2` (`DCM2_dm_signed_distance` with the value +64, the order byte,
///    and the root +44, [`dm_signed_distance`]) become |s| (negated with the byte +240) for a specified alignment. The
///    case 1 if |s2 − s1| > L. Else the case 3 with the value |u3 × n|.
///
/// `D3U_vec2::operator%` is the dot product. Measured with `gdb` in `x2_comsol_model1` and `x2_comsol_circles`: each
/// call stops at the test of step 2 (|u2 · u3| is 0x3fef335b289e6871 and 1.0), with the case 1.
#[must_use]
pub fn s_cp_pp_l(a1: &BondData, a2: &BondData, a3: &BondData) -> SIndex {
    let (linear, angular) = (a1.globals.linear, a1.globals.angular);
    let f1 = a1.gm_value_f();
    let mut f2 = a2.gm_value_f();
    if a2.gm_type_f() == GeometryKind::LINE && a2.kind == ConstraintKind::TANGENT {
        let u2 = a2.gm_direction_f();
        let u3 = a3.gm_direction_f();
        if u2.dot(u3).abs() > angular {
            return SIndex::new(SIndexCase::NO_VALUE);
        }
        if let Some(x) = lines_intersect(a2.gm_value_f(), u2, a3.gm_value_f(), u3, angular) {
            f2 = x;
        }
    }
    let w = f1 - f2;
    let q = w.dot(w);
    if linear * linear > q {
        return SIndex::new(SIndexCase::NO_VALUE);
    }
    let length = d3u::maths::sqrt(q);
    let unit = Vec2::new(w.x / length, w.y / length);
    let n = Vec2::new(unit.y, -unit.x);
    let mut u3 = a3.gm_direction_f();
    let root = a3.dimension.as_ref().map_or(a3.local_root, |d| d.root(1));
    if root == 2 {
        u3 = -u3;
    }
    let value = u3.cross(n).abs();
    if angular > value {
        return SIndex::new(SIndexCase::NO_VALUE);
    }
    let signed = |b: &BondData| {
        let s = dm_signed_distance(b.fixed.as_ref(), b.value, b.order, b.root_argument, b.view());
        if !b.alignment_specified() {
            return s;
        }
        if b.alignment { -s.abs() } else { s.abs() }
    };
    let (s1, s2) = (signed(a1), signed(a2));
    if (s2 - s1).abs() > linear {
        return SIndex::new(SIndexCase::NO_VALUE);
    }
    SIndex {
        value,
        case: SIndexCase::VALUE,
    }
}

/// The signed distance of the circle of a bond to its partner: `DCM2_bond_data::current_signed_distance()`
/// (0x2beb50). With the two geometries, the code is `DCM2_dm_current_signed_distance(g, f, root, order)`
/// (0x38bdf0), with the root +44 and the order byte +40. O(1).
///
/// 1. r is the radius of g (slot 54), and c is its centre (slot 53).
/// 2. q is the position of f (slot 169). If f has no radius (no bit of 0x404), q is the projection of c onto f
///    ([`gm_projected_point`]).
/// 3. With n = |c − q| and the signs (s1, s2, s3) of the root ([`CircleRoot::signs`]): with the order byte, the
///    result is `(s3·n + s1·r)·(−s1)`. Else it is `(s2·r − s3·n)·(−s2)`.
///
/// # Panics
///
/// For a bond with no geometry that moves or no partner (the stored values +160 and +192, task K.5), and as
/// [`gm_projected_point`].
#[must_use]
pub fn current_signed_distance(b: &BondData) -> f64 {
    let (Some(g), Some(f)) = (b.moving.as_ref(), b.fixed.as_ref()) else {
        not_ported_root(
            "the stored values of DCM2_bond_data::current_signed_distance",
            0x2b_eb50,
            "K.5",
        )
    };
    let view = b.view();
    let r = g.radius(view);
    let c = g.value(view);
    let mut q = f.value(view);
    if f.type_bit() & RADIUS_BITS == 0 {
        q = gm_projected_point(c, f, view).0;
    }
    let n = (c - q).length();
    let [s1, s2, s3] = CircleRoot(b.root_argument).signs();
    if b.order {
        (f64::from(s3) * n + f64::from(s1) * r) * f64::from(s1.wrapping_neg())
    } else {
        (f64::from(s2) * r - f64::from(s3) * n) * f64::from(s2.wrapping_neg())
    }
}

/// The root of a circle through a point, tangent to a line, and with its centre on a second line:
/// `DCM2_r_cp_pl_l(a1, a2, a3)` (0x2e81c0). The bond `a1` has the point, `a2` the tangent line, and `a3` the line
/// through the centre. O(1).
///
/// L, A, and Lg are the manager globals +88 and +96 and the g2 globals +88. With c the centre (the geometry that
/// moves in `a1`), r the radius, f1, f2, and f3 the partners, and u2 and u3 the directions of the two lines:
///
/// 1. v43 = (m2 − f2) × u2, with m2 the geometry that moves in `a2`. If −Lg > v43, u2 changes its sign. The root
///    gets 16 if L > |v43|.
/// 2. v41 = (m3 − f3) × u3. If −Lg > v41, u3 and v41 change their signs.
/// 3. d1 and d2 are the signed distances of `a1` and `a2` ([`current_signed_distance`]). If −r − Lg > d2, u2 changes
///    its sign again.
/// 4. For two lines that are not parallel (A ≤ |u2 × u3|): b = (f3 − f1) × u3 + v41, e = (d2 − d1) + (f2 − f1) × u2,
///    w = b·u2 − e·u3, and k = e − b·(u2 · u3). With A ≤ |u2 · u3|, the two values t are the roots of the quadratic
///    (k² − (w · w)·(u2 · u3)²): one double root if max(Lg, L²) is more than the discriminant, else −1 for a
///    discriminant of 0 or less. Else the one value t = −(w · w)·0.5/k, or −1 if L > |k|.
/// 5. If e < 0, the two values t change places. The two centres are f1 + (b·u2 − (t + e)·u3)/(u2 × u3).
/// 6. For two parallel lines (A > |u2 × u3|): the two centres of `parallel_centres`, or −1. The part 4 of step 7
///    is then 4 only if the two centres are nearer than L.
/// 7. The root is 4 + 1, plus 1 if the second centre is not farther from c than the first, plus 8 if
///    (f1 − c) · u3 > −L, plus the 16 of step 1 (`cp_pl_l_root`).
///
/// Measured with `gdb`: the root is 14 in `x2_comsol_model1` (step 762). In `x2_comsol_circles` (step 896), the two
/// lines are parallel and the root is 2.
///
/// # Panics
///
/// As [`current_signed_distance`], and as `valid_radius` for a radius of about 0 in `parallel_centres`.
#[must_use]
pub fn r_cp_pl_l(a1: &BondData, a2: &BondData, a3: &BondData) -> i32 {
    let globals = a1.globals;
    let (l, a, lg) = (globals.linear, globals.angular, globals.accuracy);
    // The original reads the centre here and again at `LABEL_12`, and it uses only the second read.
    let _ = a1.gm_value();
    let m2 = a2.gm_value();
    let m3 = a3.gm_value();
    let r = a1.radius();
    let f1 = a1.gm_value_f();
    let f2 = a2.gm_value_f();
    let f3 = a3.gm_value_f();
    let w2 = f2 - f1;
    let w3 = f3 - f1;
    let mut u2 = a2.gm_direction_f();
    let v43 = (m2 - f2).cross(u2);
    if -lg > v43 {
        u2 = -u2;
    }
    let near = if l > v43.abs() { 16 } else { 0 };
    let mut u3 = a3.gm_direction_f();
    let mut v41 = (m3 - f3).cross(u3);
    if -lg > v41 {
        u3 = -u3;
        v41 = -v41;
    }
    let d1 = current_signed_distance(a1);
    let d2 = current_signed_distance(a2);
    if (-r) - lg > d2 {
        u2 = -u2;
    }
    let tolerance = maxsd(lg, l * l);
    let cosine = u2.dot(u3);
    let sine = u2.cross(u3);
    if !jbe(a, sine.abs()) {
        let Some((p1, p2)) = parallel_centres(a1, [f1, f2, f3], [u2, u3], [v41, d1, d2]) else {
            return -1;
        };
        let close = if l > (p1 - p2).length() { 4 } else { 0 };
        return cp_pl_l_root(a1, f1, u3, [p1, p2], near + close);
    }
    let b = w3.cross(u3) + v41;
    let e = (d2 - d1) + w2.cross(u2);
    let w = u2 * b - u3 * e;
    let k = e - b * cosine;
    let ww = w.dot(w);
    let (mut t1, mut t2);
    if jbe(a, cosine.abs()) {
        let square = cosine * cosine;
        let discriminant = k * k - ww * square;
        if tolerance > discriminant.abs() {
            t1 = -k / square;
            t2 = t1;
        } else {
            if jbe(discriminant, 0.0) {
                return -1;
            }
            let root = d3u::maths::sqrt(discriminant);
            t1 = (root - k) / square;
            t2 = (-k - root) / square;
        }
    } else {
        if l > k.abs() {
            return -1;
        }
        t1 = -ww * HALF / k;
        t2 = t1;
    }
    if !jbe(0.0, e) {
        (t1, t2) = (t2, t1);
    }
    // `D3U_vec2::operator/(double)` (0xb5f130) divides each coordinate (`divpd`).
    let centre = |t: f64| -> Vec2 {
        let v = u2 * b - u3 * (t + e);
        f1 + Vec2::new(v.x / sine, v.y / sine)
    };
    let (p1, p2) = (centre(t1), centre(t2));
    cp_pl_l_root(a1, f1, u3, [p1, p2], near + 4)
}

/// The two centres of `DCM2_r_cp_pl_l` for two parallel lines (A > |u2 × u3|, 0x2e846b thru 0x2e87cf). The result is
/// `None` for the root −1. O(1).
///
/// The arguments are the partners f, the directions u2 and u3, and the values v41 = (m3 − f3) × u3 (with its sign of
/// step 2 of [`r_cp_pl_l`]), d1, and d2.
///
/// 1. s is 1 if u2 · u3 > 0, else −1. The radius is ρ = v41·s + (f3 − f2) × u2 − d2. If `valid_radius` refuses ρ:
///    `None`.
/// 2. With n = (u2.y, −u2.x): k = (f2 × u2) + (d2 + ρ), and q = k·n − f1. With a = −u2 · f1, the discriminant is
///    x = a² − (q · q − (ρ + d1)²).
/// 3. If max(Lg²/E, 2·|q × u2|·L) is more than |x|: the one value t = −a. Else `None` for x ≤ 0, and the two values
///    √x − a and −a − √x.
/// 4. The two centres are k·n + t·u2.
///
/// # Panics
///
/// As `valid_radius` for a radius of about 0.
fn parallel_centres(a1: &BondData, f: [Vec2; 3], u: [Vec2; 2], values: [f64; 3]) -> Option<(Vec2, Vec2)> {
    let globals = a1.globals;
    let (l, e, lg) = (globals.linear, globals.epsilon, globals.accuracy);
    let ([f1, f2, f3], [u2, u3], [v41, d1, d2]) = (f, u, values);
    let sign = if u2.dot(u3) > 0.0 { 1 } else { -1 };
    let radius = v41 * f64::from(sign) + (f3 - f2).cross(u2) - d2;
    if !super::circle_centre::valid_radius(radius, l) {
        return None;
    }
    let k = f2.cross(u2) + (d2 + radius);
    let a = (-u2).dot(f1);
    let normal = Vec2::new(u2.y, -u2.x);
    let q = normal * k - f1;
    let x = a * a - (q.dot(q) - (radius + d1) * (radius + d1));
    let along = q.cross(u2).abs();
    let tolerance = maxsd(lg * lg / e, (along + along) * l);
    let (t1, t2) = if tolerance > x.abs() {
        (-a, -a)
    } else {
        if jbe(x, 0.0) {
            return None;
        }
        let root = d3u::maths::sqrt(x);
        (root - a, -a - root)
    };
    let centre = |t: f64| normal * k + u2 * t;
    Some((centre(t1), centre(t2)))
}

/// The end of `DCM2_r_cp_pl_l` (`LABEL_12`, 0x2e87d3) for the two centres `p` and the part `base` of the root. O(1).
///
/// The root is `base + [|p2 − c| ≤ |p1 − c|] + 1 + 8·[(f1 − c) · u3 > −L]`, with c the centre of the circle of `a1`.
/// The compare of the lengths is `comisd` with `setbe`, thus a NaN gives 1.
fn cp_pl_l_root(a1: &BondData, f1: Vec2, u3: Vec2, p: [Vec2; 2], base: i32) -> i32 {
    let l = a1.globals.linear;
    let c = a1.gm_value();
    let first = (p[0] - c).length();
    let second = (p[1] - c).length();
    let side = (f1 - c).dot(u3);
    base + i32::from(jbe(second, first)) + 1 + 8 * i32::from(side > -l)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::construct::bond::BondGlobals;
    use crate::construct::bond::tests::{circle, data, globals, line, point};
    use crate::construct::dispatch::SolverGeometry;
    use crate::model::kinds::ConstraintKind;

    /// A value from its bits.
    fn bits(x: u64, y: u64) -> (f64, f64) {
        (f64::from_bits(x), f64::from_bits(y))
    }

    /// The three bonds of `x2_comsol_model1` (step 762, measured with `gdb` at 0x2e81c0 and 0x2e82e9): the centre
    /// point on the line 18 (bond 0, the root 0), the circle with the TANGENT line 7 (bond 1, the root 77 and the
    /// order 0), and the circle through the point 12 (bond 2, the root 1 and the order 1). The circle has the radius
    /// 0.6.
    fn model1() -> [BondData<'static>; 3] {
        let (cx, cy) = bits(0x3ffc_f222_ef72_ddfa, 0x3ff0_ddf5_2fda_7577);
        let (px, py) = bits(0x3ffe_9ce4_ec1a_203e, 0x3ffa_5238_a6cd_fde4);
        let (ux, uy) = bits(0x3fd8_d5ed_070e_f27b, 0x3fed_7e09_7861_bff4);
        let (vx, vy) = bits(0x3fc6_3a1a_7e0b_738c, 0x3fef_838b_8c81_1c18);
        let r = f64::from_bits(0x3fe3_3333_3333_3333);
        let make = |moving, fixed, kind, order, root, to_centre| {
            let mut b = BondData::with_root(
                Some(moving),
                Some(fixed),
                Some(data(kind, 0.0)),
                order,
                root,
                0.0,
                globals(),
            );
            b.to_centre = to_centre;
            b
        };
        let coincident = ConstraintKind::COINCIDENT;
        [
            make(point(cx, cy), line((cx, cy), (vx, vy)), coincident, false, 0, true),
            make(
                circle(cx, cy, r),
                line((2.0, 0.0), (ux, uy)),
                ConstraintKind::TANGENT,
                false,
                77,
                false,
            ),
            make(circle(cx, cy, r), point(px, py), coincident, true, 1, false),
        ]
    }

    #[test]
    fn the_signed_distances_of_model1_have_the_bits_of_the_original() {
        let [_, b1, b2] = model1();
        // Measured at 0x2e83b7 and 0x2e83c5.
        assert_eq!(current_signed_distance(&b2).to_bits(), 0xbca0_0000_0000_0000);
        assert_eq!(current_signed_distance(&b1).to_bits(), 0xbff2_f5ce_8c2f_85ba);
        // The root 0 gives the signs (0, 0, 1). The factor is the integer −0, thus +0.0 (`neg` and `cvtsi2sd`).
        let mut b = b2;
        b.root_argument = 0;
        assert_eq!(current_signed_distance(&b).to_bits(), 0.0_f64.to_bits());
    }

    #[test]
    fn the_root_of_model1_is_14() {
        let [b0, b1, b2] = model1();
        assert_eq!(r_cp_pl_l(&b2, &b1, &b0), 14);
        let mut solver = GeometrySolver::new(vec![b0, b1, b2]);
        solver.set_geometry(SolverGeometry::Other(Box::new(circle(0.0, 0.0, 1.0))));
        assert_eq!(solver.variable_circle_root_from_three(), 14);
    }

    #[test]
    fn the_bonds_of_the_s_index_give_the_code_21981_and_the_root_14() {
        // `calculate_s_index` gives the centre, the point, and the tangent line, in this order (measured with `gdb`
        // at 0x58d886 and 0x58d7e8 in step 762).
        let [b0, b1, b2] = model1();
        let mut solver = GeometrySolver::new(vec![b0, b2, b1]);
        let alias = |b: &BondData| b.gm_alias_f().0;
        let code = alias(&solver.bonds[2]) + 784 * alias(&solver.bonds[1]) + 28 * alias(&solver.bonds[0]) + 21_952;
        assert_eq!(code, CP_LP_L);
        assert_eq!(solver.variable_circle_root_from_three(), 14);
    }

    /// The text of the panic of `f`.
    fn panic_text(f: impl FnOnce()) -> String {
        let stop = std::panic::catch_unwind(std::panic::AssertUnwindSafe(f));
        *stop.expect_err("a panic").downcast::<String>().expect("a text")
    }

    #[test]
    fn s_cp_pp_l_of_model1_stops_at_the_dot_product_of_the_two_lines() {
        // Measured with `gdb` at 0x2e9063 in step 762: u2 and u3 (rsp+0x50 and rsp+0x60) and u2 · u3. The port gives
        // the same bits of u2 and u3 in the scenario. The line of the bond data of `model1` normalises the direction
        // again, thus its u2 · u3 can have a different last bit.
        let (ux, uy) = bits(0x3fd8_d5ed_070e_f27b, 0x3fed_7e09_7861_bff4);
        let (vx, vy) = bits(0x3fc6_3a1a_7e0b_738c, 0x3fef_838b_8c81_1c18);
        let dot = Vec2::new(ux, uy).dot(Vec2::new(vx, vy));
        assert_eq!(dot.to_bits(), 0x3fef_335b_289e_6871);
        let [b0, b1, b2] = model1();
        let index = s_cp_pp_l(&b2, &b1, &b0);
        assert_eq!(index, SIndex::new(SIndexCase::NO_VALUE));
        assert_eq!(index.value.to_bits(), (-1.0_f64).to_bits());
    }

    #[test]
    fn s_cp_pp_l_of_two_points_gives_the_sine_of_the_line_of_the_centre() {
        // The points (1, 1) and (−1, 1) on the circle with the centre (0, 0) on the line y = x: w = (2, 0), n = (0, −1),
        // and |u3 × n| = √½. The two signed distances are 0.
        let half = std::f64::consts::FRAC_1_SQRT_2;
        let make = |fixed, root| {
            let mut b = BondData::with_root(
                Some(circle(0.0, 0.0, std::f64::consts::SQRT_2)),
                Some(fixed),
                Some(data(ConstraintKind::COINCIDENT, 0.0)),
                false,
                root,
                0.0,
                globals(),
            );
            b.to_centre = false;
            b
        };
        let (a1, a2) = (make(point(1.0, 1.0), 1), make(point(-1.0, 1.0), 1));
        let a3 = make(line((0.0, 0.0), (half, half)), 0);
        let index = s_cp_pp_l(&a1, &a2, &a3);
        assert_eq!(index.case, SIndexCase::VALUE);
        assert!((index.value - half).abs() < 1.0e-15, "{index:?}");
        // Two partners at one position, or a line of the centre along the normal of w, give the case 1.
        assert_eq!(s_cp_pp_l(&a1, &a1, &a3), SIndex::new(SIndexCase::NO_VALUE));
        let across = make(line((0.0, 0.0), (0.0, 1.0)), 0);
        assert_eq!(s_cp_pp_l(&a1, &a2, &across), SIndex::new(SIndexCase::NO_VALUE));
        let along = make(line((0.0, 0.0), (1.0, 0.0)), 0);
        // Two perpendicular lines: the TANGENT line x = 2 and the line y = 0 of the centre meet at (2, 0), thus w =
        // (−2, 2) and |u3 × n| = √½.
        let mut tangent = make(line((2.0, 3.0), (0.0, 1.0)), 1);
        tangent.kind = ConstraintKind::TANGENT;
        let index = s_cp_pp_l(&make(point(0.0, 2.0), 1), &tangent, &along);
        assert_eq!(index.case, SIndexCase::VALUE);
        assert!((index.value - half).abs() < 1.0e-15, "{index:?}");
    }

    #[test]
    fn the_s_index_of_the_three_bonds_of_model1_is_the_case_1() {
        let [b0, b1, b2] = model1();
        let mut solver = GeometrySolver::from_three(b0, b2, b1);
        assert!(!solver.apply && solver.translate_only && solver.internal_freedoms == 0);
        solver.set_geometry(SolverGeometry::Other(Box::new(circle(0.0, 0.0, 1.0))));
        assert_eq!(solver.s_index(true), SIndex::new(SIndexCase::NO_VALUE));
        // With +1656 set, the code does not call the root: the case 0.
        let mut solver = GeometrySolver::from_three(b0, b2, b1);
        solver.geometry = SolverGeometry::Other(Box::new(circle(0.0, 0.0, 1.0)));
        solver.apply = true;
        assert_eq!(
            solver.circle_s_index_from_three(),
            SIndex::new(SIndexCase::NOT_RESOLVABLE)
        );
        // A geometry that is not a circle gives the case 1, and a null geometry too.
        let mut solver = GeometrySolver::from_three(b0, b2, b1);
        assert_eq!(solver.s_index_from_three(), SIndex::new(SIndexCase::NO_VALUE));
        solver.set_geometry(SolverGeometry::Moving);
        assert_eq!(solver.s_index_from_three(), SIndex::new(SIndexCase::NO_VALUE));
        // Three angles clear +1657, and two angles do not.
        let angle = |b: BondData<'static>| BondData {
            kind: ConstraintKind::ANGLE,
            ..b
        };
        assert!(!GeometrySolver::from_three(angle(b0), angle(b1), angle(b2)).translate_only);
        assert!(GeometrySolver::from_three(angle(b0), angle(b1), b2).translate_only);
    }

    #[test]
    fn the_code_of_the_three_bonds_weights_the_aliases_of_the_bonds() {
        // The aliases (1, 0, 1) with no bond to the centre give 28·1 + 784·0 + 1, the code 29 of `DCM2_r_c_pll`.
        let [b0, b1, b2] = model1();
        let mut solver = GeometrySolver::new(vec![b0, b2, b1]);
        solver.bonds[0].to_centre = false;
        assert_eq!(solver.three_bond_code(), 29);
        let text = panic_text(|| {
            let _ = solver.variable_circle_root_from_three();
        });
        assert!(text.contains("DCM2_r_c_pll"), "{text}");
        // A code that the switch does not have gives −1: the three bonds to the centre.
        let mut solver = GeometrySolver::new(vec![b0, b2, b1]);
        solver.bonds[1].to_centre = true;
        solver.bonds[2].to_centre = true;
        assert_eq!(solver.three_bond_code(), CP_LP_L + 43_904 + 87_808);
        assert_eq!(solver.variable_circle_root_from_three(), -1);
    }

    #[test]
    fn two_parallel_lines_give_the_centres_on_the_line_of_the_centre() {
        // The tangent line y = 0, the line y = 1 of the centre, the radius 1, and the point (0.6, 1.8): the centres
        // (1.2, 1) and (0, 1).
        let [_, _, b2] = model1();
        let (f, u) = (
            [Vec2::new(0.6, 1.8), Vec2::ZERO, Vec2::new(0.0, 1.0)],
            [Vec2::new(1.0, 0.0); 2],
        );
        let (p1, p2) = parallel_centres(&b2, f, u, [0.0, 0.0, -2.0]).expect("two centres");
        assert!((p1 - Vec2::new(1.2, 1.0)).length() < 1.0e-12, "{p1:?}");
        assert!((p2 - Vec2::new(0.0, 1.0)).length() < 1.0e-12, "{p2:?}");
        // The point (0, 2) gives one double root, thus the two centres are the same.
        let f = [Vec2::new(0.0, 2.0), Vec2::ZERO, Vec2::new(0.0, 1.0)];
        let (p1, p2) = parallel_centres(&b2, f, u, [0.0, 0.0, -2.0]).expect("one centre");
        assert_eq!((p1, p2), (Vec2::new(0.0, 1.0), Vec2::new(0.0, 1.0)));
        // The point (0, 3) is too far: no centre. A negative radius: no centre.
        let f = [Vec2::new(0.0, 3.0), Vec2::ZERO, Vec2::new(0.0, 1.0)];
        assert_eq!(parallel_centres(&b2, f, u, [0.0, 0.0, -2.0]), None);
        assert_eq!(parallel_centres(&b2, f, u, [0.0, 0.0, 1.0]), None);
    }

    /// The three bonds of the first s index of `x2_comsol_circles` (step 896, measured with `gdb` at 0x2e81c0,
    /// 0x2e82e9, and 0x2e836c), in the order of `DCM2_r_cp_pl_l` for the code 21981: the circle through the point
    /// (−0.5, 1.1) (the root 79), the circle with the TANGENT line y = 0 (the root 79), and the centre on the line
    /// y = 1.1 (to the centre). The circle has the centre (0.3, 1.1) and the radius 0.8. Lg is 0x3d2911f989c4ee58.
    fn circles() -> [BondData<'static>; 3] {
        let globals = BondGlobals {
            accuracy: f64::from_bits(0x3d29_11f9_89c4_ee58),
            ..globals()
        };
        let (cx, cy) = bits(0x3fd3_3333_3333_3333, 0x3ff1_9999_9999_999a);
        let r = f64::from_bits(0x3fe9_9999_9999_999a);
        let make = |moving, fixed, kind, root, to_centre| {
            let mut b = BondData::with_root(
                Some(moving),
                Some(fixed),
                Some(data(kind, 0.0)),
                false,
                root,
                0.0,
                globals,
            );
            b.to_centre = to_centre;
            b
        };
        let coincident = ConstraintKind::COINCIDENT;
        [
            make(circle(cx, cy, r), point(-0.5, cy), coincident, 79, false),
            make(
                circle(cx, cy, r),
                line((-0.5, 0.0), (1.0, 0.0)),
                ConstraintKind::TANGENT,
                79,
                false,
            ),
            make(point(cx, cy), line((cx, cy), (1.0, 0.0)), coincident, 0, true),
        ]
    }

    #[test]
    fn two_parallel_lines_give_the_root_of_the_original() {
        let [a1, a2, a3] = circles();
        // Measured at 0x2e83b7 and 0x2e83c5.
        assert_eq!(current_signed_distance(&a1).to_bits(), 0x8000_0000_0000_0000);
        assert_eq!(current_signed_distance(&a2).to_bits(), 0x3fd3_3333_3333_3334);
        // Measured at 0x58d7e8: the root 2.
        assert_eq!(r_cp_pl_l(&a1, &a2, &a3), 2);
        // In the order of the s index (the centre, the point, and the tangent line), the code is 21981.
        let mut solver = GeometrySolver::new(vec![a3, a1, a2]);
        assert_eq!(solver.three_bond_code(), CP_LP_L);
        assert_eq!(solver.variable_circle_root_from_three(), 2);
    }

    #[test]
    fn two_perpendicular_lines_through_the_point_give_minus_one() {
        // u2 · u3 = 0 and the TANGENT line through the point: e = 0, thus k = 0 and L > |k|.
        let [mut b0, mut b1, mut b2] = model1();
        b0.fixed = Some(line((0.0, 0.0), (0.0, 1.0)));
        b1.fixed = Some(line((1.0, 1.0), (1.0, 0.0)));
        b2.fixed = Some(point(1.0, 1.0));
        b1.root_argument = 0;
        b2.root_argument = 0;
        assert_eq!(r_cp_pl_l(&b2, &b1, &b0), -1);
    }
}
