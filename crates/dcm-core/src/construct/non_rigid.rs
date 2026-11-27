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

use super::bond::BondData;
use super::circle_three::current_signed_distance;
use super::dispatch::GeometrySolver;
use super::points_lines::two_bonds::r_2d;
use super::s_index::singular_index;
use crate::branch::jbe;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;
use crate::resolve::s_index::{SIndex, SIndexCase};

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
///    the direction, and t = r + s·d2: the sign g is −1 if 0 > k and t > 0. If L > |t|, g is 1 if h > 0, else −1
///    (`cmpnltsd` with `blendvpd`).
/// 4. If L > d1 is false (`ja` not taken): v = (s·d2 − g·h) / d1. If L − 1 > v (`jbe` not taken), the result is 1.0.
///    Else it is `cos(atan(v) + π/4)`.
///
/// Measured in `x2_comsol_circles` (five calls, all from the row 4 of [`singular_index_ud`]): k < 0 and t > 0 in
/// each call, thus g = −1. The calls 1 and 2 take the `atan` path, and the calls 3 thru 5 give 1.0.
///
/// # Panics
///
/// For each branch that no scenario reaches (task G.7): the other three cases of k and t, the case L > |t|, and the
/// case L > d1 (a point on the circle, with the scalar product of u and the direction). As
/// [`current_signed_distance`].
fn s_c_pl(a1: &BondData, a2: &BondData) -> f64 {
    let linear = a1.globals.linear;
    let d1 = current_signed_distance(a1).abs();
    let signed2 = current_signed_distance(a2);
    let d2 = signed2.abs();
    let side: i32 = if signed2 > linear { 1 } else { -1 };
    let base = a2.gm_value_f();
    let direction = a2.gm_direction_f();
    let point = a1.gm_value_f();
    let h = (point - base).cross(direction);
    let mut u = a2.gm_value() - point;
    if u.length() > linear {
        let length = u.length();
        u = Vec2::new(u.x / length, u.y / length);
    }
    let r = a2.radius();
    let k = (a2.gm_value() - base).cross(direction);
    let sd2 = f64::from(side) * d2;
    let t = r + sd2;
    // `comisd 0, k` and `comisd t, 0`, each with `ja`.
    if jbe(0.0, k) {
        not_ported(
            "DCM2_s_c_pl with the centre not on the negative side of the line",
            0x2e_2a9f,
            "G.7",
        );
    }
    if jbe(t, 0.0) {
        not_ported("DCM2_s_c_pl with r + s·d2 not more than 0", 0x2e_2b8c, "G.7");
    }
    let g = -1.0;
    if linear > t.abs() {
        not_ported("DCM2_s_c_pl with r + s·d2 of about 0 (the sign of h)", 0x2e_2adb, "G.7");
    }
    if linear > d1 {
        // The scalar product of u and the direction (0x2e2bdd) comes in this path.
        let _ = u;
        not_ported("DCM2_s_c_pl with the point on the circle", 0x2e_2ba0, "G.7");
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
/// with the row 28): `r_2d` gives 1, t = −0 + 0.6, and k = −0.6. Thus the root is 1.
///
/// # Panics
///
/// For the branches that no scenario reaches (task G.7): k not less than 0, and t not more than 0. As [`r_2d`] and
/// [`current_signed_distance`].
fn r_c_pl(a1: &mut BondData, a2: &mut BondData) -> i32 {
    let linear = a1.globals.linear;
    let q = r_2d(a1, a2, false, None).wrapping_sub(1) & 1;
    let signed2 = current_signed_distance(a2);
    let r = a2.radius();
    let k = (a2.gm_value() - a2.gm_value_f()).cross(a2.gm_direction_f());
    let t = signed2 + r;
    // `comisd 0, k` with `ja`, then `comisd t, 0` with `ja`.
    if jbe(0.0, k) {
        not_ported(
            "DCM2_r_c_pl with the centre not on the negative side of the line",
            0x2e_28d7,
            "G.7",
        );
    }
    if jbe(t, 0.0) {
        not_ported("DCM2_r_c_pl with r + d2 not more than 0", 0x2e_2916, "G.7");
    }
    let root = q + 1;
    root + 4 * i32::from(linear > t.abs())
}

/// Move a variable circle through a point (the bond `a1`) and tangent to a line (the bond `a2`):
/// `DCM2_t_c_pl(a1, a2, root, negative, T)` (0x2e1fd0).
///
/// Measured with `gdb` in `x2_comsol_circles`: six calls from the row 4 of
/// [`GeometrySolver::variable_circle_compute_from_two`] (0x58fe88), each with the status 2.
///
/// # Panics
///
/// Always: the construction comes with task G.7.
fn t_c_pl(_a1: &mut BondData, _a2: &mut BondData, _root: i32, _negative: bool, _t: &mut Transform2d) -> TStatus {
    not_ported("DCM2_t_c_pl", 0x2e_1fd0, "G.7")
}

/// The s index of two bonds of a variable circle: `DCM2_singular_index_ud(a1, a2)` (0x96dfc0). O(1).
///
/// The row is `4·p1 + p2`, with p1 and p2 the aliases of the partners (`gm_alias_f`). The original reads p1 first.
///
/// | Row | (p1, p2) | Result |
/// |---|---|---|
/// | 0 | (point, point) | `DCM2_s_c_pp(a1, a2)` |
/// | 1 | (point, line) | `DCM2_s_c_pl(a1, a2)` (0x96e04b) |
/// | 4 | (line, point) | `DCM2_s_c_pl(a2, a1)` (0x96e08e), which the port has |
/// | 5 | (line, line) | `DCM2_s_c_ll`, which gives 1.0 |
/// | 3, 7, 12, 13, 15 | a parametric partner (the bits of 0xB088) | [`singular_index`] |
/// | other, and a row more than 15 | | the case 3 with 0.0 |
///
/// The value v of the rows 0, 1, 4, and 5 gives the case 0 if 0 > v (`comisd` with `ja`), else 3 + (v > 1.5)
/// (`setnbe`). This is [`SIndex::define_from_single_double`], also for a NaN.
///
/// # Panics
///
/// For the row 0: `DCM2_s_c_pp` (0x2e3810) is not ported (task G.7). For the row 1, which no scenario reaches
/// (task G.7). As `DCM2_s_c_pl` (0x2e2920) for the row 4: the branches that no scenario reaches. As
/// [`singular_index`] for a parametric partner (task B.3).
#[must_use]
pub fn singular_index_ud(a1: &BondData, a2: &BondData) -> SIndex {
    let p1 = a1.gm_alias_f().0;
    let p2 = a2.gm_alias_f().0;
    // `lea ecx, [rax+rbx*4]`, then the signed compares with 15 and 2.
    let row = p2.wrapping_add(p1.wrapping_mul(4));
    let value = match row {
        0 => not_ported("DCM2_s_c_pp of DCM2_singular_index_ud", 0x2e_3810, "G.7"),
        1 => not_ported(
            "DCM2_s_c_pl(a1, a2) of DCM2_singular_index_ud (the row 1)",
            0x96_e04b,
            "G.7",
        ),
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

    /// The root of two bonds of a variable circle: `DCM2_geometry_solver::variable_circle_root_from_two_non_rigid()`
    /// (0x58cc10). [`GeometrySolver::root`] calls it for two bonds, the byte +1656 clear, and a circle geometry. O(1)
    /// plus the root function.
    ///
    /// 1. The two bonds go through `convert_from_midpoint`.
    /// 2. If the counts of constraints (+124) of the two bonds add to 3, the original tests the types of the bonds
    ///    (0x58cc3d). Else the row is `28·alias(b0) + alias(b1)` of the partners (`gm_alias_f`), plus 1568 if b0 holds
    ///    the centre (+129), plus 3136 if b1 holds the centre.
    /// 3. The row 28 (a line partner, then a point partner) gives `DCM2_r_c_pl(b1, b0)` (0x2e2810). The root is
    ///    q + 1 or q + 3, plus 4 if L > |t|: q is the low bit of `DCM2_r_2d` − 1, and t is the signed distance of the
    ///    line bond plus the radius.
    ///
    /// Measured in `x2_comsol_circles` (three calls from `DCM2_variable_circle_set_g_g_root`): one row in each bond,
    /// no bond to the centre, and the row 28.
    ///
    /// # Panics
    ///
    /// For the three rows and for each row other than 28 (task G.7). In `DCM2_r_c_pl`: for a centre that is not on
    /// the negative side of the line, and for t not more than 0 (task G.7).
    pub fn variable_circle_root_from_two_non_rigid(&mut self) -> i32 {
        self.bonds[0].convert_from_midpoint();
        self.bonds[1].convert_from_midpoint();
        let (b0, b1) = (&self.bonds[0], &self.bonds[1]);
        if b0.n_constraints.wrapping_add(b1.n_constraints) == ALL_FREEDOMS {
            not_ported(
                "the three rows of variable_circle_root_from_two_non_rigid",
                0x58_cc3d,
                "G.7",
            );
        }
        let mut row = b0.gm_alias_f().0.wrapping_mul(28).wrapping_add(b1.gm_alias_f().0);
        if b0.to_centre {
            row = row.wrapping_add(1568);
        }
        if b1.to_centre {
            row = row.wrapping_add(3136);
        }
        match row {
            28 => {
                let (first, second) = self.bonds.split_at_mut(1);
                r_c_pl(&mut second[0], &mut first[0])
            }
            _ => not_ported(
                &format!("the row {row} of variable_circle_root_from_two_non_rigid"),
                0x58_cc10,
                "G.7",
            ),
        }
    }

    /// Construct a variable circle with two bonds into the transform T:
    /// `DCM2_geometry_solver::variable_circle_compute_from_two(T)` (0x58fab0). [`GeometrySolver::compute`] calls it
    /// for two bonds and a circle geometry. O(1) plus the construction.
    ///
    /// 1. The two bonds go through `convert_from_midpoint`. Then v0 and v1 are their values +72.
    /// 2. The row is `4·alias(b0) + alias(b1)` of the partners, plus 16 if b0 holds the centre (+129), plus 32 if b1
    ///    holds the centre.
    /// 3. The row 4 (a line partner, then a point partner) gives `DCM2_t_c_pl(b1, b0, root, 0 > v1, T)`, with the
    ///    root of the solver (+1644). `comisd 0, v1` with `setnbe` gives `false` for a NaN.
    /// 4. A status that is not 0, with one bond to the centre, goes to `DCM2_t_c_cp_1d`. The row 4 has no bond to the
    ///    centre, thus its result is the status of `DCM2_t_c_pl`.
    ///
    /// Measured in `x2_comsol_circles` (six calls from `DCM2_variable_circle_set_g_g_compute`): the row 4.
    ///
    /// # Panics
    ///
    /// For each row other than 4 (task G.7), and in `DCM2_t_c_pl` (0x2e1fd0, task G.7).
    pub fn variable_circle_compute_from_two(&mut self, t: &mut Transform2d) -> TStatus {
        self.bonds[0].convert_from_midpoint();
        self.bonds[1].convert_from_midpoint();
        let (b0, b1) = (&self.bonds[0], &self.bonds[1]);
        let v1 = b1.effective_value;
        let mut row = b0.gm_alias_f().0.wrapping_mul(4).wrapping_add(b1.gm_alias_f().0);
        if b0.to_centre {
            row = row.wrapping_add(16);
        }
        if b1.to_centre {
            row = row.wrapping_add(32);
        }
        match row {
            4 => {
                let root = self.root;
                let (first, second) = self.bonds.split_at_mut(1);
                t_c_pl(&mut second[0], &mut first[0], root, 0.0 > v1, t)
            }
            _ => not_ported(
                &format!("the row {row} of variable_circle_compute_from_two"),
                0x58_fab0,
                "G.7",
            ),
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
        // A circle partner has the alias 0, as a point.
        let q = bond(circle(5.0, 2.0, 1.0), ConstraintKind::TANGENT, 1, false);
        let text = |r: std::thread::Result<SIndex>| *r.expect_err("a panic").downcast::<String>().expect("a text");
        let pp = text(std::panic::catch_unwind(|| {
            singular_index_ud(&q, &bond(p, ConstraintKind::COINCIDENT, 1, false))
        }));
        assert!(pp.contains("DCM2_s_c_pp of DCM2_singular_index_ud (0x2e3810)"), "{pp}");
        let pl = text(std::panic::catch_unwind(|| singular_index_ud(&q, &a)));
        assert!(
            pl.contains("DCM2_s_c_pl(a1, a2) of DCM2_singular_index_ud (the row 1) (0x96e04b)"),
            "{pl}"
        );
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
        // The line below the circle with the other direction: k > 0.
        let mut below = on_circle(2.4, 0.6, 0.6, line((-0.5, 0.0), (-1.0, 0.0)), ConstraintKind::TANGENT);
        let text = |r: std::thread::Result<i32>| *r.expect_err("a panic").downcast::<String>().expect("a text");
        let side = text(std::panic::catch_unwind(move || r_c_pl(&mut on_point, &mut below)));
        assert!(
            side.contains("DCM2_r_c_pl with the centre not on the negative side of the line (0x2e28d7)"),
            "{side}"
        );
    }

    #[test]
    fn the_row_4_of_the_variable_circle_compute_goes_to_t_c_pl() {
        let text = |r: std::thread::Result<TStatus>| *r.expect_err("a panic").downcast::<String>().expect("a text");
        // The line bond first, thus the row 4.
        let on_line = on_circle(2.4, 0.6, 0.6, line((-0.5, 0.0), (1.0, 0.0)), ConstraintKind::TANGENT);
        let on_point = on_circle(2.4, 0.6, 0.6, point(0.3, 0.8), ConstraintKind::COINCIDENT);
        let mut s = solver(on_line, on_point);
        let mut t = Transform2d::IDENTITY;
        let row4 = text(std::panic::catch_unwind(move || {
            s.variable_circle_compute_from_two(&mut t)
        }));
        assert!(row4.contains("DCM2_t_c_pl (0x2e1fd0)"), "{row4}");
        // The point bond first: the row 1.
        let mut s = solver(on_point, on_line);
        let mut t = Transform2d::IDENTITY;
        let row1 = text(std::panic::catch_unwind(move || {
            s.variable_circle_compute_from_two(&mut t)
        }));
        assert!(
            row1.contains("the row 1 of variable_circle_compute_from_two (0x58fab0)"),
            "{row1}"
        );
    }

    #[test]
    fn the_branches_of_s_c_pl_that_no_scenario_reaches_panic() {
        let text = |r: std::thread::Result<f64>| *r.expect_err("a panic").downcast::<String>().expect("a text");
        let below = line((-0.5, 0.0), (-1.0, 0.0));
        let on_line = on_circle(2.4, 0.6, 0.6, below, ConstraintKind::TANGENT);
        let on_point = on_circle(2.4, 0.6, 0.6, point(0.3, 0.8), ConstraintKind::COINCIDENT);
        let side = text(std::panic::catch_unwind(|| s_c_pl(&on_point, &on_line)));
        assert!(
            side.contains("not on the negative side of the line (0x2e2a9f)"),
            "{side}"
        );
        // The point (2.4, 0) is on the circle and on the line.
        let on_line = on_circle(2.4, 0.6, 0.6, line((-0.5, 0.0), (1.0, 0.0)), ConstraintKind::TANGENT);
        let on_point = on_circle(2.4, 0.6, 0.6, point(2.4, 0.0), ConstraintKind::COINCIDENT);
        let on_circle = text(std::panic::catch_unwind(|| s_c_pl(&on_point, &on_line)));
        assert!(
            on_circle.contains("DCM2_s_c_pl with the point on the circle (0x2e2ba0)"),
            "{on_circle}"
        );
    }
}
