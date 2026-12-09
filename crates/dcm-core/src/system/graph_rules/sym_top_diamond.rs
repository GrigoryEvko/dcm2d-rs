//! The geometry tests of a symmetry diamond: the two overloads of `DCM2_sym_top_diamond` (0xae9cc0 and 0xaea1a0) and
//! their seven static helpers `std_*` (0xae7f90 thru 0xae9180).
//!
//! A symmetry diamond has the ends A and O of a symmetry star with the axis X, the bonds of A and O to P and Q, and
//! the bonds of P and Q to R and S (or the axis). The functions take the bond data of these bonds and the geometry of
//! X, and tell if the present positions agree with a SYMMETRIC of P and Q about X. Each helper compares a pair of
//! bonds with its reflection in X. The tolerances are the resolutions of the manager globals: L (+88), A (+96), and E
//! (+104).
//!
//! The functions are pure: they read the geometries in the view of the bonds.

use d3u::geom::Vec2;

use crate::construct::bond::BondData;
use crate::construct::circle_three::solve_quadratic;
use crate::construct::geometry::BondGeometry;
use crate::construct::identical::identical;
use crate::construct::three_ended::reflect_dir;
use crate::measure::dimension_points::gm_projected_point;
use crate::model::kinds::ConstraintKind;

/// The constraint type `TANGENT` (7) of the dimension data that `DCM2_sym_top_diamond` (0xae9cc0) reads at +8
const TANGENT: ConstraintKind = ConstraintKind::TANGENT;

/// The geometry types of the partner that `std_pp_pl` (0xae8a70) rejects: the bits of 0x340060 (the types 5, 6, 18,
/// 20, and 21). The original tests the mask −3407969 with `bt` for a type of 21 or less. That mask is the complement
/// of 0x340060 (−x = !(x − 1)), thus a point partner (the type 0) goes on.
const PP_PL_REJECTED: u64 = 0x34_0060;

/// The direction of the axis X: slot 52 of the line (`line_direction(true, true)`, +416 of the vtable). O(1).
fn axis_direction(axis: &BondGeometry, b: &BondData) -> Vec2 {
    axis.line_direction(b.view(), true, true)
}

/// The radius of a circle in the view of the bond: slot 54 with `true` (+432 of the vtable). O(1).
fn radius_of(g: &BondGeometry, b: &BondData) -> f64 {
    g.radius(b.view())
}

/// The geometry type of the geometry that moves (+140) of a bond, as an integer. O(1).
fn moving_kind(b: &BondData) -> i32 {
    b.moving_kind.0
}

/// The static `std_c_c(b1, b2)` (0xae9180): `true` if the circle that moves of each bond is inside its partner circle,
/// or outside it, for the two bonds alike. A bond whose partner (`gm_type_f`) and geometry that moves (+140) are not
/// both circles (the type 2) gives `true`. O(1).
///
/// For each bond: the distance |v − vf| of the two positions, and `fmax(r, rf)` of the two radii (slot 54). The test of
/// a bond is `fmax(r, rf) > distance`. The result is `true` if the two tests agree.
#[must_use]
pub fn std_c_c(b1: &BondData, b2: &BondData) -> bool {
    if b1.gm_type_f().0 != 2 || moving_kind(b1) != 2 {
        return true;
    }
    let u1 = b1.gm_value() - b1.gm_value_f();
    let u2 = b2.gm_value() - b2.gm_value_f();
    let inside = |b: &BondData, u: Vec2| {
        let distance = u.length();
        let r = radius_of(b.moving(), b);
        r.max(radius_of(b.fixed(), b)) > distance
    };
    let first = inside(b1, u1);
    inside(b2, u2) == first
}

/// The static `std_c_p(b1, b2, axis)` (0xae7f90): the test of two circles that move with point partners. O(1).
///
/// With c the centre of the circle that moves (slot 53) and p the position of the partner (`gm_value_f`), u1 = c1 − p1,
/// u2 = c2 − p2, and d the direction of the axis:
///
/// 1. If L is more than |u1| or |u2|: `true` only if L is more than the two lengths and more than the difference of
///    the two radii (slot 54).
/// 2. Else, with s1 = u1 · d and s2 = u2 · d: `false` if −L·L > s1·s2.
/// 3. If |s1| or |s2| is not more than L: `true` if (u2 · n)·(u1 · n) is not more than L·L, with n = (d.y, −d.x).
/// 4. Else `true`.
#[must_use]
pub fn std_c_p(b1: &BondData, b2: &BondData, axis: &BondGeometry) -> bool {
    let linear = b1.globals.linear;
    let u1 = b1.moving().value(b1.view()) - b1.gm_value_f();
    let u2 = b2.moving().value(b2.view()) - b2.gm_value_f();
    let d = axis_direction(axis, b1);
    if linear > u1.length() || linear > u2.length() {
        if linear > u2.length() && linear > u1.length() {
            let r1 = radius_of(b1.moving(), b1);
            return linear > (r1 - radius_of(b2.moving(), b2)).abs();
        }
        return false;
    }
    let s1 = u1.dot(d);
    let s2 = u2.dot(d);
    if -linear * linear > s1 * s2 {
        return false;
    }
    if s1.abs() <= linear || s2.abs() <= linear {
        let n = Vec2::new(d.y, -d.x);
        let t1 = u1.dot(n);
        return u2.dot(n) * t1 <= linear * linear;
    }
    true
}

/// The static `std_c_l(b1, b2, axis)` (0xae8560): the test of two geometries that move with line partners. O(1).
///
/// With d1 and d2 the directions of the partners (`gm_direction_f`) and w the reflection of d2 in the axis
/// (`DCM2_gm_reflect_dir`): k is 1 if d1 · w is not less than 0, else −1. The result is `true` if
/// ((v1 − vf1) × d1)·((v2 − vf2) × d2)·k is not more than L·L.
#[must_use]
pub fn std_c_l(b1: &BondData, b2: &BondData, axis: &BondGeometry) -> bool {
    let linear = b1.globals.linear;
    let d1 = b1.gm_direction_f();
    let d2 = b2.gm_direction_f();
    let w = reflect_dir(d2, axis_direction(axis, b1));
    let k = if d1.dot(w) >= 0.0 { 1.0 } else { -1.0 };
    let side1 = (b1.gm_value() - b1.gm_value_f()).cross(d1);
    let side2 = (b2.gm_value() - b2.gm_value_f()).cross(d2);
    side1 * side2 * k <= linear * linear
}

/// The static `std_pp_pp(b1, b2, b3, b4, axis)` (0xae8240): the test of the four point partners of a diamond.
/// O(1).
///
/// With f1 to f4 the positions of the partners (`gm_value_f`), v1 and v2 the positions of the geometries that move of
/// b1 and b2, and x the direction of the axis (slot 172):
///
/// 1. If L is more than |f1 − f3| and more than |f2 − f4|: `false`.
/// 2. c1 = norm(f1 − v1) × norm(f3 − v1), c2 = norm(f2 − v2) × norm(f4 − v2), s1 = norm(f1 − v1) · x, and
///    s2 = norm(f2 − v2) · x. With A the angular resolution: if |c1| or |c2| is not more than A, or c1·c2 is not
///    more than 0, the result is `true` if |s1| or |s2| is not more than A, or s1·s2 is not less than 0. Else `false`.
#[must_use]
pub fn std_pp_pp(b1: &BondData, b2: &BondData, b3: &BondData, b4: &BondData, axis: &BondGeometry) -> bool {
    let (linear, angular) = (b1.globals.linear, b1.globals.angular);
    let (f1, f2, f3, f4) = (b1.gm_value_f(), b2.gm_value_f(), b3.gm_value_f(), b4.gm_value_f());
    let (v1, v2) = (b1.gm_value(), b2.gm_value());
    let x = axis.direction(b1.view());
    if !(linear <= (f1 - f3).length() || linear <= (f2 - f4).length()) {
        return false;
    }
    let c1 = (f1 - v1).normalised().cross((f3 - v1).normalised());
    let c2 = (f2 - v2).normalised().cross((f4 - v2).normalised());
    let s1 = (f1 - v1).normalised().dot(x);
    let s2 = (f2 - v2).normalised().dot(x);
    if c1.abs() <= angular || c2.abs() <= angular || c1 * c2 <= 0.0 {
        return s1.abs() <= angular || s2.abs() <= angular || s1 * s2 >= 0.0;
    }
    false
}

/// The static `std_pp_pl(b1, b2, b3, b4, axis)` (0xae8a70): the test of a diamond with point partners for b1 and b2
/// and line partners for b3 and b4. O(1).
///
/// 1. A partner of b1 with a type of [`PP_PL_REJECTED`] gives `false`. A partner of the type 2 or 3 also needs
///    [`std_c_l`] of the bonds (f1, f3) and (f2, f4) of the partners.
/// 2. d3 and d4 are the directions of the line partners, and d4 changes its sign if the reflection of d3 in the axis
///    has a negative scalar product with it. Then the sides (v3 − f3) × d3 and (v4 − f4) × d4: two sides that are
///    more than L and have a positive product give `false`.
/// 3. The positions along the lines, (f1 − v1) · d3 and (f2 − v2) · d4: two that are more than L with a negative
///    product give `false`.
/// 4. A circle partner of b1: the intersections of each circle with the line through its centre (the quadratic
///    `DCM2_solve_quadratic(1, 2·d · u, u · u − r², E)` with u = f − v). Two roots for each circle: `true` only if the
///    larger root is on the same side for the two circles, after the reflection of the directions.
#[must_use]
pub fn std_pp_pl(b1: &BondData, b2: &BondData, b3: &BondData, b4: &BondData, axis: &BondGeometry) -> bool {
    let (linear, epsilon) = (b1.globals.linear, b1.globals.epsilon);
    let kind = b1.gm_type_f().0;
    if let Ok(bit) = u32::try_from(kind)
        && bit <= 21
    {
        if PP_PL_REJECTED & (1 << bit) != 0 {
            return false;
        }
        if matches!(bit, 2 | 3) {
            let c1 = BondData::new(b1.fixed, b3.fixed, None, false, 0.0, None, b1.globals);
            let c2 = BondData::new(b2.fixed, b4.fixed, None, false, 0.0, None, b1.globals);
            if !std_c_l(&c1, &c2, axis) {
                return false;
            }
        }
    }
    let (f3, f4) = (b3.gm_value_f(), b4.gm_value_f());
    let d3 = b3.gm_direction_f();
    let mut d4 = b4.gm_direction_f();
    let (v3, v4) = (b3.gm_value(), b4.gm_value());
    if reflect_dir(d3, axis_direction(axis, b1)).dot(d4) < 0.0 {
        d4 = -d4;
    }
    let side3 = (v3 - f3).cross(d3);
    let side4 = (v4 - f4).cross(d4);
    if side3.abs() > linear && side4.abs() > linear && side3 * side4 > 0.0 {
        return false;
    }
    let (f1, f2) = (b1.gm_value_f(), b2.gm_value_f());
    let (v1, v2) = (b1.gm_value(), b2.gm_value());
    let along1 = (f1 - v1).dot(d3);
    let along2 = (f2 - v2).dot(d4);
    if along1.abs() > linear && along2.abs() > linear && along1 * along2 < 0.0 {
        return false;
    }
    if b1.gm_type_f().0 != 2 {
        return true;
    }
    let r1 = radius_of(b1.fixed(), b1);
    let r2 = radius_of(b2.fixed(), b2);
    let e3 = b3.gm_direction_f();
    let e4 = b4.gm_direction_f();
    let (u1, u2) = (f1 - v1, f2 - v2);
    let (n1, roots1) = solve_quadratic(1.0, (e3 * 2.0).dot(u1), u1.dot(u1) - r1 * r1, epsilon);
    let (n2, roots2) = solve_quadratic(1.0, (e4 * 2.0).dot(u2), u2.dot(u2) - r2 * r2, epsilon);
    if n2 <= 1 || n1 <= 1 {
        return true;
    }
    let larger1 = roots1[0].abs() > roots1[1].abs();
    let larger2 = roots2[0].abs() > roots2[1].abs();
    let same = e3.dot(reflect_dir(e4, axis_direction(axis, b1)));
    if same < 0.0 {
        larger1 != larger2
    } else {
        larger1 == larger2
    }
}

/// The static `std_ll_pp(b1, b2, b3, b4, axis)` (0xae86b0): the test of a diamond with line geometries that move. O(1).
///
/// 1. If the partners of b1 and b3 are points (`gm_type_f` 0): `true` if the partners of b1 and b3 are not identical
///    (`DCM2_geometry::identical`, 0x5c49f0), and the partners of b2 and b4 are not identical.
/// 2. Else a partner of b1 that is not a point needs [`std_c_l`] of the swapped b1 and b2, and a partner of b3 that is
///    not a point needs [`std_c_l`] of the swapped b3 and b4.
/// 3. With f1 to f4 the partner positions, w1 = f1 − f3 and w2 = f2 − f4. For each pair whose first partner is not a
///    point: the unit vectors from the partners to their projections on the lines of b1 and b2
///    (`DCM2_gm_projected_point`) give the sides n1 × w1 and n2 × w2. A product that is more than L·L gives `false`.
#[must_use]
pub fn std_ll_pp(b1: &BondData, b2: &BondData, b3: &BondData, b4: &BondData, axis: &BondGeometry) -> bool {
    let linear = b1.globals.linear;
    let first = b1.gm_type_f().0;
    let third = b3.gm_type_f().0;
    if first == 0 && third == 0 {
        let (g, view) = (b1.globals, b1.view());
        return !identical(b1.fixed(), b3.fixed(), g.linear, g.angular, false, view)
            && !identical(b2.fixed(), b4.fixed(), g.linear, g.angular, false, view);
    }
    if first != 0 && !std_c_l(&b1.swapped(), &b2.swapped(), axis) {
        return false;
    }
    if third != 0 && !std_c_l(&b3.swapped(), &b4.swapped(), axis) {
        return false;
    }
    let (l1, l2) = (b1.moving(), b2.moving());
    let (f1, f2, f3, f4) = (b1.gm_value_f(), b2.gm_value_f(), b3.gm_value_f(), b4.gm_value_f());
    let (w1, w2) = (f1 - f3, f2 - f4);
    let side =
        |p: Vec2, line: &BondGeometry, w: Vec2| (gm_projected_point(p, line, &b1.globals).0 - p).normalised().cross(w);
    if first != 0 {
        let s1 = side(f1, l1, w1);
        if side(f2, l2, w2) * s1 > linear * linear {
            return false;
        }
    }
    if third != 0 {
        let s3 = side(f3, l1, w1);
        return side(f4, l2, w2) * s3 <= linear * linear;
    }
    true
}

/// The static `std_ll_pl(b1, b2, axis)` (0xae90a0, a `constprop` copy with three arguments): `true` for a partner of b1
/// that is not of the type 2 or 3 and a bond type (+92) that is not 0 (`DISTANCE`). Else [`std_c_l`] of the swapped
/// bonds. O(1).
#[must_use]
pub fn std_ll_pl(b1: &BondData, b2: &BondData, axis: &BondGeometry) -> bool {
    if !matches!(b1.gm_type_f().0, 2 | 3) && b1.kind.0 != 0 {
        return true;
    }
    std_c_l(&b1.swapped(), &b2.swapped(), axis)
}

/// `DCM2_sym_top_diamond(b1, b2, b3, b4, axis, equivalent, data)` (0xae9cc0): `true` if the diamond of the bonds b1
/// (P to A), b2 (Q to O), b3 (P to R), and b4 (Q to S) agrees with a SYMMETRIC of P and Q about the axis. `data` is the
/// constraint type of the dimension data of a d node between A and R (or O and S), and `equivalent` tells that A and
/// R (or O and S) are equivalent. O(1).
///
/// The code is `16·t1 + 4·a1 + a3` with t1 the type of the geometry that moves of b1 (+140; 32 for a circle) and a1
/// and a3 the aliases of the partners of b1 and b3 (`gm_alias_f`). If b3 moves a different type, 64 is added (96 for a
/// circle b3). The code selects the helpers:
///
/// | Code | Test |
/// | --- | --- |
/// | 0 and 1 | `std_pp_pp`, and `std_pp_pl` for 1. A TANGENT `data` gives `true` |
/// | 3, 12, 15 | `std_pp_pp` |
/// | 4 and 7 | `std_pp_pl(b3, b4, b1, b2)`. For 4, a TANGENT `data` gives `true` |
/// | 5 | two bond types that are not 0, and no parallel pair of partners (`DCM2_geometry::parallel`) |
/// | 13 | `std_pp_pl` |
/// | 16, 19, 28, 31 | `std_ll_pp` |
/// | 17 and 29, 20 and 23 | `std_ll_pl` of (b1, b2) and of (b3, b4) |
/// | 32 thru 39 | the circle helpers `std_c_c`, `std_c_p`, and `std_c_l` with `std_pp_pp` and `std_pp_pl` |
/// | 96 thru 111 | a circle and a different type |
///
/// Each other code gives `false`.
#[must_use]
pub fn sym_top_diamond(
    bonds: [&BondData; 4],
    axis: &BondGeometry,
    equivalent: bool,
    data: Option<ConstraintKind>,
) -> bool {
    let [b1, b2, b3, b4] = bonds;
    let (t1, k1) = (moving_kind(b1), b1.kind.0);
    let (t3, k3) = (moving_kind(b3), b3.kind.0);
    let base = if t3 == t1 {
        if t1 == 2 { 32 } else { 16 * t1 }
    } else if t3 == 2 {
        96
    } else {
        16 * t1 + 64
    };
    let code = base + 4 * b1.gm_alias_f().0 + b3.gm_alias_f().0;
    let not_tangent = data != Some(TANGENT);
    let pp_pp = || std_pp_pp(b1, b2, b3, b4, axis);
    let pp_pl = || std_pp_pl(b1, b2, b3, b4, axis);
    let pl_pp = || std_pp_pl(b3, b4, b1, b2, axis);
    match code {
        0 => !not_tangent || pp_pp(),
        1 => !not_tangent || pp_pl(),
        3 | 12 | 15 => pp_pp(),
        4 => !not_tangent || pl_pp(),
        5 => {
            if k1 == 0 || k3 == 0 {
                return false;
            }
            let (g, view) = (b1.globals, b1.view());
            let parallel =
                |x: &BondGeometry, y: &BondGeometry| g.angular > x.direction(view).cross(y.direction(view)).abs();
            !(parallel(b1.fixed(), b3.fixed()) | parallel(b2.fixed(), b4.fixed()))
        }
        7 => pl_pp(),
        13 => pp_pl(),
        16 | 19 | 28 | 31 => std_ll_pp(b1, b2, b3, b4, axis),
        20 | 23 => std_ll_pl(b3, b4, axis),
        17 | 29 => std_ll_pl(b1, b2, axis),
        32 => {
            if k1 == 2 {
                std_c_p(b3, b4, axis) && std_c_c(b3, b4)
            } else if k3 != 2 {
                !equivalent && std_c_c(b1, b2) && std_c_c(b3, b4) && pp_pp()
            } else {
                std_c_p(b1, b2, axis) && std_c_c(b1, b2)
            }
        }
        33 => (k1 == 2 || pp_pl()) && std_c_l(b3, b4, axis),
        35 => k3 == 2 && k1 != 2 && std_c_p(b3, b4, axis) && std_c_c(b3, b4),
        36 => (k3 == 2 || pl_pp()) && std_c_l(b1, b2, axis),
        37 => !equivalent && std_c_l(b1, b2, axis) && std_c_l(b3, b4, axis),
        39 => std_c_l(b1, b2, axis),
        96 | 99 | 108 | 111 => {
            let first = pp_pp();
            if t1 != 0 {
                first && std_c_p(b1, b2, axis)
            } else {
                first && std_c_p(b3, b4, axis)
            }
        }
        97 | 109 => {
            let first = pp_pl();
            if t1 != 0 {
                first && std_c_c(b3, b4)
            } else {
                first && std_c_l(b3, b4, axis)
            }
        }
        100 | 103 => {
            let first = pl_pp();
            if t1 != 0 {
                first && std_c_l(b1, b2, axis)
            } else {
                first && std_c_c(b3, b4)
            }
        }
        101 => {
            if equivalent {
                false
            } else if t1 != 0 {
                std_c_l(b1, b2, axis)
            } else {
                std_c_l(b3, b4, axis)
            }
        }
        _ => false,
    }
}

/// The equivalences of the three calls of [`sym_top_diamond`] from [`sym_top_diamond_six`]: the arguments a8, a9, and
/// a10 of the original.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SixEquivalences {
    /// A equivalent to R, or O to S (a8): the call with the bonds 1 to 4
    pub ends_to_first: bool,
    /// A equivalent to the second R, or O to the second S (a9): the call with the bonds 1, 2, 5, and 6
    pub ends_to_second: bool,
    /// R equivalent to the second R, or S to the second S (a10): the call with the bonds 3 to 6
    pub first_to_second: bool,
}

/// `DCM2_sym_top_diamond(b1, ..., b6, axis, a8, a9, a10)` (0xaea1a0): the test of a diamond with two levels. b1 and b2
/// are the bonds of P and Q to A and O, b3 and b4 the bonds of P and Q to R and S, and b5 and b6 the bonds of P and Q
/// to the second pair. O(1).
///
/// With t1, t3, and t5 the types of the geometries that move (+140) of b1, b3, and b5, and a1, a3, and a5 the aliases
/// of their partners (`gm_alias_f`): each circle pair (the type 2) first needs its own test, `std_c_l` for a line
/// partner (alias 1), and `std_c_p` and `std_c_c` for a point partner (alias 0). Another alias gives `false`. Then
/// three circles give `true`, and the other combinations go to [`sym_top_diamond`] with the two pairs that are not
/// circles. A conic (the type 3) and three line partners of three point pairs give `false`.
#[must_use]
pub fn sym_top_diamond_six(bonds: [&BondData; 6], axis: &BondGeometry, eq: SixEquivalences) -> bool {
    let [b1, b2, b3, b4, b5, b6] = bonds;
    let (t3, t1, t5) = (moving_kind(b3), moving_kind(b1), moving_kind(b5));
    let (a1, a3, a5) = (b1.gm_alias_f().0, b3.gm_alias_f().0, b5.gm_alias_f().0);
    // The test of one circle pair: `std_c_l` for a line partner, `std_c_p` and `std_c_c` for a point partner.
    let circle_pair = |x: &BondData, y: &BondData, alias: i32| match alias {
        0 => std_c_p(x, y, axis) && std_c_c(x, y),
        1 => std_c_l(x, y, axis),
        _ => false,
    };
    let three_lines = a3 == 1 && a1 == 1 && a5 == 1;
    let to_16 = || sym_top_diamond([b3, b4, b5, b6], axis, eq.first_to_second, None);
    let to_30 = || sym_top_diamond([b1, b2, b5, b6], axis, eq.ends_to_second, None);
    let to_37 = || sym_top_diamond([b1, b2, b3, b4], axis, eq.ends_to_first, None);
    // The labels of the original: 5 (the test of the second pair), 19, 20 (the test of the third pair), 23, and 32.
    #[derive(Clone, Copy)]
    enum Step {
        Second,
        Nineteen,
        Third,
        TwentyThree,
        ThirtyTwo(bool),
    }
    let mut step = if t1 == 2 {
        if !circle_pair(b1, b2, a1) {
            return false;
        }
        match t3 {
            2 => Step::Second,
            0 if t5 == 2 => return if three_lines { false } else { to_30() },
            0 if t5 == 3 => return false,
            0 => return to_16(),
            _ => Step::Nineteen,
        }
    } else if t1 != 0 {
        if t3 == 2 { Step::Second } else { Step::Nineteen }
    } else if t3 != 2 {
        Step::Nineteen
    } else if t5 == 2 {
        return if three_lines { false } else { to_16() };
    } else {
        Step::Second
    };
    loop {
        step = match step {
            Step::Second => {
                if !circle_pair(b3, b4, a3) {
                    return false;
                }
                match t5 {
                    2 => Step::Third,
                    0 if t1 == 2 => return if three_lines { false } else { to_37() },
                    0 if t1 == 3 => return false,
                    0 => return to_30(),
                    _ => Step::TwentyThree,
                }
            }
            Step::Nineteen => {
                if t5 == 2 {
                    Step::Third
                } else {
                    Step::ThirtyTwo(t1 == 2)
                }
            }
            Step::Third => {
                if !circle_pair(b5, b6, a5) {
                    return false;
                }
                Step::TwentyThree
            }
            Step::TwentyThree => {
                if t1 == 2 && t1 == t5 && t1 == t3 {
                    return true;
                }
                Step::ThirtyTwo(t1 == 2)
            }
            Step::ThirtyTwo(circle) => {
                if t5 == 3 || t3 == 3 || t1 == 3 {
                    return false;
                }
                if circle {
                    return to_16();
                }
                if t3 == 2 {
                    return to_30();
                }
                if t5 != 2 {
                    return false;
                }
                return to_37();
            }
        };
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::construct::bond::tests::{circle, globals, line, point};

    /// A bond with the geometry that moves `g`, the partner `f`, and the type `kind`.
    fn bond(g: BondGeometry<'static>, f: BondGeometry<'static>, kind: i32) -> BondData<'static> {
        let mut b = BondData::new(Some(g), Some(f), None, false, 0.0, None, globals());
        b.kind = ConstraintKind(kind);
        b
    }

    /// The x axis.
    fn axis() -> BondGeometry<'static> {
        line((0.0, 0.0), (1.0, 0.0))
    }

    /// A = (0, 1) and O = (0, −1) with the partners P = (1, 1) and Q = (1, −1). P and Q have the partners R = (2, 2)
    /// and `s`. The four bonds are points (the code 0).
    fn point_diamond(s: (f64, f64)) -> [BondData<'static>; 4] {
        [
            bond(point(0.0, 1.0), point(1.0, 1.0), 2),
            bond(point(0.0, -1.0), point(1.0, -1.0), 2),
            bond(point(1.0, 1.0), point(2.0, 2.0), 2),
            bond(point(1.0, -1.0), point(s.0, s.1), 2),
        ]
    }

    #[test]
    fn a_point_diamond_agrees_with_its_mirror_image() {
        let [b1, b2, b3, b4] = point_diamond((2.0, -2.0));
        assert!(sym_top_diamond([&b1, &b2, &b3, &b4], &axis(), false, None));
        // S on the same side of the line O Q as R of the line A P: the turns agree, thus no mirror image.
        let [b1, b2, b3, b4] = point_diamond((2.0, 0.0));
        assert!(!std_pp_pp(&b1, &b2, &b3, &b4, &axis()));
        assert!(!sym_top_diamond([&b1, &b2, &b3, &b4], &axis(), false, None));
        // A TANGENT data gives `true` for the code 0 with no test.
        assert!(sym_top_diamond([&b1, &b2, &b3, &b4], &axis(), false, Some(TANGENT)));
    }

    #[test]
    fn two_points_on_mirror_lines_agree_on_the_side() {
        // The point (1, 1) above the line y = 0.5 and the point (1, −1) below the line y = −0.5: mirror images, thus
        // the two sides have opposite signs and the product is negative.
        let b1 = bond(point(1.0, 1.0), line((0.0, 0.5), (1.0, 0.0)), 6);
        let b2 = bond(point(1.0, -1.0), line((0.0, -0.5), (1.0, 0.0)), 6);
        assert!(std_c_l(&b1, &b2, &axis()));
        // The point (1, 0) above the line y = −0.5: the same side as the first point, which is not a mirror image.
        let b2 = bond(point(1.0, 0.0), line((0.0, -0.5), (1.0, 0.0)), 6);
        assert!(!std_c_l(&b1, &b2, &axis()));
    }

    /// The diamond of the `matrix` seed 1403: P = point 6 and Q = point 5 with the point partners A = 10 and O = 11,
    /// and R = S = the line 9, which is also the axis. The original (`gdb`) gives 1 for this call of
    /// `DCM2_sym_top_diamond` (code 1, thus `std_pp_pl`). A point partner of b1 (the type 0) is not a rejected type.
    #[test]
    fn point_partners_with_one_line_partner_go_to_the_side_tests() {
        let nine = || line((-6.0, -3.0), (-0.708_687_663_638_678_4, -0.705_522_356_418_527_2));
        let (p6, p5) = (
            (-5.530_967_618_183_296, -0.035_356_350_445_687_634),
            (-3.056_792_979_277_698_7, -2.548_451_309_840_412_5),
        );
        let b1 = bond(
            point(p6.0, p6.1),
            point(-6.379_674_422_170_501, -5.397_169_958_062_372),
            0,
        );
        let b2 = bond(
            point(p5.0, p5.1),
            point(-8.397_169_958_062_372, -3.379_674_422_170_501),
            0,
        );
        let b3 = bond(point(p6.0, p6.1), nine(), 0);
        let b4 = bond(point(p5.0, p5.1), nine(), 0);
        assert!(std_pp_pl(&b1, &b2, &b3, &b4, &nine()));
        assert!(sym_top_diamond([&b1, &b2, &b3, &b4], &nine(), false, None));
        // P and Q on the same side of the line give `false`.
        let b4 = bond(point(-8.0, -1.0), nine(), 0);
        let b2 = bond(
            point(-8.0, -1.0),
            point(-8.397_169_958_062_372, -3.379_674_422_170_501),
            0,
        );
        assert!(!std_pp_pl(&b1, &b2, &b3, &b4, &nine()));
    }

    #[test]
    fn two_circles_agree_if_each_is_outside_its_partner() {
        let b1 = bond(circle(0.0, 2.0, 0.5), circle(3.0, 2.0, 1.0), 7);
        let b2 = bond(circle(0.0, -2.0, 0.5), circle(3.0, -2.0, 1.0), 7);
        assert!(std_c_c(&b1, &b2));
        let b2 = bond(circle(0.0, -2.0, 0.5), circle(0.2, -2.0, 1.0), 7);
        assert!(!std_c_c(&b1, &b2));
        // A point that moves gives `true` with no test.
        let b3 = bond(point(0.0, 2.0), circle(3.0, 2.0, 1.0), 7);
        assert!(std_c_c(&b3, &b2));
    }

    #[test]
    fn six_point_bonds_go_to_the_first_pair() {
        let [b1, b2, b3, b4] = point_diamond((2.0, -2.0));
        let [_, _, b5, b6] = point_diamond((2.0, 0.0));
        let eq = SixEquivalences::default();
        // No circle: the steps 19 and 32 go to the test of b1 thru b4 (`LABEL_37`) only if b5 moves a circle, else
        // the result is `false`.
        assert!(!sym_top_diamond_six([&b1, &b2, &b3, &b4, &b5, &b6], &axis(), eq));
        let b5 = bond(circle(1.0, 1.0, 0.5), point(2.0, 1.0), 2);
        let b6 = bond(circle(1.0, -1.0, 0.5), point(2.0, -1.0), 2);
        assert!(sym_top_diamond_six([&b1, &b2, &b3, &b4, &b5, &b6], &axis(), eq));
    }
}
