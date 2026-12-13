//! The corrections of the dimension points with the help points of each type (task C.1py): `find_help_points`
//! (0x38a0b0), `DCM2_correct_dimension_points` (0x38f3c0), `DCM2_get_improved_dimension_points` (0x38ed50),
//! `failed_dimension_points` (0x38fd90), and the help point part of `DCM2_dm_distance` (0x395570).
//!
//! [`crate::measure::correct_points`] has the same functions for two help vectors. Here an end can also have a help
//! parameter: an ellipse, an offset of an ellipse, a spline, a conic, or a parametric curve. Only a circle end (the type
//! bits 0x404) gets a mirror, and a circle has a help vector, thus the mirrors are the mirrors of the help vectors.

use d3u::geom::Vec2;

use super::{HelpPoint, get_dimension_points};
use crate::branch::jbe;
use crate::construct::bond::BondGlobals;
use crate::construct::geometry::BondGeometry;
use crate::measure::correct_points::{PointTolerances, dm_equal_roots, gm_has_two_sides};
use crate::model::dimension::DimensionData;
use crate::model::kinds::ConstraintKind;

/// The type bits of the geometries with a radius: the circle (2) and the fixed-radius circle (12).
const RADIUS_BITS: u32 = 0x404;

/// The type bits that skip the near points of `DCM2_correct_dimension_points`: a parametric curve, a spline, a conic,
/// and the offsets of the curves.
const NO_NEAR_POINT_BITS: u32 = 0xD_0070;

/// Return `true` for a geometry with a radius (the type bits 0x404). O(1).
fn has_radius(g: &BondGeometry) -> bool {
    g.type_bit() & RADIUS_BITS != 0
}

/// Mirror the help point `h` of the circle `g` through its centre c: `new_vector(2·c − vector(true))`. O(1).
fn mirror(h: &mut HelpPoint, g: &BondGeometry, c: Vec2, globals: &BondGlobals) {
    let v = c * 2.0 - h.vector(g, globals);
    h.new_vector(g, v, globals);
}

/// `find_help_points(g1, g2, root, h1, h2, case)` (0x38a0b0, a `constprop` with no dimension data) with the help points
/// of each type. The result is 3 if the help points agree with the root, 2 if they agree with the opposite reference
/// vector, and 1 if they do not agree or the case does not apply. O(1), plus the evaluators of the help parameters.
///
/// The function first reads `vector(true)` of h1 and of h2. Two ends with no radius give 3. Else c1 and c2 are the
/// centres of the circles (slot 53), or the vectors of the help points of the ends with no radius. The cases are the
/// cases of [`crate::measure::correct_points::find_help_points`]: each mirror is a mirror of the help point of a
/// circle. Each test reads `vector(true)` of h2, then of h1.
///
/// # Panics
///
/// For the panics of the evaluators of the help points.
#[allow(clippy::too_many_arguments)]
pub fn find_help_points(
    g1: &BondGeometry,
    g2: &BondGeometry,
    root: i32,
    h1: &mut HelpPoint,
    h2: &mut HelpPoint,
    case: i32,
    globals: &BondGlobals,
    tol: PointTolerances,
) -> i32 {
    let v1 = h1.vector(g1, globals);
    let v2 = h2.vector(g2, globals);
    let (first, second) = (has_radius(g1), has_radius(g2));
    if !(first || second) {
        return 3;
    }
    let view = &globals.view;
    let c1 = if first { g1.value(view) } else { v1 };
    let c2 = if second { g2.value(view) } else { v2 };
    let mask = 4 * i32::from(case == 0) + i32::from(first) + 2 * i32::from(second);
    let test = |h1: &HelpPoint, h2: &HelpPoint| {
        let w2 = h2.vector(g2, globals);
        let w1 = h1.vector(g1, globals);
        dm_equal_roots(w1, w2, c1, c2, root, mask, tol.linear, tol.accuracy)
    };
    let (mirror_1, mirror_2, undo) = match case {
        0 | 1 => (false, false, false),
        2 if first && root & 0x08 != 0 => (true, false, true),
        3 if second && root & 0x10 != 0 => (false, true, true),
        4 if first && second && root & 0x18 == 0x18 => (true, true, true),
        5 if first => (true, false, false),
        6 if second => (false, true, false),
        7 if first && second => (true, false, false),
        _ => return 1,
    };
    if mirror_1 {
        mirror(h1, g1, c1, globals);
    }
    if mirror_2 {
        mirror(h2, g2, c2, globals);
    }
    let e = test(h1, h2);
    if undo && e == 2 {
        if mirror_1 {
            mirror(h1, g1, c1, globals);
        }
        if mirror_2 {
            mirror(h2, g2, c2, globals);
        }
        return 1;
    }
    match e {
        0 => 3,
        1 => 2,
        _ => 1,
    }
}

/// `check_ends(g1, g2, target, h1, h2)` (0x389c80) with the help points of each type: 1 if the point end is at an end
/// of the curve end, else 0. O(p²) in the degree of a spline.
///
/// 1. With |target| ≥ L (`comisd` with `jnb`, thus a NaN goes on), the result is 0.
/// 2. A point g2 (the type 0) keeps the order. Else a point g1 changes places with g2, with the help points. Else the
///    result is 0.
/// 3. The other end C must have the alias 3 (slot 3) and limits (slot 66 with its flag, `hi` first): an ellipse or an
///    offset of an ellipse with no extension has no limits, and a line or a circle has another alias. Else 0.
/// 4. q is the point (slot 50 with `true`). For t = hi, then lo: if L > |P(t) − q| (slot 61 with only P, `true`, and
///    the side 2), the help point of C gets `new_parameter(t)` (slot 8), the help point of the point gets
///    `new_vector(q)` (slot 7), and the result is 1.
///
/// # Panics
///
/// For the panics of the evaluator of the curve.
pub fn check_ends(
    g1: &BondGeometry,
    g2: &BondGeometry,
    target: f64,
    h1: &mut HelpPoint,
    h2: &mut HelpPoint,
    globals: &BondGlobals,
) -> i32 {
    use crate::construct::spline_root::{PN_DEFAULT, curve_point};
    let linear = globals.linear;
    if target.abs() >= linear {
        return 0;
    }
    let point = |g: &BondGeometry| g.kind.0 == 0;
    let (curve, at, hc, hp) = if point(g2) {
        (g1, g2, h1, h2)
    } else if point(g1) {
        (g2, g1, h2, h1)
    } else {
        return 0;
    };
    if curve.alias().0 != 3 {
        return 0;
    }
    let limits = crate::construct::curve_pair::help_limits(curve);
    if !limits.limited {
        return 0;
    }
    let view = &globals.view;
    let q = at.value(view);
    for t in [limits.hi, limits.lo] {
        if linear > (curve_point(curve, view, t, PN_DEFAULT) - q).length() {
            hc.new_parameter(curve, t, globals);
            hp.new_vector(at, q, globals);
            return 1;
        }
    }
    0
}

/// `DCM2_correct_dimension_points(g1, g2, data, root, target, h1, h2)` (0x38f3c0) with the help points of each type.
/// The result is 0 if no dimension points agree with the target, else −1 or 1. O(k) in the iterations of the turning
/// point, plus at most seven calls of [`find_help_points`].
///
/// 1. w1 and w2 are new stack help points of g1 and g2 (`DCM2_help_point(g, unmapped)` with the byte `unmapped` of h1
///    and h2), and [`get_dimension_points`] writes them. A result 0 goes to step 4. The sign s is −1 for the result 2,
///    else 1. With e = s·|w1 − w2| (`vector(true)`, w2 first): if L > |e − target|, h1 and h2 get `new_value` of w1 and
///    w2 (slot 6), and the result is s.
/// 2. Two ends with no radius: if L > |−e − target|, the same help points and the result −s. Circles:
///    [`find_help_points`] with the cases 1 to 7 changes w1 and w2. A result 2 gives s = −1, and 3 gives s = 1. If
///    L > |s·|w1 − w2| − target|, h1 and h2 get w1 and w2, and the result is s.
/// 3. If L > |target| and no end has the type bits 0xD0070, `DCM2_gm_near_point(&p, &q, g2, g1, &failed)` gives p on
///    g1 and q on g2. If they do not fail and L > ||p − q| − target|, h1 and h2 get `new_vector` of p and q (slot 7),
///    and the result is 1.
/// 4. Else the result of [`check_ends`].
///
/// Each compare with L (manager globals +88) is `comisd` with `ja`: a NaN does not agree.
///
/// # Panics
///
/// For the panics of [`get_dimension_points`], of the near points, and of [`check_ends`].
#[allow(clippy::too_many_arguments)]
pub fn correct_dimension_points(
    g1: &BondGeometry,
    g2: &BondGeometry,
    data: &DimensionData,
    root: i32,
    target: f64,
    h1: &mut HelpPoint,
    h2: &mut HelpPoint,
    globals: &BondGlobals,
    tol: PointTolerances,
) -> i32 {
    let linear = globals.linear;
    let agrees = |e: f64| !jbe(linear, (e - target).abs());
    let length = |w1: &HelpPoint, w2: &HelpPoint| {
        let q = w2.vector(g2, globals);
        let p = w1.vector(g1, globals);
        (p - q).length()
    };
    let mut w1 = HelpPoint::stack(g1.kind, h1.unmapped());
    let mut w2 = HelpPoint::stack(g2.kind, h2.unmapped());
    let points = get_dimension_points(g1, g2, data, root, &mut w1, &mut w2, globals, tol);
    if points == 0 {
        return check_ends(g1, g2, target, h1, h2, globals);
    }
    let mut sign = if points == 2 { -1 } else { 1 };
    let e = length(&w1, &w2) * f64::from(sign);
    let keep = |h1: &mut HelpPoint, h2: &mut HelpPoint, w1: &HelpPoint, w2: &HelpPoint| {
        h1.new_value(w1, g1, globals);
        h2.new_value(w2, g2, globals);
    };
    if agrees(e) {
        keep(h1, h2, &w1, &w2);
        return sign;
    }
    if !(has_radius(g1) || has_radius(g2)) {
        if agrees(-e) {
            keep(h1, h2, &w1, &w2);
            return -sign;
        }
    } else {
        for case in 1..8 {
            match find_help_points(g1, g2, root, &mut w1, &mut w2, case, globals, tol) {
                2 => sign = -1,
                3 => sign = 1,
                _ => continue,
            }
            if agrees(length(&w1, &w2) * f64::from(sign)) {
                keep(h1, h2, &w1, &w2);
                return sign;
            }
        }
    }
    let near = (g1.type_bit() | g2.type_bit()) & NO_NEAR_POINT_BITS == 0;
    if !jbe(linear, target.abs()) && near {
        let (p, q, failed) = crate::measure::dimension_points::gm_near_point_with_globals(g2, g1, linear, globals);
        if !failed && agrees((p - q).length()) {
            h1.new_vector(g1, p, globals);
            h2.new_vector(g2, q, globals);
            return 1;
        }
    }
    check_ends(g1, g2, target, h1, h2, globals)
}

/// `DCM2_get_improved_dimension_points(g1, g2, data, root, h1, h2)` (0x38ed50) with the help points of each type. O(k)
/// in the iterations of the turning point, plus at most 15 calls of [`find_help_points`].
///
/// Two ends with no radius give [`get_dimension_points`]. Else a result 0 or 3 of that function stays, and a result 2
/// stays unless the two ends have no two sides (`DCM2_gm_has_two_sides`) and the value of the data is not negative.
/// Then [`find_help_points`] with the cases 1 to 7 gives 3 at the first 3. If not, the cases 0 to 7 give 2 or 3 at
/// the first 2 or 3, and else 1.
///
/// # Panics
///
/// For the panics of [`get_dimension_points`].
#[allow(clippy::too_many_arguments)]
pub fn get_improved_dimension_points(
    g1: &BondGeometry,
    g2: &BondGeometry,
    data: &DimensionData,
    root: i32,
    h1: &mut HelpPoint,
    h2: &mut HelpPoint,
    globals: &BondGlobals,
    tol: PointTolerances,
) -> i32 {
    let points = get_dimension_points(g1, g2, data, root, h1, h2, globals, tol);
    if !(has_radius(g1) || has_radius(g2)) {
        return points;
    }
    let search = match points {
        0 | 3 => false,
        2 => !gm_has_two_sides(g1.kind) && !gm_has_two_sides(g2.kind) && data.value() >= 0.0,
        _ => true,
    };
    if !search {
        return points;
    }
    if (1..8).any(|case| find_help_points(g1, g2, root, h1, h2, case, globals, tol) == 3) {
        return 3;
    }
    for case in 0..8 {
        let r = find_help_points(g1, g2, root, h1, h2, case, globals, tol);
        if r == 2 || r == 3 {
            return r;
        }
    }
    1
}

/// `failed_dimension_points(g1, g2, data, root, h1, h2)` (0x38fd90) with the help points of each type, from
/// `DCM2_dm_update_help_points` (0x395280) of a constraint that is not solved. The function writes h1 and h2 and gives
/// 0 for a failure, else 1 or 3. O(k) in the iterations of the turning point, plus at most 7 calls of
/// [`find_help_points`].
///
/// 1. If the manager globals byte +32 of g1 is set (0 in the port), or the two ends have no radius (the type bits
///    0x404), the result is [`get_dimension_points`].
/// 2. T1 and T2 are `transform_from_start` (0x5b4a80) of g1 and g2, and slot 38 of each geometry
///    (`apply_transform(set_inverse(T, E), false)`) moves it to its start position. The port moves two copies.
/// 3. r = [`get_dimension_points`] of the moved geometries into h1 and h2. A result 0 gives 0.
/// 4. v1 and v2 are new help points (`DCM2_help_point(g, false)`). Each of h1 and h2 that is a help vector (slot 9)
///    gives its vector to v1 or v2. If r is not 3, [`find_help_points`] of the moved geometries with the cases 1 to 7
///    stops at the first result 3. Then each of h1 and h2 that is a help vector gets the vector of v1 or v2, and r
///    counts as 3.
/// 5. The geometries go back to their slots. If T1 and T2 are the identity to E and Lg (`am_i_identity`), the result
///    is 3 if r counts as 3, else 1.
/// 6. Else each of h1 and h2 that is a help vector gets `apply(T, vector(true), E)`, and the result is
///    [`get_dimension_points`] of g1 and g2, with 1 for a result 2.
///
/// # Panics
///
/// For the panics of [`get_dimension_points`] and [`find_help_points`].
#[allow(clippy::too_many_arguments)]
pub fn failed_dimension_points(
    g1: &BondGeometry,
    g2: &BondGeometry,
    data: &DimensionData,
    root: i32,
    h1: &mut HelpPoint,
    h2: &mut HelpPoint,
    globals: &BondGlobals,
    tol: PointTolerances,
) -> i32 {
    use crate::model::transform::Transform2d;
    if !(has_radius(g1) || has_radius(g2)) {
        return get_dimension_points(g1, g2, data, root, h1, h2, globals, tol);
    }
    let view = &globals.view;
    let from_start = [g1, g2].map(|g| g.slots.slots[view.state.slot()]);
    let back = from_start.map(|t| {
        let mut inverse = Transform2d::IDENTITY;
        inverse.set_inverse(&t, view.epsilon);
        inverse
    });
    let (mut s1, mut s2) = (*g1, *g2);
    s1.apply_transform(&back[0], view);
    s2.apply_transform(&back[1], view);
    let r = get_dimension_points(&s1, &s2, data, root, h1, h2, globals, tol);
    if r == 0 {
        return 0;
    }
    let mut three = r == 3;
    let mut v1 = HelpPoint::stack(g1.kind, false);
    let mut v2 = HelpPoint::stack(g2.kind, false);
    if h1.am_i_a_vector() {
        v1.new_vector(&s1, h1.vector(&s1, globals), globals);
    }
    if h2.am_i_a_vector() {
        v2.new_vector(&s2, h2.vector(&s2, globals), globals);
    }
    if !three && (1..8).any(|case| find_help_points(&s1, &s2, root, &mut v1, &mut v2, case, globals, tol) == 3) {
        if h1.am_i_a_vector() {
            h1.new_vector(&s1, v1.vector(&s1, globals), globals);
        }
        if h2.am_i_a_vector() {
            h2.new_vector(&s2, v2.vector(&s2, globals), globals);
        }
        three = true;
    }
    let identity = |t: &Transform2d| t.am_i_identity(view.epsilon, tol.accuracy);
    if identity(&from_start[0]) && identity(&from_start[1]) {
        return if three { 3 } else { 1 };
    }
    if h1.am_i_a_vector() {
        let v = from_start[0].apply_with_tolerance(h1.vector(g1, globals), view.epsilon);
        h1.new_vector(g1, v, globals);
    }
    if h2.am_i_a_vector() {
        let v = from_start[1].apply_with_tolerance(h2.vector(g2, globals), view.epsilon);
        h2.new_vector(g2, v, globals);
    }
    match get_dimension_points(g1, g2, data, root, h1, h2, globals, tol) {
        0 => 0,
        3 => 3,
        _ => 1,
    }
}

/// The help point part of `DCM2_dm_distance(&m, g1, g2, data, root, correct, target, h1, h2, &side, localising)`
/// (0x395570) with the help points of each type: the data has no readout bit (byte +122, bit 0x40), and the root or the
/// help points of the data do not take `DCM2_m_1d`. The result is the flag of the original, m, the side flag, and the
/// two help points that the original copies into h1 and h2 at its end. O(k) in the iterations of the turning point.
///
/// h1 and h2 are new stack help points of g1 and g2 (`DCM2_help_point(g, false)`).
///
/// 1. With `correct`, a result other than 0 of [`correct_dimension_points`] gives m = target.
/// 2. A COINCIDENT (6) or a TANGENT (7) uses [`get_dimension_points`], each other type
///    [`get_improved_dimension_points`]. A COINCIDENT or a TANGENT with the result 1 of two curves of the types 4 to
///    6: `DCM2_gm_near_point(&p, &q, g2, g1, null)` writes p and q into h1 and h2 (`new_vector`), and
///    [`get_dimension_points`] runs again.
/// 3. With w = |h2 − h1| (`vector(true)`, h1 first): the result 2 gives −w and the side flag `false`, 3 gives w, and 0
///    gives the flag `false`. The result 1 gives the side flag `false` and m = −w with `localising`, else the label 43
///    with m = −|h1 − h2| (h2 first).
///
/// # Panics
///
/// For the label 43 of a COINCIDENT on the near side (`measured_circle_root` of a point and a circle, which have only
/// help vectors: refer to [`crate::measure::correct_points::dm_distance_with_side`]), and for the panics of the other
/// functions.
#[allow(clippy::too_many_arguments)]
pub fn dm_distance(
    g1: &BondGeometry,
    g2: &BondGeometry,
    data: &DimensionData,
    root: i32,
    correct: bool,
    target: f64,
    globals: &BondGlobals,
    tol: PointTolerances,
    localising: bool,
) -> (bool, f64, bool, [HelpPoint; 2]) {
    let mut h1 = HelpPoint::stack(g1.kind, false);
    let mut h2 = HelpPoint::stack(g2.kind, false);
    if correct && correct_dimension_points(g1, g2, data, root, target, &mut h1, &mut h2, globals, tol) != 0 {
        return (true, target, true, [h1, h2]);
    }
    let points = if matches!(data.kind, ConstraintKind::COINCIDENT | ConstraintKind::TANGENT) {
        let points = get_dimension_points(g1, g2, data, root, &mut h1, &mut h2, globals, tol);
        let curve = |g: &BondGeometry| matches!(g.kind.0, 4..=6);
        if points == 1 && curve(g1) && curve(g2) {
            let (p, q, _) =
                crate::measure::dimension_points::gm_near_point_with_globals(g2, g1, globals.linear, globals);
            h1.new_vector(g1, p, globals);
            h2.new_vector(g2, q, globals);
            get_dimension_points(g1, g2, data, root, &mut h1, &mut h2, globals, tol)
        } else {
            points
        }
    } else {
        get_improved_dimension_points(g1, g2, data, root, &mut h1, &mut h2, globals, tol)
    };
    let w = |h1: &HelpPoint, h2: &HelpPoint| {
        let p = h1.vector(g1, globals);
        let q = h2.vector(g2, globals);
        (q - p).length()
    };
    let (ok, m, side) = match points {
        2 => (true, -w(&h1, &h2), false),
        3 => (true, w(&h1, &h2), true),
        1 if localising => (true, -w(&h1, &h2), false),
        1 => {
            let q = h2.vector(g2, globals);
            let p = h1.vector(g1, globals);
            assert!(
                !crate::measure::correct_points::coincident_near_side(g1, g2, data, root),
                "the label 43 of DCM2_dm_distance (0x395570) with a help parameter comes with task B.3"
            );
            (true, -(p - q).length(), false)
        }
        _ => (false, 0.0, true),
    };
    (ok, m, side, [h1, h2])
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::construct::bond::tests::{globals, point};
    use crate::measure::dimension_points::HelpVector;
    use crate::model::geometry::GeometryValue;
    use crate::model::kinds::GeometryKind;

    fn circle(x: f64, y: f64, r: f64) -> BondGeometry<'static> {
        BondGeometry::new(
            GeometryKind::CIRCLE,
            GeometryValue::Circle {
                centre: Vec2::new(x, y),
                radius: r,
            },
        )
    }

    fn vector(x: f64, y: f64) -> HelpPoint {
        let mut h = HelpVector::default();
        h.new_vector(Vec2::new(x, y));
        HelpPoint::Vector(h)
    }

    fn base(h: &HelpPoint) -> Vec2 {
        match h {
            HelpPoint::Vector(v) => v.base,
            _ => panic!("a help vector"),
        }
    }

    /// The cases 4, 5, and 7 of two circles give the results and the mirrors of the function of the help vectors
    /// (`crate::measure::correct_points::find_help_points`, 0x38a0b0).
    #[test]
    fn the_cases_of_two_circles_are_the_cases_of_the_help_vectors() {
        let g = globals();
        let tol = PointTolerances::of(&g);
        let (a, b) = (circle(0.0, 0.0, 1.0), circle(5.0, 0.0, 1.0));
        let (mut h1, mut h2) = (vector(1.0, 0.0), vector(4.0, 0.0));
        assert_eq!(find_help_points(&a, &b, 0x58, &mut h1, &mut h2, 4, &g, tol), 1);
        assert_eq!((base(&h1), base(&h2)), (Vec2::new(1.0, 0.0), Vec2::new(4.0, 0.0)));
        assert_eq!(find_help_points(&a, &b, 0x58, &mut h1, &mut h2, 5, &g, tol), 2);
        assert_eq!(base(&h1), Vec2::new(-1.0, 0.0));
        assert_eq!(find_help_points(&a, &b, 0x58, &mut h1, &mut h2, 7, &g, tol), 1);
        assert_eq!((base(&h1), base(&h2)), (Vec2::new(1.0, 0.0), Vec2::new(4.0, 0.0)));
    }

    /// The correction of a point and a circle with help vectors gives the results and the help points of the function
    /// of the help vectors (`crate::measure::correct_points::correct_dimension_points`, 0x38f3c0): the near side for
    /// the target 1, the far side of the case 6 with the sign −1 for the target −3, and 0 for the target 3. The
    /// distance with the correction for the target 3 measures the near side.
    #[test]
    fn the_correction_of_a_point_and_a_circle_is_the_correction_of_the_help_vectors() {
        use crate::model::kinds::ConstraintKind;
        let g = globals();
        let tol = PointTolerances::of(&g);
        let (p, c) = (point(2.0, 0.0), circle(0.0, 0.0, 1.0));
        let d = DimensionData::new(
            ConstraintKind::DISTANCE,
            true,
            3.0,
            0,
            None,
            Some((GeometryKind::POINT, GeometryKind::CIRCLE)),
        );
        let (mut h1, mut h2) = (vector(0.0, 0.0), vector(0.0, 0.0));
        let r = correct_dimension_points(&p, &c, &d, 1, 1.0, &mut h1, &mut h2, &g, tol);
        assert_eq!((r, base(&h2)), (1, Vec2::new(1.0, 0.0)));
        let r = correct_dimension_points(&p, &c, &d, 1, -3.0, &mut h1, &mut h2, &g, tol);
        assert_eq!((r, base(&h2)), (-1, Vec2::new(-1.0, 0.0)));
        let (mut h1, mut h2) = (vector(0.0, 0.0), vector(0.0, 0.0));
        let r = correct_dimension_points(&p, &c, &d, 1, 3.0, &mut h1, &mut h2, &g, tol);
        assert_eq!((r, base(&h2)), (0, Vec2::ZERO));
        let (ok, m, side, _) = dm_distance(&p, &c, &d, 1, true, 3.0, &g, tol, false);
        assert_eq!((ok, m, side), (true, 1.0, true));
    }
}
