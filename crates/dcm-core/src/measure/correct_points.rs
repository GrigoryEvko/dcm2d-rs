//! The correction of the dimension points of a constraint with a circle (task S.3, part c): the reference vector of
//! the help points, the test of the roots, the search of the help points, and `DCM2_dm_distance` for two ends with
//! no help point.
//!
//! `DCM2_correct_dimension_points` (0x38f3c0) finds the dimension points whose distance agrees with a target.
//! `find_help_points` (0x38a0b0) mirrors the help points through the centres of the circles, and
//! `DCM2_dm_equal_roots` (0x2b66d0) tells if the mirrored points agree with the root. The functions keep the
//! help vectors between the calls, as the original does.

use d3u::geom::Vec2;

use crate::branch::jbe;
use crate::construct::bond::BondGlobals;
use crate::construct::geometry::{BondGeometry, ViewContext};
use crate::measure::dimension_points::{
    HelpVector, get_dimension_points_with_tolerances, gm_near_point, help_point_available,
};
use crate::measure::help_root::{help_turning_point, measured_circle_root_with_help};
use crate::measure::roots::CircleRoot;
use crate::model::dimension::DimensionData;
use crate::model::help_parameter::HelpParameter;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::system::dynamic_root::dimension_root_changed;

/// The bit 0x2000 of the flag word +120 of the dimension data (the byte +121, bit 0x20): `DCM2_dm_residual_distance`
/// (0x395e70) keeps the root of the distance.
const DATA_NO_ROOT_CHANGE: u32 = 0x2000;

/// The type bits of the geometries with a radius: the circle (2) and the fixed-radius circle (12).
const RADIUS_TYPE_BITS: u32 = 0x404;

/// The type bits that stop the near-point test of `DCM2_correct_dimension_points` (0x38f3c0): the types 4, 5, 6, 16,
/// 18, and 19.
const NO_NEAR_POINT_BITS: u32 = 0xD_0070;

/// The bit of the dimension data flags (byte +122, 0x40) with which `DCM2_dm_distance` (0x395570) uses the help
/// points of the dimension data.
const DATA_HELP_POINTS: u32 = 0x40_0000;

/// The two tolerances of the dimension points.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct PointTolerances {
    /// L, the linear resolution of the manager globals of g1 (`[g1 + 16] + 88`)
    pub linear: f64,
    /// The linear accuracy of the g2 globals of g1 (`[g1 + 8] + 88`). `DCM2_dm_equal_roots` reads it as the second
    /// tolerance of `hp_ref_vector`. The original keeps one value for each partition. Measured with `gdb` in the probe
    /// of `k2c_under_defined` (node 13): 7.2164496600635175e-14 (5·E·6.5), but the one value of the port
    /// (`Globals::linear_accuracy`) is 4.44e-13 there. The tolerance changes a result only for help points nearer
    /// than this value (TODO(task S.3): the accuracy of the partition of g1).
    pub accuracy: f64,
    /// The byte +136 of the g2 globals of g1 ([`crate::system::Globals::prepare_undone`]). With it,
    /// `DCM2_dm_help_point` (0x38c5c0) reads `transform_from_start` also in the states 4, 5, 8, and 13
    /// ([`crate::measure::dimension_points::dm_help_point_with_byte`]).
    pub prepare_undone: bool,
    /// The option 17401 (`FCIRCLE_HELPPTS_55078`, default 1) of the turning point of two circles
    /// ([`crate::construct::bond::BondGlobals::circle_help_points`])
    pub circle_help_points: bool,
}

impl PointTolerances {
    /// The tolerances of the globals of a bond: L, the linear accuracy, the byte +136 of the g2 globals, and option
    /// 17401. O(1).
    #[must_use]
    pub const fn of(globals: &BondGlobals) -> Self {
        Self {
            linear: globals.linear,
            accuracy: globals.accuracy,
            prepare_undone: globals.prepare_undone,
            circle_help_points: globals.circle_help_points,
        }
    }
}

/// Return `true` if the geometry has a radius: a type bit of 0x404.
fn has_radius(g: &BondGeometry) -> bool {
    g.type_bit() & RADIUS_TYPE_BITS != 0
}

/// `DCM2_gm_has_two_sides(g)` (0x5c83c0): a type from 1 to 6, or from 18 to 21 (an unsigned compare). Thus a
/// fixed-radius circle (12) has no two sides. O(1).
#[must_use]
pub fn gm_has_two_sides(kind: GeometryKind) -> bool {
    let t = kind.0 as u32;
    if t > 6 { t.wrapping_sub(18) <= 3 } else { t != 0 }
}

/// The reference vector of two help points and two centres: `hp_ref_vector(a1, a2, a3, a4, t1, t2)` (0x2b5bf0). O(1).
///
/// The result is `D3U_normalise(a1 − a2)`. If t1 > |a1 − a2| and t1 > |a3 − a4|, the result is
/// `D3U_normalise(a1 − a3)`. Else, if t2 > |a1 − a2|, the result becomes `D3U_normalise(a3 − a4)`, and then
/// `D3U_normalise(a1 − a3)` if t2 > |a3 − a4|. Each compare is `comisd` with `ja`: a NaN gives `false`.
#[must_use]
pub fn hp_ref_vector(a1: Vec2, a2: Vec2, a3: Vec2, a4: Vec2, t1: f64, t2: f64) -> Vec2 {
    let mut r = (a1 - a2).normalised();
    let centres = if !jbe(t1, (a1 - a2).length()) && !jbe(t1, (a3 - a4).length()) {
        true
    } else if !jbe(t2, (a1 - a2).length()) {
        r = (a3 - a4).normalised();
        !jbe(t2, (a3 - a4).length())
    } else {
        false
    };
    if centres { (a1 - a3).normalised() } else { r }
}

/// Test the root of two help points: `DCM2_dm_equal_roots(h1, h2, c1, c2, root, mask, t1, t2)` (0x2b66d0). O(1).
///
/// The signs of `root` give the index `[s1 > 0] + 2·[s2 > 0] + 4·[s3 > 0]`. With the reference vector r of
/// [`hp_ref_vector`], each pair gives a code `8·[t1 > |v|] | [v·r > k]`: v = h1 − c1 and v = h2 − c2 with k = −t1,
/// and v = c1 − c2 with k = t1. The three codes make `x = code1 + 2·code2 + 64 + 4·code3`. The result is 0 if
/// `(index XOR x) AND mask` is 0. Else the function does the test again with −r: 1 if it agrees, else 2.
#[allow(clippy::too_many_arguments)]
#[must_use]
pub fn dm_equal_roots(h1: Vec2, h2: Vec2, c1: Vec2, c2: Vec2, root: i32, mask: i32, t1: f64, t2: f64) -> i32 {
    let [s1, s2, s3] = CircleRoot(root).signs();
    let index = i32::from(s1 > 0) + 2 * i32::from(s2 > 0) + 4 * i32::from(s3 > 0);
    let code = |r: Vec2| {
        let bit = |v: Vec2, k: f64| (8 * i32::from(!jbe(t1, v.length()))) | i32::from(!jbe(v.dot(r), k));
        bit(h1 - c1, -t1) + 2 * bit(h2 - c2, -t1) + 64 + 4 * bit(c1 - c2, t1)
    };
    let reference = hp_ref_vector(h1, h2, c1, c2, t1, t2);
    if (index ^ code(reference)) & mask == 0 {
        return 0;
    }
    if (index ^ code(-reference)) & mask == 0 { 1 } else { 2 }
}

/// Mirror a help vector through a centre: `new_vector(2.0·c − vector(true))`.
fn mirror(h: &mut HelpVector, c: Vec2, view: &ViewContext) {
    let v = c * 2.0 - h.vector(view.state, true);
    h.new_vector(v);
}

/// Search the help points of one case: `find_help_points(g1, g2, root, h1, h2, case)` (0x38a0b0, a `constprop`
/// with no dimension data). The result is 3 if the help points agree with the root, 2 if they agree with the
/// opposite reference vector, and 1 if they do not agree or the case does not apply. O(1).
///
/// Two ends with no radius give 3. Else c1 and c2 are the centres of the circles, or the help vectors of the ends
/// with no radius. The mask of [`dm_equal_roots`] has the bit 0 for a circle g1, the bit 1 for a circle g2, and the
/// bit 2 for the case 0. The cases mirror the help vectors through the centres (`new_vector(2c − h)`):
///
/// - 0 and 1: no mirror.
/// - 2: h1, if g1 is a circle and the root has the bit 0x08. 3: h2, if g2 is a circle and the root has the bit
///   0x10. 4: h1 and h2, if the two ends are circles and the root has the bits 0x18. If the test gives 2, the
///   function mirrors the same help vectors again.
/// - 5: h1, if g1 is a circle. 6: h2, if g2 is a circle. 7: h1, if the two ends are circles. These cases keep the
///   mirror: the loops of the callers go from case 1 to case 7 with the same help vectors.
#[allow(clippy::too_many_arguments)]
pub fn find_help_points(
    g1: &BondGeometry,
    g2: &BondGeometry,
    root: i32,
    h1: &mut HelpVector,
    h2: &mut HelpVector,
    case: i32,
    view: &ViewContext,
    tol: PointTolerances,
) -> i32 {
    let (first, second) = (has_radius(g1), has_radius(g2));
    if !(first || second) {
        return 3;
    }
    if case == 0 {
        return help_points_agree(
            g1,
            g2,
            root,
            h1.vector(view.state, true),
            h2.vector(view.state, true),
            view,
            tol,
        );
    }
    let mask = i32::from(first) + 2 * i32::from(second);
    let c1 = if first {
        g1.value(view)
    } else {
        h1.vector(view.state, true)
    };
    let c2 = if second {
        g2.value(view)
    } else {
        h2.vector(view.state, true)
    };
    let test = |h1: &HelpVector, h2: &HelpVector| {
        let (v1, v2) = (h1.vector(view.state, true), h2.vector(view.state, true));
        dm_equal_roots(v1, v2, c1, c2, root, mask, tol.linear, tol.accuracy)
    };
    let outcome = |e: i32| match e {
        0 => 3,
        1 => 2,
        _ => 1,
    };
    let (mirror_1, mirror_2, undo) = match case {
        1 => (false, false, false),
        2 if first && root & 0x08 != 0 => (true, false, true),
        3 if second && root & 0x10 != 0 => (false, true, true),
        4 if first && second && root & 0x18 == 0x18 => (true, true, true),
        5 if first => (true, false, false),
        6 if second => (false, true, false),
        7 if first && second => (true, false, false),
        _ => return 1,
    };
    if mirror_1 {
        mirror(h1, c1, view);
    }
    if mirror_2 {
        mirror(h2, c2, view);
    }
    let e = test(h1, h2);
    if undo && e == 2 {
        if mirror_1 {
            mirror(h1, c1, view);
        }
        if mirror_2 {
            mirror(h2, c2, view);
        }
    }
    outcome(e)
}

/// The case 0 of `find_help_points(g1, g2, root, h1, h2, 0)` (0x38a0b0) with the vectors `v1` and `v2` of the two help
/// points (`vector(true)`, which the original reads first): 3 if the help points agree with the root, 2 if they agree
/// with the opposite reference vector, else 1. The case 0 mirrors no help point. O(1).
///
/// Two ends with no radius give 3. Else c1 and c2 are the centres of the circles, or `v1` and `v2` for an end with
/// no radius, and the mask of [`dm_equal_roots`] is 4, plus 1 for a circle g1 and 2 for a circle g2.
#[must_use]
pub fn help_points_agree(
    g1: &BondGeometry,
    g2: &BondGeometry,
    root: i32,
    v1: Vec2,
    v2: Vec2,
    view: &ViewContext,
    tol: PointTolerances,
) -> i32 {
    let (first, second) = (has_radius(g1), has_radius(g2));
    if !(first || second) {
        return 3;
    }
    let mask = 4 + i32::from(first) + 2 * i32::from(second);
    let c1 = if first { g1.value(view) } else { v1 };
    let c2 = if second { g2.value(view) } else { v2 };
    match dm_equal_roots(v1, v2, c1, c2, root, mask, tol.linear, tol.accuracy) {
        0 => 3,
        1 => 2,
        _ => 1,
    }
}

/// The ends of a curve: `check_ends(g1, g2, target, h1, h2)` (0x389c80). The result is 0 or 1. O(1).
///
/// The result is 0 if |target| ≥ L (`comisd` with `jnb`: a NaN goes on), or if the two ends are not points. Then the
/// end that is not a point must be a curve with ends: the alias (slot 3) is 3, and `parametric_limits` (slot 66) gives
/// `true`. A point, a line, or a circle gives 0. An ellipse has the alias 3, but `DCM2_ellipse::parametric_limits`
/// (0x43c250) gives `false` with no extension (+472 and +480 null), thus the result is also 0. An offset of an ellipse
/// with no extension gives the limits of its base (`DCM2_offset_curve::parametric_limits`, 0x5d7e90), thus also 0.
///
/// # Panics
///
/// For an end that is not a point, a line, a circle, an ellipse, or an offset of an ellipse: the ends of a curve come
/// with task B.3.
#[must_use]
pub fn check_ends(g1: &BondGeometry, g2: &BondGeometry, target: f64, linear: f64) -> i32 {
    if target.abs() >= linear || (g1.kind != GeometryKind::POINT && g2.kind != GeometryKind::POINT) {
        return 0;
    }
    let end = if g2.kind == GeometryKind::POINT { g1 } else { g2 };
    assert!(
        matches!(
            end.kind,
            GeometryKind::POINT
                | GeometryKind::LINE
                | GeometryKind::CIRCLE
                | GeometryKind::FIXED_RADIUS_CIRCLE
                | GeometryKind::ELLIPSE
                | GeometryKind::OFFSET_ELLIPSE
        ),
        "the ends of a curve of the type {} in check_ends (0x389c80) come with task B.3",
        end.kind
    );
    0
}

/// Correct the dimension points for a target: `DCM2_correct_dimension_points(g1, g2, data, root, target, h1, h2)`
/// (0x38f3c0). The result is 0 if no dimension points agree with the target, else −1 or 1 (the sign of the
/// distance). O(1): at most seven calls of [`find_help_points`].
///
/// 1. [`get_dimension_points_with_tolerances`] gives w1 and w2 and the sign s (−1 for the result 2, else 1). A result
///    0 goes to step 4. If L > |s·|w1 − w2| − target|, h1 and h2 get w1 and w2. Measured in `x2_comsol_mirror` (step
///    93): the COINCIDENT of a point and a circle with a help point at the circle and the root 79 gives m = 0.0.
/// 2. Two ends with no radius: if L > |−s·|w1 − w2| − target|, h1 and h2 get w1 and w2 and the result is −s.
///    Circles: [`find_help_points`] with the cases 1 to 7 changes w1 and w2. A result 2 gives s = −1, and 3 gives
///    s = 1. If L > |s·|w1 − w2| − target|, h1 and h2 get w1 and w2.
/// 3. If L > |target| and no end has the type bits 0xD0070, the near points p and q of [`gm_near_point`] (if they
///    do not fail) give the result 1 if L > ||p − q| − target|. h1 and h2 get p and q (`new_vector`).
/// 4. Else the result of [`check_ends`].
///
/// Each compare with L is `comisd` with `ja`: a NaN does not agree.
///
/// # Panics
///
/// For the panics of [`get_dimension_points_with_tolerances`], [`gm_near_point`], and [`check_ends`].
#[allow(clippy::too_many_arguments)]
pub fn correct_dimension_points(
    g1: &BondGeometry,
    g2: &BondGeometry,
    data: &DimensionData,
    root: i32,
    target: f64,
    h1: &mut HelpVector,
    h2: &mut HelpVector,
    view: &ViewContext,
    tol: PointTolerances,
) -> i32 {
    let linear = tol.linear;
    let agrees = |e: f64| !jbe(linear, (e - target).abs());
    let length =
        |w1: &HelpVector, w2: &HelpVector| (w1.vector(view.state, true) - w2.vector(view.state, true)).length();
    let (mut w1, mut w2) = (HelpVector::default(), HelpVector::default());
    let points = get_dimension_points_with_tolerances(g1, g2, data, root, &mut w1, &mut w2, view, tol);
    if points == 0 {
        return check_ends(g1, g2, target, linear);
    }
    let mut sign = if points == 2 { -1 } else { 1 };
    let e = length(&w1, &w2) * f64::from(sign);
    if agrees(e) {
        (*h1, *h2) = (w1, w2);
        return sign;
    }
    if !(has_radius(g1) || has_radius(g2)) {
        if agrees(-e) {
            (*h1, *h2) = (w1, w2);
            return -sign;
        }
    } else {
        for case in 1..8 {
            match find_help_points(g1, g2, root, &mut w1, &mut w2, case, view, tol) {
                2 => sign = -1,
                3 => sign = 1,
                _ => continue,
            }
            if agrees(length(&w1, &w2) * f64::from(sign)) {
                (*h1, *h2) = (w1, w2);
                return sign;
            }
        }
    }
    let near = (g1.type_bit() | g2.type_bit()) & NO_NEAR_POINT_BITS == 0;
    if !jbe(linear, target.abs()) && near {
        let (p, q, failed) = gm_near_point(g2, g1, view, linear);
        if !failed && agrees((p - q).length()) {
            h1.new_vector(p);
            h2.new_vector(q);
            return 1;
        }
    }
    check_ends(g1, g2, target, linear)
}

/// The improved dimension points: `DCM2_get_improved_dimension_points(g1, g2, data, root, h1, h2)` (0x38ed50). O(1):
/// at most 15 calls of [`find_help_points`].
///
/// Two ends with no radius give [`get_dimension_points_with_tolerances`]. Else a result 0 or 3 of that function stays,
/// and a result 2 stays unless the two ends have no two sides ([`gm_has_two_sides`]) and the value of the data is
/// not negative. Then [`find_help_points`] with the cases 1 to 7 gives 3 at the first 3. If not, the cases 0 to 7
/// give 2 or 3 at the first 2 or 3, and else 1.
///
/// # Panics
///
/// For the panics of [`get_dimension_points_with_tolerances`].
#[allow(clippy::too_many_arguments)]
pub fn get_improved_dimension_points(
    g1: &BondGeometry,
    g2: &BondGeometry,
    data: &DimensionData,
    root: i32,
    h1: &mut HelpVector,
    h2: &mut HelpVector,
    view: &ViewContext,
    tol: PointTolerances,
) -> i32 {
    let points = get_dimension_points_with_tolerances(g1, g2, data, root, h1, h2, view, tol);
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
    if (1..8).any(|case| find_help_points(g1, g2, root, h1, h2, case, view, tol) == 3) {
        return 3;
    }
    for case in 0..8 {
        let r = find_help_points(g1, g2, root, h1, h2, case, view, tol);
        if r == 2 || r == 3 {
            return r;
        }
    }
    1
}

/// The dimension points of a constraint that is not solved: `failed_dimension_points(g1, g2, data, root, h1, h2)`
/// (0x38fd90), from `DCM2_dm_update_help_points` (0x395280) with a5 = `false`. The function writes h1 and h2 and
/// gives 0 for a failure, else 1 or 3. O(1): at most 7 calls of [`find_help_points`].
///
/// 1. If the manager globals byte +32 of g1 is set (0 in the port), or the two ends have no radius (the type bits
///    0x404), the result is [`get_dimension_points_with_tolerances`] (0x38dea0).
/// 2. T1 and T2 are `transform_from_start` (0x5b4a80) of g1 and g2: with the manager globals byte +33 clear, a copy
///    of the slot of the state. `DCM2_save_geometry_transforms` keeps the slots, and slot 38 of each geometry
///    (`apply_transform(set_inverse(T, E), false)`) moves it to its start position. The port moves two copies.
/// 3. r = [`get_dimension_points_with_tolerances`] of the moved geometries. A result 0 gives 0.
/// 4. v1 and v2 are new help points with `vector(true)` of h1 and h2 (slot 9 of a help vector is true). If r is not
///    3, [`find_help_points`] of the moved geometries with the cases 1 to 7 stops at the first result 3. Then h1 and
///    h2 get `vector(true)` of v1 and v2, and r counts as 3.
/// 5. The geometries go back to their slots. If T1 and T2 are the identity to E and Lg (`am_i_identity`), the result
///    is 3 if r counts as 3, else 1.
/// 6. Else h1 gets `apply(T1, vector(true), E)` and h2 gets `apply(T2, …)`, and the result is
///    [`get_dimension_points_with_tolerances`] of g1 and g2, with 1 for a result 2.
///
/// E is the double +104 of the manager globals ([`ViewContext::epsilon`]), and Lg is `tol.accuracy`.
///
/// Measured with `gdb` (a breakpoint on 0x38fd90, then `finish`, and the base vectors +64 of the help vectors at +16
/// of h1 and h2) in the generated models of the profile `cad` with the seeds 244, 4929, and 12935: a point and a
/// circle with the root 79. The result 3 and the bits of h1 and h2 agree with the port in each of the 14 compared calls, for
/// example h2 = `0x3ff9abef95136776 0x3ffbc7af4f46d8fc` in 244.
///
/// # Panics
///
/// For the panics of [`get_dimension_points_with_tolerances`] and [`find_help_points`].
#[allow(clippy::too_many_arguments)]
pub fn failed_dimension_points(
    g1: &BondGeometry,
    g2: &BondGeometry,
    data: &DimensionData,
    root: i32,
    h1: &mut HelpVector,
    h2: &mut HelpVector,
    view: &ViewContext,
    tol: PointTolerances,
) -> i32 {
    use crate::model::transform::Transform2d;
    if !(has_radius(g1) || has_radius(g2)) {
        return get_dimension_points_with_tolerances(g1, g2, data, root, h1, h2, view, tol);
    }
    let state = view.state;
    let from_start = [g1, g2].map(|g| g.slots.slots[state.slot()]);
    let back = from_start.map(|t| {
        let mut inverse = Transform2d::IDENTITY;
        inverse.set_inverse(&t, view.epsilon);
        inverse
    });
    let (mut s1, mut s2) = (*g1, *g2);
    s1.apply_transform(&back[0], view);
    s2.apply_transform(&back[1], view);
    let r = get_dimension_points_with_tolerances(&s1, &s2, data, root, h1, h2, view, tol);
    if r == 0 {
        return 0;
    }
    let mut three = r == 3;
    if !three {
        let (mut v1, mut v2) = (HelpVector::default(), HelpVector::default());
        v1.new_vector(h1.vector(state, true));
        v2.new_vector(h2.vector(state, true));
        if (1..8).any(|case| find_help_points(&s1, &s2, root, &mut v1, &mut v2, case, view, tol) == 3) {
            h1.new_vector(v1.vector(state, true));
            h2.new_vector(v2.vector(state, true));
            three = true;
        }
    }
    let identity = |t: &crate::model::transform::Transform2d| t.am_i_identity(view.epsilon, tol.accuracy);
    if identity(&from_start[0]) && identity(&from_start[1]) {
        return if three { 3 } else { 1 };
    }
    h1.new_vector(from_start[0].apply_with_tolerance(h1.vector(state, true), view.epsilon));
    h2.new_vector(from_start[1].apply_with_tolerance(h2.vector(state, true), view.epsilon));
    match get_dimension_points_with_tolerances(g1, g2, data, root, h1, h2, view, tol) {
        0 => 0,
        3 => 3,
        _ => 1,
    }
}

/// The distance of a constraint with a root other than 0 or a help point at an end: `DCM2_dm_distance(&m, g1, g2,
/// data, root, correct, target, h1, h2, null, false)` (0x395570). g1 is the geometry of end 0 and g2 the geometry of
/// end 1. The result is the flag of the original and m. O(1).
///
/// 0. With the readout bit of the data (byte +122, bit 0x40), the result is the readout branch
///    (`dm_distance_readout`, 0x395700), with no correction.
/// 1. With `correct`, [`correct_dimension_points`] for the target: a result other than 0 gives m = target.
/// 2. A COINCIDENT (6) or a TANGENT (7) uses [`get_dimension_points_with_tolerances`], each other type
///    [`get_improved_dimension_points`]. The result 2 gives m = −|w2 − w1|, 3 gives |w2 − w1|, 1 gives
///    −|w1 − w2|, and 0 gives the flag `false`.
///
/// Measured in `x2_comsol_params` (step 129): the DISTANCE between the point 9 and the circle 12 with a help vector at
/// end 1, the root 77, and no `correct`, gives the result 3 and m = |w2 − w1|.
///
/// # Panics
///
/// - For the root 0 with no help point (`n_help_points` is 0), and for two lines: `DCM2_m_1d` (task N.3).
/// - For the result 1 of a COINCIDENT (`DCM2_dm_point_solves_to_near_side` and `measured_circle_root`, task S.3).
/// - For the panics of the other functions.
#[allow(clippy::too_many_arguments)]
pub fn dm_distance(
    g1: &BondGeometry,
    g2: &BondGeometry,
    data: &DimensionData,
    root: i32,
    correct: bool,
    target: f64,
    view: &ViewContext,
    tol: PointTolerances,
) -> (bool, f64) {
    let (ok, m, _) = dm_distance_with_side(g1, g2, data, root, correct, target, view, tol, None);
    (ok, m)
}

/// Return `true` for an end that takes the ellipse path of `DCM2_dm_distance` (0x395570) in the port: an ellipse or an
/// offset of an ellipse. Each of the two has a help parameter at its end. O(1).
fn is_ellipse_end(kind: GeometryKind) -> bool {
    matches!(kind, GeometryKind::ELLIPSE | GeometryKind::OFFSET_ELLIPSE)
}

/// [`dm_distance`] with the globals of the bonds, which the correction of an ellipse end reads (the projection of
/// [`crate::construct::ellipse::point_ellipse_dm_distance`]). The other ends go to [`dm_distance`] with the view of
/// `globals`. O(1), plus the projection.
///
/// The root 0 with no help point, and two lines, take `DCM2_m_1d` first (the decompiled line 50 of 0x395570,
/// [`crate::measure::m_1d::dm_distance_m_1d`]). The CAD model of the seed 19959 (size 30) gets there with slot 107 of a
/// d node with a circle end and the root 0 in a drag.
///
/// # Panics
///
/// As [`dm_distance`] and [`crate::construct::ellipse::point_ellipse_dm_distance`].
#[allow(clippy::too_many_arguments)]
#[must_use]
pub fn dm_distance_with_globals(
    g1: &BondGeometry,
    g2: &BondGeometry,
    data: &DimensionData,
    root: i32,
    correct: bool,
    target: f64,
    globals: &BondGlobals,
    tol: PointTolerances,
) -> (bool, f64) {
    if crate::measure::m_1d::takes_m_1d(g1, g2, data, root) {
        return crate::measure::m_1d::dm_distance_m_1d(g1, g2, data, root, *globals);
    }
    if is_curve_pair(g1.kind, g2.kind) {
        assert!(
            data.flags & DATA_HELP_POINTS == 0,
            "the help points of the data in DCM2_dm_distance (0x395570) of two curves come with task G.7"
        );
        // `DCM2_correct_dimension_points` (0x38f3c0) with a result other than 0 gives m = target (the decompiled
        // lines 103 thru 109 of 0x395570).
        if correct
            && crate::construct::curve_pair::curves_correct_dimension_points(g1, g2, data, target, globals, tol.linear)
                != 0
        {
            return (true, target);
        }
        return crate::construct::curve_pair::curves_measured_distance(g1, g2, data, globals);
    }
    if is_ellipse_end(g1.kind) || is_ellipse_end(g2.kind) {
        return crate::construct::ellipse::point_ellipse_dm_distance_at(
            g1,
            g2,
            data,
            correct,
            target,
            globals,
            Some((root, tol)),
        );
    }
    if is_curve_end(g1.kind) || is_curve_end(g2.kind) {
        return curve_dm_distance(g1, g2, data, root, correct, target, globals, tol);
    }
    dm_distance(g1, g2, data, root, correct, target, &globals.view, tol)
}

/// Return `true` for two ends that take the path of two curves of [`dm_distance_with_globals`]
/// ([`crate::construct::curve_pair::curves_measured_distance`]): two curves with a help parameter, but not two
/// ellipses, which take the path of [`crate::construct::ellipse::point_ellipse_dm_distance`]. O(1).
fn is_curve_pair(k1: GeometryKind, k2: GeometryKind) -> bool {
    use crate::construct::curve_pair::is_help_parameter_curve;
    is_help_parameter_curve(k1)
        && is_help_parameter_curve(k2)
        && !(k1 == GeometryKind::ELLIPSE && k2 == GeometryKind::ELLIPSE)
}

/// Return `true` for an end that takes the curve path of [`dm_distance_with_globals`]: a spline, a conic, or a
/// parametric curve of the application, each with a help parameter at its end. O(1).
fn is_curve_end(kind: GeometryKind) -> bool {
    matches!(
        kind,
        GeometryKind::SPLINE | GeometryKind::CONIC | GeometryKind::PARAMETRIC
    )
}

/// `DCM2_dm_distance(&m, g1, g2, data, root, correct, target, null, null, null, false)` (0x395570) for a curve with a
/// help parameter (a spline, a conic, or a parametric curve) and a point or a line. The result is the flag and m. O(k)
/// in the iterations of the turning point.
///
/// The data has a help point, thus the root 0 does not go to `DCM2_m_1d`.
///
/// 1. With `correct`: a result other than 0 of `DCM2_correct_dimension_points` gives `true` and m = target.
/// 2. `DCM2_get_dimension_points` (for COINCIDENT and TANGENT), or `DCM2_get_improved_dimension_points` (the other
///    types, the same function for two ends with no radius) gives the help points h1 and h2 and a result r. With
///    w = |`h2.vector(true)` − `h1.vector(true)`|: r = 3 gives w, r = 2 and r = 1 give −w (the label 37 with no
///    circle), and r = 0 gives `false` and 0.0.
///
/// The port of the dimension points is in [`crate::construct::spline_root`]: a curve and a point, a point and a
/// curve, a spline and a line, a line and a spline, and a spline or a parametric curve and a circle in the two orders
/// ([`crate::construct::spline_root::curve_circle_dimension_points`], whose result is 3 or 0).
///
/// # Panics
///
/// For the help points of the data (the flag 0x40 of +122), for the other pairs of types (task B.3), and for the
/// panics of the dimension points and of [`curve_circle_correct_dimension_points`].
#[allow(clippy::too_many_arguments)]
fn curve_dm_distance(
    g1: &BondGeometry,
    g2: &BondGeometry,
    data: &DimensionData,
    root: i32,
    correct: bool,
    target: f64,
    globals: &BondGlobals,
    tol: PointTolerances,
) -> (bool, f64) {
    use crate::construct::spline_root as sr;
    assert!(
        data.flags & DATA_HELP_POINTS == 0,
        "the help points of the data in DCM2_dm_distance (0x395570) of a curve come with task B.3"
    );
    let ctx = &globals.view;
    let state = ctx.state;
    let (curve_point, point_curve, curve_line, line_curve) = (
        is_curve_end(g1.kind) && g2.kind == GeometryKind::POINT,
        g1.kind == GeometryKind::POINT && is_curve_end(g2.kind),
        is_curve_end(g1.kind) && g2.kind == GeometryKind::LINE,
        g1.kind == GeometryKind::LINE && is_curve_end(g2.kind),
    );
    let circle = |kind: GeometryKind| matches!(kind, GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE);
    let spline_or_parametric = |kind: GeometryKind| matches!(kind, GeometryKind::SPLINE | GeometryKind::PARAMETRIC);
    let circle_end = match (g1.kind, g2.kind) {
        (a, b) if spline_or_parametric(a) && circle(b) => Some(0),
        (a, b) if circle(a) && spline_or_parametric(b) => Some(1),
        _ => None,
    };
    if let Some(end) = circle_end {
        if correct && curve_circle_correct_dimension_points(g1, g2, data, end, root, target, globals, tol).0 != 0 {
            return (true, target);
        }
        let (curve, other) = if end == 0 { (g1, g2) } else { (g2, g1) };
        let (result, hs, hc) = sr::curve_circle_dimension_points(curve, other, data, end, globals, (root, tol));
        if result == 0 {
            return (false, 0.0);
        }
        let (on_curve, on_circle) = (sr::help_parameter_point(curve, &hs, ctx), hc.vector(state, true));
        let (w1, w2) = if end == 0 {
            (on_curve, on_circle)
        } else {
            (on_circle, on_curve)
        };
        // The result 2 (the case 2 of `DCM2_dm_distance`, decompiled lines 205 thru 214) gives −w.
        let w = (w2 - w1).length();
        return (true, if result == 2 { -w } else { w });
    }
    if !(curve_point || point_curve || curve_line || line_curve) {
        panic!(
            "DCM2_dm_distance (0x395570) of a help parameter of the types {} and {} comes with task B.3",
            g1.kind.0, g2.kind.0
        );
    }
    if correct {
        let (result, _) = if curve_point {
            sr::spline_point_correct_dimension_points(g1, g2, data, target, globals)
        } else if point_curve {
            sr::point_spline_correct_dimension_points(g1, g2, data, target, globals)
        } else if line_curve {
            sr::line_spline_correct_dimension_points(g1, g2, data, target, globals)
        } else {
            sr::spline_line_correct_dimension_points(g1, g2, data, target, globals)
        };
        if result != 0 {
            return (true, target);
        }
    }
    let (result, w1, w2) = if curve_point {
        let (r, h1, h2) = sr::spline_point_dimension_points(g1, g2, data, globals);
        (r, sr::help_parameter_point(g1, &h1, ctx), h2.vector(state, true))
    } else if point_curve {
        let (r, p, h2) = sr::point_spline_dimension_points(g1, g2, data, globals);
        (r, p, sr::help_parameter_point(g2, &h2, ctx))
    } else if line_curve {
        let (r, h1, h2) = sr::line_spline_dimension_points(g1, g2, data, globals);
        (r, h1.vector(state, true), sr::help_parameter_point(g2, &h2, ctx))
    } else {
        let (r, h1, h2) = sr::spline_line_dimension_points(g1, g2, data, globals);
        (r, sr::help_parameter_point(g1, &h1, ctx), h2.vector(state, true))
    };
    let w = (w2 - w1).length();
    match result {
        3 => (true, w),
        1 | 2 => (true, -w),
        _ => (false, 0.0),
    }
}

/// The steps 1 and 2 of `DCM2_correct_dimension_points(g1, g2, data, root, target, h1, h2)` (0x38f3c0) for a curve
/// (an ellipse, a spline, or a parametric curve) with a help parameter and a circle, after the dimension points. The
/// result is the sign −1 or 1 if the points agree with `target`, else `None`. O(1), plus at most seven calls of
/// [`find_help_points`].
///
/// 1. `points` is the result of `DCM2_get_dimension_points`, and w1 and w2 are the points of the two ends. The result
///    0 gives `None`. The sign s is −1 for the result 2, else 1. If L > |s·|w1 − w2| − target|, the result is s.
/// 2. The circle has a radius (the type bits 0x404), thus `find_help_points` with the cases 1 thru 7 changes the help
///    vectors h1 and h2 of w1 and w2 (only the help vector of the circle can get a mirror). A result 2 gives s = −1,
///    and 3 gives s = 1, and the other results go to the next case. If L > |s·|h1 − h2| − target| with the new points,
///    the result is s.
///
/// Each compare with L is `comisd` with `ja`: a NaN does not agree.
#[allow(clippy::too_many_arguments)]
pub(crate) fn correct_circle_dimension_points(
    g1: &BondGeometry,
    g2: &BondGeometry,
    root: i32,
    points: i32,
    w1: Vec2,
    w2: Vec2,
    target: f64,
    view: &ViewContext,
    tol: PointTolerances,
) -> Option<i32> {
    let agrees = |e: f64| !jbe(tol.linear, (e - target).abs());
    if points == 0 {
        return None;
    }
    let mut sign = if points == 2 { -1 } else { 1 };
    if agrees((w1 - w2).length() * f64::from(sign)) {
        return Some(sign);
    }
    let (mut h1, mut h2) = (HelpVector::default(), HelpVector::default());
    h1.new_vector(w1);
    h2.new_vector(w2);
    for case in 1..8 {
        match find_help_points(g1, g2, root, &mut h1, &mut h2, case, view, tol) {
            2 => sign = -1,
            3 => sign = 1,
            _ => continue,
        }
        let length = (h1.vector(view.state, true) - h2.vector(view.state, true)).length();
        if agrees(length * f64::from(sign)) {
            return Some(sign);
        }
    }
    None
}

/// `DCM2_correct_dimension_points(g1, g2, data, root, target, h1, h2)` (0x38f3c0) of a spline or a parametric curve
/// with a help parameter and a circle, `end` the index of the curve. The result is the result of the original and the
/// help parameter of the curve end (of the dimension points, which `find_help_points` does not change). O(k) in the
/// iterations of the solve, plus [`correct_circle_dimension_points`].
///
/// The steps 1 and 2 of [`correct_circle_dimension_points`] with the points of
/// [`crate::construct::spline_root::curve_circle_dimension_points`]. The type bit of a spline (0x20) or of a
/// parametric curve (0x10) is in the mask 0xD0070, thus the near points of the step 3 do not occur, and the step 4 is
/// `check_ends` (0x389c80), which gives 0 for two ends that are not points.
///
/// # Panics
///
/// For the panics of `curve_circle_dimension_points` and [`find_help_points`].
#[allow(clippy::too_many_arguments)]
pub(crate) fn curve_circle_correct_dimension_points(
    g1: &BondGeometry,
    g2: &BondGeometry,
    data: &DimensionData,
    end: usize,
    root: i32,
    target: f64,
    globals: &BondGlobals,
    tol: PointTolerances,
) -> (i32, HelpParameter) {
    use crate::construct::spline_root as sr;
    let ctx = &globals.view;
    let (curve, other) = if end == 0 { (g1, g2) } else { (g2, g1) };
    let (result, hs, hc) = sr::curve_circle_dimension_points(curve, other, data, end, globals, (root, tol));
    if result == 0 {
        return (check_ends(g1, g2, target, tol.linear), hs);
    }
    let (on_curve, on_circle) = (sr::help_parameter_point(curve, &hs, ctx), hc.vector(ctx.state, true));
    let (w1, w2) = if end == 0 {
        (on_curve, on_circle)
    } else {
        (on_circle, on_curve)
    };
    let r = correct_circle_dimension_points(g1, g2, root, result, w1, w2, target, ctx, tol)
        .unwrap_or_else(|| check_ends(g1, g2, target, tol.linear));
    (r, hs)
}

/// `DCM2_correct_dimension_points(g1, g2, data, root, target, h1, h2)` (0x38f3c0) for an end with a help parameter (an
/// ellipse, an offset ellipse, a spline, a conic, or a parametric curve), with the globals of the bond. The result is
/// the result of the original, or `None` for two ends with no help parameter, which take [`correct_dimension_points`]
/// with help vectors. O(k) in the iterations of the projection or of the solve.
///
/// - An ellipse end: [`crate::construct::ellipse::point_ellipse_correct_dimension_points_at`] with the circle root.
/// - A spline or a parametric curve and a circle: [`curve_circle_correct_dimension_points`].
/// - A curve and a point or a line: the corrections of [`crate::construct::spline_root`].
///
/// # Panics
///
/// For a curve and a geometry of another type (task B.3), and for the panics of the corrections.
#[allow(clippy::too_many_arguments)]
pub(crate) fn parameter_correct_dimension_points(
    g1: &BondGeometry,
    g2: &BondGeometry,
    data: &DimensionData,
    root: i32,
    target: f64,
    globals: &BondGlobals,
    tol: PointTolerances,
) -> Option<i32> {
    use crate::construct::spline_root as sr;
    if is_ellipse_end(g1.kind) || is_ellipse_end(g2.kind) {
        let r = crate::construct::ellipse::point_ellipse_correct_dimension_points_at(
            g1,
            g2,
            data,
            target,
            globals,
            Some((root, tol)),
        );
        return Some(r.0);
    }
    let (c1, c2) = (is_curve_end(g1.kind), is_curve_end(g2.kind));
    if !(c1 || c2) {
        return None;
    }
    let (curve, other) = if c1 { (g1, g2) } else { (g2, g1) };
    let circle_pair = matches!(curve.kind, GeometryKind::SPLINE | GeometryKind::PARAMETRIC)
        && matches!(other.kind, GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE);
    let r = if circle_pair {
        curve_circle_correct_dimension_points(g1, g2, data, usize::from(!c1), root, target, globals, tol).0
    } else if c1 && g2.kind == GeometryKind::POINT {
        sr::spline_point_correct_dimension_points(g1, g2, data, target, globals).0
    } else if c2 && g1.kind == GeometryKind::POINT {
        sr::point_spline_correct_dimension_points(g1, g2, data, target, globals).0
    } else if c2 && g1.kind == GeometryKind::LINE {
        sr::line_spline_correct_dimension_points(g1, g2, data, target, globals).0
    } else if c1 && g2.kind == GeometryKind::LINE {
        sr::spline_line_correct_dimension_points(g1, g2, data, target, globals).0
    } else {
        panic!(
            "DCM2_correct_dimension_points (0x38f3c0) of a help parameter of the types {} and {} comes with task B.3",
            g1.kind.0, g2.kind.0
        )
    };
    Some(r)
}

/// [`dm_distance`] with the last two arguments of the original: `DCM2_dm_distance(&m, g1, g2, data, root, correct,
/// target, null, null, &side, localising)` (0x395570). `localising` is `None` for a null `side` and the argument
/// `false`. The result is the flag, m, and `side`. O(1).
///
/// `side` starts as `true`. The result 2 of the dimension points and the result 1 (LABEL_37) make it `false`. For the
/// result 1 with `localising`, m is −|w2 − w1| for each type, and the near side of a COINCIDENT does not apply.
///
/// # Panics
///
/// For an ellipse with `localising` (the port of the ellipse path does not give `side`), and for the panics of
/// [`dm_distance`].
#[allow(clippy::too_many_arguments)]
pub fn dm_distance_with_side(
    g1: &BondGeometry,
    g2: &BondGeometry,
    data: &DimensionData,
    root: i32,
    correct: bool,
    target: f64,
    view: &ViewContext,
    tol: PointTolerances,
    localising: Option<bool>,
) -> (bool, f64, bool) {
    if is_ellipse_end(g1.kind) || is_ellipse_end(g2.kind) {
        assert!(
            localising.is_none(),
            "the side flag of DCM2_dm_distance (0x395570) for an ellipse comes with task B.3"
        );
        assert!(
            !correct,
            "DCM2_dm_distance (0x395570) of an ellipse with the correction reads the globals of the projection: use \
             dm_distance_with_globals"
        );
        let (ok, m) = crate::construct::ellipse::point_ellipse_measured_distance(g1, g2, data, view, None);
        return (ok, m, true);
    }
    dm_distance_points(
        g1,
        g2,
        data,
        root,
        correct,
        target,
        view,
        tol,
        localising.unwrap_or(false),
    )
}

/// The help-point distance of a residual: `DCM2_dm_residual_distance(&m, g1, g2, data, root, &side, localising)`
/// (0x395e70). The result is the flag, m, and `side`. O(1).
///
/// 1. The test of the sides: g1 has a radius (the type bits 0x404) and g2 has two sides ([`gm_has_two_sides`]), or
///    g2 has a radius and g1 has two sides. Else the result is `DCM2_dm_distance(&m, g1, g2, data, root, false, 0.0,
///    null, null, &side, localising)` ([`dm_distance_with_side`]).
/// 2. Else each end with a radius must have a help point in the data (`help_point_available`). If an end has none,
///    the result is the same `DCM2_dm_distance`.
/// 3. Else, if `DCM2_gm_is_outside_circle(g1, g2, h1, h2)` ([`gm_is_outside_circle`]) is false, the result is the
///    same `DCM2_dm_distance`. The bit 0x2000 of the flag word +120 of the data, or a root that did not change
///    (`DCM2_dimension_root_changed(g1, g2, data, 1)`), also gives that result.
/// 4. Else the signs of the root (`DCM2_dm_circle_signs`) change: s1 for an end g1 with a radius, s2 for an end g2
///    with a radius. `DCM2_dm_build_circle_root(!min, s1, s2, s3)` gives the root ρ′, with `min` the result of
///    `DCM2_dm_is_min_dist_root(root)`. Then `DCM2_dm_distance` with ρ′. `side` becomes `false`, and a result `true`
///    negates m.
///
/// The help objects of the original (the help parameter of an ellipse end, and the help points of the data for the
/// ends with a radius) go only to `DCM2_gm_is_outside_circle`.
///
/// # Panics
///
/// For the panics of [`gm_is_outside_circle`], `dimension_root_changed`, and [`dm_distance_with_side`].
#[allow(clippy::too_many_arguments)]
#[must_use]
pub fn dm_residual_distance(
    g1: &BondGeometry,
    g2: &BondGeometry,
    data: &DimensionData,
    root: i32,
    globals: BondGlobals,
    tol: PointTolerances,
    localising: bool,
) -> (bool, f64, bool) {
    let view = &globals.view;
    let plain = || dm_distance_with_side(g1, g2, data, root, false, 0.0, view, tol, Some(localising));
    let sides = (has_radius(g1) && gm_has_two_sides(g2.kind)) || (has_radius(g2) && gm_has_two_sides(g1.kind));
    // `help_point_available(g)` asks `enquire_help_point(g)` (0x382d00), which finds the end whose geometry is g: the
    // end 0 for g1 and the end 1 for g2.
    let available =
        |g: &BondGeometry, i: usize| !has_radius(g) || (help_point_available(data, g.kind) && data.help_points[i]);
    // `DCM2_dimension_data::help_vector(g)` (0x3862f0): `vector(true)` of the help object of the end, or (0, 0).
    let help = |g: &BondGeometry, i: usize| {
        let mut h = HelpVector::default();
        if has_radius(g) {
            h.new_vector(data.vectors[i].map_or(Vec2::ZERO, |end| end.vector(view.state, true)));
        }
        h
    };
    let outside = sides
        && available(g1, 0)
        && available(g2, 1)
        && gm_is_outside_circle(g1, g2, &help(g1, 0), &help(g2, 1), view, tol);
    if !outside {
        return plain();
    }
    if data.flags & DATA_NO_ROOT_CHANGE != 0 || !dimension_root_changed(g1, g2, data, 1, globals) {
        return plain();
    }
    let [mut s1, mut s2, s3] = CircleRoot(root).signs();
    if has_radius(g1) {
        s1 = -s1;
    }
    if has_radius(g2) {
        s2 = -s2;
    }
    let changed = CircleRoot::build(!CircleRoot(root).is_minimum_distance(), s1, s2, s3);
    let (ok, m, _) = dm_distance_with_side(g1, g2, data, changed.0, false, 0.0, view, tol, Some(localising));
    (ok, if ok { -m } else { m }, false)
}

/// `DCM2_gm_is_outside_circle(g1, g2, h1, h2)` (0x5cf6b0): `true` if the other geometry is farther than r − L from
/// the centre of the circle. The circle is g1 if g1 has a radius (the type bits 0x404), else g2. O(1).
///
/// With c the centre (slot 53) and r the radius (slot 54) of the circle, and L the linear resolution (+88 of the
/// globals of g1):
///
/// - An other geometry with the alias 1 (a line): |p − c| > r − L, with p the projection of c onto the line
///   (`DCM2_ln_projected_point`).
/// - No geometry with a radius: `false`.
/// - An other geometry with a radius: `circle_turning_point(circle, hc, other, ho, out_c, out_o, null)` (0x5ce3b0,
///   the two-circle case of `help_turning_point` with the option 17401 of `tol`) writes the turning points into two
///   new help points. With q = `out_o.vector(true)`, the result is |q − c| > r − L. The centre and the radius are
///   read again after the turning point.
/// - An other geometry with no radius and no alias 1 or 3: `false`.
///
/// `h1` and `h2` are the help points of g1 and g2. Only the two-circle case reads them.
///
/// # Panics
///
/// For an other geometry with the alias 3 (`DCM2_parametric_projected_point` from the help parameter, task B.3), and
/// for two concentric circles (the turning point at 0x5ce6eb, task G.7).
#[must_use]
pub fn gm_is_outside_circle(
    g1: &BondGeometry,
    g2: &BondGeometry,
    h1: &HelpVector,
    h2: &HelpVector,
    view: &ViewContext,
    tol: PointTolerances,
) -> bool {
    let linear = tol.linear;
    let (circle, hc, other, ho) = if has_radius(g1) {
        (g1, h1, g2, h2)
    } else if has_radius(g2) {
        (g2, h2, g1, h1)
    } else {
        return false;
    };
    match other.kind.class_alias() {
        GeometryKind::LINE => {
            let r = circle.radius(view);
            let c = circle.value(view);
            let p = crate::system::compute::ln_projected_point(c, other, view);
            (p - c).length() > r - linear
        }
        GeometryKind::ELLIPSE => {
            panic!("DCM2_parametric_projected_point of DCM2_gm_is_outside_circle (0x5cf6b0) comes with task B.3")
        }
        _ if has_radius(other) => {
            let (mut out_c, mut out_o) = (HelpVector::default(), HelpVector::default());
            help_turning_point(
                circle,
                hc,
                other,
                ho,
                &mut out_c,
                &mut out_o,
                view,
                linear,
                tol.circle_help_points,
            );
            let c = circle.value(view);
            let q = out_o.vector(view.state, true);
            (q - c).length() > circle.radius(view) - linear
        }
        _ => false,
    }
}

/// The path of [`dm_distance_with_side`] for the geometries that are not an ellipse. O(1).
#[allow(clippy::too_many_arguments)]
fn dm_distance_points(
    g1: &BondGeometry,
    g2: &BondGeometry,
    data: &DimensionData,
    root: i32,
    correct: bool,
    target: f64,
    view: &ViewContext,
    tol: PointTolerances,
    localising: bool,
) -> (bool, f64, bool) {
    let (ok, m, side, _) = dm_distance_points_vectors(g1, g2, data, root, correct, target, view, tol, localising);
    (ok, m, side)
}

/// [`dm_distance_points`] with the vectors `h1.vector(true)` and `h2.vector(true)` of the two help points that
/// `DCM2_dm_distance` (0x395570) copies into its arguments a8 and a9 at its end (`LABEL_14`), or `None` for the readout
/// branch with no dimension points (the help points stay new). O(1).
#[allow(clippy::too_many_arguments)]
fn dm_distance_points_vectors(
    g1: &BondGeometry,
    g2: &BondGeometry,
    data: &DimensionData,
    root: i32,
    correct: bool,
    target: f64,
    view: &ViewContext,
    tol: PointTolerances,
    localising: bool,
) -> (bool, f64, bool, Option<[Vec2; 2]>) {
    let lines = g1.kind == GeometryKind::LINE && g2.kind == GeometryKind::LINE;
    let no_help_points = !data.help_points[0] && !data.help_points[1];
    assert!(
        !((root == 0 && no_help_points) || lines),
        "DCM2_m_1d of DCM2_dm_distance (0x395570) for the root 0 or two lines comes with task N.3"
    );
    if data.flags & DATA_HELP_POINTS != 0 {
        let (ok, m, vectors) = dm_distance_readout(g1, g2, data, root, view, tol);
        return (ok, m, true, vectors);
    }
    let (mut w1, mut w2) = (HelpVector::default(), HelpVector::default());
    if correct && correct_dimension_points(g1, g2, data, root, target, &mut w1, &mut w2, view, tol) != 0 {
        let vectors = [w1.vector(view.state, true), w2.vector(view.state, true)];
        return (true, target, true, Some(vectors));
    }
    let plain = matches!(data.kind, ConstraintKind::COINCIDENT | ConstraintKind::TANGENT);
    let points = if plain {
        get_dimension_points_with_tolerances(g1, g2, data, root, &mut w1, &mut w2, view, tol)
    } else {
        get_improved_dimension_points(g1, g2, data, root, &mut w1, &mut w2, view, tol)
    };
    let (v1, v2) = (w1.vector(view.state, true), w2.vector(view.state, true));
    let (ok, m, side) = match points {
        2 => (true, -(v2 - v1).length(), false),
        3 => (true, (v2 - v1).length(), true),
        1 if localising => (true, -(v2 - v1).length(), false),
        1 if coincident_near_side(g1, g2, data, root) => (
            true,
            coincident_near_side_distance(g1, g2, data, root, view, tol, v1, v2),
            false,
        ),
        1 => (true, -(v1 - v2).length(), false),
        _ => (false, 0.0, true),
    };
    (ok, m, side, Some([v1, v2]))
}

/// [`dm_distance_with_globals`] for a caller that reads the help points of the measure: the flag, m, and the vectors
/// `h1.vector(true)` and `h2.vector(true)` of the two help points that `DCM2_dm_distance` (0x395570) copies into its
/// arguments a8 and a9 (refer to `dm_distance_points_vectors`). O(1), plus the projection.
///
/// The vectors are `None` for the paths whose help points the port does not keep: `DCM2_m_1d` (its help points come
/// from `DCM2_dm_best_dimension_points`, 0x390540), an ellipse end, and a curve end.
///
/// # Panics
///
/// As [`dm_distance_with_globals`].
#[allow(clippy::too_many_arguments)]
#[must_use]
pub fn dm_distance_with_vectors(
    g1: &BondGeometry,
    g2: &BondGeometry,
    data: &DimensionData,
    root: i32,
    correct: bool,
    target: f64,
    globals: &BondGlobals,
    tol: PointTolerances,
) -> (bool, f64, Option<[Vec2; 2]>) {
    let m_1d = crate::measure::m_1d::takes_m_1d(g1, g2, data, root);
    let curves = [g1.kind, g2.kind].iter().any(|&k| is_ellipse_end(k) || is_curve_end(k));
    if m_1d || curves {
        let (ok, m) = dm_distance_with_globals(g1, g2, data, root, correct, target, globals, tol);
        return (ok, m, None);
    }
    let (ok, m, _, vectors) =
        dm_distance_points_vectors(g1, g2, data, root, correct, target, &globals.view, tol, false);
    (ok, m, vectors)
}

/// The test of LABEL_37 and LABEL_43 of `DCM2_dm_distance` (0x395570) for the result 1 of the dimension points: `true`
/// if the function measures the root again with `measured_circle_root(data, g1, g2, false)` (0x2b7070). O(1).
///
/// With F the flag word of the data (+120): a g1 with a radius (the type bits 0x404) and the bit 0x20000 of F with no
/// bit 0x80000, or a g1 with no radius and the bit 0x40000 with no bit 0x100000, gives `false`. Else the tests of
/// LABEL_43: no bit of 0xE000 in F, a radius on one end, a point (type 0) on one end, and a COINCIDENT. Then
/// `DCM2_dm_point_solves_to_near_side(root, g1 has a radius)` (0x2b6e70) and `DCM2_dm_circle_side(root, g1, g2)`
/// (0x2b69f0) must give `true` and 2.
fn coincident_near_side(g1: &BondGeometry, g2: &BondGeometry, data: &DimensionData, root: i32) -> bool {
    let f = data.flags;
    let radius1 = g1.type_bit() & RADIUS_TYPE_BITS != 0;
    let skip = if radius1 {
        f & 0x2_0000 != 0 && f & 0x8_0000 == 0
    } else {
        f & 0x4_0000 != 0 && f & 0x10_0000 == 0
    };
    let label_43 = f & 0xE000 == 0
        && (g1.type_bit() | g2.type_bit()) & RADIUS_TYPE_BITS != 0
        && (g1.kind == GeometryKind::POINT || g2.kind == GeometryKind::POINT)
        && data.kind == ConstraintKind::COINCIDENT;
    !skip && label_43 && point_solves_to_near_side(root, radius1) && dm_circle_side(root, g1.kind, g2.kind) == 2
}

/// m of the result 1 of `DCM2_dm_distance` (0x395570) for a COINCIDENT on the near side ([`coincident_near_side`]),
/// with the vectors `v1` and `v2` of the dimension points. O(1).
///
/// `measured_circle_root(data, g1, g2, false)` ([`measured_circle_root_with_help`]) gives a root. If
/// `DCM2_dm_point_solves_to_near_side(root, g1 has a radius)` is `false`, two new help points of g1 and g2 go to
/// `DCM2_get_improved_dimension_points`, and m = |h1 − h2|, negative unless that result is 3. Else m = −|v1 − v2|.
/// The globals of the measure are L, Lg, and the option 17401 of `tol`, and A and E of `view`.
///
/// Measured with `gdb` in the generated CAD model of the seed 8322: the original calls `measured_circle_root` 105
/// times, and `DCM2_dm_circle_side` gives 2 in 41 calls (a point and a circle with a help point at the end of the
/// circle, the root 0x4f).
///
/// # Panics
///
/// For a geometry with no cache: the order of its reads in `measured_circle_root` is not measured (task S.3).
#[allow(clippy::too_many_arguments)]
fn coincident_near_side_distance(
    g1: &BondGeometry,
    g2: &BondGeometry,
    data: &DimensionData,
    root: i32,
    view: &ViewContext,
    tol: PointTolerances,
    v1: Vec2,
    v2: Vec2,
) -> f64 {
    assert!(
        g1.frustum.is_none() && g2.frustum.is_none(),
        "measured_circle_root (0x2b7070) of a geometry with no cache on the near side of a COINCIDENT in \
         DCM2_dm_distance (0x395570) comes with task S.3"
    );
    let globals = BondGlobals {
        linear: tol.linear,
        angular: view.angular,
        epsilon: view.epsilon,
        accuracy: tol.accuracy,
        best_code: false,
        root_writes: false,
        view: *view,
        correct_s_indices: false,
        minimize_help_parameter_change: false,
        circle_help_points: tol.circle_help_points,
        prepare_undone: tol.prepare_undone,
    };
    let measured = measured_circle_root_with_help(g1, g2, data, false, &globals);
    if point_solves_to_near_side(measured.0, has_radius(g1)) {
        return -(v1 - v2).length();
    }
    let (mut h1, mut h2) = (HelpVector::default(), HelpVector::default());
    let points = get_improved_dimension_points(g1, g2, data, root, &mut h1, &mut h2, view, tol);
    let d = (h1.vector(view.state, true) - h2.vector(view.state, true)).length();
    if points == 3 { d } else { -d }
}

/// `DCM2_dm_point_solves_to_near_side(root, first)` (0x2b6e70): `true` for a root with no bit 0x40. Else the sign
/// of the bit 4 must agree with the sign of the bit 0 (for `first`, with the opposite sign) or of the bit 1. O(1).
fn point_solves_to_near_side(root: i32, first: bool) -> bool {
    if root & 0x40 == 0 {
        return true;
    }
    let sign = if root & 4 == 0 { -1 } else { 1 };
    if first {
        (if root & 1 == 0 { 1 } else { -1 }) == sign
    } else {
        (if root & 2 == 0 { -1 } else { 1 }) == sign
    }
}

/// `DCM2_dm_circle_side(root, g1, g2)` (0x2b69f0) of the types of the two geometries: 4 for two circles (the types 2
/// and 12), 0 for no circle. Else with the bit 0x40 of the root, the bits 0, 1, and 2 select 1, 2, or 3. Else the root
/// selects the side. O(1).
fn dm_circle_side(root: i32, k1: GeometryKind, k2: GeometryKind) -> i32 {
    let circle = |k: GeometryKind| k.0 == 2 || k.0 == 12;
    let (mut c1, c2) = (circle(k1), circle(k2));
    if c1 && c2 {
        return 4;
    }
    if !c1 && !c2 {
        return 0;
    }
    if root & 0x40 != 0 {
        if root & 1 == 0 {
            c1 = false;
        }
        if c1 || (c2 && root & 2 == 0) {
            return 1;
        }
        return i32::from(root & 4 == 0) + 2;
    }
    match root {
        2 | 8 => 1,
        3 => 2 - i32::from(c2),
        4 => 2 - i32::from(c1),
        5 => {
            if c1 {
                1
            } else {
                3
            }
        }
        6 => {
            if c2 {
                1
            } else {
                3
            }
        }
        7 => 3,
        _ => 2,
    }
}

/// The readout branch of `DCM2_dm_distance` (0x395700 thru 0x395824): the dimension data has the bit 0x400000 (byte
/// +122, bit 0x40), which `DCM2_d_node::make_readout` (0x413620) sets for the d node of a public variable. The result
/// is the flag of the original, m, and the vectors of h1 and h2. O(1).
///
/// 1. n and the vectors of h1 and h2 come from [`readout_dimension_points`], for each constraint type. The result 0
///    gives the flag `false`, m = 0.0, and no vectors (the help points stay new).
/// 2. m = (2·(n ≠ 2) − 1) · |h2.vector(true) − h1.vector(true)|, with `cvtsi2sd` and `mulsd`. Thus only the result 2
///    gives a negative m, and the results 1 and 3 give a positive m.
///
/// A caller with help points (a8 and a9 are not null, for example `measure_undirected_distance` at 0x40a3b3) gets h1
/// and h2 at the label 14: refer to [`dm_distance_with_vectors`].
///
/// Measured with `gdb` in `x2_comsol_params` (step 130): the DISTANCE 47 of the point 9 and the circle 12, with the root
/// 77, gives n = 3 and m = 0x3ffafbcfc0ffb4de at the abort count 404 (the call from slot 92 at 0x40a199, with null
/// help points), then 0x3ffb024040d43215 at the counts 451 and 467.
fn dm_distance_readout(
    g1: &BondGeometry,
    g2: &BondGeometry,
    data: &DimensionData,
    root: i32,
    view: &ViewContext,
    tol: PointTolerances,
) -> (bool, f64, Option<[Vec2; 2]>) {
    let Some((n, [p1, p2])) = readout_dimension_points(g1, g2, data, root, view, tol) else {
        return (false, 0.0, None);
    };
    let sign = 2 * i32::from(n != 2) - 1;
    (true, f64::from(sign) * (p2 - p1).length(), Some([p1, p2]))
}

/// The dimension points of a d node with the readout bit 0x400000 of the data (byte +122, bit 0x40): the common part
/// of the readout branches of `DCM2_dm_distance` (0x395700 thru 0x395824) and of `DCM2_dm_update_help_points`
/// (0x395280, the decompiled lines 33 to 57). The result is n and the vectors `h1.vector(true)` and `h2.vector(true)`,
/// or `None` for n = 0. O(1).
///
/// 1. h1 and h2 are new help points of g1 and g2 (`DCM2_help_point(g, unmapped)`, 0x61c740). The temporary help
///    points t1 and t2 get the flag of slot 11 (`unmapped`) of the help objects of h1 and h2. That flag changes only a
///    help parameter, thus t1 and t2 are new help vectors.
/// 2. n = `DCM2_get_dimension_points(g1, g2, data, root, t1, t2)` (0x38dea0), with no correction
///    ([`get_dimension_points_with_tolerances`]).
/// 3. `new_value` (0x619ad0) writes `t1.vector(true)` into the base of h1 and `t2.vector(true)` into the base of h2.
pub fn readout_dimension_points(
    g1: &BondGeometry,
    g2: &BondGeometry,
    data: &DimensionData,
    root: i32,
    view: &ViewContext,
    tol: PointTolerances,
) -> Option<(i32, [Vec2; 2])> {
    let (mut t1, mut t2) = (HelpVector::default(), HelpVector::default());
    let n = get_dimension_points_with_tolerances(g1, g2, data, root, &mut t1, &mut t2, view, tol);
    if n == 0 {
        return None;
    }
    let (mut h1, mut h2) = (HelpVector::default(), HelpVector::default());
    h1.new_vector(t1.vector(view.state, true));
    h2.new_vector(t2.vector(view.state, true));
    Some((n, [h1.vector(view.state, true), h2.vector(view.state, true)]))
}

#[cfg(test)]
mod tests;
