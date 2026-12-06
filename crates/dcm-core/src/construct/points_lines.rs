//! The root functions and the constructions of points and lines (notes sections 54 to 56, 102.3, and 105.4).
//!
//! The original keeps these functions in the unit `transcal.cpp`. A root function `DCM2_r_*` measures the
//! configuration and stores a root. A construction `DCM2_t_*` adds a translation or a rotation to a transform,
//! and returns [`TStatus::Exact`] when it succeeds.
//!
//! A circle has the alias of a point (0). Thus the point functions also move circles, and they have branches
//! for the radius. The branches that read the help points of a dimension end panic: they come with task G.7.
//!
//! The vector operators of the original (`D3U_vec2`, 0xb5f0a0 thru 0xb5f240) work on each component with one
//! exact operation. The cross product `a × b` is `a.x·b.y − a.y·b.x`, and the dot product is `a.x·b.x + a.y·b.y`.
//!
//! The functions of one bond are in this module. The functions of two bonds are in [`two_bonds`].

// The code keeps the operand order of the original, for example `theta + TAU`.
#![allow(clippy::assign_op_pattern)]

pub mod pp_lpa;
pub mod pp_papa;
pub mod pp_pel;
pub mod pp_ppa;
pub mod two_bonds;

use core::f64::consts::TAU;

use d3u::geom::Vec2;
use d3u::maths;

use super::bond::BondData;
use super::circle_centre;
use crate::measure::dimension_points::HelpVector;
use crate::model::kinds::ConstraintKind;
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;

/// The factor of the move of a base point that is too near the other end: 0.01 (the double at 0xb91270).
const NEAR_POINT_FACTOR: f64 = 0.01;

/// Move a base point that is nearer than L to the other end: the first step of `DCM2_r_p_l` and `DCM2_r_l_p`.
///
/// If `L > |other − base|` (`comisd` with `ja`: a NaN length gives no move), the base point moves by
/// `((L / A) · 0.01) · d`: 1 % of the model size along the direction of the line.
fn moved_base(base: Vec2, other: Vec2, d: Vec2, linear: f64, angular: f64) -> Vec2 {
    if linear > (other - base).length() {
        base + d * ((linear / angular) * NEAR_POINT_FACTOR)
    } else {
        base
    }
}

/// The root of a point and a point: `DCM2_r_p_p(DCM2_bond_data *)` (0xb25250).
///
/// The result is always 0. A bond with no dimension data returns at once. For two geometries with a radius (the type
/// bits 0x404) and a specified alignment:
///
/// 1. h1 and h2 are the help points of the geometry that moves and of the partner (`DCM2_help_point(g, false)`,
///    with zero vectors). `DCM2_bond_data::get_help_points(h1, h2)` (0x2be220) writes them. Its result is not read.
/// 2. u = `!(p − h1)` and v = `!(q − h2)` (`D3U_vec2::operator!`, the perpendicular (y, −x)), with p and q the
///    positions of the geometry that moves and of the partner, and the help vectors in the present apply state.
/// 3. `set_alignment_on_dim_data(u·v > −L·L, false)`, with L the linear resolution (`comisd` with `ja`: a NaN gives
///    `false`).
///
/// # Panics
///
/// For a geometry with a radius that has no help vector, and for the panics of [`circle_centre::get_help_points`].
pub fn r_p_p(b: &mut BondData) -> i32 {
    if b.dimension.is_none() {
        return 0;
    }
    if b.moving_has_radius() && b.f_a_circle() && b.alignment_specified() {
        let (Some(mut h1), Some(mut h2)) = (HelpVector::new(b.moving().kind), HelpVector::new(b.fixed().kind)) else {
            panic!("DCM2_r_p_p (0xb25250) of a geometry with a radius and no help vector comes with task G.7");
        };
        let _ = circle_centre::get_help_points(b, &mut h1, &mut h2);
        let state = b.view().state;
        // `D3U_vec2::operator!` (0xb5f1e0) gives (y, −x).
        let perpendicular = |a: Vec2| Vec2::new(a.y, -a.x);
        let u = perpendicular(b.gm_value() - h1.vector(state, true));
        let v = perpendicular(b.gm_value_f() - h2.vector(state, true));
        let linear = b.globals.linear;
        b.set_alignment_on_dim_data(u.dot(v) > -linear * linear, false);
    }
    0
}

/// The root of a point and a fixed line: `DCM2_r_p_l(DCM2_bond_data *, bool *)` (0xb220a0).
///
/// With p the point, q the point of the line, and d its direction:
///
/// 1. q moves by 1 % of the model size along d when p is nearer than L (`moved_base`).
/// 2. c = `normalise(p − q) × d`.
/// 3. If `A > |c|` and the point has a radius: c = `(−(e − q)) × d`, with e the dimension point of the point.
/// 4. `flag` gets `A > |c|`.
/// 5. The measured side `−L > c` goes to the dimension data, and the root is `1 + [0 > c]`.
///
/// The result is always 0. Each compare is `comisd` with `ja` or `setnbe`: a NaN c gives the side `false` and
/// the root 1.
///
/// Pitfall: the root uses the threshold 0, but the side uses −L. `DCM2_r_l_p` uses the same threshold for the
/// two.
///
/// # Panics
///
/// In step 3 for a bond with dimension data: the dimension point comes with task G.7.
pub fn r_p_l(b: &mut BondData, flag: Option<&mut bool>) -> i32 {
    let g = b.globals;
    let d = b.gm_direction_f();
    let q = b.gm_value_f();
    let p = b.gm_value();
    let q = moved_base(q, p, d, g.linear, g.angular);
    let mut c = (p - q).normalised().cross(d);
    if g.angular > c.abs() && b.moving_has_radius() {
        let e = b.dimension_point();
        c = (-(e - q)).cross(d);
    }
    if let Some(flag) = flag {
        *flag = g.angular > c.abs();
    }
    b.set_alignment_on_dim_data(-g.linear > c, false);
    b.set_root(i32::from(0.0 > c) + 1);
    0
}

/// The root of a line and a fixed point: `DCM2_r_l_p(DCM2_bond_data *)` (0xb230b0).
///
/// With p the point of the line, d its direction, and q the fixed point:
///
/// 1. p moves by 1 % of the model size along d when q is nearer than L (`moved_base`).
/// 2. c = `normalise(q − p) × d`, and the threshold is A.
/// 3. If `A > |c|` and the fixed point has a radius: c = `(−(e − p)) × d`, with e the dimension point of the
///    fixed point, and the threshold is L.
/// 4. The measured side and the root use `−threshold > c`: the root is 2 for that side, and 1 for the other.
///
/// The result is always 0. A NaN c gives the root 1.
///
/// # Panics
///
/// In step 3 for a bond with dimension data: the dimension point comes with task G.7.
pub fn r_l_p(b: &mut BondData) -> i32 {
    let g = b.globals;
    let d = b.gm_direction();
    let p = b.gm_value();
    let q = b.gm_value_f();
    let p = moved_base(p, q, d, g.linear, g.angular);
    let mut c = (q - p).normalised().cross(d);
    let mut threshold = g.angular;
    if g.angular > c.abs() && b.f_a_circle() {
        let e = b.dimension_point_f();
        c = (-(e - p)).cross(d);
        threshold = g.linear;
    }
    let side = -threshold > c;
    b.set_alignment_on_dim_data(side, false);
    b.set_root(i32::from(side) + 1);
    0
}

/// The root of an angle between two lines: `DCM2_r_l_l_a(DCM2_bond_data *)` (0xb236b0). The function only
/// returns 0.
#[must_use]
pub const fn r_l_l_a(_b: &BondData) -> i32 {
    0
}

/// The side root of a distance between two lines: `DCM2_r_l_l_d(DCM2_bond_data *)` (0xb23950).
///
/// With the order byte (+40), l1 is the line that moves and l2 the partner. Without it, the two exchange. c =
/// `(q2 − q1) × d1`, with q the base points (slot 51) and d1 the direction of l1 (slot 52, transformed and
/// normalised). The root is `1 + [0 > c]` (`setnbe`: a NaN c gives 1). The result is always 1.
///
/// # Panics
///
/// If the bond has no geometry that moves or no partner, or if one of them is not a line.
pub fn r_l_l_d(b: &mut BondData) -> i32 {
    let (l1, l2) = if b.order {
        (b.moving(), b.fixed())
    } else {
        (b.fixed(), b.moving())
    };
    let view = b.view();
    let d1 = l1.line_direction(view, true, true);
    let q1 = l1.line_base_point(view);
    let q2 = l2.line_base_point(view);
    let c = (q2 - q1).cross(d1);
    b.set_root(i32::from(0.0 > c) + 1);
    1
}

/// Move a point to a distance from a point: `DCM2_t_p_p(DCM2_bond_data *, DCM2_transform_2d *)` (0xb21670).
///
/// With pm the point that moves, pf the fixed point, w = pf − pm, and d = |w| (the scaled length):
///
/// 1. u = (1, 0). If `d > Lg`: u = (−w) / d. Else, if `|v| > L` and one of the two has a radius: u = e / |e|
///    with e the difference of the two dimension points, if `|e| > E`.
/// 2. The target k is v. With a specified alignment and two geometries with a radius, k is `rg + rf` when the
///    alignment byte (+240) is clear, and `±|rg − rf|` with the sign of v (`cmpltsd v, 0`) when it is set.
/// 3. The translation is `w + k·u`. Thus pm goes to `pf + k·u`.
///
/// Each compare is `comisd` with `ja`: a NaN gives the next branch. The result is [`TStatus::Exact`].
///
/// # Panics
///
/// For the panics of [`BondData::dimension_point`] in the dimension point branch.
pub fn t_p_p(b: &BondData, t: &mut Transform2d) -> TStatus {
    let g = b.globals;
    let v = b.value;
    let pm = b.gm_value();
    let pf = b.gm_value_f();
    let w = pf - pm;
    let d = w.length();
    let mut u = Vec2::new(1.0, 0.0);
    if d > g.accuracy {
        let n = -w;
        u = Vec2::new(n.x / d, n.y / d);
    } else if v.abs() > g.linear && (b.moving_has_radius() || b.f_a_circle()) {
        // The original makes a `DCM2_help_points_positioned` object around the two reads.
        let e = b.dimension_point_f() - b.dimension_point();
        let length = e.length();
        if length > g.epsilon {
            u = Vec2::new(e.x / length, e.y / length);
        }
    }
    let k = if b.alignment_specified() && b.moving_has_radius() && b.f_a_circle() {
        if b.alignment {
            let difference = (b.radius() - b.radius_f()).abs();
            if v < 0.0 { -difference } else { difference }
        } else {
            b.radius() + b.radius_f()
        }
    } else {
        v
    };
    t.then_translate(w + u * k);
    TStatus::Exact
}

/// Move a point onto a fixed point with the directed vector: `DCM2_t_p_p_dd(DCM2_bond_data *, DCM2_transform_2d *)`
/// (0xb21a00). The translation is `(pf + dd) − pm`, with pm the point that moves, pf the fixed point, and dd the
/// directed vector (+96), in this sequence of operations. The result is [`TStatus::Exact`] (2).
pub fn t_p_p_dd(b: &BondData, t: &mut Transform2d) -> TStatus {
    let pm = b.gm_value();
    let pf = b.gm_value_f();
    t.then_translate((pf + b.directed) - pm);
    TStatus::Exact
}

/// Move a point to a signed distance from a fixed line: `DCM2_t_p_l(DCM2_bond_data *, DCM2_transform_2d *)`
/// (0xb21b20).
///
/// 1. With a specified alignment, the target is `−|v|` when the alignment byte (+240) is set, and `|v|` when it
///    is clear. Else the target is v for the kept root 1, and −v for the other roots.
/// 2. With d the direction of the line and n = (d.y, −d.x), c = `(pf − pm) × d`.
/// 3. The translation is `(c + target)·n`.
///
/// The result is [`TStatus::Exact`].
pub fn t_p_l(b: &BondData, t: &mut Transform2d) -> TStatus {
    let v = b.side_value();
    let d = b.gm_direction_f();
    let n = Vec2::new(d.y, -d.x);
    let c = (b.gm_value_f() - b.gm_value()).cross(d);
    t.then_translate(n * (c + v));
    TStatus::Exact
}

/// Move a line to a signed distance from a fixed point: `DCM2_t_l_p(DCM2_bond_data *, DCM2_transform_2d *)`
/// (0xb22350).
///
/// 1. The target is v for the kept root 1, and −v for the other roots.
/// 2. With d the direction of the line that moves and n = (d.y, −d.x), c = `(pf − pm) × d`. The translation is
///    `(c − target)·n`. After it, the signed distance is the target.
/// 3. With a specified alignment: w is the target when the alignment byte (+240) is set, and −target when it is
///    clear. If `w >= −L` (`comisd` with `jnb`: a NaN w gives no turn), the line also turns by π around
///    `pf − target·n`, with `then_rotate(P, 0.0, −1.0, L, A, E)` (0xb199c0).
///
/// The result is [`TStatus::Exact`].
pub fn t_l_p(b: &BondData, t: &mut Transform2d) -> TStatus {
    let g = b.globals;
    let mut v = b.value;
    if b.kept_root() != 1 {
        v = -v;
    }
    let d = b.gm_direction();
    let pf = b.gm_value_f();
    let n = Vec2::new(d.y, -d.x);
    let c = (pf - b.gm_value()).cross(d);
    t.then_translate(n * (c - v));
    if b.alignment_specified() {
        let w = if b.alignment { v } else { -v };
        if w >= -g.linear {
            t.then_rotate_composed(pf - n * v, 0.0, -1.0, g.linear, g.angular, g.epsilon);
        }
    }
    TStatus::Exact
}

/// Move a line to a signed distance from a fixed point, with no turn: `DCM2_t_l_p_translate(DCM2_bond_data *,
/// DCM2_transform_2d *)` (0xb22f20). O(1).
///
/// 1. With a specified alignment, the target is |v|, negated when the alignment byte (+240) is set. Else the target
///    is v for the kept root 1, and −v for the other roots.
/// 2. With d the direction of the line that moves and n = (d.y, −d.x), c = `(pf − pm) × d`. The translation is
///    `(c − target)·n`.
///
/// The result is [`TStatus::Exact`].
pub fn t_l_p_translate(b: &BondData, t: &mut Transform2d) -> TStatus {
    let mut v = b.value;
    if b.alignment_specified() {
        v = v.abs();
        if b.alignment {
            v = -v;
        }
    } else if b.kept_root() != 1 {
        v = -v;
    }
    let d = b.gm_direction();
    let pf = b.gm_value_f();
    let n = Vec2::new(d.y, -d.x);
    let c = (pf - b.gm_value()).cross(d);
    t.then_translate(n * (c - v));
    TStatus::Exact
}

/// Turn a line to an angle from a fixed line: `DCM2_t_l_l_a(DCM2_bond_data *, DCM2_transform_2d *, DCM2_vec_2d
/// *)` (0xb23330).
///
/// 1. θ is the value, negated when the order byte (+40) is clear. θ = `fmod(θ, 2π)`, plus 2π if `0 > θ`
///    (`comisd` with `jbe`: a NaN θ stays). Then `sincos(θ)` gives sθ and cθ.
/// 2. x = `dm × df` and y = `dm · df`, with dm and df the directions of the two lines.
/// 3. The centre of the turn is `centre` (the preferred centre of the solver, +1680) if it is given. Else it is
///    the intersection q = `pm + k·dm`, with k = `((pf − pm) × df) / x`, if `|x| > A` and the target is not
///    parallel: for ANGLE (1) and PERPENDICULAR (5) the test `|x| > A` is sufficient, but PARALLEL (4) and the
///    bonds that are not angles also use the test `|sθ| > A`. If `|q| > L / A`, the centre is pm. In the other
///    cases the centre is pm, the point of the line that moves.
/// 4. The turn is `then_rotate(C, s', c', L, A, E)` (0xb199c0) with s' = `(sθ·y) − (cθ·x)` and c' =
///    `(cθ·y) + (sθ·x)`.
///
/// Each compare is `comisd` with `ja` or `jbe`: a NaN x or sθ gives the centre pm, and a NaN length of q gives q.
/// The result is [`TStatus::Exact`].
pub fn t_l_l_a(b: &BondData, t: &mut Transform2d, centre: Option<Vec2>) -> TStatus {
    let g = b.globals;
    let mut theta = if b.order { b.value } else { -b.value };
    theta = maths::fmod(theta, TAU);
    if 0.0 > theta {
        theta = theta + TAU;
    }
    let (sin, cos) = maths::sincos(theta);
    let dm = b.gm_direction();
    let df = b.gm_direction_f();
    let x = dm.cross(df);
    let y = dm.dot(df);
    let centre = centre.unwrap_or_else(|| {
        let full_angle = b.angle() && b.kind != ConstraintKind::PARALLEL;
        let crossing = x.abs() > g.angular && (full_angle || sin.abs() > g.angular);
        let pm = b.gm_value();
        if !crossing {
            return pm;
        }
        let k = (b.gm_value_f() - pm).cross(df) / x;
        let q = pm + dm * k;
        if q.length() > g.linear / g.angular { pm } else { q }
    });
    let s = (sin * y) - (cos * x);
    let c = (cos * y) + (sin * x);
    t.then_rotate_composed(centre, s, c, g.linear, g.angular, g.epsilon);
    TStatus::Exact
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::construct::bond::flags;
    use crate::construct::bond::tests::{circle, data, globals, line, point};

    fn bond(
        moving: crate::construct::geometry::BondGeometry<'static>,
        fixed: crate::construct::geometry::BondGeometry<'static>,
        kind: ConstraintKind,
        v: f64,
    ) -> BondData<'static> {
        BondData::new(Some(moving), Some(fixed), Some(data(kind, v)), true, v, None, globals())
    }

    #[test]
    fn t_p_l_gives_the_test_vector_of_the_notes() {
        let mut b = bond(
            point(0.0, 0.0),
            line((0.0, 2.0), (1.0, 0.0)),
            ConstraintKind::DISTANCE,
            1.0,
        );
        b.set_root(1);
        let mut t = Transform2d::IDENTITY;
        assert_eq!(t_p_l(&b, &mut t), TStatus::Exact);
        assert_eq!(t.translation(), Vec2::new(0.0, 1.0));
        // Root 2 gives the other side: (−2 − 1)·(0, −1).
        b.set_root(2);
        let mut t = Transform2d::IDENTITY;
        t_p_l(&b, &mut t);
        assert_eq!(t.translation(), Vec2::new(-0.0, 3.0));
    }

    #[test]
    fn t_p_l_with_a_specified_alignment_uses_the_alignment_byte() {
        let mut b = bond(
            point(0.0, 0.0),
            line((0.0, 2.0), (1.0, 0.0)),
            ConstraintKind::DISTANCE,
            -1.0,
        );
        if let Some(d) = b.dimension.as_mut() {
            d.flags |= flags::ALIGNMENT_SPECIFIED;
        }
        b.set_root(2);
        let mut t = Transform2d::IDENTITY;
        t_p_l(&b, &mut t);
        assert_eq!(t.translation(), Vec2::new(0.0, 1.0));
        b.alignment = true;
        let mut t = Transform2d::IDENTITY;
        t_p_l(&b, &mut t);
        assert_eq!(t.translation(), Vec2::new(-0.0, 3.0));
    }

    #[test]
    fn t_p_p_gives_the_test_vector_of_the_notes() {
        let b = bond(point(3.0, 0.0), point(0.0, 0.0), ConstraintKind::DISTANCE, 1.0);
        let mut t = Transform2d::IDENTITY;
        assert_eq!(t_p_p(&b, &mut t), TStatus::Exact);
        assert_eq!(t.translation(), Vec2::new(-2.0, 0.0));
        // Two points at the same position: u = (1, 0).
        let b = bond(point(0.0, 0.0), point(0.0, 0.0), ConstraintKind::DISTANCE, 1.0);
        let mut t = Transform2d::IDENTITY;
        t_p_p(&b, &mut t);
        assert_eq!(t.translation(), Vec2::new(1.0, 0.0));
    }

    /// The circle 2 of `o4_concentric_radius` moves onto the centre of the circle 1: (0.3, 0.2) to (0, 0).
    #[test]
    fn t_p_p_dd_moves_the_point_onto_the_fixed_point_and_the_directed_vector() {
        let mut b = bond(
            circle(0.3, 0.2, 4.0),
            circle(0.0, 0.0, 2.5),
            ConstraintKind::CONCENTRIC,
            0.0,
        );
        let mut t = Transform2d::IDENTITY;
        assert_eq!(t_p_p_dd(&b, &mut t), TStatus::Exact);
        assert_eq!(t.translation(), Vec2::new(-0.3, -0.2));
        b.directed = Vec2::new(1.0, -2.0);
        let mut t = Transform2d::IDENTITY;
        t_p_p_dd(&b, &mut t);
        assert_eq!(t.translation(), Vec2::new((0.0 + 1.0) - 0.3, (0.0 - 2.0) - 0.2));
    }

    #[test]
    fn t_p_p_of_two_circles_with_an_alignment_uses_the_radii() {
        let mut b = bond(
            circle(3.0, 0.0, 2.0),
            circle(0.0, 0.0, 0.5),
            ConstraintKind::DISTANCE,
            -1.0,
        );
        if let Some(d) = b.dimension.as_mut() {
            d.flags |= flags::ALIGNMENT_SPECIFIED;
        }
        let mut t = Transform2d::IDENTITY;
        t_p_p(&b, &mut t);
        // rg + rf = 2.5: the centre goes to (2.5, 0).
        assert_eq!(t.translation(), Vec2::new(-0.5, 0.0));
        b.alignment = true;
        let mut t = Transform2d::IDENTITY;
        t_p_p(&b, &mut t);
        // −|rg − rf| = −1.5 for the negative value: the centre goes to (−1.5, 0).
        assert_eq!(t.translation(), Vec2::new(-4.5, 0.0));
    }

    #[test]
    fn t_p_p_of_concentric_circles_reads_the_dimension_points() {
        // The two ends have no help object, thus the two dimension points are the centres, e = 0 is not more than E,
        // and u stays (1, 0).
        let b = bond(
            circle(0.0, 0.0, 2.0),
            circle(0.0, 0.0, 0.5),
            ConstraintKind::DISTANCE,
            1.0,
        );
        assert_eq!(b.dimension_point_f() - b.dimension_point(), Vec2::ZERO);
        let mut t = Transform2d::IDENTITY;
        assert_eq!(t_p_p(&b, &mut t), TStatus::Exact);
        assert_eq!(t.translation(), Vec2::new(1.0, 0.0));
    }

    #[test]
    fn t_l_p_moves_the_line_to_the_signed_distance() {
        let mut b = bond(
            line((0.0, 0.0), (1.0, 0.0)),
            point(0.0, 2.0),
            ConstraintKind::DISTANCE,
            1.0,
        );
        b.set_root(1);
        let mut t = Transform2d::IDENTITY;
        assert_eq!(t_l_p(&b, &mut t), TStatus::Exact);
        // n = (0, −1), c = (0, 2) × (1, 0) = −2. The translation is (−2 − 1)·(0, −1).
        assert_eq!(t.translation(), Vec2::new(-0.0, 3.0));
        let moved = t.apply(Vec2::ZERO);
        assert_eq!((Vec2::new(0.0, 2.0) - moved).cross(Vec2::new(1.0, 0.0)), 1.0);
    }

    #[test]
    fn t_l_p_with_a_specified_alignment_turns_the_line() {
        let mut b = bond(
            line((0.0, 0.0), (1.0, 0.0)),
            point(0.0, 2.0),
            ConstraintKind::DISTANCE,
            1.0,
        );
        if let Some(d) = b.dimension.as_mut() {
            d.flags |= flags::ALIGNMENT_SPECIFIED;
        }
        b.set_root(1);
        b.alignment = true;
        let mut t = Transform2d::IDENTITY;
        t_l_p(&b, &mut t);
        // The turn by π around pf − v·n = (0, 3): the line stays at y = 3, and its direction turns.
        assert_eq!((t.c, t.s), (-1.0, 0.0));
        assert_eq!(t.apply(Vec2::ZERO), Vec2::new(0.0, 3.0));
        // The other alignment: w = −1 < −L, no turn.
        b.alignment = false;
        let mut t = Transform2d::IDENTITY;
        t_l_p(&b, &mut t);
        assert_eq!((t.c, t.s), (1.0, 0.0));
    }

    #[test]
    fn t_l_l_a_turns_around_the_intersection() {
        let b = bond(
            line((2.0, 0.0), (1.0, 0.0)),
            line((0.0, 0.0), (0.0, 1.0)),
            ConstraintKind::ANGLE,
            0.0,
        );
        let mut t = Transform2d::IDENTITY;
        assert_eq!(t_l_l_a(&b, &mut t, None), TStatus::Exact);
        // θ = 0: s' = −x = −1 and c' = y = 0. The centre is the intersection (0, 0).
        assert_eq!((t.c, t.s, t.tx, t.ty), (0.0, -1.0, 0.0, 0.0));
        assert_eq!(t.apply(Vec2::new(1.0, 0.0)), Vec2::new(0.0, 1.0));
        // A preferred centre replaces the intersection.
        let mut t = Transform2d::IDENTITY;
        t_l_l_a(&b, &mut t, Some(Vec2::new(2.0, 0.0)));
        assert_eq!(t.apply(Vec2::new(2.0, 0.0)), Vec2::new(2.0, 0.0));
    }

    #[test]
    fn t_l_l_a_uses_the_library_sine_and_cosine() {
        let v = 0.75;
        let b = bond(
            line((0.0, 0.0), (1.0, 0.0)),
            line((0.0, 0.0), (1.0, 0.0)),
            ConstraintKind::ANGLE,
            v,
        );
        let mut t = Transform2d::IDENTITY;
        t_l_l_a(&b, &mut t, None);
        // Parallel lines: x = 0, y = 1. The centre is pm.
        let (sin, cos) = maths::sincos(v);
        let mut expected = Transform2d::IDENTITY;
        expected.then_rotate_composed(Vec2::ZERO, sin, cos, 1.0e-8, 1.0e-11, 10.0 * f64::EPSILON);
        assert_eq!(t, expected);
        // A clear order byte negates the value, and fmod puts it in [0, 2π).
        let mut b = b;
        b.order = false;
        let mut t = Transform2d::IDENTITY;
        t_l_l_a(&b, &mut t, None);
        let (sin, cos) = maths::sincos(maths::fmod(-v, TAU) + TAU);
        let mut expected = Transform2d::IDENTITY;
        expected.then_rotate_composed(Vec2::ZERO, sin, cos, 1.0e-8, 1.0e-11, 10.0 * f64::EPSILON);
        assert_eq!(t, expected);
    }

    #[test]
    fn t_l_l_a_of_a_parallel_constraint_needs_a_sine() {
        // PARALLEL with θ = 0: |sθ| = 0, thus the centre is pm and not the intersection.
        let b = bond(
            line((2.0, 0.0), (1.0, 0.0)),
            line((0.0, 0.0), (0.0, 1.0)),
            ConstraintKind::PARALLEL,
            0.0,
        );
        let mut t = Transform2d::IDENTITY;
        t_l_l_a(&b, &mut t, None);
        assert_eq!(t.apply(Vec2::new(2.0, 0.0)), Vec2::new(2.0, 0.0));
    }

    #[test]
    fn r_l_l_d_gives_the_test_vector_of_the_notes() {
        let mut b = bond(
            line((0.0, 0.0), (1.0, 0.0)),
            line((0.0, 1.0), (1.0, 0.0)),
            ConstraintKind::DISTANCE,
            1.0,
        );
        assert_eq!(r_l_l_d(&mut b), 1);
        assert_eq!(b.dimension.map(|d| d.roots), Some([2, 2]));
        // A clear order byte exchanges the lines: c = ((0, 0) − (0, 1)) × (1, 0) = 1.0.
        b.order = false;
        r_l_l_d(&mut b);
        assert_eq!(b.dimension.map(|d| d.roots), Some([1, 1]));
    }

    #[test]
    fn r_p_l_and_r_l_p_store_the_side() {
        // The point (0, 1) is on the left of the line through (0, 0) with the direction (1, 0).
        let mut b = bond(
            point(0.0, 1.0),
            line((0.0, 0.0), (1.0, 0.0)),
            ConstraintKind::DISTANCE,
            1.0,
        );
        let mut flag = true;
        assert_eq!(r_p_l(&mut b, Some(&mut flag)), 0);
        assert!(!flag);
        assert_eq!(b.dimension.map(|d| d.roots), Some([2, 2]));
        // The fixed point on the left of the line gives the root 2 (notes section 55.3).
        let mut b = bond(
            line((0.0, 0.0), (1.0, 0.0)),
            point(0.0, 1.0),
            ConstraintKind::DISTANCE,
            1.0,
        );
        assert_eq!(r_l_p(&mut b), 0);
        assert_eq!(b.dimension.map(|d| d.roots), Some([2, 2]));
        let mut b = bond(
            line((0.0, 0.0), (1.0, 0.0)),
            point(0.0, -1.0),
            ConstraintKind::DISTANCE,
            1.0,
        );
        r_l_p(&mut b);
        assert_eq!(b.dimension.map(|d| d.roots), Some([1, 1]));
    }

    #[test]
    fn r_p_l_moves_a_point_on_the_line() {
        // The point is on the line point: the line point moves by 1 % of the model size along d.
        let mut b = bond(
            point(0.0, 0.0),
            line((0.0, 0.0), (1.0, 0.0)),
            ConstraintKind::DISTANCE,
            1.0,
        );
        let mut flag = false;
        r_p_l(&mut b, Some(&mut flag));
        // normalise(p − q) = (−1, 0) and c = (−1, 0) × (1, 0) = 0: the flag is set, and the root is 1.
        assert!(flag);
        assert_eq!(b.dimension.map(|d| d.roots), Some([1, 1]));
    }

    #[test]
    fn r_p_l_writes_the_side_only_for_a_specified_alignment() {
        let mut b = bond(
            point(0.0, -1.0),
            line((0.0, 0.0), (1.0, 0.0)),
            ConstraintKind::DISTANCE,
            1.0,
        );
        if let Some(d) = b.dimension.as_mut() {
            d.flags |= flags::ALIGNMENT_SPECIFIED;
        }
        r_p_l(&mut b, None);
        // c = (0, −1) × (1, 0) = 1.0: not −L > c, thus the measured side is clear.
        assert!(!b.alignment);
        let mut b = bond(
            point(0.0, 1.0),
            line((0.0, 0.0), (1.0, 0.0)),
            ConstraintKind::DISTANCE,
            1.0,
        );
        if let Some(d) = b.dimension.as_mut() {
            d.flags |= flags::ALIGNMENT_SPECIFIED;
        }
        r_p_l(&mut b, None);
        assert!(b.alignment);
    }

    #[test]
    fn r_p_p_and_r_l_l_a_return_0() {
        let mut b = bond(point(0.0, 0.0), point(1.0, 0.0), ConstraintKind::DISTANCE, 1.0);
        assert_eq!(r_p_p(&mut b), 0);
        assert_eq!(r_l_l_a(&b), 0);
        b.dimension = None;
        assert_eq!(r_p_p(&mut b), 0);
    }

    #[test]
    fn inexact_inputs_keep_the_order_of_the_original() {
        let (pm, pf, v) = (Vec2::new(0.1, 0.2), Vec2::new(0.7, 0.3), 0.3);
        // t_p_p: w = pf − pm, u = (−w) / |w|, and the translation w + k·u.
        let b = bond(point(pm.x, pm.y), point(pf.x, pf.y), ConstraintKind::DISTANCE, v);
        let mut t = Transform2d::IDENTITY;
        t_p_p(&b, &mut t);
        let w = Vec2::new(pf.x - pm.x, pf.y - pm.y);
        let d = w.length();
        let u = Vec2::new(-w.x / d, -w.y / d);
        assert_eq!(t.translation(), Vec2::new(w.x + u.x * v, w.y + u.y * v));
        // t_p_l: c = (pf − pm) × d and the translation (c + v)·n, with n = (d.y, −d.x) of the line.
        let dl = Vec2::new(0.6, 0.8);
        let mut b = bond(
            point(pm.x, pm.y),
            line((pf.x, pf.y), (dl.x, dl.y)),
            ConstraintKind::DISTANCE,
            v,
        );
        b.set_root(1);
        let mut t = Transform2d::IDENTITY;
        t_p_l(&b, &mut t);
        let n = dl.normalised();
        let c = (w.x * n.y) - (w.y * n.x);
        assert_eq!(t.translation(), Vec2::new((c + v) * n.y, (c + v) * -n.x));
        // t_l_p: the translation (c − v)·n, with the direction of the line that moves.
        let mut b = bond(
            line((pm.x, pm.y), (dl.x, dl.y)),
            point(pf.x, pf.y),
            ConstraintKind::DISTANCE,
            v,
        );
        b.set_root(1);
        let mut t = Transform2d::IDENTITY;
        t_l_p(&b, &mut t);
        assert_eq!(t.translation(), Vec2::new((c - v) * n.y, (c - v) * -n.x));
    }
}
