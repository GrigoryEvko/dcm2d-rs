//! The roots and the constructions of a bond of a symmetry star with a second bond (task B.4): the rows 2 and 26
//! (a symmetry bond of the class 2 with a distance) and the rows 15 and 27 (a symmetry bond with an angle) of
//! `root_from_two_rigid` (0x58c450) and `compute_from_two_rigid` (0x58ea30).
//!
//! The symmetry bond `a1` of a star d node of the type 40 has the geometry that moves at +0, the star partner at +8,
//! and the axis at +48 (`load_symmetry_star_into_bond`).

use d3u::geom::Vec2;

use super::bond::{BondData, BondGlobals};
use super::geometry::{BondGeometry, ViewContext};
use super::identical::identical;
use super::midstar::{lines_intersect, make_midstar_axis};
use super::pattern_star::gm_make_line_identical;
use super::points_lines::two_bonds::{r_2d, t_2d, t_l_l_d};
use super::points_lines::{r_l_l_d, r_l_p, r_p_l, t_l_l_a, t_l_p};
use super::three_ended::{reflect_dir, t_l_l_symmetry};
use crate::branch::jbe;
use crate::model::dimension::DimensionData;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;
use crate::model::view::ApplyState;
use crate::system::compute::ln_projected_point;
use crate::system::failure::rig::{geometries_parallel, geometries_perpendicular};
use crate::system::rigid_star::gm_reflect;

/// Panic for a construction that this port does not have yet.
fn not_ported(function: &str, address: u32) -> ! {
    panic!("{function} ({address:#x}) comes with task B.4")
}

/// The axis of a symmetry bond (+48).
///
/// # Panics
///
/// If the bond has no third geometry. The original reads a null pointer there.
fn axis<'b, 'a>(a1: &'b BondData<'a>) -> &'b BondGeometry<'a> {
    a1.third
        .as_ref()
        .expect("a symmetry bond has its axis as the third geometry (+48)")
}

/// The bond of the geometry that moves and the line through the partner that is perpendicular to the axis: the start
/// of `DCM2_r_1as_1d` (0xb2b9a0) and of the point form of `DCM2_t_1as_1d` (0xb2bfd0). O(1).
///
/// 1. v = slot 52 of the axis with `(true, true)` (the normalised direction in the present view), and n = (v.y,
///    −v.x).
/// 2. The line `DCM2_line(gm_value_f(a1), n, g2, manager)` (0x5c9c10) keeps n as it is.
/// 3. `DCM2_bond_data(g, line)` (0x2bc600) with the geometry that moves of `a1`: no dimension, the order 1, the value
///    0.0, and no third geometry, as [`BondData::new`] with these arguments.
fn perpendicular_bond<'a>(a1: &BondData<'a>) -> BondData<'a> {
    let view = *a1.view();
    let v = axis(a1).line_direction(&view, true, true);
    let n = Vec2::new(v.y, -v.x);
    let line = BondGeometry::new(
        GeometryKind::LINE,
        GeometryValue::Line {
            point: a1.gm_value_f(),
            direction: n,
        },
    );
    BondData::new(Some(*a1.moving()), Some(line), None, true, 0.0, None, a1.globals)
}

/// `DCM2_r_1as_1d(a1, a2, null)` (0xb2b9a0): the root of a symmetry bond `a1` and a distance `a2`. O(1).
///
/// The alias of the geometry that moves (+144) other than 0 (a point) gives 0. Else the root is `DCM2_r_2d(B, a2,
/// false, null)` with B the bond of `perpendicular_bond`: the point moves on the line through its partner that is
/// perpendicular to the axis.
///
/// # Panics
///
/// As [`r_2d`], and if `a1` has no axis.
pub fn r_1as_1d(a1: &BondData, a2: &mut BondData) -> i32 {
    if a1.moving_alias.0 != 0 {
        return 0;
    }
    let mut b = perpendicular_bond(a1);
    r_2d(&mut b, a2, false, None)
}

/// `DCM2_r_1ds_1d(a1, a2, flag)` (0xb2b6d0): the root of a symmetry bond `a1` with a distance part (+121) that is not
/// an angle, and a second bond `a2`. O(1).
///
/// A geometry that moves of `a1` with the alias (+144) other than 1 (not a line) gives −1. Else x is the intersection
/// of the line and the axis (+48, `DCM2_lines_intersect`), or the base point of the axis (slot 51 with `true`) for
/// parallel lines. The result is `DCM2_r_2d(a2, B, false, flag)` ([`r_2d`]) with B = `DCM2_bond_data(g, P)` of the
/// geometry that moves of `a2` and the point P at x.
///
/// # Panics
///
/// As [`r_2d`], and if `a1` has no axis.
pub fn r_1ds_1d(a1: &BondData, a2: &mut BondData, flag: Option<&mut bool>) -> i32 {
    if a1.moving_alias.0 != 1 {
        return -1;
    }
    let view = *a1.view();
    let line = axis(a1);
    let x = lines_intersect(a1.moving(), line, &view).unwrap_or_else(|| line.line_base_point(&view));
    let point = BondGeometry::new(GeometryKind::POINT, GeometryValue::Point { position: x });
    let mut b = BondData::new(Some(*a2.moving()), Some(point), None, true, 0.0, None, a1.globals);
    r_2d(a2, &mut b, false, flag)
}

/// `DCM2_t_1ds_1d(a1, a2, root, T)` (0xb2b800): the construction of a symmetry bond `a1` with a distance part (+121)
/// that is not an angle, and a second bond `a2`. O(1).
///
/// r = `DCM2_gm_reflect(gm_value_f(a1), axis)` is the reflection of the partner of `a1` about the axis (+48). The
/// result is `DCM2_t_2d(a2, B, root, T, false, false, 0.0)` ([`t_2d`]) with B = `DCM2_bond_data(g, P)` of the
/// geometry that moves of `a2` and the point P at r.
///
/// # Panics
///
/// As [`t_2d`], and if `a1` has no partner or no axis.
pub fn t_1ds_1d(a1: &BondData, a2: &mut BondData, root: i32, t: &mut Transform2d) -> TStatus {
    let view = *a1.view();
    let reflected = gm_reflect(a1.gm_value_f(), axis(a1), &view);
    let point = BondGeometry::new(GeometryKind::POINT, GeometryValue::Point { position: reflected });
    let mut b = BondData::new(Some(*a2.moving()), Some(point), None, true, 0.0, None, a1.globals);
    t_2d(a2, &mut b, root, t, false, None)
}

/// `DCM2_t_1as_1d(a1, a2, root, T)` (0xb2bfd0): the construction of a symmetry bond `a1` and a distance `a2`. O(1).
///
/// - The alias 0 (a point): `DCM2_t_2d(B, a2, root, T, false, false, 0.0)` with B the bond of `perpendicular_bond`.
/// - The alias 1 (a line): R = the identity, then `DCM2_t_l_l_symmetry(a1, R)` ([`t_l_l_symmetry`]). A copy of the
///   geometry that moves of `a2` (`DCM2_copy_geometry`) gets R (`DCM2_gm_transform`), and T becomes `R ∘ T`
///   (`DCM2_transform_2d::apply` with A and E of the manager globals, and `false`). Then `DCM2_t_l_p(B, T)`
///   ([`t_l_p`]) with B a copy of `a2` that has the copy geometry (`load_geom(copy, false)`).
/// - Each other alias gives the status 0.
///
/// # Panics
///
/// As [`t_2d`] and [`t_l_p`].
pub fn t_1as_1d(a1: &BondData, a2: &mut BondData, root: i32, t: &mut Transform2d) -> TStatus {
    match a1.moving_alias.0 {
        0 => {
            let mut b = perpendicular_bond(a1);
            t_2d(&mut b, a2, root, t, false, None)
        }
        1 => {
            let g = a1.globals;
            let view = g.view;
            let mut r = Transform2d::IDENTITY;
            t_l_l_symmetry(a1, &mut r);
            let mut copy = BondGeometry {
                copy: true,
                ..*a2.moving()
            };
            copy.apply_transform(&r, &view);
            r.compose_onto(t, g.angular, g.epsilon, false);
            let mut b = *a2;
            b.load_geom(copy, false);
            t_l_p(&b, t)
        }
        _ => TStatus::Failed,
    }
}

/// `DCM2_r_sym_lla(a1, a2)` (0xadac20): the root of a line of a symmetric pair with an angle bond `a1` (the line M
/// and its partner F) and the bond `a2` of M and the axis A. The function writes no root. O(1).
///
/// 1. v = slot 52 of the partner of `a2` (the axis) with `(true, true)`. y = `gm_direction(a1)` and z =
///    `gm_direction_f(a1)`; with the order byte (+40) of `a1` clear, the two change places.
/// 2. b = atan2(y * z, y % z), plus 2π if it is negative, and c = (cos, sin) of `b·0.5 + atan2(y)` (`sincos`): the
///    bisecting direction of the two lines.
/// 3. The root 2 of `a2` (root 1 of the dimension data, or the local root +56) gives c the vector (y, −x).
/// 4. The result is 2 if `v % c < 0`, else 1.
///
/// # Panics
///
/// If `a2` has no partner.
#[must_use]
pub fn r_sym_lla(a1: &BondData, a2: &BondData) -> i32 {
    let view = *a1.view();
    let v = a2.fixed().line_direction(&view, true, true);
    let (mut y, mut z) = (a1.gm_direction(), a1.gm_direction_f());
    if !a1.order {
        (y, z) = (z, y);
    }
    let start = d3u::maths::atan2(y.y, y.x);
    let mut angle = d3u::maths::atan2(y.cross(z), y.dot(z));
    if angle < 0.0 {
        angle += std::f64::consts::TAU;
    }
    let (sin, cos) = d3u::maths::sincos(angle * 0.5 + start);
    let mut c = Vec2::new(cos, sin);
    if a2.kept_root() == 2 {
        c = Vec2::new(c.y, -c.x);
    }
    i32::from(v.dot(c) < 0.0) + 1
}

/// `DCM2_r_sym_pp_d(a1, a2, a3)` (0xadb980): the root of the two points of a symmetric pair with the support `a1`
/// between them (the point M and its partner F) and the second support `a2` (from M or F to a third node P). `a3`
/// gives the axis A as its partner. O(1).
///
/// 1. L is A. If the types (+140) of the geometries that move of `a1` and `a2` are 0 (two points): L1 and L2 are
///    `DCM2_make_midstar_axis(M, F, r)` ([`make_midstar_axis`]) with r = 1 and 2, and u = slot 52 of A with `(true,
///    true)`. L is L2 if `|d2 × u| <= |d1 × u|` (`cmovbe`: a NaN also selects L2), else L1, with d1 and d2 the
///    directions of L1 and L2 (slot 52). If `−A > d · u` for the direction d of L, L becomes the line through its base
///    point (slot 51) with the direction −d (`DCM2_gm_make_identical(L, line, 1, false)`,
///    [`gm_make_line_identical`]).
/// 2. A copy of `a1` gets the geometry that moves of `a2` (`load_geom(g, false)`) and the partner L (`load_geom_f`).
/// 3. `DCM2_r_p_l(copy, null)` writes the roots of the copy. The result is `DCM2_r_2d(copy, a2, false, null)`.
///
/// The copy holds a pointer to the dimension data of `a1`, thus the writes of the copy go to the data of `a1`: the
/// port copies the data of the copy back to `a1`.
///
/// # Panics
///
/// As [`r_2d`] and [`r_p_l`], and if a bond has no geometry that moves or no partner.
pub fn r_sym_pp_d(a1: &mut BondData, a2: &mut BondData, a3: &BondData) -> i32 {
    let mut line = *a3.fixed();
    if a1.moving_kind.0 == 0 && a2.moving_kind.0 == 0 {
        line = nearer_midstar_axis(a1, a3);
    }
    let mut copy = *a1;
    copy.load_geom(*a2.moving(), false);
    copy.load_geom_f(line);
    let _ = r_p_l(&mut copy, None);
    let root = r_2d(&mut copy, a2, false, None);
    a1.dimension = copy.dimension;
    root
}

/// The midstar axis of the two ends of `a1` that is nearer to the direction of the axis A (the partner of `a3`), with
/// the direction of A: the step 1 of [`r_sym_pp_d`] and of [`r_sym_lld_a`]. O(1).
fn nearer_midstar_axis<'a>(a1: &BondData, a3: &BondData) -> BondGeometry<'a> {
    let g = a1.globals;
    let view = g.view;
    let l1 = make_midstar_axis(a1.moving(), a1.fixed(), 1, &view);
    let l2 = make_midstar_axis(a1.moving(), a1.fixed(), 2, &view);
    let u = a3.fixed().line_direction(&view, true, true);
    let c1 = l1.line_direction(&view, true, true).cross(u).abs();
    let c2 = l2.line_direction(&view, true, true).cross(u).abs();
    let mut chosen = if jbe(c2, c1) { l2 } else { l1 };
    let d = chosen.line_direction(&view, true, true);
    if -g.angular > d.dot(u) {
        let base = chosen.line_base_point(&view);
        let reversed = BondGeometry::new(
            GeometryKind::LINE,
            GeometryValue::Line {
                point: base,
                direction: -d,
            },
        );
        gm_make_line_identical(&mut chosen, &reversed, &g);
    }
    chosen
}

/// `DCM2_r_sym_lld_a(a1, a2, a3)` (0xadc700): the root of the two lines of a symmetric pair with the support `a1`
/// between them (the line M and its partner F, not an angle) and the second support `a2` (from M or F to a third node
/// P). `a3` gives the axis A as its partner. The function writes no root of the three bonds. O(1).
///
/// 1. L is the midstar axis of M and F that is nearer to A, with the direction of A (as the step 1 of
///    [`r_sym_pp_d`]).
/// 2. A new dimension data of the type 0 (DISTANCE) of the geometry that moves of `a2` and L
///    (`DCM2_dimension_data(manager, null, null, 0, g, L, 0)` and `initialise(true, g2 +138)`), and the bond B of it
///    with the order 1 and the value 0.0.
/// 3. `DCM2_r_l_l_d(B)` ([`r_l_l_d`]) with the byte g2 globals +138 set (the original restores the byte after the
///    call). The result is `root(1)` of the new dimension data: the side of L to the geometry that moves of `a2`.
///
/// # Panics
///
/// As [`r_l_l_d`], and if a bond has no geometry that moves or no partner.
#[must_use]
pub fn r_sym_lld_a(a1: &BondData, a2: &BondData, a3: &BondData) -> i32 {
    let line = nearer_midstar_axis(a1, a3);
    let mut data = DimensionData::new(
        ConstraintKind::DISTANCE,
        false,
        0.0,
        0,
        None,
        Some((a2.moving_kind, GeometryKind::LINE)),
    );
    data.initialise_roots(true);
    let globals = BondGlobals {
        root_writes: true,
        ..a1.globals
    };
    let mut b = BondData::with_root(Some(*a2.moving()), Some(line), Some(data), true, 1, 0.0, globals);
    let _ = r_l_l_d(&mut b);
    b.kept_root()
}

/// `DCM2_r_sym_lla_d(a1, a2, a3)` (0xadada0): the root of the two lines of a symmetric pair with the angle support
/// `a1` between them and the second support `a2` (from M or F to a third node P). `a3` gives the axis A. O(1).
///
/// The root r is [`r_sym_lla`]`(a1, a3)`. Then a partner of `a2` whose alias (slot 3) is not 0 (not a point) gives −1.
/// Else `DCM2_r_l_p(a2)` ([`r_l_p`]) writes the roots of `a2`, and its result −1 gives −1. Else the result is r.
///
/// # Panics
///
/// As [`r_sym_lla`] and [`r_l_p`].
pub fn r_sym_lla_d(a1: &BondData, a2: &mut BondData, a3: &BondData) -> i32 {
    let root = r_sym_lla(a1, a3);
    if a2.gm_alias_f().0 != 0 || r_l_p(a2) == -1 {
        return -1;
    }
    root
}

/// `DCM2_t_1s_1a(a1, a2, T)` (0xb2be00): the construction of a symmetry bond `a1` and an angle `a2` of a line. The
/// result is [`TStatus::Exact`]. O(1).
///
/// 1. R = identity, then `DCM2_t_l_l_a(a2, R, gm_value(a2))` ([`t_l_l_a`] with that centre).
/// 2. A copy of the geometry that moves of `a1` gets R (`DCM2_gm_transform`). Then T becomes `R ∘ T`
///    (`DCM2_transform_2d::apply` with A and E of the manager globals, and `false`).
/// 3. r = `DCM2_gm_reflect(gm_value_f(a1), axis)`, and p = `DCM2_gm_projected_point(r, copy, null)`. T gets the
///    translation `r − p`.
///
/// # Panics
///
/// If the geometry that moves is not a line (`DCM2_gm_projected_point` of the other types, task B.4), or if `a1` has no
/// axis.
pub fn t_1s_1a(a1: &BondData, a2: &BondData, t: &mut Transform2d) -> TStatus {
    let g = a1.globals;
    let view = g.view;
    let mut r = Transform2d::IDENTITY;
    t_l_l_a(a2, &mut r, Some(a2.gm_value()));
    let mut copy = BondGeometry {
        copy: true,
        ..*a1.moving()
    };
    copy.apply_transform(&r, &view);
    r.compose_onto(t, g.angular, g.epsilon, false);
    let reflected = gm_reflect(a1.gm_value_f(), axis(a1), &view);
    if copy.kind != GeometryKind::LINE {
        not_ported(
            &format!("DCM2_gm_projected_point onto the type {} in DCM2_t_1s_1a", copy.kind.0),
            0xb2_be00,
        );
    }
    let projected = ln_projected_point(reflected, &copy, &view);
    t.then_translate(reflected - projected);
    TStatus::Exact
}

/// `DCM2_t_1ax(a1, T, null)` (0xb2c310): T gets the turn of the axis (the geometry that moves of the axis bond `a1`
/// of a symmetry star, the type 41) onto the bisector of the two ends A (+8) and O (+48). O(1).
///
/// For a line A (the alias of slot 3 is not 0), with dA and dO the directions of A and O and dX of the axis (slot 172
/// with `(true, true)`), A and E of the manager globals (+96, +104), and k = dA × dO:
///
/// 1. With |k| > A: n is −`normalise(dA + dO)` if dA % dO > A, else `!normalise(dA − dO)` = (y, −x). The status is
///    2. Else n is dA, and the status is 1 if |k| > E, else 2. Each compare is `comisd` with `ja`, thus a NaN gives the
///    second form.
/// 2. c is the position of the axis (slot 169). r = `DCM2_gm_reflect_dir(dO, L)` with L = `DCM2_line(c, n)`, and
///    v = r % dA. If (v < 0) + 1 is not the root of the bond (`root(1)` of the dimension data, or +56), n becomes
///    (n.y, −n.x).
/// 3. In the apply state 0 (`DCM2_apply_transforms`), the directions of the axis and of A: with v < 0, the cross
///    products s = dA × n and w = dA0 × dX0, else the scalar products. If s > 0 and w > 0 do not agree (a value of 0
///    or less, also a NaN, is not more than 0), n becomes −n.
/// 4. T turns around c with the sine n × dX and the cosine n % dX (`then_rotate` with L, A, and E).
///
/// # Panics
///
/// For a point A: `DCM2_t_make_axis_angle_symmetric` comes with task B.4. And if `a1` has no partner or no third
/// geometry.
fn t_1ax(a1: &BondData, t: &mut Transform2d) -> TStatus {
    let g = a1.globals;
    let view = g.view;
    if a1.gm_alias_f().0 == 0 {
        not_ported("DCM2_t_make_axis_angle_symmetric of a point in DCM2_t_1ax", 0xb2_c310);
    }
    let (a, o) = (a1.fixed(), axis(a1));
    let m = a1.moving();
    let (da, d_o) = (a.direction(&view), o.direction(&view));
    let dx = m.direction(&view);
    let k = da.cross(d_o);
    let (mut n, status) = if k.abs() > g.angular {
        let n = if da.dot(d_o) > g.angular {
            -(da + d_o).normalised()
        } else {
            let s = (da - d_o).normalised();
            Vec2::new(s.y, -s.x)
        };
        (n, TStatus::Exact)
    } else if k.abs() > g.epsilon {
        (da, TStatus::Resolution)
    } else {
        (da, TStatus::Exact)
    };
    let c = m.value(&view);
    let line = BondGeometry::new(GeometryKind::LINE, GeometryValue::Line { point: c, direction: n });
    let v = reflect_dir(d_o, line.line_direction(&view, true, true)).dot(da);
    if i32::from(v < 0.0) + 1 != a1.kept_root() {
        n = Vec2::new(n.y, -n.x);
    }
    let view0 = ViewContext {
        state: ApplyState(0),
        ..view
    };
    let (dx0, da0) = (m.direction(&view0), a.direction(&view0));
    let (s, w) = if v < 0.0 {
        (da.cross(n), da0.cross(dx0))
    } else {
        (da.dot(n), da0.dot(dx0))
    };
    if jbe(s, 0.0) != jbe(w, 0.0) {
        n = -n;
    }
    t.then_rotate_composed(c, n.cross(dx), n.dot(dx), g.linear, g.angular, g.epsilon);
    status
}

/// `DCM2_t_1ax_1d(a1, a2, T)` (0xb2cc70): the construction of the axis bond `a1` of a symmetry star and a distance
/// `a2` of the axis. O(1).
///
/// 1. R = the identity, and s = `DCM2_t_1ax(a1, R, null)` (0xb2c310, the private `t_1ax`). With s = 0 the result
///    is 0.
/// 2. A copy of the axis (`DCM2_copy_geometry`) gets R (`DCM2_gm_transform`). B is the bond of the copy, the partner
///    of `a2`, its dimension end, and its value (the constructor 0x2bb550).
/// 3. The alias of the partner of `a2` (`gm_alias_f`): 0 (a point) gives `DCM2_t_l_p(B, R)` ([`t_l_p`]), 1 (a line)
///    gives `DCM2_t_l_l_d(B, R)` ([`t_l_l_d`]). With another alias, or with the status 0 of that construction, the
///    result is s, and T does not change.
/// 4. T becomes `R ∘ T` (`DCM2_transform_2d::apply` with A and E of the manager globals, and `false`), and the
///    result is the worse of s and the status of step 3.
///
/// # Panics
///
/// For a point A in `DCM2_t_1ax` (task B.4), and as [`t_l_p`] and [`t_l_l_d`].
pub fn t_1ax_1d(a1: &BondData, a2: &BondData, t: &mut Transform2d) -> TStatus {
    let g = a1.globals;
    let view = g.view;
    let mut r = Transform2d::IDENTITY;
    let status = t_1ax(a1, &mut r);
    if status == TStatus::Failed {
        return status;
    }
    let mut copy = BondGeometry {
        copy: true,
        ..*a1.moving()
    };
    copy.apply_transform(&r, &view);
    let mut b = *a2;
    b.load_geom(copy, false);
    let second = match a2.gm_alias_f().0 {
        0 => t_l_p(&b, &mut r),
        1 => t_l_l_d(&b, &mut r),
        _ => return status,
    };
    if second == TStatus::Failed {
        return status;
    }
    r.compose_onto(t, g.angular, g.epsilon, false);
    status.worse(second)
}

/// `DCM2_t_1x_1a(a1, a2, T)` (0xb2ce70): the construction of the axis bond `a1` of a symmetry star (the type 41: the
/// axis moves, A is the partner at +8, and O the third geometry at +48) and an angle `a2` of the axis. O(1).
///
/// 1. R, the copy of the axis, and `R ∘ T` as in [`t_1s_1a`].
/// 2. The point c and the status:
///    - A that is not a line (`gm_type_f`): c = (`gm_value_f(a1)` + slot 169 of O) · 0.5, the status 2.
///    - Two lines A and O that intersect (`DCM2_lines_intersect`): c is the intersection, the status 2.
///    - A copy parallel to A (`DCM2_geometries_parallel` with A of the manager globals +96): c =
///      (`gm_value_f(a1)` + slot 51 of O) · 0.5, and the status is 1, or 2 if the copy is parallel to A with the
///      tolerance E (+104).
///    - A identical to O (`DCM2_geometry::identical(A, O, L, A, false)`), and a copy perpendicular to A: c is the base
///      point of the copy (slot 51), the status 1.
///    - Else the status 0, with no translation.
/// 3. T gets the translation `c − p`, with p the projection of c onto the copy (`DCM2_gm_projected_point`).
///
/// # Panics
///
/// If the axis is not a line, or if `a1` has no partner or no third geometry.
pub fn t_1x_1a(a1: &BondData, a2: &BondData, t: &mut Transform2d) -> TStatus {
    let g = a1.globals;
    let view = g.view;
    let mut r = Transform2d::IDENTITY;
    t_l_l_a(a2, &mut r, Some(a2.gm_value()));
    let mut copy = BondGeometry {
        copy: true,
        ..*a1.moving()
    };
    copy.apply_transform(&r, &view);
    r.compose_onto(t, g.angular, g.epsilon, false);
    let (a, o) = (a1.fixed(), axis(a1));
    let half = |p: Vec2| {
        let sum = a1.gm_value_f() + p;
        Vec2::new(sum.x * 0.5, sum.y * 0.5)
    };
    let (centre, status) = if a1.gm_type_f() != GeometryKind::LINE {
        (half(o.value(&view)), TStatus::Exact)
    } else if let Some(x) = lines_intersect(a, o, &view) {
        (x, TStatus::Exact)
    } else if geometries_parallel(&copy, a, g.angular, &view) {
        let exact = geometries_parallel(&copy, a, g.epsilon, &view);
        (
            half(o.line_base_point(&view)),
            if exact { TStatus::Exact } else { TStatus::Resolution },
        )
    } else if identical(a, o, g.linear, g.angular, false, &view) && geometries_perpendicular(&copy, a, g.angular, &view)
    {
        (copy.line_base_point(&view), TStatus::Resolution)
    } else {
        return TStatus::Failed;
    };
    assert!(
        copy.kind == GeometryKind::LINE,
        "DCM2_gm_projected_point onto the type {} in DCM2_t_1x_1a (0xb2ce70) comes with task B.4",
        copy.kind.0
    );
    let projected = ln_projected_point(centre, &copy, &view);
    t.then_translate(centre - projected);
    status
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::construct::bond::tests::{data, globals, line, point};

    /// A symmetry bond: `moving` with its partner and the x axis as the third geometry.
    fn symmetry_bond(moving: BondGeometry<'static>, partner: BondGeometry<'static>) -> BondData<'static> {
        let axis = line((0.0, 0.0), (1.0, 0.0));
        BondData::new(Some(moving), Some(partner), None, true, 0.0, Some(axis), globals())
    }

    /// The point form of the root and of the construction moves the point on the line through its partner that is
    /// perpendicular to the axis.
    #[test]
    fn the_point_moves_on_the_perpendicular_through_the_partner() {
        let a1 = symmetry_bond(point(0.5, 2.0), point(1.0, -1.0));
        let b = perpendicular_bond(&a1);
        let view = globals().view;
        assert_eq!(b.fixed().value(&view), Vec2::new(1.0, -1.0));
        assert_eq!(b.fixed().line_direction(&view, true, true), Vec2::new(0.0, -1.0));
        let line_bond = symmetry_bond(line((0.0, 1.0), (1.0, 0.0)), line((0.0, -1.0), (1.0, 0.0)));
        let mut distance = BondData::new(
            Some(line((0.0, 1.0), (1.0, 0.0))),
            Some(point(0.0, 0.0)),
            Some(data(ConstraintKind::DISTANCE, 1.0)),
            true,
            1.0,
            None,
            globals(),
        );
        assert_eq!(r_1as_1d(&line_bond, &mut distance), 0, "a line gives the root 0");
    }

    /// The root of two parallel symmetric lines with a distance between them is the side of the line of the second
    /// support from the midstar axis, and the function writes no root of its bonds.
    #[test]
    fn the_distance_root_of_two_lines_is_the_side_of_the_second_line() {
        let axis = line((0.0, 0.0), (1.0, 0.0));
        let b3 = BondData::new(
            Some(line((0.0, 1.0), (1.0, 0.0))),
            Some(axis),
            None,
            true,
            0.0,
            None,
            globals(),
        );
        for (m, f, root) in [(1.0, -1.0, 1), (-1.0, 1.0, 2)] {
            let (lm, lf) = (line((0.0, m), (1.0, 0.0)), line((0.0, f), (1.0, 0.0)));
            let b1 = BondData::new(
                Some(lm),
                Some(lf),
                Some(data(ConstraintKind::DISTANCE, 2.0)),
                true,
                2.0,
                None,
                globals(),
            );
            let b2 = BondData::new(
                Some(lm),
                Some(line((0.0, 0.0), (0.0, 1.0))),
                Some(data(ConstraintKind::ANGLE, 0.0)),
                true,
                0.0,
                None,
                globals(),
            );
            assert_eq!(r_sym_lld_a(&b1, &b2, &b3), root, "the line y = {m}");
            assert_eq!(b1.kept_root(), 0);
            assert_eq!(b2.kept_root(), 0);
        }
    }

    /// The angle form turns the line, then moves it onto the reflection of the partner.
    #[test]
    fn the_symmetric_line_goes_through_the_reflection_of_its_partner() {
        let a1 = symmetry_bond(line((0.0, 2.0), (1.0, 0.0)), line((0.0, -1.0), (1.0, 0.0)));
        let angle = BondData::new(
            Some(line((0.0, 2.0), (1.0, 0.0))),
            Some(line((0.0, 0.0), (1.0, 0.0))),
            Some(data(ConstraintKind::ANGLE, 0.0)),
            true,
            0.0,
            None,
            globals(),
        );
        let mut t = Transform2d::IDENTITY;
        assert_eq!(t_1s_1a(&a1, &angle, &mut t), TStatus::Exact);
        let view = globals().view;
        let mut moved = *a1.moving();
        moved.apply_transform(&t, &view);
        let p = moved.line_base_point(&view);
        assert!((p.y - 1.0).abs() < 1.0e-12, "the line goes through y = 1: {p:?}");
    }

    /// The axis of two lines that cross at the origin turns onto one of their bisectors, and then moves to the
    /// distance of its bond to a point.
    #[test]
    fn the_axis_turns_onto_a_bisector_of_its_two_lines() {
        let axis = line((0.0, 0.0), (0.6, 0.8));
        let a = line((0.0, 0.0), (1.0, 1.0));
        let o = line((0.0, 0.0), (1.0, -1.0));
        let a1 = BondData::new(Some(axis), Some(a), None, true, 0.0, Some(o), globals());
        let mut r = Transform2d::IDENTITY;
        assert_eq!(t_1ax(&a1, &mut r), TStatus::Exact);
        let view = globals().view;
        let mut moved = axis;
        moved.apply_transform(&r, &view);
        let d = moved.line_direction(&view, true, true);
        assert!(
            d.x.abs() < 1.0e-12 || d.y.abs() < 1.0e-12,
            "the axis is a bisector: {d:?}"
        );
        let distance = BondData::new(
            Some(axis),
            Some(point(0.0, 3.0)),
            Some(data(ConstraintKind::DISTANCE, 0.0)),
            true,
            0.0,
            None,
            globals(),
        );
        let mut t = Transform2d::IDENTITY;
        assert_ne!(t_1ax_1d(&a1, &distance, &mut t), TStatus::Failed);
        let mut moved = axis;
        moved.apply_transform(&t, &view);
        let p = crate::system::compute::ln_projected_point(Vec2::new(0.0, 3.0), &moved, &view);
        assert!(
            (p - Vec2::new(0.0, 3.0)).length() < 1.0e-9,
            "the axis goes through the point: {p:?}"
        );
    }
}
