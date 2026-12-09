//! The roots of one bond with a third end: `DCM2_geometry_solver::root_from_one_three_ended` (0x58bf00), task B.4.
//!
//! A bond has a third end (+48) when a d node with three geometries loads it: the axis of SYMMETRIC, or the third
//! point of a midpoint star. The type of the bond (+92) selects the root family. This module has the midpoint root,
//! the symmetry roots of the type 40, the roots of the type 41 for two points, circles, or lines, and the
//! constructions of two symmetric lines and of the axis of two points. The roots of the relative transforms (64, 65)
//! are in [`super::relative_transform`].

use d3u::geom::Vec2;

use super::bond::BondData;
use super::dispatch::GeometrySolver;
use super::geometry::BondGeometry;
use super::points_lines::r_l_p;
use crate::branch::jbe;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::GeometryKind;
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;

/// π, the bound of the angle loops of `DCM2_r_o_dd` (0x7b6c50, the double at 0xb879c0, and −π at 0xb89880).
const PI: f64 = std::f64::consts::PI;
/// 2π, the step of the angle loops of `DCM2_r_o_dd` (the double at 0xb88090).
const TWO_PI: f64 = 2.0 * std::f64::consts::PI;
/// π/2, the limit of the angle of `DCM2_r_o_dd` (the double at 0xb879b0).
const QUARTER_TURN: f64 = std::f64::consts::FRAC_PI_2;

/// Panic for a root function that this port does not have yet.
fn not_ported(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) comes with task {task}")
}

impl GeometrySolver<'_> {
    /// The root of one bond with a third end: `DCM2_geometry_solver::root_from_one_three_ended()` (0x58bf00). O(1).
    ///
    /// | Type (+92) | Root |
    /// |---|---|
    /// | 14 | [`r_p_midpoint`] |
    /// | 40 | the type of the geometry that moves (+140): 0, 2, and 12 give [`r_p_p_symmetry`], 1 gives [`r_l_l_symmetry`], 3 gives [`r_e_e_symmetry`], 4 to 6 and 18 to 21 give [`r_pa_pa_symmetry`] |
    /// | 41 | the type of the partner: 0, 2, and 12 give [`r_l_pp_symmetry`], 1 gives [`r_l_ll_symmetry`], 3 gives 0 |
    /// | 42 | [`root_of_pattern_star`] |
    /// | 64, 65 | [`super::relative_transform::root_of_ert_star`] |
    /// | other | −1 |
    ///
    /// The types and the partner types that the table does not give also return −1.
    ///
    /// # Panics
    ///
    /// If the solver has no bond, and for the root functions of other tasks in the table.
    pub fn root_from_one_three_ended(&mut self) -> i32 {
        let b = &mut self.bonds[0];
        match b.kind.0 {
            14 => r_p_midpoint(b),
            40 => match b.moving_kind.0 {
                0 | 2 | 12 => r_p_p_symmetry(b),
                1 => r_l_l_symmetry(b),
                3 => r_e_e_symmetry(b),
                4..=6 | 18..=21 => r_pa_pa_symmetry(b),
                _ => -1,
            },
            41 => match b.gm_type_f().0 {
                0 | 2 | 12 => r_l_pp_symmetry(b),
                1 => r_l_ll_symmetry(b),
                3 => 0,
                _ => -1,
            },
            42 => root_of_pattern_star(b),
            64 | 65 => super::relative_transform::root_of_ert_star(b),
            _ => -1,
        }
    }
}

/// The construction of one bond with a third end: `DCM2_geometry_solver::compute_from_one_three_ended(T)` (0x58df90).
/// O(1).
///
/// - The type 40 (`SYMMETRY`) selects on the type of the geometry that moves (+140): a point and a circle (the
///   types 0, 2, and 12) give [`t_p_p_symmetry`], and a line gives [`t_l_l_symmetry`].
/// - The type 41 (`AXIS_SYMMETRY`) selects on the type of the partner: 0, 2, and 12 give [`t_l_pp_symmetry`]. A line
///   (1) gives [`t_l_ll_symmetry`] with the distance part (+121), else [`t_l_ll_angle_symmetry`]. An ellipse (3) gives
///   [`t_l_pp_symmetry`] with the distance part, and [`t_l_ll_symmetry`] with the angle part (+122).
/// - The type 42 (a pattern star) gives [`super::pattern_star::compute_pattern_star`] with `apply` (the byte +1656 of
///   the solver).
/// - The type 62 (`PATT2D_INT`) gives [`super::pattern_2d::compute_pattern_2d_star`].
///
/// # Panics
///
/// For the other types and partners of the table of the original (the ellipses and the curves of the type 40, the
/// curve partners of the type 41, the types 64, 65, 16, and 17): task B.4.
pub fn compute_from_one_three_ended(b: &BondData, t: &mut Transform2d, apply: bool) -> TStatus {
    match (b.kind.0, b.gm_type_f().0) {
        (40, _) if matches!(b.moving_kind.0, 0 | 2 | 12) => t_p_p_symmetry(b, t),
        (40, _) if b.moving_kind.0 == 1 => t_l_l_symmetry(b, t),
        (41, 0 | 2 | 12) => t_l_pp_symmetry(b, t),
        (41, 1) if b.distance_part => t_l_ll_symmetry(b, t),
        (41, 1) => t_l_ll_angle_symmetry(b, t),
        (41, 3) if b.distance_part => t_l_pp_symmetry(b, t),
        (41, 3) if b.angle_part => t_l_ll_symmetry(b, t),
        (42, _) => super::pattern_star::compute_pattern_star(b, t, apply),
        (62, _) => super::pattern_2d::compute_pattern_2d_star(b, t),
        (kind, partner) => not_ported(
            &format!("compute_from_one_three_ended of the type {kind} with the partner type {partner}"),
            0x58_df90,
            "B.4",
        ),
    }
}

/// `DCM2_t_p_p_lpattern(bond, T)` (0x7b5d60) and `t_p_p_lpattern` (0x7b4a60): move a point (+0) to the partner (+8)
/// plus m steps of the linear pattern (+48). O(1).
///
/// 1. u = slot 172 of the pattern (`direction(true, true)`), and m = slot 22 of the dimension data
///    ([`BondData::pattern_multiplier`]). The result is [`TStatus::Failed`] if m is 0.
/// 2. v = `pattern_value(true)`. The step is `(u·v)·m` (`D3U_vec2::operator*` two times).
/// 3. T gets the translation `(partner + step) − point` (`then_translate`), with `gm_value_f` and `gm_value`. The
///    result is [`TStatus::Exact`].
///
/// # Panics
///
/// If the bond has no third end.
pub fn t_p_p_lpattern(b: &BondData, t: &mut Transform2d) -> TStatus {
    let view = b.globals.view;
    let pattern = b.third.expect("DCM2_t_p_p_lpattern (0x7b5d60) needs a third end");
    let u = pattern.direction(&view);
    let m = b.pattern_multiplier;
    if m == 0 {
        return TStatus::Failed;
    }
    let v = pattern.pattern_value(&view);
    let step = (u * v) * f64::from(m);
    let target = b.gm_value_f() + step;
    t.then_translate(target - b.gm_value());
    TStatus::Exact
}

/// `DCM2_t_p_p_cpattern(bond, T)` (0x7bbb90): [`make_centre_cpatterned`] of the geometry that moves (+0), the partner
/// (+8), and the circular pattern (+48), with the multiplier of the bond ([`BondData::pattern_multiplier`]). The
/// result is 2 times the result of that function: [`TStatus::Exact`], or [`TStatus::Failed`] if m is 0. O(1).
///
/// # Panics
///
/// If m is not 0 and the bond has no third end.
pub fn t_p_p_cpattern(b: &BondData, t: &mut Transform2d) -> TStatus {
    let moved = make_centre_cpatterned(
        b.moving(),
        b.fixed(),
        b.third.as_ref(),
        b.pattern_multiplier,
        t,
        &b.globals,
    );
    if moved { TStatus::Exact } else { TStatus::Failed }
}

/// `DCM2_t_make_centre_cpatterned(A, P, C, data, T)` (0x7bb8d0): move the geometry A to the partner P turned m steps
/// around the centre of the circular pattern C. O(1).
///
/// 1. m is slot 22 of the dimension data with `(P, A)`, which the caller gives. The result is `false` if m is 0.
/// 2. c = `pattern_centre(true)` (slot 95) of C, and x = `(m · pattern_value(true)) · sense` (slot 96).
/// 3. R = `set_rotation(c, sin(−x), cos(x), L)` ([`Transform2d::set_rotation_about`]), with the library `cos` first.
/// 4. A copy of P (`DCM2_copy_geometry` with the transforms of P) gets R (`apply_transform`), and q is its value
///    (`value(true)`).
/// 5. The point of A is the projection of q onto A for a line (`DCM2_gm_projected_point`, thus
///    `DCM2_ln_projected_point`), else the position of A (slot 169).
/// 6. T gets the translation `q − point` (`then_translate`). The result is `true`.
///
/// # Panics
///
/// If m is not 0 and C is `None` or is not a pattern.
pub fn make_centre_cpatterned(
    a: &super::geometry::BondGeometry,
    p: &super::geometry::BondGeometry,
    c: Option<&super::geometry::BondGeometry>,
    m: i32,
    t: &mut Transform2d,
    g: &super::bond::BondGlobals,
) -> bool {
    if m == 0 {
        return false;
    }
    let view = g.view;
    let pattern = c.expect("DCM2_t_make_centre_cpatterned (0x7bb8d0) needs the circular pattern");
    let centre = pattern.value(&view);
    let crate::model::geometry::GeometryValue::Pattern { sense, .. } = pattern.value else {
        panic!("the third geometry of DCM2_t_make_centre_cpatterned (0x7bb8d0) is a pattern");
    };
    let x = (f64::from(m) * pattern.pattern_value(&view)) * f64::from(sense);
    let cos = d3u::maths::cos(x);
    let sin = d3u::maths::sin(-x);
    let mut r = Transform2d::IDENTITY;
    r.set_rotation_about(centre, sin, cos, g.linear);
    let mut copy = *p;
    copy.copy = true;
    copy.apply_transform(&r, &view);
    let q = copy.value(&view);
    let point = if a.kind == crate::model::kinds::GeometryKind::LINE {
        crate::system::compute::ln_projected_point(q, a, &view)
    } else {
        a.value(&view)
    };
    t.then_translate(q - point);
    true
}

/// `DCM2_t_l_pp_symmetry(bond, T)` (0xadc060): move the axis line (+0) so that the partner (+8) and the third end
/// (+48) are symmetric about it. The result is 2. O(1).
///
/// 1. R = the identity, and `t_make_axis_angle_sym_pp(line, partner, third, root, R)` with the root at +108 of the
///    dimension data (0 with no data): [`axis_angle_sym_pp`].
/// 2. A copy of the line (`DCM2_copy_geometry`) moves by R (`DCM2_gm_transform`), and T becomes `R ∘ T`
///    (`DCM2_transform_2d::apply` with A and E, manager globals +96 and +104).
/// 3. `t_make_axis_centre_sym_pp(copy, partner, third, T)`: T gets the translation `m − proj(m)`, with m =
///    `(p + q)·0.5` and proj the projection onto the copy (`DCM2_gm_projected_point`).
///
/// # Panics
///
/// If the bond has no third end or no partner.
pub fn t_l_pp_symmetry(b: &BondData, t: &mut Transform2d) -> TStatus {
    let g = b.globals;
    let view = g.view;
    let line = b.moving();
    let p = b.fixed().value(&view);
    let q = b
        .third
        .expect("DCM2_t_l_pp_symmetry (0xadc060) needs a third end")
        .value(&view);
    let root = b.dimension.map_or(0, |d| d.dword_108);
    let mut r = Transform2d::IDENTITY;
    axis_angle_sym_pp(line, p, q, root, &mut r, &g);
    // A `DCM2_copy_geometry` normalises the direction of the line before and after its own turn.
    let mut copy = BondGeometry { copy: true, ..*line };
    copy.slots
        .apply(view.state, &r, false, view.angular, view.epsilon, view.renorm);
    r.compose_onto(t, g.angular, g.epsilon, false);
    let m = (p + q) * 0.5;
    let projected = crate::system::compute::ln_projected_point(m, &copy, &view);
    t.then_translate(m - projected);
    TStatus::Exact
}

/// The root and the order root of a bond of the axis: root 1 of the dimension data (or the local root +56), and the
/// dword +108 of the dimension data (0 with no data). O(1).
fn axis_roots(b: &BondData) -> (i32, i32) {
    (b.kept_root(), b.dimension.map_or(0, |d| d.dword_108))
}

/// `DCM2_t_l_ll_angle_symmetry(bond, T)` (0xadb910): turn the axis line (+0) so that the partner line (+8) and the
/// third line (+48) are symmetric about it: [`axis_angle_sym_ll`] with the two roots (root 1 of the dimension data or
/// the local root +56, and the dword +108 of the dimension data or 0). The result
/// is 2. O(1).
///
/// # Panics
///
/// If the bond has no partner or no third end.
pub fn t_l_ll_angle_symmetry(b: &BondData, t: &mut Transform2d) -> TStatus {
    let third = b
        .third
        .expect("DCM2_t_l_ll_angle_symmetry (0xadb910) needs a third end");
    let (root, order) = axis_roots(b);
    axis_angle_sym_ll(b.moving(), b.fixed(), &third, root, order, t, &b.globals);
    TStatus::Exact
}

/// `DCM2_t_l_ll_symmetry(bond, T)` (0xadc1e0): move the axis line (+0) so that the partner line (+8) and the third
/// line (+48) are symmetric about it. O(1).
///
/// 1. With the byte +242, a line partner whose direction is parallel to the third (A > |u × w|), and two lines at
///    more than L apart (`|(base of the partner − base of the third) × u| > L`): with s = `u % w`, the result is 0 for
///    the root 2 and s > 0, and for the root 1 and s ≤ 0.
/// 2. R = the identity, then [`axis_angle_sym_ll`] with the two roots of [`t_l_ll_angle_symmetry`]. A copy of the axis
///    moves by
///    R (`DCM2_gm_transform`), and T becomes `R ∘ T` (`DCM2_transform_2d::apply` with A and E, and `false`).
/// 3. [`axis_centre_sym_ll`] of the copy. The result is 2.
///
/// # Panics
///
/// If the bond has no partner or no third end.
pub fn t_l_ll_symmetry(b: &BondData, t: &mut Transform2d) -> TStatus {
    let g = b.globals;
    let view = g.view;
    let (root, order) = axis_roots(b);
    let (partner, third) = (
        b.fixed(),
        b.third.expect("DCM2_t_l_ll_symmetry (0xadc1e0) needs a third end"),
    );
    let (u, w) = (partner.direction(&view), third.direction(&view));
    if b.byte_242 && partner.kind == GeometryKind::LINE && g.angular > u.cross(w).abs() {
        let (q, p) = (third.line_base_point(&view), partner.line_base_point(&view));
        if (p - q).cross(u).abs() > g.linear {
            let s = u.dot(w);
            let wrong = if root == 2 { s > 0.0 } else { jbe(s, 0.0) && root == 1 };
            if wrong {
                return TStatus::Failed;
            }
        }
    }
    let mut r = Transform2d::IDENTITY;
    axis_angle_sym_ll(b.moving(), partner, &third, root, order, &mut r, &g);
    let mut copy = BondGeometry {
        copy: true,
        ..*b.moving()
    };
    copy.slots
        .apply(view.state, &r, false, view.angular, view.epsilon, view.renorm);
    r.compose_onto(t, g.angular, g.epsilon, false);
    axis_centre_sym_ll(&copy, partner, &third, t, &g);
    TStatus::Exact
}

/// `t_make_axis_angle_sym_ll(axis, a, b, root, order, T)` (0xadb1a0): T gets the turn of the axis line onto the
/// bisector of the lines `a` and `b`. O(1).
///
/// With d0, da, and db the directions (slot 172 with `(1, 1)`) of the axis, `a`, and `b`, pa and pb the positions
/// (slot 169) of `a` and `b`, and A and E of the manager globals:
///
/// 1. With c = `da × db`: if `|c| ≤ A` (`jbe`), the point P is the intersection of the axis and `a`
///    (`DCM2_lines_intersect`) with the direction `−!da` if `da % db ≤ A`, else da. With no intersection, P is the
///    position of the axis and the direction is da. Else P = `pa + (((pb − pa) × db) / c)·da`, and the direction is
///    `normalise((da + db)·0.5)`, whose y becomes `(db.x² − da.x²)·0.25` or `(da.x² − db.x²)·0.25` for two
///    directions near the y axis (E > da.x² and E > db.x²) of opposite y signs.
/// 2. r = `DCM2_gm_reflect_dir(db, line)`: if `(A > r % da) + 1` is not the root, the direction becomes its `!`.
/// 3. With the order root 1 thru 4 (the dword +108), the direction inverts for the roots 1 and 2 if the scalar
///    product `s = n % da` is near not 0 and the sign is not the sign of the root, and for the roots 3 and 4 with the
///    cross product. With the order root 0, it inverts if `A > n % d0`.
/// 4. T turns around P with the sine `n × d0` and the cosine `n % d0` (`then_rotate` with L, A, and E).
pub fn axis_angle_sym_ll(
    axis: &super::geometry::BondGeometry,
    a: &super::geometry::BondGeometry,
    b: &super::geometry::BondGeometry,
    root: i32,
    order: i32,
    t: &mut Transform2d,
    g: &super::bond::BondGlobals,
) {
    let view = g.view;
    let (ang, eps) = (g.angular, g.epsilon);
    let d0 = axis.direction(&view);
    // The original reads slot 172 of the axis, `a`, and `b`, then of `a` and `b` again (the decompiled lines 49 thru
    // 57): a geometry with no cache calls the application at each read (measured with `gdb` in the feat session of
    // the seed 2686).
    let _ = a.direction(&view);
    let _ = b.direction(&view);
    let da = a.direction(&view);
    let db = b.direction(&view);
    let (pa, pb) = (a.value(&view), b.value(&view));
    let c = da.cross(db);
    let (p, mut n) = if jbe(c.abs(), ang) {
        match super::midstar::lines_intersect(axis, a, &view) {
            Some(x) if jbe(da.dot(db), ang) => (x, Vec2::new(-da.y, da.x)),
            Some(x) => (x, da),
            None => (axis.value(&view), da),
        }
    } else {
        let k = (pb - pa).cross(db) / c;
        let p = pa + Vec2::new(k * da.x, k * da.y);
        let sum = da + db;
        let mut m = Vec2::new(sum.x * 0.5, sum.y * 0.5);
        let (xa, xb) = (da.x * da.x, db.x * db.x);
        if eps > xa && eps > xb {
            if crate::branch::jb(da.y, 0.0) && db.y > 0.0 {
                m.y = (xa - xb) * 0.25;
            } else if da.y > 0.0 && db.y < 0.0 {
                m.y = (xb - xa) * 0.25;
            }
        }
        (p, m.normalised())
    };
    // `DCM2_gm_reflect_dir(db, line)` reads slot 52 of the line `DCM2_line(P, n)` with `(true, true)`.
    let line = super::geometry::BondGeometry::new(
        crate::model::kinds::GeometryKind::LINE,
        crate::model::geometry::GeometryValue::Line { point: p, direction: n },
    );
    let r = reflect_dir(db, line.line_direction(&view, true, true));
    if i32::from(ang > r.dot(da)) + 1 != root {
        n = Vec2::new(n.y, -n.x);
    }
    let flip = if order == 0 {
        ang > n.dot(d0)
    } else if order <= 2 {
        let s = n.dot(da);
        !(jbe(s.abs(), ang) || ((jbe(s, ang) || order != 2) && (order != 1 || jbe(ang, s))))
    } else {
        let s = n.cross(da);
        !(jbe(s.abs(), ang) || ((jbe(s, ang) || order != 4) && (jbe(ang, s) || order != 3)))
    };
    if flip {
        n = Vec2::new(-n.x, -n.y);
    }
    let cosine = n.dot(d0);
    let sine = n.cross(d0);
    t.then_rotate_composed(p, sine, cosine, g.linear, ang, eps);
}

/// `t_make_axis_centre_sym_ll(axis, a, b, T)` (0xada150): T gets the translation of the axis line onto the centre of
/// the lines `a` and `b`. O(1).
///
/// With da and db the directions (slot 172 with `(1, 1)`) and pa and pb the positions (slot 169) of `a` and `b`, and
/// c = `da × db`: if `|c| > A`, the centre is the intersection `pa + (((pb − pa) × db) / c)·da`. Else, if the axis is
/// not perpendicular to `a` (`DCM2_geometries_perpendicular` with A), the centre is `(pa + pb)·0.5`. Else T does not
/// change. T gets the translation `centre − p`, with p the projection of the centre onto the axis.
pub fn axis_centre_sym_ll(
    axis: &super::geometry::BondGeometry,
    a: &super::geometry::BondGeometry,
    b: &super::geometry::BondGeometry,
    t: &mut Transform2d,
    g: &super::bond::BondGlobals,
) {
    let view = g.view;
    let (da, db) = (a.direction(&view), b.direction(&view));
    let (pa, pb) = (a.value(&view), b.value(&view));
    let c = da.cross(db);
    let centre = if c.abs() > g.angular {
        let k = (pb - pa).cross(db) / c;
        pa + Vec2::new(k * da.x, k * da.y)
    } else if !crate::system::failure::rig::geometries_perpendicular(axis, a, g.angular, &view) {
        let sum = pa + pb;
        Vec2::new(sum.x * 0.5, sum.y * 0.5)
    } else {
        return;
    };
    let projected = crate::system::compute::ln_projected_point(centre, axis, &view);
    t.then_translate(centre - projected);
}

/// `DCM2_t_p_p_symmetry(bond, T)` (0xada5a0): move the point or the circle (+0) onto the reflection of the partner
/// (+8) in the third end (+48), the axis. The result is 2. O(1).
///
/// With p the position of the partner and q the position of the geometry that moves (slot 169, `value(true)`, read
/// in this sequence), T gets the translation `DCM2_gm_reflect(p, axis) − q` (`then_translate`). The call
/// `globals_seed` of the original has no side effect.
///
/// # Panics
///
/// If the bond has no partner or no third end.
pub fn t_p_p_symmetry(b: &BondData, t: &mut Transform2d) -> TStatus {
    let axis = b.third.expect("DCM2_t_p_p_symmetry (0xada5a0) needs the axis (+48)");
    let view = b.globals.view;
    let p = b.fixed().value(&view);
    let reflected = crate::system::rigid_star::gm_reflect(p, &axis, &view);
    let q = b.moving().value(&view);
    t.then_translate(reflected - q);
    TStatus::Exact
}

/// `DCM2_t_l_l_symmetry(bond, T)` (0xadc010): move the line (+0) onto the reflection of the partner (+8) in the third
/// end (+48), the axis. The result is 2. O(1).
///
/// The root is root 1 of the dimension data, or the local root (+56) with no data. Then
/// [`t_make_ll_symmetric`]. The call `globals_seed` of the original has no side effect.
///
/// # Panics
///
/// If the bond has no partner or no third end.
pub fn t_l_l_symmetry(b: &BondData, t: &mut Transform2d) -> TStatus {
    let axis = b.third.expect("DCM2_t_l_l_symmetry (0xadc010) needs the axis (+48)");
    t_make_ll_symmetric(b.moving(), b.fixed(), &axis, b.kept_root(), t, &b.globals);
    TStatus::Exact
}

/// `t_make_ll_symmetric(a, b, axis, root, T)` (0xadbe40): T gets the move of the line `a` onto the reflection of the
/// line `b` in the axis. O(1).
///
/// 1. R = the identity, and [`t_make_angle_symmetric`] of `(a, b, axis, root, R)`.
/// 2. A copy of `a` (`DCM2_copy_geometry`) moves by R (`DCM2_gm_transform`).
/// 3. p = `DCM2_gm_reflect(q, axis)` with q the position of `b` (slot 169, `value(true)`). R gets the translation
///    `p − DCM2_gm_projected_point(p, copy)` (`then_translate`).
/// 4. T becomes `R ∘ T` (`DCM2_transform_2d::apply` with A and E of the manager globals of `a`, +96 and +104, and
///    `false`).
pub fn t_make_ll_symmetric(
    a: &super::geometry::BondGeometry,
    b: &super::geometry::BondGeometry,
    axis: &super::geometry::BondGeometry,
    root: i32,
    t: &mut Transform2d,
    g: &super::bond::BondGlobals,
) {
    let view = g.view;
    let mut r = Transform2d::IDENTITY;
    t_make_angle_symmetric(a, b, axis, root, &mut r, g);
    let mut copy = super::geometry::BondGeometry { copy: true, ..*a };
    copy.slots
        .apply(view.state, &r, false, view.angular, view.epsilon, view.renorm);
    let q = b.value(&view);
    let p = crate::system::rigid_star::gm_reflect(q, axis, &view);
    let projected = crate::system::compute::ln_projected_point(p, &copy, &view);
    r.then_translate(p - projected);
    r.compose_onto(t, g.angular, g.epsilon, false);
}

/// `DCM2_t_make_angle_symmetric(a, b, axis, root, T)` (0xada370): T gets the turn of the line `a` onto the reflected
/// direction of the line `b`. O(1).
///
/// With r = `DCM2_gm_reflect_dir(w, axis)` of the direction w of `b` (slot 172 with `(1, 1)`), and −r for the root
/// 2: T turns around the position of `a` (slot 169) with the sine `r * v` and the cosine `r % v`, with v the direction
/// of `a` (`then_rotate` with L, A, and E of the manager globals of `a`). The reads occur in this sequence: w, the
/// axis direction, v, and the position of `a`.
pub fn t_make_angle_symmetric(
    a: &super::geometry::BondGeometry,
    b: &super::geometry::BondGeometry,
    axis: &super::geometry::BondGeometry,
    root: i32,
    t: &mut Transform2d,
    g: &super::bond::BondGlobals,
) {
    let view = g.view;
    let w = b.direction(&view);
    let mut r = reflect_dir(w, axis.line_direction(&view, true, true));
    if root == 2 {
        r = Vec2::new(-r.x, -r.y);
    }
    let v = a.direction(&view);
    let cosine = r.dot(v);
    let sine = r.cross(v);
    t.then_rotate_composed(a.value(&view), sine, cosine, g.linear, g.angular, g.epsilon);
}

/// `t_make_axis_angle_sym_pp(line, p, q, root, T)` (0xad9e90): T gets the turn of the line onto the direction n of
/// the perpendicular bisector of the points p and q. O(1).
///
/// With d the direction of the line (slot 172 with `(1, 1)`) and n = `!(p − q)` = `((p − q).y, −(p − q).x)`: if
/// `Lg ≤ |n|` (`comisd` with `jbe`, thus a NaN length continues), n becomes `n / |n|` (`operator/=`). Else T does
/// not change. The root 0 inverts n if not `0 ≤ d % n` (`comisd` with `jbe`), and the root 2 always inverts n. Then
/// T turns around the point of the line (slot 169) with the sine `n × d` and the cosine `n % d`
/// (`then_rotate` with L, A, and E).
pub fn axis_angle_sym_pp(
    line: &super::geometry::BondGeometry,
    p: Vec2,
    q: Vec2,
    root: i32,
    t: &mut Transform2d,
    g: &super::bond::BondGlobals,
) {
    let view = g.view;
    let d = line.line_direction(&view, true, true);
    let w = p - q;
    let n = Vec2::new(w.y, -w.x);
    let len = n.length();
    if !crate::branch::jbe(g.accuracy, len) {
        return;
    }
    let mut n = Vec2::new(n.x / len, n.y / len);
    let invert = match root {
        0 => !crate::branch::jbe(0.0, d.dot(n)),
        2 => true,
        _ => false,
    };
    if invert {
        n = Vec2::new(-n.x, -n.y);
    }
    let cosine = n.dot(d);
    let sine = n.cross(d);
    t.then_rotate_composed(line.value(&view), sine, cosine, g.linear, g.angular, g.epsilon);
}

/// `DCM2_r_p_midpoint(bond)` (0x721d20): the root of a midpoint of g1 and g2, with the third point g3 at +48. The
/// result is 0. O(1).
///
/// If the partner g2 has the alias 0 (a point), the root is 1. Else (two lines) the function makes two copies of the
/// bond: g1 with the partner g3, and g2 with the partner g3. `DCM2_r_l_p` measures the side of g3 for each copy, and
/// each side is the root 1 of the dimension data (or the local root +56 with no data). The root is 1 if the two
/// sides are equal, else 2.
///
/// The copies keep the pointer of the original to the dimension data. Thus each root write goes to the same data:
/// the port carries the data from one copy to the next.
///
/// # Panics
///
/// If the bond has no third end, or for a dimension point of `DCM2_r_l_p` (task G.7).
pub fn r_p_midpoint(b: &mut BondData) -> i32 {
    if b.gm_alias_f().0 == 0 {
        b.set_root(1);
        return 0;
    }
    let third = b.third.expect("the midpoint root needs the third point (+48)");
    let fixed = b.fixed.expect("the midpoint root needs g2 (+8)");
    let side = |copy: &BondData| copy.dimension.map_or(copy.local_root, |d| d.root(1));
    let mut first = *b;
    first.load_geom_f(third);
    r_l_p(&mut first);
    let v1 = side(&first);
    let mut second = *b;
    second.dimension = first.dimension;
    second.load_geom(fixed, false);
    second.load_geom_f(third);
    r_l_p(&mut second);
    let v2 = side(&second);
    b.dimension = second.dimension;
    b.set_root(i32::from(v1 != v2) + 1);
    0
}

/// The case 42 (a bond of a pattern star) of `root_from_one_three_ended` (0x58bf00). O(1).
///
/// - The geometry that moves (+140) is a linear pattern (16): the type of the partner selects `DCM2_r_t_pp`
///   (0x7b5eb0, the types 0, 2, and 12), `DCM2_r_t_ll` (0x7b60f0, the type 1), or `DCM2_r_t_ee` (0x7b6110, the type
///   3). `DCM2_r_t_pp` and `DCM2_r_t_ll` write the root 1 (`set_root(1)`) and give 0. `DCM2_r_t_ee` writes the root
///   1 and gives −1. Other partners give −1. `x2_comsol_pattern` gets
///   `DCM2_r_t_ll` in step 1219.
/// - A circular pattern (17): bit 0 of +132 is set (the constructor writes 3), thus the type of the partner selects
///   a function of the `DCM2_r_o_*` family. `DCM2_r_o_pp` (0x7b6c40, the types 0, 2, and 12) gives 0 and writes no
///   root. `DCM2_r_o_ll` (0x7b71e0, the type 1) is [`r_o_dd`]. `DCM2_r_o_ee` (0x7b71f0, the type 3) calls [`r_o_dd`]
///   and gives −1. `DCM2_r_o_papa` (0x7b7210, the types 4 to 6) writes the root 1 and gives 0. Other partners give
///   −1.
/// - A circular pattern with a clear bit 0 of +132 (a closed pattern, [`BondData::open_pattern`] is `false`): the
///   types 0, 2, and 12 give `DCM2_r_oc_pp` (0x7b7540), which gives 0. The type 1 gives [`r_oc_ll`]. The types 3 to
///   6 give −1 with the angle part (+122), else `DCM2_r_oc_pp`. Other partners give −1.
/// - Each other geometry that moves (an end of the star) gives 0 and writes no root.
///
/// # Panics
///
/// As [`r_o_dd`].
pub fn root_of_pattern_star(b: &mut BondData) -> i32 {
    match (b.moving_kind.0, b.gm_type_f().0) {
        (16, 0..=2 | 12) => {
            b.set_root(1);
            0
        }
        // `DCM2_r_t_ee` (0x7b6110): the root 1, and the result −1.
        (16, 3) => {
            b.set_root(1);
            -1
        }
        (16, _) => -1,
        (17, kind) if !b.open_pattern => match kind {
            0 | 2 | 12 => 0,
            1 => r_oc_ll(b),
            3..=6 if b.angle_part => -1,
            3..=6 => 0,
            _ => -1,
        },
        (17, 0 | 2 | 12) => 0,
        (17, 1) => r_o_dd(b),
        (17, 3) => {
            r_o_dd(b);
            -1
        }
        (17, 4..=6) => {
            b.set_root(1);
            0
        }
        (17, _) => -1,
        _ => 0,
    }
}

/// `DCM2_r_o_dd(bond)` (0x7b6c50): the root of a circular pattern (+0) between the two lines (or the two ellipses)
/// of a pattern star, the partner (+8) and the third end (+48). The function gives 0. O(1).
///
/// With u1, u2 the directions (slot 172, `direction(true, true)`), p1, p2 the positions (slot 169), and c the centre
/// of the pattern (slot 95), d1 = (p1 − c) % (u1.y, −u1.x) and d2 = (p2 − c) % (u2.y, −u2.x). The sense s is slot 96,
/// v is `pattern_value(true)` (slot 86), m is the multiplier of the two ends (slot 22 of the dimension data), and the
/// application value is slot 105 (`app_supplies_value`). Slot 101 (`an_angular_line`) of the two ends is `false`:
/// only a `DCM2_angular_line` gives `true`, and the bonds of the port have no such line.
///
/// 1. If L ≤ |d1| or L ≤ |d2| (`comisd` with `jbe`, thus a NaN takes this branch), for the linear resolution L
///    (manager globals +88): without an application value, the root is 1 + (−A > ((d2·n2) × u2)·((d1·n1) × u1)),
///    with n = (u.y, −u.x) and the angular resolution A (+96). With an application value, step 3 with k = 0.
/// 2. Else (the two ends go through the centre): step 3 with k = 2 and an application value, else step 4 with k = 2.
/// 3. x = s·(−v·m), and (c, s') = `sincos(x)` (`DCM2_transform_2d::set_rotation(x)`). The vector
///    w = (u1.y·s' + u1.x·c, u1.y·c + u1.x·(−s')) (`addpd`) must be aligned with u2 (`DCM2_vec_2d::is_aligned`,
///    w % u2 > A). The root is 1 + k + (not aligned).
/// 4. a = `atan2(u1 × u2, u1 % u2)`, negated for s = −1, and i = a − m·v in (−π, π] (the two loops of the original).
///    The root is 1 + k + (|i| > 1.570796326794897).
pub fn r_o_dd(b: &mut BondData) -> i32 {
    let g = b.globals;
    let view = g.view;
    let third = b.third.expect("DCM2_r_o_dd (0x7b6c50) needs the third end (+48)");
    let (u1, p1) = (b.fixed().direction(&view), b.fixed().value(&view));
    let (u2, p2) = (third.direction(&view), third.value(&view));
    let pattern = b.moving();
    let centre = pattern.value(&view);
    let GeometryValue::Pattern {
        sense, app_supplies, ..
    } = pattern.value
    else {
        panic!("the geometry that moves in DCM2_r_o_dd (0x7b6c50) is a pattern");
    };
    let n1 = Vec2::new(u1.y, -u1.x);
    let d1 = (p1 - centre).dot(n1);
    let n2 = Vec2::new(u2.y, -u2.x);
    let d2 = (p2 - centre).dot(n2);
    let m = f64::from(b.ends_multiplier);
    let off_centre = jbe(g.linear, d1.abs()) || jbe(g.linear, d2.abs());
    let root = if off_centre && !app_supplies {
        let first = (n1 * d1).cross(u1);
        i32::from(-g.angular > (n2 * d2).cross(u2) * first)
    } else {
        let k = if off_centre { 0 } else { 2 };
        let flipped = if app_supplies {
            let x = f64::from(sense) * (-pattern.pattern_value(&view) * m);
            let (s, c) = d3u::maths::sincos(x);
            let w = Vec2::new((u1.y * s) + (u1.x * c), (u1.y * c) + (u1.x * -s));
            jbe(w.dot(u2), g.angular)
        } else {
            let step = m * pattern.pattern_value(&view);
            let a = d3u::maths::atan2(u1.cross(u2), u1.dot(u2));
            let mut i = (if sense == -1 { -a } else { a }) - step;
            while i > PI {
                i -= TWO_PI;
            }
            while i <= -PI {
                i += TWO_PI;
            }
            i.abs() > QUARTER_TURN
        };
        k + i32::from(flipped)
    };
    b.set_root(root + 1);
    0
}

/// `DCM2_r_oc_ll(bond)` (0x7b7550): the root of a closed circular pattern (+0) between the two lines of a pattern
/// star, the partner (+8) and the third end (+48). O(1).
///
/// Slot 101 (`an_angular_line`) of the two lines is `false` in the port (refer to [`r_o_dd`]). With u1, u2 the
/// directions (slot 172), p1, p2 the positions (slot 169), and c the centre of the pattern (slot 95): a = (c − p1) ×
/// u1 and b = (c − p2) × u2. If L > |a| and L > |b| (L the linear resolution), the result is [`r_o_dd`]. Else k =
/// (L > b) XOR (L > a), the root is k + 1, and the result is k.
///
/// # Panics
///
/// If the bond has no third end, and as [`r_o_dd`].
pub fn r_oc_ll(b: &mut BondData) -> i32 {
    let g = b.globals;
    let view = g.view;
    let third = b.third.expect("DCM2_r_oc_ll (0x7b7550) needs the third end (+48)");
    let (u1, p1) = (b.fixed().direction(&view), b.fixed().value(&view));
    let (u2, p2) = (third.direction(&view), third.value(&view));
    let centre = b.moving().value(&view);
    let first = (centre - p1).cross(u1);
    let second = (centre - p2).cross(u2);
    if g.linear > first.abs() && g.linear > second.abs() {
        return r_o_dd(b);
    }
    let k = i32::from((g.linear > second) ^ (g.linear > first));
    b.set_root(k + 1);
    k
}

/// `DCM2_r_p_p_symmetry(bond)` (0xada650): the root of two symmetric points or circles. The function gives 0 and
/// writes no root. O(1).
#[must_use]
pub const fn r_p_p_symmetry(_b: &BondData) -> i32 {
    0
}

/// `DCM2_r_l_l_symmetry(bond)` (0xada660): the root of two symmetric lines. O(1).
///
/// The direction of the partner reflects in the axis (`DCM2_gm_reflect_dir`, 0x5c87e0). Then the root is 2 if the
/// angular resolution is more than the scalar product of that reflection and the direction of the line that moves
/// (`comisd` with `setnbe`, thus 1 for a NaN). Else the root is 1. `set_root` writes it. The result is 0.
///
/// # Panics
///
/// If the bond has no third end.
pub fn r_l_l_symmetry(b: &mut BondData) -> i32 {
    let axis = b.third.expect("the symmetry root needs the axis (+48)");
    let reflected = reflect_dir(b.gm_direction_f(), axis.line_direction(b.view(), true, true));
    let dot = reflected.dot(b.gm_direction());
    let root = i32::from(b.globals.angular > dot) + 1;
    b.set_root(root);
    0
}

/// `DCM2_r_e_e_symmetry(bond)` (0xada6e0): the root of two symmetric ellipses. O(1).
///
/// The direction of the partner (`gm_direction_f`, the major axis) reflects in the axis (`DCM2_gm_reflect_dir`,
/// 0x5c87e0). Then the root is 2 if the scalar product of that reflection and the direction of the ellipse that moves
/// is less than 0 (`v2 < 0.0`, thus 1 for a NaN). Else the root is 1. `set_root` writes it. The result is 0.
///
/// # Panics
///
/// If the bond has no third end.
pub fn r_e_e_symmetry(b: &mut BondData) -> i32 {
    let axis = b.third.expect("the symmetry root needs the axis (+48)");
    let reflected = reflect_dir(b.gm_direction_f(), axis.line_direction(b.view(), true, true));
    let dot = reflected.dot(b.gm_direction());
    b.set_root(i32::from(dot < 0.0) + 1);
    0
}

/// `DCM2_r_l_pp_symmetry(bond)` (0xada7b0): the root of the axis of two symmetric points or circles. The line that
/// moves is the axis, the partner (+8) is one end, and the third end (+48) is the other end. The result is 0. O(1).
///
/// 1. `u = !(F − T)`, with `F` and `T` the positions (slot 169, `value(true)`) of the partner and of the third end.
///    `D3U_vec2::operator!` gives `(y, −x)`.
/// 2. If the linear accuracy (g2 globals +88) is more than `|u|` (`comisd` with `ja`), the root is 0.
/// 3. Else `u /= |u|`, and the root is 2 if `−E` (manager globals +104) is more than the scalar product of the axis
///    direction (slot 172) and `u` (`setnbe`, thus 1 for a NaN). Else the root is 1.
///
/// The function writes the root directly into the dword +108 of the dimension data, not through `set_root`.
///
/// # Panics
///
/// If the bond has no partner, no third end, or no dimension data.
pub fn r_l_pp_symmetry(b: &mut BondData) -> i32 {
    let third = b
        .third
        .expect("the symmetry root of the axis needs the third end (+48)");
    let partner = b.fixed.expect("the symmetry root of the axis needs the partner (+8)");
    let v = partner.value(b.view()) - third.value(b.view());
    let normal = d3u::geom::Vec2::new(v.y, -v.x);
    let length = normal.length();
    let mut root = 0;
    if crate::branch::jbe(b.globals.accuracy, length) {
        let u = d3u::geom::Vec2::new(normal.x / length, normal.y / length);
        let dot = b.moving().direction(b.view()).dot(u);
        root = i32::from(-b.globals.epsilon > dot) + 1;
    }
    b.dimension
        .as_mut()
        .expect("the symmetry root of the axis writes the dimension data (+16)")
        .dword_108 = root;
    0
}

/// `DCM2_r_l_ll_symmetry(bond)` (0xada8c0): the root of the axis of two symmetric lines. The line that moves is the
/// axis, and the partner (+8) is one of the two lines. The function does not read the third end (+48). The result is
/// 0. O(1).
///
/// With d1 and d2 the directions (slot 172 with `(1, 1)`) of the axis and of the partner, s = `d1 % d2`, c =
/// `d1 * d2`, and A the angular resolution (manager globals +96 of the axis):
///
/// - `s > A` (`comisd` with `ja`) gives the root 1.
/// - Else `−A > s` (`ja`) gives the root 2.
/// - Else the root is 4 if `c ≤ A` (`ucomisd` with `setbe`, thus 4 for a NaN), and 3 if not.
///
/// The function writes the root directly into the dword +108 of the dimension data, not through `set_root`.
///
/// # Panics
///
/// If the bond has no partner or no dimension data.
pub fn r_l_ll_symmetry(b: &mut BondData) -> i32 {
    let d1 = b.moving().direction(b.view());
    let d2 = b.fixed().direction(b.view());
    let s = d1.dot(d2);
    let c = d1.cross(d2);
    let a = b.globals.angular;
    let root = if s > a {
        1
    } else if -a > s {
        2
    } else {
        i32::from(crate::branch::jbe(c, a)) + 3
    };
    b.dimension
        .as_mut()
        .expect("the symmetry root of the axis writes the dimension data (+16)")
        .dword_108 = root;
    0
}

/// `DCM2_r_pa_pa_symmetry(bond)` (0xada750): the root of two symmetric curves. `set_root(1)`, and the result is 0.
/// O(1).
pub fn r_pa_pa_symmetry(b: &mut BondData) -> i32 {
    b.set_root(1);
    0
}

/// `DCM2_gm_reflect_dir(a, axis)` (0x5c87e0) with the axis direction `u` (slot 52 of the axis with `(true, true)`):
/// `(a % u)·u − (a * u)·n`, with `n = (u.y, −u.x)`. The products of D3U are `%` (the scalar product) and `*` (the
/// cross product). O(1).
#[must_use]
pub fn reflect_dir(a: d3u::geom::Vec2, u: d3u::geom::Vec2) -> d3u::geom::Vec2 {
    let n = d3u::geom::Vec2::new(u.y, -u.x);
    let cross = a.cross(u);
    let normal = d3u::geom::Vec2::new(cross * n.x, cross * n.y);
    let dot = a.dot(u);
    let along = d3u::geom::Vec2::new(dot * u.x, dot * u.y);
    along - normal
}

#[cfg(test)]
mod tests {
    use d3u::geom::Vec2;

    use super::*;
    use crate::construct::bond::tests::{data, globals, line, point};
    use crate::construct::geometry::BondGeometry;
    use crate::model::kinds::ConstraintKind;

    /// A bond of the type 40 between two geometries, with the axis as its third end.
    fn bond(moving: BondGeometry<'static>, fixed: BondGeometry<'static>) -> BondData<'static> {
        let axis = line((0.0, 0.0), (1.0, 0.0));
        let mut b = BondData::new(
            Some(moving),
            Some(fixed),
            Some(data(ConstraintKind::SYMMETRIC, 0.0)),
            true,
            0.0,
            None,
            globals(),
        );
        b.kind = ConstraintKind(40);
        b.third = Some(axis);
        b
    }

    #[test]
    fn the_reflection_in_the_x_axis_negates_y() {
        let r = reflect_dir(Vec2::new(0.6, 0.8), Vec2::new(1.0, 0.0));
        assert_eq!(r, Vec2::new(0.6, -0.8));
    }

    #[test]
    fn two_points_give_the_root_zero_and_write_no_root() {
        let mut solver = GeometrySolver::new(vec![bond(point(0.5, 1.0), point(1.0, -1.5))]);
        let before = solver.bonds[0].dimension;
        assert_eq!(solver.root_from_one_three_ended(), 0);
        assert_eq!(solver.bonds[0].dimension, before);
    }

    #[test]
    fn two_mirror_lines_give_the_root_one_and_two_parallel_lines_the_root_two() {
        let mut mirror = GeometrySolver::new(vec![bond(line((0.0, 1.0), (0.6, 0.8)), line((0.0, -1.0), (0.6, -0.8)))]);
        assert_eq!(mirror.root_from_one_three_ended(), 0);
        assert_eq!(mirror.bonds[0].kept_root(), 1);
        let mut same = GeometrySolver::new(vec![bond(line((0.0, 1.0), (0.6, 0.8)), line((0.0, -1.0), (-0.6, 0.8)))]);
        assert_eq!(same.root_from_one_three_ended(), 0);
        assert_eq!(same.bonds[0].kept_root(), 2);
    }

    #[test]
    fn the_root_of_the_axis_gives_the_side_of_the_two_points_in_the_dword_108() {
        let axis = |dx: f64| line((0.0, 0.0), (dx, 0.0));
        let root = |moving: BondGeometry, f: (f64, f64), t: (f64, f64)| {
            let mut b = BondData::new(
                Some(moving),
                Some(point(f.0, f.1)),
                Some(data(ConstraintKind::SYMMETRIC, 0.0)),
                true,
                0.0,
                Some(point(t.0, t.1)),
                globals(),
            );
            b.kind = ConstraintKind(41);
            let mut solver = GeometrySolver::new(vec![b]);
            assert_eq!(solver.root_from_one_three_ended(), 0);
            solver.bonds[0].dimension.expect("the data").dword_108
        };
        // u = !(F − T) = !((0, 2)) = (2, 0): the scalar product with (1, 0) is 2, thus the root 1.
        assert_eq!(root(axis(1.0), (1.0, 1.0), (1.0, -1.0)), 1);
        assert_eq!(root(axis(-1.0), (1.0, 1.0), (1.0, -1.0)), 2);
        assert_eq!(root(axis(1.0), (1.0, 1.0), (1.0, 1.0)), 0, "two equal points");
    }

    #[test]
    fn the_root_of_the_axis_of_two_lines_gives_the_quadrant_of_the_partner_in_the_dword_108() {
        let root = |partner: (f64, f64)| {
            let mut b = BondData::new(
                Some(line((0.0, 0.0), (1.0, 0.0))),
                Some(line((0.0, 1.0), partner)),
                Some(data(ConstraintKind::SYMMETRIC, 0.0)),
                true,
                0.0,
                Some(line((0.0, -1.0), (1.0, 0.0))),
                globals(),
            );
            b.kind = ConstraintKind(41);
            let mut solver = GeometrySolver::new(vec![b]);
            assert_eq!(solver.root_from_one_three_ended(), 0);
            solver.bonds[0].dimension.expect("the data").dword_108
        };
        assert_eq!(root((0.6, 0.8)), 1, "the scalar product 0.6");
        assert_eq!(root((-0.6, 0.8)), 2, "the scalar product −0.6");
        assert_eq!(root((0.0, 1.0)), 3, "a perpendicular partner with the cross product 1");
        assert_eq!(root((0.0, -1.0)), 4, "the cross product −1 is not more than A");
    }

    #[test]
    fn two_symmetric_curves_get_the_root_one() {
        let mut b = bond(point(0.0, 1.0), point(0.0, -1.0));
        b.moving_kind = crate::model::kinds::GeometryKind(5);
        let mut solver = GeometrySolver::new(vec![b]);
        assert_eq!(solver.root_from_one_three_ended(), 0);
        assert_eq!(solver.bonds[0].kept_root(), 1);
        assert_eq!(r_pa_pa_symmetry(&mut solver.bonds[0]), 0);
    }

    /// `DCM2_r_t_ll` (0x7b60f0): a linear pattern that moves with a line partner gets the root 1, as with a point.
    #[test]
    fn a_linear_pattern_with_a_line_partner_gets_the_root_1() {
        for partner in [line((0.0, 1.0), (1.0, 0.0)), point(0.0, 1.0)] {
            let mut b = BondData::new(
                Some(line((0.0, 0.0), (1.0, 0.0))),
                Some(partner),
                Some(data(ConstraintKind::PATTERNED, 0.0)),
                true,
                0.0,
                None,
                globals(),
            );
            b.moving_kind = crate::model::kinds::GeometryKind::LINEAR_PATTERN;
            assert_eq!(root_of_pattern_star(&mut b), 0);
            assert_eq!(b.dimension.map(|x| x.root(1)), Some(1));
        }
    }

    #[test]
    fn the_axis_moves_onto_the_perpendicular_bisector_of_two_points() {
        let mut b = BondData::new(
            Some(line((0.0, 0.0), (1.0, 0.0))),
            Some(point(0.0, 1.0)),
            Some(data(ConstraintKind::SYMMETRIC, 0.0)),
            true,
            0.0,
            Some(point(3.0, -1.0)),
            globals(),
        );
        b.kind = ConstraintKind(41);
        let mut t = Transform2d::IDENTITY;
        assert_eq!(compute_from_one_three_ended(&b, &mut t, false), TStatus::Exact);
        let base = t.apply_with_tolerance(Vec2::ZERO, 1.0e-12);
        let dir = t.apply_with_tolerance(Vec2::new(1.0, 0.0), 1.0e-12) - base;
        assert!(
            dir.cross(Vec2::new(2.0, 3.0)).abs() < 1.0e-12,
            "the direction of !(p − q)"
        );
        assert!(
            (Vec2::new(1.5, 0.0) - base).cross(dir).abs() < 1.0e-12,
            "the line goes through the midpoint"
        );
        let mut r = Transform2d::IDENTITY;
        let mut far = globals();
        far.accuracy = 10.0;
        axis_angle_sym_pp(
            &line((0.0, 0.0), (1.0, 0.0)),
            Vec2::ZERO,
            Vec2::new(1.0, 0.0),
            0,
            &mut r,
            &far,
        );
        assert_eq!(r, Transform2d::IDENTITY, "two points nearer than Lg give no turn");
    }

    #[test]
    fn a_line_moves_onto_the_reflection_of_its_partner_in_the_axis() {
        // The partner y = x + 1 reflects in the x axis to y = −x − 1, which goes through (−1, 0) with the direction
        // (1, −1)/√2.
        let s = d3u::maths::sqrt(0.5);
        let b = bond(line((3.0, 2.0), (1.0, 0.0)), line((0.0, 1.0), (s, s)));
        let mut t = Transform2d::IDENTITY;
        assert_eq!(compute_from_one_three_ended(&b, &mut t, false), TStatus::Exact);
        let base = t.apply_with_tolerance(Vec2::new(3.0, 2.0), 1.0e-12);
        let dir = t.apply_with_tolerance(Vec2::new(4.0, 2.0), 1.0e-12) - base;
        assert!(
            dir.cross(Vec2::new(1.0, -1.0)).abs() < 1.0e-12,
            "the reflected direction"
        );
        assert!(
            dir.dot(Vec2::new(1.0, -1.0)) > 0.0,
            "the root 1 keeps the reflected sense"
        );
        assert!(
            (base - Vec2::new(-1.0, 0.0)).cross(dir).abs() < 1.0e-12,
            "the line goes through (−1, 0)"
        );
        let mut inverted = b;
        inverted.set_root(2);
        let mut t2 = Transform2d::IDENTITY;
        assert_eq!(t_l_l_symmetry(&inverted, &mut t2), TStatus::Exact);
        let dir2 = t2.apply_with_tolerance(Vec2::new(4.0, 2.0), 1.0e-12)
            - t2.apply_with_tolerance(Vec2::new(3.0, 2.0), 1.0e-12);
        assert!(dir2.dot(Vec2::new(1.0, -1.0)) < 0.0, "the root 2 inverts the sense");
    }

    #[test]
    fn a_point_moves_onto_the_reflection_of_its_partner_in_the_axis() {
        let b = bond(point(3.0, 1.0), point(0.5, 2.0));
        let mut t = Transform2d::IDENTITY;
        assert_eq!(compute_from_one_three_ended(&b, &mut t, false), TStatus::Exact);
        assert_eq!((t.tx, t.ty), (0.5 - 3.0, -2.0 - 1.0));
        assert_eq!((t.c, t.s), (1.0, 0.0), "a pure translation");
    }

    #[test]
    #[should_panic(expected = "compute_from_one_three_ended of the type 40 with the partner type 0 (0x58df90)")]
    fn the_symmetry_of_two_curves_stops_at_its_construction() {
        let mut b = bond(point(0.0, 1.0), point(0.0, -1.0));
        b.moving_kind = crate::model::kinds::GeometryKind(5);
        let mut t = Transform2d::IDENTITY;
        let _ = compute_from_one_three_ended(&b, &mut t, false);
    }

    #[test]
    fn a_type_with_no_family_gives_minus_one() {
        let mut b = bond(point(0.0, 1.0), point(0.0, -1.0));
        b.kind = ConstraintKind(43);
        assert_eq!(GeometrySolver::new(vec![b]).root_from_one_three_ended(), -1);
    }

    /// A MIDPOINT bond of g1 and g2 with the third point `third`.
    fn midpoint(
        moving: BondGeometry<'static>,
        fixed: BondGeometry<'static>,
        third: BondGeometry<'static>,
    ) -> GeometrySolver<'static> {
        let mut b = bond(moving, fixed);
        b.kind = ConstraintKind::MIDPOINT;
        b.third = Some(third);
        GeometrySolver::new(vec![b])
    }

    #[test]
    fn the_midpoint_root_of_two_points_is_one() {
        let mut s = midpoint(point(0.0, 0.0), point(4.0, 1.0), point(1.0, 2.0));
        assert_eq!(s.root_from_one_three_ended(), 0);
        assert_eq!(s.bonds[0].kept_root(), 1);
    }

    #[test]
    fn the_midpoint_root_of_two_lines_compares_the_sides_of_the_third_point() {
        let (g1, g2) = (line((0.0, 0.0), (1.0, 0.0)), line((0.0, 0.0), (0.6, 0.8)));
        let mut between = midpoint(g1, g2, point(2.0, 0.5));
        assert_eq!(between.root_from_one_three_ended(), 0);
        assert_eq!(between.bonds[0].kept_root(), 2, "the point is between the two lines");
        let mut outside = midpoint(g1, g2, point(1.0, 2.0));
        assert_eq!(outside.root_from_one_three_ended(), 0);
        assert_eq!(
            outside.bonds[0].kept_root(),
            1,
            "the point is on the same side of the two lines"
        );
    }
}
