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
use super::points_lines::r_l_p;
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;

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
    /// | 40 | the type of the geometry that moves (+140): 0, 2, and 12 give [`r_p_p_symmetry`], 1 gives [`r_l_l_symmetry`], 3 gives `DCM2_r_e_e_symmetry` (task B.3), 4 to 6 and 18 to 21 give [`r_pa_pa_symmetry`] |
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
                3 => not_ported("DCM2_r_e_e_symmetry", 0xad_a6e0, "B.3"),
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
/// - The type 41 (`AXIS_SYMMETRY`) selects on the type of the partner: 0, 2, and 12 give [`t_l_pp_symmetry`].
/// - The type 62 (`PATT2D_INT`) gives [`super::pattern_2d::compute_pattern_2d_star`].
///
/// # Panics
///
/// For the other types and partners of the table of the original (the ellipses and the curves of the type 40, the
/// line partners of the type 41, the types 42, 64, 65, 16, and 17): task B.4.
pub fn compute_from_one_three_ended(b: &BondData, t: &mut Transform2d) -> TStatus {
    match (b.kind.0, b.gm_type_f().0) {
        (40, _) if matches!(b.moving_kind.0, 0 | 2 | 12) => t_p_p_symmetry(b, t),
        (40, _) if b.moving_kind.0 == 1 => t_l_l_symmetry(b, t),
        (41, 0 | 2 | 12) => t_l_pp_symmetry(b, t),
        (42, _) => compute_pattern_star(b, t),
        (62, _) => super::pattern_2d::compute_pattern_2d_star(b, t),
        (kind, partner) => not_ported(
            &format!("compute_from_one_three_ended of the type {kind} with the partner type {partner}"),
            0x58_df90,
            "B.4",
        ),
    }
}

/// The case 42 (a bond of a pattern star) of `compute_from_one_three_ended` (0x58df90). O(1).
///
/// - The geometry that moves (+140) is a linear pattern (16): `DCM2_t_t_pp` or `DCM2_t_t_ll` (not ported).
/// - A circular pattern (17): the `DCM2_t_oc_*` and `DCM2_t_o_*` families (not ported).
/// - Else (an end of the star) the type of the third end (+48) selects the family: a linear pattern gives
///   [`t_p_p_lpattern`] for the types 0, 2, and 12 that move, and a circular pattern gives `DCM2_t_p_p_cpattern`
///   (0x7bbb90, not ported). The other types are not ported.
///
/// # Panics
///
/// For the functions that are not ported (task B.4), and if the bond has no third end.
pub fn compute_pattern_star(b: &BondData, t: &mut Transform2d) -> TStatus {
    let third = b
        .third
        .expect("compute_from_one_three_ended (0x58df90) of the type 42 needs a third end")
        .kind
        .0;
    match (b.moving_kind.0, third) {
        (16, _) => not_ported("DCM2_t_t_pp of a pattern star", 0x58_df90, "B.4"),
        (17, _) => not_ported("DCM2_t_o_pp of a pattern star", 0x58_df90, "B.4"),
        (0 | 2 | 12, 16) => t_p_p_lpattern(b, t),
        (0 | 2 | 12, 17) => t_p_p_cpattern(b, t),
        (moving, _) => not_ported(
            &format!("the pattern transform of the type {moving} that moves"),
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

/// `DCM2_t_p_p_cpattern(bond, T)` (0x7bbb90) and `DCM2_t_make_centre_cpatterned(A, P, C, data, T)` (0x7bb8d0): move
/// the geometry A (+0) to the partner P (+8) turned m steps around the centre of the circular pattern C (+48). O(1).
///
/// 1. m = slot 22 of the dimension data ([`BondData::pattern_multiplier`]). The result is [`TStatus::Failed`] if m
///    is 0.
/// 2. c = `pattern_centre(true)` of C, and x = `(m · pattern_value(true)) · sense` (slot 96).
/// 3. R = `set_rotation(c, sin(−x), cos(x), L)` ([`Transform2d::set_rotation_about`]), with the library `cos` first.
/// 4. A copy of P (`DCM2_copy_geometry` with the transforms of P) gets R (`apply_transform`), and q is its value
///    (`value(true)`). The value of A is its position (slot 169), or its projection of q for a line (not ported).
/// 5. T gets the translation `q − A` (`then_translate`). The result is 1, thus [`TStatus::Exact`] (2·1).
///
/// # Panics
///
/// If the bond has no third end, and for a line A (`DCM2_gm_projected_point`, task B.4).
pub fn t_p_p_cpattern(b: &BondData, t: &mut Transform2d) -> TStatus {
    let g = b.globals;
    let view = g.view;
    let m = b.pattern_multiplier;
    if m == 0 {
        return TStatus::Failed;
    }
    let pattern = b.third.expect("DCM2_t_p_p_cpattern (0x7bbb90) needs a third end");
    let centre = pattern.value(&view);
    let crate::model::geometry::GeometryValue::Pattern { sense, .. } = pattern.value else {
        panic!("the third end of DCM2_t_p_p_cpattern (0x7bbb90) is a pattern");
    };
    let x = (f64::from(m) * pattern.pattern_value(&view)) * f64::from(sense);
    let cos = d3u::maths::cos(x);
    let sin = d3u::maths::sin(-x);
    let mut r = Transform2d::IDENTITY;
    r.set_rotation_about(centre, sin, cos, g.linear);
    let mut copy = *b.fixed();
    copy.copy = true;
    copy.apply_transform(&r, &view);
    let q = copy.value(&view);
    let a = b.moving();
    assert!(
        a.kind != crate::model::kinds::GeometryKind::LINE,
        "DCM2_gm_projected_point of a line in DCM2_t_make_centre_cpatterned (0x7bb8d0) comes with task B.4"
    );
    t.then_translate(q - a.value(&view));
    TStatus::Exact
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
    let mut copy = *line;
    copy.slots
        .apply(view.state, &r, false, view.angular, view.epsilon, view.renorm);
    r.compose_onto(t, g.angular, g.epsilon, false);
    let m = (p + q) * 0.5;
    let projected = crate::system::compute::ln_projected_point(m, &copy, &view);
    t.then_translate(m - projected);
    TStatus::Exact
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
///   (0x7b5eb0, the types 0, 2, and 12), `DCM2_r_t_ll` (0x7b60f0, the type 1), or `DCM2_r_t_ee` (3). `DCM2_r_t_pp`
///   and `DCM2_r_t_ll` write the root 1 (`set_root(1)`) and give 0. Other partners give −1. `x2_comsol_pattern` gets
///   `DCM2_r_t_ll` in step 1219.
/// - A circular pattern (17): with bit 0 of +132 (the constructor writes 3), `DCM2_r_o_pp` (0x7b6c40) gives 0 for
///   the types 0, 2, and 12. The other functions of the two families (`DCM2_r_o_ll`, `DCM2_r_o_ee`, `DCM2_r_o_papa`,
///   and the `DCM2_r_oc_*` family without the bit) are not ported.
/// - Each other geometry that moves (an end of the star) gives 0 and writes no root.
///
/// # Panics
///
/// For the functions that are not ported (task B.4).
pub fn root_of_pattern_star(b: &mut BondData) -> i32 {
    match (b.moving_kind.0, b.gm_type_f().0) {
        (16, 0..=2 | 12) => {
            b.set_root(1);
            0
        }
        (16, 3) => not_ported("DCM2_r_t_ee", 0x7b_6110, "B.4"),
        (16, _) => -1,
        (17, 0 | 2 | 12) => 0,
        (17, _) => not_ported(
            "the circular pattern roots of root_from_one_three_ended",
            0x58_bf00,
            "B.4",
        ),
        _ => 0,
    }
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
        assert_eq!(compute_from_one_three_ended(&b, &mut t), TStatus::Exact);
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
        assert_eq!(compute_from_one_three_ended(&b, &mut t), TStatus::Exact);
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
        assert_eq!(compute_from_one_three_ended(&b, &mut t), TStatus::Exact);
        assert_eq!((t.tx, t.ty), (0.5 - 3.0, -2.0 - 1.0));
        assert_eq!((t.c, t.s), (1.0, 0.0), "a pure translation");
    }

    #[test]
    #[should_panic(expected = "compute_from_one_three_ended of the type 40 with the partner type 0 (0x58df90)")]
    fn the_symmetry_of_two_curves_stops_at_its_construction() {
        let mut b = bond(point(0.0, 1.0), point(0.0, -1.0));
        b.moving_kind = crate::model::kinds::GeometryKind(5);
        let mut t = Transform2d::IDENTITY;
        let _ = compute_from_one_three_ended(&b, &mut t);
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
