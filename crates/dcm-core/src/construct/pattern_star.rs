//! The constructions of the bonds of a pattern star (the type 42), task B.4.
//!
//! A pattern star d node has three geometries: two ends and the pattern. A bond of the star moves one of the three:
//!
//! - An end: the end moves onto the other end (the partner, +8) plus m steps of the pattern (the third end, +48).
//! - The pattern: the pattern (+0) turns and changes its value so that the two ends (+8 and +48) are m steps apart.
//!
//! The case 42 of `compute_from_one_three_ended` (0x58df90) selects the function. The rows 18 and 66 of
//! `compute_from_two_rigid` (0x58ea30) add an angle to the bond of an end: `DCM2_t_1gp_1a`.

use d3u::geom::Vec2;

use super::bond::{BondData, BondGlobals};
use super::geometry::BondGeometry;
use super::midstar::lines_intersect;
use super::points_lines::t_l_l_a;
use super::three_ended::{make_centre_cpatterned, t_p_p_cpattern, t_p_p_lpattern};
use crate::model::geometry::GeometryValue;
use crate::model::kinds::GeometryKind;
use crate::model::status::TStatus;
use crate::model::transform::{Scale, Transform2d};
use crate::system::compute::ln_projected_point;
use crate::system::failure::rig::geometries_parallel;

/// The type bits of the geometries with a position (0xF847F, `value(true)`, slot 169).
const POSITION_TYPE_BITS: u32 = 0x000F_847F;

/// The factor of the midpoint of the two ends (the double 0.5 of `D3U_vec2::operator*` in `DCM2_t_t_ll`).
const HALF: f64 = 0.5;

/// Panic for a construction that this port does not have yet.
fn not_ported(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) comes with task {task}")
}

/// The case 42 (a bond of a pattern star) of `compute_from_one_three_ended` (0x58df90). `apply` is the byte +1656 of
/// the solver. O(1).
///
/// | Geometry that moves (+140) | Partner (`gm_type_f`) | Construction |
/// |---|---|---|
/// | 16 | 0, 2, 12 | [`t_t_pp`] |
/// | 16 | 1 | [`t_t_ll`] |
/// | 16 | 3 | [`t_t_pp`] with +121, else [`t_t_ll`] with +122, else 0 |
/// | 17, with `apply` | 0, 2, 12 | `DCM2_t_oc_pp` (0x7bafe0, task B.4) |
/// | 17, with `apply` | 1 | 0 with +122, else `DCM2_t_oc_ll` (0x7bb030, task B.4) |
/// | 17, with `apply` | 3 to 6 | 0 with +122, else `DCM2_t_oc_pp` |
/// | 17 | 0, 2, 12 | `DCM2_t_o_pp` (0x7b9b10, task B.4) |
/// | 17 | 1 | `DCM2_t_o_ll` (0x7b9f90, task B.4) |
/// | 17 | 3 | `DCM2_t_o_pp` with +121, else `DCM2_t_o_ll` with +122, else 0 |
/// | 17 | 4 to 6 | `DCM2_t_o_papa` (0x7bcc40, task B.4) |
///
/// An end that moves selects on the type of the pattern (+48 +24): a linear pattern (16) gives
/// [`t_p_p_lpattern`] for the types 0, 2, and 12 that move, [`t_l_l_lpattern`] for a line, `DCM2_t_e_e_lpattern`
/// (0x7b5db0, task B.3) for an ellipse, and `DCM2_t_pa_pa_lpattern` (0x7bbc30, task B.3) for the types 4 to 6. Each
/// other pattern gives [`t_p_p_cpattern`], [`t_l_l_cpattern`], `DCM2_t_e_e_cpattern` (0x7bbbd0, task B.3), and
/// `DCM2_t_pa_pa_cpattern` (0x7bc350, task B.3). The types and partners that the table does not give return 0.
///
/// # Panics
///
/// For the functions that are not ported, and if an end moves and the bond has no third end.
pub fn compute_pattern_star(b: &BondData, t: &mut Transform2d, apply: bool) -> TStatus {
    let partner = || b.gm_type_f().0;
    match b.moving_kind.0 {
        16 => match partner() {
            0 | 2 | 12 => t_t_pp(b, t),
            1 => t_t_ll(b, t),
            3 if b.distance_part => t_t_pp(b, t),
            3 if b.angle_part => t_t_ll(b, t),
            _ => TStatus::Failed,
        },
        17 if apply => match partner() {
            1 | 3..=6 if b.angle_part => TStatus::Failed,
            0 | 2 | 12 | 3..=6 => not_ported("DCM2_t_oc_pp", 0x7b_afe0, "B.4"),
            1 => not_ported("DCM2_t_oc_ll", 0x7b_b030, "B.4"),
            _ => TStatus::Failed,
        },
        17 => match partner() {
            0 | 2 | 12 => not_ported("DCM2_t_o_pp", 0x7b_9b10, "B.4"),
            3 if b.distance_part => not_ported("DCM2_t_o_pp", 0x7b_9b10, "B.4"),
            1 => not_ported("DCM2_t_o_ll", 0x7b_9f90, "B.4"),
            3 if b.angle_part => not_ported("DCM2_t_o_ll", 0x7b_9f90, "B.4"),
            4..=6 => not_ported("DCM2_t_o_papa", 0x7b_cc40, "B.4"),
            _ => TStatus::Failed,
        },
        moving => {
            let pattern = b
                .third
                .expect("compute_from_one_three_ended (0x58df90) of the type 42 needs a third end");
            let linear = pattern.kind == GeometryKind::LINEAR_PATTERN;
            match (moving, linear) {
                (0 | 2 | 12, true) => t_p_p_lpattern(b, t),
                (1, true) => t_l_l_lpattern(b, t),
                (3, true) => not_ported("DCM2_t_e_e_lpattern", 0x7b_5db0, "B.3"),
                (4..=6, true) => not_ported("DCM2_t_pa_pa_lpattern", 0x7b_bc30, "B.3"),
                (0 | 2 | 12, false) => t_p_p_cpattern(b, t),
                (1, false) => t_l_l_cpattern(b, t),
                (3, false) => not_ported("DCM2_t_e_e_cpattern", 0x7b_bbd0, "B.3"),
                (4..=6, false) => not_ported("DCM2_t_pa_pa_cpattern", 0x7b_c350, "B.3"),
                _ => TStatus::Failed,
            }
        }
    }
}

/// `DCM2_t_t_pp(bond, T)` (0x7b5ed0): turn the linear pattern (+0) parallel to the two ends (+8 and +48), and give the
/// pattern the value of one step between them. O(1).
///
/// 1. m = slot 22 of the dimension data with `(partner, third end)` ([`BondData::ends_multiplier`]). The result is
///    [`TStatus::Failed`] if m is 0.
/// 2. v = `pattern_value(true)` of the pattern, u = `gm_direction`, and w = `third − partner` (slot 169 of the third
///    end, `gm_value_f`). The sign σ is 1.0 if `0 < v·m` (`cmpnltsd` and `blendvpd`, thus −1.0 for a NaN), else −1.0.
/// 3. If `|w|` is more than the linear accuracy (g2 globals +88, `comisd` with `ja`): `w ← (w / |w|)·σ`, and T turns
///    around the origin with the sine `w × u` and the cosine `w % u` (`then_rotate` with L, A, and E).
/// 4. The offset 1 of T becomes `(|w|·σ)/m − v`. The code writes it, and does not add it. The result is
///    [`TStatus::Exact`].
///
/// # Panics
///
/// If m is not 0 and the bond has no third end.
pub fn t_t_pp(b: &BondData, t: &mut Transform2d) -> TStatus {
    let g = b.globals;
    let view = g.view;
    let m = b.ends_multiplier;
    if m == 0 {
        return TStatus::Failed;
    }
    let pattern = b.moving();
    let value = pattern.pattern_value(&view);
    let u = b.gm_direction();
    let partner = b.gm_value_f();
    let third = b
        .third
        .expect("DCM2_t_t_pp (0x7b5ed0) needs the third end (+48)")
        .value(&view);
    let w = third - partner;
    let length = w.length();
    let m = f64::from(m);
    let sign = if 0.0 < value * m { 1.0 } else { -1.0 };
    if length > g.accuracy {
        let unit = Vec2::new(w.x / length, w.y / length);
        let unit = Vec2::new(unit.x * sign, unit.y * sign);
        let cosine = unit.dot(u);
        let sine = unit.cross(u);
        t.then_rotate_composed(Vec2::ZERO, sine, cosine, g.linear, g.angular, g.epsilon);
    }
    t.offset_1 = (length * sign) / m - pattern.pattern_value(&view);
    TStatus::Exact
}

/// `DCM2_t_t_ll(bond, T)` (0x7b93c0): turn the linear pattern (+0) and change its value so that the two lines of the
/// star (+8 and +48) are m steps apart along the pattern. O(1).
///
/// 1. c = `(partner + third)·0.5`, with `gm_value_f` and slot 169 of the third end. u = slot 94 of the pattern
///    (`pattern_direction(true, true)`). m = slot 22 of the dimension data with `(partner, third end)`
///    ([`BondData::ends_multiplier`]). The result is [`TStatus::Failed`] if m is 0.
/// 2. The ray is the new line through c with the direction u. If it intersects the partner at x1 and the third end at
///    x2 (`DCM2_lines_intersect`, 0x5caa30), go to step 5.
/// 3. Else, if the partner and the third end are identical (`DCM2_geometry::identical` with the accuracy, E, and
///    `false`), the result is [`TStatus::Exact`] and T does not change.
/// 4. Else d = `normalise(third − partner)` (the two values read again), R turns the pattern parallel to the new line
///    through the partner with the direction d (`DCM2_t_make_parallel`, 0xb1ead0), and T becomes `R ∘ T`
///    (`DCM2_transform_2d::apply` with A and E). Then u = d, and the ray through c with the direction d must
///    intersect the two lines at x1 and x2. Else the result is [`TStatus::Failed`].
/// 5. T gets the offset 1 `((x2 − x1) % u)/m − pattern_value(true)` (`then_offset_1` with E). The result is
///    [`TStatus::Exact`].
///
/// # Panics
///
/// If the bond has no third end, or for the panics of `identical`.
pub fn t_t_ll(b: &BondData, t: &mut Transform2d) -> TStatus {
    let g = b.globals;
    let view = g.view;
    let third = b.third.expect("DCM2_t_t_ll (0x7b93c0) needs the third end (+48)");
    let q = third.value(&view);
    let sum = b.gm_value_f() + q;
    let centre = Vec2::new(sum.x * HALF, sum.y * HALF);
    let pattern = b.moving();
    let mut u = pattern.pattern_direction(&view, true, true);
    let m = b.ends_multiplier;
    if m == 0 {
        return TStatus::Failed;
    }
    let partner = b.fixed();
    let ray = line_through(centre, u);
    let mut ends =
        lines_intersect(&ray, partner, &view).and_then(|x1| lines_intersect(&ray, &third, &view).map(|x2| (x1, x2)));
    if ends.is_none() {
        if crate::construct::identical::identical(partner, &third, g.accuracy, g.epsilon, false, &view) {
            return TStatus::Exact;
        }
        let p = b.gm_value_f();
        let q = third.value(&view);
        let d = (q - p).normalised();
        let mut r = Transform2d::IDENTITY;
        make_parallel(pattern, &line_through(p, d), ParallelRoot::Nearest, &mut r, &g);
        r.compose_onto(t, g.angular, g.epsilon, false);
        u = d;
        let ray = line_through(centre, u);
        ends = lines_intersect(&ray, partner, &view)
            .and_then(|x1| lines_intersect(&ray, &third, &view).map(|x2| (x1, x2)));
    }
    let Some((x1, x2)) = ends else {
        return TStatus::Failed;
    };
    let offset = (x2 - x1).dot(u) / f64::from(m) - pattern.pattern_value(&view);
    then_offset_1(t, offset, g.epsilon);
    TStatus::Exact
}

/// `DCM2_t_l_l_lpattern(bond, T)` (0x7b8e70): turn the line of the bond (+0) parallel to the partner line (+8), then
/// move it along the linear pattern (+48) to the partner plus m steps. O(1).
///
/// 1. pm = `gm_value`, and a new bond of the two lines (`DCM2_bond_data(g, f)`, 0x2bc600: no dimension, the order
///    byte 1, the value 0.0) goes to `DCM2_t_l_l_a(new, T, pm)`.
/// 2. A copy of the bond (`DCM2_bond_data(const &)`) loads a `DCM2_exact_copy_geometry` of the line (`load_geom` with
///    `false`). The copy gets T (`DCM2_copy_geometry::apply_transform` with `false`).
/// 3. [`t_lpos_l_lpattern`] of the copy of the bond. The result is [`TStatus::Exact`] if that result is not 0.
///
/// The exact copy reads the direction of its original with `(false, false)`, turns it with its own transforms, and
/// normalises it only for `normalise` (`DCM2_exact_copy_geometry::line_direction`, 0x5b9c20). That is the form of a
/// line, thus the port keeps the copy flag clear ([`BondGeometry::copy`]).
///
/// # Panics
///
/// If the bond has no line that moves or no partner, and for the panics of [`t_lpos_l_lpattern`].
pub fn t_l_l_lpattern(b: &BondData, t: &mut Transform2d) -> TStatus {
    let view = b.globals.view;
    let pm = b.gm_value();
    let turn = BondData::new(b.moving, b.fixed, None, true, 0.0, None, b.globals);
    t_l_l_a(&turn, t, Some(pm));
    let mut moved = *b;
    let mut copy = BondGeometry {
        copy: false,
        ..*b.moving()
    };
    copy.apply_transform(t, &view);
    moved.load_geom(copy, false);
    if t_lpos_l_lpattern(&moved, t) != 0 {
        TStatus::Exact
    } else {
        TStatus::Failed
    }
}

/// `DCM2_t_l_l_cpattern(bond, T)` (0x7bc030): move the line of the bond (+0) onto the partner line (+8) turned m steps
/// around the centre of the circular pattern (+48). O(1).
///
/// 1. m = slot 22 of the dimension data ([`BondData::pattern_multiplier`]). The result is [`TStatus::Failed`] if m
///    is 0.
/// 2. c = `pattern_centre(true)` (slot 95) of the pattern, and x = `(m · pattern_value(true)) · sense` (slot 96).
/// 3. R = the identity. The root is root 1 of the dimension data (`DCM2_dimension_data::root`, read two times when it
///    is not 2), or the local root (+56) with no data. For the roots 2 and 4, R becomes a half turn around the
///    partner (`set_rotation(gm_value_f, 0.0, −1.0, L)`).
/// 4. R turns around c with the sine `sin(−x)` and the cosine `cos(x)` (`then_rotate` with L, A, and E), with the
///    library `cos` first.
/// 5. A copy of the partner (`DCM2_copy_geometry`) gets R, and `DCM2_t_make_identical(line, copy, 1, T, false)`
///    (0xb21190, [`make_identical_root`]). The result is [`TStatus::Exact`].
///
/// # Panics
///
/// If m is not 0 and the bond has no third end, no partner, or no line that moves.
pub fn t_l_l_cpattern(b: &BondData, t: &mut Transform2d) -> TStatus {
    let g = b.globals;
    let view = g.view;
    let m = b.pattern_multiplier;
    if m == 0 {
        return TStatus::Failed;
    }
    let pattern = b.third.expect("DCM2_t_l_l_cpattern (0x7bc030) needs the pattern (+48)");
    let centre = pattern.value(&view);
    let GeometryValue::Pattern { sense, .. } = pattern.value else {
        panic!("the third end of DCM2_t_l_l_cpattern (0x7bc030) is a pattern");
    };
    let x = (f64::from(m) * pattern.pattern_value(&view)) * f64::from(sense);
    let mut r = Transform2d::IDENTITY;
    if matches!(b.kept_root(), 2 | 4) {
        r.set_rotation_about(b.gm_value_f(), 0.0, -1.0, g.linear);
    }
    let cos = d3u::maths::cos(x);
    let sin = d3u::maths::sin(-x);
    r.then_rotate_composed(centre, sin, cos, g.linear, g.angular, g.epsilon);
    let mut copy = *b.fixed();
    copy.copy = true;
    copy.apply_transform(&r, &view);
    make_identical_root(b.moving(), &copy, 1, t, &g);
    TStatus::Exact
}

/// `t_lpos_l_lpattern(bond, T)` (0x7b8a90): move the line of the bond (+0) along the linear pattern (+48) to the
/// partner line (+8) plus m steps of the pattern. The direction of the line does not change. O(1).
///
/// 1. u = slot 172 of the pattern (`direction(true, true)`), and m = slot 22 of the dimension data
///    ([`BondData::pattern_multiplier`]). The result is 0 if m is 0.
/// 2. The step is `(u·v)·m` with v = `pattern_value(true)` (`D3U_vec2::operator*` two times).
/// 3. p = `gm_value(bond)`, and the ray is the new line through p with the direction u (`DCM2_line`).
/// 4. If the ray and the partner intersect (`DCM2_lines_intersect`, 0x5caa30) at x, the base is `x + step` and the
///    result is 2. Else the base is the projection of `gm_value(bond)` onto the partner (`DCM2_ln_projected_point`),
///    and the result is 1 plus `DCM2_geometries_parallel(ray, partner, accuracy, E)` (0x5c00e0, which reads E as its
///    angle).
/// 5. The target is the new line through the base with the direction `gm_direction(bond)`. T gets the translation
///    `q − p` (`then_translate`), with q the projection of p onto the target (`DCM2_gm_projected_point` of a line).
///
/// # Panics
///
/// If the bond has no pattern, and if m is not 0 and the bond has no partner line.
pub fn t_lpos_l_lpattern(b: &BondData, t: &mut Transform2d) -> i32 {
    let g = b.globals;
    let view = g.view;
    let pattern = b.third.expect("t_lpos_l_lpattern (0x7b8a90) needs the pattern (+48)");
    let u = pattern.direction(&view);
    let m = b.pattern_multiplier;
    if m == 0 {
        return 0;
    }
    let v = pattern.pattern_value(&view);
    let step = (u * v) * f64::from(m);
    let p = b.gm_value();
    let ray = line_through(p, u);
    let partner = b.fixed();
    let (base, result) = match lines_intersect(&ray, partner, &view) {
        Some(x) => (x + step, 2),
        None => {
            let projected = ln_projected_point(b.gm_value(), partner, &view);
            let parallel = geometries_parallel(&ray, partner, g.epsilon, &view);
            (projected, i32::from(parallel) + 1)
        }
    };
    let target = line_through(base, b.gm_direction());
    let q = ln_projected_point(p, &target, &view);
    t.then_translate(q - p);
    result
}

/// `DCM2_t_1gp_1a(a1, a2, T)` (0x7bca10): the construction of a pattern star bond `a1` and an angle `a2` that move the
/// same geometry. O(1).
///
/// 1. m = slot 22 of the dimension data of `a1` ([`BondData::pattern_multiplier`]). The result is
///    [`TStatus::Failed`] if m is 0.
/// 2. R = the identity, and `DCM2_t_l_l_a(a2, R, c)` with the centre c = `gm_value(a1)` ([`t_l_l_a`]).
/// 3. A copy of the geometry that moves (`DCM2_copy_geometry`, with its transforms) gets R
///    (`DCM2_copy_geometry::apply_transform` with `false`). Then T becomes `R ∘ T` (`DCM2_transform_2d::apply` with
///    A and E of the manager globals, and `false`).
/// 4. A linear pattern (the type 16 at +48): a new bond `DCM2_bond_data(copy, partner, data, 1, 0.0, pattern)`. A line
///    copy gives [`t_lpos_l_lpattern`], and the result is 2 if that result is not 0. Each other copy gives
///    `t_p_p_lpattern` (0x7b4a60, [`t_p_p_lpattern`]), and the result is 2 if that result is 2.
/// 5. Each other pattern: 2 times [`make_centre_cpatterned`] of the copy, the partner, and the pattern.
///
/// The multiplier of the new bond and of `DCM2_t_make_centre_cpatterned` is the same m: slot 22 maps the copy to its
/// original (geometry slot 177) before the compare with the geometries of the d node.
///
/// # Panics
///
/// If m is not 0 and `a1` has no geometry that moves, no partner, or no pattern.
pub fn t_1gp_1a(a1: &BondData, a2: &BondData, t: &mut Transform2d) -> TStatus {
    let g = a1.globals;
    let view = g.view;
    let m = a1.pattern_multiplier;
    if m == 0 {
        return TStatus::Failed;
    }
    let mut r = Transform2d::IDENTITY;
    let centre = a1.gm_value();
    t_l_l_a(a2, &mut r, Some(centre));
    let mut copy = BondGeometry {
        copy: true,
        ..*a1.moving()
    };
    copy.apply_transform(&r, &view);
    r.compose_onto(t, g.angular, g.epsilon, false);
    let pattern = a1.third.expect("DCM2_t_1gp_1a (0x7bca10) needs the pattern (+48)");
    let moved = if pattern.kind == GeometryKind::LINEAR_PATTERN {
        let mut b = BondData::new(Some(copy), a1.fixed, a1.dimension, true, 0.0, Some(pattern), g);
        b.pattern_multiplier = m;
        if copy.kind == GeometryKind::LINE {
            t_lpos_l_lpattern(&b, t) != 0
        } else {
            t_p_p_lpattern(&b, t) == TStatus::Exact
        }
    } else {
        make_centre_cpatterned(&copy, a1.fixed(), Some(&pattern), m, t, &g)
    };
    if moved { TStatus::Exact } else { TStatus::Failed }
}

/// A new line through `point` with the direction `direction`: `DCM2_line(point, direction, g2, manager)` (0x5c9c10).
/// The constructor keeps the direction as it is. The reads of slot 52 normalise it.
fn line_through(point: Vec2, direction: Vec2) -> BondGeometry<'static> {
    BondGeometry::new(GeometryKind::LINE, GeometryValue::Line { point, direction })
}

/// The sign rule of [`make_parallel`].
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ParallelRoot {
    /// `DCM2_t_make_parallel(a, b, T)` (0xb1ead0): the direction of `b` changes its sign if its scalar product with the
    /// direction of `a` is less than 0 (`comisd` with `ja`, thus a NaN keeps the sign)
    Nearest,
    /// `DCM2_t_make_parallel(a, b, root, T)` (0xb1ed50): the direction of `b` changes its sign if bit 0 of the root is
    /// clear
    Root(i32),
}

/// `DCM2_t_make_parallel` (0xb1ead0 and 0xb1ed50) of two geometries of bonds: turn T after it so that the direction
/// of `a` becomes parallel to the direction of `b`. O(1).
///
/// d2 is the direction of `b` and d1 the direction of `a` (slot 172 with `(true, true)`, in this sequence). The rule
/// can change the sign of d2. The centre is the position of `a` (slot 169) for the type bits 0xF847F, else the origin.
/// Then `then_rotate(centre, d2 × d1, d2 % d1, L, A, E)` (0xb199c0) with the manager globals of `a`.
pub fn make_parallel(a: &BondGeometry, b: &BondGeometry, rule: ParallelRoot, t: &mut Transform2d, g: &BondGlobals) {
    let view = g.view;
    let mut d2 = b.direction(&view);
    let d1 = a.direction(&view);
    let reverse = match rule {
        ParallelRoot::Nearest => d2.dot(d1) < 0.0,
        ParallelRoot::Root(root) => root & 1 == 0,
    };
    if reverse {
        d2 = -d2;
    }
    let centre = if a.type_bit() & POSITION_TYPE_BITS != 0 {
        a.value(&view)
    } else {
        Vec2::ZERO
    };
    let cosine = d2.dot(d1);
    let sine = d2.cross(d1);
    t.then_rotate_composed(centre, sine, cosine, g.linear, g.angular, g.epsilon);
}

/// `DCM2_gm_make_identical(a, b, 1, false)` (0x5c75b0) of a line `a` that no g node has (a copy, or a local line):
/// `DCM2_gm_make_parallel(a, b, 1)` (0x5c6800) turns `a`, then `a` moves by `proj(p) − p`, with p the base point of
/// the turned line (slot 51, read two times) and proj the projection onto `b` (`DCM2_gm_projected_point`). O(1).
///
/// A copy of a part child reads the application at each read, thus the order of the reads is that of the original.
pub fn gm_make_line_identical(a: &mut BondGeometry<'_>, b: &BondGeometry<'_>, g: &BondGlobals) {
    let view = g.view;
    let mut turn = Transform2d::IDENTITY;
    make_parallel(a, b, ParallelRoot::Root(1), &mut turn, g);
    a.apply_transform(&turn, &view);
    let p = a.line_base_point(&view);
    let base = a.line_base_point(&view);
    let mut shift = Transform2d::IDENTITY;
    shift.then_translate(ln_projected_point(base, b, &view) - p);
    a.apply_transform(&shift, &view);
}

/// `DCM2_t_make_identical(a, b, root, T, false)` (0xb21190) of two geometries of bonds: T moves `a` onto `b`. O(1).
///
/// - A point (the types 0 and 12): T gets the translation `value(b) − value(a)` (slot 169, `a` first).
/// - A line (1): [`make_parallel`] with the root, then the translation `proj(p) − p` with p the base point of `a`
///   (slot 51, read two times) and proj the projection onto `b` (`DCM2_gm_projected_point`).
///
/// # Panics
///
/// For the other types (the circles, the ellipses, the curves, the sets, and the patterns), and for a type of `b` that
/// `DCM2_gm_projected_point` of a line does not take.
pub fn make_identical_root(a: &BondGeometry, b: &BondGeometry, root: i32, t: &mut Transform2d, g: &BondGlobals) {
    let view = g.view;
    match a.kind.0 {
        0 | 12 => {
            let p = a.value(&view);
            t.then_translate(b.value(&view) - p);
        }
        1 => {
            make_parallel(a, b, ParallelRoot::Root(root), t, g);
            let p = a.line_base_point(&view);
            let base = a.line_base_point(&view);
            assert!(
                b.kind == GeometryKind::LINE,
                "DCM2_gm_projected_point (0x5c4bb0) onto the type {} in DCM2_t_make_identical (0xb21190) comes with task B.4",
                b.kind.0
            );
            t.then_translate(ln_projected_point(base, b, &view) - p);
        }
        kind => not_ported(
            &format!("DCM2_t_make_identical with a root of the type {kind}"),
            0xb2_1190,
            "B.4",
        ),
    }
}

/// `DCM2_transform_2d::then_offset_1(&v, &tol)` (0xb18ac0): add v to the offset 1 of T. O(1).
///
/// With no scale, or a scale that is not invertible to `tol` (slot 19), the offset 1 becomes `o1 + v`. An anisotropic
/// scale of kind 2 (slot 16) gives no change. Else the offset 1 becomes `v/λ + o1`, with λ the isotropic factor
/// (slot 26).
fn then_offset_1(t: &mut Transform2d, v: f64, tol: f64) {
    if matches!(t.scale, Scale::Identity) || !t.scale.is_invertible(tol) {
        t.offset_1 += v;
        return;
    }
    if t.scale.kind() > 1 && !t.scale.is_isotropic() {
        return;
    }
    t.offset_1 += v / t.scale.iso_scale();
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::construct::bond::tests::{data, globals, line, point};
    use crate::model::kinds::ConstraintKind;

    /// A linear pattern with the axis `axis` and the step `value`.
    fn linear_pattern(axis: (f64, f64), value: f64) -> BondGeometry<'static> {
        BondGeometry::new(
            GeometryKind::LINEAR_PATTERN,
            GeometryValue::Pattern {
                axis: Vec2::new(axis.0, axis.1),
                value,
                sense: 1,
                app_supplies: false,
            },
        )
    }

    /// A circular pattern with the centre `centre` and the step `value`.
    fn circular_pattern(centre: (f64, f64), value: f64) -> BondGeometry<'static> {
        BondGeometry::new(
            GeometryKind::CIRCULAR_PATTERN,
            GeometryValue::Pattern {
                axis: Vec2::new(centre.0, centre.1),
                value,
                sense: 1,
                app_supplies: false,
            },
        )
    }

    /// A bond of a pattern star that moves `moving`, with the partner `partner` and the third end `third`.
    fn star(
        moving: BondGeometry<'static>,
        partner: BondGeometry<'static>,
        third: BondGeometry<'static>,
        m: i32,
    ) -> BondData<'static> {
        let mut b = BondData::new(
            Some(moving),
            Some(partner),
            Some(data(ConstraintKind::PATTERNED, 0.0)),
            true,
            0.0,
            Some(third),
            globals(),
        );
        b.kind = ConstraintKind(42);
        b.pattern_multiplier = m;
        b.ends_multiplier = m;
        b
    }

    fn angle(moving: BondGeometry<'static>, fixed: BondGeometry<'static>) -> BondData<'static> {
        BondData::new(
            Some(moving),
            Some(fixed),
            Some(data(ConstraintKind::ANGLE, 0.0)),
            true,
            0.0,
            None,
            globals(),
        )
    }

    #[test]
    fn a_line_moves_along_the_pattern_to_the_partner_plus_the_steps() {
        // The line y = 3 moves along the axis (0, 1) to the partner y = 1 plus two steps of 0.5: y = 2.
        let b = star(
            line((4.0, 3.0), (1.0, 0.0)),
            line((0.0, 1.0), (1.0, 0.0)),
            linear_pattern((0.0, 1.0), 0.5),
            2,
        );
        let mut t = Transform2d::IDENTITY;
        assert_eq!(t_lpos_l_lpattern(&b, &mut t), 2);
        assert_eq!(t.apply(Vec2::new(4.0, 3.0)), Vec2::new(4.0, 2.0));
        let mut t = Transform2d::IDENTITY;
        assert_eq!(t_l_l_lpattern(&b, &mut t), TStatus::Exact);
        assert_eq!(t.apply(Vec2::new(4.0, 3.0)), Vec2::new(4.0, 2.0));
    }

    #[test]
    fn a_ray_parallel_to_the_partner_projects_onto_it() {
        // The axis (1, 0) is parallel to the partner: the base is the projection, and the result 1 + 1.
        let b = star(
            line((4.0, 3.0), (0.0, 1.0)),
            line((0.0, 1.0), (1.0, 0.0)),
            linear_pattern((1.0, 0.0), 0.5),
            2,
        );
        let mut t = Transform2d::IDENTITY;
        assert_eq!(t_lpos_l_lpattern(&b, &mut t), 2);
        assert_eq!(t.apply(Vec2::new(4.0, 3.0)), Vec2::new(4.0, 3.0));
        let mut zero = b;
        zero.pattern_multiplier = 0;
        assert_eq!(t_lpos_l_lpattern(&zero, &mut t), 0);
        assert_eq!(t_l_l_lpattern(&zero, &mut t), TStatus::Failed);
    }

    #[test]
    fn a_point_with_an_angle_moves_to_the_partner_plus_the_steps() {
        let a1 = star(point(1.0, 1.0), point(0.0, 0.0), linear_pattern((1.0, 0.0), 2.0), 3);
        let a2 = angle(point(1.0, 1.0), line((0.0, 0.0), (1.0, 0.0)));
        let mut t = Transform2d::IDENTITY;
        assert_eq!(t_1gp_1a(&a1, &a2, &mut t), TStatus::Exact);
        assert_eq!(t.apply(Vec2::new(1.0, 1.0)), Vec2::new(6.0, 0.0));
        let mut zero = a1;
        zero.pattern_multiplier = 0;
        assert_eq!(t_1gp_1a(&zero, &a2, &mut t), TStatus::Failed);
    }

    #[test]
    fn a_line_with_an_angle_turns_then_moves_along_the_pattern() {
        // The angle 0 to the line x = 0 keeps the line x = 2. Then it moves along (1, 0) to the partner x = 0 plus
        // one step of 1.5: x = 1.5.
        let a1 = star(
            line((2.0, 0.0), (0.0, 1.0)),
            line((0.0, 0.0), (0.0, 1.0)),
            linear_pattern((1.0, 0.0), 1.5),
            1,
        );
        let a2 = angle(line((2.0, 0.0), (0.0, 1.0)), line((0.0, 0.0), (0.0, 1.0)));
        let mut t = Transform2d::IDENTITY;
        assert_eq!(t_1gp_1a(&a1, &a2, &mut t), TStatus::Exact);
        let q = t.apply(Vec2::new(2.0, 0.0));
        assert!((q.x - 1.5).abs() < 1.0e-12, "the line goes to x = 1.5: {q:?}");
    }

    #[test]
    fn a_pattern_between_two_points_gets_their_step_and_direction() {
        // The ends (0, 0) and (0, 3) with m = 2: the axis (1, 0) turns to (0, 1), and the value 1 becomes 1.5.
        let b = star(linear_pattern((1.0, 0.0), 1.0), point(0.0, 0.0), point(0.0, 3.0), 2);
        let mut t = Transform2d::IDENTITY;
        assert_eq!(compute_pattern_star(&b, &mut t, false), TStatus::Exact);
        assert_eq!(t.offset_1, 0.5);
        let d = t.apply_with_tolerance(Vec2::new(1.0, 0.0), 1.0e-12) - t.apply_with_tolerance(Vec2::ZERO, 1.0e-12);
        assert!(
            (d - Vec2::new(0.0, 1.0)).length() < 1.0e-12,
            "the axis turns to (0, 1): {d:?}"
        );
    }

    #[test]
    fn a_pattern_between_two_lines_gets_the_step_along_its_axis() {
        // The lines x = 0 and x = 4 with m = 2 along the axis (1, 0): the value 1 becomes 2.
        let b = star(
            linear_pattern((1.0, 0.0), 1.0),
            line((0.0, 0.0), (0.0, 1.0)),
            line((4.0, 0.0), (0.0, 1.0)),
            2,
        );
        let mut t = Transform2d::IDENTITY;
        assert_eq!(compute_pattern_star(&b, &mut t, false), TStatus::Exact);
        assert_eq!(t.offset_1, 1.0);
        // The axis (0, 1) does not cross the two parallel lines: the pattern turns to their normal first.
        let mut turned = b;
        turned.moving = Some(linear_pattern((0.0, 1.0), 1.0));
        let mut t = Transform2d::IDENTITY;
        assert_eq!(compute_pattern_star(&turned, &mut t, false), TStatus::Exact);
        assert_eq!(t.offset_1, 1.0);
        // Two identical lines give no change.
        let mut same = turned;
        same.third = Some(line((0.0, 0.0), (0.0, 1.0)));
        let mut t = Transform2d::IDENTITY;
        assert_eq!(compute_pattern_star(&same, &mut t, false), TStatus::Exact);
        assert_eq!(t, Transform2d::IDENTITY);
    }

    #[test]
    fn a_line_moves_onto_the_partner_turned_around_the_centre() {
        // The partner y = 1 turned a quarter turn (m = 1, the value π/2, the sense 1) around the origin: x = −1 or
        // x = 1 for the sense of the turn.
        let b = star(
            line((3.0, 0.0), (0.0, 1.0)),
            line((0.0, 1.0), (1.0, 0.0)),
            circular_pattern((0.0, 0.0), core::f64::consts::FRAC_PI_2),
            1,
        );
        let mut t = Transform2d::IDENTITY;
        assert_eq!(compute_pattern_star(&b, &mut t, false), TStatus::Exact);
        let q = t.apply_with_tolerance(Vec2::new(3.0, 0.0), 1.0e-12);
        assert!((q.x.abs() - 1.0).abs() < 1.0e-12, "the line goes to |x| = 1: {q:?}");
    }

    #[test]
    fn a_circular_pattern_that_moves_stops_at_its_function() {
        let b = star(circular_pattern((0.0, 0.0), 1.0), point(1.0, 0.0), point(0.0, 1.0), 1);
        let mut t = Transform2d::IDENTITY;
        let stop = std::panic::catch_unwind(move || compute_pattern_star(&b, &mut t, true));
        assert!(stop.is_err(), "DCM2_t_oc_pp is not ported");
    }

    #[test]
    fn the_offset_1_divides_by_an_isotropic_scale() {
        let mut t = Transform2d::IDENTITY;
        then_offset_1(&mut t, 0.5, 1.0e-10);
        assert_eq!(t.offset_1, 0.5);
        t.scale = Scale::Iso(2.0);
        then_offset_1(&mut t, 0.5, 1.0e-10);
        assert_eq!(t.offset_1, 0.75);
    }
}
