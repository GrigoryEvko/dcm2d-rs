//! The roots and the constructions of a point or a line with two bonds (notes sections 54 to 56, 102.4, and
//! 102.6).
//!
//! Each function reads two bonds A and B that move the same geometry. `DCM2_r_2d` and `DCM2_t_2d` select a
//! sub-case by the index `alias(geometry that moves) + 4·alias(partner of A) + 16·alias(partner of B)`, with 0 for
//! a point and 1 for a line:
//!
//! | Index | Geometry that moves / partner of A / partner of B | Root | Construction |
//! |---|---|---|---|
//! | 0 | P / P / P | `r_pp_pp_translate` | `t_pp_pp` |
//! | 1 | L / P / P | inline | `t_ll_pp` |
//! | 4 | P / L / P | `r_pp_pl_translate(B, A)` | `t_pp_pl(B, A)` |
//! | 16 | P / P / L | `r_pp_pl_translate(A, B)` | `t_pp_pl(A, B)` |
//! | 20 | P / L / L | `r_pp_ll` | `t_pp_ll` |
//!
//! The byte +1657 of the solver selects the translation-only forms. `DCM2_rigid_set_g_g_compute` gives it the
//! value 0 for the nodes of points and lines (notes section 105.3).

// The code keeps the operand order of the original, for example `fixed_a - offset`.
#![allow(clippy::assign_op_pattern)]

use d3u::geom::Vec2;
use d3u::maths;

use super::{t_l_l_a, t_l_p, t_p_l, t_p_p};
use crate::branch;
use crate::construct::bond::BondData;
use crate::construct::ellipse::{dm_get_parameter, dm_relax_parameter, pn_discon_side_f};
use crate::construct::geometry::BondGeometry;
use crate::construct::spline_root::parametric_point;
use crate::measure::dimension_points::help_point_available;
use crate::model::kinds::GeometryKind;
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;

/// Panic for a sub-case that this port does not have yet.
fn not_ported(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) comes with task {task}")
}

/// Panic for the path of the byte "use best code" (manager globals +19), which reads
/// `DCM2_bond_data::identical_geom` (0x2bdd60). That function compares the pointers of the two geometries.
fn best_code_not_ported(function: &str) -> ! {
    panic!(
        "{function} with the byte \"use best code\" (manager globals +19, the localised modes 4 and 5) reads \
         identical_geom (0x2bdd60): an open item of task G.5"
    )
}

/// The index of the two-distance tables: `+144 + 4·gm_alias_f(A) + 16·gm_alias_f(B)`.
fn two_distance_index(a: &BondData, b: &BondData) -> i32 {
    let first = a.moving_alias.0.wrapping_add(a.gm_alias_f().0.wrapping_mul(4));
    first.wrapping_add(b.gm_alias_f().0.wrapping_mul(16))
}

/// Clear the flag that the caller gave.
fn clear(flag: Option<&mut bool>) {
    if let Some(flag) = flag {
        *flag = false;
    }
}

/// The root of two distances: `DCM2_r_2d(DCM2_bond_data *A, DCM2_bond_data *B, bool translate, bool *flag)`
/// (0xb24020).
///
/// With `translate` (the byte +1657 of the solver):
///
/// - 0: `r_pp_pp_translate(A, B)`. 4: `r_pp_pl_translate(B, A)`. 16: `r_pp_pl_translate(A, B)`. 20:
///   `r_pp_ll_translate`, which gives 0.
/// - 1, 17, and 21 (a line): 0.
///
/// Without it:
///
/// - 0, 4, and 16 as above. 20: `r_pp_ll(A, B)`.
/// - 1 (a line and two points): `1 + [−L > (fA − fB) · d]`, with d the direction of the line.
///
/// The curve sub-cases clear the flag first. The partner alias 3 is a parametric curve (P / C / P is 12):
///
/// | Index | Geometry that moves / partner of A / partner of B | Without `translate` | With `translate` |
/// |---|---|---|---|
/// | 3 | C / P / P | −1 | `DCM2_r_papa_pp_translate` (not ported) |
/// | 12 | P / C / P | `DCM2_r_pp_ppa(B, A)` (0x78b9a0), or `DCM2_r_pp_pel(B, A)` | the same |
/// | 13 | L / C / P | `DCM2_r_ll_ppa(B, A)` (0x78bd40) | −1 |
/// | 28, 52 | P / C / L, P / L / C | `DCM2_r_pp_lpa`, which gives 0 | the same |
/// | 48 | P / P / C | `DCM2_r_pp_ppa(A, B)`, or `DCM2_r_pp_pel(A, B)` | the same |
/// | 49 | L / P / C | `DCM2_r_ll_ppa(A, B)` | −1 |
/// | 60 | P / C / C | `DCM2_r_pp_papa` (0x78bbc0) if the two partners are the same curve, else 0 | the same |
/// | 61 | L / C / C | `DCM2_r_ll_papa`, which gives 0 | −1 |
///
/// `DCM2_r_pp_pel` is the form of an ellipse partner (the type 3, `gm_type_f`) with no lower and no upper extension
/// (slots 108 and 109, 0x449fe0 and 0x449ff0, the fields +472 and +480). An ellipse of the port has no extension.
/// The translation forms (`DCM2_r_pp_ppa_translate` and the others) call the same functions, with no test of the
/// extensions. Other indexes give −1.
///
/// # Panics
///
/// For the index 3 with `translate` (`DCM2_r_papa_pp_translate`, 0x78bc00, task G.7), and for the panics of the curve
/// forms, [`super::pp_pel::r_pp_pel`] included.
pub fn r_2d(a: &mut BondData, b: &mut BondData, translate: bool, flag: Option<&mut bool>) -> i32 {
    let index = two_distance_index(a, b);
    let ellipse = |x: &BondData| x.gm_type_f() == GeometryKind::ELLIPSE;
    if translate {
        return match index {
            0 => r_pp_pp_translate(a, b),
            1 | 0x11 | 0x15 => 0,
            3 => not_ported("DCM2_r_papa_pp_translate", 0x78_bc00, "G.7"),
            4 => r_pp_pl_translate(b, a),
            0x0C | 0x30 => {
                clear(flag);
                let (first, curve) = if index == 0x0C { (&*b, &*a) } else { (&*a, &*b) };
                // `DCM2_r_pp_pel_translate` (0x44caa0) is a thunk of `DCM2_r_pp_pel`.
                if ellipse(curve) {
                    return super::pp_pel::r_pp_pel(first, curve);
                }
                r_pp_ppa(first, curve)
            }
            0x1C | 0x34 => {
                clear(flag);
                0
            }
            0x3C => {
                clear(flag);
                r_pp_papa(a, b)
            }
            0x10 => r_pp_pl_translate(a, b),
            0x14 => r_pp_ll_translate(a, b),
            _ => -1,
        };
    }
    match index {
        0 => r_pp_pp_translate(a, b),
        1 => {
            let d = a.gm_direction();
            let fa = a.gm_value_f();
            let fb = b.gm_value_f();
            let dot = (fa - fb).dot(d);
            if -a.globals.linear > dot { 2 } else { 1 }
        }
        4 => r_pp_pl_translate(b, a),
        0x0C | 0x30 => {
            clear(flag);
            let (first, curve) = if index == 0x0C { (&*b, &*a) } else { (&*a, &*b) };
            // An ellipse of the port has no lower and no upper extension (slots 108 and 109).
            if ellipse(curve) {
                return super::pp_pel::r_pp_pel(first, curve);
            }
            r_pp_ppa(first, curve)
        }
        0x0D => {
            clear(flag);
            r_ll_ppa(b, a)
        }
        0x31 => {
            clear(flag);
            r_ll_ppa(a, b)
        }
        0x1C | 0x34 | 0x3D => {
            clear(flag);
            0
        }
        0x3C => {
            clear(flag);
            r_pp_papa(a, b)
        }
        0x10 => r_pp_pl_translate(a, b),
        0x14 => r_pp_ll(a, b),
        _ => -1,
    }
}

/// The root of a point with a point partner and a parametric partner: `DCM2_r_pp_ppa(A, B)` (0x78b9a0). The result is
/// [`pp_ppa_root`] of p, q, and P′. O(k) in the iterations of `dm_get_parameter`.
///
/// 1. C is the bond of the parametric partner: B if `gm_alias_f(B)` is 3, else A. Q is the other bond.
/// 2. t of `dm_get_parameter` on the end of the partner of C (`other_dim_end` of +24), with no `nr_info`. The
///    original does not read the result.
/// 3. P′ of the partner of C at t (slot 61 with `transformed` and the side of `pn_discon_side_f(C)`).
/// 4. q = `gm_value_f(Q)`, or the dimension point of Q if `help_point_available(Q)`: the type of the geometry that
///    moves (+140) is not 0, and the data of Q has a help point.
/// 5. p = `gm_value(A)`, then `pp_ppa_root(p, q, P′, A, L)` with A and L the angular and the linear resolutions
///    (manager globals +96 and +88).
///
/// # Panics
///
/// For a bond C with no dimension data (the original reads a null dimension end), and for the panics of
/// `dm_get_parameter` and of the evaluator.
fn r_pp_ppa(a: &BondData, b: &BondData) -> i32 {
    let (c, q) = if b.gm_alias_f() == GeometryKind::ELLIPSE {
        (b, a)
    } else {
        (a, b)
    };
    let globals = c.globals;
    let data = c
        .dimension
        .expect("DCM2_r_pp_ppa (0x78b9a0) of a bond with no dimension data reads a null dimension end");
    let curve = c.fixed();
    let (_, t) = dm_get_parameter(&data, !c.order, curve, c.moving(), &globals);
    let (_, first) = parametric_point(curve, &globals.view, t, pn_discon_side_f(c));
    let help_point =
        q.moving_kind != GeometryKind::POINT && q.dimension.is_some_and(|d| help_point_available(&d, q.moving().kind));
    let q_point = if help_point {
        q.dimension_point()
    } else {
        q.gm_value_f()
    };
    pp_ppa_root(a.gm_value(), q_point, first, globals.angular, globals.linear)
}

/// `pp_ppa_root(p, q, P′, A, L)` (0x785440, static). The result is 1 to 4, or 3. O(1).
///
/// If L > |p − q| (`comisd` with `ja`, thus a NaN continues), the result is 3. Else with u = `D3U_normalise(p − q)`
/// and n = `D3U_normalise(P′)`, the bit b is u·n > −A (`setnbe`, thus a NaN gives 0). The result is b + 3 if A > |u·n|
/// (`cmova`), else b + 1.
pub(super) fn pp_ppa_root(p: Vec2, q: Vec2, first: Vec2, angular: f64, linear: f64) -> i32 {
    let w = p - q;
    if linear > w.length() {
        return 3;
    }
    let dot = w.normalised().dot(first.normalised());
    let bit = i32::from(dot > -angular);
    if angular > dot.abs() { bit + 3 } else { bit + 1 }
}

/// The root of a line with a point partner and a parametric partner: `DCM2_r_ll_ppa(A, B)` (0x78bd40), with the
/// parametric partner in B. The result is 2 if 0 > P′·d (`comisd` with `setnbe`, thus a NaN gives 1), else 1. O(k) in
/// the iterations of `DCM2_dm_relax_parameter`.
///
/// d is `gm_direction(A)`. t is `DCM2_dm_relax_parameter` on the end of the partner of B (the order byte +40 is not
/// 1), with a new `nr_info`. The original does not read the result. P′ is slot 61 of the partner of B at t with the
/// side of `pn_discon_side_f(B)`. The side 2 first reads the discontinuity of the `nr_info`, which is null in the port
/// (the discontinuity maps hold no discontinuity).
///
/// # Panics
///
/// For a bond B with no dimension data, and for the panics of `dm_relax_parameter` and of the evaluator.
fn r_ll_ppa(a: &BondData, b: &BondData) -> i32 {
    let d = a.gm_direction();
    let globals = b.globals;
    let data = b
        .dimension
        .expect("DCM2_r_ll_ppa (0x78bd40) of a bond with no dimension data reads a null dimension data");
    let curve = b.fixed();
    let (_, t) = dm_relax_parameter(&data, !b.order, curve, b.moving(), &globals);
    let (_, first) = parametric_point(curve, &globals.view, t, pn_discon_side_f(b));
    i32::from(0.0 > first.dot(d)) + 1
}

/// The root of a point with two parametric partners: `DCM2_r_pp_papa(A, B)` (0x78bbc0 and 0x78bbe0). The result is 0
/// if the two partners are different geometries. Else the static part (0x7885c0): t1 and t2 of
/// `DCM2_dm_relax_parameter` on the ends of the two partners (with no `nr_info`), and P1 and P2 of the curve at t1 and
/// t2 (slot 61 with the sides of `pn_discon_side_f`). The result is −1 if a relax fails or if L > |P1 − P2| (`comisd`
/// with `ja`, thus a NaN gives 0), else 0. O(k) in the iterations of the two relax functions.
///
/// The original compares the pointers of the two partners (+8). The port compares the kinds, then the identities of
/// two geometries of the system ([`BondGeometry::identity`] and the copy flag), else the addresses of the curves of
/// two splines ([`crate::construct::spline_root::SplineRef`]) or of two parametric curves.
///
/// # Panics
///
/// For two partners of the same type with no identity that are not splines or parametric curves, for a bond with no
/// partner or no dimension data, and for the panics of `dm_relax_parameter` and of the evaluator.
fn r_pp_papa(a: &BondData, b: &BondData) -> i32 {
    let (x, y) = (a.fixed(), b.fixed());
    let same = x.kind == y.kind
        && match (x.spline, y.spline, x.parametric, y.parametric) {
            // Two geometries of the system: the compare of their identities. A copy is a different geometry.
            _ if x.identity.is_some() && y.identity.is_some() => x.identity == y.identity && x.copy == y.copy,
            (Some(p), Some(q), _, _) => p == q,
            // Two parametric curves of the application: the compare of the addresses of their data.
            (_, _, Some(p), Some(q)) => p == q,
            _ => not_ported(
                "the identity of two partners that are not splines or parametric curves (the pointers +8) in \
                 DCM2_r_pp_papa",
                0x78_bbc0,
                "G.7",
            ),
        };
    if !same {
        return 0;
    }
    r_pp_papa_one_curve(a, b)
}

/// The part 0x7885c0 of `DCM2_r_pp_papa(A, B)` for one partner curve of the two bonds: refer to [`r_pp_papa`].
/// O(k) in the iterations of the two relax functions.
///
/// # Panics
///
/// For a bond with no dimension data, and for the panics of `dm_relax_parameter` and of the evaluator.
pub(crate) fn r_pp_papa_one_curve(a: &BondData, b: &BondData) -> i32 {
    // Slot 61 with P only: a parametric curve of the application asks for P only.
    let point = |x: &BondData, t: f64| {
        crate::construct::spline_root::curve_point(x.fixed(), &x.globals.view, t, pn_discon_side_f(x))
    };
    let relax = |x: &BondData| {
        let data = x
            .dimension
            .expect("DCM2_r_pp_papa (0x7885c0) of a bond with no dimension data reads a null dimension data");
        dm_relax_parameter(&data, !x.order, x.fixed(), x.moving(), &x.globals)
    };
    let (ok_a, t1) = relax(a);
    if !ok_a {
        return -1;
    }
    let (ok_b, t2) = relax(b);
    if !ok_b {
        return -1;
    }
    if a.globals.linear > (point(a, t1) - point(b, t2)).length() {
        -1
    } else {
        0
    }
}

/// The root of two point distances: `r_pp_pp_translate(A, B)` (0xb1cee0).
///
/// With pA and pB the positions of the geometry that moves (the same geometry in the two bonds), fA and fB the
/// two partners, and the base vectors bA = pA − fA and bB = pB − fB, the root is
/// `1 + b0 + 2·b1 + 4·b2 + 8·b3 + 16·b4`:
///
/// - b0: `−A > normalise(bA) × normalise(bB)`, the chirality
/// - b1: `0 > ((pA + pB)·0.5 − fA) × (fA − fB)`
/// - b2: the bond A has a third end, `|fA − fB| >= L`, and `(fA − fB) · d3 > A` with d3 the direction of the third
///   end
/// - b3: `A > |bA × bB|` (`DCM2_vec_2d::parallel`, 0xb7fe90)
/// - b4: the bond A has a third end and `L > |fA − fB|`.
///
/// A base vector shorter than L becomes the difference of the dimension points, if one of its geometries has a
/// radius. Each compare is `comisd` with `ja` or `setnbe`: a NaN gives 0 for its bit.
///
/// # Panics
///
/// In the dimension point branch for a bond with dimension data (task G.7).
#[must_use]
pub fn r_pp_pp_translate(a: &BondData, b: &BondData) -> i32 {
    let g = a.globals;
    let pa = a.gm_value();
    let pb = b.gm_value();
    let fa = a.gm_value_f();
    let fb = b.gm_value_f();
    let mut base_a = pa - fa;
    let mut base_b = pb - fb;
    if g.linear > base_a.length() && (a.moving_has_radius() || a.f_a_circle()) {
        base_a = a.dimension_point_f() - a.dimension_point();
    }
    if g.linear > base_b.length() && (b.moving_has_radius() || b.f_a_circle()) {
        base_b = b.dimension_point_f() - b.dimension_point();
    }
    let unit_b = base_b.normalised();
    let unit_a = base_a.normalised();
    let chirality = i32::from(-g.angular > unit_a.cross(unit_b));
    let fixed = fa - fb;
    let middle = (pa + pb) * 0.5;
    let side = (middle - fa).cross(fixed);
    let parallel = i32::from(g.angular > base_a.cross(base_b).abs());
    let (near, along) = match &a.third {
        None => (0, 0),
        Some(third) => {
            if g.linear > fixed.length() {
                (16, 0)
            } else {
                let d = third.line_direction(a.view(), true, true);
                (0, 4 * i32::from(fixed.dot(d) > g.angular))
            }
        }
    };
    near + along + chirality + 2 * i32::from(0.0 > side) + 1 + 8 * parallel
}

/// The root of a point distance and a line distance: `r_pp_pl_translate(DCM2_bond_data *P, DCM2_bond_data *L)`
/// (0xb1d270). P is the bond to a point, and L the bond to a line.
///
/// 1. v = `normalise(p − f) · d`, with p the geometry that moves, f the point of P, and d the direction of the line
///    of L. If `L > |p − f|` and one geometry of P has a radius, v = `(e_f − e) · d` with the dimension points.
/// 2. The root is `1 + [0 > v]`, or `3 + [0 > v]` if `L > |v|`.
/// 3. With a specified alignment of L that is not locked, and a radius of the geometry that moves, the measured
///    side `−A > normalise(p − q) × d` goes to the dimension data of L, with q the point of the line.
///
/// Each compare is strict: a NaN v gives the root 1.
///
/// # Panics
///
/// With a specified alignment of P that is not locked and two geometries with a radius: that branch reads the
/// help points (task G.7). Also in the dimension point branch for a bond with dimension data (task G.7).
pub fn r_pp_pl_translate(p: &mut BondData, l: &mut BondData) -> i32 {
    let g = p.globals;
    if p.alignment_specified() && !p.alignment_locked() && p.moving_has_radius() && p.f_a_circle() {
        not_ported(
            "the help points of r_pp_pl_translate (DCM2_bond_data::enquire_help_point)",
            0xb1_d270,
            "G.7",
        );
    }
    let pm = p.gm_value();
    let pf = p.gm_value_f();
    let d = l.gm_direction_f();
    let w = pm - pf;
    let mut v = w.normalised().dot(d);
    if g.linear > w.length() && (p.moving_has_radius() || p.f_a_circle()) {
        v = (p.dimension_point_f() - p.dimension_point()).dot(d);
    }
    let below = i32::from(0.0 > v);
    let root = if g.linear > v.abs() { below + 3 } else { below + 1 };
    if l.alignment_specified() && !l.alignment_locked() && l.moving_has_radius() {
        let c = (l.gm_value() - l.gm_value_f()).normalised().cross(d);
        l.set_alignment_on_dim_data(-g.angular > c, false);
    }
    root
}

/// The root of two line distances: `r_pp_ll(A, B)` (0xb1e840).
///
/// The function makes the two exchanged bonds (`swapped`). With d the direction of the line of A and pA, pB the
/// positions of the point, the root is `1 + [−L > (pA − pB) · d]`.
#[must_use]
pub fn r_pp_ll(a: &BondData, b: &BondData) -> i32 {
    let sa = a.swapped();
    let sb = b.swapped();
    let d = sa.gm_direction();
    let pa = sa.gm_value_f();
    let pb = sb.gm_value_f();
    let dot = (pa - pb).dot(d);
    i32::from(-sa.globals.linear > dot) + 1
}

/// The root of two line distances in the translation-only form: `r_pp_ll_translate(A, B)` (0xb1ce80). The function
/// makes the two exchanged bonds and returns 0.
#[must_use]
pub const fn r_pp_ll_translate(_a: &BondData, _b: &BondData) -> i32 {
    0
}

/// The root of a distance and an angle: `DCM2_r_1d_1a(DCM2_bond_data *D, DCM2_bond_data *A, bool *flag)`
/// (0xb24420).
///
/// The result is always 0. If the flag pointer is not null and one of the geometries is a curve (alias 3), the
/// flag clears.
pub fn r_1d_1a(d: &BondData, a: &BondData, flag: Option<&mut bool>) -> i32 {
    let Some(flag) = flag else {
        return 0;
    };
    let curve = GeometryKind::ELLIPSE;
    if d.moving_alias != curve && d.gm_alias_f() != curve && a.gm_alias_f() != curve {
        return 0;
    }
    *flag = false;
    0
}

/// The construction of two distances: `DCM2_t_2d(A, B, int root, T, bool translate, bool use_radius, const double
/// &radius)` (0xb259b0).
///
/// `translate` selects `t_2d_translate`. `radius` is the pair of the last two arguments: `Some(r)` replaces the
/// radius of the geometry that moves in `t_pp_pp_translate`. `compute_from_two_rigid` gives `None`. The sub-cases
/// of the index are in the table of the module. Other indexes give [`TStatus::Failed`].
///
/// The curve sub-cases (the partner alias 3 is a parametric curve):
///
/// | Index | Construction |
/// |---|---|
/// | 12 (P / C / P) | `DCM2_t_pp_ppa(B, A)` (0x78dc90), or `DCM2_t_pp_pel(B, A)` (0x44ce10) |
/// | 13 (L / C / P) | `DCM2_t_ll_ppa(B, A)` (0x790460) |
/// | 28 (P / C / L) | `DCM2_t_pp_lpa(B, A)` (0x78ee10) |
/// | 48 (P / P / C) | `DCM2_t_pp_ppa(A, B)`, or `DCM2_t_pp_pel(A, B)` |
/// | 49 (L / P / C) | `DCM2_t_ll_ppa(A, B)` |
/// | 52 (P / L / C) | `DCM2_t_pp_lpa(A, B)` |
/// | 60 (P / C / C) | `DCM2_t_pp_papa(A, B)` (0x791950, [`super::pp_papa::t_pp_papa`]) |
/// | 61 (L / C / C) | `DCM2_t_ll_papa(A, B)` (0x792be0) |
///
/// `DCM2_t_pp_pel` is the form of an ellipse partner (the type 3, `gm_type_f`) with no lower and no upper extension
/// (slots 108 and 109): [`super::pp_pel::t_pp_pel`]. An ellipse of the port has no extension, as in [`r_2d`].
///
/// # Panics
///
/// For the curve sub-cases that have no port (task G.7), and in the sub-cases that panic.
pub fn t_2d(
    a: &mut BondData,
    b: &mut BondData,
    root: i32,
    t: &mut Transform2d,
    translate: bool,
    radius: Option<f64>,
) -> TStatus {
    if translate {
        return t_2d_translate(a, b, root, t);
    }
    let ellipse = |x: &BondData| x.gm_type_f() == GeometryKind::ELLIPSE;
    let curve_form = |function: &str, curve: &BondData, address: u32| {
        not_ported(
            &format!("{function} of {} in DCM2_t_2d", partner_words(curve.gm_type_f())),
            address,
            "G.7",
        )
    };
    match two_distance_index(a, b) {
        0 => t_pp_pp(a, b, root, t, radius),
        1 => t_ll_pp(a, b, root, t),
        4 => t_pp_pl(b, a, root, t),
        0x0C if ellipse(a) => super::pp_pel::t_pp_pel(b, a, root, t),
        0x30 if ellipse(b) => super::pp_pel::t_pp_pel(a, b, root, t),
        0x0C => super::pp_ppa::t_pp_ppa(b, a, root, t),
        0x30 => super::pp_ppa::t_pp_ppa(a, b, root, t),
        0x0D => curve_form("DCM2_t_ll_ppa", a, 0x79_0460),
        0x31 => curve_form("DCM2_t_ll_ppa", b, 0x79_0460),
        0x1C => super::pp_lpa::t_pp_lpa(b, a, root, t),
        0x34 => super::pp_lpa::t_pp_lpa(a, b, root, t),
        0x3C => super::pp_papa::t_pp_papa(a, b, t),
        0x3D => curve_form("DCM2_t_ll_papa", a, 0x79_2be0),
        0x10 => t_pp_pl(a, b, root, t),
        0x14 => t_pp_ll(a, b, root, t),
        _ => TStatus::Failed,
    }
}

/// The words for the type of a parametric partner in the stop of a curve form. The stop keys of the generator change
/// numbers to `#`, thus the words name the type.
fn partner_words(kind: GeometryKind) -> &'static str {
    match kind.0 {
        3 => "an ellipse partner",
        4 => "a parametric partner",
        5 => "a spline partner",
        6 => "a conic partner",
        _ => "an offset partner",
    }
}

/// The construction of two distances in the translation-only form: `t_2d_translate(A, B, int root, T)`
/// (0xb25040).
///
/// 0: `t_pp_pp_translate`. 1: `t_ll_pp_translate`. 4 and 16: `t_pp_pl_translate`. 20: `t_pp_ll_translate`. Other
/// indexes give [`TStatus::Failed`].
///
/// The curve forms `DCM2_t_pp_ppa_translate` (0x78ec90), `DCM2_t_pp_pel_translate` (0x44dc70), and
/// `DCM2_t_pp_lpa_translate` (0x78fb40) call `globals_seed` and then the form of [`t_2d`] with the same arguments:
/// 12 and 48 give `t_pp_pel` for an ellipse partner (the type 3, `gm_type_f`) and else `t_pp_ppa`, 28 and 52 give
/// `t_pp_lpa`. The bonds are in the sequence of [`t_2d`].
///
/// The index 60 (`DCM2_t_pp_papa_translate`, 0x792930) calls `globals_seed` and then [`super::pp_papa::t_pp_papa`].
///
/// # Panics
///
/// For the index 3 (`DCM2_t_papa_pp_translate`, 0x792970): task G.7. For 17 and 21: `t_ll_pl_translate` (0xb24640) and `t_ll_ll_translate` (0xb24ac0) intersect lines with
/// `DCM2_lines_intersect` and `DCM2_ray_2d::intersects`, which this function does not have. Also for the panics of
/// the curve forms.
pub fn t_2d_translate(a: &mut BondData, b: &mut BondData, root: i32, t: &mut Transform2d) -> TStatus {
    match two_distance_index(a, b) {
        0 => t_pp_pp_translate(a, b, root, t, None),
        1 => t_ll_pp_translate(a, b, t),
        4 => t_pp_pl_translate(b, a, root, t),
        0x10 => t_pp_pl_translate(a, b, root, t),
        0x11 => not_ported(
            "t_ll_pl_translate (DCM2_lines_intersect is not ported)",
            0xb2_4640,
            "G.5",
        ),
        0x14 => t_pp_ll_translate(a, b, t),
        0x15 => not_ported(
            "t_ll_ll_translate (DCM2_ray_2d::intersects is not ported)",
            0xb2_4ac0,
            "G.5",
        ),
        3 => not_ported("DCM2_t_papa_pp_translate of t_2d_translate", 0x79_2970, "G.7"),
        0x0C if a.gm_type_f() == GeometryKind::ELLIPSE => super::pp_pel::t_pp_pel(b, a, root, t),
        0x30 if b.gm_type_f() == GeometryKind::ELLIPSE => super::pp_pel::t_pp_pel(a, b, root, t),
        0x0C => super::pp_ppa::t_pp_ppa(b, a, root, t),
        0x30 => super::pp_ppa::t_pp_ppa(a, b, root, t),
        0x1C => super::pp_lpa::t_pp_lpa(b, a, root, t),
        0x34 => super::pp_lpa::t_pp_lpa(a, b, root, t),
        0x3C => super::pp_papa::t_pp_papa(a, b, t),
        _ => TStatus::Failed,
    }
}

/// Move a point to two point distances: `t_pp_pp(A, B, int root, T, bool, const double &)` (0xb25410).
///
/// If the two bonds move positions that are nearer than L (`comisd` with `ja`), the function is
/// `t_pp_pp_translate`. The two bonds of one node move the same geometry, thus this is the usual path.
///
/// Two different geometries that move (two points of a rigid set) first get `t_pp_pp_translate(A, B, root, T1,
/// false, 0.0)` with T1 the identity:
///
/// 1. The status 2 gives T = T1 ∘ T (`DCM2_transform_2d::apply` with A and E of the manager globals, and `false`).
/// 2. Else, with f = `gm_value_f(A)` − `gm_value_f(B)` and m = `gm_value(A)` − `gm_value(B)`, u = `D3U_normalise(f)`,
///    or −u if |f| ≤ |vA| + |vB| for the values (+64) of the two bonds. R = `set_rotation((0, 0), u × n, u · n, L)`
///    with n = `D3U_normalise(m)`. Copies of the two geometries that move get R (`DCM2_gm_transform`), T = R ∘ T,
///    and the result is `t_pp_pp_translate(A′, B′, root, T, false, 0.0)` of copies of the bonds with these geometries
///    (`load_geom(copy, false)`).
///
/// # Panics
///
/// As [`t_pp_pp_translate`] and [`Transform2d::set_rotation_about`].
pub fn t_pp_pp(a: &BondData, b: &BondData, root: i32, t: &mut Transform2d, radius: Option<f64>) -> TStatus {
    let g = a.globals;
    if g.linear > (a.gm_value() - b.gm_value()).length() {
        return t_pp_pp_translate(a, b, root, t, radius);
    }
    let mut local = Transform2d::IDENTITY;
    let status = t_pp_pp_translate(a, b, root, &mut local, None);
    if status == TStatus::Exact {
        local.compose_onto(t, g.angular, g.epsilon, false);
        return status;
    }
    let f = a.gm_value_f() - b.gm_value_f();
    let m = a.gm_value() - b.gm_value();
    let (nf, nm) = (f.normalised(), m.normalised());
    let u = if f.length() <= a.value.abs() + b.value.abs() {
        -nf
    } else {
        nf
    };
    let mut r = Transform2d::IDENTITY;
    r.set_rotation_about(Vec2::ZERO, u.cross(nm), u.dot(nm), g.linear);
    let view = g.view;
    let (mut ga, mut gb) = (
        BondGeometry {
            copy: true,
            ..*a.moving()
        },
        BondGeometry {
            copy: true,
            ..*b.moving()
        },
    );
    ga.apply_transform(&r, &view);
    gb.apply_transform(&r, &view);
    r.compose_onto(t, g.angular, g.epsilon, false);
    let (mut ca, mut cb) = (*a, *b);
    ca.load_geom(ga, false);
    cb.load_geom(gb, false);
    t_pp_pp_translate(&ca, &cb, root, t, None)
}

/// The radius target of a bond with a specified alignment between two circles, for `t_pp_pp_translate`.
///
/// The radius of the geometry that moves is `radius` when it is given, else slot 54. The code always reads the
/// radius of the partner. The target is `|rg − rf|` when the alignment byte (+240) is set, and `rf + rg` when it is
/// clear.
fn circle_target(bond: &BondData, radius: Option<f64>, target: f64) -> f64 {
    if !(bond.alignment_specified() && bond.moving_has_radius() && bond.f_a_circle()) {
        return target;
    }
    let rg = radius.unwrap_or_else(|| bond.radius());
    let rf = bond.radius_f();
    if bond.alignment { (rg - rf).abs() } else { rf + rg }
}

/// Move a point to two point distances: `t_pp_pp_translate(A, B, int root, T, bool, const double &)` (0xb1bcf0,
/// notes section 56).
///
/// The bits of `root − 1` (an unsigned number): bit 0 is the chirality, bit 1 the side of the middle, bit 2 the
/// side along a third end, bit 3 the collinear case, and bit 4 a near third end. The steps:
///
/// 1. With pA, pB the positions that move, fA, fB the partners, and t = pA − pB: fA becomes fA − t, unless the
///    byte "use best code" is set and the two bonds move the same geometry.
/// 2. The radii r1 and r2 are the two values. A negative value inverts the chirality bit, and also the side bit
///    when `L > |t|`. With a specified alignment between two circles, the radius is `|rg − rf|` or `rf + rg`.
/// 3. d = |fA − fB|. With `L > d` (concentric partners): the construction fails if `|r1 − r2| > L`. Else the point
///    moves to `fB − r2·normalise(fB − pB)`, and the status is 1.
/// 4. Else the construction fails if `d − L > |r2| + |r1|` or `|r1 − r2| > L + d`. With a = (r1² − r2²)/d², the
///    foot is `((1 − a)·0.5)·fA + ((a + 1)·0.5)·fB`. If `L + d <= |r2| + |r1|` and `|r1 − r2| <= d − L`, h =
///    `sqrt(((r1 − r2) + d)·((r1 + r2) − d)·((r2 − r1) + d)·((r1 + r2) + d) / ((4·d²)·d²))`. Else the tangent band
///    holds, and h = 0. The two candidates are `foot ± h·(w.y, −w.x)` with w = fA − fB, as moves of pB.
/// 5. The tangent band (status 1): the code corrects the candidate along the base of A and then along the base of
///    B (each one from the first candidate), and as a last try takes the middle of the two partners plus or minus
///    `(r1 + r2)·0.5` along the base line. A distance error more than L after the last try fails.
/// 6. Else (status 2) the selection of section 56: the collinear bit, the middle test with the side bit, or the
///    chirality test with the cross product of the two directions from the partners.
///
/// The NaN branches follow the machine code: the concentric test and the h test are `comisd` with `jbe`, and the
/// last test of the band is `comisd` with `jb`.
///
/// # Panics
///
/// With the byte "use best code" set (an open item: `identical_geom` compares pointers).
#[allow(clippy::too_many_lines)]
pub fn t_pp_pp_translate(a: &BondData, b: &BondData, root: i32, t: &mut Transform2d, radius: Option<f64>) -> TStatus {
    let g = a.globals;
    let (l, ang) = (g.linear, g.angular);
    let pa = a.gm_value();
    let pb = b.gm_value();
    let mut fa = a.gm_value_f();
    let fb = b.gm_value_f();
    let offset = pa - pb;
    let fixed_base = fa - fb;
    let (fa_initial, fb_initial) = (fa, fb);
    if g.best_code {
        best_code_not_ported("t_pp_pp_translate (0xb1bcf0)");
    }
    fa = fa - offset;
    let bits = root.wrapping_sub(1) as u32;
    let mut r1 = a.value;
    let mut r2 = b.value;
    let mut chirality = bits & 1;
    let mut side = u32::from(bits & 2 != 0);
    if 0.0 > r1 {
        r1 = -r1;
        chirality = 1 - chirality;
        if l > offset.length() {
            side = 1 - side;
        }
    }
    if 0.0 > r2 {
        chirality = 1 - chirality;
        r2 = -r2;
        if l > offset.length() {
            side = 1 - side;
        }
    }
    let r1 = circle_target(a, radius, r1);
    let r2 = circle_target(b, radius, r2);
    let w = fa - fb;
    let d = w.length();
    if !branch::jbe(l, d) {
        // The concentric partners.
        if (r1 - r2).abs() > l {
            return TStatus::Failed;
        }
        let shift = (fb - (fb - pb).normalised() * r2) - pb;
        t.then_translate(shift);
        return TStatus::Resolution;
    }
    let abs_r1 = r1.abs();
    let abs_r2 = r2.abs();
    let sum = abs_r2 + abs_r1;
    if d - l > sum {
        return TStatus::Failed;
    }
    let reach = l + d;
    let difference = (r1 - r2).abs();
    if difference > reach {
        return TStatus::Failed;
    }
    let ratio = ((r1 * r1) - (r2 * r2)) / (d * d);
    let weight_a = (1.0 - ratio) * 0.5;
    let weight_b = (ratio + 1.0) * 0.5;
    let mut band = true;
    let mut h = 0.0;
    if branch::jbe(reach, sum) && branch::jbe(difference, d - l) {
        let product = ((((r1 - r2) + d) * ((r1 + r2) - d)) * ((r2 - r1) + d)) * ((r1 + r2) + d);
        h = maths::sqrt(product / ((4.0 * (d * d)) * (d * d)));
        band = false;
    }
    let mut foot = (fa * weight_a) + (fb * weight_b);
    let perpendicular = Vec2::new(w.y, -w.x);
    let second = foot - perpendicular * h;
    foot = foot + perpendicular * h;
    let first_move = foot - pb;
    let second_move = second - pb;
    let exchange = match &a.third {
        Some(third) if (bits >> 4) & 1 == 0 => {
            let d3 = third.line_direction(a.view(), true, true);
            let along = (fa - fb).dot(d3);
            (along > ang) != (bits & 4 != 0)
        }
        _ => false,
    };
    let pick = |swap: bool, plain: Vec2, other: Vec2| if swap { other } else { plain };
    if band {
        return tangent_band(
            a.globals.linear,
            t,
            &TangentBand {
                first_move,
                pa,
                pb,
                fa: fa_initial,
                fb: fb_initial,
                r1,
                r2,
                abs_r1,
                abs_r2,
                difference,
                d,
            },
        );
    }
    let chosen = if bits & 8 != 0 && l > first_move.length() {
        first_move
    } else if bits & 8 != 0 && l > second_move.length() {
        second_move
    } else {
        let offset_length = offset.length();
        let parallel = ang > fixed_base.cross(offset).abs() && offset_length > l && fixed_base.length() > l;
        if parallel {
            let middle = (((pa + pb) * 0.5) + first_move) - fa_initial;
            if (0.0 > middle.cross(fixed_base)) == (side != 0) {
                first_move
            } else {
                second_move
            }
        } else if l > offset_length {
            let middle = (((pa + pb) * 0.5) + first_move) - fa_initial;
            if (0.0 > middle.cross(fixed_base)) == (side != 0) {
                pick(exchange, first_move, second_move)
            } else {
                pick(exchange, second_move, first_move)
            }
        } else {
            let to_b = ((pb + first_move) - fb_initial).normalised();
            let to_a = ((pa + first_move) - fa_initial).normalised();
            if u32::from(-ang > to_a.cross(to_b)) == chirality {
                pick(exchange, first_move, second_move)
            } else {
                pick(exchange, second_move, first_move)
            }
        }
    };
    t.then_translate(chosen);
    TStatus::Exact
}

/// The values of the tangent band of `t_pp_pp_translate`.
struct TangentBand {
    /// The first candidate, as a move
    first_move: Vec2,
    /// The two positions that move
    pa: Vec2,
    /// The position of B
    pb: Vec2,
    /// The partner of A before the subtraction of the offset
    fa: Vec2,
    /// The partner of B
    fb: Vec2,
    /// The radius of A
    r1: f64,
    /// The radius of B
    r2: f64,
    /// |r1|
    abs_r1: f64,
    /// |r2|
    abs_r2: f64,
    /// |r1 − r2|
    difference: f64,
    /// The distance of the two partners
    d: f64,
}

/// The tangent band of `t_pp_pp_translate` (0xb1c6c0 thru 0xb1c957): status 1, or a failure.
///
/// 1. m is the first candidate. With l1 = `|(pA + m) − fA|` and l2 = `|(pB + m) − fB|`: if `|l1 − |r1|| > L`, m =
///    first − `(l1 − |r1|)·normalise(pA − fA)`, and the two lengths are measured again.
/// 2. If `|l2 − |r2|| > L`, m = first − `(l2 − |r2|)·normalise(pB − fB)`, and the two lengths are measured again.
/// 3. If one error is still more than L: the construction fails unless `|r1 − r2| > d − L`. Else m = `(fA + fB)·0.5
///    − pA`, plus `((r1 + r2)·0.5)·normalise(fB − fA)` if `r1 > r2`, else minus. The construction fails if `L <
///    |l1 − |r1||` or `L < |l2 − |r2||` (`comisd` with `jb` and `jnb`: a NaN error fails).
fn tangent_band(l: f64, t: &mut Transform2d, band: &TangentBand) -> TStatus {
    let lengths = |m: Vec2| (((band.pa + m) - band.fa).length(), ((band.pb + m) - band.fb).length());
    let mut m = band.first_move;
    let (mut l1, mut l2) = lengths(m);
    if (l1 - band.abs_r1).abs() > l {
        let n = (band.pa - band.fa).normalised();
        m = band.first_move - n * (l1 - band.abs_r1);
        (l1, l2) = lengths(m);
    }
    if (l2 - band.abs_r2).abs() > l {
        let n = (band.pb - band.fb).normalised();
        m = band.first_move - n * (l2 - band.abs_r2);
        (l1, l2) = lengths(m);
    }
    if (l1 - band.abs_r1).abs() > l || (l2 - band.abs_r2).abs() > l {
        if branch::jbe(band.difference, band.d - l) {
            return TStatus::Failed;
        }
        let half = (band.fb - band.fa).normalised() * ((band.r1 + band.r2) * 0.5);
        m = ((band.fa + band.fb) * 0.5) - band.pa;
        if branch::jbe(band.r1, band.r2) {
            m = m - half;
        } else {
            m = m + half;
        }
        let (l1, l2) = lengths(m);
        if branch::jb(l, (l1 - band.abs_r1).abs()) || branch::jb(l, (l2 - band.abs_r2).abs()) {
            return TStatus::Failed;
        }
    }
    t.then_translate(m);
    TStatus::Resolution
}

/// Move a point to a point distance and a line distance: `t_pp_pl(P, L, int root, T)` (0xb1e2e0). The function
/// measures `|pP − pL|`, ignores the result, and calls `t_pp_pl_translate`.
pub fn t_pp_pl(p: &BondData, l: &BondData, root: i32, t: &mut Transform2d) -> TStatus {
    t_pp_pl_translate(p, l, root, t)
}

/// Move a point to a point distance and a line distance: `t_pp_pl_translate(P, L, int root, T)` (0xb1dac0).
///
/// 1. r is the value of P, and v the value of L. With a specified alignment of P between two circles, r =
///    `s·|rf ∓ rg|` (minus when the alignment byte of P is set), with s = −1.0 if not `−Lg < r` (`cmpnltsd`: a NaN r
///    gives −1.0), else 1.0.
/// 2. A negative r inverts bit 0 of `root − 1`. A negative v inverts the kept root of L. Then v gets the side of L
///    (as [`BondData::side_value`], with the inverted root).
/// 3. With q the partner of P, d the direction of the line, and s a point of the line moved by the offset of the
///    two positions: c = `v − (q − s) × d` and e = `|r| − |c|`.
/// 4. The construction fails if `−L > e`. If `e > L`: h = `sqrt((r − c)·(r + c))` and the status is 2. Else h = 0,
///    and the status is 2 if `|e| <= Lg` (or NaN), else 1.
/// 5. With n = (d.y, −d.x), the candidates are `(q ± h·d) + c·n − p`. If bit 1 of `root − 1` is set, the shorter
///    move wins when the two lengths differ by more than L. Else bit 0 selects the sign of h.
///
/// # Panics
///
/// With the byte "use best code" set (an open item: `identical_geom` compares pointers).
pub fn t_pp_pl_translate(p: &BondData, l: &BondData, root: i32, t: &mut Transform2d) -> TStatus {
    let g = p.globals;
    let bits = root.wrapping_sub(1);
    let mut chirality = bits & 1;
    let mut root_l = l.kept_root().wrapping_sub(1);
    let mut r = p.value;
    if p.alignment_specified() && p.moving_has_radius() && p.f_a_circle() {
        let rg = p.radius();
        let rf = p.radius_f();
        let factor = if -g.accuracy < r { 1.0 } else { -1.0 };
        let radii = if p.alignment { rf - rg } else { rf + rg };
        r = factor * radii.abs();
    }
    let mut v = l.value;
    if 0.0 > r {
        chirality = 1 - chirality;
        r = -r;
    }
    if 0.0 > v {
        v = -v;
        root_l = 1 - root_l;
    }
    if l.alignment_specified() {
        let magnitude = v.abs();
        v = if l.alignment { -magnitude } else { magnitude };
    } else if root_l != 0 {
        v = -v;
    }
    let q = p.gm_value_f();
    let d = l.gm_direction_f();
    // The original reads the point of the line first for the identical geometries of the best code, and then again
    // for the sum. A line with no cache gives two reads.
    let _ = l.gm_value_f();
    if g.best_code {
        best_code_not_ported("t_pp_pl_translate (0xb1dac0)");
    }
    let (lg, pg) = (l.gm_value(), p.gm_value());
    let s = (l.gm_value_f() + pg) - lg;
    let c = v - (q - s).cross(d);
    let e = r.abs() - c.abs();
    if -g.linear > e {
        return TStatus::Failed;
    }
    let (h, status) = if e > g.linear {
        (maths::sqrt((r - c) * (r + c)), TStatus::Exact)
    } else if branch::jbe(e.abs(), g.accuracy) {
        (0.0, TStatus::Exact)
    } else {
        (0.0, TStatus::Resolution)
    };
    let n = Vec2::new(d.y, -d.x);
    let pm = p.gm_value();
    if bits & 2 != 0 {
        let first = ((q + d * h) + n * c) - pm;
        let second = ((q - d * h) + n * c) - pm;
        let first_length = first.length();
        let second_length = second.length();
        if second_length - g.linear > first_length {
            t.then_translate(first);
            return status;
        }
        if !branch::jbe(first_length, second_length + g.linear) {
            t.then_translate(second);
            return status;
        }
    }
    let h = if chirality == 1 { -h } else { h };
    let shift = ((q + d * h) + n * c) - pm;
    t.then_translate(shift);
    status
}

/// Move a point to two line distances: `t_pp_ll(A, B, int root, T)` (0xb22cb0).
///
/// The function exchanges the geometries of the two bonds (`swapped`) and calls `t_ll_pp` with a new identity
/// transform. If that succeeds, T becomes `inverse(local) ∘ T` (`set_inverse` with E, then `apply` with A and E).
pub fn t_pp_ll(a: &BondData, b: &BondData, root: i32, t: &mut Transform2d) -> TStatus {
    let g = a.globals;
    let sa = a.swapped();
    let sb = b.swapped();
    let mut local = Transform2d::IDENTITY;
    let status = t_ll_pp(&sa, &sb, root, &mut local);
    if status != TStatus::Failed {
        // `set_inverse` (0xb17a40) and `inverse` (0xb17120) give the same bits for a scale of kind 0.
        let inverse = local.inverse(g.epsilon);
        inverse.compose_onto(t, g.angular, g.epsilon, false);
    }
    status
}

/// Move a point to two line distances in the translation-only form: `t_pp_ll_translate(A, B, T)` (0xb1e930).
///
/// The function calls `t_ll_pp_translate` on the two exchanged bonds with a new identity transform. If that
/// succeeds, T moves by the negative translation of that transform, and the status is [`TStatus::Exact`].
pub fn t_pp_ll_translate(a: &BondData, b: &BondData, t: &mut Transform2d) -> TStatus {
    let sa = a.swapped();
    let sb = b.swapped();
    let mut local = Transform2d::IDENTITY;
    let status = t_ll_pp_translate(&sa, &sb, &mut local);
    if status == TStatus::Failed {
        return status;
    }
    t.then_translate(-local.translation());
    TStatus::Exact
}

/// Move a line to two point distances: `t_ll_pp(A, B, int root, T)` (0xb22580).
///
/// 1. If `|dA × dB| > A` (the two directions of the line differ, thus two different lines move), the function is
///    `t_ll_pp_translate`.
/// 2. vA and vB are the side values ([`BondData::side_value`]). c = `(pB − pA) × dA + (dA · dB < 0 ? −vB : vB)`, e =
///    `vA − c`, and w = fA − fB with the length lw.
/// 3. If `L > lw`: `DCM2_t_l_p(A)` and the status 1 when `|e| <= L` (or NaN), else a failure.
/// 4. Else the construction fails if `|e| > L + lw`. If `lw − L > |e|`: k = `sqrt((lw + e)·(lw − e)) / lw`, and the
///    status is `1 + [Lg / E <= 1000·lw]`. Else k = 0 and the status is 1. A root more than 1 negates k.
/// 5. The new direction is m = `k·u + (−e / lw)·(u.y, −u.x)` with u = w / lw. With s = m × dA and c' = m · dA, the
///    line turns by `then_rotate(C, s, c', L, A, E)`. If `|s| > A`, the centre C is `pA + k'·dA` with k' =
///    `(0.5·(vA + c) + (pA − (fA + fB)·0.5) × m) / s`. Else C is pA, and a translation along (m.y, −m.x) follows.
pub fn t_ll_pp(a: &BondData, b: &BondData, root: i32, t: &mut Transform2d) -> TStatus {
    let g = a.globals;
    let da = a.gm_direction();
    let db = b.gm_direction();
    if da.cross(db).abs() > g.angular {
        return t_ll_pp_translate(a, b, t);
    }
    let va = a.side_value();
    let vb = b.side_value();
    let fa = a.gm_value_f();
    let fb = b.gm_value_f();
    let pa = a.gm_value();
    let pb = b.gm_value();
    let dot = da.dot(db);
    let signed_vb = if dot < 0.0 { -vb } else { vb };
    let c = (pb - pa).cross(da) + signed_vb;
    let w = fa - fb;
    let e = va - c;
    let lw = w.length();
    if !branch::jbe(g.linear, lw) {
        if branch::jbe(e.abs(), g.linear) {
            t_l_p(a, t);
            return TStatus::Resolution;
        }
        return TStatus::Failed;
    }
    if e.abs() > g.linear + lw {
        return TStatus::Failed;
    }
    let (mut k, status) = if lw - g.linear > e.abs() {
        let k = maths::sqrt((lw + e) * (lw - e)) / lw;
        let exact = branch::jbe(g.accuracy / g.epsilon, 1000.0 * lw);
        (k, if exact { TStatus::Exact } else { TStatus::Resolution })
    } else {
        (0.0, TStatus::Resolution)
    };
    let u = Vec2::new(w.x / lw, w.y / lw);
    if root > 1 {
        k = -k;
    }
    let normal = Vec2::new(u.y, -u.x);
    let m = (u * k) + (normal * (-e / lw));
    let cos = m.dot(da);
    let sin = m.cross(da);
    if sin.abs() > g.angular {
        let middle = (fa + fb) * 0.5;
        let across = (pa - middle).cross(m);
        let centre = pa + da * (((0.5 * (va + c)) + across) / sin);
        t.then_rotate_composed(centre, sin, cos, g.linear, g.angular, g.epsilon);
    } else {
        t.then_rotate_composed(pa, sin, cos, g.linear, g.angular, g.epsilon);
        let n = Vec2::new(m.y, -m.x);
        let target = ((fa + fb) - n * (va + c)) * 0.5;
        let across = (target - pa).cross(m);
        t.then_translate(n * across);
    }
    status
}

/// Move a line to two point distances in the translation-only form: `t_ll_pp_translate(A, B, T)` (0xb1e370).
///
/// 1. vA and vB are the side values. P1 = `(pA + vA·nA) + (fB − fA)` and P2 = `pB + vB·nB`, with n = (d.y, −d.x)
///    for each direction.
/// 2. If `|dB × dA| <= A` (or NaN): the construction fails unless `L > |dB × (P2 − P1)|`. Then C = `P1 + ((fB −
///    P1) · dA)·dA`, and the status is 2 if `|dB × (P2 − P1)| <= Lg` (or NaN), else 1.
/// 3. Else C = `P1 + ((dB × (P2 − P1)) / (dB × dA))·dA`, and the status is 2.
/// 4. The translation is fB − C.
pub fn t_ll_pp_translate(a: &BondData, b: &BondData, t: &mut Transform2d) -> TStatus {
    let g = a.globals;
    let da = a.gm_direction();
    let db = b.gm_direction();
    let va = a.side_value();
    let vb = b.side_value();
    let fa = a.gm_value_f();
    let fb = b.gm_value_f();
    let pa = a.gm_value();
    let pb = b.gm_value();
    let w = fb - fa;
    let p1 = (pa + Vec2::new(da.y, -da.x) * va) + w;
    let p2 = pb + Vec2::new(db.y, -db.x) * vb;
    let (centre, status) = if branch::jbe(db.cross(da).abs(), g.angular) {
        // `comisd L, gap` with `jbe` (0xb1e787): a NaN gap fails.
        let gap = db.cross(p2 - p1).abs();
        if branch::jbe(g.linear, gap) {
            return TStatus::Failed;
        }
        let s = (fb - p1).dot(da);
        let centre = p1 + da * s;
        let status = if branch::jbe(gap, g.accuracy) {
            TStatus::Exact
        } else {
            TStatus::Resolution
        };
        (centre, status)
    } else {
        let k = db.cross(p2 - p1) / db.cross(da);
        (p1 + da * k, TStatus::Exact)
    };
    t.then_translate(fb - centre);
    status
}

/// Move a line to a distance from a fixed line: `DCM2_t_l_l_d(DCM2_bond_data *, DCM2_transform_2d *)` (0xb23740).
///
/// 1. The target v is the value, negated for a kept root other than 1.
/// 2. The construction fails unless `|dm × df| <= A` (`comisd` with `jbe`: a NaN continues).
/// 3. q is the point of the fixed line. With the order byte (+40), q = `q − v·(dm.y, −dm.x)`. Else q = `q +
///    v·(df.y, −df.x)`.
/// 4. With nf = (df.y, −df.x), the translation is `((q − pm) × df)·nf`.
///
/// The result is [`TStatus::Exact`].
pub fn t_l_l_d(b: &BondData, t: &mut Transform2d) -> TStatus {
    let g = b.globals;
    let v = if b.kept_root() != 1 { -b.value } else { b.value };
    let dm = b.gm_direction();
    let df = b.gm_direction_f();
    if !branch::jbe(dm.cross(df).abs(), g.angular) {
        return TStatus::Failed;
    }
    let mut q = b.gm_value_f();
    if b.order {
        q = q - Vec2::new(dm.y, -dm.x) * v;
    } else {
        q = q + Vec2::new(df.y, -df.x) * v;
    }
    let nf = Vec2::new(df.y, -df.x);
    let c = (q - b.gm_value()).cross(df);
    t.then_translate(nf * c);
    TStatus::Exact
}

/// Return `true` if the geometries that the two bonds move are identical in the view: `DCM2_geometry::identical(g1,
/// g2, L, A, false)` (0x5c35e0) from `DCM2_t_1d_1a` (0xb2600d). L and A are the manager globals +88 and +96. O(1).
///
/// The geometries can be two different copies. In `lk_vertical`, the two bonds of a rigid set move the copies of
/// two coincident lines.
fn identical(a: &BondData, b: &BondData) -> bool {
    let g = a.globals;
    super::super::identical::identical(a.moving(), b.moving(), g.linear, g.angular, false, a.view())
}

/// Move a geometry to a distance and an angle: `DCM2_t_1d_1a(DCM2_bond_data *D, DCM2_bond_data *A, T,
/// DCM2_vec_2d *centre)` (0xb25c70).
///
/// D is the distance bond and A the angle bond. The two paths:
///
/// - **A line with a distance to a point**, no preferred centre, and identical geometries: the line moves to the
///   side value of D (`(c − v)·n`, as `DCM2_t_l_p`), then `DCM2_t_l_l_a(A, T, pf)` turns it around the fixed point
///   pf. The status is 2.
/// - **Else**: `DCM2_t_l_l_a(A, local, centre)` writes a new identity transform. A copy of the geometry that moves
///   gets that transform, and T becomes `local ∘ T`. Then a copy of D with the copy as its geometry (`load_geom`
///   with `keep`) selects the construction by `4·alias(geometry) + alias(partner)`: 0 `DCM2_t_p_p`, 1
///   `DCM2_t_p_l`, 4 `DCM2_t_l_p`, 5 `DCM2_t_l_l_d`. Other indexes give 0.
///
/// # Panics
///
/// For a curve that moves (task G.7), for the curve constructions of the second path (task G.7), and for the panics of
/// [`crate::construct::line_curve::t_ll_lpa`], which the first path calls for a curve partner of D (alias 3). That
/// construction writes the help parameter of the partner into the dimension data of D.
pub fn t_1d_1a(d: &mut BondData, a: &BondData, t: &mut Transform2d, centre: Option<Vec2>) -> TStatus {
    let g = d.globals;
    let line = GeometryKind::LINE;
    if d.moving_alias == line && centre.is_none() {
        match d.gm_alias_f().0 {
            0 if identical(d, a) => {
                let v = d.side_value();
                let dm = d.gm_direction();
                let _ = a.gm_direction_f();
                let pf = d.gm_value_f();
                let n = Vec2::new(dm.y, -dm.x);
                let c = (pf - d.gm_value()).cross(dm);
                t.then_translate(n * (c - v));
                t_l_l_a(a, t, Some(pf));
                return TStatus::Exact;
            }
            3 => return crate::construct::line_curve::t_ll_lpa(a, d, t),
            _ => {}
        }
    }
    let mut local = Transform2d::IDENTITY;
    if d.moving_alias == GeometryKind::ELLIPSE {
        not_ported(
            "t_1d_1a of a curve that moves (DCM2_dim_end::dm_get_parameter)",
            0xb2_5c70,
            "G.7",
        );
    }
    t_l_l_a(a, &mut local, centre);
    let view = *d.view();
    let mut copy = BondGeometry {
        copy: true,
        ..*d.moving()
    };
    copy.apply_transform(&local, &view);
    local.compose_onto(t, g.angular, g.epsilon, false);
    let mut moved = *d;
    moved.load_geom(copy, true);
    let index = (4 * moved.moving_alias.0).wrapping_add(moved.gm_alias_f().0);
    match index {
        0 => t_p_p(&moved, t),
        1 => t_p_l(&moved, t),
        4 => t_l_p(&moved, t),
        5 => t_l_l_d(&moved, t),
        3 | 7 | 12 | 13 | 15 => not_ported("the curve forms of t_1d_1a (DCM2_t_p_pa and others)", 0xb2_5c70, "G.7"),
        _ => TStatus::Failed,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::construct::bond::tests::{data, globals, line, point};
    use crate::model::kinds::ConstraintKind;

    fn bond(
        moving: BondGeometry<'static>,
        fixed: BondGeometry<'static>,
        kind: ConstraintKind,
        v: f64,
    ) -> BondData<'static> {
        BondData::new(Some(moving), Some(fixed), Some(data(kind, v)), true, v, None, globals())
    }

    #[test]
    fn pp_ppa_root_gives_3_for_coincident_points_and_the_side_of_the_tangent() {
        let (a, l) = (1.0e-10, 1.0e-8);
        let t = Vec2::new(1.0, 0.0);
        assert_eq!(pp_ppa_root(Vec2::new(1.0, 1.0), Vec2::new(1.0, 1.0), t, a, l), 3);
        // p − q along the tangent: u·n = 1 > −A, and A > |u·n| is false.
        assert_eq!(pp_ppa_root(Vec2::new(2.0, 0.0), Vec2::ZERO, t, a, l), 2);
        assert_eq!(pp_ppa_root(Vec2::new(-2.0, 0.0), Vec2::ZERO, t, a, l), 1);
        // p − q normal to the tangent: u·n = 0, thus the bit is 1 and A > |u·n|.
        assert_eq!(pp_ppa_root(Vec2::new(0.0, 2.0), Vec2::ZERO, t, a, l), 4);
        // A NaN distance continues (`ja`). `D3U_normalise` gives (1, 0) for a NaN length, thus u·n = 1.
        assert_eq!(pp_ppa_root(Vec2::new(f64::NAN, 0.0), Vec2::ZERO, t, a, l), 2);
        // A NaN tangent also becomes (1, 0).
        assert_eq!(
            pp_ppa_root(Vec2::new(-2.0, 0.0), Vec2::ZERO, Vec2::new(f64::NAN, 0.0), a, l),
            1
        );
    }

    #[test]
    fn the_point_line_forms_with_a_curve_give_0_and_clear_the_flag() {
        let p = point(0.0, 1.0);
        let mut a = bond(p, point(-3.0, -3.0), ConstraintKind::DISTANCE, 5.0);
        let mut b = bond(p, line((0.0, 0.0), (1.0, 0.0)), ConstraintKind::DISTANCE, 1.0);
        // P / C / L (28) and P / L / C (52): `DCM2_r_pp_lpa` gives 0.
        a.fixed_alias = GeometryKind::ELLIPSE;
        a.fixed = None;
        let mut flag = true;
        assert_eq!(two_distance_index(&a, &b), 0x1C);
        assert_eq!(r_2d(&mut a, &mut b, false, Some(&mut flag)), 0);
        assert!(!flag);
        let mut flag = true;
        assert_eq!(r_2d(&mut b, &mut a, true, Some(&mut flag)), 0);
        assert!(!flag);
    }

    #[test]
    fn a_point_at_two_distances_takes_the_root_side() {
        // The point (0, 1) at the distance 5 from (−3, −3) and from (3, −3).
        let p = point(0.0, 1.0);
        let mut a = bond(p, point(-3.0, -3.0), ConstraintKind::DISTANCE, 5.0);
        let mut b = bond(p, point(3.0, -3.0), ConstraintKind::DISTANCE, 5.0);
        let root = r_2d(&mut a, &mut b, false, None);
        let mut t = Transform2d::IDENTITY;
        assert_eq!(t_2d(&mut a, &mut b, root, &mut t, false, None), TStatus::Exact);
        assert_eq!(t.apply(Vec2::new(0.0, 1.0)), Vec2::new(0.0, 1.0));
        // One point moves, thus the offset is zero and the side bit (bit 1) selects. The other side gives the
        // mirror point (0, −7).
        let other = ((root - 1) ^ 2) + 1;
        let mut t = Transform2d::IDENTITY;
        t_2d(&mut a, &mut b, other, &mut t, false, None);
        assert_eq!(t.apply(Vec2::new(0.0, 1.0)), Vec2::new(0.0, -7.0));
    }

    #[test]
    fn two_distances_that_do_not_meet_fail() {
        let p = point(0.0, 0.0);
        let a = bond(p, point(-3.0, 0.0), ConstraintKind::DISTANCE, 1.0);
        let b = bond(p, point(3.0, 0.0), ConstraintKind::DISTANCE, 1.0);
        let mut t = Transform2d::IDENTITY;
        assert_eq!(t_pp_pp_translate(&a, &b, 1, &mut t, None), TStatus::Failed);
        assert_eq!(t, Transform2d::IDENTITY);
    }

    #[test]
    fn two_touching_circles_give_the_tangent_point() {
        // The two distances 3 from (−3, 0) and (3, 0): the one point (0, 0), status 1.
        let p = point(0.0, 1.0);
        let a = bond(p, point(-3.0, 0.0), ConstraintKind::DISTANCE, 3.0);
        let b = bond(p, point(3.0, 0.0), ConstraintKind::DISTANCE, 3.0);
        let mut t = Transform2d::IDENTITY;
        assert_eq!(t_pp_pp_translate(&a, &b, 1, &mut t, None), TStatus::Resolution);
        assert_eq!(t.apply(Vec2::new(0.0, 1.0)), Vec2::new(0.0, 0.0));
    }

    #[test]
    fn concentric_partners_move_along_the_present_direction() {
        let p = point(0.0, 2.0);
        let a = bond(p, point(0.0, 0.0), ConstraintKind::DISTANCE, 1.0);
        let b = bond(p, point(0.0, 0.0), ConstraintKind::DISTANCE, 1.0);
        let mut t = Transform2d::IDENTITY;
        assert_eq!(t_pp_pp_translate(&a, &b, 1, &mut t, None), TStatus::Resolution);
        assert_eq!(t.apply(Vec2::new(0.0, 2.0)), Vec2::new(0.0, 1.0));
        let b = bond(p, point(0.0, 0.0), ConstraintKind::DISTANCE, 2.0);
        let mut t = Transform2d::IDENTITY;
        assert_eq!(t_pp_pp_translate(&a, &b, 1, &mut t, None), TStatus::Failed);
    }

    #[test]
    fn the_root_of_two_point_distances_has_the_bits_of_the_code() {
        // pA = pB = (0, 1), fA = (−3, −3), fB = (3, −3): the base vectors (3, 4) and (−3, 4).
        let p = point(0.0, 1.0);
        let a = bond(p, point(-3.0, -3.0), ConstraintKind::DISTANCE, 5.0);
        let b = bond(p, point(3.0, -3.0), ConstraintKind::DISTANCE, 5.0);
        // b0: (0.6, 0.8) × (−0.6, 0.8) = 0.96 > −A, thus 0. b1: ((0, 1) − (−3, −3)) × (−6, 0) = 24 > 0, thus 0.
        assert_eq!(r_pp_pp_translate(&a, &b), 1);
        let q = point(0.0, -7.0);
        let a = bond(q, point(-3.0, -3.0), ConstraintKind::DISTANCE, 5.0);
        let b = bond(q, point(3.0, -3.0), ConstraintKind::DISTANCE, 5.0);
        // b0: (0.6, −0.8) × (−0.6, −0.8) = −0.96, thus 1. b1: (3, −4) × (−6, 0) = −24, thus 2.
        assert_eq!(r_pp_pp_translate(&a, &b), 4);
    }

    #[test]
    fn a_point_with_a_point_distance_and_a_line_distance() {
        // The point at the distance 5 from (0, 0) and at the distance 3 from the line y = 0.
        let p = point(4.0, 3.5);
        let mut a = bond(p, point(0.0, 0.0), ConstraintKind::DISTANCE, 5.0);
        let mut b = bond(p, line((0.0, 0.0), (1.0, 0.0)), ConstraintKind::DISTANCE, 3.0);
        r_p_l_root(&mut b);
        let root = r_2d(&mut a, &mut b, false, None);
        let mut t = Transform2d::IDENTITY;
        let status = t_2d(&mut a, &mut b, root, &mut t, false, None);
        assert_eq!(status, TStatus::Exact);
        let moved = t.apply(Vec2::new(4.0, 3.5));
        assert_eq!(moved.y.abs(), 3.0);
        assert_eq!(moved.length(), 5.0);
    }

    /// Store the root of a point–line bond as `root_from_one` does.
    fn r_p_l_root(b: &mut BondData) {
        super::super::r_p_l(b, None);
    }

    #[test]
    fn a_point_with_two_line_distances() {
        // The point at the distance 1 from y = 0 and from x = 0.
        let p = point(2.0, 3.0);
        let mut a = bond(p, line((0.0, 0.0), (1.0, 0.0)), ConstraintKind::DISTANCE, 1.0);
        let mut b = bond(p, line((0.0, 0.0), (0.0, 1.0)), ConstraintKind::DISTANCE, 1.0);
        r_p_l_root(&mut a);
        r_p_l_root(&mut b);
        let root = r_2d(&mut a, &mut b, false, None);
        assert_eq!(root, 1);
        let mut t = Transform2d::IDENTITY;
        assert_ne!(t_2d(&mut a, &mut b, root, &mut t, false, None), TStatus::Failed);
        let moved = t.apply(Vec2::new(2.0, 3.0));
        assert_eq!((moved.x.abs(), moved.y.abs()), (1.0, 1.0));
    }

    #[test]
    fn a_line_with_two_point_distances() {
        // The line y = 1 at the distance 2 from (0, 0) and from (4, 0): it moves to y = 2 or y = −2.
        let l = line((0.0, 1.0), (1.0, 0.0));
        let mut a = bond(l, point(0.0, 0.0), ConstraintKind::DISTANCE, 2.0);
        let mut b = bond(l, point(4.0, 0.0), ConstraintKind::DISTANCE, 2.0);
        super::super::r_l_p(&mut a);
        super::super::r_l_p(&mut b);
        let root = r_2d(&mut a, &mut b, false, None);
        let mut t = Transform2d::IDENTITY;
        assert_ne!(t_2d(&mut a, &mut b, root, &mut t, false, None), TStatus::Failed);
        let q0 = t.apply(Vec2::new(0.0, 1.0));
        let q1 = t.apply(Vec2::new(1.0, 1.0));
        let d = (q1 - q0).normalised();
        assert!((((Vec2::new(0.0, 0.0) - q0).cross(d)).abs() - 2.0).abs() < 1.0e-12);
        assert!((((Vec2::new(4.0, 0.0) - q0).cross(d)).abs() - 2.0).abs() < 1.0e-12);
    }

    #[test]
    fn a_line_with_a_point_distance_and_an_angle() {
        // The line through (0, 1) with the direction (1, 0), at the distance 1 from (0, 0) and at the angle 0 to
        // the fixed line with the direction (0, 1).
        let l = line((0.0, 1.0), (1.0, 0.0));
        let mut d = bond(l, point(0.0, 0.0), ConstraintKind::DISTANCE, 1.0);
        super::super::r_l_p(&mut d);
        let a = bond(l, line((5.0, 5.0), (0.0, 1.0)), ConstraintKind::ANGLE, 0.0);
        let mut t = Transform2d::IDENTITY;
        assert_eq!(t_1d_1a(&mut d, &a, &mut t, None), TStatus::Exact);
        let q0 = t.apply(Vec2::new(0.0, 1.0));
        let q1 = t.apply(Vec2::new(1.0, 1.0));
        let dir = q1 - q0;
        assert!(dir.x.abs() < 1.0e-15 && (dir.y.abs() - 1.0).abs() < 1.0e-15);
        assert!((((Vec2::ZERO - q0).cross(dir)).abs() - 1.0).abs() < 1.0e-15);
    }

    #[test]
    fn two_coincident_lines_that_move_take_the_first_path_of_t_1d_1a() {
        // The form of lk_vertical: the distance bond moves one line, and the angle bond moves a different line on it.
        let l1 = line((0.0, 1.0), (1.0, 0.0));
        let l2 = line((7.0, 1.0), (-2.0, 0.0));
        let mut d = bond(l1, point(0.0, 0.0), ConstraintKind::DISTANCE, 1.0);
        super::super::r_l_p(&mut d);
        let a = bond(l2, line((5.0, 5.0), (0.0, 1.0)), ConstraintKind::ANGLE, 0.0);
        assert!(super::identical(&d, &a));
        let mut t = Transform2d::IDENTITY;
        assert_eq!(t_1d_1a(&mut d, &a, &mut t, None), TStatus::Exact);
        let dir = t.apply(Vec2::new(1.0, 1.0)) - t.apply(Vec2::new(0.0, 1.0));
        assert!(dir.x.abs() < 1.0e-15 && (dir.y.abs() - 1.0).abs() < 1.0e-15);
        // A parallel line at the distance 1 is not identical.
        let offset = bond(
            line((0.0, 2.0), (1.0, 0.0)),
            line((5.0, 5.0), (0.0, 1.0)),
            ConstraintKind::ANGLE,
            0.0,
        );
        assert!(!super::identical(&d, &offset));
    }

    #[test]
    fn a_line_with_a_line_distance_and_an_angle() {
        let l = line((0.0, 3.0), (1.0, 1.0));
        let mut d = bond(l, line((0.0, 0.0), (1.0, 0.0)), ConstraintKind::DISTANCE, 2.0);
        crate::construct::points_lines::r_l_l_d(&mut d);
        let a = bond(l, line((0.0, 0.0), (1.0, 0.0)), ConstraintKind::ANGLE, 0.0);
        let mut t = Transform2d::IDENTITY;
        assert_eq!(t_1d_1a(&mut d, &a, &mut t, None), TStatus::Exact);
        // The line turns parallel to y = 0 and moves to the distance 2.
        let q0 = t.apply(Vec2::new(0.0, 3.0));
        let q1 = t.apply(Vec2::new(1.0, 4.0));
        assert!((q1.y - q0.y).abs() < 1.0e-12);
        assert!((q0.y.abs() - 2.0).abs() < 1.0e-12);
    }

    #[test]
    fn r_1d_1a_clears_the_flag_only_for_curves() {
        let l = line((0.0, 1.0), (1.0, 0.0));
        let d = bond(l, point(0.0, 0.0), ConstraintKind::DISTANCE, 1.0);
        let a = bond(l, line((0.0, 0.0), (0.0, 1.0)), ConstraintKind::ANGLE, 0.0);
        let mut flag = true;
        assert_eq!(r_1d_1a(&d, &a, Some(&mut flag)), 0);
        assert!(flag);
        assert_eq!(r_1d_1a(&d, &a, None), 0);
    }

    #[test]
    fn the_line_index_of_r_2d() {
        // A line and two points: 1 + [−L > (fA − fB) · d].
        let l = line((0.0, 1.0), (1.0, 0.0));
        let mut a = bond(l, point(0.0, 0.0), ConstraintKind::DISTANCE, 1.0);
        let mut b = bond(l, point(4.0, 0.0), ConstraintKind::DISTANCE, 1.0);
        assert_eq!(r_2d(&mut a, &mut b, false, None), 2);
        assert_eq!(r_2d(&mut b, &mut a, false, None), 1);
        assert_eq!(r_2d(&mut a, &mut b, true, None), 0);
    }

    #[test]
    fn r_pp_ll_compares_the_two_positions_along_the_first_line() {
        let a = bond(
            point(0.0, 0.0),
            line((0.0, 3.0), (1.0, 0.0)),
            ConstraintKind::DISTANCE,
            1.0,
        );
        let b = bond(
            point(1.0, 0.0),
            line((3.0, 0.0), (0.0, 1.0)),
            ConstraintKind::DISTANCE,
            1.0,
        );
        // ((0, 0) − (1, 0)) · (1, 0) = −1: the root 2.
        assert_eq!(r_pp_ll(&a, &b), 2);
        assert_eq!(r_pp_ll(&b, &a), 1);
        assert_eq!(r_pp_ll_translate(&a, &b), 0);
    }

    #[test]
    fn the_roots_3_and_4_of_r_pp_pl_translate() {
        let l = line((0.0, 5.0), (1.0, 0.0));
        // p − f is normal to the line: v = 0, thus L > |v| and the root 3.
        let mut p = bond(point(0.0, 1.0), point(0.0, 0.0), ConstraintKind::DISTANCE, 1.0);
        let mut b = bond(point(0.0, 1.0), l, ConstraintKind::DISTANCE, 1.0);
        assert_eq!(r_pp_pl_translate(&mut p, &mut b), 3);
        // A small negative v gives 4.
        let mut p = bond(point(-1.0e-9, 1.0), point(0.0, 0.0), ConstraintKind::DISTANCE, 1.0);
        assert_eq!(r_pp_pl_translate(&mut p, &mut b), 4);
        // A large v gives 1 or 2.
        let mut p = bond(point(-1.0, 1.0), point(0.0, 0.0), ConstraintKind::DISTANCE, 1.0);
        assert_eq!(r_pp_pl_translate(&mut p, &mut b), 2);
    }

    #[test]
    fn the_bits_2_3_and_4_of_r_pp_pp_translate() {
        let p = point(0.0, 5.0);
        // The two base vectors (0, 5) and (0, 4) are parallel: b3 = 8.
        let mut a = bond(p, point(0.0, 0.0), ConstraintKind::DISTANCE, 5.0);
        let b = bond(p, point(0.0, 1.0), ConstraintKind::DISTANCE, 4.0);
        assert_eq!(r_pp_pp_translate(&a, &b), 9);
        // A third end along (0, −1): (fA − fB) · d3 = 1 > A, thus b2 = 4.
        a.third = Some(line((0.0, 0.0), (0.0, -1.0)));
        assert_eq!(r_pp_pp_translate(&a, &b), 13);
        a.third = Some(line((0.0, 0.0), (0.0, 1.0)));
        assert_eq!(r_pp_pp_translate(&a, &b), 9);
        // Two partners nearer than L with a third end: b4 = 16.
        let b = bond(p, point(0.0, 0.0), ConstraintKind::DISTANCE, 5.0);
        assert_eq!(r_pp_pp_translate(&a, &b), 25);
    }

    #[test]
    fn t_pp_pl_translate_takes_the_shorter_move_with_bit_1() {
        // The distance 5 from (0, 0) and the distance 0 from y = 3: the points (4, 3) and (−4, 3). The inputs
        // give exact sums: the code moves the point of the line by the offset of the two positions.
        let start = Vec2::new(-3.75, 2.75);
        let p = point(start.x, start.y);
        let a = bond(p, point(0.0, 0.0), ConstraintKind::DISTANCE, 5.0);
        let mut b = bond(p, line((0.0, 3.0), (1.0, 0.0)), ConstraintKind::DISTANCE, 0.0);
        b.set_root(1);
        // Bit 1 clear: the chirality bit 0 gives +h.
        let mut t = Transform2d::IDENTITY;
        assert_eq!(t_pp_pl_translate(&a, &b, 1, &mut t), TStatus::Exact);
        assert_eq!(t.translation(), Vec2::new(4.0, 3.0) - start);
        // Bit 1 set: the shorter move.
        let mut t = Transform2d::IDENTITY;
        assert_eq!(t_pp_pl_translate(&a, &b, 3, &mut t), TStatus::Exact);
        assert_eq!(t.translation(), Vec2::new(-4.0, 3.0) - start);
    }

    #[test]
    fn t_pp_ll_translate_moves_the_point_to_the_two_lines() {
        let p = point(2.0, 3.0);
        let mut a = bond(p, line((0.0, 0.0), (1.0, 0.0)), ConstraintKind::DISTANCE, 1.0);
        let mut b = bond(p, line((0.0, 0.0), (0.0, 1.0)), ConstraintKind::DISTANCE, 1.0);
        super::super::r_p_l(&mut a, None);
        super::super::r_p_l(&mut b, None);
        let mut t = Transform2d::IDENTITY;
        assert_eq!(t_2d_translate(&mut a, &mut b, 1, &mut t), TStatus::Exact);
        assert_eq!(t.apply(Vec2::new(2.0, 3.0)), Vec2::new(1.0, 1.0));
        // The other form gives the same point.
        let mut u = Transform2d::IDENTITY;
        t_2d(&mut a, &mut b, 1, &mut u, false, None);
        assert_eq!(u.apply(Vec2::new(2.0, 3.0)), Vec2::new(1.0, 1.0));
    }

    #[test]
    fn t_2d_translate_of_two_point_distances() {
        let p = point(0.0, 1.0);
        let mut a = bond(p, point(-3.0, -3.0), ConstraintKind::DISTANCE, 5.0);
        let mut b = bond(p, point(3.0, -3.0), ConstraintKind::DISTANCE, 5.0);
        let mut t = Transform2d::IDENTITY;
        assert_eq!(t_2d_translate(&mut a, &mut b, 1, &mut t), TStatus::Exact);
        assert_eq!(t.apply(Vec2::new(0.0, 1.0)), Vec2::new(0.0, 1.0));
        // Two lines (index 21) are not ported in the translation-only form.
        let l = line((0.0, 1.0), (1.0, 0.0));
        let mut a = bond(l, line((0.0, 0.0), (1.0, 0.0)), ConstraintKind::DISTANCE, 1.0);
        let mut b = bond(l, line((0.0, 0.0), (0.0, 1.0)), ConstraintKind::DISTANCE, 1.0);
        let result = std::panic::catch_unwind(move || {
            let mut t = Transform2d::IDENTITY;
            t_2d_translate(&mut a, &mut b, 1, &mut t)
        });
        assert!(result.is_err());
    }

    #[test]
    fn t_l_l_d_uses_the_order_byte() {
        let mut b = bond(
            line((0.0, 0.0), (1.0, 0.0)),
            line((0.0, 3.0), (1.0, 0.0)),
            ConstraintKind::DISTANCE,
            1.0,
        );
        b.set_root(1);
        let mut t = Transform2d::IDENTITY;
        assert_eq!(t_l_l_d(&b, &mut t), TStatus::Exact);
        assert_eq!(t.translation(), Vec2::new(0.0, 4.0));
        b.order = false;
        let mut t = Transform2d::IDENTITY;
        t_l_l_d(&b, &mut t);
        assert_eq!(t.translation(), Vec2::new(0.0, 2.0));
        // Lines that are not parallel fail.
        let b = bond(
            line((0.0, 0.0), (1.0, 0.0)),
            line((0.0, 3.0), (0.0, 1.0)),
            ConstraintKind::DISTANCE,
            1.0,
        );
        let mut t = Transform2d::IDENTITY;
        assert_eq!(t_l_l_d(&b, &mut t), TStatus::Failed);
    }

    #[test]
    fn the_nan_branches_follow_the_machine_code() {
        // t_pp_pp_translate: a NaN distance of the partners takes the normal path (jbe) and the h branch (jbe).
        let p = point(0.0, 1.0);
        let a = bond(p, point(f64::NAN, 0.0), ConstraintKind::DISTANCE, 1.0);
        let b = bond(p, point(3.0, 0.0), ConstraintKind::DISTANCE, 1.0);
        let mut t = Transform2d::IDENTITY;
        assert_eq!(t_pp_pp_translate(&a, &b, 1, &mut t, None), TStatus::Exact);
        assert!(t.tx.is_nan());
        // t_ll_pp_translate: a NaN gap of two parallel lines fails (jbe).
        let l = line((0.0, 1.0), (1.0, 0.0));
        let a = bond(l, point(0.0, 0.0), ConstraintKind::DISTANCE, f64::NAN);
        let b = bond(l, point(4.0, 0.0), ConstraintKind::DISTANCE, 1.0);
        let mut t = Transform2d::IDENTITY;
        assert_eq!(t_ll_pp_translate(&a, &b, &mut t), TStatus::Failed);
        // t_ll_pp: a NaN distance of the partners takes the normal path (jbe), not DCM2_t_l_p.
        let a = bond(l, point(f64::NAN, 0.0), ConstraintKind::DISTANCE, 1.0);
        let b = bond(l, point(4.0, 0.0), ConstraintKind::DISTANCE, 1.0);
        let mut t = Transform2d::IDENTITY;
        assert_eq!(t_ll_pp(&a, &b, 1, &mut t), TStatus::Resolution);
        assert!(t.c.is_nan());
        // t_pp_pl_translate: a NaN error gives the status 2 (cmovbe).
        let p = point(1.0, 1.0);
        let a = bond(p, point(0.0, 0.0), ConstraintKind::DISTANCE, f64::NAN);
        let b = bond(p, line((0.0, 3.0), (1.0, 0.0)), ConstraintKind::DISTANCE, 1.0);
        let mut t = Transform2d::IDENTITY;
        assert_eq!(t_pp_pl_translate(&a, &b, 1, &mut t), TStatus::Exact);
    }
}
