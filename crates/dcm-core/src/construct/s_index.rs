//! The s index of the geometry solver: `DCM2_geometry_solver::s_index` (0x58ddb0), `s_index_from_two`
//! (0x58b650), `DCM2_singular_index` (0x96d5d0), and `DCM2_singular_vector` (0x96d0c0) (notes section 34.6).
//!
//! The s index of two bonds is the absolute cross product of their two singular vectors. A singular vector is a unit
//! vector normal to the positions that one bond lets the geometry have. Thus the value is the sine of the angle
//! between the two curves of positions.
//!
//! The paths that the slice does not reach stop with the task that ports them: the parametric curves and the
//! ellipses (task B.3), the stars and the three-ended bonds (task B.4), the circle partners of two COINCIDENT bonds
//! (task G.7), the correct s indices of the localised modes (task K.5), and the solver of one bond (task L.6). The
//! circles that the solver moves go to [`super::non_rigid`], and a circle with three bonds goes to
//! [`super::circle_three`].

use d3u::geom::Vec2;

use super::bond::BondData;
use super::dispatch::{GeometrySolver, SolverGeometry};
use super::ellipse::dm_get_parameter;
use super::geometry::{BondGeometry, ViewContext};
use super::parametric::{POINT_AND_TANGENT, Wanted};
use super::spline_root::PN_DEFAULT;
use crate::branch;
use crate::measure::geometries::gm_distance_to_point;
use crate::model::dimension::DimensionData;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::resolve::s_index::{SIndex, SIndexCase};

/// Panic for an s index function that this port does not have yet.
fn not_ported(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) comes with task {task}")
}

/// P′ and P″ with no P: the outputs of the calls of slot 61 in `DCM2_singular_vector` (0x96d0c0) for a line with a
/// curve partner and for a curve that moves.
const DERIVATIVES: Wanted = [false, true, true];

/// An s index with a value and a case.
const fn index(value: f64, case: i32) -> SIndex {
    SIndex {
        value,
        case: SIndexCase(case),
    }
}

/// `LABEL_15` of `DCM2_singular_index`: the case 3 with the value 0.0.
const ZERO_VALUE: SIndex = index(0.0, 3);
/// `LABEL_17` of `DCM2_singular_index`: the case 0 with the value −1.0.
const NOT_RESOLVABLE: SIndex = index(-1.0, 0);
/// `LABEL_32` of `DCM2_singular_index`: the case 4 with the value 2.0.
const LARGE: SIndex = index(2.0, 4);

/// The type COINCIDENT (6).
const COINCIDENT: i32 = 6;
/// The type TANGENT (7).
const TANGENT: i32 = 7;

/// Return `true` if two vectors are parallel: `DCM2_vec_2d::parallel(mg, b)` (0xb7fe90), `A > |a × b|`.
fn parallel(a: Vec2, angular: f64, b: Vec2) -> bool {
    angular > a.cross(b).abs()
}

/// The case of a value (`LABEL_54` of `DCM2_singular_index`): `comisd v, 1.5` with `setnbe` gives the case 4 for a
/// value more than 1.5, else the case 3. A NaN gives the case 3.
fn value_case(value: f64) -> SIndex {
    index(value, if value > 1.5 { 4 } else { 3 })
}

/// The singular vector of a bond: `DCM2_singular_vector(DCM2_bond_data *b)` (0x96d0c0). The result is a unit
/// vector, or (0, 0).
///
/// The cases of the alias of the geometry that moves (+144):
///
/// | Alias | Partner | Result |
/// |---|---|---|
/// | 1 (a line) | all | `(d.y, −d.x)`, with d the direction of the line (`gm_direction`) |
/// | 0 (a point or a circle) | a line | `(d.y, −d.x)`, with d the direction of the partner (`gm_direction_f`) |
/// | 0 | a point or a circle | `gm_value − gm_value_f`, divided by its length. If L > the length, (0, 0) |
/// | 0 | the aliases 3 thru 6 | `(P′.y, −P′.x)` of the partner at t, divided by its length. If L > the length, (0, 0) |
/// | 0 | the alias 2 and more than 6 | (0, 0) |
/// | 3 (a parametric curve) | all | `!normalised(P′)` at t for a DISTANCE, else (0, 0) |
/// | other than 0, 1, and 3 | all | (0, 0) |
///
/// The code does not normalize the two directions again. The division is `D3U_vec2::operator/=` (0xb5f150), which divides
/// each coordinate. The test of L is `comisd L, len` with `ja`, thus a NaN length gives the division.
///
/// The parametric paths read t with `DCM2_dim_end::dm_get_parameter` ([`dm_get_parameter`]) and P′ and P″ with slot
/// 61 of the curve (`transformed` and the side 2, the ellipse evaluator or the spline evaluator):
///
/// - A line with a parametric partner, with the correct s indices (the globals seed +8, byte +8) and the effective type
///   DISTANCE: t is on the end of the partner (`other_dim_end` of +24), with no `nr_info`. If `dm_get_parameter`
///   succeeds and L > |P″| (`comisd` with `jbe`, thus a NaN keeps the normal), the result is (0, 0).
/// - A point with a parametric partner: t is on the end of the partner, with the `nr_info` of the function. The
///   original then reads the discontinuity of the `nr_info` (`DCM2_nr_info::discontinuity`, 0x96d326). The
///   discontinuity maps of the port hold no discontinuity, thus the `DCM2_discontinuity_checker` path (0x96d348) does
///   not occur. The original does not read the result of `dm_get_parameter`.
/// - A parametric curve that moves, with the effective type DISTANCE: t is on its own end (+24), with no `nr_info`. If
///   `dm_get_parameter` succeeds, L ≤ |P′| (`comisd` with `jbe`, thus a NaN continues), and |P″| > L (`comisd` with
///   `jbe`), the result is `!normalised(P′)` = (u.y, −u.x) (`D3U_vec2::operator!`, 0xb5f1e0). Else (0, 0).
///   `D3U_vec2::normalised` (0xb5f7f0) agrees with [`Vec2::normalised`] for each length that is not a NaN.
///
/// # Panics
///
/// For a bond with no dimension data on a parametric path (the original reads a null dimension end), and for the
/// panics of [`dm_get_parameter`] and of the evaluators. The point path with a parametric curve of the application
/// that has discontinuities stops before the `DCM2_discontinuity_checker` (task G.7). The calls of slot 61 ask for
/// P′ and P″ on the line path and on the curve path, and for P and P′ on the point path.
#[must_use]
pub fn singular_vector(b: &BondData) -> Vec2 {
    let globals = b.globals;
    let l = globals.linear;
    match b.moving_alias.0 {
        1 => {
            let d = b.gm_direction();
            let normal = Vec2::new(d.y, -d.x);
            let curve = b.gm_alias_f() == GeometryKind::ELLIPSE;
            if curve && globals.correct_s_indices && b.effective_type() == ConstraintKind::DISTANCE {
                let partner = *b.fixed();
                let (ok, t) = dm_get_parameter(&dimension_of(b), !b.order, &partner, b.moving(), &globals);
                if ok
                    && l > parametric_derivatives(&partner, &globals.view, t, DERIVATIVES)
                        .1
                        .length()
                {
                    return Vec2::ZERO;
                }
            }
            normal
        }
        3 => {
            if b.effective_type() != ConstraintKind::DISTANCE {
                return Vec2::ZERO;
            }
            let curve = *b.moving();
            let (ok, t) = dm_get_parameter(&dimension_of(b), b.order, &curve, b.fixed(), &globals);
            if !ok {
                return Vec2::ZERO;
            }
            let (first, second) = parametric_derivatives(&curve, &globals.view, t, DERIVATIVES);
            if branch::jbe(l, first.length()) && !branch::jbe(second.length(), l) {
                let u = first.normalised();
                return Vec2::new(u.y, -u.x);
            }
            Vec2::ZERO
        }
        0 => {
            let r = match b.gm_alias_f().0 {
                1 => {
                    let d = b.gm_direction_f();
                    return Vec2::new(d.y, -d.x);
                }
                0 => b.gm_value() - b.gm_value_f(),
                3..=6 => {
                    let partner = *b.fixed();
                    let discontinuities = partner.parametric.map_or(0, |r| r.curve.discontinuities.count());
                    assert!(
                        discontinuities == 0,
                        "the DCM2_discontinuity_checker of DCM2_singular_vector (0x96d348) of a parametric curve with \
                         discontinuities comes with task G.7"
                    );
                    let (_, t) = dm_get_parameter(&dimension_of(b), !b.order, &partner, b.moving(), &globals);
                    let first = parametric_derivatives(&partner, &globals.view, t, POINT_AND_TANGENT).0;
                    Vec2::new(first.y, -first.x)
                }
                _ => return Vec2::ZERO,
            };
            let length = r.length();
            if b.globals.linear > length {
                Vec2::ZERO
            } else {
                Vec2::new(r.x / length, r.y / length)
            }
        }
        _ => Vec2::ZERO,
    }
}

/// The dimension data of a bond on a parametric path of [`singular_vector`]. O(1).
///
/// # Panics
///
/// For a bond with no dimension data: the original reads a null dimension end (+24).
fn dimension_of(b: &BondData) -> DimensionData {
    b.dimension.expect(
        "DCM2_singular_vector (0x96d0c0) of a parametric bond with no dimension data reads a null dimension end",
    )
}

/// P′ and P″ of the parametric curve `curve` at `t`: slot 61 with `transformed` and the side 2 (`DCM_PN_DEFAULT`). An
/// ellipse has no discontinuity, thus the side has no effect. O(p²) in the degree of a spline.
///
/// `wanted` gives the outputs that the call of the original asks for (the null pointers of slot 61): only a parametric
/// curve of the application sends them to the application. A conic uses its own evaluator, which calls no
/// application function.
///
/// # Panics
///
/// For a curve that is not an ellipse, a spline, an offset of an ellipse, a conic, or a parametric curve (task G.7),
/// and for the panics of the evaluators.
fn parametric_derivatives(curve: &BondGeometry, ctx: &ViewContext, t: f64, wanted: Wanted) -> (Vec2, Vec2) {
    match curve.kind {
        GeometryKind::PARAMETRIC => {
            let e = curve.parametric_app_evaluator(ctx, t, true, PN_DEFAULT, wanted);
            (e.first, e.second)
        }
        GeometryKind::CONIC => {
            let e = curve.conic_evaluator(ctx, t, true);
            (e.first, e.second)
        }
        GeometryKind::ELLIPSE => {
            let e = curve.ellipse_evaluator(ctx, t, true);
            (e.first, e.second)
        }
        GeometryKind::SPLINE => {
            let e = curve.spline_evaluator(ctx, t, true, PN_DEFAULT);
            (e.first, e.second)
        }
        GeometryKind::OFFSET_ELLIPSE => {
            let e = curve.offset_evaluator(ctx, t, true, true);
            (e.first, e.second)
        }
        other => not_ported(
            &format!(
                "the evaluator (slot 61) of the parametric type {} in DCM2_singular_vector",
                other.0
            ),
            0x96_d0c0,
            "G.7",
        ),
    }
}

/// The s index of two bonds of one geometry: `DCM2_singular_index(DCM2_bond_data *a1, DCM2_bond_data *a2)`
/// (0x96d5d0).
///
/// The function selects a path from the alias of the geometry that moves in `a1` (+144). L is the linear resolution
/// of `a1`.
///
/// | Alias | Result |
/// |---|---|
/// | 0 (a point or a circle) | `point_index`: the absolute cross product of the two singular vectors |
/// | 1 (a line) | `line_index`: the case 0, the case 4, or the case of the projection of two point partners |
/// | 3 (a parametric curve) | the case 3 with 0.0 without the correct s indices |
/// | 16 (a linear pattern) | the case 0 with −1.0 |
/// | other | the case 3 with 0.0 |
///
/// # Panics
///
/// For a parametric curve with the correct s indices, and for a parametric partner of a line or of a point (task
/// B.3).
#[must_use]
pub fn singular_index(a1: &BondData, a2: &BondData) -> SIndex {
    // `cmp edx, 3` with `jz` and `ja`: the compare is unsigned, thus a negative alias gives the case 3 with 0.0.
    match a1.moving_alias.0 {
        0 => point_index(a1, a2),
        1 => line_index(a1, a2),
        3 if a1.globals.correct_s_indices => not_ported("DCM2_singular_index of a parametric curve", 0x96_d5d0, "B.3"),
        16 => NOT_RESOLVABLE,
        _ => ZERO_VALUE,
    }
}

/// The path of a point or a circle in `DCM2_singular_index` (0x96d740 thru 0x96da50).
///
/// The value v is `|s1 × s2|`, with s1 and s2 the singular vectors of the two bonds. The result is the case 4 with
/// 2.0 if a support relationship of the two bonds exists for these configurations:
///
/// - Two points (+140 is 0) with two COINCIDENT bonds: a TANGENT relationship, if the partners are a circle and a
///   line, or a circle and a point with a circle or a line.
/// - Two circles (the type bits 0x404 of the two geometries that move): a COINCIDENT relationship, for a TANGENT
///   bond to a circle or a line and a COINCIDENT bond to a point, in each order.
///
/// Else the result is the case of v (`LABEL_54`). [`BondData::support_relationship`] reads the entries of
/// `add_support_relationships` (the correct s indices of `calculate_s_index`).
fn point_index(a1: &BondData, a2: &BondData) -> SIndex {
    let (alias_1, alias_2) = (a1.gm_alias_f().0, a2.gm_alias_f().0);
    let (circle_1, circle_2) = (a1.f_a_circle(), a2.f_a_circle());
    let (line_1, line_2) = (alias_1 == 1, alias_2 == 1);
    let s1 = singular_vector(a1);
    let s2 = singular_vector(a2);
    let v = s1.cross(s2).abs();
    let (k1, k2) = (a1.kind.0, a2.kind.0);
    let points = a1.moving_kind.0 == 0 && a2.moving_kind.0 == 0;
    let related = if points && k1 == COINCIDENT && k2 == COINCIDENT {
        ((circle_2 && line_1) || ((circle_2 || line_2) && circle_1))
            && a1.support_relationship(a2, ConstraintKind(TANGENT))
    } else if !a1.moving_has_radius() || !a2.moving_has_radius() {
        false
    } else if k1 == TANGENT {
        k2 == COINCIDENT
            && (circle_1 || line_1)
            && a2.gm_type_f() == GeometryKind::POINT
            && a1.support_relationship(a2, ConstraintKind(COINCIDENT))
    } else {
        k2 == TANGENT
            && k1 == COINCIDENT
            && (circle_2 || line_2)
            && a1.gm_type_f() == GeometryKind::POINT
            && a1.support_relationship(a2, ConstraintKind(COINCIDENT))
    };
    if related { LARGE } else { value_case(v) }
}

/// The path of a line in `DCM2_singular_index` (0x96d670 thru 0x96d6f9, and the labels that follow).
///
/// With p1 and p2 the aliases of the two partners:
///
/// 1. Two point partners (p1 = p2 = 0), or a parametric partner (the alias 3) of a DISTANCE or a TANGENT bond in
///    the place of a point partner: [`line_to_two_points`].
/// 2. p1 = 1 (a line partner): the case 0 with −1.0 if `a1` has the effective type 0 and `a2` is not an angle.
/// 3. p2 = 1, and p1 = 1 or a point partner of `a1` that is not the only point partner: the case 0 with −1.0 if
///    `a2` has the effective type 0 and `a1` is not an angle. Else the case 4 with 2.0 for p1 = 1.
/// 4. `LABEL_10`: the case 3 with 0.0 if a bond with the effective type 0 has a singular vector shorter than L, or if
///    a partner has the alias 10. Else the case 4 with 2.0.
///
/// # Panics
///
/// For the panics of [`partner_point`].
fn line_index(a1: &BondData, a2: &BondData) -> SIndex {
    let (p1, p2) = (a1.gm_alias_f().0, a2.gm_alias_f().0);
    // The byte v10 of the original: a point partner, or a parametric partner of a DISTANCE or a TANGENT bond (the
    // type +92 is 0 or 7). A parametric partner of `a2` with such a bond also goes to the two points.
    let distance_or_tangent = |b: &BondData| matches!(b.kind.0, 0 | TANGENT);
    let first = p1 == 0 || (p1 == 3 && distance_or_tangent(a1));
    if first && (p2 == 0 || (p2 == 3 && distance_or_tangent(a2))) {
        return line_to_two_points(a1, a2);
    }
    let distance = |b: &BondData| b.effective_type() == ConstraintKind::DISTANCE;
    // `LABEL_45` and `LABEL_7` go to `LABEL_46` for p1 = 1, to `LABEL_10` for p2 = 0, else to `LABEL_9`.
    let mut at_9 = p1 != 1 && p2 != 0;
    if p1 == 1 {
        // `LABEL_46` and `LABEL_47`.
        if distance(a1) && !a2.angle() {
            return NOT_RESOLVABLE;
        }
        at_9 = true;
    }
    if at_9 && p2 == 1 {
        // `LABEL_9`.
        if distance(a2) && !a1.angle() {
            return NOT_RESOLVABLE;
        }
        if p1 == 1 {
            return LARGE;
        }
    }
    // `LABEL_10`: `comisd L, len` with `ja`.
    let linear = a1.globals.linear;
    if distance(a1) && linear > singular_vector(a1).length() {
        return ZERO_VALUE;
    }
    if distance(a2) && linear > singular_vector(a2).length() {
        return ZERO_VALUE;
    }
    if p1 == 10 || p2 == 10 { ZERO_VALUE } else { LARGE }
}

/// The point of the partner of the bond `b` in the line path of `DCM2_singular_index` (0x96d5d0, `LABEL_71`,
/// `LABEL_83`, and `LABEL_72`): `gm_value_f` of a point partner. A parametric partner (the alias 3) gives its point
/// at t (slot 61 with `true` and the side 2), with t of `DCM2_dim_end::dm_get_parameter(&t, partner, line, null)`
/// (0x392ea0) on the end of the partner (`other_dim_end` of +24). O(k) in the iterations of the relax.
///
/// # Panics
///
/// For a parametric partner of a bond with no dimension data (a null dimension end), and for the panics of
/// `dm_get_parameter` and of the evaluator.
fn partner_point(b: &BondData) -> Vec2 {
    if b.gm_alias_f().0 != 3 {
        return b.gm_value_f();
    }
    let data = b
        .dimension
        .expect("DCM2_singular_index (0x96d5d0) of a parametric partner with no dimension data reads a null end");
    let globals = b.globals;
    let (_, t) = dm_get_parameter(&data, !b.order, b.fixed(), b.moving(), &globals);
    super::spline_root::parametric_point(b.fixed(), &globals.view, t, PN_DEFAULT).0
}

/// A line with two point or parametric partners in `DCM2_singular_index` (`LABEL_83` and `LABEL_72`, 0x96dcc8 and
/// 0x96dbd8). The points of the partners come from [`partner_point`].
///
/// With d the direction of the line and w the vector from the partner of `a2` to the partner of `a1`:
///
/// 1. If L > |w| (`comisd L, |w|` with `jbe`, thus a NaN continues): the case 5 with 0.0 for two COINCIDENT bonds of
///    one geometry, else the case 2 with 0.0. The original compares the pointers at +0. This port compares the
///    values.
/// 2. w becomes w / |w|. For two point partners (the type 0), a DISTANCE bond and a COINCIDENT bond give the case 3
///    with 0.0 when the value of the DISTANCE bond is more than |w| − L (`comisd` with `ja`).
/// 3. A TANGENT bond and a COINCIDENT bond to a point give the case 4 with 2.0 only with a support relationship. In
///    the slice the relationship does not exist.
/// 4. Else the result is the case of `|w · d|`.
fn line_to_two_points(a1: &BondData, a2: &BondData) -> SIndex {
    let linear = a1.globals.linear;
    // The original reads `gm_value(a1)` first and does not use it. A part child with no cache sends the read of the
    // base point (measured with `gdb` in `cad_11625_30`: `DCM2_bond_data::gm_value`, then `gm_direction`).
    let _ = a1.gm_value();
    let d = a1.gm_direction();
    let w = partner_point(a1) - partner_point(a2);
    let length = w.length();
    let (k1, k2) = (a1.kind.0, a2.kind.0);
    if !branch::jbe(linear, length) {
        let same = k1 == COINCIDENT && k2 == COINCIDENT && a1.moving == a2.moving;
        return index(0.0, if same { 5 } else { 2 });
    }
    let w = Vec2::new(w.x / length, w.y / length);
    let circle_2 = a2.f_a_circle();
    let point = GeometryKind::POINT;
    // The labels of the original after the division (0x96d9e0).
    #[derive(Clone, Copy)]
    enum Label {
        L51,
        L52,
        L53,
        L112,
    }
    let mut label = if a1.gm_type_f() != point || a2.gm_type_f() != point {
        Label::L51
    } else if k1 == 0 {
        if k2 != COINCIDENT {
            Label::L52
        } else if a1.value > length - linear {
            return ZERO_VALUE;
        } else {
            Label::L53
        }
    } else if k1 == COINCIDENT && k2 == 0 {
        if a2.value > length - linear {
            return ZERO_VALUE;
        }
        Label::L53
    } else {
        Label::L51
    };
    loop {
        label = match label {
            Label::L51 if k1 == TANGENT => {
                if k2 != COINCIDENT || !a1.f_a_circle() {
                    Label::L53
                } else if a2.gm_type_f() == point {
                    Label::L112
                } else {
                    Label::L52
                }
            }
            Label::L51 => Label::L52,
            Label::L52 => {
                if k2 == TANGENT && k1 == COINCIDENT && circle_2 && a1.gm_type_f() == point {
                    Label::L112
                } else {
                    Label::L53
                }
            }
            Label::L112 => {
                if a1.support_relationship(a2, ConstraintKind(COINCIDENT)) {
                    return LARGE;
                }
                Label::L53
            }
            Label::L53 => return value_case(w.dot(d).abs()),
        };
    }
}

/// The distance test of `s_index_from_two` (0x58b650, decompiled lines 276 thru 308) for two COINCIDENT bonds of a
/// point: the start value (the case 2 with 0.0) if a circle partner and a line partner do not touch, else `None`
/// (`LABEL_63`). O(1).
///
/// C is the partner (+8) of the bond with a circle partner (`f_a_circle`), and L the partner of the other bond, if that
/// partner is a line (`gm_type_f` 1). b0 is tested first. With such a pair: the centre c of C (slot 53,
/// `circle_centre(true)`), the distance `DCM2_gm_distance_to_point(c, L)` (0x5c2ec0, [`gm_distance_to_point`]), and
/// the radius r of C (slot 54). The result is the start value if the distance is more than `r + L` (`>`, thus a NaN
/// gives `None`), with L the linear resolution of the g2 globals of C (+16, its +88).
///
/// # Panics
///
/// For a bond with no partner, and for the panics of the geometry reads.
fn circle_away_from_line(b0: &BondData, b1: &BondData) -> Option<SIndex> {
    let line = GeometryKind::LINE;
    let (circle, other) = if b0.f_a_circle() && b1.gm_type_f() == line {
        (b0, b1)
    } else if b1.f_a_circle() && b0.gm_type_f() == line {
        (b1, b0)
    } else {
        return None;
    };
    fn partner<'b, 'a>(b: &'b BondData<'a>) -> &'b BondGeometry<'a> {
        b.fixed
            .as_ref()
            .unwrap_or_else(|| panic!("s_index_from_two (0x58bd5c) reads a bond data with no partner"))
    }
    let (c, l) = (partner(circle), partner(other));
    let view = circle.globals.view;
    let centre = c.value(&view);
    let distance = gm_distance_to_point(centre, l, &view);
    let radius = c.radius(&view);
    (distance > radius + circle.globals.linear).then(|| index(0.0, 2))
}

impl<'a> GeometrySolver<'a> {
    /// Give the solver a geometry: `DCM2_geometry_solver::set_geometry(DCM2_geometry *g)` (0x58aa70). O(1).
    ///
    /// The geometry goes to +1672, the internal freedoms (+1660) become 3, and the byte +1656 becomes 0. Thus the
    /// solver does not apply a transform, and `s_index_from_two` and `root()` select the paths of the geometry.
    pub fn set_geometry(&mut self, geometry: SolverGeometry<'a>) {
        self.geometry = geometry;
        self.internal_freedoms = 3;
        self.apply = false;
    }

    /// The s index of the solver: `DCM2_geometry_solver::s_index(bool view)` (0x58ddb0).
    ///
    /// A solver with no bond gives `define_from_single_double(2.0)`: the case 4 with 2.0. Else the code makes a
    /// `DCM2_temp_view_model_mode` with the mode 6. It changes the state only if `view` and the manager globals
    /// byte +27 are set. `jiggle_dragged_geometries` (0x436eb0) writes 1 to that byte, and `initialise_nodes`
    /// (0x640540) and `reset_for_compute` (0x638420) write 0. The slice has no drag, thus the byte is 0, and the
    /// bonds keep the state of their load.
    ///
    /// | Count | Result |
    /// |---|---|
    /// | 1 | [`Self::s_index_from_one`] with the bond 0 |
    /// | 2 | [`Self::s_index_from_two`] |
    /// | 3 | [`Self::s_index_from_three`] |
    /// | other | the case 2 with 0.0 |
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::s_index_from_one`], [`Self::s_index_from_two`], and [`Self::s_index_from_three`].
    pub fn s_index(&mut self, view: bool) -> SIndex {
        let _ = view;
        if self.bonds.is_empty() {
            let mut s = SIndex::new(SIndexCase::LARGE);
            s.define_from_single_double(2.0);
            return s;
        }
        match self.bonds.len() {
            1 => self.s_index_from_one(0),
            2 => self.s_index_from_two(),
            3 => self.s_index_from_three(),
            _ => index(0.0, 2),
        }
    }

    /// The s index of three bonds: `DCM2_geometry_solver::s_index_from_three()` (0x58dcd0). O(1).
    ///
    /// The result starts as the case 1 (−1.0). A null geometry (+1672) gives that result. A circle (the type 2) gives
    /// [`Self::circle_s_index_from_three`]. Each other type, also the fixed-radius circle (12), gives the case 1.
    ///
    /// # Panics
    ///
    /// For an ellipse (the type 3, `ellipse_root_from_three`, task B.3), and as
    /// [`Self::circle_s_index_from_three`].
    pub fn s_index_from_three(&mut self) -> SIndex {
        match self.geometry_kind() {
            Some(GeometryKind::CIRCLE) => self.circle_s_index_from_three(),
            Some(GeometryKind::ELLIPSE) => not_ported(
                "ellipse_root_from_three of DCM2_geometry_solver::s_index_from_three",
                0x58_dcd0,
                "B.3",
            ),
            _ => SIndex::new(SIndexCase::NO_VALUE),
        }
    }

    /// The s index of one bond: `DCM2_geometry_solver::s_index_from_one(i)` (0x58aab0, task B.4, part x). O(1).
    ///
    /// The result starts as the constructor value of the case 4 (2.0). Then `convert_from_midpoint` changes the bond
    /// `i`. The types 0, 6, 7, 41, and 42 (+92) have their own paths: the singular vector, the offsets, the help
    /// points, and the pattern stars. Each other type, for example a star d node of an equal relative transform (64
    /// and 65), gives the start value.
    ///
    /// The type 42 (a star d node of a pattern star, decompiled lines 35 thru 70) selects by the type of the geometry
    /// that moves (+140): 16 gives `DCM2_s_t` and 17 gives `DCM2_s_o`. The types 0, 2, and 3 with a circular pattern
    /// as the third end (+48) need the g2 globals byte +104, which the port keeps as 0 (refer to
    /// `DerivativeContext::g2_byte_104`), thus they give the start value as each other type.
    ///
    /// The type 41 (the axis of a symmetry star) goes to `axis_symmetry_s_index`: the s index of the axis from its
    /// two ends.
    ///
    /// # Panics
    ///
    /// For an offset geometry of the types 0, 6, and 7 (task B.3), for the type 42 with a pattern node that moves
    /// (`DCM2_s_t` and `DCM2_s_o`, task B.4), and if `i` is not a bond of the solver. The types 0 and 6 use
    /// `distance_s_index_from_one`, and the type 7 uses `tangent_s_index_from_one`.
    pub fn s_index_from_one(&mut self, i: usize) -> SIndex {
        let result = SIndex::new(SIndexCase::LARGE);
        let b = &mut self.bonds[i];
        b.convert_from_midpoint();
        if b.kind.0 == 42 {
            if matches!(b.moving_kind.0, 16 | 17) {
                not_ported(
                    &format!(
                        "DCM2_s_t and DCM2_s_o of s_index_from_one of the type 42 with the moving type {}",
                        b.moving_kind.0
                    ),
                    0x58_aab0,
                    "B.4",
                );
            }
            return result;
        }
        if b.kind.0 == 41 {
            return axis_symmetry_s_index(b, result);
        }
        match b.kind.0 {
            7 => tangent_s_index_from_one(b, result),
            0 | 6 => distance_s_index_from_one(b, result),
            _ => result,
        }
    }

    /// The s index of two bonds: `DCM2_geometry_solver::s_index_from_two()` (0x58b650).
    ///
    /// The steps of the original, with b0 and b1 the two bonds:
    ///
    /// 1. An ellipse that moves (+140 = 3): the case 2 with 0.0 if the two bonds agree in the angle test and in the
    ///    test "to the centre or CONCENTRIC" (+129 or the type 2). Else the case 4.
    /// 2. A minimum bond (+128): the case 4.
    /// 3. +1656 clear and a circle geometry (+1672, the type 2): [`Self::s_index_from_two_non_rigid`].
    /// 4. `convert_from_midpoint` on the two bonds, then the classes. The class 13 gives the case 0. The class 12
    ///    gives `s_index_from_one`.
    /// 5. A bond with a third end (+48) uses the star functions. Option 17501 only selects between them.
    /// 6. The start value v is the case 2 with 0.0. If +1688 is set, b0 is a point, and the two bonds are
    ///    COINCIDENT, a circle partner and a line partner go to the distance test (`DCM2_gm_distance_to_point` of the
    ///    centre and the line, more than the radius plus L): a line that does not touch the circle gives the row of
    ///    `LABEL_15` with v.
    /// 7. Two line partners of a point with an ANGLE support relationship give the case 2 when the angle is near 0.
    ///    Else v becomes [`singular_index`] (`LABEL_64`).
    /// 8. `LABEL_15`: the row `13·class(b0) + class(b1)` gives the result. The rows 0 and 4 give the case 0 for a
    ///    line with a line partner. The row 0 gives the case 3 with 1.0 for a singular v of a line, if the two
    ///    directions are not parallel. The other rows of the slice give v.
    ///
    /// # Panics
    ///
    /// For the paths of other tasks: the class 12 (L.6), the third ends (B.4), and the rows of the stars (B.4). As
    /// [`Self::s_index_from_two_non_rigid`] for a variable circle, and for a bond of the distance test with no partner.
    pub fn s_index_from_two(&mut self) -> SIndex {
        let (b0, b1) = (&self.bonds[0], &self.bonds[1]);
        if b0.moving_kind == GeometryKind::ELLIPSE {
            let concentric = ConstraintKind::CONCENTRIC;
            let c0 = b0.to_centre || b0.kind == concentric;
            let c1 = b1.to_centre || b1.kind == concentric;
            return if b0.angle() == b1.angle() && c0 == c1 {
                index(0.0, 2)
            } else {
                SIndex::new(SIndexCase::LARGE)
            };
        }
        if b0.minimum || b1.minimum {
            return SIndex::new(SIndexCase::LARGE);
        }
        if !self.apply {
            match self.geometry_kind() {
                None => panic!("s_index_from_two with +1656 clear reads the type of a null geometry"),
                Some(GeometryKind::CIRCLE) => return self.s_index_from_two_non_rigid(),
                Some(_) => {}
            }
        }
        self.bonds[0].convert_from_midpoint();
        self.bonds[1].convert_from_midpoint();
        let (b0, b1) = (&self.bonds[0], &self.bonds[1]);
        let (c0, c1) = (b0.classify_type(), b1.classify_type());
        if c0 == 13 || c1 == 13 {
            return SIndex::new(SIndexCase::NOT_RESOLVABLE);
        }
        if c0 == 12 || c1 == 12 {
            not_ported("DCM2_geometry_solver::s_index_from_one", 0x58_aab0, "L.6");
        }
        // Option 17501 (`FV75_SYMMETRY_DISTANCE_SOLVING`, 1 by default) selects `s_index_from_one_star_bond_plus_one`
        // for one star bond. The caller stops for the option 0 (`one_star_bond_plus_s_index`, 0x58b1e0). Two star
        // bonds keep the start value, the case 2 with 0.0.
        match (b0.third.is_some(), b1.third.is_some()) {
            (true, true) => return self.s_index_row(c0, c1, index(0.0, 2)),
            (false, false) => {}
            _ => {
                let v = s_index_from_one_star_bond_plus_one(b0, b1);
                return self.s_index_row(c0, c1, v);
            }
        }
        let point = b0.moving_kind == GeometryKind::POINT;
        if self.same_identity_class
            && point
            && b0.kind.0 == COINCIDENT
            && b1.kind.0 == COINCIDENT
            && let Some(far) = circle_away_from_line(b0, b1)
        {
            return self.s_index_row(c0, c1, far);
        }
        // `LABEL_70` (0x58bb84 thru 0x58bc22): an ANGLE support relationship of two line partners of a point. Its value
        // goes into [−π/2, π/2) (`DCM2_map_into_range`, the constants 0xb879b8 and 0xb879b0), and A > |that value|
        // (`comisd` with `jbe`, thus a NaN does not) gives the case 2 with 0.0 to the row of `LABEL_15`. Else the code
        // goes to `LABEL_64`.
        if point
            && b0.gm_type_f() == GeometryKind::LINE
            && b1.gm_type_f() == GeometryKind::LINE
            && let Some(value) = b0.support_relationship_value(b1, ConstraintKind::ANGLE)
        {
            let half_pi = std::f64::consts::FRAC_PI_2;
            let mapped = crate::system::patterns::circular::map_into_range(value, -half_pi, half_pi);
            if !branch::jbe(b0.globals.angular, mapped.abs()) {
                return self.s_index_row(c0, c1, index(0.0, 2));
            }
        }
        let v = singular_index(b0, b1);
        self.s_index_row(c0, c1, v)
    }

    /// `LABEL_15` of `s_index_from_two` (0x58b792): the row `13·c0 + c1` of the two classes. v is the value of
    /// [`singular_index`].
    ///
    /// | Row | (c0, c1) | Result |
    /// |---|---|---|
    /// | 0 | (0, 0) | the case 0 if a bond moves a line with a line partner. Else, if v is singular (A > v) and the geometry is a line, the case 3 with 1.0 for two directions that are not parallel. Else v |
    /// | 4 | (0, 4) | the case 0 if b0 moves a line with a line partner. Else v |
    /// | 19, 79 | (1, 6), (6, 1) | the case 0 with the value of v if the angle bond is an angle. Else `DCM2_s_1np_1a` |
    /// | 58, 70, 82, 84, 112 | the stars and the patterns | `DCM2_s_1np_1c`, `DCM2_gm_rigid_body_freedoms`, `DCM2_s_t_2np`, `DCM2_s_o_2np`, `DCM2_s_rt_2ert` |
    /// | other | | v |
    ///
    /// The test of a point in the row 0 is true only with a COINCIDENT support relationship
    /// ([`BondData::support_relationship`]).
    ///
    /// # Panics
    ///
    /// For the rows of the stars and the patterns (task B.4).
    fn s_index_row(&self, c0: i32, c1: i32, v: SIndex) -> SIndex {
        let (b0, b1) = (&self.bonds[0], &self.bonds[1]);
        let line = GeometryKind::LINE;
        let line_line = |b: &BondData| b.moving_kind == line && b.gm_type_f() == line;
        let (linear, angular) = (b0.globals.linear, b0.globals.angular);
        // `lea` at 0x58b792: 13·c0 + c1, then signed compares with 84 and 57.
        match c1.wrapping_add(c0.wrapping_mul(13)) {
            0 => {
                if line_line(b0) || line_line(b1) {
                    return SIndex::new(SIndexCase::NOT_RESOLVABLE);
                }
                let singular = v.singular(angular, false);
                // `comisd |w|, L` with `jbe` at 0x58bd13: |w| > L continues, a NaN does not.
                let point = singular
                    && b0.moving_kind == GeometryKind::POINT
                    && (b0.gm_value() - b1.gm_value()).length() > linear
                    && b0.gm_type_f() == b1.gm_type_f()
                    && b0.support_relationship(b1, ConstraintKind::COINCIDENT);
                let lines =
                    singular && b0.moving_kind == line && !parallel(b0.gm_direction(), angular, b1.gm_direction());
                if point || lines {
                    let mut s = SIndex::new(SIndexCase::NOT_RESOLVABLE);
                    s.define_from_single_double(1.0);
                    return s;
                }
                v
            }
            4 => {
                if line_line(b0) {
                    SIndex::new(SIndexCase::NOT_RESOLVABLE)
                } else {
                    v
                }
            }
            19 if b1.angle() => index(v.value, 0),
            79 if b0.angle() => index(v.value, 0),
            19 | 79 => not_ported("DCM2_s_1np_1a", 0x7b_78c0, "B.4"),
            58 | 82 => not_ported("DCM2_s_1np_1c", 0x7b_7700, "B.4"),
            70 => not_ported("DCM2_gm_rigid_body_freedoms in s_index_from_two", 0x5b_f2d0, "B.4"),
            84 => not_ported("DCM2_s_t_2np and DCM2_s_o_2np", 0x7b_6220, "B.4"),
            112 => not_ported("DCM2_s_rt_2ert", 0x94_9480, "B.4"),
            _ => v,
        }
    }
}

/// The star part of one bond for `s_index_from_one_star_bond_plus_one` (0x58aea0, decompiled lines 37 thru 80 for
/// b0, and 86 thru 143 for b1): (v5, v6, v7, v8) of b0. `None` is the case 4 (`LABEL_3`). O(1).
fn star_bond_parts(b: &BondData) -> Option<(i32, i32, bool, i32)> {
    if b.angle() && b.moving_alias.0 != 0 {
        return Some((1, 0, true, 0));
    }
    let constraints = b.n_constraints;
    if b.third.is_none() {
        return Some((1, 0, false, constraints));
    }
    // The alias (+144) is compared as an unsigned value.
    match u32::try_from(b.moving_alias.0) {
        Ok(16) if b.distance_part => Some((2, 1, false, 0)),
        Ok(1 | 17) => Some((1, 0, b.angle_part, i32::from(b.distance_part))),
        Ok(0) => Some((1, 0, false, constraints)),
        _ => None,
    }
}

/// The path of the type 41 in `DCM2_geometry_solver::s_index_from_one` (0x58aab0): the bond of the axis of a symmetry
/// star. The axis moves, the partner (+8) is one end, and the third end (+48) is the other end. `start` is the start
/// value (the case 4 with 2.0). L is the linear resolution (manager globals +88). O(1).
///
/// - A partner that is not a point (`gm_alias_f` is not 0): for a line partner (`gm_type_f` is 1) with the distance
///   part (+121), the value is `|d_f * d_t|`, with d_f the direction of the partner and d_t slot 172 of the third
///   end (`direction(true, true)`). Each other partner gives `start`.
/// - A point partner: w = p_f − p_t, with p_t slot 169 of the third end (`value(true)`, read first) and p_f the
///   position of the partner. With the distance part, the result is `start` if L ≤ |w|, else the value 0.0. Without
///   the distance part, the value is `|normalise(w) * d|` if |w| > L, with d the direction of the axis, else 0.0.
///
/// `define_from_single_double` makes the result from the value. Each compare is `comisd`: a NaN length gives the value
/// 0.0. Here `*` is the cross product.
///
/// # Panics
///
/// If the bond has no third end.
fn axis_symmetry_s_index(b: &BondData, start: SIndex) -> SIndex {
    let view = b.view();
    let third = b
        .third
        .as_ref()
        .expect("the s index of the type 41 (0x58aab0) reads the third end (+48)");
    let linear = b.globals.linear;
    let value = if b.gm_alias_f().0 != 0 {
        if !(b.gm_type_f() == GeometryKind::LINE && b.distance_part) {
            return start;
        }
        let d = third.direction(view);
        b.gm_direction_f().cross(d).abs()
    } else {
        let t = third.value(view);
        let w = b.gm_value_f() - t;
        if b.distance_part {
            if linear <= w.length() {
                return start;
            }
            0.0
        } else if w.length() > linear {
            let d = b.gm_direction();
            w.normalised().cross(d).abs()
        } else {
            0.0
        }
    };
    let mut s = start;
    s.define_from_single_double(value);
    s
}

/// `DCM2_geometry_solver::s_index_from_one_star_bond_plus_one()` (0x58aea0) of the bonds b0 and b1, one of them
/// with a third end (+48). O(1).
///
/// The type bits of the offset geometries that `base_from_offset` (0x2be7a0) and `offset_from_common_base`
/// (0x2be730) test (+28 of the geometry).
const OFFSET_TYPE_BITS: u32 = 0xF_0000;

/// `DCM2_bond_data::base_from_offset()` (0x2be7a0) and `offset_from_common_base()` (0x2be730) of `b` for a bond with
/// no offset geometry: the two give `false` unless the geometry that moves or the partner has a type bit of
/// [`OFFSET_TYPE_BITS`]. O(1).
///
/// # Panics
///
/// For an offset geometry (the base nodes of slots 114, 115, and 177): task B.3.
fn assert_no_offset_bond(b: &BondData) {
    let offset = |g: Option<&BondGeometry>| g.is_some_and(|g| g.type_bit() & OFFSET_TYPE_BITS != 0);
    if offset(b.moving.as_ref()) || offset(b.fixed.as_ref()) {
        not_ported(
            "base_from_offset and offset_from_common_base of an offset geometry in s_index_from_one",
            0x58_aab0,
            "B.3",
        );
    }
}

/// The case 0 (`DISTANCE`) and 6 (`COINCIDENT`) of `DCM2_geometry_solver::s_index_from_one` (0x58aab0) for the bond
/// `b`, with the start value `result` (the case 4). L is the linear resolution (the manager globals +88). O(1).
///
/// 1. A COINCIDENT whose partner has the type of the geometry that moves (+140), or whose geometry that moves has
///    a radius (the type bits 0x404) with a circle partner (`f_a_circle`), gives `result`.
/// 2. A point that moves (+140 is 0) with a singular vector shorter than L gives the value 0.0
///    (`define_from_single_double`).
/// 3. With no offset geometry, a singular vector of the length L or more gives `result`, and a shorter one gives
///    the value 0.0.
///
/// # Panics
///
/// For an offset geometry ([`assert_no_offset_bond`]) and for the panics of [`singular_vector`].
fn distance_s_index_from_one(b: &BondData, result: SIndex) -> SIndex {
    if b.kind == ConstraintKind::COINCIDENT
        && (b.gm_type_f() == b.moving_kind || (b.moving().type_bit() & 0x404 != 0 && b.f_a_circle()))
    {
        return result;
    }
    let l = b.globals.linear;
    let zero = || {
        let mut s = SIndex::new(SIndexCase::LARGE);
        s.define_from_single_double(0.0);
        s
    };
    // `comisd L, |v|` with `ja` (0x58abc6) and with `jbe` (0x58ac2f): only L > |v| gives 0.0, a NaN length does not.
    if b.moving_kind.0 == 0 && l > singular_vector(b).length() {
        return zero();
    }
    assert_no_offset_bond(b);
    if l > singular_vector(b).length() {
        zero()
    } else {
        result
    }
}

/// The case 7 (`TANGENT`) of `DCM2_geometry_solver::s_index_from_one` (0x58aab0) for the bond `b`, with the start
/// value `result` (the case 4). O(1).
///
/// With no offset geometry, the correct s indices (the g2 globals byte +8, [`super::bond::BondGlobals`]) give the
/// test of the singular vector: the length L or more gives `result`, and a shorter vector gives the value 0.0.
/// Without the byte, the result is `result`.
///
/// # Panics
///
/// For an offset geometry ([`assert_no_offset_bond`]) and for the panics of [`singular_vector`].
fn tangent_s_index_from_one(b: &BondData, result: SIndex) -> SIndex {
    assert_no_offset_bond(b);
    // `comisd L, |v|` with `jbe` (0x58ace7): only L > |v| gives 0.0, a NaN length does not.
    if !b.globals.correct_s_indices || branch::jbe(b.globals.linear, singular_vector(b).length()) {
        return result;
    }
    let mut s = SIndex::new(SIndexCase::LARGE);
    s.define_from_single_double(0.0);
    s
}

/// The types 15 and 46 give the case 4. For each bond with a third end, its alias (+144) gives its parts: 0 or no
/// third end gives the count of constraints (+124), 1 and 17 give the distance part (+121) and the angle part
/// (+122), and 16 needs the distance part. An angle bond with an alias that is not 0 counts as an angle. Then the
/// sum of the distance counts must be 2: the result is `|u * w|` (the cross product, 0xb5f1a0) of the directions u
/// and w of the two bonds (`define_from_single_double`). The direction of a star bond is [`direction_of_star_bond`],
/// and of a plain bond [`singular_vector`]. Each other combination gives the case 0 (`LABEL_51`), the value 2.0
/// (`LABEL_46`), or the case 4.
///
/// # Panics
///
/// As [`direction_of_star_bond`] and [`singular_vector`].
#[must_use]
pub fn s_index_from_one_star_bond_plus_one(b0: &BondData, b1: &BondData) -> SIndex {
    let excluded = |b: &BondData| matches!(b.kind.0, 15 | 46);
    if excluded(b0) {
        return LARGE;
    }
    let Some((v5, mut v6, v7, v8)) = star_bond_parts(b0) else {
        return LARGE;
    };
    if excluded(b1) {
        return LARGE;
    }
    let v11;
    if b1.angle() && b1.moving_alias.0 != 0 {
        if v8 == 1 {
            return LARGE;
        }
        // `LABEL_14` with v10 = 1 and v11 = 0.
        if v5 != 2 {
            return if v7 {
                NOT_RESOLVABLE
            } else {
                star_cross_index(b0, b1, v8)
            };
        }
        return two_point_zero();
    }
    let alias = u32::try_from(b1.moving_alias.0);
    let v10;
    if b1.third.is_none() || alias == Ok(0) {
        v11 = b1.n_constraints;
        v10 = false;
    } else if alias == Ok(16) {
        if !b1.distance_part {
            return LARGE;
        }
        if v6 == 1 {
            return NOT_RESOLVABLE;
        }
        if v7 {
            return two_point_zero();
        }
        return star_cross_index(b0, b1, v8);
    } else if matches!(alias, Ok(1 | 17)) {
        v11 = i32::from(b1.distance_part);
        if b1.angle_part {
            if v8 == 1 {
                return LARGE;
            }
            v6 = v5;
            v10 = true;
        } else {
            v10 = false;
        }
    } else {
        return LARGE;
    }
    // `LABEL_36`, then `LABEL_14`.
    if v11 == 1 && v7 {
        return LARGE;
    }
    if v6 == 2 {
        return two_point_zero();
    }
    if v7 && v10 {
        return NOT_RESOLVABLE;
    }
    star_cross_index(b0, b1, v8 + v11)
}

/// `LABEL_46` of `s_index_from_one_star_bond_plus_one` (0x58aea0): `define_from_single_double(2.0)`. O(1).
fn two_point_zero() -> SIndex {
    let mut s = SIndex::new(SIndexCase::NOT_RESOLVABLE);
    s.define_from_single_double(2.0);
    s
}

/// `LABEL_16` of `s_index_from_one_star_bond_plus_one` (0x58aea0) with the distance count `count` (v8 + v11): the
/// case 4 unless the count is 2. Then `|u * w|` of the two directions. O(1).
fn star_cross_index(b0: &BondData, b1: &BondData, count: i32) -> SIndex {
    if count != 2 {
        return LARGE;
    }
    let direction = |b: &BondData| {
        if b.third.is_none() {
            Some(singular_vector(b))
        } else {
            direction_of_star_bond(b)
        }
    };
    let (Some(u), Some(w)) = (direction(b0), direction(b1)) else {
        return LARGE;
    };
    let mut s = SIndex::new(SIndexCase::NOT_RESOLVABLE);
    s.define_from_single_double(u.cross(w).abs());
    s
}

/// `direction_of_star_bond(b, &d)` (0x58a320): the direction of a star bond, or `None` for the result `false`. O(1).
///
/// - A moving pattern (the type 17): `DCM2_pattern_constraint_bisector` (task B.4).
/// - The type 41 (AXIS_SYMMETRY): the vector (y, −x) of [`symmetry_bisecting_direction`].
/// - A moving type 16 or 26: `None`.
/// - The type 40 (SYMMETRY) with a moving point, or a moving geometry with a type bit of 0x404: the direction of
///   the third end (slot 172, `direction(true, true)`).
/// - Else `None`.
///
/// # Panics
///
/// For a moving pattern (task B.4), and as [`symmetry_bisecting_direction`].
#[must_use]
pub fn direction_of_star_bond(b: &BondData) -> Option<Vec2> {
    match b.moving_kind.0 {
        17 => not_ported(
            "DCM2_pattern_constraint_bisector of direction_of_star_bond",
            0x58_a320,
            "B.4",
        ),
        _ if b.kind == ConstraintKind::AXIS_SYMMETRY => {
            let v = symmetry_bisecting_direction(b);
            Some(Vec2::new(v.y, -v.x))
        }
        16 | 26 => None,
        kind => {
            let bits = b.moving.as_ref().map_or(0, BondGeometry::type_bit);
            if (kind == 0 || bits & 0x404 != 0) && b.kind == ConstraintKind::SYMMETRY {
                let third = b
                    .third
                    .as_ref()
                    .expect("direction_of_star_bond reads the third end of a star bond");
                Some(third.direction(b.view()))
            } else {
                None
            }
        }
    }
}

/// `DCM2_symmetry_bisecting_direction(b)` (0xada9e0): the bisecting direction of an AXIS_SYMMETRY bond. O(1).
///
/// With the partner type t (`gm_type_f`):
///
/// - t of the mask 0x7A (a line or a directed type): y = `gm_direction`, z = slot 172 of the third end. With the
///   order byte (+40) clear, the two change places. With a = atan2(y) and b = atan2(y * z, y % z) (plus 2π if it is
///   negative), the result is (cos, sin) of `b·0.5 + a` (`sincos`). The root 2 (root 1 of the dimension data, or the
///   local root) gives the vector (y, −x) of it.
/// - t of the mask 0x1005 (a point or a circle): (y, −x) of `normalised(gm_value − slot 169 of the third end)`.
/// - Else (0, 0).
#[must_use]
pub fn symmetry_bisecting_direction(b: &BondData) -> Vec2 {
    let t = u32::try_from(b.gm_type_f().0).unwrap_or(u32::MAX);
    if t > 12 {
        return Vec2::ZERO;
    }
    let bit = 1_u32 << t;
    let third = b
        .third
        .as_ref()
        .expect("DCM2_symmetry_bisecting_direction reads the third end of a star bond");
    if bit & 0x7A != 0 {
        let (mut y, mut z) = (b.gm_direction(), third.direction(b.view()));
        if !b.order {
            (y, z) = (z, y);
        }
        let a = d3u::maths::atan2(y.y, y.x);
        let mut angle = d3u::maths::atan2(y.cross(z), y.dot(z));
        if angle < 0.0 {
            angle += std::f64::consts::TAU;
        }
        let (sin, cos) = d3u::maths::sincos(angle * 0.5 + a);
        let v = Vec2::new(cos, sin);
        return if b.kept_root() == 2 { Vec2::new(v.y, -v.x) } else { v };
    }
    if bit & 0x1005 == 0 {
        return Vec2::ZERO;
    }
    let u = (b.gm_value() - third.value(b.view())).normalised();
    Vec2::new(u.y, -u.x)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::construct::bond::tests::{circle, data, globals, line, point};
    use crate::construct::geometry::BondGeometry;

    fn bond(
        moving: BondGeometry<'static>,
        fixed: BondGeometry<'static>,
        kind: ConstraintKind,
        v: f64,
    ) -> BondData<'static> {
        BondData::new(Some(moving), Some(fixed), Some(data(kind, v)), true, v, None, globals())
    }

    #[test]
    fn a_line_that_does_not_touch_the_circle_gives_the_start_value() {
        let coincident = ConstraintKind(COINCIDENT);
        let on_circle = bond(point(1.0, 0.0), circle(0.0, 0.0, 1.0), coincident, 0.0);
        let far = bond(point(1.0, 0.0), line((0.0, 3.0), (1.0, 0.0)), coincident, 0.0);
        assert_eq!(circle_away_from_line(&on_circle, &far), Some(index(0.0, 2)));
        assert_eq!(
            circle_away_from_line(&far, &on_circle),
            Some(index(0.0, 2)),
            "the circle bond is b1"
        );
        let tangent = bond(point(1.0, 0.0), line((0.0, 1.0), (1.0, 0.0)), coincident, 0.0);
        assert_eq!(
            circle_away_from_line(&on_circle, &tangent),
            None,
            "the distance 1 is not more than 1 + L"
        );
        let points = bond(point(1.0, 0.0), point(5.0, 5.0), coincident, 0.0);
        assert_eq!(circle_away_from_line(&on_circle, &points), None, "no line partner");
    }

    #[test]
    fn the_singular_vector_of_a_point_is_the_unit_direction_from_its_partner() {
        let b = bond(point(3.0, 4.0), point(0.0, 0.0), ConstraintKind::DISTANCE, 5.0);
        assert_eq!(singular_vector(&b), Vec2::new(3.0 / 5.0, 4.0 / 5.0));
        // L > the length: the zero vector, not (1, 0).
        let b = bond(point(1.0e-9, 0.0), point(0.0, 0.0), ConstraintKind::DISTANCE, 5.0);
        assert_eq!(singular_vector(&b), Vec2::ZERO);
        // A line partner: the normal of the direction of the partner.
        let b = bond(
            point(1.0, 1.0),
            line((0.0, 0.0), (0.0, 1.0)),
            ConstraintKind::DISTANCE,
            1.0,
        );
        assert_eq!(singular_vector(&b), Vec2::new(1.0, -0.0));
        // A line that moves: the normal of its own direction.
        let b = bond(
            line((0.0, 0.0), (1.0, 0.0)),
            point(0.0, 2.0),
            ConstraintKind::DISTANCE,
            1.0,
        );
        assert_eq!(singular_vector(&b), Vec2::new(0.0, -1.0));
    }

    #[test]
    fn a_point_with_two_distances_gives_the_sine_of_the_angle() {
        let p = point(1.5, 0.2);
        let a = bond(p, point(0.0, 0.0), ConstraintKind::DISTANCE, 2.0);
        let b = bond(p, point(3.2, 0.5), ConstraintKind::DISTANCE, 2.0);
        let s = singular_index(&a, &b);
        assert_eq!(s.case, SIndexCase::VALUE);
        assert!((s.value - 0.042_108_213_082_245_69).abs() < 1.0e-15);
        // The order of the two bonds does not change the bits.
        assert_eq!(singular_index(&b, &a).value.to_bits(), s.value.to_bits());
        let mut solver = GeometrySolver::from_two(a, b);
        assert!(solver.apply && solver.translate_only);
        assert_eq!(solver.s_index(true), s);
    }

    #[test]
    fn one_distance_or_tangent_bond_gives_0_only_for_a_short_singular_vector() {
        let solve = |b: BondData<'static>| GeometrySolver::new(vec![b]).s_index_from_one(0);
        let mut zero = SIndex::new(SIndexCase::LARGE);
        zero.define_from_single_double(0.0);
        // A point at the distance 5 from its partner: the singular vector has the length 1.
        let far = bond(point(3.0, 4.0), point(0.0, 0.0), ConstraintKind::DISTANCE, 5.0);
        assert_eq!(solve(far), LARGE);
        // A point on its partner: the singular vector is the zero vector.
        let on = bond(point(0.0, 0.0), point(0.0, 0.0), ConstraintKind::DISTANCE, 0.0);
        assert_eq!(solve(on), zero);
        // A COINCIDENT to a partner of the same type keeps the start value.
        let same = bond(point(0.0, 0.0), point(0.0, 0.0), ConstraintKind::COINCIDENT, 0.0);
        assert_eq!(solve(same), LARGE);
        // A TANGENT keeps the start value without the correct s indices.
        let tangent = bond(
            line((0.0, 0.0), (1.0, 0.0)),
            circle(0.0, 1.0, 1.0),
            ConstraintKind::TANGENT,
            0.0,
        );
        assert_eq!(solve(tangent), LARGE);
        let mut correct = tangent;
        correct.globals.correct_s_indices = true;
        assert_eq!(solve(correct), LARGE, "a line has a singular vector of the length 1");
    }

    #[test]
    fn a_support_relationship_needs_the_key_of_the_other_bond_and_the_type() {
        let a = bond(point(0.0, 0.0), point(1.0, 0.0), ConstraintKind::COINCIDENT, 0.0);
        let mut b1 = a;
        let mut b2 = a;
        assert!(!b1.support_relationship(&b2, ConstraintKind::COINCIDENT), "no entry");
        b1.support_key = Some(1);
        b2.support_key = Some(2);
        b1.add_support_relationship(2, ConstraintKind::COINCIDENT, 0.0);
        assert!(b1.support_relationship(&b2, ConstraintKind::COINCIDENT));
        assert!(!b1.support_relationship(&b2, ConstraintKind::TANGENT), "another type");
        assert!(
            !b2.support_relationship(&b1, ConstraintKind::COINCIDENT),
            "b2 has no entry"
        );
        let mut copy = b1;
        copy.support_key = None;
        assert!(
            !b2.support_relationship(&copy, ConstraintKind::COINCIDENT),
            "a bond with no key"
        );
    }

    #[test]
    fn a_point_on_two_parallel_lines_gives_a_singular_index() {
        let p = point(0.0, 0.0);
        let a = bond(p, line((0.0, 0.0), (1.0, 0.0)), ConstraintKind::COINCIDENT, 0.0);
        let b = bond(p, line((0.0, 1.0), (1.0, 0.0)), ConstraintKind::DISTANCE, 1.0);
        let s = GeometrySolver::from_two(a, b).s_index_from_two();
        assert_eq!(s, index(0.0, 3));
    }

    #[test]
    fn a_line_with_two_point_partners() {
        let l = line((0.0, 0.0), (1.0, 0.0));
        let a = bond(l, point(0.0, 1.0), ConstraintKind::DISTANCE, 1.0);
        let b = bond(l, point(3.0, 5.0), ConstraintKind::DISTANCE, 5.0);
        // w = (−3, −4) / 5, d = (1, 0): |w · d| = 0.6.
        assert_eq!(singular_index(&a, &b), index(0.6, 3));
        // The two partners at one position: the case 2.
        let c = bond(l, point(0.0, 1.0), ConstraintKind::DISTANCE, 1.0);
        assert_eq!(singular_index(&a, &c), index(0.0, 2));
        // A DISTANCE more than |w| − L with a COINCIDENT bond: the case 3 with 0.0.
        let d = bond(l, point(3.0, 5.0), ConstraintKind::COINCIDENT, 0.0);
        let far = bond(l, point(0.0, 1.0), ConstraintKind::DISTANCE, 6.0);
        assert_eq!(singular_index(&far, &d), ZERO_VALUE);
        // Two line partners: the solver gives the case 0 in the row 0.
        let e = bond(l, line((0.0, 1.0), (1.0, 0.0)), ConstraintKind::DISTANCE, 1.0);
        let s = GeometrySolver::from_two(a, e).s_index_from_two();
        assert_eq!(s.case, SIndexCase::NOT_RESOLVABLE);
    }

    #[test]
    fn a_line_with_an_angle_and_a_distance_gives_the_case_4() {
        let l = line((0.0, 0.0), (1.0, 0.0));
        let angle = bond(l, line((0.0, 1.0), (0.0, 1.0)), ConstraintKind::ANGLE, 0.5);
        let distance = bond(l, point(0.0, 2.0), ConstraintKind::DISTANCE, 1.0);
        assert_eq!(singular_index(&angle, &distance), LARGE);
        assert_eq!(singular_index(&distance, &angle), LARGE);
        // A distance to a line partner and no angle: the case 0.
        let parallel = bond(l, line((0.0, 1.0), (1.0, 0.0)), ConstraintKind::DISTANCE, 1.0);
        assert_eq!(singular_index(&parallel, &distance), NOT_RESOLVABLE);
    }

    #[test]
    fn a_minimum_bond_and_no_bond_give_the_case_4() {
        let p = point(0.0, 0.0);
        let mut a = bond(p, point(1.0, 0.0), ConstraintKind::DISTANCE, 1.0);
        let b = bond(p, point(0.0, 1.0), ConstraintKind::DISTANCE, 1.0);
        a.minimum = true;
        assert_eq!(GeometrySolver::from_two(a, b).s_index(true), LARGE);
        assert_eq!(GeometrySolver::new(Vec::new()).s_index(true), LARGE);
    }

    #[test]
    fn set_geometry_clears_the_apply_byte_and_writes_three_freedoms() {
        let p = point(0.0, 0.0);
        let a = bond(p, point(1.0, 0.0), ConstraintKind::DISTANCE, 1.0);
        let b = bond(p, point(0.0, 1.0), ConstraintKind::DISTANCE, 1.0);
        let mut solver = GeometrySolver::from_two(a, b);
        assert!(solver.apply);
        assert_eq!(solver.internal_freedoms, 0);
        assert_eq!(solver.geometry, SolverGeometry::None);
        solver.set_geometry(SolverGeometry::Moving);
        assert!(!solver.apply);
        assert_eq!(solver.internal_freedoms, 3);
        assert_eq!(solver.geometry, SolverGeometry::Moving);
        // The geometry that moves is a point, thus `s_index_from_two` continues with the rigid path.
        assert_eq!(solver.s_index(true).case, SIndexCase::VALUE);
    }

    #[test]
    fn two_angles_clear_the_translation_byte() {
        let l = line((0.0, 0.0), (1.0, 0.0));
        let a = bond(l, line((0.0, 1.0), (0.0, 1.0)), ConstraintKind::ANGLE, 0.5);
        let b = bond(l, line((2.0, 1.0), (1.0, 1.0)), ConstraintKind::ANGLE, 0.5);
        assert!(!GeometrySolver::from_two(a, b).translate_only);
    }
}
