//! The construction of a circle from a centre and one bond (task G.7, part d): `DCM2_t_c_cp_1d` (0x2e3de0), with
//! `DCM2_bond_data::get_help_points` (0x2be220) and `DCM2_bond_data::measures_ok` (0x2bea80).
//!
//! `DCM2_circle_centre_radius` (0x2e43d0) calls the construction for a variable circle with a CONCENTRIC bond and a
//! second bond. The centre of the CONCENTRIC partner becomes the centre of the circle. The second bond gives the
//! radius: the distance from the centre to the dimension point of the partner, through the circle root of the bond.

use dcm_types::enums::HalfSpace;

use super::bond::{BondData, BondGlobals};
use super::geometry::BondGeometry;
use crate::branch::jbe;
use crate::measure::correct_points::PointTolerances;
use crate::measure::dimension_points::{
    HelpVector, dm_circle_radius, dm_measures_ok_with_points, get_dimension_points_with_tolerances,
};
use crate::model::dimension::DimensionData;
use crate::model::kinds::GeometryKind;
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;

/// The constraint type TANGENT (7).
const TANGENT: i32 = 7;

/// Stop for a branch that no scenario reaches yet.
fn not_ported(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) comes with task {task}")
}

/// `DCM2_g_misc::valid_radius(g, r)` (0x5d5a20): `true` if the linear resolution L is not more than r. O(1).
///
/// The compare is `comisd` with `jbe` (0x5d5a29): a NaN radius is valid. A radius less than −L is not valid.
///
/// # Panics
///
/// For a radius between −L and L: geometry slot 59 (`allow_zero_radius`, 0x5b16d0) calls the frustum (task G.7).
#[must_use]
pub fn valid_radius(r: f64, linear: f64) -> bool {
    valid_radius_with(r, linear, zero_radius_stop)
}

/// [`valid_radius`] with the answer of geometry slot 59 (`allow_zero_radius`, 0x5b16d0) for a radius between −L and
/// L. The function calls `allow_zero_radius` only for such a radius, because the answer can call the frustum. O(1).
#[must_use]
pub fn valid_radius_with(r: f64, linear: f64, allow_zero_radius: impl FnOnce() -> bool) -> bool {
    if jbe(linear, r) {
        return true;
    }
    if -linear > r {
        return false;
    }
    allow_zero_radius()
}

/// The stop of a zero radius test whose caller has no frustum.
fn zero_radius_stop() -> bool {
    not_ported(
        "the zero radius test of valid_radius (allow_zero_radius)",
        0x5d_5a20,
        "G.7",
    )
}

/// Add a radius change to a transform: `DCM2_transform_2d::then_offset_1(delta, E)` (0xb18ac0). O(1).
///
/// With a scale of kind 0, offset 1 becomes `o1 + delta`. The tolerance E is read only for a scale of another kind.
///
/// # Panics
///
/// For a scale of kind 1 or 2: the division by the scale (scale slots 19, 16, and 26) comes with task B.5.
pub fn then_offset_1(t: &mut Transform2d, delta: f64) {
    if t.scale.kind() != 0 {
        not_ported("then_offset_1 of a scaled transform", 0xb1_8ac0, "B.5");
    }
    t.offset_1 += delta;
}

/// The dimension points of a bond: `DCM2_bond_data::get_help_points(h1, h2)` (0x2be220). O(1).
///
/// With the order byte (+40), `DCM2_get_dimension_points` ([`get_dimension_points_with_tolerances`]) takes the
/// geometry that moves with h1 first, and the partner with h2. Without it, the partner with h2 goes first. The root is
/// the root argument (+44). The tolerances come from the globals of the bond. The result is `true` for a result other
/// than 0.
///
/// # Panics
///
/// If the bond has no geometry that moves, no partner, or no dimension data (the original reads a null pointer), and
/// for the panics of [`get_dimension_points_with_tolerances`].
pub fn get_help_points(b: &BondData, h1: &mut HelpVector, h2: &mut HelpVector) -> bool {
    let data = b
        .dimension
        .expect("get_help_points (0x2be220) reads the dimension data of the bond (+16)");
    let (view, root, tol) = (b.view(), b.root_argument, point_tolerances(b));
    let r = if b.order {
        get_dimension_points_with_tolerances(b.moving(), b.fixed(), &data, root, h1, h2, view, tol)
    } else {
        get_dimension_points_with_tolerances(b.fixed(), b.moving(), &data, root, h2, h1, view, tol)
    };
    r != 0
}

/// Return `true` if the measure of the bond agrees with its value: `DCM2_bond_data::measures_ok(magnitude)`
/// (0x2bea80). O(1).
///
/// A bond with no geometry that moves, no partner, or no dimension data gives `true`. Else `DCM2_dm_measures_ok`
/// ([`dm_measures_ok_with_points`]) with the root argument (+44), the order byte (+40), and the tolerances of the
/// globals of the bond. Its argument `help` is `true` if a half space (+112 or +116) is specified. On the path of
/// `DCM2_correct_dimension_points` (a help point at an end, or `help`), an end with a help parameter (an ellipse or a
/// curve) takes `parameter_correct_dimension_points` of [`crate::measure::correct_points`] with the globals of the bond,
/// and the result is `true` for −1 and 1. Measured with `gdb` in the feat session of the seed 2687: `t_p_pa_minimum`
/// (0x78c7e0) of a circle and a spline calls `DCM2_dm_measures_ok`, then `DCM2_correct_dimension_points`.
///
/// # Panics
///
/// For the panics of [`dm_measures_ok_with_points`] and of the corrections.
#[must_use]
pub fn measures_ok(b: &BondData, magnitude: bool) -> bool {
    let (Some(g), Some(f), Some(data)) = (b.moving, b.fixed, b.dimension) else {
        return true;
    };
    let help = b.half_spaces != [HalfSpace::NotSpecified; 2];
    let ends = (&g, &f, &data);
    dm_measures_ok_with_globals(
        ends,
        b.root_argument,
        b.order,
        magnitude,
        help,
        &b.globals,
        point_tolerances(b),
    )
}

/// `DCM2_dm_measures_ok(g1, g2, data, root, order, magnitude, help)` (0x390710) with the globals of a bond. `ends` is
/// (g1, g2, data). O(1), plus the corrections of a curve.
///
/// On the path of `DCM2_correct_dimension_points` (`help`, or a help point at an end), an end with a help parameter
/// (an ellipse or a curve) needs the globals of the bond for the projections and the solves of the curve: the ends are
/// (g1, g2) with `order`, else (g2, g1), and `parameter_correct_dimension_points` of
/// [`crate::measure::correct_points`] gives the result `true` for −1 and 1. Each other case is
/// [`dm_measures_ok_with_points`] with the view, L, and A of the globals.
///
/// # Panics
///
/// For the panics of [`dm_measures_ok_with_points`] and of the corrections.
#[must_use]
pub fn dm_measures_ok_with_globals(
    ends: (&BondGeometry, &BondGeometry, &DimensionData),
    root: i32,
    order: bool,
    magnitude: bool,
    help: bool,
    globals: &BondGlobals,
    tol: PointTolerances,
) -> bool {
    use crate::measure::dimension_points::help_point_available;
    let (g, f, data) = ends;
    if help || help_point_available(data, g.kind) || help_point_available(data, f.kind) {
        let (a, c) = if order { (g, f) } else { (f, g) };
        if let Some(r) = crate::measure::correct_points::parameter_correct_dimension_points(
            a,
            c,
            data,
            root,
            data.value(),
            globals,
            tol,
        ) {
            return r.wrapping_add(1) & !2 == 0;
        }
    }
    let resolutions = (globals.linear, globals.angular);
    dm_measures_ok_with_points(
        g,
        f,
        data,
        root,
        order,
        magnitude,
        help,
        &globals.view,
        resolutions,
        Some(tol),
    )
}

/// The tolerances of the help points of a bond: the linear resolution, the linear accuracy, the byte +136 of the g2
/// globals, and option 17401, from the globals of the bond. O(1).
fn point_tolerances(b: &BondData) -> PointTolerances {
    PointTolerances::of(&b.globals)
}

/// Move a circle to a centre and to the radius of one bond: `DCM2_t_c_cp_1d(centre, b, T)` (0x2e3de0). The function
/// writes T and gives `FAILED` or `EXACT`. O(1).
///
/// `centre_is_partner` is the pointer compare of the centre with the partner (+8) of the bond. The steps of the path
/// of a partner that is not a circle:
///
/// 1. c is the position of the centre (slot 169).
/// 2. A copy of the bond gets a copy of the circle, concentric with the centre (`DCM2_gm_make_concentric`, 0x5c6d10:
///    the translation `c − c'`, with c' the centre of the copy). The copy keeps the transform slots of the circle.
/// 3. The copy and the partner get help vectors ([`HelpVector::new`]). [`get_help_points`] of the copy of the bond
///    writes them. A failure gives `FAILED`.
/// 4. p is the vector of the help point of the partner (`vector(true)`). A help vector is a vector (slot 9), thus the
///    parameter is 0.0, and `DCM2_dm_set_help_parameter` does not run.
/// 5. r = [`dm_circle_radius`]`(root, order, |c − p|, 0.0, v)`, with the root argument (+44), the order byte (+40),
///    and the value (+64) of the bond.
/// 6. If [`valid_radius`] accepts r: `T.then_translate(c − c0)` and [`then_offset_1`]`(T, r − r0)`, with c0 and r0 the
///    centre and the radius of the circle of the bond. The result is `EXACT`. Else `FAILED`.
///
/// A partner with a radius (0x2e3f90) replaces the steps 2 thru 4: p is the centre of the partner (`gm_value_f`), and
/// its radius goes to `dm_circle_radius` in place of 0.0.
///
/// # Panics
///
/// For the centre that is the partner and a point, for an ellipse partner of a TANGENT, and for
/// a specified alignment (task G.7, and task B.3 for the ellipse). Also for a partner with no help point, and for the
/// panics of [`get_help_points`], [`valid_radius`], and [`then_offset_1`].
pub fn t_c_cp_1d(centre: &BondGeometry, centre_is_partner: bool, b: &BondData, t: &mut Transform2d) -> TStatus {
    t_c_cp_1d_with(centre, centre_is_partner, b, t, zero_radius_stop)
}

/// [`t_c_cp_1d`] with the answer of geometry slot 59 (`allow_zero_radius`) of the circle of the bond, for the
/// zero radius test of step 6 ([`valid_radius_with`]). O(1).
///
/// # Panics
///
/// As [`t_c_cp_1d`], with no stop for a radius between −L and L.
pub fn t_c_cp_1d_with(
    centre: &BondGeometry,
    centre_is_partner: bool,
    b: &BondData,
    t: &mut Transform2d,
    allow_zero_radius: impl FnOnce() -> bool,
) -> TStatus {
    let view = *b.view();
    let c = centre.value(&view);
    if centre_is_partner && centre.kind == GeometryKind::POINT {
        not_ported("the centre that is the partner in DCM2_t_c_cp_1d", 0x2e_4200, "G.7");
    }
    let circle = b.moving();
    let (p, partner_radius) = if b.f_a_circle() {
        // 0x2e3f90: the centre of the partner (`gm_value_f`), then its radius (slot 54 of +8).
        (b.gm_value_f(), b.fixed().radius(&view))
    } else {
        if b.gm_type_f() == GeometryKind::ELLIPSE && b.kind.0 == TANGENT {
            not_ported("the ellipse partner of a tangent in DCM2_t_c_cp_1d", 0x2e_4330, "B.3");
        }
        let mut copy = BondGeometry { copy: true, ..*circle };
        let mut shift = Transform2d::IDENTITY;
        shift.then_translate(c - copy.value(&view));
        copy.apply_transform(&shift, &view);
        let mut bond = *b;
        bond.load_geom(copy, false);
        let (Some(mut on_circle), Some(mut on_partner)) =
            (HelpVector::new(copy.kind), HelpVector::new(bond.fixed().kind))
        else {
            not_ported("a partner with no help point in DCM2_t_c_cp_1d", 0x2e_3eb5, "G.7");
        };
        if !get_help_points(&bond, &mut on_circle, &mut on_partner) {
            return TStatus::Failed;
        }
        (on_partner.vector(view.state, true), 0.0)
    };
    let r = dm_circle_radius(b.root_argument, b.order, (c - p).length(), partner_radius, b.value);
    if b.alignment_specified() {
        not_ported("the alignment of DCM2_t_c_cp_1d", 0x2e_401a, "G.7");
    }
    if !valid_radius_with(r, b.globals.linear, allow_zero_radius) {
        return TStatus::Failed;
    }
    t.then_translate(c - circle.value(&view));
    then_offset_1(t, r - circle.radius(&view));
    TStatus::Exact
}

#[cfg(test)]
mod tests;
