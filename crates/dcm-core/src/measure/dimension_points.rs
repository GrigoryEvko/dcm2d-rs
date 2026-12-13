//! The dimension points of a constraint with a circle (task G.7, part d): the help vectors, the projected point and
//! the near point of a geometry, the minimum-distance root, the radius of a circle root, and the check of a measure.
//!
//! `DCM2_t_c_cp_1d` (0x2e3de0) and `DCM2_bond_data::measures_ok` (0x2bea80) use these functions for a circle with a
//! COINCIDENT bond to a point. The functions read the geometry in the present view, as the constructions do. Each
//! branch that no scenario reaches stops with the name of its original.
//!
//! The dimension data of the port keeps no side of a discontinuity, thus `DCM2_dimension_data::pn_discon_side`
//! (0x37fff0) gives 2 for each end. The help vector of each end is in `DimensionData::vectors`.
//! [`get_dimension_points_with_tolerances`] and [`dm_help_point`] read it (task K.6, part d). The older
//! [`get_dimension_points`] keeps its stop for a help point, because its callers give no Lg.

use d3u::geom::Vec2;

use crate::branch::jbe;
use crate::construct::bond::BondGlobals;
use crate::construct::ellipse::{ellipse_projected_point_of, help_point_available_at, offset_ellipse_projected_point};
use crate::construct::ellipse_near::gm_ellipse_near_point;
use crate::construct::geometry::{BondGeometry, ViewContext};
use crate::measure::correct_points::{PointTolerances, correct_dimension_points, find_help_points};
use crate::measure::geometries::gm_distance_to_point;
use crate::measure::help_root::help_turning_point;
use crate::measure::roots::CircleRoot;
use crate::model::dimension::DimensionData;
use crate::model::kinds::GeometryKind;
use crate::model::transform::Transform2d;
use crate::model::view::ApplyState;
use crate::system::compute::ln_projected_point;
use crate::system::failure::rig::geometries_concentric;

/// The types of `DCM2_new_help_point` (0x61c610) that get a help parameter: the bits of the mask 0x3C0078 (the types
/// 3 to 6 and 18 to 21).
const HELP_PARAMETER_TYPES: u64 = 0x3C_0078;

/// The types of `DCM2_new_help_point` (0x61c610) that get a help vector: the bits of the mask 0x2031007 (the point,
/// the line, the circle, the fixed-radius circle, and the types 16, 17, and 25).
const HELP_VECTOR_TYPES: u64 = 0x203_1007;

/// The types of `DCM2_dimension_data::help_point_available` (0x386220) that can have a help point: the bits of the
/// mask 0x3C107C (the types 2 to 6, 12, and 18 to 21).
const HELP_POINT_TYPES: u64 = 0x3C_107C;

/// The type bits of the geometries with a radius: the circle (2) and the fixed-radius circle (12).
const RADIUS_TYPE_BITS: u32 = 0x404;

/// The type bits of the offset curves (the types 18 to 21).
const OFFSET_TYPE_BITS: u32 = 0xF_0000;

/// The type bits that `DCM2_dm_measurable_dimension` (0x38cc20) rejects: the types 4, 5, 6, 18, 20, and 21.
const NOT_MEASURABLE_TYPE_BITS: u32 = 0xD_0070;

/// Stop for a branch that no scenario reaches yet.
fn not_ported(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) comes with task {task}")
}

/// Return `true` if the geometry has a radius: a type bit of 0x404.
fn has_radius(g: &BondGeometry) -> bool {
    g.type_bit() & RADIUS_TYPE_BITS != 0
}

/// Return `true` if the type is a bit of a type mask. A negative type or a type more than 63 gives `false`.
fn in_mask(kind: GeometryKind, mask: u64) -> bool {
    u32::try_from(kind.0).is_ok_and(|t| t < 64 && (mask >> t) & 1 != 0)
}

/// A help vector: `DCM2_help_vector` (168 bytes, the constructor 0x61c530).
///
/// The help vector keeps a base vector (+64) and one vector for each transform slot (+80 + 16·k). The constructor
/// writes (0, 0) to each vector.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct HelpVector {
    /// The base vector (+64). `new_vector` (0x619b30) writes it.
    pub base: Vec2,
    /// The vector of the transform slot k (+80 + 16·k)
    pub slots: [Vec2; 5],
}

impl HelpVector {
    /// Make the help point of a geometry: `DCM2_new_help_point(g, false)` (0x61c610). O(1).
    ///
    /// The types of the mask 0x2031007 get a help vector with zero vectors. Other types get no help point (the
    /// original gives a null pointer).
    ///
    /// # Panics
    ///
    /// For a curve type of the mask 0x3C0078, which gets a help parameter (`DCM2_help_parameter`, task B.3).
    #[must_use]
    pub fn new(kind: GeometryKind) -> Option<Self> {
        if in_mask(kind, HELP_PARAMETER_TYPES) {
            not_ported("the help parameter of DCM2_new_help_point", 0x61_c610, "B.3");
        }
        Self::new_vector_help(kind)
    }

    /// The help vector of `DCM2_new_help_point(g, false)` (0x61c610) for a type of the mask 0x2031007, else `None`:
    /// a type of the mask 0x3C0078 gets a help parameter
    /// ([`crate::model::help_parameter::HelpParameter::new`]), and the other types get no help point. O(1).
    #[must_use]
    pub fn new_vector_help(kind: GeometryKind) -> Option<Self> {
        in_mask(kind, HELP_VECTOR_TYPES).then(Self::default)
    }

    /// Set the base vector: `DCM2_help_vector::new_vector(v)` (help point slot 7, 0x619b30). O(1).
    pub fn new_vector(&mut self, v: Vec2) {
        self.base = v;
    }

    /// The vector of the help point: `DCM2_help_vector::vector(transformed)` (help point slot 3, 0x61afc0). O(1).
    ///
    /// The state 0, or `transformed` = `false`, gives the base vector. Other states give `base + slot(S)`, with S the
    /// slot of the state ([`ApplyState::slot`]). The states 4, 5, 8, and 13 then add the vector of slot 1 (+96). Thus
    /// a help vector with zero slot vectors gives `(base + 0.0) + 0.0` in the state 4: a −0.0 becomes +0.0.
    #[must_use]
    pub fn vector(&self, state: ApplyState, transformed: bool) -> Vec2 {
        if state.0 == 0 || !transformed {
            return self.base;
        }
        let v = self.base + self.slots[state.slot()];
        if state.composes_with_slot_1() {
            v + self.slots[1]
        } else {
            v
        }
    }
}

/// Return `true` if an end of the dimension data has a help point for a geometry of this type:
/// `DCM2_dimension_data::help_point_available(g)` (0x386220). O(1).
///
/// A type of the mask 0x3C107C asks `enquire_help_point(g)` (slot 16, 0x382d00), which finds the help point of the
/// end with the geometry g. The port does not keep the geometry of each end. Thus a help point at one of the two ends
/// gives `true` here.
#[must_use]
pub fn help_point_available(data: &DimensionData, kind: GeometryKind) -> bool {
    in_mask(kind, HELP_POINT_TYPES) && (data.help_points[0] || data.help_points[1])
}

/// Project a point onto a geometry: `DCM2_gm_projected_point(p, g, &failed)` (0x5c4bb0). The result is the point and
/// the flag `failed`. The view is the view of `globals`. O(1) for a point, a line, or a circle. O(k) in the iterations
/// of the projection for an ellipse or an offset ellipse.
///
/// - A point: its position (slot 169).
/// - A line: `DCM2_ln_projected_point` (0x5c2d40).
/// - A circle: `c + r·u`, with c the centre (slot 53), u = `D3U_normalise(p − c)`, and r the radius (slot 54).
/// - An ellipse: `DCM2_ellipse_projected_point` (0x445500, [`ellipse_projected_point_of`]).
/// - An offset ellipse: `DCM2_offset_ellipse_projected_point` (0x5da830, [`offset_ellipse_projected_point`]).
/// - Other types: (0, 0) and the flag `true`.
///
/// # Panics
///
/// For the type 17 (task B.4), and for the panics of the two ellipse projections.
#[must_use]
pub fn gm_projected_point(p: Vec2, g: &BondGeometry, globals: &BondGlobals) -> (Vec2, bool) {
    projected_point(p, g, &globals.view, Some(globals))
}

/// The body of [`gm_projected_point`]. `globals` is `None` for a caller with no globals of the ellipse functions,
/// and then `view` is the view. With `Some`, `view` is the view of the globals. O(1), plus the ellipse projections.
///
/// # Panics
///
/// As [`gm_projected_point`], and for an ellipse or an offset ellipse with no globals.
fn projected_point(p: Vec2, g: &BondGeometry, view: &ViewContext, globals: Option<&BondGlobals>) -> (Vec2, bool) {
    match g.kind {
        GeometryKind::POINT => (g.value(view), false),
        GeometryKind::LINE => (ln_projected_point(p, g, view), false),
        GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE => {
            let c = g.value(view);
            let u = (p - c).normalised();
            let r = g.radius(view);
            (c + u * r, false)
        }
        GeometryKind(17) => not_ported("the type 17 of DCM2_gm_projected_point", 0x5c_4bb0, "B.4"),
        GeometryKind(3 | 19) => {
            let Some(globals) = globals else {
                not_ported(
                    "the ellipses of DCM2_gm_projected_point with no globals",
                    0x5c_4bb0,
                    "B.3",
                );
            };
            if g.kind == GeometryKind::ELLIPSE {
                ellipse_projected_point_of(p, g, globals)
            } else {
                offset_ellipse_projected_point(p, g, globals)
            }
        }
        _ => (Vec2::ZERO, true),
    }
}

/// The near points of two geometries: `DCM2_gm_near_point(&q, g, other, &failed)` (0x5ccef0). The result is the near
/// point on `other`, the near point q on `g`, and the flag `failed`. `linear` is L (manager globals +88), which
/// [`circle_near_point`] reads. O(1).
///
/// - A point `other`: its position p (slot 169), and the projection of p onto `g` ([`gm_projected_point`], with no
///   flag).
/// - A line `other`: [`line_near_point`]. A circle `other`: [`circle_near_point`].
/// - A type with no near point (the types 4 to 16 and more than 21): p is (1, 0), q stays (0, 0), and the flag is
///   `true`.
///
/// This form has no globals for an ellipse. [`gm_near_point_with_globals`] has the case 3.
///
/// # Panics
///
/// For the pattern type 17 (task B.4), an ellipse or an offset ellipse (the cases 3 and 19 need the globals), and the
/// panics of [`gm_near_point_with_globals`].
#[must_use]
pub fn gm_near_point(g: &BondGeometry, other: &BondGeometry, view: &ViewContext, linear: f64) -> (Vec2, Vec2, bool) {
    near_point(g, other, view, linear, None)
}

/// [`gm_near_point`] with the globals of the ellipse functions: `DCM2_gm_near_point(&q, g, other, &failed)`
/// (0x5ccef0). The view is the view of `globals`. O(k) in the iterations of the projections or of the solve for an
/// ellipse, else O(1).
///
/// The case 3 (an ellipse `other`): `DCM2_help_point(other, false)` and `DCM2_help_point(g, false)` (0x61c740), then
/// `DCM2_ellipse_near_point(other, g, h_other, h_g, null)` (0x446980, [`gm_ellipse_near_point`]). The result 0 gives
/// the point (1, 0), q = (0, 1), and the flag `true`. Else q is `h_g.vector(true)` (slot 3, read first) and the point
/// is `h_other.vector(true)`.
///
/// The case 19 (an offset ellipse `other`) is the case 3 with the base ellipse, then the point moves by the offset
/// vector (the private function `offset_ellipse_near`). The cases 18, 20, and 21 with a `g` of another type give the
/// point (1, 0) and the flag `true`.
///
/// # Panics
///
/// For the pattern type 17 (task B.4), for the cases 18, 20, and 21 with a `g` of the same type (the original compares
/// the base curves, slot 114, task B.3), and for a failed near point of an offset ellipse. Also for the panics of
/// [`gm_projected_point`] and [`gm_ellipse_near_point`].
#[must_use]
pub fn gm_near_point_with_globals(
    g: &BondGeometry,
    other: &BondGeometry,
    linear: f64,
    globals: &BondGlobals,
) -> (Vec2, Vec2, bool) {
    near_point(g, other, &globals.view, linear, Some(globals))
}

/// The body of [`gm_near_point`] and [`gm_near_point_with_globals`]. `globals` is `None` for a caller with no globals
/// of the ellipse functions. O(1), plus [`gm_ellipse_near_point`].
///
/// # Panics
///
/// As [`gm_near_point_with_globals`], and for an ellipse with no globals.
fn near_point(
    g: &BondGeometry,
    other: &BondGeometry,
    view: &ViewContext,
    linear: f64,
    globals: Option<&BondGlobals>,
) -> (Vec2, Vec2, bool) {
    match other.kind {
        GeometryKind::POINT => {
            let p = other.value(view);
            let (q, _) = projected_point(p, g, view, globals);
            (p, q, false)
        }
        GeometryKind::LINE => line_near(g, other, view, linear, globals),
        GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE => circle_near(g, other, view, linear, globals),
        GeometryKind(17) => not_ported("the type 17 of DCM2_gm_near_point", 0x5c_cef0, "B.4"),
        GeometryKind::ELLIPSE => {
            let Some(globals) = globals else {
                not_ported("the ellipse of DCM2_gm_near_point with no globals", 0x5c_cef0, "B.3");
            };
            match gm_ellipse_near_point(g, other, globals) {
                Some((p, q)) => (p, q, false),
                None => (Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0), true),
            }
        }
        GeometryKind::OFFSET_ELLIPSE => {
            let Some(globals) = globals else {
                not_ported(
                    "the offset ellipse of DCM2_gm_near_point with no globals",
                    0x5c_cef0,
                    "B.3",
                );
            };
            offset_ellipse_near(g, other, globals)
        }
        GeometryKind(18 | 20 | 21) if other.kind == g.kind => not_ported(
            "the offset curves of DCM2_gm_near_point with the same type at the two ends",
            0x5c_cef0,
            "B.3",
        ),
        _ => (Vec2::new(1.0, 0.0), Vec2::ZERO, true),
    }
}

/// The case 19 of `DCM2_gm_near_point(&q, g, offset, &failed)` (0x5ccef0): the near points of a geometry `g` and an
/// offset ellipse. The result is the point on the offset, the point q on `g`, and the flag `failed`. O(k) in the
/// iterations of the projections or of the solve.
///
/// 1. B is the base ellipse (slot 114). `DCM2_ellipse_near_point(&q, g, B, &r, null)` (0x446e40) makes the help points
///    of B and of `g` (`DCM2_new_help_point`), and gives them to `DCM2_ellipse_near_point(B, g, hB, hg, null)`
///    (0x446980, [`gm_ellipse_near_point`]). q is `hg.vector(true)`, then s is `hB.vector(true)`.
/// 2. With r = 1: t is `DCM2_ellipse_parameter(B, s − c)` with c the centre of B (slot 55 with `true`), and the point
///    is s + `offset_vector(t, true)` (slot 130, [`BondGeometry::offset_vector`]).
///
/// # Panics
///
/// For the result 0 of the near point (q is then the vector of a help point that the port does not keep, task B.3),
/// and for the panics of [`gm_ellipse_near_point`].
fn offset_ellipse_near(g: &BondGeometry, offset: &BondGeometry, globals: &BondGlobals) -> (Vec2, Vec2, bool) {
    let ctx = &globals.view;
    let base = offset.offset_base();
    let Some((s, q)) = gm_ellipse_near_point(g, &base, globals) else {
        not_ported(
            "the failed DCM2_ellipse_near_point of an offset ellipse in DCM2_gm_near_point",
            0x5c_cef0,
            "B.3",
        );
    };
    let t = crate::construct::ellipse::ellipse_parameter(&base, s - base.ellipse_centre(ctx, true), globals);
    (s + offset.offset_vector(ctx, t, true), q, false)
}

/// The near points of a geometry `g` and a line: `line_near_point(&q, g, line, &failed)` (0x5cdba0). The result is
/// the point on the line, the point q on `g`, and the flag `failed`. O(1).
///
/// A line `g` gives q = its base point (slot 51), and a point `g` gives q = its position (slot 169). Then the point
/// on the line is `DCM2_ln_projected_point(q, line)` (0x5c2d40). Each other type asks [`gm_near_point`] with the two
/// geometries in the opposite order and with `linear`.
///
/// # Panics
///
/// For the type 17 (task B.4), and for the panics of [`gm_near_point`].
#[must_use]
pub fn line_near_point(g: &BondGeometry, line: &BondGeometry, view: &ViewContext, linear: f64) -> (Vec2, Vec2, bool) {
    line_near(g, line, view, linear, None)
}

/// The body of [`line_near_point`], with the globals of the ellipse functions for [`near_point`]. O(1).
fn line_near(
    g: &BondGeometry,
    line: &BondGeometry,
    view: &ViewContext,
    linear: f64,
    globals: Option<&BondGlobals>,
) -> (Vec2, Vec2, bool) {
    let q = match g.kind {
        GeometryKind::LINE => g.line_base_point(view),
        GeometryKind::POINT => g.value(view),
        GeometryKind(17) => not_ported("the type 17 of line_near_point", 0x5c_dba0, "B.4"),
        _ => {
            let (q, p, failed) = near_point(line, g, view, linear, globals);
            return (p, q, failed);
        }
    };
    (ln_projected_point(q, line, view), q, false)
}

/// The near points of a geometry `g` and a circle with the centre c and the radius r: `circle_near_point(&q, g,
/// circle, &failed)` (0x5cdca0). The result is the point on the circle, the point q on `g`, and the flag `false`.
/// `linear` is L of the manager globals of the circle (+88). O(1).
///
/// With `on(c, r, v)` = `c + r·D3U_normalise(v)`:
///
/// - A point `g`: q is its position, and the point on the circle is `on(c, r, q − c)`.
/// - A line `g`: q is the projection of c onto the line. If L ≤ |q − c|, the point is `on(c, r, q − c)`. Else the
///   line goes through c, and the point is `(d.y·r, −d.x·r) + c` with d the direction of the line (slot 52).
/// - A circle `g` with the centre c2 and the radius r2, and D = |c2 − c|: if L > |D − r| and L > ||c − c2| − r2|,
///   q is c and the point is c2. Else, if L ≤ |D − r| and r2 ≤ r, the point is `on(c, r, c2 − c)` and q is
///   `on(c2, r2, point − c2)`. Else q is `on(c2, r2, c − c2)` and the point is `on(c, r, q − c)`.
///
/// Each other type of `g` asks [`gm_near_point`] with the two geometries in the opposite order. Each compare with L
/// is `comisd` with `jbe`: a NaN takes the branch of `L ≤`.
///
/// # Panics
///
/// For the type 17 (task B.4), and for the panics of [`gm_near_point`].
#[must_use]
pub fn circle_near_point(
    g: &BondGeometry,
    circle: &BondGeometry,
    view: &ViewContext,
    linear: f64,
) -> (Vec2, Vec2, bool) {
    circle_near(g, circle, view, linear, None)
}

/// The body of [`circle_near_point`], with the globals of the ellipse functions for [`near_point`]. O(1).
fn circle_near(
    g: &BondGeometry,
    circle: &BondGeometry,
    view: &ViewContext,
    linear: f64,
    globals: Option<&BondGlobals>,
) -> (Vec2, Vec2, bool) {
    let on = |c: Vec2, r: f64, v: Vec2| c + v.normalised() * r;
    let c = circle.value(view);
    let r = circle.radius(view);
    match g.kind {
        GeometryKind::POINT => {
            let q = g.value(view);
            (on(c, r, q - c), q, false)
        }
        GeometryKind::LINE => {
            let q = ln_projected_point(c, g, view);
            if jbe(linear, (q - c).length()) {
                return (on(c, r, q - c), q, false);
            }
            let d = g.line_direction(view, true, true);
            (Vec2::new(d.y, -d.x) * r + c, q, false)
        }
        GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE => {
            let c2 = g.value(view);
            let r2 = g.radius(view);
            let off_first = jbe(linear, ((c2 - c).length() - r).abs());
            if !(off_first || jbe(linear, ((c - c2).length() - r2).abs())) {
                return (c2, c, false);
            }
            if off_first && r2 <= r {
                let p = on(c, r, c2 - c);
                (p, on(c2, r2, p - c2), false)
            } else {
                let q = on(c2, r2, c - c2);
                (on(c, r, q - c), q, false)
            }
        }
        GeometryKind(17) => not_ported("the type 17 of circle_near_point", 0x5c_dca0, "B.4"),
        _ => {
            let (q, p, failed) = near_point(circle, g, view, linear, globals);
            (p, q, failed)
        }
    }
}

/// The root of the minimum distance of two circles: `DCM2_dm_build_min_dist_root(p1, p2, r1, r2, L)` (0x2b6d60).
/// O(1).
///
/// With d = |p1 − p2|: 1 if d > (r1 + r2) − L, 2 if d > r1 and d > r2, and else 3 or 5 for d > |r1 − r2| − L or not,
/// plus 1 if r1 ≤ r2. Each compare is `comisd` with `ja` or `jbe`, thus a NaN gives the last root.
#[must_use]
pub fn build_min_dist_root(p1: Vec2, p2: Vec2, r1: f64, r2: f64, linear: f64) -> CircleRoot {
    let d = (p1 - p2).length();
    if !jbe(d, (r1 + r2) - linear) {
        return CircleRoot(1);
    }
    if !jbe(d, r1) && !jbe(d, r2) {
        return CircleRoot(2);
    }
    let base = if jbe(d, (r1 - r2).abs() - linear) { 5 } else { 3 };
    CircleRoot(base + i32::from(jbe(r1, r2)))
}

/// The radius of a circle from a distance and a root: `DCM2_dm_circle_radius(root, order, d, r, v)` (0x38c020). O(1).
///
/// With the signs (s1, s2, s3) of the root ([`CircleRoot::signs`]) and x = s3·d − v: `(x − s2·r)·(−s1)` with `order`,
/// and `(x + s1·r)·s2` without it.
#[must_use]
pub fn dm_circle_radius(root: i32, order: bool, d: f64, r: f64, value: f64) -> f64 {
    let [s1, s2, s3] = CircleRoot(root).signs();
    let x = (f64::from(s3) * d) - value;
    if order {
        (x - (f64::from(s2) * r)) * f64::from(s1.wrapping_neg())
    } else {
        (x + (f64::from(s1) * r)) * f64::from(s2)
    }
}

/// The dimension points of two geometries: `DCM2_get_dimension_points(g1, g2, data, root, h1, h2)` (0x38dea0). The
/// function writes the help vectors h1 and h2 and gives 0 for a failure, else 2 or 3. O(1).
///
/// The path of the port: no help point at an end, and the side 2 of each end (`pn_discon_side`). [`gm_near_point`] of
/// g2 and g1 gives p on g1 and q on g2. h1 gets p and h2 gets q (`new_vector`).
///
/// - The root 0: the result is 3, or 0 for a failure of the near points.
/// - Another root: a failure gives 0 and writes no help vector. Then the root m of [`build_min_dist_root`] and the
///   signs s of `root` decide. With c1, r1 and c2, r2 the centres and the radii of the circles:
///
/// | g1 | g2 | m | Result |
/// |---|---|---|---|
/// | no radius | no radius | `(p, q, 0, 0, L)` | 2 |
/// | no radius | circle | `(p, c2, 0, r2, L)` | 3 if s2 + m2 ≠ 0, else 2 |
/// | circle | no radius | `(c1, q, r1, 0, L)` | 3 if s1 + m1 ≠ 0, else 2 |
/// | circle | circle | `(c1, c2, r1, r2, L)` | 3 if s1 + m1 ≠ 0 or s2 + m2 ≠ 0, else 2 |
///
/// # Panics
///
/// For a help point at an end (`DCM2_dm_help_point` and `find_help_points`, task G.7). Also for the panics of
/// [`gm_near_point`].
#[allow(clippy::too_many_arguments)]
pub fn get_dimension_points(
    g1: &BondGeometry,
    g2: &BondGeometry,
    data: &DimensionData,
    root: i32,
    h1: &mut HelpVector,
    h2: &mut HelpVector,
    view: &ViewContext,
    linear: f64,
) -> i32 {
    if help_point_available(data, g1.kind) || help_point_available(data, g2.kind) {
        not_ported("the help points of DCM2_get_dimension_points", 0x38_dea0, "G.7");
    }
    plain_dimension_points(g1, g2, root, h1, h2, view, linear, None)
}

/// The path of [`get_dimension_points`] with no help point at an end and the side 2 of each end
/// (`DCM2_get_dimension_points`, 0x38dea0, the decompiled lines 287 thru 357). `globals` gives the near point of an
/// ellipse ([`gm_near_point_with_globals`]), or `None` for a caller with no ellipse end. O(1), plus the near point of
/// an ellipse.
///
/// # Panics
///
/// For the panics of [`gm_near_point_with_globals`], and for an ellipse with no `globals`.
#[allow(clippy::too_many_arguments)]
pub(crate) fn plain_dimension_points(
    g1: &BondGeometry,
    g2: &BondGeometry,
    root: i32,
    h1: &mut HelpVector,
    h2: &mut HelpVector,
    view: &ViewContext,
    linear: f64,
    globals: Option<&BondGlobals>,
) -> i32 {
    let (result, points) = plain_dimension_points_of(g1, g2, root, view, linear, globals);
    if let Some((p, q)) = points {
        h1.new_vector(p);
        h2.new_vector(q);
    }
    result
}

/// The body of [`plain_dimension_points`]: the result, and the near points p on g1 and q on g2 that go into h1 and h2
/// (`new_vector`), or `None` if the original writes no help point (a failure with a root other than 0). The two
/// points are the near points of g2 and g1, not the vectors of the help points. O(1), plus the near point of an
/// ellipse.
///
/// # Panics
///
/// As [`plain_dimension_points`].
pub(crate) fn plain_dimension_points_of(
    g1: &BondGeometry,
    g2: &BondGeometry,
    root: i32,
    view: &ViewContext,
    linear: f64,
    globals: Option<&BondGlobals>,
) -> (i32, Option<(Vec2, Vec2)>) {
    let (p, q, failed) = near_point(g2, g1, view, linear, globals);
    if root == 0 {
        return (if failed { 0 } else { 3 }, Some((p, q)));
    }
    if failed {
        return (0, None);
    }
    let [s1, s2, _] = CircleRoot(root).signs();
    let (first, second) = (has_radius(g1), has_radius(g2));
    let (a, ra) = if first {
        (g1.value(view), g1.radius(view))
    } else {
        (p, 0.0)
    };
    let (b, rb) = if second {
        (g2.value(view), g2.radius(view))
    } else {
        (q, 0.0)
    };
    let [m1, m2, _] = build_min_dist_root(a, b, ra, rb, linear).signs();
    let differ = match (first, second) {
        (false, false) => false,
        (false, true) => s2 + m2 != 0,
        (true, false) => s1 + m1 != 0,
        (true, true) => s1 + m1 != 0 || s2 + m2 != 0,
    };
    (if differ { 3 } else { 2 }, Some((p, q)))
}

/// `DCM2_get_dimension_points(g1, g2, data, root, h1, h2)` (0x38dea0) with the two tolerances, for the help point of
/// an end. g1 is the geometry of end 0 (+32) and g2 the geometry of end 1 (+40), as in the call of `DCM2_dm_distance`
/// from slot 92 of a d node. The result is 0 for a failure, else 2 or 3. O(1).
///
/// With no help point at the two ends, the result is the result of [`get_dimension_points`]. Else this is the path of
/// the label 42 of the decompiled text (measured in `x2_comsol_params`, step 129: the point 9, and the circle 12 with
/// a help vector at end 1):
///
/// 1. v1 and v2 are new help vectors of g1 and g2 (`DCM2_new_help_point`). `am_i_a_vector` (slot 9) of a help vector
///    is true, thus the data gives no help parameter. The sides of the discontinuities (slot 11 of the data) are 2.
/// 2. The path of the label 42 is for help points at the two ends, for a help point only at end 0 with g2 not a
///    circle, and for a help point only at end 1 with g1 not a circle (the type bits 0x404). [`dm_help_point`] writes
///    v1 for end 0 and v2 for end 1.
/// 3. If only v2 has a help point, v1 gets `DCM2_gm_projected_point(v2.vector(true), g1)`. If only v1 has a help point,
///    v2 gets the projection of v1 onto g2. The flag of the projection is null.
/// 4. `DCM2_gm_turning_point(g1, v1, g2, v2, h1, h2, null)` reads v1 and v2 and writes h1 and h2
///    (`help_turning_point` of `measure::help_root`). Its result is 1 for each pair that the port has.
/// 5. The result is [`find_help_points`] of h1 and h2 with the case 0.
///
/// # Panics
///
/// - For a help point at one end and a circle at the other end: the projection paths at 0x38e583 and 0x38ea88
///   (task G.7).
/// - For a geometry with no help vector (a null help point in the original, task G.7).
/// - For the panics of [`dm_help_point`], the turning point, and [`find_help_points`].
#[allow(clippy::too_many_arguments)]
pub fn get_dimension_points_with_tolerances(
    g1: &BondGeometry,
    g2: &BondGeometry,
    data: &DimensionData,
    root: i32,
    h1: &mut HelpVector,
    h2: &mut HelpVector,
    view: &ViewContext,
    tol: PointTolerances,
) -> i32 {
    let first = help_point_available_at(data, true, g1.kind);
    let second = help_point_available_at(data, false, g2.kind);
    if !(first || second) {
        return plain_dimension_points(g1, g2, root, h1, h2, view, tol.linear, None);
    }
    let (circle1, circle2) = (has_radius(g1), has_radius(g2));
    let label_42 = if first { second || !circle2 } else { !circle1 };
    if !label_42 {
        not_ported(
            "the help point at one end and a circle at the other end in DCM2_get_dimension_points",
            0x38_e583,
            "G.7",
        );
    }
    let new = |g: &BondGeometry| {
        HelpVector::new(g.kind)
            .unwrap_or_else(|| not_ported("a null help point of DCM2_get_dimension_points", 0x38_df12, "G.7"))
    };
    let (mut v1, mut v2) = (new(g1), new(g2));
    let help1 = dm_help_point_with_byte(g1, data, true, &mut v1, view, tol.accuracy, tol.prepare_undone);
    let help2 = dm_help_point_with_byte(g2, data, false, &mut v2, view, tol.accuracy, tol.prepare_undone);
    if help2 && !help1 {
        v1.new_vector(projected_point(v2.vector(view.state, true), g1, view, None).0);
    } else if help1 && !help2 {
        v2.new_vector(projected_point(v1.vector(view.state, true), g2, view, None).0);
    }
    help_turning_point(g1, &v1, g2, &v2, h1, h2, view, tol.linear, tol.circle_help_points);
    find_help_points(g1, g2, root, h1, h2, 0, view, tol)
}

/// The bit of the flag word of the dimension data (+120) with which [`dm_help_point`] mirrors the help point of a
/// circle at end 0, unless [`KEEP_END_0`] is also set.
const MIRROR_END_0: u32 = 0x2_0000;
/// The bit of the flag word (+120) that stops the mirror of [`MIRROR_END_0`].
const KEEP_END_0: u32 = 0x8_0000;
/// The bit of the flag word (+120) with which [`dm_help_point`] mirrors the help point of a circle at end 1, unless
/// [`KEEP_END_1`] is also set.
const MIRROR_END_1: u32 = 0x4_0000;
/// The bit of the flag word (+120) that stops the mirror of [`MIRROR_END_1`].
const KEEP_END_1: u32 = 0x10_0000;

/// `DCM2_dm_help_point(g, data, first, hp)` (0x38c5c0): the help point of the end `first` (end 0 at +32, else end 1
/// at +40) on the geometry `g`, into `hp`. The result is `true` if the end has a help object. `accuracy` is Lg (the
/// g2 globals +88 of `g`). O(1).
///
/// - An end with no help object (`help_point_available(first)` is `false`): `hp` gets `value(true)` (slot 169).
/// - An end with a help vector:
///   1. v is `vector(transformed)` (slot 3) of the help object, with `transformed` the g2 globals byte +105. The port
///      takes the byte as 0 (measured 0 in `x2_comsol_params`, step 129), thus v is the base vector. The manager
///      globals byte +34 is 0, thus the second read of `vector(true)` does not occur.
///   2. In a state that is not 0, T is `transform_from_start` (0x5b4a80): the slot of the state with no composition
///      (the manager globals byte +33 is 0). The states 4, 5, 8, and 13 use `DCM2_geometry::transform` (the
///      composition) if the g2 globals byte +136 is clear. If T is not the identity to E and Lg (`am_i_identity`),
///      the original applies T to v. The port does not get the byte +136, thus it tests the two transforms.
///   3. For a circle (the type 2 or 12), the flag 0x20000 with no flag 0x80000 at end 0, or the flag 0x40000 with no
///      flag 0x100000 at end 1, mirrors v through the centre: v becomes 2·c − v.
///   4. The projection of v onto `g` (`DCM2_gm_projected_point`) replaces v, unless it fails. `hp` gets v.
///
/// # Panics
///
/// - For an end with a help object on an ellipse class (slot 3 gives 3, the help parameter of `dimension_parameter`,
///   task B.3), and for an end with a help parameter on a geometry that is not an ellipse (task G.7).
/// - For a transform that is not the identity: this form does not know the byte +136, thus it does not know which
///   transform applies (`DCM2_transform_2d::apply`, 0x38c995). In the states 4, 5, 8, and 13, also if only one of the
///   two transforms is not the identity. [`dm_help_point_with_byte`] applies the transform.
/// - For the panics of [`gm_projected_point`].
pub fn dm_help_point(
    g: &BondGeometry,
    data: &DimensionData,
    first: bool,
    hp: &mut HelpVector,
    view: &ViewContext,
    accuracy: f64,
) -> bool {
    end_help_point(g, data, first, hp, view, accuracy, None)
}

/// `DCM2_dm_help_point(g, data, first, hp)` (0x38c5c0) with the byte +136 of the g2 globals of `g`
/// (`prepare_undone`). The steps are the steps of [`dm_help_point`], with step 2 in full. O(1).
///
/// In a state that is not 0, T is `DCM2_geometry::transform` (0x5b4480, the composition) in the states 4, 5, 8, and
/// 13 with the byte clear, else `transform_from_start` (0x5b4a80, the slot of the state). If T is not the identity to
/// E and Lg (`am_i_identity`), v becomes `DCM2_transform_2d::apply(&v, E)` (0xb18cd0). Measured with `gdb` at 0x38c995
/// in `x2_comsol_points`: the state 4, the byte 0, the composed transform (the translation `0xBF9975057E29AD30
/// 0x3FD2C6E1DBDB9724`), and (1.5, 1.6) gives `0x3FF79A2BEA07594B 0x3FFE4B5210907F63`.
///
/// # Panics
///
/// For the panics of [`dm_help_point`], other than the transform.
pub fn dm_help_point_with_byte(
    g: &BondGeometry,
    data: &DimensionData,
    first: bool,
    hp: &mut HelpVector,
    view: &ViewContext,
    accuracy: f64,
    prepare_undone: bool,
) -> bool {
    end_help_point(g, data, first, hp, view, accuracy, Some(prepare_undone))
}

/// The body of [`dm_help_point`] and [`dm_help_point_with_byte`]. `prepare_undone` is the byte +136 of the g2
/// globals, or `None` if the caller does not know it. O(1).
///
/// # Panics
///
/// For the panics of [`dm_help_point`]. With `None`, also for a transform that is not the identity.
fn end_help_point(
    g: &BondGeometry,
    data: &DimensionData,
    first: bool,
    hp: &mut HelpVector,
    view: &ViewContext,
    accuracy: f64,
    prepare_undone: Option<bool>,
) -> bool {
    let end = usize::from(!first);
    if g.alias().0 == 3 && data.help_points[end] {
        not_ported("the help parameter of DCM2_dm_help_point", 0x38_c720, "B.3");
    }
    if !data.help_points[end] {
        hp.new_vector(g.value(view));
        return false;
    }
    let Some(vector_end) = data.vectors[end] else {
        not_ported("a help parameter end in DCM2_dm_help_point", 0x38_c5c0, "G.7");
    };
    let mut v = vector_end.vector(view.state, false);
    let state = view.state;
    if state.0 != 0 {
        let identity = |t: &Transform2d| t.am_i_identity(view.epsilon, accuracy);
        // `transform_from_start` with the manager globals byte +33 clear: a copy of the slot of the state.
        let from_start = g.slots.slots[state.slot()];
        let t = match prepare_undone {
            Some(byte) if state.composes_with_slot_1() && !byte => g.transform(view),
            Some(_) => from_start,
            None => {
                // Without the byte, the two transforms must be the identity.
                let composed = !state.composes_with_slot_1() || identity(&g.transform(view));
                if !(identity(&from_start) && composed) {
                    not_ported("DCM2_transform_2d::apply of DCM2_dm_help_point", 0x38_c995, "G.7");
                }
                from_start
            }
        };
        if !identity(&t) {
            v = t.apply_with_tolerance(v, view.epsilon);
        }
    }
    let (mirror, keep) = if first {
        (MIRROR_END_0, KEEP_END_0)
    } else {
        (MIRROR_END_1, KEEP_END_1)
    };
    let circle = matches!(g.kind, GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE);
    if data.flags & mirror != 0 && data.flags & keep == 0 && circle {
        v = g.value(view) * 2.0 - v;
    }
    let (p, failed) = projected_point(v, g, view, None);
    if !failed {
        v = p;
    }
    hp.new_vector(v);
    true
}

/// The measured distance of a constraint: `DCM2_dm_measured_distance(root, g1, g2, order, data)` (0x38fa30). O(1).
///
/// Without `order`, the two geometries change places: a is g2 and b is g1. Else a is g1 and b is g2. For the root 0
/// (the distance of the centres), with c the centre of a circle (slot 169, `value(true)`):
///
/// - Two circles: `|c_a − c_b|`. The original reads c_b first.
/// - One circle: `DCM2_gm_distance_to_point` (0x5c2ec0, [`gm_distance_to_point`]) of its centre to the other end.
/// - No circle: the near points, as below.
///
/// For a root other than 0:
///
/// - Two concentric circles (`DCM2_geometries_concentric`, 0x5c0580): `s1·r_a − s2·r_b` with the signs of the root.
/// - Else the length `|p − q|` of the near points of [`gm_near_point`]`(b, a)`. A failure of the near points gives
///   −L/A.
///
/// # Panics
///
/// For a help point at an end (`DCM2_get_dimension_points` with the help points, task G.7), and for the root 0 with a
/// circle and an ellipse (the ellipse distance needs the resolutions). Also for the panics of [`gm_near_point`].
#[must_use]
pub fn dm_measured_distance(
    root: i32,
    g1: &BondGeometry,
    g2: &BondGeometry,
    order: bool,
    data: &DimensionData,
    view: &ViewContext,
    resolutions: (f64, f64),
) -> f64 {
    let (a, b) = if order { (g1, g2) } else { (g2, g1) };
    if help_point_available(data, a.kind) || help_point_available(data, b.kind) {
        not_ported("the help points of DCM2_dm_measured_distance", 0x38_fa30, "G.7");
    }
    let (linear, angular) = resolutions;
    if root == 0 {
        match (has_radius(a), has_radius(b)) {
            (true, true) => {
                let cb = b.value(view);
                return (a.value(view) - cb).length();
            }
            (true, false) => return gm_distance_to_point(a.value(view), b, view),
            (false, true) => return gm_distance_to_point(b.value(view), a, view),
            (false, false) => {}
        }
    } else if has_radius(a) && has_radius(b) && geometries_concentric(a, b, linear, view) {
        let (ra, rb) = (a.radius(view), b.radius(view));
        let [s1, s2, _] = CircleRoot(root).signs();
        return f64::from(s1) * ra - f64::from(s2) * rb;
    }
    let (p, q, failed) = gm_near_point(b, a, view, linear);
    if failed {
        return -linear / angular;
    }
    (p - q).length()
}

/// Return `true` if the two geometries give a measure of the dimension type `kind`:
/// `DCM2_dm_measurable_dimension(g1, g2, kind)` (0x38cc20, and its clone 0x389ff0 for the types 0, 6, and 7). O(1).
///
/// 1. A type more than 45 gives `false`. The types of the mask 0x300000041036 (1, 2, 4, 5, 12, 18, 44, and 45) give
///    `true`. A type that is not 0, 6, or 7 (the mask 0xC1) gives `false`.
/// 2. Two circles of the same type with the dimension type 6 give `true`.
/// 3. Else a type bit of 0xD0070 at one end (the parametric curves, the spline, the conic, and the offset curves 18,
///    20, and 21), or the type 17 at one end, gives `false`. All other pairs give `true`.
///
/// # Panics
///
/// For an offset curve at one end (the type bits 0xF0000): the original compares the base curves of the two ends
/// (slot 114, task B.3).
#[must_use]
pub fn dm_measurable_dimension(g1: &BondGeometry, g2: &BondGeometry, kind: i32) -> bool {
    let Some(bit) = u32::try_from(kind).ok().filter(|&k| k <= 45).map(|k| 1_u64 << k) else {
        return false;
    };
    if bit & 0x3000_0004_1036 != 0 {
        return true;
    }
    if bit & 0xC1 == 0 {
        return false;
    }
    let (b1, b2) = (g1.type_bit(), g2.type_bit());
    if (b1 | b2) & OFFSET_TYPE_BITS != 0 {
        not_ported("the offset curves of DCM2_dm_measurable_dimension", 0x38_cc20, "B.3");
    }
    if kind == 6 && g1.kind == g2.kind && b1 & RADIUS_TYPE_BITS != 0 {
        return true;
    }
    let pattern = GeometryKind(17);
    (b1 | b2) & NOT_MEASURABLE_TYPE_BITS == 0 && g1.kind != pattern && g2.kind != pattern
}

/// The measure of a dimension of the type 0, 6, or 7 with no direction: `DCM2_dm_measure_dimension(g1, g2, kind,
/// null)` (0x38cd10). O(1), plus [`gm_near_point_with_globals`].
///
/// - The type 6 with two circles of the same type: `|c1 − c2| + (r1 − r2)`, with c the centre (slot 169) and r the
///   radius (slot 54). The original reads c2, c1, r1, and then r2.
/// - Else `|p − q|` of the near points `DCM2_gm_near_point(&q, g1, g2, null)` (0x5ccef0): p on g2 and q on g1. A
///   failure of the near points keeps q = (0, 0) and gives p = (1, 0).
///
/// # Panics
///
/// For a dimension type that is not 0, 6, or 7 (task G.7), and for an offset curve at one end (the type bits 0xF0000:
/// the original compares the base curves, slot 114, task B.3). Also for the panics of
/// [`gm_near_point_with_globals`].
#[must_use]
pub fn dm_measure_dimension(g1: &BondGeometry, g2: &BondGeometry, kind: i32, globals: &BondGlobals) -> f64 {
    if !matches!(kind, 0 | 6 | 7) {
        not_ported(
            &format!("the dimension type {kind} of DCM2_dm_measure_dimension"),
            0x38_cd10,
            "G.7",
        );
    }
    if (g1.type_bit() | g2.type_bit()) & OFFSET_TYPE_BITS != 0 {
        not_ported("the offset curves of DCM2_dm_measure_dimension", 0x38_cd10, "B.3");
    }
    let view = &globals.view;
    if kind == 6 && g1.kind == g2.kind && has_radius(g1) {
        let c2 = g2.value(view);
        let distance = (g1.value(view) - c2).length();
        let r1 = g1.radius(view);
        return distance + (r1 - g2.radius(view));
    }
    let (p, q, _) = gm_near_point_with_globals(g1, g2, globals.linear, globals);
    (p - q).length()
}

/// Return `true` if the measure of a constraint agrees with its value: `DCM2_dm_measures_ok(g1, g2, data, root,
/// order, magnitude, help)` (0x390710), for a caller with no tolerances of the help points. O(1).
///
/// This is [`dm_measures_ok_with_points`] with no tolerances.
///
/// # Panics
///
/// With `help`, or with a help point at an end: the call of `DCM2_correct_dimension_points` (0x38f3c0) needs the
/// tolerances of [`dm_measures_ok_with_points`] (task G.7). Also for the panics of [`dm_measured_distance`].
#[allow(clippy::too_many_arguments)]
#[must_use]
pub fn dm_measures_ok(
    g1: &BondGeometry,
    g2: &BondGeometry,
    data: &DimensionData,
    root: i32,
    order: bool,
    magnitude: bool,
    help: bool,
    view: &ViewContext,
    resolutions: (f64, f64),
) -> bool {
    dm_measures_ok_with_points(g1, g2, data, root, order, magnitude, help, view, resolutions, None)
}

/// Return `true` if the measure of a constraint agrees with its value: `DCM2_dm_measures_ok(g1, g2, data, root,
/// order, magnitude, help)` (0x390710). `points` gives the tolerances of the help points, which the original reads
/// from the globals of the first end. O(1), plus [`correct_dimension_points`].
///
/// 1. With `help`, or with a help point at an end ([`help_point_available`] of g1, then of g2): the ends are (g1, g2)
///    with `order`, else (g2, g1). Two help points of the ends (`DCM2_help_point(g, false)`, 0x61c740) go to
///    [`correct_dimension_points`] with the value of the data (`DCM2_dimension_data::value`) as the target. The result
///    is `true` for −1 and 1 (`(r + 1) AND NOT 2` is 0). The original discards the help points.
/// 2. Else m is [`dm_measured_distance`], and v is `DCM2_dimension_data::value`. With `magnitude`, m and v become |m|
///    and |v|. The result is L > |m − v| (`comisd` with `setnbe`: a NaN gives `false`).
///
/// Measured with `gdb` in `x2_comsol_circles` (the two measures of each of the six calls of
/// `DCM2_variable_circle_set_g_g_compute`, 0x2fd04c and 0x2fd08e): the step 1, with the result 1 of
/// `DCM2_correct_dimension_points` in each call.
///
/// # Panics
///
/// For step 1 with no tolerances (`points` is `None`, task G.7), and for an end with no help vector (a curve, task
/// G.7). Also for the panics of [`HelpVector::new`], [`correct_dimension_points`], and [`dm_measured_distance`].
#[allow(clippy::too_many_arguments)]
#[must_use]
pub fn dm_measures_ok_with_points(
    g1: &BondGeometry,
    g2: &BondGeometry,
    data: &DimensionData,
    root: i32,
    order: bool,
    magnitude: bool,
    help: bool,
    view: &ViewContext,
    resolutions: (f64, f64),
    points: Option<PointTolerances>,
) -> bool {
    if help_point_available(data, g1.kind) || help_point_available(data, g2.kind) || help {
        let Some(tol) = points else {
            not_ported("DCM2_correct_dimension_points of DCM2_dm_measures_ok", 0x38_f3c0, "G.7");
        };
        let (a, b) = if order { (g1, g2) } else { (g2, g1) };
        let new = |g: &BondGeometry| {
            HelpVector::new(g.kind).unwrap_or_else(|| {
                not_ported(
                    &format!(
                        "the help point of the geometry type {} in DCM2_dm_measures_ok",
                        g.kind.0
                    ),
                    0x39_076f,
                    "G.7",
                )
            })
        };
        let (mut h1, mut h2) = (new(a), new(b));
        let r = correct_dimension_points(a, b, data, root, data.value(), &mut h1, &mut h2, view, tol);
        return r.wrapping_add(1) & !2 == 0;
    }
    let mut m = dm_measured_distance(root, g1, g2, order, data, view, resolutions);
    let mut v = data.value();
    if magnitude {
        m = m.abs();
        v = v.abs();
    }
    !jbe(resolutions.0, (m - v).abs())
}

#[cfg(test)]
mod tests;
