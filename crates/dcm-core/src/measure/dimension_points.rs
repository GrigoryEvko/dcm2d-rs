//! The dimension points of a constraint with a circle (task G.7, part d): the help vectors, the projected point and
//! the near point of a geometry, the minimum-distance root, the radius of a circle root, and the check of a measure.
//!
//! `DCM2_t_c_cp_1d` (0x2e3de0) and `DCM2_bond_data::measures_ok` (0x2bea80) use these functions for a circle with a
//! COINCIDENT bond to a point. The functions read the geometry in the present view, as the constructions do. Each
//! branch that no scenario reaches stops with the name of its original.
//!
//! The dimension data of the port keeps no help point and no side of a discontinuity. Thus
//! `DCM2_dimension_data::pn_discon_side` (0x37fff0) gives 2 for each end, and [`help_point_available`] gives `false`
//! unless an end has a help point.

use d3u::geom::Vec2;

use crate::branch::jbe;
use crate::construct::geometry::{BondGeometry, ViewContext};
use crate::measure::roots::CircleRoot;
use crate::model::dimension::DimensionData;
use crate::model::kinds::GeometryKind;
use crate::model::view::ApplyState;
use crate::system::compute::ln_projected_point;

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
/// the flag `failed`. O(1).
///
/// - A point: its position (slot 169).
/// - A line: `DCM2_ln_projected_point` (0x5c2d40).
/// - A circle: `c + r·u`, with c the centre (slot 53), u = `D3U_normalise(p − c)`, and r the radius (slot 54).
/// - Other types: (0, 0) and the flag `true`.
///
/// # Panics
///
/// For the type 17 (task B.4), and for an ellipse or an offset ellipse (`DCM2_ellipse_projected_point`, task B.3).
#[must_use]
pub fn gm_projected_point(p: Vec2, g: &BondGeometry, view: &ViewContext) -> (Vec2, bool) {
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
        GeometryKind(3 | 19) => not_ported("the ellipses of DCM2_gm_projected_point", 0x5c_4bb0, "B.3"),
        _ => (Vec2::ZERO, true),
    }
}

/// The near points of two geometries: `DCM2_gm_near_point(&q, g, other, &failed)` (0x5ccef0). The result is the near
/// point on `other`, the near point q on `g`, and the flag `failed`. O(1).
///
/// For a point `other`: its position p (slot 169), and the projection of p onto `g` ([`gm_projected_point`], with no
/// flag). The flag is `false`.
///
/// # Panics
///
/// For another type of `other`: `line_near_point` and `circle_near_point` (task G.7), the pattern type 17 (task B.4),
/// and the curves (task B.3). Also for the panics of [`gm_projected_point`].
#[must_use]
pub fn gm_near_point(g: &BondGeometry, other: &BondGeometry, view: &ViewContext) -> (Vec2, Vec2, bool) {
    match other.kind {
        GeometryKind::POINT => {
            let p = other.value(view);
            let (q, _) = gm_projected_point(p, g, view);
            (p, q, false)
        }
        kind => panic!("DCM2_gm_near_point (0x5ccef0) of the type {kind} comes with the tasks G.7, B.3, and B.4"),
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
/// The path of the port: no help point at an end, and the side 2 of each end (`pn_discon_side`). Then, for a root
/// other than 0, [`gm_near_point`] of g2 and g1 gives p on g1 and q on g2. A failure gives 0. Else h1 gets p and h2
/// gets q (`new_vector`). For a g1 with no radius and a circle g2 with the radius r and the centre c, the root m of
/// [`build_min_dist_root`]`(p, c, 0, r, L)` decides: 3 if the second signs of `root` and m do not add to 0, else 2.
///
/// # Panics
///
/// For a help point at an end (`DCM2_dm_help_point` and `find_help_points`, task G.7), for the root 0, and for the
/// pairs of g1 and g2 other than a geometry with no radius and a circle (task G.7). Also for the panics of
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
    if root == 0 {
        not_ported("the root 0 of DCM2_get_dimension_points", 0x38_e8b0, "G.7");
    }
    let (p, q, failed) = gm_near_point(g2, g1, view);
    if failed {
        return 0;
    }
    h1.new_vector(p);
    h2.new_vector(q);
    if has_radius(g1) || !has_radius(g2) {
        not_ported(
            "the circle pairs of DCM2_get_dimension_points other than a point and a circle",
            0x38_e741,
            "G.7",
        );
    }
    let r = g2.radius(view);
    let c = g2.value(view);
    let [_, s2, _] = CircleRoot(root).signs();
    let [_, m2, _] = build_min_dist_root(p, c, 0.0, r, linear).signs();
    if s2 + m2 != 0 { 3 } else { 2 }
}

/// The measured distance of a constraint: `DCM2_dm_measured_distance(root, g1, g2, order, data)` (0x38fa30). O(1).
///
/// Without `order`, the two geometries change places: a is g2 and b is g1. Else a is g1 and b is g2. For a root other
/// than 0 and a pair that is not two circles: the length `|p − q|` of the near points of [`gm_near_point`]`(b, a)`.
/// A failure of the near points gives −L/A.
///
/// # Panics
///
/// For a help point at an end (`DCM2_get_dimension_points` with the help points, task G.7), for the root 0, and for two
/// circles (`DCM2_geometries_concentric`, task G.7). Also for the panics of [`gm_near_point`].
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
    if root == 0 {
        not_ported("the root 0 of DCM2_dm_measured_distance", 0x38_fa30, "G.7");
    }
    if has_radius(a) && has_radius(b) {
        not_ported("the two circles of DCM2_dm_measured_distance", 0x38_fa30, "G.7");
    }
    let (linear, angular) = resolutions;
    let (p, q, failed) = gm_near_point(b, a, view);
    if failed {
        return -linear / angular;
    }
    (p - q).length()
}

/// Return `true` if the measure of a constraint agrees with its value: `DCM2_dm_measures_ok(g1, g2, data, root,
/// order, magnitude, help)` (0x390710). O(1).
///
/// m is [`dm_measured_distance`], and v is `DCM2_dimension_data::value`. With `magnitude`, m and v become |m| and
/// |v|. The result is L > |m − v| (`comisd` with `setnbe`: a NaN gives `false`).
///
/// # Panics
///
/// With `help`, or with a help point at an end: `DCM2_correct_dimension_points` (0x38f3c0) comes with task G.7. Also
/// for the panics of [`dm_measured_distance`].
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
    if help_point_available(data, g1.kind) || help_point_available(data, g2.kind) || help {
        not_ported("DCM2_correct_dimension_points of DCM2_dm_measures_ok", 0x38_f3c0, "G.7");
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
