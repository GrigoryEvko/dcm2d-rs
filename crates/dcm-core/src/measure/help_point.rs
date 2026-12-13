//! The help point of a geometry with its help object: `DCM2_help_point` (0x61c740, the vtable 0xDE23A0) and the help
//! object of `DCM2_new_help_point` (0x61c610).
//!
//! A `DCM2_help_point` keeps its help object at +16: a help parameter (`DCM2_help_parameter`) for a curve, a help
//! vector (`DCM2_help_vector`) for a point, a line, or a circle, or null for the other types. Each slot of the
//! help point calls the same slot of the help object. [`HelpPoint`] is that help object. The slots read the
//! geometry of the help point (+64 of a help parameter), thus the methods of a help parameter take the geometry.

mod correct;

use d3u::geom::Vec2;

pub use self::correct::{
    check_ends, correct_dimension_points, dm_distance, failed_dimension_points, find_help_points,
    get_improved_dimension_points,
};
use crate::construct::bond::BondGlobals;
use crate::construct::curve_pair::help_limits;
use crate::construct::ellipse::help_parameter_of_vector;
use crate::construct::geometry::BondGeometry;
use crate::measure::correct_points::PointTolerances;
use crate::measure::dimension_points::HelpVector;
use crate::model::dimension::DimensionData;
use crate::model::help_parameter::HelpParameter;
use crate::model::kinds::GeometryKind;
use crate::model::view::ApplyState;

/// The types that get a help parameter in the two constructors: the bits of the mask 0x3C0078 (the types 3 to 6 and
/// 18 to 21).
const PARAMETER_TYPES: u64 = 0x3C_0078;

/// The types that get a help vector in the constructor of `DCM2_help_point` (0x61c740): the bits of the mask 0x21007
/// (the point, the line, the circle, the fixed-radius circle, and the type 17).
const STACK_VECTOR_TYPES: u64 = 0x2_1007;

/// The types that get a help vector in `DCM2_new_help_point` (0x61c610): the bits of the mask 0x2031007 (the types of
/// [`STACK_VECTOR_TYPES`], and the types 16 and 25).
const NEW_VECTOR_TYPES: u64 = 0x203_1007;

/// Return the bit of the type in a mask of the types 0 to `last`, or `None` for a negative type or a type more than
/// `last` (the unsigned compare of the constructors).
fn type_bit(kind: GeometryKind, last: u32) -> Option<u64> {
    u32::try_from(kind.0).ok().filter(|&t| t <= last).map(|t| 1_u64 << t)
}

/// Stop for a slot of a null help object: the original calls the slot of a null pointer.
#[cold]
fn null_help_object(slot: &str) -> ! {
    panic!(
        "{slot} of a help point with no help object: the original reads a null pointer (DCM2_help_point at 0x61c740 \
         gives no help object to this geometry type)"
    )
}

/// The help object of a help point.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum HelpPoint {
    /// A help vector (`DCM2_help_vector`, 168 bytes)
    Vector(HelpVector),
    /// A help parameter (`DCM2_help_parameter`, 0x88 bytes)
    Parameter(HelpParameter),
    /// No help object: a type outside the masks of the constructor
    Null,
}

impl HelpPoint {
    /// The help object of `DCM2_help_point(g, unmapped)` (0x61c740) for a geometry of the type `kind`. O(1).
    ///
    /// A type more than 21 gets no help object. A type of the mask 0x3C0078 gets a new help parameter with the byte
    /// +128 from `unmapped`. A type of the mask 0x21007 gets a new help vector. The types 16 and 25, which
    /// `DCM2_new_help_point` gives a help vector, get no help object here.
    #[must_use]
    pub fn stack(kind: GeometryKind, unmapped: bool) -> Self {
        match type_bit(kind, 21) {
            Some(bit) if bit & PARAMETER_TYPES != 0 => Self::Parameter(HelpParameter::new(unmapped)),
            Some(bit) if bit & STACK_VECTOR_TYPES != 0 => Self::Vector(HelpVector::default()),
            _ => Self::Null,
        }
    }

    /// The help object of `DCM2_new_help_point(g, unmapped)` (0x61c610) for a geometry of the type `kind`. O(1).
    ///
    /// A type more than 25 gets no help object. A type of the mask 0x3C0078 gets a new help parameter, and a type of
    /// the mask 0x2031007 a new help vector.
    #[must_use]
    pub fn new(kind: GeometryKind, unmapped: bool) -> Self {
        match type_bit(kind, 25) {
            Some(bit) if bit & PARAMETER_TYPES != 0 => Self::Parameter(HelpParameter::new(unmapped)),
            Some(bit) if bit & NEW_VECTOR_TYPES != 0 => Self::Vector(HelpVector::default()),
            _ => Self::Null,
        }
    }

    /// `am_i_a_vector()` (slot 9). A null help object gives `false`. O(1).
    #[must_use]
    pub const fn am_i_a_vector(&self) -> bool {
        matches!(self, Self::Vector(_))
    }

    /// `unmapped()` (slot 11, 0x61d1f0): the byte +128 of a help parameter. A help vector and a null help object give
    /// `false`. O(1).
    #[must_use]
    pub const fn unmapped(&self) -> bool {
        match self {
            Self::Parameter(h) => h.unmapped,
            Self::Vector(_) | Self::Null => false,
        }
    }

    /// `vector(true)` (slot 3) of the help object on the geometry `g`: the vector of a help vector, or the point of
    /// the curve at the parameter of a help parameter (`DCM2_help_parameter::vector`, 0x61c2d0). O(1) for an
    /// ellipse, O(p²) in the degree of a spline.
    ///
    /// # Panics
    ///
    /// For a null help object, and for the panics of the evaluators.
    #[must_use]
    pub fn vector(&self, g: &BondGeometry, globals: &BondGlobals) -> Vec2 {
        let view = &globals.view;
        match self {
            Self::Vector(h) => h.vector(view.state, true),
            Self::Parameter(h) => parameter_point(g, h, globals),
            Self::Null => null_help_object("vector (slot 3)"),
        }
    }

    /// `parameter(true)` (slot 4) of a help parameter (0x61b340). O(1).
    ///
    /// # Panics
    ///
    /// For a help vector (slot 4 of `DCM2_help_vector` is the base function 0x619900, which calls the help object +16
    /// of the help vector) and for a null help object.
    #[must_use]
    pub fn parameter(&self, state: ApplyState) -> f64 {
        match self {
            Self::Parameter(h) => h.parameter(state, true),
            Self::Vector(_) => panic!("parameter (slot 4) of a help vector (0x619900) is not in the port"),
            Self::Null => null_help_object("parameter (slot 4)"),
        }
    }

    /// `new_vector(v)` (slot 7) on the geometry `g`. A help vector gets the base vector `v` (0x619b30). A help
    /// parameter (0x61a140) of an ellipse or of an offset of an ellipse gets the parameter of `v`
    /// ([`help_parameter_of_vector`], with no map into the period), and a help parameter of another curve does not
    /// change. O(1), plus the projection of an offset ellipse.
    ///
    /// # Panics
    ///
    /// For a null help object, and for the panics of [`help_parameter_of_vector`].
    pub fn new_vector(&mut self, g: &BondGeometry, v: Vec2, globals: &BondGlobals) {
        match self {
            Self::Vector(h) => h.new_vector(v),
            Self::Parameter(h) => {
                if let Some(t) = help_parameter_of_vector(g, v, globals) {
                    h.base = t;
                }
            }
            Self::Null => null_help_object("new_vector (slot 7)"),
        }
    }

    /// `new_parameter(t)` (slot 8) of a help parameter on the curve `g` (0x61b500): the base gets `t` in the limits of
    /// the curve, or in its period. O(1).
    ///
    /// # Panics
    ///
    /// For a help vector or a null help object: no caller of the port gives them a parameter.
    pub fn new_parameter(&mut self, g: &BondGeometry, t: f64, globals: &BondGlobals) {
        match self {
            Self::Parameter(h) => h.new_parameter(t, help_limits(g), globals.epsilon),
            Self::Vector(_) | Self::Null => {
                panic!(
                    "new_parameter (slot 8) of the help object of the geometry type {}",
                    g.kind.0
                )
            }
        }
    }

    /// `new_value(other)` (slot 6) on the geometry `g` of the two help points: a help vector gets the base
    /// `other.vector(true)` (0x619ad0), and a help parameter the base `other.parameter(true)` (0x619be0). O(1), plus
    /// the evaluator of `other`.
    ///
    /// # Panics
    ///
    /// For a null help object, and for the panics of [`Self::vector`] and [`Self::parameter`].
    pub fn new_value(&mut self, other: &Self, g: &BondGeometry, globals: &BondGlobals) {
        match self {
            Self::Vector(h) => h.new_vector(other.vector(g, globals)),
            Self::Parameter(h) => h.base = other.parameter(globals.view.state),
            Self::Null => null_help_object("new_value (slot 6)"),
        }
    }
}

/// `DCM2_help_parameter::vector(true)` (slot 3, 0x61c2d0) of the help parameter `h` on the curve `g`: the point of an
/// ellipse or of an offset of an ellipse ([`crate::construct::ellipse::help_parameter_point`]), or of a spline, a
/// conic, a parametric curve, or an offset of one of them ([`crate::construct::spline_root::help_parameter_point`]).
/// O(p²) in the degree of a spline.
///
/// # Panics
///
/// For the panics of the evaluators.
#[must_use]
pub fn parameter_point(g: &BondGeometry, h: &HelpParameter, globals: &BondGlobals) -> Vec2 {
    if matches!(g.kind, GeometryKind::ELLIPSE | GeometryKind::OFFSET_ELLIPSE) {
        crate::construct::ellipse::help_parameter_point(g, h, &globals.view)
    } else {
        crate::construct::spline_root::help_parameter_point(g, h, &globals.view)
    }
}

/// Return the help vector of a help point of a point, a line, or a circle.
///
/// # Panics
///
/// For a help parameter or a null help object.
fn vector_of(h: &HelpPoint) -> &HelpVector {
    match h {
        HelpPoint::Vector(v) => v,
        _ => panic!("a help point of a point, a line, or a circle with no help vector"),
    }
}

/// [`vector_of`] for an output help point.
///
/// # Panics
///
/// For a help parameter or a null help object.
fn vector_of_mut(h: &mut HelpPoint) -> &mut HelpVector {
    match h {
        HelpPoint::Vector(v) => v,
        _ => panic!("a help point of a point, a line, or a circle with no help vector"),
    }
}

/// Return `true` for a circle or a fixed-radius circle (the types 2 and 12).
fn is_circle(g: &BondGeometry) -> bool {
    matches!(g.kind, GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE)
}

/// The two sides of a turning point: the geometry of the solve, the geometry of the help points (the geometry of a
/// help parameter, +64, that `vector` and `new_vector` read), the input help point, and the output help point.
struct Side<'a, 'g> {
    /// The geometry of the solve: an offset ellipse gives its base ellipse to `DCM2_ellipse_turning_point`
    g: &'a BondGeometry<'g>,
    /// The geometry of the help points
    owner: &'a BondGeometry<'g>,
    /// The input help point
    h: &'a HelpPoint,
    /// The output help point
    out: &'a mut HelpPoint,
}

/// `DCM2_gm_turning_point(g1, h1, g2, h2, out1, out2, nr)` (0x5cf0e0) with the help points of each type: the switch
/// on the type of g1. The result is the result of the original. O(k) in the iterations of the solves.
///
/// - A point, a line, or a circle with a point, a line, or a circle: the turning point of the help vectors
///   ([`crate::measure::turning_point::gm_turning_point`]).
/// - A point, a line, or a circle with another type: the function starts again with the two sides exchanged
///   (`point_turning_point`, the case 1, and `circle_turning_point`, which first reads `h1.vector(true)`).
/// - An ellipse: [`ellipse_turning_point`]. An offset of an ellipse (`DCM2_offset_ellipse_turning_point`, 0x5dab60):
///   with no extension, `DCM2_ellipse_turning_point` of its base ellipse (slot 114) with the help points of the offset.
/// - A spline, a conic, a parametric curve, or an offset of one of them: [`parametric_turning_point`].
/// - Other types: 0.
///
/// The `nr_info` of the callers of the port has the solving mode 0, and `DCM2_parametric_turning_point` makes its own
/// `nr_info` of the mode 0 when the argument is null. Thus the argument does not change a result, and the port does
/// not keep it.
///
/// # Panics
///
/// For the panics of the cases.
fn turning_point(a: Side<'_, '_>, b: Side<'_, '_>, globals: &BondGlobals) -> bool {
    let simple = |g: &BondGeometry| matches!(g.kind.0, 0 | 1 | 2 | 12);
    match a.g.kind.0 {
        0 | 1 | 2 | 12 if simple(b.g) => {
            use crate::measure::turning_point::{TurningGlobals, TurningPoints, gm_turning_point};
            let (h1, h2) = (vector_of(a.h), vector_of(b.h));
            let points = TurningPoints {
                h1,
                h2,
                out1: vector_of_mut(a.out),
                out2: vector_of_mut(b.out),
            };
            let turning = TurningGlobals {
                view: &globals.view,
                linear: globals.linear,
                flip: globals.circle_help_points,
                bond: Some(globals),
            };
            gm_turning_point(a.g, b.g, points, turning)
        }
        0 | 1 | 2 | 12 => {
            if is_circle(a.g) {
                // `circle_turning_point` (0x5ce3b0) reads the vector of its help point before the switch.
                let _ = a.h.vector(a.owner, globals);
            }
            turning_point(b, a, globals)
        }
        3 => ellipse_turning_point(a, b, globals),
        19 => {
            let base = a.g.offset_base();
            let side = Side {
                g: &base,
                owner: a.owner,
                h: a.h,
                out: a.out,
            };
            ellipse_turning_point(side, b, globals)
        }
        4..=6 | 18 | 20 | 21 => parametric_turning_point(a, b, globals),
        _ => false,
    }
}

/// `DCM2_ellipse_turning_point(e, he, g, hg, he′, hg′, nr)` (0x446fb0) of an ellipse with no extension. t₀ is
/// `he.parameter(true)`. The result is 1 for the cases of a point, a line, and a circle. O(k) in the iterations of the
/// projection.
///
/// - A point: hg′ gets the point (slot 50), and `ellipse_projected_point` of `hg′.vector(true)` from t₀ (with the byte
///   `unmapped` of he) gives he′ with `new_parameter`.
/// - A line with the direction d (slot 52 with `(true, true)`) and the base point b (slot 51): he′ gets
///   `new_parameter` of [`crate::construct::ellipse::ellipse_projected_line`], and hg′ gets the projection of
///   `he′.vector(true)` onto the line (`DCM2_gm_projected_point`).
/// - A circle with the centre q (slot 53) and the radius r: he′ gets `new_parameter` of the projection of q from t₀.
///   P = `he′.vector(true)` and n = q − P. If L > |n|, n = (T.y, −T.x) with T the tangent of the ellipse at the
///   parameter of P − (the centre of e, slot 55). With u = `normalise(n)`, the near point q + r·u and the far point
///   2q − (q + r·u): hg′ gets the far point if `normalise(hg.vector(true) − q)·u` ≤ Lg (`comisd` with `jbe`, thus also
///   for a NaN), else the near point.
/// - An ellipse: `ellipse_ellipse_tp` (0x446720) from t₀ and `hg.parameter(true)`. he′ and hg′ get `new_parameter`
///   of its two results, also for a failure.
/// - Other types: `DCM2_gm_turning_point` with the two sides exchanged, with e as the geometry of the first side.
///
/// The vectors of he′ are the points of the geometry of the help points (the offset, for the base ellipse of an
/// offset).
///
/// # Panics
///
/// For the panics of the projections and of the evaluators.
fn ellipse_turning_point(a: Side<'_, '_>, b: Side<'_, '_>, globals: &BondGlobals) -> bool {
    use crate::construct::ellipse::{
        ellipse_parameter, ellipse_projected_line, ellipse_projected_point, ellipse_tangent,
    };
    let view = &globals.view;
    let e = a.g;
    let t0 = a.h.parameter(view.state);
    match b.g.kind.0 {
        0 => {
            b.out.new_vector(b.owner, b.g.value(view), globals);
            let unmapped = a.h.unmapped();
            let p = b.out.vector(b.owner, globals);
            let (t, _) = ellipse_projected_point(p, t0, e, unmapped, globals);
            a.out.new_parameter(a.owner, t, globals);
            true
        }
        1 => {
            let d = b.g.line_direction(view, true, true);
            let base = b.g.line_base_point(view);
            let t = ellipse_projected_line(base, d, t0, e, globals);
            a.out.new_parameter(a.owner, t, globals);
            let p = a.out.vector(a.owner, globals);
            let (q, _) = crate::measure::dimension_points::gm_projected_point(p, b.g, globals);
            b.out.new_vector(b.owner, q, globals);
            true
        }
        2 | 12 => {
            let q = b.g.value(view);
            let (t, _) = ellipse_projected_point(q, t0, e, a.h.unmapped(), globals);
            a.out.new_parameter(a.owner, t, globals);
            let mut n = q - a.out.vector(a.owner, globals);
            if globals.linear > n.length() {
                let v = a.out.vector(a.owner, globals) - e.ellipse_centre(view, true);
                let tangent = ellipse_tangent(e, ellipse_parameter(e, v, globals), view);
                n = Vec2::new(tangent.y, -tangent.x);
            }
            let u = n.normalised();
            let near = q + u * b.g.radius(view);
            let far = q * 2.0 - near;
            let side = (b.h.vector(b.owner, globals) - q).normalised().dot(u);
            let chosen = if crate::branch::jbe(side, globals.accuracy) {
                far
            } else {
                near
            };
            b.out.new_vector(b.owner, chosen, globals);
            true
        }
        3 => {
            let t1 = b.h.parameter(view.state);
            let (ok, o0, o1) = crate::construct::ellipse_near::ellipse_ellipse_tp(e, b.g, t0, t1, globals);
            a.out.new_parameter(a.owner, o0, globals);
            b.out.new_parameter(b.owner, o1, globals);
            ok
        }
        _ => turning_point(b, a, globals),
    }
}

/// `DCM2_parametric_turning_point(c, hc, g, hg, hc′, hg′, nr)` (0x781de0) of a spline, a conic, a parametric curve,
/// or an offset of one of them. t₀ is `hc.parameter(true)`, and the solves have the mode 0 of the `nr_info`. O(k) in
/// the iterations of the solves.
///
/// - A point: hg′ gets the point (slot 50), and [`parametric_projected_point`] of `hg′.vector(true)` from t₀ gives t.
///   hc′ gets `new_parameter(t)`, also for a failed projection. The result is the result of the projection.
/// - A line: `DCM2_parametric_projected_line` of the base point (slot 51) and the direction (slot 52 with
///   `(true, true)`) from t₀. A failure gives 0 and writes no help point. Else hc′ gets `new_parameter(t)`, and hg′
///   the projection of `hc′.vector(true)` onto the line (`DCM2_ln_projected_point`).
/// - A circle: [`crate::construct::spline_root::parametric_circle_turning_point`]. A failure gives 0 and writes no help
///   point.
/// - An ellipse, or a curve of the types 4 to 6 and 18 to 21: the 2-D solves of
///   [`crate::construct::curve_pair::turning_point_of_curves`] from t₀ and `hg.parameter(true)`. An offset of an
///   ellipse (0x13) takes the 2-D solve of two curves (0x781600). hc′ and hg′ get `new_parameter` of the two results,
///   also for a failure.
/// - Other types: `DCM2_gm_turning_point` with the two sides exchanged and a null `nr_info`.
///
/// # Panics
///
/// For the panics of the solves and of the evaluators.
///
/// [`parametric_projected_point`]: crate::construct::spline_root::parametric_projected_point
fn parametric_turning_point(a: Side<'_, '_>, b: Side<'_, '_>, globals: &BondGlobals) -> bool {
    use crate::construct::spline_root::{
        parametric_circle_turning_point, parametric_projected_line, parametric_projected_point,
    };
    let view = &globals.view;
    let c = a.g;
    let t0 = a.h.parameter(view.state);
    match b.g.kind.0 {
        0 => {
            b.out.new_vector(b.owner, b.g.value(view), globals);
            let p = b.out.vector(b.owner, globals);
            let (ok, _, t) = parametric_projected_point(p, t0, c, globals);
            a.out.new_parameter(a.owner, t, globals);
            ok
        }
        1 => {
            let d = b.g.line_direction(view, true, true);
            let base = b.g.line_base_point(view);
            let (ok, _, t) = parametric_projected_line(base, d, t0, c, globals, 0);
            if !ok {
                return false;
            }
            a.out.new_parameter(a.owner, t, globals);
            let p = a.out.vector(a.owner, globals);
            let q = crate::system::compute::ln_projected_point(p, b.g, view);
            b.out.new_vector(b.owner, q, globals);
            true
        }
        2 | 12 => {
            let (result, _) = parametric_circle_turning_point(c, t0, b.g, vector_of(b.h), globals, 0);
            let Some((t, q)) = result else {
                return false;
            };
            a.out.new_parameter(a.owner, t, globals);
            b.out.new_vector(b.owner, q, globals);
            true
        }
        3..=6 | 18..=21 => {
            let t1 = b.h.parameter(view.state);
            let (ok, out) = crate::construct::curve_pair::turning_point_of_curves(c, b.g, t0, t1, globals);
            a.out.new_parameter(a.owner, out[0], globals);
            b.out.new_parameter(b.owner, out[1], globals);
            ok
        }
        _ => turning_point(b, a, globals),
    }
}

/// `DCM2_gm_turning_point(g1, h1, g2, h2, out1, out2, nr)` (0x5cf0e0) of two geometries with their help points: refer
/// to the private function `turning_point` of this module. The help points of each side belong to its geometry. O(k)
/// in the iterations of the solves.
///
/// # Panics
///
/// For the panics of the cases.
#[allow(clippy::too_many_arguments)]
pub fn gm_turning_point(
    g1: &BondGeometry,
    h1: &HelpPoint,
    g2: &BondGeometry,
    h2: &HelpPoint,
    out1: &mut HelpPoint,
    out2: &mut HelpPoint,
    globals: &BondGlobals,
) -> bool {
    let a = Side {
        g: g1,
        owner: g1,
        h: h1,
        out: out1,
    };
    let b = Side {
        g: g2,
        owner: g2,
        h: h2,
        out: out2,
    };
    turning_point(a, b, globals)
}

/// `DCM2_dm_help_point(g, data, first, hp)` (0x38c5c0) with a help point of each type. The result is `true` if the
/// end `first` (end 0 at +32, else end 1 at +40) has a help object. O(1), plus the projection of a help vector.
///
/// - A curve (the alias of slot 3 is 3): an end with no help object gives `hp.new_vector(value(true))` (slot 169) and
///   `false`. Else `hp.new_parameter(dimension_parameter(first))`, that is `parameter(true)` of the help parameter of
///   the end (the manager globals byte +146 is 0), and `true`. A locked end also writes 1 into +28 of `hp`, which no
///   caller of the port reads.
/// - Another geometry: [`crate::measure::dimension_points::dm_help_point_with_byte`] of the help vector.
///
/// # Panics
///
/// For a curve end with a help vector, for a help point of another type with no help vector, and for the panics of
/// the help points.
pub fn dm_help_point(
    g: &BondGeometry,
    data: &DimensionData,
    first: bool,
    hp: &mut HelpPoint,
    globals: &BondGlobals,
    tol: PointTolerances,
) -> bool {
    let i = usize::from(!first);
    if g.alias().0 != 3 {
        return crate::measure::dimension_points::dm_help_point_with_byte(
            g,
            data,
            first,
            vector_of_mut(hp),
            &globals.view,
            tol.accuracy,
            tol.prepare_undone,
        );
    }
    if !data.help_points[i] && data.parameters[i].is_none() {
        hp.new_vector(g, g.value(&globals.view), globals);
        return false;
    }
    let Some(end) = data.parameters[i] else {
        panic!("DCM2_dm_help_point (0x38c5c0) of a curve end with a help vector")
    };
    hp.new_parameter(g, end.help.parameter(globals.view.state, true), globals);
    true
}

/// Slot 15 of the dimension data, `help_parameter(first, &t)` (0x37fdf0), for the end `first`: with the manager
/// globals byte +146 at 0, t is `parameter(true)` of the help parameter of the end, and the result is bit 0 of the
/// flag word +36 of the end (a solve wrote the parameter). `None` for the result 0 or an end with no help parameter.
/// O(1).
fn solved_parameter(data: &DimensionData, first: bool, state: ApplyState) -> Option<f64> {
    data.parameters[usize::from(!first)]
        .filter(|e| e.mask & 1 != 0)
        .map(|e| e.help.parameter(state, true))
}

/// The type bits of a point, a circle, and a fixed-radius circle: the tests of `use_best_code` and of the tangent
/// directions in `DCM2_get_dimension_points` (0x38dea0).
const POINT_OR_RADIUS_BITS: u32 = 0x405;

/// The type bits of the geometries with a radius: the circle (2) and the fixed-radius circle (12).
const RADIUS_BITS: u32 = 0x404;

/// The reads of `DCM2_geometry::tangent_direction(h)` (0x5c0810) of g1 and then g2 after a projection in
/// `DCM2_get_dimension_points` (0x38dea0): the original computes the dot product of the two directions, and no step
/// uses it. A curve (the alias 3) evaluates P′ at `parameter(true)` of its help point, which calls nothing for an
/// ellipse, a spline, or a conic. A line reads slot 52 with `(true, true)`, which a line with no cache logs. A circle
/// reads its centre and the help vector. O(1).
///
/// # Panics
///
/// For a parametric curve of the application or an offset curve at an end: its evaluator calls the application.
fn tangent_reads(g1: &BondGeometry, g2: &BondGeometry, globals: &BondGlobals) {
    for g in [g1, g2] {
        assert!(
            !matches!(g.kind.0, 4 | 18 | 20 | 21),
            "DCM2_geometry::tangent_direction (0x5c0810) of the type {} in DCM2_get_dimension_points (0x38dea0) comes \
             with task B.3",
            g.kind.0
        );
        if g.kind == GeometryKind::LINE {
            let _ = g.line_direction(&globals.view, true, true);
        }
    }
}

/// `DCM2_get_dimension_points(g1, g2, data, root, h1, h2)` (0x38dea0) with the help points of each type. The function
/// writes h1 and h2 and gives 0 for a failure, else 2 or 3. g1 is the geometry of end 0, and g2 of end 1. O(k) in
/// the iterations of the turning point.
///
/// The side of the discontinuity of each end (slot 11 of the data, `DCM2_dim_end::pn_discon_side`) must be 2. With A1
/// and A2 the results of `help_point_available` of g1 and g2:
///
/// 1. With no help point (A1 and A2 false): the near points of g2 and g1 go into h1 and h2 (`new_vector`), and the
///    roots decide the result (the decompiled lines 287 thru 357, as in
///    [`crate::measure::dimension_points::get_dimension_points`]).
/// 2. v1 and v2 are new help points (`DCM2_new_help_point` with the byte `unmapped` of h1 and h2). With A1 and a help
///    parameter v1, slot 15 of the data for end 0 (`help_parameter(true, &t)`, 0x37fdf0: with the manager globals
///    byte +146 at 0, t is `parameter(true)` of the end, and the result is bit 0 of the flag word +36 of the end)
///    gives S1 and t1: v1 and h1 get
///    `new_parameter(t1)`. With A2, the same for end 1 gives S2.
/// 3. With S1 and not S2:
///    - Without A2: if `use_best_code` (manager globals +19) is clear or g2 has the type bits 0x405, h1 gets
///      `new_value(v1)`, and the projection of `h1.vector(true)` onto g2 goes into h2. A failed projection gives 0,
///      else 3.
///    - With A2: `DCM2_dm_help_point` of end 1 into v2, then the turning point of v1 and v2 into h1 and h2. A turning
///      point gives `find_help_points` with the case 0, else 0.
/// 4. With S1 and S2: unless `use_best_code` with two locked ends, the turning point of v1 and v2 gives 3, else 0.
/// 5. With S2 and not S1: with A1, `DCM2_dm_help_point` of end 0 into v1, then the turning point and
///    `find_help_points`. Without A1, with `use_best_code` clear or the type bits 0x405 at g1, h2 gets `new_value(v2)`,
///    and the projection of `v2.vector(true)` (not of h2, as for end 0) onto g1 goes into h1 (0 for a failure, else 3).
/// 6. With no solved end: A1 alone with a circle g2, or A2 alone with a circle g1: `DCM2_dm_help_point` of the end with
///    the help point, and the projection of its vector onto the other geometry into the other new help point. The
///    turning point gives 3, else 0.
/// 7. Else the label 42: `DCM2_dm_help_point` of end 0 into v1 and of end 1 into v2. If only one result is 1, the
///    projection of the vector of that help point onto the other geometry goes into the other new help point. The
///    turning point of v1 and v2 into h1 and h2 gives `find_help_points` with the case 0. A failed turning point gives
///    h1 and h2 `new_value` of v1 and v2, and the result 0.
///
/// The projections are `DCM2_gm_projected_point`. The turning points are [`gm_turning_point`].
///
/// # Panics
///
/// - For a side of a discontinuity that is not 2 (`get_dim_pts_at_discon`, 0x38dc60, task B.3).
/// - For the paths of `use_best_code` with a turning point from a projection, and with two locked solved ends (the
///   tangent directions, task B.3).
/// - For the panics of the help points, the turning points, and the projections.
#[allow(clippy::too_many_arguments)]
pub fn get_dimension_points(
    g1: &BondGeometry,
    g2: &BondGeometry,
    data: &DimensionData,
    root: i32,
    h1: &mut HelpPoint,
    h2: &mut HelpPoint,
    globals: &BondGlobals,
    tol: PointTolerances,
) -> i32 {
    use crate::construct::ellipse::help_point_available_at;
    use crate::measure::dimension_points::{gm_projected_point, plain_dimension_points_of};
    let view = &globals.view;
    let state = view.state;
    let help1 = help_point_available_at(data, true, g1.kind);
    let help2 = help_point_available_at(data, false, g2.kind);
    let side = |i: usize| data.parameters[i].map_or(2, |e| crate::numeric::parametric_row::end_discon_side(e.mask));
    assert!(
        side(0) == 2 && side(1) == 2,
        "get_dim_pts_at_discon (0x38dc60) of a side of a discontinuity in DCM2_get_dimension_points (0x38dea0) comes \
         with task B.3"
    );
    if !(help1 || help2) {
        let (result, points) = plain_dimension_points_of(g1, g2, root, view, tol.linear, Some(globals));
        if let Some((p, q)) = points {
            h1.new_vector(g1, p, globals);
            h2.new_vector(g2, q, globals);
        }
        return result;
    }
    let mut v1 = HelpPoint::new(g1.kind, h1.unmapped());
    let mut v2 = HelpPoint::new(g2.kind, h2.unmapped());
    let mut solved1 = false;
    if help1
        && !v1.am_i_a_vector()
        && let Some(t) = solved_parameter(data, true, state)
    {
        v1.new_parameter(g1, t, globals);
        h1.new_parameter(g1, t, globals);
        solved1 = true;
    }
    let mut solved2 = false;
    if help2
        && !v2.am_i_a_vector()
        && let Some(t) = solved_parameter(data, false, state)
    {
        v2.new_parameter(g2, t, globals);
        h2.new_parameter(g2, t, globals);
        solved2 = true;
    }
    let bits = (g1.type_bit(), g2.type_bit());
    let best_code_stop = || -> ! {
        panic!(
            "DCM2_get_dimension_points (0x38dea0) of the types {} and {} with use_best_code comes with task B.3",
            g1.kind.0, g2.kind.0
        )
    };
    let turning = |v1: &HelpPoint, v2: &HelpPoint, h1: &mut HelpPoint, h2: &mut HelpPoint| {
        gm_turning_point(g1, v1, g2, v2, h1, h2, globals)
    };
    let agree = |h1: &HelpPoint, h2: &HelpPoint| {
        let (w1, w2) = (h1.vector(g1, globals), h2.vector(g2, globals));
        crate::measure::correct_points::help_points_agree(g1, g2, root, w1, w2, view, tol)
    };
    if solved1 && !solved2 && !help2 {
        if globals.best_code && bits.1 & POINT_OR_RADIUS_BITS == 0 {
            best_code_stop();
        }
        h1.new_value(&v1, g1, globals);
        let (q, failed) = gm_projected_point(h1.vector(g1, globals), g2, globals);
        if failed {
            return 0;
        }
        h2.new_vector(g2, q, globals);
        if bits.1 & POINT_OR_RADIUS_BITS == 0 {
            tangent_reads(g1, g2, globals);
        }
        return 3;
    }
    if solved1 && !solved2 {
        dm_help_point(g2, data, false, &mut v2, globals, tol);
        return if turning(&v1, &v2, h1, h2) { agree(h1, h2) } else { 0 };
    }
    if solved1 {
        let locked = |i: usize| data.parameters[i].is_some_and(|e| e.help.locked());
        if globals.best_code && locked(0) && locked(1) {
            best_code_stop();
        }
        return if turning(&v1, &v2, h1, h2) { 3 } else { 0 };
    }
    if solved2 {
        if help1 {
            dm_help_point(g1, data, true, &mut v1, globals, tol);
            return if turning(&v1, &v2, h1, h2) { agree(h1, h2) } else { 0 };
        }
        if globals.best_code && bits.0 & POINT_OR_RADIUS_BITS == 0 {
            best_code_stop();
        }
        // The original projects the vector of v2 here, but the vector of h1 in the case of end 0.
        h2.new_value(&v2, g2, globals);
        let (q, failed) = gm_projected_point(v2.vector(g2, globals), g1, globals);
        if failed {
            return 0;
        }
        h1.new_vector(g1, q, globals);
        if bits.0 & POINT_OR_RADIUS_BITS == 0 {
            tangent_reads(g1, g2, globals);
        }
        return 3;
    }
    if help1 && !help2 && bits.1 & RADIUS_BITS != 0 {
        dm_help_point(g1, data, true, &mut v1, globals, tol);
        let (q, _) = gm_projected_point(v1.vector(g1, globals), g2, globals);
        v2.new_vector(g2, q, globals);
        return if turning(&v1, &v2, h1, h2) { 3 } else { 0 };
    }
    if help2 && !help1 && bits.0 & RADIUS_BITS != 0 {
        dm_help_point(g2, data, false, &mut v2, globals, tol);
        let (q, _) = gm_projected_point(v2.vector(g2, globals), g1, globals);
        v1.new_vector(g1, q, globals);
        return if turning(&v1, &v2, h1, h2) { 3 } else { 0 };
    }
    let w1 = dm_help_point(g1, data, true, &mut v1, globals, tol);
    let w2 = dm_help_point(g2, data, false, &mut v2, globals, tol);
    if w1 && !w2 {
        let (q, _) = gm_projected_point(v1.vector(g1, globals), g2, globals);
        v2.new_vector(g2, q, globals);
    } else if w2 && !w1 {
        let (q, _) = gm_projected_point(v2.vector(g2, globals), g1, globals);
        v1.new_vector(g1, q, globals);
    }
    if !turning(&v1, &v2, h1, h2) {
        h1.new_value(&v1, g1, globals);
        h2.new_value(&v2, g2, globals);
        return 0;
    }
    agree(h1, h2)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_two_constructors_differ_in_the_types_16_and_25() {
        for kind in [0, 1, 2, 12, 17] {
            assert!(
                HelpPoint::stack(GeometryKind(kind), false).am_i_a_vector(),
                "the type {kind}"
            );
            assert!(
                HelpPoint::new(GeometryKind(kind), false).am_i_a_vector(),
                "the type {kind}"
            );
        }
        for kind in [16, 25] {
            assert_eq!(
                HelpPoint::stack(GeometryKind(kind), false),
                HelpPoint::Null,
                "the type {kind}"
            );
            assert!(
                HelpPoint::new(GeometryKind(kind), false).am_i_a_vector(),
                "the type {kind}"
            );
        }
        for kind in [3, 4, 5, 6, 18, 19, 20, 21] {
            let h = HelpPoint::stack(GeometryKind(kind), true);
            assert!(matches!(h, HelpPoint::Parameter(p) if p.unmapped), "the type {kind}");
            assert!(h.unmapped());
            assert!(matches!(
                HelpPoint::new(GeometryKind(kind), false),
                HelpPoint::Parameter(_)
            ));
        }
        for kind in [7, 15, 22, 26, -1] {
            assert_eq!(
                HelpPoint::stack(GeometryKind(kind), false),
                HelpPoint::Null,
                "the type {kind}"
            );
            assert_eq!(
                HelpPoint::new(GeometryKind(kind), false),
                HelpPoint::Null,
                "the type {kind}"
            );
        }
    }

    /// `new_vector` of a help parameter of an ellipse keeps the parameter of the point (0x61a140), thus `vector`
    /// gives the point of the ellipse at that parameter. A help parameter of a spline does not change.
    #[test]
    fn new_vector_of_a_help_parameter_keeps_the_parameter_of_an_ellipse_only() {
        use crate::model::geometry::GeometryValue;
        let g = crate::construct::bond::tests::globals();
        let e = BondGeometry::new(
            GeometryKind::ELLIPSE,
            GeometryValue::Ellipse {
                centre: Vec2::new(1.0, 0.5),
                direction: Vec2::new(0.6, 0.8),
                major_radius: 3.0,
                minor_radius: 1.5,
            },
        );
        let on = e.ellipse_evaluator(&g.view, 1.2, true).point;
        let mut h = HelpPoint::stack(e.kind, false);
        h.new_vector(&e, on, &g);
        assert!((h.parameter(g.view.state) - 1.2).abs() < 1.0e-12);
        assert!((h.vector(&e, &g) - on).length() < 1.0e-12);
        let spline = BondGeometry::new(GeometryKind::SPLINE, crate::model::geometry::GeometryValue::Spline);
        let mut h = HelpPoint::stack(spline.kind, false);
        h.new_vector(&spline, on, &g);
        assert_eq!(h, HelpPoint::stack(spline.kind, false));
    }

    #[test]
    #[should_panic(expected = "vector (slot 3) of a help point with no help object")]
    fn a_null_help_object_stops() {
        let g = crate::construct::bond::tests::globals();
        let p = crate::construct::bond::tests::point(1.0, 2.0);
        let _ = HelpPoint::Null.vector(&p, &g);
    }
}
