//! The profile `matrix` of the generator (task C.1lq): random dense constraint networks over all geometry kinds, for
//! the rare branches of the graph rules (the prune and imply rules) and of the core classes of the original.
//!
//! A coverage audit of the original (`cargo xtask coverage`) and the research task R.2 found that the largest
//! unexecuted mass inside the tested features needs more model variety, not new calls. A session of this profile has
//! four parts:
//!
//! 1. A design of 15 to `size` (at most 40) geometries of all kinds: points, lines, circles, ellipses, splines of each
//!    kind (rigid, flexible, and scalable control points, control nodes, interpolation nodes, and periodic control
//!    points), parametric curves, offset curves of each base kind, conics of each type, and sets of each kind. Motifs
//!    place the geometries in regular configurations: polygons in circles, families of parallel lines, lattices of
//!    points, chains of tangent circles, linear and circular patterns, symmetric chains, tangent chains on each curve
//!    kind, clusters of attachments on ellipses, splines, parametric curves, and conics, sets with members, and
//!    near-degenerate positions (zero and tiny radii, coincident centres, almost parallel lines, almost coincident
//!    points). Many motifs start at a point or a line of an earlier motif.
//! 2. The candidate relations of the design. Each candidate has a type and geometries that the permitted triples of
//!    `dcm_core::measure::allowed` (the port of `DCM2_dm_allowed`) accept: the generator asks the table for each type
//!    and each tuple of geometries, and then tests the relation in the design. The candidates are the relations that
//!    the motifs make (with help parameters on the curves), the relations that hold between the points, lines,
//!    circles, and ellipses, the equal distances of each class of equal distances (chains, stars, and cycles), the
//!    symmetries, the midpoints, the arc lengths, and the measured dimensions.
//! 3. A dense network: a random choice of the candidates by group and by type, with a count from 0.6 times (an
//!    under-defined variant) to 3.2 times (an over-defined variant) the number of geometries, and in some sessions
//!    relations that do not hold (an inconsistent variant). The adds come all at once or interleaved with the
//!    geometries and solves. Some sessions are `all_numerical`, and some answer the alignment, rigidity, and
//!    inversion queries.
//! 4. Ten to thirty actions: solves, new values (some of them through singular values: a zero radius, a zero
//!    distance, a zero or a right angle), drags in each solving mode, undos, erases and adds again, statuses,
//!    `DCM_constraint_balance`, the satisfied tests, the measured values, the enquiries, and at the end the journal and
//!    the debug transmit file.
//!
//! The drawn geometry is the design with a random error of a size that the session selects (no error in some
//! sessions). The profile has its own stream of random numbers (the seed with a salt of its own), thus no other
//! profile changes.

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use dcm_core::measure::allowed::{self, GeometryFacts};
use dcm_core::model::kinds::{ConstraintKind, GeometryKind};

use super::*;
use crate::scenario::{Drag, InterpolationSpec};

/// The value that changes the seed into the seed of the session.
const SALT: u64 = 0x3a7e_1c00_5e55_0005;

/// The smallest number of geometries of a session.
pub const MIN_MATRIX_GEOMETRIES: usize = 15;

/// The largest number of geometries of a session.
pub const MAX_MATRIX_GEOMETRIES: usize = 40;

/// The tolerance of the relation tests of the design.
const TOL: f64 = 1e-7;

/// The callbacks that each session registers in addition to the callbacks of the CAD profile.
const EXTRA_CALLBACKS: [&str; 3] = ["directed_distance", "normal_alignment", "equal_derivative_alignment"];

/// The query callbacks of the sessions that answer the alignments, the rigidity, and the inversion of circles.
const QUERY_CALLBACKS: [&str; 6] = [
    "tangent_alignment",
    "dimension_alignment",
    "dimension_rigid",
    "symmetry_alignment",
    "circle_allow_inversion",
    "circle_allow_zero_radius",
];

/// The callbacks of the conics.
const CONIC_CALLBACKS: [&str; 2] = ["conic_update", "conic_changed"];

/// The callbacks of the offset curves.
const OFFSET_CALLBACKS: [&str; 3] = ["update_offset_data", "offset_orientation", "offset_distance"];

/// The callbacks of the sets.
const SET_CALLBACKS: [&str; 2] = ["scaling_centre", "scale_direction"];

/// The solving modes of the drags. Each has the same chance.
const MODES: [&str; 5] = [
    "DCM_STANDARD_SOLVE",
    "DCM_MINIMUM_MOVE_SOLVE",
    "DCM_RELAXATION_SOLVE",
    "DCM_WEIGHTED_STANDARD_SOLVE",
    "DCM_LOCALISED_SOLVE",
];

/// The offset sides, with the sign of the offset along the left normal of the base curve.
const SIDES: [(&str, f64); 4] = [
    ("DCM_OFFSET_LEFT", 1.0),
    ("DCM_OFFSET_RIGHT", -1.0),
    ("DCM_OFFSET_INSIDE", 1.0),
    ("DCM_OFFSET_OUTSIDE", -1.0),
];

/// Return the left normal of a vector: the vector turned by 90 degrees counterclockwise.
const fn left(v: Vec2) -> Vec2 {
    [-v[1], v[0]]
}

/// Return the unit vector of `v`, or the x axis for a zero vector.
fn unit(v: Vec2) -> Vec2 {
    let length = norm(v);
    if length > 0.0 {
        scale(v, 1.0 / length)
    } else {
        [1.0, 0.0]
    }
}

/// Return `v` turned by `theta` radians counterclockwise.
fn turn(v: Vec2, theta: f64) -> Vec2 {
    let (s, c) = (maths::sin(theta), maths::cos(theta));
    [c * v[0] - s * v[1], s * v[0] + c * v[1]]
}

/// Return the reflection of the vector `v` in the unit direction `e`.
fn reflect(v: Vec2, e: Vec2) -> Vec2 {
    sub(scale(e, 2.0 * dot(v, e)), v)
}

/// Return the clamped uniform knots of a spline with `count` control points and the degree `degree`. The count must be
/// more than the degree.
fn clamped(count: usize, degree: usize) -> Vec<f64> {
    let inner = count - degree - 1;
    let mut knots = vec![0.0; degree + 1];
    knots.extend((1..=inner).map(|i| i as f64 / (inner + 1) as f64));
    knots.extend(std::iter::repeat_n(1.0, degree + 1));
    knots
}

/// Return the point of a clamped B-spline at `u` with the algorithm of de Boor. O(p²) for the degree p.
fn de_boor(degree: usize, knots: &[f64], points: &[Vec2], u: f64) -> Vec2 {
    let n = points.len();
    let mut k = degree;
    while k + 1 < n && u >= knots[k + 1] {
        k += 1;
    }
    let mut d: Vec<Vec2> = (0..=degree).map(|j| points[j + k - degree]).collect();
    for r in 1..=degree {
        for j in (r..=degree).rev() {
            let low = knots[j + k - degree];
            let span = knots[j + 1 + k - r] - low;
            let alpha = if span > 0.0 { (u - low) / span } else { 0.0 };
            d[j] = add(scale(d[j - 1], 1.0 - alpha), scale(d[j], alpha));
        }
    }
    d[degree]
}

/// Return the point of a uniform periodic cubic B-spline of the control points `points` at `u` (one period is 0 to 1).
fn periodic(points: &[Vec2], u: f64) -> Vec2 {
    let m = points.len();
    let s = u.rem_euclid(1.0) * m as f64;
    let i = s.floor();
    let f = s - i;
    let i = i as usize;
    let g = 1.0 - f;
    let basis = [
        g * g * g / 6.0,
        (3.0 * f * f * f - 6.0 * f * f + 4.0) / 6.0,
        (-3.0 * f * f * f + 3.0 * f * f + 3.0 * f + 1.0) / 6.0,
        f * f * f / 6.0,
    ];
    basis
        .iter()
        .enumerate()
        .fold([0.0, 0.0], |sum, (j, b)| add(sum, scale(points[(i + j) % m], *b)))
}

/// Return the point at `u` of the Catmull-Rom curve through `points` at the uniform parameters 0 to 1: an
/// approximation of an interpolating spline.
fn catmull(points: &[Vec2], u: f64) -> Vec2 {
    let n = points.len();
    let s = u.clamp(0.0, 1.0) * (n - 1) as f64;
    let i = (s.floor() as usize).min(n - 2);
    let f = s - i as f64;
    let p = |k: isize| points[(i as isize + k).clamp(0, n as isize - 1) as usize];
    let (p0, p1, p2, p3) = (p(-1), p(0), p(1), p(2));
    let (f2, f3) = (f * f, f * f * f);
    let c = |a: f64, b: f64, c: f64, d: f64| {
        0.5 * (2.0 * b + (c - a) * f + (2.0 * a - 5.0 * b + 4.0 * c - d) * f2 + (3.0 * b - a - 3.0 * c + d) * f3)
    };
    [c(p0[0], p1[0], p2[0], p3[0]), c(p0[1], p1[1], p2[1], p3[1])]
}

/// Return the point of the rational quadratic Bezier curve of the control points `points` with the middle weight
/// `weight` at `t`.
fn bezier(points: &[Vec2; 3], weight: f64, t: f64) -> Vec2 {
    let (a, b, c) = ((1.0 - t) * (1.0 - t), 2.0 * weight * t * (1.0 - t), t * t);
    let sum = a + b + c;
    scale(
        add(add(scale(points[0], a), scale(points[1], b)), scale(points[2], c)),
        1.0 / sum,
    )
}

/// A rigid motion or a reflection of the plane, for the copies of the patterns and of the symmetries.
#[derive(Clone, Copy, Debug)]
enum Motion {
    /// The reflection in the line through `point` with the unit direction `axis`
    Mirror {
        /// A point of the axis
        point: Vec2,
        /// The unit direction of the axis
        axis: Vec2,
    },
    /// The turn by `angle` around `center`, then the move by `shift`
    Rigid {
        /// The center of the turn
        center: Vec2,
        /// The angle of the turn in radians
        angle: f64,
        /// The move after the turn
        shift: Vec2,
    },
}

impl Motion {
    /// Return the image of a point.
    fn point(self, p: Vec2) -> Vec2 {
        match self {
            Self::Mirror { point, axis } => mirror(p, point, axis),
            Self::Rigid { center, angle, shift } => add(add(center, turn(sub(p, center), angle)), shift),
        }
    }

    /// Return the image of a vector.
    fn vector(self, v: Vec2) -> Vec2 {
        match self {
            Self::Mirror { axis, .. } => reflect(v, axis),
            Self::Rigid { angle, .. } => turn(v, angle),
        }
    }

    /// Return `true` for a reflection, which changes the orientation.
    const fn flips(self) -> bool {
        matches!(self, Self::Mirror { .. })
    }
}

/// A curve of the design, for the points and the tangents of the attachments.
#[derive(Clone, Debug)]
enum Curve {
    /// An ellipse: the point at `t` is `center + major cos t axis + minor sin t left(axis)`
    Ellipse {
        /// The center
        center: Vec2,
        /// The unit direction of the major axis
        axis: Vec2,
        /// The major radius
        major: f64,
        /// The minor radius
        minor: f64,
    },
    /// A clamped B-spline of control points on the parameters 0 to 1
    Spline {
        /// The degree
        degree: usize,
        /// The clamped knots
        knots: Vec<f64>,
        /// The control points
        points: Vec<Vec2>,
    },
    /// A uniform periodic cubic B-spline of control points on the parameters 0 to 1
    Periodic {
        /// The control points
        points: Vec<Vec2>,
    },
    /// An interpolating spline through points, with the approximation of a Catmull-Rom curve
    Through {
        /// The points of the interpolation, at the uniform parameters 0 to 1
        points: Vec<Vec2>,
    },
    /// A parametric curve of the test application
    Parametric(Box<ParametricSpec>),
    /// A rational quadratic Bezier conic on the parameters 0 to 1
    Conic {
        /// The control points
        points: [Vec2; 3],
        /// The weight of the middle control point: rho / (1 − rho)
        weight: f64,
    },
    /// An offset curve: the base curve moved by `distance` along its left normal
    Offset {
        /// The base curve
        parent: Box<Self>,
        /// The signed distance along the left normal
        distance: f64,
    },
}

impl Curve {
    /// Return the range of the parameter.
    fn range(&self) -> (f64, f64) {
        match self {
            Self::Ellipse { .. } => (0.0, TAU),
            Self::Parametric(spec) => spec.limits.map_or((0.0, TAU), |l| (l[0], l[1])),
            Self::Offset { parent, .. } => parent.range(),
            _ => (0.0, 1.0),
        }
    }

    /// Return `true` for a closed curve.
    fn closed(&self) -> bool {
        match self {
            Self::Ellipse { .. } | Self::Periodic { .. } => true,
            Self::Parametric(spec) => spec.period > 0.0,
            Self::Offset { parent, .. } => parent.closed(),
            _ => false,
        }
    }

    /// Return the point at the parameter `t`.
    fn point(&self, t: f64) -> Vec2 {
        match self {
            Self::Ellipse {
                center,
                axis,
                major,
                minor,
            } => add(
                *center,
                add(
                    scale(*axis, major * maths::cos(t)),
                    scale(left(*axis), minor * maths::sin(t)),
                ),
            ),
            Self::Spline { degree, knots, points } => de_boor(*degree, knots, points, t.clamp(0.0, 1.0)),
            Self::Periodic { points } => periodic(points, t),
            Self::Through { points } => catmull(points, t),
            Self::Parametric(spec) => spec.evaluate(t)[0],
            Self::Conic { points, weight } => bezier(points, *weight, t.clamp(0.0, 1.0)),
            Self::Offset { parent, distance } => add(parent.point(t), scale(parent.normal(t), *distance)),
        }
    }

    /// Return the unit tangent at the parameter `t`: the exact derivative of a parametric curve, else a central
    /// difference.
    fn tangent(&self, t: f64) -> Vec2 {
        if let Self::Parametric(spec) = self {
            return unit(spec.evaluate(t)[1]);
        }
        if let Self::Ellipse { axis, major, minor, .. } = self {
            return unit(add(
                scale(*axis, -major * maths::sin(t)),
                scale(left(*axis), minor * maths::cos(t)),
            ));
        }
        let (low, high) = self.range();
        let h = 1e-6 * (high - low);
        let (a, b) = if self.closed() {
            (t - h, t + h)
        } else {
            ((t - h).max(low), (t + h).min(high))
        };
        unit(sub(self.point(b), self.point(a)))
    }

    /// Return the unit left normal at the parameter `t`.
    fn normal(&self, t: f64) -> Vec2 {
        left(self.tangent(t))
    }

    /// Return the length of the curve from 256 chords. O(1).
    fn length(&self) -> f64 {
        let (low, high) = self.range();
        let points: Vec<Vec2> = (0..=256)
            .map(|k| self.point(low + (high - low) * f64::from(k) / 256.0))
            .collect();
        points.windows(2).map(|pair| distance(pair[0], pair[1])).sum()
    }

    /// Return the parameter of the point of the curve nearest to `p` and its distance, from 400 samples. O(1).
    fn nearest(&self, p: Vec2) -> (f64, f64) {
        let (low, high) = self.range();
        (0..=400)
            .map(|k| {
                let t = low + (high - low) * f64::from(k) / 400.0;
                (t, distance(self.point(t), p))
            })
            .fold(
                (low, f64::INFINITY),
                |best, next| if next.1 < best.1 { next } else { best },
            )
    }

    /// Return the image of the curve under a motion. A reflection of a parametric curve changes the sign of its local
    /// y coordinates, and a reflection of an offset curve changes the side.
    fn moved(&self, motion: Motion) -> Self {
        let all = |points: &[Vec2]| points.iter().map(|p| motion.point(*p)).collect::<Vec<Vec2>>();
        match self {
            Self::Ellipse {
                center,
                axis,
                major,
                minor,
            } => Self::Ellipse {
                center: motion.point(*center),
                axis: motion.vector(*axis),
                major: *major,
                minor: *minor,
            },
            Self::Spline { degree, knots, points } => Self::Spline {
                degree: *degree,
                knots: knots.clone(),
                points: all(points),
            },
            Self::Periodic { points } => Self::Periodic { points: all(points) },
            Self::Through { points } => Self::Through { points: all(points) },
            Self::Parametric(spec) => {
                let mut copy = spec.clone();
                copy.origin = motion.point(spec.origin);
                copy.direction = motion.vector(spec.direction);
                copy.follow = None;
                if motion.flips() {
                    copy.y.iter_mut().for_each(|c| *c = -*c);
                    copy.cos[1] = -copy.cos[1];
                    copy.sin[1] = -copy.sin[1];
                }
                Self::Parametric(copy)
            }
            Self::Conic { points, weight } => Self::Conic {
                points: points.map(|p| motion.point(p)),
                weight: *weight,
            },
            Self::Offset { parent, distance } => Self::Offset {
                parent: Box::new(parent.moved(motion)),
                distance: if motion.flips() { -*distance } else { *distance },
            },
        }
    }
}

/// The design of one node: the exact position that the relations of the network describe.
#[derive(Clone, Debug)]
enum Design {
    /// A point
    Point(Vec2),
    /// A line
    Line {
        /// A point of the line
        point: Vec2,
        /// The unit direction
        direction: Vec2,
    },
    /// A circle
    Circle {
        /// The center
        center: Vec2,
        /// The radius
        radius: f64,
    },
    /// A curve: an ellipse, a spline, a parametric curve, a conic, or an offset curve
    Curve(Curve),
    /// A set or a pattern node
    Other,
}

impl Design {
    /// Return the center of a point, a circle, or an ellipse.
    fn center(&self) -> Option<Vec2> {
        match self {
            Self::Point(p) => Some(*p),
            Self::Circle { center, .. } | Self::Curve(Curve::Ellipse { center, .. }) => Some(*center),
            _ => None,
        }
    }

    /// Return the direction of a line or of the major axis of an ellipse.
    fn direction(&self) -> Option<Vec2> {
        match self {
            Self::Line { direction, .. } => Some(*direction),
            Self::Curve(Curve::Ellipse { axis, .. }) => Some(*axis),
            _ => None,
        }
    }

    /// Return the curve of a circle, an ellipse, a spline, a parametric curve, a conic, or an offset curve. A circle
    /// is an ellipse with equal radii.
    fn curve(&self) -> Option<Curve> {
        match self {
            Self::Circle { center, radius } if *radius > 0.0 => Some(Curve::Ellipse {
                center: *center,
                axis: [1.0, 0.0],
                major: *radius,
                minor: *radius,
            }),
            Self::Curve(curve) => Some(curve.clone()),
            _ => None,
        }
    }
}

/// The facts of one node for the permitted triples of `dcm_core::measure::allowed`: its id, its type, and the base
/// curve of an offset curve.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(in crate::generate) struct Facts {
    /// The id of the node
    id: u32,
    /// The internal geometry type
    kind: GeometryKind,
    /// The base curve of an offset curve, else the id
    parent: u32,
}

impl GeometryFacts for Facts {
    type Identity = u32;

    fn kind(&self) -> GeometryKind {
        self.kind
    }

    fn identity(&self) -> u32 {
        self.id
    }

    fn copy_base(&self) -> u32 {
        self.id
    }

    fn offset_parent(&self) -> u32 {
        self.parent
    }
}

/// Return the internal geometry type of a shape. `parent` is the type of the base curve of an offset curve.
fn shape_kind(shape: &Shape, parent: Option<GeometryKind>) -> GeometryKind {
    match shape {
        Shape::Point(_) => GeometryKind::POINT,
        Shape::Line { .. } => GeometryKind::LINE,
        Shape::Circle { .. } => GeometryKind::CIRCLE,
        Shape::Ellipse { .. } => GeometryKind::ELLIPSE,
        Shape::Spline(_) => GeometryKind::SPLINE,
        Shape::Parametric(_) => GeometryKind::PARAMETRIC,
        Shape::Conic(_) => GeometryKind::CONIC,
        Shape::Offset(_) => match parent {
            Some(GeometryKind::ELLIPSE) => GeometryKind::OFFSET_ELLIPSE,
            Some(GeometryKind::CONIC) => GeometryKind::OFFSET_CONIC,
            Some(GeometryKind::SPLINE) => GeometryKind::OFFSET_SPLINE,
            _ => GeometryKind::OFFSET_PARAMETRIC,
        },
        Shape::Set(set) => match &set.kind {
            EnumValue::Name(text) if text == "DCM_SCALABLE_SET" => GeometryKind::SCALABLE_SET,
            EnumValue::Name(text) if text == "DCM_UNI_SCALABLE_SET" => GeometryKind::UNI_SCALABLE_SET,
            EnumValue::Name(text) if text == "DCM_BI_SCALABLE_SET" => GeometryKind::BI_SCALABLE_SET,
            _ => GeometryKind::SET,
        },
        Shape::Size(_) => GeometryKind::DISTANCE_SIZE,
    }
}

/// Return the facts of each geometry and each pattern node of a scenario. A pattern of a line is a linear pattern, a
/// pattern of a different geometry is a circular pattern. O(n log n) in the nodes.
#[cfg(test)]
fn facts_of(scenario: &Scenario) -> BTreeMap<u32, Facts> {
    let mut facts: BTreeMap<u32, Facts> = BTreeMap::new();
    for spec in &scenario.geometry {
        let (parent, parent_kind) = match &spec.shape {
            Shape::Offset(offset) => (offset.parent, facts.get(&offset.parent).map(|f| f.kind)),
            _ => (spec.id, None),
        };
        let kind = shape_kind(&spec.shape, parent_kind);
        facts.insert(
            spec.id,
            Facts {
                id: spec.id,
                kind,
                parent,
            },
        );
    }
    for spec in &scenario.patterns {
        let kind = match spec.kind {
            PatternKind::Pattern => match spec.geometry.first().and_then(|g| facts.get(g)) {
                Some(f) if f.kind == GeometryKind::LINE => GeometryKind::LINEAR_PATTERN,
                _ => GeometryKind::CIRCULAR_PATTERN,
            },
            PatternKind::Pattern2d => GeometryKind::PATTERN_2D,
            PatternKind::RelativeTransform => GeometryKind::RELATIVE_TRANSFORM,
            PatternKind::Copy => GeometryKind::NOT_GEOMETRY,
        };
        facts.insert(
            spec.id,
            Facts {
                id: spec.id,
                kind,
                parent: spec.id,
            },
        );
    }
    facts
}

/// Return `true` if the table of `DCM2_dm_allowed` permits the constraint `kind` on the nodes `ids`. An id with no
/// facts is not permitted.
pub(in crate::generate) fn permitted(facts: &BTreeMap<u32, Facts>, kind: ConstraintKind, ids: &[u32]) -> bool {
    let Some(f): Option<Vec<&Facts>> = ids.iter().map(|id| facts.get(id)).collect() else {
        return false;
    };
    match f.as_slice() {
        [a] => allowed::allowed_one(kind, *a),
        [a, b] => allowed::allowed_two(kind, *a, *b),
        [a, b, c] => allowed::allowed_three(kind, *a, *b, *c),
        [a, b, c, d] => allowed::allowed_four(kind, *a, *b, *c, *d),
        _ => false,
    }
}

/// Return the public name of a constraint type, for example `DCM_DISTANCE`.
fn type_name(kind: ConstraintKind) -> String {
    format!("DCM_{}", kind.name().unwrap_or("DISTANCE"))
}

/// The constraint types of the public interface, `DCM_DISTANCE` (0) to `DCM_DISTANCE_SIZE_VALUE` (39).
fn public_types() -> impl Iterator<Item = ConstraintKind> {
    ConstraintKind::NAMED
        .iter()
        .map(|(kind, _)| *kind)
        .filter(|kind| kind.0 <= 39)
}

/// The group of a candidate relation, for the random choice of the network.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Group {
    /// A relation that a motif makes: the shape of a curve attachment, a pattern, or a set
    Shape,
    /// A logical relation that holds between two geometries
    Logical,
    /// An equal distance of a class of equal distances
    Equal,
    /// A symmetry, a midpoint, or an arc length
    Triple,
    /// A dimension with the measured value
    Dimension,
}

/// The dimensions that wait for their geometries, with the ids of the geometries.
type Pending = Vec<(u32, Vec<u32>)>;

/// A candidate relation of the design.
#[derive(Clone, Debug)]
struct Relation {
    /// The type
    kind: ConstraintKind,
    /// The geometries and pattern nodes
    geometry: Vec<u32>,
    /// The value of a dimension
    value: f64,
    /// The help parameters on the curves
    helps: Vec<(u32, f64)>,
    /// The multiplier of a `DCM_PATTERNED`, else 0
    multiplier: i32,
    /// The group
    group: Group,
}

/// The state of the generator of one session of the profile.
struct Matrix {
    /// The state of the API generator: the scenario, the nodes, and the random numbers
    api: Api,
    /// The design of each geometry and pattern node
    design: BTreeMap<u32, Design>,
    /// The facts of each geometry and pattern node, for the table of permitted triples
    facts: BTreeMap<u32, Facts>,
    /// The geometries and pattern nodes in the sequence of their adds
    order: Vec<u32>,
    /// The candidate relations of the motifs
    relations: Vec<Relation>,
    /// The sets and their members
    sets: Vec<(u32, Vec<u32>)>,
    /// The geometries that a different node needs: an erase does not erase them
    held: BTreeSet<u32>,
    /// The value of each dimension whose value an action can change, with `true` for an angle
    values: BTreeMap<u32, (f64, bool)>,
    /// The number of geometries of the design
    count: usize,
    /// The number of geometries that the session wants
    cap: usize,
    /// The size of the random error of the drawn geometry
    noise: f64,
    /// The session answers the alignment, rigidity, and inversion queries
    queries: bool,
    /// The names of the motifs of the session, for the description
    motifs: Vec<&'static str>,
}

impl Matrix {
    // The helpers of the design.

    /// Return `true` if the design has room for `n` more geometries (three more than the cap at most).
    const fn fits(&self, n: usize) -> bool {
        self.count + n <= self.cap + 3
    }

    /// Return a random value in [low, high) on a grid of `step`.
    fn pick(&mut self, low: f64, high: f64, step: f64) -> f64 {
        snap(self.api.rng.range(low, high), step)
    }

    /// Return a random position of a motif: on a grid of 0.5 in the square of side 12 around the origin.
    fn place(&mut self) -> Vec2 {
        [self.pick(-6.0, 6.0, 0.5), self.pick(-6.0, 6.0, 0.5)]
    }

    /// Return a random angle in degrees: a multiple of 15 degrees, or sometimes any angle.
    fn angle(&mut self) -> f64 {
        if self.api.rng.chance(0.75) {
            15.0 * self.api.rng.below(24) as f64
        } else {
            self.api.rng.range(0.0, 360.0)
        }
    }

    /// Return the drawn position of a design point: the point with a random error in most geometries.
    fn jitter(&mut self, p: Vec2) -> Vec2 {
        if self.noise == 0.0 || self.api.rng.chance(0.3) {
            return p;
        }
        let k = self.noise;
        [p[0] + self.api.rng.range(-k, k), p[1] + self.api.rng.range(-k, k)]
    }

    /// Return a drawn length: the length with a random error, and not less than 0 (a zero length stays zero).
    fn jitter_length(&mut self, r: f64) -> f64 {
        if self.noise == 0.0 || r == 0.0 || self.api.rng.chance(0.3) {
            return r;
        }
        (r + self.api.rng.range(-0.5, 0.5) * self.noise).max(0.5 * r)
    }

    /// Return a drawn direction: the unit direction turned by a small random angle.
    fn jitter_direction(&mut self, d: Vec2) -> Vec2 {
        if self.noise == 0.0 || self.api.rng.chance(0.3) {
            return d;
        }
        turn(d, self.api.rng.range(-0.2, 0.2) * self.noise)
    }

    /// Add a node to the design and to the scenario, with no step. Return its id.
    fn node(&mut self, design: Design, shape: Shape) -> u32 {
        let parent = match &shape {
            Shape::Offset(offset) => Some(offset.parent),
            _ => None,
        };
        let parent_kind = parent.and_then(|p| self.facts.get(&p)).map(|f| f.kind);
        let kind = shape_kind(&shape, parent_kind);
        let id = self.api.geometry(shape);
        self.facts.insert(
            id,
            Facts {
                id,
                kind,
                parent: parent.unwrap_or(id),
            },
        );
        if let Some(parent) = parent {
            self.held.insert(parent);
        }
        self.design.insert(id, design);
        self.order.push(id);
        self.count += 1;
        id
    }

    /// Add a point of the design.
    fn point(&mut self, p: Vec2) -> u32 {
        let drawn = self.jitter(p);
        self.node(Design::Point(p), Shape::Point(drawn))
    }

    /// Add a line of the design through `p` with the unit direction `d`.
    fn line(&mut self, p: Vec2, d: Vec2) -> u32 {
        let d = unit(d);
        let point = self.jitter(p);
        let direction = self.jitter_direction(d);
        self.node(
            Design::Line { point: p, direction: d },
            Shape::Line { point, direction },
        )
    }

    /// Add a circle of the design. A circle of radius zero gets the answer `DCM_ALLOW_ZERO_RADIUS_ON` or the default.
    fn circle(&mut self, c: Vec2, r: f64) -> u32 {
        let center = self.jitter(c);
        let radius = self.jitter_length(r);
        let id = self.node(
            Design::Circle { center: c, radius: r },
            Shape::Circle { center, radius },
        );
        if r == 0.0 {
            let answer = if self.api.rng.chance(0.5) {
                "DCM_ALLOW_ZERO_RADIUS_ON"
            } else {
                "DCM_ALLOW_ZERO_RADIUS_DEFAULT"
            };
            self.api.register(&["circle_allow_zero_radius"]);
            self.answer_geometry(id, "circle_allow_zero_radius", answer);
        } else if self.queries && self.api.rng.chance(0.3) {
            let answer = [
                "DCM_ALLOW_CIRCLE_INVERSION_ON",
                "DCM_ALLOW_CIRCLE_INVERSION_OFF",
                "DCM_ALLOW_CIRCLE_INVERSION_OFF_STRICT",
            ][self.api.rng.below(3)];
            self.answer_geometry(id, "circle_allow_inversion", answer);
        }
        id
    }

    /// Give the answer `answer` of the query callback `callback` to the geometry `id`.
    fn answer_geometry(&mut self, id: u32, callback: &str, answer: &str) {
        if let Some(spec) = self.api.scenario.geometry.iter_mut().find(|g| g.id == id) {
            spec.answers.insert(callback.to_owned(), name(answer));
        }
    }

    /// Add an ellipse of the design. The major radius must not be less than the minor radius.
    fn ellipse(&mut self, center: Vec2, axis: Vec2, major: f64, minor: f64) -> u32 {
        let axis = unit(axis);
        let c = self.jitter(center);
        let direction = self.jitter_direction(axis);
        let a = self.jitter_length(major);
        let b = self.jitter_length(minor).min(a);
        self.node(
            Design::Curve(Curve::Ellipse {
                center,
                axis,
                major,
                minor,
            }),
            Shape::Ellipse {
                center: c,
                direction,
                major_radius: a,
                minor_radius: b,
            },
        )
    }

    /// Add a curve of the design: an ellipse, a spline of control points, a periodic spline, a parametric curve, or a
    /// conic of control points, with a random rigidity where the kind has one. Return its id.
    fn curve(&mut self, curve: &Curve) -> u32 {
        match curve {
            Curve::Ellipse {
                center,
                axis,
                major,
                minor,
            } => self.ellipse(*center, *axis, *major, *minor),
            Curve::Spline { degree, knots, points } => {
                let rigidity = [
                    "DCM_BS_RIGIDITY_RIGID",
                    "DCM_BS_RIGIDITY_FLEXIBLE",
                    "DCM_BS_RIGIDITY_SCALABLE",
                ][self.api.rng.weighted(&[0.3, 0.45, 0.25])];
                let drawn: Vec<Vec2> = points.iter().map(|p| self.jitter(*p)).collect();
                self.node(
                    Design::Curve(curve.clone()),
                    Shape::Spline(SplineSpec {
                        rigidity: name(rigidity),
                        periodic: false,
                        dependence: None,
                        parameterisation: None,
                        degree: *degree as i32,
                        knots: knots.clone(),
                        control_points: drawn,
                        control_nodes: Vec::new(),
                        weights: Vec::new(),
                        interpolation: Vec::new(),
                        period_end: None,
                    }),
                )
            }
            Curve::Periodic { points } => {
                let rigidity = ["DCM_BS_RIGIDITY_RIGID", "DCM_BS_RIGIDITY_FLEXIBLE"][self.api.rng.below(2)];
                let drawn: Vec<Vec2> = points.iter().map(|p| self.jitter(*p)).collect();
                let (knots, drawn) = periodic_spline(&drawn, 3);
                self.node(
                    Design::Curve(curve.clone()),
                    Shape::Spline(SplineSpec {
                        rigidity: name(rigidity),
                        periodic: true,
                        dependence: None,
                        parameterisation: None,
                        degree: 3,
                        knots,
                        control_points: drawn,
                        control_nodes: Vec::new(),
                        weights: Vec::new(),
                        interpolation: Vec::new(),
                        period_end: None,
                    }),
                )
            }
            Curve::Parametric(spec) => {
                self.api.register(&PARAMETRIC_CALLBACKS);
                let mut drawn = spec.clone();
                drawn.origin = self.jitter(spec.origin);
                self.node(Design::Curve(curve.clone()), Shape::Parametric(drawn))
            }
            Curve::Conic { points, weight } => {
                self.api.register(&CONIC_CALLBACKS);
                let rho = weight / (1.0 + weight);
                let (kind, shape) = match self.api.rng.weighted(&[0.5, 0.25, 0.25]) {
                    0 => ("DCM_CONIC_TYPE_BEZIER", None),
                    1 => ("DCM_CONIC_TYPE_FIXED_RHO_BEZIER", None),
                    _ => (
                        "DCM_CONIC_TYPE_FIXED_SHAPE_BEZIER",
                        Some(if (rho - 0.5).abs() < 1e-9 {
                            "DCM_CONIC_SHAPE_PARABOLA"
                        } else if rho < 0.5 {
                            "DCM_CONIC_SHAPE_ELLIPSE"
                        } else {
                            "DCM_CONIC_SHAPE_HYPERBOLA"
                        }),
                    ),
                };
                let rigidity = if self.api.rng.chance(0.7) {
                    "DCM_CONIC_RIGIDITY_FLEXIBLE"
                } else {
                    "DCM_CONIC_RIGIDITY_RIGID"
                };
                let drawn: Vec<Vec2> = points.iter().map(|p| self.jitter(*p)).collect();
                self.node(
                    Design::Curve(curve.clone()),
                    Shape::Conic(ConicSpec {
                        kind: name(kind),
                        shape: shape.map(name),
                        rigidity: name(rigidity),
                        rho: (shape != Some("DCM_CONIC_SHAPE_PARABOLA")).then_some(rho),
                        control_points: drawn,
                        control_nodes: Vec::new(),
                    }),
                )
            }
            Curve::Through { points } => {
                let nodes: Vec<u32> = points.iter().map(|p| self.point(*p)).collect();
                self.interpolating(&nodes, points)
            }
            Curve::Offset { .. } => unreachable!("an offset curve needs the id of its base curve"),
        }
    }

    /// Add an interpolating spline through the points `nodes` (with the design positions `points`) at the uniform
    /// parameters 0 to 1. `is_spline` (0x99a040) needs four or more conditions.
    fn interpolating(&mut self, nodes: &[u32], points: &[Vec2]) -> u32 {
        let n = nodes.len();
        let conditions: Vec<InterpolationSpec> = nodes
            .iter()
            .enumerate()
            .map(|(i, node)| InterpolationSpec {
                node: Some(*node),
                vector: [0.0, 0.0],
                parameter: i as f64 / (n - 1) as f64,
                kind: name("DCM_BS_ITYPE_G_COI"),
                duration: name("DCM_BS_IDURATION_ALWAYS"),
            })
            .collect();
        self.held.extend(nodes.iter().copied());
        let rigidity = ["DCM_BS_RIGIDITY_FLEXIBLE", "DCM_BS_RIGIDITY_SCALABLE"][self.api.rng.below(2)];
        self.node(
            Design::Curve(Curve::Through {
                points: points.to_vec(),
            }),
            Shape::Spline(SplineSpec {
                rigidity: name(rigidity),
                periodic: false,
                dependence: Some(name("DCM_BS_DEPENDENCE_INTERP")),
                parameterisation: Some(name("DCM_BS_PARAMETERISATION_CHORD_LENGTH")),
                degree: 3,
                knots: Vec::new(),
                control_points: Vec::new(),
                control_nodes: Vec::new(),
                weights: Vec::new(),
                interpolation: conditions,
                period_end: None,
            }),
        )
    }

    /// Add a flexible spline of the control nodes `nodes` (with the design positions `points`).
    fn node_spline(&mut self, nodes: &[u32], points: &[Vec2]) -> u32 {
        let degree = if nodes.len() > 3 { 3 } else { 2 };
        let knots = clamped(nodes.len(), degree);
        self.held.extend(nodes.iter().copied());
        self.node(
            Design::Curve(Curve::Spline {
                degree,
                knots: knots.clone(),
                points: points.to_vec(),
            }),
            Shape::Spline(SplineSpec {
                rigidity: name("DCM_BS_RIGIDITY_FLEXIBLE"),
                periodic: false,
                dependence: None,
                parameterisation: None,
                degree: degree as i32,
                knots,
                control_points: Vec::new(),
                control_nodes: nodes.to_vec(),
                weights: Vec::new(),
                interpolation: Vec::new(),
                period_end: None,
            }),
        )
    }

    /// Add an offset curve of the curve `parent` at the distance `gap` on a random side.
    fn offset(&mut self, parent: u32, gap: f64) -> Option<u32> {
        let Some(Design::Curve(base)) = self.design.get(&parent).cloned() else {
            return None;
        };
        self.api.register(&OFFSET_CALLBACKS);
        let (side, sign) = SIDES[self.api.rng.below(SIDES.len())];
        let drawn = self.jitter_length(gap);
        let id = self.node(
            Design::Curve(Curve::Offset {
                parent: Box::new(base),
                distance: sign * gap,
            }),
            Shape::Offset(OffsetSpec {
                parent,
                distance: drawn,
                side: name(side),
            }),
        );
        // The caller attaches one more geometry: thus an offset curve has one to three attachments.
        for _ in 0..self.api.rng.between(0, 2) {
            self.attach(id);
        }
        Some(id)
    }

    /// Add a pattern node of the reference geometry `reference`, with no step. Return its id.
    fn pattern_node(&mut self, reference: u32) -> u32 {
        self.api.register(&PATTERN_CALLBACKS);
        let id = self.api.id();
        self.api.pattern(id, PatternKind::Pattern, vec![reference], None);
        let kind = if self.facts.get(&reference).map(|f| f.kind) == Some(GeometryKind::LINE) {
            GeometryKind::LINEAR_PATTERN
        } else {
            GeometryKind::CIRCULAR_PATTERN
        };
        self.facts.insert(id, Facts { id, kind, parent: id });
        self.design.insert(id, Design::Other);
        self.order.push(id);
        self.held.insert(reference);
        id
    }

    /// Add a candidate relation, if the table of permitted triples accepts it.
    fn relate(&mut self, kind: ConstraintKind, geometry: Vec<u32>, value: f64, helps: Vec<(u32, f64)>, group: Group) {
        if !permitted(&self.facts, kind, &geometry) {
            return;
        }
        self.relations.push(Relation {
            kind,
            geometry,
            value,
            helps,
            multiplier: 0,
            group,
        });
    }

    /// Return a random point of the design, or `None` if it has none or the chance `p` fails.
    fn anchor_point(&mut self, p: f64) -> Option<(u32, Vec2)> {
        if !self.api.rng.chance(p) {
            return None;
        }
        let points: Vec<(u32, Vec2)> = self
            .design
            .iter()
            .filter_map(|(id, d)| match d {
                Design::Point(p) => Some((*id, *p)),
                _ => None,
            })
            .collect();
        (!points.is_empty()).then(|| points[self.api.rng.below(points.len())])
    }

    /// Return a random line of the design, or `None` if it has none or the chance `p` fails.
    fn anchor_line(&mut self, p: f64) -> Option<(u32, Vec2, Vec2)> {
        if !self.api.rng.chance(p) {
            return None;
        }
        let lines: Vec<(u32, Vec2, Vec2)> = self
            .design
            .iter()
            .filter_map(|(id, d)| match d {
                Design::Line { point, direction } => Some((*id, *point, *direction)),
                _ => None,
            })
            .collect();
        (!lines.is_empty()).then(|| lines[self.api.rng.below(lines.len())])
    }

    /// Return the center of a motif and the id of its center point: a point of the design in some motifs, else a new
    /// position with a new point if `point` is `true`.
    fn center(&mut self, point: bool) -> (Vec2, Option<u32>) {
        if let Some((id, p)) = self.anchor_point(0.45) {
            return (p, Some(id));
        }
        let c = self.place();
        let id = point.then(|| self.point(c));
        (c, id)
    }

    // The attachments of the curves.

    /// Attach a geometry to the curve `curve` at a random parameter: a point on it, a tangent line, a tangent circle, a
    /// normal line, a point at a distance, a line with the same direction, a tangent ellipse, or a parallel line, with
    /// the relation and the help parameter.
    fn attach(&mut self, curve: u32) {
        let Some(shape) = self.design.get(&curve).and_then(Design::curve) else {
            return;
        };
        if !self.fits(1) {
            return;
        }
        let (low, high) = shape.range();
        let t = low + (high - low) * self.api.rng.range(0.05, 0.95);
        let (p, tangent, normal) = (shape.point(t), shape.tangent(t), shape.normal(t));
        let help = |id: u32| vec![(id, t)];
        let circle = matches!(self.design.get(&curve), Some(Design::Circle { .. }));
        let helps = if circle { Vec::new() } else { help(curve) };
        match self.api.rng.weighted(&[1.2, 1.2, 1.0, 0.6, 0.6, 0.5, 0.5, 0.4]) {
            0 => {
                let id = self.point(p);
                self.relate(ConstraintKind::COINCIDENT, vec![id, curve], 0.0, helps, Group::Shape);
            }
            1 => {
                let along = self.pick(-1.0, 1.0, 0.25);
                let id = self.line(add(p, scale(tangent, along)), tangent);
                self.relate(ConstraintKind::TANGENT, vec![id, curve], 0.0, helps, Group::Shape);
            }
            2 => {
                let r = self.pick(0.25, 1.5, 0.25);
                let side = if self.api.rng.chance(0.5) { 1.0 } else { -1.0 };
                let id = self.circle(add(p, scale(normal, side * r)), r);
                self.relate(ConstraintKind::TANGENT, vec![id, curve], 0.0, helps, Group::Shape);
            }
            3 => {
                let id = self.line(p, normal);
                self.relate(ConstraintKind::NORMAL, vec![id, curve], 0.0, helps, Group::Shape);
            }
            4 => {
                let gap = self.pick(0.25, 1.5, 0.25);
                let id = self.point(add(p, scale(normal, gap)));
                self.relate(ConstraintKind::DISTANCE, vec![id, curve], gap, helps, Group::Shape);
            }
            5 => {
                let gap = self.pick(0.5, 2.0, 0.5);
                let id = self.line(add(p, scale(normal, gap)), tangent);
                self.relate(
                    ConstraintKind::EQUAL_DIRECTION,
                    vec![id, curve],
                    0.0,
                    helps.clone(),
                    Group::Shape,
                );
                self.relate(ConstraintKind::PARALLEL, vec![id, curve], 0.0, helps, Group::Shape);
            }
            6 => {
                let (a, b) = (self.pick(0.6, 1.5, 0.25), self.pick(0.25, 0.5, 0.25));
                let side = if self.api.rng.chance(0.5) { 1.0 } else { -1.0 };
                let axis = scale(tangent, side);
                let id = self.ellipse(add(p, scale(left(axis), b)), axis, a, b);
                let mut both = helps;
                both.push((id, 1.5 * PI));
                self.relate(ConstraintKind::TANGENT, vec![id, curve], 0.0, both, Group::Shape);
            }
            _ => {
                let gap = self.pick(0.5, 2.0, 0.5);
                let id = self.line(add(p, scale(normal, gap)), normal);
                self.relate(ConstraintKind::PERPENDICULAR, vec![id, curve], 0.0, helps, Group::Shape);
            }
        }
    }

    /// Add the one-geometry relations of a curve: its length, a lock, and the equal derivatives on one curve.
    fn curve_dimensions(&mut self, curve: u32) {
        let Some(Design::Curve(shape)) = self.design.get(&curve).cloned() else {
            return;
        };
        self.relate(
            ConstraintKind::CURVE_LENGTH,
            vec![curve],
            shape.length(),
            Vec::new(),
            Group::Dimension,
        );
        for kind in [
            ConstraintKind::LOCK_WHOLE,
            ConstraintKind::LOCK_DIRECTION,
            ConstraintKind::LOCK_CENTRE,
        ] {
            if self.api.rng.chance(0.25) {
                self.relate(kind, vec![curve], 0.0, Vec::new(), Group::Dimension);
            }
        }
        if self.api.rng.chance(0.15) {
            let kind = [
                ConstraintKind::EQUAL_DIRECTION,
                ConstraintKind::EQUAL_CURVATURE,
                ConstraintKind::EQUAL_CURVATURE_DERIVATIVE,
            ][self.api.rng.below(3)];
            let (low, high) = shape.range();
            let t = low + (high - low) * self.api.rng.range(0.2, 0.8);
            self.relate(kind, vec![curve], 0.0, vec![(curve, t)], Group::Shape);
        }
    }

    /// Add a copy of the curve `curve` under the motion `motion`, with a relation from `relation` (for example the
    /// symmetry about the axis `axis`).
    fn copy_curve(&mut self, curve: u32, motion: Motion) -> Option<u32> {
        let Some(Design::Curve(shape)) = self.design.get(&curve).cloned() else {
            return None;
        };
        if matches!(shape, Curve::Offset { .. } | Curve::Through { .. }) || !self.fits(1) {
            return None;
        }
        Some(self.curve(&shape.moved(motion)))
    }

    // The motifs.

    /// A regular polygon of three to eight vertices in a circle, with its center, edges, radial lines, edge
    /// midpoints, an inscribed circle, circles at the vertices, a circle of radius zero at the center, and sometimes a
    /// circular pattern of the vertices.
    fn polygon(&mut self) {
        let k = self
            .api
            .rng
            .between(3, 8)
            .min(self.cap.saturating_sub(self.count).max(3));
        let r = self.pick(1.0, 3.0, 0.5);
        let with_center = self.api.rng.chance(0.85);
        let (c, center) = self.center(with_center);
        let phase = self.angle();
        let corners: Vec<Vec2> = (0..k)
            .map(|i| add(c, scale(unit_at(phase + 360.0 * i as f64 / k as f64), r)))
            .collect();
        let circle = if self.api.rng.chance(0.8) {
            Some(self.circle(c, r))
        } else {
            None
        };
        let vertices: Vec<u32> = corners.iter().map(|p| self.point(*p)).collect();
        for i in 0..k {
            let next = corners[(i + 1) % k];
            if self.fits(1) && self.api.rng.chance(0.45) {
                self.line(corners[i], sub(next, corners[i]));
            }
            if self.fits(1) && self.api.rng.chance(0.3) {
                self.line(c, sub(corners[i], c));
            }
            if self.fits(1) && self.api.rng.chance(0.2) {
                self.point(middle(corners[i], next));
            }
        }
        if self.fits(1) && self.api.rng.chance(0.3) {
            self.circle(c, r * maths::cos(PI / k as f64));
        }
        if self.fits(k) && self.api.rng.chance(0.2) {
            let half = 0.5 * distance(corners[0], corners[1]);
            for p in &corners {
                self.circle(*p, half);
            }
        }
        if self.fits(1) && self.api.rng.chance(0.1) {
            self.circle(c, 0.0);
        }
        if let Some(hub) = center
            && self.api.rng.chance(0.35)
        {
            let reference = if circle.is_some() && self.api.rng.chance(0.3) {
                circle.unwrap_or(hub)
            } else {
                hub
            };
            self.circular_links(reference, &vertices, TAU / k as f64, true);
        }
    }

    /// Add a circular pattern node of the reference `reference` and the links `DCM_PATTERNED` between the
    /// instances: a chain, a closed loop, and sometimes a link with a multiplier of 2, and the pattern value.
    fn circular_links(&mut self, reference: u32, instances: &[u32], step: f64, closable: bool) {
        let k = instances.len();
        if k < 2 {
            return;
        }
        let pattern = self.pattern_node(reference);
        let closed = closable && k > 2 && self.api.rng.chance(0.5);
        let links = if closed { k } else { k - 1 };
        for i in 0..links {
            self.patterned(instances[i], instances[(i + 1) % k], pattern, 1);
        }
        if k > 2 && self.api.rng.chance(0.3) {
            self.patterned(instances[0], instances[2], pattern, 2);
        }
        self.relate(
            ConstraintKind::PATTERN_VALUE,
            vec![pattern],
            step,
            Vec::new(),
            Group::Shape,
        );
    }

    /// Add a candidate `DCM_PATTERNED` of `a` and `b` in the pattern node `pattern` with the multiplier `multiplier`.
    fn patterned(&mut self, a: u32, b: u32, pattern: u32, multiplier: i32) {
        let before = self.relations.len();
        self.relate(
            ConstraintKind::PATTERNED,
            vec![a, b, pattern],
            0.0,
            Vec::new(),
            Group::Shape,
        );
        if let Some(relation) = self.relations.get_mut(before) {
            relation.multiplier = multiplier;
        }
    }

    /// A family of two to six parallel lines with equal or random gaps, a transversal, points on the lines, a linear
    /// pattern of the lines, and sometimes a line that is almost parallel.
    fn parallels(&mut self) {
        let k = self.api.rng.between(2, 6);
        let (start, d) = match self.anchor_line(0.35) {
            Some((_, point, direction)) => (point, direction),
            None => {
                let p = self.place();
                let theta = self.angle();
                (p, unit_at(theta))
            }
        };
        let n = left(d);
        let equal = self.api.rng.chance(0.6);
        let gap = self.pick(0.5, 2.0, 0.5);
        let mut offsets = vec![0.0];
        for i in 1..k {
            let step = if equal { gap } else { self.pick(0.5, 2.0, 0.5) };
            offsets.push(offsets[i - 1] + step);
        }
        let lines: Vec<u32> = offsets
            .iter()
            .filter(|_| self.fits(1))
            .map(|o| add(start, scale(n, *o)))
            .collect::<Vec<Vec2>>()
            .into_iter()
            .map(|p| self.line(p, d))
            .collect();
        let transversal = (self.fits(1) && self.api.rng.chance(0.7)).then(|| self.line(start, n));
        for (i, o) in offsets.iter().enumerate().take(lines.len()) {
            if self.fits(1) && self.api.rng.chance(0.4) {
                let along = if self.api.rng.chance(0.6) {
                    0.0
                } else {
                    self.pick(-2.0, 2.0, 0.5)
                };
                self.point(add(add(start, scale(n, *o)), scale(d, along)));
            }
            if i > 0 && self.fits(1) && self.api.rng.chance(0.15) {
                self.circle(
                    add(start, scale(n, *o - 0.5 * (o - offsets[i - 1]))),
                    0.5 * (o - offsets[i - 1]),
                );
            }
        }
        if let Some(reference) = transversal
            && equal
            && lines.len() > 2
            && self.api.rng.chance(0.4)
        {
            let pattern = self.pattern_node(reference);
            for i in 0..lines.len() - 1 {
                self.patterned(lines[i], lines[i + 1], pattern, 1);
            }
            self.relate(
                ConstraintKind::PATTERN_VALUE,
                vec![pattern],
                gap,
                Vec::new(),
                Group::Shape,
            );
        }
        if self.fits(1) && self.api.rng.chance(0.2) {
            let tiny = self.api.rng.range(1e-6, 1e-4);
            let off = offsets.last().copied().unwrap_or(0.0) + gap;
            self.line(add(start, scale(n, off)), turn(d, tiny));
        }
    }

    /// A lattice of points (square, rectangular, rhombic, or triangular), with lines through some rows and columns,
    /// a diagonal, and sometimes the circle through the corners.
    fn lattice(&mut self) {
        let (rows, cols) = (self.api.rng.between(2, 4), self.api.rng.between(2, 4));
        let s = self.pick(0.5, 2.0, 0.5);
        let theta = self.angle();
        let (u, v) = match self.api.rng.below(4) {
            0 => (unit_at(theta), unit_at(theta + 90.0)),
            1 => (unit_at(theta), scale(unit_at(theta + 90.0), 1.5)),
            2 => (unit_at(theta), unit_at(theta + 60.0)),
            _ => (unit_at(theta), unit_at(theta + 45.0)),
        };
        let (origin, _) = self.center(false);
        let at = |i: usize, j: usize| add(origin, add(scale(u, s * i as f64), scale(v, s * j as f64)));
        for j in 0..rows {
            for i in 0..cols {
                if self.fits(1) {
                    self.point(at(i, j));
                }
            }
        }
        for j in 0..rows {
            if self.fits(1) && self.api.rng.chance(0.3) {
                self.line(at(0, j), u);
            }
        }
        for i in 0..cols {
            if self.fits(1) && self.api.rng.chance(0.2) {
                self.line(at(i, 0), v);
            }
        }
        if self.fits(1) && self.api.rng.chance(0.25) {
            self.line(at(0, 0), sub(at(cols - 1, rows - 1), at(0, 0)));
        }
        if self.fits(1) && self.api.rng.chance(0.2) {
            let c = middle(at(0, 0), at(cols - 1, rows - 1));
            self.circle(c, distance(c, at(0, 0)));
        }
    }

    /// A chain of two to six tangent circles along a line, with equal or random radii, common tangent lines, the axis
    /// through the centers, concentric and internally tangent circles, and a circle tangent to two of the chain.
    fn circles(&mut self) {
        let k = self.api.rng.between(2, 6);
        let (start, d) = match self.anchor_line(0.3) {
            Some((_, point, direction)) => (point, direction),
            None => {
                let p = self.place();
                let theta = self.angle();
                (p, unit_at(theta))
            }
        };
        let equal = self.api.rng.chance(0.5);
        let r0 = self.pick(0.25, 1.25, 0.25);
        let mut centers = vec![start];
        let mut radii = vec![r0];
        for i in 1..k {
            let r = if equal { r0 } else { self.pick(0.25, 1.25, 0.25) };
            centers.push(add(centers[i - 1], scale(d, radii[i - 1] + r)));
            radii.push(r);
        }
        let ids: Vec<u32> = centers
            .iter()
            .zip(&radii)
            .filter(|_| self.fits(1))
            .map(|(c, r)| (*c, *r))
            .collect::<Vec<(Vec2, f64)>>()
            .into_iter()
            .map(|(c, r)| self.circle(c, r))
            .collect();
        if equal {
            for side in [1.0, -1.0] {
                if self.fits(1) && self.api.rng.chance(0.5) {
                    self.line(add(start, scale(left(d), side * r0)), d);
                }
            }
        }
        if self.fits(1) && self.api.rng.chance(0.35) {
            self.line(start, d);
        }
        for i in 0..ids.len() {
            if self.fits(1) && self.api.rng.chance(0.15) {
                let ring = radii[i] + self.pick(0.25, 0.75, 0.25);
                self.circle(centers[i], ring);
            }
            if self.fits(1) && self.api.rng.chance(0.1) {
                self.circle(add(centers[i], scale(d, 0.5 * radii[i])), 0.5 * radii[i]);
            }
            if self.fits(1) && self.api.rng.chance(0.35) {
                self.point(centers[i]);
            }
        }
        if ids.len() >= 2 && self.fits(1) && self.api.rng.chance(0.35) {
            // A circle of radius rho tangent to the first two circles: its center is at the distance r1 + rho from
            // the first center and r2 + rho from the second.
            let rho = self.pick(0.25, 1.0, 0.25);
            let (a, b) = (radii[0] + rho, radii[1] + rho);
            let base = distance(centers[0], centers[1]);
            let x = (a * a - b * b + base * base) / (2.0 * base);
            let h2 = a * a - x * x;
            if h2 > 0.0 {
                let c = add(add(centers[0], scale(d, x)), scale(left(d), maths::sqrt(h2)));
                self.circle(c, rho);
            }
        }
    }

    /// A linear pattern of points, circles, ellipses, or splines along a line, or a circular pattern of points, lines,
    /// circles, or ellipses around a point.
    fn pattern(&mut self) {
        let k = self.api.rng.between(2, 5);
        if self.api.rng.chance(0.5) {
            let (reference, start, d) = match self.anchor_line(0.4) {
                Some(line) => line,
                None => {
                    let p = self.place();
                    let theta = self.angle();
                    let d = unit_at(theta);
                    (self.line(p, d), p, d)
                }
            };
            let step = self.pick(0.75, 2.0, 0.25);
            let rise = self.pick(0.5, 1.5, 0.5);
            let base = add(start, scale(left(d), rise));
            let kind = self.api.rng.weighted(&[0.4, 0.3, 0.15, 0.15]);
            let first = match kind {
                0 => Design::Point(base),
                1 => Design::Circle {
                    center: base,
                    radius: 0.25,
                },
                2 => Design::Curve(Curve::Ellipse {
                    center: base,
                    axis: d,
                    major: 0.5,
                    minor: 0.25,
                }),
                _ => Design::Curve(Curve::Spline {
                    degree: 2,
                    knots: clamped(3, 2),
                    points: vec![base, add(base, [0.25, 0.5]), add(base, [0.5, 0.0])],
                }),
            };
            let instances = self.instances(&first, k, |i| Motion::Rigid {
                center: [0.0, 0.0],
                angle: 0.0,
                shift: scale(d, step * i as f64),
            });
            if instances.len() < 2 {
                return;
            }
            let pattern = self.pattern_node(reference);
            for i in 0..instances.len() - 1 {
                self.patterned(instances[i], instances[i + 1], pattern, 1);
            }
            self.relate(
                ConstraintKind::PATTERN_VALUE,
                vec![pattern],
                step,
                Vec::new(),
                Group::Shape,
            );
        } else {
            let (c, hub) = self.center(true);
            let Some(hub) = hub else {
                return;
            };
            let k = k + 1;
            let ring = self.pick(1.0, 2.5, 0.5);
            let phase = self.angle();
            let base_point = add(c, scale(unit_at(phase), ring));
            let first = match self.api.rng.weighted(&[0.35, 0.25, 0.25, 0.15]) {
                0 => Design::Point(base_point),
                1 => Design::Line {
                    point: base_point,
                    direction: unit_at(phase + 90.0),
                },
                2 => Design::Circle {
                    center: base_point,
                    radius: 0.25,
                },
                _ => Design::Curve(Curve::Ellipse {
                    center: base_point,
                    axis: unit_at(phase),
                    major: 0.4,
                    minor: 0.2,
                }),
            };
            let step = TAU / k as f64;
            let instances = self.instances(&first, k, |i| Motion::Rigid {
                center: c,
                angle: step * i as f64,
                shift: [0.0, 0.0],
            });
            self.circular_links(hub, &instances, step, instances.len() == k);
        }
    }

    /// Add `k` instances of the design `first` under the motions `motion(i)`, while the design has room. Return their
    /// ids.
    fn instances(&mut self, first: &Design, k: usize, motion: impl Fn(usize) -> Motion) -> Vec<u32> {
        let mut ids = Vec::with_capacity(k);
        for i in 0..k {
            if !self.fits(1) {
                break;
            }
            let m = motion(i);
            let id = match first {
                Design::Point(p) => self.point(m.point(*p)),
                Design::Line { point, direction } => self.line(m.point(*point), m.vector(*direction)),
                Design::Circle { center, radius } => self.circle(m.point(*center), *radius),
                Design::Curve(curve) => self.curve(&curve.moved(m)),
                Design::Other => break,
            };
            ids.push(id);
        }
        ids
    }

    /// A symmetric chain: a geometry of a random kind, its mirror image in an axis, the mirror image of that in a second
    /// axis, and so on, with the symmetries.
    fn symmetry(&mut self) {
        let (c, _) = self.center(false);
        let theta = self.angle();
        let first = match self.api.rng.weighted(&[0.2, 0.15, 0.2, 0.15, 0.1, 0.1, 0.1]) {
            0 => Design::Point(add(c, [1.0, 0.5])),
            1 => Design::Line {
                point: add(c, [1.0, 0.0]),
                direction: unit_at(theta + 30.0),
            },
            2 => Design::Circle {
                center: add(c, [1.5, 0.5]),
                radius: self.pick(0.25, 1.0, 0.25),
            },
            3 => Design::Curve(Curve::Ellipse {
                center: add(c, [2.0, 0.5]),
                axis: unit_at(theta + 20.0),
                major: 1.0,
                minor: 0.5,
            }),
            4 => Design::Curve(Curve::Spline {
                degree: 3,
                knots: clamped(4, 3),
                points: vec![
                    add(c, [0.5, 0.25]),
                    add(c, [1.0, 1.25]),
                    add(c, [2.0, 1.0]),
                    add(c, [2.5, 0.0]),
                ],
            }),
            5 => Design::Curve(Curve::Conic {
                points: [add(c, [0.5, 0.0]), add(c, [1.25, 1.5]), add(c, [2.5, 0.25])],
                weight: 1.0,
            }),
            _ => Design::Curve(Curve::Parametric(Box::new(ParametricSpec {
                origin: add(c, [1.5, 0.5]),
                direction: unit_at(theta),
                x: vec![0.0, 1.0],
                y: vec![0.0, 0.0, 0.5],
                cos: [0.0, 0.0],
                sin: [0.0, 0.0],
                limits: Some([-1.0, 1.0]),
                period: 0.0,
                discontinuities: Vec::new(),
                extension_min: None,
                extension_max: None,
                follow: None,
                history: Vec::new(),
            }))),
        };
        let Some(mut previous) = self
            .instances(&first, 1, |_| Motion::Rigid {
                center: [0.0, 0.0],
                angle: 0.0,
                shift: [0.0, 0.0],
            })
            .first()
            .copied()
        else {
            return;
        };
        let mut design = first;
        for link in 0..self.api.rng.between(1, 3) {
            if !self.fits(2) {
                break;
            }
            let axis_angle = theta + 90.0 + 45.0 * link as f64;
            let axis = unit_at(axis_angle);
            let axis_id = self.line(c, axis);
            let motion = Motion::Mirror { point: c, axis };
            let Some(next) = self.instances(&design, 1, |_| motion).first().copied() else {
                break;
            };
            self.relate(
                ConstraintKind::SYMMETRIC,
                vec![previous, next, axis_id],
                0.0,
                Vec::new(),
                Group::Shape,
            );
            design = match design {
                Design::Point(p) => Design::Point(motion.point(p)),
                Design::Line { point, direction } => Design::Line {
                    point: motion.point(point),
                    direction: motion.vector(direction),
                },
                Design::Circle { center, radius } => Design::Circle {
                    center: motion.point(center),
                    radius,
                },
                Design::Curve(curve) => Design::Curve(curve.moved(motion)),
                Design::Other => Design::Other,
            };
            previous = next;
        }
    }

    /// A tangent chain: a start geometry (a line, a circle, an ellipse, or a curve of the design), then two to five
    /// links, each a circle, a line, or an ellipse tangent to the previous geometry.
    fn tangent_chain(&mut self) {
        let curves: Vec<u32> = self
            .design
            .iter()
            .filter(|(_, d)| d.curve().is_some())
            .map(|(id, _)| *id)
            .collect();
        let mut current = match self.api.pick(&curves) {
            Some(id) if self.api.rng.chance(0.5) => id,
            _ => {
                let (c, _) = self.center(false);
                let r = self.pick(0.5, 1.5, 0.25);
                self.circle(c, r)
            }
        };
        for _ in 0..self.api.rng.between(2, 5) {
            if !self.fits(1) {
                break;
            }
            let design = self.design.get(&current).cloned();
            let (p, tangent, normal, helps) = match &design {
                Some(Design::Line { point, direction }) => {
                    let along = self.pick(-1.0, 1.0, 0.25);
                    (
                        add(*point, scale(*direction, along)),
                        *direction,
                        left(*direction),
                        Vec::new(),
                    )
                }
                Some(d) => {
                    let Some(curve) = d.curve() else {
                        break;
                    };
                    let (low, high) = curve.range();
                    let t = low + (high - low) * self.api.rng.range(0.05, 0.95);
                    let helps = if matches!(d, Design::Circle { .. }) {
                        Vec::new()
                    } else {
                        vec![(current, t)]
                    };
                    (curve.point(t), curve.tangent(t), curve.normal(t), helps)
                }
                None => break,
            };
            let side = if self.api.rng.chance(0.5) { 1.0 } else { -1.0 };
            let line_ok = !matches!(design, Some(Design::Line { .. }));
            let next = match self.api.rng.weighted(&[0.45, if line_ok { 0.3 } else { 0.0 }, 0.25]) {
                0 => {
                    let r = self.pick(0.25, 1.25, 0.25);
                    let id = self.circle(add(p, scale(normal, side * r)), r);
                    self.relate(ConstraintKind::TANGENT, vec![current, id], 0.0, helps, Group::Shape);
                    id
                }
                1 => {
                    let id = self.line(p, tangent);
                    self.relate(ConstraintKind::TANGENT, vec![current, id], 0.0, helps, Group::Shape);
                    id
                }
                _ => {
                    let (a, b) = (self.pick(0.75, 1.5, 0.25), self.pick(0.25, 0.5, 0.25));
                    let axis = scale(tangent, side);
                    let id = self.ellipse(add(p, scale(left(axis), b)), axis, a, b);
                    let mut both = helps;
                    both.push((id, 1.5 * PI));
                    self.relate(ConstraintKind::TANGENT, vec![current, id], 0.0, both, Group::Shape);
                    id
                }
            };
            current = next;
        }
    }

    /// An ellipse with two to five attachments, and sometimes a concentric ellipse, a touching ellipse, a concentric
    /// point and circle, an offset ellipse with an attachment, and its dimensions.
    fn ellipses(&mut self) {
        let (c, center) = self.center(false);
        let theta = self.angle();
        let (a, b) = (self.pick(1.0, 2.5, 0.25), self.pick(0.5, 1.0, 0.25));
        let axis = unit_at(theta);
        let ellipse = self.ellipse(c, axis, a.max(b + 0.25), b);
        let a = a.max(b + 0.25);
        if let Some(point) = center {
            self.relate(
                ConstraintKind::CONCENTRIC,
                vec![point, ellipse],
                0.0,
                Vec::new(),
                Group::Shape,
            );
        }
        for _ in 0..self.api.rng.between(2, 5) {
            self.attach(ellipse);
        }
        if self.fits(1) && self.api.rng.chance(0.3) {
            let outer = self.ellipse(c, axis, a + 0.5, b + 0.25);
            if self.api.rng.chance(0.5) {
                self.attach(outer);
            }
        }
        if self.fits(1) && self.api.rng.chance(0.25) {
            let b2 = self.pick(0.25, 0.75, 0.25);
            let other = self.ellipse(add(c, scale(left(axis), b + b2)), axis, a, b2);
            self.relate(
                ConstraintKind::TANGENT,
                vec![ellipse, other],
                0.0,
                vec![(ellipse, FRAC_PI_2), (other, 1.5 * PI)],
                Group::Shape,
            );
        }
        if self.fits(1) && self.api.rng.chance(0.25) {
            let r = self.pick(0.25, b, 0.25).max(0.25);
            self.circle(c, r);
        }
        if self.fits(1) && self.api.rng.chance(0.2) {
            let circle = self.circle(c, a);
            self.relate(
                ConstraintKind::TANGENT,
                vec![circle, ellipse],
                0.0,
                vec![(ellipse, 0.0)],
                Group::Shape,
            );
        }
        if self.fits(1) && self.api.rng.chance(0.45) {
            let gap = self.pick(0.25, 0.5, 0.25);
            if let Some(offset) = self.offset(ellipse, gap) {
                self.attach(offset);
            }
        }
        for kind in [ConstraintKind::MAJOR_RADIUS, ConstraintKind::MINOR_RADIUS] {
            let value = if kind == ConstraintKind::MAJOR_RADIUS { a } else { b };
            self.relate(kind, vec![ellipse], value, Vec::new(), Group::Dimension);
        }
        self.curve_dimensions(ellipse);
    }

    /// A spline of a random kind (rigid, flexible, or scalable control points, control nodes, interpolation nodes, or
    /// periodic control points) with two to five attachments, and sometimes an offset spline, a joined spline with
    /// equal derivatives, and a symmetric copy.
    fn splines(&mut self) {
        let (c, _) = self.center(false);
        let theta = self.angle();
        let d = unit_at(theta);
        let n = self.api.rng.between(4, 6);
        let span = self.pick(2.0, 4.0, 0.5);
        let rise = self.pick(0.5, 1.5, 0.25);
        let points: Vec<Vec2> = (0..n)
            .map(|i| {
                let x = span * i as f64 / (n - 1) as f64;
                let y = rise * maths::sin(PI * x / span) + self.pick(-0.25, 0.25, 0.25);
                add(c, add(scale(d, x), scale(left(d), y)))
            })
            .collect();
        let kind = self.api.rng.weighted(&[0.5, 0.2, 0.15, 0.15]);
        let mut first_nodes = Vec::new();
        let spline = match kind {
            0 => {
                let degree = if n > 4 && self.api.rng.chance(0.5) { 3 } else { 2 };
                self.curve(&Curve::Spline {
                    degree,
                    knots: clamped(n, degree),
                    points: points.clone(),
                })
            }
            1 => {
                first_nodes = points.iter().map(|p| self.point(*p)).collect();
                let nodes = first_nodes.clone();
                self.node_spline(&nodes, &points)
            }
            2 => self.curve(&Curve::Through { points: points.clone() }),
            _ => {
                let r = 0.5 * span;
                let ring: Vec<Vec2> = (0..n)
                    .map(|i| add(c, scale(unit_at(theta + 360.0 * i as f64 / n as f64), r)))
                    .collect();
                self.curve(&Curve::Periodic { points: ring })
            }
        };
        for _ in 0..self.api.rng.between(2, 5) {
            self.attach(spline);
        }
        if self.fits(1) && self.api.rng.chance(0.45) {
            let gap = self.pick(0.25, 0.5, 0.25);
            if let Some(offset) = self.offset(spline, gap) {
                self.attach(offset);
            }
        }
        if let Some(&shared) = first_nodes.last()
            && self.fits(n)
            && self.api.rng.chance(0.4)
        {
            // A second spline from the last control node, with the mirror of the last leg: the two splines have equal
            // directions and first derivatives at the join.
            let last = points[n - 1];
            let leg = sub(last, points[n - 2]);
            let mut second = vec![last, add(last, leg)];
            for i in 2..n {
                let rise = self.pick(-0.5, 0.5, 0.25);
                second.push(add(add(last, scale(leg, i as f64)), scale(left(d), rise)));
            }
            let mut nodes = vec![shared];
            nodes.extend(second[1..].iter().map(|p| self.point(*p)).collect::<Vec<u32>>());
            let other = self.node_spline(&nodes, &second);
            let helps = vec![(spline, 1.0), (other, 0.0)];
            for kind in [
                ConstraintKind::EQUAL_DIRECTION,
                ConstraintKind::EQUAL_FIRST_DERIVATIVE,
                ConstraintKind::EQUAL_CURVATURE,
                ConstraintKind::EQUAL_SECOND_DERIVATIVE,
                ConstraintKind::EQUAL_CURVATURE_DERIVATIVE,
            ] {
                if self.api.rng.chance(0.4) {
                    self.relate(kind, vec![spline, other], 0.0, helps.clone(), Group::Shape);
                }
            }
        }
        if self.api.rng.chance(0.25) {
            let axis = unit_at(theta + 90.0);
            if self.fits(2) {
                let axis_id = self.line(c, axis);
                if let Some(copy) = self.copy_curve(spline, Motion::Mirror { point: c, axis }) {
                    self.relate(
                        ConstraintKind::SYMMETRIC,
                        vec![spline, copy, axis_id],
                        0.0,
                        Vec::new(),
                        Group::Shape,
                    );
                }
            }
        }
        self.curve_dimensions(spline);
    }

    /// A parametric curve (an open polynomial curve or a closed curve), sometimes with a dependence on a point that it
    /// follows, with two to four attachments, an offset curve, and a symmetric copy.
    fn parametric(&mut self) {
        let (c, _) = self.center(false);
        let theta = self.angle();
        let closed = self.api.rng.chance(0.35);
        let follow = (!closed && self.fits(2) && self.api.rng.chance(0.3)).then(|| self.point(c));
        let spec = if closed {
            let (a, b) = (self.pick(1.0, 2.0, 0.25), self.pick(0.5, 1.0, 0.25));
            ParametricSpec {
                origin: c,
                direction: unit_at(theta),
                x: vec![0.0],
                y: vec![0.0],
                cos: [a, 0.0],
                sin: [0.0, b],
                limits: Some([0.0, TAU]),
                period: TAU,
                discontinuities: Vec::new(),
                extension_min: None,
                extension_max: None,
                follow: None,
                history: Vec::new(),
            }
        } else {
            let (c1, c2) = (self.pick(-0.5, 0.5, 0.25), self.pick(0.25, 0.75, 0.25));
            ParametricSpec {
                origin: c,
                direction: unit_at(theta),
                x: vec![0.0, 1.0],
                y: vec![0.0, c1, c2],
                cos: [0.0, 0.0],
                sin: [0.0, 0.0],
                limits: Some([-1.5, 1.5]),
                period: 0.0,
                discontinuities: Vec::new(),
                extension_min: None,
                extension_max: None,
                follow,
                history: Vec::new(),
            }
        };
        let curve = self.curve(&Curve::Parametric(Box::new(spec)));
        if let Some(point) = follow {
            self.held.insert(point);
            self.relate(
                ConstraintKind::DEPENDENCE,
                vec![curve, point],
                0.0,
                Vec::new(),
                Group::Shape,
            );
        }
        for _ in 0..self.api.rng.between(2, 4) {
            self.attach(curve);
        }
        if self.fits(1) && self.api.rng.chance(0.45) {
            let gap = self.pick(0.1, 0.3, 0.1);
            if let Some(offset) = self.offset(curve, gap) {
                self.attach(offset);
            }
        }
        if follow.is_none() && self.fits(2) && self.api.rng.chance(0.2) {
            let axis = unit_at(theta + 90.0);
            let axis_id = self.line(c, axis);
            if let Some(copy) = self.copy_curve(curve, Motion::Mirror { point: c, axis }) {
                self.relate(
                    ConstraintKind::SYMMETRIC,
                    vec![curve, copy, axis_id],
                    0.0,
                    Vec::new(),
                    Group::Shape,
                );
            }
        }
        // A curve length on a curve with a dependence can recurse in `recursive_length` of the original until its
        // stack overflows (refer to the profile `feat`), thus only a curve with no dependence gets one.
        if follow.is_none() {
            self.curve_dimensions(curve);
        }
    }

    /// A conic of control points or control nodes, with the tangent lines at its ends, attachments, its rho, a
    /// circular constraint, an offset conic, and a symmetric copy.
    fn conics(&mut self) {
        let (c, _) = self.center(false);
        let theta = self.angle();
        let d = unit_at(theta);
        let (w, h) = (self.pick(1.5, 3.0, 0.5), self.pick(0.75, 2.0, 0.25));
        let apex = self.pick(0.3, 0.7, 0.1) * w;
        let corners = [c, add(c, add(scale(d, apex), scale(left(d), h))), add(c, scale(d, w))];
        let rho = self.pick(0.3, 0.7, 0.1);
        let weight = rho / (1.0 - rho);
        let nodes = self.fits(4) && self.api.rng.chance(0.4);
        let conic = if nodes {
            self.api.register(&CONIC_CALLBACKS);
            let ids: Vec<u32> = corners.iter().map(|p| self.point(*p)).collect();
            self.held.extend(ids.iter().copied());
            self.node(
                Design::Curve(Curve::Conic {
                    points: corners,
                    weight,
                }),
                Shape::Conic(ConicSpec {
                    kind: name("DCM_CONIC_TYPE_BEZIER"),
                    shape: None,
                    rigidity: name("DCM_CONIC_RIGIDITY_FLEXIBLE"),
                    rho: Some(rho),
                    control_points: Vec::new(),
                    control_nodes: ids,
                }),
            )
        } else {
            self.curve(&Curve::Conic {
                points: corners,
                weight,
            })
        };
        for (end, t) in [(0, 0.0), (1, 1.0)] {
            if self.fits(1) && self.api.rng.chance(0.45) {
                let leg = sub(corners[end + 1], corners[end]);
                let id = self.line(corners[end], leg);
                self.relate(
                    ConstraintKind::TANGENT,
                    vec![id, conic],
                    0.0,
                    vec![(conic, t)],
                    Group::Shape,
                );
            }
        }
        for _ in 0..self.api.rng.between(1, 3) {
            self.attach(conic);
        }
        self.relate(
            ConstraintKind::CONIC_RHO,
            vec![conic],
            rho,
            Vec::new(),
            Group::Dimension,
        );
        if self.api.rng.chance(0.15) {
            self.relate(
                ConstraintKind::CONIC_CIRCULAR,
                vec![conic],
                0.0,
                Vec::new(),
                Group::Shape,
            );
        }
        if self.fits(1) && self.api.rng.chance(0.4) {
            let gap = self.pick(0.1, 0.3, 0.1);
            if let Some(offset) = self.offset(conic, gap) {
                self.attach(offset);
            }
        }
        if !nodes && self.fits(2) && self.api.rng.chance(0.2) {
            let axis = left(d);
            let axis_id = self.line(c, axis);
            if let Some(copy) = self.copy_curve(conic, Motion::Mirror { point: c, axis }) {
                self.relate(
                    ConstraintKind::SYMMETRIC,
                    vec![conic, copy, axis_id],
                    0.0,
                    Vec::new(),
                    Group::Shape,
                );
            }
        }
        self.curve_dimensions(conic);
    }

    /// One or two sets of a random kind, with two to four members (new points, lines, and circles, or points, lines,
    /// and circles of the design), and the locks of the sets.
    fn sets(&mut self) {
        self.api.register(&SET_CALLBACKS);
        let kinds = [
            "DCM_SET",
            "DCM_SCALABLE_SET",
            "DCM_UNI_SCALABLE_SET",
            "DCM_BI_SCALABLE_SET",
        ];
        for _ in 0..self.api.rng.between(1, 2) {
            let taken: BTreeSet<u32> = self
                .sets
                .iter()
                .flat_map(|(_, members)| members.iter().copied())
                .collect();
            if !self.fits(3) {
                break;
            }
            let kind = kinds[self.api.rng.below(4)];
            let theta = self.angle();
            let set = self.node(
                Design::Other,
                Shape::Set(SetSpec {
                    kind: name(kind),
                    direction: (kind == "DCM_UNI_SCALABLE_SET" || kind == "DCM_BI_SCALABLE_SET")
                        .then(|| unit_at(theta)),
                }),
            );
            let mut members = Vec::new();
            let own: Vec<u32> = self
                .design
                .iter()
                .filter(|(id, d)| {
                    !taken.contains(id)
                        && !self.held.contains(id)
                        && matches!(d, Design::Point(_) | Design::Line { .. } | Design::Circle { .. })
                })
                .map(|(id, _)| *id)
                .collect();
            if self.api.rng.chance(0.4) {
                members.extend(self.api.some(&own, 2, 3));
            }
            let c = self.place();
            while members.len() < 2 || (members.len() < 4 && self.fits(1) && self.api.rng.chance(0.4)) {
                let p = add(c, [self.pick(-1.5, 1.5, 0.5), self.pick(-1.5, 1.5, 0.5)]);
                let id = match self.api.rng.below(3) {
                    0 => self.point(p),
                    1 => {
                        let theta = self.angle();
                        self.line(p, unit_at(theta))
                    }
                    _ => {
                        let r = self.pick(0.25, 1.0, 0.25);
                        self.circle(p, r)
                    }
                };
                members.push(id);
            }
            self.held.insert(set);
            self.held.extend(members.iter().copied());
            for kind in [
                ConstraintKind::LOCK_WHOLE,
                ConstraintKind::LOCK_DIRECTION,
                ConstraintKind::LOCK_CENTRE,
            ] {
                if self.api.rng.chance(0.25) {
                    self.relate(kind, vec![set], 0.0, Vec::new(), Group::Shape);
                }
            }
            self.sets.push((set, members));
        }
    }

    /// Near-degenerate positions: identical circles, a circle of a tiny or zero radius with a tangent line, two
    /// almost parallel lines, two coincident points, internally tangent circles with almost the same center, a point
    /// very near a line, and collinear points on a line.
    fn degenerate(&mut self) {
        let (c, _) = self.center(false);
        let theta = self.angle();
        let d = unit_at(theta);
        for _ in 0..self.api.rng.between(2, 4) {
            if !self.fits(2) {
                break;
            }
            match self.api.rng.below(7) {
                0 => {
                    let r = self.pick(0.5, 1.5, 0.25);
                    self.circle(c, r);
                    self.circle(c, r);
                }
                1 => {
                    let r = if self.api.rng.chance(0.5) {
                        0.0
                    } else {
                        self.api.rng.range(1e-6, 1e-3)
                    };
                    let circle = self.circle(c, r);
                    self.line(add(c, scale(left(d), r)), d);
                    let point = self.point(c);
                    self.relate(
                        ConstraintKind::CONCENTRIC,
                        vec![point, circle],
                        0.0,
                        Vec::new(),
                        Group::Shape,
                    );
                }
                2 => {
                    let tiny = self.api.rng.range(1e-7, 1e-4);
                    let a = self.line(c, d);
                    let b = self.line(add(c, scale(left(d), 1.0)), turn(d, tiny));
                    if self.api.rng.chance(0.5) {
                        self.relate(ConstraintKind::PARALLEL, vec![a, b], 0.0, Vec::new(), Group::Shape);
                    } else {
                        self.relate(ConstraintKind::ANGLE, vec![a, b], tiny, Vec::new(), Group::Shape);
                    }
                }
                3 => {
                    self.point(c);
                    self.point(add(c, scale(d, 1e-9)));
                }
                4 => {
                    let r = self.pick(0.5, 1.5, 0.25);
                    let eps = self.api.rng.range(1e-6, 1e-3);
                    self.circle(c, r);
                    self.circle(add(c, scale(d, eps)), r - eps);
                }
                5 => {
                    let line = self.line(c, d);
                    let point = self.point(add(add(c, scale(d, 1.0)), scale(left(d), 1e-6)));
                    self.relate(
                        ConstraintKind::COINCIDENT,
                        vec![point, line],
                        0.0,
                        Vec::new(),
                        Group::Shape,
                    );
                }
                _ => {
                    self.line(c, d);
                    for k in 1..=self.api.rng.between(2, 3) {
                        if self.fits(1) {
                            self.point(add(c, scale(d, 0.75 * k as f64)));
                        }
                    }
                }
            }
        }
    }

    /// Add motifs until the design has the number of geometries of the session.
    fn motifs(&mut self) {
        type Motif = fn(&mut Matrix);
        let all: [(Motif, f64, &'static str); 13] = [
            (Self::polygon, 1.3, "polygon"),
            (Self::parallels, 1.0, "parallels"),
            (Self::lattice, 0.8, "lattice"),
            (Self::circles, 1.2, "circles"),
            (Self::pattern, 1.0, "pattern"),
            (Self::symmetry, 0.9, "symmetry"),
            (Self::tangent_chain, 1.0, "tangents"),
            (Self::ellipses, 1.0, "ellipse"),
            (Self::splines, 1.1, "spline"),
            (Self::parametric, 0.7, "parametric"),
            (Self::conics, 0.7, "conic"),
            (Self::sets, 0.5, "sets"),
            (Self::degenerate, 0.6, "degenerate"),
        ];
        let weights: Vec<f64> = all.iter().map(|(_, weight, _)| *weight).collect();
        for _ in 0..40 {
            if self.count >= self.cap {
                break;
            }
            let (motif, _, label) = all[self.api.rng.weighted(&weights)];
            self.motifs.push(label);
            motif(self);
        }
    }

    // The relations of the design.

    /// Return the distance of two points, lines, or circles of the design, if the library has a distance for them in
    /// that position: two lines must be parallel, and a line must not cut a circle.
    fn distance_of(&self, a: u32, b: u32) -> Option<f64> {
        let (da, db) = (self.design.get(&a)?, self.design.get(&b)?);
        let value = match (da, db) {
            (Design::Point(p), Design::Point(q)) => distance(*p, *q),
            (Design::Point(p), Design::Line { point, direction })
            | (Design::Line { point, direction }, Design::Point(p)) => line_distance(*p, *point, *direction),
            (
                Design::Line {
                    point: p1,
                    direction: d1,
                },
                Design::Line {
                    point: p2,
                    direction: d2,
                },
            ) => {
                if cross(*d1, *d2).abs() > TOL {
                    return None;
                }
                line_distance(*p2, *p1, *d1)
            }
            (Design::Point(p), Design::Circle { center, radius })
            | (Design::Circle { center, radius }, Design::Point(p)) => (distance(*p, *center) - radius).abs(),
            (Design::Line { point, direction }, Design::Circle { center, radius })
            | (Design::Circle { center, radius }, Design::Line { point, direction }) => {
                let h = line_distance(*center, *point, *direction);
                if h < radius - TOL {
                    return None;
                }
                h - radius
            }
            (Design::Circle { center: c1, radius: r1 }, Design::Circle { center: c2, radius: r2 }) => {
                let d = distance(*c1, *c2);
                if d >= r1 + r2 - TOL {
                    d - r1 - r2
                } else if d <= (r1 - r2).abs() + TOL {
                    (r1 - r2).abs() - d
                } else {
                    return None;
                }
            }
            _ => return None,
        };
        Some(value.max(0.0))
    }

    /// Return the parameter of a point of the design on an ellipse of the design, if the point is on it.
    fn on_ellipse(p: Vec2, curve: &Curve) -> Option<f64> {
        let Curve::Ellipse {
            center,
            axis,
            major,
            minor,
        } = curve
        else {
            return None;
        };
        let q = sub(p, *center);
        let (x, y) = (dot(q, *axis) / major, dot(q, left(*axis)) / minor);
        ((x * x + y * y - 1.0).abs() < TOL).then(|| maths::atan2(y, x).rem_euclid(TAU))
    }

    /// Return the parameter of the point where a line of the design touches an ellipse of the design, if it does.
    fn touches_ellipse(point: Vec2, direction: Vec2, curve: &Curve) -> Option<f64> {
        let Curve::Ellipse {
            center,
            axis,
            major,
            minor,
        } = curve
        else {
            return None;
        };
        let n = left(direction);
        let s = dot(n, sub(point, *center));
        let (nu, nv) = (major * dot(n, *axis), minor * dot(n, left(*axis)));
        if (nu * nu + nv * nv - s * s).abs() > TOL * (1.0 + s * s) {
            return None;
        }
        let sign = if s < 0.0 { -1.0 } else { 1.0 };
        Some(maths::atan2(sign * nv, sign * nu).rem_euclid(TAU))
    }

    /// Return the value and the help parameters of a relation of the type `kind` between two geometries of the
    /// design, if it holds (a logical relation) or if the design measures it (a dimension). The types and pairs with
    /// no test give `None`.
    fn holds(&self, kind: ConstraintKind, a: u32, b: u32) -> Option<(f64, Vec<(u32, f64)>)> {
        let (da, db) = (self.design.get(&a)?, self.design.get(&b)?);
        let none = Vec::new;
        match kind {
            ConstraintKind::DISTANCE => self.distance_of(a, b).filter(|v| *v > 1e-3).map(|v| (v, none())),
            ConstraintKind::ANGLE => {
                let (u, v) = (da.direction()?, db.direction()?);
                (cross(u, v).abs() > 1e-3).then(|| (angle_between(u, v), none()))
            }
            ConstraintKind::CONCENTRIC => (distance(da.center()?, db.center()?) < TOL && a != b).then(|| (0.0, none())),
            ConstraintKind::PARALLEL => (cross(da.direction()?, db.direction()?).abs() < TOL).then(|| (0.0, none())),
            ConstraintKind::PERPENDICULAR => (dot(da.direction()?, db.direction()?).abs() < TOL).then(|| (0.0, none())),
            ConstraintKind::EQUAL_RADIUS => match (da, db) {
                (Design::Circle { radius: r1, .. }, Design::Circle { radius: r2, .. }) => {
                    ((r1 - r2).abs() < TOL).then(|| (0.0, none()))
                }
                _ => None,
            },
            ConstraintKind::COINCIDENT => match (da, db) {
                (Design::Point(p), Design::Point(q)) => (distance(*p, *q) < TOL).then(|| (0.0, none())),
                (Design::Point(_), Design::Line { .. } | Design::Circle { .. }) => {
                    (self.distance_of(a, b)? < TOL).then(|| (0.0, none()))
                }
                (Design::Point(p), Design::Curve(curve @ Curve::Ellipse { .. })) => {
                    Self::on_ellipse(*p, curve).map(|t| (0.0, vec![(b, t)]))
                }
                (Design::Line { point, direction }, Design::Line { point: q, .. }) => {
                    (self.holds(ConstraintKind::PARALLEL, a, b).is_some()
                        && line_distance(*q, *point, *direction) < TOL)
                        .then(|| (0.0, none()))
                }
                (Design::Circle { center: c1, radius: r1 }, Design::Circle { center: c2, radius: r2 }) => {
                    (distance(*c1, *c2) < TOL && (r1 - r2).abs() < TOL).then(|| (0.0, none()))
                }
                _ => None,
            },
            ConstraintKind::TANGENT => match (da, db) {
                (Design::Line { .. }, Design::Circle { radius, .. })
                | (Design::Circle { radius, .. }, Design::Line { .. }) => {
                    (*radius > 0.0 && self.distance_of(a, b)? < TOL).then(|| (0.0, none()))
                }
                (Design::Circle { center: c1, radius: r1 }, Design::Circle { center: c2, radius: r2 }) => {
                    let d = distance(*c1, *c2);
                    let touch = (d - r1 - r2).abs() < TOL || (d > TOL && (d - (r1 - r2).abs()).abs() < TOL);
                    (*r1 > 0.0 && *r2 > 0.0 && touch).then(|| (0.0, none()))
                }
                (Design::Line { point, direction }, Design::Curve(curve @ Curve::Ellipse { .. })) => {
                    Self::touches_ellipse(*point, *direction, curve).map(|t| (0.0, vec![(b, t)]))
                }
                (Design::Curve(curve @ Curve::Ellipse { .. }), Design::Line { point, direction }) => {
                    Self::touches_ellipse(*point, *direction, curve).map(|t| (0.0, vec![(a, t)]))
                }
                _ => None,
            },
            ConstraintKind::NORMAL => match (da, db) {
                (Design::Line { point, direction }, Design::Circle { center, radius })
                | (Design::Circle { center, radius }, Design::Line { point, direction }) => {
                    (*radius > 0.0 && line_distance(*center, *point, *direction) < TOL).then(|| (0.0, none()))
                }
                (Design::Circle { center: c1, radius: r1 }, Design::Circle { center: c2, radius: r2 }) => {
                    let d = distance(*c1, *c2);
                    ((d * d - r1 * r1 - r2 * r2).abs() < TOL && *r1 > 0.0 && *r2 > 0.0).then(|| (0.0, none()))
                }
                _ => None,
            },
            _ => None,
        }
    }

    /// Add the candidate relations that hold between the points, lines, circles, and ellipses of the design: for each
    /// pair and each public type that the table permits, the test of [`Self::holds`]; the radii; the equal distances;
    /// the symmetries; the midpoints; and the arc lengths. O(n³) in the geometries.
    fn densify(&mut self) {
        let simple: Vec<u32> = self
            .design
            .iter()
            .filter(|(_, d)| {
                matches!(
                    d,
                    Design::Point(_)
                        | Design::Line { .. }
                        | Design::Circle { .. }
                        | Design::Curve(Curve::Ellipse { .. })
                )
            })
            .map(|(id, _)| *id)
            .collect();
        let types: Vec<ConstraintKind> = public_types().collect();
        for (i, &a) in simple.iter().enumerate() {
            for &b in &simple[i + 1..] {
                for &kind in &types {
                    if !permitted(&self.facts, kind, &[a, b]) {
                        continue;
                    }
                    if let Some((value, helps)) = self.holds(kind, a, b) {
                        let group = if matches!(kind, ConstraintKind::DISTANCE | ConstraintKind::ANGLE) {
                            Group::Dimension
                        } else {
                            Group::Logical
                        };
                        self.relate(kind, vec![a, b], value, helps, group);
                    }
                }
            }
            if let Some(Design::Circle { radius, .. }) = self.design.get(&a)
                && *radius > 1e-3
            {
                let radius = *radius;
                self.relate(ConstraintKind::RADIUS, vec![a], radius, Vec::new(), Group::Dimension);
            }
        }
        self.curve_distances();
        self.equal_distances(&simple);
        self.triples(&simple);
    }

    /// Add the candidate distances from the points of the design to the curves near them (a spline, a parametric curve,
    /// a conic, or an offset curve), with the parameter of the nearest point as the help parameter. O(p·c) for p
    /// points and c curves.
    fn curve_distances(&mut self) {
        let points: Vec<(u32, Vec2)> = self
            .design
            .iter()
            .filter_map(|(id, d)| match d {
                Design::Point(p) => Some((*id, *p)),
                _ => None,
            })
            .collect();
        let curves: Vec<(u32, Curve)> = self
            .design
            .iter()
            .filter_map(|(id, d)| match d {
                Design::Curve(curve) if !matches!(curve, Curve::Ellipse { .. }) => Some((*id, curve.clone())),
                _ => None,
            })
            .collect();
        for (point, p) in &points {
            for (id, curve) in &curves {
                let (t, gap) = curve.nearest(*p);
                if (0.05..3.0).contains(&gap) && self.api.rng.chance(0.5) {
                    self.relate(
                        ConstraintKind::DISTANCE,
                        vec![*point, *id],
                        gap,
                        vec![(*id, t)],
                        Group::Dimension,
                    );
                }
            }
        }
    }

    /// Add the candidate equal distances: the pairs of points, lines, and circles with the same distance make classes,
    /// and each class gives a chain, a star, and some random pairs of its pairs. O(n²) in the geometries.
    fn equal_distances(&mut self, simple: &[u32]) {
        let mut classes: BTreeMap<i64, Vec<(u32, u32)>> = BTreeMap::new();
        for (i, &a) in simple.iter().enumerate() {
            for &b in &simple[i + 1..] {
                if let Some(d) = self.distance_of(a, b).filter(|d| *d > 1e-3) {
                    classes.entry((d / 1e-7).round() as i64).or_default().push((a, b));
                }
            }
        }
        for pairs in classes.values().filter(|pairs| pairs.len() > 1) {
            let mut pairs = pairs.clone();
            // Keep at most 12 pairs of a class, in a random choice.
            while pairs.len() > 12 {
                pairs.swap_remove(self.api.rng.below(pairs.len()));
            }
            let mut links: Vec<(usize, usize)> = (0..pairs.len() - 1).map(|i| (i, i + 1)).collect();
            links.extend((2..pairs.len()).map(|i| (0, i)));
            for _ in 0..pairs.len() {
                let (x, y) = (self.api.rng.below(pairs.len()), self.api.rng.below(pairs.len()));
                if x != y {
                    links.push((x, y));
                }
            }
            for (x, y) in links {
                let ((a, b), (c, d)) = (pairs[x], pairs[y]);
                self.relate(
                    ConstraintKind::EQUAL_DISTANCE,
                    vec![a, b, c, d],
                    0.0,
                    Vec::new(),
                    Group::Equal,
                );
            }
        }
    }

    /// Add the candidate symmetries about the lines of the design, the midpoints of two points or two parallel lines,
    /// and the arc lengths of two points on a circle. O(n³) in the geometries.
    fn triples(&mut self, simple: &[u32]) {
        let lines: Vec<(u32, Vec2, Vec2)> = simple
            .iter()
            .filter_map(|id| match self.design.get(id) {
                Some(Design::Line { point, direction }) => Some((*id, *point, *direction)),
                _ => None,
            })
            .collect();
        for (i, &a) in simple.iter().enumerate() {
            for &b in &simple[i + 1..] {
                let (Some(da), Some(db)) = (self.design.get(&a).cloned(), self.design.get(&b).cloned()) else {
                    continue;
                };
                for &(axis, point, direction) in &lines {
                    if axis == a || axis == b {
                        continue;
                    }
                    let m = Motion::Mirror { point, axis: direction };
                    let image = match &da {
                        Design::Point(p) => matches!(db, Design::Point(q) if distance(m.point(*p), q) < TOL),
                        Design::Line { point: p, direction: d } => {
                            matches!(db, Design::Line { point: q, direction: e }
                                if cross(m.vector(*d), e).abs() < TOL && line_distance(q, m.point(*p), e) < TOL)
                        }
                        Design::Circle { center, radius } => {
                            matches!(db, Design::Circle { center: c, radius: r }
                                if distance(m.point(*center), c) < TOL && (radius - r).abs() < TOL)
                        }
                        Design::Curve(Curve::Ellipse {
                            center,
                            axis: u,
                            major,
                            minor,
                        }) => {
                            matches!(db, Design::Curve(Curve::Ellipse { center: c, axis: v, major: a2, minor: b2 })
                                if distance(m.point(*center), c) < TOL && cross(m.vector(*u), v).abs() < TOL
                                    && (major - a2).abs() < TOL && (minor - b2).abs() < TOL)
                        }
                        _ => false,
                    };
                    if image {
                        self.relate(
                            ConstraintKind::SYMMETRIC,
                            vec![a, b, axis],
                            0.0,
                            Vec::new(),
                            Group::Triple,
                        );
                    }
                }
                for &m in simple {
                    if m == a || m == b {
                        continue;
                    }
                    let Some(Design::Point(pm)) = self.design.get(&m) else {
                        continue;
                    };
                    let mid = match (&da, &db) {
                        (Design::Point(p), Design::Point(q)) => distance(middle(*p, *q), *pm) < TOL,
                        (Design::Line { point: p, direction: d }, Design::Line { point: q, direction: e }) => {
                            cross(*d, *e).abs() < TOL
                                && line_distance(*q, *p, *d) > 1e-3
                                && (line_distance(*pm, *p, *d) - line_distance(*pm, *q, *e)).abs() < TOL
                                && line_distance(*pm, *p, *d) < line_distance(*q, *p, *d)
                        }
                        _ => false,
                    };
                    if mid {
                        self.relate(ConstraintKind::MIDPOINT, vec![a, b, m], 0.0, Vec::new(), Group::Triple);
                    }
                }
                if let (Design::Point(p), Design::Point(q)) = (&da, &db) {
                    for &circle in simple {
                        let Some(Design::Circle { center, radius }) = self.design.get(&circle) else {
                            continue;
                        };
                        let on = |x: Vec2| (distance(x, *center) - radius).abs() < TOL;
                        if *radius > 1e-3 && on(*p) && on(*q) && distance(*p, *q) > 1e-3 {
                            let angle = angle_between(sub(*p, *center), sub(*q, *center));
                            let value = radius * angle;
                            self.relate(
                                ConstraintKind::ARC_LENGTH,
                                vec![a, b, circle],
                                value,
                                Vec::new(),
                                Group::Triple,
                            );
                        }
                    }
                }
            }
        }
    }

    /// Return the relations that do not hold in the design, for the inconsistent variant: one to three random
    /// permitted pairs with a logical type, or a dimension with a changed value.
    fn wrong(&mut self) -> Vec<Relation> {
        let geometry: Vec<u32> = self
            .design
            .iter()
            .filter(|(_, d)| !matches!(d, Design::Other))
            .map(|(id, _)| *id)
            .collect();
        let logical = [
            ConstraintKind::PARALLEL,
            ConstraintKind::PERPENDICULAR,
            ConstraintKind::COINCIDENT,
            ConstraintKind::TANGENT,
            ConstraintKind::CONCENTRIC,
            ConstraintKind::EQUAL_RADIUS,
        ];
        let mut out = Vec::new();
        let count = self.api.rng.between(1, 3);
        for _ in 0..40 {
            if out.len() >= count {
                break;
            }
            let (Some(a), Some(b)) = (self.api.pick(&geometry), self.api.pick(&geometry)) else {
                break;
            };
            let kind = logical[self.api.rng.below(logical.len())];
            if a == b || !permitted(&self.facts, kind, &[a, b]) || self.holds(kind, a, b).is_some() {
                continue;
            }
            out.push(Relation {
                kind,
                geometry: vec![a, b],
                value: 0.0,
                helps: Vec::new(),
                multiplier: 0,
                group: Group::Logical,
            });
        }
        if let Some(index) = (!self.relations.is_empty()).then(|| self.api.rng.below(self.relations.len()))
            && self.relations[index].group == Group::Dimension
            && self.relations[index].value > 0.0
        {
            let mut changed = self.relations[index].clone();
            changed.value *= self.api.rng.range(1.2, 1.5);
            out.push(changed);
        }
        out
    }

    /// Return the network: the relations of the motifs with a high chance, then random relations by group and type
    /// until the count of the style, and the inconsistent relations of the variant. O(n²) in the candidates.
    fn choose(&mut self, factor: f64, inconsistent: bool) -> Vec<Relation> {
        let target = (factor * self.count as f64).round() as usize;
        let mut seen: BTreeSet<(i32, Vec<u32>)> = BTreeSet::new();
        let mut key = |relation: &Relation| {
            let mut ids = relation.geometry.clone();
            if relation.kind != ConstraintKind::EQUAL_DISTANCE && relation.geometry.len() == 2 {
                ids.sort_unstable();
            }
            seen.insert((relation.kind.0, ids))
        };
        let mut chosen = Vec::new();
        let mut rest = Vec::new();
        for relation in std::mem::take(&mut self.relations) {
            if relation.group == Group::Shape && self.api.rng.chance(0.85) {
                if key(&relation) {
                    chosen.push(relation);
                }
            } else {
                rest.push(relation);
            }
        }
        let groups = [
            (Group::Logical, 1.0),
            (Group::Equal, 1.3),
            (Group::Triple, 0.6),
            (Group::Dimension, 0.8),
            (Group::Shape, 0.3),
        ];
        while chosen.len() < target && !rest.is_empty() {
            let weights: Vec<f64> = groups
                .iter()
                .map(|(group, weight)| {
                    if rest.iter().any(|r| r.group == *group) {
                        *weight
                    } else {
                        0.0
                    }
                })
                .collect();
            let group = groups[self.api.rng.weighted(&weights)].0;
            // The second choice is a type, or in half of the choices a signature (the type and the sorted kinds of the
            // geometries), with the same chance for each: thus an equal distance of two lines and a circle has the
            // chance of an equal distance of four points, although the design has fewer of them.
            let by_kinds = self.api.rng.chance(0.5);
            let signature = |r: &Relation| {
                let mut kinds: Vec<i32> = if by_kinds {
                    r.geometry
                        .iter()
                        .map(|g| self.facts.get(g).map_or(-1, |f| f.kind.0))
                        .collect()
                } else {
                    Vec::new()
                };
                kinds.sort_unstable();
                (r.kind.0, kinds)
            };
            let mut signatures: Vec<(i32, Vec<i32>)> =
                rest.iter().filter(|r| r.group == group).map(signature).collect();
            signatures.sort_unstable();
            signatures.dedup();
            let chosen_signature = signatures.swap_remove(self.api.rng.below(signatures.len()));
            let indices: Vec<usize> = (0..rest.len())
                .filter(|&i| rest[i].group == group && signature(&rest[i]) == chosen_signature)
                .collect();
            let index = indices[self.api.rng.below(indices.len())];
            let relation = rest.swap_remove(index);
            if key(&relation) {
                chosen.push(relation);
            }
        }
        if inconsistent {
            self.relations = rest;
            let wrong = self.wrong();
            chosen.extend(wrong);
        }
        // A random sequence of the adds.
        for i in (1..chosen.len()).rev() {
            chosen.swap(i, self.api.rng.below(i + 1));
        }
        chosen
    }

    /// Add the dimension of a relation to the scenario, with no step, with the answers of the queries in some
    /// sessions. Return its id.
    fn dimension_of(&mut self, relation: &Relation) -> u32 {
        let kind = type_name(relation.kind);
        let id = self.api.dimension(&kind, relation.value, relation.geometry.clone());
        let angle = matches!(relation.kind, ConstraintKind::ANGLE | ConstraintKind::PATTERN_VALUE)
            && !(relation.kind == ConstraintKind::PATTERN_VALUE
                && self.facts.get(&relation.geometry[0]).map(|f| f.kind) == Some(GeometryKind::LINEAR_PATTERN));
        let valued = matches!(
            relation.kind,
            ConstraintKind::DISTANCE
                | ConstraintKind::ANGLE
                | ConstraintKind::RADIUS
                | ConstraintKind::MAJOR_RADIUS
                | ConstraintKind::MINOR_RADIUS
                | ConstraintKind::CURVE_LENGTH
                | ConstraintKind::ARC_LENGTH
                | ConstraintKind::PATTERN_VALUE
                | ConstraintKind::CONIC_RHO
        );
        if valued {
            self.values.insert(id, (relation.value, angle));
        }
        let rigid = self.queries && valued && self.api.rng.chance(0.25);
        let tangent = self.queries.then(|| {
            [
                "DCM_TAN_ALIGNMENT_CURRENT",
                "DCM_TAN_ALIGNMENT_FREE",
                "DCM_TAN_ALIGNMENT_EQUAL",
                "DCM_TAN_ALIGNMENT_OPPOSITE",
            ][self.api.rng.weighted(&[0.5, 0.3, 0.1, 0.1])]
        });
        let alignment = self.queries.then(|| {
            [
                "DCM_ALIGNMENT_CURRENT",
                "DCM_ALIGNMENT_NOT_SPECIFIED",
                "DCM_ALIGNMENT_ALIGN",
                "DCM_ALIGNMENT_ANTI_ALIGN",
            ][self.api.rng.weighted(&[0.5, 0.3, 0.1, 0.1])]
        });
        let symmetry = self.queries.then(|| {
            [
                "DCM_SYM_ALIGNMENT_CURRENT",
                "DCM_SYM_ALIGNMENT_NOT_SPECIFIED",
                "DCM_SYM_ALIGNMENT_ALIGN",
            ][self.api.rng.weighted(&[0.5, 0.3, 0.2])]
        });
        let spec = self.api.dimension_mut(id);
        spec.help_parameters.extend(relation.helps.iter().copied());
        if relation.multiplier != 0 {
            spec.multipliers = vec![relation.multiplier];
        }
        if rigid {
            spec.answers
                .insert("dimension_rigid".to_owned(), name("DCM_DIMENSION_RIGID"));
        }
        match relation.kind {
            ConstraintKind::TANGENT => {
                if let Some(answer) = tangent {
                    spec.answers.insert("tangent_alignment".to_owned(), name(answer));
                }
            }
            ConstraintKind::PARALLEL | ConstraintKind::PERPENDICULAR | ConstraintKind::COINCIDENT => {
                if let Some(answer) = alignment {
                    spec.answers.insert("dimension_alignment".to_owned(), name(answer));
                }
            }
            ConstraintKind::SYMMETRIC => {
                if let Some(answer) = symmetry {
                    spec.answers.insert("symmetry_alignment".to_owned(), name(answer));
                }
            }
            _ => {}
        }
        id
    }

    /// Add the steps of the model: the geometries, the moves into the sets, the fixes, and the network, all at once or
    /// interleaved with solves.
    fn build(&mut self, network: &[Relation]) {
        let dims: Vec<(u32, Vec<u32>)> = network
            .iter()
            .map(|relation| (self.dimension_of(relation), relation.geometry.clone()))
            .collect();
        let anchors: Vec<u32> = self
            .design
            .iter()
            .filter(|(id, d)| {
                matches!(d, Design::Point(_) | Design::Line { .. }) && !self.sets.iter().any(|(_, m)| m.contains(id))
            })
            .map(|(id, _)| *id)
            .collect();
        let least = usize::from(!self.api.rng.chance(0.15));
        let fixes = self.api.some(&anchors, least, 2);
        let incremental = self.api.rng.chance(0.45);
        let mut pending = dims;
        let mut moved: BTreeSet<u32> = BTreeSet::new();
        let order = self.order.clone();
        for (index, id) in order.iter().enumerate() {
            self.api.add_all(&[*id]);
            for (set, members) in self.sets.clone() {
                if moved.contains(&set)
                    || !self.api.live.contains(&set)
                    || members.iter().any(|m| !self.api.live.contains(m))
                {
                    continue;
                }
                moved.insert(set);
                for member in members {
                    self.api
                        .push(call("DCM_move_to_set", vec![Arg::Node(member), Arg::Node(set)]));
                }
            }
            if fixes.contains(id) {
                self.api.fix_all(&[*id]);
            }
            if incremental {
                let (ready, later): (Pending, Pending) = pending
                    .into_iter()
                    .partition(|(_, geometry)| geometry.iter().all(|g| self.api.live.contains(g)));
                pending = later;
                for (d, geometry) in ready {
                    if self.api.rng.chance(0.85) {
                        self.api.add_all(&[d]);
                    } else {
                        pending.push((d, geometry));
                    }
                }
                if index % 6 == 5 && self.api.rng.chance(0.4) {
                    self.api.solve();
                }
            }
        }
        if !incremental && self.api.rng.chance(0.3) {
            self.api.solve();
        }
        for (d, _) in pending {
            self.api.add_all(&[d]);
        }
        self.api.solve();
    }

    // The actions.

    /// A new value of a dimension in the system: a length times a factor near 1, an angle with a small change, or a
    /// singular value (zero, a tiny value, or an angle of 0, 90, or 180 degrees).
    fn new_value(&mut self) -> bool {
        let live: Vec<u32> = self
            .values
            .keys()
            .copied()
            .filter(|id| self.api.live.contains(id))
            .collect();
        let Some(id) = self.api.pick(&live) else {
            return false;
        };
        let (old, angle) = self.values[&id];
        let singular = self.api.rng.chance(0.3);
        let value = match (angle, singular) {
            (true, true) => [0.0, FRAC_PI_2, PI, 1e-6][self.api.rng.below(4)],
            (true, false) => (old + self.api.rng.range(-0.15, 0.15)).clamp(0.01, TAU - 0.01),
            (false, true) => [0.0, 1e-6, 1e-3, 2.0 * old][self.api.rng.below(4)],
            (false, false) => (old * self.api.rng.range(0.85, 1.2)).max(1e-3),
        };
        self.values.insert(id, (value, angle));
        self.api.push(Step::SetValue { id, value });
        true
    }

    /// One to four drags of a geometry in the system with `DCM_dynamic_evaluate`: moves, turns, or radius drags, with a
    /// solving mode of [`MODES`].
    fn drag(&mut self) -> bool {
        let geometry = self
            .api
            .live_where(|kind| kind.letter() == 'g' && !matches!(kind, Kind::Size | Kind::Pattern(_) | Kind::Set));
        let Some(id) = self.api.pick(&geometry) else {
            return false;
        };
        let mode = name(MODES[self.api.rng.below(MODES.len())]);
        let heading_deg = self.api.rng.range(0.0, 360.0);
        let circle = match self.design.get(&id) {
            Some(Design::Circle { radius, .. }) if self.api.rng.chance(0.4) => Some(*radius),
            _ => None,
        };
        let pivot = self.design.get(&id).and_then(Design::center);
        for k in 1..=self.api.rng.between(1, 4) {
            let option = name(if self.api.rng.chance(0.8) {
                "DCM_DRAG_POSSIBLE"
            } else {
                "DCM_DRAG_SPECIFIC"
            });
            let drag = if let Some(radius) = circle {
                Drag {
                    id,
                    transformation: name("DCM_DT_RADIUS"),
                    matrix: translation([0.0, 0.0]),
                    value: (radius * (1.0 - 0.3 * k as f64)).max(-0.1),
                }
            } else if let Some(c) = pivot.filter(|_| self.api.rng.chance(0.3)) {
                let a = self.api.rng.range(-0.3, 0.3);
                let (s, co) = (maths::sin(a), maths::cos(a));
                Drag {
                    id,
                    transformation: name("DCM_DT_GENERAL"),
                    matrix: [
                        [co, -s, c[0] - co * c[0] + s * c[1]],
                        [s, co, c[1] - s * c[0] - co * c[1]],
                        [0.0, 0.0, 1.0],
                    ],
                    value: 0.0,
                }
            } else {
                let step = scale(
                    unit_at(heading_deg + self.api.rng.range(-30.0, 30.0)),
                    self.api.rng.range(0.05, 1.0),
                );
                Drag {
                    id,
                    transformation: name("DCM_DT_TRANSLATION"),
                    matrix: translation([snap(step[0], 1e-3), snap(step[1], 1e-3)]),
                    value: 0.0,
                }
            };
            self.api.push(Step::DynamicEvaluate {
                drags: vec![drag],
                option,
                mode: mode.clone(),
            });
        }
        true
    }

    /// `DCM_undo_evaluation` to the previous or to the initial state, then a solve.
    fn undo(&mut self) -> bool {
        let mode = ["DCM_UNDO_TO_PREVIOUS", "DCM_UNDO_TO_INITIAL"][self.api.rng.below(2)];
        self.api.push(Step::UndoEvaluation { mode: name(mode) });
        self.api.solve();
        true
    }

    /// Erase a dimension, or a geometry that no node needs, then sometimes a solve and the add again.
    fn erase_again(&mut self) -> bool {
        let dimensions = self.api.live_where(|kind| matches!(kind, Kind::D | Kind::R));
        let geometry: Vec<u32> = self
            .api
            .live_where(|kind| kind.letter() == 'g' && !matches!(kind, Kind::Pattern(_) | Kind::Set))
            .into_iter()
            .filter(|g| !self.held.contains(g))
            .collect();
        let id = if self.api.rng.chance(0.8) {
            self.api.pick(&dimensions)
        } else {
            self.api.pick(&geometry)
        };
        let Some(id) = id else {
            return false;
        };
        self.api.push(Step::Erase { id });
        if self.api.rng.chance(0.7) {
            self.api.solve();
            let geometry_back = self.api.geometry_of(id).iter().all(|g| self.api.live.contains(g));
            if geometry_back {
                self.api.add_all(&[id]);
            }
        }
        true
    }

    /// `DCM_constraint_balance` or `DCM_degree_of_singularity`.
    fn balance(&mut self) -> bool {
        let step = if self.api.rng.chance(0.6) {
            Step::ConstraintBalance
        } else {
            Step::DegreeOfSingularity
        };
        self.api.push(step);
        true
    }

    /// `DCM_status_X` of one to five nodes.
    fn statuses(&mut self) -> bool {
        for _ in 0..self.api.rng.between(1, 5) {
            self.api.status();
        }
        true
    }

    /// `DCM_underdefined_status` of a geometry, or `DCM_underdefined_dof`.
    fn underdefined(&mut self) -> bool {
        let geometry = self
            .api
            .live_where(|kind| kind.letter() == 'g' && !matches!(kind, Kind::Size | Kind::Pattern(_)));
        let Some(id) = self.api.pick(&geometry) else {
            return false;
        };
        if self.api.rng.chance(0.5) {
            self.api.push(Step::UnderdefinedStatus { id: Some(id) });
        } else {
            self.api.push(call("DCM_underdefined_dof", vec![Arg::Node(id)]));
        }
        true
    }

    /// `DCM_help_parameters` of a d node with a help parameter. An r node does not get the call: the original reads it
    /// as a d node and crashes in `DCM2_internal_to_external_parameter_conversion` (seed 33 of the first version of
    /// the profile, a `DCM_EQUAL_DIRECTION` on one spline).
    fn help(&mut self) -> bool {
        let helped: Vec<u32> = self
            .api
            .scenario
            .dimensions
            .iter()
            .filter(|d| {
                self.api.live.contains(&d.id)
                    && !d.help_parameters.is_empty()
                    && self.api.kinds.get(&d.id) == Some(&Kind::D)
            })
            .map(|d| d.id)
            .collect();
        let Some(dimension) = self.api.pick(&helped) else {
            return false;
        };
        self.api.push(call("DCM_help_parameters", vec![Arg::Node(dimension)]));
        true
    }

    /// An enquiry of a curve: `DCM_enquire_spline` or `DCM_enquire_conic`, or `DCM_spline_evaluator`.
    fn enquiry(&mut self) -> bool {
        let curves = self.api.live_where(|kind| matches!(kind, Kind::Spline | Kind::Conic));
        let Some(geometry) = self.api.pick(&curves) else {
            return false;
        };
        let conic = self.api.kinds[&geometry] == Kind::Conic;
        let step = if !conic && self.api.rng.chance(0.4) {
            Step::SplineEvaluator {
                geometry,
                parameter: self.api.rng.range(0.0, 1.0),
                derivatives: self.api.rng.below(3) as i32,
                side: name("DCM_DS_LOWER"),
            }
        } else {
            Step::EnquireCurve { geometry, conic }
        };
        self.api.push(step);
        true
    }

    /// The actions of the session: 10 to 30 actions, with a solve after many of them. At the end, a solve, the
    /// journal, the debug transmit file, and a snapshot.
    fn actions(&mut self) {
        type Action = fn(&mut Matrix) -> bool;
        let all: [(Action, f64); 14] = [
            (
                |s| {
                    s.api.solve();
                    true
                },
                1.0,
            ),
            (Self::new_value, 3.0),
            (Self::drag, 3.0),
            (Self::undo, 0.8),
            (Self::erase_again, 1.5),
            (Self::statuses, 1.5),
            (Self::balance, 1.2),
            (|s| s.api.satisfied(), 0.8),
            (|s| s.api.measured(), 0.8),
            (Self::help, 0.5),
            (Self::underdefined, 0.8),
            (Self::enquiry, 0.6),
            (|s| s.api.move_geometry(), 0.5),
            (|s| s.api.walk(), 0.4),
        ];
        let weights: Vec<f64> = all.iter().map(|(_, weight)| *weight).collect();
        for _ in 0..self.api.rng.between(10, 30) {
            let (action, _) = all[self.api.rng.weighted(&weights)];
            if action(self) && self.api.rng.chance(0.4) {
                self.api.solve();
            }
        }
        self.api.solve();
        self.api.push(Step::Snapshot);
        let options = [1, 3, 5, 9, 17, 33, 65][self.api.rng.below(7)];
        let n = self.api.rng.below(3) as i32;
        self.api.push(Step::Journal { options, n });
        self.api.push(Step::ReEvaluate { flag: 1 });
        let n = [10, 3][self.api.rng.below(2)];
        let flush = self.api.rng.below(2) as i32;
        self.api.push(Step::DebugXmit { n, flush });
    }
}

/// Return a scenario with no node and no step, with the callbacks of the CAD profile.
fn empty(seed: u64) -> Scenario {
    Scenario {
        name: format!("matrix_{seed}"),
        description: String::new(),
        resolutions: None,
        profile: Profile::Oracle,
        callbacks: cad::CALLBACKS.iter().map(|c| (*c).to_owned()).collect(),
        geometry: Vec::new(),
        patterns: Vec::new(),
        dimensions: Vec::new(),
        variables: Vec::new(),
        parameters: Vec::new(),
        equations: Vec::new(),
        loops: Vec::new(),
        steps: Vec::new(),
        all_numerical: false,
        task_order: TaskOrder::Forward,
    }
}

/// Make the session of a seed of the profile `matrix`: the design of 15 to `size` geometries (at most 40), the dense
/// network, and the actions. O(n³) in the geometries.
pub(in crate::generate) fn make(seed: u64, size: usize) -> Scenario {
    let mut rng = Rng::new(seed ^ SALT);
    let most = size.clamp(MIN_MATRIX_GEOMETRIES, MAX_MATRIX_GEOMETRIES);
    let cap = rng.between(MIN_MATRIX_GEOMETRIES, most);
    let noise = [0.0, 1e-3, 0.02, 0.08][rng.weighted(&[0.25, 0.2, 0.35, 0.2])];
    let (style, factor) = match rng.weighted(&[0.25, 0.4, 0.35]) {
        0 => ("under-defined", rng.range(0.6, 1.0)),
        1 => ("well-defined", rng.range(1.2, 2.0)),
        _ => ("over-defined", rng.range(2.0, 3.2)),
    };
    let inconsistent = rng.chance(0.25);
    let queries = rng.chance(0.4);
    let mut matrix = Matrix {
        api: Api::new(seed ^ SALT, empty(seed)),
        design: BTreeMap::new(),
        facts: BTreeMap::new(),
        order: Vec::new(),
        relations: Vec::new(),
        sets: Vec::new(),
        held: BTreeSet::new(),
        values: BTreeMap::new(),
        count: 0,
        cap,
        noise,
        queries,
        motifs: Vec::new(),
    };
    matrix.api.rng = rng;
    matrix.api.register(&EXTRA_CALLBACKS);
    if queries {
        matrix.api.register(&QUERY_CALLBACKS);
    }
    matrix.api.scenario.all_numerical = matrix.api.rng.chance(0.1);
    if matrix.api.rng.chance(0.1) {
        let resolutions = [[1e-8, 1000.0], [1e-6, 100.0], [1e-10, 10_000.0]];
        matrix.api.scenario.resolutions = Some(resolutions[matrix.api.rng.below(resolutions.len())]);
    }
    matrix.motifs();
    matrix.densify();
    let network = matrix.choose(factor, inconsistent);
    matrix.build(&network);
    matrix.actions();
    let mut motifs = matrix.motifs.clone();
    motifs.sort_unstable();
    motifs.dedup();
    let mut scenario = matrix.api.scenario;
    scenario.name = format!("matrix_{seed}_{size}");
    scenario.description = format!(
        "A generated session of the profile matrix (dcm_oracle::generate::api::matrix, seed {seed}, size {size}): {} \
         geometries, {} constraints and dimensions, {style}{}, noise {noise}, the motifs {}, and actions.",
        matrix.count,
        network.len(),
        if inconsistent { ", inconsistent" } else { "" },
        motifs.join(", "),
    );
    scenario
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_same_seed_gives_the_same_session() {
        let first = make(7, 40);
        assert_eq!(first, make(7, 40));
        assert_ne!(first, make(8, 40));
        assert!(first.name.starts_with("matrix_7_40"));
        assert_eq!(generate_with(GeneratorProfile::Matrix, 7, 40), first);
        assert_eq!(GeneratorProfile::parse("matrix"), Some(GeneratorProfile::Matrix));
        assert_eq!(GeneratorProfile::Matrix.application(), Profile::Oracle);
    }

    /// The knots and the control points of a periodic spline give the curve of the design: the B-spline of the knots
    /// is the uniform periodic spline of the n points. Each generated periodic spline has n + 3 control points and
    /// n + 7 knots, as the original reads them.
    #[test]
    fn each_periodic_spline_has_the_counts_of_the_original_and_the_curve_of_the_design() {
        let ring = vec![[1.0, 0.0], [0.0, 1.5], [-1.0, 0.2], [0.1, -1.0], [0.8, -0.6]];
        let (knots, wrapped) = periodic_spline(&ring, 3);
        assert_eq!((knots.len(), wrapped.len()), (12, 8));
        for i in 0..40 {
            let u = f64::from(i) / 40.0;
            assert!(
                distance(de_boor(3, &knots, &wrapped, u), periodic(&ring, u)) < 1e-12,
                "u = {u}"
            );
        }
        let mut found = 0;
        for seed in 0..300 {
            for spec in &make(seed, 40).geometry {
                if let Shape::Spline(spline) = &spec.shape
                    && spline.periodic
                {
                    let cp_n = spline.control_points.len();
                    assert_eq!(spline.knots.len(), cp_n + 4, "the seed {seed}");
                    assert_eq!(
                        spline.control_points[cp_n - 3..],
                        spline.control_points[..3],
                        "the seed {seed}"
                    );
                    found += 1;
                }
            }
        }
        assert!(found > 5, "{found} periodic splines");
    }

    /// Each session is valid for the runner, each constraint and dimension is a permitted triple of the table, the
    /// sizes are in their range, and the sessions together have each geometry kind, each spline kind, each set kind,
    /// each constraint type of the list, the drags in each mode, and the variants.
    #[test]
    fn each_session_is_valid_and_permitted_and_the_sessions_vary() {
        let mut kinds = BTreeSet::new();
        let mut types = BTreeSet::new();
        let mut splines = BTreeSet::new();
        let mut modes = BTreeSet::new();
        let mut triples = BTreeSet::new();
        let (mut numerical, mut inconsistent, mut over, mut under) = (0, 0, 0, 0);
        for seed in 0..200 {
            let scenario = make(seed, 40);
            let parsed = crate::model::Model::from_scenario(&scenario)
                .unwrap_or_else(|error| panic!("the model of the seed {seed}: {error}"));
            crate::runner::validate_steps(&scenario, &parsed)
                .unwrap_or_else(|error| panic!("the steps of the seed {seed}: {error}"));
            let facts = facts_of(&scenario);
            let count = scenario.geometry.len();
            assert!(
                (MIN_MATRIX_GEOMETRIES..=MAX_MATRIX_GEOMETRIES + 12).contains(&count),
                "the seed {seed}: {count} geometries"
            );
            for spec in &scenario.dimensions {
                let EnumValue::Name(text) = &spec.d_type else {
                    panic!("the seed {seed}: the dimension {} has no type name", spec.id);
                };
                let kind = ConstraintKind::NAMED
                    .iter()
                    .find(|(_, n)| format!("DCM_{n}") == *text)
                    .map(|(k, _)| *k)
                    .unwrap_or_else(|| panic!("the seed {seed}: the type {text} is not known"));
                assert!(
                    permitted(&facts, kind, &spec.geometry),
                    "the seed {seed}: the table does not permit {text} on {:?}",
                    spec.geometry
                );
                types.insert(text.clone());
                let mut tuple: Vec<String> = spec.geometry.iter().map(|g| facts[g].kind.to_string()).collect();
                if spec.geometry.len() == 2 {
                    tuple.sort();
                }
                triples.insert(format!("{text} {}", tuple.join(" ")));
            }
            for spec in &scenario.patterns {
                kinds.insert(facts[&spec.id].kind.to_string());
            }
            for spec in &scenario.geometry {
                kinds.insert(facts[&spec.id].kind.to_string());
                if let Shape::Spline(spline) = &spec.shape {
                    let label = if spline.periodic {
                        "periodic".to_owned()
                    } else if !spline.interpolation.is_empty() {
                        "interpolating".to_owned()
                    } else if !spline.control_nodes.is_empty() {
                        "nodes".to_owned()
                    } else {
                        format!("{:?}", spline.rigidity)
                    };
                    splines.insert(label);
                }
            }
            for step in &scenario.steps {
                if let Step::DynamicEvaluate { mode, .. } = step {
                    modes.insert(format!("{mode:?}"));
                }
            }
            numerical += usize::from(scenario.all_numerical);
            inconsistent += usize::from(scenario.description.contains("inconsistent"));
            over += usize::from(scenario.description.contains("over-defined"));
            under += usize::from(scenario.description.contains("under-defined"));
        }
        for kind in [
            "POINT",
            "LINE",
            "CIRCLE",
            "ELLIPSE",
            "PARAMETRIC",
            "SPLINE",
            "CONIC",
            "SET",
            "SCALABLE_SET",
            "UNI_SCALABLE_SET",
            "BI_SCALABLE_SET",
            "OFFSET_ELLIPSE",
            "OFFSET_SPLINE",
            "OFFSET_PARAMETRIC",
            "OFFSET_CONIC",
            "LINEAR_PATTERN",
            "CIRCULAR_PATTERN",
        ] {
            assert!(kinds.contains(kind), "no geometry {kind}: {kinds:?}");
        }
        for kind in [
            "DCM_DISTANCE",
            "DCM_ANGLE",
            "DCM_CONCENTRIC",
            "DCM_RADIUS",
            "DCM_PARALLEL",
            "DCM_PERPENDICULAR",
            "DCM_COINCIDENT",
            "DCM_TANGENT",
            "DCM_SYMMETRIC",
            "DCM_MAJOR_RADIUS",
            "DCM_MINOR_RADIUS",
            "DCM_EQUAL_RADIUS",
            "DCM_EQUAL_DISTANCE",
            "DCM_MIDPOINT",
            "DCM_DEPENDENCE",
            "DCM_PATTERNED",
            "DCM_NORMAL",
            "DCM_EQUAL_DIRECTION",
            "DCM_EQUAL_CURVATURE",
            "DCM_EQUAL_FIRST_DERIVATIVE",
            "DCM_CURVE_LENGTH",
            "DCM_PATTERN_VALUE",
            "DCM_ARC_LENGTH",
            "DCM_LOCK_WHOLE",
            "DCM_LOCK_CENTRE",
            "DCM_LOCK_DIRECTION",
            "DCM_CONIC_RHO",
        ] {
            assert!(types.contains(kind), "no dimension {kind}: {types:?}");
        }
        assert_eq!(splines.len(), 6, "the spline kinds: {splines:?}");
        assert_eq!(modes.len(), MODES.len(), "the drag modes: {modes:?}");
        assert!(triples.len() > 120, "the permitted triples: {}", triples.len());
        assert!(numerical > 5, "the all-numerical sessions: {numerical}");
        assert!(
            inconsistent > 20 && over > 30 && under > 20,
            "{inconsistent} {over} {under}"
        );
    }

    #[test]
    fn the_size_bounds_the_design() {
        for seed in 0..20 {
            let small = make(seed, 15);
            assert!(small.geometry.len() <= 15 + 12, "{}", small.geometry.len());
            let large = make(seed, 400);
            assert_eq!(large.name, format!("matrix_{seed}_400"));
        }
    }

    #[test]
    fn the_curves_give_their_points_and_tangents() {
        let ellipse = Curve::Ellipse {
            center: [1.0, 2.0],
            axis: [1.0, 0.0],
            major: 2.0,
            minor: 1.0,
        };
        assert!(distance(ellipse.point(0.0), [3.0, 2.0]) < 1e-12);
        assert!(distance(ellipse.tangent(0.0), [0.0, 1.0]) < 1e-12);
        assert!(distance(ellipse.normal(0.0), [-1.0, 0.0]) < 1e-12);
        assert!((ellipse.length() - 9.688_448_2).abs() < 1e-2);
        let spline = Curve::Spline {
            degree: 2,
            knots: clamped(3, 2),
            points: vec![[0.0, 0.0], [1.0, 2.0], [2.0, 0.0]],
        };
        assert!(distance(spline.point(0.0), [0.0, 0.0]) < 1e-12);
        assert!(distance(spline.point(1.0), [2.0, 0.0]) < 1e-12);
        assert!(distance(spline.point(0.5), [1.0, 1.0]) < 1e-12);
        let conic = Curve::Conic {
            points: [[0.0, 0.0], [1.0, 2.0], [2.0, 0.0]],
            weight: 1.0,
        };
        assert!(distance(conic.point(0.5), [1.0, 1.0]) < 1e-12);
        let ring = Curve::Periodic {
            points: vec![[1.0, 0.0], [0.0, 1.0], [-1.0, 0.0], [0.0, -1.0]],
        };
        assert!(distance(ring.point(0.0), ring.point(1.0)) < 1e-12);
        let through = Curve::Through {
            points: vec![[0.0, 0.0], [1.0, 1.0], [2.0, 0.0], [3.0, 1.0]],
        };
        assert!(distance(through.point(1.0 / 3.0), [1.0, 1.0]) < 1e-12);
        let (t, gap) = ellipse.nearest([5.0, 2.0]);
        assert!(t.abs() < 1e-9 && (gap - 2.0).abs() < 1e-9);
        let offset = Curve::Offset {
            parent: Box::new(ellipse.clone()),
            distance: 0.5,
        };
        assert!(distance(offset.point(0.0), [2.5, 2.0]) < 1e-9);
        let mirror = Motion::Mirror {
            point: [0.0, 0.0],
            axis: [0.0, 1.0],
        };
        let Curve::Ellipse { center, axis, .. } = ellipse.moved(mirror) else {
            panic!("the image of an ellipse is an ellipse");
        };
        assert_eq!((center, axis), ([-1.0, 2.0], [-1.0, 0.0]));
    }

    #[test]
    fn the_relation_tests_find_the_relations_of_a_square() {
        let mut matrix = Matrix {
            api: Api::new(1, empty(1)),
            design: BTreeMap::new(),
            facts: BTreeMap::new(),
            order: Vec::new(),
            relations: Vec::new(),
            sets: Vec::new(),
            held: BTreeSet::new(),
            values: BTreeMap::new(),
            count: 0,
            cap: 40,
            noise: 0.0,
            queries: false,
            motifs: Vec::new(),
        };
        let p: Vec<u32> = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]]
            .iter()
            .map(|q| matrix.point(*q))
            .collect();
        let bottom = matrix.line([0.0, 0.0], [1.0, 0.0]);
        let top = matrix.line([0.0, 1.0], [-1.0, 0.0]);
        let diagonal = matrix.line([0.0, 0.0], [1.0, 1.0]);
        let circle = matrix.circle([0.5, 0.5], 0.5);
        let center = matrix.point([0.5, 0.5]);
        let ellipse = matrix.ellipse([0.5, 2.0], [1.0, 0.0], 2.0, 1.0);
        assert!(matrix.holds(ConstraintKind::PARALLEL, bottom, top).is_some());
        assert!(matrix.holds(ConstraintKind::COINCIDENT, p[1], bottom).is_some());
        assert!(matrix.holds(ConstraintKind::TANGENT, bottom, circle).is_some());
        assert!(matrix.holds(ConstraintKind::TANGENT, diagonal, circle).is_none());
        assert!(matrix.holds(ConstraintKind::NORMAL, diagonal, circle).is_some());
        assert!(matrix.holds(ConstraintKind::CONCENTRIC, center, circle).is_some());
        let (t, _) = matrix
            .holds(ConstraintKind::TANGENT, top, ellipse)
            .map(|(v, h)| (h[0].1, v))
            .expect("the top line touches the ellipse");
        assert!((t - 1.5 * PI).abs() < 1e-9, "{t}");
        assert_eq!(matrix.distance_of(bottom, top), Some(1.0));
        assert_eq!(matrix.distance_of(diagonal, top), None);
        matrix.densify();
        let has =
            |kind: ConstraintKind, ids: &[u32]| matrix.relations.iter().any(|r| r.kind == kind && r.geometry == ids);
        assert!(has(ConstraintKind::MIDPOINT, &[p[0], p[2], center]));
        assert!(has(ConstraintKind::SYMMETRIC, &[p[1], p[3], diagonal]));
        assert!(has(ConstraintKind::EQUAL_DISTANCE, &[p[0], p[1], p[0], p[3]]));
        assert!(has(ConstraintKind::RADIUS, &[circle]));
        assert!(
            matrix
                .relations
                .iter()
                .all(|r| permitted(&matrix.facts, r.kind, &r.geometry))
        );
    }

    #[test]
    fn the_table_permits_the_expected_triples() {
        let facts: BTreeMap<u32, Facts> = [
            (1, GeometryKind::POINT),
            (2, GeometryKind::LINE),
            (3, GeometryKind::CIRCLE),
            (4, GeometryKind::SPLINE),
            (5, GeometryKind::SET),
        ]
        .into_iter()
        .map(|(id, kind)| (id, Facts { id, kind, parent: id }))
        .collect();
        assert!(permitted(&facts, ConstraintKind::TANGENT, &[2, 3]));
        assert!(!permitted(&facts, ConstraintKind::TANGENT, &[1, 3]));
        assert!(permitted(&facts, ConstraintKind::LOCK_WHOLE, &[5]));
        assert!(!permitted(&facts, ConstraintKind::DISTANCE, &[1, 5]));
        assert!(permitted(&facts, ConstraintKind::EQUAL_DISTANCE, &[1, 2, 1, 3]));
        assert!(!permitted(&facts, ConstraintKind::DISTANCE, &[1, 9]));
        assert_eq!(type_name(ConstraintKind::EQUAL_DISTANCE), "DCM_EQUAL_DISTANCE");
        assert_eq!(public_types().count(), 40);
    }
}
