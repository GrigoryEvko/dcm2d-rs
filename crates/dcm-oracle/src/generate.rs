//! A seeded generator of random sketch models in the calls of COMSOL, for the differential test of the port (task
//! T.2).
//!
//! [`generate`] is a pure function from a seed and a size to a [`Scenario`]. The same seed and size give the same
//! scenario. The models copy the recorded COMSOL scenarios (`scenarios/x2_comsol_*.json`):
//!
//! - The profile `comsol_batch`, the five options of COMSOL, and the statuses that COMSOL asks for around each solve.
//! - The primitives of COMSOL with their nodes in the sequence of COMSOL. A line segment has two points and a line
//!   whose direction goes from the start to the end. A polygon shares its vertices and has a closing coincidence. A
//!   circular arc has a circle, two end points, a center point, and two radial lines. A full circle has a center, two
//!   axis lines, four quadrant points, and a frame line with a locked direction.
//! - The constraints and dimensions of COMSOL with their answers and help points: Position, Horizontal, Vertical,
//!   Coincident, Parallel, Perpendicular, Tangent, Concentric, Distance, Radius, Angle, equal lengths, EqualRadius, a
//!   midpoint, and Mirror (Symmetric).
//!
//! The generator first makes an exact design with grid values and snapped angles. Then it makes the drawn geometry:
//! the design with a small error, as a user draws it. Each constraint is a relation of the design, thus the drawn
//! geometry almost satisfies it. Each dimension value is a measurement of the design with a small change, as a user
//! types the value of the intended shape.
//!
//! The rank of the Jacobian of the constraints at the design (the private type `Rank`) gives the exact degrees of freedom. It selects
//! the constraints for an under-defined, a well-defined, or an over-defined model, and it rejects a constraint that the
//! other constraints imply or almost imply. After the first solves, a model can get new dimension values, edits of a
//! vertex, and erases.
//!
//! The module [`run`] plays a model on the original and on the port, classes the result, and makes the summary of
//! many models. The driver `examples/fuzz.rs` runs each model in a child process.

use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::{FRAC_PI_2, TAU};

use d3u::maths;

use serde::{Deserialize, Serialize};

use crate::scenario::{DimensionSpec, EnumValue, GeometrySpec, Profile, Scenario, Shape, Step};

pub mod api;
pub mod cad;
pub mod host;
pub mod run;
pub mod stubs;
pub mod wide;

/// The kind of session that the generator makes.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum GeneratorProfile {
    /// The calls of COMSOL in batch mode (refer to the module documentation)
    #[default]
    Comsol,
    /// The calls of a CAD sketcher (refer to [`cad`])
    Cad,
    /// The CAD sessions with more options, dimension types, and geometry types (refer to [`wide`])
    Wide,
    /// The CAD model, then calls of the functions of the interface that the other profiles do not call (refer to
    /// [`api`])
    Api,
    /// The CAD session of [`GeneratorProfile::Cad`], with the calls of the smaller C functions of task C.1ek at the end
    /// in place of the calls of task T.4 (refer to [`stubs`])
    Stubs,
    /// Sessions with inequalities of each kind that the original supports (refer to [`api::ineq`])
    Ineq,
    /// Dense sessions for the subsystems of the original that the other profiles do not reach (refer to
    /// [`api::feat`])
    Feat,
    /// Sessions of the PGM interface: loop dimensions, the profile manager, and the slots of the interface (refer to
    /// [`api::pgm`])
    Pgm,
    /// Dense constraint networks over all geometry kinds, for the rare branches of the graph rules (refer to
    /// [`api::matrix`])
    Matrix,
}

impl GeneratorProfile {
    /// The profiles, in the sequence of their names.
    pub const ALL: [Self; 9] = [
        Self::Comsol,
        Self::Cad,
        Self::Wide,
        Self::Api,
        Self::Stubs,
        Self::Ineq,
        Self::Feat,
        Self::Pgm,
        Self::Matrix,
    ];

    /// Return the name of the profile, as the JSON and the driver give it.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Comsol => "comsol",
            Self::Cad => "cad",
            Self::Wide => "wide",
            Self::Api => "api",
            Self::Stubs => "stubs",
            Self::Ineq => "ineq",
            Self::Feat => "feat",
            Self::Pgm => "pgm",
            Self::Matrix => "matrix",
        }
    }

    /// Return `true` for a profile that makes the sessions of a CAD sketcher: [`Self::Cad`], [`Self::Wide`], and
    /// [`Self::Stubs`].
    #[must_use]
    pub const fn is_cad(self) -> bool {
        matches!(self, Self::Cad | Self::Wide | Self::Stubs)
    }

    /// Return the profile of a name, or `None` for a name that is not known.
    #[must_use]
    pub fn parse(text: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|profile| profile.name() == text)
    }

    /// Return the application profile of the scenarios of this profile.
    #[must_use]
    pub const fn application(self) -> Profile {
        match self {
            Self::Comsol => Profile::ComsolBatch,
            Self::Cad | Self::Wide | Self::Api | Self::Stubs | Self::Ineq | Self::Feat | Self::Pgm | Self::Matrix => {
                Profile::Oracle
            }
        }
    }
}

/// The minimum number of geometries of a model.
pub const MIN_GEOMETRIES: usize = 3;

/// The maximum number of geometries of a model.
pub const MAX_GEOMETRIES: usize = 30;

/// The tolerance of the relations of the design.
const EPS: f64 = 1e-7;

/// The id of the frame in the classes of directions and sizes: a constraint that fixes a direction or a size joins
/// the class of the frame. No node has this id.
const FRAME: u32 = 0;

/// The answer of a distance, a radius, or a user angle.
const NON_RIGID: (&str, &str) = ("dimension_rigid", "DCM_DIMENSION_NON_RIGID");

/// The answer of the two angles of the frame of a full circle.
const RIGID: (&str, &str) = ("dimension_rigid", "DCM_DIMENSION_RIGID");

/// The answer of a parallel, a perpendicular, and the coincidence of a helper line.
const NOT_SPECIFIED: (&str, &str) = ("dimension_alignment", "DCM_ALIGNMENT_NOT_SPECIFIED");

/// The answer of a tangent.
const FREE_TANGENT: (&str, &str) = ("tangent_alignment", "DCM_TAN_ALIGNMENT_FREE");

/// SplitMix64: a small random number generator with a 64-bit state. The same seed gives the same sequence on each
/// platform.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Rng {
    /// The state
    state: u64,
}

impl Rng {
    /// Make a generator from a seed.
    #[must_use]
    pub const fn new(seed: u64) -> Self {
        Self { state: seed }
    }

    /// Return the next 64 random bits.
    pub fn next_u64(&mut self) -> u64 {
        self.state = self.state.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.state;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }

    /// Return a value in [0, 1) with 53 random bits.
    pub fn unit(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1_u64 << 53) as f64
    }

    /// Return a value in [`low`, `high`).
    pub fn range(&mut self, low: f64, high: f64) -> f64 {
        low + (high - low) * self.unit()
    }

    /// Return an index in [0, `n`). The result is 0 if `n` is 0.
    pub fn below(&mut self, n: usize) -> usize {
        ((u128::from(self.next_u64()) * n as u128) >> 64) as usize
    }

    /// Return an integer in [`low`, `high`], or `low` if `high` is less than `low`.
    pub fn between(&mut self, low: usize, high: usize) -> usize {
        low + self.below(high.saturating_sub(low) + 1)
    }

    /// Return `true` with the probability `p`.
    pub fn chance(&mut self, p: f64) -> bool {
        self.unit() < p
    }

    /// Return an index with a probability in relation to its weight. The result is 0 if no weight is positive. O(n) in
    /// the weights.
    pub fn weighted(&mut self, weights: &[f64]) -> usize {
        let total: f64 = weights.iter().filter(|w| **w > 0.0).sum();
        if total <= 0.0 {
            return 0;
        }
        let mut x = self.unit() * total;
        for (index, weight) in weights.iter().enumerate() {
            if *weight <= 0.0 {
                continue;
            }
            if x < *weight {
                return index;
            }
            x -= weight;
        }
        weights.iter().rposition(|w| *w > 0.0).unwrap_or(0)
    }
}

/// A 2D vector or point.
type Vec2 = [f64; 2];

/// Return a + b.
fn add(a: Vec2, b: Vec2) -> Vec2 {
    [a[0] + b[0], a[1] + b[1]]
}

/// Return a − b.
fn sub(a: Vec2, b: Vec2) -> Vec2 {
    [a[0] - b[0], a[1] - b[1]]
}

/// Return k·a.
fn scale(a: Vec2, k: f64) -> Vec2 {
    [a[0] * k, a[1] * k]
}

/// Return the dot product of a and b.
fn dot(a: Vec2, b: Vec2) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}

/// Return the cross product a × b.
fn cross(a: Vec2, b: Vec2) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}

/// Return the length of a. The square root is correctly rounded on each platform.
fn norm(a: Vec2) -> f64 {
    maths::sqrt(dot(a, a))
}

/// Return the distance between a and b.
fn distance(a: Vec2, b: Vec2) -> f64 {
    norm(sub(a, b))
}

/// Return the middle of a and b.
fn middle(a: Vec2, b: Vec2) -> Vec2 {
    scale(add(a, b), 0.5)
}

/// Return the unit vector at an angle in degrees. The result is exact at the multiples of 90 degrees.
fn unit_at(degrees: f64) -> Vec2 {
    let d = degrees.rem_euclid(360.0);
    let near = |target: f64| (d - target).abs() < 1e-12;
    if near(0.0) || near(360.0) {
        [1.0, 0.0]
    } else if near(90.0) {
        [0.0, 1.0]
    } else if near(180.0) {
        [-1.0, 0.0]
    } else if near(270.0) {
        [0.0, -1.0]
    } else {
        direction_at(d.to_radians())
    }
}

/// Return the counterclockwise angle from the direction a to the direction b in radians, in [0, 2π).
fn angle_between(a: Vec2, b: Vec2) -> f64 {
    maths::atan2(cross(a, b), dot(a, b)).rem_euclid(TAU)
}

/// Return the angle of a vector in degrees, in [0, 360).
fn degrees_of(a: Vec2) -> f64 {
    angle_between([1.0, 0.0], a).to_degrees().rem_euclid(360.0)
}

/// Return the distance from p to the line through `point` with the direction `direction`.
fn line_distance(p: Vec2, point: Vec2, direction: Vec2) -> f64 {
    let length = norm(direction);
    if length == 0.0 {
        return distance(p, point);
    }
    cross(direction, sub(p, point)).abs() / length
}

/// Return the foot of the perpendicular from p to the line through `point` with the direction `direction`.
fn foot(p: Vec2, point: Vec2, direction: Vec2) -> Vec2 {
    let length2 = dot(direction, direction);
    if length2 == 0.0 {
        return point;
    }
    add(point, scale(direction, dot(sub(p, point), direction) / length2))
}

/// Return the mirror image of p in the line through `point` with the direction `direction`.
fn mirror(p: Vec2, point: Vec2, direction: Vec2) -> Vec2 {
    let f = foot(p, point, direction);
    sub(scale(f, 2.0), p)
}

/// Return x rounded to a multiple of `step`.
fn snap(x: f64, step: f64) -> f64 {
    (x / step).round() * step
}

/// Return `true` if the directions a and b are parallel or antiparallel.
fn parallel(a: Vec2, b: Vec2) -> bool {
    cross(a, b).abs() <= EPS * norm(a) * norm(b)
}

/// Return `true` if the directions a and b are perpendicular.
fn perpendicular(a: Vec2, b: Vec2) -> bool {
    dot(a, b).abs() <= EPS * norm(a) * norm(b)
}

/// Return the shape of a line from a to b, as COMSOL gives a segment: the point a and the direction b − a.
fn segment_line(a: Vec2, b: Vec2) -> Shape {
    Shape::Line {
        point: a,
        direction: sub(b, a),
    }
}

/// Return the unordered pair of two ids.
fn pair(a: u32, b: u32) -> (u32, u32) {
    if a < b { (a, b) } else { (b, a) }
}

/// Classes of ids that relations join, as a union-find with no path compression. O(n) for each operation in the
/// worst case, for n ids. The models are small.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
struct Classes {
    /// The parent of each id that is not the root of its class
    parent: BTreeMap<u32, u32>,
}

impl Classes {
    /// Return the root of the class of x. O(n).
    fn find(&self, x: u32) -> u32 {
        let mut root = x;
        while let Some(&parent) = self.parent.get(&root) {
            root = parent;
        }
        root
    }

    /// Join the classes of a and b. Return `false` if they are in the same class already. O(n).
    fn join(&mut self, a: u32, b: u32) -> bool {
        let (ra, rb) = (self.find(a), self.find(b));
        if ra == rb {
            return false;
        }
        self.parent.insert(ra, rb);
        true
    }

    /// Return `true` if a and b are in the same class. O(n).
    fn same(&self, a: u32, b: u32) -> bool {
        self.find(a) == self.find(b)
    }
}

/// The step of the central differences of [`Rank::rows`].
const STEP: f64 = 1e-6;

/// The smallest part of a normalised row, orthogonal to the rows before it, that makes it independent.
const INDEPENDENT: f64 = 1e-6;

/// The smallest orthogonal part of a normalised row of a new constraint in the strict phase. A constraint that is
/// almost implied makes a model that a small change of a value can make inconsistent. For example, a point at the
/// distance 3.3 from a line and at the distance 3.32 from a point on the line has no solution if the second value
/// changes by 3%.
const CONDITIONED: f64 = 0.1;

/// Return the unit direction at the angle `theta` in radians.
fn direction_at(theta: f64) -> Vec2 {
    [maths::cos(theta), maths::sin(theta)]
}

/// The kind of the parameters of a geometry in [`Rank`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Parameters {
    /// A point: x, y
    Point,
    /// A line: the x and y of a point on the line, and the angle θ of the direction
    Line,
    /// A circle: the x and y of the center, and the radius
    Circle,
    /// An ellipse: the x and y of the center, the angle θ of the major axis, the major radius, and the minor radius
    Ellipse,
    /// A pattern node: the value of the pattern
    Pattern,
    /// A node with no parameters in the rank, for example a spline that its control points give
    None,
}

/// The rank of the Jacobian of the constraints at the design, which gives the exact degrees of freedom of a model and
/// finds a constraint that other constraints imply.
///
/// A point has the parameters (x, y), a line (x, y, θ), and a circle (x, y, r). The point of a line can move along the
/// line with no change of the line: one gauge freedom for each line. Thus the degrees of freedom are the number of
/// parameters, minus the number of lines, minus the rank. Each constraint gives its rows of the Jacobian by central
/// differences of its residuals at the design. A row is independent if its part that is orthogonal to the rows before
/// it is not small.
#[derive(Clone, Debug, Default, PartialEq)]
struct Rank {
    /// The design values of the parameters
    params: Vec<f64>,
    /// The first parameter and the kind of the parameters of each geometry
    offsets: BTreeMap<u32, (usize, Parameters)>,
    /// The number of lines
    gauges: usize,
    /// An orthonormal basis of the rows
    basis: Vec<Vec<f64>>,
    /// The line and the multiplier of each pattern node, for the residual of its `DCM_PATTERNED` dimension
    patterns: BTreeMap<u32, (u32, f64)>,
}

impl Rank {
    /// Add the parameters of a geometry at its exact shape.
    fn add_geometry(&mut self, id: u32, shape: &Shape) {
        let offset = self.params.len();
        let kind = match shape {
            Shape::Point(p) => {
                self.params.extend_from_slice(p);
                Parameters::Point
            }
            Shape::Line { point, direction } => {
                self.params
                    .extend_from_slice(&[point[0], point[1], angle_between([1.0, 0.0], *direction)]);
                self.gauges += 1;
                Parameters::Line
            }
            Shape::Circle { center, radius } => {
                self.params.extend_from_slice(&[center[0], center[1], *radius]);
                Parameters::Circle
            }
            Shape::Ellipse {
                center,
                direction,
                major_radius,
                minor_radius,
            } => {
                let theta = angle_between([1.0, 0.0], *direction);
                self.params
                    .extend_from_slice(&[center[0], center[1], theta, *major_radius, *minor_radius]);
                Parameters::Ellipse
            }
            // A parametric curve, an offset curve, a conic, a set, and a size have no parameters of the rank, as a
            // spline. The generator makes no parametric curve, no offset curve, and no conic. The sets of the profile
            // `wide` have no members, and its sizes are free values.
            Shape::Spline(_)
            | Shape::Parametric(_)
            | Shape::Offset(_)
            | Shape::Conic(_)
            | Shape::Set(_)
            | Shape::Size(_) => return,
        };
        self.offsets.insert(id, (offset, kind));
    }

    /// Add the parameter of a pattern node: the value of the pattern at the design. `line` gives the direction of the
    /// pattern, and the multiplier is the multiplier of the one `DCM_PATTERNED` dimension of the node.
    fn add_pattern(&mut self, id: u32, value: f64, line: u32, multiplier: f64) {
        self.offsets.insert(id, (self.params.len(), Parameters::Pattern));
        self.params.push(value);
        self.patterns.insert(id, (line, multiplier));
    }

    /// Return the degrees of freedom.
    fn dof(&self) -> i64 {
        self.params.len() as i64 - self.gauges as i64 - self.basis.len() as i64
    }

    /// Return the first parameter, the number of parameters, and the kind of a geometry. A node that the rank does
    /// not know has no parameters.
    fn of(&self, id: u32) -> (usize, usize, Parameters) {
        let (offset, kind) = self.offsets.get(&id).copied().unwrap_or((0, Parameters::None));
        let count = match kind {
            Parameters::Point => 2,
            Parameters::Line | Parameters::Circle => 3,
            Parameters::Ellipse => 5,
            Parameters::Pattern => 1,
            Parameters::None => 0,
        };
        (offset, count, kind)
    }

    /// Return the rows that fix a geometry: the unit rows of its parameters. A fixed line gets the row of its angle and
    /// the row of a move along its normal, because a move along the line is its gauge freedom. O(p).
    fn fix_rows(&self, id: u32) -> Vec<Vec<f64>> {
        let (offset, _, kind) = self.of(id);
        if kind != Parameters::Line {
            return self.unit_rows(id, 0);
        }
        let mut rows = self.unit_rows(id, 2);
        let along = direction_at(self.params[offset + 2]);
        let mut normal = vec![0.0; self.params.len()];
        normal[offset] = -along[1];
        normal[offset + 1] = along[0];
        rows.push(normal);
        rows
    }

    /// Return a row with the coefficients `values` on the first parameters of the geometry `id`. O(p).
    fn row_on(&self, id: u32, values: &[f64]) -> Vec<f64> {
        let (offset, count, _) = self.of(id);
        let mut row = vec![0.0; self.params.len()];
        for (j, value) in values.iter().take(count).enumerate() {
            row[offset + j] = *value;
        }
        row
    }

    /// Return the residuals of a constraint for the parameter values `x`. An angle uses the value `angle`, and the
    /// internal relation `GEN_RATIO` (the length of the first two points, minus `angle` times the length of the last
    /// two points) uses it as the ratio. The internal relation `GEN_DIRECTED` is the projection of the vector from the
    /// first point to the second point on the direction at the angle `angle`, and `GEN_ARC` is the length of the arc
    /// of the circle from the first point to the second point. A type or a combination of geometries that the
    /// generator does not make, or a node with no parameters, gives no residual.
    fn residuals(&self, x: &[f64], kind: &str, geometry: &[u32], angle: f64) -> Vec<f64> {
        let point = |id: u32| {
            let (o, ..) = self.of(id);
            [x[o], x[o + 1]]
        };
        let line = |id: u32| {
            let (o, ..) = self.of(id);
            ([x[o], x[o + 1]], direction_at(x[o + 2]))
        };
        let radius = |id: u32| x[self.of(id).0 + 2];
        let kinds: Vec<Parameters> = geometry.iter().map(|g| self.of(*g).2).collect();
        if kinds.contains(&Parameters::None) {
            return Vec::new();
        }
        let on_line = |p: Vec2, (q, d): (Vec2, Vec2)| cross(d, sub(p, q));
        use Parameters::{Circle, Ellipse, Line, Pattern, Point};
        match (kind, kinds.as_slice()) {
            ("DCM_COINCIDENT", [Point, Ellipse]) => {
                let (o, ..) = self.of(geometry[1]);
                let d = sub(point(geometry[0]), [x[o], x[o + 1]]);
                let u = direction_at(x[o + 2]);
                let (along, across) = (dot(d, u) / x[o + 3], cross(u, d) / x[o + 4]);
                vec![along * along + across * across - 1.0]
            }
            ("DCM_MAJOR_RADIUS", [Ellipse]) => vec![x[self.of(geometry[0]).0 + 3]],
            ("DCM_MINOR_RADIUS", [Ellipse]) => vec![x[self.of(geometry[0]).0 + 4]],
            ("DCM_PATTERN_VALUE", [Pattern]) => vec![x[self.of(geometry[0]).0]],
            ("DCM_PATTERNED", [Point, Point, Pattern]) => {
                let Some(&(line, multiplier)) = self.patterns.get(&geometry[2]) else {
                    return Vec::new();
                };
                let step = scale(
                    direction_at(x[self.of(line).0 + 2]),
                    multiplier * x[self.of(geometry[2]).0],
                );
                let d = sub(sub(point(geometry[1]), point(geometry[0])), step);
                vec![d[0], d[1]]
            }
            ("GEN_RATIO", [Point, Point, Point, Point]) => vec![
                distance(point(geometry[0]), point(geometry[1]))
                    - angle * distance(point(geometry[2]), point(geometry[3])),
            ],
            ("DCM_COINCIDENT" | "DCM_CONCENTRIC", [Line, Line]) => {
                let ((p1, d1), (p2, d2)) = (line(geometry[0]), line(geometry[1]));
                vec![cross(d1, d2), on_line(p2, (p1, d1))]
            }
            ("DCM_COINCIDENT", [Point, Line] | [Line, Point]) => {
                let (p, l) = if kinds[0] == Point {
                    (geometry[0], geometry[1])
                } else {
                    (geometry[1], geometry[0])
                };
                vec![on_line(point(p), line(l))]
            }
            ("DCM_COINCIDENT", [Point, Circle] | [Circle, Point]) => {
                let (p, c) = if kinds[0] == Point {
                    (geometry[0], geometry[1])
                } else {
                    (geometry[1], geometry[0])
                };
                vec![distance(point(p), point(c)) - radius(c)]
            }
            ("DCM_COINCIDENT" | "DCM_CONCENTRIC", [_, _]) => {
                let d = sub(point(geometry[0]), point(geometry[1]));
                vec![d[0], d[1]]
            }
            ("DCM_PARALLEL", _) => vec![cross(line(geometry[0]).1, line(geometry[1]).1)],
            ("DCM_PERPENDICULAR", _) => vec![dot(line(geometry[0]).1, line(geometry[1]).1)],
            ("DCM_ANGLE", _) => {
                let (d1, d2) = (line(geometry[0]).1, line(geometry[1]).1);
                let (sin, cos) = (direction_at(angle)[1], direction_at(angle)[0]);
                vec![cross(d1, d2) * cos - dot(d1, d2) * sin]
            }
            ("DCM_TANGENT", [Line, Circle]) => {
                vec![on_line(point(geometry[1]), line(geometry[0])).abs() - radius(geometry[1])]
            }
            ("DCM_TANGENT", [Circle, Circle]) => {
                let gap = distance(point(geometry[0]), point(geometry[1]));
                let (r1, r2) = (radius(geometry[0]), radius(geometry[1]));
                if (gap - r1 - r2).abs() <= (gap - (r1 - r2).abs()).abs() {
                    vec![gap - r1 - r2]
                } else {
                    vec![gap - (r1 - r2).abs()]
                }
            }
            ("DCM_DISTANCE", [Point, Point]) => vec![distance(point(geometry[0]), point(geometry[1]))],
            ("DCM_DISTANCE", [Point, Line]) => vec![on_line(point(geometry[0]), line(geometry[1])).abs()],
            ("DCM_DISTANCE", [Point, Circle]) => {
                vec![(distance(point(geometry[0]), point(geometry[1])) - radius(geometry[1])).abs()]
            }
            ("DCM_RADIUS", _) => vec![radius(geometry[0])],
            ("DCM_EQUAL_RADIUS", _) => vec![radius(geometry[0]) - radius(geometry[1])],
            ("DCM_EQUAL_DISTANCE", _) => vec![
                distance(point(geometry[0]), point(geometry[1])) - distance(point(geometry[2]), point(geometry[3])),
            ],
            ("DCM_SYMMETRIC", [Point, Point, Line]) => {
                let (a, b) = (point(geometry[0]), point(geometry[1]));
                let axis = line(geometry[2]);
                vec![on_line(middle(a, b), axis), dot(sub(b, a), axis.1)]
            }
            ("DCM_SYMMETRIC", [Line, Line, Line]) => {
                let ((p1, d1), (p2, d2), (pa, da)) = (line(geometry[0]), line(geometry[1]), line(geometry[2]));
                let image = sub(scale(da, 2.0 * dot(d1, da)), d1);
                vec![cross(image, d2), on_line(mirror(p1, pa, da), (p2, d2))]
            }
            ("DCM_MIDPOINT", _) => {
                let d = sub(point(geometry[2]), middle(point(geometry[0]), point(geometry[1])));
                vec![d[0], d[1]]
            }
            ("DCM_LOCK_DIRECTION", _) => vec![x[self.of(geometry[0]).0 + 2]],
            ("GEN_DIRECTED", [Point, Point]) => {
                vec![dot(sub(point(geometry[1]), point(geometry[0])), direction_at(angle))]
            }
            ("GEN_ARC", [Point, Point, Circle]) => {
                let c = point(geometry[2]);
                let (a, b) = (sub(point(geometry[0]), c), sub(point(geometry[1]), c));
                vec![radius(geometry[2]) * maths::atan2(cross(a, b), dot(a, b))]
            }
            _ => Vec::new(),
        }
    }

    /// Return the rows of the Jacobian of a constraint at the design, by central differences. An angle uses its
    /// value at the design, not the dimension value. O(p) in the parameters of the model.
    fn rows(&self, kind: &str, geometry: &[u32]) -> Vec<Vec<f64>> {
        let angle = if kind == "DCM_ANGLE" {
            let (a, b) = (self.of(geometry[0]).0, self.of(geometry[1]).0);
            angle_between(direction_at(self.params[a + 2]), direction_at(self.params[b + 2]))
        } else {
            0.0
        };
        self.rows_with(kind, geometry, angle)
    }

    /// Return the rows of the Jacobian of a constraint at the design for the angle or the ratio `angle` of
    /// [`Rank::residuals`], by central differences. O(p) in the parameters of the model.
    fn rows_with(&self, kind: &str, geometry: &[u32], angle: f64) -> Vec<Vec<f64>> {
        let count = self.residuals(&self.params, kind, geometry, angle).len();
        let mut rows = vec![vec![0.0; self.params.len()]; count];
        let mut x = self.params.clone();
        let mut seen = BTreeSet::new();
        for &g in geometry {
            if !seen.insert(g) {
                continue;
            }
            let (offset, n, _) = self.of(g);
            for j in offset..offset + n {
                let keep = x[j];
                x[j] = keep + STEP;
                let up = self.residuals(&x, kind, geometry, angle);
                x[j] = keep - STEP;
                let down = self.residuals(&x, kind, geometry, angle);
                x[j] = keep;
                for (row, (u, d)) in rows.iter_mut().zip(up.iter().zip(&down)) {
                    row[j] = (u - d) / (2.0 * STEP);
                }
            }
        }
        rows
    }

    /// Return the unit rows of the parameters of a geometry, from the parameter `from` of the geometry. O(p).
    fn unit_rows(&self, id: u32, from: usize) -> Vec<Vec<f64>> {
        let (offset, n, _) = self.of(id);
        (offset + from..offset + n)
            .map(|j| {
                let mut row = vec![0.0; self.params.len()];
                row[j] = 1.0;
                row
            })
            .collect()
    }

    /// Return the part of `row` that is orthogonal to the rows of the basis and of `extra`, normalised, or `None` if
    /// the length of that part is `tolerance` or less. Two passes of the Gram-Schmidt process. O(r·p) for r rows and p
    /// parameters.
    fn reduce(&self, row: &[f64], extra: &[Vec<f64>], tolerance: f64) -> Option<Vec<f64>> {
        let length = norm_of(row);
        if length < 1e-12 {
            return None;
        }
        let mut v: Vec<f64> = row.iter().map(|x| x / length).collect();
        for _ in 0..2 {
            for b in self.basis.iter().chain(extra) {
                let projection: f64 = v.iter().zip(b).map(|(x, y)| x * y).sum();
                for (x, y) in v.iter_mut().zip(b) {
                    *x -= projection * y;
                }
            }
        }
        let rest = norm_of(&v);
        (rest > tolerance).then(|| v.iter().map(|x| x / rest).collect())
    }

    /// Return the number of the rows that are independent of the basis and of each other, with the tolerance of
    /// [`Rank::reduce`]. O(r²·p).
    fn independent(&self, rows: &[Vec<f64>], tolerance: f64) -> usize {
        let mut extra = Vec::new();
        for row in rows {
            if let Some(v) = self.reduce(row, &extra, tolerance) {
                extra.push(v);
            }
        }
        extra.len()
    }

    /// Add the independent rows to the basis. O(r²·p).
    fn commit(&mut self, rows: &[Vec<f64>]) {
        for row in rows {
            if let Some(v) = self.reduce(row, &[], INDEPENDENT) {
                self.basis.push(v);
            }
        }
    }
}

/// Return the length of a vector of any dimension. O(n) in the values.
fn norm_of(v: &[f64]) -> f64 {
    maths::sqrt(v.iter().map(|x| x * x).sum::<f64>())
}

/// A line segment of COMSOL: the line and its two end points.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Segment {
    /// The id of the line
    line: u32,
    /// The id of the start point
    start: u32,
    /// The id of the end point
    end: u32,
}

/// A circle of COMSOL: a full circle or the circle of an arc, with its center point.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Round {
    /// The id of the circle
    circle: u32,
    /// The id of the center point
    center: u32,
}

/// The nodes of one constraint feature, for an erase event.
#[derive(Clone, Debug, PartialEq, Eq)]
struct Record {
    /// The helper geometry of the feature. An erase of it erases the dimensions of the feature
    helper: Option<u32>,
    /// The dimensions of the feature
    dimensions: Vec<u32>,
}

/// A constraint feature of COMSOL on the design. The indexes are into the segments and the rounds of the sketch.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Feature {
    /// Position: a fixed point and a coincidence with the point
    Position(u32),
    /// Horizontal: a helper line with a locked direction, coincident with and parallel to the segment
    Horizontal(usize),
    /// Vertical: as Horizontal, with a vertical helper line
    Vertical(usize),
    /// Coincident: two points at the same place of the design
    CoincidentPoints(u32, u32),
    /// Coincident: a point on the line of a segment
    PointOnLine(u32, usize),
    /// Coincident: a point on a circle, with a help point on the circle
    PointOnCircle(u32, usize),
    /// Concentric: a point at the center of a circle
    ConcentricPoint(u32, usize),
    /// Concentric: two circles with the same center
    ConcentricCircles(usize, usize),
    /// Parallel: two segments
    Parallel(usize, usize),
    /// Perpendicular: two segments
    Perpendicular(usize, usize),
    /// TangentConstraint: a segment and a circle, with a help point on the circle
    TangentLine(usize, usize),
    /// TangentConstraint: two circles, with a help point on each
    TangentCircles(usize, usize),
    /// EqualDistance: two segments with the same length
    EqualLength(usize, usize),
    /// EqualRadius: two circles with the same radius
    EqualRadius(usize, usize),
    /// A midpoint: a new point on the segment with an equal distance to its ends, or a `DCM_MIDPOINT`
    Midpoint(usize),
    /// Mirror: a copy of the first segment about the line of the second, with Symmetric constraints
    Mirror(usize, usize),
    /// Distance: the length of a segment
    Length(usize),
    /// Distance: two points
    Distance(u32, u32),
    /// Distance: a point and the line of a segment
    PointLineDistance(u32, usize),
    /// Distance: a point and a circle, with a help point on the circle
    PointCircleDistance(u32, usize),
    /// Radius: a circle
    Radius(usize),
    /// Angle: two segments
    Angle(usize, usize),
    /// A feature of the CAD profile only
    Cad(cad::CadFeature),
    /// A feature of the profile `wide` only
    Wide(wide::WideFeature),
}

/// How many constraints a model gets.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Style {
    /// The model keeps some degrees of freedom
    Under,
    /// The estimate of the degrees of freedom becomes zero
    Well,
    /// The model gets more constraints after the estimate becomes zero
    Over,
}

/// When the model gets a solve.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Builds {
    /// After the primitives and after each constraint feature, as in the journals of COMSOL model 1 and model 2
    EachFeature,
    /// After the primitives and after some constraint features
    Some,
    /// After all features, as in the journal of the parameter sketch of COMSOL
    Once,
}

/// The knobs of one model, which the seed selects.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Knobs {
    /// The maximum number of geometries
    cap: usize,
    /// The maximum error of a drawn coordinate
    noise: f64,
    /// The grid of the drawn coordinates, or `None` for no grid
    grid: Option<f64>,
    /// The number of constraints
    style: Style,
    /// When the model gets a solve
    builds: Builds,
    /// `true` for an exact model: the drawn geometry is the design, each value is an exact measurement, and the model
    /// has no events after the constraints
    exact: bool,
}

/// The state of the generator for one model.
struct Sketch {
    /// The random numbers
    rng: Rng,
    /// The knobs of the model
    knobs: Knobs,
    /// The next id
    next_id: u32,
    /// The geometries of the scenario, with the drawn shapes
    geometry: Vec<GeometrySpec>,
    /// The dimensions of the scenario
    dimensions: Vec<DimensionSpec>,
    /// The steps of the scenario
    steps: Vec<Step>,
    /// The exact shape of each geometry
    design: BTreeMap<u32, Shape>,
    /// The drawn shape of each geometry, which an edit event changes
    drawn: BTreeMap<u32, Shape>,
    /// The geometries in the system, in the sequence of their adds
    live_g: Vec<u32>,
    /// The dimensions in the system, in the sequence of their adds
    live_d: Vec<u32>,
    /// The segments
    segments: Vec<Segment>,
    /// The circles
    rounds: Vec<Round>,
    /// The points that a user can select
    points: Vec<u32>,
    /// The pairs of geometries with a coincidence or a concentric constraint
    bonded: BTreeSet<(u32, u32)>,
    /// The features that the model has, by kind and ids, for no duplicate
    used: BTreeSet<(u8, u32, u32)>,
    /// The classes of the points that coincidences join
    places: Classes,
    /// The classes of the segment lines that constraints on directions join
    angles: Classes,
    /// The classes of the segment lines that constraints on lengths join
    lengths: Classes,
    /// The classes of the circles that constraints on radii join
    radii: Classes,
    /// The constraint features, for the erase events
    records: Vec<Record>,
    /// The dimensions with a value: distances, radii, and user angles
    values: Vec<u32>,
    /// The number of fixed points
    fixed: usize,
    /// The rank of the constraints at the design
    rank: Rank,
    /// The number of solves
    solves: usize,
    /// The kind of session
    profile: GeneratorProfile,
    /// The nodes and the state of the CAD profile
    cad: cad::State,
    /// The nodes and the state of the profile `wide`
    wide: wide::State,
}

/// Return the kind of a feature as a number, for the set of used features.
const fn tag(feature: &Feature) -> u8 {
    match feature {
        Feature::Position(_) => 0,
        Feature::Horizontal(_) | Feature::Vertical(_) => 1,
        Feature::CoincidentPoints(..) => 2,
        Feature::PointOnLine(..) => 3,
        Feature::PointOnCircle(..) => 4,
        Feature::ConcentricPoint(..) => 5,
        Feature::ConcentricCircles(..) => 6,
        Feature::Parallel(..) | Feature::Perpendicular(..) => 7,
        Feature::TangentLine(..) => 8,
        Feature::TangentCircles(..) => 9,
        Feature::EqualLength(..) => 10,
        Feature::EqualRadius(..) => 11,
        Feature::Midpoint(_) => 12,
        Feature::Mirror(..) => 13,
        Feature::Length(_) => 14,
        Feature::Distance(..) => 15,
        Feature::PointLineDistance(..) => 16,
        Feature::PointCircleDistance(..) => 17,
        Feature::Radius(_) => 18,
        Feature::Angle(..) => 19,
        Feature::Cad(feature) => 20 + feature.tag(),
        Feature::Wide(feature) => 40 + feature.tag(),
    }
}

/// Add each feature of `items` to `list` with an equal part of the weight `total`. O(n) in the items.
fn group(list: &mut Vec<(Feature, f64)>, items: Vec<Feature>, total: f64) {
    if items.is_empty() || total <= 0.0 {
        return;
    }
    let weight = total / items.len() as f64;
    list.extend(items.into_iter().map(|feature| (feature, weight)));
}

impl Sketch {
    /// Make an empty sketch.
    fn new(rng: Rng, knobs: Knobs) -> Self {
        Self {
            rng,
            knobs,
            next_id: 1,
            geometry: Vec::new(),
            dimensions: Vec::new(),
            steps: Vec::new(),
            design: BTreeMap::new(),
            drawn: BTreeMap::new(),
            live_g: Vec::new(),
            live_d: Vec::new(),
            segments: Vec::new(),
            rounds: Vec::new(),
            points: Vec::new(),
            bonded: BTreeSet::new(),
            used: BTreeSet::new(),
            places: Classes::default(),
            angles: Classes::default(),
            lengths: Classes::default(),
            radii: Classes::default(),
            records: Vec::new(),
            values: Vec::new(),
            fixed: 0,
            rank: Rank::default(),
            solves: 0,
            profile: GeneratorProfile::Comsol,
            cad: cad::State::default(),
            wide: wide::State::default(),
        }
    }

    /// Return a new id.
    fn id(&mut self) -> u32 {
        let id = self.next_id;
        self.next_id += 1;
        id
    }

    /// The five options of COMSOL, in the sequence of its journals.
    fn options(&mut self) {
        for option in [
            "DCM_OP_USE_WORST_PARTIAL_STATUS_ON",
            "DCM_OP_CHAIN_SOLVING_ON",
            "DCM_OP_ABORT_ON",
        ] {
            self.steps.push(Step::SetOption {
                option: EnumValue::Name(option.to_owned()),
            });
        }
        for key in [17703, 10440] {
            self.steps.push(Step::SetOption2 { key, value: 0 });
        }
    }

    /// Add a geometry with its exact shape and its drawn shape. In the COMSOL profile, also ask for its status, as
    /// COMSOL does.
    fn geometry(&mut self, design: Shape, drawn: Shape) -> u32 {
        let id = self.id();
        self.geometry.push(GeometrySpec {
            id,
            shape: drawn.clone(),
            answers: BTreeMap::new(),
            values: BTreeMap::new(),
        });
        self.rank.add_geometry(id, &design);
        self.design.insert(id, design);
        self.drawn.insert(id, drawn);
        self.steps.push(Step::Add { id });
        if self.profile == GeneratorProfile::Comsol {
            self.steps.push(Step::Status { id });
        }
        self.live_g.push(id);
        id
    }

    /// Add a point that a user can select.
    fn point(&mut self, design: Vec2, drawn: Vec2) -> u32 {
        let id = self.geometry(Shape::Point(design), Shape::Point(drawn));
        self.points.push(id);
        id
    }

    /// Add a line from a to b, as COMSOL gives a segment.
    fn line(&mut self, design: (Vec2, Vec2), drawn: (Vec2, Vec2)) -> u32 {
        self.geometry(segment_line(design.0, design.1), segment_line(drawn.0, drawn.1))
    }

    /// Add a circle with a center and a radius.
    fn circle(&mut self, design: (Vec2, f64), drawn: (Vec2, f64)) -> u32 {
        self.geometry(
            Shape::Circle {
                center: design.0,
                radius: design.1,
            },
            Shape::Circle {
                center: drawn.0,
                radius: drawn.1,
            },
        )
    }

    /// Add a dimension or a constraint. A coincidence or a concentric constraint of two geometries bonds them, and a
    /// coincidence of two points joins their classes.
    fn dimension(
        &mut self,
        kind: &str,
        geometry: &[u32],
        value: f64,
        answers: &[(&str, &str)],
        help: &[(u32, Vec2)],
    ) -> u32 {
        let id = self.unranked(kind, geometry, value, answers, help);
        let rows = self.rank.rows(kind, geometry);
        self.rank.commit(&rows);
        id
    }

    /// Add a dimension or a constraint with no rows in the rank, for a dimension that a variable frees. A coincidence
    /// or a concentric constraint of two geometries bonds them, and a coincidence of two points joins their classes.
    fn unranked(
        &mut self,
        kind: &str,
        geometry: &[u32],
        value: f64,
        answers: &[(&str, &str)],
        help: &[(u32, Vec2)],
    ) -> u32 {
        let id = self.id();
        self.dimensions.push(DimensionSpec {
            id,
            d_type: EnumValue::Name(kind.to_owned()),
            value,
            geometry: geometry.to_vec(),
            answers: answers
                .iter()
                .map(|(name, answer)| ((*name).to_owned(), EnumValue::Name((*answer).to_owned())))
                .collect(),
            multipliers: Vec::new(),
            help_parameters: BTreeMap::new(),
            parameters: None,
            help_points: help.iter().copied().collect(),
            direction: None,
        });
        self.steps.push(Step::Add { id });
        self.live_d.push(id);
        if let [a, b] = geometry
            && matches!(kind, "DCM_COINCIDENT" | "DCM_CONCENTRIC")
        {
            self.bonded.insert(pair(*a, *b));
            if self.is_point(*a) && self.is_point(*b) {
                self.places.join(*a, *b);
            }
        }
        id
    }

    /// Add a coincidence of two geometries with no answer.
    fn coincident(&mut self, a: u32, b: u32) -> u32 {
        self.dimension("DCM_COINCIDENT", &[a, b], 0.0, &[], &[])
    }

    /// Return `true` if the geometry is a point.
    fn is_point(&self, id: u32) -> bool {
        matches!(self.design.get(&id), Some(Shape::Point(_)))
    }

    /// Return the exact position of a point.
    fn design_point(&self, id: u32) -> Vec2 {
        match self.design.get(&id) {
            Some(Shape::Point(p)) => *p,
            other => panic!("the geometry {id} is not a point: {other:?}"),
        }
    }

    /// Return the drawn position of a point.
    fn drawn_point(&self, id: u32) -> Vec2 {
        match self.drawn.get(&id) {
            Some(Shape::Point(p)) => *p,
            other => panic!("the geometry {id} is not a point: {other:?}"),
        }
    }

    /// Return the exact end points of a segment.
    fn design_segment(&self, s: usize) -> (Vec2, Vec2) {
        let segment = self.segments[s];
        (self.design_point(segment.start), self.design_point(segment.end))
    }

    /// Return the drawn end points of a segment.
    fn drawn_segment(&self, s: usize) -> (Vec2, Vec2) {
        let segment = self.segments[s];
        (self.drawn_point(segment.start), self.drawn_point(segment.end))
    }

    /// Return the exact center and radius of a circle.
    fn design_circle(&self, r: usize) -> (Vec2, f64) {
        match self.design.get(&self.rounds[r].circle) {
            Some(Shape::Circle { center, radius }) => (*center, *radius),
            other => panic!("the round {r} is not a circle: {other:?}"),
        }
    }

    /// Return the drawn center and radius of a circle.
    fn drawn_circle(&self, r: usize) -> (Vec2, f64) {
        match self.drawn.get(&self.rounds[r].circle) {
            Some(Shape::Circle { center, radius }) => (*center, *radius),
            other => panic!("the round {r} is not a circle: {other:?}"),
        }
    }

    /// Return a drawn position for an exact position: the position with an error, on the grid of the model.
    fn jitter(&mut self, p: Vec2) -> Vec2 {
        if self.knobs.exact {
            return p;
        }
        let noise = self.knobs.noise;
        let q = [
            p[0] + noise * self.rng.range(-1.0, 1.0),
            p[1] + noise * self.rng.range(-1.0, 1.0),
        ];
        match self.knobs.grid {
            Some(step) => [snap(q[0], step), snap(q[1], step)],
            None => q,
        }
    }

    /// Return a drawn radius for an exact radius. The result is not less than 0.05.
    fn jitter_radius(&mut self, r: f64) -> f64 {
        if self.knobs.exact {
            return r;
        }
        let s = r + self.knobs.noise * self.rng.range(-0.5, 0.5);
        let s = self.knobs.grid.map_or(s, |step| snap(s, step));
        if s < 0.05 { r } else { s }
    }

    /// Return the drawn end points of an exact segment from a to b. The drawn segment has a length of 0.05 or more.
    fn drawn_pair(&mut self, a: Vec2, b: Vec2) -> (Vec2, Vec2) {
        let da = self.jitter(a);
        let mut db = self.jitter(b);
        if distance(da, db) < 0.05 {
            db = add(da, sub(b, a));
        }
        (da, db)
    }

    /// Return a dimension value for a measured value, as a user types it: the value on a grid of `step`, the value
    /// with a change of 3% or less, or the measured value. The result is not less than `step`. A larger change makes
    /// many flat triangles of distances that no geometry satisfies.
    fn typed(&mut self, measured: f64, step: f64) -> f64 {
        if self.knobs.exact {
            return measured;
        }
        let step = if measured < 1.0 { step / 2.0 } else { step };
        let value = match self.rng.weighted(&[0.5, 0.3, 0.2]) {
            0 => snap(measured, step),
            1 => snap(measured * self.rng.range(0.97, 1.03), 0.01),
            _ => measured,
        };
        value.max(step)
    }

    /// Return an angle value in radians for a measured angle in radians: the angle on a grid of 5 degrees, the angle
    /// with a change of 3 degrees or less, or the measured angle. The result is in (0, 2π).
    fn typed_angle(&mut self, measured: f64) -> f64 {
        if self.knobs.exact {
            return measured;
        }
        let degrees = measured.to_degrees();
        let typed = match self.rng.weighted(&[0.6, 0.2, 0.2]) {
            0 => snap(degrees, 5.0),
            1 => degrees + self.rng.range(-3.0, 3.0),
            _ => return measured,
        };
        let typed = if typed <= 0.0 || typed >= 360.0 { degrees } else { typed };
        typed.to_radians()
    }

    /// Add a solve as COMSOL does it: the statuses of the geometries, sometimes a reset, `DCM_re_evaluate`, the
    /// statuses of the geometries and of the dimensions, `DCM_constraint_balance`, and the statuses of the geometries.
    /// O(n) in the nodes.
    fn build(&mut self) {
        if self.rng.chance(0.15) {
            self.steps.push(Step::Reset { n: 0 });
        }
        self.statuses(false);
        self.steps.push(Step::ReEvaluate { flag: 1 });
        self.statuses(true);
        self.steps.push(Step::ConstraintBalance);
        self.statuses(false);
        self.solves += 1;
    }

    /// Add a solve of the profile: [`Sketch::build`] for COMSOL, or [`Sketch::cad_solve`]. O(n) in the nodes.
    fn solve(&mut self) {
        match self.profile {
            GeneratorProfile::Comsol => self.build(),
            GeneratorProfile::Cad
            | GeneratorProfile::Wide
            | GeneratorProfile::Api
            | GeneratorProfile::Stubs
            | GeneratorProfile::Ineq
            | GeneratorProfile::Feat
            | GeneratorProfile::Pgm
            | GeneratorProfile::Matrix => self.cad_solve(),
        }
    }

    /// Ask for the status of each geometry in the system, and of each dimension if `dimensions` is set. O(n) in the
    /// nodes.
    fn statuses(&mut self, dimensions: bool) {
        let mut ids = self.live_g.clone();
        if dimensions {
            ids.extend_from_slice(&self.live_d);
        }
        self.steps.extend(ids.into_iter().map(|id| Step::Status { id }));
    }

    /// Return `true` if the last step is the last status pass of a solve.
    fn built(&self) -> bool {
        let tail = self.live_g.len();
        self.steps.len() > tail && matches!(self.steps[self.steps.len() - tail - 1], Step::ConstraintBalance)
    }

    // The primitives.

    /// Add a LineSegment of COMSOL from a to b: the start point, the line, a coincidence, the end point, and a
    /// coincidence.
    fn add_segment(&mut self, a: Vec2, b: Vec2) -> Segment {
        let (da, db) = self.drawn_pair(a, b);
        let start = self.point(a, da);
        let line = self.line((a, b), (da, db));
        self.coincident(start, line);
        let end = self.point(b, db);
        self.coincident(end, line);
        let segment = Segment { line, start, end };
        self.segments.push(segment);
        segment
    }

    /// Add a Polygon of COMSOL through the vertices: for each side the line, then its two points with a coincidence
    /// each. The sides share their vertices. A closed polygon ends at a new point with a coincidence to the first
    /// point. O(n) in the vertices.
    fn add_polygon(&mut self, vertices: &[Vec2], closed: bool) {
        let n = vertices.len();
        let mut drawn: Vec<Vec2> = Vec::with_capacity(n);
        for (i, &vertex) in vertices.iter().enumerate() {
            let mut d = self.jitter(vertex);
            if let Some(&last) = drawn.last()
                && distance(d, last) < 0.05
            {
                d = add(last, sub(vertex, vertices[i - 1]));
            }
            drawn.push(d);
        }
        let sides = if closed { n } else { n - 1 };
        let mut points: Vec<u32> = Vec::with_capacity(n + 1);
        for i in 0..sides {
            let j = (i + 1) % n;
            let line = self.line((vertices[i], vertices[j]), (drawn[i], drawn[j]));
            if i == 0 {
                let first = self.point(vertices[0], drawn[0]);
                points.push(first);
            }
            self.coincident(line, points[i]);
            let end = self.point(vertices[j], drawn[j]);
            self.coincident(line, end);
            if closed && j == 0 {
                self.coincident(points[0], end);
            } else {
                points.push(end);
            }
            self.segments.push(Segment {
                line,
                start: points[i],
                end,
            });
        }
    }

    /// Add a Circle of COMSOL: the center, the circle, a concentric constraint, two axis lines with a rigid right
    /// angle, four quadrant points on the circle and on the axes, and a frame line with a locked direction and a rigid
    /// zero angle to the first axis. The CAD profile adds only the center, the circle, and the concentric constraint.
    fn add_circle(&mut self, c: Vec2, r: f64) {
        let dc = self.jitter(c);
        let dr = self.jitter_radius(r);
        let center = self.point(c, dc);
        let circle = self.circle((c, r), (dc, dr));
        self.dimension("DCM_CONCENTRIC", &[center, circle], 0.0, &[], &[]);
        if self.profile.is_cad() {
            self.rounds.push(Round { circle, center });
            return;
        }
        let axis = |p: Vec2, d: Vec2| Shape::Line { point: p, direction: d };
        let ax = self.geometry(axis(c, [r, 0.0]), axis(dc, [dr, 0.0]));
        self.coincident(ax, center);
        let ay = self.geometry(axis(c, [-0.0, r]), axis(dc, [-0.0, dr]));
        self.coincident(ay, center);
        self.dimension("DCM_ANGLE", &[ax, ay], FRAC_PI_2, &[RIGID], &[]);
        let mut quadrants = [0; 4];
        for (k, (x, y)) in [(-1.0, 0.0), (0.0, -1.0), (1.0, 0.0), (0.0, 1.0)]
            .into_iter()
            .enumerate()
        {
            let p = [c[0] + x * r, c[1] + y * r];
            let dp = [dc[0] + x * dr, dc[1] + y * dr];
            quadrants[k] = self.point(p, dp);
            self.dimension("DCM_COINCIDENT", &[quadrants[k], circle], 0.0, &[], &[(circle, dp)]);
        }
        for (k, quadrant) in quadrants.into_iter().enumerate() {
            self.coincident(quadrant, if k % 2 == 0 { ax } else { ay });
        }
        let frame = self.geometry(axis(c, [1.0, 0.0]), axis(dc, [1.0, 0.0]));
        self.dimension("DCM_LOCK_DIRECTION", &[frame], 0.0, &[], &[]);
        self.coincident(frame, center);
        self.dimension("DCM_ANGLE", &[frame, ax], 0.0, &[RIGID], &[]);
        self.rounds.push(Round { circle, center });
    }

    /// Add a CircularArc of COMSOL from the angle `from` to the angle `to` in degrees: the circle, the two end points
    /// with a coincidence each, the center with a concentric constraint, and two radial lines from the center to the
    /// end points. The CAD profile adds no radial lines.
    fn add_arc(&mut self, c: Vec2, r: f64, from: f64, to: f64) {
        let dc = self.jitter(c);
        let dr = self.jitter_radius(r);
        let spread = if self.knobs.exact { 0.0 } else { 40.0 * self.knobs.noise };
        let (dfrom, dto) = (
            from + spread * self.rng.range(-1.0, 1.0),
            to + spread * self.rng.range(-1.0, 1.0),
        );
        let a = add(c, scale(unit_at(from), r));
        let b = add(c, scale(unit_at(to), r));
        let da = add(dc, scale(unit_at(dfrom), dr));
        let db = add(dc, scale(unit_at(dto), dr));
        let circle = self.circle((c, r), (dc, dr));
        let start = self.point(a, da);
        self.coincident(circle, start);
        let end = self.point(b, db);
        self.coincident(circle, end);
        let center = self.point(c, dc);
        self.dimension("DCM_CONCENTRIC", &[circle, center], 0.0, &[], &[]);
        if self.profile.is_cad() {
            self.rounds.push(Round { circle, center });
            return;
        }
        for (p, dp) in [(a, da), (b, db)] {
            let radial = self.line((c, p), (dc, dp));
            self.coincident(radial, center);
            let end_point = if p == a { start } else { end };
            self.coincident(radial, end_point);
        }
        self.rounds.push(Round { circle, center });
    }

    /// Add a Point of COMSOL.
    fn add_free_point(&mut self, p: Vec2) -> u32 {
        let d = self.jitter(p);
        self.point(p, d)
    }

    // The choices of the design.

    /// Return a point of the grid of 0.1 in the area of the sketches of COMSOL.
    fn grid_point(&mut self) -> Vec2 {
        [
            snap(self.rng.range(-1.0, 4.0), 0.1),
            snap(self.rng.range(-1.0, 3.0), 0.1),
        ]
    }

    /// Return the exact position of a point of the sketch, or a point of the grid.
    fn anchor(&mut self, p: f64) -> Vec2 {
        if !self.points.is_empty() && self.rng.chance(p) {
            let id = self.points[self.rng.below(self.points.len())];
            self.design_point(id)
        } else {
            self.grid_point()
        }
    }

    /// Return a direction in degrees: in relation to a segment, a multiple of 90, 45, or 15 degrees, or a random angle.
    fn heading(&mut self) -> f64 {
        if !self.segments.is_empty() && self.rng.chance(0.3) {
            let s = self.rng.below(self.segments.len());
            let (a, b) = self.design_segment(s);
            return degrees_of(sub(b, a)) + 90.0 * self.rng.below(4) as f64;
        }
        match self.rng.weighted(&[0.5, 0.2, 0.15, 0.15]) {
            0 => 90.0 * self.rng.below(4) as f64,
            1 => 45.0 * self.rng.below(8) as f64,
            2 => 15.0 * self.rng.below(24) as f64,
            _ => self.rng.range(0.0, 360.0),
        }
    }

    /// Return a length: the length of a segment of the sketch, or a value of the grid of 0.1 in [0.4, 3]. The recorded
    /// sketches of COMSOL have few equal lengths, thus the reuse of a length is rare.
    fn length(&mut self) -> f64 {
        if !self.segments.is_empty() && self.rng.chance(0.05) {
            let s = self.rng.below(self.segments.len());
            let (a, b) = self.design_segment(s);
            return distance(a, b);
        }
        snap(self.rng.range(0.4, 3.0), 0.1)
    }

    /// Return a radius: the radius of a circle of the sketch, or a value of the grid of 0.05 in [0.2, 1.2].
    fn radius(&mut self) -> f64 {
        if !self.rounds.is_empty() && self.rng.chance(0.25) {
            let r = self.rng.below(self.rounds.len());
            return self.design_circle(r).1;
        }
        snap(self.rng.range(0.2, 1.2), 0.05)
    }

    /// Draw a segment: from a point of the sketch or of the grid, or tangent to a circle.
    fn draw_segment(&mut self) {
        let length = self.length();
        if !self.rounds.is_empty() && self.rng.chance(0.35) {
            let r = self.rng.below(self.rounds.len());
            let (c, radius) = self.design_circle(r);
            let phi = 15.0 * self.rng.below(24) as f64;
            let touch = add(c, scale(unit_at(phi), radius));
            let direction = unit_at(phi + 90.0);
            let a = sub(touch, scale(direction, length * self.rng.range(0.2, 0.8)));
            self.add_segment(a, add(a, scale(direction, length)));
            return;
        }
        let a = self.anchor(0.5);
        let heading = self.heading();
        self.add_segment(a, add(a, scale(unit_at(heading), length)));
    }

    /// Draw a polygon of n vertices with 2n + 1 geometries or less in `room`: a rectangle, a house, a convex polygon, or
    /// an open polyline.
    fn draw_polygon(&mut self, room: usize) {
        let closed = room >= 7 && self.rng.chance(0.6);
        let most = if closed { (room - 1) / 2 } else { room.div_ceil(2) }.min(5);
        let n = self.rng.between(3, most.max(3));
        let corner = self.anchor(0.4);
        let heading = if self.rng.chance(0.7) {
            90.0 * self.rng.below(4) as f64
        } else {
            self.heading()
        };
        let vertices: Vec<Vec2> = if !closed {
            let mut vertices = vec![corner];
            let mut direction = heading;
            for _ in 1..n {
                let step = scale(unit_at(direction), self.length());
                let last = vertices[vertices.len() - 1];
                vertices.push(add(last, step));
                let turns = [90.0, -90.0, 45.0, -45.0, 60.0, -120.0];
                direction += if self.rng.chance(0.8) {
                    turns[self.rng.below(turns.len())]
                } else {
                    self.rng.range(-150.0, 150.0)
                };
            }
            vertices
        } else if n == 4 || (n == 5 && self.rng.chance(0.5)) {
            let (width, height) = (self.length(), self.length());
            let (u, v) = (scale(unit_at(heading), width), scale(unit_at(heading + 90.0), height));
            let (b, c, d) = (add(corner, u), add(add(corner, u), v), add(corner, v));
            if n == 4 {
                vec![corner, b, c, d]
            } else {
                let apex = add(middle(c, d), scale(unit_at(heading + 90.0), self.length() * 0.5));
                vec![corner, b, c, apex, d]
            }
        } else {
            let size = self.rng.range(0.6, 1.8);
            let start = self.rng.range(0.0, 360.0);
            (0..n)
                .map(|k| {
                    let angle = start + 360.0 * k as f64 / n as f64 + self.rng.range(-15.0, 15.0);
                    let p = add(corner, scale(unit_at(angle), size * self.rng.range(0.8, 1.2)));
                    [snap(p[0], 0.1), snap(p[1], 0.1)]
                })
                .collect()
        };
        self.add_polygon(&vertices, closed);
    }

    /// Draw an arc: a fillet-like arc that starts at the end of a segment and is tangent to it, or an arc of the grid.
    fn draw_arc(&mut self) {
        let r = self.radius();
        if !self.segments.is_empty() && self.rng.chance(0.5) {
            let s = self.rng.below(self.segments.len());
            let (a, b) = self.design_segment(s);
            let (end, inward) = if self.rng.chance(0.5) {
                (b, sub(a, b))
            } else {
                (a, sub(b, a))
            };
            let side = if self.rng.chance(0.5) { 90.0 } else { -90.0 };
            let normal = unit_at(degrees_of(inward) + side);
            let c = add(end, scale(normal, r));
            let from = degrees_of(sub(end, c));
            let span = self.rng.range(45.0, 180.0);
            let to = if side > 0.0 { from - span } else { from + span };
            self.add_arc(c, r, from, to);
            return;
        }
        let c = self.anchor(0.2);
        let from = if self.rng.chance(0.6) {
            15.0 * self.rng.below(24) as f64
        } else {
            self.rng.range(0.0, 360.0)
        };
        let span = self.rng.range(30.0, 300.0);
        self.add_arc(c, r, from, from + span);
    }

    /// Draw a full circle: at a point of the sketch, tangent to the line of a segment, or at a point of the grid.
    fn draw_circle(&mut self) {
        let r = self.radius();
        if !self.segments.is_empty() && self.rng.chance(0.35) {
            let s = self.rng.below(self.segments.len());
            let (a, b) = self.design_segment(s);
            let side = if self.rng.chance(0.5) { 90.0 } else { -90.0 };
            let along = add(a, scale(sub(b, a), self.rng.range(0.2, 0.8)));
            let c = add(along, scale(unit_at(degrees_of(sub(b, a)) + side), r));
            self.add_circle(c, r);
            return;
        }
        let c = self.anchor(0.3);
        self.add_circle(c, r);
    }

    /// Draw a point: on a segment, on a circle, or at a point of the grid.
    fn draw_point(&mut self) {
        let choice = self.rng.weighted(&[
            if self.segments.is_empty() { 0.0 } else { 0.4 },
            if self.rounds.is_empty() { 0.0 } else { 0.25 },
            0.35,
        ]);
        let p = match choice {
            0 => {
                let s = self.rng.below(self.segments.len());
                let (a, b) = self.design_segment(s);
                add(a, scale(sub(b, a), snap(self.rng.range(0.1, 0.9), 0.1)))
            }
            1 => {
                let r = self.rng.below(self.rounds.len());
                let (c, radius) = self.design_circle(r);
                add(c, scale(unit_at(15.0 * self.rng.below(24) as f64), radius))
            }
            _ => self.grid_point(),
        };
        self.add_free_point(p);
    }

    /// Draw the primitives of the sketch, until the sketch has `budget` geometries or almost as many. O(n²) in the
    /// geometries, because each primitive can look at all points and segments.
    fn draw(&mut self, budget: usize) {
        while self.geometry.len() < budget {
            let room = budget - self.geometry.len();
            let weights = [
                if room >= 3 { 0.3 } else { 0.0 },
                if room >= 5 { 0.25 } else { 0.0 },
                if room >= 6 { 0.15 } else { 0.0 },
                if room >= 9 { 0.12 } else { 0.0 },
                0.08,
            ];
            match self.rng.weighted(&weights) {
                0 => self.draw_segment(),
                1 => self.draw_polygon(room),
                2 => self.draw_arc(),
                3 => self.draw_circle(),
                _ => self.draw_point(),
            }
        }
    }

    // The constraint features.

    /// Return the features that the design satisfies and the dimensions, each with a weight. With `strict`, a
    /// feature that a previous feature already implies is not a candidate. O(n²) in the geometries.
    fn candidates(&self, strict: bool) -> Vec<(Feature, f64)> {
        let mut list = Vec::new();
        let unused = |feature: Feature, a: u32, b: u32| {
            let (a, b) = pair(a, b);
            !self.used.contains(&(tag(&feature), a, b))
        };
        let room = self.knobs.cap.saturating_sub(self.geometry.len());
        let segments: Vec<(usize, Segment, Vec2, Vec2)> = (0..self.segments.len())
            .filter(|&s| self.live_g.contains(&self.segments[s].line))
            .map(|s| {
                let (a, b) = self.design_segment(s);
                (s, self.segments[s], a, b)
            })
            .collect();
        let rounds: Vec<(usize, Round, Vec2, f64)> = (0..self.rounds.len())
            .map(|r| {
                let (c, radius) = self.design_circle(r);
                (r, self.rounds[r], c, radius)
            })
            .collect();
        let points: Vec<(u32, Vec2)> = self
            .points
            .iter()
            .filter(|id| self.live_g.contains(id))
            .map(|&id| (id, self.design_point(id)))
            .collect();

        if room >= 1 && (self.fixed == 0 || !strict) {
            let items = points
                .iter()
                .filter(|(id, _)| unused(Feature::Position(*id), *id, *id))
                .map(|(id, _)| Feature::Position(*id))
                .collect();
            group(&mut list, items, if self.fixed == 0 { 4.0 } else { 0.3 });
        }
        if room >= 1 {
            let mut items = Vec::new();
            for &(s, segment, a, b) in &segments {
                let d = sub(b, a);
                let free = !strict || !self.angles.same(segment.line, FRAME);
                if !free || !unused(Feature::Horizontal(s), segment.line, segment.line) {
                    continue;
                }
                if parallel(d, [1.0, 0.0]) {
                    items.push(Feature::Horizontal(s));
                } else if parallel(d, [0.0, 1.0]) {
                    items.push(Feature::Vertical(s));
                }
            }
            group(&mut list, items, 3.0);
        }

        let mut coincident = Vec::new();
        let mut distances = Vec::new();
        for (i, &(p, pa)) in points.iter().enumerate() {
            for &(q, qa) in &points[i + 1..] {
                let joined = self.places.same(p, q);
                if distance(pa, qa) < EPS {
                    if !self.bonded.contains(&pair(p, q))
                        && (!strict || !joined)
                        && unused(Feature::CoincidentPoints(p, q), p, q)
                    {
                        coincident.push(Feature::CoincidentPoints(p, q));
                    }
                } else if distance(pa, qa) > 0.1 && !joined && unused(Feature::Distance(p, q), p, q) {
                    distances.push(Feature::Distance(p, q));
                }
            }
        }
        group(&mut list, coincident, 5.0);
        // The users of COMSOL give few distances between two points that are not the ends of one segment.
        group(&mut list, distances, 0.6);

        let mut on_line = Vec::new();
        let mut line_distances = Vec::new();
        for &(s, segment, a, b) in &segments {
            for &(p, pa) in &points {
                if p == segment.start || p == segment.end {
                    continue;
                }
                let gap = line_distance(pa, a, sub(b, a));
                if gap < EPS {
                    let joined = self.places.same(p, segment.start) || self.places.same(p, segment.end);
                    if !joined
                        && !self.bonded.contains(&pair(p, segment.line))
                        && unused(Feature::PointOnLine(p, s), p, segment.line)
                    {
                        on_line.push(Feature::PointOnLine(p, s));
                    }
                } else if gap > 0.1 && unused(Feature::PointLineDistance(p, s), p, segment.line) {
                    line_distances.push(Feature::PointLineDistance(p, s));
                }
            }
        }
        group(&mut list, on_line, 2.5);
        group(&mut list, line_distances, 0.8);

        let mut on_circle = Vec::new();
        let mut at_center = Vec::new();
        let mut circle_distances = Vec::new();
        for &(r, round, c, radius) in &rounds {
            for &(p, pa) in &points {
                let gap = distance(pa, c);
                if (gap - radius).abs() < EPS {
                    if !self.bonded.contains(&pair(p, round.circle))
                        && unused(Feature::PointOnCircle(p, r), p, round.circle)
                    {
                        on_circle.push(Feature::PointOnCircle(p, r));
                    }
                } else if gap < EPS {
                    if p != round.center
                        && !self.bonded.contains(&pair(p, round.circle))
                        && (!strict || !self.places.same(p, round.center))
                        && unused(Feature::ConcentricPoint(p, r), p, round.circle)
                    {
                        at_center.push(Feature::ConcentricPoint(p, r));
                    }
                } else if (gap - radius).abs() > 0.1 && unused(Feature::PointCircleDistance(p, r), p, round.circle) {
                    circle_distances.push(Feature::PointCircleDistance(p, r));
                }
            }
        }
        group(&mut list, on_circle, 2.0);
        group(&mut list, at_center, 0.5);
        group(&mut list, circle_distances, 0.3);

        let mut parallels = Vec::new();
        let mut perpendiculars = Vec::new();
        let mut equal_lengths = Vec::new();
        let mut angles = Vec::new();
        for (i, &(s1, g1, a1, b1)) in segments.iter().enumerate() {
            for &(s2, g2, a2, b2) in &segments[i + 1..] {
                let (d1, d2) = (sub(b1, a1), sub(b2, a2));
                let same_angle = strict && self.angles.same(g1.line, g2.line);
                if !same_angle && unused(Feature::Parallel(s1, s2), g1.line, g2.line) {
                    if parallel(d1, d2) {
                        parallels.push(Feature::Parallel(s1, s2));
                    } else if perpendicular(d1, d2) {
                        perpendiculars.push(Feature::Perpendicular(s1, s2));
                    }
                }
                if !same_angle
                    && !parallel(d1, d2)
                    && !perpendicular(d1, d2)
                    && unused(Feature::Angle(s1, s2), g1.line, g2.line)
                {
                    angles.push(Feature::Angle(s1, s2));
                }
                if (norm(d1) - norm(d2)).abs() < EPS
                    && (!strict || !self.lengths.same(g1.line, g2.line))
                    && unused(Feature::EqualLength(s1, s2), g1.line, g2.line)
                {
                    equal_lengths.push(Feature::EqualLength(s1, s2));
                }
            }
        }
        group(&mut list, parallels, 2.0);
        group(&mut list, perpendiculars, 1.5);
        // The recorded sketches of COMSOL have 3 EqualDistance constraints and 14 tangents.
        group(&mut list, equal_lengths, 0.25);
        group(&mut list, angles, 1.0);

        let mut tangents = Vec::new();
        for &(s, segment, a, b) in &segments {
            for &(r, round, c, radius) in &rounds {
                if (line_distance(c, a, sub(b, a)) - radius).abs() < EPS
                    && unused(Feature::TangentLine(s, r), segment.line, round.circle)
                {
                    tangents.push(Feature::TangentLine(s, r));
                }
            }
        }
        group(&mut list, tangents, 3.0);

        let mut circle_tangents = Vec::new();
        let mut concentric = Vec::new();
        let mut equal_radii = Vec::new();
        for (i, &(r1, k1, c1, radius1)) in rounds.iter().enumerate() {
            for &(r2, k2, c2, radius2) in &rounds[i + 1..] {
                let gap = distance(c1, c2);
                if gap < EPS {
                    if unused(Feature::ConcentricCircles(r1, r2), k1.circle, k2.circle) {
                        concentric.push(Feature::ConcentricCircles(r1, r2));
                    }
                } else if ((gap - radius1 - radius2).abs() < EPS || (gap - (radius1 - radius2).abs()).abs() < EPS)
                    && unused(Feature::TangentCircles(r1, r2), k1.circle, k2.circle)
                {
                    circle_tangents.push(Feature::TangentCircles(r1, r2));
                }
                if (radius1 - radius2).abs() < EPS
                    && (!strict || !self.radii.same(k1.circle, k2.circle))
                    && unused(Feature::EqualRadius(r1, r2), k1.circle, k2.circle)
                {
                    equal_radii.push(Feature::EqualRadius(r1, r2));
                }
            }
        }
        group(&mut list, circle_tangents, 1.0);
        group(&mut list, concentric, 1.0);
        group(&mut list, equal_radii, 1.0);

        let mut lengths = Vec::new();
        let mut midpoints = Vec::new();
        for &(s, segment, ..) in &segments {
            if (!strict || !self.lengths.same(segment.line, FRAME))
                && unused(Feature::Length(s), segment.line, segment.line)
            {
                lengths.push(Feature::Length(s));
            }
            if room >= 1 && unused(Feature::Midpoint(s), segment.line, segment.line) {
                midpoints.push(Feature::Midpoint(s));
            }
        }
        group(&mut list, lengths, 3.0);
        group(&mut list, midpoints, 0.15);

        let radii = rounds
            .iter()
            .filter(|(_, round, ..)| !strict || !self.radii.same(round.circle, FRAME))
            .filter(|(r, round, ..)| unused(Feature::Radius(*r), round.circle, round.circle))
            .map(|(r, ..)| Feature::Radius(*r))
            .collect();
        group(&mut list, radii, 2.5);

        if room >= 4 {
            let mut mirrors = Vec::new();
            for &(s, segment, a, b) in &segments {
                for &(axis, axis_segment, aa, ab) in &segments {
                    let off = line_distance(a, aa, sub(ab, aa)).min(line_distance(b, aa, sub(ab, aa)));
                    if s != axis && off > 0.1 && unused(Feature::Mirror(s, axis), segment.line, axis_segment.line) {
                        mirrors.push(Feature::Mirror(s, axis));
                    }
                }
            }
            group(&mut list, mirrors, 0.6);
        }
        if self.profile.is_cad() {
            self.cad_candidates(&mut list, strict, room);
        }
        if self.profile == GeneratorProfile::Wide {
            self.wide_candidates(&mut list, strict, room);
        }
        list
    }

    /// Add the nodes of a feature, and update the classes, the estimate of the degrees of freedom, and the records.
    fn apply(&mut self, feature: Feature) {
        let mut record = Record {
            helper: None,
            dimensions: Vec::new(),
        };
        let key = match feature {
            Feature::Position(p) if self.profile.is_cad() => {
                self.fix(p);
                (p, p)
            }
            Feature::Horizontal(s) | Feature::Vertical(s) if self.cad.frame.is_some() => {
                let line = self.segments[s].line;
                let axis = self.frame_axis(matches!(feature, Feature::Horizontal(_)));
                record
                    .dimensions
                    .push(self.dimension("DCM_PARALLEL", &[line, axis], 0.0, &[NOT_SPECIFIED], &[]));
                self.angles.join(line, FRAME);
                (line, line)
            }
            Feature::Cad(cad) => self.apply_cad(cad, &mut record),
            Feature::Wide(feature) => self.apply_wide(feature, &mut record),
            Feature::Position(p) => {
                let at = self.design_point(p);
                let fixed = self.geometry(Shape::Point(at), Shape::Point(at));
                self.steps.push(Step::Fix { id: fixed });
                let rows = self.rank.unit_rows(fixed, 0);
                self.rank.commit(&rows);
                record.helper = Some(fixed);
                record.dimensions.push(self.coincident(p, fixed));
                self.fixed += 1;
                (p, p)
            }
            Feature::Horizontal(s) | Feature::Vertical(s) => {
                let segment = self.segments[s];
                let direction = if matches!(feature, Feature::Horizontal(_)) {
                    [1.0, 0.0]
                } else {
                    [0.0, 1.0]
                };
                let (a, _) = self.design_segment(s);
                let (da, _) = self.drawn_segment(s);
                let helper = self.geometry(
                    Shape::Line { point: a, direction },
                    Shape::Line { point: da, direction },
                );
                record.helper = Some(helper);
                record
                    .dimensions
                    .push(self.dimension("DCM_LOCK_DIRECTION", &[helper], 0.0, &[], &[]));
                record.dimensions.push(self.dimension(
                    "DCM_COINCIDENT",
                    &[helper, segment.line],
                    0.0,
                    &[NOT_SPECIFIED],
                    &[],
                ));
                record.dimensions.push(self.dimension(
                    "DCM_PARALLEL",
                    &[segment.line, helper],
                    0.0,
                    &[NOT_SPECIFIED],
                    &[],
                ));
                self.angles.join(segment.line, FRAME);
                (segment.line, segment.line)
            }
            Feature::CoincidentPoints(p, q) => {
                record.dimensions.push(self.coincident(p, q));
                (p, q)
            }
            Feature::PointOnLine(p, s) => {
                let line = self.segments[s].line;
                record.dimensions.push(self.coincident(p, line));
                (p, line)
            }
            Feature::PointOnCircle(p, r) => {
                let circle = self.rounds[r].circle;
                let help = if self.rng.chance(0.7) {
                    self.drawn_point(p)
                } else {
                    [0.0, 0.0]
                };
                record
                    .dimensions
                    .push(self.dimension("DCM_COINCIDENT", &[p, circle], 0.0, &[], &[(circle, help)]));
                (p, circle)
            }
            Feature::ConcentricPoint(p, r) => {
                let circle = self.rounds[r].circle;
                record
                    .dimensions
                    .push(self.dimension("DCM_CONCENTRIC", &[p, circle], 0.0, &[], &[]));
                (p, circle)
            }
            Feature::ConcentricCircles(r1, r2) => {
                let (k1, k2) = (self.rounds[r1].circle, self.rounds[r2].circle);
                record
                    .dimensions
                    .push(self.dimension("DCM_CONCENTRIC", &[k1, k2], 0.0, &[], &[]));
                (k1, k2)
            }
            Feature::Parallel(s1, s2) | Feature::Perpendicular(s1, s2) => {
                let (l1, l2) = (self.segments[s1].line, self.segments[s2].line);
                let kind = if matches!(feature, Feature::Parallel(..)) {
                    "DCM_PARALLEL"
                } else {
                    "DCM_PERPENDICULAR"
                };
                record
                    .dimensions
                    .push(self.dimension(kind, &[l1, l2], 0.0, &[NOT_SPECIFIED], &[]));
                self.angles.join(l1, l2);
                (l1, l2)
            }
            Feature::TangentLine(s, r) => {
                let line = self.segments[s].line;
                let circle = self.rounds[r].circle;
                let (a, b) = self.drawn_segment(s);
                let (c, radius) = self.drawn_circle(r);
                let toward = sub(foot(c, a, sub(b, a)), c);
                let help = if norm(toward) > EPS && self.rng.chance(0.75) {
                    add(c, scale(toward, radius / norm(toward)))
                } else {
                    [0.0, 0.0]
                };
                record.dimensions.push(self.dimension(
                    "DCM_TANGENT",
                    &[line, circle],
                    0.0,
                    &[FREE_TANGENT],
                    &[(circle, help)],
                ));
                (line, circle)
            }
            Feature::TangentCircles(r1, r2) => {
                let (k1, k2) = (self.rounds[r1].circle, self.rounds[r2].circle);
                let ((c1, radius1), (c2, _)) = (self.drawn_circle(r1), self.drawn_circle(r2));
                let toward = sub(c2, c1);
                let help = if norm(toward) > EPS {
                    add(c1, scale(toward, radius1 / norm(toward)))
                } else {
                    c1
                };
                record.dimensions.push(self.dimension(
                    "DCM_TANGENT",
                    &[k1, k2],
                    0.0,
                    &[FREE_TANGENT],
                    &[(k1, help), (k2, help)],
                ));
                (k1, k2)
            }
            Feature::EqualLength(s1, s2) => {
                let (g1, g2) = (self.segments[s1], self.segments[s2]);
                record.dimensions.push(self.dimension(
                    "DCM_EQUAL_DISTANCE",
                    &[g1.start, g1.end, g2.start, g2.end],
                    0.0,
                    &[],
                    &[],
                ));
                self.lengths.join(g1.line, g2.line);
                (g1.line, g2.line)
            }
            Feature::EqualRadius(r1, r2) => {
                let (k1, k2) = (self.rounds[r1].circle, self.rounds[r2].circle);
                record
                    .dimensions
                    .push(self.dimension("DCM_EQUAL_RADIUS", &[k1, k2], 0.0, &[], &[]));
                self.radii.join(k1, k2);
                (k1, k2)
            }
            Feature::Midpoint(s) => {
                let segment = self.segments[s];
                let (a, b) = self.design_segment(s);
                let (da, db) = self.drawn_segment(s);
                let m = middle(a, b);
                let dm = add(middle(da, db), sub(self.jitter(m), m));
                let point = self.point(m, dm);
                record.helper = Some(point);
                // COMSOL makes a midpoint with an EqualDistance. `DCM_MIDPOINT` is in the vocabulary of the other
                // recorded scenarios only.
                if self.rng.chance(0.15) {
                    record.dimensions.push(self.dimension(
                        "DCM_MIDPOINT",
                        &[segment.start, segment.end, point],
                        0.0,
                        &[],
                        &[],
                    ));
                } else {
                    record.dimensions.push(self.coincident(point, segment.line));
                    record.dimensions.push(self.dimension(
                        "DCM_EQUAL_DISTANCE",
                        &[point, segment.start, point, segment.end],
                        0.0,
                        &[],
                        &[],
                    ));
                }
                (segment.line, segment.line)
            }
            Feature::Mirror(s, axis) => {
                let segment = self.segments[s];
                let axis_line = self.segments[axis].line;
                let ((a, b), (aa, ab)) = (self.design_segment(s), self.design_segment(axis));
                let ((da, db), (daa, dab)) = (self.drawn_segment(s), self.drawn_segment(axis));
                let helper = self.line((aa, ab), (daa, dab));
                record.helper = Some(helper);
                record.dimensions.push(self.dimension(
                    "DCM_COINCIDENT",
                    &[helper, axis_line],
                    0.0,
                    &[NOT_SPECIFIED],
                    &[],
                ));
                let (ma, mb) = (mirror(a, aa, sub(ab, aa)), mirror(b, aa, sub(ab, aa)));
                let (mda, mdb) = (mirror(da, daa, sub(dab, daa)), mirror(db, daa, sub(dab, daa)));
                let start = self.point(ma, mda);
                record
                    .dimensions
                    .push(self.dimension("DCM_SYMMETRIC", &[segment.start, start, helper], 0.0, &[], &[]));
                let end = self.point(mb, mdb);
                record
                    .dimensions
                    .push(self.dimension("DCM_SYMMETRIC", &[segment.end, end, helper], 0.0, &[], &[]));
                let line = self.line((ma, mb), (mda, mdb));
                record
                    .dimensions
                    .push(self.dimension("DCM_SYMMETRIC", &[segment.line, line, helper], 0.0, &[], &[]));
                self.coincident(start, line);
                self.coincident(end, line);
                self.segments.push(Segment { line, start, end });
                (segment.line, axis_line)
            }
            Feature::Length(s) => {
                let segment = self.segments[s];
                let (a, b) = self.design_segment(s);
                let value = self.typed(distance(a, b), 0.1);
                let d = self.dimension("DCM_DISTANCE", &[segment.start, segment.end], value, &[NON_RIGID], &[]);
                record.dimensions.push(d);
                self.values.push(d);
                self.lengths.join(segment.line, FRAME);
                (segment.line, segment.line)
            }
            Feature::Distance(p, q) => {
                let value = self.typed(distance(self.design_point(p), self.design_point(q)), 0.1);
                let d = self.dimension("DCM_DISTANCE", &[p, q], value, &[NON_RIGID], &[]);
                record.dimensions.push(d);
                self.values.push(d);
                (p, q)
            }
            Feature::PointLineDistance(p, s) => {
                let line = self.segments[s].line;
                let (a, b) = self.design_segment(s);
                let value = self.typed(line_distance(self.design_point(p), a, sub(b, a)), 0.05);
                let d = self.dimension("DCM_DISTANCE", &[p, line], value, &[NON_RIGID], &[]);
                record.dimensions.push(d);
                self.values.push(d);
                (p, line)
            }
            Feature::PointCircleDistance(p, r) => {
                let circle = self.rounds[r].circle;
                let (c, radius) = self.drawn_circle(r);
                let dp = self.drawn_point(p);
                let toward = sub(dp, c);
                let help = if norm(toward) > EPS {
                    add(c, scale(toward, radius / norm(toward)))
                } else {
                    [0.0, 0.0]
                };
                let (center, exact) = self.design_circle(r);
                let gap = distance(self.design_point(p), center) - exact;
                let value = self.typed(gap.abs(), 0.05);
                let d = self.dimension("DCM_DISTANCE", &[p, circle], value, &[NON_RIGID], &[(circle, help)]);
                record.dimensions.push(d);
                self.values.push(d);
                (p, circle)
            }
            Feature::Radius(r) => {
                let circle = self.rounds[r].circle;
                let value = self.typed(self.design_circle(r).1, 0.05);
                let d = self.dimension("DCM_RADIUS", &[circle], value, &[NON_RIGID], &[]);
                record.dimensions.push(d);
                self.values.push(d);
                self.radii.join(circle, FRAME);
                (circle, circle)
            }
            Feature::Angle(s1, s2) => {
                let (l1, l2) = (self.segments[s1].line, self.segments[s2].line);
                let ((a1, b1), (a2, b2)) = (self.design_segment(s1), self.design_segment(s2));
                let value = self.typed_angle(angle_between(sub(b1, a1), sub(b2, a2)));
                let d = self.dimension("DCM_ANGLE", &[l1, l2], value, &[NON_RIGID], &[]);
                record.dimensions.push(d);
                self.values.push(d);
                self.angles.join(l1, l2);
                (l1, l2)
            }
        };
        let (a, b) = pair(key.0, key.1);
        self.used.insert((tag(&feature), a, b));
        self.records.push(record);
    }

    /// Return the key of a feature in the set of used features: the kind and the two primary ids.
    fn key(&self, feature: Feature) -> (u8, u32, u32) {
        let line = |s: usize| self.segments[s].line;
        let circle = |r: usize| self.rounds[r].circle;
        let (a, b) = match feature {
            Feature::Position(p) => (p, p),
            Feature::Horizontal(s) | Feature::Vertical(s) | Feature::Midpoint(s) | Feature::Length(s) => {
                (line(s), line(s))
            }
            Feature::CoincidentPoints(p, q) | Feature::Distance(p, q) => (p, q),
            Feature::PointOnLine(p, s) | Feature::PointLineDistance(p, s) => (p, line(s)),
            Feature::PointOnCircle(p, r) | Feature::ConcentricPoint(p, r) | Feature::PointCircleDistance(p, r) => {
                (p, circle(r))
            }
            Feature::ConcentricCircles(r1, r2) | Feature::TangentCircles(r1, r2) | Feature::EqualRadius(r1, r2) => {
                (circle(r1), circle(r2))
            }
            Feature::Parallel(s1, s2)
            | Feature::Perpendicular(s1, s2)
            | Feature::EqualLength(s1, s2)
            | Feature::Mirror(s1, s2)
            | Feature::Angle(s1, s2) => (line(s1), line(s2)),
            Feature::TangentLine(s, r) => (line(s), circle(r)),
            Feature::Radius(r) => (circle(r), circle(r)),
            Feature::Cad(cad) => self.cad_key(cad),
            Feature::Wide(feature) => self.wide_key(feature),
        };
        let (a, b) = pair(a, b);
        (tag(&feature), a, b)
    }

    /// Return the rows of the Jacobian that a feature adds to the existing parameters, or `None` for a feature that
    /// adds a geometry with the same number of constraints (a midpoint and a mirror). A position fixes the point, and a
    /// horizontal or a vertical fixes the direction of the line.
    fn test_rows(&self, feature: Feature) -> Option<Vec<Vec<f64>>> {
        let line = |s: usize| self.segments[s].line;
        let circle = |r: usize| self.rounds[r].circle;
        let (kind, geometry): (&str, Vec<u32>) = match feature {
            Feature::Cad(cad) => return self.cad_rows(cad),
            Feature::Wide(feature) => return self.wide_rows(feature),
            Feature::Position(p) => return Some(self.rank.unit_rows(p, 0)),
            Feature::Horizontal(s) | Feature::Vertical(s) => return Some(self.rank.unit_rows(line(s), 2)),
            Feature::Midpoint(_) | Feature::Mirror(..) => return None,
            Feature::CoincidentPoints(p, q) => ("DCM_COINCIDENT", vec![p, q]),
            Feature::PointOnLine(p, s) => ("DCM_COINCIDENT", vec![p, line(s)]),
            Feature::PointOnCircle(p, r) => ("DCM_COINCIDENT", vec![p, circle(r)]),
            Feature::ConcentricPoint(p, r) => ("DCM_CONCENTRIC", vec![p, circle(r)]),
            Feature::ConcentricCircles(r1, r2) => ("DCM_CONCENTRIC", vec![circle(r1), circle(r2)]),
            Feature::Parallel(s1, s2) => ("DCM_PARALLEL", vec![line(s1), line(s2)]),
            Feature::Perpendicular(s1, s2) => ("DCM_PERPENDICULAR", vec![line(s1), line(s2)]),
            Feature::TangentLine(s, r) => ("DCM_TANGENT", vec![line(s), circle(r)]),
            Feature::TangentCircles(r1, r2) => ("DCM_TANGENT", vec![circle(r1), circle(r2)]),
            Feature::EqualLength(s1, s2) => {
                let (g1, g2) = (self.segments[s1], self.segments[s2]);
                ("DCM_EQUAL_DISTANCE", vec![g1.start, g1.end, g2.start, g2.end])
            }
            Feature::EqualRadius(r1, r2) => ("DCM_EQUAL_RADIUS", vec![circle(r1), circle(r2)]),
            Feature::Length(s) => ("DCM_DISTANCE", vec![self.segments[s].start, self.segments[s].end]),
            Feature::Distance(p, q) => ("DCM_DISTANCE", vec![p, q]),
            Feature::PointLineDistance(p, s) => ("DCM_DISTANCE", vec![p, line(s)]),
            Feature::PointCircleDistance(p, r) => ("DCM_DISTANCE", vec![p, circle(r)]),
            Feature::Radius(r) => ("DCM_RADIUS", vec![circle(r)]),
            Feature::Angle(s1, s2) => ("DCM_ANGLE", vec![line(s1), line(s2)]),
        };
        Some(self.rank.rows(kind, &geometry))
    }

    /// Add the constraint features for the style of the model, with the solves of the model. In the strict phase, a
    /// feature that the rank finds redundant is not added, and it is not a candidate again. O(n³) in the geometries:
    /// O(n) features, each with O(n²) candidates.
    fn constrain(&mut self) {
        let style = self.knobs.style;
        let floor = if style == Style::Under {
            self.rng.between(1, (self.rank.dof() / 2).max(1) as usize) as i64
        } else {
            0
        };
        let mut extra = if style == Style::Over {
            self.rng.between(1, 3)
        } else {
            0
        };
        let most = 2 * self.geometry.len() + 6;
        let (mut added, mut rejected) = (0, 0);
        while added < most && rejected < 40 {
            let strict = if self.rank.dof() > floor {
                true
            } else if extra > 0 {
                extra -= 1;
                false
            } else {
                break;
            };
            match self.try_feature(strict) {
                None => break,
                Some(true) => added += 1,
                Some(false) => rejected += 1,
            }
        }
    }

    /// Select a candidate feature and add it, with a solve if the knobs give one. In the strict phase, a feature that
    /// the rank finds redundant is not added, and it is not a candidate again. Return `None` if no feature is a
    /// candidate, `Some(true)` for an added feature, and `Some(false)` for a rejected feature. O(n²) in the
    /// geometries.
    fn try_feature(&mut self, strict: bool) -> Option<bool> {
        let candidates = self.candidates(strict);
        if candidates.is_empty() {
            return None;
        }
        let weights: Vec<f64> = candidates.iter().map(|(_, weight)| *weight).collect();
        let feature = candidates[self.rng.weighted(&weights)].0;
        if strict
            && let Some(rows) = self.test_rows(feature)
            && self.rank.independent(&rows, CONDITIONED) < rows.len()
        {
            self.used.insert(self.key(feature));
            return Some(false);
        }
        self.apply(feature);
        if self.solve_now() {
            self.solve();
        }
        Some(true)
    }

    /// Return `true` if the knobs give a solve after an add: always, with the probability 0.4, or never. Only
    /// [`Builds::Some`] uses a random number.
    fn solve_now(&mut self) -> bool {
        match self.knobs.builds {
            Builds::EachFeature => true,
            Builds::Some => self.rng.chance(0.4),
            Builds::Once => false,
        }
    }

    /// Erase the dimension `id` from the lists of the sketch. O(n) in the dimensions.
    fn forget_dimension(&mut self, id: u32) {
        self.live_d.retain(|d| *d != id);
        self.values.retain(|d| *d != id);
    }

    /// Erase the geometry `id` from the lists of the sketch, with each dimension on it, as `DCM_erase_g` does. O(n) in
    /// the dimensions.
    fn forget_geometry(&mut self, id: u32) {
        self.live_g.retain(|g| *g != id);
        let on: Vec<u32> = self
            .dimensions
            .iter()
            .filter(|d| d.geometry.contains(&id))
            .map(|d| d.id)
            .collect();
        for d in on {
            self.forget_dimension(d);
        }
    }

    /// A new value of a dimension, as a user types it. Return `false` if the model has no dimension with a value.
    fn change_value(&mut self) -> bool {
        if self.values.is_empty() {
            return false;
        }
        let id = self.values[self.rng.below(self.values.len())];
        let Some(spec) = self.dimensions.iter().find(|d| d.id == id) else {
            return false;
        };
        let old = spec.value;
        let angle = spec.d_type == EnumValue::Name("DCM_ANGLE".to_owned());
        let value = if angle {
            let degrees = snap(old.to_degrees() + self.rng.range(-20.0, 20.0), 5.0);
            if degrees <= 0.0 || degrees >= 360.0 {
                old
            } else {
                degrees.to_radians()
            }
        } else {
            snap(old * self.rng.range(0.7, 1.3), 0.05).max(0.05)
        };
        self.steps.push(Step::SetValue { id, value });
        true
    }

    /// An erase of a constraint feature: its helper geometry, or its dimensions. Return `false` if no feature is in
    /// the system. O(n) in the dimensions for each erase.
    fn erase_feature(&mut self) -> bool {
        let live: Vec<usize> = (0..self.records.len())
            .filter(|&k| {
                let record = &self.records[k];
                record.helper.is_some_and(|g| self.live_g.contains(&g))
                    || record.dimensions.iter().any(|d| self.live_d.contains(d))
            })
            .collect();
        if live.is_empty() {
            return false;
        }
        let record = self.records[live[self.rng.below(live.len())]].clone();
        if let Some(helper) = record.helper.filter(|g| self.live_g.contains(g)) {
            self.steps.push(Step::Erase { id: helper });
            self.forget_geometry(helper);
        } else {
            for d in record.dimensions {
                if self.live_d.contains(&d) {
                    self.steps.push(Step::Erase { id: d });
                    self.forget_dimension(d);
                }
            }
        }
        true
    }

    /// An edit of a vertex of a segment: a new drawn position of the point, and the new drawn shape of each segment
    /// line at the point, as COMSOL gives them before a solve. Return `false` if the model has no vertex. O(n) in the
    /// segments.
    fn edit_vertex(&mut self) -> bool {
        let vertices: Vec<u32> = self
            .segments
            .iter()
            .flat_map(|s| [s.start, s.end])
            .filter(|p| self.live_g.contains(p))
            .collect();
        if vertices.is_empty() {
            return false;
        }
        let p = vertices[self.rng.below(vertices.len())];
        let at = self.jitter(self.design_point(p));
        self.drawn.insert(p, Shape::Point(at));
        self.steps.push(Step::SetShape {
            id: p,
            shape: Shape::Point(at),
        });
        for s in 0..self.segments.len() {
            let segment = self.segments[s];
            if (segment.start == p || segment.end == p) && self.live_g.contains(&segment.line) {
                let (a, b) = self.drawn_segment(s);
                if distance(a, b) < 0.05 {
                    continue;
                }
                let shape = segment_line(a, b);
                self.drawn.insert(segment.line, shape.clone());
                self.steps.push(Step::SetShape {
                    id: segment.line,
                    shape,
                });
            }
        }
        true
    }

    /// The events after the constraints: zero to three new values, erases, or edits, each with a solve.
    fn events(&mut self) {
        if self.knobs.exact {
            return;
        }
        let count = self.rng.weighted(&[0.35, 0.35, 0.2, 0.1]);
        for _ in 0..count {
            let done = match self.rng.weighted(&[0.55, 0.25, 0.2]) {
                0 => self.change_value(),
                1 => self.erase_feature(),
                _ => self.edit_vertex(),
            };
            if done {
                self.build();
            }
        }
    }
}

/// Return the knobs of a model from the random numbers. The size is the maximum number of geometries.
fn knobs(rng: &mut Rng, size: usize, exact: bool) -> Knobs {
    let most = size.clamp(MIN_GEOMETRIES, MAX_GEOMETRIES);
    let cap = rng.between(MIN_GEOMETRIES, most);
    let noise = [0.0, 0.02, 0.06, 0.15][rng.weighted(&[0.1, 0.35, 0.35, 0.2])];
    let grid = rng.chance(0.6).then_some(0.05);
    let style = [Style::Under, Style::Well, Style::Over][rng.weighted(&[0.35, 0.45, 0.2])];
    let builds = [Builds::EachFeature, Builds::Some, Builds::Once][rng.weighted(&[0.55, 0.25, 0.2])];
    Knobs {
        cap,
        noise,
        grid,
        style,
        builds,
        exact,
    }
}

/// Make the model of a seed. O(n³) in the geometries (refer to [`Sketch::constrain`]).
fn make(seed: u64, size: usize, exact: bool) -> Scenario {
    let mut rng = Rng::new(seed);
    let knobs = knobs(&mut rng, size, exact);
    let mut sketch = Sketch::new(rng, knobs);
    sketch.options();
    // The room for the helper geometries of the constraint features: a fixed point, a helper line, a midpoint, or a
    // mirror copy.
    let reserve = if knobs.cap >= 8 { sketch.rng.between(1, 6) } else { 0 };
    sketch.draw(knobs.cap - reserve);
    if knobs.builds != Builds::Once {
        sketch.build();
    }
    sketch.constrain();
    if !sketch.built() {
        sketch.build();
    }
    sketch.events();
    let description = format!(
        "A generated sketch in the calls of COMSOL (dcm_oracle::generate, seed {seed}, size {size}): {} geometries, {} \
         dimensions, {:?} style, {:?} solves, noise {}, grid {:?}, {} solves{}.",
        sketch.geometry.len(),
        sketch.dimensions.len(),
        knobs.style,
        knobs.builds,
        knobs.noise,
        knobs.grid,
        sketch.solves,
        if exact { ", exact" } else { "" }
    );
    Scenario {
        name: format!("gen_{seed}_{size}{}", if exact { "_exact" } else { "" }),
        description,
        resolutions: None,
        profile: Profile::ComsolBatch,
        callbacks: Vec::new(),
        geometry: sketch.geometry,
        patterns: Vec::new(),
        dimensions: sketch.dimensions,
        variables: Vec::new(),
        parameters: Vec::new(),
        equations: Vec::new(),
        loops: Vec::new(),
        steps: sketch.steps,
        all_numerical: false,
        task_order: Default::default(),
    }
}

/// Return the generated model of a seed, with 3 to `size` geometries. `size` is clamped to [`MIN_GEOMETRIES`] thru
/// [`MAX_GEOMETRIES`]. The same seed and size give the same scenario. O(n³) in the geometries.
#[must_use]
pub fn generate(seed: u64, size: usize) -> Scenario {
    make(seed, size, false)
}

/// Return the exact variant of the model of a seed: the drawn geometry is the design, each dimension value is the exact
/// measurement, and the model has no events after the constraints. A solve of such a model must not move a geometry,
/// if the generator gives the conventions of the library correctly. O(n³) in the geometries.
#[must_use]
pub fn generate_exact(seed: u64, size: usize) -> Scenario {
    make(seed, size, true)
}

/// Return the generated model of a seed in a profile. [`GeneratorProfile::Comsol`] gives [`generate`],
/// [`GeneratorProfile::Cad`] gives a CAD session (refer to [`cad`]), [`GeneratorProfile::Wide`] gives a CAD session
/// with more options and types (refer to [`wide`]), [`GeneratorProfile::Api`] gives an API session (refer to
/// [`api`]), and [`GeneratorProfile::Stubs`] gives a CAD session with calls of task C.1ek (refer to [`stubs`]). The
/// same profile, seed, and size give the same scenario. O(n³) in the geometries.
#[must_use]
pub fn generate_with(profile: GeneratorProfile, seed: u64, size: usize) -> Scenario {
    match profile {
        GeneratorProfile::Comsol => make(seed, size, false),
        GeneratorProfile::Cad | GeneratorProfile::Wide | GeneratorProfile::Stubs => {
            cad::make(profile, seed, size, false)
        }
        GeneratorProfile::Api => api::make(seed, size),
        GeneratorProfile::Ineq => api::ineq::make(seed, size),
        GeneratorProfile::Feat => api::feat::make(seed, size),
        GeneratorProfile::Pgm => api::pgm::make(seed, size),
        GeneratorProfile::Matrix => api::matrix::make(seed, size),
    }
}

/// Return the exact variant of the model of a seed in a profile (refer to [`generate_exact`]). The API profile has no
/// exact variant of its own: its model is the model of the CAD profile, thus it gives the exact variant of the CAD
/// profile. The exact variant of the profile `stubs` is its CAD session with no calls. O(n³) in the geometries.
#[must_use]
pub fn generate_exact_with(profile: GeneratorProfile, seed: u64, size: usize) -> Scenario {
    match profile {
        GeneratorProfile::Comsol => make(seed, size, true),
        GeneratorProfile::Cad | GeneratorProfile::Wide | GeneratorProfile::Stubs => {
            cad::make(profile, seed, size, true)
        }
        GeneratorProfile::Api
        | GeneratorProfile::Ineq
        | GeneratorProfile::Feat
        | GeneratorProfile::Pgm
        | GeneratorProfile::Matrix => cad::make(GeneratorProfile::Cad, seed, size, true),
    }
}

/// Return the number of geometries that a dimension refers to, for its type.
fn arity(kind: &str) -> Option<usize> {
    Some(match kind {
        "DCM_RADIUS"
        | "DCM_LOCK_DIRECTION"
        | "DCM_MAJOR_RADIUS"
        | "DCM_MINOR_RADIUS"
        | "DCM_PATTERN_VALUE"
        | "DCM_LOCK_WHOLE"
        | "DCM_LOCK_CENTRE"
        | "DCM_CURVE_LENGTH"
        | "DCM_DISTANCE_SIZE_VALUE" => 1,
        "DCM_COINCIDENT"
        | "DCM_CONCENTRIC"
        | "DCM_PARALLEL"
        | "DCM_PERPENDICULAR"
        | "DCM_TANGENT"
        | "DCM_DISTANCE"
        | "DCM_ANGLE"
        | "DCM_EQUAL_RADIUS"
        | "DCM_NORMAL"
        | "DCM_EQUAL_DIRECTION"
        | "DCM_EQUAL_FIRST_DERIVATIVE"
        | "DCM_EQUAL_SECOND_DERIVATIVE"
        | "DCM_EQUAL_CURVATURE"
        | "DCM_EQUAL_CURVATURE_DERIVATIVE"
        | "DCM_DEPENDENCE"
        | "DCM_SIMPLE_DEPENDENCE"
        | "DCM_EQUAL_PARAMETER" => 2,
        "DCM_SYMMETRIC" | "DCM_MIDPOINT" | "DCM_PATTERNED" | "DCM_ARC_LENGTH" | "DCM_EQUAL" => 3,
        "DCM_EQUAL_DISTANCE" => 4,
        _ => return None,
    })
}

/// Return the ids that a node needs in the system when a step adds it: the geometries of a dimension, the control
/// nodes and the interpolation nodes of a spline, the reference geometries of a pattern node, the dimension of a
/// variable, the dimension and the geometry of a p node, and the equation and the node of a term. O(n) in the nodes
/// of the scenario.
fn needs(scenario: &Scenario, id: u32) -> Vec<u32> {
    if let Some(spec) = scenario.dimensions.iter().find(|d| d.id == id) {
        return spec.geometry.clone();
    }
    if let Some(spec) = scenario.geometry.iter().find(|g| g.id == id) {
        let Shape::Spline(spline) = &spec.shape else {
            return Vec::new();
        };
        let mut ids = spline.control_nodes.clone();
        ids.extend(spline.interpolation.iter().filter_map(|condition| condition.node));
        return ids;
    }
    if let Some(spec) = scenario.patterns.iter().find(|p| p.id == id) {
        return spec.geometry.clone();
    }
    if let Some(spec) = scenario.variables.iter().find(|v| v.id == id) {
        return spec.dimension.into_iter().collect();
    }
    if let Some(spec) = scenario.parameters.iter().find(|p| p.id == id) {
        return std::iter::once(spec.dimension).chain(spec.geometry).collect();
    }
    for equation in &scenario.equations {
        if let Some(term) = equation.terms.iter().find(|t| t.id == id) {
            return vec![equation.id, term.node];
        }
    }
    Vec::new()
}

/// Return the ids of the nodes that a step reads or changes, other than an add or an erase.
fn step_ids(step: &Step) -> Vec<u32> {
    match step {
        Step::Status { id }
        | Step::Fix { id }
        | Step::SetShape { id, .. }
        | Step::SetValue { id, .. }
        | Step::Freeze { id }
        | Step::Value { id }
        | Step::SetConstant { id, .. } => vec![*id],
        Step::DynamicEvaluate { drags, .. } => drags.iter().map(|drag| drag.id).collect(),
        Step::HelpParameter { geometry, dimension } => vec![*geometry, *dimension],
        Step::SplineEvaluator { geometry, .. } | Step::EnquireSpline { geometry, .. } => vec![*geometry],
        Step::MeasuredValue { id, .. }
        | Step::UnderdefinedStatus { id }
        | Step::Satisfied { id, .. }
        | Step::LastEvaluationType { id } => id.iter().copied().collect(),
        Step::Call { args, .. } => args
            .iter()
            .flat_map(|arg| match arg {
                crate::calls::Arg::Node(id) => vec![*id],
                crate::calls::Arg::Nodes(ids) => ids.clone(),
                _ => Vec::new(),
            })
            .collect(),
        _ => Vec::new(),
    }
}

/// Check a generated scenario: each id is unique, each value is finite, each dimension has its number of
/// geometries, each step refers to a node in the system at that step, and the runner accepts the scenario. An erase
/// of a geometry also erases the dimensions on it, as `DCM_erase_g` does. O(s·n) for s steps and n nodes.
///
/// # Errors
///
/// The first problem, in words.
pub fn validate(scenario: &Scenario) -> Result<(), String> {
    let model = crate::model::Model::from_scenario(scenario).map_err(|error| error.to_string())?;
    crate::runner::validate_steps(scenario, &model).map_err(|error| error.to_string())?;
    let finite = |values: &[f64]| values.iter().all(|v| v.is_finite());
    let mut geometry = BTreeMap::new();
    for spec in &scenario.geometry {
        if !finite(&spec.shape.values()) {
            return Err(format!("the geometry {} has a value that is not finite", spec.id));
        }
        match &spec.shape {
            Shape::Line { direction, .. } if norm(*direction) == 0.0 => {
                return Err(format!("the line {} has a zero direction", spec.id));
            }
            Shape::Circle { radius, .. } if *radius <= 0.0 => {
                return Err(format!("the circle {} has the radius {radius}", spec.id));
            }
            Shape::Ellipse {
                direction,
                major_radius,
                minor_radius,
                ..
            } if norm(*direction) == 0.0 || *minor_radius <= 0.0 || major_radius < minor_radius => {
                return Err(format!(
                    "the ellipse {} has the radii {major_radius} and {minor_radius}",
                    spec.id
                ));
            }
            _ => {}
        }
        geometry.insert(spec.id, spec);
    }
    let mut dimensions = BTreeMap::new();
    for spec in &scenario.dimensions {
        let kind = match &spec.d_type {
            EnumValue::Name(name) => name.as_str(),
            EnumValue::Int(value) => return Err(format!("the dimension {} has the type {value}", spec.id)),
        };
        if arity(kind) != Some(spec.geometry.len()) {
            return Err(format!(
                "the dimension {} ({kind}) has {} geometries",
                spec.id,
                spec.geometry.len()
            ));
        }
        if !spec.value.is_finite() || spec.help_points.values().any(|p| !finite(p)) {
            return Err(format!("the dimension {} has a value that is not finite", spec.id));
        }
        let pattern = |g: &u32| scenario.patterns.iter().any(|p| p.id == *g);
        let parameter = |g: &u32| scenario.parameters.iter().any(|p| p.id == *g);
        if let Some(g) = spec
            .geometry
            .iter()
            .find(|g| !geometry.contains_key(g) && !pattern(g) && !parameter(g))
        {
            return Err(format!(
                "the dimension {} refers to {g}, which is not a geometry",
                spec.id
            ));
        }
        dimensions.insert(spec.id, spec);
    }
    let mut live: BTreeSet<u32> = BTreeSet::new();
    for (index, step) in scenario.steps.iter().enumerate() {
        let need = |id: &u32| {
            if live.contains(id) {
                Ok(())
            } else {
                Err(format!(
                    "the step {index} ({step:?}) refers to {id}, which is not in the system"
                ))
            }
        };
        match step {
            Step::Add { id } => {
                if live.contains(id) {
                    return Err(format!("the step {index} adds {id} again"));
                }
                needs(scenario, *id).iter().try_for_each(need)?;
                live.insert(*id);
            }
            Step::Erase { id } => {
                need(id)?;
                live.remove(id);
                if geometry.contains_key(id) {
                    for spec in dimensions.values().filter(|d| d.geometry.contains(id)) {
                        live.remove(&spec.id);
                    }
                }
            }
            Step::SetValue { value, .. } if !value.is_finite() => {
                return Err(format!("the step {index} gives a value that is not finite"));
            }
            Step::SetShape { shape, .. } if !finite(&shape.values()) => {
                return Err(format!("the step {index} gives a shape that is not finite"));
            }
            Step::SetConstant { value, .. } if !value.is_finite() => {
                return Err(format!("the step {index} gives a constant that is not finite"));
            }
            Step::DynamicEvaluate { drags, .. }
                if drags
                    .iter()
                    .any(|drag| !finite(drag.matrix.as_flattened()) || !drag.value.is_finite()) =>
            {
                return Err(format!("the step {index} gives a drag that is not finite"));
            }
            other => step_ids(other).iter().try_for_each(need)?,
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use super::*;

    /// Return the number of geometries of each kind of a scenario: points, lines, circles.
    fn kinds(scenario: &Scenario) -> [usize; 3] {
        let mut counts = [0; 3];
        for spec in &scenario.geometry {
            match spec.shape {
                Shape::Point(_) => counts[0] += 1,
                Shape::Line { .. } => counts[1] += 1,
                Shape::Circle { .. } => counts[2] += 1,
                _ => {}
            }
        }
        counts
    }

    /// A sketch with fixed knobs, for the tests of the primitives.
    fn sketch(exact: bool) -> Sketch {
        Sketch::new(
            Rng::new(7),
            Knobs {
                cap: MAX_GEOMETRIES,
                noise: 0.06,
                grid: None,
                style: Style::Well,
                builds: Builds::EachFeature,
                exact,
            },
        )
    }

    #[test]
    fn splitmix_gives_the_published_sequence() {
        let mut rng = Rng::new(0);
        assert_eq!(rng.next_u64(), 0xe220_a839_7b1d_cdaf);
        assert_eq!(rng.next_u64(), 0x6e78_9e6a_a1b9_65f4);
        let mut rng = Rng::new(1);
        for _ in 0..1000 {
            let u = rng.unit();
            assert!((0.0..1.0).contains(&u));
            assert!(rng.below(5) < 5);
            assert!((2..=4).contains(&rng.between(2, 4)));
            let x = rng.range(-1.0, 2.0);
            assert!((-1.0..2.0).contains(&x));
        }
        assert_eq!(rng.below(0), 0);
        assert_eq!(rng.between(3, 1), 3);
        assert!(!rng.chance(0.0) && rng.chance(1.0));
        assert_eq!(rng.weighted(&[0.0, 0.0, 1.0]), 2);
        assert_eq!(rng.weighted(&[0.0, 0.0]), 0);
    }

    #[test]
    fn the_vector_functions_give_exact_values_at_the_axes() {
        assert_eq!(unit_at(90.0), [0.0, 1.0]);
        assert_eq!(unit_at(-90.0), [0.0, -1.0]);
        assert_eq!(unit_at(540.0), [-1.0, 0.0]);
        assert!((degrees_of([0.0, -1.0]) - 270.0).abs() < 1e-12);
        assert!((angle_between([1.0, 0.0], [0.0, 1.0]) - FRAC_PI_2).abs() < 1e-12);
        assert!((angle_between([0.0, 1.0], [1.0, 0.0]) - 1.5 * PI).abs() < 1e-12);
        assert!((line_distance([1.0, 2.0], [0.0, 0.0], [3.0, 0.0]) - 2.0).abs() < 1e-12);
        assert_eq!(foot([1.0, 2.0], [0.0, 0.0], [3.0, 0.0]), [1.0, 0.0]);
        assert_eq!(mirror([1.0, 2.0], [0.0, 0.0], [1.0, 0.0]), [1.0, -2.0]);
        assert!((snap(1.234, 0.05) - 1.25).abs() < 1e-12);
        assert_eq!(middle([0.0, 0.0], [2.0, 4.0]), [1.0, 2.0]);
        assert!((distance([0.0, 0.0], [3.0, 4.0]) - 5.0).abs() < 1e-12);
        assert!(parallel([1.0, 1.0], [-2.0, -2.0]) && !parallel([1.0, 0.0], [1.0, 1.0]));
        assert!(perpendicular([1.0, 1.0], [-1.0, 1.0]));
        assert_eq!(pair(5, 2), (2, 5));
        assert_eq!(
            segment_line([1.0, 1.0], [3.0, 2.0]),
            Shape::Line {
                point: [1.0, 1.0],
                direction: [2.0, 1.0]
            }
        );
    }

    #[test]
    fn the_classes_join_and_find() {
        let mut classes = Classes::default();
        assert!(classes.join(1, 2) && classes.join(2, 3) && !classes.join(1, 3));
        assert!(classes.same(3, 1) && !classes.same(1, 4));
        assert_eq!(classes.find(1), classes.find(2));
    }

    #[test]
    fn a_segment_has_the_nodes_and_the_sequence_of_comsol() {
        let mut sketch = sketch(false);
        let segment = sketch.add_segment([0.0, 0.0], [2.0, 1.0]);
        assert_eq!(
            segment,
            Segment {
                line: 2,
                start: 1,
                end: 4
            }
        );
        assert_eq!(sketch.dimensions[0].geometry, [1, 2]);
        assert_eq!(sketch.dimensions[1].geometry, [4, 2]);
        let (a, b) = sketch.drawn_segment(0);
        assert_eq!(sketch.drawn[&2], segment_line(a, b));
        assert_eq!(sketch.rank.dof(), 4);
        assert_eq!(
            sketch.steps[..3],
            [Step::Add { id: 1 }, Step::Status { id: 1 }, Step::Add { id: 2 }]
        );
    }

    #[test]
    fn a_closed_polygon_shares_its_vertices_and_closes_with_a_coincidence() {
        let mut sketch = sketch(true);
        sketch.add_polygon(&[[0.0, 0.0], [2.0, 0.0], [2.0, 1.0], [0.0, 1.0]], true);
        assert_eq!(sketch.segments.len(), 4);
        assert_eq!(sketch.geometry.len(), 9);
        let last = sketch.segments[3];
        assert_eq!(sketch.design_point(last.end), [0.0, 0.0]);
        assert!(sketch.bonded.contains(&pair(sketch.segments[0].start, last.end)));
        assert!(sketch.places.same(sketch.segments[0].start, last.end));
        assert_eq!(sketch.rank.dof(), 8);
        let mut open = self::sketch(true);
        open.add_polygon(&[[0.0, 0.0], [1.0, 0.0], [1.0, 1.0]], false);
        assert_eq!((open.segments.len(), open.geometry.len(), open.rank.dof()), (2, 5, 6));
    }

    #[test]
    fn a_full_circle_has_nine_geometries_and_fifteen_constraints() {
        let mut sketch = sketch(true);
        sketch.add_circle([1.0, 1.0], 0.5);
        assert_eq!(sketch.geometry.len(), 9);
        assert_eq!(sketch.dimensions.len(), 15);
        assert_eq!(sketch.design_point(9), [0.5, 1.0]);
        assert_eq!(sketch.rank.dof(), 3);
        let mut arc = self::sketch(true);
        arc.add_arc([0.0, 0.0], 1.0, 0.0, 90.0);
        assert_eq!((arc.geometry.len(), arc.dimensions.len(), arc.rank.dof()), (6, 7, 5));
        assert_eq!(arc.design_point(4), [0.0, 1.0]);
    }

    #[test]
    fn the_candidates_are_relations_of_the_design() {
        let mut sketch = sketch(true);
        sketch.add_segment([0.0, 0.0], [2.0, 0.0]);
        sketch.add_segment([2.0, 0.0], [2.0, 2.0]);
        let features: Vec<Feature> = sketch.candidates(true).into_iter().map(|(f, _)| f).collect();
        assert!(features.contains(&Feature::CoincidentPoints(4, 6)));
        assert!(features.contains(&Feature::Perpendicular(0, 1)));
        assert!(features.contains(&Feature::Horizontal(0)) && features.contains(&Feature::Vertical(1)));
        assert!(features.contains(&Feature::EqualLength(0, 1)));
        assert!(
            !features
                .iter()
                .any(|f| matches!(f, Feature::Parallel(..) | Feature::Angle(..)))
        );
        sketch.apply(Feature::Horizontal(0));
        sketch.apply(Feature::Perpendicular(0, 1));
        let features: Vec<Feature> = sketch.candidates(true).into_iter().map(|(f, _)| f).collect();
        assert!(!features.contains(&Feature::Vertical(1)), "the vertical is implied");
        assert_eq!(sketch.rank.dof(), 6);
    }

    #[test]
    fn the_rank_finds_the_implied_constraints_of_a_rectangle() {
        let mut sketch = sketch(true);
        sketch.add_polygon(&[[0.0, 0.0], [2.0, 0.0], [2.0, 1.0], [0.0, 1.0]], true);
        assert_eq!(sketch.rank.dof(), 8);
        for feature in [
            Feature::Position(sketch.segments[0].start),
            Feature::Horizontal(0),
            Feature::Perpendicular(0, 1),
            Feature::Parallel(0, 2),
            Feature::Length(0),
        ] {
            let rows = sketch.test_rows(feature).unwrap();
            assert_eq!(sketch.rank.independent(&rows, CONDITIONED), rows.len(), "{feature:?}");
            sketch.apply(feature);
        }
        assert_eq!(sketch.rank.dof(), 2, "the height and the end of the top side are free");
        let implied = |sketch: &Sketch, feature: Feature| {
            let rows = sketch.test_rows(feature).unwrap();
            sketch.rank.independent(&rows, INDEPENDENT) == 0
        };
        for feature in [
            Feature::Vertical(1),
            Feature::Horizontal(2),
            Feature::Perpendicular(1, 2),
        ] {
            assert!(implied(&sketch, feature), "{feature:?} is implied");
        }
        assert!(!implied(&sketch, Feature::Length(2)) && !implied(&sketch, Feature::Parallel(1, 3)));
        sketch.apply(Feature::Length(1));
        sketch.apply(Feature::Parallel(1, 3));
        assert_eq!(sketch.rank.dof(), 0, "a well-defined rectangle");
        assert!(implied(&sketch, Feature::Length(2)) && implied(&sketch, Feature::EqualLength(0, 2)));
        assert_eq!(sketch.test_rows(Feature::Midpoint(0)), None);
    }

    #[test]
    fn the_typed_values_are_near_the_measurements() {
        let mut sketch = sketch(false);
        for _ in 0..100 {
            let value = sketch.typed(1.234, 0.1);
            assert!((value - 1.234).abs() < 0.06, "{value}");
            let angle = sketch.typed_angle(1.0);
            assert!((angle - 1.0).abs() < 0.06, "{angle}");
        }
        assert_eq!(self::sketch(true).typed(1.234, 0.1), 1.234);
    }

    #[test]
    fn the_same_seed_gives_the_same_scenario() {
        for seed in [0, 1, 42, u64::MAX] {
            let a = generate(seed, 20);
            assert_eq!(a, generate(seed, 20));
            let text = serde_json::to_string(&a).unwrap();
            assert_eq!(text, serde_json::to_string(&generate(seed, 20)).unwrap());
            assert_eq!(
                Scenario::from_json(&text).unwrap(),
                a,
                "the JSON gives the same scenario"
            );
        }
        assert_ne!(generate(1, 20), generate(2, 20));
    }

    #[test]
    fn each_generated_scenario_is_valid() {
        let mut types = BTreeSet::new();
        for seed in 0..300 {
            for size in [3, 8, 30] {
                for scenario in [generate(seed, size), generate_exact(seed, size)] {
                    validate(&scenario).unwrap_or_else(|e| panic!("{}: {e}", scenario.name));
                    let count = scenario.geometry.len();
                    assert!(
                        (MIN_GEOMETRIES..=size).contains(&count),
                        "{}: {count} geometries",
                        scenario.name
                    );
                    assert_eq!(scenario.profile, Profile::ComsolBatch);
                    assert!(
                        scenario.steps.iter().any(|s| matches!(s, Step::ReEvaluate { .. })),
                        "{}: no solve",
                        scenario.name
                    );
                    for spec in &scenario.dimensions {
                        if let EnumValue::Name(name) = &spec.d_type {
                            types.insert(name.clone());
                        }
                    }
                }
            }
        }
        for kind in [
            "DCM_COINCIDENT",
            "DCM_CONCENTRIC",
            "DCM_PARALLEL",
            "DCM_PERPENDICULAR",
            "DCM_TANGENT",
            "DCM_DISTANCE",
            "DCM_RADIUS",
            "DCM_ANGLE",
            "DCM_EQUAL_RADIUS",
            "DCM_EQUAL_DISTANCE",
            "DCM_SYMMETRIC",
            "DCM_MIDPOINT",
            "DCM_LOCK_DIRECTION",
        ] {
            assert!(types.contains(kind), "no model has {kind}");
        }
    }

    #[test]
    fn the_models_vary() {
        let scenarios: Vec<Scenario> = (0..200).map(|seed| generate(seed, 30)).collect();
        let total = |f: &dyn Fn(&Scenario) -> bool| scenarios.iter().filter(|s| f(s)).count();
        assert!(total(&|s| kinds(s)[2] > 0) > 20, "circles");
        assert!(total(&|s| kinds(s)[2] == 0) > 20, "no circle");
        assert!(
            total(&|s| s.steps.iter().any(|t| matches!(t, Step::SetValue { .. }))) > 20,
            "values"
        );
        assert!(
            total(&|s| s.steps.iter().any(|t| matches!(t, Step::Erase { .. }))) > 10,
            "erases"
        );
        assert!(
            total(&|s| s.steps.iter().any(|t| matches!(t, Step::SetShape { .. }))) > 10,
            "edits"
        );
        assert!(
            total(&|s| s.steps.iter().any(|t| matches!(t, Step::Fix { .. }))) > 50,
            "fixed points"
        );
        assert!(total(&|s| s.geometry.len() < 10) > 20, "small models");
        assert!(total(&|s| s.geometry.len() > 20) > 20, "large models");
    }

    /// Add the bytes of a text to an FNV-1a hash. O(n) in the bytes.
    fn fnv1a(hash: u64, text: &str) -> u64 {
        text.bytes()
            .fold(hash, |h, byte| (h ^ u64::from(byte)).wrapping_mul(0x0100_0000_01b3))
    }

    /// The JSON of the COMSOL models of 200 seeds in 3 sizes, and of their exact variants, has the hash of the
    /// generator of main a19103b. Thus a change of the generator does not change a COMSOL model.
    #[test]
    fn the_comsol_models_are_the_models_of_main() {
        let mut hash = 0xcbf2_9ce4_8422_2325;
        for seed in 0..200 {
            for size in [3, 8, 30] {
                for scenario in [generate(seed, size), generate_exact(seed, size)] {
                    hash = fnv1a(hash, &serde_json::to_string(&scenario).unwrap());
                }
            }
        }
        assert_eq!(hash, 0x33c4_0aae_736d_eaa3, "the hash is {hash:#018x}");
    }

    /// The JSON of the CAD sessions of 100 seeds in 3 sizes, and of their exact variants, has the hash of the
    /// generator of main 7e9c15b8. Thus the profile `wide`, which shares the code of the CAD profile, does not change
    /// a CAD session.
    #[test]
    fn the_cad_sessions_are_the_sessions_of_main() {
        let mut hash = 0xcbf2_9ce4_8422_2325;
        for seed in 0..100 {
            for size in [3, 8, 30] {
                for scenario in [
                    generate_with(GeneratorProfile::Cad, seed, size),
                    generate_exact_with(GeneratorProfile::Cad, seed, size),
                ] {
                    hash = fnv1a(hash, &serde_json::to_string(&scenario).unwrap());
                }
            }
        }
        assert_eq!(hash, 0xf056_a246_6f49_19c3, "the hash is {hash:#018x}");
    }

    #[test]
    fn each_profile_has_a_name_and_an_application() {
        for profile in GeneratorProfile::ALL {
            assert_eq!(GeneratorProfile::parse(profile.name()), Some(profile));
            assert_eq!(
                serde_json::to_string(&profile).unwrap(),
                format!("\"{}\"", profile.name())
            );
            assert_eq!(generate_with(profile, 3, 12).profile, profile.application());
        }
        assert_eq!(GeneratorProfile::parse("solidworks"), None);
        assert_eq!(GeneratorProfile::default(), GeneratorProfile::Comsol);
        assert_eq!(GeneratorProfile::Comsol.application(), Profile::ComsolBatch);
        assert_eq!(GeneratorProfile::Cad.application(), Profile::Oracle);
        assert_eq!(generate_with(GeneratorProfile::Comsol, 3, 12), generate(3, 12));
        assert_eq!(
            generate_exact_with(GeneratorProfile::Comsol, 3, 12),
            generate_exact(3, 12)
        );
    }

    #[test]
    fn validate_finds_a_step_on_an_erased_node() {
        let mut scenario = generate(3, 10);
        let line = scenario
            .geometry
            .iter()
            .find(|g| matches!(g.shape, Shape::Line { .. }))
            .map_or(0, |g| g.id);
        scenario.steps.push(Step::Erase { id: line });
        scenario.steps.push(Step::Status { id: line });
        assert!(validate(&scenario).unwrap_err().contains("not in the system"));
        let mut scenario = generate(3, 10);
        scenario.dimensions[0].value = f64::NAN;
        assert!(validate(&scenario).unwrap_err().contains("not finite"));
    }
}
