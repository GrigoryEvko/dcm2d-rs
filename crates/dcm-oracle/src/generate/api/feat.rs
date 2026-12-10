//! The profile `feat` of the generator (task C.1lm): dense sessions for the subsystems of the original that the other
//! profiles do not reach.
//!
//! A coverage audit of the original (`cargo xtask coverage`) and the research task R.2 found the subsystems that the
//! samples of the other profiles do not execute, and the trigger of each. A session of this profile has three parts:
//!
//! 1. The session switches, as the first steps: the backdoor `DCM2_set_use_t_nodes(1)` before the adds (the original
//!    selects the class of a d node at its add), option 1038100 (`FX2D_BEHAVIOUR`), the backdoors
//!    `DCM2_set_curve_length_scaling(1)` and `DCM2_set_verify_derivatives(1)`, and `DCM2_set_all_numerical`.
//! 2. Three to six dense islands, each with its trigger: t nodes on curves, the model of `FX2D_BEHAVIOUR`, circular
//!    patterns with closed loops, curve lengths on one curve, the curve length solver, an ellipse with five conditions,
//!    the types and durations of the interpolation conditions, conics with constraints, parametric and offset curves
//!    with a dependence, sets with members, the shapes (symmetries, chains of equal distances, tangents of curves,
//!    relative transforms), a model of each curve type for the first-order analysis, and periodic splines with a
//!    parametric curve with discontinuities. The sizes, the positions, and the mix of constraints are random.
//! 3. Ten to thirty actions on the whole model: solves, new values, drags with each solving mode, undos, erases and adds
//!    again, statuses, `DCM_constraint_balance`, `DCM_degree_of_singularity`, the satisfied tests, the measured values,
//!    the help parameters, the enquiries of the curves, and at the end the journal and the debug transmit file.
//!
//! Only the first island calls the backdoor `DCM2_test_FO_generation`, because it crashed the original on a model of
//! several islands.
//!
//! Some sessions start with the CAD model of their seed (refer to `cad::model`). The profile has its own stream of
//! random numbers (the seed with a salt of its own), thus no other profile changes.
//!
//! The original refuses some adds: a curve length on a circle, an interpolating spline that `is_spline` (0x99a040)
//! rejects (three conditions, a `DERIV1_DIR`, or a curvature), a coincidence of a circle of zero
//! radius and a line, a midpoint of lines, an identical constraint on one conic, a lock of the center of a scalable
//! set, and a pattern of two sets. The generator adds such a node without a record in the set of nodes in the system,
//! thus no later step uses it.

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use super::*;
use crate::scenario::{Drag, InterpolationSpec};

/// The value that changes the seed into the seed of the islands and the actions.
const SALT: u64 = 0xfea7_c0de_5e55_0003;

/// The mangled name of `DCM2_set_use_t_nodes(void *, int)` (0x2b2ea0).
const USE_T_NODES: &str = "_Z20DCM2_set_use_t_nodesPvi";

/// The mangled name of `DCM2_set_curve_length_scaling(void *, int)`.
const CURVE_LENGTH_SCALING: &str = "_Z29DCM2_set_curve_length_scalingPvi";

/// The mangled name of `DCM2_set_verify_derivatives(void *, int)`.
const VERIFY_DERIVATIVES: &str = "_Z27DCM2_set_verify_derivativesPvi";

/// The mangled name of `DCM2_test_FO_generation(void *, DCM_solving_mode)`.
const TEST_FO: &str = "_Z23DCM2_test_FO_generationPv16DCM_solving_mode";

/// The key of option 1038100 (`FX2D_BEHAVIOUR`).
const FX2D: i32 = 1_038_100;

/// The callbacks that each session registers in addition to the callbacks of the CAD profile: the alignments of the
/// directed distances, the normals, and the equal derivatives, and the 2D patterns.
const EXTRA_CALLBACKS: [&str; 5] = [
    "directed_distance",
    "normal_alignment",
    "equal_derivative_alignment",
    "pattern_2d_multipliers",
    "pattern_2d_value_update",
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

/// The dimension types whose value an action can change, with `true` for an angle.
const VALUE_TYPES: [(&str, bool); 9] = [
    ("DCM_DISTANCE", false),
    ("DCM_RADIUS", false),
    ("DCM_CURVE_LENGTH", false),
    ("DCM_MAJOR_RADIUS", false),
    ("DCM_MINOR_RADIUS", false),
    ("DCM_ARC_LENGTH", false),
    ("DCM_ANGLE", true),
    ("DCM_PATTERN_VALUE", true),
    ("DCM_CONIC_RHO", true),
];

/// The dimension types that an erase and an add again can use: the original never refuses them on points, lines, and
/// circles.
const ERASABLE_TYPES: [&str; 9] = [
    "DCM_DISTANCE",
    "DCM_RADIUS",
    "DCM_ANGLE",
    "DCM_COINCIDENT",
    "DCM_TANGENT",
    "DCM_PARALLEL",
    "DCM_PERPENDICULAR",
    "DCM_EQUAL_RADIUS",
    "DCM_PATTERNED",
];

/// The length of a polyline. O(n) in the points.
fn polyline(points: &[Vec2]) -> f64 {
    points.windows(2).map(|pair| distance(pair[0], pair[1])).sum()
}

/// The perimeter of an ellipse with the radii `a` and `b` (the second formula of Ramanujan).
fn perimeter(a: f64, b: f64) -> f64 {
    let ratio = (a - b) / (a + b);
    let h = ratio * ratio;
    PI * (a + b) * (1.0 + 3.0 * h / (10.0 + maths::sqrt(4.0 - 3.0 * h)))
}

/// The clamped uniform knots of a spline with `count` control points and the degree `degree`. The count must be more
/// than the degree.
fn clamped_knots(count: usize, degree: usize) -> Vec<f64> {
    let inner = count - degree - 1;
    let mut knots = vec![0.0; degree + 1];
    knots.extend((1..=inner).map(|i| snap(i as f64 / (inner + 1) as f64, 1e-6)));
    knots.extend(std::iter::repeat_n(1.0, degree + 1));
    knots
}

/// Return an interpolation condition.
fn condition(node: Option<u32>, vector: Vec2, parameter: f64, kind: &str, duration: &str) -> InterpolationSpec {
    InterpolationSpec {
        node,
        vector,
        parameter,
        kind: name(&format!("DCM_BS_ITYPE_{kind}")),
        duration: name(&format!("DCM_BS_IDURATION_{duration}")),
    }
}

/// The state of the generator of one session of the profile.
struct Feat {
    /// The state of the API generator: the scenario, the nodes, and the random numbers
    api: Api,
    /// The session calls `DCM2_set_use_t_nodes(1)` before the adds
    t_nodes: bool,
    /// The session sets option 1038100
    fx2d: bool,
    /// The session calls `DCM2_set_curve_length_scaling(1)`
    scaling: bool,
    /// The first island of the session is the model of the first-order analysis, which calls
    /// `DCM2_test_FO_generation`
    fo: bool,
    /// The geometries that a geometry, a pattern, or a set needs. An erase does not erase them
    held: BTreeSet<u32>,
    /// The value of each dimension of [`VALUE_TYPES`], with `true` for an angle
    values: BTreeMap<u32, (f64, bool)>,
}

impl Feat {
    // The helpers of the islands.

    /// Return a point of the current island at the offset (x, y), on a grid of 0.001.
    fn at(&self, x: f64, y: f64) -> Vec2 {
        let p = self.api.at(x, y);
        [snap(p[0], 1e-3), snap(p[1], 1e-3)]
    }

    /// Return a random change in [−k, k) on a grid of 0.001.
    fn jitter(&mut self, k: f64) -> f64 {
        snap(self.api.rng.range(-k, k), 1e-3)
    }

    /// Return a random value in [low, high) on a grid of 0.01.
    fn pick_value(&mut self, low: f64, high: f64) -> f64 {
        self.api.value(low, high, 0.01)
    }

    /// Add a point at the offset (x, y) to the scenario, with no step.
    fn point(&mut self, x: f64, y: f64) -> u32 {
        let p = self.at(x, y);
        self.api.geometry(Shape::Point(p))
    }

    /// Add a point at the offset (x, y) with a random change of at most `k` in each coordinate to the scenario, with no
    /// step.
    fn rough(&mut self, x: f64, y: f64, k: f64) -> u32 {
        let (dx, dy) = (self.jitter(k), self.jitter(k));
        self.point(x + dx, y + dy)
    }

    /// Add a point at the absolute position `p` to the scenario, with no step.
    fn point_at(&mut self, p: Vec2) -> u32 {
        self.api.geometry(Shape::Point([snap(p[0], 1e-3), snap(p[1], 1e-3)]))
    }

    /// Add a line through the offset (x, y) with the direction `direction` to the scenario, with no step.
    fn line(&mut self, x: f64, y: f64, direction: Vec2) -> u32 {
        let point = self.at(x, y);
        let length = norm(direction);
        self.api.geometry(Shape::Line {
            point,
            direction: [snap(direction[0] / length, 1e-6), snap(direction[1] / length, 1e-6)],
        })
    }

    /// Add a circle with the center at the offset (x, y) to the scenario, with no step.
    fn circle(&mut self, x: f64, y: f64, radius: f64) -> u32 {
        let center = self.at(x, y);
        self.api.geometry(Shape::Circle {
            center,
            radius: snap(radius, 1e-3),
        })
    }

    /// Add an ellipse with the center at the offset (x, y) and its major axis at `degrees` to the scenario, with no
    /// step.
    fn ellipse(&mut self, x: f64, y: f64, degrees: f64, major: f64, minor: f64) -> u32 {
        let center = self.at(x, y);
        let u = unit_at(degrees);
        self.api.geometry(Shape::Ellipse {
            center,
            direction: [snap(u[0], 1e-6), snap(u[1], 1e-6)],
            major_radius: snap(major, 1e-3),
            minor_radius: snap(minor, 1e-3),
        })
    }

    /// Add a dimension to the scenario, with no step, and remember the value of a type of [`VALUE_TYPES`].
    fn dim(&mut self, kind: &str, value: f64, geometry: Vec<u32>) -> u32 {
        let id = self.api.dimension(kind, value, geometry);
        if let Some((_, angle)) = VALUE_TYPES.iter().find(|(text, _)| *text == kind) {
            self.values.insert(id, (value, *angle));
        }
        id
    }

    /// Add a dimension with a help parameter on each geometry of `helps` to the scenario, with no step.
    fn helped(&mut self, kind: &str, value: f64, geometry: Vec<u32>, helps: &[(u32, f64)]) -> u32 {
        let id = self.dim(kind, value, geometry);
        let spec = self.api.dimension_mut(id);
        for &(g, t) in helps {
            spec.help_parameters.insert(g, snap(t, 1e-4));
        }
        id
    }

    /// Give the answer `DCM_DIMENSION_NON_RIGID` to the dimension `id`.
    fn non_rigid(&mut self, id: u32) {
        self.api
            .dimension_mut(id)
            .answers
            .insert("dimension_rigid".to_owned(), name("DCM_DIMENSION_NON_RIGID"));
    }

    /// Add a p node at the end `end` (`ONE` or `TWO`) of the dimension `d` to the scenario, with no step.
    fn end_node(&mut self, d: u32, end: &str) -> u32 {
        let id = self.api.parameter(d, None, None);
        if let Some(spec) = self.api.scenario.parameters.last_mut() {
            spec.end = Some(name(&format!("DCM_CONSTRAINT_END_{end}")));
        }
        id
    }

    /// Add a spline of the control nodes `nodes` to the scenario, with no step. The spline needs the nodes.
    fn node_spline(&mut self, rigidity: &str, nodes: Vec<u32>) -> u32 {
        let degree = if nodes.len() > 3 { 3 } else { 2 };
        self.held.extend(nodes.iter().copied());
        self.api.geometry(Shape::Spline(SplineSpec {
            rigidity: name(rigidity),
            periodic: false,
            dependence: None,
            parameterisation: None,
            degree: degree as i32,
            knots: clamped_knots(nodes.len(), degree),
            control_points: Vec::new(),
            control_nodes: nodes,
            weights: Vec::new(),
            interpolation: Vec::new(),
            period_end: None,
        }))
    }

    /// Add a spline of the control points `points` (absolute positions) to the scenario, with no step.
    fn point_spline(&mut self, rigidity: &str, points: Vec<Vec2>) -> u32 {
        let degree = if points.len() > 3 { 3 } else { 2 };
        self.api.geometry(Shape::Spline(SplineSpec {
            rigidity: name(rigidity),
            periodic: false,
            dependence: None,
            parameterisation: None,
            degree: degree as i32,
            knots: clamped_knots(points.len(), degree),
            control_points: points,
            control_nodes: Vec::new(),
            weights: Vec::new(),
            interpolation: Vec::new(),
            period_end: None,
        }))
    }

    /// Add an interpolating spline of degree 3 with the conditions `conditions` to the scenario, with no step. The
    /// spline needs the nodes of its conditions. A periodic spline has its conditions in the parameters 0 to 1, and the
    /// period ends at 1.
    fn interpolating(&mut self, rigidity: &str, periodic: bool, conditions: Vec<InterpolationSpec>) -> u32 {
        self.held.extend(conditions.iter().filter_map(|c| c.node));
        self.api.geometry(Shape::Spline(SplineSpec {
            rigidity: name(rigidity),
            periodic,
            dependence: Some(name("DCM_BS_DEPENDENCE_INTERP")),
            parameterisation: Some(name("DCM_BS_PARAMETERISATION_CHORD_LENGTH")),
            degree: 3,
            knots: Vec::new(),
            control_points: Vec::new(),
            control_nodes: Vec::new(),
            weights: Vec::new(),
            interpolation: conditions,
            period_end: periodic.then_some(1.0),
        }))
    }

    /// Add a parametric curve of a JSON text to the scenario, with no step. The curve needs its point `follow`.
    fn parametric(&mut self, spec: &serde_json::Value) -> u32 {
        self.api.register(&PARAMETRIC_CALLBACKS);
        let curve: ParametricSpec = serde_json::from_value(spec.clone())
            .unwrap_or_else(|error| unreachable!("the parametric curve of the island is valid: {error}"));
        if let Some(follow) = curve.follow {
            self.held.insert(follow);
        }
        self.api.geometry(Shape::Parametric(Box::new(curve)))
    }

    /// Return the length of a parametric curve from the parameter `a` to `b`, from 64 chords. O(1).
    fn parametric_length(&self, id: u32, a: f64, b: f64) -> f64 {
        let Some(Shape::Parametric(curve)) = self.api.scenario.geometry.iter().find(|g| g.id == id).map(|g| &g.shape)
        else {
            return 1.0;
        };
        let points: Vec<Vec2> = (0..=64)
            .map(|k| curve.evaluate(a + (b - a) * f64::from(k) / 64.0)[0])
            .collect();
        polyline(&points)
    }

    /// Add a conic to the scenario, with no step. The conic needs its control nodes.
    fn conic(&mut self, spec: ConicSpec) -> u32 {
        self.api.register(&CONIC_CALLBACKS);
        self.held.extend(spec.control_nodes.iter().copied());
        self.api.geometry(Shape::Conic(spec))
    }

    /// Push a step that the original refuses: the add of a node that gives null. The node does not go into the set of
    /// the nodes in the system, thus no later step uses it.
    fn refused(&mut self, id: u32) {
        self.values.remove(&id);
        self.api.scenario.steps.push(Step::Add { id });
    }

    /// Add a curve length on one curve with the value `length` times a random factor near 1, and sometimes p nodes at
    /// its ends with fixes. Return the id of the dimension.
    fn curve_length(&mut self, curve: u32, length: f64, ends: f64) -> u32 {
        let factor = self.api.rng.range(0.9, 1.15);
        let d = self.dim("DCM_CURVE_LENGTH", snap(length * factor, 0.01), vec![curve, curve]);
        self.api.add_all(&[d]);
        if self.api.rng.chance(ends) {
            let one = self.end_node(d, "ONE");
            let two = self.end_node(d, "TWO");
            self.api.add_all(&[one, two]);
            if self.api.rng.chance(0.8) {
                self.api.fix_all(&[one]);
            }
            if self.api.rng.chance(0.7) {
                self.api.fix_all(&[two]);
            }
        }
        d
    }

    // The islands.

    /// Trigger 1, the t nodes: two flexible splines with a shared control node, curve lengths, equal derivatives at
    /// the join, help parameters on an ellipse with p nodes and an equal parameter, and a normal and a tangent. With
    /// `DCM2_set_use_t_nodes(1)`, `add_d` makes t nodes (`DCM2_make_t_curve_length_d_node`,
    /// `DCM2_make_t_equal_derivative_d_node`, `make_fixed_parameter`, `make_equal_t`).
    fn t_node_island(&mut self) {
        let base = self.point(0.0, 0.0);
        let axis = self.line(0.0, 0.0, [1.0, 0.0]);
        self.api.add_all(&[base, axis]);
        self.api.fix_all(&[base, axis]);
        let start = [self.pick_value(1.5, 3.0), self.pick_value(-0.6, -0.1)];
        let shared = self.point(start[0], start[1]);
        let mut first = vec![start];
        let mut second = vec![start];
        for k in 1..self.api.rng.between(4, 5) {
            let k = k as f64;
            first.push([
                start[0] - 0.6 * k + self.jitter(0.15),
                start[1] - 0.5 + self.jitter(0.3),
            ]);
            second.push([
                start[0] + 0.5 * k + self.jitter(0.15),
                start[1] + 0.8 + self.jitter(0.4),
            ]);
        }
        let first_nodes: Vec<u32> = std::iter::once(shared)
            .chain(first[1..].iter().map(|p| self.point(p[0], p[1])))
            .collect();
        let second_nodes: Vec<u32> = std::iter::once(shared)
            .chain(second[1..].iter().map(|p| self.point(p[0], p[1])))
            .collect();
        self.api.add_all(&first_nodes);
        self.api.add_all(&second_nodes[1..]);
        self.api.fix_all(&[shared]);
        let s1 = self.node_spline("DCM_BS_RIGIDITY_FLEXIBLE", first_nodes.clone());
        let s2 = self.node_spline("DCM_BS_RIGIDITY_FLEXIBLE", second_nodes);
        self.api.add_all(&[s1, s2]);
        self.curve_length(s1, 0.9 * polyline(&first), 0.2);
        if self.api.rng.chance(0.4) {
            self.curve_length(s2, 0.9 * polyline(&second), 0.2);
        }
        let equal = [
            "DCM_EQUAL_DIRECTION",
            "DCM_EQUAL_CURVATURE",
            "DCM_EQUAL_FIRST_DERIVATIVE",
            "DCM_EQUAL_SECOND_DERIVATIVE",
            "DCM_EQUAL_CURVATURE_DERIVATIVE",
        ];
        for _ in 0..self.api.rng.between(1, 3) {
            let kind = equal[self.api.rng.weighted(&[0.4, 0.25, 0.15, 0.1, 0.1])];
            let d = if self.api.rng.chance(0.75) {
                self.helped(kind, 0.0, vec![s1, s2], &[(s1, 0.0), (s2, 0.0)])
            } else {
                let t = self.pick_value(0.2, 0.8);
                self.helped(kind, 0.0, vec![s1, s1], &[(s1, t)])
            };
            self.api.add_all(&[d]);
        }
        if self.api.rng.chance(0.5) {
            let last = *first_nodes.last().unwrap_or(&shared);
            let gap = self.pick_value(0.3, 1.0);
            let d = self.dim("DCM_DISTANCE", gap, vec![last, axis]);
            self.api.add_all(&[d]);
        }
        // An ellipse that touches the axis at its lowest point, with two points on it and their p nodes.
        let (a, b) = (self.pick_value(1.5, 2.5), self.pick_value(0.7, 1.2));
        let cx = -a - self.pick_value(1.0, 2.0);
        let ellipse = self.ellipse(cx, b, 0.0, a, b);
        let t1 = self.pick_value(-0.4, 0.4);
        let t2 = self.pick_value(1.2, 2.0);
        let p1 = self.point(cx + a * maths::cos(t1) + 0.05, b + b * maths::sin(t1));
        let p2 = self.point(cx + a * maths::cos(t2), b + b * maths::sin(t2) + 0.05);
        let bottom = self.point(cx, 0.0);
        self.api.add_all(&[ellipse, p1, p2, bottom]);
        let on1 = self.helped("DCM_COINCIDENT", 0.0, vec![p1, ellipse], &[(ellipse, t1)]);
        let on2 = self.helped("DCM_COINCIDENT", 0.0, vec![p2, ellipse], &[(ellipse, t2)]);
        let tangent = self.helped("DCM_TANGENT", 0.0, vec![axis, ellipse], &[(ellipse, 1.5 * PI)]);
        let low = self.helped("DCM_COINCIDENT", 0.0, vec![bottom, ellipse], &[(ellipse, 1.5 * PI)]);
        self.api.add_all(&[on1, on2, tangent, low]);
        if self.api.rng.chance(0.6) {
            let q1 = self.api.parameter(on1, Some(ellipse), None);
            let q2 = self.api.parameter(on2, Some(ellipse), None);
            self.api.add_all(&[q1, q2]);
            if self.api.rng.chance(0.7) {
                let equal = self.dim("DCM_EQUAL_PARAMETER", 0.0, vec![q1, q2]);
                self.api.add_all(&[equal]);
            } else {
                self.api.fix_all(&[q1]);
            }
        }
        if self.api.rng.chance(0.5) {
            self.curve_length(ellipse, perimeter(a, b), 0.0);
        }
        // A circle with a tangent line through a point on it, and the line normal to the second spline.
        if self.api.rng.chance(0.6) {
            let r = self.pick_value(0.6, 1.2);
            let circle = self.circle(0.0, 3.0, r);
            let on = self.point(r, 3.0);
            let line = self.line(r, 3.0, [0.0, 1.0]);
            self.api.add_all(&[circle, on, line]);
            let tangent = self.dim("DCM_TANGENT", 0.0, vec![line, circle]);
            let coincident = self.dim("DCM_COINCIDENT", 0.0, vec![on, circle]);
            let normal = self.helped("DCM_NORMAL", 0.0, vec![line, s2], &[(s2, 0.5)]);
            self.api.add_all(&[tangent, coincident, normal]);
        }
    }

    /// Trigger 2, the model of option 1038100: a rectangle of points and lines, a circle tangent to two sides, a second
    /// circle tangent to the first and to a side, a point at a distance from the circle, and an ellipse with a point and
    /// a tangent, with non-rigid dimensions. With the option, `prune_overconstrained` calls `process_defined_classes`
    /// and `DCM2_constrained_to_excited`.
    fn fx2d_island(&mut self) {
        let (w, h) = (self.pick_value(3.0, 5.0), self.pick_value(2.0, 4.0));
        let corners = [
            [0.0, 0.0],
            [w + self.jitter(0.1), self.jitter(0.1)],
            [w + self.jitter(0.1), h + self.jitter(0.1)],
            [self.jitter(0.1), h + self.jitter(0.1)],
        ];
        let points: Vec<u32> = corners.iter().map(|c| self.point(c[0], c[1])).collect();
        let lines = vec![
            self.line(0.0, 0.0, [1.0, 0.0]),
            self.line(w, 0.0, [0.0, 1.0]),
            self.line(w, h, [-1.0, 0.0]),
            self.line(0.0, h, [0.0, -1.0]),
        ];
        self.api.add_all(&points);
        self.api.add_all(&lines);
        let mut dims = Vec::new();
        for k in 0..4 {
            dims.push(self.dim("DCM_COINCIDENT", 0.0, vec![points[k], lines[k]]));
            dims.push(self.dim("DCM_COINCIDENT", 0.0, vec![points[(k + 1) % 4], lines[k]]));
        }
        dims.push(self.dim("DCM_PERPENDICULAR", 0.0, vec![lines[0], lines[1]]));
        dims.push(self.dim("DCM_PARALLEL", 0.0, vec![lines[0], lines[2]]));
        let width = self.dim("DCM_DISTANCE", snap(w, 0.01), vec![points[0], points[1]]);
        self.non_rigid(width);
        dims.push(width);
        let r = snap(0.25 * w.min(h) + self.jitter(0.1), 0.01);
        let circle = self.circle(r + 0.1, r + 0.1, r * 0.9);
        let free = self.point(r + 1.5, r + 0.5);
        self.api.add_all(&[circle, free]);
        dims.push(self.dim("DCM_TANGENT", 0.0, vec![circle, lines[0]]));
        dims.push(self.dim("DCM_TANGENT", 0.0, vec![circle, lines[3]]));
        let radius = self.dim("DCM_RADIUS", r, vec![circle]);
        self.non_rigid(radius);
        let away = self.pick_value(0.8, 1.5);
        let gap = self.dim("DCM_DISTANCE", away, vec![free, circle]);
        self.non_rigid(gap);
        dims.extend([radius, gap]);
        if self.api.rng.chance(0.6) {
            let small = self.circle(w - 0.5, h - 1.0, 0.5);
            self.api.add_all(&[small]);
            dims.push(self.dim("DCM_TANGENT", 0.0, vec![small, circle]));
            dims.push(self.dim("DCM_TANGENT", 0.0, vec![small, lines[1]]));
        }
        if self.api.rng.chance(0.7) {
            let (a, b) = (self.pick_value(1.0, 1.8), self.pick_value(0.5, 0.9));
            let ellipse = self.ellipse(w + a + 0.05, 1.0, 0.0, a, b);
            let on = self.point(w + 2.0 * a, 1.0);
            self.api.add_all(&[ellipse, on]);
            dims.push(self.helped("DCM_COINCIDENT", 0.0, vec![on, ellipse], &[(ellipse, 0.0)]));
            dims.push(self.helped("DCM_TANGENT", 0.0, vec![ellipse, lines[1]], &[(ellipse, PI)]));
        }
        self.api.add_all(&dims);
        self.api.fix_all(&[points[0]]);
    }

    /// Trigger 3, the circular patterns: a pattern on a point or on a circle, a ring of three to eight instances
    /// (points, circles, or lines) with a closed loop of `DCM_PATTERNED` in most islands, and sometimes a symmetry and a
    /// pattern with a multiplier of 2. `DCM2_make_pattern_node` (0x7a0020) and
    /// `DCM2_determine_closed_circular_patterns` (0x7d68a0).
    fn circular_island(&mut self) {
        self.api.register(&PATTERN_CALLBACKS);
        let on_circle = self.api.rng.chance(0.3);
        let center = self.point(0.0, 0.0);
        let hub = if on_circle {
            let r = self.pick_value(0.3, 0.8);
            self.circle(0.0, 0.0, r)
        } else {
            center
        };
        let pattern = self.api.id();
        self.api.add_all(&[center]);
        if on_circle {
            self.api.add_all(&[hub]);
            let concentric = self.dim("DCM_CONCENTRIC", 0.0, vec![center, hub]);
            self.api.add_all(&[concentric]);
        }
        self.api.fix_all(&[center]);
        self.api.pattern(pattern, PatternKind::Pattern, vec![hub], None);
        self.held.insert(hub);
        let k = self.api.rng.between(3, 8);
        let ring = self.pick_value(1.5, 3.0);
        let start = self.api.rng.range(0.0, 360.0);
        let step = 360.0 / k as f64;
        let kind = self.api.rng.weighted(&[0.6, 0.25, 0.15]);
        let mut instances = Vec::with_capacity(k);
        for i in 0..k {
            let angle = start + step * i as f64 + self.api.rng.range(-2.0, 2.0);
            let p = scale(unit_at(angle), ring);
            let small = 0.3 + self.jitter(0.02);
            let id = match kind {
                0 => self.point(p[0], p[1]),
                1 => self.circle(p[0], p[1], small),
                _ => self.line(p[0], p[1], unit_at(angle + 90.0)),
            };
            instances.push(id);
        }
        self.api.add_all(&instances);
        self.api.add_all(&[pattern]);
        let closed = self.api.rng.chance(0.65);
        let links = if closed { k } else { k - 1 };
        let mut dims = Vec::new();
        for i in 0..links {
            let d = self.dim(
                "DCM_PATTERNED",
                0.0,
                vec![instances[i], instances[(i + 1) % k], pattern],
            );
            self.api.dimension_mut(d).multipliers = vec![1];
            dims.push(d);
        }
        let mut value = TAU / k as f64;
        if self.api.rng.chance(0.15) {
            value += 0.02;
        }
        dims.push(self.dim("DCM_PATTERN_VALUE", value, vec![pattern]));
        match kind {
            0 | 1 => dims.push(self.dim("DCM_DISTANCE", snap(ring, 0.01), vec![center, instances[0]])),
            _ => {
                let p = scale(unit_at(start), ring);
                let foot = self.point(p[0], p[1]);
                self.api.add_all(&[foot]);
                dims.push(self.dim("DCM_COINCIDENT", 0.0, vec![foot, instances[0]]));
                dims.push(self.dim("DCM_DISTANCE", snap(ring, 0.01), vec![center, foot]));
            }
        }
        if kind == 1 && self.api.rng.chance(0.6) {
            dims.push(self.dim("DCM_RADIUS", 0.3, vec![instances[0]]));
        }
        if kind == 0 && k >= 4 && self.api.rng.chance(0.4) {
            let axis = self.line(0.0, 0.0, unit_at(start));
            self.api.add_all(&[axis]);
            self.api.fix_all(&[axis]);
            dims.push(self.dim("DCM_SYMMETRIC", 0.0, vec![instances[1], instances[k - 1], axis]));
        }
        self.api.add_all(&dims);
        if kind == 0 && k >= 4 && self.api.rng.chance(0.25) {
            let d = self.dim("DCM_PATTERNED", 0.0, vec![instances[0], instances[2], pattern]);
            self.api.dimension_mut(d).multipliers = vec![2];
            self.api.add_all(&[d]);
        }
    }

    /// Trigger 4, the curve length on one curve: `DCM_add_d(app, g, g)` on one to three curves of a spline, an
    /// ellipse, a parametric curve, a conic, or (refused) a circle, and sometimes an equal direction on one spline.
    fn curve_length_island(&mut self) {
        let count = self.api.rng.between(1, 3);
        let mut kinds: Vec<usize> = (0..6).collect();
        for slot in 0..count {
            self.api.origin[1] += 4.0 * slot as f64;
            let kind = kinds.swap_remove(self.api.rng.weighted(&vec![1.0; kinds.len()]));
            match kind {
                0 | 1 => {
                    let n = self.api.rng.between(4, 6);
                    let points: Vec<Vec2> = (0..n)
                        .map(|i| {
                            let x = i as f64 * 0.7;
                            [x + self.jitter(0.1), 0.6 * maths::sin(x) + self.jitter(0.2)]
                        })
                        .collect();
                    let length = polyline(&points);
                    let spline = if kind == 0 {
                        let nodes: Vec<u32> = points.iter().map(|p| self.point(p[0], p[1])).collect();
                        self.api.add_all(&nodes);
                        self.api.fix_all(&nodes[..1]);
                        self.node_spline("DCM_BS_RIGIDITY_FLEXIBLE", nodes)
                    } else {
                        let absolute: Vec<Vec2> = points.iter().map(|p| self.at(p[0], p[1])).collect();
                        let rigidity = ["DCM_BS_RIGIDITY_FLEXIBLE", "DCM_BS_RIGIDITY_SCALABLE"][self.api.rng.below(2)];
                        self.point_spline(rigidity, absolute)
                    };
                    self.api.add_all(&[spline]);
                    self.curve_length(spline, 0.95 * length, 0.3);
                    if self.api.rng.chance(0.3) {
                        let t = self.pick_value(0.0, 1.0);
                        let d = self.helped("DCM_EQUAL_DIRECTION", 0.0, vec![spline, spline], &[(spline, t)]);
                        self.api.add_all(&[d]);
                    }
                }
                2 => {
                    let (a, b) = (self.pick_value(1.5, 2.5), self.pick_value(0.6, 1.4));
                    let turn = self.api.rng.range(0.0, 180.0);
                    let ellipse = self.ellipse(0.0, 0.0, turn, a, b);
                    self.api.add_all(&[ellipse]);
                    if self.api.rng.chance(0.5) {
                        let center = self.point(0.0, 0.0);
                        self.api.add_all(&[center]);
                        self.api.fix_all(&[center]);
                        let d = self.dim("DCM_CONCENTRIC", 0.0, vec![center, ellipse]);
                        self.api.add_all(&[d]);
                    }
                    self.curve_length(ellipse, perimeter(a, b), 0.0);
                }
                3 => {
                    let c2 = self.pick_value(0.3, 0.8);
                    let origin = self.at(0.0, 0.0);
                    let spec = serde_json::json!({
                        "origin": origin, "x": [0.0, 1.0], "y": [0.0, 0.0, c2], "limits": [-1.0, 1.0]
                    });
                    let curve = self.parametric(&spec);
                    self.api.add_all(&[curve]);
                    if self.api.rng.chance(0.5) {
                        self.api.fix_all(&[curve]);
                    }
                    let length = self.parametric_length(curve, -1.0, 1.0);
                    self.curve_length(curve, length, 0.2);
                }
                4 => {
                    let rho = self.pick_value(0.3, 0.7);
                    let corners = [self.at(0.0, 0.0), self.at(1.0, 1.5), self.at(2.0, 0.0)];
                    let conic = self.conic(ConicSpec {
                        kind: name("DCM_CONIC_TYPE_BEZIER"),
                        shape: None,
                        rigidity: name("DCM_CONIC_RIGIDITY_FLEXIBLE"),
                        rho: Some(rho),
                        control_points: corners.to_vec(),
                        control_nodes: Vec::new(),
                    });
                    self.api.add_all(&[conic]);
                    self.curve_length(conic, 0.9 * polyline(&corners), 0.0);
                }
                _ => {
                    // The original refuses a curve length on a circle.
                    let r = self.pick_value(0.8, 1.5);
                    let circle = self.circle(0.0, 0.0, r);
                    self.api.add_all(&[circle]);
                    let d = self.dim("DCM_CURVE_LENGTH", snap(TAU * r, 0.01), vec![circle, circle]);
                    self.refused(d);
                }
            }
        }
    }

    /// Trigger 5, the curve length solver: a flexible interpolating spline through three to six points, a curve
    /// length on it, and fixed p nodes at its two ends, and sometimes a scalable spline of control points with the
    /// same. With `DCM2_set_curve_length_scaling(1)`, the original solves it with `DCM2_curve_length_solver`.
    fn curve_length_solver_island(&mut self) {
        let n = if self.api.rng.chance(0.1) {
            3
        } else {
            self.api.rng.between(4, 6)
        };
        let span = self.pick_value(2.5, 4.0);
        let points: Vec<Vec2> = (0..n)
            .map(|i| {
                let x = span * i as f64 / (n - 1) as f64;
                [x, 0.8 * maths::sin(PI * x / span) + self.jitter(0.2)]
            })
            .collect();
        let nodes: Vec<u32> = points.iter().map(|p| self.point(p[0], p[1])).collect();
        self.api.add_all(&nodes);
        let conditions: Vec<InterpolationSpec> = nodes
            .iter()
            .enumerate()
            .map(|(i, node)| {
                let t = snap(i as f64 / (n - 1) as f64, 1e-4);
                condition(Some(*node), [0.0, 0.0], t, "G_COI", "ALWAYS")
            })
            .collect();
        let spline = self.interpolating("DCM_BS_RIGIDITY_FLEXIBLE", false, conditions);
        if n < 4 {
            // `is_spline` rejects a spline of degree 3 with three conditions.
            self.refused(spline);
            return;
        }
        self.api.add_all(&[spline]);
        self.api.fix_all(&[nodes[0]]);
        if self.api.rng.chance(0.4) {
            self.api.fix_all(&[nodes[n - 1]]);
        }
        let length = snap(polyline(&points) * self.api.rng.range(1.0, 1.15), 0.01);
        let d = self.dim("DCM_CURVE_LENGTH", length, vec![spline, spline]);
        self.api.add_all(&[d]);
        let one = self.end_node(d, "ONE");
        let two = self.end_node(d, "TWO");
        self.api.add_all(&[one, two]);
        self.api.fix_all(&[one, two]);
        if self.api.rng.chance(0.5) {
            let corners = [
                self.at(0.0, 3.0),
                self.at(1.0, 4.0),
                self.at(2.0, 4.0),
                self.at(3.0, 3.0),
            ];
            let scalable = self.point_spline("DCM_BS_RIGIDITY_SCALABLE", corners.to_vec());
            self.api.add_all(&[scalable]);
            let length = self.dim(
                "DCM_CURVE_LENGTH",
                snap(polyline(&corners) * 1.1, 0.01),
                vec![scalable, scalable],
            );
            self.api.add_all(&[length]);
            let one = self.end_node(length, "ONE");
            let two = self.end_node(length, "TWO");
            self.api.add_all(&[one, two]);
            self.api.fix_all(&[one, two]);
        }
    }

    /// Trigger 6, an ellipse from five conditions on fixed geometry: points on it, tangent lines, and a tangent circle.
    /// `pre_solve_case_4` (0x86eee0) calls `DCM2_t_e_5g` and `DCM2_quadratic_curve_solver`.
    fn ellipse_five_island(&mut self) {
        let (a, b) = (self.pick_value(1.5, 3.0), self.pick_value(0.6, 1.3));
        let theta = self.api.rng.range(0.0, 180.0);
        let (u, v) = (unit_at(theta), unit_at(theta + 90.0));
        let at = |t: f64| add(scale(u, a * maths::cos(t)), scale(v, b * maths::sin(t)));
        let tangent = |t: f64| add(scale(u, -a * maths::sin(t)), scale(v, b * maths::cos(t)));
        let outward = |t: f64| {
            let n = add(scale(u, b * maths::cos(t)), scale(v, a * maths::sin(t)));
            scale(n, 1.0 / norm(n))
        };
        let (x, y) = (self.jitter(0.1), self.jitter(0.1));
        let drawn = theta + self.api.rng.range(-3.0, 3.0);
        let major = a * self.api.rng.range(0.95, 1.05);
        let minor = b * self.api.rng.range(0.95, 1.05);
        let ellipse = self.ellipse(x, y, drawn, major, minor);
        self.api.add_all(&[ellipse]);
        let circles = usize::from(self.api.rng.chance(0.4));
        let lines = self.api.rng.between(0, 5 - circles);
        let offset = self.api.rng.range(0.0, TAU);
        let mut kinds: Vec<usize> = std::iter::repeat_n(0, 5 - lines - circles)
            .chain(std::iter::repeat_n(1, lines))
            .chain(std::iter::repeat_n(2, circles))
            .collect();
        let mut dims = Vec::new();
        let mut fixed = Vec::new();
        for i in 0..5 {
            let t = offset + TAU * i as f64 / 5.0 + self.api.rng.range(-0.25, 0.25);
            let kind = kinds.swap_remove(self.api.rng.below(kinds.len()));
            let p = at(t);
            let help = t.rem_euclid(TAU);
            match kind {
                0 => {
                    let id = self.point(p[0], p[1]);
                    self.api.add_all(&[id]);
                    dims.push(self.helped("DCM_COINCIDENT", 0.0, vec![id, ellipse], &[(ellipse, help)]));
                    fixed.push(id);
                }
                1 => {
                    let id = self.line(p[0], p[1], tangent(t));
                    self.api.add_all(&[id]);
                    dims.push(self.helped("DCM_TANGENT", 0.0, vec![id, ellipse], &[(ellipse, help)]));
                    fixed.push(id);
                }
                _ => {
                    let r = self.pick_value(0.5, 2.0);
                    let c = add(p, scale(outward(t), r));
                    let id = self.circle(c[0], c[1], r);
                    self.api.add_all(&[id]);
                    dims.push(self.helped("DCM_TANGENT", 0.0, vec![id, ellipse], &[(ellipse, help)]));
                    fixed.push(id);
                }
            }
        }
        self.api.fix_all(&fixed);
        self.api.add_all(&dims);
    }

    /// Trigger 7, the types and durations of the interpolation conditions: two to four interpolating splines with
    /// conditions of a vector and no node (`COI`), first and second derivatives, a mid node of each duration, and
    /// sometimes a spline that `is_spline` rejects (a `DERIV1_DIR` and `DERIV1_LEN` pair, a curvature, or three
    /// conditions).
    fn interpolation_island(&mut self) {
        let durations = ["ALWAYS", "REFRESH_ONLY", "ALWAYS_NON_RIGID", "CREATION_ONLY"];
        for row in 0..self.api.rng.between(2, 4) {
            let y = 2.0 * row as f64;
            let width = self.pick_value(2.5, 3.5);
            let start = self.point(0.0, y);
            let rise = self.jitter(0.3);
            let end = self.point(width, y + rise);
            self.api.add_all(&[start, end]);
            let dir = [1.0, self.jitter(0.5)];
            let variant = self
                .api
                .rng
                .weighted(&[0.2, 0.17, 0.17, 0.13, 0.05, 0.05, 0.04, 0.15, 0.04]);
            let mut list = vec![condition(Some(start), [0.0, 0.0], 0.0, "G_COI", "ALWAYS")];
            let mut rigidity = "DCM_BS_RIGIDITY_FLEXIBLE";
            let mut rejected = false;
            match variant {
                0 => {
                    for k in 1..=self.api.rng.between(2, 3) {
                        let t = snap(k as f64 / 4.0, 1e-4);
                        let rise = self.jitter(0.2);
                        let p = self.at(width * t, y + 0.5 + rise);
                        let duration = durations[self.api.rng.below(3)];
                        list.push(condition(None, p, t, "COI", duration));
                    }
                }
                1 => {
                    list.push(condition(None, dir, 0.0, "DERIV1", "ALWAYS"));
                    if self.api.rng.chance(0.6) {
                        list.push(condition(None, [1.0, -dir[1]], 1.0, "DERIV1", "ALWAYS"));
                    } else {
                        list.push(condition(None, [0.0, 0.5], 1.0, "DERIV2", "ALWAYS"));
                    }
                }
                2 => {
                    let mid = self.point(width * 0.5, y + 0.4);
                    self.api.add_all(&[mid]);
                    let duration = durations[self.api.rng.below(4)];
                    list.push(condition(Some(mid), [0.0, 0.0], 0.5, "G_COI", duration));
                    list.push(condition(None, [1.0, 0.0], 0.5, "DERIV1", "ALWAYS"));
                    let duration = durations[self.api.rng.below(3)];
                    list.push(condition(None, [0.0, 1.0], 0.5, "DERIV2", duration));
                }
                3 => {
                    rigidity = "DCM_BS_RIGIDITY_SCALABLE";
                    list.push(condition(None, dir, 0.0, "DERIV1", "ALWAYS"));
                    list.push(condition(None, [1.0, -dir[1]], 1.0, "DERIV1", "ALWAYS"));
                }
                4 => {
                    rejected = true;
                    list.push(condition(None, [1.0, 0.0], 0.0, "DERIV1_DIR", "ALWAYS"));
                    list.push(condition(None, [2.0, 0.0], 0.0, "DERIV1_LEN", "ALWAYS"));
                }
                5 => {
                    rejected = true;
                    list.push(condition(None, [1.0, 0.0], 0.0, "DERIV1", "ALWAYS"));
                    list.push(condition(None, [0.0, 0.5], 0.0, "CURVATURE", "ALWAYS"));
                }
                6 => {
                    rejected = true;
                    let p = self.at(width * 0.5, y + 0.5);
                    list.push(condition(None, p, 0.5, "COI", "ALWAYS"));
                }
                7 => {
                    let p = self.at(width * 0.3, y + 0.6);
                    let q = self.at(width * 0.7, y + 0.4);
                    list.push(condition(None, p, 0.3, "COI", "ALWAYS_NON_RIGID"));
                    list.push(condition(None, q, 0.7, "COI", "REFRESH_ONLY"));
                    list.push(condition(None, [1.0, 0.0], 1.0, "DERIV1", "ALWAYS"));
                }
                _ => {
                    // A direction with no length: `is_spline` rejects it too.
                    rejected = true;
                    let mid = self.point(width * 0.5, y + 0.4);
                    self.api.add_all(&[mid]);
                    list.push(condition(None, dir, 0.0, "DERIV1_DIR", "ALWAYS"));
                    list.push(condition(Some(mid), [0.0, 0.0], 0.5, "G_COI", "ALWAYS"));
                }
            }
            list.push(condition(Some(end), [0.0, 0.0], 1.0, "G_COI", "ALWAYS"));
            let spline = self.interpolating(rigidity, false, list);
            if rejected {
                self.refused(spline);
                continue;
            }
            self.api.add_all(&[spline]);
            self.api.fix_all(&[start]);
            match self.api.rng.below(3) {
                0 => {
                    let d = self.dim("DCM_DISTANCE", snap(width, 0.01), vec![start, end]);
                    self.api.add_all(&[d]);
                }
                1 => {
                    self.curve_length(spline, width * 1.1, 0.4);
                }
                _ => {}
            }
        }
    }

    /// Trigger 8, the conics with constraints: a conic of control nodes with `DCM_CONIC_CIRCULAR`, a conic with
    /// `DCM_CONIC_RHO`, a tangent line, a point on it, and a tangent circle, a conic of a fixed rho with a curve
    /// length, and a conic of a fixed shape with a normal and an identical constraint.
    fn conic_island(&mut self) {
        let parts = self.api.rng.between(2, 4);
        let mut chosen: Vec<usize> = (0..4).collect();
        for slot in 0..parts {
            self.api.origin[0] += 5.0 * slot as f64;
            let part = chosen.swap_remove(self.api.rng.below(chosen.len()));
            let rho = self.pick_value(0.3, 0.7);
            let h = self.pick_value(0.8, 1.6);
            let w = self.pick_value(1.6, 2.6);
            let apex = w / 2.0 + self.jitter(0.2);
            let corners = [self.at(0.0, 0.0), self.at(apex, h), self.at(w, 0.0)];
            let shoulder = add(scale(middle(corners[0], corners[2]), 1.0 - rho), scale(corners[1], rho));
            match part {
                0 => {
                    let nodes: Vec<u32> = corners.iter().map(|c| self.point_at(*c)).collect();
                    let base = self.line(0.0, 0.0, [1.0, 0.0]);
                    self.api.add_all(&nodes);
                    self.api.add_all(&[base]);
                    self.api.fix_all(&[base, nodes[0]]);
                    let conic = self.conic(ConicSpec {
                        kind: name("DCM_CONIC_TYPE_BEZIER"),
                        shape: None,
                        rigidity: name("DCM_CONIC_RIGIDITY_FLEXIBLE"),
                        rho: Some(rho),
                        control_points: Vec::new(),
                        control_nodes: nodes.clone(),
                    });
                    self.api.add_all(&[conic]);
                    let mut dims = vec![
                        self.dim("DCM_COINCIDENT", 0.0, vec![nodes[0], base]),
                        self.dim("DCM_COINCIDENT", 0.0, vec![nodes[2], base]),
                        self.dim("DCM_DISTANCE", snap(w * 1.1, 0.01), vec![nodes[0], nodes[2]]),
                    ];
                    if self.api.rng.chance(0.7) {
                        dims.push(self.dim("DCM_CONIC_CIRCULAR", 0.0, vec![conic]));
                    }
                    self.api.add_all(&dims);
                }
                1 => {
                    let conic = self.conic(ConicSpec {
                        kind: name("DCM_CONIC_TYPE_BEZIER"),
                        shape: None,
                        rigidity: name("DCM_CONIC_RIGIDITY_FLEXIBLE"),
                        rho: Some(rho),
                        control_points: corners.to_vec(),
                        control_nodes: Vec::new(),
                    });
                    let start = sub(corners[1], corners[0]);
                    let line = self.line(0.0, 0.0, start);
                    let on = self.point_at(add(shoulder, [0.05, 0.05]));
                    self.api.add_all(&[conic, line, on]);
                    self.api.fix_all(&[line]);
                    let mut dims = vec![
                        self.dim("DCM_CONIC_RHO", snap(rho - 0.05, 0.01), vec![conic]),
                        self.helped("DCM_TANGENT", 0.0, vec![line, conic], &[(conic, 0.0)]),
                        self.helped("DCM_COINCIDENT", 0.0, vec![on, conic], &[(conic, 0.5)]),
                    ];
                    if self.api.rng.chance(0.5) {
                        let r = 0.8;
                        let c = add(shoulder, [0.0, r]);
                        let circle = self.circle(c[0] - self.api.origin[0], c[1] - self.api.origin[1], r);
                        self.api.add_all(&[circle]);
                        dims.push(self.helped("DCM_TANGENT", 0.0, vec![circle, conic], &[(conic, 0.5)]));
                    }
                    self.api.add_all(&dims);
                }
                2 => {
                    let conic = self.conic(ConicSpec {
                        kind: name("DCM_CONIC_TYPE_FIXED_RHO_BEZIER"),
                        shape: None,
                        rigidity: name("DCM_CONIC_RIGIDITY_FLEXIBLE"),
                        rho: Some(rho),
                        control_points: corners.to_vec(),
                        control_nodes: Vec::new(),
                    });
                    let near = self.point_at(add(shoulder, [0.0, 0.4]));
                    self.api.add_all(&[conic, near]);
                    if self.api.rng.chance(0.5) {
                        self.api.fix_all(&[near]);
                    }
                    self.curve_length(conic, 0.85 * polyline(&corners), 0.0);
                    let d = self.helped("DCM_DISTANCE", 0.3, vec![near, conic], &[(conic, 0.5)]);
                    self.api.add_all(&[d]);
                }
                _ => {
                    let shapes = [
                        "DCM_CONIC_SHAPE_PARABOLA",
                        "DCM_CONIC_SHAPE_ELLIPSE",
                        "DCM_CONIC_SHAPE_HYPERBOLA",
                    ];
                    let shape = shapes[self.api.rng.below(3)];
                    let conic = self.conic(ConicSpec {
                        kind: name("DCM_CONIC_TYPE_FIXED_SHAPE_BEZIER"),
                        shape: Some(name(shape)),
                        rigidity: name("DCM_CONIC_RIGIDITY_FLEXIBLE"),
                        rho: (shape != "DCM_CONIC_SHAPE_PARABOLA").then_some(rho),
                        control_points: corners.to_vec(),
                        control_nodes: Vec::new(),
                    });
                    let base = self.line(0.0, -0.5, [1.0, 0.0]);
                    self.api.add_all(&[conic, base]);
                    self.api.fix_all(&[base]);
                    let normal = self.helped("DCM_NORMAL", 0.0, vec![base, conic], &[(conic, 0.5)]);
                    self.api.add_all(&[normal]);
                    if self.api.rng.chance(0.3) {
                        // The original refuses an identical constraint on one conic.
                        let identical = self.dim("DCM_IDENTICAL", 0.0, vec![conic, conic]);
                        self.refused(identical);
                    }
                }
            }
        }
    }

    /// Trigger 9, the parametric and offset curves with constraints: a parametric curve with a dependence on a point
    /// (the dependee solver), a point on it, a tangent, an equal direction, and a curve length; a closed parametric
    /// curve with a point, a tangent circle, and a normal; offsets of an ellipse, a spline, and the parametric curve.
    fn parametric_island(&mut self) {
        let follow = self.point(0.0, 0.0);
        let axis = self.line(0.0, 0.0, [1.0, 0.0]);
        self.api.add_all(&[follow, axis]);
        self.api.fix_all(&[axis]);
        let (c0, c2) = (self.pick_value(0.3, 0.7), self.pick_value(0.3, 0.7));
        let origin = self.at(0.0, 0.0);
        let curve = self.parametric(&serde_json::json!({
            "origin": origin, "x": [0.0, 1.0], "y": [c0, 0.0, c2], "limits": [-1.0, 1.0], "follow": follow
        }));
        let on = self.point(0.5, c0 + 0.25 * c2 + 0.1);
        let slope = 2.0 * c2 * -0.5;
        let touch = [-0.5 - 1.5, c0 + 0.25 * c2 - 1.5 * slope];
        let tangent = self.line(touch[0], touch[1], [1.0, slope]);
        self.api.add_all(&[curve, on, tangent]);
        let mut dims = vec![
            self.dim("DCM_DEPENDENCE", 0.0, vec![curve, follow]),
            self.helped("DCM_COINCIDENT", 0.0, vec![on, curve], &[(curve, 0.5)]),
            self.helped("DCM_TANGENT", 0.0, vec![tangent, curve], &[(curve, -0.5)]),
        ];
        if self.api.rng.chance(0.5) {
            dims.push(self.helped("DCM_EQUAL_DIRECTION", 0.0, vec![tangent, curve], &[(curve, -0.5)]));
        } else {
            dims.push(self.dim(
                "DCM_ANGLE",
                snap(maths::atan(slope).abs() + 0.1, 0.01),
                vec![tangent, axis],
            ));
        }
        // A curve length on the curve with the dependence can recurse in `recursive_length` of the original until its
        // stack overflows (seed 90 of the first version of the profile), thus it is less frequent.
        if self.api.rng.chance(0.2) {
            let length = self.parametric_length(curve, -1.0, 1.0);
            let d = self.dim("DCM_CURVE_LENGTH", snap(length * 1.05, 0.01), vec![curve, curve]);
            dims.push(d);
        }
        if self.api.rng.chance(0.6) {
            let (a, b) = (self.pick_value(1.2, 1.8), self.pick_value(0.7, 1.1));
            let center = self.at(5.0, 0.0);
            let closed = self.parametric(&serde_json::json!({
                "origin": center, "x": [0.0], "y": [0.0], "cos": [a, 0.0], "sin": [0.0, b],
                "limits": [0.0, TAU], "period": TAU
            }));
            let at = self.point(5.0 + a, 0.0);
            let r = self.pick_value(0.6, 1.0);
            let circle = self.circle(5.0, b + r + 0.05, r);
            self.api.add_all(&[closed, at, circle]);
            self.api.fix_all(&[closed]);
            dims.push(self.helped("DCM_COINCIDENT", 0.0, vec![at, closed], &[(closed, 0.0)]));
            dims.push(self.helped("DCM_TANGENT", 0.0, vec![circle, closed], &[(closed, FRAC_PI_2)]));
            dims.push(self.dim("DCM_RADIUS", r, vec![circle]));
            dims.push(self.helped("DCM_NORMAL", 0.0, vec![axis, closed], &[(closed, PI)]));
            dims.push(self.helped("DCM_DISTANCE", 1.0, vec![follow, closed], &[(closed, PI)]));
        }
        if self.api.rng.chance(0.7) {
            self.api.register(&OFFSET_CALLBACKS);
            let sides = [
                "DCM_OFFSET_OUTSIDE",
                "DCM_OFFSET_INSIDE",
                "DCM_OFFSET_LEFT",
                "DCM_OFFSET_RIGHT",
            ];
            let offset_of = |feat: &mut Self, parent: u32, distance: f64, side: usize| {
                feat.held.insert(parent);
                feat.api.geometry(Shape::Offset(OffsetSpec {
                    parent,
                    distance,
                    side: name(sides[side]),
                }))
            };
            match self.api.rng.below(3) {
                0 => {
                    let ellipse = self.ellipse(-5.0, 0.0, 0.0, 2.0, 1.0);
                    let distance = self.pick_value(0.3, 0.7);
                    let side = self.api.rng.below(2);
                    let offset = offset_of(self, ellipse, distance, side);
                    let line = self.line(-8.0, 1.0 + distance + 0.1, [1.0, 0.0]);
                    self.api.add_all(&[ellipse]);
                    self.api.fix_all(&[ellipse]);
                    self.api.add_all(&[offset, line]);
                    dims.push(self.helped("DCM_TANGENT", 0.0, vec![line, offset], &[(offset, FRAC_PI_2)]));
                }
                1 => {
                    let nodes: Vec<u32> = [(0.0, -3.0), (1.0, -2.0), (2.0, -2.5), (3.0, -3.0)]
                        .iter()
                        .map(|&(x, y)| self.rough(x, y, 0.1))
                        .collect();
                    self.api.add_all(&nodes);
                    let spline = self.node_spline("DCM_BS_RIGIDITY_FLEXIBLE", nodes.clone());
                    let distance = self.pick_value(0.2, 0.4);
                    let side = 2 + self.api.rng.below(2);
                    let offset = offset_of(self, spline, distance, side);
                    let near = self.point(1.5, -1.6);
                    self.api.add_all(&[spline, offset, near]);
                    dims.push(self.helped("DCM_DISTANCE", 0.4, vec![near, offset], &[(offset, 0.5)]));
                    dims.push(self.dim("DCM_COINCIDENT", 0.0, vec![nodes[0], axis]));
                }
                _ => {
                    let distance = self.pick_value(0.1, 0.3);
                    let side = 2 + self.api.rng.below(2);
                    let offset = offset_of(self, curve, distance, side);
                    let near = self.point(0.0, c0 + 0.6);
                    self.api.add_all(&[offset, near]);
                    dims.push(self.helped("DCM_DISTANCE", 0.2, vec![near, offset], &[(offset, 0.0)]));
                }
            }
        }
        self.api.add_all(&dims);
    }

    /// Trigger 10, the sets with members: `DCM_move_to_set` into a rigid, a scalable, a uni-scalable, and a
    /// bi-scalable set, with constraints inside a set and to geometry outside, the locks of the sets, and patterned
    /// sets.
    fn set_island(&mut self) {
        self.api.register(&SET_CALLBACKS);
        self.api.register(&PATTERN_CALLBACKS);
        let x_axis = self.line(0.0, 0.0, [1.0, 0.0]);
        let y_axis = self.line(0.0, 0.0, [0.0, 1.0]);
        self.api.add_all(&[x_axis, y_axis]);
        self.api.fix_all(&[x_axis, y_axis]);
        let kinds = [
            "DCM_SET",
            "DCM_SCALABLE_SET",
            "DCM_UNI_SCALABLE_SET",
            "DCM_BI_SCALABLE_SET",
        ];
        let mut dims = Vec::new();
        let count = self.api.rng.between(2, 4);
        let mut sets = Vec::new();
        for slot in 0..count {
            let kind = kinds[self.api.rng.below(4)];
            let (x, y) = (1.0 + 4.0 * (slot % 2) as f64, 1.0 + 4.0 * (slot / 2) as f64);
            let set = self.api.geometry(Shape::Set(SetSpec {
                kind: name(kind),
                direction: (kind == "DCM_UNI_SCALABLE_SET" || kind == "DCM_BI_SCALABLE_SET").then_some([1.0, 0.0]),
            }));
            let a = self.point(x, y);
            let gap = self.pick_value(1.5, 2.5);
            let b = self.rough(x + gap, y, 0.2);
            let third = match self.api.rng.below(3) {
                0 => self.line(x, y, [1.0, 0.0]),
                1 => self.circle(x + 1.0, y + 1.0, 0.5),
                _ => self.ellipse(x + 1.0, y + 0.8, 0.0, 0.8, 0.4),
            };
            self.api.add_all(&[set, a, b, third]);
            for member in [a, b, third] {
                self.api
                    .push(call("DCM_move_to_set", vec![Arg::Node(member), Arg::Node(set)]));
            }
            self.held.extend([a, b, third, set]);
            dims.push(self.dim("DCM_DISTANCE", snap(gap, 0.01), vec![a, b]));
            match self.api.rng.below(3) {
                0 => dims.push(self.dim("DCM_COINCIDENT", 0.0, vec![a, x_axis])),
                1 => dims.push(self.dim("DCM_DISTANCE", snap(x, 0.01), vec![a, y_axis])),
                _ => {}
            }
            let lock = match kind {
                "DCM_SCALABLE_SET" => Some("DCM_LOCK_CENTRE"),
                "DCM_UNI_SCALABLE_SET" => Some("DCM_LOCK_DIRECTION"),
                "DCM_SET" if self.api.rng.chance(0.3) => Some("DCM_LOCK_WHOLE"),
                _ => None,
            };
            if let Some(lock) = lock
                && self.api.rng.chance(0.6)
            {
                let d = self.dim(lock, 0.0, vec![set]);
                if lock == "DCM_LOCK_CENTRE" {
                    // The original refuses a lock of the center of a scalable set.
                    self.refused(d);
                } else {
                    dims.push(d);
                }
            }
            sets.push((set, third));
        }
        if self.api.rng.chance(0.4) {
            let (first, second) = (sets[0].1, sets[1].1);
            if self.api.kinds[&first] == Kind::Circle && self.api.kinds[&second] == Kind::Circle {
                dims.push(self.dim("DCM_EQUAL_RADIUS", 0.0, vec![first, second]));
            }
        }
        // Constraints from the third member of each set to the fixed axes, and between the members of two sets.
        for &(_, third) in &sets {
            if !self.api.rng.chance(0.5) {
                continue;
            }
            let d = match self.api.kinds[&third] {
                Kind::Line => self.dim("DCM_PARALLEL", 0.0, vec![third, x_axis]),
                Kind::Circle => self.dim("DCM_TANGENT", 0.0, vec![third, y_axis]),
                _ => self.helped("DCM_TANGENT", 0.0, vec![third, x_axis], &[(third, 1.5 * PI)]),
            };
            dims.push(d);
        }
        let lines: Vec<u32> = sets
            .iter()
            .map(|s| s.1)
            .filter(|g| self.api.kinds[g] == Kind::Line)
            .collect();
        let circles: Vec<u32> = sets
            .iter()
            .map(|s| s.1)
            .filter(|g| self.api.kinds[g] == Kind::Circle)
            .collect();
        if let (Some(&line), Some(&circle)) = (lines.first(), circles.first())
            && self.api.rng.chance(0.7)
        {
            dims.push(self.dim("DCM_TANGENT", 0.0, vec![circle, line]));
        }
        if self.api.rng.chance(0.4) {
            // Two rigid sets in a circular pattern.
            let hub = self.point(-4.0, 0.0);
            let pattern = self.api.id();
            let first = self.api.geometry(Shape::Set(SetSpec {
                kind: name("DCM_SET"),
                direction: None,
            }));
            let second = self.api.geometry(Shape::Set(SetSpec {
                kind: name("DCM_SET"),
                direction: None,
            }));
            let members = [
                self.point(-3.0, 0.5),
                self.point(-3.0, 1.5),
                self.point(-3.5, -1.0),
                self.point(-4.5, -1.0),
            ];
            self.api.add_all(&[hub, first, second]);
            self.api.add_all(&members);
            for (member, set) in members.iter().zip([first, first, second, second]) {
                self.api
                    .push(call("DCM_move_to_set", vec![Arg::Node(*member), Arg::Node(set)]));
            }
            self.held.extend(members);
            self.held.extend([hub, first, second]);
            self.api.pattern(pattern, PatternKind::Pattern, vec![hub], None);
            self.api.add_all(&[pattern]);
            self.api.fix_all(&[hub]);
            // The original refuses a pattern of two sets.
            let d = self.dim("DCM_PATTERNED", 0.0, vec![first, second, pattern]);
            self.api.dimension_mut(d).multipliers = vec![1];
            self.refused(d);
            dims.push(self.dim("DCM_PATTERN_VALUE", FRAC_PI_2, vec![pattern]));
            dims.push(self.dim("DCM_LOCK_WHOLE", 0.0, vec![first]));
        }
        self.api.add_all(&dims);
        if self.api.rng.chance(0.3) {
            let (_, member) = sets[self.api.rng.below(sets.len())];
            self.api
                .push(call("DCM_move_to_set", vec![Arg::Node(member), Arg::Null]));
        }
    }

    /// Trigger 11, the shapes: three to six parts of symmetric circles, ellipses, or splines, chains of equal
    /// distances of points or lines, tangents of circle and circle, circle and ellipse, ellipse and line, spline and
    /// line, spline and circle, a midpoint of two lines, zero-radius circles, and equal relative transforms of circles
    /// and lines.
    fn shapes_island(&mut self) {
        let mut parts: Vec<usize> = (0..8).collect();
        for slot in 0..self.api.rng.between(3, 6) {
            self.api.origin[1] += 6.0 * slot as f64;
            let part = parts.swap_remove(self.api.rng.below(parts.len()));
            match part {
                0 => {
                    let mirror = self.line(0.0, 0.0, [0.0, 1.0]);
                    self.api.add_all(&[mirror]);
                    self.api.fix_all(&[mirror]);
                    let (left, right) = match self.api.rng.below(3) {
                        0 => {
                            let r = self.pick_value(0.5, 1.0);
                            (self.circle(-2.0, 1.0, r), self.circle(2.05, 1.0, r + 0.02))
                        }
                        1 => (
                            self.ellipse(-3.0, 1.0, 0.0, 1.0, 0.6),
                            self.ellipse(3.0, 1.0, 180.0, 1.0, 0.6),
                        ),
                        _ => {
                            let l: Vec<u32> = [(-3.0, -2.0), (-2.0, -1.0), (-1.0, -1.5), (-0.5, -2.0)]
                                .iter()
                                .map(|&(x, y)| self.rough(x, y, 0.1))
                                .collect();
                            let r: Vec<u32> = [(3.0, -2.0), (2.0, -1.0), (1.0, -1.5), (0.5, -2.0)]
                                .iter()
                                .map(|&(x, y)| self.rough(x, y, 0.1))
                                .collect();
                            self.api.add_all(&l);
                            self.api.add_all(&r);
                            (
                                self.node_spline("DCM_BS_RIGIDITY_FLEXIBLE", l),
                                self.node_spline("DCM_BS_RIGIDITY_FLEXIBLE", r),
                            )
                        }
                    };
                    self.api.add_all(&[left, right]);
                    let d = self.dim("DCM_SYMMETRIC", 0.0, vec![left, right, mirror]);
                    self.api.add_all(&[d]);
                }
                1 => {
                    let n = self.api.rng.between(4, 6);
                    let lines = self.api.rng.chance(0.4);
                    let gap = self.pick_value(0.8, 1.4);
                    let ids: Vec<u32> = (0..n)
                        .map(|i| {
                            let x = gap * i as f64 + self.jitter(0.1);
                            if lines {
                                self.line(0.0, x, [1.0, 0.0])
                            } else {
                                self.point(x, if i % 2 == 0 { 0.0 } else { 1.0 })
                            }
                        })
                        .collect();
                    self.api.add_all(&ids);
                    self.api.fix_all(&ids[..1]);
                    let mut dims: Vec<u32> = (0..n - 2)
                        .map(|i| {
                            self.dim(
                                "DCM_EQUAL_DISTANCE",
                                0.0,
                                vec![ids[i], ids[i + 1], ids[i + 1], ids[i + 2]],
                            )
                        })
                        .collect();
                    let first = if lines {
                        self.dim("DCM_DISTANCE", snap(gap, 0.01), vec![ids[0], ids[1]])
                    } else {
                        self.dim("DCM_DISTANCE", snap(gap * 1.4, 0.01), vec![ids[0], ids[1]])
                    };
                    dims.push(first);
                    if lines {
                        for i in 1..n {
                            dims.push(self.dim("DCM_PARALLEL", 0.0, vec![ids[0], ids[i]]));
                        }
                    }
                    self.api.add_all(&dims);
                }
                2 => {
                    let r = self.pick_value(0.8, 1.2);
                    let a = self.circle(0.0, 0.0, r);
                    let b = self.circle(r + 0.95, 0.0, 0.9);
                    let ellipse = self.ellipse(0.0, r + 0.65, 0.0, 1.5, 0.6);
                    let line = self.line(-2.0, r + 1.3, [1.0, 0.0]);
                    self.api.add_all(&[a, b, ellipse, line]);
                    self.api.fix_all(&[a]);
                    let dims = vec![
                        self.dim("DCM_TANGENT", 0.0, vec![a, b]),
                        self.helped("DCM_TANGENT", 0.0, vec![a, ellipse], &[(ellipse, 1.5 * PI)]),
                        self.helped("DCM_TANGENT", 0.0, vec![ellipse, line], &[(ellipse, FRAC_PI_2)]),
                    ];
                    self.api.add_all(&dims);
                    if self.api.rng.chance(0.4) {
                        let d = self.dim("DCM_CONCENTRIC", 0.0, vec![a, ellipse]);
                        self.api.add_all(&[d]);
                    }
                }
                3 => {
                    let nodes: Vec<u32> = [(0.0, 0.0), (1.0, 1.0), (2.0, 0.5), (2.5, 0.0)]
                        .iter()
                        .map(|&(x, y)| self.rough(x, y, 0.1))
                        .collect();
                    self.api.add_all(&nodes);
                    let spline = self.node_spline("DCM_BS_RIGIDITY_FLEXIBLE", nodes.clone());
                    let line = self.line(-1.0, 0.0, [1.0, 1.0]);
                    let circle = self.circle(1.8, -0.5, 0.5);
                    self.api.add_all(&[spline, line, circle]);
                    self.api.fix_all(&[nodes[0]]);
                    let dims = vec![
                        self.helped("DCM_TANGENT", 0.0, vec![spline, line], &[(spline, 0.0)]),
                        self.helped("DCM_TANGENT", 0.0, vec![spline, circle], &[(spline, 0.8)]),
                        self.dim("DCM_RADIUS", 0.5, vec![circle]),
                    ];
                    self.api.add_all(&dims);
                }
                4 => {
                    let a = self.point(0.0, 0.0);
                    let b = self.point(0.0, 2.0);
                    let m = self.rough(0.0, 1.0, 0.1);
                    let l1 = self.line(-2.0, 0.0, [0.0, 1.0]);
                    let shift = self.jitter(0.1);
                    let l2 = self.line(-1.0 + shift, 0.0, [0.0, 1.0]);
                    let l3 = self.line(-3.0, 0.0, [0.0, 1.0]);
                    self.api.add_all(&[a, b, m, l1, l2, l3]);
                    self.api.fix_all(&[a, l3]);
                    let dims = vec![
                        self.dim("DCM_MIDPOINT", 0.0, vec![a, b, m]),
                        self.dim("DCM_SYMMETRIC", 0.0, vec![l2, l3, l1]),
                        self.dim("DCM_DISTANCE", 2.0, vec![a, b]),
                    ];
                    self.api.add_all(&dims);
                    if self.api.rng.chance(0.3) {
                        // The original refuses a midpoint of lines.
                        let d = self.dim("DCM_MIDPOINT", 0.0, vec![l1, l3, l2]);
                        self.refused(d);
                    }
                }
                5 => {
                    let a = self.circle(0.0, 0.0, 0.0);
                    let b = self.circle(2.0, 0.0, 0.0);
                    for id in [a, b] {
                        if let Some(spec) = self.api.scenario.geometry.iter_mut().find(|g| g.id == id) {
                            spec.answers
                                .insert("circle_allow_zero_radius".to_owned(), EnumValue::Int(2));
                        }
                    }
                    let line = self.line(0.0, 0.0, [1.0, 0.0]);
                    let on = self.point(2.0, 0.0);
                    self.api.add_all(&[a, b, line, on]);
                    self.api.fix_all(&[line]);
                    let gap = self.pick_value(1.5, 2.5);
                    let dims = vec![
                        self.dim("DCM_TANGENT", 0.0, vec![a, line]),
                        self.dim("DCM_COINCIDENT", 0.0, vec![on, line]),
                        self.dim("DCM_CONCENTRIC", 0.0, vec![b, on]),
                        self.dim("DCM_DISTANCE", gap, vec![a, b]),
                        self.dim("DCM_RADIUS", 0.0, vec![a]),
                    ];
                    self.api.add_all(&dims);
                    if self.api.rng.chance(0.3) {
                        // The original refuses a coincidence of a circle of zero radius and a line.
                        let d = self.dim("DCM_COINCIDENT", 0.0, vec![b, line]);
                        self.refused(d);
                    }
                }
                6 => {
                    self.api.register(&PATTERN_CALLBACKS);
                    let shift = [self.pick_value(0.8, 1.5), self.pick_value(1.0, 2.0)];
                    let pattern = self.api.id();
                    let a = self.circle(0.0, 0.0, 0.5);
                    let b = self.circle(shift[0] + 0.1, shift[1], 0.5);
                    let c = self.line(0.0, 3.0, [1.0, 0.0]);
                    let d = self.line(shift[0], 3.0 + shift[1] + 0.1, [1.0, 0.0]);
                    self.api.add_all(&[a, b, c, d]);
                    self.api.fix_all(&[a, c]);
                    self.api.pattern(
                        pattern,
                        PatternKind::RelativeTransform,
                        Vec::new(),
                        Some([[1.0, 0.0, shift[0]], [0.0, 1.0, shift[1]], [0.0, 0.0, 1.0]]),
                    );
                    self.api.add_all(&[pattern]);
                    let dims = vec![
                        self.dim("DCM_EQUAL_RELATIVE_TRANSFORM", 0.0, vec![a, b, pattern]),
                        self.dim("DCM_EQUAL_RELATIVE_TRANSFORM", 0.0, vec![c, d, pattern]),
                    ];
                    self.api.add_all(&dims);
                }
                _ => {
                    let r = self.pick_value(0.6, 1.0);
                    let a = self.circle(0.0, 0.0, r);
                    let b = self.circle(3.0, 0.0, r + 0.1);
                    let c = self.circle(1.5, 2.0, r - 0.1);
                    self.api.add_all(&[a, b, c]);
                    self.api.fix_all(&[a]);
                    let dims = vec![
                        self.dim("DCM_EQUAL_RADIUS", 0.0, vec![a, b]),
                        self.dim("DCM_EQUAL_RADIUS", 0.0, vec![b, c]),
                        self.dim("DCM_TANGENT", 0.0, vec![b, c]),
                    ];
                    self.api.add_all(&dims);
                }
            }
        }
    }

    /// Trigger 12, the first-order analysis: a model of each curve type with tangents and points on the curves, a
    /// solve, and the backdoor `DCM2_test_FO_generation` with each solving mode.
    fn first_order_island(&mut self) {
        let axis = self.line(0.0, 0.0, [1.0, 0.0]);
        let r = self.pick_value(0.8, 1.2);
        let circle = self.circle(1.0, r + 0.05, r);
        let ellipse = self.ellipse(4.0, 0.85, 0.0, 1.5, 0.8);
        let on = self.point(4.0, 1.7);
        let top = self.line(3.0, 1.65, [1.0, 0.0]);
        self.api.add_all(&[axis, circle, ellipse, on, top]);
        self.api.fix_all(&[axis]);
        let apart = self.pick_value(2.8, 3.2);
        let mut dims = vec![
            self.dim("DCM_TANGENT", 0.0, vec![circle, axis]),
            self.helped("DCM_TANGENT", 0.0, vec![ellipse, axis], &[(ellipse, 1.5 * PI)]),
            self.helped("DCM_COINCIDENT", 0.0, vec![on, ellipse], &[(ellipse, FRAC_PI_2)]),
            self.helped("DCM_TANGENT", 0.0, vec![top, ellipse], &[(ellipse, FRAC_PI_2)]),
            self.dim("DCM_DISTANCE", apart, vec![circle, ellipse]),
            self.dim("DCM_RADIUS", r, vec![circle]),
        ];
        if self.api.rng.chance(0.6) {
            let nodes: Vec<u32> = [(6.0, 0.0), (7.0, 1.0), (8.0, 1.0), (9.0, 0.0)]
                .iter()
                .map(|&(x, y)| self.rough(x, y, 0.05))
                .collect();
            self.api.add_all(&nodes);
            let spline = self.node_spline("DCM_BS_RIGIDITY_FLEXIBLE", nodes.clone());
            let small = self.circle(8.5, 2.0, 0.6);
            self.api.add_all(&[spline, small]);
            dims.push(self.dim("DCM_COINCIDENT", 0.0, vec![nodes[0], axis]));
            dims.push(self.helped("DCM_TANGENT", 0.0, vec![small, spline], &[(spline, 0.5)]));
            dims.push(self.dim("DCM_EQUAL_RADIUS", 0.0, vec![circle, small]));
        }
        if self.api.rng.chance(0.5) {
            let corners = [self.at(15.0, 0.0), self.at(16.0, 1.5), self.at(17.0, 0.0)];
            let conic = self.conic(ConicSpec {
                kind: name("DCM_CONIC_TYPE_BEZIER"),
                shape: None,
                rigidity: name("DCM_CONIC_RIGIDITY_FLEXIBLE"),
                rho: Some(0.5),
                control_points: corners.to_vec(),
                control_nodes: Vec::new(),
            });
            let point = self.point(16.0, 0.75);
            self.api.add_all(&[conic, point]);
            self.api.fix_all(&[conic]);
            dims.push(self.helped("DCM_COINCIDENT", 0.0, vec![point, conic], &[(conic, 0.5)]));
        }
        self.api.add_all(&dims);
        self.api.solve();
        // `DCM2_test_FO_generation` crashed the original in `DCM2_foa_g_data::generate` on a model of several islands
        // (seed 68 of the first version of the profile), thus only the first island of a session calls it.
        if self.fo && self.api.islands == 1 {
            for _ in 0..self.api.rng.between(1, 3) {
                let mode = self.api.rng.below(4) as i32;
                self.api.push(Step::Backdoor {
                    function: TEST_FO.to_owned(),
                    args: vec![Arg::Int(mode)],
                });
            }
        }
    }

    /// Trigger 13, the periodic splines and the discontinuities: a periodic spline of four to six control points (and
    /// the first three again, refer to [`periodic_spline`]) with a tangent line, a distance, and sometimes a curve
    /// length, a periodic interpolating spline, and a parametric curve with a discontinuity and a point on it.
    fn periodic_island(&mut self) {
        let m = self.api.rng.between(4, 6);
        let r = self.pick_value(1.0, 1.6);
        let points: Vec<Vec2> = (0..m)
            .map(|i| {
                let p = scale(unit_at(360.0 * i as f64 / m as f64), r);
                let (dx, dy) = (self.jitter(0.05), self.jitter(0.05));
                self.at(p[0] + dx, p[1] + dy)
            })
            .collect();
        let (knots, points) = periodic_spline(&points, 3);
        let rigidity = ["DCM_BS_RIGIDITY_FLEXIBLE", "DCM_BS_RIGIDITY_RIGID"][usize::from(self.api.rng.chance(0.3))];
        let closed = self.api.geometry(Shape::Spline(SplineSpec {
            rigidity: name(rigidity),
            periodic: true,
            dependence: None,
            parameterisation: None,
            degree: 3,
            knots,
            control_points: points,
            control_nodes: Vec::new(),
            weights: Vec::new(),
            interpolation: Vec::new(),
            period_end: None,
        }));
        let tangent = self.line(-r - 1.0, r * 0.75, [1.0, 0.0]);
        let near = self.point(0.0, -r - 0.5);
        self.api.add_all(&[closed, tangent, near]);
        self.api.fix_all(&[tangent]);
        let mut dims = vec![
            self.helped("DCM_TANGENT", 0.0, vec![tangent, closed], &[(closed, 0.25)]),
            self.helped("DCM_DISTANCE", 0.6, vec![near, closed], &[(closed, 0.75)]),
        ];
        if self.api.rng.chance(0.5) {
            dims.push(self.dim("DCM_CURVE_LENGTH", snap(TAU * r * 0.75, 0.01), vec![closed, closed]));
        }
        if self.api.rng.chance(0.3) {
            let n = self.api.rng.between(4, 5);
            let nodes: Vec<u32> = (0..n)
                .map(|i| {
                    let p = scale(unit_at(360.0 * i as f64 / n as f64), 1.0);
                    self.rough(5.0 + p[0], p[1], 0.05)
                })
                .collect();
            self.api.add_all(&nodes);
            let conditions: Vec<InterpolationSpec> = nodes
                .iter()
                .enumerate()
                .map(|(i, node)| {
                    condition(
                        Some(*node),
                        [0.0, 0.0],
                        snap(i as f64 / n as f64, 1e-4),
                        "G_COI",
                        "ALWAYS",
                    )
                })
                .collect();
            let spline = self.interpolating("DCM_BS_RIGIDITY_FLEXIBLE", true, conditions);
            // The original accepts the spline with its interp_n + 1 parameters. The islands use no part of the spline
            // after its add, thus the step is the step of a refused add, and the random numbers do not change.
            self.refused(spline);
        }
        if self.api.rng.chance(0.7) {
            let origin = self.at(10.0, 0.0);
            let curve = self.parametric(&serde_json::json!({
                "origin": origin, "x": [0.0, 1.0], "y": [0.0, 0.0, 0.5], "limits": [-1.0, 1.0],
                "discontinuities": [0.0]
            }));
            let on = self.point(10.5, 0.1);
            self.api.add_all(&[curve, on]);
            self.api.fix_all(&[curve]);
            let t = self.pick_value(-0.8, 0.8);
            dims.push(self.helped("DCM_COINCIDENT", 0.0, vec![on, curve], &[(curve, t)]));
        }
        self.api.add_all(&dims);
    }

    /// Add the islands of the session: three to six, without a repeat, with the islands of the session switches first.
    fn islands(&mut self) {
        type Island = fn(&mut Feat);
        let all: [(Island, f64); 13] = [
            (Self::t_node_island, if self.t_nodes { 2.5 } else { 0.6 }),
            (Self::fx2d_island, if self.fx2d { 2.0 } else { 0.5 }),
            (Self::circular_island, 1.2),
            (Self::curve_length_island, 1.2),
            (Self::curve_length_solver_island, if self.scaling { 2.0 } else { 0.6 }),
            (Self::ellipse_five_island, 1.0),
            (Self::interpolation_island, 1.2),
            (Self::conic_island, 1.0),
            (Self::parametric_island, 1.0),
            (Self::set_island, 1.0),
            (Self::shapes_island, 1.2),
            (Self::first_order_island, 0.6),
            (Self::periodic_island, 0.8),
        ];
        let mut weights: Vec<f64> = all.iter().map(|(_, weight)| *weight).collect();
        let mut chosen = Vec::new();
        // The island of the first-order analysis is the first, because only the first island calls the backdoor.
        for (forced, index) in [(self.fo, 11), (self.t_nodes, 0), (self.fx2d, 1), (self.scaling, 4)] {
            if forced {
                chosen.push(index);
                weights[index] = 0.0;
            }
        }
        let count = self.api.rng.between(3, 6).max(chosen.len());
        while chosen.len() < count {
            let index = self.api.rng.weighted(&weights);
            weights[index] = 0.0;
            chosen.push(index);
        }
        for index in chosen {
            self.api.next_island();
            (all[index].0)(self);
        }
        self.api.solve();
    }

    // The actions.

    /// A solve: `DCM_evaluate` or `DCM_re_evaluate`.
    fn solve(&mut self) -> bool {
        self.api.solve();
        true
    }

    /// A new value of a dimension in the system: a length times a factor near 1, or an angle with a small change.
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
        let value = if angle {
            snap(old + self.api.rng.range(-0.15, 0.15), 0.001).clamp(0.05, 3.0)
        } else {
            snap(old * self.api.rng.range(0.85, 1.2), 0.01).max(0.05)
        };
        self.values.insert(id, (value, angle));
        self.api.push(Step::SetValue { id, value });
        true
    }

    /// A drag of a geometry in the system with `DCM_dynamic_evaluateg`, with a solving mode of [`MODES`].
    fn drag(&mut self) -> bool {
        let geometry = self
            .api
            .live_where(|kind| kind.letter() == 'g' && !matches!(kind, Kind::Size | Kind::Pattern(_)));
        let Some(id) = self.api.pick(&geometry) else {
            return false;
        };
        let step = scale(unit_at(self.api.rng.range(0.0, 360.0)), self.api.rng.range(0.05, 0.6));
        let mode = name(MODES[self.api.rng.below(MODES.len())]);
        let option = name(if self.api.rng.chance(0.8) {
            "DCM_DRAG_POSSIBLE"
        } else {
            "DCM_DRAG_SPECIFIC"
        });
        self.api.push(Step::DynamicEvaluate {
            drags: vec![Drag {
                id,
                transformation: name("DCM_DT_TRANSLATION"),
                matrix: translation([snap(step[0], 1e-3), snap(step[1], 1e-3)]),
                value: 0.0,
            }],
            option,
            mode,
        });
        true
    }

    /// `DCM_undo_evaluation` to the previous or to the initial state, then a solve.
    fn undo(&mut self) -> bool {
        let mode = ["DCM_UNDO_TO_PREVIOUS", "DCM_UNDO_TO_INITIAL"][self.api.rng.below(2)];
        self.api.push(Step::UndoEvaluation { mode: name(mode) });
        self.api.solve();
        true
    }

    /// Erase a dimension of [`ERASABLE_TYPES`] or a point that no node needs, and sometimes add it again after a solve.
    fn erase_again(&mut self) -> bool {
        let needed: BTreeSet<u32> = self
            .api
            .scenario
            .variables
            .iter()
            .filter_map(|v| v.dimension)
            .chain(self.api.scenario.parameters.iter().map(|p| p.dimension))
            .collect();
        let dimensions: Vec<u32> = self
            .api
            .scenario
            .dimensions
            .iter()
            .filter(|d| {
                self.api.live.contains(&d.id)
                    && !needed.contains(&d.id)
                    && ERASABLE_TYPES.iter().any(|kind| d.d_type == name(kind))
                    && d.geometry.iter().all(|g| {
                        matches!(
                            self.api.kinds.get(g),
                            Some(Kind::Point | Kind::Line | Kind::Circle | Kind::Pattern(_))
                        )
                    })
            })
            .map(|d| d.id)
            .collect();
        let points: Vec<u32> = self
            .api
            .live_where(|kind| kind == Kind::Point)
            .into_iter()
            .filter(|g| !self.held.contains(g))
            .collect();
        let id = if self.api.rng.chance(0.8) {
            self.api.pick(&dimensions)
        } else {
            self.api.pick(&points)
        };
        let Some(id) = id else {
            return false;
        };
        self.api.push(Step::Erase { id });
        if self.api.kinds[&id] != Kind::Point && self.api.rng.chance(0.7) {
            self.api.solve();
            if self.api.geometry_of(id).iter().all(|g| self.api.live.contains(g)) {
                self.api.add_all(&[id]);
            }
        }
        true
    }

    /// `DCM_constraint_balance` or `DCM_degree_of_singularity`.
    fn balance(&mut self) -> bool {
        let step = if self.api.rng.chance(0.5) {
            Step::ConstraintBalance
        } else {
            Step::DegreeOfSingularity
        };
        self.api.push(step);
        true
    }

    /// `DCM_measured_value` of a d node of [`VALUE_TYPES`] in the system. The runner refuses an r node.
    fn measured(&mut self) -> bool {
        let live: Vec<u32> = self
            .values
            .keys()
            .copied()
            .filter(|id| self.api.live.contains(id) && self.api.kinds.get(id) == Some(&Kind::D))
            .collect();
        let Some(id) = self.api.pick(&live) else {
            return self.api.measured();
        };
        self.api.push(Step::MeasuredValue {
            id: Some(id),
            winding: false,
        });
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

    /// An enquiry of a curve: `DCM_enquire_spline` or `DCM_enquire_conic` in two calls, or `DCM_spline_evaluator`.
    fn curve(&mut self) -> bool {
        let curves = self.api.live_where(|kind| matches!(kind, Kind::Spline | Kind::Conic));
        let Some(geometry) = self.api.pick(&curves) else {
            return false;
        };
        let conic = self.api.kinds[&geometry] == Kind::Conic;
        let step = if !conic && self.api.rng.chance(0.4) {
            Step::SplineEvaluator {
                geometry,
                parameter: self.pick_value(0.0, 1.0),
                derivatives: self.api.rng.below(3) as i32,
                side: name("DCM_DS_LOWER"),
            }
        } else {
            Step::EnquireCurve { geometry, conic }
        };
        self.api.push(step);
        true
    }

    /// `DCM_help_parameters` of a dimension with a help parameter, or the other enquiries of `Api::help`. With t nodes,
    /// only a dimension with no conic, parametric curve, or offset curve: the original crashed in
    /// `DCM2_internal_to_external_parameter_conversion` for a point on a conic (seed 111 of the first version of the
    /// profile).
    fn help(&mut self) -> bool {
        if !self.t_nodes {
            return self.api.help();
        }
        let helped: Vec<u32> = self
            .api
            .scenario
            .dimensions
            .iter()
            .filter(|d| {
                self.api.live.contains(&d.id)
                    && !d.help_parameters.is_empty()
                    && d.geometry.iter().all(|g| {
                        !matches!(
                            self.api.kinds.get(g),
                            Some(Kind::Conic | Kind::Parametric | Kind::Offset)
                        )
                    })
            })
            .map(|d| d.id)
            .collect();
        let Some(dimension) = self.api.pick(&helped) else {
            return false;
        };
        self.api.push(call("DCM_help_parameters", vec![Arg::Node(dimension)]));
        true
    }

    /// A change of option 1038100, or a query of it.
    fn option(&mut self) -> bool {
        if self.api.rng.chance(0.4) {
            let default = self.api.rng.chance(0.3);
            self.api.push(Step::OptionQuery { key: FX2D, default });
        } else {
            let value = i32::from(self.api.rng.chance(0.6));
            self.api.push(Step::SetOption2 { key: FX2D, value });
        }
        true
    }

    /// The actions of the session: 10 to 30 actions, with a solve after many of them. At the end, a solve, the
    /// journal, the debug transmit file, and a snapshot.
    fn actions(&mut self) {
        type Action = fn(&mut Feat) -> bool;
        let all: [(Action, f64); 16] = [
            (Self::solve, 1.0),
            (Self::new_value, 3.0),
            (Self::drag, 3.0),
            (Self::undo, 0.8),
            (Self::erase_again, 1.2),
            (|s| s.api.status(), 1.5),
            (Self::balance, 1.2),
            (|s| s.api.satisfied(), 1.0),
            (Self::measured, 1.0),
            (Self::help, 0.6),
            (Self::underdefined, 0.8),
            (Self::curve, 1.0),
            (Self::option, if self.fx2d { 0.6 } else { 0.15 }),
            (|s| s.api.move_geometry(), 0.6),
            (|s| s.api.walk(), 0.4),
            (|s| s.api.solve_form(), 0.4),
        ];
        let weights: Vec<f64> = all.iter().map(|(_, weight)| *weight).collect();
        for _ in 0..self.api.rng.between(10, 30) {
            let (action, _) = all[self.api.rng.weighted(&weights)];
            if action(self) && self.api.rng.chance(0.35) {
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

/// Return a scenario with no node and no step, as the start of a session with no CAD model.
fn empty(seed: u64) -> Scenario {
    Scenario {
        name: format!("feat_{seed}"),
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

/// Make the session of a seed of the profile `feat`: the session switches, the CAD model of the seed in a quarter of
/// the sessions, the islands, and the actions. O(n³) in the geometries of the CAD model.
pub(in crate::generate) fn make(seed: u64, size: usize) -> Scenario {
    let mut rng = Rng::new(seed ^ SALT);
    let model = rng.chance(0.25);
    let start = if model { cad::model(seed, size) } else { empty(seed) };
    let mut feat = Feat {
        api: Api::new(seed ^ SALT, start),
        t_nodes: false,
        fx2d: false,
        scaling: false,
        fo: false,
        held: BTreeSet::new(),
        values: BTreeMap::new(),
    };
    feat.api.rng = rng;
    feat.api.register(&EXTRA_CALLBACKS);
    // The session switches come before the steps of the CAD model, because `add_d` selects the class of a d node at
    // its add.
    feat.t_nodes = feat.api.rng.chance(0.3);
    feat.fx2d = feat.api.rng.chance(0.2);
    feat.scaling = feat.api.rng.chance(0.2);
    feat.fo = feat.api.rng.chance(0.25);
    let verify = feat.api.rng.chance(0.08);
    feat.api.scenario.all_numerical = feat.api.rng.chance(0.08);
    if feat.api.rng.chance(0.1) {
        let resolutions = [[1e-8, 1000.0], [1e-6, 100.0], [1e-10, 10_000.0]];
        feat.api.scenario.resolutions = Some(resolutions[feat.api.rng.below(resolutions.len())]);
    }
    let mut switches = Vec::new();
    let backdoor = |function: &str| Step::Backdoor {
        function: function.to_owned(),
        args: vec![Arg::Int(1)],
    };
    if feat.t_nodes {
        switches.push(backdoor(USE_T_NODES));
    }
    if feat.fx2d {
        switches.push(Step::SetOption2 { key: FX2D, value: 1 });
        switches.push(Step::OptionQuery {
            key: FX2D,
            default: false,
        });
    }
    if feat.scaling {
        switches.push(backdoor(CURVE_LENGTH_SCALING));
    }
    if verify {
        switches.push(backdoor(VERIFY_DERIVATIVES));
    }
    feat.api.scenario.steps.splice(0..0, switches);
    feat.islands();
    feat.actions();
    let mut scenario = feat.api.scenario;
    scenario.name = format!("feat_{seed}_{size}");
    scenario.description = format!(
        "A generated session of the profile feat (dcm_oracle::generate::api::feat, seed {seed}, size {size}): {}, {} \
         islands, t nodes {}, option 1038100 {}, curve length scaling {}, first-order tests {}, and actions.",
        if model {
            "the CAD model of the seed"
        } else {
            "no CAD model"
        },
        feat.api.islands,
        feat.t_nodes,
        feat.fx2d,
        feat.scaling,
        feat.fo,
    );
    scenario
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The steps `backdoor` of a scenario, by their function.
    fn backdoors(scenario: &Scenario) -> BTreeSet<String> {
        scenario
            .steps
            .iter()
            .filter_map(|step| match step {
                Step::Backdoor { function, .. } => Some(function.clone()),
                _ => None,
            })
            .collect()
    }

    #[test]
    fn the_same_seed_gives_the_same_session() {
        let first = make(7, 12);
        assert_eq!(first, make(7, 12));
        assert_ne!(first, make(8, 12));
        assert!(first.name.starts_with("feat_7_12"));
        assert_eq!(generate_with(GeneratorProfile::Feat, 7, 12), first);
        assert_eq!(GeneratorProfile::parse("feat"), Some(GeneratorProfile::Feat));
        assert_eq!(GeneratorProfile::Feat.application(), Profile::Oracle);
    }

    /// Each periodic spline is valid input for the original: a spline of n control points has n + 3 control points
    /// (the last three repeat the first three) and n + 7 knots, and an interpolating spline has interp_n + 1
    /// parameters that do not decrease.
    #[test]
    fn each_periodic_spline_has_the_counts_of_the_original() {
        let (mut points, mut interpolating) = (0, 0);
        for seed in 0..300 {
            for spec in &make(seed, 12).geometry {
                let Shape::Spline(spline) = &spec.shape else {
                    continue;
                };
                if !spline.periodic {
                    assert_eq!(spline.period_end, None, "the seed {seed}");
                    continue;
                }
                let degree = usize::try_from(spline.degree).unwrap();
                if spline.interpolation.is_empty() {
                    let cp_n = spline.control_points.len();
                    assert_eq!(spline.knots.len(), cp_n + degree + 1, "the seed {seed}");
                    let n = cp_n - degree;
                    assert_eq!(
                        spline.control_points[n..],
                        spline.control_points[..degree],
                        "the seed {seed}"
                    );
                    assert_eq!((spline.knots[degree], spline.knots[n + degree]), (0.0, 1.0));
                    points += 1;
                } else {
                    let parameters = spline.interp_parameters();
                    assert_eq!(parameters.len(), spline.interpolation.len() + 1, "the seed {seed}");
                    assert!(parameters.is_sorted(), "the seed {seed}: {parameters:?}");
                    interpolating += 1;
                }
            }
        }
        assert!(
            points > 10 && interpolating > 3,
            "{points} and {interpolating} periodic splines"
        );
    }

    /// The session switches are the first steps, before each add.
    #[test]
    fn the_switches_come_before_the_adds() {
        for seed in 0..200 {
            let scenario = make(seed, 12);
            let first_add = scenario
                .steps
                .iter()
                .position(|step| matches!(step, Step::Add { .. } | Step::AddAll))
                .unwrap_or(scenario.steps.len());
            for (index, step) in scenario.steps.iter().enumerate() {
                let switch = match step {
                    Step::Backdoor { function, .. } => function == USE_T_NODES || function == CURVE_LENGTH_SCALING,
                    Step::SetOption2 { key, value } => *key == FX2D && *value == 1 && index < first_add,
                    _ => false,
                };
                if switch {
                    assert!(
                        index < first_add,
                        "the seed {seed}: the switch {step:?} at {index} after an add"
                    );
                }
            }
        }
    }

    /// Each session is valid for the runner, and the sessions together reach each trigger: the switches, the t-node
    /// types, circular patterns with a closed loop, curve lengths on one curve with fixed p nodes at its ends, each
    /// interpolation type and duration, the conic types, the dependence, each set type, and the drags in each mode.
    #[test]
    fn each_session_is_valid_and_the_sessions_reach_each_trigger() {
        let mut doors = BTreeSet::new();
        let mut types = BTreeSet::new();
        let mut itypes = BTreeSet::new();
        let mut modes = BTreeSet::new();
        let mut sets = BTreeSet::new();
        let mut conics = BTreeSet::new();
        let (mut fx2d, mut numerical, mut model) = (0, 0, 0);
        for seed in 0..300 {
            let scenario = make(seed, 12);
            let parsed = crate::model::Model::from_scenario(&scenario)
                .unwrap_or_else(|error| panic!("the model of the seed {seed}: {error}"));
            crate::runner::validate_steps(&scenario, &parsed)
                .unwrap_or_else(|error| panic!("the steps of the seed {seed}: {error}"));
            doors.extend(backdoors(&scenario));
            types.extend(scenario.dimensions.iter().map(|d| format!("{:?}", d.d_type)));
            for g in &scenario.geometry {
                match &g.shape {
                    Shape::Spline(spline) => {
                        for c in &spline.interpolation {
                            itypes.insert(format!("{:?} {:?}", c.kind, c.duration));
                            itypes.insert(format!("{:?}", c.kind));
                            itypes.insert(format!("{:?}", c.duration));
                        }
                    }
                    Shape::Set(set) => {
                        sets.insert(format!("{:?}", set.kind));
                    }
                    Shape::Conic(conic) => {
                        conics.insert(format!("{:?}", conic.kind));
                    }
                    _ => {}
                }
            }
            for step in &scenario.steps {
                match step {
                    Step::DynamicEvaluate { mode, .. } => {
                        modes.insert(format!("{mode:?}"));
                    }
                    Step::SetOption2 { key: FX2D, .. } => fx2d += 1,
                    _ => {}
                }
            }
            numerical += usize::from(scenario.all_numerical);
            model += usize::from(scenario.name.starts_with("feat") && scenario.description.contains("CAD model of"));
        }
        for door in [USE_T_NODES, CURVE_LENGTH_SCALING, VERIFY_DERIVATIVES, TEST_FO] {
            assert!(doors.contains(door), "no backdoor {door}");
        }
        for kind in [
            "DCM_CURVE_LENGTH",
            "DCM_EQUAL_DIRECTION",
            "DCM_EQUAL_CURVATURE",
            "DCM_EQUAL_PARAMETER",
            "DCM_PATTERNED",
            "DCM_PATTERN_VALUE",
            "DCM_CONIC_RHO",
            "DCM_CONIC_CIRCULAR",
            "DCM_DEPENDENCE",
            "DCM_SYMMETRIC",
            "DCM_EQUAL_DISTANCE",
            "DCM_EQUAL_RELATIVE_TRANSFORM",
            "DCM_MIDPOINT",
            "DCM_LOCK_WHOLE",
            "DCM_LOCK_CENTRE",
            "DCM_LOCK_DIRECTION",
        ] {
            assert!(types.contains(&format!("{:?}", name(kind))), "no dimension {kind}");
        }
        for kind in [
            "G_COI",
            "COI",
            "DERIV1",
            "DERIV2",
            "DERIV1_DIR",
            "DERIV1_LEN",
            "CURVATURE",
        ] {
            assert!(
                itypes.contains(&format!("{:?}", name(&format!("DCM_BS_ITYPE_{kind}")))),
                "no type {kind}"
            );
        }
        for duration in ["ALWAYS", "CREATION_ONLY", "REFRESH_ONLY", "ALWAYS_NON_RIGID"] {
            let text = format!("{:?}", name(&format!("DCM_BS_IDURATION_{duration}")));
            assert!(itypes.contains(&text), "no duration {duration}");
        }
        assert_eq!(sets.len(), 4, "the set types: {sets:?}");
        assert_eq!(conics.len(), 3, "the conic types: {conics:?}");
        assert_eq!(modes.len(), MODES.len(), "the drag modes: {modes:?}");
        assert!(fx2d > 50, "the steps of option 1038100: {fx2d}");
        assert!(numerical > 5, "the all-numerical sessions: {numerical}");
        assert!(model > 30, "the sessions with a CAD model: {model}");
    }

    #[test]
    fn the_knots_are_clamped_and_the_perimeter_is_near() {
        assert_eq!(clamped_knots(4, 3), vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0]);
        assert_eq!(clamped_knots(5, 3), vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0]);
        assert_eq!(clamped_knots(3, 2), vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0]);
        assert!((perimeter(1.0, 1.0) - TAU).abs() < 1e-12);
        assert!((perimeter(2.0, 1.0) - 9.688_448_2).abs() < 1e-6);
        assert!((polyline(&[[0.0, 0.0], [3.0, 4.0], [3.0, 5.0]]) - 6.0).abs() < 1e-12);
    }
}
