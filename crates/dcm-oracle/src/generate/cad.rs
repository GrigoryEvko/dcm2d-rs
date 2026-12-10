//! The CAD profile of the generator (task T.5): a session as a CAD sketcher makes it.
//!
//! COMSOL calls a narrow part of the API. It adds a full sketch, solves it, and asks for the statuses. A CAD sketcher
//! calls more of the API. The sketch of [`super::generate_with`] grows one primitive at a time, with a solve after
//! each add. Then the user drags geometry, undoes, edits values, erases geometry and adds it again, and fixes and
//! frees geometry:
//!
//! - The profile [`Profile::Oracle`] with the callbacks of [`CALLBACKS`]. Thus the library sends the status callbacks
//!   of the test application, which COMSOL does not register. The query callbacks keep the defaults of the library,
//!   and the behaviours of [`super::host`] change them.
//! - The primitives: line segments and polygons as in COMSOL, circles and arcs with a center point, ellipses with a
//!   center point, splines of control points, and interpolating splines through points. Most sketches of 8
//!   geometries or more also have a frame: a fixed origin and two fixed axes.
//! - The constraints of the COMSOL profile, a direct fix of a point, a horizontal or a vertical as a parallel to an
//!   axis of the frame, a point on an axis, the major and the minor radius of an ellipse, a point on an ellipse or on
//!   a spline with a help parameter, a linear pattern of a point, and the equations of a length and of a ratio of two
//!   lengths.
//! - The solves `DCM_evaluate` and `DCM_re_evaluate`, the drags of `DCM_dynamic_evaluate` along short mouse paths,
//!   `DCM_undo_evaluation`, `DCM_freeze`, and the enquiries of a CAD application.
//!
//! The "design first" method of the COMSOL profile gives the constraints and the values. Thus the drawn geometry
//! almost satisfies each constraint.

use super::*;
use crate::calls::Arg;
use crate::scenario::{
    Drag, EquationSpec, InterpolationSpec, PatternKind, PatternSpec, SplineSpec, TermSpec, VariableSpec,
};

/// The callbacks that the CAD profile registers in addition to the base set of [`Profile::Oracle`] (the inputs of
/// points, lines, circles, and dimensions, and all outputs and statuses): the inputs of ellipses, the help points and
/// help parameters, the splines, the patterns, and the variables and equations. The query callbacks are not in the
/// list, thus the library uses its defaults.
pub const CALLBACKS: [&str; 20] = [
    "ellipse_center",
    "ellipse_direction",
    "ellipse_major_radius",
    "ellipse_minor_radius",
    "dimension_point_update",
    "equal_distance_dimension_point",
    "equal_distance_dimension_point_update",
    "pattern_multiplier",
    "pattern_value_update",
    "dimension_parameter",
    "dimension_parameters",
    "dimension_parameter_update",
    "dimension_parameters_update",
    "ellipse_dimension_parameter",
    "spline_changed",
    "variable_start_value",
    "variable_new_value",
    "equation_type",
    "equation_constant_value",
    "equation_coefficient_value",
];

/// The transform with no change.
const IDENTITY: [[f64; 3]; 3] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

/// Return a step that calls a C function of the table [`crate::calls::CALLS`].
fn call(function: &str, args: Vec<Arg>) -> Step {
    Step::Call {
        function: function.to_owned(),
        args,
    }
}

/// Return an enum value of a member name.
pub(super) fn name(text: &str) -> EnumValue {
    EnumValue::Name(text.to_owned())
}

/// Return the transform of a move by `step`.
pub(super) const fn translation(step: Vec2) -> [[f64; 3]; 3] {
    [[1.0, 0.0, step[0]], [0.0, 1.0, step[1]], [0.0, 0.0, 1.0]]
}

/// Return the transform of a turn by `angle` radians around the point `c`.
pub(super) fn rotation(c: Vec2, angle: f64) -> [[f64; 3]; 3] {
    let [cos, sin] = direction_at(angle);
    [
        [cos, -sin, c[0] - cos * c[0] + sin * c[1]],
        [sin, cos, c[1] - sin * c[0] - cos * c[1]],
        [0.0, 0.0, 1.0],
    ]
}

/// Return the clamped knot vector of a spline of `n` control points: degree + 1 zeros, the uniform inner knots, and
/// degree + 1 ones. `n` must be more than the degree. O(n).
pub(super) fn clamped(degree: usize, n: usize) -> Vec<f64> {
    let inner = n - degree - 1;
    let mut knots = vec![0.0; degree + 1];
    knots.extend((1..=inner).map(|k| k as f64 / (inner + 1) as f64));
    knots.extend(std::iter::repeat_n(1.0, degree + 1));
    knots
}

/// Return the B-spline basis function `i` of the degree `p` at the parameter t, by the recursion of Cox and de Boor.
/// The interval of a knot span is open at its end, thus the value at the last knot is 0. O(2^p).
fn basis(i: usize, p: usize, knots: &[f64], t: f64) -> f64 {
    if p == 0 {
        return if knots[i] <= t && t < knots[i + 1] { 1.0 } else { 0.0 };
    }
    let left = knots[i + p] - knots[i];
    let right = knots[i + p + 1] - knots[i + 1];
    let a = if left > 0.0 {
        (t - knots[i]) / left * basis(i, p - 1, knots, t)
    } else {
        0.0
    };
    let b = if right > 0.0 {
        (knots[i + p + 1] - t) / right * basis(i + 1, p - 1, knots, t)
    } else {
        0.0
    };
    a + b
}

/// Return the point of a B-spline at the parameter t in [0, 1): the sum of the control points with their basis
/// functions. O(n·2^p) for n control points and the degree p.
pub(super) fn spline_point(degree: usize, knots: &[f64], points: &[Vec2], t: f64) -> Vec2 {
    points.iter().enumerate().fold([0.0, 0.0], |sum, (i, p)| {
        add(sum, scale(*p, basis(i, degree, knots, t)))
    })
}

/// An ellipse of the sketch with its center point.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Oval {
    /// The id of the ellipse
    pub(super) ellipse: u32,
    /// The id of the center point
    pub(super) center: u32,
}

/// A spline of the sketch.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct Curve {
    /// The id of the spline
    pub(super) id: u32,
    /// The degree
    pub(super) degree: usize,
    /// The knot vector of a spline of control points. An interpolating spline has no knots
    pub(super) knots: Vec<f64>,
    /// The ids of the control points or of the interpolation points
    pub(super) nodes: Vec<u32>,
}

/// The frame of a sketch: a fixed origin and two fixed axes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Frame {
    /// The id of the origin point
    origin: u32,
    /// The id of the x axis
    x: u32,
    /// The id of the y axis
    y: u32,
}

/// A constraint feature of the CAD profile. The indexes are into the segments, the ellipses, and the splines.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum CadFeature {
    /// A point on an axis of the frame: the point, and `true` for the x axis
    OnAxis(u32, bool),
    /// `DCM_MAJOR_RADIUS` of an ellipse
    MajorRadius(usize),
    /// `DCM_MINOR_RADIUS` of an ellipse
    MinorRadius(usize),
    /// A new point on an ellipse, with a help parameter
    EllipsePoint(usize),
    /// A new point on a spline of control points, with a help parameter
    SplinePoint(usize),
    /// A linear pattern: a new point at a multiple of the value of a pattern from a point, along the line of a segment
    Pattern(u32, usize),
    /// An equation of the lengths of two segments, each with a variable: the first length is a ratio of the second
    Ratio(usize, usize),
    /// An equation that gives the length of a segment through a variable
    Driven(usize),
}

impl CadFeature {
    /// Return the kind of the feature as a number, for the set of used features.
    pub(super) const fn tag(self) -> u8 {
        match self {
            Self::OnAxis(..) => 0,
            Self::MajorRadius(_) => 1,
            Self::MinorRadius(_) => 2,
            Self::EllipsePoint(_) => 3,
            Self::SplinePoint(_) => 4,
            Self::Pattern(..) => 5,
            Self::Ratio(..) => 6,
            Self::Driven(_) => 7,
        }
    }
}

/// The state of the CAD profile in a [`Sketch`].
#[derive(Clone, Debug, Default, PartialEq)]
pub(super) struct State {
    /// The frame, if the sketch has one
    pub(super) frame: Option<Frame>,
    /// The ellipses
    pub(super) ellipses: Vec<Oval>,
    /// The splines
    pub(super) splines: Vec<Curve>,
    /// The pattern nodes of the scenario
    patterns: Vec<PatternSpec>,
    /// The variables of the scenario
    variables: Vec<VariableSpec>,
    /// The equations of the scenario
    equations: Vec<EquationSpec>,
    /// The geometries with a fix
    pub(super) fixed: BTreeSet<u32>,
    /// The frozen geometries
    pub(super) frozen: BTreeSet<u32>,
    /// The nodes that an erase must not erase, because the library erases other nodes with them, or because they
    /// are the frame
    pub(super) locked: BTreeSet<u32>,
    /// The equation and the length of each driven length, for an edit of the constant
    constants: Vec<(u32, f64)>,
    /// The number of steps at the end of the last solve
    settled: usize,
}

/// The motion of a drag.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Motion {
    /// A move of the geometry
    Move,
    /// A turn of a line around a point
    Turn(Vec2),
    /// A change of the radius of a circle from a radius
    Radius(f64),
}

impl Sketch {
    /// Return the id of the x axis of the frame for `true`, or of the y axis. A sketch with no frame gives 0, which is
    /// not an id.
    pub(super) fn frame_axis(&self, x: bool) -> u32 {
        self.cad.frame.map_or(0, |frame| if x { frame.x } else { frame.y })
    }

    /// Fix a geometry with `DCM_fix`, and add the rows of the fix to the rank. O(p) in the parameters.
    pub(super) fn fix(&mut self, id: u32) {
        self.steps.push(Step::Fix { id });
        let rows = self.rank.fix_rows(id);
        self.rank.commit(&rows);
        self.cad.fixed.insert(id);
        self.fixed += 1;
    }

    /// Return the length of a segment at the design.
    pub(super) fn length_of(&self, s: usize) -> f64 {
        let (a, b) = self.design_segment(s);
        distance(a, b)
    }

    /// Give the last dimension the help parameter `value` on the geometry `geometry`.
    pub(super) fn help_parameter(&mut self, geometry: u32, value: f64) {
        if let Some(spec) = self.dimensions.last_mut() {
            spec.help_parameters.insert(geometry, value);
        }
    }

    /// Return a random id of `ids`, or `None` if `ids` is empty.
    pub(super) fn pick(&mut self, ids: &[u32]) -> Option<u32> {
        (!ids.is_empty()).then(|| ids[self.rng.below(ids.len())])
    }

    /// Set the options of a CAD application: no option, or some of the options that COMSOL also sets.
    fn cad_options(&mut self) {
        for option in ["DCM_OP_CHAIN_SOLVING_ON", "DCM_OP_USE_WORST_PARTIAL_STATUS_ON"] {
            if self.rng.chance(0.25) {
                self.steps.push(Step::SetOption { option: name(option) });
            }
        }
    }

    /// Add the frame of a CAD sketch: a fixed origin and two fixed axes. No erase erases them.
    fn add_frame(&mut self) {
        let origin = self.point([0.0, 0.0], [0.0, 0.0]);
        let axis = |direction: Vec2| Shape::Line {
            point: [0.0, 0.0],
            direction,
        };
        let x = self.geometry(axis([1.0, 0.0]), axis([1.0, 0.0]));
        let y = self.geometry(axis([0.0, 1.0]), axis([0.0, 1.0]));
        for id in [origin, x, y] {
            self.fix(id);
        }
        self.cad.locked.extend([origin, x, y]);
        self.cad.frame = Some(Frame { origin, x, y });
    }

    /// Add a solve as a CAD application does it: sometimes a reset, `DCM_evaluate` or `DCM_re_evaluate`, and then
    /// sometimes the statuses or the balance. O(n) in the nodes.
    pub(super) fn cad_solve(&mut self) {
        if self.rng.chance(0.05) {
            self.steps.push(Step::Reset { n: 0 });
        }
        let solve = match self.rng.weighted(&[0.45, 0.4, 0.15]) {
            0 => Step::Evaluate,
            1 => Step::ReEvaluate { flag: 1 },
            _ => Step::ReEvaluate { flag: 0 },
        };
        self.steps.push(solve);
        match self.rng.weighted(&[0.6, 0.25, 0.15]) {
            1 => {
                let dimensions = self.rng.chance(0.5);
                self.statuses(dimensions);
            }
            2 => self.steps.push(Step::ConstraintBalance),
            _ => {}
        }
        self.solves += 1;
        self.cad.settled = self.steps.len();
    }

    // The primitives.

    /// Draw one primitive with `room` geometries or less: a segment, a polygon, an arc, a circle, an ellipse, a spline
    /// of control points, an interpolating spline, or a point. O(n) in the geometries.
    fn draw_one(&mut self, room: usize) {
        let weights = [
            if room >= 3 { 0.25 } else { 0.0 },
            if room >= 5 { 0.14 } else { 0.0 },
            if room >= 4 { 0.12 } else { 0.0 },
            if room >= 2 { 0.12 } else { 0.0 },
            if room >= 2 { 0.1 } else { 0.0 },
            if room >= 5 { 0.08 } else { 0.0 },
            if room >= 5 { 0.06 } else { 0.0 },
            0.06,
        ];
        match self.rng.weighted(&weights) {
            0 => self.draw_segment(),
            1 => self.draw_polygon(room),
            2 => self.draw_arc(),
            3 => self.draw_circle(),
            4 => self.draw_ellipse(),
            5 => self.draw_spline(room, false),
            6 => self.draw_spline(room, true),
            _ => self.draw_point(),
        }
    }

    /// Draw an ellipse with a center point and a concentric constraint. The major radius is 0.5 or more, and the minor
    /// radius is 0.7 of it or less, thus the drawn radii keep their sequence.
    fn draw_ellipse(&mut self) {
        let c = self.anchor(0.3);
        let major = snap(self.rng.range(0.5, 2.0), 0.05);
        let minor = snap(major * self.rng.range(0.3, 0.7), 0.05).max(0.1);
        let heading = if self.rng.chance(0.6) {
            45.0 * self.rng.below(8) as f64
        } else {
            self.heading()
        };
        let dc = self.jitter(c);
        let (mut da, mut db) = (self.jitter_radius(major), self.jitter_radius(minor));
        if da <= db {
            (da, db) = (major, minor);
        }
        let spread = if self.knobs.exact { 0.0 } else { 40.0 * self.knobs.noise };
        let drawn_heading = heading + spread * self.rng.range(-1.0, 1.0);
        let center = self.point(c, dc);
        let ellipse = self.geometry(
            Shape::Ellipse {
                center: c,
                direction: unit_at(heading),
                major_radius: major,
                minor_radius: minor,
            },
            Shape::Ellipse {
                center: dc,
                direction: unit_at(drawn_heading),
                major_radius: da,
                minor_radius: db,
            },
        );
        self.dimension("DCM_CONCENTRIC", &[center, ellipse], 0.0, &[], &[]);
        self.cad.ellipses.push(Oval { ellipse, center });
    }

    /// Draw a spline through new points, with `room` geometries or less: a flexible spline of 4 to 6 control points,
    /// or a flexible interpolating spline through 4 or 5 points with the parameters of their drawn chord lengths, as
    /// COMSOL gives an `InterpolationCurve`. The points go along a direction, with offsets to its sides. `room` must
    /// be 5 or more. O(n) in the points.
    pub(super) fn draw_spline(&mut self, room: usize, interpolating: bool) {
        let most = if interpolating { 5 } else { 6 };
        let n = self.rng.between(4, (room - 1).min(most));
        let start = self.anchor(0.3);
        let heading = self.heading();
        let (u, v) = (unit_at(heading), unit_at(heading + 90.0));
        let step = snap(self.rng.range(0.4, 0.9), 0.1);
        let mut nodes = Vec::with_capacity(n);
        for i in 0..n {
            let side = if i == 0 || i + 1 == n {
                0.0
            } else {
                snap(self.rng.range(-0.8, 0.8), 0.1)
            };
            let p = add(add(start, scale(u, step * i as f64)), scale(v, side));
            nodes.push(self.add_free_point(p));
        }
        let rigidity = name("DCM_BS_RIGIDITY_FLEXIBLE");
        let (degree, knots, spec) = if interpolating {
            let drawn: Vec<Vec2> = nodes.iter().map(|&id| self.drawn_point(id)).collect();
            let mut lengths = vec![0.0];
            for pair in drawn.windows(2) {
                lengths.push(lengths[lengths.len() - 1] + distance(pair[0], pair[1]));
            }
            let total = lengths[n - 1];
            let interpolation = nodes
                .iter()
                .zip(&lengths)
                .map(|(&node, length)| InterpolationSpec {
                    node: Some(node),
                    vector: [0.0, 0.0],
                    parameter: length / total,
                    kind: name("DCM_BS_ITYPE_G_COI"),
                    duration: name("DCM_BS_IDURATION_ALWAYS"),
                })
                .collect();
            let spec = SplineSpec {
                rigidity,
                periodic: false,
                dependence: Some(name("DCM_BS_DEPENDENCE_INTERP")),
                parameterisation: Some(name("DCM_BS_PARAMETERISATION_CHORD_LENGTH")),
                degree: 3,
                knots: Vec::new(),
                control_points: Vec::new(),
                control_nodes: Vec::new(),
                weights: Vec::new(),
                interpolation,
                period_end: None,
            };
            (3, Vec::new(), spec)
        } else {
            let degree = if n == 4 || self.rng.chance(0.7) { 3 } else { 2 };
            let knots = clamped(degree, n);
            let weights = if self.rng.chance(0.3) { vec![1.0; n] } else { Vec::new() };
            let spec = SplineSpec {
                rigidity,
                periodic: false,
                dependence: None,
                parameterisation: None,
                degree: degree as i32,
                knots: knots.clone(),
                control_points: Vec::new(),
                control_nodes: nodes.clone(),
                weights,
                interpolation: Vec::new(),
                period_end: None,
            };
            (degree, knots, spec)
        };
        let id = self.geometry(Shape::Spline(spec.clone()), Shape::Spline(spec));
        self.cad.locked.extend(nodes.iter().copied());
        self.cad.splines.push(Curve {
            id,
            degree,
            knots,
            nodes,
        });
    }

    /// Draw the primitives one at a time until the sketch has `budget` geometries or almost as many. After each
    /// primitive come the extra geometry of the profile `wide`, a solve if the knobs give one, and zero to two
    /// constraint features of the strict phase. O(n³) in the geometries.
    fn grow(&mut self, budget: usize) {
        while self.geometry.len() < budget {
            let room = budget - self.geometry.len();
            self.draw_one(room);
            if self.profile == GeneratorProfile::Wide {
                self.wide_draw(budget.saturating_sub(self.geometry.len()));
            }
            if self.solve_now() {
                self.solve();
            }
            for _ in 0..self.rng.weighted(&[0.3, 0.4, 0.3]) {
                if self.rank.dof() <= 2 || self.try_feature(true).is_none() {
                    break;
                }
            }
        }
    }

    // The constraint features.

    /// Add the candidate features of the CAD profile to `list`, each with a weight. With `strict`, a feature that a
    /// previous feature already implies is not a candidate. `room` is the number of geometries that the model can
    /// still get. O(n²) in the geometries.
    pub(super) fn cad_candidates(&self, list: &mut Vec<(Feature, f64)>, strict: bool, room: usize) {
        let unused = |feature: CadFeature, (a, b): (u32, u32)| {
            let (a, b) = pair(a, b);
            !self.used.contains(&(tag(&Feature::Cad(feature)), a, b))
        };
        let live = |id: &u32| self.live_g.contains(id);
        if let Some(frame) = self.cad.frame {
            let mut items = Vec::new();
            for &p in self.points.iter().filter(|p| live(p) && **p != frame.origin) {
                let at = self.design_point(p);
                for (x, axis, gap) in [(true, frame.x, at[1]), (false, frame.y, at[0])] {
                    let feature = CadFeature::OnAxis(p, x);
                    if gap.abs() < EPS
                        && !self.bonded.contains(&pair(p, axis))
                        && !(strict && self.places.same(p, frame.origin))
                        && unused(feature, (p, axis))
                    {
                        items.push(Feature::Cad(feature));
                    }
                }
            }
            group(list, items, 2.0);
        }
        let mut radii = Vec::new();
        let mut on_ellipse = Vec::new();
        for (k, oval) in self.cad.ellipses.iter().enumerate() {
            if !live(&oval.ellipse) {
                continue;
            }
            for feature in [CadFeature::MajorRadius(k), CadFeature::MinorRadius(k)] {
                if unused(feature, (oval.ellipse, oval.ellipse)) {
                    radii.push(Feature::Cad(feature));
                }
            }
            if room >= 1 {
                on_ellipse.push(Feature::Cad(CadFeature::EllipsePoint(k)));
            }
        }
        group(list, radii, 2.0);
        group(list, on_ellipse, 0.8);
        let on_spline = (0..self.cad.splines.len())
            .filter(|&k| room >= 1 && !self.cad.splines[k].knots.is_empty() && live(&self.cad.splines[k].id))
            .map(|k| Feature::Cad(CadFeature::SplinePoint(k)))
            .collect();
        group(list, on_spline, 0.6);
        let segments: Vec<usize> = (0..self.segments.len())
            .filter(|&s| live(&self.segments[s].line))
            .collect();
        if room >= 1 {
            let mut patterns = Vec::new();
            for &p in self.points.iter().filter(|p| live(p) && !self.cad.locked.contains(p)) {
                for &s in &segments {
                    let feature = CadFeature::Pattern(p, s);
                    if unused(feature, (p, self.segments[s].line)) {
                        patterns.push(Feature::Cad(feature));
                    }
                }
            }
            group(list, patterns, 0.5);
        }
        let free = |s: usize| !strict || !self.lengths.same(self.segments[s].line, FRAME);
        let mut ratios = Vec::new();
        let mut driven = Vec::new();
        for (i, &s1) in segments.iter().enumerate() {
            let l1 = self.segments[s1].line;
            if free(s1) && unused(CadFeature::Driven(s1), (l1, l1)) {
                driven.push(Feature::Cad(CadFeature::Driven(s1)));
            }
            for &s2 in &segments[i + 1..] {
                let l2 = self.segments[s2].line;
                if free(s1)
                    && free(s2)
                    && !(strict && self.lengths.same(l1, l2))
                    && unused(CadFeature::Ratio(s1, s2), (l1, l2))
                {
                    ratios.push(Feature::Cad(CadFeature::Ratio(s1, s2)));
                }
            }
        }
        group(list, ratios, 0.4);
        group(list, driven, 0.5);
    }

    /// Return the two primary ids of a CAD feature, for its key in the set of used features.
    pub(super) fn cad_key(&self, feature: CadFeature) -> (u32, u32) {
        let line = |s: usize| self.segments[s].line;
        match feature {
            CadFeature::OnAxis(p, x) => (p, self.frame_axis(x)),
            CadFeature::MajorRadius(k) | CadFeature::MinorRadius(k) | CadFeature::EllipsePoint(k) => {
                let ellipse = self.cad.ellipses[k].ellipse;
                (ellipse, ellipse)
            }
            CadFeature::SplinePoint(k) => {
                let id = self.cad.splines[k].id;
                (id, id)
            }
            CadFeature::Pattern(p, s) => (p, line(s)),
            CadFeature::Ratio(s1, s2) => (line(s1), line(s2)),
            CadFeature::Driven(s) => (line(s), line(s)),
        }
    }

    /// Return the rows of the Jacobian that a CAD feature adds to the existing parameters, or `None` for a feature
    /// that adds a geometry (a point on a curve and a pattern). O(p) in the parameters.
    pub(super) fn cad_rows(&self, feature: CadFeature) -> Option<Vec<Vec<f64>>> {
        let ends = |s: usize| [self.segments[s].start, self.segments[s].end];
        Some(match feature {
            CadFeature::OnAxis(p, x) => self.rank.rows("DCM_COINCIDENT", &[p, self.frame_axis(x)]),
            CadFeature::MajorRadius(k) => self.rank.rows("DCM_MAJOR_RADIUS", &[self.cad.ellipses[k].ellipse]),
            CadFeature::MinorRadius(k) => self.rank.rows("DCM_MINOR_RADIUS", &[self.cad.ellipses[k].ellipse]),
            CadFeature::EllipsePoint(_) | CadFeature::SplinePoint(_) | CadFeature::Pattern(..) => return None,
            CadFeature::Ratio(s1, s2) => {
                let ([a1, b1], [a2, b2]) = (ends(s1), ends(s2));
                let ratio = self.length_of(s1) / self.length_of(s2);
                self.rank.rows_with("GEN_RATIO", &[a1, b1, a2, b2], ratio)
            }
            CadFeature::Driven(s) => self.rank.rows("DCM_DISTANCE", &ends(s)),
        })
    }

    /// Add the nodes of a CAD feature, and update the classes and the rank. The record gets the helper point and the
    /// dimensions of the feature. Return the two primary ids of the feature.
    pub(super) fn apply_cad(&mut self, feature: CadFeature, record: &mut Record) -> (u32, u32) {
        let key = self.cad_key(feature);
        match feature {
            CadFeature::OnAxis(p, x) => {
                let axis = self.frame_axis(x);
                record.dimensions.push(self.coincident(p, axis));
            }
            CadFeature::MajorRadius(k) | CadFeature::MinorRadius(k) => {
                let ellipse = self.cad.ellipses[k].ellipse;
                let Some(Shape::Ellipse {
                    major_radius,
                    minor_radius,
                    ..
                }) = self.design.get(&ellipse).cloned()
                else {
                    return key;
                };
                let (kind, measured) = if matches!(feature, CadFeature::MajorRadius(_)) {
                    ("DCM_MAJOR_RADIUS", major_radius)
                } else {
                    ("DCM_MINOR_RADIUS", minor_radius)
                };
                let value = self.typed(measured, 0.05);
                let d = self.dimension(kind, &[ellipse], value, &[NON_RIGID], &[]);
                record.dimensions.push(d);
                self.values.push(d);
            }
            CadFeature::EllipsePoint(k) => {
                let ellipse = self.cad.ellipses[k].ellipse;
                let Some(Shape::Ellipse {
                    center,
                    direction,
                    major_radius,
                    minor_radius,
                }) = self.design.get(&ellipse).cloned()
                else {
                    return key;
                };
                let t = if self.rng.chance(0.6) {
                    (15.0 * self.rng.below(24) as f64).to_radians()
                } else {
                    self.rng.range(0.0, TAU)
                };
                let u = scale(direction, 1.0 / norm(direction));
                let [cos, sin] = direction_at(t);
                let along = add(scale(u, major_radius * cos), scale([-u[1], u[0]], minor_radius * sin));
                let p = self.add_free_point(add(center, along));
                let d = self.dimension("DCM_COINCIDENT", &[p, ellipse], 0.0, &[], &[]);
                self.help_parameter(ellipse, t);
                record.helper = Some(p);
                record.dimensions.push(d);
            }
            CadFeature::SplinePoint(k) => {
                let curve = self.cad.splines[k].clone();
                let points: Vec<Vec2> = curve.nodes.iter().map(|&id| self.design_point(id)).collect();
                let t = snap(self.rng.range(0.15, 0.85), 0.05);
                let at = |t: f64| spline_point(curve.degree, &curve.knots, &points, t);
                let tangent = sub(at(t + 1e-4), at(t - 1e-4));
                let p = self.add_free_point(at(t));
                let d = self.dimension("DCM_COINCIDENT", &[p, curve.id], 0.0, &[], &[]);
                self.help_parameter(curve.id, t);
                // The rank has no parameters of a spline: the normal of the spline at t gives the row of the point.
                let length = norm(tangent);
                if length > 0.0 {
                    let row = self.rank.row_on(p, &[-tangent[1] / length, tangent[0] / length]);
                    self.rank.commit(&[row]);
                }
                record.helper = Some(p);
                record.dimensions.push(d);
            }
            CadFeature::Pattern(p, s) => {
                let line = self.segments[s].line;
                let (a, b) = self.design_segment(s);
                let u = scale(sub(b, a), 1.0 / distance(a, b));
                let multiplier = self.rng.between(1, 3);
                let step = snap(self.rng.range(0.3, 1.2), 0.1);
                let at = add(self.design_point(p), scale(u, multiplier as f64 * step));
                let pattern = self.id();
                self.cad.patterns.push(PatternSpec {
                    id: pattern,
                    kind: PatternKind::Pattern,
                    geometry: vec![line],
                    start: Vec::new(),
                    matrix: None,
                    answers: BTreeMap::new(),
                });
                self.steps.push(Step::Add { id: pattern });
                self.rank.add_pattern(pattern, step, line, multiplier as f64);
                let q = self.add_free_point(at);
                let d = self.dimension("DCM_PATTERNED", &[p, q, pattern], 0.0, &[], &[]);
                if let Some(spec) = self.dimensions.last_mut() {
                    spec.multipliers = vec![multiplier as i32];
                }
                let value = self.typed(step, 0.1);
                let v = self.dimension("DCM_PATTERN_VALUE", &[pattern], value, &[], &[]);
                self.values.push(v);
                self.cad.locked.extend([line, pattern]);
                record.helper = Some(q);
                record.dimensions.extend([d, v]);
            }
            CadFeature::Ratio(s1, s2) => {
                let (g1, g2) = (self.segments[s1], self.segments[s2]);
                let (l1, l2) = (self.length_of(s1), self.length_of(s2));
                let ratio = l1 / l2;
                let d1 = self.unranked("DCM_DISTANCE", &[g1.start, g1.end], l1, &[NON_RIGID], &[]);
                let d2 = self.unranked("DCM_DISTANCE", &[g2.start, g2.end], l2, &[NON_RIGID], &[]);
                let v1 = self.variable(d1, l1);
                let v2 = self.variable(d2, l2);
                self.equation(0.0, &[(v1, 1.0), (v2, -ratio)]);
                let rows = self
                    .rank
                    .rows_with("GEN_RATIO", &[g1.start, g1.end, g2.start, g2.end], ratio);
                self.rank.commit(&rows);
                self.lengths.join(g1.line, g2.line);
                self.cad.locked.extend([g1.start, g1.end, g2.start, g2.end]);
            }
            CadFeature::Driven(s) => {
                let g = self.segments[s];
                let length = self.length_of(s);
                let value = self.typed(length, 0.1);
                let d = self.dimension("DCM_DISTANCE", &[g.start, g.end], length, &[NON_RIGID], &[]);
                let v = self.variable(d, length);
                let e = self.equation(-value, &[(v, 1.0)]);
                self.cad.constants.push((e, value));
                self.lengths.join(g.line, FRAME);
                self.cad.locked.extend([g.start, g.end]);
            }
        }
        key
    }

    /// Return the variables of the session whose dimension is live and was never erased (an erase of a dimension or of
    /// its geometry also erases the variable, and the session does not add the variable again), and the equations with
    /// terms that are all such variables (a spare equation has no term and no step). O(s + v·d + e·t) for s steps.
    pub(super) fn live_variables_and_equations(&self) -> (Vec<u32>, Vec<u32>) {
        if self.steps.iter().any(|s| matches!(s, Step::EraseAll)) {
            return (Vec::new(), Vec::new());
        }
        let erased: BTreeSet<u32> = self
            .steps
            .iter()
            .filter_map(|s| match s {
                Step::Erase { id } => Some(*id),
                _ => None,
            })
            .collect();
        let intact = |d: u32| {
            self.live_d.contains(&d)
                && !erased.contains(&d)
                && self
                    .dimensions
                    .iter()
                    .find(|spec| spec.id == d)
                    .is_some_and(|spec| spec.geometry.iter().all(|g| !erased.contains(g)))
        };
        let variables: Vec<u32> = self
            .cad
            .variables
            .iter()
            .filter(|v| v.dimension.is_some_and(intact))
            .map(|v| v.id)
            .collect();
        let equations = self
            .cad
            .equations
            .iter()
            .filter(|e| !e.terms.is_empty() && e.terms.iter().all(|t| variables.contains(&t.node)))
            .map(|e| e.id)
            .collect();
        (variables, equations)
    }

    /// Add a linear equation with no term to the scenario, with no step: a step `call` gives its application pointer
    /// to a function that adds an e node. Return its id.
    pub(super) fn spare_equation(&mut self) -> u32 {
        let id = self.id();
        self.cad.equations.push(EquationSpec {
            id,
            e_type: name("DCM_LINEAR_EQUATION"),
            constant: 0.0,
            terms: Vec::new(),
            values: BTreeMap::new(),
        });
        id
    }

    /// Add a variable of a dimension with its start value, with `DCM_add_vd` or `DCM_add_vr`. Return its id.
    fn variable(&mut self, dimension: u32, value: f64) -> u32 {
        let id = self.id();
        self.cad.variables.push(VariableSpec {
            id,
            dimension: Some(dimension),
            value,
            answers: BTreeMap::new(),
            values: BTreeMap::new(),
        });
        self.steps.push(Step::Add { id });
        id
    }

    /// Add a linear equation with the constant k and the terms (node, coefficient) for the residual k + Σ c·x, then
    /// each term. Return the id of the equation. O(t) in the terms.
    fn equation(&mut self, constant: f64, terms: &[(u32, f64)]) -> u32 {
        let id = self.id();
        let terms: Vec<TermSpec> = terms
            .iter()
            .map(|&(node, coefficient)| TermSpec {
                id: self.id(),
                node,
                coefficient,
                equation_pointer: false,
            })
            .collect();
        self.steps.push(Step::Add { id });
        self.steps.extend(terms.iter().map(|term| Step::Add { id: term.id }));
        self.cad.equations.push(EquationSpec {
            id,
            e_type: name("DCM_LINEAR_EQUATION"),
            constant,
            terms,
            values: BTreeMap::new(),
        });
        id
    }

    // The events.

    /// The events of a CAD session after the constraints: one to eight drags, value edits, erases and adds, fixes,
    /// frees, freezes, vertex edits, edits of an equation, and enquiries, with a solve after each change. The exact
    /// variant has no events. O(e·n) for e events and n nodes.
    fn cad_events(&mut self) {
        if self.knobs.exact {
            return;
        }
        for _ in 0..self.rng.between(1, 8) {
            let changed = match self
                .rng
                .weighted(&[0.28, 0.16, 0.12, 0.05, 0.05, 0.06, 0.07, 0.04, 0.17])
            {
                0 => {
                    self.drag();
                    false
                }
                1 => self.change_value(),
                2 => self.erase_and_add(false),
                3 => self.erase_and_add(true),
                4 => self.fix_event(),
                5 => self.freeze_event(),
                6 => self.edit_vertex(),
                7 => self.edit_constant(),
                _ => {
                    self.enquiries();
                    false
                }
            };
            if changed {
                self.solve();
            }
        }
    }

    /// Drag a point, a line, a circle, or an ellipse along a short mouse path: two to six small moves with
    /// `DCM_dynamic_evaluate`, sometimes after a reset. A line can also turn, and a circle can change its radius.
    /// Then come an undo, a solve, or nothing. Return `false` if no geometry can move. O(n) in the geometries.
    fn drag(&mut self) -> bool {
        let targets: Vec<u32> = self
            .live_g
            .iter()
            .copied()
            .filter(|g| {
                !self.cad.fixed.contains(g)
                    && !self.cad.frozen.contains(g)
                    && matches!(
                        self.design.get(g),
                        Some(Shape::Point(_) | Shape::Line { .. } | Shape::Circle { .. } | Shape::Ellipse { .. })
                    )
            })
            .collect();
        let Some(id) = self.pick(&targets) else {
            return false;
        };
        let shape = self.design.get(&id).cloned();
        let mode = name(if self.rng.chance(0.3) {
            "DCM_MINIMUM_MOVE_SOLVE"
        } else {
            "DCM_STANDARD_SOLVE"
        });
        if self.rng.chance(0.5) {
            self.steps.push(Step::Reset { n: 0 });
        }
        let heading = self.rng.range(0.0, 360.0);
        let motion = match shape {
            Some(Shape::Circle { radius, .. }) if self.rng.chance(0.4) => Motion::Radius(radius),
            Some(Shape::Line { point, .. }) if self.rng.chance(0.5) => Motion::Turn(point),
            _ => Motion::Move,
        };
        let transformation = if self.rng.chance(0.7) {
            "DCM_DT_TRANSLATION"
        } else {
            "DCM_DT_GENERAL"
        };
        let moves = self.rng.between(2, 6);
        // A radius drag grows the circle, or shrinks it to the radius zero at the last move, as a user drags a circle
        // to a point. Sometimes the last move goes past zero, which can invert the circle.
        let shrink = self.rng.chance(0.5);
        let past = shrink && self.rng.chance(0.3);
        for k in 1..=moves {
            let drag = match motion {
                Motion::Radius(radius) => Drag {
                    id,
                    transformation: name("DCM_DT_RADIUS"),
                    matrix: IDENTITY,
                    value: match (shrink, past && k == moves) {
                        (true, true) => -0.1 * radius,
                        (true, false) => radius * (1.0 - k as f64 / moves as f64),
                        (false, _) => radius * (1.0 + 0.04 * k as f64),
                    },
                },
                Motion::Turn(c) => Drag {
                    id,
                    transformation: name("DCM_DT_GENERAL"),
                    matrix: rotation(c, self.rng.range(-0.06, 0.06)),
                    value: 0.0,
                },
                Motion::Move => {
                    let step = scale(
                        unit_at(heading + self.rng.range(-25.0, 25.0)),
                        self.rng.range(0.02, 0.15),
                    );
                    Drag {
                        id,
                        transformation: name(transformation),
                        matrix: translation(step),
                        value: 0.0,
                    }
                }
            };
            self.steps.push(Step::DynamicEvaluate {
                drags: vec![drag],
                option: name("DCM_DRAG_POSSIBLE"),
                mode: mode.clone(),
            });
        }
        match self.rng.weighted(&[0.35, 0.35, 0.3]) {
            0 => {
                let undo = if self.rng.chance(0.5) {
                    "DCM_UNDO_TO_PREVIOUS"
                } else {
                    "DCM_UNDO_TO_INITIAL"
                };
                self.steps.push(Step::UndoEvaluation { mode: name(undo) });
            }
            1 => self.solve(),
            _ => {}
        }
        true
    }

    /// Erase a geometry and add it again with the dimensions on it, as the undo of a delete does. With `unfix`, the
    /// geometry is a fixed geometry, and it comes back free, because the API has no unfix. Else a fixed geometry gets
    /// its fix again. A frozen geometry stays, and so does a geometry that the library erases with other nodes: the
    /// frame, the control and interpolation points, the line of a pattern, and the ends of a length with a variable.
    /// Return `false` if no geometry can go. O(n) in the nodes.
    fn erase_and_add(&mut self, unfix: bool) -> bool {
        let candidates: Vec<u32> = self
            .live_g
            .iter()
            .copied()
            .filter(|g| {
                !self.cad.locked.contains(g) && !self.cad.frozen.contains(g) && (!unfix || self.cad.fixed.contains(g))
            })
            .collect();
        let Some(g) = self.pick(&candidates) else {
            return false;
        };
        let on: Vec<u32> = self
            .live_d
            .iter()
            .copied()
            .filter(|d| {
                self.dimensions
                    .iter()
                    .any(|spec| spec.id == *d && spec.geometry.contains(&g))
            })
            .collect();
        let valued: Vec<u32> = on.iter().copied().filter(|d| self.values.contains(d)).collect();
        self.steps.push(Step::Erase { id: g });
        self.forget_geometry(g);
        if self.rng.chance(0.4) {
            self.solve();
        }
        self.steps.push(Step::Add { id: g });
        self.live_g.push(g);
        for d in on {
            self.steps.push(Step::Add { id: d });
            self.live_d.push(d);
        }
        self.values.extend(valued);
        if self.cad.fixed.contains(&g) {
            if unfix {
                self.cad.fixed.remove(&g);
            } else {
                self.steps.push(Step::Fix { id: g });
            }
        }
        true
    }

    /// Fix a free point, line, circle, or ellipse. Return `false` if no geometry can get a fix. O(n) in the
    /// geometries.
    fn fix_event(&mut self) -> bool {
        let candidates: Vec<u32> = self
            .live_g
            .iter()
            .copied()
            .filter(|g| {
                !self.cad.fixed.contains(g)
                    && !self.cad.frozen.contains(g)
                    && matches!(
                        self.design.get(g),
                        Some(Shape::Point(_) | Shape::Line { .. } | Shape::Circle { .. } | Shape::Ellipse { .. })
                    )
            })
            .collect();
        let Some(g) = self.pick(&candidates) else {
            return false;
        };
        self.fix(g);
        true
    }

    /// Freeze a free geometry with `DCM_freeze`, or release a frozen geometry with a second `DCM_freeze`. Return
    /// `false` if no geometry can change. O(n) in the geometries.
    fn freeze_event(&mut self) -> bool {
        let frozen: Vec<u32> = self
            .cad
            .frozen
            .iter()
            .copied()
            .filter(|g| self.live_g.contains(g))
            .collect();
        let g = if !frozen.is_empty() && self.rng.chance(0.5) {
            let g = frozen[self.rng.below(frozen.len())];
            self.cad.frozen.remove(&g);
            g
        } else {
            let candidates: Vec<u32> = self
                .live_g
                .iter()
                .copied()
                .filter(|g| !self.cad.fixed.contains(g) && !self.cad.frozen.contains(g))
                .collect();
            let Some(g) = self.pick(&candidates) else {
                return false;
            };
            self.cad.frozen.insert(g);
            g
        };
        self.steps.push(Step::Freeze { id: g });
        true
    }

    /// A new length of a driven length: a new constant of its equation. Return `false` if the model has no driven
    /// length.
    fn edit_constant(&mut self) -> bool {
        if self.cad.constants.is_empty() {
            return false;
        }
        let k = self.rng.below(self.cad.constants.len());
        let (id, old) = self.cad.constants[k];
        let value = snap(old * self.rng.range(0.8, 1.2), 0.05).max(0.05);
        self.cad.constants[k].1 = value;
        self.steps.push(Step::SetConstant { id, value: -value });
        true
    }

    /// One or two calls of task T.4 at the end of most sessions: an enquiry of a transform, of the freedoms, of a help
    /// point, or of a type, the value of a pattern, a change of chirality, a move, or a solve with a mode. The port has
    /// the transforms, the pattern value, the help point, and the solves. The freedoms, the check of a type, and the
    /// change of chirality stop with a named panic on their deep paths (the support search, `pre_check_d_node`, and the
    /// f node), and so does the move. Thus the calls come last, and the steps before them stay in the comparison. The
    /// exact variant has no calls. O(n) in the nodes.
    fn cad_calls(&mut self) {
        if self.knobs.exact || !self.rng.chance(0.6) {
            return;
        }
        for _ in 0..self.rng.between(1, 2) {
            let geometry = self.live_g.clone();
            let mode = name(if self.rng.chance(0.8) {
                "DCM_STANDARD_SOLVE"
            } else {
                "DCM_MINIMUM_MOVE_SOLVE"
            });
            let step = match self.rng.weighted(&[0.2, 0.12, 0.1, 0.12, 0.08, 0.08, 0.12, 0.18]) {
                0 => {
                    let function = [
                        "DCM_enquire_transform",
                        "DCM_enquire_transform2",
                        "DCM_enquire_transform_from_initial",
                        "DCM_enquire_transform_from_initial2",
                    ][self.rng.below(4)];
                    self.pick(&geometry).map(|g| call(function, vec![Arg::Node(g)]))
                }
                1 => self
                    .pick(&geometry)
                    .map(|g| call("DCM_underdefined_dof", vec![Arg::Node(g)])),
                2 => {
                    let helped: Vec<(u32, u32)> = self
                        .dimensions
                        .iter()
                        .filter(|spec| self.live_d.contains(&spec.id))
                        .flat_map(|spec| spec.help_points.keys().map(|g| (*g, spec.id)))
                        .collect();
                    (!helped.is_empty()).then(|| {
                        let (g, d) = helped[self.rng.below(helped.len())];
                        call("DCM_help_point", vec![Arg::Node(g), Arg::Node(d)])
                    })
                }
                3 if geometry.len() >= 2 => {
                    let first = self.rng.below(geometry.len());
                    let mut second = self.rng.below(geometry.len() - 1);
                    if second >= first {
                        second += 1;
                    }
                    let kinds = [
                        "DCM_DISTANCE",
                        "DCM_PARALLEL",
                        "DCM_COINCIDENT",
                        "DCM_TANGENT",
                        "DCM_CONCENTRIC",
                        "DCM_PERPENDICULAR",
                    ];
                    let kind = kinds[self.rng.below(kinds.len())];
                    Some(call(
                        "DCM_check_type",
                        vec![
                            Arg::Enum(name(kind)),
                            Arg::Node(geometry[first]),
                            Arg::Node(geometry[second]),
                            Arg::Null,
                            Arg::Null,
                        ],
                    ))
                }
                4 => {
                    let patterns: Vec<u32> = self.cad.patterns.iter().map(|p| p.id).collect();
                    self.pick(&patterns)
                        .map(|p| call("DCM_pattern_value", vec![Arg::Node(p)]))
                }
                5 => {
                    let pairs: Vec<(u32, u32)> = self
                        .dimensions
                        .iter()
                        .filter(|spec| spec.geometry.len() == 2 && self.live_d.contains(&spec.id))
                        // `DCM_EQUAL_PARAMETER` of the profile `wide` is on two p nodes, not on two g nodes.
                        .filter(|spec| spec.geometry.iter().all(|g| self.design.contains_key(g)))
                        .flat_map(|spec| spec.geometry.iter().map(|g| (spec.id, *g)))
                        .collect();
                    (!pairs.is_empty()).then(|| {
                        let (d, g) = pairs[self.rng.below(pairs.len())];
                        call("DCM_change_chirality", vec![Arg::Node(d), Arg::Node(g)])
                    })
                }
                6 => {
                    let movable: Vec<u32> = geometry
                        .iter()
                        .copied()
                        .filter(|g| !self.cad.fixed.contains(g) && !self.cad.frozen.contains(g))
                        .filter(|g| !matches!(self.design.get(g), Some(Shape::Spline(_)) | None))
                        .collect();
                    let step = scale(unit_at(self.rng.range(0.0, 360.0)), self.rng.range(0.05, 0.3));
                    self.pick(&movable).map(|g| {
                        let args = vec![
                            Arg::Nodes(vec![g]),
                            Arg::Matrices(vec![translation(step)]),
                            Arg::Doubles(vec![0.0]),
                            Arg::Doubles(vec![0.0]),
                            Arg::Enum(mode.clone()),
                        ];
                        call("DCM_move_and_evaluate", args)
                    })
                }
                _ => Some(match self.rng.below(3) {
                    0 => call("DCM_evaluate_mode", vec![Arg::Nodes(Vec::new()), Arg::Enum(mode)]),
                    1 => call(
                        "DCM_re_evaluate_mode",
                        vec![Arg::Nodes(Vec::new()), Arg::Int(1), Arg::Enum(mode)],
                    ),
                    _ => call(
                        "DCM_evaluate_partitions",
                        vec![Arg::Nodes(Vec::new()), Arg::Nodes(Vec::new()), Arg::Enum(mode)],
                    ),
                }),
            };
            if let Some(step) = step {
                self.steps.push(step);
            }
        }
    }

    /// One to three enquiries of a CAD application: a status, a measured value, an underdefined status, a satisfied
    /// status, the degree of singularity, the evaluated state, the last evaluation type, a point of a spline, a help
    /// parameter, or the value of a variable. O(n) in the nodes.
    fn enquiries(&mut self) {
        for _ in 0..self.rng.between(1, 3) {
            let geometry = self.live_g.clone();
            let dimensions = self.live_d.clone();
            let step = match self
                .rng
                .weighted(&[0.2, 0.14, 0.14, 0.1, 0.07, 0.07, 0.08, 0.08, 0.07, 0.05])
            {
                0 => {
                    let nodes: Vec<u32> = geometry.iter().chain(&dimensions).copied().collect();
                    self.pick(&nodes).map(|id| Step::Status { id })
                }
                1 => {
                    // `DCM_measured_value` takes a d node: a dimension on two geometries or more.
                    let values: Vec<u32> = self
                        .dimensions
                        .iter()
                        .filter(|spec| spec.geometry.len() >= 2 && self.values.contains(&spec.id))
                        .map(|spec| spec.id)
                        .filter(|d| dimensions.contains(d))
                        .collect();
                    self.pick(&values).map(|id| Step::MeasuredValue {
                        id: Some(id),
                        winding: false,
                    })
                }
                2 => self.pick(&geometry).map(|id| Step::UnderdefinedStatus { id: Some(id) }),
                3 => {
                    let (one, all) = (self.rng.chance(0.5), self.rng.chance(0.5));
                    let id = if one { self.pick(&dimensions) } else { None };
                    Some(Step::Satisfied {
                        id,
                        linear: 1e-8,
                        size: 100.0,
                        all: id.is_none() && all,
                    })
                }
                4 => Some(Step::DegreeOfSingularity),
                5 => Some(Step::IsEvaluated),
                6 => {
                    let id = if self.rng.chance(0.5) {
                        self.pick(&geometry)
                    } else {
                        None
                    };
                    Some(Step::LastEvaluationType { id })
                }
                7 => {
                    let splines: Vec<u32> = self
                        .cad
                        .splines
                        .iter()
                        .map(|curve| curve.id)
                        .filter(|id| geometry.contains(id))
                        .collect();
                    let parameter = snap(self.rng.range(0.0, 1.0), 0.05);
                    let derivatives = self.rng.below(3) as i32;
                    self.pick(&splines).map(|id| Step::SplineEvaluator {
                        geometry: id,
                        parameter,
                        derivatives,
                        side: name("DCM_DS_LOWER"),
                    })
                }
                8 => {
                    let helped: Vec<(u32, u32)> = self
                        .dimensions
                        .iter()
                        .filter(|spec| dimensions.contains(&spec.id))
                        .flat_map(|spec| spec.help_parameters.keys().map(|g| (*g, spec.id)))
                        .collect();
                    (!helped.is_empty()).then(|| {
                        let (geometry, dimension) = helped[self.rng.below(helped.len())];
                        Step::HelpParameter { geometry, dimension }
                    })
                }
                _ => {
                    let variables: Vec<u32> = self.cad.variables.iter().map(|v| v.id).collect();
                    self.pick(&variables).map(|id| Step::Value { id })
                }
            };
            if let Some(step) = step {
                self.steps.push(step);
            }
        }
    }
}

/// Make the session of a seed in the profile [`GeneratorProfile::Cad`], [`GeneratorProfile::Wide`], or
/// [`GeneratorProfile::Stubs`]: the knobs of the COMSOL profile, the options, a frame, the growth of the sketch, the
/// constraints of the style, the events, and the calls of task T.4. The profile `wide` adds its options, geometries,
/// features, and events (refer to [`super::wide`]). Each addition takes its random numbers only in that profile, thus a
/// CAD session does not change. The profile `stubs` makes the calls of task C.1ek (refer to [`super::stubs`]) in place
/// of the calls of task T.4, thus each step before them is a step of the CAD session of the same seed and size.
/// O(n³) in the geometries.
pub(super) fn make(profile: GeneratorProfile, seed: u64, size: usize, exact: bool) -> Scenario {
    let mut sketch = session(profile, seed, size, exact);
    if profile == GeneratorProfile::Stubs {
        sketch.stubs_calls();
    } else {
        sketch.cad_calls();
    }
    scenario_of(sketch, seed, size, exact)
}

/// Make the model of the CAD session of a seed with no calls of task T.4 at the end: the scenario of [`make`] in the
/// profile [`GeneratorProfile::Cad`] up to the last event. The API profile (refer to [`super::api`]) adds its own
/// calls after it. O(n³) in the geometries.
pub(super) fn model(seed: u64, size: usize) -> Scenario {
    scenario_of(session(GeneratorProfile::Cad, seed, size, false), seed, size, false)
}

/// Make the sketch of the session of a seed in a CAD profile up to the last event. O(n³) in the geometries.
fn session(profile: GeneratorProfile, seed: u64, size: usize, exact: bool) -> Sketch {
    let wide = profile == GeneratorProfile::Wide;
    let mut rng = Rng::new(seed);
    let knobs = knobs(&mut rng, size, exact);
    let mut sketch = Sketch::new(rng, knobs);
    sketch.profile = profile;
    sketch.cad_options();
    if wide {
        sketch.wide_options();
    }
    if knobs.cap >= 8 && sketch.rng.chance(0.6) {
        sketch.add_frame();
    }
    let reserve = if knobs.cap >= 8 { sketch.rng.between(1, 4) } else { 0 };
    sketch.grow(knobs.cap - reserve);
    sketch.constrain();
    if sketch.steps.len() > sketch.cad.settled {
        sketch.solve();
    }
    sketch.cad_events();
    if wide {
        sketch.wide_events();
    }
    sketch
}

/// Return the scenario of the sketch of a session in a CAD profile. O(n) in the nodes.
fn scenario_of(sketch: Sketch, seed: u64, size: usize, exact: bool) -> Scenario {
    let knobs = sketch.knobs;
    let profile = sketch.profile;
    let wide = profile == GeneratorProfile::Wide;
    let description = format!(
        "A generated sketch in the calls of a CAD application (dcm_oracle::generate::{}, seed {seed}, size {size}): \
         {} geometries, {} dimensions, {} patterns, {} equations, {:?} style, {:?} solves, noise {}, grid {:?}, {} \
         solves{}.",
        profile.name(),
        sketch.geometry.len(),
        sketch.dimensions.len(),
        sketch.cad.patterns.len(),
        sketch.cad.equations.len(),
        knobs.style,
        knobs.builds,
        knobs.noise,
        knobs.grid,
        sketch.solves,
        if exact { ", exact" } else { "" }
    );
    let extra: &[&str] = if wide { &super::wide::CALLBACKS } else { &[] };
    Scenario {
        name: format!("{}_{seed}_{size}{}", profile.name(), if exact { "_exact" } else { "" }),
        description,
        resolutions: None,
        profile: Profile::Oracle,
        callbacks: CALLBACKS
            .iter()
            .chain(extra)
            .map(|callback| (*callback).to_owned())
            .collect(),
        geometry: sketch.geometry,
        patterns: sketch.cad.patterns,
        dimensions: sketch.dimensions,
        variables: sketch.cad.variables,
        parameters: sketch.wide.parameters,
        equations: sketch.cad.equations,
        loops: Vec::new(),
        steps: sketch.steps,
        all_numerical: false,
        task_order: Default::default(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A sketch of the CAD profile with fixed knobs.
    fn sketch() -> Sketch {
        let mut sketch = Sketch::new(
            Rng::new(11),
            Knobs {
                cap: MAX_GEOMETRIES,
                noise: 0.0,
                grid: None,
                style: Style::Well,
                builds: Builds::EachFeature,
                exact: true,
            },
        );
        sketch.profile = GeneratorProfile::Cad;
        sketch
    }

    /// A name and a test of a kind of step.
    type Check<'a> = (&'a str, &'a dyn Fn(&Step) -> bool);

    /// Return the number of steps of a kind in the scenarios.
    fn count(scenarios: &[Scenario], f: impl Fn(&Step) -> bool) -> usize {
        scenarios
            .iter()
            .map(|s| s.steps.iter().filter(|step| f(step)).count())
            .sum()
    }

    #[test]
    fn the_basis_of_a_clamped_spline_starts_at_the_first_point_and_sums_to_one() {
        assert_eq!(clamped(3, 4), [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0]);
        assert_eq!(clamped(2, 4), [0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0]);
        let points = [[0.0, 0.0], [1.0, 2.0], [3.0, 2.0], [4.0, 0.0]];
        assert_eq!(spline_point(3, &clamped(3, 4), &points, 0.0), [0.0, 0.0]);
        let knots = clamped(2, 5);
        let sum: f64 = (0..5).map(|i| basis(i, 2, &knots, 0.37)).sum();
        assert!((sum - 1.0).abs() < 1e-12, "{sum}");
        let middle = spline_point(3, &clamped(3, 4), &points, 0.5);
        assert!(
            (middle[0] - 2.0).abs() < 1e-12 && (middle[1] - 1.5).abs() < 1e-12,
            "{middle:?}"
        );
    }

    #[test]
    fn a_turn_keeps_its_center_and_a_move_moves() {
        let m = rotation([1.0, 2.0], 0.3);
        let at = |m: [[f64; 3]; 3], p: Vec2| {
            [
                m[0][0] * p[0] + m[0][1] * p[1] + m[0][2],
                m[1][0] * p[0] + m[1][1] * p[1] + m[1][2],
            ]
        };
        let c = at(m, [1.0, 2.0]);
        assert!(distance(c, [1.0, 2.0]) < 1e-12, "{c:?}");
        assert!((distance(at(m, [2.0, 2.0]), [1.0, 2.0]) - 1.0).abs() < 1e-12);
        assert_eq!(at(translation([0.5, -1.0]), [1.0, 1.0]), [1.5, 0.0]);
    }

    #[test]
    fn the_frame_is_fixed_and_a_horizontal_is_a_parallel_to_the_x_axis() {
        let mut sketch = sketch();
        sketch.add_frame();
        assert_eq!(sketch.geometry.len(), 3);
        assert_eq!(sketch.rank.dof(), 0, "the frame has no freedom");
        assert_eq!(sketch.steps.iter().filter(|s| matches!(s, Step::Fix { .. })).count(), 3);
        assert!(
            !sketch.steps.iter().any(|s| matches!(s, Step::Status { .. })),
            "no status after an add"
        );
        sketch.add_segment([0.0, 0.0], [2.0, 0.0]);
        let features: Vec<Feature> = sketch.candidates(true).into_iter().map(|(f, _)| f).collect();
        assert!(features.contains(&Feature::Horizontal(0)));
        assert!(
            features.contains(&Feature::Cad(CadFeature::OnAxis(7, true))),
            "{features:?}"
        );
        sketch.apply(Feature::Horizontal(0));
        let last = &sketch.dimensions[sketch.dimensions.len() - 1];
        assert_eq!(
            (last.d_type.clone(), last.geometry.clone()),
            (name("DCM_PARALLEL"), vec![5, 2])
        );
        assert_eq!(sketch.rank.dof(), 3);
    }

    #[test]
    fn a_point_on_an_ellipse_satisfies_the_ellipse() {
        let mut sketch = sketch();
        sketch.draw_ellipse();
        assert_eq!(sketch.rank.dof(), 5, "an ellipse and its center");
        sketch.apply(Feature::Cad(CadFeature::MajorRadius(0)));
        sketch.apply(Feature::Cad(CadFeature::EllipsePoint(0)));
        assert_eq!(sketch.rank.dof(), 5, "a point with one constraint");
        let spec = &sketch.dimensions[sketch.dimensions.len() - 1];
        let (point, ellipse) = (spec.geometry[0], spec.geometry[1]);
        assert!(spec.help_parameters.contains_key(&ellipse));
        let residual = sketch
            .rank
            .residuals(&sketch.rank.params, "DCM_COINCIDENT", &[point, ellipse], 0.0);
        assert!(residual.len() == 1 && residual[0].abs() < 1e-12, "{residual:?}");
    }

    #[test]
    fn a_point_on_a_spline_has_a_help_parameter_and_one_constraint() {
        let mut sketch = sketch();
        sketch.draw_spline(10, false);
        let count = sketch.cad.splines[0].nodes.len() as i64;
        assert_eq!(sketch.rank.dof(), 2 * count, "the control points give the freedoms");
        sketch.apply(Feature::Cad(CadFeature::SplinePoint(0)));
        assert_eq!(sketch.rank.dof(), 2 * count + 1, "a point with one constraint");
        let spec = &sketch.dimensions[sketch.dimensions.len() - 1];
        let curve = &sketch.cad.splines[0];
        assert_eq!(spec.geometry[1], curve.id);
        let t = spec.help_parameters[&curve.id];
        assert!((0.15..=0.85).contains(&t), "{t}");
        let points: Vec<Vec2> = curve.nodes.iter().map(|&id| sketch.design_point(id)).collect();
        let on = spline_point(curve.degree, &curve.knots, &points, t);
        assert!(distance(on, sketch.design_point(spec.geometry[0])) < 1e-12);
    }

    #[test]
    fn validate_finds_the_cad_steps_on_an_erased_node_and_a_spline_before_its_points() {
        let scenario = generate_with(GeneratorProfile::Cad, 3, 30);
        let point = scenario
            .geometry
            .iter()
            .find(|g| matches!(g.shape, Shape::Point(_)))
            .map_or(0, |g| g.id);
        let drag = Drag {
            id: point,
            transformation: name("DCM_DT_TRANSLATION"),
            matrix: IDENTITY,
            value: 0.0,
        };
        for step in [
            Step::DynamicEvaluate {
                drags: vec![drag],
                option: name("DCM_DRAG_POSSIBLE"),
                mode: name("DCM_STANDARD_SOLVE"),
            },
            Step::Freeze { id: point },
            call("DCM_underdefined_dof", vec![Arg::Node(point)]),
        ] {
            let mut bad = scenario.clone();
            bad.steps.extend([Step::Erase { id: point }, step]);
            let error = validate(&bad).unwrap_err();
            assert!(error.contains("not in the system"), "{error}");
        }
        let mut early = (0..)
            .map(|seed| generate_with(GeneratorProfile::Cad, seed, 30))
            .find(|s| s.geometry.iter().any(|g| matches!(g.shape, Shape::Spline(_))))
            .unwrap();
        let spline = early
            .geometry
            .iter()
            .find(|g| matches!(g.shape, Shape::Spline(_)))
            .map_or(0, |g| g.id);
        validate(&early).unwrap();
        let at = early.steps.iter().position(|s| *s == Step::Add { id: spline }).unwrap();
        let add = early.steps.remove(at);
        early.steps.insert(0, add);
        let error = validate(&early).unwrap_err();
        assert!(error.contains("not in the system"), "{error}");
    }

    #[test]
    fn a_pattern_and_the_equations_keep_the_count_of_the_freedoms() {
        let mut sketch = sketch();
        sketch.add_segment([0.0, 0.0], [2.0, 0.0]);
        sketch.add_segment([0.0, 1.0], [1.0, 1.0]);
        let free = sketch.rank.dof();
        sketch.apply(Feature::Cad(CadFeature::Pattern(1, 0)));
        assert_eq!(sketch.rank.dof(), free, "the new point is patterned");
        let pattern = sketch.cad.patterns[0].id;
        let spec = sketch
            .dimensions
            .iter()
            .find(|d| d.geometry.contains(&pattern))
            .unwrap();
        let residual = sketch
            .rank
            .residuals(&sketch.rank.params, "DCM_PATTERNED", &spec.geometry, 0.0);
        assert!(residual.iter().all(|r| r.abs() < 1e-12), "{residual:?}");
        sketch.apply(Feature::Cad(CadFeature::Ratio(0, 1)));
        assert_eq!(sketch.rank.dof(), free - 1, "a ratio is one constraint");
        sketch.apply(Feature::Cad(CadFeature::Driven(1)));
        assert_eq!(sketch.rank.dof(), free - 2, "a driven length is one constraint");
        assert_eq!((sketch.cad.variables.len(), sketch.cad.equations.len()), (3, 2));
        assert_eq!(sketch.cad.equations[0].terms[1].coefficient, -2.0);
        assert!(sketch.cad.locked.contains(&sketch.segments[0].line));
    }

    #[test]
    fn an_erase_and_add_gives_back_the_dimensions() {
        let mut sketch = sketch();
        sketch.knobs.exact = false;
        sketch.add_segment([0.0, 0.0], [2.0, 0.0]);
        sketch.fix(1);
        while !sketch.erase_and_add(true) {}
        let Some(Step::Erase { id }) = sketch.steps.iter().find(|s| matches!(s, Step::Erase { .. })).cloned() else {
            panic!("no erase");
        };
        assert_eq!(id, 1, "only the fixed point can lose its fix");
        assert!(!sketch.cad.fixed.contains(&1));
        assert_eq!(sketch.live_d.len(), 2, "the coincidences come back");
        let tail: Vec<&Step> = sketch.steps.iter().rev().take(2).collect();
        assert!(tail.iter().all(|s| matches!(s, Step::Add { .. })), "{tail:?}");
    }

    #[test]
    fn the_same_seed_gives_the_same_cad_session() {
        for seed in [0, 5, u64::MAX] {
            let a = generate_with(GeneratorProfile::Cad, seed, 30);
            assert_eq!(a, generate_with(GeneratorProfile::Cad, seed, 30));
            let text = serde_json::to_string(&a).unwrap();
            assert_eq!(
                Scenario::from_json(&text).unwrap(),
                a,
                "the JSON gives the same scenario"
            );
        }
        assert_ne!(
            generate_with(GeneratorProfile::Cad, 1, 30),
            generate_with(GeneratorProfile::Comsol, 1, 30)
        );
    }

    #[test]
    fn each_cad_session_is_valid_and_the_sessions_use_the_whole_profile() {
        let mut scenarios = Vec::new();
        let mut types = BTreeSet::new();
        for seed in 0..150 {
            for size in [3, 8, 30] {
                for scenario in [
                    generate_with(GeneratorProfile::Cad, seed, size),
                    generate_exact_with(GeneratorProfile::Cad, seed, size),
                ] {
                    validate(&scenario).unwrap_or_else(|e| panic!("{}: {e}", scenario.name));
                    let count = scenario.geometry.len();
                    assert!((MIN_GEOMETRIES..=size).contains(&count), "{}: {count}", scenario.name);
                    assert_eq!(scenario.profile, Profile::Oracle);
                    assert!(
                        scenario
                            .steps
                            .iter()
                            .any(|s| matches!(s, Step::Evaluate | Step::ReEvaluate { .. })),
                        "{}: no solve",
                        scenario.name
                    );
                    types.extend(scenario.dimensions.iter().filter_map(|d| match &d.d_type {
                        EnumValue::Name(kind) => Some(kind.clone()),
                        EnumValue::Int(_) => None,
                    }));
                    scenarios.push(scenario);
                }
            }
        }
        for kind in [
            "DCM_MAJOR_RADIUS",
            "DCM_MINOR_RADIUS",
            "DCM_PATTERNED",
            "DCM_PATTERN_VALUE",
            "DCM_TANGENT",
            "DCM_EQUAL_RADIUS",
        ] {
            assert!(types.contains(kind), "no session has {kind}");
        }
        let has = |f: &dyn Fn(&Scenario) -> bool| scenarios.iter().filter(|s| f(s)).count();
        assert!(has(&|s| s.geometry.iter().any(|g| matches!(g.shape, Shape::Ellipse { .. }))) > 20);
        let spline = |s: &Scenario, interp: bool| {
            s.geometry
                .iter()
                .any(|g| matches!(&g.shape, Shape::Spline(spec) if spec.interpolation.is_empty() != interp))
        };
        assert!(
            has(&|s| spline(s, false)) > 20 && has(&|s| spline(s, true)) > 20,
            "splines"
        );
        assert!(has(&|s| !s.equations.is_empty()) > 20, "equations");
        // A constant edit needs a driven length, and the point of a spline needs a spline. Their events are rare.
        assert!(
            count(&scenarios, |s| matches!(s, Step::SetConstant { .. })) > 2,
            "constants"
        );
        assert!(
            count(&scenarios, |s| matches!(s, Step::SplineEvaluator { .. })) > 5,
            "splines"
        );
        let checks: [Check<'_>; 7] = [
            ("drags", &|s| matches!(s, Step::DynamicEvaluate { .. })),
            ("undos", &|s| matches!(s, Step::UndoEvaluation { .. })),
            ("evaluates", &|s| matches!(s, Step::Evaluate)),
            ("erases", &|s| matches!(s, Step::Erase { .. })),
            ("freezes", &|s| matches!(s, Step::Freeze { .. })),
            ("values", &|s| matches!(s, Step::SetValue { .. })),
            ("enquiries", &|s| {
                matches!(s, Step::MeasuredValue { .. } | Step::Satisfied { .. })
            }),
        ];
        for (what, f) in checks {
            assert!(count(&scenarios, f) > 20, "{what}: {}", count(&scenarios, f));
        }
        let mut functions = BTreeSet::new();
        for scenario in &scenarios {
            if let Some(first) = scenario.steps.iter().position(|s| matches!(s, Step::Call { .. })) {
                assert!(
                    scenario.steps[first..].iter().all(|s| matches!(s, Step::Call { .. })),
                    "{}: a call is not at the end",
                    scenario.name
                );
            }
            functions.extend(scenario.steps.iter().filter_map(|s| match s {
                Step::Call { function, .. } => Some(function.clone()),
                _ => None,
            }));
        }
        assert!(functions.len() >= 10, "{functions:?}");
        let exact = generate_exact_with(GeneratorProfile::Cad, 4, 30);
        assert!(
            !exact
                .steps
                .iter()
                .any(|s| matches!(s, Step::DynamicEvaluate { .. } | Step::Erase { .. })),
            "the exact variant has no events"
        );
    }
}
