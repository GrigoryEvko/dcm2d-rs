//! The profile `wide` of the generator (task C.1ej): the CAD sessions of [`super::cad`] with more of the API.
//!
//! The coverage measurement of task C.1eh showed that the 80,000 sessions of the profiles `comsol` and `cad` run 31%
//! of the functions of the original, and that more seeds of the same profiles reach almost no new code. This profile
//! makes the sessions of the CAD profile, and it adds the inputs that the two profiles never give:
//!
//! - Options: the values of `DCM_option` in [`OPTIONS`], at the start of a session and as events.
//! - Dimension types: `DCM_LOCK_WHOLE`, `DCM_LOCK_CENTRE`, `DCM_NORMAL`, `DCM_EQUAL_DIRECTION`, the four types of equal
//!   derivatives and curvatures at the join of two splines or of a spline and an ellipse, `DCM_DEPENDENCE`,
//!   `DCM_SIMPLE_DEPENDENCE`, `DCM_CURVE_LENGTH`, `DCM_ARC_LENGTH`, distances with a fixed direction, `DCM_EQUAL` with a
//!   size and `DCM_DISTANCE_SIZE_VALUE`, and `DCM_EQUAL_PARAMETER` of two p nodes.
//! - Geometry types: the four sets (`DCM_SET`, `DCM_SCALABLE_SET`, `DCM_UNI_SCALABLE_SET`, `DCM_BI_SCALABLE_SET`) and
//!   the size (`DCM_DISTANCE_SIZE`). A set has no members: the port had no `DCM_move_to_set` when task C.1ej made this
//!   profile, and a change of the profile now changes its recorded cases.
//!
//! The original rejects some other inputs (measured with the example `play`): `DCM_add_d` gives null for
//! `DCM_IDENTICAL`, for `DCM_EQUAL_DIRECTION` of two lines, for a point before a spline in `DCM_DEPENDENCE`, and for a
//! distance, a parallel, or a coincidence with a set. `DCM_add_r` gives null for `DCM_LOCK_CENTRE` of a set and for
//! `DCM_CURVE_LENGTH` of a circle. The profile does not make these inputs.
//!
//! Each addition takes its random numbers only in this profile. Thus the sessions of the CAD profile do not change.

use super::cad::{Curve, clamped, name, spline_point, translation};
use super::*;
use crate::scenario::{Drag, ParameterSpec, SetSpec, SplineSpec};

/// The callbacks that the profile registers in addition to [`super::cad::CALLBACKS`]: the directions of distances,
/// the alignments of normals and of equal derivatives, the sizes and their equal dimensions, the scale of the sets, and
/// the winding angles of arc lengths.
pub const CALLBACKS: [&str; 9] = [
    "directed_distance",
    "normal_alignment",
    "equal_derivative_alignment",
    "size_start_value",
    "equal_value_dimension_type",
    "scaling_centre",
    "scale_direction",
    "winding_angle_start_value",
    "winding_angle_new_value",
];

/// The options that a session can set. The list does not include the options of OpenMP (they make the solve order
/// depend on the threads), and the options of the autoconstrain, the autodimension, and the deduction of constraints,
/// because the port has no such function.
pub const OPTIONS: [&str; 33] = [
    "DCM_OP_CACHE_FRUSTUM_ON",
    "DCM_OP_ANALYSE_UNSOLVED_ON",
    "DCM_OP_ANALYSE_OVERDEFINED_ON",
    "DCM_OP_SOLVE_NON_ALGEBRAIC_ON",
    "DCM_OP_ABORT_ON",
    "DCM_OP_ALLOW_ZERO_RADIUS_ON",
    "DCM_OP_STATUS_400",
    "DCM_OP_STATUS_410",
    "DCM_OP_STATUS_420",
    "DCM_OP_EVAL_RESOLVE_NOT_CONSISTENT_ON",
    "DCM_OP_DRAG_RESOLVE_NOT_CONSISTENT_ON",
    "DCM_OP_MINIMIZE_HELP_PARAMETER_CHANGE_ON",
    "DCM_OP_ALLOW_CIRCLE_INVERSION_OFF",
    "DCM_OP_ALLOW_CIRCLE_INVERSION_OFF_STRICT",
    "DCM_OP_ALLOW_CIRCLE_INVERSION_ON",
    "DCM_OP_INCREMENTAL_HELP_POINT_UPDATE_ON",
    "DCM_OP_INCREMENTAL_HELP_POINT_UPDATE_OFF",
    "DCM_OP_CHIRALITY_STRICT_ON",
    "DCM_OP_DRAG_CONSISTENT_BEHAVIOUR_ON",
    "DCM_OP_SOLVE_ALL_OVER_RIGID_ON",
    "DCM_OP_MANAGE_CHANGING_SOFT_REFERENCES_ON",
    "DCM_OP_SCALING_CENTRE_ENQUIRE",
    "DCM_OP_IDENTIFY_SINGULAR_UNDERDEFINED_ON",
    "DCM_OP_LARGE_CHANGE_SOLVING_ON",
    "DCM_OP_MODEL_SATISFIED_CHECK_HELP_POINTS_ON",
    "DCM_OP_PRE_RESOLVE_LEVEL_1",
    "DCM_OP_PRE_RESOLVE_LEVEL_2",
    "DCM_OP_PRE_RESOLVE_LEVEL_3",
    "DCM_OP_NORMAL_TRANSLATION",
    "DCM_OP_NORMAL_ROTATION",
    "DCM_OP_INFER_RIGID_EQUATIONS_ON",
    "DCM_OP_INFER_RIGID_EQUATIONS_OFF",
    "DCM_OP_CHAIN_SOLVING_OFF",
];

/// The four kinds of sets.
const SETS: [&str; 4] = [
    "DCM_SET",
    "DCM_SCALABLE_SET",
    "DCM_UNI_SCALABLE_SET",
    "DCM_BI_SCALABLE_SET",
];

/// The types of the join of two splines, with their weights.
const SPLINE_JOINS: [(&str, f64); 4] = [
    ("DCM_EQUAL_FIRST_DERIVATIVE", 0.35),
    ("DCM_EQUAL_CURVATURE", 0.3),
    ("DCM_EQUAL_SECOND_DERIVATIVE", 0.2),
    ("DCM_EQUAL_CURVATURE_DERIVATIVE", 0.15),
];

/// A constraint feature of the profile `wide`. The indexes are into the segments, the rounds, the ellipses, and the
/// splines of the sketch.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum WideFeature {
    /// `DCM_LOCK_WHOLE` of a line, a circle, an ellipse, or a spline of control points
    LockWhole(u32),
    /// `DCM_LOCK_CENTRE` of a circle or an ellipse
    LockCentre(u32),
    /// A new line with `DCM_NORMAL` to a circle, an ellipse, or a spline of control points
    Normal(u32),
    /// A new line with `DCM_EQUAL_DIRECTION` to an ellipse or a spline of control points, at a help parameter
    Tangent(u32),
    /// A new spline of control points that starts at the end of a spline, with an equal derivative or curvature
    Join(usize),
    /// A new spline that starts on an ellipse, with an equal curvature or first derivative
    EllipseJoin(usize),
    /// `DCM_DEPENDENCE` or `DCM_SIMPLE_DEPENDENCE` of a point on a spline of control points
    Dependence(usize, u32),
    /// `DCM_CURVE_LENGTH` of a spline of control points
    CurveLength(usize),
    /// `DCM_ARC_LENGTH` of two points on a circle
    ArcLength(u32, u32, usize),
    /// A distance of two points along the x axis (`true`) or the y axis, with a fixed direction
    Directed(u32, u32, bool),
    /// A size, `DCM_EQUAL` of the size and the length of a segment, and `DCM_DISTANCE_SIZE_VALUE` of the size
    SizeLength(usize),
    /// A new point on an ellipse at the help parameter of a point on the ellipse, and `DCM_EQUAL_PARAMETER` of the p
    /// nodes of the two coincidences. The id is the coincidence of the first point
    EqualParameter(u32),
}

impl WideFeature {
    /// Return the kind of the feature as a number, for the set of used features.
    pub(super) const fn tag(self) -> u8 {
        match self {
            Self::LockWhole(_) => 0,
            Self::LockCentre(_) => 1,
            Self::Normal(_) => 2,
            Self::Tangent(_) => 3,
            Self::Join(_) => 4,
            Self::EllipseJoin(_) => 5,
            Self::Dependence(..) => 6,
            Self::CurveLength(_) => 7,
            Self::ArcLength(..) => 8,
            Self::Directed(..) => 9,
            Self::SizeLength(_) => 10,
            Self::EqualParameter(_) => 11,
        }
    }
}

/// The state of the profile `wide` in a [`Sketch`].
#[derive(Clone, Debug, Default, PartialEq)]
pub(super) struct State {
    /// The p nodes of the scenario
    pub(super) parameters: Vec<ParameterSpec>,
}

/// Return the unit vector of `a`, or `None` for a vector of length 1e-9 or less.
fn unit(a: Vec2) -> Option<Vec2> {
    let length = norm(a);
    (length > 1e-9).then(|| scale(a, 1.0 / length))
}

/// Return the normal of a unit direction: the direction turned by 90 degrees counterclockwise.
const fn perp(a: Vec2) -> Vec2 {
    [-a[1], a[0]]
}

impl Sketch {
    /// Set each option of [`OPTIONS`] with the probability 0.08: approximately 2.6 options for each session.
    pub(super) fn wide_options(&mut self) {
        for option in OPTIONS {
            if self.rng.chance(0.08) {
                self.steps.push(Step::SetOption { option: name(option) });
            }
        }
    }

    /// After a primitive, with `room` for one geometry or more: a set with the probability 0.08, a join of a new spline
    /// to a spline or an ellipse with the probability 0.3, or one more spline of control points with the probability
    /// 0.08. The constraint phase has little room for the geometries of a join, thus the draw phase makes most joins.
    pub(super) fn wide_draw(&mut self, room: usize) {
        if room == 0 {
            return;
        }
        match self.rng.weighted(&[0.08, 0.3, 0.08, 0.54]) {
            0 => self.add_set(),
            1 => self.draw_join(room),
            2 if room >= 5 => self.draw_spline(room, false),
            _ => {}
        }
    }

    /// Add a join of a new spline to a random spline of control points or ellipse, if the model has `room` for its
    /// geometries (refer to [`WideFeature::Join`] and [`WideFeature::EllipseJoin`]). O(n) in the curves.
    fn draw_join(&mut self, room: usize) {
        let unused = |sketch: &Self, feature: WideFeature| !sketch.used.contains(&sketch.key(Feature::Wide(feature)));
        let mut joins: Vec<WideFeature> = self
            .control_splines()
            .into_iter()
            .filter(|&k| room > self.cad.splines[k].nodes.len())
            .map(WideFeature::Join)
            .collect();
        if room >= 5 {
            joins.extend(
                (0..self.cad.ellipses.len())
                    .filter(|&k| self.live_g.contains(&self.cad.ellipses[k].ellipse))
                    .map(WideFeature::EllipseJoin),
            );
        }
        joins.retain(|feature| unused(self, *feature));
        if !joins.is_empty() {
            let feature = joins[self.rng.below(joins.len())];
            self.apply(Feature::Wide(feature));
        }
    }

    /// Add a set of a random kind. A uni- or a bi-scalable set has a scale direction half of the time. Then the set
    /// gets `DCM_LOCK_WHOLE`, a fix, or nothing. No erase erases a set.
    fn add_set(&mut self) {
        let kind = SETS[self.rng.below(SETS.len())];
        let scaled = matches!(kind, "DCM_UNI_SCALABLE_SET" | "DCM_BI_SCALABLE_SET");
        let direction = if scaled && self.rng.chance(0.5) {
            Some(unit_at(self.heading()))
        } else {
            None
        };
        let spec = SetSpec {
            kind: name(kind),
            direction,
        };
        let id = self.geometry(Shape::Set(spec.clone()), Shape::Set(spec));
        self.cad.locked.insert(id);
        match self.rng.weighted(&[0.35, 0.35, 0.3]) {
            0 => {
                self.dimension("DCM_LOCK_WHOLE", &[id], 0.0, &[], &[]);
            }
            1 => {
                self.steps.push(Step::Fix { id });
                self.cad.fixed.insert(id);
            }
            _ => {}
        }
    }

    /// Return the indexes of the live splines of control points.
    fn control_splines(&self) -> Vec<usize> {
        (0..self.cad.splines.len())
            .filter(|&k| !self.cad.splines[k].knots.is_empty() && self.live_g.contains(&self.cad.splines[k].id))
            .collect()
    }

    /// Add the candidate features of the profile `wide` to `list`, each with a weight. With `strict`, the rank tests a
    /// feature later, as for the other features. `room` is the number of geometries that the model can still get.
    /// O(n²) in the geometries.
    pub(super) fn wide_candidates(&self, list: &mut Vec<(Feature, f64)>, strict: bool, room: usize) {
        let unused = |feature: WideFeature| !self.used.contains(&self.key(Feature::Wide(feature)));
        let live = |id: &u32| self.live_g.contains(id);
        let circles: Vec<u32> = self.rounds.iter().map(|r| r.circle).filter(live).collect();
        let ellipses: Vec<usize> = (0..self.cad.ellipses.len())
            .filter(|&k| live(&self.cad.ellipses[k].ellipse))
            .collect();
        let splines = self.control_splines();
        let lines: Vec<u32> = self.segments.iter().map(|s| s.line).filter(live).collect();
        let ellipse_ids: Vec<u32> = ellipses.iter().map(|&k| self.cad.ellipses[k].ellipse).collect();
        let spline_ids: Vec<u32> = splines.iter().map(|&k| self.cad.splines[k].id).collect();

        let wide = |items: Vec<WideFeature>| -> Vec<Feature> {
            items.into_iter().filter(|f| unused(*f)).map(Feature::Wide).collect()
        };
        let whole = circles
            .iter()
            .chain(&ellipse_ids)
            .chain(&spline_ids)
            .chain(&lines)
            .map(|&g| WideFeature::LockWhole(g))
            .collect();
        group(list, wide(whole), 0.3);
        let centres = circles
            .iter()
            .chain(&ellipse_ids)
            .map(|&g| WideFeature::LockCentre(g))
            .collect();
        group(list, wide(centres), 0.25);
        if room >= 1 {
            let normals = circles
                .iter()
                .chain(&ellipse_ids)
                .chain(&spline_ids)
                .map(|&g| WideFeature::Normal(g))
                .collect();
            group(list, wide(normals), 0.6);
            let tangents = ellipse_ids
                .iter()
                .chain(&spline_ids)
                .map(|&g| WideFeature::Tangent(g))
                .collect();
            group(list, wide(tangents), 0.5);
        }
        let joins = splines
            .iter()
            .filter(|&&k| room > self.cad.splines[k].nodes.len())
            .map(|&k| WideFeature::Join(k))
            .collect();
        group(list, wide(joins), 0.6);
        if room >= 5 {
            group(
                list,
                wide(ellipses.iter().map(|&k| WideFeature::EllipseJoin(k)).collect()),
                0.4,
            );
        }
        let points: Vec<u32> = self.points.iter().copied().filter(live).collect();
        let mut dependences = Vec::new();
        for &k in &splines {
            let nodes = &self.cad.splines[k].nodes;
            for &p in points.iter().filter(|p| !nodes.contains(p)) {
                dependences.push(WideFeature::Dependence(k, p));
            }
        }
        group(list, wide(dependences), 0.2);
        group(
            list,
            wide(splines.iter().map(|&k| WideFeature::CurveLength(k)).collect()),
            0.4,
        );

        let mut arcs = Vec::new();
        for (r, round) in self.rounds.iter().enumerate().filter(|(_, round)| live(&round.circle)) {
            let (c, radius) = self.design_circle(r);
            let on: Vec<u32> = points
                .iter()
                .copied()
                .filter(|&p| (distance(self.design_point(p), c) - radius).abs() < EPS && p != round.center)
                .collect();
            for (i, &p) in on.iter().enumerate() {
                for &q in &on[i + 1..] {
                    if distance(self.design_point(p), self.design_point(q)) > 0.1 && !self.places.same(p, q) {
                        arcs.push(WideFeature::ArcLength(p, q, r));
                    }
                }
            }
        }
        group(list, wide(arcs), 0.5);

        let mut directed = Vec::new();
        for (i, &p) in points.iter().enumerate() {
            for &q in &points[i + 1..] {
                if strict && self.places.same(p, q) {
                    continue;
                }
                let d = sub(self.design_point(q), self.design_point(p));
                for (x, gap) in [(true, d[0]), (false, d[1])] {
                    if gap.abs() > 0.1 {
                        directed.push(WideFeature::Directed(p, q, x));
                    }
                }
            }
        }
        group(list, wide(directed), 0.6);

        let sizes = (0..self.segments.len())
            .filter(|&s| live(&self.segments[s].line))
            .filter(|&s| room >= 1 && (!strict || !self.lengths.same(self.segments[s].line, FRAME)))
            .map(WideFeature::SizeLength)
            .collect();
        group(list, wide(sizes), 0.4);

        if room >= 1 {
            let parameters = self
                .dimensions
                .iter()
                .filter(|spec| self.live_d.contains(&spec.id) && spec.d_type == name("DCM_COINCIDENT"))
                .filter(|spec| {
                    matches!(spec.geometry.as_slice(), [p, e] if self.is_point(*p) && live(p)
                        && ellipse_ids.contains(e) && spec.help_parameters.contains_key(e))
                })
                .map(|spec| WideFeature::EqualParameter(spec.id))
                .collect();
            group(list, wide(parameters), 0.4);
        }
    }

    /// Return the two primary ids of a feature of the profile `wide`, for its key in the set of used features.
    pub(super) fn wide_key(&self, feature: WideFeature) -> (u32, u32) {
        let spline = |k: usize| self.cad.splines[k].id;
        match feature {
            WideFeature::LockWhole(g)
            | WideFeature::LockCentre(g)
            | WideFeature::Normal(g)
            | WideFeature::Tangent(g)
            | WideFeature::EqualParameter(g) => (g, g),
            WideFeature::Join(k) | WideFeature::CurveLength(k) => (spline(k), spline(k)),
            WideFeature::EllipseJoin(k) => {
                let ellipse = self.cad.ellipses[k].ellipse;
                (ellipse, ellipse)
            }
            WideFeature::Dependence(k, p) => (spline(k), p),
            WideFeature::ArcLength(p, q, _) | WideFeature::Directed(p, q, _) => (p, q),
            WideFeature::SizeLength(s) => (self.segments[s].line, self.segments[s].line),
        }
    }

    /// Return the rows that lock a geometry: the fix rows of a line, a circle, or an ellipse, or the unit rows of each
    /// control point of a spline. O(c·p) for c control points.
    fn lock_rows(&self, g: u32) -> Vec<Vec<f64>> {
        match self.cad.splines.iter().find(|curve| curve.id == g) {
            Some(curve) => curve
                .nodes
                .iter()
                .flat_map(|&node| self.rank.unit_rows(node, 0))
                .collect(),
            None => self.rank.fix_rows(g),
        }
    }

    /// Return the direction, its angle, and the measured value of a distance from `p` to `q` along the x axis (`x`) or
    /// the y axis. The direction points from `p` to `q`, thus the value is not negative.
    fn directed(&self, p: u32, q: u32, x: bool) -> (Vec2, f64, f64) {
        let d = sub(self.design_point(q), self.design_point(p));
        let gap = if x { d[0] } else { d[1] };
        let sign = if gap < 0.0 { -1.0 } else { 1.0 };
        let direction = if x { [sign, 0.0] } else { [0.0, sign] };
        (direction, maths::atan2(direction[1], direction[0]), gap.abs())
    }

    /// Return the rows of the Jacobian that a feature of the profile `wide` adds to the existing parameters, or `None`
    /// for a feature that adds a geometry. A dependence and a curve length give no rows, because the rank has no
    /// parameters of a spline. O(p) in the parameters.
    pub(super) fn wide_rows(&self, feature: WideFeature) -> Option<Vec<Vec<f64>>> {
        Some(match feature {
            WideFeature::LockWhole(g) => self.lock_rows(g),
            WideFeature::LockCentre(g) => vec![self.rank.row_on(g, &[1.0, 0.0]), self.rank.row_on(g, &[0.0, 1.0])],
            WideFeature::Dependence(..) | WideFeature::CurveLength(_) => Vec::new(),
            WideFeature::ArcLength(p, q, r) => self.rank.rows_with("GEN_ARC", &[p, q, self.rounds[r].circle], 0.0),
            WideFeature::Directed(p, q, x) => self.rank.rows_with("GEN_DIRECTED", &[p, q], self.directed(p, q, x).1),
            WideFeature::SizeLength(s) => {
                let segment = self.segments[s];
                self.rank.rows("DCM_DISTANCE", &[segment.start, segment.end])
            }
            WideFeature::Normal(_)
            | WideFeature::Tangent(_)
            | WideFeature::Join(_)
            | WideFeature::EllipseJoin(_)
            | WideFeature::EqualParameter(_) => return None,
        })
    }

    /// Add the nodes of a feature of the profile `wide`, and update the classes and the rank. The record gets the
    /// helper geometry and the dimensions of the feature. Return the two primary ids of the feature.
    pub(super) fn apply_wide(&mut self, feature: WideFeature, record: &mut Record) -> (u32, u32) {
        let key = self.wide_key(feature);
        match feature {
            WideFeature::LockWhole(g) | WideFeature::LockCentre(g) => {
                let (kind, rows) = match feature {
                    WideFeature::LockWhole(_) => ("DCM_LOCK_WHOLE", self.lock_rows(g)),
                    _ => (
                        "DCM_LOCK_CENTRE",
                        vec![self.rank.row_on(g, &[1.0, 0.0]), self.rank.row_on(g, &[0.0, 1.0])],
                    ),
                };
                record.dimensions.push(self.dimension(kind, &[g], 0.0, &[], &[]));
                self.rank.commit(&rows);
            }
            WideFeature::Normal(g) => self.curve_line(g, true, record),
            WideFeature::Tangent(g) => self.curve_line(g, false, record),
            WideFeature::Join(k) => self.join_splines(k, record),
            WideFeature::EllipseJoin(k) => self.join_ellipse(k, record),
            WideFeature::Dependence(k, p) => {
                let kind = if self.rng.chance(0.5) {
                    "DCM_DEPENDENCE"
                } else {
                    "DCM_SIMPLE_DEPENDENCE"
                };
                let spline = self.cad.splines[k].id;
                record
                    .dimensions
                    .push(self.dimension(kind, &[spline, p], 0.0, &[], &[]));
            }
            WideFeature::CurveLength(k) => {
                let length = self.spline_length(k);
                let value = self.typed(length, 0.05);
                let spline = self.cad.splines[k].id;
                let d = self.dimension("DCM_CURVE_LENGTH", &[spline], value, &[NON_RIGID], &[]);
                record.dimensions.push(d);
                self.values.push(d);
            }
            WideFeature::ArcLength(p, q, r) => {
                let circle = self.rounds[r].circle;
                let (c, radius) = self.design_circle(r);
                let (a, b) = (sub(self.design_point(p), c), sub(self.design_point(q), c));
                let turn = maths::atan2(cross(a, b), dot(a, b)).rem_euclid(TAU);
                let value = self.typed(radius * turn, 0.05);
                let d = self.unranked("DCM_ARC_LENGTH", &[p, q, circle], value, &[NON_RIGID], &[]);
                let rows = self.rank.rows_with("GEN_ARC", &[p, q, circle], 0.0);
                self.rank.commit(&rows);
                record.dimensions.push(d);
                self.values.push(d);
            }
            WideFeature::Directed(p, q, x) => {
                let (direction, angle, measured) = self.directed(p, q, x);
                let value = self.typed(measured, 0.1);
                let d = self.unranked("DCM_DISTANCE", &[p, q], value, &[NON_RIGID], &[]);
                if let Some(spec) = self.dimensions.last_mut() {
                    spec.direction = Some(direction);
                }
                let rows = self.rank.rows_with("GEN_DIRECTED", &[p, q], angle);
                self.rank.commit(&rows);
                record.dimensions.push(d);
                self.values.push(d);
            }
            WideFeature::SizeLength(s) => {
                let segment = self.segments[s];
                let length = self.length_of(s);
                let (a, b) = self.drawn_segment(s);
                let size = self.geometry(Shape::Size(length), Shape::Size(distance(a, b)));
                let equal = self.dimension(
                    "DCM_EQUAL",
                    &[segment.start, segment.end, size],
                    0.0,
                    &[("equal_value_dimension_type", "DCM_DISTANCE")],
                    &[],
                );
                let value = self.typed(length, 0.1);
                let v = self.dimension("DCM_DISTANCE_SIZE_VALUE", &[size], value, &[], &[]);
                let rows = self.rank.rows("DCM_DISTANCE", &[segment.start, segment.end]);
                self.rank.commit(&rows);
                self.values.push(v);
                self.lengths.join(segment.line, FRAME);
                self.cad.locked.extend([size, segment.start, segment.end]);
                record.helper = Some(size);
                record.dimensions.extend([equal, v]);
            }
            WideFeature::EqualParameter(d1) => self.equal_parameter(d1, record),
        }
        key
    }

    /// Return the design points of the nodes of a spline. O(c) in the control points.
    fn curve_points(&self, curve: &Curve) -> Vec<Vec2> {
        curve.nodes.iter().map(|&id| self.design_point(id)).collect()
    }

    /// Return the length of a spline of control points at the design: the length of a polyline of 64 chords. O(c·2^p)
    /// for each of the 65 points.
    fn spline_length(&self, k: usize) -> f64 {
        let curve = &self.cad.splines[k];
        let points = self.curve_points(curve);
        let at = |i: usize| {
            if i == 64 {
                points[points.len() - 1]
            } else {
                spline_point(curve.degree, &curve.knots, &points, i as f64 / 64.0)
            }
        };
        (0..64).map(|i| distance(at(i), at(i + 1))).sum()
    }

    /// Return the center, the two unit axes, and the two radii of an ellipse at the design.
    fn ellipse_frame(&self, id: u32) -> Option<(Vec2, Vec2, Vec2, f64, f64)> {
        match self.design.get(&id) {
            Some(Shape::Ellipse {
                center,
                direction,
                major_radius,
                minor_radius,
            }) => {
                let u = unit(*direction)?;
                Some((*center, u, perp(u), *major_radius, *minor_radius))
            }
            _ => None,
        }
    }

    /// Return a random help parameter of an ellipse: a multiple of 15 degrees or a random angle, in radians.
    fn ellipse_parameter(&mut self) -> f64 {
        if self.rng.chance(0.6) {
            (15.0 * self.rng.below(24) as f64).to_radians()
        } else {
            self.rng.range(0.0, TAU)
        }
    }

    /// Add a new line through a point of a curve, with `DCM_NORMAL` (`normal`) or `DCM_EQUAL_DIRECTION` to the curve
    /// at the point. A circle gives a help point, and an ellipse or a spline a help parameter. The rank gets the row of
    /// the angle of the line: the line keeps one freedom, a move along the curve.
    fn curve_line(&mut self, g: u32, normal: bool, record: &mut Record) {
        let (at, tangent, help) = match self.design.get(&g).cloned() {
            Some(Shape::Circle { center, radius }) => {
                let phi = 15.0 * self.rng.below(24) as f64;
                (add(center, scale(unit_at(phi), radius)), unit_at(phi + 90.0), None)
            }
            Some(Shape::Ellipse { .. }) => {
                let Some((c, u, v, a, b)) = self.ellipse_frame(g) else {
                    return;
                };
                let t = self.ellipse_parameter();
                let [cos, sin] = direction_at(t);
                let at = add(c, add(scale(u, a * cos), scale(v, b * sin)));
                (at, add(scale(u, -a * sin), scale(v, b * cos)), Some(t))
            }
            Some(Shape::Spline(_)) => {
                let Some(curve) = self.cad.splines.iter().find(|curve| curve.id == g).cloned() else {
                    return;
                };
                let points = self.curve_points(&curve);
                let t = snap(self.rng.range(0.15, 0.85), 0.05);
                let on = |t: f64| spline_point(curve.degree, &curve.knots, &points, t);
                (on(t), sub(on(t + 1e-4), on(t - 1e-4)), Some(t))
            }
            _ => return,
        };
        let Some(tangent) = unit(tangent) else {
            return;
        };
        let direction = if normal { perp(tangent) } else { tangent };
        let spread = if self.knobs.exact { 0.0 } else { 40.0 * self.knobs.noise };
        let drawn_direction = unit_at(degrees_of(direction) + spread * self.rng.range(-1.0, 1.0));
        let drawn_at = self.jitter(at);
        let line = self.geometry(
            Shape::Line { point: at, direction },
            Shape::Line {
                point: drawn_at,
                direction: drawn_direction,
            },
        );
        let kind = if normal { "DCM_NORMAL" } else { "DCM_EQUAL_DIRECTION" };
        let help_points: Vec<(u32, Vec2)> = if help.is_none() {
            vec![(g, drawn_at)]
        } else {
            Vec::new()
        };
        let d = self.dimension(kind, &[line, g], 0.0, &[], &help_points);
        if let Some(t) = help {
            self.help_parameter(g, t);
        }
        let row = self.rank.row_on(line, &[0.0, 0.0, 1.0]);
        self.rank.commit(&[row]);
        record.helper = Some(line);
        record.dimensions.push(d);
    }

    /// Add the rows of a derivative constraint at the second control point `q1` of a new spline: the two unit rows for
    /// an equal first derivative, which gives the point, or the row of the normal `normal` for the other types, which
    /// give only the direction of the point.
    fn commit_join(&mut self, kind: &str, q1: u32, normal: Vec2) {
        let rows = if kind == "DCM_EQUAL_FIRST_DERIVATIVE" {
            self.rank.unit_rows(q1, 0)
        } else {
            vec![self.rank.row_on(q1, &normal)]
        };
        self.rank.commit(&rows);
    }

    /// Add a new spline of control points that starts at the last control point of the spline `k`, with an equal
    /// derivative or curvature at the join. The new spline shares the last control point, and it has the degree and the
    /// knots of the spline `k`. Its other control points are the mirror images of the control points of `k` in the
    /// line through the join that is normal to the end tangent. Thus the two splines have the same first derivative
    /// and the same curvature at the join. O(c) in the control points.
    fn join_splines(&mut self, k: usize, record: &mut Record) {
        let curve = self.cad.splines[k].clone();
        let Some(Shape::Spline(spec)) = self.design.get(&curve.id).cloned() else {
            return;
        };
        let points = self.curve_points(&curve);
        let n = points.len();
        let last = points[n - 1];
        let Some(tangent) = unit(sub(last, points[n - 2])) else {
            return;
        };
        let mirror = |x: Vec2| sub(x, scale(tangent, 2.0 * dot(sub(x, last), tangent)));
        let mut nodes = vec![curve.nodes[n - 1]];
        for j in 1..n {
            nodes.push(self.add_free_point(mirror(points[n - 1 - j])));
        }
        let spec = SplineSpec {
            control_nodes: nodes.clone(),
            ..spec
        };
        let id = self.geometry(Shape::Spline(spec.clone()), Shape::Spline(spec));
        self.cad.locked.extend(nodes.iter().copied());
        self.cad.splines.push(Curve {
            id,
            degree: curve.degree,
            knots: curve.knots.clone(),
            nodes: nodes.clone(),
        });
        let weights: Vec<f64> = SPLINE_JOINS.iter().map(|(_, w)| *w).collect();
        let kind = SPLINE_JOINS[self.rng.weighted(&weights)].0;
        let d = self.dimension(kind, &[curve.id, id], 0.0, &[], &[]);
        self.help_parameter(curve.id, 1.0);
        self.help_parameter(id, 0.0);
        self.commit_join(kind, nodes[1], perp(tangent));
        record.helper = Some(id);
        record.dimensions.push(d);
    }

    /// Add a new cubic spline of four control points that starts at a new point on the ellipse `k`, with
    /// `DCM_EQUAL_CURVATURE` or `DCM_EQUAL_FIRST_DERIVATIVE` at the join. The first point has a coincidence with the
    /// ellipse at a help parameter t. The second control point is at a third of the derivative of the ellipse at t,
    /// thus the first derivatives agree at the join. The other two control points go away from the ellipse.
    fn join_ellipse(&mut self, k: usize, record: &mut Record) {
        let ellipse = self.cad.ellipses[k].ellipse;
        let Some((c, u, v, a, b)) = self.ellipse_frame(ellipse) else {
            return;
        };
        let t = self.ellipse_parameter();
        let [cos, sin] = direction_at(t);
        let start = add(c, add(scale(u, a * cos), scale(v, b * sin)));
        let derivative = add(scale(u, -a * sin), scale(v, b * cos));
        let Some(tangent) = unit(derivative) else {
            return;
        };
        let outward = if dot(perp(tangent), sub(start, c)) < 0.0 {
            scale(perp(tangent), -1.0)
        } else {
            perp(tangent)
        };
        let first = self.add_free_point(start);
        let coincident = self.dimension("DCM_COINCIDENT", &[first, ellipse], 0.0, &[], &[]);
        self.help_parameter(ellipse, t);
        let mut nodes = vec![first];
        for (along, away) in [(1.0 / 3.0, 0.0), (2.0 / 3.0, 0.3), (1.0, 0.6)] {
            let p = add(add(start, scale(derivative, along)), scale(outward, away));
            nodes.push(self.add_free_point(p));
        }
        let knots = clamped(3, 4);
        let spec = SplineSpec {
            rigidity: name("DCM_BS_RIGIDITY_FLEXIBLE"),
            periodic: false,
            dependence: None,
            parameterisation: None,
            degree: 3,
            knots: knots.clone(),
            control_points: Vec::new(),
            control_nodes: nodes.clone(),
            weights: Vec::new(),
            interpolation: Vec::new(),
            period_end: None,
        };
        let id = self.geometry(Shape::Spline(spec.clone()), Shape::Spline(spec));
        self.cad.locked.extend(nodes.iter().copied());
        self.cad.splines.push(Curve {
            id,
            degree: 3,
            knots,
            nodes: nodes.clone(),
        });
        let kind = if self.rng.chance(0.6) {
            "DCM_EQUAL_CURVATURE"
        } else {
            "DCM_EQUAL_FIRST_DERIVATIVE"
        };
        let d = self.dimension(kind, &[id, ellipse], 0.0, &[], &[]);
        self.help_parameter(id, 0.0);
        self.help_parameter(ellipse, t);
        self.commit_join(kind, nodes[1], outward);
        record.helper = Some(id);
        record.dimensions.extend([coincident, d]);
    }

    /// Add a new point on the ellipse of the coincidence `d1` at its help parameter, thus at the place of the point of
    /// `d1`, the p nodes of the two coincidences on the ellipse, and `DCM_EQUAL_PARAMETER` of the two p nodes. No
    /// erase erases the two points or the ellipse, because the p nodes depend on their coincidences.
    fn equal_parameter(&mut self, d1: u32, record: &mut Record) {
        let Some(spec) = self.dimensions.iter().find(|spec| spec.id == d1).cloned() else {
            return;
        };
        let [p, ellipse] = spec.geometry[..] else {
            return;
        };
        let Some(&t) = spec.help_parameters.get(&ellipse) else {
            return;
        };
        let second = self.add_free_point(self.design_point(p));
        let d2 = self.dimension("DCM_COINCIDENT", &[second, ellipse], 0.0, &[], &[]);
        self.help_parameter(ellipse, t);
        let rows = self.rank.unit_rows(second, 0);
        self.rank.commit(&rows);
        let mut nodes = Vec::new();
        for dimension in [d1, d2] {
            let id = self.id();
            self.wide.parameters.push(ParameterSpec {
                id,
                dimension,
                geometry: Some(ellipse),
                end: None,
            });
            self.steps.push(Step::Add { id });
            nodes.push(id);
        }
        let equal = self.unranked("DCM_EQUAL_PARAMETER", &nodes, 0.0, &[], &[]);
        self.cad.locked.extend([p, second, ellipse]);
        record.helper = Some(second);
        record.dimensions.extend([d2, equal]);
    }

    /// Drag a set that has no fix along a short mouse path: two to four small moves with `DCM_dynamic_evaluate`.
    /// Return `false` if the model has no such set. O(n) in the geometries.
    fn drag_set(&mut self) -> bool {
        let sets: Vec<u32> = self
            .live_g
            .iter()
            .copied()
            .filter(|g| matches!(self.design.get(g), Some(Shape::Set(_))) && !self.cad.fixed.contains(g))
            .collect();
        let Some(id) = self.pick(&sets) else {
            return false;
        };
        let heading = self.rng.range(0.0, 360.0);
        for _ in 0..self.rng.between(2, 4) {
            let step = scale(unit_at(heading), self.rng.range(0.02, 0.15));
            self.steps.push(Step::DynamicEvaluate {
                drags: vec![Drag {
                    id,
                    transformation: name("DCM_DT_TRANSLATION"),
                    matrix: translation(step),
                    value: 0.0,
                }],
                option: name("DCM_DRAG_POSSIBLE"),
                mode: name("DCM_STANDARD_SOLVE"),
            });
        }
        true
    }

    /// The events of the profile `wide` after the events of the CAD profile: zero to two changes of an option, fixes
    /// of a p node, or drags of a set, each with a solve. The exact variant has no events. O(e·n) for e events and n
    /// nodes.
    pub(super) fn wide_events(&mut self) {
        if self.knobs.exact {
            return;
        }
        for _ in 0..self.rng.weighted(&[0.4, 0.4, 0.2]) {
            let changed = match self.rng.weighted(&[0.5, 0.2, 0.3]) {
                0 => {
                    let option = OPTIONS[self.rng.below(OPTIONS.len())];
                    self.steps.push(Step::SetOption { option: name(option) });
                    true
                }
                1 => {
                    let nodes: Vec<u32> = self.wide.parameters.iter().map(|p| p.id).collect();
                    self.pick(&nodes).map(|id| self.steps.push(Step::Fix { id })).is_some()
                }
                _ => self.drag_set(),
            };
            if changed {
                self.solve();
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A sketch of the profile `wide` with fixed knobs.
    fn sketch() -> Sketch {
        let mut sketch = Sketch::new(
            Rng::new(7),
            Knobs {
                cap: MAX_GEOMETRIES,
                noise: 0.0,
                grid: None,
                style: Style::Well,
                builds: Builds::EachFeature,
                exact: true,
            },
        );
        sketch.profile = GeneratorProfile::Wide;
        sketch
    }

    /// Return the dimension types of the scenarios, by name. O(d) in the dimensions.
    fn types(scenarios: &[Scenario]) -> BTreeMap<String, usize> {
        let mut types = BTreeMap::new();
        for scenario in scenarios {
            for spec in &scenario.dimensions {
                if let EnumValue::Name(kind) = &spec.d_type {
                    *types.entry(kind.clone()).or_insert(0) += 1;
                }
            }
        }
        types
    }

    #[test]
    fn the_same_seed_gives_the_same_wide_session() {
        for seed in [0, 9, 1234, u64::MAX] {
            let a = generate_with(GeneratorProfile::Wide, seed, 30);
            assert_eq!(a, generate_with(GeneratorProfile::Wide, seed, 30));
            assert_eq!(
                generate_exact_with(GeneratorProfile::Wide, seed, 30),
                generate_exact_with(GeneratorProfile::Wide, seed, 30)
            );
            let text = serde_json::to_string(&a).unwrap();
            assert_eq!(
                Scenario::from_json(&text).unwrap(),
                a,
                "the JSON gives the same scenario"
            );
            assert!(a.name.starts_with("wide_"), "{}", a.name);
            assert!(a.callbacks.iter().any(|c| c == "directed_distance"));
        }
        assert_ne!(
            generate_with(GeneratorProfile::Wide, 1, 30),
            generate_with(GeneratorProfile::Cad, 1, 30)
        );
    }

    #[test]
    fn each_wide_session_is_valid_and_the_sessions_use_the_additions() {
        let mut scenarios = Vec::new();
        for seed in 0..150 {
            for size in [3, 8, 30] {
                for scenario in [
                    generate_with(GeneratorProfile::Wide, seed, size),
                    generate_exact_with(GeneratorProfile::Wide, seed, size),
                ] {
                    validate(&scenario).unwrap_or_else(|e| panic!("{}: {e}", scenario.name));
                    let count = scenario.geometry.len();
                    assert!((MIN_GEOMETRIES..=size).contains(&count), "{}: {count}", scenario.name);
                    assert_eq!(scenario.profile, Profile::Oracle);
                    scenarios.push(scenario);
                }
            }
        }
        let types = types(&scenarios);
        for kind in [
            "DCM_LOCK_WHOLE",
            "DCM_LOCK_CENTRE",
            "DCM_NORMAL",
            "DCM_EQUAL_DIRECTION",
            "DCM_EQUAL_FIRST_DERIVATIVE",
            "DCM_EQUAL_SECOND_DERIVATIVE",
            "DCM_EQUAL_CURVATURE",
            "DCM_EQUAL_CURVATURE_DERIVATIVE",
            "DCM_DEPENDENCE",
            "DCM_SIMPLE_DEPENDENCE",
            "DCM_CURVE_LENGTH",
            "DCM_ARC_LENGTH",
            "DCM_EQUAL",
            "DCM_DISTANCE_SIZE_VALUE",
            "DCM_EQUAL_PARAMETER",
        ] {
            assert!(types.get(kind).copied().unwrap_or(0) >= 3, "{kind}: {types:?}");
        }
        let has = |f: &dyn Fn(&Scenario) -> bool| scenarios.iter().filter(|s| f(s)).count();
        assert!(
            has(&|s| s.dimensions.iter().any(|d| d.direction.is_some())) > 20,
            "directed distances"
        );
        for kind in SETS {
            let set = |s: &Scenario| {
                s.geometry
                    .iter()
                    .any(|g| matches!(&g.shape, Shape::Set(spec) if spec.kind == name(kind)))
            };
            assert!(has(&set) > 5, "{kind}");
        }
        assert!(has(&|s| !s.parameters.is_empty()) > 3, "p nodes");
        let options: BTreeSet<&str> = scenarios
            .iter()
            .flat_map(|s| &s.steps)
            .filter_map(|step| match step {
                Step::SetOption {
                    option: EnumValue::Name(option),
                } => Some(option.as_str()),
                _ => None,
            })
            .collect();
        assert!(options.len() >= OPTIONS.len(), "{} options", options.len());
        for scenario in &scenarios {
            for step in &scenario.steps {
                if let Step::Call { function, args } = step
                    && function == "DCM_change_chirality"
                    && let Some(crate::calls::Arg::Node(g)) = args.get(1)
                {
                    assert!(
                        scenario.geometry.iter().any(|spec| spec.id == *g),
                        "{}: the chirality of a node that is not a geometry",
                        scenario.name
                    );
                }
            }
        }
        let stubs = ["DCM_move_to_set", "DCM_check_directed"];
        assert!(
            !scenarios
                .iter()
                .flat_map(|s| &s.steps)
                .any(|step| matches!(step, Step::Call { function, .. } if stubs.contains(&function.as_str()))),
            "a call of a stub"
        );
    }

    #[test]
    fn a_joined_spline_has_the_first_derivative_and_the_curvature_of_the_join() {
        let mut sketch = sketch();
        sketch.draw_spline(10, false);
        let mut record = Record {
            helper: None,
            dimensions: Vec::new(),
        };
        sketch.join_splines(0, &mut record);
        let (first, second) = (sketch.cad.splines[0].clone(), sketch.cad.splines[1].clone());
        assert_eq!(
            first.nodes[first.nodes.len() - 1],
            second.nodes[0],
            "the join shares a point"
        );
        let p = sketch.curve_points(&first);
        let q = sketch.curve_points(&second);
        let h = 1e-4;
        let s1 = |t: f64| spline_point(first.degree, &first.knots, &p, t);
        let s2 = |t: f64| spline_point(second.degree, &second.knots, &q, t);
        // One-sided differences: the value at the last knot is 0.
        let d1 = scale(sub(s1(1.0 - h), s1(1.0 - 2.0 * h)), 1.0 / h);
        let d2 = scale(sub(s2(2.0 * h), s2(h)), 1.0 / h);
        assert!(distance(d1, d2) < 1e-2 * norm(d1), "{d1:?} {d2:?}");
        let curvature = |a: Vec2, b: Vec2, c: Vec2| {
            let (v, w) = (sub(b, a), sub(c, b));
            cross(v, w) / (norm(v) * norm(v) * norm(v))
        };
        let k1 = curvature(s1(1.0 - 3.0 * h), s1(1.0 - 2.0 * h), s1(1.0 - h));
        let k2 = curvature(s2(h), s2(2.0 * h), s2(3.0 * h));
        assert!((k1 - k2).abs() < 1e-2 * k1.abs().max(1.0), "{k1} {k2}");
        let spec = &sketch.dimensions[sketch.dimensions.len() - 1];
        assert_eq!(spec.help_parameters[&first.id], 1.0);
        assert_eq!(spec.help_parameters[&second.id], 0.0);
    }

    #[test]
    fn a_normal_line_goes_through_the_center_and_a_lock_takes_the_freedoms() {
        let mut sketch = sketch();
        sketch.add_circle([1.0, 2.0], 0.5);
        let circle = sketch.rounds[0].circle;
        let free = sketch.rank.dof();
        sketch.apply(Feature::Wide(WideFeature::Normal(circle)));
        assert_eq!(sketch.rank.dof(), free + 1, "a line with one constraint");
        let line = sketch.records[0].helper.unwrap();
        let Some(Shape::Line { point, direction }) = sketch.design.get(&line).cloned() else {
            panic!("no line");
        };
        assert!(line_distance([1.0, 2.0], point, direction) < 1e-12);
        let spec = &sketch.dimensions[sketch.dimensions.len() - 1];
        assert_eq!(spec.d_type, name("DCM_NORMAL"));
        assert!(spec.help_points.contains_key(&circle));
        sketch.apply(Feature::Wide(WideFeature::LockCentre(circle)));
        assert_eq!(sketch.rank.dof(), free - 1);
        let rows = sketch.wide_rows(WideFeature::LockWhole(circle)).unwrap();
        assert_eq!(sketch.rank.independent(&rows, CONDITIONED), 1, "the radius is free");
    }

    #[test]
    fn a_directed_distance_and_a_size_are_lengths() {
        let mut sketch = sketch();
        let segment = sketch.add_segment([0.0, 0.0], [2.0, -1.0]);
        let free = sketch.rank.dof();
        let (direction, _, value) = sketch.directed(segment.start, segment.end, false);
        assert_eq!((direction, value), ([0.0, -1.0], 1.0));
        sketch.apply(Feature::Wide(WideFeature::Directed(segment.start, segment.end, true)));
        let spec = &sketch.dimensions[sketch.dimensions.len() - 1];
        assert_eq!((spec.direction, spec.value), (Some([1.0, 0.0]), 2.0));
        assert_eq!(sketch.rank.dof(), free - 1);
        sketch.apply(Feature::Wide(WideFeature::SizeLength(0)));
        assert_eq!(sketch.rank.dof(), free - 2);
        let kinds: Vec<&EnumValue> = sketch.dimensions.iter().rev().take(2).map(|d| &d.d_type).collect();
        assert_eq!(kinds, [&name("DCM_DISTANCE_SIZE_VALUE"), &name("DCM_EQUAL")]);
        let size = sketch.geometry.last().map(|g| g.shape.clone());
        assert!(
            matches!(size, Some(Shape::Size(v)) if (v - maths::sqrt(5.0)).abs() < 1e-12),
            "{size:?}"
        );
    }
}
