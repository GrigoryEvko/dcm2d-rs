//! The API profile of the generator (task C.1el): a CAD session that then calls the functions of the C interface that
//! the profiles `cad` and `comsol` do not call.
//!
//! Each session starts with the model of the CAD profile of its seed with no calls of task T.4 at the end (the
//! function `cad::model`). Then most sessions add one to four islands: small models with their own nodes, which no
//! constraint joins to the sketch, for the node kinds that the sketch does not have: free variables and equations with
//! g terms, p nodes on curves and at the ends of constraints, a conic, an offset curve, a 2D pattern, a copy, or a
//! relative transform, a scalable set, a parametric curve with extensions, and an arc length for the winding angle.
//! Then it makes 15 to 35 actions, each a call of one function of the interface with valid arguments, and a solve
//! between some of them:
//!
//! - The accessors, the walks `DCM_get_X_of_Y`, the lists, the labels, the resets of one node, the statuses of the
//!   variables, the equations, and the p nodes, and the satisfied tests of the equations.
//! - The versions, the options, the journal, the debug transmit file, the frustum tables, the thread functions, a
//!   second system, and `DCM_erase_all`.
//! - The rows of [`crate::calls::CALLS`]: the solves of the other forms, the drags of the previous interface, the
//!   enquiries of the transforms and the freedoms, the checks, the deduce, the auto-constrain, the auto-dimension, the
//!   adds with values, and the queries of the patterns and the curves.
//!
//! Some sessions also have other resolutions (`DCM_dimension_system3`) or the tasks of the library
//! (`run_multiple_tasks`). The steps of the CAD model of a seed do not change. A different stream of random numbers
//! (the seed with a salt) selects the islands and the actions. The port stops at the first call of a stub of
//! `dcm-capi`, as the port runner gives it. Thus the ranked stops of the profile are a list of the work on the stubs.

use std::collections::{BTreeMap, BTreeSet};

pub mod feat;
pub mod ineq;
pub mod matrix;
pub mod pgm;

use super::*;
use crate::calls::Arg;
use crate::parametric::{OffsetSpec, ParametricSpec};
use crate::scenario::{
    ConicSpec, EquationSpec, ParameterSpec, PatternKind, PatternSpec, SetSpec, SplineSpec, TaskOrder, TermSpec,
    VERSION_BUFFER, VariableSpec, WALK_BUFFER,
};

/// The value that changes the seed of the CAD model into the seed of the islands and the actions.
const SALT: u64 = 0xc1e1_0a91_5eed_0001;

/// The callbacks with no default of the deduce, the auto-constrain, and the auto-dimension (refer to
/// [`crate::calls::NEEDED_CALLBACKS`]). Each session registers them, because a call of one of these functions needs
/// them, and the library calls them only from these functions.
const AUTO_CALLBACKS: [&str; 8] = [
    "automatic_class",
    "automatic_constraint",
    "automatic_constraint3",
    "automatic_dimension",
    "automatic_dir_dimension",
    "deduced_class",
    "deduced_constraint",
    "deduced_constraint4",
];

/// The callbacks of the equations with a g term or a p term: the residual and the derivative of a non-linear equation.
const EQUATION_CALLBACKS: [&str; 2] = ["equation_residual", "equation_derivative_value"];

/// The callbacks of the pattern islands, as the scenarios `p4_*` register them.
const PATTERN_CALLBACKS: [&str; 8] = [
    "abort_dcm",
    "relative_transform_transform",
    "copy_transform",
    "pattern_multiplier",
    "pattern_2d_multipliers",
    "pattern_value_update",
    "pattern_2d_value_update",
    "update_copy_transform",
];

/// The callbacks of a parametric curve with extensions, as the scenario `cb_parametric_extensions` registers them.
const PARAMETRIC_CALLBACKS: [&str; 12] = [
    "parametric_limits",
    "parametric_period",
    "parametric_direction",
    "parametric_evaluator",
    "parametric_n_discons",
    "parametric_discon_data",
    "p_node_discon_side",
    "parametric_extension_data",
    "parametric_extension_parameters",
    "parametric_extension_evaluator",
    "parametric_regenerate",
    "parametric_undo_regenerate",
];

/// The option keys that the option queries ask for: keys of `x1_versions`, of COMSOL, and of the CAD profile, and a key
/// that the library does not know.
const OPTION_KEYS: [i32; 10] = [10060, 10180, 10270, 10400, 10420, 10440, 17703, 10030, 12345, -1];

/// The kind of one node of an API session.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Kind {
    /// A point
    Point,
    /// A line
    Line,
    /// A circle
    Circle,
    /// An ellipse
    Ellipse,
    /// A spline
    Spline,
    /// A conic
    Conic,
    /// An offset curve
    Offset,
    /// A parametric curve
    Parametric,
    /// A set
    Set,
    /// A size
    Size,
    /// A pattern node of this kind
    Pattern(PatternKind),
    /// A dimension on two or more geometries: a d node
    D,
    /// A dimension on one geometry: an r node
    R,
    /// A variable
    V,
    /// A p node
    P,
    /// An equation
    E,
    /// A term of an equation
    Term,
}

impl Kind {
    /// Return the kind of the shape of a geometry.
    const fn of_shape(shape: &Shape) -> Self {
        match shape {
            Shape::Point(_) => Self::Point,
            Shape::Line { .. } => Self::Line,
            Shape::Circle { .. } => Self::Circle,
            Shape::Ellipse { .. } => Self::Ellipse,
            Shape::Spline(_) => Self::Spline,
            Shape::Parametric(_) => Self::Parametric,
            Shape::Offset(_) => Self::Offset,
            Shape::Conic(_) => Self::Conic,
            Shape::Set(_) => Self::Set,
            Shape::Size(_) => Self::Size,
        }
    }

    /// Return the letter of the kind in the names of the C functions: `g` for a geometry and a pattern node.
    const fn letter(self) -> char {
        match self {
            Self::D => 'd',
            Self::R => 'r',
            Self::V => 'v',
            Self::P => 'p',
            Self::E => 'e',
            Self::Term => 't',
            _ => 'g',
        }
    }

    /// Return `true` for a point, a line, or a circle: the geometries of the checks and of the auto functions.
    const fn simple(self) -> bool {
        matches!(self, Self::Point | Self::Line | Self::Circle)
    }
}

/// The pairs (from, to) of the walks `DCM_get_<to>_of_<from>` of the interface.
const WALKS: [(char, char); 20] = [
    ('g', 'd'),
    ('p', 'd'),
    ('v', 'd'),
    ('g', 'e'),
    ('p', 'e'),
    ('v', 'e'),
    ('d', 'g'),
    ('e', 'g'),
    ('g', 'g'),
    ('p', 'g'),
    ('r', 'g'),
    ('d', 'p'),
    ('e', 'p'),
    ('g', 'p'),
    ('g', 'r'),
    ('v', 'r'),
    ('g', 's'),
    ('d', 'v'),
    ('e', 'v'),
    ('r', 'v'),
];

/// The state of the generator of one API session.
struct Api {
    /// The random numbers of the islands and the actions
    rng: Rng,
    /// The scenario that grows
    scenario: Scenario,
    /// The next free id
    next_id: u32,
    /// The kind of each id
    kinds: BTreeMap<u32, Kind>,
    /// The nodes in the system
    live: BTreeSet<u32>,
    /// The geometries with a fix
    fixed: BTreeSet<u32>,
    /// The frozen geometries
    frozen: BTreeSet<u32>,
    /// The ids that an erase must not erase: the nodes of the islands, which other nodes need
    locked: BTreeSet<u32>,
    /// The center of the current island
    origin: Vec2,
    /// The number of islands
    islands: usize,
}

/// Return an enum value of a member name.
fn name(text: &str) -> EnumValue {
    EnumValue::Name(text.to_owned())
}

/// Return the knots and the control points of a uniform periodic B-spline of the degree `degree` on the n control
/// points `points`, as the original reads them. The control points are the n points, then the first `degree` points
/// again. The n + 2 degree + 1 knots are (i − degree) / n, thus the curve has the parameters 0 to 1. O(n).
///
/// `update_spline` (0x99c9f0) copies cp_n + degree + 1 knots, also for a periodic spline. `process_spline`
/// (0x9a07a0) gives the last `degree` control points the g nodes of the first `degree` control points.
fn periodic_spline(points: &[Vec2], degree: usize) -> (Vec<f64>, Vec<Vec2>) {
    let n = points.len();
    let knots = (0..=n + 2 * degree)
        .map(|i| (i as f64 - degree as f64) / n as f64)
        .collect();
    let wrapped = points.iter().cycle().take(n + degree).copied().collect();
    (knots, wrapped)
}

/// Return a step that calls a C function of the table [`crate::calls::CALLS`].
fn call(function: &str, args: Vec<Arg>) -> Step {
    Step::Call {
        function: function.to_owned(),
        args,
    }
}

/// Return the transform of a move by `step`.
const fn translation(step: Vec2) -> [[f64; 3]; 3] {
    [[1.0, 0.0, step[0]], [0.0, 1.0, step[1]], [0.0, 0.0, 1.0]]
}

impl Api {
    /// Make the state of a session from the CAD model of the seed. The kinds and the nodes in the system come from the
    /// steps of the model. O(s·n) for s steps and n nodes.
    fn new(seed: u64, scenario: Scenario) -> Self {
        let mut kinds = BTreeMap::new();
        for spec in &scenario.geometry {
            kinds.insert(spec.id, Kind::of_shape(&spec.shape));
        }
        for spec in &scenario.patterns {
            kinds.insert(spec.id, Kind::Pattern(spec.kind));
        }
        for spec in &scenario.dimensions {
            kinds.insert(spec.id, if spec.geometry.len() == 1 { Kind::R } else { Kind::D });
        }
        for spec in &scenario.variables {
            kinds.insert(spec.id, Kind::V);
        }
        for spec in &scenario.parameters {
            kinds.insert(spec.id, Kind::P);
        }
        for spec in &scenario.equations {
            kinds.insert(spec.id, Kind::E);
            for term in &spec.terms {
                kinds.insert(term.id, Kind::Term);
            }
        }
        let next_id = kinds.keys().next_back().map_or(1, |last| last + 1);
        let mut api = Self {
            rng: Rng::new(seed ^ SALT),
            scenario,
            next_id,
            kinds,
            live: BTreeSet::new(),
            fixed: BTreeSet::new(),
            frozen: BTreeSet::new(),
            locked: BTreeSet::new(),
            origin: [0.0, 0.0],
            islands: 0,
        };
        let steps = api.scenario.steps.clone();
        for step in &steps {
            api.track(step);
        }
        api
    }

    /// Change the nodes in the system for a step that adds or erases nodes, or that fixes or freezes a geometry. An
    /// erase of a geometry also erases the dimensions on it. The variables, the p nodes, and the terms of an erased
    /// node leave the set too, because the library can erase them with it. O(n) in the nodes.
    fn track(&mut self, step: &Step) {
        match step {
            Step::Add { id } => {
                self.live.insert(*id);
            }
            Step::AddAll => {
                let ids: Vec<u32> = self.kinds.keys().copied().collect();
                self.live.extend(ids);
            }
            Step::Erase { id } => {
                self.live.remove(id);
                self.cascade();
            }
            Step::EraseAll => self.live.clear(),
            Step::Fix { id } => {
                self.fixed.insert(*id);
            }
            Step::Freeze { id } => {
                if !self.frozen.remove(id) {
                    self.frozen.insert(*id);
                }
            }
            _ => {}
        }
    }

    /// Remove from the set of the nodes in the system each node that needs a node that is not in the set. Repeat
    /// until no node leaves. O(n²) in the nodes at worst.
    fn cascade(&mut self) {
        loop {
            let gone: Vec<u32> = self
                .live
                .iter()
                .copied()
                .filter(|id| self.needs(*id).iter().any(|need| !self.live.contains(need)))
                .collect();
            if gone.is_empty() {
                return;
            }
            for id in gone {
                self.live.remove(&id);
            }
        }
    }

    /// Return the ids that the node `id` needs in the system. O(n) in the nodes of the scenario.
    fn needs(&self, id: u32) -> Vec<u32> {
        let s = &self.scenario;
        if let Some(spec) = s.dimensions.iter().find(|d| d.id == id) {
            return spec.geometry.clone();
        }
        if let Some(spec) = s.variables.iter().find(|v| v.id == id) {
            return spec.dimension.into_iter().collect();
        }
        if let Some(spec) = s.parameters.iter().find(|p| p.id == id) {
            return std::iter::once(spec.dimension).chain(spec.geometry).collect();
        }
        if let Some(spec) = s.patterns.iter().find(|p| p.id == id) {
            return spec.geometry.clone();
        }
        if let Some(spec) = s.geometry.iter().find(|g| g.id == id) {
            return match &spec.shape {
                Shape::Spline(spline) => spline
                    .control_nodes
                    .iter()
                    .copied()
                    .chain(spline.interpolation.iter().filter_map(|c| c.node))
                    .collect(),
                Shape::Conic(conic) => conic.control_nodes.clone(),
                Shape::Offset(offset) => vec![offset.parent],
                _ => Vec::new(),
            };
        }
        for equation in &s.equations {
            if let Some(term) = equation.terms.iter().find(|t| t.id == id) {
                return vec![equation.id, term.node];
            }
        }
        Vec::new()
    }

    /// Push a step and change the nodes in the system for it.
    fn push(&mut self, step: Step) {
        self.track(&step);
        self.scenario.steps.push(step);
    }

    /// Return a random value from `low` to `high` on the grid `step`.
    fn value(&mut self, low: f64, high: f64, step: f64) -> f64 {
        snap(self.rng.range(low, high), step)
    }

    /// Return a new id.
    fn id(&mut self) -> u32 {
        let id = self.next_id;
        self.next_id += 1;
        id
    }

    /// Register the callbacks `names` that the scenario does not register yet.
    fn register(&mut self, names: &[&str]) {
        for name in names {
            if !self.scenario.registers(name) {
                self.scenario.callbacks.push((*name).to_owned());
            }
        }
    }

    /// Return a point of the current island at the offset (x, y) from its center.
    const fn at(&self, x: f64, y: f64) -> Vec2 {
        [self.origin[0] + x, self.origin[1] + y]
    }

    /// Move the center of the islands to a new place far from the sketch and from the other islands.
    fn next_island(&mut self) {
        self.islands += 1;
        self.origin = [
            snap(self.rng.range(60.0, 80.0) + 30.0 * self.islands as f64, 0.5),
            snap(self.rng.range(-30.0, 30.0), 0.5),
        ];
    }

    /// Add a geometry to the scenario, with no step. Return its id.
    fn geometry(&mut self, shape: Shape) -> u32 {
        let id = self.id();
        self.kinds.insert(id, Kind::of_shape(&shape));
        self.scenario.geometry.push(GeometrySpec {
            id,
            shape,
            answers: BTreeMap::new(),
            values: BTreeMap::new(),
        });
        self.locked.insert(id);
        id
    }

    /// Add a dimension to the scenario, with no step. Return its id.
    fn dimension(&mut self, kind: &str, value: f64, geometry: Vec<u32>) -> u32 {
        let id = self.id();
        self.kinds
            .insert(id, if geometry.len() == 1 { Kind::R } else { Kind::D });
        self.scenario.dimensions.push(DimensionSpec {
            id,
            d_type: name(kind),
            value,
            geometry,
            answers: BTreeMap::new(),
            multipliers: Vec::new(),
            help_parameters: BTreeMap::new(),
            parameters: None,
            help_points: BTreeMap::new(),
            direction: None,
        });
        self.locked.insert(id);
        id
    }

    /// Return the dimension spec of an id. The id must be a dimension of the scenario.
    fn dimension_mut(&mut self, id: u32) -> &mut DimensionSpec {
        self.scenario
            .dimensions
            .iter_mut()
            .find(|d| d.id == id)
            .unwrap_or_else(|| unreachable!("the dimension {id} is in the scenario"))
    }

    /// Add the steps that add the nodes `ids`, in sequence.
    fn add_all(&mut self, ids: &[u32]) {
        for id in ids {
            self.push(Step::Add { id: *id });
        }
    }

    /// Fix the geometries `ids`.
    fn fix_all(&mut self, ids: &[u32]) {
        for id in ids {
            self.push(Step::Fix { id: *id });
        }
    }

    /// Add a variable to the scenario, with no step: free, or on a dimension. Return its id.
    fn variable(&mut self, dimension: Option<u32>, value: f64) -> u32 {
        let id = self.id();
        self.kinds.insert(id, Kind::V);
        self.scenario.variables.push(VariableSpec {
            id,
            dimension,
            value,
            answers: BTreeMap::new(),
            values: BTreeMap::new(),
        });
        self.locked.insert(id);
        id
    }

    /// Add an equation and its terms (node, coefficient) to the scenario, with no step. Return the ids of the equation
    /// and of the terms.
    fn equation(&mut self, linear: bool, constant: f64, terms: &[(u32, f64)]) -> (u32, Vec<u32>) {
        let id = self.id();
        self.kinds.insert(id, Kind::E);
        let terms: Vec<TermSpec> = terms
            .iter()
            .map(|&(node, coefficient)| {
                let term = self.id();
                self.kinds.insert(term, Kind::Term);
                TermSpec {
                    id: term,
                    node,
                    coefficient,
                    equation_pointer: false,
                }
            })
            .collect();
        let ids = terms.iter().map(|t| t.id).collect();
        self.scenario.equations.push(EquationSpec {
            id,
            e_type: name(if linear {
                "DCM_LINEAR_EQUATION"
            } else {
                "DCM_NON_LINEAR_EQUATION"
            }),
            constant,
            terms,
            values: BTreeMap::new(),
        });
        self.locked.insert(id);
        (id, ids)
    }

    /// Add a p node to the scenario, with no step: on a geometry of a dimension, or at an end of a dimension. Return
    /// its id.
    fn parameter(&mut self, dimension: u32, geometry: Option<u32>, end: Option<i64>) -> u32 {
        let id = self.id();
        self.kinds.insert(id, Kind::P);
        self.scenario.parameters.push(ParameterSpec {
            id,
            dimension,
            geometry,
            end: end.map(EnumValue::Int),
        });
        self.locked.insert(id);
        id
    }

    /// Add a solve: `DCM_re_evaluate` or `DCM_evaluate`.
    fn solve(&mut self) {
        let step = if self.rng.chance(0.7) {
            Step::ReEvaluate { flag: 1 }
        } else {
            Step::Evaluate
        };
        self.push(step);
    }

    // The islands.

    /// Add free variables, a variable of a distance, a variable of a radius, a non-linear equation with a g term, and a
    /// linear equation with a g term, as the scenario `e2_equation_g_node` has them.
    fn equations_island(&mut self) {
        self.register(&EQUATION_CALLBACKS);
        let radius = snap(self.rng.range(0.5, 2.0), 0.25);
        let circle = self.geometry(Shape::Circle {
            center: self.at(0.0, 0.0),
            radius,
        });
        let a = self.geometry(Shape::Point(self.at(3.0, 0.0)));
        let b = self.geometry(Shape::Point(self.at(6.0, 0.5)));
        let length = snap(self.rng.range(2.0, 4.0), 0.5);
        let distance = self.dimension("DCM_DISTANCE", length, vec![a, b]);
        let round = self.dimension("DCM_RADIUS", radius, vec![circle]);
        self.add_all(&[circle, a, b, distance, round]);
        self.fix_all(&[a]);
        let start = self.value(-1.0, 1.0, 0.25);
        let free = self.variable(None, start);
        let on_distance = self.variable(Some(distance), length);
        let on_radius = self.variable(Some(round), radius);
        self.add_all(&[free, on_distance, on_radius]);
        let (nonlinear, terms) = self.equation(false, 2.0 * radius, &[(circle, 0.0), (free, -2.0)]);
        self.add_all(&[nonlinear]);
        self.add_all(&terms);
        let (linear, terms) = self.equation(true, -1.0, &[(on_distance, 1.0), (a, -1.0)]);
        self.add_all(&[linear]);
        self.add_all(&terms);
        if self.rng.chance(0.5) {
            let (both, terms) = self.equation(true, 0.0, &[(on_radius, 1.0), (free, -1.0)]);
            self.add_all(&[both]);
            self.add_all(&terms);
        }
    }

    /// Add p nodes on an ellipse and at the end of a point on a line, a dimension between two p nodes, and a linear
    /// equation of a p node, as the scenarios `e2_equal_parameter`, `e2_equal_parameter_no_curve`, and
    /// `e2_p_node_term` have them.
    fn parameters_island(&mut self) {
        self.register(&EQUATION_CALLBACKS);
        let ellipse = self.geometry(Shape::Ellipse {
            center: self.at(0.0, 0.0),
            direction: [1.0, 0.0],
            major_radius: 3.0,
            minor_radius: 2.0,
        });
        let a = self.geometry(Shape::Point(self.at(2.9, 0.6)));
        let b = self.geometry(Shape::Point(self.at(-0.5, 2.1)));
        let far = self.geometry(Shape::Point(self.at(4.5, 0.6)));
        let on_a = self.dimension("DCM_COINCIDENT", 0.0, vec![a, ellipse]);
        self.dimension_mut(on_a).help_parameters.insert(ellipse, 0.2);
        let on_b = self.dimension("DCM_COINCIDENT", 0.0, vec![b, ellipse]);
        self.dimension_mut(on_b).help_parameters.insert(ellipse, 1.1);
        let length = self.value(1.0, 2.0, 0.25);
        let distance = self.dimension("DCM_DISTANCE", length, vec![far, a]);
        self.add_all(&[ellipse, a, b, far, on_a, on_b, distance]);
        self.fix_all(&[ellipse]);
        let pa = self.parameter(on_a, Some(ellipse), None);
        let pb = self.parameter(on_b, Some(ellipse), None);
        self.add_all(&[pa, pb]);
        if self.rng.chance(0.5) {
            let equal = self.dimension("DCM_EQUAL_PARAMETER", 0.0, vec![pa, pb]);
            self.add_all(&[equal]);
        }
        let line = self.geometry(Shape::Line {
            point: self.at(0.0, 5.0),
            direction: [1.0, 0.0],
        });
        let q = self.geometry(Shape::Point(self.at(1.0, 5.5)));
        let on_line = self.dimension("DCM_COINCIDENT", 0.0, vec![q, line]);
        self.add_all(&[line, q, on_line]);
        self.fix_all(&[line]);
        let end = self.rng.below(2) as i64;
        // The original makes a p node at an end only for a d node on one geometry (the scenario
        // `e2_equal_parameter_no_curve`), thus this add gives null. The call stays for the coverage, and no later step
        // uses the node.
        let at_end = self.parameter(on_line, None, Some(end));
        self.scenario.steps.push(Step::Add { id: at_end });
        // A linear equation: the callback `equation_residual` of the test application has no value of a p node.
        let (equation, terms) = self.equation(true, -0.5, &[(pa, 1.0)]);
        self.add_all(&[equation]);
        self.add_all(&terms);
        if self.rng.chance(0.3) {
            self.push(Step::Fix { id: pb });
        }
    }

    /// Add a flexible conic of three control points or three control nodes, with the callbacks of a conic, as the
    /// scenarios `cb_conic_update` and `cb_conic_update_answer` have it.
    fn conic_island(&mut self) {
        self.register(&["conic_update", "conic_changed"]);
        let anchor = self.geometry(Shape::Point(self.at(4.0, 0.0)));
        let corners = [self.at(0.0, 0.0), self.at(1.0, 1.0), self.at(2.0, 0.0)];
        let rho = snap(self.rng.range(0.3, 0.7), 0.05);
        let mut conic = ConicSpec {
            kind: name("DCM_CONIC_TYPE_BEZIER"),
            shape: None,
            rigidity: name(if self.rng.chance(0.7) {
                "DCM_CONIC_RIGIDITY_FLEXIBLE"
            } else {
                "DCM_CONIC_RIGIDITY_RIGID"
            }),
            rho: Some(rho),
            control_points: Vec::new(),
            control_nodes: Vec::new(),
        };
        self.add_all(&[anchor]);
        self.fix_all(&[anchor]);
        let end = if self.rng.chance(0.5) {
            let nodes: Vec<u32> = corners.iter().map(|c| self.geometry(Shape::Point(*c))).collect();
            self.add_all(&nodes);
            self.fix_all(&nodes[..2]);
            conic.control_nodes = nodes.clone();
            nodes[2]
        } else {
            conic.control_points = corners.to_vec();
            let end = self.geometry(Shape::Point(corners[2]));
            self.add_all(&[end]);
            end
        };
        let id = self.geometry(Shape::Conic(conic));
        if self.rng.chance(0.5)
            && let Some(spec) = self.scenario.geometry.last_mut()
        {
            spec.values
                .insert("conic_update".to_owned(), vec![snap(rho + 0.1, 0.05)]);
        }
        let distance = self.dimension("DCM_DISTANCE", 1.5, vec![anchor, end]);
        self.add_all(&[distance, id]);
        self.push(Step::Status { id });
    }

    /// Add an offset of a fixed ellipse, a point on the offset with a help parameter, and a distance, as the scenarios
    /// `cb_offset_ellipse` and `cb_offset_inside` have them.
    fn offset_island(&mut self) {
        self.register(&["offset_orientation", "offset_distance", "update_offset_data"]);
        let ellipse = self.geometry(Shape::Ellipse {
            center: self.at(0.0, 0.0),
            direction: [1.0, 0.0],
            major_radius: 3.0,
            minor_radius: 2.0,
        });
        let side = [
            "DCM_OFFSET_OUTSIDE",
            "DCM_OFFSET_INSIDE",
            "DCM_OFFSET_LEFT",
            "DCM_OFFSET_RIGHT",
        ][self.rng.below(4)];
        let distance = self.value(0.25, 0.75, 0.25);
        let offset = self.geometry(Shape::Offset(OffsetSpec {
            parent: ellipse,
            distance,
            side: name(side),
        }));
        let point = self.geometry(Shape::Point(self.at(3.6, 0.2)));
        let center = self.geometry(Shape::Point(self.at(0.0, 0.0)));
        let on = self.dimension("DCM_COINCIDENT", 0.0, vec![point, offset]);
        self.dimension_mut(on).help_parameters.insert(offset, 0.1);
        let length = self.value(2.5, 3.5, 0.25);
        let distance = self.dimension("DCM_DISTANCE", length, vec![center, point]);
        self.add_all(&[point, center, ellipse]);
        self.fix_all(&[ellipse, center]);
        self.add_all(&[offset, on, distance]);
    }

    /// Add a 2D pattern, a copy, or a relative transform with their constraints, as the scenarios `p4_pattern_2d`,
    /// `p4_copy`, and `p4_relative_transform` have them.
    fn pattern_island(&mut self) {
        self.register(&PATTERN_CALLBACKS);
        let id = self.id();
        match self.rng.below(3) {
            0 => {
                let x = self.geometry(Shape::Line {
                    point: self.at(0.0, 0.0),
                    direction: [1.0, 0.0],
                });
                let y = self.geometry(Shape::Line {
                    point: self.at(0.0, 0.0),
                    direction: [0.0, 1.0],
                });
                let start = self.geometry(Shape::Point(self.at(0.0, 0.0)));
                let copy = self.geometry(Shape::Point(self.at(2.25, 1.75)));
                self.add_all(&[x, y, start, copy]);
                self.fix_all(&[x, y, start]);
                self.pattern(id, PatternKind::Pattern2d, vec![x, y], None);
                let patterned = self.dimension("DCM_PATTERNED_2D", 0.0, vec![start, copy, id]);
                self.dimension_mut(patterned).multipliers = vec![1, 2];
                let first = self.dimension("DCM_PATTERN_2D_VALUE_1", 2.0, vec![id]);
                let second = self.dimension("DCM_PATTERN_2D_VALUE_2", 1.0, vec![id]);
                self.add_all(&[id, patterned, first, second]);
            }
            1 => {
                // The original copies only a parametric curve, a spline, a conic, or an offset curve (the scenario
                // `p4_copy` gives null for a point and a circle). Thus the copy is a copy of a spline.
                let points = [(0.0, 0.0), (1.0, 2.0), (3.0, 2.0), (4.0, 0.0)];
                let spline = self.geometry(Shape::Spline(SplineSpec {
                    rigidity: name("DCM_BS_RIGIDITY_RIGID"),
                    periodic: false,
                    dependence: None,
                    parameterisation: None,
                    degree: 2,
                    knots: vec![0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0],
                    control_points: points.iter().map(|&(x, y)| self.at(x, y)).collect(),
                    control_nodes: Vec::new(),
                    weights: Vec::new(),
                    interpolation: Vec::new(),
                    period_end: None,
                }));
                let a = self.geometry(Shape::Point(self.at(1.2, 1.6)));
                let b = self.geometry(Shape::Point(self.at(1.0, 0.0)));
                self.add_all(&[spline, a, b]);
                self.fix_all(&[spline, b]);
                let shift = self.value(1.0, 3.0, 0.5);
                self.pattern(
                    id,
                    PatternKind::Copy,
                    vec![spline],
                    Some([[1.0, 0.0, shift], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]),
                );
                let on = self.dimension("DCM_COINCIDENT", 0.0, vec![a, spline]);
                self.dimension_mut(on).help_parameters.insert(spline, 0.25);
                let distance = self.dimension("DCM_DISTANCE", 1.0, vec![a, b]);
                self.add_all(&[id, on, distance]);
            }
            _ => {
                let points: Vec<u32> = [(0.0, 0.0), (1.0, 2.0), (3.0, 0.0), (4.0, 2.0), (-1.5, -2.5)]
                    .iter()
                    .map(|&(x, y)| self.geometry(Shape::Point(self.at(x, y))))
                    .collect();
                self.add_all(&points);
                self.fix_all(&points[..3]);
                let distance = self.dimension("DCM_DISTANCE", 2.0, vec![points[0], points[4]]);
                self.add_all(&[distance]);
                self.pattern(
                    id,
                    PatternKind::RelativeTransform,
                    Vec::new(),
                    Some([[1.0, 0.0, 0.5], [0.0, 1.0, 1.5], [0.0, 0.0, 1.0]]),
                );
                let first = self.dimension("DCM_EQUAL_RELATIVE_TRANSFORM", 0.0, vec![points[0], points[1], id]);
                let second = self.dimension("DCM_EQUAL_RELATIVE_TRANSFORM", 0.0, vec![points[2], points[3], id]);
                self.add_all(&[id, first, second]);
            }
        }
        self.push(Step::Reset { n: 0 });
        self.push(Step::ReEvaluate { flag: 1 });
    }

    /// Add a pattern node to the scenario with the id `id`, with no step.
    fn pattern(&mut self, id: u32, kind: PatternKind, geometry: Vec<u32>, matrix: Option<[[f64; 3]; 3]>) {
        self.kinds.insert(id, Kind::Pattern(kind));
        self.scenario.patterns.push(PatternSpec {
            id,
            kind,
            geometry,
            start: Vec::new(),
            matrix,
            answers: BTreeMap::new(),
        });
        self.locked.insert(id);
    }

    /// Add a set of three points with `DCM_move_to_set` and two distances, as the scenarios `cb_scalable_set` and
    /// `cb_bi_scalable_set` have them.
    fn set_island(&mut self) {
        self.register(&["scaling_centre", "scale_direction"]);
        let kind = ["DCM_SCALABLE_SET", "DCM_UNI_SCALABLE_SET", "DCM_BI_SCALABLE_SET"][self.rng.below(3)];
        let points: Vec<u32> = [(0.0, 0.0), (3.0, 0.0), (0.0, 2.0)]
            .iter()
            .map(|&(x, y)| self.geometry(Shape::Point(self.at(x, y))))
            .collect();
        let set = self.geometry(Shape::Set(SetSpec {
            kind: name(kind),
            direction: (kind == "DCM_UNI_SCALABLE_SET").then_some([1.0, 0.0]),
        }));
        self.add_all(&points);
        self.add_all(&[set]);
        for point in &points {
            self.push(call("DCM_move_to_set", vec![Arg::Node(*point), Arg::Node(set)]));
        }
        let first = self.dimension("DCM_DISTANCE", 6.0, vec![points[0], points[1]]);
        let second = self.dimension("DCM_DISTANCE", 3.0, vec![points[0], points[2]]);
        self.add_all(&[first, second]);
    }

    /// Add a parametric curve with extensions and a dependence on a point, with a point on the curve and a distance, as
    /// the scenario `cb_parametric_extensions` has them.
    fn parametric_island(&mut self) {
        self.register(&PARAMETRIC_CALLBACKS);
        let follow = self.geometry(Shape::Point(self.at(0.0, -1.0)));
        let text = format!(
            r#"{{ "origin": [{}, {}], "x": [0.0, 1.0], "y": [0.0, 0.0, 0.5], "limits": [-1.0, 1.0], "follow": {follow},
            "extension_min": {{ "type": "DCM_PARA_EXT_TYPE_CUSTOM", "parameters": [-3.0, -1.0] }},
            "extension_max": {{ "type": "DCM_PARA_EXT_TYPE_LINEAR", "start_type": "DCM_PARA_EXT_START_TYPE_END",
            "end_type": "DCM_PARA_EXT_END_TYPE_VARIABLE", "parameters": [1.0, 3.0] }} }}"#,
            self.origin[0],
            self.origin[1] - 1.0
        );
        let spec: ParametricSpec = serde_json::from_str(&text)
            .unwrap_or_else(|error| unreachable!("the parametric curve of the island is valid: {error}"));
        let curve = self.geometry(Shape::Parametric(Box::new(spec)));
        let on = self.geometry(Shape::Point(self.at(2.5, 0.0)));
        let anchor = self.geometry(Shape::Point(self.at(-2.0, -2.0)));
        self.add_all(&[on, follow, anchor, curve]);
        self.fix_all(&[anchor]);
        let coincident = self.dimension("DCM_COINCIDENT", 0.0, vec![on, curve]);
        self.dimension_mut(coincident).help_parameters.insert(curve, 2.0);
        let dependence = self.dimension("DCM_DEPENDENCE", 0.0, vec![curve, follow]);
        let length = self.value(1.5, 3.0, 0.5);
        let distance = self.dimension("DCM_DISTANCE", length, vec![anchor, follow]);
        self.add_all(&[coincident, dependence, distance]);
        self.push(call("DCM_update_extensions", vec![Arg::Node(curve)]));
    }

    /// Add a circle with two points on it and an arc length between them, with the callbacks of the winding angle, as
    /// the scenario `cb_winding_angle` has them.
    fn winding_island(&mut self) {
        self.register(&["winding_angle_start_value", "winding_angle_new_value"]);
        let circle = self.geometry(Shape::Circle {
            center: self.at(0.0, 0.0),
            radius: 1.0,
        });
        let a = self.geometry(Shape::Point(self.at(1.0, 0.0)));
        let b = self.geometry(Shape::Point(self.at(0.0, 1.0)));
        let on_a = self.dimension("DCM_COINCIDENT", 0.0, vec![a, circle]);
        let on_b = self.dimension("DCM_COINCIDENT", 0.0, vec![b, circle]);
        let length = self.value(0.5, 2.0, 0.25);
        let arc = self.dimension("DCM_ARC_LENGTH", length, vec![a, b, circle]);
        self.add_all(&[circle, a, b, on_a, on_b, arc]);
        self.fix_all(&[circle, a]);
    }

    /// Add the islands of the session: none in 40 % of the sessions, else one to four of the islands in a random
    /// sequence, and a solve. Many islands have no port yet, thus a session with no island lets the port reach the
    /// actions.
    fn islands(&mut self) {
        if self.rng.chance(0.4) {
            return;
        }
        type Island = fn(&mut Api);
        let mut all: Vec<Island> = vec![
            Self::equations_island,
            Self::parameters_island,
            Self::conic_island,
            Self::offset_island,
            Self::pattern_island,
            Self::set_island,
            Self::parametric_island,
            Self::winding_island,
        ];
        for _ in 0..self.rng.between(1, 4) {
            let island = all.swap_remove(self.rng.below(all.len()));
            self.next_island();
            island(self);
        }
        self.solve();
    }

    // The helpers of the actions.

    /// Return the nodes in the system whose kind `keep` accepts, in the sequence of their ids. A term is not a node of
    /// the library, thus it is never in the result. O(n) in the nodes.
    fn live_where(&self, keep: impl Fn(Kind) -> bool) -> Vec<u32> {
        self.live
            .iter()
            .copied()
            .filter(|id| {
                self.kinds
                    .get(id)
                    .is_some_and(|kind| *kind != Kind::Term && keep(*kind))
            })
            .collect()
    }

    /// Return the geometries in the system that can move: no fix, no freeze, and a point, a line, or a circle.
    fn movable(&self) -> Vec<u32> {
        self.live_where(Kind::simple)
            .into_iter()
            .filter(|g| !self.fixed.contains(g) && !self.frozen.contains(g))
            .collect()
    }

    /// Return a random node in the system: first a random letter of the kinds in the system (`g`, `d`, `r`, `v`, `e`,
    /// or `p`), then a random node of that letter. Thus the few variables, equations, and p nodes of a session get as
    /// many calls as its many geometries. O(n) in the nodes.
    fn any_node(&mut self) -> Option<u32> {
        let nodes = self.live_where(|_| true);
        let mut letters: Vec<char> = nodes.iter().map(|id| self.kinds[id].letter()).collect();
        letters.sort_unstable();
        letters.dedup();
        let letter = *letters.get(self.rng.below(letters.len()))?;
        let of_letter: Vec<u32> = nodes
            .into_iter()
            .filter(|id| self.kinds[id].letter() == letter)
            .collect();
        self.pick(&of_letter)
    }

    /// Return a random id of `ids`, or `None` if `ids` is empty.
    fn pick(&mut self, ids: &[u32]) -> Option<u32> {
        (!ids.is_empty()).then(|| ids[self.rng.below(ids.len())])
    }

    /// Return a random subset of `ids` with `low` to `high` entries, or fewer if `ids` is shorter.
    fn some(&mut self, ids: &[u32], low: usize, high: usize) -> Vec<u32> {
        let mut pool = ids.to_vec();
        let count = self.rng.between(low, high).min(pool.len());
        (0..count)
            .map(|_| pool.swap_remove(self.rng.below(pool.len())))
            .collect()
    }

    /// Return a random solving mode: mostly `DCM_STANDARD_SOLVE`.
    fn mode(&mut self) -> EnumValue {
        let modes = [
            "DCM_STANDARD_SOLVE",
            "DCM_MINIMUM_MOVE_SOLVE",
            "DCM_RELAXATION_SOLVE",
            "DCM_WEIGHTED_STANDARD_SOLVE",
            "DCM_LOCALISED_SOLVE",
        ];
        name(modes[self.rng.weighted(&[0.6, 0.2, 0.08, 0.06, 0.06])])
    }

    /// Return a small random move.
    fn small_move(&mut self) -> [[f64; 3]; 3] {
        let step = scale(unit_at(self.rng.range(0.0, 360.0)), self.rng.range(0.02, 0.3));
        translation([snap(step[0], 1e-3), snap(step[1], 1e-3)])
    }

    /// Return the dimensions of the scenario in the system with the type `kind`.
    fn live_dimensions_of(&self, kind: &str) -> Vec<u32> {
        self.scenario
            .dimensions
            .iter()
            .filter(|d| self.live.contains(&d.id) && d.d_type == name(kind))
            .map(|d| d.id)
            .collect()
    }

    /// Return the geometries of the dimension `id`.
    fn geometry_of(&self, id: u32) -> Vec<u32> {
        self.scenario
            .dimensions
            .iter()
            .find(|d| d.id == id)
            .map(|d| d.geometry.clone())
            .unwrap_or_default()
    }

    // The actions. Each action pushes the steps of one call of the interface and returns `true`, or returns `false` if
    // the session has no node for it.

    /// `DCM_application_X_pointer` of a node, or a change of the pointer to the pointer of a different id, the read of
    /// it, and the change back (`DCM_change_X_pointer`).
    fn pointers(&mut self) -> bool {
        let Some(id) = self.any_node() else {
            return false;
        };
        if self.rng.chance(0.5) {
            self.push(Step::ApplicationPointer { id });
            return true;
        }
        let app = self.next_id + self.rng.below(50) as u32;
        self.push(Step::ChangePointer { id, app });
        self.push(Step::ApplicationPointer { id });
        self.push(Step::ChangePointer { id, app: id });
        true
    }

    /// `DCM_last_evaluation_type_X` of a node, or `DCM_last_evaluation_type` of the system.
    fn last_type(&mut self) -> bool {
        let id = if self.rng.chance(0.85) { self.any_node() } else { None };
        self.push(Step::LastEvaluationType { id });
        true
    }

    /// One walk `DCM_get_X_of_Y` from a node, with a random count and sometimes a null array.
    fn walk(&mut self) -> bool {
        let Some(id) = self.any_node() else {
            return false;
        };
        let from = self.kinds[&id].letter();
        let targets: Vec<char> = WALKS.iter().filter(|(f, _)| *f == from).map(|(_, t)| *t).collect();
        let to = targets[self.rng.below(targets.len())];
        let n = if self.rng.chance(0.7) {
            WALK_BUFFER as i32
        } else {
            self.rng.below(WALK_BUFFER + 1) as i32
        };
        let (nodes, apps) = match self.rng.weighted(&[0.8, 0.1, 0.1]) {
            1 => (false, true),
            2 => (true, false),
            _ => (true, true),
        };
        self.push(Step::GetNodes { id, to, n, nodes, apps });
        true
    }

    /// `DCM_list_X_nodes` of one kind, or `DCM_list_singular_X_nodes`.
    fn list(&mut self) -> bool {
        let n = if self.rng.chance(0.7) {
            WALK_BUFFER as i32
        } else {
            self.rng.below(WALK_BUFFER + 1) as i32
        };
        let full = self.rng.chance(0.8);
        let [nodes, variables, apps] = [(); 3].map(|()| full || self.rng.chance(0.5));
        let step = if self.rng.chance(0.3) {
            Step::ListSingular {
                kind: ['d', 'r', 'e'][self.rng.below(3)],
                n,
                nodes,
                apps,
            }
        } else {
            Step::ListNodes {
                kind: ['g', 'd', 'r', 'e', 'v', 'p'][self.rng.below(6)],
                n,
                nodes,
                variables,
                apps,
            }
        };
        self.push(step);
        true
    }

    /// `DCM_set_X_label` of a node with a text or a null text, or `DCM_reset_X` of a node.
    fn label_or_reset(&mut self) -> bool {
        let Some(id) = self.any_node() else {
            return false;
        };
        if self.rng.chance(0.5) {
            let text = self.rng.chance(0.8).then(|| format!("node {id}"));
            self.push(Step::SetLabel { id, text });
        } else {
            self.push(Step::ResetNode { id });
        }
        true
    }

    /// `DCM_status_X` of a node.
    fn status(&mut self) -> bool {
        let Some(id) = self.any_node() else {
            return false;
        };
        self.push(Step::Status { id });
        true
    }

    /// A satisfied test of an equation (`DCM_e_satisfied`), of a dimension, or of the model.
    fn satisfied(&mut self) -> bool {
        let equations = self.live_where(|kind| kind == Kind::E);
        let dimensions = self.live_where(|kind| matches!(kind, Kind::D | Kind::R));
        let id = match self.rng.weighted(&[0.5, 0.3, 0.2]) {
            0 => self.pick(&equations),
            1 => self.pick(&dimensions),
            _ => None,
        };
        let all = id.is_none() && self.rng.chance(0.5);
        let linear = [1e-8, 1e-5, 1e-3][self.rng.below(3)];
        self.push(Step::Satisfied {
            id,
            linear,
            size: 100.0,
            all,
        });
        true
    }

    /// `DCM_enquire_winding_angle` of a dimension, or `DCM_measured_value`.
    fn measured(&mut self) -> bool {
        let mut nodes = self.live_dimensions_of("DCM_ARC_LENGTH");
        if nodes.is_empty() || self.rng.chance(0.4) {
            nodes = self.live_where(|kind| kind == Kind::D);
        }
        let Some(id) = self.pick(&nodes) else {
            return false;
        };
        let winding = self.rng.chance(0.7);
        self.push(Step::MeasuredValue { id: Some(id), winding });
        true
    }

    /// `DCM_help_parameters` of a dimension with a help parameter, or the help point of an equal distance.
    fn help(&mut self) -> bool {
        let helped: Vec<u32> = self
            .scenario
            .dimensions
            .iter()
            .filter(|d| self.live.contains(&d.id) && !d.help_parameters.is_empty())
            .map(|d| d.id)
            .collect();
        let pointed: Vec<(u32, u32)> = self
            .scenario
            .dimensions
            .iter()
            .filter(|d| self.live.contains(&d.id))
            .flat_map(|d| d.help_points.keys().map(|g| (*g, d.id)))
            .collect();
        if !pointed.is_empty() && self.rng.chance(0.3) {
            let (g, d) = pointed[self.rng.below(pointed.len())];
            self.push(call("DCM_help_point", vec![Arg::Node(g), Arg::Node(d)]));
            return true;
        }
        let equal = self.live_dimensions_of("DCM_EQUAL_DISTANCE");
        if !equal.is_empty() && self.rng.chance(0.4) {
            let d = equal[self.rng.below(equal.len())];
            let g = self.geometry_of(d);
            let function = if self.rng.chance(0.5) {
                "DCM_equal_distance_help_point"
            } else {
                "DCM_equal_distance_help_parameter"
            };
            let first = 2 * self.rng.below(2);
            self.push(call(
                function,
                vec![Arg::Node(g[first]), Arg::Node(g[first + 1]), Arg::Node(d)],
            ));
            return true;
        }
        let Some(dimension) = self.pick(&helped) else {
            return false;
        };
        // The row of the step `call`, which logs only the written state of the two values: the step `help_parameters`
        // logs a value of the heap for a dimension with one help parameter.
        self.push(call("DCM_help_parameters", vec![Arg::Node(dimension)]));
        true
    }

    /// The versions: `DCM_get_version`, `DCM_get_behaviour_version`, `DCM_get_all_behaviour_versions`, or
    /// `DCM_set_behaviour_version`, or an option query: `DCM_option_state` or `DCM_option_default`.
    fn versions(&mut self) -> bool {
        let step = match self.rng.below(5) {
            0 => Step::GetVersion,
            1 => Step::BehaviourVersion,
            2 => Step::AllBehaviourVersions {
                n: self.rng.below(VERSION_BUFFER + 1) as i32,
            },
            3 => {
                let versions = [[78, 3, 0], [78, 2, 0], [78, 3, 1], [77, 3, 999], [70, 0, 0]];
                Step::SetBehaviourVersion {
                    version: versions[self.rng.weighted(&[0.4, 0.2, 0.15, 0.15, 0.1])],
                }
            }
            _ => Step::OptionQuery {
                key: OPTION_KEYS[self.rng.below(OPTION_KEYS.len())],
                default: self.rng.chance(0.5),
            },
        };
        self.push(step);
        true
    }

    /// Open or close the journal (`DCM_journal_by_name`), or write the debug transmit file (`DCM_debug_xmit_opts2`).
    fn journal(&mut self) -> bool {
        let step = if self.rng.chance(0.5) {
            let options = [1, 3, 5, 9, 17, 33, 65, 0][self.rng.weighted(&[0.3, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1])];
            Step::Journal {
                options,
                n: self.rng.below(3) as i32,
            }
        } else {
            Step::DebugXmit {
                n: [10, 0, 3][self.rng.below(3)],
                flush: self.rng.below(2) as i32,
            }
        };
        self.push(step);
        true
    }

    /// `DCM_replace_spline` or `DCM_update_spline` of a spline in the system with its own data, or
    /// `DCM_transform_spline` with a small move.
    fn spline(&mut self) -> bool {
        let splines = self.live_where(|kind| kind == Kind::Spline);
        let Some(geometry) = self.pick(&splines) else {
            return false;
        };
        let Some(Shape::Spline(spline)) = self
            .scenario
            .geometry
            .iter()
            .find(|g| g.id == geometry)
            .map(|g| g.shape.clone())
        else {
            return false;
        };
        let step = match self.rng.below(3) {
            0 => Step::ReplaceSpline { geometry, spline },
            1 => Step::UpdateSpline { geometry, spline },
            _ => {
                let matrix = self.small_move();
                call("DCM_transform_spline", vec![Arg::Node(geometry), Arg::Matrix(matrix)])
            }
        };
        self.push(step);
        true
    }

    /// The query of a pattern node: `DCM_pattern_value`, `DCM_pattern_2d_value`, or `DCM_query_copy_transform`.
    fn pattern_query(&mut self) -> bool {
        let patterns = self.live_where(|kind| matches!(kind, Kind::Pattern(_)));
        let Some(id) = self.pick(&patterns) else {
            return false;
        };
        let function = match self.kinds[&id] {
            Kind::Pattern(PatternKind::Pattern) => "DCM_pattern_value",
            Kind::Pattern(PatternKind::Pattern2d) => "DCM_pattern_2d_value",
            Kind::Pattern(PatternKind::Copy) => "DCM_query_copy_transform",
            _ => return false,
        };
        self.push(call(function, vec![Arg::Node(id)]));
        true
    }

    /// An enquiry of a geometry: a transform, the freedoms, or the update of the extensions of a parametric curve.
    fn enquire(&mut self) -> bool {
        let parametric = self.live_where(|kind| kind == Kind::Parametric);
        if !parametric.is_empty() && self.rng.chance(0.2) {
            let g = parametric[self.rng.below(parametric.len())];
            self.push(call("DCM_update_extensions", vec![Arg::Node(g)]));
            return true;
        }
        let geometry = self.live_where(|kind| kind.letter() == 'g');
        let Some(g) = self.pick(&geometry) else {
            return false;
        };
        let functions = [
            "DCM_enquire_transform",
            "DCM_enquire_transform2",
            "DCM_enquire_transform_from_initial",
            "DCM_enquire_transform_from_initial2",
            "DCM_underdefined_dof",
        ];
        let function = functions[self.rng.below(functions.len())];
        self.push(call(function, vec![Arg::Node(g)]));
        true
    }

    /// A check: `DCM_check_type` of one or two geometries, or `DCM_check_dimension` of a new dimension of the scenario
    /// on two geometries: the check of a constraint before its add, as a client makes it. A check of a dimension that
    /// is in the system crashed the original in a jiggle of the last chance (`add_drag_partner`, seed 591 of an early
    /// version of the profile), thus the dimension of the check has no add.
    fn check(&mut self) -> bool {
        let geometry = self.live_where(Kind::simple);
        if self.rng.chance(0.5) {
            let pair = self.some(&geometry, 2, 2);
            if let [first, second] = pair[..] {
                let points = [first, second].iter().all(|g| self.kinds[g] == Kind::Point);
                let (kind, value) = if points && self.rng.chance(0.5) {
                    ("DCM_COINCIDENT", 0.0)
                } else {
                    ("DCM_DISTANCE", self.value(0.5, 3.0, 0.25))
                };
                let d = self.dimension(kind, value, vec![first, second]);
                let args = vec![Arg::App(d), Arg::Node(first), Arg::Node(second), Arg::Null, Arg::Null];
                self.push(call("DCM_check_dimension", args));
                return true;
            }
        }
        let chosen = self.some(&geometry, 1, 2);
        if chosen.is_empty() {
            return false;
        }
        let kinds = [
            "DCM_DISTANCE",
            "DCM_ANGLE",
            "DCM_PARALLEL",
            "DCM_COINCIDENT",
            "DCM_TANGENT",
            "DCM_CONCENTRIC",
            "DCM_PERPENDICULAR",
            "DCM_RADIUS",
            "DCM_LOCK_DIRECTION",
        ];
        let kind = kinds[self.rng.below(kinds.len())];
        let mut args = vec![Arg::Enum(name(kind))];
        args.extend((0..4).map(|k| chosen.get(k).map_or(Arg::Null, |g| Arg::Node(*g))));
        self.push(call("DCM_check_type", args));
        true
    }

    /// A change of chirality: `DCM_change_chirality` or `DCM_change_chirality_ex` of a dimension on two geometries.
    fn chirality(&mut self) -> bool {
        let dimensions: Vec<u32> = self
            .scenario
            .dimensions
            .iter()
            .filter(|d| {
                d.geometry.len() == 2
                    && self.live.contains(&d.id)
                    && d.geometry.iter().all(|g| self.kinds[g].letter() == 'g')
            })
            .map(|d| d.id)
            .collect();
        let Some(d) = self.pick(&dimensions) else {
            return false;
        };
        let g = self.geometry_of(d);
        let first = self.rng.below(2);
        if self.rng.chance(0.5) {
            self.push(call("DCM_change_chirality", vec![Arg::Node(d), Arg::Node(g[first])]));
        } else {
            self.push(call(
                "DCM_change_chirality_ex",
                vec![Arg::Node(d), Arg::Node(g[first]), Arg::Node(g[1 - first])],
            ));
        }
        true
    }

    /// The deduce of constraints of one type on zero to four geometries: `DCM_deduce_constraints0` thru
    /// `DCM_deduce_constraints4`.
    fn deduce(&mut self) -> bool {
        let geometry = self.live_where(Kind::simple);
        let (count, kinds): (usize, &[&str]) = match self.rng.below(5) {
            0 => (
                0,
                &[
                    "DCM_PARALLEL",
                    "DCM_COINCIDENT",
                    "DCM_CONCENTRIC",
                    "DCM_PERPENDICULAR",
                    "DCM_TANGENT",
                ],
            ),
            1 => (1, &["DCM_PARALLEL", "DCM_COINCIDENT", "DCM_PERPENDICULAR"]),
            2 => (
                2,
                &["DCM_PARALLEL", "DCM_COINCIDENT", "DCM_EQUAL_RADIUS", "DCM_TANGENT"],
            ),
            3 => (3, &["DCM_SYMMETRIC", "DCM_MIDPOINT"]),
            _ => (4, &["DCM_EQUAL_DISTANCE"]),
        };
        let chosen = self.some(&geometry, count, count);
        if chosen.len() < count {
            return false;
        }
        let tolerance = [1e-3, 1e-2, 1e-1][self.rng.below(3)];
        let mut args = vec![
            Arg::F64(tolerance),
            Arg::F64(tolerance),
            Arg::Enum(name(kinds[self.rng.below(kinds.len())])),
        ];
        args.extend(chosen.iter().map(|g| Arg::Node(*g)));
        self.push(call(&format!("DCM_deduce_constraints{count}"), args));
        true
    }

    /// `DCM_autoconstrain` of some geometries with two tolerances and a random mask of types.
    fn autoconstrain(&mut self) -> bool {
        let geometry = self.live_where(Kind::simple);
        let lines = self.live_where(|kind| kind == Kind::Line);
        let first = self.some(&geometry, 2, 10);
        if first.len() < 2 {
            return false;
        }
        let axis = self.pick(&lines);
        let mut mask = 1 + self.rng.below(1023) as i32;
        if axis.is_none() {
            mask &= !2;
        }
        let tolerance = [1e-3, 1e-2, 1e-1][self.rng.below(3)];
        let mut args = vec![Arg::F64(tolerance), Arg::F64(tolerance), Arg::Int(mask.max(1))];
        args.push(Arg::Nodes(first));
        args.push(Arg::Nodes(Vec::new()));
        args.push(Arg::Nodes(Vec::new()));
        args.push(Arg::Nodes(axis.into_iter().collect()));
        args.push(Arg::Nodes(Vec::new()));
        args.push(Arg::Nodes(Vec::new()));
        self.push(call("DCM_autoconstrain", args));
        true
    }

    /// One or two masks of `DCM_add_autodimension_mask`, then `DCM_autodimension`.
    fn autodimension(&mut self) -> bool {
        let g_types = ["DCM_ADG_POINT", "DCM_ADG_LINE", "DCM_ADG_CIRCLE", "DCM_ADG_ALL"];
        let d_types = [
            "DCM_ADD_DISTANCE",
            "DCM_ADD_ANGLE",
            "DCM_ADD_RADIUS",
            "DCM_ADD_DIRECTED_PARALLEL",
            "DCM_ADD_ALL",
        ];
        for _ in 0..self.rng.between(1, 2) {
            let d_type = d_types[self.rng.below(d_types.len())];
            let vector = if d_type == "DCM_ADD_DIRECTED_PARALLEL" {
                vec![1.0, 0.0]
            } else {
                Vec::new()
            };
            let args = vec![
                Arg::Enum(name(g_types[self.rng.below(g_types.len())])),
                Arg::Enum(name(g_types[self.rng.below(g_types.len())])),
                Arg::Enum(name(d_type)),
                Arg::Enum(name("DCM_ADM_ALL")),
                Arg::Nodes(Vec::new()),
                Arg::Nodes(Vec::new()),
                Arg::Doubles(vector),
                Arg::Null,
            ];
            self.push(call("DCM_add_autodimension_mask", args));
        }
        self.push(call("DCM_autodimension", Vec::new()));
        true
    }

    /// A solve of a different form: with a mode, with a list of geometries, of partitions, or of the previous
    /// interface, or `DCM_set_non_algebraic`.
    fn solve_form(&mut self) -> bool {
        let geometry = self.live_where(|kind| kind.letter() == 'g');
        let gns = if self.rng.chance(0.6) {
            Vec::new()
        } else {
            self.some(&geometry, 1, 3)
        };
        let partitions = self.some(&geometry, 0, 2);
        let mode = self.mode();
        let n = self.rng.below(2) as i32;
        let step = match self.rng.below(13) {
            0 => call("DCM_evaluate_mode", vec![Arg::Nodes(gns), Arg::Enum(mode)]),
            1 => call("DCM_evaluate_sr", vec![Arg::Nodes(gns)]),
            2 => call(
                "DCM_re_evaluate_mode",
                vec![Arg::Nodes(gns), Arg::Int(n), Arg::Enum(mode)],
            ),
            3 => call("DCM_re_evaluate_sr", vec![Arg::Nodes(gns), Arg::Int(n)]),
            4 => call("DCM_next_re_evaluate_type_mode", vec![Arg::Nodes(gns), Arg::Enum(mode)]),
            5 => call("DCM_old_re_evaluate", vec![Arg::Int(n)]),
            6 => call(
                "DCM_old_re_evaluate_mode",
                vec![Arg::Nodes(gns), Arg::Int(n), Arg::Enum(mode)],
            ),
            7 => call("DCM_old_re_evaluate_sr", vec![Arg::Nodes(gns), Arg::Int(n)]),
            8 => call(
                "DCM_evaluate_partitions",
                vec![Arg::Nodes(partitions), Arg::Nodes(gns), Arg::Enum(mode)],
            ),
            9 => call(
                "DCM_re_evaluate_partitions",
                vec![Arg::Nodes(partitions), Arg::Nodes(gns), Arg::Int(n), Arg::Enum(mode)],
            ),
            10 => {
                let undo = ["DCM_UNDO_TO_PREVIOUS", "DCM_UNDO_TO_INITIAL"][self.rng.below(2)];
                call(
                    "DCM_undo_evaluation_partitions",
                    vec![Arg::Nodes(partitions), Arg::Enum(name(undo))],
                )
            }
            11 => call("DCM_set_non_algebraic", vec![Arg::Int(n)]),
            _ => {
                let undo = ["DCM_UNDO_TO_PREVIOUS", "DCM_UNDO_TO_INITIAL"][self.rng.below(2)];
                Step::UndoEvaluation { mode: name(undo) }
            }
        };
        self.push(step);
        true
    }

    /// A move of one or two geometries: `DCM_move_and_evaluate`, the drags of the previous interface
    /// (`DCM_old_transform_and_evaluate` and its four forms), or `DCM_dynamic_evaluate_partitionsg`.
    fn move_geometry(&mut self) -> bool {
        let movable = self.movable();
        let gns = self.some(&movable, 1, 2);
        if gns.is_empty() {
            return false;
        }
        let matrices: Vec<[[f64; 3]; 3]> = gns.iter().map(|_| self.small_move()).collect();
        let zeros = vec![0.0; gns.len()];
        let mode = self.mode();
        let option = name(if self.rng.chance(0.8) {
            "DCM_DRAG_POSSIBLE"
        } else {
            "DCM_DRAG_SPECIFIC"
        });
        let transformations: Vec<EnumValue> = gns
            .iter()
            .map(|_| name(["DCM_DT_TRANSLATION", "DCM_DT_GENERAL"][self.rng.below(2)]))
            .collect();
        let step = match self.rng.below(7) {
            0 => call(
                "DCM_move_and_evaluate",
                vec![
                    Arg::Nodes(gns),
                    Arg::Matrices(matrices),
                    Arg::Doubles(zeros.clone()),
                    Arg::Doubles(zeros),
                    Arg::Enum(mode),
                ],
            ),
            1 => call(
                "DCM_old_transform_and_evaluate",
                vec![
                    Arg::Nodes(gns),
                    Arg::Matrix(matrices[0]),
                    Arg::Doubles(zeros),
                    Arg::Enum(option),
                ],
            ),
            2 => call(
                "DCM_old_transform_and_evaluate_mode",
                vec![
                    Arg::Nodes(gns),
                    Arg::Matrix(matrices[0]),
                    Arg::Doubles(zeros),
                    Arg::Enum(option),
                    Arg::Enum(mode),
                ],
            ),
            3 => call(
                "DCM_old_transform_and_evaluate2",
                vec![
                    Arg::Nodes(gns),
                    Arg::Matrices(matrices),
                    Arg::Doubles(zeros),
                    Arg::Enum(option),
                ],
            ),
            4 => call(
                "DCM_old_transform_and_eval2_mode",
                vec![
                    Arg::Nodes(gns),
                    Arg::Matrices(matrices),
                    Arg::Doubles(zeros),
                    Arg::Enum(option),
                    Arg::Enum(mode),
                ],
            ),
            5 => call(
                "DCM_old_transform_and_evaluate3",
                vec![
                    Arg::Nodes(gns),
                    Arg::Matrices(matrices),
                    Arg::Doubles(zeros),
                    Arg::Enums(transformations),
                    Arg::Enum(option),
                    Arg::Enum(mode),
                ],
            ),
            _ => {
                let geometry = self.live_where(|kind| kind.letter() == 'g');
                let partitions = self.some(&geometry, 0, 2);
                call(
                    "DCM_dynamic_evaluate_partitionsg",
                    vec![
                        Arg::Nodes(partitions),
                        Arg::Nodes(gns),
                        Arg::Matrices(matrices),
                        Arg::Doubles(zeros),
                        Arg::Enums(transformations),
                        Arg::Enum(option),
                        Arg::Enum(mode),
                    ],
                )
            }
        };
        self.push(step);
        true
    }

    /// `DCM_changed_g`, `DCM_changed_d`, `DCM_changed_r`, or `DCM_changed_e` of a node, with a longevity.
    fn changed(&mut self) -> bool {
        let nodes = self.live_where(|kind| !matches!(kind, Kind::V | Kind::P));
        let Some(id) = self.pick(&nodes) else {
            return false;
        };
        let longevity = ["CHANGED_UNTIL_RE_EVALUATE", "CHANGED_UNTIL_EVALUATE"][self.rng.below(2)];
        let function = format!("DCM_changed_{}", self.kinds[&id].letter());
        self.push(call(&function, vec![Arg::Node(id), Arg::Enum(name(longevity))]));
        true
    }

    /// A query of a curve: the limits, the discontinuities, or the data of a spline; the evaluator, a transform, or
    /// the data of a conic; the distance of an offset curve; or the check of a directed distance.
    fn curve_query(&mut self) -> bool {
        let splines = self.live_where(|kind| kind == Kind::Spline);
        let conics = self.live_where(|kind| kind == Kind::Conic);
        let offsets = self.live_where(|kind| kind == Kind::Offset);
        let step = match self.rng.weighted(&[0.4, 0.3, 0.1, 0.2]) {
            0 => {
                let Some(g) = self.pick(&splines) else {
                    return false;
                };
                match self.rng.below(3) {
                    0 => call("DCM_spline_parameter_limits", vec![Arg::Node(g)]),
                    1 => {
                        let n = 1 + self.rng.below(3) as i32;
                        call("DCM_spline_discontinuities", vec![Arg::Node(g), Arg::Int(n)])
                    }
                    _ => Step::EnquireCurve {
                        geometry: g,
                        conic: false,
                    },
                }
            }
            1 => {
                let Some(g) = self.pick(&conics) else {
                    return false;
                };
                match self.rng.below(3) {
                    0 => {
                        let t = self.value(0.0, 1.0, 0.05);
                        let n = self.rng.below(4) as i32;
                        call("DCM_conic_evaluator", vec![Arg::Node(g), Arg::F64(t), Arg::Int(n)])
                    }
                    1 => {
                        let matrix = self.small_move();
                        call("DCM_transform_conic", vec![Arg::Node(g), Arg::Matrix(matrix)])
                    }
                    _ => Step::EnquireCurve {
                        geometry: g,
                        conic: true,
                    },
                }
            }
            2 => {
                let Some(g) = self.pick(&offsets) else {
                    return false;
                };
                call("DCM_query_offset_distance", vec![Arg::Node(g)])
            }
            _ => {
                let geometry = self.live_where(|kind| kind.letter() == 'g' && !matches!(kind, Kind::Set | Kind::Size));
                let pair = self.some(&geometry, 2, 2);
                let [first, second] = pair[..] else {
                    return false;
                };
                let direction = if self.rng.chance(0.7) {
                    vec![1.0, 0.0]
                } else {
                    Vec::new()
                };
                call(
                    "DCM_check_directed",
                    vec![Arg::Node(first), Arg::Node(second), Arg::Doubles(direction)],
                )
            }
        };
        self.push(step);
        true
    }

    /// An add with a value of the interface: `DCM_add_e_value`, `DCM_add_e_pointer_value` with the pointer of an
    /// equation of the scenario that no step adds, `DCM_add_v_to_e_value`, or `DCM_add_dv` with a dependence on a
    /// spline or a parametric curve. The runner does not keep the nodes, thus no later step uses them.
    fn value_add(&mut self) -> bool {
        let step = match self.rng.below(4) {
            0 => {
                let k = self.value(-2.0, 2.0, 0.25);
                call("DCM_add_e_value", vec![Arg::F64(k)])
            }
            1 => {
                let k = self.value(-2.0, 2.0, 0.25);
                let (equation, _) = self.equation(true, k, &[]);
                call("DCM_add_e_pointer_value", vec![Arg::App(equation), Arg::F64(k)])
            }
            2 => {
                let equations = self.live_where(|kind| kind == Kind::E);
                let variables = self.live_where(|kind| kind == Kind::V);
                let (Some(e), Some(v)) = (self.pick(&equations), self.pick(&variables)) else {
                    return false;
                };
                let c = self.value(-2.0, 2.0, 0.5);
                call("DCM_add_v_to_e_value", vec![Arg::F64(c), Arg::Node(e), Arg::Node(v)])
            }
            _ => {
                let curves = self.live_where(|kind| matches!(kind, Kind::Spline | Kind::Parametric));
                let variables = self.live_where(|kind| kind == Kind::V);
                let (Some(g), Some(v)) = (self.pick(&curves), self.pick(&variables)) else {
                    return false;
                };
                let kind = ["DCM_DEPENDENCE", "DCM_SIMPLE_DEPENDENCE"][self.rng.below(2)];
                let d = self.dimension(kind, 0.0, vec![g]);
                call("DCM_add_dv", vec![Arg::App(d), Arg::Node(g), Arg::Node(v)])
            }
        };
        self.push(step);
        true
    }

    /// `DCM_autoconstrain2` with a `DCM_autocon_options`, or `DCM_autodimension2` with a `DCM_autodim_options`.
    fn auto_options(&mut self) -> bool {
        if self.rng.chance(0.4) {
            let block = self.rng.below(2) as i64;
            let options = vec![EnumValue::Int(0), EnumValue::Int(block)];
            self.push(call("DCM_autodimension2", vec![Arg::Enums(options)]));
            return true;
        }
        let geometry = self.live_where(Kind::simple);
        let lines = self.live_where(|kind| kind == Kind::Line);
        let first = self.some(&geometry, 2, 10);
        if first.len() < 2 {
            return false;
        }
        let axis: Vec<u32> = self.pick(&lines).into_iter().collect();
        let mut mask = 1 + self.rng.below(1023) as i32;
        if axis.is_empty() {
            mask &= !2;
        }
        let tolerance = [1e-6, 1e-3, 1e-2][self.rng.below(3)];
        let version = ["DCM_AUTOCON_VERSION_1", "DCM_AUTOCON_VERSION_2"][self.rng.below(2)];
        let check = if self.rng.chance(0.3) {
            "DCM_AUTOCON_CHECK_MOVEMENT_LEVEL_1"
        } else {
            "DCM_AUTOCON_CHECK_MOVEMENT_OFF"
        };
        let step = Step::Autoconstrain2 {
            version: name(version),
            linear: tolerance,
            angular: tolerance,
            mask: mask.max(1),
            mask2: [63, 7, 1][self.rng.below(3)],
            lists: [first, Vec::new(), Vec::new(), axis, Vec::new(), Vec::new()],
            mode: name("DCM_STANDARD_SOLVE"),
            check: name(check),
            movement: [0.1, 0.1],
        };
        self.push(step);
        true
    }

    /// A function of the system: the thread functions, the enquiry of the frustum table, the maths frustum, or a
    /// function of the journal and of the debug transmit file.
    fn system_functions(&mut self) -> bool {
        let step = match self.rng.below(4) {
            0 => Step::Thread,
            1 => Step::EnquireFrustum,
            2 => Step::MathsFrustum {
                empty: self.rng.chance(0.5),
            },
            _ => {
                let functions = [
                    "DCM_journal",
                    "DCM_journal2",
                    "DCM_journal_by_ptr",
                    "DCM_debug_xmit",
                    "DCM_debug_xmit_opts",
                ];
                Step::FileOutput {
                    function: functions[self.rng.below(functions.len())].to_owned(),
                    n: [10, 0, 3][self.rng.below(3)],
                }
            }
        };
        self.push(step);
        true
    }

    /// The C++ backdoors at the end of a session: a solve, which makes the solve statuses that two backdoors read, then
    /// three to ten steps `backdoor` and zero to two steps `cpp_object` (refer to `crate::runner::backdoors`).
    fn backdoors(&mut self) {
        use crate::runner::backdoors::{BACKDOOR_STEP_ROWS, BACKDOORS, CLASSES, Form, RIGIDITY};
        self.push(Step::ReEvaluate { flag: 1 });
        for _ in 0..self.rng.between(3, 10) {
            let (symbol, name, form) = BACKDOORS[self.rng.below(BACKDOOR_STEP_ROWS)];
            let letter_node = |api: &mut Self, letter: char| {
                let nodes = api.live_where(|kind| kind.letter() == letter && !matches!(kind, Kind::Set | Kind::Size));
                api.pick(&nodes)
            };
            let flag = self.rng.below(2) as i32;
            let args = match form {
                Form::SystemInt => {
                    let value = match name {
                        "DCM2_set_force_abort" => [0, 0, 1, 3][self.rng.below(4)],
                        "DCM2_set_lapack_cutoff" => [-1, 50][self.rng.below(2)],
                        "DCM2_set_graph_pictures_level" => self.rng.below(3) as i32,
                        _ => flag,
                    };
                    vec![Arg::Int(value)]
                }
                Form::SystemIntResult => vec![Arg::Int([50, 10, 200][self.rng.below(3)])],
                Form::SystemUnsigned => vec![Arg::Int(1 + self.rng.below(1000) as i32)],
                Form::SystemUnsignedInt => vec![Arg::Int(1 + self.rng.below(1000) as i32), Arg::Int(flag)],
                Form::SystemIntThenOff => vec![Arg::Int(1)],
                Form::SystemP => match letter_node(self, 'p') {
                    Some(p) => vec![Arg::Node(p)],
                    None => continue,
                },
                Form::Node(letter) => match letter_node(self, letter) {
                    Some(node) => vec![Arg::Node(node)],
                    None => continue,
                },
                Form::NodeInt(letter) => match letter_node(self, letter) {
                    Some(node) => vec![Arg::Node(node), Arg::Int(flag)],
                    None => continue,
                },
                Form::DG | Form::DGInt | Form::DGG => {
                    let dimensions: Vec<u32> = self
                        .scenario
                        .dimensions
                        .iter()
                        .filter(|d| {
                            d.geometry.len() >= 2
                                && self.live.contains(&d.id)
                                && d.geometry.iter().all(|g| self.kinds[g].letter() == 'g')
                        })
                        .map(|d| d.id)
                        .collect();
                    let Some(d) = self.pick(&dimensions) else {
                        continue;
                    };
                    let g = self.geometry_of(d);
                    match form {
                        Form::DG => vec![Arg::Node(d), Arg::Node(g[0])],
                        Form::DGInt => vec![Arg::Node(d), Arg::Node(g[1]), Arg::Int(flag)],
                        _ => vec![Arg::Node(d), Arg::Node(g[0]), Arg::Node(g[1])],
                    }
                }
                Form::Parts | Form::MyPartition | Form::PartitionTag => match letter_node(self, 'g') {
                    Some(g) => vec![Arg::Node(g)],
                    None => continue,
                },
                // The dormant state of a d node, an r node, or an e node crashes the original in the checks of its
                // lists (`DCM2_dormant_data::verify_h_list`, `verify_hr_list`, and `verify_cf_list`), measured on the
                // sessions of the profile. Thus only a g node gets it.
                Form::Dormant => match letter_node(self, 'g') {
                    Some(node) => vec![Arg::Node(node), Arg::Int(flag)],
                    None => continue,
                },
                Form::EnumText => vec![Arg::Int(self.rng.below(12) as i32)],
                Form::OptionKeys => vec![Arg::Int(flag)],
                Form::OptionValidStates | Form::OptionStrings => {
                    vec![Arg::Int(OPTION_KEYS[self.rng.below(OPTION_KEYS.len())])]
                }
                Form::TestFo => vec![Arg::Int(self.rng.below(2) as i32)],
                Form::System
                | Form::SystemResult
                | Form::SystemBool
                | Form::SystemNull
                | Form::Manager
                | Form::NullResult
                | Form::NoArgResult
                | Form::Signature => Vec::new(),
            };
            self.push(Step::Backdoor {
                function: symbol.to_string_lossy().into_owned(),
                args,
            });
        }
        for _ in 0..self.rng.below(3) {
            let geometry = self.live_where(Kind::simple);
            let class = if self.rng.chance(0.15) {
                RIGIDITY
            } else {
                CLASSES[self.rng.below(CLASSES.len())].0
            };
            let node = if class == RIGIDITY { self.pick(&geometry) } else { None };
            if class == RIGIDITY && node.is_none() {
                continue;
            }
            self.push(Step::CppObject {
                class: class.to_owned(),
                node,
            });
        }
    }

    /// Erase a node that is not a geometry: `DCM_erase_d`, `DCM_erase_r`, `DCM_erase_v`, `DCM_erase_e`, or
    /// `DCM_erase_p`. A dimension of a variable or of a p node stays, because the library erases them with it.
    fn erase_node(&mut self) -> bool {
        let needed: BTreeSet<u32> = self
            .scenario
            .variables
            .iter()
            .filter_map(|v| v.dimension)
            .chain(self.scenario.parameters.iter().map(|p| p.dimension))
            .collect();
        let nodes = self.live_where(|kind| matches!(kind, Kind::D | Kind::R | Kind::V | Kind::E | Kind::P));
        let nodes: Vec<u32> = nodes.into_iter().filter(|id| !needed.contains(id)).collect();
        let Some(id) = self.pick(&nodes) else {
            return false;
        };
        self.push(Step::Erase { id });
        true
    }

    /// A change of the options: `DCM_set_option2` with a key of the library and a value of it, or `DCM_set_option`.
    fn options(&mut self) -> bool {
        let step = if self.rng.chance(0.7) {
            let settings = [
                (10270, 0),
                (10060, 400),
                (17703, 0),
                (10440, 0),
                (10420, 0),
                (10030, 1),
                (10030, 0),
                (12345, 1),
            ];
            let (key, value) = settings[self.rng.below(settings.len())];
            Step::SetOption2 { key, value }
        } else {
            let options = [
                "DCM_OP_CHAIN_SOLVING_ON",
                "DCM_OP_USE_WORST_PARTIAL_STATUS_ON",
                "DCM_OP_ABORT_ON",
            ];
            Step::SetOption {
                option: name(options[self.rng.below(options.len())]),
            }
        };
        self.push(step);
        true
    }

    /// The actions of the session: 15 to 35 actions, each with an equal chance, and a solve after some of them. At
    /// the end, sometimes `DCM_erase_all` and the add of some geometries again.
    fn actions(&mut self) {
        type Action = fn(&mut Api) -> bool;
        let all: [Action; 29] = [
            Self::options,
            Self::changed,
            Self::curve_query,
            Self::value_add,
            Self::auto_options,
            Self::system_functions,
            Self::pointers,
            Self::last_type,
            Self::walk,
            Self::walk,
            Self::list,
            Self::label_or_reset,
            Self::status,
            Self::satisfied,
            Self::measured,
            Self::help,
            Self::versions,
            Self::journal,
            Self::spline,
            Self::pattern_query,
            Self::enquire,
            Self::check,
            Self::chirality,
            Self::deduce,
            Self::autoconstrain,
            Self::autodimension,
            Self::solve_form,
            Self::move_geometry,
            Self::erase_node,
        ];
        for _ in 0..self.rng.between(15, 35) {
            let action = all[self.rng.below(all.len())];
            if action(self) && self.rng.chance(0.15) {
                self.solve();
            }
        }
        // The port has no C++ backdoor and no second system, thus these steps come after the actions.
        if self.rng.chance(0.4) {
            self.backdoors();
        }
        if self.rng.chance(0.3) {
            let form = [0, 2, 4][self.rng.below(3)];
            self.push(Step::OtherSystem { form });
        }
        if self.rng.chance(0.25) {
            self.push(Step::EraseAll);
            let points: Vec<u32> = self
                .scenario
                .geometry
                .iter()
                .filter(|g| matches!(g.shape, Shape::Point(_)))
                .map(|g| g.id)
                .collect();
            let again = self.some(&points, 1, 3);
            self.add_all(&again);
            self.solve();
        }
    }
}

/// Make the API session of a seed: the CAD model of the seed, the islands, and the actions. O(n³) in the geometries of
/// the CAD model.
pub(super) fn make(seed: u64, size: usize) -> Scenario {
    let mut api = Api::new(seed, cad::model(seed, size));
    api.register(&AUTO_CALLBACKS);
    // `DCM_dimension_system3` with the resolutions, and the tasks of the library through `run_multiple_tasks`, which
    // calls `DCM_run_single_task` (the scenario `cb_tasks`).
    if api.rng.chance(0.2) {
        let resolutions = [[1e-8, 1000.0], [1e-6, 100.0], [1e-10, 10_000.0]];
        api.scenario.resolutions = Some(resolutions[api.rng.below(resolutions.len())]);
    }
    if api.rng.chance(0.1) {
        api.register(&["run_multiple_tasks"]);
        api.scenario.steps.insert(0, Step::SetOption2 { key: 10400, value: 1 });
        let orders = [TaskOrder::Forward, TaskOrder::Reverse, TaskOrder::NotImplemented];
        api.scenario.task_order = orders[api.rng.below(orders.len())];
    }
    api.islands();
    api.actions();
    let mut scenario = api.scenario;
    scenario.name = format!("api_{seed}_{size}");
    scenario.description = format!(
        "A generated session of the API profile (dcm_oracle::generate::api, seed {seed}, size {size}): the CAD model \
         of the seed, {} islands, and calls of the functions of the interface that the other profiles do not call.",
        api.islands
    );
    scenario
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Replay the adds and the erases of a scenario, and make sure that each other step refers only to nodes in the
    /// system. An erase of a node also erases each node that needs it (refer to [`needs`]). O(s·n²) for s steps.
    fn replay(scenario: &Scenario) -> Result<(), String> {
        let mut live: BTreeSet<u32> = BTreeSet::new();
        for (index, step) in scenario.steps.iter().enumerate() {
            match step {
                Step::Add { id } => {
                    if let Some(missing) = needs(scenario, *id).into_iter().find(|need| !live.contains(need)) {
                        return Err(format!("the step {index} adds {id} before {missing}"));
                    }
                    live.insert(*id);
                }
                Step::Erase { id } => {
                    if !live.remove(id) {
                        return Err(format!("the step {index} erases {id}, which is not in the system"));
                    }
                    loop {
                        let gone: Vec<u32> = live
                            .iter()
                            .copied()
                            .filter(|node| needs(scenario, *node).iter().any(|need| !live.contains(need)))
                            .collect();
                        if gone.is_empty() {
                            break;
                        }
                        for node in gone {
                            live.remove(&node);
                        }
                    }
                }
                Step::EraseAll => live.clear(),
                other => {
                    if let Some(id) = step_ids(other).into_iter().find(|id| !live.contains(id)) {
                        return Err(format!(
                            "the step {index} ({other:?}) uses {id}, which is not in the system"
                        ));
                    }
                }
            }
        }
        Ok(())
    }

    /// The function or the kind of each step of a scenario: the C name of a step `call`, or the op of a different step.
    fn functions(scenario: &Scenario) -> BTreeSet<String> {
        scenario
            .steps
            .iter()
            .map(|step| match step {
                Step::Call { function, .. } => function.clone(),
                Step::FileOutput { function, .. } => function.clone(),
                other => crate::port::op_name(other).to_owned(),
            })
            .collect()
    }

    #[test]
    fn the_same_seed_gives_the_same_session_on_the_cad_model_of_the_seed() {
        let first = make(11, 30);
        assert_eq!(first, make(11, 30));
        assert_ne!(first, make(12, 30));
        assert!(first.name.starts_with("api_11_30"));
        assert_eq!(generate_with(GeneratorProfile::Api, 11, 30), first);
        assert_eq!(GeneratorProfile::parse("api"), Some(GeneratorProfile::Api));
        for seed in 0..20 {
            let model = cad::model(seed, 30);
            let session = make(seed, 30);
            let offset = usize::from(session.steps.first() == Some(&Step::SetOption2 { key: 10400, value: 1 }));
            assert_eq!(
                session.steps[offset..offset + model.steps.len()],
                model.steps[..],
                "the session {seed} starts with the steps of the CAD model"
            );
            let last_cad = cad::make(GeneratorProfile::Cad, seed, 30, false);
            assert!(model.steps.len() <= last_cad.steps.len());
            assert_eq!(model.steps[..], last_cad.steps[..model.steps.len()]);
        }
    }

    #[test]
    fn each_session_is_valid_and_the_sessions_call_each_function_of_the_profile() {
        let mut seen = BTreeSet::new();
        for seed in 0..300 {
            let scenario = make(seed, 30);
            let model = crate::model::Model::from_scenario(&scenario)
                .unwrap_or_else(|error| panic!("the model of the seed {seed}: {error}"));
            crate::runner::validate_steps(&scenario, &model)
                .unwrap_or_else(|error| panic!("the steps of the seed {seed}: {error}"));
            replay(&scenario).unwrap_or_else(|error| panic!("the seed {seed}: {error}"));
            seen.extend(functions(&scenario));
        }
        let missing: Vec<&str> = crate::calls::CALLS
            .iter()
            .map(|row| row.name)
            .chain([
                "DCM_journal",
                "DCM_journal2",
                "DCM_journal_by_ptr",
                "DCM_debug_xmit",
                "DCM_debug_xmit_opts",
                "autoconstrain2",
                "enquire_curve",
                "other_system",
                "thread",
                "enquire_frustum",
                "maths_frustum",
                "get_nodes",
                "list_nodes",
                "list_singular",
                "set_label",
                "reset_node",
                "application_pointer",
                "change_pointer",
                "journal",
                "debug_xmit",
                "replace_spline",
                "update_spline",
                "all_behaviour_versions",
                "set_behaviour_version",
                "option_query",
                "erase_all",
            ])
            .filter(|name| !seen.contains(*name))
            .collect();
        assert!(missing.is_empty(), "no session of the seeds 0..300 calls {missing:?}");
    }
}
