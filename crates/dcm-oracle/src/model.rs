//! The data of the test application: geometries and dimensions, and the application pointers.
//!
//! The application pointer of a node encodes its scenario id. Thus the callbacks find the node with no
//! table, the pointer is known before `DCM_add_g` returns, and the log is the same in each process.

use std::collections::BTreeMap;
use std::ffi::c_void;

use crate::loader::Error;
use crate::scenario::{EnumValue, LoopKind, PatternKind, Profile, Scenario, Shape, SplineSpec, TaskOrder};

/// The `DCM_d_type` of a loop dimension of the PGM interface in the model. No member of `DCM_d_type` has this value,
/// and the library does not ask `dimension_type` of a loop dimension (measured).
pub const LOOP_D_TYPE: i32 = -1;

/// The application pointer of the id 0.
const APP_BASE: usize = 0x0dc0_0000;
/// The distance between two application pointers. A multiple of 16 keeps the pointers aligned.
const APP_STRIDE: usize = 16;

/// Return the application pointer of the node `id`. The id 0 is the dimension system.
#[must_use]
pub fn app_pointer(id: u32) -> *mut c_void {
    // A u32 always fits in the usize of a 64-bit target, and the product is less than 2^37.
    std::ptr::without_provenance_mut(APP_BASE + id as usize * APP_STRIDE)
}

/// Return the id that an application pointer encodes, or `None` for a different pointer.
#[must_use]
pub fn app_id(pointer: *const c_void) -> Option<u32> {
    let offset = pointer.addr().checked_sub(APP_BASE)?;
    if offset % APP_STRIDE != 0 {
        return None;
    }
    u32::try_from(offset / APP_STRIDE).ok()
}

/// Return `true` if the ids `geometry` of a dimension are two p nodes of the scenario: a dimension of `DCM_add_dp`.
/// O(n) in the p nodes.
fn on_two_parameters(scenario: &Scenario, geometry: &[u32]) -> bool {
    geometry.len() == 2
        && geometry
            .iter()
            .all(|&id| scenario.parameters.iter().any(|spec| spec.id == id))
}

/// One dimension of the model.
#[derive(Clone, PartialEq, Debug)]
pub struct Dimension {
    /// The `DCM_d_type` value
    pub d_type: i32,
    /// The value
    pub value: f64,
    /// The ids of the geometries
    pub geometry: Vec<u32>,
    /// The multipliers of a patterned dimension, for the sequence of the first two geometries
    pub multipliers: Vec<i32>,
    /// The help parameters, by the id of the geometry: the answers of `dimension_parameter` and
    /// `ellipse_dimension_parameter`, and the values of `dimension_parameter_update`
    pub help_parameters: BTreeMap<u32, f64>,
    /// The two parameters of `dimension_parameters` and `dimension_parameters_update`
    pub parameters: Option<[f64; 2]>,
    /// The help points, by the id of the geometry: the answers of `dimension_point`, and the values of
    /// `dimension_point_update`
    pub help_points: BTreeMap<u32, [f64; 2]>,
    /// The direction that `directed_distance` gives with `DCM_FIXED_DIRECTION`, or `None` for `DCM_NOT_DIRECTED`
    pub direction: Option<[f64; 2]>,
    /// The point of a centroid loop dimension of the PGM interface, or `None`
    pub centroid: Option<u32>,
}

/// One pattern node, relative transform node, or copy node of the model.
#[derive(Clone, PartialEq, Debug)]
pub struct Pattern {
    /// The kind of the node
    pub kind: PatternKind,
    /// The ids of the geometries of the add function
    pub geometry: Vec<u32>,
    /// The answers of `pattern_start_value` or `pattern_2d_start_value`, or none for the default
    pub start: Vec<f64>,
    /// The answer of `relative_transform_transform` or `copy_transform`, in row order
    pub matrix: Option<[f64; 9]>,
}

/// One variable (v node) of the model.
#[derive(Clone, PartialEq, Debug)]
pub struct Variable {
    /// The id of the dimension of the variable, or `None` for a free variable
    pub dimension: Option<u32>,
    /// The value: the answer of `variable_start_value`, or the last value of `variable_new_value`
    pub value: f64,
}

/// One p node of the model.
#[derive(Clone, PartialEq, Debug)]
pub struct Parameter {
    /// The id of the dimension
    pub dimension: u32,
    /// The id of the geometry of `DCM_parameter_node`, or `None` for `DCM_parameter_node_at_end`
    pub geometry: Option<u32>,
    /// The `DCM_constraint_end` value of `DCM_parameter_node_at_end`
    pub end: i32,
}

/// One equation (e node) of the model, with the residual r = k + Σ c·x.
#[derive(Clone, PartialEq, Debug)]
pub struct Equation {
    /// The `DCM_e_type` value
    pub e_type: i32,
    /// The constant k
    pub constant: f64,
    /// The ids of the terms, in the sequence of the scenario
    pub terms: Vec<u32>,
}

/// One term of an equation.
#[derive(Clone, PartialEq, Debug)]
pub struct Term {
    /// The id of the equation
    pub equation: u32,
    /// The id of the variable, the geometry, or the p node
    pub node: u32,
    /// The coefficient c
    pub coefficient: f64,
    /// The id whose application pointer the term gets: the id of the term, or the id of the equation for a term of
    /// [`crate::scenario::TermSpec::equation_pointer`]
    pub pointer: u32,
}

/// One node of the model.
#[derive(Clone, PartialEq, Debug)]
pub enum Node {
    /// A geometry
    Geometry(Shape),
    /// A pattern node, a relative transform node, or a copy node
    Pattern(Pattern),
    /// A dimension or a constraint
    Dimension(Dimension),
    /// A variable
    Variable(Variable),
    /// A p node
    Parameter(Parameter),
    /// An equation
    Equation(Equation),
    /// A term of an equation
    Term(Term),
}

/// The data of the application, by id.
#[derive(Clone, PartialEq, Debug, Default)]
pub struct Model {
    /// The geometries and the dimensions, by id
    nodes: BTreeMap<u32, Node>,
    /// The answers of the optional query callbacks, by node id and callback name
    answers: BTreeMap<(u32, String), EnumValue>,
    /// The ids of the geometries, in the sequence of the scenario
    geometry_order: Vec<u32>,
    /// The ids of the pattern, relative transform, and copy nodes, in the sequence of the scenario
    pattern_order: Vec<u32>,
    /// The ids of the dimensions, in the sequence of the scenario
    dimension_order: Vec<u32>,
    /// The ids of the variables, the p nodes, the dimensions between two p nodes, the equations, and the terms, in this
    /// sequence. In each group, the sequence of the scenario
    equation_order: Vec<u32>,
    /// The profile of the scenario
    profile: Profile,
    /// The values that the callbacks with a `double` output write, by node id and callback name
    values: BTreeMap<(u32, String), Vec<f64>>,
    /// What the callback `run_multiple_tasks` does
    task_order: TaskOrder,
}

impl Model {
    /// Make the model of a scenario.
    ///
    /// # Errors
    ///
    /// If an id is 0 or occurs two times, if a dimension refers to an unknown geometry or has no
    /// geometry or more than three, or if a type name is not a `DCM_d_type` member.
    pub fn from_scenario(scenario: &Scenario) -> Result<Self, Error> {
        let mut model = Self {
            profile: scenario.profile,
            task_order: scenario.task_order,
            ..Self::default()
        };
        for spec in &scenario.geometry {
            match &spec.shape {
                Shape::Spline(spline) => model.check_spline(spec.id, spline)?,
                Shape::Conic(conic) => model.check_conic(spec.id, conic)?,
                _ => {}
            }
            model.insert(spec.id, Node::Geometry(spec.shape.clone()))?;
            model.geometry_order.push(spec.id);
            model.add_answers(spec.id, &spec.answers, &spec.values);
        }
        model.add_patterns(scenario)?;
        let mut on_parameters = Vec::new();
        for spec in &scenario.dimensions {
            if spec.geometry.is_empty() || spec.geometry.len() > 4 {
                return Err(Error::new(format!(
                    "the dimension {} has {} geometries. Give one, two, three, or four",
                    spec.id,
                    spec.geometry.len()
                )));
            }
            let pair = on_two_parameters(scenario, &spec.geometry);
            if pair {
                on_parameters.push(spec.id);
            }
            if let Some(unknown) = spec
                .geometry
                .iter()
                .find(|g| !pair && !matches!(model.nodes.get(g), Some(Node::Geometry(_) | Node::Pattern(_))))
            {
                return Err(Error::new(format!(
                    "the dimension {} refers to {unknown}, which is not a geometry or a pattern node of the scenario",
                    spec.id
                )));
            }
            let dimension = Dimension {
                d_type: spec.d_type.resolve_int("DCM_d_type")?,
                value: spec.value,
                geometry: spec.geometry.clone(),
                multipliers: spec.multipliers.clone(),
                help_parameters: spec.help_parameters.clone(),
                parameters: spec.parameters,
                help_points: spec.help_points.clone(),
                direction: spec.direction,
                centroid: None,
            };
            if let Some(g) = spec.help_parameters.keys().find(|g| !spec.geometry.contains(g)) {
                return Err(Error::new(format!(
                    "the dimension {} has a help parameter on {g}, which is not one of its geometries",
                    spec.id
                )));
            }
            if let Some(g) = spec.help_points.keys().find(|g| !spec.geometry.contains(g)) {
                return Err(Error::new(format!(
                    "the dimension {} has a help point on {g}, which is not one of its geometries",
                    spec.id
                )));
            }
            let multiplier = match dimension.d_type {
                16 => Some("pattern_multiplier"),
                26 => Some("pattern_2d_multipliers"),
                _ => None,
            };
            if let Some(name) = multiplier
                && !scenario.registers(name)
            {
                return Err(Error::new(format!(
                    "the dimension {} is a pattern constraint, and the library has no default of {name}. Add {name} \
                     to the callbacks of the scenario",
                    spec.id
                )));
            }
            model.insert(spec.id, Node::Dimension(dimension))?;
            if !pair {
                model.dimension_order.push(spec.id);
            }
            for (name, answer) in &spec.answers {
                model.answers.insert((spec.id, name.clone()), answer.clone());
            }
        }
        model.add_equations(scenario)?;
        model.add_loops(scenario)?;
        let after_parameters = scenario.variables.len() + scenario.parameters.len();
        model
            .equation_order
            .splice(after_parameters..after_parameters, on_parameters);
        Ok(model)
    }

    /// Add the loop dimensions of the PGM interface as dimensions of the type [`LOOP_D_TYPE`] on their curves and their
    /// centroid point. They are not in the add order: a step `pgm` adds them. O(n log n) in the edges.
    fn add_loops(&mut self, scenario: &Scenario) -> Result<(), Error> {
        let coedges: Vec<u32> = scenario
            .loops
            .iter()
            .flat_map(|spec| spec.edges.iter().map(|edge| edge.coedge))
            .collect();
        for spec in &scenario.loops {
            let mut geometry = Vec::with_capacity(spec.edges.len() + 1);
            let points = spec.edges.iter().flat_map(|edge| [edge.start, edge.end]).flatten();
            let curves = spec.edges.iter().map(|edge| edge.curve);
            for id in curves.clone().chain(points).chain(spec.centroid) {
                if !matches!(self.nodes.get(&id), Some(Node::Geometry(_))) {
                    return Err(Error::new(format!(
                        "the loop {} refers to {id}, which is not a geometry of the scenario",
                        spec.id
                    )));
                }
            }
            geometry.extend(curves);
            geometry.extend(spec.centroid);
            if spec.edges.is_empty() {
                return Err(Error::new(format!(
                    "the loop {} has no edge. Give one or more",
                    spec.id
                )));
            }
            if (spec.kind == LoopKind::Centroid) != spec.centroid.is_some() {
                return Err(Error::new(format!(
                    "the loop {} must have a centroid point if and only if it is a centroid",
                    spec.id
                )));
            }
            let dimension = Dimension {
                d_type: LOOP_D_TYPE,
                value: spec.value,
                geometry,
                multipliers: Vec::new(),
                help_parameters: BTreeMap::new(),
                parameters: None,
                help_points: BTreeMap::new(),
                direction: None,
                centroid: spec.centroid,
            };
            self.insert(spec.id, Node::Dimension(dimension))?;
        }
        if let Some(coedge) = coedges.iter().find(|id| self.nodes.contains_key(id) || **id == 0) {
            return Err(Error::new(format!(
                "the coedge id {coedge} is the id of a node or 0. Give each coedge an id of no node"
            )));
        }
        Ok(())
    }

    /// Return `true` if the id is a loop dimension of the PGM interface. O(log n).
    #[must_use]
    pub fn is_loop(&self, id: u32) -> bool {
        matches!(self.nodes.get(&id), Some(Node::Dimension(dimension)) if dimension.d_type == LOOP_D_TYPE)
    }

    /// Return the ids of the two p nodes of the dimension `id`, if it is a dimension between two p nodes
    /// (`DCM_add_dp`). O(log n) in the nodes.
    #[must_use]
    pub fn parameter_pair(&self, id: u32) -> Option<[u32; 2]> {
        let Some(Node::Dimension(dimension)) = self.nodes.get(&id) else {
            return None;
        };
        let &[p1, p2] = dimension.geometry.as_slice() else {
            return None;
        };
        let parameter = |p| matches!(self.nodes.get(&p), Some(Node::Parameter(_)));
        (parameter(p1) && parameter(p2)).then_some([p1, p2])
    }

    /// Do a check of the data of the conic `id`: one kind of control points, and enum values that are members of their
    /// enums. Each control node must be a point that comes before the conic in the scenario. O(n) in the control
    /// points.
    ///
    /// The check does not limit the number of control points: the add of the original rejects a number that is not 3
    /// (the bad mask CP_N). But `DCM2_conic_g_node_data::update_conic` (0x30ae40) reads each control g node with no
    /// check of null, thus the runner must give a node for each id.
    fn check_conic(&self, id: u32, conic: &crate::scenario::ConicSpec) -> Result<(), Error> {
        let point = |g: &u32| matches!(self.nodes.get(g), Some(Node::Geometry(Shape::Point(_))));
        if conic.control_points.is_empty() == conic.control_nodes.is_empty() {
            return Err(Error::new(format!(
                "the conic {id} must have control points or control nodes, not the two and not none"
            )));
        }
        if let Some(node) = conic.control_nodes.iter().find(|g| !point(g)) {
            return Err(Error::new(format!(
                "the control node {node} of the conic {id} is not a point that comes before the conic"
            )));
        }
        conic.kind.resolve("DCM_conic_type")?;
        conic.rigidity.resolve("DCM_conic_rigidity")?;
        if let Some(shape) = &conic.shape {
            shape.resolve("DCM_conic_shape")?;
        }
        Ok(())
    }

    /// Do a check of the data of the spline `id`: one kind of control points, the count of the knots, and the count
    /// of the weights. Each control node must be a point that comes before the spline in the scenario. O(n) in the
    /// control points.
    ///
    /// An interpolating spline must have no control points, no control nodes, no knots, and no weights. Each g node
    /// of its conditions must be a point that comes before the spline. Each type and duration must be a member of its
    /// enum. Only a periodic interpolating spline can have an end of the period.
    fn check_spline(&self, id: u32, spline: &SplineSpec) -> Result<(), Error> {
        let point = |g: &u32| matches!(self.nodes.get(g), Some(Node::Geometry(Shape::Point(_))));
        if spline.period_end.is_some() && (!spline.periodic || spline.interpolation.is_empty()) {
            return Err(Error::new(format!(
                "the spline {id} has an end of the period, but it is not a periodic interpolating spline"
            )));
        }
        if !spline.interpolation.is_empty() {
            if spline.control_count() > 0 || !spline.knots.is_empty() || !spline.weights.is_empty() {
                return Err(Error::new(format!(
                    "the interpolating spline {id} must have no control points, no knots, and no weights"
                )));
            }
            for condition in &spline.interpolation {
                if let Some(node) = condition.node.filter(|g| !point(g)) {
                    return Err(Error::new(format!(
                        "the interpolation node {node} of the spline {id} is not a point that comes before the spline"
                    )));
                }
                condition.kind.resolve("DCM_bs_itype")?;
                condition.duration.resolve("DCM_bs_iduration")?;
            }
            return Ok(());
        }
        let n = spline.control_count();
        if spline.control_points.is_empty() == spline.control_nodes.is_empty() {
            return Err(Error::new(format!(
                "the spline {id} must have control points or control nodes, not the two and not none"
            )));
        }
        if let Some(node) = spline.control_nodes.iter().find(|g| !point(g)) {
            return Err(Error::new(format!(
                "the control node {node} of the spline {id} is not a point that comes before the spline"
            )));
        }
        let degree = usize::try_from(spline.degree).unwrap_or(0);
        if !spline.periodic && spline.knots.len() != n + degree + 1 {
            return Err(Error::new(format!(
                "the spline {id} has {} knots. Give cp_n + degree + 1 = {}",
                spline.knots.len(),
                n + degree + 1
            )));
        }
        if !spline.weights.is_empty() && spline.weights.len() != n {
            return Err(Error::new(format!(
                "the spline {id} has {} weights. Give one for each of the {n} control points",
                spline.weights.len()
            )));
        }
        Ok(())
    }

    /// Add the pattern, relative transform, and copy nodes of a scenario. O(n) in these nodes.
    fn add_patterns(&mut self, scenario: &Scenario) -> Result<(), Error> {
        for spec in &scenario.patterns {
            let count = spec.kind.geometry_count();
            if spec.geometry.len() != count {
                return Err(Error::new(format!(
                    "the node {} of the type {:?} has {} geometries. Give {count}",
                    spec.id,
                    spec.kind,
                    spec.geometry.len()
                )));
            }
            if let Some(unknown) = spec
                .geometry
                .iter()
                .find(|g| !matches!(self.nodes.get(g), Some(Node::Geometry(_))))
            {
                return Err(Error::new(format!(
                    "the node {} refers to {unknown}, which is not a geometry of the scenario",
                    spec.id
                )));
            }
            let pattern = Pattern {
                kind: spec.kind,
                geometry: spec.geometry.clone(),
                start: spec.start.clone(),
                matrix: spec.matrix.map(|rows| {
                    let [r0, r1, r2] = rows;
                    [r0[0], r0[1], r0[2], r1[0], r1[1], r1[2], r2[0], r2[1], r2[2]]
                }),
            };
            self.insert(spec.id, Node::Pattern(pattern))?;
            self.pattern_order.push(spec.id);
            for (name, answer) in &spec.answers {
                self.answers.insert((spec.id, name.clone()), answer.clone());
            }
        }
        Ok(())
    }

    /// Return the pattern, relative transform, or copy node `id`.
    ///
    /// # Errors
    ///
    /// If `id` is not such a node.
    pub fn pattern(&self, id: u32) -> Result<&Pattern, String> {
        match self.nodes.get(&id) {
            Some(Node::Pattern(pattern)) => Ok(pattern),
            _ => Err(format!(
                "app#{id} is not a pattern, relative transform, or copy node of the model"
            )),
        }
    }

    /// Add the variables, the p nodes, the equations, and the terms of a scenario. O(n) in these nodes.
    fn add_equations(&mut self, scenario: &Scenario) -> Result<(), Error> {
        let dimension = |model: &Self, id: u32, owner: u32| -> Result<(), Error> {
            if matches!(model.nodes.get(&id), Some(Node::Dimension(_))) {
                Ok(())
            } else {
                Err(Error::new(format!(
                    "the node {owner} refers to {id}, which is not a dimension of the scenario"
                )))
            }
        };
        for spec in &scenario.variables {
            if let Some(d) = spec.dimension {
                dimension(self, d, spec.id)?;
            }
            let variable = Variable {
                dimension: spec.dimension,
                value: spec.value,
            };
            self.insert(spec.id, Node::Variable(variable))?;
            self.equation_order.push(spec.id);
            self.add_answers(spec.id, &spec.answers, &spec.values);
        }
        for spec in &scenario.parameters {
            dimension(self, spec.dimension, spec.id)?;
            let end = match (&spec.geometry, &spec.end) {
                (Some(g), None) if matches!(self.nodes.get(g), Some(Node::Geometry(_))) => 0,
                (None, Some(end)) => end.resolve_int("DCM_constraint_end")?,
                _ => {
                    return Err(Error::new(format!(
                        "the p node {} must have a geometry of the scenario or an end, not the two",
                        spec.id
                    )));
                }
            };
            let parameter = Parameter {
                dimension: spec.dimension,
                geometry: spec.geometry,
                end,
            };
            self.insert(spec.id, Node::Parameter(parameter))?;
            self.equation_order.push(spec.id);
        }
        let mut terms = Vec::new();
        for spec in &scenario.equations {
            let equation = Equation {
                e_type: spec.e_type.resolve_int("DCM_e_type")?,
                constant: spec.constant,
                terms: spec.terms.iter().map(|term| term.id).collect(),
            };
            self.insert(spec.id, Node::Equation(equation))?;
            self.equation_order.push(spec.id);
            self.add_answers(spec.id, &BTreeMap::new(), &spec.values);
            terms.extend(spec.terms.iter().map(|term| (spec.id, term)));
        }
        for (equation, spec) in terms {
            if !matches!(
                self.nodes.get(&spec.node),
                Some(Node::Variable(_) | Node::Geometry(_) | Node::Parameter(_))
            ) {
                return Err(Error::new(format!(
                    "the term {} refers to {}. Give a variable, a geometry, or a p node",
                    spec.id, spec.node
                )));
            }
            let term = Term {
                equation,
                node: spec.node,
                coefficient: spec.coefficient,
                pointer: if spec.equation_pointer { equation } else { spec.id },
            };
            self.insert(spec.id, Node::Term(term))?;
            self.equation_order.push(spec.id);
        }
        Ok(())
    }

    /// Add a node with a new id.
    fn insert(&mut self, id: u32, node: Node) -> Result<(), Error> {
        if id == 0 {
            return Err(Error::new(
                "the id 0 is the dimension system. Give each node an id of 1 or more",
            ));
        }
        if self.nodes.insert(id, node).is_some() {
            return Err(Error::new(format!(
                "the id {id} occurs two times. Give each node a different id"
            )));
        }
        Ok(())
    }

    /// Return the node `id`.
    #[must_use]
    pub fn node(&self, id: u32) -> Option<&Node> {
        self.nodes.get(&id)
    }

    /// Return the ids of the geometries, in the sequence of the scenario.
    #[must_use]
    pub fn geometry_ids(&self) -> &[u32] {
        &self.geometry_order
    }

    /// Return the ids of the dimensions, in the sequence of the scenario.
    #[must_use]
    pub fn dimension_ids(&self) -> &[u32] {
        &self.dimension_order
    }

    /// Return the shape of the geometry `id`.
    ///
    /// # Errors
    ///
    /// If `id` is not a geometry.
    pub fn shape(&self, id: u32) -> Result<&Shape, String> {
        match self.nodes.get(&id) {
            Some(Node::Geometry(shape)) => Ok(shape),
            _ => Err(format!("app#{id} is not a geometry of the model")),
        }
    }

    /// Return the mutable shape of the geometry `id`.
    ///
    /// # Errors
    ///
    /// If `id` is not a geometry.
    pub fn shape_mut(&mut self, id: u32) -> Result<&mut Shape, String> {
        match self.nodes.get_mut(&id) {
            Some(Node::Geometry(shape)) => Ok(shape),
            _ => Err(format!("app#{id} is not a geometry of the model")),
        }
    }

    /// Return the dimension `id`.
    ///
    /// # Errors
    ///
    /// If `id` is not a dimension.
    pub fn dimension(&self, id: u32) -> Result<&Dimension, String> {
        match self.nodes.get(&id) {
            Some(Node::Dimension(dimension)) => Ok(dimension),
            _ => Err(format!("app#{id} is not a dimension of the model")),
        }
    }

    /// Return the value of the loop dimension `id` that the profile manager gives in slot 96
    /// (`calculate_trimmed_current_value_from_pgm`, 0x8383a0), for the component `index`. O(log n).
    ///
    /// The library asks the profile manager for the value of a loop with the flag "constrains offset" (+394 of the
    /// loop node, from slot 18): the trimmed length or area of the loop (the residual of a loop dimension row,
    /// 0x71e600), or the coordinate `index` of the centroid (0x8393d0). For a centroid, the library computes the same
    /// value itself without the flag (0x838c00): the coordinate of the centroid of the edges minus the coordinate of
    /// the centroid point, thus the offset of the centroid from its point.
    ///
    /// The application of the oracle has no geometry engine to trim the offsets. Thus it gives the value of a loop
    /// that satisfies its dimension: the value of the length or the area (after the `set_value` steps), and 0 for each
    /// coordinate of a centroid. The value is a function of the model only, thus the mock of the original and the
    /// profile manager of the port give the same bits.
    ///
    /// # Errors
    ///
    /// If `id` is not a loop dimension, or if `index` is not 0 or 1 for a centroid.
    pub fn pgm_loop_value(&self, id: u32, index: i32) -> Result<f64, String> {
        let dimension = self.dimension(id)?;
        if dimension.d_type != LOOP_D_TYPE {
            return Err(format!("app#{id} is not a loop dimension of the PGM interface"));
        }
        if dimension.centroid.is_none() {
            return Ok(dimension.value);
        }
        if matches!(index, 0 | 1) {
            Ok(0.0)
        } else {
            Err(format!(
                "the centroid loop app#{id} has no component {index}. Give 0 or 1"
            ))
        }
    }

    /// Return the mutable dimension `id`.
    ///
    /// # Errors
    ///
    /// If `id` is not a dimension.
    pub fn dimension_mut(&mut self, id: u32) -> Result<&mut Dimension, String> {
        match self.nodes.get_mut(&id) {
            Some(Node::Dimension(dimension)) => Ok(dimension),
            _ => Err(format!("app#{id} is not a dimension of the model")),
        }
    }

    /// Return the ids of the step `add_all`: the geometries, the pattern nodes, the dimensions, the variables, the p
    /// nodes, the equations, and the terms. O(n) in the nodes.
    #[must_use]
    pub fn add_order(&self) -> Vec<u32> {
        self.geometry_order
            .iter()
            .chain(&self.pattern_order)
            .chain(&self.dimension_order)
            .chain(&self.equation_order)
            .copied()
            .collect()
    }

    /// Return the mutable variable `id`.
    ///
    /// # Errors
    ///
    /// If `id` is not a variable.
    pub fn variable_mut(&mut self, id: u32) -> Result<&mut Variable, String> {
        match self.nodes.get_mut(&id) {
            Some(Node::Variable(variable)) => Ok(variable),
            _ => Err(format!("app#{id} is not a variable of the model")),
        }
    }

    /// Return the equation `id`, for a change, for example by the step `set_constant`.
    ///
    /// # Errors
    ///
    /// If `id` is not an equation.
    pub fn equation_mut(&mut self, id: u32) -> Result<&mut Equation, String> {
        match self.nodes.get_mut(&id) {
            Some(Node::Equation(equation)) => Ok(equation),
            _ => Err(format!("app#{id} is not an equation of the model")),
        }
    }

    /// Return the equation `id`.
    ///
    /// # Errors
    ///
    /// If `id` is not an equation.
    pub fn equation(&self, id: u32) -> Result<&Equation, String> {
        match self.nodes.get(&id) {
            Some(Node::Equation(equation)) => Ok(equation),
            _ => Err(format!("app#{id} is not an equation of the model")),
        }
    }

    /// Return the term `id`.
    ///
    /// # Errors
    ///
    /// If `id` is not a term.
    pub fn term(&self, id: u32) -> Result<&Term, String> {
        match self.nodes.get(&id) {
            Some(Node::Term(term)) => Ok(term),
            _ => Err(format!("app#{id} is not a term of the model")),
        }
    }

    /// Return the residual r = k + Σ c·x of the equation `id`. O(n) in the terms.
    ///
    /// The value x of a variable is the value that `read` gives for its id, or else its value in the model. The value
    /// x of a geometry is the radius of a circle, or the x coordinate of a point or of the point of a line, in the
    /// model.
    ///
    /// # Errors
    ///
    /// If `id` is not an equation, or if a term is a p node, because the model gives no value x for a p node.
    pub fn residual(&self, id: u32, read: impl Fn(u32) -> Option<f64>) -> Result<f64, String> {
        let equation = self.equation(id)?;
        let mut sum = equation.constant;
        for &term_id in &equation.terms {
            let term = self.term(term_id)?;
            let x = match self.nodes.get(&term.node) {
                Some(Node::Variable(variable)) => read(term.node).unwrap_or(variable.value),
                Some(Node::Geometry(Shape::Circle { radius, .. })) => *radius,
                Some(Node::Geometry(Shape::Point(point) | Shape::Line { point, .. })) => point[0],
                _ => {
                    return Err(format!(
                        "the term {term_id} of the equation {id} is a p node, and the model gives no value for it"
                    ));
                }
            };
            sum += term.coefficient * x;
        }
        Ok(sum)
    }

    /// Return the answer of the scenario for the callback `callback` on the node `id`.
    #[must_use]
    pub fn answer(&self, id: u32, callback: &str) -> Option<&EnumValue> {
        self.answers.get(&(id, callback.to_owned()))
    }

    /// Return the profile of the scenario, which gives the answers that depend on the application.
    #[must_use]
    pub const fn profile(&self) -> Profile {
        self.profile
    }

    /// Keep the answers and the `double` values of the callbacks for the node `id`. O(n log m) in the n answers and
    /// the m answers of the model.
    fn add_answers(&mut self, id: u32, answers: &BTreeMap<String, EnumValue>, values: &BTreeMap<String, Vec<f64>>) {
        for (name, answer) in answers {
            self.answers.insert((id, name.clone()), answer.clone());
        }
        for (name, value) in values {
            self.values.insert((id, name.clone()), value.clone());
        }
    }

    /// Return the `double` values that the callback `callback` writes for the node `id`, if the scenario gives them.
    #[must_use]
    pub fn values(&self, id: u32, callback: &str) -> Option<&[f64]> {
        self.values.get(&(id, callback.to_owned())).map(Vec::as_slice)
    }

    /// Return what the callback `run_multiple_tasks` does.
    #[must_use]
    pub const fn task_order(&self) -> TaskOrder {
        self.task_order
    }

    /// Move the geometry `id` with a transform of `DCM_transform`: 9 values in row order.
    ///
    /// The application does what the convention of the notes (section 11) tells: `x' = m00 x + m01 y + m02`
    /// and `y' = m10 x + m11 y + m12`. A direction gets only the 2×2 part. A radius does not change.
    ///
    /// A pattern, relative transform, or copy node has no shape. The transform of a relative transform node becomes
    /// its matrix, as in COMSOL: `CGRelTransform::transform` (0x84c00) calls `CGGeom::copyTransform` into its matrix.
    /// The transform does not change a pattern node or a copy node.
    ///
    /// # Errors
    ///
    /// If `id` is not a geometry or a node of [`Pattern`].
    pub fn apply_transform(&mut self, id: u32, m: &[f64; 9]) -> Result<(), String> {
        if let Some(Node::Pattern(pattern)) = self.nodes.get_mut(&id) {
            if pattern.kind == PatternKind::RelativeTransform {
                pattern.matrix = Some(*m);
            }
            return Ok(());
        }
        transform_shape(self.shape_mut(id)?, m);
        Ok(())
    }

    /// Return the help point of the dimension `d` on the geometry `g`, or `None` if the model has no point.
    #[must_use]
    pub fn help_point(&self, d: u32, g: u32) -> Option<[f64; 2]> {
        self.dimension(d).ok()?.help_points.get(&g).copied()
    }

    /// Write the help point of the dimension `d` on the geometry `g` if the model has a point for it, as
    /// `CGDimension::dimension_point_update` of COMSOL (BCH 0x6b8c0) does. Return `true` if the model has the point.
    /// COMSOL throws an exception for a geometry with no point. The model keeps no point for it.
    pub fn update_help_point(&mut self, d: u32, g: u32, point: [f64; 2]) -> bool {
        let Ok(dimension) = self.dimension_mut(d) else {
            return false;
        };
        match dimension.help_points.get_mut(&g) {
            Some(known) => {
                *known = point;
                true
            }
            None => false,
        }
    }

    /// Set the help point of the dimension `d` on the geometry `g`, for the step `set_help_point`. The model then has a
    /// point for the pair, also if it had no point before.
    ///
    /// # Errors
    ///
    /// If `d` is not a dimension, or if `g` is not a geometry of `d`.
    pub fn set_help_point(&mut self, d: u32, g: u32, point: [f64; 2]) -> Result<(), String> {
        let dimension = self.dimension_mut(d)?;
        if !dimension.geometry.contains(&g) {
            return Err(format!("the geometry {g} is not a geometry of the dimension {d}"));
        }
        dimension.help_points.insert(g, point);
        Ok(())
    }

    /// Return the help parameter of the dimension `d` on the geometry `g`, or `None` if the model has no value.
    #[must_use]
    pub fn help_parameter(&self, d: u32, g: u32) -> Option<f64> {
        self.dimension(d).ok()?.help_parameters.get(&g).copied()
    }

    /// Write the help parameter of the dimension `d` on the geometry `g`, as `CGDimension::dimension_parameter_update`
    /// of COMSOL (BCH 0x6bf90) does.
    ///
    /// # Errors
    ///
    /// If `d` is not a dimension.
    pub fn set_help_parameter(&mut self, d: u32, g: u32, value: f64) -> Result<(), String> {
        self.dimension_mut(d)?.help_parameters.insert(g, value);
        Ok(())
    }

    /// Return the two parameters of the dimension `d` for `dimension_parameters`: (0, 0) if the model has no value.
    #[must_use]
    pub fn parameters(&self, d: u32) -> [f64; 2] {
        self.dimension(d)
            .ok()
            .and_then(|dimension| dimension.parameters)
            .unwrap_or([0.0; 2])
    }

    /// Write the two parameters of the dimension `d`, as `CGDimension::dimension_parameters_update` of COMSOL (BCH
    /// 0x6c530) does.
    ///
    /// # Errors
    ///
    /// If `d` is not a dimension.
    pub fn set_parameters(&mut self, d: u32, values: [f64; 2]) -> Result<(), String> {
        self.dimension_mut(d)?.parameters = Some(values);
        Ok(())
    }

    /// Set the major radius (`major` true) or the minor radius of the ellipse `id`, as `CGEllipse::set_major_radius`
    /// and `set_minor_radius` of COMSOL (BCH 0x732a0, 0x732b0) do.
    ///
    /// # Errors
    ///
    /// If `id` is not an ellipse.
    pub fn set_ellipse_radius(&mut self, id: u32, major: bool, value: f64) -> Result<(), String> {
        match self.shape_mut(id)? {
            Shape::Ellipse {
                major_radius,
                minor_radius,
                ..
            } => {
                *if major { major_radius } else { minor_radius } = value;
                Ok(())
            }
            other => Err(format!("app#{id} is a {other:?}, not an ellipse")),
        }
    }
}

/// Move a shape with the rigid transform `m` (3×3, row order), as the callback `transform` of the oracle does: the
/// points with all of `m`, and the directions with the 2×2 part only. A circle and an ellipse keep their radii. O(n) in
/// the control points of a spline.
pub fn transform_shape(shape: &mut Shape, m: &[f64; 9]) {
    let move_point = |p: [f64; 2]| [m[0] * p[0] + m[1] * p[1] + m[2], m[3] * p[0] + m[4] * p[1] + m[5]];
    let turn = |d: [f64; 2]| [m[0] * d[0] + m[1] * d[1], m[3] * d[0] + m[4] * d[1]];
    match shape {
        Shape::Point(p) => *p = move_point(*p),
        Shape::Line { point, direction }
        | Shape::Ellipse {
            center: point,
            direction,
            ..
        } => {
            *point = move_point(*point);
            *direction = turn(*direction);
        }
        Shape::Circle { center, .. } => *center = move_point(*center),
        Shape::Spline(spline) => {
            for p in &mut spline.control_points {
                *p = move_point(*p);
            }
        }
        Shape::Conic(conic) => {
            for p in &mut conic.control_points {
                *p = move_point(*p);
            }
        }
        Shape::Parametric(curve) => curve.transform(m),
        // An offset curve has no position of its own: the curve of the offset gives it. A set and a size also have no
        // position: the members of a set move with their own transforms.
        Shape::Offset(_) | Shape::Set(_) | Shape::Size(_) => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn transform_shape_moves_a_circle_center_and_keeps_its_radius() {
        let mut circle = Shape::Circle {
            center: [1.0, 2.0],
            radius: 3.0,
        };
        transform_shape(&mut circle, &[1.0, 0.0, 0.5, 0.0, 1.0, -0.25, 0.0, 0.0, 1.0]);
        assert_eq!(circle.values(), vec![1.5, 1.75, 3.0]);
    }

    #[test]
    fn a_help_point_changes_only_if_the_model_has_it() {
        let scenario = Scenario::from_json(
            r#"{ "name": "h", "geometry": [ { "id": 1, "point": [0.0, 0.0] }, { "id": 2, "point": [1.0, 0.0] } ],
              "dimensions": [ { "id": 3, "type": "DCM_DISTANCE", "geometry": [1, 2], "help_points": { "2": [0.0, 0.0] } } ],
              "steps": [] }"#,
        )
        .unwrap();
        let mut model = Model::from_scenario(&scenario).unwrap();
        assert_eq!(model.help_point(3, 2), Some([0.0, 0.0]));
        assert_eq!(model.help_point(3, 1), None);
        assert!(model.update_help_point(3, 2, [2.0, 1.0]));
        assert!(!model.update_help_point(3, 1, [2.0, 1.0]));
        assert!(!model.update_help_point(9, 2, [2.0, 1.0]));
        assert_eq!(model.help_point(3, 2), Some([2.0, 1.0]));
        assert_eq!(model.help_point(3, 1), None);
        let wrong = scenario_text_with_help_point_on(9);
        assert!(Model::from_scenario(&Scenario::from_json(&wrong).unwrap()).is_err());
    }

    #[test]
    fn a_set_help_point_writes_a_point_of_a_geometry_of_the_dimension() {
        let scenario = Scenario::from_json(&scenario_text_with_help_point_on(2)).unwrap();
        let mut model = Model::from_scenario(&scenario).unwrap();
        assert_eq!(model.set_help_point(3, 2, [0.5, 0.25]), Ok(()));
        assert_eq!(model.help_point(3, 2), Some([0.5, 0.25]));
        assert_eq!(model.set_help_point(3, 1, [1.0, 2.0]), Ok(()));
        assert_eq!(model.help_point(3, 1), Some([1.0, 2.0]));
        assert!(model.set_help_point(3, 9, [1.0, 2.0]).is_err());
        assert!(model.set_help_point(1, 2, [1.0, 2.0]).is_err());
    }

    #[test]
    fn equation_mut_changes_only_an_equation() {
        let scenario = Scenario::from_json(
            r#"{ "name": "e", "geometry": [], "variables": [ { "id": 1, "value": 2.0 } ],
              "equations": [ { "id": 2, "constant": -0.2, "terms": [ { "id": 3, "node": 1, "coefficient": 1.0 } ] } ],
              "steps": [] }"#,
        )
        .unwrap();
        let mut model = Model::from_scenario(&scenario).unwrap();
        model.equation_mut(2).unwrap().constant = -0.35;
        assert_eq!(model.equation(2).unwrap().constant.to_bits(), (-0.35_f64).to_bits());
        assert!(model.equation_mut(1).is_err());
        assert!(model.equation_mut(3).is_err());
    }

    /// Return a scenario whose dimension has a help point on the geometry `g`.
    fn scenario_text_with_help_point_on(g: u32) -> String {
        format!(
            r#"{{ "name": "h", "geometry": [ {{ "id": 1, "point": [0.0, 0.0] }}, {{ "id": 2, "point": [1.0, 0.0] }} ],
              "dimensions": [ {{ "id": 3, "type": "DCM_DISTANCE", "geometry": [1, 2], "help_points": {{ "{g}": [0.0, 0.0] }} }} ],
              "steps": [] }}"#
        )
    }

    #[test]
    fn app_pointers_encode_the_id() {
        for id in [0, 1, 2, 1000, u32::MAX >> 8] {
            assert_eq!(app_id(app_pointer(id)), Some(id));
        }
        assert!(!app_pointer(0).is_null());
        assert_eq!(app_id(std::ptr::null()), None);
        assert_eq!(app_id(app_pointer(1).cast::<u8>().wrapping_add(1).cast()), None);
    }

    #[test]
    fn a_transform_moves_a_point_and_turns_a_line() {
        let scenario = Scenario::from_json(
            r#"{ "name": "t", "geometry": [
                { "id": 1, "point": [1.0, 0.0] },
                { "id": 2, "line": { "point": [0.0, 1.0], "direction": [1.0, 0.0] } } ], "steps": [] }"#,
        )
        .unwrap();
        let mut model = Model::from_scenario(&scenario).unwrap();
        // c = 0, s = 1: a turn of 90 degrees clockwise, then a shift of (10, 0).
        let m = [0.0, 1.0, 10.0, -1.0, 0.0, 0.0, 0.0, 0.0, 1.0];
        model.apply_transform(1, &m).unwrap();
        model.apply_transform(2, &m).unwrap();
        assert_eq!(model.shape(1).unwrap(), &Shape::Point([10.0, -1.0]));
        assert_eq!(model.shape(2).unwrap().values(), vec![11.0, 0.0, 0.0, -1.0]);
        assert!(model.apply_transform(3, &m).is_err());
    }

    #[test]
    fn a_model_with_equations_gives_its_add_order_and_residual() {
        let scenario = Scenario::from_json(
            r#"{ "name": "t",
                "geometry": [ { "id": 1, "point": [2, 0] }, { "id": 2, "circle": { "center": [0, 0], "radius": 3 } } ],
                "dimensions": [ { "id": 3, "type": "DCM_DISTANCE", "geometry": [1, 2] } ],
                "variables": [ { "id": 4, "value": 5 }, { "id": 5, "dimension": 3 } ],
                "parameters": [ { "id": 6, "dimension": 3, "geometry": 1 }, { "id": 7, "dimension": 3, "end": 1 } ],
                "equations": [ { "id": 8, "type": "DCM_NON_LINEAR_EQUATION", "constant": 1,
                    "terms": [ { "id": 9, "node": 4, "coefficient": 2 }, { "id": 10, "node": 2, "coefficient": -1 } ] } ],
                "steps": [] }"#,
        )
        .unwrap();
        let model = Model::from_scenario(&scenario).unwrap();
        assert_eq!(model.add_order(), vec![1, 2, 3, 4, 5, 6, 7, 8, 9, 10]);
        assert_eq!(model.equation(8).unwrap().e_type, 1);
        // r = 1 + 2·5 − 1·3 with the model value, and r = 1 + 2·4 − 3 with the value that `read` gives.
        assert_eq!(model.residual(8, |_| None), Ok(8.0));
        assert_eq!(model.residual(8, |id| (id == 4).then_some(4.0)), Ok(6.0));
        assert!(model.residual(9, |_| None).is_err());
    }

    #[test]
    fn a_dimension_between_two_p_nodes_comes_after_the_p_nodes() {
        let scenario = Scenario::from_json(
            r#"{ "name": "t",
                "geometry": [ { "id": 1, "point": [2, 0] }, { "id": 2, "circle": { "center": [0, 0], "radius": 2 } } ],
                "dimensions": [ { "id": 11, "type": "DCM_EQUAL_PARAMETER", "geometry": [6, 7] },
                    { "id": 3, "type": "DCM_COINCIDENT", "geometry": [1, 2] } ],
                "variables": [ { "id": 4, "value": 5 } ],
                "parameters": [ { "id": 6, "dimension": 3, "geometry": 2 }, { "id": 7, "dimension": 3, "geometry": 1 } ],
                "equations": [ { "id": 8, "type": "DCM_NON_LINEAR_EQUATION", "terms": [ { "id": 9, "node": 6 } ] } ],
                "steps": [] }"#,
        )
        .unwrap();
        let model = Model::from_scenario(&scenario).unwrap();
        assert_eq!(model.add_order(), vec![1, 2, 3, 4, 6, 7, 11, 8, 9]);
        assert_eq!(model.parameter_pair(11), Some([6, 7]));
        assert_eq!(model.parameter_pair(3), None);
        assert_eq!(model.parameter_pair(6), None);
        assert_eq!(model.dimension(11).unwrap().d_type, 17);
        // A pair of one p node and one geometry is not correct.
        let text = r#"{ "name": "t", "geometry": [ { "id": 1, "point": [2, 0] }, { "id": 2, "point": [0, 0] } ],
            "dimensions": [ { "id": 3, "type": "DCM_DISTANCE", "geometry": [1, 2] },
                { "id": 11, "type": "DCM_EQUAL_PARAMETER", "geometry": [6, 1] } ],
            "parameters": [ { "id": 6, "dimension": 3, "geometry": 2 } ], "steps": [] }"#;
        assert!(Model::from_scenario(&Scenario::from_json(text).unwrap()).is_err());
    }

    #[test]
    fn a_model_with_patterns_gives_its_add_order_and_keeps_the_relative_transform() {
        let scenario = Scenario::from_json(
            r#"{ "name": "t", "callbacks": ["pattern_multiplier"],
                "geometry": [ { "id": 1, "line": { "point": [0, 0], "direction": [1, 0] } }, { "id": 2, "point": [0, 0] },
                    { "id": 3, "point": [1, 0] } ],
                "patterns": [ { "id": 4, "type": "pattern", "geometry": [1], "start": [1.5] },
                    { "id": 5, "type": "relative_transform", "matrix": [[1, 0, 2], [0, 1, 0], [0, 0, 1]] } ],
                "dimensions": [ { "id": 6, "type": "DCM_PATTERNED", "geometry": [2, 3, 4], "multipliers": [2] } ],
                "steps": [] }"#,
        )
        .unwrap();
        let mut model = Model::from_scenario(&scenario).unwrap();
        assert_eq!(model.add_order(), vec![1, 2, 3, 4, 5, 6]);
        assert_eq!(model.dimension(6).unwrap().multipliers, vec![2]);
        assert_eq!(model.pattern(4).unwrap().start, vec![1.5]);
        assert_eq!(model.pattern(5).unwrap().matrix.unwrap()[2], 2.0);
        let m = [1.0, 0.0, 3.0, 0.0, 1.0, 4.0, 0.0, 0.0, 1.0];
        model.apply_transform(5, &m).unwrap();
        model.apply_transform(4, &m).unwrap();
        assert_eq!(model.pattern(5).unwrap().matrix, Some(m));
        assert_eq!(model.pattern(4).unwrap().matrix, None);
        assert!(model.pattern(1).is_err());
    }

    #[test]
    fn bad_pattern_models_are_errors() {
        let bad = [
            // No pattern_multiplier for a patterned dimension.
            r#"{ "name": "t", "geometry": [ { "id": 1, "point": [0, 0] }, { "id": 2, "point": [1, 0] } ],
                "patterns": [ { "id": 3, "type": "pattern", "geometry": [1] } ],
                "dimensions": [ { "id": 4, "type": "DCM_PATTERNED", "geometry": [1, 2, 3] } ], "steps": [] }"#,
            // A 2D pattern with one geometry.
            r#"{ "name": "t", "geometry": [ { "id": 1, "point": [0, 0] } ],
                "patterns": [ { "id": 2, "type": "pattern_2d", "geometry": [1] } ], "steps": [] }"#,
            // A copy of a node that is not a geometry.
            r#"{ "name": "t", "geometry": [ { "id": 1, "point": [0, 0] } ],
                "patterns": [ { "id": 2, "type": "relative_transform" }, { "id": 3, "type": "copy", "geometry": [2] } ],
                "steps": [] }"#,
        ];
        for text in bad {
            let scenario = Scenario::from_json(text).unwrap();
            assert!(Model::from_scenario(&scenario).is_err(), "{text}");
        }
    }

    #[test]
    fn an_interpolating_spline_needs_points_before_it_and_no_control_points() {
        let model = |node: u32, extra: &str| {
            let text = format!(
                r#"{{ "name": "t", "geometry": [ {{ "id": 1, "point": [0, 0] }},
                    {{ "id": 2, "spline": {{ "degree": 3, {extra} "interpolation": [ {{ "node": {node}, "parameter": 0,
                    "type": "DCM_BS_ITYPE_G_COI", "duration": "DCM_BS_IDURATION_ALWAYS" }} ] }} }},
                    {{ "id": 3, "point": [1, 0] }} ], "steps": [] }}"#
            );
            Model::from_scenario(&Scenario::from_json(&text).unwrap())
        };
        assert!(model(1, "").is_ok());
        assert!(
            model(3, "")
                .unwrap_err()
                .to_string()
                .contains("comes before the spline")
        );
        let error = model(1, r#""knots": [0, 1],"#).unwrap_err().to_string();
        assert!(error.contains("no control points, no knots"), "{error}");
    }

    #[test]
    fn bad_equation_models_are_errors() {
        let bad = [
            r#"{ "name": "t", "geometry": [ { "id": 1, "point": [0, 0] } ],
                "variables": [ { "id": 2, "dimension": 1 } ], "steps": [] }"#,
            r#"{ "name": "t", "geometry": [ { "id": 1, "point": [0, 0] }, { "id": 2, "point": [1, 0] } ],
                "dimensions": [ { "id": 3, "type": "DCM_DISTANCE", "geometry": [1, 2] } ],
                "parameters": [ { "id": 4, "dimension": 3, "geometry": 1, "end": 1 } ], "steps": [] }"#,
            r#"{ "name": "t", "geometry": [ { "id": 1, "point": [0, 0] } ],
                "equations": [ { "id": 2, "terms": [ { "id": 3, "node": 7 } ] } ], "steps": [] }"#,
        ];
        for text in bad {
            assert!(
                Model::from_scenario(&Scenario::from_json(text).unwrap()).is_err(),
                "{text}"
            );
        }
    }

    #[test]
    fn bad_models_are_errors() {
        let bad = [
            r#"{ "name": "t", "geometry": [ { "id": 0, "point": [0, 0] } ], "steps": [] }"#,
            r#"{ "name": "t", "geometry": [ { "id": 1, "point": [0, 0] }, { "id": 1, "point": [0, 0] } ], "steps": [] }"#,
            r#"{ "name": "t", "geometry": [ { "id": 1, "point": [0, 0] } ],
                "dimensions": [ { "id": 2, "type": "DCM_DISTANCE", "geometry": [1, 5] } ], "steps": [] }"#,
            r#"{ "name": "t", "geometry": [ { "id": 1, "point": [0, 0] } ],
                "dimensions": [ { "id": 2, "type": "NO_TYPE", "geometry": [1] } ], "steps": [] }"#,
        ];
        for text in bad {
            assert!(
                Model::from_scenario(&Scenario::from_json(text).unwrap()).is_err(),
                "{text}"
            );
        }
    }
}
