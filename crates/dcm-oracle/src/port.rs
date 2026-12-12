//! Play a scenario on the Rust port, and record the log in the form of the runner of the original.
//!
//! [`PortApp`] implements the eight callback traits of `dcm-frustum`. Each callback writes the entry that the C
//! callback of [`crate::frustum`] writes, with the same answers from the scenario model and the same pointer
//! numbers. A callback that the scenario does not register writes no entry and gives the default of the library,
//! because the original calls its default function for a field with no function.
//!
//! [`PortRunner`] plays the steps of the C runner on [`dcm_core::system::System`]: `add`, `add_all`, `fix`,
//! `set_option`, `set_option2`, `evaluate`, `re_evaluate`, `reset`, `undo_evaluation`, `dynamic_evaluate`, `status`,
//! `set_value`, `set_shape`, `snapshot`, `erase`, `value`, and `constraint_balance`. At the first step that the port
//! cannot do, the runner stops and gives the step and the cause. A panic of the port with the text "comes with task" is
//! such a cause.
//!
//! The port adds the variables, the equations, and their terms with `DCM_add_v`, `DCM_add_vd`, `DCM_add_vr`,
//! `DCM_add_e`, `DCM_add_v_to_e`, and `DCM_add_g_to_e`, as the C runner does. The port has no p nodes (task B.2): the
//! add of a p node records the call of the C runner and calls the stop function of the core. The port adds a linear or
//! a circular pattern with `DCM_add_pattern`, and a 2D pattern with `DCM_add_pattern_2d`. The port has no relative
//! transforms or copies (task B.4), and the add of each of them stops in the same way as the add of a p node.
//!
//! The step `call` of a stub of `dcm-capi` stops the run before the call, with the name of the function (refer to
//! [`crate::calls`]).
//!
//! [`PortApp`] changes its model with each `transform` and `set_radius` callback, as the C callbacks do. Thus a
//! `snapshot` gives the geometry of the application after the solves of the port.
//!
//! The port has no frustum table, because `System::new` gets the application. Thus the log of the port has no
//! `DCM_register_frustum_functions` call. [`without_registration`] removes that call and its return from a log of
//! the original.

use std::any::Any;
use std::cell::RefCell;
use std::collections::{HashMap, HashSet};
use std::ffi::CStr;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::rc::Rc;

use dcm_core::journal;
use dcm_core::manager::Resolutions;
use dcm_core::model::arena::Id;
use dcm_core::pgm::loops::HighLevelD;
use dcm_core::system::System;
use dcm_core::system::conic::ConicInput;
use dcm_core::system::curves::HelpDimension;
use dcm_core::system::delete::{d_handle, e_handle, g_handle, l_handle, p_handle, r_handle, v_handle};
use dcm_core::system::e_node::ENode;
use dcm_core::system::nodes::{DNode, GNode, RNode};
use dcm_core::system::p_node::PNode;
use dcm_core::system::queries::{Walk, Walked};
use dcm_core::system::spline::bits::{
    CP_G_NODES, CP_VECTORS, CP_WEIGHTS, INTERP_DURATIONS, INTERP_G_NODES, INTERP_PARAMETERS, INTERP_TYPES,
    INTERP_V_NODES, INTERP_VECTORS, KNOT_VECTOR,
};
use dcm_core::system::spline::{InterpInput, SplineInput};
use dcm_core::system::spline_replace::SplineInfo;
use dcm_frustum::app::{
    AppPtr, ConicUpdateAnswer, Control, DimensionRead, DirectedDistance, Ellipses, Equations, GeometryOutput,
    GeometryProperty, GeometryRead, HelpParameters, IDENTITY, Patterns, Resolution, StatusOutput, TaskSet, ValueOutput,
    VariableValues,
};
use dcm_types::enums::{
    BehaviourVersionResult, DNodeStatus, DType, DebugMessageType, FOutcome, GNodeStatus, GType, NodeType,
    Option as DcmOption, SatisfiedStatus, SolvingMode, UndoMode,
};
use dcm_types::ffi;
use dcm_types::handles::AnyNode;

use crate::curves::{EnquiryArrays, add_spline_args, choices, condition_enums, conic_args, spline_args, spline_values};

mod api_steps;
mod auto;
mod backdoors;
mod call_steps;
mod pgm_steps;

/// The control g nodes of the data of a spline, in their sequence.
type ControlNodes = Vec<Option<Id<GNode>>>;

/// The owned interpolation arrays of one spline step, for the borrowed [`InterpInput`] of the core.
struct InterpArrays {
    /// The g node of each condition
    g_nodes: ControlNodes,
    /// The two v nodes of each condition: `false` for the null pointers of the C runner
    v_nodes: Vec<bool>,
    /// The vector of each condition
    vectors: Vec<[f64; 2]>,
    /// The parameter of each condition, and then the end of the period if the spline has it
    parameters: Vec<f64>,
    /// The `DCM_bs_itype` of each condition
    types: Vec<i32>,
    /// The `DCM_bs_iduration` of each condition
    durations: Vec<i32>,
}

impl InterpArrays {
    /// Return the borrowed view of the arrays. The C runner gives no weights. O(1).
    fn input(&self) -> InterpInput<'_> {
        InterpInput {
            g_nodes: &self.g_nodes,
            v_nodes: &self.v_nodes,
            vectors: &self.vectors,
            parameters: &self.parameters,
            types: &self.types,
            weights: &[],
            durations: &self.durations,
        }
    }
}
use crate::frustum::{self, ellipse_radius_of};
use crate::loader::Error;
use crate::log::{Entry, F64, Log, Value};
use crate::model::{Model, Node, Parameter, Pattern, app_id, app_pointer};
use crate::runner::WALKS;
use crate::scenario::{
    ConicSpec, OUT_SENTINEL, PatternKind, Scenario, Shape, SplineSpec, Step, TaskOrder, VERSION_BUFFER, WALK_BUFFER,
};

mod parametric;

/// The name of the registration call of the original, which the port does not have.
pub const REGISTRATION: &str = "DCM_register_frustum_functions";

/// The label of the library in the header of a log of the port.
pub const PORT_LABEL: &str = "the Rust port (dcm-core)";

/// An object of the port that a log names with a pointer number: the system, a node, or a different pointer.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
enum PortPointer {
    /// The dimension system
    System,
    /// A geometry node
    G(Id<GNode>),
    /// A dimension node
    D(Id<DNode>),
    /// A radius node
    R(Id<RNode>),
    /// An equation node
    E(Id<ENode>),
    /// A variable (a g node of the core with the public type v node)
    V(Id<GNode>),
    /// A node handle of the callback `erased_node`
    Handle(AnyNode),
    /// An application pointer that is not a pointer of the model
    Other(usize),
    /// A p node
    P(Id<PNode>),
    /// A high-level PGM d node (a loop dimension)
    L(Id<HighLevelD>),
}

/// The changed state of the application: the model, the entries of the log, and the pointer numbers.
#[derive(Debug)]
struct PortState {
    /// The data of the application
    model: Model,
    /// The log, in sequence
    entries: Vec<Entry>,
    /// The number of each object, in the sequence of the first use
    pointers: HashMap<PortPointer, u32>,
    /// The number of the next new object
    next_pointer: u32,
    /// The node of each public handle that `erased_node` can give: each g, d, and r node with a number
    nodes: HashMap<AnyNode, PortPointer>,
    /// The handle of the active v node of each variable, by scenario id: the residual callback reads the values of
    /// these variables with the reader of the core, as the C runner does with `DCM_value` (refer to
    /// [`frustum::ValueReader`])
    variables: HashMap<u32, AnyNode>,
    /// The active g node of each conic, by scenario id: the answer of `conic_update` records the g node of the conic
    /// in its call of `DCM_update_conic`, as the C runner does (refer to `frustum::misc::ConicUpdater`)
    conics: HashMap<u32, Id<GNode>>,
    /// The loop d nodes and the g nodes of the run in the sequence of their ids, as the C runner gives them to the
    /// mock before each step (`sync_pgm`): slot 110 of the profile manager asks their transmit tags
    pgm_nodes: (Vec<Id<dcm_core::pgm::loops::HighLevelD>>, Vec<Id<GNode>>),
}

impl PortState {
    /// Return the log value of an object. A new object gets the next number, as in [`frustum`]. O(1).
    fn number(&mut self, object: PortPointer) -> Value {
        let handle = match object {
            PortPointer::G(g) => Some(g_handle(g)),
            PortPointer::D(d) => Some(d_handle(d)),
            PortPointer::R(r) => Some(r_handle(r)),
            PortPointer::E(e) => Some(e_handle(e)),
            PortPointer::V(v) => Some(v_handle(v)),
            PortPointer::P(p) => Some(p_handle(p)),
            PortPointer::L(h) => Some(l_handle(h)),
            _ => None,
        };
        if let Some(handle) = handle {
            self.nodes.insert(handle, object);
        }
        let next = &mut self.next_pointer;
        let number = *self.pointers.entry(object).or_insert_with(|| {
            let number = *next;
            *next = next.saturating_add(1);
            number
        });
        Value::Ptr(number)
    }

    /// Return the log value of the node of an `erased_node` callback, and forget its number, as the C callback does.
    ///
    /// The handle gives the node that has this number: the C runner records the same library pointer in the add and
    /// in `erased_node`. A handle of a node with no number gets a new number. O(1).
    fn erased(&mut self, node: AnyNode) -> Value {
        let object = self.nodes.remove(&node).unwrap_or(PortPointer::Handle(node));
        let value = self.number(object);
        self.nodes.remove(&node);
        self.pointers.remove(&object);
        value
    }

    /// Return the entries of the log and clear them.
    fn take_entries(&mut self) -> Vec<Entry> {
        std::mem::take(&mut self.entries)
    }

    /// Return the log value of an application pointer: null, the id of the model, or a number.
    fn pointer(&mut self, pointer: AppPtr) -> Value {
        if pointer.is_null() {
            return Value::Null;
        }
        match app_id(pointer.as_raw()) {
            Some(id) => Value::App(id),
            None => self.number(PortPointer::Other(pointer.addr())),
        }
    }
}

/// Return the id of an application pointer of the model, with the error text of [`frustum`].
fn app(pointer: AppPtr) -> Result<u32, String> {
    app_id(pointer.as_raw()).ok_or_else(|| {
        format!(
            "the pointer {:p} is not an application pointer of the model",
            pointer.as_raw()
        )
    })
}

/// What one callback records: the arguments, the values of the output pointers, and the return value.
type Record = (Vec<Value>, Vec<Value>, Option<Value>);

/// The application of the port: the callbacks of the C runner on the scenario model.
#[derive(Debug)]
pub struct PortApp {
    /// The changed state. The core calls the callbacks on one thread, thus a `RefCell` is sufficient. The runner
    /// keeps a second reference, thus the log stays available when the delete of the system panics.
    state: Rc<RefCell<PortState>>,
    /// The names of the registered callbacks
    registered: HashSet<String>,
    /// The journal pointers of the live nodes (refer to [`JournalPointers`])
    journal: RefCell<JournalPointers>,
}

/// The pointer that the journal of the port writes for each live node.
///
/// The original writes the heap address of a node, and a new node does not get the address of an erased node while
/// other allocations use that memory. The arena of the core gives the index of an erased node to the next new node,
/// thus a pointer from the index alone makes the two nodes one pointer in the journal. Each node thus gets a new
/// pointer at its first journal use, and loses it in `erased_node`. No pointer comes back in one session.
#[derive(Debug, Default)]
struct JournalPointers {
    /// The pointer of each live node that has one
    live: HashMap<AnyNode, usize>,
    /// The number of pointers given for each node type, in the sequence of the bits of the default
    given: [usize; 7],
}

impl JournalPointers {
    /// Return the pointer of a node, and give a new pointer to a node that has none. The bits 36 thru 38 hold the
    /// node type, the bits 4 thru 35 hold the number of the pointer in its node type, and the bits 41 thru 46 are
    /// set, as in the default of `Control::journal_node_pointer`. O(1).
    fn pointer(&mut self, node: AnyNode) -> usize {
        let kind = match node {
            AnyNode::G(_) => 0,
            AnyNode::D(_) => 1,
            AnyNode::R(_) => 2,
            AnyNode::E(_) => 3,
            AnyNode::V(_) => 4,
            AnyNode::P(_) => 5,
            AnyNode::L(_) => 6,
        };
        let given = &mut self.given;
        *self.live.entry(node).or_insert_with(|| {
            given[kind] += 1;
            0x7e00_0000_0000 | (kind << 36) | (given[kind] << 4)
        })
    }
}

impl PortApp {
    /// Make an application with the model of a scenario and the names of the registered callbacks.
    fn new(model: Model, registered: &[String]) -> Self {
        Self {
            state: Rc::new(RefCell::new(PortState {
                model,
                entries: Vec::new(),
                pointers: HashMap::new(),
                next_pointer: 0,
                nodes: HashMap::new(),
                variables: HashMap::new(),
                conics: HashMap::new(),
                pgm_nodes: (Vec::new(), Vec::new()),
            })),
            registered: registered.iter().cloned().collect(),
            journal: RefCell::new(JournalPointers::default()),
        }
    }

    /// Add an entry to the log.
    fn push(&self, entry: Entry) {
        self.state.borrow_mut().entries.push(entry);
    }

    /// Return the number of entries of the callback `name` in the log. A probe compares this number before and after
    /// a step of a solve. O(n) in the entries.
    #[must_use]
    pub fn callback_count(&self, name: &str) -> usize {
        self.state
            .borrow()
            .entries
            .iter()
            .filter(|entry| matches!(entry, Entry::Callback { name: n, .. } if n == name))
            .count()
    }

    /// Return the log value of an object of the port.
    fn number(&self, object: PortPointer) -> Value {
        self.state.borrow_mut().number(object)
    }

    /// Return the log value of an application pointer, as the C runner records a pointer that the library returns.
    fn app_value(&self, pointer: AppPtr) -> Value {
        self.state.borrow_mut().pointer(pointer)
    }

    /// Run the body of the callback `name` and record it, as the function `callback` of [`frustum`] does.
    ///
    /// If the scenario does not register the callback, the result is `default`, with no entry. If the body gives an
    /// error, the log gets an error entry, and the result is `fallback`.
    fn callback<R>(
        &self,
        name: &'static str,
        default: impl FnOnce() -> R,
        fallback: R,
        body: impl FnOnce(&mut PortState) -> Result<(Record, R), String>,
    ) -> R {
        if !self.registered.contains(name) {
            return default();
        }
        let mut state = self.state.borrow_mut();
        match body(&mut state) {
            Ok(((args, out, result), answer)) => {
                state.entries.push(Entry::Callback {
                    name: name.to_owned(),
                    args,
                    out,
                    result,
                });
                answer
            }
            Err(text) => {
                state.entries.push(Entry::Error {
                    context: name.to_owned(),
                    text,
                });
                fallback
            }
        }
    }

    /// The body of the callbacks that give one vector of a geometry: a point or a direction.
    fn vector(&self, name: &'static str, g: AppPtr, select: fn(&Shape) -> Option<[f64; 2]>) -> [f64; 2] {
        self.callback(
            name,
            || [0.0; 2],
            [0.0; 2],
            |state| {
                let id = app(g)?;
                let shape = state.model.shape(id)?;
                let vector =
                    select(shape).ok_or_else(|| format!("app#{id} is a {shape:?}, and {name} does not apply"))?;
                Ok(((vec![Value::App(id)], vec![Value::doubles(&vector)], None), vector))
            },
        )
    }

    /// The body of the optional queries that return an enum value: the answer of the scenario, or the answer of the
    /// profile, or the default, as the function `query` of [`frustum`] gives.
    fn query(&self, name: &'static str, enum_name: &str, default: i32, d: AppPtr) -> i32 {
        self.callback(
            name,
            || default,
            default,
            |state| {
                let node = state.pointer(d);
                let answer = match app_id(d.as_raw()).and_then(|id| state.model.answer(id, name)) {
                    Some(answer) => answer.resolve_int(enum_name).map_err(|error| error.to_string())?,
                    None => state.model.profile().answer(name).unwrap_or(default),
                };
                Ok(((vec![node], Vec::new(), Some(Value::Int(answer.into()))), answer))
            },
        )
    }

    /// The body of the callbacks with two integers and a pointer: the status changes.
    fn two_ints(&self, name: &'static str, first: i32, second: i32, pointer: AppPtr) {
        self.callback(
            name,
            || (),
            (),
            |state| {
                let node = state.pointer(pointer);
                Ok((
                    (
                        vec![Value::Int(first.into()), Value::Int(second.into()), node],
                        Vec::new(),
                        None,
                    ),
                    (),
                ))
            },
        );
    }

    /// The body of the callbacks with one integer and a pointer: the satisfied statuses.
    fn one_int(&self, name: &'static str, value: i32, pointer: AppPtr) {
        self.callback(
            name,
            || (),
            (),
            |state| {
                let node = state.pointer(pointer);
                Ok(((vec![Value::Int(value.into()), node], Vec::new(), None), ()))
            },
        );
    }

    /// The body of the callbacks with only a pointer.
    fn pointer_only(&self, name: &'static str, pointer: AppPtr) {
        self.callback(
            name,
            || (),
            (),
            |state| {
                let node = state.pointer(pointer);
                Ok(((vec![node], Vec::new(), None), ()))
            },
        );
    }
}

/// Return the log value of a text of the library.
fn text(value: &CStr) -> Value {
    Value::Text(value.to_string_lossy().into_owned())
}

impl GeometryRead for PortApp {
    fn g_identify(&self, g: AppPtr) -> GType {
        self.callback(
            "g_identify",
            || GType::Point,
            GType::Point,
            |state| {
                let id = app(g)?;
                let kind = match state.model.shape(id)? {
                    Shape::Point(_) => GType::Point,
                    Shape::Line { .. } => GType::Line,
                    Shape::Circle { .. } => GType::Circle,
                    Shape::Ellipse { .. } => GType::Ellipse,
                    Shape::Spline(_) => GType::Spline,
                    Shape::Parametric(_) => GType::Parametric,
                    Shape::Offset(_) => return Err(format!("app#{id} is an offset curve, which has no g_identify")),
                    Shape::Conic(_) => {
                        return Err(format!(
                            "app#{id} is a conic, which has no g_identify: DCM_g_type has no member 6"
                        ));
                    }
                    Shape::Set(set) => {
                        let value = set.kind.resolve_int("DCM_g_type").map_err(|error| error.to_string())?;
                        GType::try_from(ffi::DCM_g_type(value))
                            .map_err(|_| format!("app#{id} has the set type {value}, which is not a DCM_g_type"))?
                    }
                    Shape::Size(_) => GType::DistanceSize,
                };
                Ok((
                    (vec![Value::App(id)], Vec::new(), Some(Value::Int((kind as i32).into()))),
                    kind,
                ))
            },
        )
    }

    fn point_point(&self, g: AppPtr) -> [f64; 2] {
        self.vector("point_point", g, |shape| match shape {
            Shape::Point(p) => Some(*p),
            _ => None,
        })
    }

    fn line_point(&self, g: AppPtr) -> [f64; 2] {
        self.vector("line_point", g, |shape| match shape {
            Shape::Line { point, .. } => Some(*point),
            _ => None,
        })
    }

    fn line_direction(&self, g: AppPtr) -> [f64; 2] {
        self.vector("line_direction", g, |shape| match shape {
            Shape::Line { direction, .. } => Some(*direction),
            _ => None,
        })
    }

    fn circle_center(&self, g: AppPtr) -> [f64; 2] {
        self.vector("circle_center", g, |shape| match shape {
            Shape::Circle { center, .. } => Some(*center),
            _ => None,
        })
    }

    fn circle_radius(&self, g: AppPtr) -> f64 {
        self.callback(
            "circle_radius",
            || 0.0,
            0.0,
            |state| {
                let id = app(g)?;
                match state.model.shape(id)? {
                    Shape::Circle { radius, .. } => Ok((
                        (vec![Value::App(id)], Vec::new(), Some(Value::F64((*radius).into()))),
                        *radius,
                    )),
                    other => Err(format!("app#{id} is a {other:?}, not a circle")),
                }
            },
        )
    }
}

impl PortApp {
    /// The body of `g_transform_bias` and `v_transform_bias`: the C callback writes the weight 0 and gives 0
    /// (`DCM_TRANSFORM_BIAS_NONE`), as the default of the library.
    fn transform_bias(&self, name: &'static str, pointer: AppPtr) -> (ffi::DCM_transform_bias, f64) {
        let none = (ffi::DCM_transform_bias(0), 0.0);
        self.callback(
            name,
            || none,
            none,
            |state| {
                let node = state.pointer(pointer);
                Ok(((vec![node], vec![Value::doubles(&[0.0])], Some(Value::Int(0))), none))
            },
        )
    }

    /// The body of the callbacks that record a list of pointers and a constant result, with no output.
    fn constant(&self, name: &'static str, pointers: &[AppPtr], result: Option<i64>) {
        self.callback(
            name,
            || (),
            (),
            |state| {
                let args = pointers.iter().map(|&pointer| state.pointer(pointer)).collect();
                Ok(((args, Vec::new(), result.map(Value::Int)), ()))
            },
        );
    }

    /// The body of the output callbacks that record their first value and a list of pointers.
    fn update(&self, name: &'static str, first: Value, pointers: &[AppPtr]) {
        self.callback(
            name,
            || (),
            (),
            |state| {
                let mut args = vec![first];
                args.extend(pointers.iter().map(|&pointer| state.pointer(pointer)));
                Ok(((args, Vec::new(), None), ()))
            },
        );
    }
}

/// The nine values of the identity 3 by 3 matrix in row order.
const IDENTITY_VALUES: [f64; 9] = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];

/// Return a 3 by 3 matrix from its nine values in row order.
const fn rows(m: [f64; 9]) -> [[f64; 3]; 3] {
    [[m[0], m[1], m[2]], [m[3], m[4], m[5]], [m[6], m[7], m[8]]]
}

impl GeometryProperty for PortApp {
    fn g_transform_bias(&self, g: AppPtr) -> (ffi::DCM_transform_bias, f64) {
        self.transform_bias("g_transform_bias", g)
    }

    fn circle_allow_zero_radius(&self, g: AppPtr) -> ffi::DCM_allow_zero_radius {
        ffi::DCM_allow_zero_radius(self.query("circle_allow_zero_radius", "DCM_allow_zero_radius", 2, g))
    }

    fn circle_allow_inversion(&self, g: AppPtr) -> ffi::DCM_allow_circle_inversion {
        ffi::DCM_allow_circle_inversion(self.query("circle_allow_inversion", "DCM_allow_circle_inversion", 3, g))
    }

    fn v_transform_bias(&self, v: AppPtr) -> (ffi::DCM_transform_bias, f64) {
        self.transform_bias("v_transform_bias", v)
    }

    fn relative_transform_transform(&self, r: AppPtr) -> (ffi::DCM_relative_transform_transform_return, [[f64; 3]; 3]) {
        let identity = (ffi::DCM_relative_transform_transform_return(1), IDENTITY);
        // As the C callback: the matrix of the scenario with 0, or with the COMSOL profile the identity with 0, or no
        // matrix with 1.
        self.callback(
            "relative_transform_transform",
            || identity,
            identity,
            |state| {
                let id = app(r)?;
                let comsol = state.model.profile().is_comsol();
                let given = state.model.pattern(id)?.matrix;
                let args = vec![Value::App(id)];
                let Some(m) = given.or_else(|| comsol.then_some(IDENTITY_VALUES)) else {
                    return Ok(((args, Vec::new(), Some(Value::Int(1))), identity));
                };
                let specified = ffi::DCM_relative_transform_transform_return(0);
                Ok((
                    (args, vec![Value::doubles(&m)], Some(Value::Int(0))),
                    (specified, rows(m)),
                ))
            },
        )
    }

    fn copy_transform(&self, copy: AppPtr, original: AppPtr) -> [[f64; 3]; 3] {
        self.callback(
            "copy_transform",
            || IDENTITY,
            IDENTITY,
            |state| {
                let id = app(copy)?;
                let m = state.model.pattern(id)?.matrix.unwrap_or(IDENTITY_VALUES);
                let args = vec![Value::App(id), state.pointer(original)];
                Ok(((args, vec![Value::doubles(&m)], Some(Value::Int(0))), rows(m)))
            },
        )
    }

    /// As `misc::scaling_centre` of the test application: the answer of the scenario (`DCM_SCALING_CENTRE_ORIGIN` or
    /// `DCM_SCALING_CENTRE_DEFAULT`) with the null geometry, or `DCM_SCALING_CENTRE_DEFAULT` with no answer.
    fn scaling_centre(&self, set: AppPtr) -> (ffi::DCM_scaling_centre_return, AppPtr) {
        let default = (ffi::DCM_scaling_centre_return::DCM_SCALING_CENTRE_DEFAULT, AppPtr::NULL);
        self.callback(
            "scaling_centre",
            || default,
            default,
            |state| {
                let node = state.pointer(set);
                let answer = match app(set).ok().and_then(|id| state.model.answer(id, "scaling_centre")) {
                    Some(answer) => answer
                        .resolve_int("DCM_scaling_centre_return")
                        .map_err(|error| error.to_string())?,
                    None => default.0.0,
                };
                if answer == ffi::DCM_scaling_centre_return::DCM_SCALING_CENTRE_SPECIFIED.0 {
                    return Err(
                        "the test application gives no DCM_SCALING_CENTRE_SPECIFIED: it has no g node of a centre"
                            .to_owned(),
                    );
                }
                Ok((
                    (vec![node], vec![Value::Null], Some(Value::Int(answer.into()))),
                    (ffi::DCM_scaling_centre_return(answer), AppPtr::NULL),
                ))
            },
        )
    }

    /// As `misc::scale_direction` of the test application: the direction of the set of the scenario, or the zero
    /// vector, with `DCM_SCALING_DIRECTION_SPECIFIED`.
    fn scale_direction(&self, set: AppPtr) -> (ffi::DCM_scaling_direction_return, [f64; 2]) {
        let specified = ffi::DCM_scaling_direction_return::DCM_SCALING_DIRECTION_SPECIFIED;
        self.callback(
            "scale_direction",
            || (specified, [0.0; 2]),
            (specified, [0.0; 2]),
            |state| {
                let node = state.pointer(set);
                let direction = match app(set).ok().map(|id| state.model.shape(id)) {
                    Some(Ok(Shape::Set(spec))) => spec.direction.unwrap_or_default(),
                    _ => [0.0; 2],
                };
                Ok((
                    (
                        vec![node],
                        vec![Value::doubles(&direction)],
                        Some(Value::Int(specified.0.into())),
                    ),
                    (specified, direction),
                ))
            },
        )
    }

    /// As `misc::size_start_value` of the test application: the value of the size of the scenario.
    ///
    /// # Panics
    ///
    /// If the scenario does not register the callback, because the original has no default (task CB.V5).
    fn size_start_value(&self, g: AppPtr) -> f64 {
        const NAME: &str = "size_start_value";
        let unregistered = || -> f64 { panic!("the scenario does not register {NAME}, which has no default") };
        self.callback(NAME, unregistered, 0.0, |state| {
            let id = app(g)?;
            let Shape::Size(value) = *state.model.shape(id)? else {
                return Err(format!("app#{id} is not a size, and {NAME} does not apply"));
            };
            Ok((
                (vec![Value::App(id)], Vec::new(), Some(Value::F64(value.into()))),
                value,
            ))
        })
    }
}

impl DimensionRead for PortApp {
    fn dimension_type(&self, d: AppPtr) -> DType {
        self.callback(
            "dimension_type",
            || DType::Distance,
            DType::Distance,
            |state| {
                let id = app(d)?;
                let d_type = state.model.dimension(id)?.d_type;
                let kind = DType::try_from(ffi::DCM_d_type(d_type))
                    .map_err(|_| format!("the type {d_type} of app#{id} is not a DCM_d_type value of the port"))?;
                Ok((
                    (vec![Value::App(id)], Vec::new(), Some(Value::Int(d_type.into()))),
                    kind,
                ))
            },
        )
    }

    fn dimension_value(&self, d: AppPtr) -> f64 {
        self.callback(
            "dimension_value",
            || 0.0,
            0.0,
            |state| {
                let id = app(d)?;
                let value = state.model.dimension(id)?.value;
                Ok((
                    (vec![Value::App(id)], Vec::new(), Some(Value::F64(value.into()))),
                    value,
                ))
            },
        )
    }

    fn dimension_point(&self, d: AppPtr, g: AppPtr) -> Option<[f64; 2]> {
        self.callback(
            "dimension_point",
            || None,
            None,
            |state| {
                // As the C callback: `DCM_TRUE` and the point for a help point of the model, if not `DCM_FALSE`.
                let known = app(d)
                    .ok()
                    .zip(app(g).ok())
                    .and_then(|(d, g)| state.model.help_point(d, g));
                let args = vec![state.pointer(d), state.pointer(g)];
                Ok(match known {
                    Some(point) => ((args, vec![Value::doubles(&point)], Some(Value::Int(1))), Some(point)),
                    None => ((args, Vec::new(), Some(Value::Int(0))), None),
                })
            },
        )
    }

    fn directed_distance(&self, d: AppPtr) -> DirectedDistance {
        // As the C callback: a direction of the model gives `DCM_FIXED_DIRECTION` (1) and the direction.
        let not_directed = DirectedDistance::NOT_DIRECTED;
        self.callback(
            "directed_distance",
            || not_directed,
            not_directed,
            |state| {
                let direction = app_id(d.as_raw()).and_then(|id| state.model.dimension(id).ok()?.direction);
                let node = state.pointer(d);
                let Some(direction) = direction else {
                    let result = Some(Value::Int(not_directed.kind.0.into()));
                    return Ok(((vec![node], Vec::new(), result), not_directed));
                };
                let answer = DirectedDistance {
                    kind: ffi::DCM_directed_type(1),
                    direction,
                    line: AppPtr::NULL,
                };
                let out = vec![Value::doubles(&direction)];
                Ok(((vec![node], out, Some(Value::Int(1))), answer))
            },
        )
    }

    fn equal_distance_dimension_point(&self, d: AppPtr, g1: AppPtr, g2: AppPtr) -> Option<[f64; 2]> {
        self.constant("equal_distance_dimension_point", &[d, g1, g2], Some(0));
        None
    }

    fn winding_angle_start_value(&self, d: AppPtr) -> (i32, f64) {
        self.constant("winding_angle_start_value", &[d], Some(0));
        (0, 0.0)
    }

    fn dimension_parameters(&self, d: AppPtr) -> [f64; 2] {
        self.callback(
            "dimension_parameters",
            || [0.0; 2],
            [0.0; 2],
            |state| {
                let pair = app(d).map_or([0.0; 2], |id| state.model.parameters(id));
                let node = state.pointer(d);
                Ok(((vec![node], vec![Value::doubles(&pair)], None), pair))
            },
        )
    }

    fn equal_distance_dimension_parameter(
        &self,
        d: AppPtr,
        g1: AppPtr,
        g2: AppPtr,
    ) -> (ffi::DCM_equal_distance_parameter, f64) {
        let answer = (ffi::DCM_equal_distance_parameter(1), 0.0);
        self.callback(
            "equal_distance_dimension_parameter",
            || answer,
            answer,
            |state| {
                let args = vec![state.pointer(d), state.pointer(g1), state.pointer(g2)];
                Ok(((args, vec![Value::doubles(&[0.0])], Some(Value::Int(1))), answer))
            },
        )
    }

    fn ellipse_dimension_parameter(&self, d: AppPtr, g: AppPtr) -> (ffi::DCM_ellipse_parameter, f64) {
        let vector = (ffi::DCM_ellipse_parameter(1), 0.0);
        self.callback(
            "ellipse_dimension_parameter",
            || vector,
            vector,
            |state| {
                let value = model_help_parameter(&state.model, d, g);
                let args = vec![state.pointer(d), state.pointer(g)];
                Ok(match value {
                    Some(value) => (
                        (args, vec![Value::doubles(&[value])], Some(Value::Int(0))),
                        (ffi::DCM_ellipse_parameter(0), value),
                    ),
                    None => ((args, Vec::new(), Some(Value::Int(1))), vector),
                })
            },
        )
    }

    /// As `misc::equal_value_dimension_type` of the test application: the answer of the scenario, or an error entry and
    /// `DCM_DISTANCE` with no answer.
    ///
    /// # Panics
    ///
    /// If the scenario does not register the callback, because the original has no default (task CB.X4).
    fn equal_value_dimension_type(&self, d: AppPtr) -> ffi::DCM_d_type {
        const NAME: &str = "equal_value_dimension_type";
        let unregistered =
            || -> ffi::DCM_d_type { panic!("the scenario does not register {NAME}, which has no default") };
        self.callback(NAME, unregistered, ffi::DCM_d_type::DCM_DISTANCE, |state| {
            let id = app(d)?;
            let answer = state
                .model
                .answer(id, NAME)
                .ok_or_else(|| format!("the scenario gives no answer of {NAME} for app#{id}"))?
                .resolve_int("DCM_d_type")
                .map_err(|error| error.to_string())?;
            Ok((
                (vec![Value::App(id)], Vec::new(), Some(Value::Int(answer.into()))),
                ffi::DCM_d_type(answer),
            ))
        })
    }
}

impl Resolution for PortApp {
    fn dd_alignment(&self, d: AppPtr) -> ffi::DCM_alignment {
        ffi::DCM_alignment(self.query("dd_alignment", "DCM_alignment", 0, d))
    }

    fn dimension_alignment(&self, d: AppPtr) -> ffi::DCM_alignment {
        ffi::DCM_alignment(self.query("dimension_alignment", "DCM_alignment", 0, d))
    }

    fn symmetry_alignment(&self, d: AppPtr) -> ffi::DCM_sym_alignment {
        ffi::DCM_sym_alignment(self.query("symmetry_alignment", "DCM_sym_alignment", 0, d))
    }

    fn tangent_alignment(&self, d: AppPtr) -> ffi::DCM_tan_alignment {
        let free = ffi::DCM_tan_alignment::DCM_TAN_ALIGNMENT_FREE.0;
        ffi::DCM_tan_alignment(self.query("tangent_alignment", "DCM_tan_alignment", free, d))
    }

    fn normal_alignment(&self, d: AppPtr, g1: AppPtr, g2: AppPtr) -> ffi::DCM_norm_alignment {
        let free = ffi::DCM_norm_alignment::DCM_NORM_ALIGNMENT_FREE;
        self.callback(
            "normal_alignment",
            || free,
            free,
            |state| {
                let args = vec![state.pointer(d), state.pointer(g1), state.pointer(g2)];
                let answer = match app_id(d.as_raw()).and_then(|id| state.model.answer(id, "normal_alignment")) {
                    Some(answer) => ffi::DCM_norm_alignment(
                        answer
                            .resolve_int("DCM_norm_alignment")
                            .map_err(|error| error.to_string())?,
                    ),
                    None => free,
                };
                Ok(((args, Vec::new(), Some(Value::Int(answer.0.into()))), answer))
            },
        )
    }

    fn dimension_rigid(&self, d: AppPtr) -> ffi::DCM_d_rigidity {
        ffi::DCM_d_rigidity(self.query("dimension_rigid", "DCM_d_rigidity", 0, d))
    }

    fn dimension_half_space(
        &self,
        d: AppPtr,
        g1: AppPtr,
        g2: AppPtr,
        want: (bool, bool),
    ) -> (ffi::DCM_half_space, ffi::DCM_half_space) {
        let zero = (ffi::DCM_half_space(0), ffi::DCM_half_space(0));
        // The C callback does not write the outputs. It records the 0 that the library writes before the call, or
        // null for an output with no pointer.
        self.callback(
            "dimension_half_space",
            || zero,
            zero,
            |state| {
                let args = vec![state.pointer(d), state.pointer(g1), state.pointer(g2)];
                let out = |wanted: bool| if wanted { Value::Int(0) } else { Value::Null };
                Ok(((args, vec![out(want.0), out(want.1)], None), zero))
            },
        )
    }

    fn equal_derivative_alignment(&self, d: AppPtr) -> ffi::DCM_ed_alignment {
        let current = ffi::DCM_ed_alignment::DCM_ED_ALIGNMENT_CURRENT.0;
        ffi::DCM_ed_alignment(self.query("equal_derivative_alignment", "DCM_ed_alignment", current, d))
    }

    fn equal_distance_half_space(
        &self,
        d: AppPtr,
        g1: AppPtr,
        g2: AppPtr,
        want: (bool, bool),
    ) -> (ffi::DCM_half_space, ffi::DCM_half_space) {
        let zero = (ffi::DCM_half_space(0), ffi::DCM_half_space(0));
        // As `dimension_half_space`: the C callback records the 0 of the library, or null for an output with no pointer.
        self.callback(
            "equal_distance_half_space",
            || zero,
            zero,
            |state| {
                let args = vec![state.pointer(d), state.pointer(g1), state.pointer(g2)];
                let out = |wanted: bool| if wanted { Value::Int(0) } else { Value::Null };
                Ok(((args, vec![out(want.0), out(want.1)], None), zero))
            },
        )
    }

    fn resolve_zero_diamond(
        &self,
        g1: AppPtr,
        g2: AppPtr,
        g3: AppPtr,
        g4: AppPtr,
        diamond: ffi::DCM_diamond_type,
    ) -> ffi::DCM_diamond_type {
        let default = ffi::DCM_diamond_type::DCM_ZD_DEFAULT;
        self.callback(
            "resolve_zero_diamond",
            || default,
            default,
            |state| {
                let mut args: Vec<Value> = [g1, g2, g3, g4].iter().map(|&g| state.pointer(g)).collect();
                args.push(Value::Int(diamond.0.into()));
                let answer = match app_id(g1.as_raw()).and_then(|id| state.model.answer(id, "resolve_zero_diamond")) {
                    Some(answer) => ffi::DCM_diamond_type(
                        answer
                            .resolve_int("DCM_diamond_type")
                            .map_err(|error| error.to_string())?,
                    ),
                    None => default,
                };
                Ok(((args, Vec::new(), Some(Value::Int(answer.0.into()))), answer))
            },
        )
    }
}

impl GeometryOutput for PortApp {
    fn transform(&self, g: AppPtr, matrix: &[[f64; 3]; 3]) {
        self.callback(
            "transform",
            || (),
            (),
            |state| {
                let m: [f64; 9] = [
                    matrix[0][0],
                    matrix[0][1],
                    matrix[0][2],
                    matrix[1][0],
                    matrix[1][1],
                    matrix[1][2],
                    matrix[2][0],
                    matrix[2][1],
                    matrix[2][2],
                ];
                let id = app(g)?;
                state.model.apply_transform(id, &m)?;
                Ok(((vec![Value::doubles(&m), Value::App(id)], Vec::new(), None), ()))
            },
        );
    }

    fn set_radius(&self, g: AppPtr, radius: f64) {
        self.callback(
            "set_radius",
            || (),
            (),
            |state| {
                let id = app(g)?;
                match state.model.shape_mut(id)? {
                    Shape::Circle { radius: r, .. } => *r = radius,
                    other => return Err(format!("app#{id} is a {other:?}, and set_radius does not apply")),
                }
                Ok(((vec![Value::F64(radius.into()), Value::App(id)], Vec::new(), None), ()))
            },
        );
    }

    fn update_copy_transform(&self, copy: AppPtr, original: AppPtr, matrix: &[[f64; 3]; 3]) {
        self.callback(
            "update_copy_transform",
            || (),
            (),
            |state| {
                let args = vec![
                    state.pointer(copy),
                    state.pointer(original),
                    Value::doubles(matrix.as_flattened()),
                ];
                Ok(((args, Vec::new(), None), ()))
            },
        );
    }

    fn spline_changed(&self, g: AppPtr) {
        self.pointer_only("spline_changed", g);
    }

    fn spline_update(&self, g: AppPtr, mask: u32) {
        self.pointer_and_mask("spline_update", g, mask);
    }

    /// As `frustum::misc::conic_update` of the C runner: the record of the callback, and with one value of the
    /// scenario (the rho) the answer `DCM_update_conic` with `BEZIER_RHO`, between an entry `Call` and the entry
    /// `Return` of [`Self::conic_update_answered`]. Without a value, no answer.
    fn conic_update(&self, g: AppPtr, mask: u32) -> Option<ConicUpdateAnswer> {
        self.callback(
            "conic_update",
            || None,
            None,
            |state| {
                let record = (vec![state.pointer(g), Value::Int(mask.into())], Vec::new(), None);
                let Ok(id) = app(g) else {
                    return Ok((record, None));
                };
                match state.model.values(id, "conic_update") {
                    None => Ok((record, None)),
                    Some(&[rho]) => {
                        let node = *state
                            .conics
                            .get(&id)
                            .ok_or_else(|| format!("the conic app#{id} has no active g node"))?;
                        Ok((record, Some((node, rho))))
                    }
                    Some(other) => Err(format!(
                        "conic_update needs one value (the rho), and the scenario gives {other:?}"
                    )),
                }
            },
        )
        .map(|(node, rho)| {
            let mut state = self.state.borrow_mut();
            let args = vec![
                state.number(PortPointer::G(node)),
                Value::Int(crate::curves::BEZIER_RHO.into()),
                Value::doubles(&[rho]),
            ];
            state.entries.push(Entry::Call {
                name: "DCM_update_conic".to_owned(),
                args,
            });
            ConicUpdateAnswer {
                mask: crate::curves::BEZIER_RHO,
                rho,
            }
        })
    }

    fn conic_update_answered(&self, _g: AppPtr, status: i32, bad_mask: u32) {
        self.state.borrow_mut().entries.push(Entry::Return {
            name: "DCM_update_conic".to_owned(),
            out: vec![Value::Int(bad_mask.into())],
            result: Some(Value::Int(status.into())),
        });
    }

    fn conic_changed(&self, g: AppPtr) {
        self.pointer_only("conic_changed", g);
    }

    fn scale_transform(&self, value: f64, g: AppPtr) {
        self.callback(
            "scale_transform",
            || (),
            (),
            |state| {
                let node = state.pointer(g);
                Ok(((vec![Value::F64(value.into()), node], Vec::new(), None), ()))
            },
        );
    }

    fn bi_scale_transform(&self, value1: f64, value2: f64, g: AppPtr) {
        self.callback(
            "bi_scale_transform",
            || (),
            (),
            |state| {
                let args = vec![Value::F64(value1.into()), Value::F64(value2.into()), state.pointer(g)];
                Ok(((args, Vec::new(), None), ()))
            },
        );
    }

    fn size_transform(&self, g: AppPtr, value: f64) {
        self.callback(
            "size_transform",
            || (),
            (),
            |state| {
                let node = state.pointer(g);
                // As the C callback: the value is the change of a size of the model.
                if let Some(id) = app(g).ok()
                    && let Ok(Shape::Size(size)) = state.model.shape_mut(id)
                {
                    *size += value;
                }
                Ok(((vec![node, Value::F64(value.into())], Vec::new(), None), ()))
            },
        );
    }
}

impl PortApp {
    /// The body of the callbacks with an application pointer and a mask: `spline_update` and `conic_update`, as
    /// `misc::spline_update` of the test application records them.
    fn pointer_and_mask(&self, name: &'static str, g: AppPtr, mask: u32) {
        self.callback(
            name,
            || (),
            (),
            |state| {
                let node = state.pointer(g);
                Ok(((vec![node, Value::Int(mask.into())], Vec::new(), None), ()))
            },
        );
    }
}

impl PortApp {
    /// The body of `ellipse_major_radius` and `ellipse_minor_radius`, as the C callback: the radius of the ellipse, or
    /// an error and 0 for a geometry that is not an ellipse.
    fn ellipse_radius(&self, name: &'static str, major: bool, g: AppPtr) -> f64 {
        self.callback(
            name,
            || 0.0,
            0.0,
            |state| {
                let id = app(g)?;
                let shape = state.model.shape(id)?;
                let radius = ellipse_radius_of(shape, major)
                    .ok_or_else(|| format!("app#{id} is a {shape:?}, and {name} does not apply"))?;
                Ok((
                    (vec![Value::App(id)], Vec::new(), Some(Value::F64(radius.into()))),
                    radius,
                ))
            },
        )
    }

    /// The body of `set_major_radius` and `set_minor_radius`, as the C callback: record the radius and write it into
    /// the ellipse of the model.
    fn set_ellipse_radius(&self, name: &'static str, major: bool, g: AppPtr, radius: f64) {
        self.callback(
            name,
            || (),
            (),
            |state| {
                let id = app(g)?;
                state.model.set_ellipse_radius(id, major, radius)?;
                Ok(((vec![Value::F64(radius.into()), Value::App(id)], Vec::new(), None), ()))
            },
        );
    }
}

impl Ellipses for PortApp {
    fn ellipse_center(&self, g: AppPtr) -> [f64; 2] {
        self.vector("ellipse_center", g, |shape| match shape {
            Shape::Ellipse { center, .. } => Some(*center),
            _ => None,
        })
    }

    fn ellipse_direction(&self, g: AppPtr) -> [f64; 2] {
        self.vector("ellipse_direction", g, |shape| match shape {
            Shape::Ellipse { direction, .. } => Some(*direction),
            _ => None,
        })
    }

    fn ellipse_major_radius(&self, g: AppPtr) -> f64 {
        self.ellipse_radius("ellipse_major_radius", true, g)
    }

    fn ellipse_minor_radius(&self, g: AppPtr) -> f64 {
        self.ellipse_radius("ellipse_minor_radius", false, g)
    }

    fn set_major_radius(&self, g: AppPtr, radius: f64) {
        self.set_ellipse_radius("set_major_radius", true, g, radius);
    }

    fn set_minor_radius(&self, g: AppPtr, radius: f64) {
        self.set_ellipse_radius("set_minor_radius", false, g, radius);
    }
}

/// Return the help parameter of the model for the application pointers `d` and `g`, or `None`.
fn model_help_parameter(model: &Model, d: AppPtr, g: AppPtr) -> Option<f64> {
    model.help_parameter(app(d).ok()?, app(g).ok()?)
}

impl HelpParameters for PortApp {
    fn dimension_parameter(&self, d: AppPtr, g: AppPtr) -> f64 {
        self.callback(
            "dimension_parameter",
            || 0.0,
            0.0,
            |state| {
                let value = model_help_parameter(&state.model, d, g).unwrap_or(0.0);
                let args = vec![state.pointer(d), state.pointer(g)];
                Ok(((args, Vec::new(), Some(Value::F64(value.into()))), value))
            },
        )
    }

    fn dimension_point_update(&self, d: AppPtr, g: AppPtr, point: [f64; 2]) {
        // As the C callback: the model changes a help point that it has, and it keeps no new point.
        self.callback(
            "dimension_point_update",
            || (),
            (),
            |state| {
                if let (Ok(d), Ok(g)) = (app(d), app(g)) {
                    state.model.update_help_point(d, g, point);
                }
                let args = vec![Value::doubles(&point), state.pointer(d), state.pointer(g)];
                Ok(((args, Vec::new(), None), ()))
            },
        );
    }

    fn dimension_parameter_update(&self, value: f64, d: AppPtr, g: AppPtr) {
        self.callback(
            "dimension_parameter_update",
            || (),
            (),
            |state| {
                if let (Ok(d), Ok(g)) = (app(d), app(g)) {
                    state.model.set_help_parameter(d, g, value)?;
                }
                let args = vec![Value::F64(value.into()), state.pointer(d), state.pointer(g)];
                Ok(((args, Vec::new(), None), ()))
            },
        );
    }
}

impl ValueOutput for PortApp {
    fn equal_distance_dimension_point_update(&self, d: AppPtr, g1: AppPtr, g2: AppPtr, point: [f64; 2]) {
        self.update(
            "equal_distance_dimension_point_update",
            Value::doubles(&point),
            &[d, g1, g2],
        );
    }

    fn dimension_parameters_update(&self, d: AppPtr, values: [f64; 2]) {
        self.callback(
            "dimension_parameters_update",
            || (),
            (),
            |state| {
                if let Ok(id) = app(d) {
                    state.model.set_parameters(id, values)?;
                }
                let args = vec![state.pointer(d), Value::doubles(&values)];
                Ok(((args, Vec::new(), None), ()))
            },
        );
    }

    fn equal_distance_dimension_parameter_update(&self, value: f64, d: AppPtr, g1: AppPtr, g2: AppPtr) {
        self.update(
            "equal_distance_dimension_parameter_update",
            Value::F64(value.into()),
            &[d, g1, g2],
        );
    }

    fn winding_angle_new_value(&self, value: f64, d: AppPtr) {
        self.callback(
            "winding_angle_new_value",
            || (),
            (),
            |state| {
                let node = state.pointer(d);
                Ok(((vec![Value::F64(value.into()), node], Vec::new(), None), ()))
            },
        );
    }
}

impl StatusOutput for PortApp {
    fn g_status(&self, old: GNodeStatus, new: GNodeStatus, g: AppPtr) {
        self.two_ints("g_status", old as i32, new as i32, g);
    }

    fn new_underdefined_status(&self, old: i32, new: i32, g: AppPtr) {
        self.two_ints("new_underdefined_status", old, new, g);
    }

    fn v_status(&self, old: GNodeStatus, new: GNodeStatus, v: AppPtr) {
        self.two_ints("v_status", old as i32, new as i32, v);
    }

    fn p_status(&self, old: GNodeStatus, new: GNodeStatus, p: AppPtr) {
        self.two_ints("p_status", old as i32, new as i32, p);
    }

    fn d_status(&self, old: DNodeStatus, new: DNodeStatus, d: AppPtr) {
        self.two_ints("d_status", old as i32, new as i32, d);
    }

    fn e_status(&self, old: DNodeStatus, new: DNodeStatus, e: AppPtr) {
        self.two_ints("e_status", old as i32, new as i32, e);
    }

    fn d_satisfied_status(&self, status: SatisfiedStatus, d: AppPtr) {
        self.one_int("d_satisfied_status", status as i32, d);
    }

    fn r_satisfied_status(&self, status: SatisfiedStatus, r: AppPtr) {
        self.one_int("r_satisfied_status", status as i32, r);
    }

    fn e_satisfied_status(&self, status: SatisfiedStatus, e: AppPtr) {
        self.one_int("e_satisfied_status", status as i32, e);
    }

    fn circle_inverted(&self, g: AppPtr) {
        self.pointer_only("circle_inverted", g);
    }

    fn circle_just_inverted(&self, g: AppPtr) {
        self.pointer_only("circle_just_inverted", g);
    }

    fn spline_status(&self, g: AppPtr) {
        self.pointer_only("spline_status", g);
    }
}

/// Return the coefficient of a term among the three pointers of `equation_coefficient_value`, as the function
/// `coefficient` of [`frustum`] does: the first term of the model among the pointers, or the first term of an equation
/// among the pointers whose node is among the pointers. O(n) in the terms of the equation.
fn coefficient(model: &Model, pointers: [AppPtr; 3]) -> Result<f64, String> {
    let ids: Vec<u32> = pointers.iter().filter_map(|pointer| app_id(pointer.as_raw())).collect();
    if let Some(term) = ids.iter().find_map(|&id| model.term(id).ok()) {
        return Ok(term.coefficient);
    }
    for &id in &ids {
        if let Ok(equation) = model.equation(id) {
            for &term_id in &equation.terms {
                let term = model.term(term_id)?;
                if ids.contains(&term.node) {
                    return Ok(term.coefficient);
                }
            }
        }
    }
    Err(format!("the pointers {ids:?} give no term of the model"))
}

impl Equations for PortApp {
    fn variable_start_value(&self, v: AppPtr) -> f64 {
        self.callback(
            "variable_start_value",
            || 0.0,
            0.0,
            |state| {
                let id = app(v)?;
                let value = state.model.variable_mut(id)?.value;
                Ok((
                    (vec![Value::App(id)], Vec::new(), Some(Value::F64(value.into()))),
                    value,
                ))
            },
        )
    }

    fn variable_new_value(&self, value: f64, v: AppPtr) {
        self.callback(
            "variable_new_value",
            || (),
            (),
            |state| {
                let id = app(v)?;
                state.model.variable_mut(id)?.value = value;
                Ok(((vec![Value::F64(value.into()), Value::App(id)], Vec::new(), None), ()))
            },
        );
    }

    fn equation_type(&self, e: AppPtr) -> ffi::DCM_e_type {
        let linear = ffi::DCM_e_type::DCM_LINEAR_EQUATION;
        self.callback(
            "equation_type",
            || linear,
            linear,
            |state| {
                let id = app(e)?;
                let kind = state.model.equation(id)?.e_type;
                Ok((
                    (vec![Value::App(id)], Vec::new(), Some(Value::Int(kind.into()))),
                    ffi::DCM_e_type(kind),
                ))
            },
        )
    }

    fn equation_constant_value(&self, e: AppPtr) -> f64 {
        self.callback(
            "equation_constant_value",
            || 0.0,
            0.0,
            |state| {
                let id = app(e)?;
                let constant = state.model.equation(id)?.constant;
                Ok((
                    (vec![Value::App(id)], Vec::new(), Some(Value::F64(constant.into()))),
                    constant,
                ))
            },
        )
    }

    fn equation_coefficient_value(&self, e: AppPtr, v: AppPtr, c: AppPtr) -> f64 {
        self.callback(
            "equation_coefficient_value",
            || 0.0,
            0.0,
            |state| {
                let args = vec![state.pointer(e), state.pointer(v), state.pointer(c)];
                let value = coefficient(&state.model, [e, v, c])?;
                Ok(((args, Vec::new(), Some(Value::F64(value.into()))), value))
            },
        )
    }

    /// The residual r = k + Σ c·x of the model, as `equation_residual` of [`frustum`] does. The value x of a variable
    /// comes from the reader of the core, as the C runner reads it with `DCM_value`.
    fn equation_residual(&self, e: AppPtr, values: &dyn VariableValues) -> (ffi::DCM_equation_status, f64) {
        let fail = (ffi::DCM_equation_status::DCM_EQUATION_FAIL, 0.0);
        self.callback(
            "equation_residual",
            || fail,
            fail,
            |state| {
                let id = app(e)?;
                let variables = &state.variables;
                let read = |v: u32| match variables.get(&v) {
                    Some(AnyNode::V(handle)) => values.value(*handle),
                    _ => None,
                };
                let residual = state.model.residual(id, read)?;
                let ok = ffi::DCM_equation_status::DCM_EQUATION_OK;
                Ok((
                    (
                        vec![Value::App(id)],
                        vec![Value::doubles(&[residual])],
                        Some(Value::Int(ok.0.into())),
                    ),
                    (ok, residual),
                ))
            },
        )
    }

    /// The coefficient of the term of the three pointers, as `equation_derivative_value` of [`frustum`] does. The
    /// default of the library gives `DCM_EQUATION_FAIL`.
    fn equation_derivative_value(&self, e: AppPtr, v: AppPtr, c: AppPtr) -> (ffi::DCM_equation_status, f64) {
        let fail = (ffi::DCM_equation_status::DCM_EQUATION_FAIL, 0.0);
        self.callback(
            "equation_derivative_value",
            || fail,
            fail,
            |state| {
                let args = vec![state.pointer(e), state.pointer(v), state.pointer(c)];
                let value = coefficient(&state.model, [e, v, c])?;
                let ok = ffi::DCM_equation_status::DCM_EQUATION_OK;
                Ok((
                    (args, vec![Value::doubles(&[value])], Some(Value::Int(ok.0.into()))),
                    (ok, value),
                ))
            },
        )
    }

    fn variable_dist_start_sign(&self, v: AppPtr) -> ffi::DCM_var_dist_sign {
        let keep = ffi::DCM_var_dist_sign::DCM_VDIST_KEEP.0;
        ffi::DCM_var_dist_sign(self.query("variable_dist_start_sign", "DCM_var_dist_sign", keep, v))
    }

    fn variable_angle_value(&self, v: AppPtr) -> (ffi::DCM_variable_angle_return, f64) {
        let keep = (ffi::DCM_variable_angle_return::DCM_VARIABLE_ANGLE_KEEP, 0.0);
        self.callback(
            "variable_angle_value",
            || keep,
            keep,
            |state| {
                let node = state.pointer(v);
                match app_id(v.as_raw()).and_then(|id| state.model.values(id, "variable_angle_value")) {
                    Some(&[angle]) => {
                        let answer = ffi::DCM_variable_angle_return::DCM_VARIABLE_ANGLE_VALUE;
                        let result = Some(Value::Int(answer.0.into()));
                        Ok(((vec![node], vec![Value::doubles(&[angle])], result), (answer, angle)))
                    }
                    Some(other) => Err(format!(
                        "variable_angle_value needs one value, and the scenario gives {other:?}"
                    )),
                    None => Ok(((vec![node], Vec::new(), Some(Value::Int(keep.0.0.into()))), keep)),
                }
            },
        )
    }

    fn equation_p_node_derivative_value(&self, e: AppPtr, p: AppPtr, c: AppPtr) -> (ffi::DCM_equation_status, f64) {
        let fail = (ffi::DCM_equation_status::DCM_EQUATION_FAIL, 0.0);
        self.callback(
            "equation_p_node_derivative_value",
            || fail,
            fail,
            |state| {
                let args = vec![state.pointer(e), state.pointer(p), state.pointer(c)];
                let value = coefficient(&state.model, [e, p, c])?;
                let ok = ffi::DCM_equation_status::DCM_EQUATION_OK;
                Ok((
                    (args, vec![Value::doubles(&[value])], Some(Value::Int(ok.0.into()))),
                    (ok, value),
                ))
            },
        )
    }

    fn inequality_minimum(&self, e: AppPtr, value: &mut f64) -> i32 {
        self.bound("inequality_minimum", e, value)
    }

    fn inequality_maximum(&self, e: AppPtr, value: &mut f64) -> i32 {
        self.bound("inequality_maximum", e, value)
    }
}

impl PortApp {
    /// The body of `inequality_minimum` and `inequality_maximum`, as `misc::bound` of the test application: the bound
    /// of the scenario goes into `value` with the result 1, and a scenario with no bound gives the result 0
    /// (`DCM_FALSE`) and does not write `value`.
    ///
    /// # Panics
    ///
    /// If the scenario does not register the callback, because the original has no default and calls the null field.
    fn bound(&self, name: &'static str, e: AppPtr, value: &mut f64) -> i32 {
        let unregistered = || -> Option<f64> { panic!("the scenario does not register {name}, which has no default") };
        let bound = self.callback(name, unregistered, None, |state| {
            let id = app(e)?;
            match state.model.values(id, name) {
                Some(&[value]) => Ok((
                    (
                        vec![Value::App(id)],
                        vec![Value::doubles(&[value])],
                        Some(Value::Int(1)),
                    ),
                    Some(value),
                )),
                Some(other) => Err(format!("{name} needs one value, and the scenario gives {other:?}")),
                None => Ok(((vec![Value::App(id)], Vec::new(), Some(Value::Int(0))), None)),
            }
        });
        match bound {
            Some(bound) => {
                *value = bound;
                1
            }
            None => 0,
        }
    }
}

/// Return the `N` multipliers of the patterned dimension `d` between `g1` and `g2`, as `multipliers` of [`frustum`]
/// does: the values of the scenario for the sequence of the first two geometries, and their negative values for the
/// opposite sequence. O(1).
fn multipliers<const N: usize>(model: &Model, d: u32, g1: u32, g2: u32) -> Result<[i32; N], String> {
    let dimension = model.dimension(d)?;
    let values: [i32; N] = dimension.multipliers.as_slice().try_into().map_err(|_| {
        format!(
            "app#{d} has {} multipliers, and the callback needs {N}. Give them in the field multipliers",
            dimension.multipliers.len()
        )
    })?;
    match dimension.geometry.as_slice() {
        [first, second, ..] if (*first, *second) == (g1, g2) => Ok(values),
        [first, second, ..] if (*first, *second) == (g2, g1) => Ok(values.map(|m| -m)),
        _ => Err(format!("app#{d} is not a dimension between app#{g1} and app#{g2}")),
    }
}

/// The body of `pattern_start_value` and `pattern_2d_start_value`, as `start_values` of [`frustum`]: the `N` start
/// values of the scenario and the code 1, or the values 0.0 and the code 0 for a pattern with no start value. O(1).
fn start_values<const N: usize>(model: &Model, name: &str, pattern: AppPtr) -> Result<(Record, i32, [f64; N]), String> {
    let id = app(pattern)?;
    let start = &model.pattern(id)?.start;
    let args = vec![Value::App(id)];
    if start.is_empty() {
        return Ok(((args, Vec::new(), Some(Value::Int(0))), 0, [0.0; N]));
    }
    let start: [f64; N] = start
        .as_slice()
        .try_into()
        .map_err(|_| format!("app#{id} has {} start values, and {name} needs {N}", start.len()))?;
    Ok(((args, vec![Value::doubles(&start)], Some(Value::Int(1))), 1, start))
}

impl Patterns for PortApp {
    fn pattern_multiplier(&self, d: AppPtr, g1: AppPtr, g2: AppPtr) -> i32 {
        self.callback(
            "pattern_multiplier",
            || 0,
            0,
            |state| {
                let (d, g1, g2) = (app(d)?, app(g1)?, app(g2)?);
                let [m] = multipliers::<1>(&state.model, d, g1, g2)?;
                let args = vec![Value::App(d), Value::App(g1), Value::App(g2)];
                Ok(((args, Vec::new(), Some(Value::Int(m.into()))), m))
            },
        )
    }

    fn pattern_2d_multipliers(&self, d: AppPtr, g1: AppPtr, g2: AppPtr) -> (i32, i32) {
        self.callback(
            "pattern_2d_multipliers",
            || (0, 0),
            (0, 0),
            |state| {
                let (d, g1, g2) = (app(d)?, app(g1)?, app(g2)?);
                let [first, second] = multipliers::<2>(&state.model, d, g1, g2)?;
                let args = vec![Value::App(d), Value::App(g1), Value::App(g2)];
                let out = vec![Value::Int(first.into()), Value::Int(second.into())];
                Ok(((args, out, None), (first, second)))
            },
        )
    }

    fn pattern_start_value(&self, pattern: AppPtr) -> (ffi::DCM_pattern_start_value_return, f64) {
        let default = (ffi::DCM_pattern_start_value_return(0), 0.0);
        self.callback(
            "pattern_start_value",
            || default,
            default,
            |state| {
                let (record, code, [value]) = start_values::<1>(&state.model, "pattern_start_value", pattern)?;
                Ok((record, (ffi::DCM_pattern_start_value_return(code), value)))
            },
        )
    }

    fn pattern_2d_start_value(&self, pattern: AppPtr) -> (ffi::DCM_pattern_start_value_return, f64, f64) {
        let default = (ffi::DCM_pattern_start_value_return(0), 0.0, 0.0);
        self.callback(
            "pattern_2d_start_value",
            || default,
            default,
            |state| {
                let (record, code, [v1, v2]) = start_values::<2>(&state.model, "pattern_2d_start_value", pattern)?;
                Ok((record, (ffi::DCM_pattern_start_value_return(code), v1, v2)))
            },
        )
    }

    fn pattern_value_update(&self, pattern: AppPtr, value: f64) {
        self.callback(
            "pattern_value_update",
            || (),
            (),
            |state| {
                let node = state.pointer(pattern);
                Ok(((vec![node, Value::F64(value.into())], Vec::new(), None), ()))
            },
        );
    }

    fn pattern_2d_value_update(&self, pattern: AppPtr, value1: f64, value2: f64) {
        self.callback(
            "pattern_2d_value_update",
            || (),
            (),
            |state| {
                let node = state.pointer(pattern);
                let args = vec![node, Value::F64(value1.into()), Value::F64(value2.into())];
                Ok(((args, Vec::new(), None), ()))
            },
        );
    }

    fn circular_pattern_alignment(&self, pattern: AppPtr) -> ffi::DCM_circ_patt_alignment {
        ffi::DCM_circ_patt_alignment(self.query("circular_pattern_alignment", "DCM_circ_patt_alignment", 0, pattern))
    }
}

impl Control for PortApp {
    /// Return 1 for a callback that the scenario registers, as a function address that is not null, and 0 for the
    /// others. O(1).
    fn registered_function(&self, field: &str) -> usize {
        usize::from(self.registered.contains(field))
    }

    /// Return the pointer of the node in the journal pointers of the application: unique for the life of the session,
    /// as the heap addresses of the original. O(1).
    fn journal_node_pointer(&self, node: AnyNode) -> usize {
        self.journal.borrow_mut().pointer(node)
    }

    fn abort_dcm(&self, ds: AppPtr) -> bool {
        self.callback(
            "abort_dcm",
            || false,
            false,
            |state| {
                let system = state.pointer(ds);
                Ok(((vec![system], Vec::new(), Some(Value::Int(0))), false))
            },
        )
    }

    fn abort(&self) -> bool {
        self.callback(
            "abort",
            || false,
            false,
            |_| Ok(((Vec::new(), Vec::new(), Some(Value::Int(0))), false)),
        )
    }

    fn erased_node(&self, kind: NodeType, node: AnyNode, app: AppPtr) {
        // The adapter writes the journal lines with the pointer that it read before this call.
        self.journal.borrow_mut().live.remove(&node);
        self.callback(
            "erased_node",
            || (),
            (),
            |state| {
                let first = state.erased(node);
                let second = state.pointer(app);
                Ok((
                    (vec![Value::Int((kind as i32).into()), first, second], Vec::new(), None),
                    (),
                ))
            },
        );
    }

    /// As `misc::run_multiple_tasks` of the test application: the entry first, then an entry `Call` and an entry
    /// `Return` of `DCM_run_single_task` around each task, in the order of the scenario. Without the registration, the
    /// default `singlethread_run_multiple_tasks` (0x5410e0) runs no task.
    fn run_multiple_tasks(&self, ds: AppPtr, tasks: &dyn TaskSet) -> FOutcome {
        let not_registered = || (FOutcome::NotRegistered, TaskOrder::NotImplemented);
        let count = tasks.count();
        let (outcome, order) = self.callback(
            "run_multiple_tasks",
            not_registered,
            (FOutcome::Error, TaskOrder::NotImplemented),
            |state| {
                let order = state.model.task_order();
                let outcome = match order {
                    TaskOrder::Forward | TaskOrder::Reverse => FOutcome::Ok,
                    TaskOrder::NotImplemented => FOutcome::NotImplemented,
                };
                let args = vec![state.pointer(ds), Value::Int(i64::try_from(count).unwrap_or(i64::MAX))];
                Ok((
                    (args, Vec::new(), Some(Value::Int((outcome as i32).into()))),
                    (outcome, order),
                ))
            },
        );
        // The C callback gets the count as an `int`.
        let n = i32::try_from(count).unwrap_or(i32::MAX);
        let indices: Vec<i32> = match order {
            TaskOrder::Forward => (0..n).collect(),
            TaskOrder::Reverse => (0..n).rev().collect(),
            TaskOrder::NotImplemented => Vec::new(),
        };
        for index in indices {
            self.push(Entry::Call {
                name: "DCM_run_single_task".to_owned(),
                args: vec![Value::Int(index.into())],
            });
            let result = tasks.run(index);
            self.push(Entry::Return {
                name: "DCM_run_single_task".to_owned(),
                out: Vec::new(),
                result: Some(Value::Int((result as i32).into())),
            });
        }
        outcome
    }

    fn integration_debug_message(&self, ds: AppPtr, kind: DebugMessageType, text1: &CStr, text2: &CStr) {
        self.callback(
            "integration_debug_message",
            || (),
            (),
            |state| {
                let system = state.pointer(ds);
                Ok((
                    (
                        vec![system, Value::Int((kind as i32).into()), text(text1), text(text2)],
                        Vec::new(),
                        None,
                    ),
                    (),
                ))
            },
        );
    }

    fn debug_message(&self, kind: DebugMessageType, text1: &CStr, text2: &CStr) {
        self.callback(
            "debug_message",
            || (),
            (),
            |_| {
                Ok((
                    (
                        vec![Value::Int((kind as i32).into()), text(text1), text(text2)],
                        Vec::new(),
                        None,
                    ),
                    (),
                ))
            },
        );
    }
}

/// The step at which a run of the port stopped, and the cause.
#[derive(Clone, PartialEq, Debug)]
pub struct Stop {
    /// The index of the step in the scenario
    pub index: usize,
    /// The name of the step, for example `re_evaluate`
    pub op: &'static str,
    /// Why the port cannot do the step
    pub cause: String,
}

/// The result of a run on the port: the log, and the step at which the run stopped.
#[derive(Clone, PartialEq, Debug)]
pub struct PortRun {
    /// The log of the steps that the port did
    pub log: Log,
    /// The first step that the port could not do, or `None` if it did all steps
    pub stop: Option<Stop>,
    /// The text of the journal file of each `journal` step, in the sequence of the steps
    pub journals: Vec<String>,
}

/// Return the name of a step, as the scenario file writes it.
#[must_use]
pub const fn op_name(step: &Step) -> &'static str {
    match step {
        Step::Add { .. } => "add",
        Step::AddAll => "add_all",
        Step::Fix { .. } => "fix",
        Step::Value { .. } => "value",
        Step::Erase { .. } => "erase",
        Step::SetOption { .. } => "set_option",
        Step::SetOption2 { .. } => "set_option2",
        Step::Evaluate => "evaluate",
        Step::ReEvaluate { .. } => "re_evaluate",
        Step::Reset { .. } => "reset",
        Step::UndoEvaluation { .. } => "undo_evaluation",
        Step::DynamicEvaluate { .. } => "dynamic_evaluate",
        Step::Status { .. } => "status",
        Step::SetValue { .. } => "set_value",
        Step::SetShape { .. } => "set_shape",
        Step::Snapshot => "snapshot",
        Step::ConstraintBalance => "constraint_balance",
        Step::HelpParameter { .. } => "help_parameter",
        Step::HelpParameters { .. } => "help_parameters",
        Step::SplineEvaluator { .. } => "spline_evaluator",
        Step::EnquireSpline { .. } => "enquire_spline",
        Step::ApplicationPointer { .. } => "application_pointer",
        Step::ChangePointer { .. } => "change_pointer",
        Step::LastEvaluationType { .. } => "last_evaluation_type",
        Step::GetVersion => "get_version",
        Step::BehaviourVersion => "behaviour_version",
        Step::SetBehaviourVersion { .. } => "set_behaviour_version",
        Step::AllBehaviourVersions { .. } => "all_behaviour_versions",
        Step::OptionQuery { .. } => "option_query",
        Step::ReplaceSpline { .. } => "replace_spline",
        Step::UpdateSpline { .. } => "update_spline",
        Step::GetNodes { .. } => "get_nodes",
        Step::ListNodes { .. } => "list_nodes",
        Step::SetLabel { .. } => "set_label",
        Step::ResetNode { .. } => "reset_node",
        Step::ListSingular { .. } => "list_singular",
        Step::IsEvaluated => "is_evaluated",
        Step::MeasuredValue { .. } => "measured_value",
        Step::UnderdefinedStatus { .. } => "underdefined_status",
        Step::Satisfied { .. } => "satisfied",
        Step::DegreeOfSingularity => "degree_of_singularity",
        Step::Freeze { .. } => "freeze",
        Step::EraseAll => "erase_all",
        Step::Journal { .. } => "journal",
        Step::DebugXmit { .. } => "debug_xmit",
        Step::SetHelpPoint { .. } => "set_help_point",
        Step::SetConstant { .. } => "set_constant",
        Step::SetHelpParameter { .. } => "set_help_parameter",
        Step::Call { .. } => "call",
        Step::Autoconstrain2 { .. } => "autoconstrain2",
        Step::EnquireCurve { .. } => "enquire_curve",
        Step::OtherSystem { .. } => "other_system",
        Step::Thread => "thread",
        Step::EnquireFrustum => "enquire_frustum",
        Step::MathsFrustum { .. } => "maths_frustum",
        Step::FileOutput { .. } => "file_output",
        Step::Backdoor { .. } => "backdoor",
        Step::CppObject { .. } => "cpp_object",
        Step::PgmSetup { .. } => "pgm_setup",
        Step::Pgm { .. } => "pgm",
    }
}

/// Return a copy of a log of the original without the call `DCM_register_frustum_functions` and its return.
#[must_use]
pub fn without_registration(log: &Log) -> Log {
    let mut log = log.clone();
    log.entries.retain(
        |entry| !matches!(entry, Entry::Call { name, .. } | Entry::Return { name, .. } if name == REGISTRATION),
    );
    log
}

/// Plays scenarios on the Rust port.
#[derive(Clone, Copy, Debug, Default)]
pub struct PortRunner;

impl PortRunner {
    /// Play `scenario` on a new system of the port, until the first step that the port cannot do.
    ///
    /// # Errors
    ///
    /// If the scenario is not correct.
    pub fn run(&self, scenario: &Scenario) -> Result<PortRun, Error> {
        self.run_with(scenario, |_| ()).map(|(run, _)| run)
    }

    /// Play `scenario` as [`PortRunner::run`] does, and call `hook` on the system after the last step, before
    /// `DCM_delete_dimension_system`. The hook does not run if the port stops at a step. A callback that the hook
    /// causes goes into the log.
    ///
    /// # Errors
    ///
    /// As [`PortRunner::run`].
    pub fn run_with<R>(
        &self,
        scenario: &Scenario,
        hook: impl FnOnce(&mut System<PortApp>) -> R,
    ) -> Result<(PortRun, Option<R>), Error> {
        self.run_with_steps(scenario, |_, _| (), hook)
    }

    /// Play `scenario` as [`PortRunner::run_with`] does, and call `after_step` with the index of each step that the
    /// port completes and the system after the step. The call is outside the catch of the panics of the step, thus a
    /// panic of `after_step` is not a stop.
    ///
    /// # Errors
    ///
    /// As [`PortRunner::run`].
    pub fn run_with_steps<R>(
        &self,
        scenario: &Scenario,
        mut after_step: impl FnMut(usize, &System<PortApp>),
        hook: impl FnOnce(&mut System<PortApp>) -> R,
    ) -> Result<(PortRun, Option<R>), Error> {
        let model = Model::from_scenario(scenario)?;
        crate::runner::validate_steps(scenario, &model)?;
        let (_, registered) = frustum::table(scenario.profile, &scenario.callbacks)?;
        let app = PortApp::new(model, &registered);
        let state = Rc::clone(&app.state);
        let (name, args, linear, size) = match scenario.resolutions {
            Some([linear, size]) => (
                "DCM_dimension_system3",
                vec![Value::F64(linear.into()), Value::F64(size.into()), Value::App(0)],
                linear,
                size,
            ),
            None => (
                "DCM_dimension_system1",
                vec![Value::App(0)],
                Resolutions::DEFAULT_LINEAR,
                Resolutions::DEFAULT_SIZE,
            ),
        };
        app.push(Entry::Call {
            name: name.to_owned(),
            args,
        });
        let mut system = System::new(app, linear, size);
        // The C runner gives the application pointer 0 to the system.
        system.ds_app = app_ptr(0);
        // The C runner registers the callbacks first, and the registration takes a journal line number.
        journal::register_frustum_functions(&mut system, |_| ());
        let result = system.app.number(PortPointer::System);
        system.app.push(Entry::Return {
            name: name.to_owned(),
            out: Vec::new(),
            result: Some(result),
        });
        if scenario.all_numerical {
            let name = crate::runner::SET_ALL_NUMERICAL.0.to_owned();
            system.app.push(Entry::Call {
                name: name.clone(),
                args: vec![Value::Int(1)],
            });
            system.system_int_backdoor(dcm_core::system::backdoors::SystemInt::AllNumerical, 1);
            system.app.push(Entry::Return {
                name,
                out: Vec::new(),
                result: None,
            });
        }
        let mut play = PortPlay {
            system,
            nodes: HashMap::new(),
            journals: crate::runner::JournalFiles::default(),
        };
        let mut stop = None;
        for (index, step) in scenario.steps.iter().enumerate() {
            // A step can panic outside `guarded`, for example in the journal guard of `PortPlay::call`: that is also a
            // stop.
            let outcome = catch_unwind(AssertUnwindSafe(|| play.step(step)))
                .unwrap_or_else(|payload| Ok(Err(format!("the port panicked: {}", panic_text(payload.as_ref())))));
            if let Err(cause) = outcome? {
                stop = Some(Stop {
                    index,
                    op: op_name(step),
                    cause,
                });
                break;
            }
            after_step(index, &play.system);
        }
        let mut answer = None;
        if stop.is_none() {
            answer = Some(hook(&mut play.system));
            stop = delete(play.system, scenario.steps.len()).err();
        }
        let entries = state.borrow_mut().take_entries();
        let run = PortRun {
            log: Log {
                scenario: scenario.name.clone(),
                library: PORT_LABEL.to_owned(),
                callbacks: registered,
                entries,
            },
            stop,
            journals: play.journals.texts(),
        };
        Ok((run, answer))
    }
}

/// `DCM_delete_dimension_system` after the last step, as the C runner records it: [`System::delete`] between the
/// call and the return. A panic of the port is a stop at the index `index`, one after the last step.
fn delete(system: System<PortApp>, index: usize) -> Result<(), Stop> {
    const NAME: &str = "DCM_delete_dimension_system";
    system.app.push(Entry::Call {
        name: NAME.to_owned(),
        args: Vec::new(),
    });
    let app =
        catch_unwind(AssertUnwindSafe(move || journal::delete(system, System::delete))).map_err(|payload| Stop {
            index,
            op: "delete_dimension_system",
            cause: format!("the port panicked: {}", panic_text(payload.as_ref())),
        })?;
    app.push(Entry::Return {
        name: NAME.to_owned(),
        out: Vec::new(),
        result: None,
    });
    Ok(())
}

/// The stop of the function `name` of the C API on a parameter node that is a t node ([`PortNode::T`]).
fn t_parameter_node_stop(name: &str) -> String {
    format!(
        "{name} of a parameter node that is a t node has no port (task {})",
        dcm_core::system::t_nodes::TASK
    )
}

/// A node of the port, by the scenario id. `None` is the null node of a rejected add.
#[derive(Clone, Copy, Debug)]
enum PortNode {
    /// A geometry node from `add_g`
    G(Option<Id<GNode>>),
    /// A dimension node from `add_d`
    D(Option<Id<DNode>>),
    /// A radius node from `add_r`
    R(Option<Id<RNode>>),
    /// An equation node from `add_e`
    E(Option<Id<ENode>>),
    /// A variable from `add_v`, `add_vd`, or `add_vr`
    V(Id<GNode>),
    /// A p node from `parameter_node` or `parameter_node_at_end`
    P(Option<Id<PNode>>),
    /// The t node that `parameter_node` or `parameter_node_at_end` gives with the manager globals byte +16 (the t
    /// nodes): the library gives it to the application as a p node
    T(Option<Id<GNode>>),
    /// A high-level PGM d node from the slots 13 thru 15 of the PGM interface
    L(Option<Id<HighLevelD>>),
}

/// The state of one run on the port.
struct PortPlay {
    /// The system of the port
    system: System<PortApp>,
    /// The nodes of the port, by scenario id
    nodes: HashMap<u32, PortNode>,
    /// The journal files of the run
    journals: crate::runner::JournalFiles,
}

/// The outcome of a step: done, or the cause of a stop.
type StepOutcome = Result<(), String>;

/// Return the text of a panic payload.
fn panic_text(payload: &(dyn Any + Send)) -> String {
    payload
        .downcast_ref::<&str>()
        .map(|text| (*text).to_owned())
        .or_else(|| payload.downcast_ref::<String>().cloned())
        .unwrap_or_else(|| "a panic with no text".to_owned())
}

/// Return the application pointer of a scenario id.
fn app_ptr(id: u32) -> AppPtr {
    AppPtr::from_addr(app_pointer(id).addr())
}

/// Return the pointer that the journal of the port writes for a node: the default of `Control::journal_node_pointer`.
/// The port has no C pointers.
fn journal_pointer(system: &System<PortApp>, node: AnyNode) -> *mut u8 {
    std::ptr::without_provenance_mut(system.app.journal_node_pointer(node))
}

/// The journal pointer of the node of an object of a step, as an address.
///
/// # Panics
///
/// For an object that is not a node.
fn object_pointer(system: &System<PortApp>, object: PortPointer) -> usize {
    let handle = match object {
        PortPointer::G(g) => g_handle(g),
        PortPointer::D(d) => d_handle(d),
        PortPointer::R(r) => r_handle(r),
        PortPointer::V(v) => v_handle(v),
        PortPointer::E(e) => e_handle(e),
        PortPointer::P(p) => p_handle(p),
        other => unreachable!("a journal line of a node gives a node, not {other:?}"),
    };
    journal_pointer(system, handle).addr()
}

impl PortPlay {
    /// Run a function of the port, and give a panic as the cause of a stop.
    fn guarded<R>(&mut self, run: impl FnOnce(&mut System<PortApp>) -> R) -> Result<R, String> {
        catch_unwind(AssertUnwindSafe(|| run(&mut self.system)))
            .map_err(|payload| format!("the port panicked: {}", panic_text(payload.as_ref())))
    }

    /// Add a call entry. An API call whose journal lines have no port takes its journal line number here.
    ///
    /// # Panics
    ///
    /// If the journal lines of the call have no port and the journal is open (refer to `journal::api_guard`). The
    /// step loop of [`PortRunner::run_with`] gives the panic as a [`Stop`].
    fn call(&self, name: &str, args: Vec<Value>) {
        journal::api_guard(&self.system, name);
        self.system.app.push(Entry::Call {
            name: name.to_owned(),
            args,
        });
    }

    /// Add a call entry of an API call whose journal lines have a port: the caller writes the lines.
    fn push_call(&self, name: &str, args: Vec<Value>) {
        self.system.app.push(Entry::Call {
            name: name.to_owned(),
            args,
        });
    }

    /// Add a return entry.
    fn finish_return(&self, name: &str, result: Option<Value>) {
        self.system.app.push(Entry::Return {
            name: name.to_owned(),
            out: Vec::new(),
            result,
        });
    }

    /// Record that the runner does not do a step, with the text of the C runner.
    fn not_done(&self, op: &str, cause: String) {
        self.system.app.push(Entry::Error {
            context: op.to_owned(),
            text: format!("{cause}. The runner does not do the step"),
        });
    }

    /// Return the g node of a geometry id, or record why the runner does not do the step, as the C runner does.
    fn g_node(&self, id: u32, op: &str) -> Option<Id<GNode>> {
        match self.nodes.get(&id) {
            Some(PortNode::G(Some(node))) => Some(*node),
            Some(_) => {
                self.not_done(op, format!("the library gave a null node for {id}"));
                None
            }
            None => {
                self.not_done(op, format!("the geometry {id} is not in the system"));
                None
            }
        }
    }

    /// Play one step. The outer error is an error of the scenario, and the inner error is the cause of a stop.
    fn step(&mut self, step: &Step) -> Result<StepOutcome, Error> {
        self.sync_pgm_nodes();
        Ok(match step {
            Step::Add { id } => self.add(*id),
            Step::AddAll => {
                let ids: Vec<u32> = self.system.app.state.borrow().model.add_order();
                ids.into_iter().try_for_each(|id| self.add(id))
            }
            Step::Fix { id } => self.fix(*id),
            Step::Value { id } => self.value(*id),
            Step::SetOption { option } => self.set_option(option.resolve_int("DCM_option")?),
            Step::SetOption2 { key, value } => self.set_option2(*key, *value),
            Step::Evaluate => self.evaluate(),
            Step::ReEvaluate { flag } => self.re_evaluate(*flag),
            Step::Reset { n } => self.reset(*n),
            Step::Status { id } => self.status(*id),
            Step::SetValue { id, value } => {
                self.edit(|model| {
                    model.dimension_mut(*id)?.value = *value;
                    Ok(Entry::Edit {
                        id: *id,
                        values: vec![F64::new(*value)],
                    })
                })?;
                Ok(())
            }
            Step::SetShape { id, shape } => {
                self.edit(|model| {
                    *model.shape_mut(*id)? = shape.clone();
                    Ok(Entry::Edit {
                        id: *id,
                        values: shape.values().into_iter().map(F64::new).collect(),
                    })
                })?;
                Ok(())
            }
            Step::SetHelpPoint {
                dimension,
                geometry,
                point,
            } => {
                self.edit(|model| {
                    model.set_help_point(*dimension, *geometry, *point)?;
                    Ok(crate::log::help_point_edit(*dimension, *geometry, *point))
                })?;
                Ok(())
            }
            Step::SetHelpParameter {
                dimension,
                geometry,
                value,
            } => {
                self.edit(|model| {
                    model.set_help_parameter(*dimension, *geometry, *value)?;
                    Ok(crate::log::help_parameter_edit(*dimension, *geometry, *value))
                })?;
                Ok(())
            }
            Step::SetConstant { id, value } => {
                self.edit(|model| {
                    model.equation_mut(*id)?.constant = *value;
                    Ok(Entry::Edit {
                        id: *id,
                        values: vec![F64::new(*value)],
                    })
                })?;
                Ok(())
            }
            Step::Snapshot => {
                self.snapshot();
                Ok(())
            }
            Step::Erase { id } => self.erase(*id),
            Step::UndoEvaluation { mode } => self.undo_evaluation(mode.resolve_int("DCM_undo_mode")?),
            Step::DynamicEvaluate { drags, option, mode } => self.dynamic_evaluate(drags, option, mode)?,
            Step::ConstraintBalance => self.constraint_balance(),
            Step::HelpParameter { geometry, dimension } => self.help_parameter(*geometry, *dimension),
            Step::HelpParameters { dimension } => self.help_parameters(*dimension),
            Step::SplineEvaluator {
                geometry,
                parameter,
                derivatives,
                side,
            } => self.spline_evaluator(
                *geometry,
                *parameter,
                *derivatives,
                side.resolve_int("DCM_discontinuity_side")?,
            ),
            Step::ApplicationPointer { id } => self.application_pointer(*id),
            Step::ChangePointer { id, app } => self.change_pointer(*id, *app),
            Step::LastEvaluationType { id } => self.last_evaluation_type(*id),
            Step::GetVersion => {
                const NAME: &str = "DCM_get_version";
                self.push_call(NAME, Vec::new());
                // `dimension_system::get_version` (0x3b7500): `( %out )`, then `( &{ a b c } )`.
                let first = |l: &mut d3u::journal::Line<'_>| {
                    l.pointer(buffer_address(true));
                };
                let version = journal::api_call(
                    &mut self.system,
                    NAME,
                    first,
                    |s| s.version(),
                    |l, version| {
                        version_contents(l, *version);
                    },
                );
                self.finish_with(NAME, ints(&version), None);
                Ok(())
            }
            Step::BehaviourVersion => {
                const NAME: &str = "DCM_get_behaviour_version";
                self.push_call(NAME, Vec::new());
                let result = BehaviourVersionResult::Set as i32;
                // `dimension_system::get_behaviour_version` (0x3b2bd0): `( %out )`, then `( &{ a b c } ) : 0`.
                let first = |l: &mut d3u::journal::Line<'_>| {
                    l.pointer(buffer_address(true));
                };
                let work = |s: &mut System<PortApp>| s.behaviour_version();
                let version = journal::api_call(&mut self.system, NAME, first, work, |l, version| {
                    version_contents(l, *version);
                    l.returning().int(result);
                });
                self.finish_with(NAME, ints(&version), Some(Value::Int(result.into())));
                Ok(())
            }
            Step::SetBehaviourVersion { version } => {
                const NAME: &str = "DCM_set_behaviour_version";
                self.push_call(NAME, ints(version));
                let version = *version;
                // `dimension_system::set_behaviour_version` (0x3b29e0): `( { a b c } )`, then `: result` as an int.
                let first = |l: &mut d3u::journal::Line<'_>| version_braces(l, version);
                let work = |s: &mut System<PortApp>| s.set_behaviour_version(version) as i32;
                let result = journal::api_call(&mut self.system, NAME, first, work, |l, &result| {
                    version_braces(l, version);
                    l.returning().int(result);
                });
                self.finish_return(NAME, Some(Value::Int(result.into())));
                Ok(())
            }
            Step::AllBehaviourVersions { n } => {
                const NAME: &str = "DCM_get_all_behaviour_versions";
                self.push_call(NAME, vec![Value::Int((*n).into())]);
                let n = *n;
                // `dimension_system::get_all_behaviour_versions(n, versions)` (0x3b2e00): `( n %out )`, then `( n [`
                // and the first entries `{ a b c }`, `] ) : count`. The line takes min(n, count) entries with a signed
                // compare, thus a negative `n` writes no entry.
                let first = |l: &mut d3u::journal::Line<'_>| {
                    l.int(n).pointer(buffer_address(true));
                };
                let work = |s: &mut System<PortApp>| s.all_behaviour_versions(n);
                let (copied, count) = journal::api_call(&mut self.system, NAME, first, work, |l, (copied, count)| {
                    let written = if n > *count { *count } else { n };
                    l.int(n).token("[");
                    for &version in copied.iter().take(usize::try_from(written).unwrap_or(0)) {
                        version_braces(l, version);
                    }
                    l.token("]").returning().int(*count);
                });
                let mut buffer = [[-1; 3]; VERSION_BUFFER];
                buffer[..copied.len()].copy_from_slice(copied);
                let result = Some(Value::Int(count.into()));
                self.finish_with(NAME, ints(buffer.as_flattened()), result);
                Ok(())
            }
            Step::OptionQuery { key, default } => {
                let name = if *default {
                    "DCM_option_default"
                } else {
                    "DCM_option_state"
                };
                self.call(name, vec![Value::Int((*key).into())]);
                // The output of the C runner: a local `int`, whose address the first journal line writes.
                let out = 0_i32;
                let ask = |s: &mut System<PortApp>| {
                    let query = if *default {
                        s.option_default(*key)
                    } else {
                        s.option_state(*key)
                    };
                    (query.value, query.code as i32)
                };
                let (value, code) = journal::option_query(&mut self.system, name, *key, (&raw const out).addr(), ask);
                self.finish_with(name, ints(&[value]), Some(Value::Int(code.into())));
                Ok(())
            }
            Step::ReplaceSpline { geometry, spline } => self.replace_spline(*geometry, spline, false),
            Step::UpdateSpline { geometry, spline } => self.replace_spline(*geometry, spline, true),
            Step::EnquireSpline { geometry, mask } => self.enquire_spline(*geometry, *mask),
            Step::GetNodes { id, to, n, nodes, apps } => self.get_nodes(*id, *to, *n, [*nodes, *apps]),
            Step::ListNodes {
                kind,
                n,
                nodes,
                variables,
                apps,
            } => self.list_nodes(*kind, *n, [*nodes, *variables, *apps]),
            Step::SetLabel { id, text } => self.set_label(*id, text.as_deref()),
            Step::ResetNode { id } => self.reset_node(*id),
            Step::ListSingular { kind, n, nodes, apps } => self.list_singular(*kind, *n, [*nodes, *apps]),
            Step::IsEvaluated => {
                self.call("DCM_is_evaluated", Vec::new());
                let result = self.system.is_evaluated();
                self.finish_return("DCM_is_evaluated", Some(Value::Int(result.into())));
                Ok(())
            }
            Step::MeasuredValue { id, winding } => self.measured_value(*id, *winding),
            Step::UnderdefinedStatus { id } => self.underdefined_status(*id),
            Step::Satisfied { id, linear, size, all } => self.satisfied(*id, *linear, *size, *all),
            Step::DegreeOfSingularity => self.degree_of_singularity(),
            Step::Freeze { id } => self.freeze(*id),
            Step::EraseAll => self.erase_all(),
            Step::Journal { options, n } => {
                const NAME: &str = "DCM_journal_by_name";
                self.call(NAME, vec![Value::Int((*options).into()), Value::Int((*n).into())]);
                let path = self.journals.next()?;
                let name = std::ffi::CString::new(path.to_string_lossy().into_owned())
                    .map_err(|_| Error::new(format!("the journal path {} has a zero byte", path.display())))?;
                let opened = self.guarded(|system| journal::journal_by_name(system, Some(&name), *options, *n));
                opened.map(|on| self.finish_return(NAME, Some(Value::Int(i32::from(on).into()))))
            }
            Step::DebugXmit { n, flush } => {
                const NAME: &str = "DCM_debug_xmit_opts2";
                self.call(NAME, vec![Value::Int((*n).into()), Value::Int((*flush).into())]);
                let path = self.journals.next_with("xmt")?;
                let name = std::ffi::CString::new(path.to_string_lossy().into_owned())
                    .map_err(|_| Error::new(format!("the transmit path {} has a zero byte", path.display())))?;
                let written = self.guarded(|system| journal::debug_xmit(system, &name, *n, *flush));
                written.map(|on| self.finish_return(NAME, Some(Value::Int(i32::from(on).into()))))
            }
            Step::Call { function, args } => self.call_function(function, args),
            Step::Autoconstrain2 {
                version,
                linear,
                angular,
                mask,
                mask2,
                lists,
                mode,
                check,
                movement,
            } => self.autoconstrain2(
                version,
                [*linear, *angular],
                [*mask, *mask2],
                lists,
                mode,
                check,
                *movement,
            ),
            Step::EnquireCurve { geometry, conic: true } => self.enquire_curve_conic(*geometry),
            Step::EnquireCurve { geometry, conic: false } => self.enquire_curve_spline(*geometry),
            Step::OtherSystem { form } => self.other_system(*form),
            Step::Thread => self.thread(),
            Step::EnquireFrustum => self.enquire_frustum(),
            Step::MathsFrustum { empty } => self.maths_frustum(*empty),
            Step::FileOutput { function, n } => self.file_output(function, *n)?,
            Step::Backdoor { function, args } => self.backdoor(function, args),
            Step::CppObject { class, node } => self.cpp_object(class, *node),
            Step::PgmSetup { active, partitioning } => self.pgm_setup(*active, *partitioning),
            Step::Pgm { slot, args } => self.pgm_step(*slot, args),
        })
    }

    /// Change the model as the step `set_value` or `set_shape` of the C runner does, and record the edit entry that
    /// `change` gives.
    fn edit(&self, change: impl FnOnce(&mut Model) -> Result<Entry, String>) -> Result<(), Error> {
        let mut state = self.system.app.state.borrow_mut();
        let entry = change(&mut state.model).map_err(Error::new)?;
        state.entries.push(entry);
        Ok(())
    }

    /// The step `snapshot`: one geometry entry for each geometry of the model, in the sequence of the scenario. The
    /// model holds each transform and radius that the port sent. O(n) in the geometries.
    fn snapshot(&self) {
        let mut state = self.system.app.state.borrow_mut();
        let entries: Vec<Entry> = state
            .model
            .geometry_ids()
            .iter()
            .filter_map(|id| {
                let shape = state.model.shape(*id).ok()?;
                Some(Entry::Geometry {
                    id: *id,
                    values: shape.values().into_iter().map(F64::new).collect(),
                })
            })
            .collect();
        state.entries.extend(entries);
    }

    /// The step `status` on the node `id`: `DCM_status_g`, `DCM_status_d`, or `DCM_status_r`, as the C runner records
    /// them.
    fn status(&mut self, id: u32) -> StepOutcome {
        let (name, object) = match self.nodes.get(&id).copied() {
            Some(PortNode::G(Some(g))) => ("DCM_status_g", PortPointer::G(g)),
            Some(PortNode::D(Some(d))) => ("DCM_status_d", PortPointer::D(d)),
            Some(PortNode::R(Some(r))) => ("DCM_status_r", PortPointer::R(r)),
            Some(PortNode::V(v)) => ("DCM_status_v", PortPointer::V(v)),
            Some(PortNode::E(Some(e))) => ("DCM_status_e", PortPointer::E(e)),
            Some(PortNode::P(Some(p))) => ("DCM_status_p", PortPointer::P(p)),
            Some(PortNode::T(_)) => return Err(t_parameter_node_stop("DCM_status_p")),
            Some(PortNode::L(Some(h))) => {
                if self.system.app.journaller().options().0 & 1 != 0 {
                    return Err(format!(
                        "the journal line of DCM_status_d of a high-level PGM d node has no port (task {})",
                        dcm_core::pgm::TASK
                    ));
                }
                let args = vec![self.system.app.number(PortPointer::L(h))];
                self.call("DCM_status_d", args);
                // `DCM_status_d` takes a journal line number also for a high-level node: measured in the `pgm` seed
                // 419, where the journal of the end of the session starts one line later in the original.
                let status = self.guarded(|system| {
                    journal::api_line(system, "DCM_status_d");
                    system.status_high_level(h)
                })?;
                self.finish_return("DCM_status_d", Some(Value::Int(status.into())));
                return Ok(());
            }
            Some(PortNode::L(None)) => {
                self.not_done("status", format!("the library gave a null node for {id}"));
                return Ok(());
            }
            Some(PortNode::G(None) | PortNode::D(None) | PortNode::R(None) | PortNode::E(None) | PortNode::P(None)) => {
                self.not_done("status", format!("the library gave a null node for {id}"));
                return Ok(());
            }
            None => {
                self.not_done("status", format!("the node {id} is not in the system"));
                return Ok(());
            }
        };
        let args = vec![self.system.app.number(object)];
        self.call(name, args);
        let status = self.guarded(|system| {
            let run = |system: &mut System<PortApp>| match object {
                PortPointer::G(g) => system.status_g(g),
                PortPointer::D(d) => system.status_d(d),
                PortPointer::R(r) => system.status_r(r),
                PortPointer::V(v) => system.status_v(v),
                PortPointer::E(e) => system.status_e(e),
                PortPointer::P(p) => system.status_p(p),
                other => unreachable!("the status step gives a node, not {other:?}"),
            };
            let pointer = object_pointer(system, object);
            journal::status(system, name, pointer, run)
        })?;
        self.finish_return(name, Some(Value::Int(status.into())));
        Ok(())
    }

    /// The step `value` on the variable `id`: `DCM_value`, as the C runner records it.
    fn value(&mut self, id: u32) -> StepOutcome {
        let Some(PortNode::V(v)) = self.nodes.get(&id).copied() else {
            self.not_done("value", format!("the variable {id} is not in the system"));
            return Ok(());
        };
        let args = vec![self.system.app.number(PortPointer::V(v))];
        self.call("DCM_value", args);
        let value = self.guarded(|system| {
            let pointer = journal_pointer(system, v_handle(v)).addr();
            journal::value(system, pointer, |s| s.variable_value(v))
        })?;
        self.finish_return("DCM_value", Some(Value::F64(value.into())));
        Ok(())
    }

    /// The step `erase` on the node `id`: `DCM_erase_g`, `DCM_erase_d`, or `DCM_erase_r`, as the C runner records them.
    /// Then the runner forgets the node and each node of an `erased_node` callback of the step. O(n) in the entries
    /// of the step.
    ///
    /// The null node of a rejected add goes to the erase function as a null pointer, and the manager returns at once.
    fn erase(&mut self, id: u32) -> StepOutcome {
        let Some(node) = self.nodes.get(&id).copied() else {
            self.not_done("erase", format!("the node {id} is not in the system"));
            return Ok(());
        };
        let (name, object) = match node {
            PortNode::G(g) => ("DCM_erase_g", g.map(PortPointer::G)),
            PortNode::D(d) => ("DCM_erase_d", d.map(PortPointer::D)),
            PortNode::R(r) => ("DCM_erase_r", r.map(PortPointer::R)),
            PortNode::E(e) => ("DCM_erase_e", e.map(PortPointer::E)),
            PortNode::V(v) => ("DCM_erase_v", Some(PortPointer::V(v))),
            PortNode::P(p) => ("DCM_erase_p", p.map(PortPointer::P)),
            PortNode::T(_) => return Err(t_parameter_node_stop("DCM_erase_p")),
            PortNode::L(_) => {
                return Err(format!(
                    "DCM_erase_d of a high-level PGM d node has no port (task {})",
                    dcm_core::pgm::TASK
                ));
            }
        };
        let argument = object.map_or(Value::Null, |object| self.system.app.number(object));
        self.call(name, vec![argument]);
        let start = self.system.app.state.borrow().entries.len();
        if let Some(object) = object {
            self.guarded(|system| {
                let pointer = object_pointer(system, object);
                journal::erase(system, name, pointer, |s| match object {
                    PortPointer::G(g) => s.erase_g(g),
                    PortPointer::D(d) => s.erase_d(d),
                    PortPointer::R(r) => s.erase_r(r),
                    PortPointer::E(e) => s.erase_e(e),
                    PortPointer::V(v) => s.erase_v(v),
                    PortPointer::P(p) => s.erase_p(p),
                    other => unreachable!("the erase step gives a node, not {other:?}"),
                });
            })?;
        } else {
            // The C function writes the journal lines of a null node too: `DCM_erase_g ( NULL )`.
            self.guarded(|system| journal::erase(system, name, 0, |_| ()))?;
        }
        self.finish_return(name, None);
        let erased: Vec<u32> = self.system.app.state.borrow().entries[start..]
            .iter()
            .filter_map(|entry| match entry {
                Entry::Callback { name, args, .. } if name == "erased_node" => match args.get(2) {
                    Some(Value::App(erased)) => Some(*erased),
                    _ => None,
                },
                _ => None,
            })
            .collect();
        self.nodes.remove(&id);
        let mut state = self.system.app.state.borrow_mut();
        state.variables.remove(&id);
        state.conics.remove(&id);
        for erased in erased {
            self.nodes.remove(&erased);
            state.variables.remove(&erased);
            state.conics.remove(&erased);
        }
        Ok(())
    }

    /// Add the node `id`: `add_g` for a geometry, `add_r` for a dimension on one geometry, or `add_d`, `add_d3`, or
    /// `add_d4` for a dimension on two, three, or four geometries.
    fn add(&mut self, id: u32) -> StepOutcome {
        let pair = self.system.app.state.borrow().model.parameter_pair(id);
        if let Some(pair) = pair {
            return self.add_dp(id, pair);
        }
        let node = self.system.app.state.borrow().model.node(id).cloned();
        match node {
            Some(Node::Geometry(Shape::Spline(spline))) => return self.add_spline(id, &spline),
            Some(Node::Geometry(Shape::Offset(offset))) => return self.add_offset(id, offset.parent),
            Some(Node::Geometry(Shape::Conic(conic))) => return self.add_conic(id, &conic),
            Some(Node::Geometry(_)) => {
                self.call("DCM_add_g", vec![Value::App(id)]);
                let added = self.guarded(|system| {
                    let mut added = None;
                    journal::add_g(system, app_ptr(id).addr(), |s| {
                        added = s.add_g(app_ptr(id));
                        added.map_or(std::ptr::null_mut(), |g| journal_pointer(s, g_handle(g)))
                    });
                    added
                })?;
                let result = added.map_or(Value::Null, |g| self.system.app.number(PortPointer::G(g)));
                self.finish_return("DCM_add_g", Some(result));
                self.nodes.insert(id, PortNode::G(added));
            }
            Some(Node::Dimension(dimension)) => {
                let mut g = Vec::with_capacity(dimension.geometry.len());
                for gid in &dimension.geometry {
                    match self.g_node(*gid, "add") {
                        Some(node) => g.push(node),
                        None => return Ok(()),
                    }
                }
                if let &[g1] = g.as_slice() {
                    return self.add_r(id, g1);
                }
                let name = match g.len() {
                    2 => "DCM_add_d",
                    3 => "DCM_add_d3",
                    4 => "DCM_add_d4",
                    n => return Err(format!("the dimension {id} has {n} geometries")),
                };
                let mut args = vec![Value::App(id)];
                args.extend(g.iter().map(|&node| self.system.app.number(PortPointer::G(node))));
                self.call(name, args);
                let ad = app_ptr(id);
                let added = self.guarded(|system| {
                    let pointers: Vec<usize> = g
                        .iter()
                        .map(|&node| journal_pointer(system, g_handle(node)).addr())
                        .collect();
                    let mut added = None;
                    journal::add_d(system, ad.addr(), &pointers, |system| {
                        added = match *g.as_slice() {
                            [g1, g2] => system.add_d(ad, g1, g2),
                            [g1, g2, g3] => system.add_d3(ad, g1, g2, g3),
                            [g1, g2, g3, g4] => system.add_d4(ad, g1, g2, g3, g4),
                            _ => unreachable!("the count of the geometries is 2, 3, or 4"),
                        };
                        added.map_or(std::ptr::null_mut(), |d| journal_pointer(system, d_handle(d)))
                    });
                    added
                })?;
                let result = added.map_or(Value::Null, |d| self.system.app.number(PortPointer::D(d)));
                self.finish_return(name, Some(result));
                self.nodes.insert(id, PortNode::D(added));
            }
            Some(Node::Pattern(pattern)) => return self.add_pattern(id, &pattern),
            Some(Node::Variable(variable)) => return self.add_v(id, variable.dimension),
            Some(Node::Parameter(parameter)) => return self.add_p(id, &parameter),
            Some(Node::Equation(_)) => {
                self.call("DCM_add_e", vec![Value::App(id)]);
                let added = self.guarded(|system| {
                    let mut added = None;
                    journal::add_e(system, app_ptr(id).addr(), |system| {
                        added = system.add_e(app_ptr(id));
                        added.map_or(std::ptr::null_mut(), |e| journal_pointer(system, e_handle(e)))
                    });
                    added
                })?;
                let result = added.map_or(Value::Null, |e| self.system.app.number(PortPointer::E(e)));
                self.finish_return("DCM_add_e", Some(result));
                self.nodes.insert(id, PortNode::E(added));
            }
            Some(Node::Term(term)) => return self.add_term(term.pointer, term.equation, term.node),
            None => {}
        }
        Ok(())
    }

    /// Add a term to the equation `equation`: `DCM_add_v_to_e` for a variable, `DCM_add_g_to_e` for a geometry, or
    /// `DCM_add_p_to_e` for a p node, as the C runner records them. The term gets the application pointer of the id
    /// `id` (refer to [`crate::model::Term::pointer`]). A null p node gets the record of the C runner.
    fn add_term(&mut self, id: u32, equation: u32, node: u32) -> StepOutcome {
        let Some(PortNode::E(Some(e))) = self.nodes.get(&equation).copied() else {
            self.not_done("add", format!("the node {equation} is not in the system"));
            return Ok(());
        };
        let (name, object) = match self.nodes.get(&node).copied() {
            Some(PortNode::V(v)) => ("DCM_add_v_to_e", PortPointer::V(v)),
            Some(PortNode::G(Some(g))) => ("DCM_add_g_to_e", PortPointer::G(g)),
            Some(PortNode::P(Some(p))) => ("DCM_add_p_to_e", PortPointer::P(p)),
            Some(PortNode::T(_)) => return Err(t_parameter_node_stop("DCM_add_p_to_e")),
            Some(PortNode::P(None)) => {
                self.not_done("add", format!("the library gave a null node for {node}"));
                return Ok(());
            }
            _ => {
                self.not_done("add", format!("the node {node} is not in the system"));
                return Ok(());
            }
        };
        let args = vec![
            Value::App(id),
            self.system.app.number(PortPointer::E(e)),
            self.system.app.number(object),
        ];
        self.call(name, args);
        let ac = app_ptr(id);
        let result = self.guarded(|system| {
            let run = |system: &mut System<PortApp>| match object {
                PortPointer::V(v) => system.add_v_to_e(ac, e, v),
                PortPointer::G(g) => system.add_g_to_e(ac, e, g),
                PortPointer::P(p) => system.add_p_to_e(ac, e, p),
                other => unreachable!("a term is a variable, a geometry, or a p node, not {other:?}"),
            };
            if matches!(object, PortPointer::P(_)) {
                return run(system);
            }
            let nodes = [
                object_pointer(system, PortPointer::E(e)),
                object_pointer(system, object),
            ];
            journal::add_term(system, name, journal::TermCoefficient::App(ac.addr()), nodes, run)
        })?;
        self.finish_return(name, Some(Value::Int(result.into())));
        Ok(())
    }

    /// Add the variable `id`: `DCM_add_v`, or `DCM_add_vd` or `DCM_add_vr` for the variable of a dimension, as the C
    /// runner records them.
    fn add_v(&mut self, id: u32, dimension: Option<u32>) -> StepOutcome {
        let av = app_ptr(id);
        let (name, v) = match dimension.map(|dimension| (dimension, self.nodes.get(&dimension).copied())) {
            None => {
                self.call("DCM_add_v", vec![Value::App(id)]);
                ("DCM_add_v", self.guarded(|system| system.add_v(av))?)
            }
            Some((_, Some(PortNode::D(Some(d))))) => {
                let args = vec![Value::App(id), self.system.app.number(PortPointer::D(d))];
                self.call("DCM_add_vd", args);
                let v = self.guarded(|system| {
                    let pointer = journal_pointer(system, d_handle(d)).addr();
                    let mut added = None;
                    journal::add_vd(system, av.addr(), pointer, |s| {
                        let v = s.add_vd(av, d);
                        added = Some(v);
                        journal_pointer(s, v_handle(v))
                    });
                    added.expect("add_vd gives a variable")
                })?;
                ("DCM_add_vd", v)
            }
            Some((_, Some(PortNode::R(Some(r))))) => {
                let args = vec![Value::App(id), self.system.app.number(PortPointer::R(r))];
                self.call("DCM_add_vr", args);
                ("DCM_add_vr", self.guarded(|system| system.add_vr(av, r))?)
            }
            Some((dimension, Some(_))) => {
                self.not_done("add", format!("the library gave a null node for {dimension}"));
                return Ok(());
            }
            Some((dimension, None)) => {
                self.not_done("add", format!("the node {dimension} is not in the system"));
                return Ok(());
            }
        };
        let result = self.system.app.number(PortPointer::V(v));
        self.finish_return(name, Some(result));
        self.nodes.insert(id, PortNode::V(v));
        self.system.app.state.borrow_mut().variables.insert(id, v_handle(v));
        Ok(())
    }

    /// Add the pattern, relative transform, or copy node `id` as the C runner records it: `DCM_add_pattern`,
    /// `DCM_add_pattern_2d`, `DCM_add_relative_transform`, or `DCM_add_copy_g`. Each kind gets its return and its node.
    fn add_pattern(&mut self, id: u32, pattern: &Pattern) -> StepOutcome {
        let ap = app_ptr(id);
        let mut g = Vec::with_capacity(pattern.geometry.len());
        for gid in &pattern.geometry {
            match self.g_node(*gid, "add") {
                Some(node) => g.push(node),
                None => return Ok(()),
            }
        }
        let mut args = vec![Value::App(id)];
        args.extend(g.iter().map(|&node| self.system.app.number(PortPointer::G(node))));
        match (pattern.kind, g.as_slice()) {
            (PatternKind::Pattern, &[g1]) => {
                self.call("DCM_add_pattern", args);
                let added = self.guarded(|system| system.add_pattern(ap, g1))?;
                let result = added.map_or(Value::Null, |g| self.system.app.number(PortPointer::G(g)));
                self.finish_return("DCM_add_pattern", Some(result));
                self.nodes.insert(id, PortNode::G(added));
            }
            (PatternKind::Pattern2d, &[g1, g2]) => {
                self.call("DCM_add_pattern_2d", args);
                let added = self.guarded(|system| system.add_pattern_2d(ap, g1, g2))?;
                let result = added.map_or(Value::Null, |g| self.system.app.number(PortPointer::G(g)));
                self.finish_return("DCM_add_pattern_2d", Some(result));
                self.nodes.insert(id, PortNode::G(added));
            }
            (PatternKind::RelativeTransform, &[]) => {
                self.call("DCM_add_relative_transform", args);
                let added = self.guarded(|system| system.add_relative_transform(ap))?;
                let result = added.map_or(Value::Null, |g| self.system.app.number(PortPointer::G(g)));
                self.finish_return("DCM_add_relative_transform", Some(result));
                self.nodes.insert(id, PortNode::G(added));
            }
            (PatternKind::Copy, &[g1]) => {
                self.call("DCM_add_copy_g", args);
                let added = self.guarded(|system| system.add_copy_g(ap, g1))?;
                let result = added.map_or(Value::Null, |g| self.system.app.number(PortPointer::G(g)));
                self.finish_return("DCM_add_copy_g", Some(result));
                self.nodes.insert(id, PortNode::G(added));
            }
            _ => return Err(format!("the node {id} has {} geometries", g.len())),
        }
        Ok(())
    }

    /// Return the control g nodes of the spline data and the log values of its g nodes, as the C runner gives them.
    /// The log values are the control nodes, then the nodes of the conditions (null for a condition with no node).
    /// Return `None`, and record the cause for the step `step`, if a node is not in the system. O(n) in the control
    /// points and the conditions.
    fn spline_nodes(&self, spline: &SplineSpec, step: &str) -> Option<(ControlNodes, Vec<Value>)> {
        let mut nodes = Vec::with_capacity(spline.control_nodes.len());
        let mut values = Vec::with_capacity(spline.control_nodes.len() + spline.interpolation.len());
        for g in &spline.control_nodes {
            let node = self.g_node(*g, step)?;
            values.push(self.system.app.number(PortPointer::G(node)));
            nodes.push(Some(node));
        }
        for condition in &spline.interpolation {
            values.push(match condition.node {
                Some(g) => self.system.app.number(PortPointer::G(self.g_node(g, step)?)),
                None => Value::Null,
            });
        }
        Some((nodes, values))
    }

    /// Return the interpolation arrays of the spline, as the C runner gives them (`SplineArrays::data`): the g nodes,
    /// two null v nodes for each condition, the vectors, the parameters, the types, and the durations. Return `None`,
    /// and record the cause for the step `step`, if a node has no live g node or an enum value is not a member of its
    /// enum. O(n) in the conditions.
    fn interp_arrays(&self, spline: &SplineSpec, step: &str) -> Option<InterpArrays> {
        let mut g_nodes = Vec::with_capacity(spline.interpolation.len());
        for condition in &spline.interpolation {
            g_nodes.push(match condition.node {
                Some(g) => Some(self.g_node(g, step)?),
                None => None,
            });
        }
        let (types, durations) = match condition_enums(spline) {
            Ok(enums) => enums,
            Err(error) => {
                self.not_done(step, error.to_string());
                return None;
            }
        };
        Some(InterpArrays {
            g_nodes,
            v_nodes: vec![false; 2 * spline.interpolation.len()],
            vectors: spline.interpolation.iter().map(|c| c.vector).collect(),
            parameters: spline.interp_parameters(),
            types,
            durations,
        })
    }

    /// Return the scalar fields and the bits of the given pointers of the spline data, with empty arrays. Return
    /// `None`, and record the cause for the step `step`, if an enum value is not a member of its enum or a count is
    /// not a C `int`.
    ///
    /// The bits of the given pointers agree with the pointers of the C runner (`SplineArrays::data`). An empty array
    /// gives a null pointer. An interpolating spline gives the g nodes, the v nodes, the vectors, the parameters, the
    /// types, and the durations. [`Self::interp_arrays`] gives these arrays.
    fn spline_scalars(&self, spline: &SplineSpec, step: &str) -> Option<SplineInput<'static>> {
        let interp = !spline.interpolation.is_empty();
        let pointers = [
            (KNOT_VECTOR, !spline.knots.is_empty()),
            (CP_G_NODES, !spline.control_nodes.is_empty()),
            (CP_VECTORS, !spline.control_points.is_empty()),
            (CP_WEIGHTS, !spline.weights.is_empty()),
        ];
        let conditions = [
            INTERP_G_NODES,
            INTERP_V_NODES,
            INTERP_VECTORS,
            INTERP_PARAMETERS,
            INTERP_TYPES,
            INTERP_DURATIONS,
        ];
        let given = pointers
            .into_iter()
            .chain(conditions.map(|bit| (bit, interp)))
            .filter(|&(_, given)| given)
            .fold(0, |given, (bit, _)| given | bit);
        let values = (
            spline.rigidity.resolve_int("DCM_bs_rigidity"),
            choices(spline),
            i32::try_from(spline.control_count()),
            i32::try_from(spline.interpolation.len()),
        );
        let (Ok(rigidity), Ok((dependence, parameterisation)), Ok(cp_n), Ok(interp_n)) = values else {
            self.not_done(
                step,
                "the spline has a bad enum value or too many control points".to_owned(),
            );
            return None;
        };
        Some(SplineInput {
            mask: spline.mask(),
            given,
            rigidity,
            periodicity: i32::from(spline.periodic),
            rationality: i32::from(!spline.weights.is_empty()),
            dependence: dependence.max(0),
            parameterisation: parameterisation.max(0),
            degree: spline.degree,
            cp_n,
            interp_n,
            ..SplineInput::default()
        })
    }

    /// Add the offset curve `id` of the curve `parent`: `DCM_add_offset_g`, with the entries of the C runner (the
    /// application pointer and the parent g node, then the new g node).
    fn add_offset(&mut self, id: u32, parent: u32) -> StepOutcome {
        let Some(g) = self.g_node(parent, "add") else {
            return Ok(());
        };
        let args = vec![Value::App(id), self.system.app.number(PortPointer::G(g))];
        self.call("DCM_add_offset_g", args);
        let added = self.guarded(|system| {
            let pointer = journal_pointer(system, g_handle(g)).addr();
            let mut added = None;
            journal::add_offset_g(system, app_ptr(id).addr(), pointer, |s| {
                added = s.add_offset_g(app_ptr(id), g);
                added.map_or(std::ptr::null_mut(), |g| journal_pointer(s, g_handle(g)))
            });
            added
        })?;
        let result = added.map_or(Value::Null, |g| self.system.app.number(PortPointer::G(g)));
        self.finish_return("DCM_add_offset_g", Some(result));
        self.nodes.insert(id, PortNode::G(added));
        Ok(())
    }

    /// Add the spline `id`: `DCM_add_spline_g`, as the C runner records it. The return gives the status and the second
    /// mask of the data as out values. O(n) in the control points.
    fn add_spline(&mut self, id: u32, spline: &SplineSpec) -> StepOutcome {
        let Some((nodes, values)) = self.spline_nodes(spline, "add") else {
            return Ok(());
        };
        let args = match add_spline_args(id, spline, values) {
            Ok(args) => args,
            Err(error) => {
                self.not_done("add", error.to_string());
                return Ok(());
            }
        };
        let Some(scalars) = self.spline_scalars(spline, "add") else {
            return Ok(());
        };
        let Some(interp) = self.interp_arrays(spline, "add") else {
            return Ok(());
        };
        self.call("DCM_add_spline_g", args);
        let input = SplineInput {
            knots: &spline.knots,
            cp_g_nodes: &nodes,
            cp_vectors: &spline.control_points,
            cp_weights: &spline.weights,
            interp: interp.input(),
            ..scalars
        };
        let added = self.guarded(|system| system.add_spline_g(app_ptr(id), &input))?;
        let result = added
            .node
            .map_or(Value::Null, |g| self.system.app.number(PortPointer::G(g)));
        self.system.app.push(Entry::Return {
            name: "DCM_add_spline_g".to_owned(),
            out: vec![
                Value::Int(ffi::DCM_bs_status::from(added.status).0.into()),
                Value::Int(added.bad_mask.into()),
            ],
            result: Some(result),
        });
        self.nodes.insert(id, PortNode::G(added.node));
        Ok(())
    }

    /// Add the conic `id`: `DCM_add_conic_g`, as the C runner records it. The return gives the status and the second
    /// mask of the data as out values. O(n) in the control points.
    fn add_conic(&mut self, id: u32, conic: &ConicSpec) -> StepOutcome {
        let mut nodes = Vec::with_capacity(conic.control_nodes.len());
        let mut values = Vec::with_capacity(conic.control_nodes.len());
        for g in &conic.control_nodes {
            let Some(node) = self.g_node(*g, "add") else {
                return Ok(());
            };
            values.push(self.system.app.number(PortPointer::G(node)));
            nodes.push(Some(node));
        }
        let (args, kind, shape, rigidity) = match (
            conic_args(id, conic, values),
            conic.kind.resolve_int("DCM_conic_type"),
            conic
                .shape
                .as_ref()
                .map_or(Ok(0), |shape| shape.resolve_int("DCM_conic_shape")),
            conic.rigidity.resolve_int("DCM_conic_rigidity"),
        ) {
            (Ok(args), Ok(kind), Ok(shape), Ok(rigidity)) => (args, kind, shape, rigidity),
            (Err(error), ..) | (_, Err(error), ..) | (_, _, Err(error), _) | (.., Err(error)) => {
                self.not_done("add", error.to_string());
                return Ok(());
            }
        };
        let Ok(cp_n) = i32::try_from(conic.control_count()) else {
            self.not_done(
                "add",
                "the conic has more control points than a C int can count".to_owned(),
            );
            return Ok(());
        };
        self.call("DCM_add_conic_g", args);
        // The C runner gives a null pointer for an empty array (`ConicArrays::data`).
        let input = ConicInput {
            mask: conic.mask(),
            kind,
            shape,
            rigidity,
            rho: conic.rho.unwrap_or(0.0),
            cp_n,
            cp_g_nodes: (!nodes.is_empty()).then_some(nodes.as_slice()),
            cp_vectors: (!conic.control_points.is_empty()).then_some(conic.control_points.as_slice()),
        };
        let added = self.guarded(|system| system.add_conic_g(app_ptr(id), &input))?;
        let result = added
            .node
            .map_or(Value::Null, |g| self.system.app.number(PortPointer::G(g)));
        if let Some(g) = added.node {
            self.system.app.state.borrow_mut().conics.insert(id, g);
        }
        self.system.app.push(Entry::Return {
            name: "DCM_add_conic_g".to_owned(),
            out: vec![
                Value::Int(ffi::DCM_conic_status::from(added.status).0.into()),
                Value::Int(added.bad_mask.into()),
            ],
            result: Some(result),
        });
        self.nodes.insert(id, PortNode::G(added.node));
        Ok(())
    }

    /// Return the node of the dimension `id` for the help parameter steps, or record why the runner does not do the
    /// step, as the C runner does.
    fn help_dimension(&self, id: u32) -> Option<HelpDimension> {
        match self.nodes.get(&id) {
            Some(PortNode::D(Some(d))) => Some(HelpDimension::D(*d)),
            Some(PortNode::R(Some(r))) => Some(HelpDimension::R(*r)),
            _ => {
                self.not_done("help_parameter", format!("the dimension {id} has no live node"));
                None
            }
        }
    }

    /// `DCM_help_parameter(ds, g, d)`, as the C runner records it.
    fn help_parameter(&mut self, geometry: u32, dimension: u32) -> StepOutcome {
        let (Some(g), Some(d)) = (self.g_node(geometry, "help_parameter"), self.help_dimension(dimension)) else {
            return Ok(());
        };
        let args = vec![self.system.app.number(PortPointer::G(g)), self.dimension_number(d)];
        self.call("DCM_help_parameter", args);
        let value = self.guarded(|system| system.help_parameter(g, d))?;
        self.finish_return("DCM_help_parameter", Some(Value::F64(value.into())));
        Ok(())
    }

    /// `DCM_help_parameters(ds, d, values)`, as the C runner records it: the two values as an out value. The C runner
    /// starts the buffer with NaN values. An end with no help object makes the original copy an unset stack value,
    /// which the port cannot give: the core stops there.
    fn help_parameters(&mut self, dimension: u32) -> StepOutcome {
        const NAME: &str = "DCM_help_parameters";
        let Some(d) = self.help_dimension(dimension) else {
            return Ok(());
        };
        self.call(NAME, vec![self.dimension_number(d)]);
        let (result, values) = self.guarded(|system| {
            let (result, values) = system.help_parameters(d);
            let values = values.map(|value| {
                value.unwrap_or_else(|| {
                    panic!(
                        "DCM2_d_node::enquire_help_parameters (0x4076f0) of an end with no help object: the original \
                         copies an unset stack value, which the port cannot give"
                    )
                })
            });
            (result, values)
        })?;
        self.system.app.push(Entry::Return {
            name: NAME.to_owned(),
            out: vec![Value::doubles(&values)],
            result: Some(Value::Int(result.into())),
        });
        Ok(())
    }

    /// `DCM_spline_evaluator(ds, g, t, n, side, values)`, as the C runner records it: the return gives the buffer of
    /// [`spline_values`] values as an out value. The values that the library does not write stay 0.0.
    fn spline_evaluator(&mut self, geometry: u32, t: f64, n: i32, side: i32) -> StepOutcome {
        let Some(g) = self.g_node(geometry, "spline_evaluator") else {
            return Ok(());
        };
        let args = vec![
            self.system.app.number(PortPointer::G(g)),
            Value::F64(t.into()),
            Value::Int(n.into()),
            Value::Int(side.into()),
        ];
        self.call("DCM_spline_evaluator", args);
        let (status, pairs) = self.guarded(|system| system.spline_evaluator(g, t, n, side))?;
        let mut values = vec![0.0; spline_values(n)];
        for (value, &written) in values.iter_mut().zip(pairs.as_flattened()) {
            *value = written;
        }
        self.system.app.push(Entry::Return {
            name: "DCM_spline_evaluator".to_owned(),
            out: vec![Value::doubles(&values)],
            result: Some(Value::Int(ffi::DCM_bs_status::from(status).0.into())),
        });
        Ok(())
    }

    /// `DCM_enquire_spline` with the arrays of [`EnquiryArrays`], as `Runner::enquire_spline` calls it. Each array is not
    /// null, thus the core gets each mask bit as given. The pointer of a node in the arrays is its index in a table plus
    /// 1, and its log value is the number of the core node.
    fn enquire_spline(&mut self, geometry: u32, mask: u32) -> StepOutcome {
        const NAME: &str = "DCM_enquire_spline";
        let Some(g) = self.g_node(geometry, "enquire_spline") else {
            return Ok(());
        };
        let first = self.system.app.number(PortPointer::G(g));
        self.call(NAME, vec![first, Value::Int(mask.into())]);
        let enquiry = self.guarded(|system| system.enquire_spline(g, mask, u32::MAX))?;
        let mut arrays = EnquiryArrays::new();
        let mut data = arrays.data(mask);
        data.bad_mask = enquiry.bad;
        let table: RefCell<Vec<Id<GNode>>> = RefCell::new(Vec::new());
        let pointer = |node: Option<Id<GNode>>| {
            node.map_or(std::ptr::null_mut(), |g| {
                let mut table = table.borrow_mut();
                table.push(g);
                std::ptr::without_provenance_mut(table.len())
            })
        };
        let filled = arrays.fill(&mut data, &enquiry.fields, pointer);
        let table = table.into_inner();
        let app = &self.system.app;
        let logged = filled.and_then(|()| {
            arrays.values(&data, mask, |p| {
                table
                    .get(p.addr().wrapping_sub(1))
                    .map_or(Value::Null, |&g| app.number(PortPointer::G(g)))
            })
        });
        let result = Some(Value::Int(ffi::DCM_bs_status::from(enquiry.status).0.into()));
        match logged {
            Ok(out) => self.finish_with(NAME, out, result),
            Err(cause) => {
                self.finish_with(NAME, Vec::new(), result);
                self.system.app.push(Entry::Error {
                    context: "enquire_spline".to_owned(),
                    text: cause,
                });
            }
        }
        Ok(())
    }

    /// `DCM_replace_spline(ds, g, data)`, or `DCM_update_spline` with `update`, as the C runner records it: the
    /// result is the status, and the second mask of the data is an out value. O(n) in the control points.
    fn replace_spline(&mut self, geometry: u32, spline: &SplineSpec, update: bool) -> StepOutcome {
        let name = if update {
            "DCM_update_spline"
        } else {
            "DCM_replace_spline"
        };
        let Some(g) = self.g_node(geometry, "replace_spline") else {
            return Ok(());
        };
        let Some((nodes, values)) = self.spline_nodes(spline, "replace_spline") else {
            return Ok(());
        };
        let first = self.system.app.number(PortPointer::G(g));
        let args = match spline_args(first, spline, values) {
            Ok(args) => args,
            Err(error) => {
                self.not_done("replace_spline", error.to_string());
                return Ok(());
            }
        };
        let Some(scalars) = self.spline_scalars(spline, "replace_spline") else {
            return Ok(());
        };
        let Some(interp) = self.interp_arrays(spline, "replace_spline") else {
            return Ok(());
        };
        self.push_call(name, args);
        let input = SplineInput {
            knots: &spline.knots,
            cp_g_nodes: &nodes,
            cp_vectors: &spline.control_points,
            cp_weights: &spline.weights,
            interp: interp.input(),
            ..scalars
        };
        // `dimension_system::replace_spline` (0x39d950) and `update_spline` (0x39d3b0): `( %g DATA )`, the work, then
        // `( %g DATA ) : DCM_bs_status`, with the second mask in the second DATA (`DCM2_journal_bs_data`, 0x669930).
        let changed = self.guarded(|system| {
            let pointer = journal_pointer(system, g_handle(g)).addr();
            let journal_pointers = |system: &System<PortApp>, nodes: &[Option<Id<GNode>>]| -> Vec<usize> {
                nodes
                    .iter()
                    .map(|node| node.map_or(0, |node| journal_pointer(system, g_handle(node)).addr()))
                    .collect()
            };
            let controls = journal_pointers(system, input.cp_g_nodes);
            let conditions = journal_pointers(system, input.interp.g_nodes);
            let tol = system.globals.resolutions.relative;
            // `update_spline` (0x39d3b0) gives the spline info of the node data at each line, and `replace_spline`
            // (0x39d950) gives none.
            let info_before = if update { system.spline_info(g, &input) } else { None };
            let first = |l: &mut d3u::journal::Line<'_>| {
                l.pointer(pointer);
                spline_data_token(l, &input, &controls, &conditions, None, info_before, tol);
            };
            let work = |system: &mut System<PortApp>| {
                let changed = if update {
                    system.update_spline(g, Some(&input))
                } else {
                    system.replace_spline(g, Some(&input))
                };
                let info = if update { system.spline_info(g, &input) } else { None };
                (changed, info)
            };
            journal::api_call(system, name, first, work, |l, (changed, info)| {
                l.pointer(pointer);
                let second = Some(changed.bad_mask.unwrap_or(0));
                spline_data_token(l, &input, &controls, &conditions, second, *info, tol);
                let status = ffi::DCM_bs_status::from(changed.status).0;
                l.returning()
                    .enumeration(dcm_types::texts::DCM_bs_status(status), status);
            })
            .0
        })?;
        // The C runner gives a second mask of 0 before the call.
        self.system.app.push(Entry::Return {
            name: name.to_owned(),
            out: vec![Value::Int(changed.bad_mask.unwrap_or(0).into())],
            result: Some(Value::Int(ffi::DCM_bs_status::from(changed.status).0.into())),
        });
        Ok(())
    }

    /// Return the log value of a dimension node of the help parameter steps.
    fn dimension_number(&self, d: HelpDimension) -> Value {
        match d {
            HelpDimension::D(d) => self.system.app.number(PortPointer::D(d)),
            HelpDimension::R(r) => self.system.app.number(PortPointer::R(r)),
        }
    }

    /// Add the p node `id`: `DCM_parameter_node` or `DCM_parameter_node_at_end`, as the C runner records them. The
    /// port stops in the core (task B.2).
    fn add_p(&mut self, id: u32, parameter: &Parameter) -> StepOutcome {
        let ap = app_ptr(id);
        let d = match self.nodes.get(&parameter.dimension).copied() {
            Some(PortNode::D(Some(d))) => d,
            Some(PortNode::D(None)) => {
                self.not_done(
                    "add",
                    format!("the library gave a null node for {}", parameter.dimension),
                );
                return Ok(());
            }
            Some(_) => return Ok(()),
            None => {
                self.not_done("add", format!("the node {} is not in the system", parameter.dimension));
                return Ok(());
            }
        };
        if let Some(gid) = parameter.geometry {
            let Some(g) = self.g_node(gid, "add") else {
                return Ok(());
            };
            let args = vec![
                Value::App(id),
                self.system.app.number(PortPointer::G(g)),
                self.system.app.number(PortPointer::D(d)),
            ];
            self.call("DCM_parameter_node", args);
            // `dimension_system::parameter_node` (0x3a5ba0) takes the t node form with the manager globals byte +16.
            if self.system.create_t_nodes() {
                let added = self.guarded(|system| system.t_parameter_node(ap, g, d))?;
                self.finish_t(id, "DCM_parameter_node", added);
                return Ok(());
            }
            let added = self.guarded(|system| system.parameter_node(ap, g, d))?;
            self.finish_p(id, "DCM_parameter_node", added);
        } else {
            let end = parameter.end;
            let args = vec![
                Value::App(id),
                self.system.app.number(PortPointer::D(d)),
                Value::Int(end.into()),
            ];
            self.call("DCM_parameter_node_at_end", args);
            // `dimension_system::parameter_node` (0x3a5db0) takes the t node form with the manager globals byte +16.
            if self.system.create_t_nodes() {
                let added = self.guarded(|system| system.t_parameter_node_at_end(ap, d, end))?;
                self.finish_t(id, "DCM_parameter_node_at_end", added);
                return Ok(());
            }
            let added = self.guarded(|system| system.parameter_node_at_end(ap, d, end))?;
            self.finish_p(id, "DCM_parameter_node_at_end", added);
        }
        Ok(())
    }

    /// Record the return of the add function `name` of the p node `id`, and keep the p node.
    fn finish_p(&mut self, id: u32, name: &str, added: Option<Id<PNode>>) {
        let result = added.map_or(Value::Null, |p| self.system.app.number(PortPointer::P(p)));
        self.finish_return(name, Some(result));
        self.nodes.insert(id, PortNode::P(added));
    }

    /// Record the return of the add function `name` of the parameter node `id` that is a t node, and keep the node.
    fn finish_t(&mut self, id: u32, name: &str, added: Option<Id<GNode>>) {
        let result = added.map_or(Value::Null, |t| self.system.app.number(PortPointer::G(t)));
        self.finish_return(name, Some(result));
        self.nodes.insert(id, PortNode::T(added));
    }

    /// `DCM_add_dp(ds, ad, p1, p2)` for the dimension `id` between the p nodes `pair`, as the C runner records it. A
    /// null p node goes to the core as `None`.
    fn add_dp(&mut self, id: u32, pair: [u32; 2]) -> StepOutcome {
        if pair
            .iter()
            .any(|pid| matches!(self.nodes.get(pid), Some(PortNode::T(_))))
        {
            return self.add_dt(id, pair);
        }
        let mut p = [None; 2];
        for (slot, pid) in p.iter_mut().zip(pair) {
            let Some(PortNode::P(node)) = self.nodes.get(&pid).copied() else {
                self.not_done("add", format!("the node {pid} is not in the system"));
                return Ok(());
            };
            *slot = node;
        }
        let [p1, p2] = p;
        let mut args = vec![Value::App(id)];
        for node in p {
            args.push(node.map_or(Value::Null, |p| self.system.app.number(PortPointer::P(p))));
        }
        self.call("DCM_add_dp", args);
        let added = self.guarded(|system| system.add_dp(app_ptr(id), p1, p2))?;
        let result = added.map_or(Value::Null, |d| self.system.app.number(PortPointer::D(d)));
        self.finish_return("DCM_add_dp", Some(result));
        self.nodes.insert(id, PortNode::D(added));
        Ok(())
    }

    /// `DCM_add_dp(ds, ad, t1, t2)` for the dimension `id` between the parameter nodes `pair` that are t nodes:
    /// `dimension_system::add_d` (0x39fc50) with the manager globals byte +16 takes the two pointers as t nodes
    /// (`DCM2_idim_sys_manager::add_d`, 0xaf80f0). A null node goes to the core as `None`.
    fn add_dt(&mut self, id: u32, pair: [u32; 2]) -> StepOutcome {
        let mut t = [None; 2];
        for (slot, pid) in t.iter_mut().zip(pair) {
            let Some(PortNode::T(node)) = self.nodes.get(&pid).copied() else {
                self.not_done("add", format!("the node {pid} is not a t node of the system"));
                return Ok(());
            };
            *slot = node;
        }
        let [t1, t2] = t;
        let mut args = vec![Value::App(id)];
        for node in t {
            args.push(node.map_or(Value::Null, |g| self.system.app.number(PortPointer::G(g))));
        }
        self.call("DCM_add_dp", args);
        let added = self.guarded(|system| system.add_dt(app_ptr(id), t1, t2))?;
        let result = added.map_or(Value::Null, |d| self.system.app.number(PortPointer::D(d)));
        self.finish_return("DCM_add_dp", Some(result));
        self.nodes.insert(id, PortNode::D(added));
        Ok(())
    }

    /// `DCM_add_r(ds, ar, g)` for the dimension `id` on the geometry node `g`, as the C runner records it.
    fn add_r(&mut self, id: u32, g: Id<GNode>) -> StepOutcome {
        let args = vec![Value::App(id), self.system.app.number(PortPointer::G(g))];
        self.call("DCM_add_r", args);
        let added = self.guarded(|system| {
            let pointer = journal_pointer(system, g_handle(g)).addr();
            let mut added = None;
            journal::add_r(system, app_ptr(id).addr(), pointer, |s| {
                added = s.add_r(app_ptr(id), g);
                added.map_or(std::ptr::null_mut(), |r| journal_pointer(s, r_handle(r)))
            });
            added
        })?;
        let result = added.map_or(Value::Null, |r| self.system.app.number(PortPointer::R(r)));
        self.finish_return("DCM_add_r", Some(result));
        self.nodes.insert(id, PortNode::R(added));
        Ok(())
    }

    /// `DCM_evaluate(ds)`: the C wrapper (0x39ab90) gives no node list and `DCM_STANDARD_SOLVE`.
    fn evaluate(&mut self) -> StepOutcome {
        self.call("DCM_evaluate", Vec::new());
        let mode = ffi::DCM_solving_mode::from(SolvingMode::StandardSolve).0;
        let code = self.guarded(|system| {
            journal::evaluate(system, 0, None, mode, |s| {
                ffi::DCM_evaluation_type::from(s.evaluate(SolvingMode::StandardSolve)).0
            })
        })?;
        self.finish_return("DCM_evaluate", Some(Value::Int(code.into())));
        Ok(())
    }

    /// `DCM_re_evaluate(ds, flag)`: the C wrapper (0x39ac10) gives no node list, `flag != 0`, and
    /// `DCM_STANDARD_SOLVE`.
    fn re_evaluate(&mut self, flag: i32) -> StepOutcome {
        self.call("DCM_re_evaluate", vec![Value::Int(flag.into())]);
        let mode = ffi::DCM_solving_mode::from(SolvingMode::StandardSolve).0;
        let code = self.guarded(|system| {
            journal::re_evaluate(system, 0, None, flag, mode, |s| {
                ffi::DCM_evaluation_type::from(s.re_evaluate(flag != 0, SolvingMode::StandardSolve)).0
            })
        })?;
        self.finish_return("DCM_re_evaluate", Some(Value::Int(code.into())));
        Ok(())
    }

    /// `DCM_dynamic_evaluateg(ds, n, nodes, matrices, values, transformations, &result, option, mode)`, with the
    /// entries of the C runner: the count, the node pointers, each matrix, the values, the transformations, the option,
    /// and the mode. The return entry has the evaluation type and the dragging result as its output. The outer error
    /// is an error of the scenario.
    fn dynamic_evaluate(
        &mut self,
        drags: &[crate::scenario::Drag],
        option: &crate::scenario::EnumValue,
        mode: &crate::scenario::EnumValue,
    ) -> Result<StepOutcome, Error> {
        let option = option.resolve_int("DCM_dragging_option")?;
        let mode = mode.resolve_int("DCM_solving_mode")?;
        let mut input = Vec::with_capacity(drags.len());
        for drag in drags {
            let transformation = drag.transformation.resolve_int("DCM_dragging_transformation")?;
            let Some(node) = self.g_node(drag.id, "dynamic_evaluate") else {
                return Ok(Ok(()));
            };
            input.push(dcm_core::system::drag::Drag {
                node,
                matrix: drag.matrix,
                value: drag.value,
                transformation,
            });
        }
        let Ok(solving_mode) = SolvingMode::try_from(ffi::DCM_solving_mode(mode)) else {
            return Ok(Err(format!("the port has no solving mode {mode}")));
        };
        let count =
            i32::try_from(input.len()).map_err(|_| Error::new("the number of drags is too large for a C int"))?;
        let mut args = vec![Value::Int(count.into())];
        args.extend(
            input
                .iter()
                .map(|drag| self.system.app.number(PortPointer::G(drag.node))),
        );
        args.extend(input.iter().map(|drag| Value::doubles(drag.matrix.as_flattened())));
        args.push(Value::doubles(&input.iter().map(|drag| drag.value).collect::<Vec<_>>()));
        args.extend(input.iter().map(|drag| Value::Int(drag.transformation.into())));
        args.push(Value::Int(option.into()));
        args.push(Value::Int(mode.into()));
        self.call("DCM_dynamic_evaluateg", args);
        let solved = self.guarded(|system| {
            let nodes: Vec<usize> = input
                .iter()
                .map(|drag| journal_pointer(system, g_handle(drag.node)).addr())
                .collect();
            let matrices: Vec<[[f64; 3]; 3]> = input.iter().map(|drag| drag.matrix).collect();
            let values: Vec<f64> = input.iter().map(|drag| drag.value).collect();
            let kinds: Vec<i32> = input.iter().map(|drag| drag.transformation).collect();
            let output = [0_i32; 1];
            let args = journal::DragArguments {
                nodes: &nodes,
                matrices: &matrices,
                values: &values,
                transformations: &kinds,
                result: output.as_ptr().addr(),
                option,
                mode,
            };
            journal::dynamic_evaluate(system, &args, |s| {
                let (result, outcome) = s.dynamic_evaluate(&input, option, solving_mode);
                (
                    ffi::DCM_evaluation_type::from(result).0,
                    ffi::DCM_dragging_result::from(outcome).0,
                )
            })
        });
        let (code, outcome) = match solved {
            Ok(solved) => solved,
            Err(cause) => return Ok(Err(cause)),
        };
        self.system.app.push(Entry::Return {
            name: "DCM_dynamic_evaluateg".to_owned(),
            out: vec![Value::Int(outcome.into())],
            result: Some(Value::Int(code.into())),
        });
        Ok(Ok(()))
    }

    /// `DCM_undo_evaluation(ds, mode)`: `dimension_system::undo_evaluation` (0x3aabc0) calls the manager with the
    /// output. The port takes only the two values of `DCM_undo_mode`.
    fn undo_evaluation(&mut self, mode: i32) -> StepOutcome {
        let undo = UndoMode::try_from(ffi::DCM_undo_mode(mode))
            .map_err(|_| format!("the port has no undo for the DCM_undo_mode value {mode}"))?;
        self.call("DCM_undo_evaluation", vec![Value::Int(mode.into())]);
        self.guarded(|system| journal::undo_evaluation(system, mode, |s| s.undo_evaluation(undo)))?;
        self.finish_return("DCM_undo_evaluation", None);
        Ok(())
    }

    /// `fix` on the geometry `id`, or `DCM_fix_p` on the p node `id`. A null p node gets the record of the C runner.
    fn fix(&mut self, id: u32) -> StepOutcome {
        if let Some(PortNode::T(node)) = self.nodes.get(&id).copied() {
            // `dimension_system::fix(p_node *)` (0x3a6140) with the manager globals byte +16 takes the pointer as a g
            // node: `DCM2_idim_sys_manager::fix(g)` (0x692e70) of the t node.
            let Some(t) = node else {
                return Err(t_parameter_node_stop("DCM_fix_p of a null node"));
            };
            let args = vec![self.system.app.number(PortPointer::G(t))];
            self.call("DCM_fix_p", args);
            self.guarded(|system| system.fix(t))?;
            self.finish_return("DCM_fix_p", None);
            return Ok(());
        }
        if let Some(PortNode::P(Some(p))) = self.nodes.get(&id).copied() {
            let args = vec![self.system.app.number(PortPointer::P(p))];
            self.call("DCM_fix_p", args);
            self.guarded(|system| system.fix_p(p))?;
            self.finish_return("DCM_fix_p", None);
            return Ok(());
        }
        let Some(node) = self.g_node(id, "fix") else {
            return Ok(());
        };
        let args = vec![self.system.app.number(PortPointer::G(node))];
        self.call("DCM_fix", args);
        self.guarded(|system| {
            let pointer = journal_pointer(system, g_handle(node)).addr();
            journal::fix(system, pointer, |s| s.fix(node));
        })?;
        self.finish_return("DCM_fix", None);
        Ok(())
    }

    /// `DCM_constraint_balance(ds, &n1, &n2, &n3)` (0x39ade0), with the entries of the C runner: the return entry has
    /// the result and the three counts as its output.
    fn constraint_balance(&mut self) -> StepOutcome {
        const NAME: &str = "DCM_constraint_balance";
        self.call(NAME, Vec::new());
        let (code, counts) = self.guarded(|system| {
            let outputs = [0_i32; 3];
            let addresses = [0, 1, 2].map(|k| outputs[k..].as_ptr().addr());
            journal::constraint_balance(system, addresses, |s| {
                let (result, counts) = s.constraint_balance();
                (ffi::DCM_constraint_balance_result::from(result).0, counts)
            })
        })?;
        self.system.app.push(Entry::Return {
            name: NAME.to_owned(),
            out: counts.map(|n| Value::Int(n.into())).to_vec(),
            result: Some(Value::Int(code.into())),
        });
        Ok(())
    }

    /// `DCM_reset(ds, n)`: `dimension_system::reset` (0x3a88a0) calls the manager reset with (n ≠ 0, true).
    fn reset(&mut self, n: i32) -> StepOutcome {
        self.call("DCM_reset", vec![Value::Int(n.into())]);
        self.guarded(|system| journal::reset(system, n, |s| s.reset_manager(n != 0, true)))?;
        self.finish_return("DCM_reset", None);
        Ok(())
    }

    /// `DCM_set_option`: the public option `value`. The original ignores a value that it does not know. A change of
    /// an option with `post_change_reset` (0x3363a0) then resets the system with (false, false).
    fn set_option(&mut self, value: i32) -> StepOutcome {
        let option = DcmOption::try_from(ffi::DCM_option(value)).ok();
        self.call("DCM_set_option", vec![Value::Int(value.into())]);
        self.guarded(|system| {
            journal::set_option(system, value, |s| {
                if let Some(option) = option
                    && s.globals.options.set_public(option)
                {
                    s.reset_manager(false, false);
                }
            });
        })?;
        self.finish_return("DCM_set_option", None);
        Ok(())
    }

    /// `DCM_set_option2`: the raw value of a key. A key with `post_change_reset` then resets the system with (false,
    /// false), also when the value does not change.
    fn set_option2(&mut self, key: i32, value: i32) -> StepOutcome {
        self.call(
            "DCM_set_option2",
            vec![Value::Int(key.into()), Value::Int(value.into())],
        );
        let code = self.guarded(|system| {
            journal::set_option2(system, key, value, |s| {
                ffi::DCM_set_option_return::from(s.set_option2(key, value)).0
            })
        })?;
        self.finish_return("DCM_set_option2", Some(Value::Int(code.into())));
        Ok(())
    }
}

/// Return the log values of C `int` values.
fn ints(values: &[i32]) -> Vec<Value> {
    values.iter().map(|&value| Value::Int(value.into())).collect()
}

impl PortPlay {
    /// Add a return entry with output values.
    fn finish_with(&self, name: &str, out: Vec<Value>, result: Option<Value>) {
        self.system.app.push(Entry::Return {
            name: name.to_owned(),
            out,
            result,
        });
    }
}

/// Return the journal entry of `DCM_application_<letter>_pointer`: the method `dimension_system::application_pointer`
/// writes `DCM_application_pointer_<letter>` (0x3ace10 thru 0x3ad630).
fn application_entry(letter: char) -> &'static str {
    match letter {
        'g' => "DCM_application_pointer_g",
        'd' => "DCM_application_pointer_d",
        'r' => "DCM_application_pointer_r",
        'v' => "DCM_application_pointer_v",
        'e' => "DCM_application_pointer_e",
        _ => "DCM_application_pointer_p",
    }
}

/// Return the journal entry of `DCM_change_<letter>_pointer` (the name of the C function).
fn change_entry(letter: char) -> &'static str {
    match letter {
        'g' => "DCM_change_g_pointer",
        'd' => "DCM_change_d_pointer",
        'r' => "DCM_change_r_pointer",
        'v' => "DCM_change_v_pointer",
        'e' => "DCM_change_e_pointer",
        _ => "DCM_change_p_pointer",
    }
}

/// Return the journal entry of `DCM_last_evaluation_type_<letter>` (the name of the C function).
fn evaluation_type_entry(letter: char) -> &'static str {
    match letter {
        'g' => "DCM_last_evaluation_type_g",
        'd' => "DCM_last_evaluation_type_d",
        'r' => "DCM_last_evaluation_type_r",
        'v' => "DCM_last_evaluation_type_v",
        'e' => "DCM_last_evaluation_type_e",
        _ => "DCM_last_evaluation_type_p",
    }
}

/// Return the journal entry of `DCM_reset_<letter>` (the name of the C function).
fn reset_entry(letter: char) -> &'static str {
    match letter {
        'g' => "DCM_reset_g",
        'd' => "DCM_reset_d",
        'r' => "DCM_reset_r",
        'v' => "DCM_reset_v",
        'e' => "DCM_reset_e",
        _ => "DCM_reset_p",
    }
}

/// Return the letter of the kind of a node in the names of the C functions, for example `g` in
/// `DCM_application_g_pointer`.
fn kind_letter(object: PortPointer) -> char {
    match object {
        PortPointer::G(_) => 'g',
        PortPointer::D(_) => 'd',
        PortPointer::R(_) => 'r',
        PortPointer::V(_) => 'v',
        PortPointer::E(_) => 'e',
        PortPointer::P(_) => 'p',
        other => unreachable!("a step of an accessor gives a node, not {other:?}"),
    }
}

/// Return the object of a node of a walk.
const fn walked_pointer(node: Walked) -> PortPointer {
    match node {
        Walked::G(g) => PortPointer::G(g),
        Walked::V(v) => PortPointer::V(v),
        Walked::D(d) => PortPointer::D(d),
        Walked::R(r) => PortPointer::R(r),
        Walked::E(e) => PortPointer::E(e),
        Walked::P(p) => PortPointer::P(p),
    }
}

/// The address of an output buffer of a list in its first journal line. The C runner gives a buffer or a null array,
/// and the normal form of the journal writes each output pointer as `%OUT`, thus only a value that is not null counts.
static LIST_BUFFER: u8 = 0;

/// Write a `DCM_version_info` (0x6694f0): `{`, the three values, and `}`.
fn version_braces(l: &mut d3u::journal::Line<'_>, version: [i32; 3]) {
    l.token("{");
    for value in version {
        l.int(value);
    }
    l.token("}");
}

/// Write the contents of an output `DCM_version_info` (0x39c450): `&` with no space before the braces of
/// [`version_braces`].
fn version_contents(l: &mut d3u::journal::Line<'_>, version: [i32; 3]) {
    l.contents("{");
    for value in version {
        l.int(value);
    }
    l.token("}");
}

/// The address of an output buffer of a list in its first journal line: the buffer if the array is not null
/// (`present`), else null.
fn buffer_address(present: bool) -> usize {
    if present { (&raw const LIST_BUFFER).addr() } else { 0 }
}

/// The entries of the output arrays of a list that its second journal line writes: the first min(n, count) entries
/// of the node array, of the variable array, and of the array of the application pointers. An entry that the
/// original does not write stays null.
#[derive(Debug, Default)]
struct ListEntries {
    /// The journal pointer of each node
    nodes: Vec<usize>,
    /// The journal pointer of the variable of each d node or r node
    variables: Vec<usize>,
    /// The application pointer of each node
    apps: Vec<usize>,
}

impl ListEntries {
    /// The entries of `walk` that a list with the size `n` writes. O(n).
    fn of(system: &System<PortApp>, walk: &Walk, n: i32) -> Self {
        let count = usize::try_from(n.min(walk.count)).unwrap_or(0);
        let mut entries = Self {
            nodes: vec![0; count],
            variables: vec![0; count],
            apps: vec![0; count],
        };
        for (k, &(index, node, app)) in walk.written.iter().enumerate() {
            if index >= count {
                continue;
            }
            entries.nodes[index] = object_pointer(system, walked_pointer(node));
            entries.apps[index] = app.addr();
            if let Some(variable) = walk.variables.get(k).copied().flatten() {
                entries.variables[index] = object_pointer(system, walked_pointer(variable));
            }
        }
        entries
    }
}

/// Write an output array of a list in its second journal line: `[`, the entries, and `]` if the array is not null
/// (`present`), else `NULL`. A null entry writes `NULL`.
fn list_array(l: &mut d3u::journal::Line<'_>, present: bool, entries: &[usize]) {
    if !present {
        l.pointer(0);
        return;
    }
    l.token("[");
    for &entry in entries {
        l.pointer(entry);
    }
    l.token("]");
}

/// The list `entry` (`DCM_list_g_nodes`, `_e_`, `_v_`, `_d_`, or `_r_`) with its journal lines:
/// `dimension_system::list_g_nodes` (0x3abdd0), `list_e_nodes` (0x3ac670), `list_v_nodes` (0x3ac8f0), `list_d_nodes`
/// (0x3ac050), and `list_r_nodes` (0x3ac360). The first line has `n` and the buffers (with the buffer of the
/// variables for the d nodes and the r nodes). The second line has `n`, the first min(n, count) entries of each
/// buffer that is not null, `) :`, and the count. O(n) plus the walk.
fn list_journal(
    system: &mut System<PortApp>,
    entry: &'static str,
    n: i32,
    arrays: [bool; 3],
    with_variables: bool,
    run: impl FnOnce(&mut System<PortApp>) -> Walk,
) -> Walk {
    let first = |l: &mut d3u::journal::Line<'_>| {
        l.int(n).pointer(buffer_address(arrays[0]));
        if with_variables {
            l.pointer(buffer_address(arrays[1]));
        }
        l.pointer(buffer_address(arrays[2]));
    };
    let work = |system: &mut System<PortApp>| {
        let walk = run(system);
        let entries = ListEntries::of(system, &walk, n);
        (walk, entries)
    };
    let (walk, _) = journal::api_call(system, entry, first, work, |l, (walk, entries)| {
        l.int(n);
        list_array(l, arrays[0], &entries.nodes);
        if with_variables {
            list_array(l, arrays[1], &entries.variables);
        }
        list_array(l, arrays[2], &entries.apps);
        l.returning().int(walk.count);
    });
    walk
}

/// The singular list `entry` of the kind `kind` (`d`, `r`, or `e`) with its journal lines:
/// `dimension_system::list_singular_d_nodes` (0x3b81e0), `list_singular_r_nodes` (0x3b8480), and
/// `list_singular_e_nodes` (0x3b8720). The first line has the pointer of the count, `n`, and the two buffers. The
/// second line has the count, `n`, the first min(count, n) entries of each buffer that is not null, `) :`, and the
/// `DCM_dos_status`. O(n) plus the walk.
fn singular_journal(
    system: &mut System<PortApp>,
    entry: &'static str,
    n: i32,
    arrays: [bool; 2],
    kind: char,
) -> dcm_core::system::enquiries::SingularList {
    let first = |l: &mut d3u::journal::Line<'_>| {
        l.pointer(buffer_address(true)).int(n);
        l.pointer(buffer_address(arrays[0])).pointer(buffer_address(arrays[1]));
    };
    let work = |system: &mut System<PortApp>| {
        let list = match kind {
            'd' => system.list_singular_d_nodes(n),
            'r' => system.list_singular_r_nodes(n),
            _ => system.list_singular_e_nodes(n),
        };
        let entries = ListEntries::of(system, &list.walk, n);
        (list, entries)
    };
    let (list, _) = journal::api_call(system, entry, first, work, |l, (list, entries)| {
        l.int(list.walk.count).int(n);
        list_array(l, arrays[0], &entries.nodes);
        list_array(l, arrays[1], &entries.apps);
        l.returning();
        l.enumeration(dcm_types::texts::DCM_dos_status(list.status), list.status);
    });
    list
}

/// The journal entry of the walk `DCM_get_<to>_of_<from>` if its journal lines have a port, else `None`.
///
/// The methods of `dimension_system` (0x3ad800 thru 0x3b07c0) write the node, the count (for a walk with a count),
/// and the two buffers in the first line. The second line has the node, the count, the first min(n, count) entries
/// of each buffer that is not null (all the entries for a walk with no count), `) :`, and the count. The walks of the
/// p nodes have the same lines (measured in the journals of the API profile).
///
/// `get_g_of_r` (0x3aeeb0) and `get_s_of_g` (0x3ae500) write `contents` (0xb6e610) of the two buffers in the second
/// line: `&` and the first entry, or `NULL` for a null buffer or for the count 0. Refer to [`is_contents_walk`].
const fn get_entry(to: char, from: char) -> Option<&'static str> {
    Some(match (to, from) {
        ('g', 'r') => "DCM_get_g_of_r",
        ('s', 'g') => "DCM_get_s_of_g",
        ('d', 'g') => "DCM_get_d_of_g",
        ('d', 'v') => "DCM_get_d_of_v",
        ('e', 'g') => "DCM_get_e_of_g",
        ('e', 'v') => "DCM_get_e_of_v",
        ('g', 'd') => "DCM_get_g_of_d",
        ('g', 'e') => "DCM_get_g_of_e",
        ('g', 'g') => "DCM_get_g_of_g",
        ('r', 'g') => "DCM_get_r_of_g",
        ('r', 'v') => "DCM_get_r_of_v",
        ('v', 'd') => "DCM_get_v_of_d",
        ('v', 'e') => "DCM_get_v_of_e",
        ('v', 'r') => "DCM_get_v_of_r",
        ('d', 'p') => "DCM_get_d_of_p",
        ('e', 'p') => "DCM_get_e_of_p",
        ('p', 'd') => "DCM_get_p_of_d",
        ('p', 'e') => "DCM_get_p_of_e",
        ('p', 'g') => "DCM_get_p_of_g",
        ('g', 'p') => "DCM_get_g_of_p",
        _ => return None,
    })
}

/// Return `true` for a walk whose second journal line writes `contents` of its buffers (`get_g_of_r` and
/// `get_s_of_g`).
const fn is_contents_walk(to: char, from: char) -> bool {
    matches!((to, from), ('g', 'r') | ('s', 'g'))
}

/// `DCM2_journal_bs_data(j, data, true, second, info, tol)` (0x669930) of the data of `DCM_replace_spline` and
/// `DCM_update_spline`. O(n + m) in the control points and the m conditions.
///
/// The tokens: `&(`, the names of the set bits 0 thru 24 of the mask in `[ ]`, the second mask (+4) in `[ ]` for the
/// second line (`second`), the enum fields of the set bits 0 thru 5, the degree (with DEGREE), the knots (`degree +
/// n + 1` values), the number n of control points (with CP_N), the control g nodes (`controls`, the journal pointers,
/// 0 for a null pointer), the control vectors (`2 n` values), the weights (n values), `interp_n` (with INTERP_N), the
/// condition g nodes (`conditions`), the v nodes (`2 m` pointers), the vectors (`2 m` values), the parameters (m
/// values, one more for a periodic spline), the types, the weights, the durations, and `)`. A null array writes
/// `NULL`, or `ERROR-> NULL` if its count is not 0 (`pointer_error`, 0xb6e4c0).
///
/// The counts: the degree is the degree of the data, else the order of `info` − 1, else −1. The periodicity is the
/// periodicity of the data, else the flag of `info`, else 0. n is `cp_n` of the data with CP_N, else the control
/// points of `info`. With no `info` and no CP_N, n is −1, or with INTERP_N and INTERP_PARAMETERS the number of points
/// of the groups of equal parameters (refer to [`condition_points`]) + the degree for a periodic spline. m is
/// `interp_n` of the data with INTERP_N, else the conditions of `info`, else −1.
///
/// With INTERP_TYPES, the condition g nodes are the g nodes of the `G_COI` conditions and null for the types 0 and 2
/// thru 6 (a temporary array).
///
/// # Panics
///
/// For CP_FREEDOMS, the statuses, the d statuses, the bit 0x400000, and SCALE_DIRECTION (the port has no values of
/// these fields), for a v node that is not null, for a type more than 6 with INTERP_G_NODES and INTERP_TYPES (the
/// original writes an unset entry of a new array): task B.7, part a. For an array that is shorter than its count: the
/// original reads after the end of the array.
fn spline_data_token(
    l: &mut d3u::journal::Line<'_>,
    data: &SplineInput<'_>,
    controls: &[usize],
    conditions: &[usize],
    second: Option<u32>,
    info: Option<SplineInfo>,
    tol: f64,
) {
    use dcm_core::system::spline::bits;
    use dcm_types::texts;
    /// The bits that the writer reads: 0 thru 24.
    const MASK_BITS: u32 = 0x1FF_FFFF;
    /// The fields with no values in the port.
    const UNPORTED: u32 = bits::CP_FREEDOMS | 0x00E0_0000 | bits::SCALE_DIRECTION;
    let mask = data.mask;
    assert!(
        mask & UNPORTED == 0,
        "DCM2_journal_bs_data (0x669930) of the mask {mask:#x}: CP_FREEDOMS, the statuses, and the scale direction \
         have no port (task B.7, part a)"
    );
    // A null array: `NULL`, or `ERROR-> NULL` for a count that is not 0.
    let null = |l: &mut d3u::journal::Line<'_>, count: i64| {
        if count == 0 {
            l.pointer(0);
        } else {
            l.token("ERROR->").token("NULL");
        }
    };
    // The first `count` values of an array (`D3U_jarray_double`, 0xb6ee20). A negative count writes no value.
    let doubles = |l: &mut d3u::journal::Line<'_>, bit: u32, values: &[f64], count: i64| {
        if data.given & bit == 0 {
            null(l, count);
            return;
        }
        let n = usize::try_from(count).unwrap_or(0);
        assert!(
            values.len() >= n,
            "DCM2_journal_bs_data (0x669930) reads {n} values of an array of {} values",
            values.len()
        );
        l.token("[");
        for &value in &values[..n] {
            l.double(value);
        }
        l.token("]");
    };
    l.token("&(").bits(mask & MASK_BITS, texts::DCM_bs_data_mask);
    if let Some(second) = second {
        l.bits(second & MASK_BITS, texts::DCM_bs_data_mask);
    }
    /// The text function of a C enum.
    type Text = fn(i32) -> Option<&'static str>;
    let fields: [(u32, i32, Text); 6] = [
        (bits::RIGIDITY, data.rigidity, texts::DCM_bs_rigidity),
        (bits::PERIODICITY, data.periodicity, texts::DCM_bs_periodicity),
        (bits::RATIONALITY, data.rationality, texts::DCM_bs_rationality),
        (bits::DEPENDENCE, data.dependence, texts::DCM_bs_dependence),
        (bits::SOLVING_MODE, data.solving_mode, texts::DCM_bs_solving_mode),
        (
            bits::PARAMETERISATION,
            data.parameterisation,
            texts::DCM_bs_parameterisation,
        ),
    ];
    for (bit, value, text) in fields {
        if mask & bit != 0 {
            l.enumeration(text(value), value);
        }
    }
    let degree = if mask & bits::DEGREE != 0 {
        l.int(data.degree);
        i64::from(data.degree)
    } else {
        info.map_or(-1, |info| i64::from(info.order) - 1)
    };
    let periodic = if mask & bits::PERIODICITY != 0 {
        data.periodicity == 1
    } else {
        info.is_some_and(|info| info.periodic)
    };
    let interp_n = mask & bits::INTERP_N != 0;
    let cp_n = if mask & bits::CP_N != 0 {
        i64::from(data.cp_n)
    } else if let Some(info) = info {
        i64::from(info.control_points)
    } else if mask & (bits::INTERP_N | bits::INTERP_PARAMETERS) == bits::INTERP_N | bits::INTERP_PARAMETERS {
        let points = condition_points(data, tol);
        if periodic { points + degree } else { points }
    } else {
        -1
    };
    let m = if interp_n {
        i64::from(data.interp_n)
    } else {
        info.map_or(-1, |info| i64::from(info.conditions))
    };
    if mask & bits::KNOT_VECTOR != 0 {
        doubles(l, bits::KNOT_VECTOR, data.knots, degree + cp_n + 1);
    }
    if mask & bits::CP_N != 0 {
        l.int(data.cp_n);
    }
    // An array of journal pointers (`D3U_jarray_void_cptr`).
    let pointers = |l: &mut d3u::journal::Line<'_>, bit: u32, values: &[usize], count: i64| {
        if data.given & bit == 0 {
            null(l, count);
            return;
        }
        let n = usize::try_from(count).unwrap_or(0);
        assert!(
            values.len() >= n,
            "DCM2_journal_bs_data (0x669930) reads {n} pointers of an array of {}",
            values.len()
        );
        l.token("[");
        for &pointer in &values[..n] {
            l.pointer(pointer);
        }
        l.token("]");
    };
    // An array of enum values (`jarray_itype`, `jarray_iduration`).
    let enums = |l: &mut d3u::journal::Line<'_>, bit: u32, values: &[i32], count: i64, text: Text| {
        if data.given & bit == 0 {
            null(l, count);
            return;
        }
        let n = usize::try_from(count).unwrap_or(0);
        assert!(
            values.len() >= n,
            "DCM2_journal_bs_data (0x669930) reads {n} enum values of an array of {}",
            values.len()
        );
        l.token("[");
        for &value in &values[..n] {
            l.enumeration(text(value), value);
        }
        l.token("]");
    };
    if mask & bits::CP_G_NODES != 0 {
        pointers(l, bits::CP_G_NODES, controls, cp_n);
    }
    if mask & bits::CP_VECTORS != 0 {
        doubles(l, bits::CP_VECTORS, data.cp_vectors.as_flattened(), 2 * cp_n);
    }
    if mask & bits::CP_WEIGHTS != 0 {
        doubles(l, bits::CP_WEIGHTS, data.cp_weights, cp_n);
    }
    if interp_n {
        l.int(data.interp_n);
    }
    let typed = mask & bits::INTERP_TYPES != 0;
    if mask & bits::INTERP_G_NODES != 0 {
        if typed {
            // The temporary array of the `G_COI` g nodes: the original allocates it and reads the types with no test
            // of the pointer.
            let n = usize::try_from(m).unwrap_or(0);
            let nodes: Vec<usize> = data.interp.types[..n]
                .iter()
                .zip(conditions)
                .map(|(&kind, &pointer)| {
                    assert!(
                        kind <= 6,
                        "DCM2_journal_bs_data (0x669930) writes an unset entry for the condition type {kind} (task B.7, \
                         part a)"
                    );
                    if kind == 1 { pointer } else { 0 }
                })
                .collect();
            l.token("[");
            for pointer in nodes {
                l.pointer(pointer);
            }
            l.token("]");
        } else {
            pointers(l, bits::INTERP_G_NODES, conditions, m);
        }
    }
    if mask & bits::INTERP_V_NODES != 0 {
        assert!(
            !data.interp.v_nodes.contains(&true),
            "DCM2_journal_bs_data (0x669930) of a v node that is not null (task B.7, part a)"
        );
        let nulls = vec![0; data.interp.v_nodes.len()];
        pointers(l, bits::INTERP_V_NODES, &nulls, 2 * m);
    }
    if mask & bits::INTERP_VECTORS != 0 {
        doubles(l, bits::INTERP_VECTORS, data.interp.vectors.as_flattened(), 2 * m);
    }
    if mask & bits::INTERP_PARAMETERS != 0 {
        doubles(
            l,
            bits::INTERP_PARAMETERS,
            data.interp.parameters,
            m + i64::from(periodic),
        );
    }
    if typed {
        enums(l, bits::INTERP_TYPES, data.interp.types, m, texts::DCM_bs_itype);
    }
    if mask & bits::INTERP_WEIGHTS != 0 {
        doubles(l, bits::INTERP_WEIGHTS, data.interp.weights, m);
    }
    if mask & bits::INTERP_DURATIONS != 0 {
        enums(
            l,
            bits::INTERP_DURATIONS,
            data.interp.durations,
            m,
            texts::DCM_bs_iduration,
        );
    }
    l.token(")");
}

/// The mask bits of the pointer fields that `DCM2_journal_bs_data(j, data, false, ..)` (0x669930) writes as raw
/// addresses, in the sequence of the writer: the knots (+40), the control g nodes (+56), the control vectors (+64), the
/// weights (+72), the freedoms (+80), and the interpolation g nodes (+96), v nodes (+104), vectors (+112), parameters
/// (+120), types (+128), weights (+136), durations (+144), statuses (+152), and d statuses (+168).
const RAW_POINTER_BITS: [u32; 14] = [
    0x80, 0x200, 0x400, 0x800, 0x1000, 0x4000, 0x8000, 0x1_0000, 0x2_0000, 0x4_0000, 0x8_0000, 0x10_0000, 0x20_0000,
    0x80_0000,
];

/// `DCM2_journal_bs_data(j, data, false, false, info, tol)` (0x669930): the data of the first journal line of
/// `DCM_enquire_spline` (0x39db60), before the library writes the fields. The tokens: `&(`, the names of the set bits 0
/// thru 24 of the mask in `[ ]`, then for each bit of [`RAW_POINTER_BITS`] in the mask the raw address of its array
/// (`address(bit)`, 0 for a null pointer, which writes `NULL`), and `)`. This branch writes no scalar field and does
/// not read `info`. The addresses are the output arrays of the application, thus the normal form of the journal
/// writes them as `%OUT` (refer to [`crate::journal`]). O(1).
fn raw_spline_data_token(l: &mut d3u::journal::Line<'_>, mask: u32, address: impl Fn(u32) -> usize) {
    /// The bits that the writer reads: 0 thru 24.
    const MASK_BITS: u32 = 0x1FF_FFFF;
    l.token("&(").bits(mask & MASK_BITS, dcm_types::texts::DCM_bs_data_mask);
    for bit in RAW_POINTER_BITS {
        if mask & bit != 0 {
            l.pointer(address(bit));
        }
    }
    l.token(")");
}

/// The number of control points of the conditions in `DCM2_journal_bs_data` (0x669930) with no spline info: for each
/// group of the next conditions whose parameter is at most t + (|t| + 1) tol (the parameter t of the first condition
/// of the group), the freedoms f of the group ([`dcm_core::system::spline_interp::n_dof`] of the types, or of `COI`
/// with no INTERP_TYPES) give (f − 1) / 2 + 1 points if f > 0. O(m) in the m conditions.
///
/// # Panics
///
/// For a NaN parameter: the loop of the original does not end.
fn condition_points(data: &SplineInput<'_>, tol: f64) -> i64 {
    use dcm_core::system::spline::bits;
    let n = usize::try_from(data.interp_n).unwrap_or(0);
    let params = data.interp.parameters;
    let typed = data.mask & bits::INTERP_TYPES != 0;
    let mut points = 0;
    let mut i = 0;
    while i < n {
        let t = params[i];
        assert!(
            !t.is_nan(),
            "DCM2_journal_bs_data (0x669930) of a NaN parameter does not end"
        );
        let margin = (t.abs() + 1.0) * tol;
        let mut freedoms = 0;
        let mut j = i;
        while j < n && margin >= params[j] - t {
            let kind = if typed { data.interp.types[j] } else { 0 };
            freedoms += dcm_core::system::spline_interp::n_dof(kind);
            j += 1;
        }
        if freedoms > 0 {
            points += i64::from((freedoms - 1) / 2 + 1);
        }
        i = j;
    }
    points
}

/// Write `contents` of an output buffer of pointers (0xb6e610): `NULL` for a null buffer (`present` false) or for a
/// walk with no entry (the methods give a null buffer for the count 0), else `&` and the first entry (`&NULL` for a
/// null entry).
fn contents_token(l: &mut d3u::journal::Line<'_>, present: bool, count: i32, entries: &[usize]) {
    if !present || count == 0 {
        l.pointer(0);
        return;
    }
    match entries.first().copied().unwrap_or(0) {
        0 => l.contents("NULL"),
        pointer => l.contents(&format!("%{pointer:#x}")),
    };
}

/// Return the walk node of the object of a node, or `None` for a p node. O(1).
const fn port_walked(object: PortPointer) -> Option<Walked> {
    match object {
        PortPointer::G(g) => Some(Walked::G(g)),
        PortPointer::V(v) => Some(Walked::V(v)),
        PortPointer::D(d) => Some(Walked::D(d)),
        PortPointer::R(r) => Some(Walked::R(r)),
        PortPointer::E(e) => Some(Walked::E(e)),
        _ => None,
    }
}

/// Do the walk `DCM_get_<to>_of_<kind of object>` of the port with the count `n`. `name` is the name of the C
/// function. A pair of letters with no function in [`WALKS`] does not come here.
fn walk_of(system: &System<PortApp>, object: PortPointer, to: char, n: i32, name: &str) -> Walk {
    match (to, object) {
        ('d', PortPointer::G(g)) => system.get_d_of_g(g, n),
        ('d', PortPointer::V(v)) => system.get_d_of_v(v, n),
        ('e', PortPointer::G(g)) => system.get_e_of_g(g, n),
        ('e', PortPointer::V(v)) => system.get_e_of_v(v, n),
        ('g', PortPointer::D(d)) => system.get_g_of_d(d, n),
        ('g', PortPointer::E(e)) => system.get_g_of_e(e, n),
        ('g', PortPointer::G(g)) => system.get_g_of_g(g, n),
        ('g', PortPointer::R(r)) => system.get_g_of_r(r),
        ('p', PortPointer::D(d)) => system.get_p_of_d(d, n),
        ('p', PortPointer::E(e)) => system.get_p_of_e(e, n),
        ('p', PortPointer::G(g)) => system.get_p_of_g(g, n),
        ('r', PortPointer::G(g)) => system.get_r_of_g(g, n),
        ('r', PortPointer::V(v)) => system.get_r_of_v(v),
        ('s', PortPointer::G(g)) => system.get_s_of_g(g),
        ('v', PortPointer::D(d)) => system.get_v_of_d(d),
        ('v', PortPointer::E(e)) => system.get_v_of_e(e, n),
        ('v', PortPointer::R(r)) => system.get_v_of_r(r),
        ('d', PortPointer::P(p)) => system.get_d_of_p(p, n),
        ('e', PortPointer::P(p)) => system.get_e_of_p(p, n),
        ('g', PortPointer::P(p)) => system.get_g_of_p(p),
        _ => unreachable!("the walk {name} is in the list WALKS"),
    }
}

/// The steps of the accessors: `application_pointer`, `change_pointer`, and `last_evaluation_type`, as the C runner
/// records them.
impl PortPlay {
    /// Return the object of the live node of an id, or record why the runner does not do the step, with the texts of
    /// the C runner. The error is the stop of a parameter node that is a t node.
    fn live_object(&self, id: u32, op: &str) -> Result<Option<PortPointer>, String> {
        let object = match self.nodes.get(&id).copied() {
            Some(PortNode::G(Some(g))) => PortPointer::G(g),
            Some(PortNode::D(Some(d))) => PortPointer::D(d),
            Some(PortNode::R(Some(r))) => PortPointer::R(r),
            Some(PortNode::E(Some(e))) => PortPointer::E(e),
            Some(PortNode::V(v)) => PortPointer::V(v),
            Some(PortNode::P(Some(p))) => PortPointer::P(p),
            Some(PortNode::T(Some(_))) => return Err(t_parameter_node_stop(&format!("the step {op}"))),
            Some(_) => {
                self.not_done(op, format!("the library gave a null node for {id}"));
                return Ok(None);
            }
            None => {
                self.not_done(op, format!("the node {id} is not in the system"));
                return Ok(None);
            }
        };
        Ok(Some(object))
    }

    /// The step `application_pointer`: `DCM_application_*_pointer` by the kind of the node.
    fn application_pointer(&mut self, id: u32) -> StepOutcome {
        let Some(object) = self.live_object(id, "application_pointer")? else {
            return Ok(());
        };
        let letter = kind_letter(object);
        let name = format!("DCM_application_{letter}_pointer");
        self.call(&name, vec![self.system.app.number(object)]);
        let app = self.guarded(|system| {
            let pointer = object_pointer(system, object);
            let mut app = dcm_types::AppPtr::NULL;
            journal::application_pointer(system, application_entry(letter), pointer, |system| {
                app = match object {
                    PortPointer::G(g) | PortPointer::V(g) => system.application_pointer_g(g),
                    PortPointer::D(d) => system.application_pointer_d(d),
                    PortPointer::R(r) => system.application_pointer_r(r),
                    PortPointer::E(e) => system.application_pointer_e(e),
                    PortPointer::P(p) => system.application_pointer_p(p),
                    other => unreachable!("the step gives a node, not {other:?}"),
                };
                app.as_raw()
            });
            app
        })?;
        let value = self.system.app.app_value(app);
        self.finish_return(&name, Some(value));
        Ok(())
    }

    /// The step `change_pointer`: `DCM_change_*_pointer` by the kind of the node, with the application pointer of the
    /// id `app`.
    fn change_pointer(&mut self, id: u32, app: u32) -> StepOutcome {
        let Some(object) = self.live_object(id, "change_pointer")? else {
            return Ok(());
        };
        let name = format!("DCM_change_{}_pointer", kind_letter(object));
        self.call(&name, vec![self.system.app.number(object), Value::App(app)]);
        let to = app_ptr(app);
        let entry = change_entry(kind_letter(object));
        self.guarded(|system| {
            let pointer = object_pointer(system, object);
            journal::change_pointer(system, entry, pointer, to.addr(), |system| match object {
                PortPointer::G(g) | PortPointer::V(g) => system.change_pointer_g(g, to),
                PortPointer::D(d) => system.change_pointer_d(d, to),
                PortPointer::R(r) => system.change_pointer_r(r, to),
                PortPointer::E(e) => system.change_pointer_e(e, to),
                PortPointer::P(p) => system.change_pointer_p(p, to),
                other => unreachable!("the step gives a node, not {other:?}"),
            });
        })?;
        self.finish_return(&name, None);
        Ok(())
    }

    /// The step `last_evaluation_type`: `DCM_last_evaluation_type`, or `DCM_last_evaluation_type_*` by the kind of the
    /// node.
    fn last_evaluation_type(&mut self, id: Option<u32>) -> StepOutcome {
        let Some(id) = id else {
            const NAME: &str = "DCM_last_evaluation_type";
            self.call(NAME, Vec::new());
            let result = self.guarded(|system| {
                journal::last_evaluation_type(system, NAME, None, |s| s.last_evaluation_type() as i32)
            })?;
            self.finish_return(NAME, Some(Value::Int(result.into())));
            return Ok(());
        };
        let Some(object) = self.live_object(id, "last_evaluation_type")? else {
            return Ok(());
        };
        let name = format!("DCM_last_evaluation_type_{}", kind_letter(object));
        self.call(&name, vec![self.system.app.number(object)]);
        let entry = evaluation_type_entry(kind_letter(object));
        let result = self.guarded(|system| {
            let pointer = object_pointer(system, object);
            journal::last_evaluation_type(system, entry, Some(pointer), |system| match object {
                PortPointer::G(g) | PortPointer::V(g) => system.last_evaluation_type_g(g),
                PortPointer::D(d) => system.last_evaluation_type_d(d),
                PortPointer::R(r) => system.last_evaluation_type_r(r),
                PortPointer::E(e) => system.last_evaluation_type_e(e),
                PortPointer::P(p) => system.last_evaluation_type_p_api(p),
                other => unreachable!("the step gives a node, not {other:?}"),
            })
        })?;
        self.finish_return(&name, Some(Value::Int(result.into())));
        Ok(())
    }

    /// The step `get_nodes`: the walk `DCM_get_<to>_of_<kind of the node>`, as the C runner records it. `arrays`
    /// gives `false` for a null array: the nodes first, then the application pointers.
    fn get_nodes(&mut self, id: u32, to: char, n: i32, arrays: [bool; 2]) -> StepOutcome {
        let Some(object) = self.live_object(id, "get_nodes")? else {
            return Ok(());
        };
        let from = kind_letter(object);
        let Some(&(_, _, counted)) = WALKS.iter().find(|walk| walk.0 == to && walk.1 == from) else {
            self.not_done(
                "get_nodes",
                format!("the library has no function DCM_get_{to}_of_{from}"),
            );
            return Ok(());
        };
        let name = format!("DCM_get_{to}_of_{from}");
        let mut args = vec![self.system.app.number(object)];
        if counted {
            args.push(Value::Int(n.into()));
        }
        args.extend(arrays.map(|array| Value::Int(i64::from(array))));
        let entry = get_entry(to, from);
        if entry.is_some() {
            self.system.app.push(Entry::Call {
                name: name.clone(),
                args,
            });
        } else {
            self.call(&name, args);
        }
        let walk = self.guarded(|system| match entry {
            Some(entry) => {
                let pointer = object_pointer(system, object);
                // A walk with no count writes all its entries in the second line.
                let limit = if counted { n } else { i32::MAX };
                let first = |l: &mut d3u::journal::Line<'_>| {
                    l.pointer(pointer);
                    if counted {
                        l.int(n);
                    }
                    l.pointer(buffer_address(arrays[0])).pointer(buffer_address(arrays[1]));
                };
                let work = |system: &mut System<PortApp>| {
                    let walk = walk_of(system, object, to, n, &name);
                    let entries = ListEntries::of(system, &walk, limit);
                    (walk, entries)
                };
                let contents = is_contents_walk(to, from);
                let (walk, _) = journal::api_call(system, entry, first, work, |l, (walk, entries)| {
                    l.pointer(pointer);
                    if counted {
                        l.int(n);
                    }
                    if contents {
                        contents_token(l, arrays[0], walk.count, &entries.nodes);
                        contents_token(l, arrays[1], walk.count, &entries.apps);
                    } else {
                        list_array(l, arrays[0], &entries.nodes);
                        list_array(l, arrays[1], &entries.apps);
                    }
                    l.returning().int(walk.count);
                });
                walk
            }
            None => walk_of(system, object, to, n, &name),
        })?;
        let mut slots: [[Value; WALK_BUFFER]; 2] = std::array::from_fn(|_| std::array::from_fn(|_| Value::Null));
        for &(index, node, app) in &walk.written {
            if arrays[0] {
                slots[0][index] = self.system.app.number(walked_pointer(node));
            }
            if arrays[1] {
                slots[1][index] = self.system.app.app_value(app);
            }
        }
        let out = slots.into_iter().flatten().collect();
        self.finish_with(&name, out, Some(Value::Int(walk.count.into())));
        Ok(())
    }

    /// The step `set_label`: `DCM_set_<kind>_label` of the port, as the C runner records it.
    fn set_label(&mut self, id: u32, text: Option<&str>) -> StepOutcome {
        let Some(object) = self.live_object(id, "set_label")? else {
            return Ok(());
        };
        let text = text
            .map(std::ffi::CString::new)
            .transpose()
            .map_err(|error| format!("the label of the node {id} has a zero byte: {error}"))?;
        let name = format!("DCM_set_{}_label", kind_letter(object));
        let argument = text
            .as_ref()
            .map_or(Value::Null, |text| Value::Text(text.to_string_lossy().into_owned()));
        let args = vec![self.system.app.number(object), argument];
        self.system.app.push(Entry::Call {
            name: name.clone(),
            args,
        });
        let entry = match port_walked(object) {
            Some(Walked::G(_)) => "DCM_set_g_label",
            Some(Walked::D(_)) => "DCM_set_d_label",
            Some(Walked::R(_)) => "DCM_set_r_label",
            Some(Walked::V(_)) => "DCM_set_v_label",
            Some(Walked::E(_)) => "DCM_set_e_label",
            Some(Walked::P(_)) | None => "DCM_set_p_label",
        };
        // `dimension_system::set_label` (0x3a28d0 thru 0x3a3010): `( %node "text" )` (`quote`, `NULL` for no text),
        // then the node and the label after the call (`text_label`, slot 2 of the node, `NULL` for no label). The form
        // of a p node writes the same lines (measured in the journals of the API profile).
        self.guarded(|system| {
            let pointer = object_pointer(system, object);
            let first = |l: &mut d3u::journal::Line<'_>| {
                l.pointer(pointer).quoted(text.as_deref().map(CStr::to_bytes));
            };
            let work = |system: &mut System<PortApp>| match (port_walked(object), object) {
                (Some(node), _) => {
                    system.set_label(node, text.as_deref());
                    system.label(node).map(<[u8]>::to_vec)
                }
                (None, PortPointer::P(p)) => {
                    system.set_p_label(p, text.as_deref());
                    system.p_labels.get(&p).cloned()
                }
                (None, other) => unreachable!("a step set_label gives a node, not {other:?}"),
            };
            journal::api_call(system, entry, first, work, |l, label| {
                l.pointer(pointer).quoted(label.as_deref());
            });
        })?;
        self.finish_return(&name, None);
        Ok(())
    }

    /// The step `reset_node`: `DCM_reset_<kind>` of the port, as the C runner records it.
    fn reset_node(&mut self, id: u32) -> StepOutcome {
        let Some(object) = self.live_object(id, "reset_node")? else {
            return Ok(());
        };
        let name = format!("DCM_reset_{}", kind_letter(object));
        self.call(&name, vec![self.system.app.number(object)]);
        let entry = reset_entry(kind_letter(object));
        self.guarded(|system| {
            let pointer = object_pointer(system, object);
            journal::reset_node(system, entry, pointer, |system| match (port_walked(object), object) {
                (Some(node), _) => system.reset_node(node),
                (None, PortPointer::P(p)) => system.reset_p(p),
                (None, _) => panic!("DCM_reset_{} of this kind of node has no port", kind_letter(object)),
            });
        })?;
        self.finish_return(&name, None);
        Ok(())
    }

    /// The step `list_nodes`: the list `DCM_list_<kind>_nodes` of the port, as the C runner records it. `arrays`
    /// gives `false` for a null array: the nodes, the variables, and the application pointers.
    fn list_nodes(&mut self, kind: char, n: i32, arrays: [bool; 3]) -> StepOutcome {
        if !"gevpdr".contains(kind) {
            self.not_done(
                "list_nodes",
                format!("the library has no function DCM_list_{kind}_nodes"),
            );
            return Ok(());
        }
        let with_variables = matches!(kind, 'd' | 'r');
        let name = format!("DCM_list_{kind}_nodes");
        let mut args = vec![Value::Int(n.into()), Value::Int(i64::from(arrays[0]))];
        if with_variables {
            args.push(Value::Int(i64::from(arrays[1])));
        }
        args.push(Value::Int(i64::from(arrays[2])));
        let entry = match kind {
            'g' => Some("DCM_list_g_nodes"),
            'e' => Some("DCM_list_e_nodes"),
            'v' => Some("DCM_list_v_nodes"),
            'd' => Some("DCM_list_d_nodes"),
            'r' => Some("DCM_list_r_nodes"),
            'p' => Some("DCM_list_p_nodes"),
            _ => None,
        };
        if entry.is_some() {
            self.system.app.push(Entry::Call {
                name: name.clone(),
                args,
            });
        } else {
            self.call(&name, args);
        }
        let run = move |system: &mut System<PortApp>| match kind {
            'g' => system.list_of_g_nodes(n),
            'e' => system.list_of_e_nodes(n),
            'v' => system.list_of_v_nodes(n),
            'd' => system.list_of_d_nodes(n),
            'r' => system.list_of_r_nodes(n),
            _ => system.list_of_p_nodes(n),
        };
        let walk = self.guarded(|system| match entry {
            Some(entry) => list_journal(system, entry, n, arrays, with_variables, run),
            None => run(system),
        })?;
        let mut slots: [[Value; WALK_BUFFER]; 3] = std::array::from_fn(|_| std::array::from_fn(|_| Value::Null));
        // The C runner numbers the new pointers of the buffers in their sequence: all nodes, then all variables.
        for &(index, node, _) in walk.written.iter().filter(|_| arrays[0]) {
            slots[0][index] = self.system.app.number(walked_pointer(node));
        }
        for (k, &(index, _, _)) in walk.written.iter().enumerate().filter(|_| arrays[1]) {
            if let Some(variable) = walk.variables.get(k).copied().flatten() {
                slots[1][index] = self.system.app.number(walked_pointer(variable));
            }
        }
        for &(index, _, app) in walk.written.iter().filter(|_| arrays[2]) {
            slots[2][index] = self.system.app.app_value(app);
        }
        let [nodes, variables, apps] = slots;
        let mut out: Vec<Value> = nodes.into_iter().collect();
        if with_variables {
            out.extend(variables);
        }
        out.extend(apps);
        self.finish_with(&name, out, Some(Value::Int(walk.count.into())));
        Ok(())
    }

    /// The step `list_singular`: the singular list `DCM_list_singular_<kind>_nodes` of the port, as the C runner
    /// records it. `arrays` gives `false` for a null array: the nodes, then the application pointers.
    fn list_singular(&mut self, kind: char, n: i32, arrays: [bool; 2]) -> StepOutcome {
        if !"dre".contains(kind) {
            self.not_done(
                "list_singular",
                format!("the library has no function DCM_list_singular_{kind}_nodes"),
            );
            return Ok(());
        }
        let name = format!("DCM_list_singular_{kind}_nodes");
        let args = [n, i32::from(arrays[0]), i32::from(arrays[1])];
        self.system.app.push(Entry::Call {
            name: name.clone(),
            args: args.map(|value| Value::Int(value.into())).to_vec(),
        });
        let entry = match kind {
            'd' => "DCM_list_singular_d_nodes",
            'r' => "DCM_list_singular_r_nodes",
            _ => "DCM_list_singular_e_nodes",
        };
        let list = self.guarded(|system| singular_journal(system, entry, n, arrays, kind))?;
        let mut slots: [[Value; WALK_BUFFER]; 2] = std::array::from_fn(|_| std::array::from_fn(|_| Value::Null));
        for &(index, node, app) in &list.walk.written {
            if arrays[0] {
                slots[0][index] = self.system.app.number(walked_pointer(node));
            }
            if arrays[1] {
                slots[1][index] = self.system.app.app_value(app);
            }
        }
        let mut out = vec![Value::Int(list.walk.count.into())];
        out.extend(slots.into_iter().flatten());
        self.finish_with(&name, out, Some(Value::Int(list.status.into())));
        Ok(())
    }

    /// The step `measured_value`: `DCM_measured_value`, or `DCM_enquire_winding_angle` if `winding` is true, of the
    /// port, as the C runner records it.
    fn measured_value(&mut self, id: Option<u32>, winding: bool) -> StepOutcome {
        /// `DCM_MEASURED_STATUS_MEASURED`
        const MEASURED: i32 = 2;
        let name = if winding {
            "DCM_enquire_winding_angle"
        } else {
            "DCM_measured_value"
        };
        let object = match id {
            None => None,
            Some(id) => match self.live_object(id, "measured_value")? {
                Some(PortPointer::D(d)) => Some(d),
                Some(_) => {
                    self.not_done("measured_value", format!("the node {id} is not a d node"));
                    return Ok(());
                }
                None => return Ok(()),
            },
        };
        let argument = object.map_or(Value::Null, |d| self.system.app.number(PortPointer::D(d)));
        self.system.app.push(Entry::Call {
            name: name.to_owned(),
            args: vec![argument],
        });
        // The journal lines (0x3b7300 and 0x3b76c0): `( %d %out )`, then `( %d &value ) : status` for a measured value
        // or a winding angle, or `( %d %out ) : status` for a measured value with another status. The C runner
        // fills the output with `OUT_SENTINEL` before the call, thus a winding angle that the call does not write
        // shows that value (`&-7`), as in the journals of the original.
        let d_pointer = object.map_or(0, |d| {
            journal_pointer(&self.system, dcm_core::system::delete::d_handle(d)).addr()
        });
        let out = [f64::from(OUT_SENTINEL)];
        let out_pointer = out.as_ptr().addr();
        let (result, written) = self.guarded(|system| {
            journal::api_call(
                system,
                name,
                |l| {
                    l.pointer(d_pointer).pointer(out_pointer);
                },
                |system| match object {
                    // A null node: `DCM_MEASURED_STATUS_CANNOT_MEASURE`, or 0 for a winding angle.
                    None => (i32::from(!winding), None),
                    Some(d) if winding => system.enquire_winding_angle(d),
                    Some(d) => system.measured_value(d),
                },
                |l, &(result, written): &(i32, Option<f64>)| {
                    l.pointer(d_pointer);
                    let value = written.unwrap_or(out[0]);
                    if winding {
                        l.contents_double(value).returning().boolean(result);
                    } else {
                        if result == MEASURED {
                            l.contents_double(value);
                        } else {
                            l.pointer(out_pointer);
                        }
                        l.returning();
                        l.enumeration(dcm_types::texts::DCM_measured_status(result), result);
                    }
                },
            )
        })?;
        let value = written.unwrap_or_else(|| f64::from(OUT_SENTINEL));
        self.finish_with(name, vec![Value::F64(value.into())], Some(Value::Int(result.into())));
        Ok(())
    }

    /// The step `satisfied`: `DCM_<kind>_satisfied` or `DCM_model_satisfied` of the port, as the C runner records it.
    fn satisfied(&mut self, id: Option<u32>, linear: f64, size: f64, all: bool) -> StepOutcome {
        let values = [Value::F64(linear.into()), Value::F64(size.into())];
        let Some(id) = id else {
            const NAME: &str = "DCM_model_satisfied";
            self.system.app.push(Entry::Call {
                name: NAME.to_owned(),
                args: [vec![Value::Int(all.into())], values.to_vec()].concat(),
            });
            // The journal lines of `dimension_system::model_satisfied` (0x3b7880): `( all L size )`, then
            // `: DCM_satisfied_status`.
            let write = move |l: &mut d3u::journal::Line<'_>| {
                l.int(i32::from(all)).double(linear).double(size);
            };
            let result = self.guarded(|system| {
                journal::api_call(
                    system,
                    NAME,
                    write,
                    |system| system.model_satisfied(all, linear, size),
                    |l, &result| {
                        write(l);
                        l.returning();
                        l.enumeration(dcm_types::texts::DCM_satisfied_status(result), result);
                    },
                )
            })?;
            self.finish_return(NAME, Some(Value::Int(result.into())));
            return Ok(());
        };
        let Some(object) = self.live_object(id, "satisfied")? else {
            return Ok(());
        };
        if !matches!(object, PortPointer::D(_) | PortPointer::R(_) | PortPointer::E(_)) {
            self.not_done(
                "satisfied",
                format!("the node {id} is not a d node, an r node, or an e node"),
            );
            return Ok(());
        }
        let name = format!("DCM_{}_satisfied", kind_letter(object));
        self.system.app.push(Entry::Call {
            name: name.clone(),
            args: [vec![self.system.app.number(object)], values.to_vec()].concat(),
        });
        // The journal lines of `dimension_system::satisfied` (0x3b7a70, 0x3b7c60, and 0x3b7e50) have the entry
        // `DCM_satisfied_<kind>`: `( %node L size )`, then `: DCM_satisfied_status`.
        let (entry, handle) = match object {
            PortPointer::D(d) => ("DCM_satisfied_d", dcm_core::system::delete::d_handle(d)),
            PortPointer::R(r) => ("DCM_satisfied_r", dcm_core::system::delete::r_handle(r)),
            PortPointer::E(e) => ("DCM_satisfied_e", dcm_core::system::delete::e_handle(e)),
            other => unreachable!("the test before the call accepts only these kinds, not {other:?}"),
        };
        let node = journal_pointer(&self.system, handle).addr();
        let write = move |l: &mut d3u::journal::Line<'_>| {
            l.pointer(node).double(linear).double(size);
        };
        let result = self.guarded(|system| {
            journal::api_call(
                system,
                entry,
                write,
                |system| match object {
                    PortPointer::D(d) => system.d_satisfied(d, linear, size),
                    PortPointer::R(r) => system.r_satisfied(r, linear, size),
                    PortPointer::E(e) => system.e_satisfied(e, linear, size),
                    other => unreachable!("the test before the call accepts only these kinds, not {other:?}"),
                },
                |l, &result| {
                    write(l);
                    l.returning();
                    l.enumeration(dcm_types::texts::DCM_satisfied_status(result), result);
                },
            )
        })?;
        self.finish_return(&name, Some(Value::Int(result.into())));
        Ok(())
    }

    /// The step `freeze`: `DCM_freeze` of the port, as the C runner records it.
    fn freeze(&mut self, id: u32) -> StepOutcome {
        if let Some(g) = self.g_node(id, "freeze") {
            let argument = self.system.app.number(PortPointer::G(g));
            self.call("DCM_freeze", vec![argument]);
            self.guarded(|system| system.freeze(g))?;
            self.finish_return("DCM_freeze", None);
        }
        Ok(())
    }

    /// The step `erase_all`: `DCM_erase_all` of the port, as the C runner records it. Then the runner forgets each
    /// node.
    fn erase_all(&mut self) -> StepOutcome {
        self.push_call("DCM_erase_all", Vec::new());
        // `dimension_system::erase_all` (0x39c890): `( )` in the two lines.
        self.guarded(|system| journal::api_call(system, "DCM_erase_all", |_| {}, System::erase_all_nodes, |_, ()| {}))?;
        self.finish_return("DCM_erase_all", None);
        self.nodes.clear();
        self.system.app.state.borrow_mut().variables.clear();
        Ok(())
    }

    /// The step `degree_of_singularity`: `DCM_degree_of_singularity` of the port, as the C runner records it.
    fn degree_of_singularity(&mut self) -> StepOutcome {
        const NAME: &str = "DCM_degree_of_singularity";
        self.call(NAME, Vec::new());
        let (status, degree) = self.guarded(System::degree_of_singularity)?;
        self.finish_with(NAME, ints(&[degree]), Some(Value::Int(status.into())));
        Ok(())
    }

    /// The step `underdefined_status`: `DCM_underdefined_status` of the port, as the C runner records it.
    fn underdefined_status(&mut self, id: Option<u32>) -> StepOutcome {
        const NAME: &str = "DCM_underdefined_status";
        let object = match id {
            None => None,
            Some(id) => match self.live_object(id, "underdefined_status")? {
                Some(object @ (PortPointer::G(_) | PortPointer::V(_))) => Some(object),
                Some(_) => {
                    self.not_done(
                        "underdefined_status",
                        format!("the node {id} is not a g node or a variable"),
                    );
                    return Ok(());
                }
                None => return Ok(()),
            },
        };
        let argument = object.map_or(Value::Null, |object| self.system.app.number(object));
        self.call(NAME, vec![argument]);
        let result = match object {
            Some(PortPointer::G(g) | PortPointer::V(g)) => self.guarded(|system| system.underdefined_status(g))?,
            _ => 0,
        };
        self.finish_return(NAME, Some(Value::Int(result.into())));
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Each method of `PortApp` for a field of COMSOL that the core does not call gives the entry and the answer of
    /// the C callback of the field.
    #[test]
    fn the_comsol_methods_agree_with_the_c_callbacks() {
        let scenario = Scenario::from_json(
            r#"{ "name": "t", "profile": "comsol",
                 "geometry": [ { "id": 1, "circle": { "center": [0, 0], "radius": 1 } }, { "id": 3, "point": [3, 4] } ],
                 "dimensions": [ { "id": 2, "type": "DCM_DISTANCE", "value": 5.0, "geometry": [1, 3] } ],
                 "steps": [] }"#,
        )
        .expect("read the scenario");
        let (table, registered) = frustum::table(scenario.profile, &[]).expect("make the table");
        let (p, m) = (app_pointer, [[2.0, 0.0, 1.0], [0.0, 2.0, 3.0], [0.0, 0.0, 1.0]]);
        let active = crate::frustum::ActiveSession::start(crate::frustum::Session::new(
            Model::from_scenario(&scenario).expect("make the model"),
        ))
        .expect("start the session");
        let (mut weight, mut value, mut pair, mut matrix) = (0.0, 0.0, [0.0; 2], m);
        let point = [5.0, 6.0];
        // SAFETY: each field has the C callback of the oracle, and each output has room for the values it writes.
        let c_answers = unsafe {
            let answers = (
                table.circle_allow_zero_radius.unwrap()(p(1)).0,
                table.circle_allow_inversion.unwrap()(p(1)).0,
                table.v_transform_bias.unwrap()(p(1), &raw mut weight).0,
                table.equal_distance_dimension_point.unwrap()(pair.as_mut_ptr(), p(2), p(1), p(3)),
                table.winding_angle_start_value.unwrap()(&raw mut value, p(2)),
                table.equal_distance_dimension_parameter.unwrap()(p(2), p(1), p(3), &raw mut value).0,
                table.ellipse_dimension_parameter.unwrap()(p(2), p(1), &raw mut value).0,
            );
            table.relative_transform_transform.unwrap()(matrix.as_mut_ptr(), p(1));
            table.copy_transform.unwrap()(p(1), p(3), matrix.as_mut_ptr());
            table.dimension_parameters.unwrap()(p(2), pair.as_mut_ptr());
            table.update_copy_transform.unwrap()(p(1), p(3), m.as_ptr().cast_mut());
            table.spline_changed.unwrap()(p(1));
            table.equal_distance_dimension_point_update.unwrap()(point.as_ptr().cast_mut(), p(2), p(1), p(3));
            table.dimension_parameters_update.unwrap()(p(2), point.as_ptr().cast_mut());
            table.equal_distance_dimension_parameter_update.unwrap()(0.5, p(2), p(1), p(3));
            table.ellipse_center.unwrap()(pair.as_mut_ptr(), p(1));
            table.ellipse_direction.unwrap()(pair.as_mut_ptr(), p(1));
            table.ellipse_major_radius.unwrap()(p(1));
            table.ellipse_minor_radius.unwrap()(p(1));
            table.set_major_radius.unwrap()(2.0, p(1));
            table.set_minor_radius.unwrap()(1.0, p(1));
            table.dimension_parameter.unwrap()(p(2), p(1));
            table.dimension_point_update.unwrap()(point.as_ptr().cast_mut(), p(2), p(1));
            table.dimension_parameter_update.unwrap()(0.25, p(2), p(1));
            answers
        };
        let c_entries = active.finish().expect("finish the session").entries;
        let port = PortApp::new(Model::from_scenario(&scenario).expect("make the model"), &registered);
        let a = |id| AppPtr::from_raw(p(id));
        let port_answers = (
            port.circle_allow_zero_radius(a(1)).0,
            port.circle_allow_inversion(a(1)).0,
            port.v_transform_bias(a(1)).0.0,
            i64::from(port.equal_distance_dimension_point(a(2), a(1), a(3)).is_some()),
            port.winding_angle_start_value(a(2)).0,
            port.equal_distance_dimension_parameter(a(2), a(1), a(3)).0.0,
            port.ellipse_dimension_parameter(a(2), a(1)).0.0,
        );
        port.relative_transform_transform(a(1));
        port.copy_transform(a(1), a(3));
        port.dimension_parameters(a(2));
        port.update_copy_transform(a(1), a(3), &m);
        port.spline_changed(a(1));
        port.equal_distance_dimension_point_update(a(2), a(1), a(3), point);
        port.dimension_parameters_update(a(2), point);
        port.equal_distance_dimension_parameter_update(0.5, a(2), a(1), a(3));
        port.ellipse_center(a(1));
        port.ellipse_direction(a(1));
        port.ellipse_major_radius(a(1));
        port.ellipse_minor_radius(a(1));
        port.set_major_radius(a(1), 2.0);
        port.set_minor_radius(a(1), 1.0);
        port.dimension_parameter(a(2), a(1));
        port.dimension_point_update(a(2), a(1), point);
        port.dimension_parameter_update(0.25, a(2), a(1));
        assert_eq!(port_answers, c_answers);
        assert_eq!(c_answers.0, 1, "COMSOL gives DCM_ALLOW_ZERO_RADIUS_OFF");
        assert_eq!(port.state.borrow().entries, c_entries);
        assert_eq!(c_entries.len(), 24);
    }

    /// The C callback and the method of `PortApp` of `equal_value_dimension_type` give the same answer and the same
    /// entries: the answer of the scenario, or an error entry with no answer (task CB.X4).
    #[test]
    fn the_equal_value_type_of_the_c_callback_and_the_port_agree() {
        let scenario = Scenario::from_json(
            r#"{ "name": "t", "callbacks": [ "equal_value_dimension_type" ],
                 "geometry": [ { "id": 1, "point": [0, 0] }, { "id": 2, "point": [3, 4] } ],
                 "dimensions": [
                   { "id": 3, "type": "DCM_EQUAL", "geometry": [1, 2],
                     "answers": { "equal_value_dimension_type": "DCM_DISTANCE" } },
                   { "id": 4, "type": "DCM_EQUAL", "geometry": [1, 2] } ],
                 "steps": [] }"#,
        )
        .expect("read the scenario");
        let (table, registered) = frustum::table(scenario.profile, &scenario.callbacks).expect("make the table");
        let active = crate::frustum::ActiveSession::start(crate::frustum::Session::new(
            Model::from_scenario(&scenario).expect("make the model"),
        ))
        .expect("start the session");
        let field = table
            .equal_value_dimension_type
            .expect("the scenario registers the callback");
        // SAFETY: the field holds the C callback of the oracle, which reads only the pointer value.
        let c_answers = unsafe { (field(app_pointer(3)), field(app_pointer(4))) };
        let c_entries = active.finish().expect("finish the session").entries;
        let port = PortApp::new(Model::from_scenario(&scenario).expect("make the model"), &registered);
        let a = |id| AppPtr::from_raw(app_pointer(id));
        let port_answers = (
            port.equal_value_dimension_type(a(3)),
            port.equal_value_dimension_type(a(4)),
        );
        assert_eq!(c_answers, port_answers);
        assert_eq!(c_answers.0, ffi::DCM_d_type::DCM_DISTANCE);
        assert_eq!(port.state.borrow().entries, c_entries);
        assert!(matches!(&c_entries[1], Entry::Error { context, .. } if context == "equal_value_dimension_type"));
    }

    /// The C callbacks and the methods of `PortApp` give the same help points, and `dimension_point_update` changes
    /// only a help point of the model.
    #[test]
    fn the_help_points_of_the_c_callbacks_and_the_port_agree() {
        let scenario = Scenario::from_json(
            r#"{ "name": "t", "profile": "comsol_batch",
                 "geometry": [ { "id": 1, "circle": { "center": [0, 0], "radius": 1 } }, { "id": 3, "point": [3, 4] } ],
                 "dimensions": [ { "id": 2, "type": "DCM_TANGENT", "geometry": [1, 3], "help_points": { "1": [0, 0] } } ],
                 "steps": [] }"#,
        )
        .expect("read the scenario");
        let (table, registered) = frustum::table(scenario.profile, &[]).expect("make the table");
        let p = app_pointer;
        let active = crate::frustum::ActiveSession::start(crate::frustum::Session::new(
            Model::from_scenario(&scenario).expect("make the model"),
        ))
        .expect("start the session");
        let (point, mut first, mut second, mut third) = ([5.0, 6.0], [9.0; 2], [9.0; 2], [9.0; 2]);
        // SAFETY: each field has the C callback of the oracle, and each buffer has room for two values.
        let c_answers = unsafe {
            let point_of = table.dimension_point.unwrap();
            let update = table.dimension_point_update.unwrap();
            let answers = (
                point_of(first.as_mut_ptr(), p(2), p(1)),
                point_of(second.as_mut_ptr(), p(2), p(3)),
            );
            update(point.as_ptr().cast_mut(), p(2), p(1));
            update(point.as_ptr().cast_mut(), p(2), p(3));
            (
                answers.0,
                answers.1,
                point_of(third.as_mut_ptr(), p(2), p(1)),
                point_of(second.as_mut_ptr(), p(2), p(3)),
            )
        };
        assert_eq!(c_answers, (1, 0, 1, 0));
        assert_eq!((first, second, third), ([0.0, 0.0], [9.0, 9.0], point));
        let c_entries = active.finish().expect("finish the session").entries;
        let port = PortApp::new(Model::from_scenario(&scenario).expect("make the model"), &registered);
        let a = |id| AppPtr::from_raw(p(id));
        assert_eq!(port.dimension_point(a(2), a(1)), Some([0.0, 0.0]));
        assert_eq!(port.dimension_point(a(2), a(3)), None);
        port.dimension_point_update(a(2), a(1), point);
        port.dimension_point_update(a(2), a(3), point);
        assert_eq!(port.dimension_point(a(2), a(1)), Some(point));
        assert_eq!(port.dimension_point(a(2), a(3)), None);
        assert_eq!(port.state.borrow().entries, c_entries);
        assert_eq!(c_entries.len(), 6);
    }

    #[test]
    fn the_port_plays_two_points_through_a_full_evaluate() {
        let scenario = Scenario::from_json(
            r#"{ "name": "t",
                 "geometry": [ { "id": 1, "point": [0.0, 0.0] }, { "id": 2, "point": [3.0, 4.0] } ],
                 "dimensions": [ { "id": 3, "type": "DCM_DISTANCE", "value": 5.0, "geometry": [1, 2] } ],
                 "steps": [ { "op": "add_all" }, { "op": "fix", "id": 1 }, { "op": "evaluate" } ] }"#,
        )
        .expect("read the scenario");
        let run = PortRunner.run(&scenario).expect("run the scenario");
        let names: Vec<String> = run.log.entries.iter().map(|entry| entry.to_string()).collect();
        assert!(run.stop.is_none(), "{:?} {names:?}", run.stop);
        assert!(names[0].contains("DCM_dimension_system1"), "{names:?}");
        assert!(
            names.last().is_some_and(|n| n.contains("DCM_delete_dimension_system")),
            "{names:?}"
        );
        assert!(
            run.log
                .entries
                .iter()
                .any(|entry| matches!(entry, Entry::Callback { name, .. } if name == "g_status")),
            "{names:?}"
        );
        assert!(run.log.errors().next().is_none(), "{names:?}");
    }

    #[test]
    fn a_call_step_runs_an_auto_dimension_function_and_stops_only_with_no_binding() {
        let scenario = Scenario::from_json(
            r#"{ "name": "t",
                 "callbacks": [ "autodim_weight", "autodim_dir_weight", "automatic_dimension",
                                "automatic_dir_dimension" ],
                 "geometry": [ { "id": 1, "point": [0.0, 0.0] }, { "id": 2, "point": [1.0, 0.0] } ],
                 "dimensions": [ { "id": 3, "type": "DCM_DISTANCE", "value": 1.0, "geometry": [1, 2] } ],
                 "steps": [ { "op": "add_all" },
                            { "op": "call", "function": "DCM_autodimension", "args": [] },
                            { "op": "fix", "id": 1 } ] }"#,
        )
        .expect("read the scenario");
        let run = PortRunner.run(&scenario).expect("run the scenario");
        assert!(run.stop.is_none(), "{:?}", run.stop.map(|stop| stop.cause));
        for function in ["DCM_autodimension", "DCM_fix"] {
            assert!(
                run.log
                    .entries
                    .iter()
                    .any(|entry| matches!(entry, Entry::Call { name, .. } if name == function)),
                "the log has no call of {function}"
            );
        }
        assert!(
            call_steps::stop_before("DCM_no_binding")
                .is_some_and(|cause| cause.contains("no binding of DCM_no_binding"))
        );
        assert_eq!(call_steps::stop_before("DCM_evaluate_mode"), None);
    }

    #[test]
    fn an_unregistered_query_writes_no_entry() {
        let app = PortApp::new(Model::default(), &["dimension_value".to_owned()]);
        assert_eq!(app.dimension_rigid(app_ptr(4)), ffi::DCM_d_rigidity(0));
        assert!(app.state.borrow_mut().take_entries().is_empty());
        let app = PortApp::new(Model::default(), &["dimension_rigid".to_owned()]);
        assert_eq!(app.dimension_rigid(app_ptr(4)), ffi::DCM_d_rigidity(0));
        assert_eq!(app.state.borrow_mut().take_entries().len(), 1);
    }

    /// The model of a linear pattern 10 of the line 1 with the start value 0.5, and a patterned dimension 20 of the
    /// points 2 and 3 with the multiplier 2.
    fn pattern_model() -> Model {
        let scenario = Scenario::from_json(
            r#"{ "name": "t", "callbacks": [ "pattern_multiplier" ],
                 "geometry": [ { "id": 1, "line": { "point": [0.0, 0.0], "direction": [1.0, 0.0] } },
                               { "id": 2, "point": [0.0, 0.0] }, { "id": 3, "point": [1.0, 0.0] } ],
                 "patterns": [ { "id": 10, "type": "pattern", "geometry": [1], "start": [0.5] } ],
                 "dimensions": [ { "id": 20, "type": "DCM_PATTERNED", "geometry": [2, 3, 10], "multipliers": [2] } ],
                 "steps": [] }"#,
        )
        .expect("read the scenario");
        Model::from_scenario(&scenario).expect("make the model")
    }

    #[test]
    fn the_multiplier_changes_its_sign_for_the_opposite_sequence() {
        let model = pattern_model();
        assert_eq!(multipliers::<1>(&model, 20, 2, 3), Ok([2]));
        assert_eq!(multipliers::<1>(&model, 20, 3, 2), Ok([-2]));
        assert!(multipliers::<1>(&model, 20, 1, 2).is_err());
        assert!(
            multipliers::<2>(&model, 20, 2, 3).is_err(),
            "the dimension has one multiplier"
        );
        let app = PortApp::new(model, &["pattern_multiplier".to_owned()]);
        assert_eq!(app.pattern_multiplier(app_ptr(20), app_ptr(3), app_ptr(2)), -2);
        assert_eq!(app.state.borrow_mut().take_entries().len(), 1);
    }

    #[test]
    fn the_start_value_of_the_scenario_gives_the_code_1() {
        let model = pattern_model();
        let (record, code, [value]) = start_values::<1>(&model, "pattern_start_value", app_ptr(10)).expect("a start");
        assert_eq!((code, value), (1, 0.5));
        assert_eq!(record.2, Some(Value::Int(1)));
        assert!(start_values::<2>(&model, "pattern_2d_start_value", app_ptr(10)).is_err());
        let unregistered = PortApp::new(pattern_model(), &[]);
        assert_eq!(
            unregistered.pattern_start_value(app_ptr(10)),
            (ffi::DCM_pattern_start_value_return(0), 0.0)
        );
        assert!(unregistered.state.borrow_mut().take_entries().is_empty());
    }
}

/// The two hosts give the same entries for the scaling and size callbacks (tasks CB.S1 thru CB.S5, CB.V5). The port
/// stops at the add of a set or a size, thus no scenario runs these methods of [`PortApp`].
#[cfg(test)]
mod scaling_tests {
    use super::*;
    use crate::frustum::{ActiveSession, Session};
    use crate::model::app_pointer;

    /// The model of the test: a uni-scalable set 7 with a direction, an answer of `scaling_centre` for the set 8, and a
    /// size 11.
    fn model() -> Model {
        let scenario = Scenario::from_json(
            r#"{ "name": "t", "geometry": [
                 { "id": 7, "set": { "type": "DCM_UNI_SCALABLE_SET", "direction": [0.6, 0.8] } },
                 { "id": 8, "set": { "type": "DCM_SCALABLE_SET" },
                   "answers": { "scaling_centre": "DCM_SCALING_CENTRE_ORIGIN" } },
                 { "id": 11, "size": 2.5 } ], "steps": [] }"#,
        )
        .expect("read the scenario");
        Model::from_scenario(&scenario).expect("make the model")
    }

    #[test]
    fn the_port_runner_records_the_entries_of_the_frustum_of_the_original() {
        let names: Vec<String> = ["scaling_centre", "scale_direction", "size_start_value"]
            .iter()
            .map(|&name| name.to_owned())
            .collect();
        let (table, registered) =
            crate::frustum::table(crate::scenario::Profile::Oracle, &names).expect("make the table");
        let active = ActiveSession::start(Session::new(model())).expect("start the session");
        let (set, origin, size) = (app_pointer(7), app_pointer(8), app_pointer(11));
        let mut centre = std::ptr::NonNull::<std::ffi::c_void>::dangling().as_ptr();
        let mut direction = [9.0; 2];
        // SAFETY: each field holds the callback of the oracle, and each output has room for its values.
        let answers = unsafe {
            (
                table.scaling_centre.expect("registered")(set, &raw mut centre),
                table.scaling_centre.expect("registered")(origin, &raw mut centre),
                table.scale_direction.expect("registered")(set, direction.as_mut_ptr()),
                table.size_start_value.expect("registered")(size),
                table.size_transform.expect("registered")(size, 1.5),
                table.size_start_value.expect("registered")(size),
            )
        };
        assert_eq!((answers.0.0, answers.1.0, answers.2.0), (1, 0, 0));
        assert_eq!((answers.3, answers.5), (2.5, 4.0), "size_transform adds the change");
        assert!(centre.is_null());
        assert_eq!(direction, [0.6, 0.8]);
        let original = active.finish().expect("finish the session").entries;
        // The runner gives PortApp the full list of the table: the fields of `names` and the fields that are not
        // optional, as `size_transform`.
        let port = PortApp::new(model(), &registered);
        let (set, origin, size) = (app_ptr(7), app_ptr(8), app_ptr(11));
        let port_answers = (
            port.scaling_centre(set),
            port.scaling_centre(origin),
            port.scale_direction(set),
            port.size_start_value(size),
        );
        port.size_transform(size, 1.5);
        assert_eq!(port.size_start_value(size), 4.0);
        assert_eq!(
            (port_answers.0.0.0, port_answers.1.0.0, port_answers.2, port_answers.3),
            (1, 0, (answers.2, [0.6, 0.8]), 2.5)
        );
        let entries = port.state.borrow_mut().take_entries();
        assert_eq!(original.len(), 6);
        assert!(!original.iter().any(|entry| matches!(entry, Entry::Error { .. })));
        assert_eq!(entries, original);
    }
}
