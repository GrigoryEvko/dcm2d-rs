//! Play a scenario on one library through its C functions, and record the log.
//!
//! The runner gets the library only through a [`DcmApi`]. Thus it plays the same scenario on the
//! original library and on `libdcm_capi.so`. It records each C call and its return, and the callbacks
//! between them, in one sequence.

use std::collections::HashMap;
use std::ffi::{c_int, c_void};

use dcm_types::ffi;

use crate::api::DcmApi;
use crate::frustum::{self, ActiveSession, Session, with_session};
use crate::loader::{Error, Oracle};
use crate::log::{Entry, F64, Log, Value};
use crate::model::{Model, Node, app_pointer};
use crate::scenario::{EnumValue, Scenario, Step};

/// A node of the library, by the kind of its pointer.
#[derive(Clone, Copy, Debug)]
enum NodePtr {
    G(*mut ffi::g_node),
    D(*mut ffi::d_node),
    R(*mut ffi::r_node),
}

/// Plays scenarios on one library.
#[derive(Clone, Debug)]
pub struct Runner<'a> {
    api: &'a DcmApi,
    label: String,
}

impl<'a> Runner<'a> {
    /// Make a runner for the C functions `api`. The label goes into the header of each log.
    #[must_use]
    pub fn new(api: &'a DcmApi, label: impl Into<String>) -> Self {
        Self {
            api,
            label: label.into(),
        }
    }

    /// Make a runner for the original library.
    #[must_use]
    pub fn original(oracle: &'a Oracle) -> Self {
        Self::new(oracle.api(), oracle.label())
    }

    /// Play `scenario` on a new dimension system, then delete the system.
    ///
    /// A problem of the library, for example a null node, is an [`Entry::Error`] in the log, and the
    /// runner skips the steps that need the node. Examine [`Log::errors`] after the run.
    ///
    /// # Errors
    ///
    /// If the scenario is not valid, if a run is already active on this thread, or if the library
    /// gives no dimension system.
    pub fn run(&self, scenario: &Scenario) -> Result<Log, Error> {
        let model = Model::from_scenario(scenario)?;
        validate_steps(scenario, &model)?;
        let (mut table, registered) = frustum::table(&scenario.callbacks)?;
        let active = ActiveSession::start(Session::new(model))?;
        let mut play = Play {
            api: self.api,
            ds: std::ptr::null_mut(),
            nodes: HashMap::new(),
        };
        play.create(scenario.resolutions)?;
        let result = play.call("DCM_register_frustum_functions", Vec::new(), || {
            // SAFETY: `ds` is a live system, and `table` is a valid table of 976 bytes. The library copies it.
            unsafe { (self.api.register_frustum_functions)(play.ds, &raw mut table) }
        });
        play.finish_return(Some(int(result)), Vec::new());
        for step in &scenario.steps {
            play.step(step)?;
        }
        let ds = play.ds;
        let delete = self.api.delete_dimension_system;
        play.call("DCM_delete_dimension_system", Vec::new(), || {
            // SAFETY: `ds` is a live system, and the runner does not use it after this call.
            unsafe { delete(ds) };
        });
        play.finish_return(None, Vec::new());
        let session = active
            .finish()
            .ok_or_else(|| Error::new("the session of the run is missing at the end of the run"))?;
        Ok(Log {
            scenario: scenario.name.clone(),
            library: self.label.clone(),
            callbacks: registered,
            entries: session.entries,
        })
    }
}

/// Make sure that each step refers to a node of the model of the correct kind.
fn validate_steps(scenario: &Scenario, model: &Model) -> Result<(), Error> {
    let need = |id: u32, geometry_only: bool, op: &str| -> Result<(), Error> {
        match model.node(id) {
            Some(Node::Geometry(_)) => Ok(()),
            Some(Node::Dimension(_)) if !geometry_only => Ok(()),
            Some(Node::Dimension(_)) => Err(Error::new(format!(
                "the step {op} needs a geometry, but {id} is a dimension"
            ))),
            None => Err(Error::new(format!(
                "the step {op} refers to {id}, which is not a node of the scenario"
            ))),
        }
    };
    for step in &scenario.steps {
        match step {
            Step::Add { id } => need(*id, false, "add")?,
            Step::Erase { id } => need(*id, false, "erase")?,
            Step::Status { id } => need(*id, false, "status")?,
            Step::Fix { id } => need(*id, true, "fix")?,
            Step::SetShape { id, .. } => need(*id, true, "set_shape")?,
            Step::SetValue { id, .. } => {
                if !matches!(model.node(*id), Some(Node::Dimension(_))) {
                    return Err(Error::new(format!(
                        "the step set_value needs a dimension, but {id} is not one"
                    )));
                }
            }
            Step::DynamicEvaluate { drags, .. } => {
                for drag in drags {
                    need(drag.id, true, "dynamic_evaluate")?;
                }
            }
            _ => {}
        }
    }
    Ok(())
}

/// The state of one run.
struct Play<'a> {
    api: &'a DcmApi,
    ds: *mut ffi::dimension_system,
    nodes: HashMap<u32, NodePtr>,
}

/// Add an entry to the session of this thread.
fn push(entry: Entry) {
    with_session(|session| session.push(entry));
}

/// Return the log value of a pointer in the session of this thread.
fn pointer_value(pointer: *const c_void) -> Value {
    with_session(|session| session.pointer(pointer)).unwrap_or(Value::Null)
}

/// Return the log value of a C `int`.
fn int(value: c_int) -> Value {
    Value::Int(value.into())
}

impl Play<'_> {
    /// Record a call, run it, and return its result. The caller records the return.
    fn call<R>(&self, name: &str, args: Vec<Value>, run: impl FnOnce() -> R) -> R {
        push(Entry::Call {
            name: name.to_owned(),
            args,
        });
        run()
    }

    /// Record the return of the last call.
    fn finish_return(&self, result: Option<Value>, out: Vec<Value>) {
        let name = with_session(|session| {
            session.entries.iter().rev().find_map(|entry| match entry {
                Entry::Call { name, .. } => Some(name.clone()),
                _ => None,
            })
        })
        .flatten()
        .unwrap_or_default();
        push(Entry::Return { name, out, result });
    }

    /// Record a call with no result, and its return.
    fn void_call(&self, name: &str, args: Vec<Value>, run: impl FnOnce()) {
        self.call(name, args, run);
        self.finish_return(None, Vec::new());
    }

    /// Record a call with an integer result, and its return.
    fn int_call(&self, name: &str, args: Vec<Value>, run: impl FnOnce() -> c_int) {
        let result = self.call(name, args, run);
        self.finish_return(Some(int(result)), Vec::new());
    }

    /// Make the dimension system.
    fn create(&mut self, resolutions: Option<[f64; 2]>) -> Result<(), Error> {
        let system = app_pointer(0);
        let ds = match resolutions {
            Some([linear, size]) => {
                let make = self.api.dimension_system3;
                let args = vec![Value::F64(linear.into()), Value::F64(size.into()), Value::App(0)];
                // SAFETY: the function takes two values and an opaque application pointer.
                self.call("DCM_dimension_system3", args, || unsafe { make(linear, size, system) })
            }
            None => {
                let make = self.api.dimension_system1;
                // SAFETY: the function takes an opaque application pointer.
                self.call("DCM_dimension_system1", vec![Value::App(0)], || unsafe { make(system) })
            }
        };
        self.finish_return(Some(pointer_value(ds.cast())), Vec::new());
        if ds.is_null() {
            return Err(Error::new("the library gave no dimension system"));
        }
        self.ds = ds;
        Ok(())
    }

    /// Record that a step is skipped.
    fn skip(op: &str, text: String) {
        push(Entry::Error {
            context: op.to_owned(),
            text: format!("{text}. The step is skipped"),
        });
    }

    /// Return the g node of a geometry id, or record why the step is skipped.
    fn g_node(&self, id: u32, op: &str) -> Option<*mut ffi::g_node> {
        match self.nodes.get(&id) {
            Some(NodePtr::G(node)) if !node.is_null() => Some(*node),
            Some(_) => {
                Self::skip(op, format!("the library gave a null node for {id}"));
                None
            }
            None => {
                Self::skip(op, format!("the geometry {id} is not in the system"));
                None
            }
        }
    }

    /// Play one step.
    fn step(&mut self, step: &Step) -> Result<(), Error> {
        let api = self.api;
        let ds = self.ds;
        match step {
            Step::Add { id } => self.add(*id),
            Step::AddAll => {
                let ids: Vec<u32> = with_session(|session| {
                    let model = &session.model;
                    model
                        .geometry_ids()
                        .iter()
                        .chain(model.dimension_ids())
                        .copied()
                        .collect()
                })
                .unwrap_or_default();
                for id in ids {
                    self.add(id);
                }
            }
            Step::Fix { id } => {
                if let Some(node) = self.g_node(*id, "fix") {
                    // SAFETY: `ds` is live, and `node` is a live g node of it.
                    self.void_call("DCM_fix", vec![pointer_value(node.cast())], || unsafe {
                        (api.fix)(ds, node)
                    });
                }
            }
            Step::Erase { id } => self.erase(*id),
            Step::SetOption { option } => {
                let value = option.resolve_int("DCM_option")?;
                // SAFETY: `ds` is live. The library ignores an option value that it does not know.
                self.void_call("DCM_set_option", vec![int(value)], || unsafe {
                    (api.set_option)(ds, ffi::DCM_option(value));
                });
            }
            Step::SetOption2 { key, value } => {
                // SAFETY: `ds` is live. The library returns an error code for an invalid key or value.
                self.int_call("DCM_set_option2", vec![int(*key), int(*value)], || unsafe {
                    (api.set_option2)(ds, *key, *value).0
                });
            }
            Step::Evaluate => {
                // SAFETY: `ds` is live.
                self.int_call("DCM_evaluate", Vec::new(), || unsafe { (api.evaluate)(ds).0 });
            }
            Step::ReEvaluate { flag } => {
                // SAFETY: `ds` is live.
                self.int_call("DCM_re_evaluate", vec![int(*flag)], || unsafe {
                    (api.re_evaluate)(ds, *flag).0
                });
            }
            Step::Reset { n } => {
                // SAFETY: `ds` is live.
                self.void_call("DCM_reset", vec![int(*n)], || unsafe { (api.reset)(ds, *n) });
            }
            Step::UndoEvaluation { mode } => {
                let mode = mode.resolve_int("DCM_undo_mode")?;
                // SAFETY: `ds` is live.
                self.void_call("DCM_undo_evaluation", vec![int(mode)], || unsafe {
                    (api.undo_evaluation)(ds, ffi::DCM_undo_mode(mode));
                });
            }
            Step::DynamicEvaluate { drags, option, mode } => self.drag(drags, option, mode)?,
            Step::Status { id } => self.status(*id),
            Step::SetValue { id, value } => {
                with_session(|session| -> Result<(), String> {
                    session.model.dimension_mut(*id)?.value = *value;
                    session.push(Entry::Edit {
                        id: *id,
                        values: vec![F64::new(*value)],
                    });
                    Ok(())
                })
                .transpose()
                .map_err(Error::new)?;
            }
            Step::SetShape { id, shape } => {
                with_session(|session| -> Result<(), String> {
                    *session.model.shape_mut(*id)? = shape.clone();
                    session.push(Entry::Edit {
                        id: *id,
                        values: shape.values().into_iter().map(F64::new).collect(),
                    });
                    Ok(())
                })
                .transpose()
                .map_err(Error::new)?;
            }
            Step::Snapshot => {
                with_session(|session| {
                    let entries: Vec<Entry> = session
                        .model
                        .geometry_ids()
                        .iter()
                        .filter_map(|id| {
                            let shape = session.model.shape(*id).ok()?;
                            Some(Entry::Geometry {
                                id: *id,
                                values: shape.values().into_iter().map(F64::new).collect(),
                            })
                        })
                        .collect();
                    session.entries.extend(entries);
                });
            }
        }
        Ok(())
    }

    /// Add the node `id`: a geometry, or a dimension on one, two, or three geometries.
    fn add(&mut self, id: u32) {
        let api = self.api;
        let ds = self.ds;
        let app = app_pointer(id);
        let node = with_session(|session| session.model.node(id).cloned()).flatten();
        let added = match node {
            Some(Node::Geometry(_)) => {
                // SAFETY: `ds` is live, and the application pointer is opaque to the library.
                let node = self.call("DCM_add_g", vec![Value::App(id)], || unsafe { (api.add_g)(ds, app) });
                NodePtr::G(node)
            }
            Some(Node::Dimension(dimension)) => {
                let mut g = Vec::with_capacity(dimension.geometry.len());
                for gid in &dimension.geometry {
                    match self.g_node(*gid, "add") {
                        Some(node) => g.push(node),
                        None => return,
                    }
                }
                let mut args = vec![Value::App(id)];
                args.extend(g.iter().map(|node| pointer_value(node.cast())));
                match g.as_slice() {
                    // SAFETY (each arm): `ds` is live, and each node is a live g node of it.
                    [g1] => NodePtr::R(self.call("DCM_add_r", args, || unsafe { (api.add_r)(ds, app, *g1) })),
                    [g1, g2] => NodePtr::D(self.call("DCM_add_d", args, || unsafe { (api.add_d)(ds, app, *g1, *g2) })),
                    [g1, g2, g3] => {
                        NodePtr::D(self.call("DCM_add_d3", args, || unsafe { (api.add_d3)(ds, app, *g1, *g2, *g3) }))
                    }
                    _ => return,
                }
            }
            None => return,
        };
        let raw: *const c_void = match added {
            NodePtr::G(node) => node.cast(),
            NodePtr::D(node) => node.cast(),
            NodePtr::R(node) => node.cast(),
        };
        self.finish_return(Some(pointer_value(raw)), Vec::new());
        self.nodes.insert(id, added);
    }

    /// Erase the node `id`, and forget its pointer.
    fn erase(&mut self, id: u32) {
        let api = self.api;
        let ds = self.ds;
        let Some(node) = self.nodes.remove(&id) else {
            Self::skip("erase", format!("the node {id} is not in the system"));
            return;
        };
        match node {
            // SAFETY (each arm): `ds` is live, and the node is a live node of it. The runner forgets it.
            NodePtr::G(g) => self.void_call("DCM_erase_g", vec![pointer_value(g.cast())], || unsafe {
                (api.erase_g)(ds, g)
            }),
            NodePtr::D(d) => self.void_call("DCM_erase_d", vec![pointer_value(d.cast())], || unsafe {
                (api.erase_d)(ds, d)
            }),
            NodePtr::R(r) => self.void_call("DCM_erase_r", vec![pointer_value(r.cast())], || unsafe {
                (api.erase_r)(ds, r)
            }),
        }
    }

    /// Ask the status of the node `id`.
    fn status(&self, id: u32) {
        let api = self.api;
        let ds = self.ds;
        match self.nodes.get(&id).copied() {
            // SAFETY (each arm): `ds` is live, and the node is a live node of it.
            Some(NodePtr::G(g)) => self.int_call("DCM_status_g", vec![pointer_value(g.cast())], || unsafe {
                (api.status_g)(ds, g).0
            }),
            Some(NodePtr::D(d)) => self.int_call("DCM_status_d", vec![pointer_value(d.cast())], || unsafe {
                (api.status_d)(ds, d).0
            }),
            Some(NodePtr::R(r)) => self.int_call("DCM_status_r", vec![pointer_value(r.cast())], || unsafe {
                (api.status_r)(ds, r).0
            }),
            None => Self::skip("status", format!("the node {id} is not in the system")),
        }
    }

    /// Call `DCM_dynamic_evaluateg` with the drags.
    fn drag(&mut self, drags: &[crate::scenario::Drag], option: &EnumValue, mode: &EnumValue) -> Result<(), Error> {
        let api = self.api;
        let ds = self.ds;
        let option = option.resolve_int("DCM_dragging_option")?;
        let mode = mode.resolve_int("DCM_solving_mode")?;
        let mut nodes = Vec::with_capacity(drags.len());
        for drag in drags {
            match self.g_node(drag.id, "dynamic_evaluate") {
                Some(node) => nodes.push(node),
                None => return Ok(()),
            }
        }
        let mut matrices: Vec<[[f64; 3]; 3]> = drags.iter().map(|drag| drag.matrix).collect();
        let mut matrix_pointers: Vec<*mut [f64; 3]> = matrices.iter_mut().map(|m| m.as_mut_ptr()).collect();
        let mut values: Vec<f64> = drags.iter().map(|drag| drag.value).collect();
        let mut kinds = drags
            .iter()
            .map(|drag| {
                drag.transformation
                    .resolve_int("DCM_dragging_transformation")
                    .map(ffi::DCM_dragging_transformation)
            })
            .collect::<Result<Vec<_>, _>>()?;
        let count = c_int::try_from(drags.len()).map_err(|_| Error::new("too many drags for a C int"))?;
        let mut outcome = ffi::DCM_dragging_result(-1);
        let mut args = vec![int(count)];
        args.extend(nodes.iter().map(|node| pointer_value(node.cast())));
        args.extend(matrices.iter().map(|m| Value::doubles(m.as_flattened())));
        args.push(Value::doubles(&values));
        args.extend(kinds.iter().map(|kind| int(kind.0)));
        args.push(int(option));
        args.push(int(mode));
        let result = self.call("DCM_dynamic_evaluateg", args, || {
            // SAFETY: `ds` is live. Each array has `count` elements, each matrix pointer points to three
            // rows of a live matrix, and `outcome` is one writable value.
            unsafe {
                (api.dynamic_evaluate)(
                    ds,
                    count,
                    nodes.as_mut_ptr(),
                    matrix_pointers.as_mut_ptr(),
                    values.as_mut_ptr(),
                    kinds.as_mut_ptr(),
                    &raw mut outcome,
                    ffi::DCM_dragging_option(option),
                    ffi::DCM_solving_mode(mode),
                )
            }
        });
        self.finish_return(Some(int(result.0)), vec![int(outcome.0)]);
        Ok(())
    }
}
